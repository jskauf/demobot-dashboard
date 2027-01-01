"""Saved SLAM pose graphs and parked scan-based relocalization."""
import json
import math
from numbers import Real
from pathlib import Path
import re
import shutil
import threading
import time
import uuid


REVISION_PREFIX = '@botbox-rev:'


class NeedsSeed(Exception):
    pass


class AlignmentInvalidated(NeedsSeed):
    """A new motion must not be started on a stale or changed reference."""


class FloorRestoreMismatch(RuntimeError):
    """The independent floor match held but the restored transform did not."""


class SweepUnmatched(NeedsSeed):
    """All views acquired and drive stopped, but the panorama was inconclusive."""
    def __init__(self, reason, odometry, finished, views=None):
        super().__init__(f'360° scan complete · {reason}')
        self.odometry = odometry
        self.finished = finished
        self.views = views


def map_id(value):
    if not isinstance(value, str) or not re.fullmatch(r'[0-9a-f]{32}', value):
        raise ValueError('Invalid saved map ID')
    return value


def valid_pose(pose):
    return (isinstance(pose, (list, tuple)) and len(pose) == 3 and
            all(isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x) and abs(x) <= 10000 for x in pose))


def nearby(a, b, distance=.12, angle=.14):
    return valid_pose(a) and valid_pose(b) and math.dist(a[:2], b[:2]) <= distance and abs(math.remainder(a[2]-b[2], math.tau)) <= angle


class MapLibrary:
    def __init__(self, root, drive_lock, snapshot, parked, invalidate, map_restarted=lambda: None):
        self.root = Path(root)
        self.drive_lock = drive_lock
        self.snapshot, self.parked, self.invalidate = snapshot, parked, invalidate
        self.map_restarted = map_restarted
        self.condition = threading.Condition()
        self.request = self.answer = None
        # A timeout waiting for ROS does not cancel a delivered serializer.
        # Only its matching completion or a replacement bridge can retire it.
        self._saving_id = None
        self._saved_at = 0.
        self.operation = {'state': 'idle', 'action': None, 'id': None, 'message': ''}
        self.active_id = None
        self.recovery = self.root / 'recovery.json'
        self.selection = self.root / 'selected.json'
        self.selected_id = None
        try:
            self.selected_id = map_id(json.loads(self.selection.read_text())['id'])
        except (OSError, ValueError, KeyError, TypeError):
            pass
        self.unverified = self.recovery.exists() or self.selection.exists()
        self.awaiting_restore = bool(self.selected_id)
        self.instance = None
        self.next_attempt = 0
        self.sweep = None
        self.search_plan = None
        self.wall_restore = False
        self.freeze_extension = None
        self.capture_floor = self.restore_floor = None
        self.position_lost = False
        self.position_status = None

    @property
    def loading(self):
        with self.condition:
            return self.operation['state'] == 'working' and self.operation['action'] == 'load'

    @property
    def saving(self):
        with self.condition:
            return self._saving_id is not None or (
                self.operation['state'] == 'working' and self.operation['action'] == 'save')

    @property
    def waiting_after_save(self):
        # Let the wall monitor finish rebuilding its saved raster before
        # starting a new route. Unknown (new floor) is a valid fresh report.
        with self.condition:
            if self.saving:
                return True
            if self.operation.get('action') != 'save' or not self.active_id:
                return False
            status = self.position_status or {}
            return (status.get('state') in (None, 'unavailable') or
                    (status.get('stamp') or 0) <= self._saved_at)

    @property
    def blocked(self):
        with self.condition:
            return (self.operation['state'] == 'working' or self._saving_id is not None
                    or self.unverified or self.position_lost)

    @property
    def wall_conflict(self):
        return bool((self.position_status or {}).get('wallConflict'))

    def rows(self):
        rows = []
        for path in self.root.glob('*/meta.json'):
            if path.parent.is_symlink() or not re.fullmatch(r'[0-9a-f]{32}', path.parent.name):
                continue
            try:
                meta = json.loads(path.read_text())
                row = {k: meta[k] for k in ('id','name','savedMs','backup')}
                row['replaces'] = meta.get('replaces')
                rows.append(row)
            except (KeyError, OSError, ValueError):
                continue
        # Older dashboards stored the parent ID in the only writable field
        # (name). Resolve those revisions without renaming any graph files.
        by_id = {row['id']: row for row in rows if not row['backup']}
        replaced = set()
        for row in rows:
            parent_id = row.pop('replaces')
            if row['backup']:
                continue
            current = row
            seen = set()
            while current['name'].startswith(REVISION_PREFIX):
                if current['id'] in seen:
                    break
                seen.add(current['id'])
                ancestor = current['name'][len(REVISION_PREFIX):]
                if ancestor not in by_id:
                    break
                parent_id = parent_id or ancestor
                current = by_id[ancestor]
            else:
                row['name'] = current['name']
                if parent_id in by_id:
                    replaced.add(parent_id)
        return sorted((row for row in rows if row['id'] not in replaced),
                      key=lambda x: x['savedMs'], reverse=True)

    def status(self):
        rows = self.rows()
        with self.condition:
            operation = dict(self.operation)
            if self.search_plan and self.search_plan.current(self, operation.get('id')):
                operation['searchReady'] = True
            return {'maps': rows, 'versionedSaves': True, 'activeId': self.active_id, 'selectedId': self.selected_id, 'navigationBlocked': self.blocked or self.wall_conflict,
                    'operation': operation, 'localization': self.position_status,
                    'driftConfirmed': self.position_lost}

    def directory(self, identity):
        path = self.root / map_id(identity)
        if path.is_symlink() or not (path / 'meta.json').is_file():
            raise FileNotFoundError('Saved map unavailable')
        return path

    def preview(self, identity):
        # Localization never verifies its own newly integrated observations.
        folder = self.directory(identity)
        raw = folder / 'slam.json'
        return json.loads((raw if raw.exists() else folder / 'preview.json').read_text())

    def display_preview(self, identity):
        return json.loads((self.directory(identity) / 'preview.json').read_text())

    def reference_id(self, identity):
        # A reviewed clean revision may be pinned for this floor. Its old
        # walls remain independent even when the live graph is extended.
        # Never compare unrelated maps or use a recovery graph as a baseline.
        config = self.root / 'trusted-reference.json'
        if not config.is_file():
            return identity
        pinned = map_id(json.loads(config.read_text())['id'])
        current, seen = identity, set()
        while current and current not in seen:
            seen.add(current)
            meta = json.loads((self.directory(current) / 'meta.json').read_text())
            if meta.get('id') != current or meta.get('backup'):
                break
            if current == pinned:
                return current
            current = meta.get('replaces')
        return identity

    def reference_preview(self, identity):
        return self.preview(self.reference_id(identity))

    def extension_preview(self, identity):
        # A pinned ancestor supplies the original frame. Newer saved
        # revisions supply only independent evidence beyond its footprint.
        if self.reference_id(identity) == identity:
            return None
        directory = self.directory(identity)
        vetted = directory / 'extension.json'
        if vetted.is_file():
            return json.loads(vetted.read_text())
        return self.preview(identity)

    def operation_update(self, **fields):
        with self.condition:
            if self.operation.get('action') == 'save' and fields.get('state') in ('done','error'):
                self._saved_at = time.time()
            self.operation.update(fields)

    def begin(self, action, data):
        name, identity, seed = data.get('name'), data.get('id'), data.get('seed')
        key = data.get('scanKey')
        search = data.get('search', False)
        automatic = data.get('autoLocate', False)
        if type(automatic) is not bool or (automatic and (not key or search)):
            raise ValueError('Automatic localization requires a visible dashboard')
        if type(search) is not bool or (search and not key):
            raise ValueError('Search requires a live dashboard')
        if key is not None and (not self.sweep or action != 'load' or seed is not None or
                                not isinstance(key,str) or not re.fullmatch(r'[0-9a-f]{32}',key)):
            raise ValueError('Invalid scan request')
        if action == 'save' and identity is not None:
            map_id(identity)
            name, seed = None, None
        elif action == 'save':
            if (not isinstance(name, str) or name.strip().startswith(REVISION_PREFIX) or not 1 <= len(name.strip()) <= 64 or
                    not name.isprintable() or '/' in name or chr(92) in name):
                raise ValueError('Enter a map name of 1 to 64 printable characters')
            name = name.strip()
            identity, seed = None, None
        else:
            name = None
            self.directory(identity)
            if seed is not None and not valid_pose(seed):
                raise ValueError('Select a valid position and heading')
        with self.drive_lock, self.condition:
            if self.operation['state'] == 'working' or self._saving_id is not None:
                return 409, {'error': 'A map operation is already running'}
            reason = self.parked(action)
            if reason:
                return 409, {'error': reason}
            if action == 'save' and (self.unverified or self.position_lost or self.wall_conflict):
                return 409, {'error': 'Relocalize or reset the map before saving'}
            if action == 'save' and identity is not None:
                active = next((row for row in self.rows() if not row['backup'] and row['id'] == identity), None)
                if (not active or identity != self.active_id or identity != self.selected_id
                        or data.get('savedMs') != active['savedMs']):
                    return 409, {'error': 'Map changed · check the map and save again'}
                name = active['name']
            elif name and any(row['name'].casefold() == name.casefold() for row in self.rows()):
                return 409, {'error': 'That map name is already in use'}
            if search and (self.operation.get('state') != 'needs_seed' or
                           self.operation.get('id') != identity or not self.search_plan or
                           not self.search_plan.current(self, identity)):
                return 409, {'error': 'Search unavailable. Take a fresh scan.'}
            plan = self.search_plan if search else None
            self.search_plan = None
            options = {}
            if action == 'save' and identity and self.freeze_extension and self.reference_id(identity) != identity:
                options['extension'] = self.freeze_extension(identity,self.instance)
                if options['extension'] is None:
                    return 409, {'error':'Wait for floor verification before saving'}
            self.operation = {'state': 'working', 'action': action, 'id': identity,
                              'message': 'Saving map' if action == 'save' else 'Matching live LiDAR to the saved map'}
            if action == 'load':
                self.awaiting_restore = False
            args = (action, identity, name, seed)
            if key:
                self.sweep.request(key)
                if plan:
                    self.operation.update(search=True, message='Checking search clearance…')
                    args += (False, plan)
                else:
                    self.operation['autoScan'] = True
                    if automatic:
                        self.operation['autoLocate'] = True
                    args += (True, None, automatic)
            threading.Thread(target=self.run, args=args, kwargs=options, daemon=True).start()
            return 202, dict(self.operation)

    def bridge(self, result, instance=None):
        restore = None
        with self.condition:
            restarted = False
            if isinstance(instance, str) and re.fullmatch(r'[0-9a-f]{32}', instance) and self.instance != instance:
                restarted = self.instance is not None
                self.instance = instance
                self.position_status = None
                if self.selected_id:
                    self.active_id = None
                    self.unverified = self.awaiting_restore = True
                if restarted:
                    self._saving_id = None
                if restarted and self.request:
                    self.answer = {'ok': False, 'reason': 'ROS restarted during the map operation'}
                    self.condition.notify_all()
            if (self.instance and self.awaiting_restore and self.operation['state'] != 'working'
                    and time.monotonic() >= self.next_attempt):
                restore = self.selected_id
                self.next_attempt = time.monotonic() + 1.0
            if isinstance(result, dict) and type(result.get('ok')) is bool:
                if self._saving_id is not None and result.get('id') == self._saving_id:
                    self._saving_id = None
                    self._saved_at = time.time()
                if self.request and result.get('id') == self.request['id'] and not restarted:
                    self.answer = result
                    self.condition.notify_all()
            request = None if self.answer is not None else self.request
            if request and request['action'] == 'save':
                self._saving_id = request['id']
        if restarted and self.selected_id:
            self.map_restarted()
        if restore:
            tile, pose, scan, _ = self.snapshot()
            if tile and valid_pose(pose.get('pose')) and scan.get('id'):
                try:
                    code, _ = self.begin('load', {'id': restore})
                except FileNotFoundError:
                    self.operation_update(state='error', action='load', id=restore, message='Selected map files are missing')
                    code = 404
                if code in (202, 404):
                    self.awaiting_restore = False
        return request

    def ros(self, action, directory, pose=None):
        request = {'id': uuid.uuid4().hex, 'action': action, 'base': '/maps/library/' + directory.name + '/graph'}
        if pose is not None:
            request['pose'] = pose
        with self.condition:
            self.request, self.answer = request, None
            try:
                if not self.condition.wait_for(lambda: self.answer is not None, timeout=35):
                    raise RuntimeError('The ROS map service timed out')
                if not self.answer['ok']:
                    raise RuntimeError(str(self.answer.get('reason') or 'ROS could not process the map')[:180])
                return self.answer
            finally:
                self.request = self.answer = None

    @staticmethod
    def write_json(path, data):
        temp = path.with_suffix('.tmp')
        temp.write_text(json.dumps(data, allow_nan=False, separators=(',', ':')))
        temp.replace(path)

    def save(self, name, backup=False, replaces=None):
        tile, pose, *_ = self.snapshot()
        if not tile or not valid_pose(pose.get('pose')):
            raise RuntimeError('Wait for a current map and pose before saving')
        identity = uuid.uuid4().hex
        path = self.root / identity
        path.mkdir(parents=True, mode=0o700)
        try:
            self.ros('save', path)
            if any(not (path/f'graph.{ext}').is_file() or not (path/f'graph.{ext}').stat().st_size
                   for ext in ('posegraph', 'data')):
                raise RuntimeError('ROS did not write both pose graph files')
            tile, final, *_ = self.snapshot()
            if not tile or not nearby(pose['pose'], final.get('pose'), .04, .08):
                raise RuntimeError('The robot moved during the snapshot; park and retry')
            meta = dict(id=identity, name=name, savedMs=round(time.time()*1000), backup=backup, pose=final['pose'])
            if replaces:
                meta['replaces'] = replaces
            if self.capture_floor:
                current, edits = self.capture_floor(tile)
                if edits is not None:
                    self.write_json(path / 'slam.json', tile)
                    self.write_json(path / 'observations.json', edits)
                    tile = current
            self.write_json(path / 'preview.json', tile)
            self.write_json(path / 'meta.json', meta)
            return path, final['pose']
        except Exception:
            shutil.rmtree(path, ignore_errors=True)
            raise

    def fresh_scan(self, previous=None, after=0, timeout=2.5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self.drive_lock:
                reason = self.parked('load')
            if reason:
                raise RuntimeError(reason)
            tile, pose, scan, geometry = self.snapshot()
            stamp = scan.get('stamp') or 0
            if (scan.get('id') and scan['id'] != previous and stamp*1000 > after and
                    0 <= time.time() - stamp <= .5):
                return tile, pose, scan, geometry
            time.sleep(.08)
        raise RuntimeError('Waiting for a fresh LiDAR scan')

    def localize(self, prepared, seed, *, read_scan=None):
        from map_matching import match_scan
        read_scan = read_scan or self.fresh_scan
        _, _, scan, geometry = read_scan()
        found = match_scan(prepared, scan, geometry, seed=seed)
        if found['status'] != 'matched':
            raise NeedsSeed(found['reason'])
        if not valid_pose(found.get('pose')):
            raise RuntimeError('Scan matcher returned an invalid pose')
        candidate = [float(value) for value in found['pose']]
        _, _, check, geometry = read_scan(scan['id'])
        confirmation = match_scan(prepared, check, geometry, seed=candidate, verify=True)
        if confirmation['status'] != 'matched':
            raise NeedsSeed(confirmation['reason'])
        return candidate

    def take_parked_sweep(self):
        """Consume a local, same-boot handoff once across a service restart."""
        path = self.root / 'parked-sweep.json'
        if not path.is_file() or path.is_symlink():
            return None
        try:
            data = json.loads(path.read_text())
            if (data['id'] == self.selected_id == self.operation.get('id')
                    and data['boot'] == Path('/proc/sys/kernel/random/boot_id').read_text().strip()
                    and 0 <= time.time()-data['stamp'] <= 600 and valid_pose(data['pose'])):
                return data
        except (KeyError, OSError, ValueError, TypeError):
            return None
        finally:
            path.unlink(missing_ok=True)
        return None

    def localize_grid(self, prepared, instance, completed=None, *, viewpoint=None, corroborate=False):
        from map_alignment import align_grids, confirm_alignment, confirm_walls, ScanDisagreement
        from map_matching import prepare_map
        self.operation_update(message='Aligning live walls with the saved map…')
        deadline = time.monotonic() + 20
        tile, packet, initial, layout = self.fresh_scan(after=time.time()*1000)
        origin = packet.get('pose')
        odom = completed.odometry if completed else packet.get('odom_pose')
        if viewpoint:
            if (not completed or not completed.views or
                    not nearby(odom, viewpoint.odom, .035, math.pi) or
                    completed.end.epoch != viewpoint.epoch):
                raise NeedsSeed('No independent search view')
            odom = viewpoint.odom
        last_ms = initial['stamp']*1000
        seen = {initial['id']}

        def check(current, stamp):
            if (time.monotonic() >= deadline or self.instance != instance or
                    (completed and time.monotonic()-completed.finished > 30)):
                raise AlignmentInvalidated('Map alignment expired')
            if (not current.get('wheels_online') or
                    any(abs(stamp-(current.get(k) or 0)) > 750 for k in
                        ('pose_stamp_ms', 'pose_received_ms', 'odom_stamp_ms', 'map_odom_stamp_ms'))):
                raise AlignmentInvalidated('Waiting for current map transforms')
            if (not nearby(odom, current.get('odom_pose'), .03, .04) or
                    not nearby(origin, current.get('pose'), .04, .05)):
                raise AlignmentInvalidated('Position changed during map alignment')

        def next_frame():
            nonlocal last_ms
            _, current, scan, geometry = self.fresh_scan(after=last_ms)
            last_ms = scan['stamp']*1000
            if scan['id'] in seen:
                raise AlignmentInvalidated('Repeated LiDAR frame during map alignment')
            seen.add(scan['id'])
            check(current, last_ms)
            return scan, geometry

        check(packet, last_ms)
        if not tile:
            raise NeedsSeed('Waiting for a live map')
        handoff = self.take_parked_sweep() if completed is None else None
        if self.recovery.exists() and not handoff and not (completed and completed.views):
            raise NeedsSeed('Recovery needs a fresh independent map')
        reference_pose = handoff['pose'] if handoff else origin
        if completed and completed.views:
            from map_alignment import turn_cloud
            live = turn_cloud(completed.views, layout)
            if viewpoint:
                # Rotate only independent measured points into the new frame.
                # During recovery, the current SLAM grid may be the target itself.
                from map_alignment import rotation
                live['turn_points'] = live['turn_points'] @ rotation(completed.end.yaw-viewpoint.yaw)
        else:
            try:
                live = prepare_map(handoff['tile'] if handoff else tile)
            except ValueError as exc:
                raise NeedsSeed('Not enough live map detail') from exc
        if handoff and handoff.get('parked_scans'):
            # Only a recent same-boot, parked, independent map can cross a
            # restart. Check continuity on raw frames before matching again.
            from search_return import same_scene
            prior=handoff['parked_scans']
            if (not 0<=time.time()-handoff['stamp']<=120 or len(prior)!=3
                    or len({x['id'] for x in prior})!=3):
                raise NeedsSeed('Parked scan reference expired')
            for old in prior:
                scan,geometry=next_frame()
                if not same_scene(old,scan,geometry):
                    raise NeedsSeed('View changed during restart')
        # A full turn after a clean restart creates a second, independently
        # observed occupancy grid. It may disambiguate duplicated corridors
        # in an extended floor. Never match a graph against its own map.
        identity = self.operation.get('id')
        turn = bool(completed and completed.views)
        independent = not self.active_id and not self.recovery.exists()
        parked = handoff and handoff.get('parked_scans')
        if (not viewpoint and identity and self.selected_id == identity and
                (turn or parked or (independent and not handoff))):
            base_id = self.reference_id(identity)
            if base_id != identity:
                from floor_consensus import resolve
                try:
                    reference = prepare_map(self.preview(base_id))
                    self.operation_update(message='Checking both floor revisions…')
                    # A working graph can contain the target's old walls.
                    # In that case use only the measured turn, never the tile.
                    source = prepare_map(tile) if turn and independent else live
                    result = resolve(reference,prepared,source,reference_pose,next_frame,
                                     deadline,instance,odom)
                    check(self.snapshot()[1],time.time()*1000)
                    if corroborate and not nearby(completed.pose,result[0],.10,.08):
                        raise AlignmentInvalidated('Turn and surrounding walls disagree')
                    return result
                except AlignmentInvalidated:
                    raise
                except (NeedsSeed,ValueError) as exc:
                    print('Independent floor check inconclusive:',exc,flush=True)
        if corroborate:
            # Preserve the original panorama checks when there is no
            # stronger independent match. No second movement is requested.
            return None
        seed = align_grids(prepared, live, reference_pose, deadline)
        def surround():
            from map_alignment import confirm_surround
            evidence = confirm_surround(prepared,live,reference_pose,seed,next_frame,
                                        deadline,instance,odom)
            check(self.snapshot()[1],time.time()*1000)
            return evidence.pose,evidence
        if handoff and handoff.get('parked_scans'):
            return surround()
        if handoff:
            # Odometry can reset across restarts. A fresh, unseeded search
            # must independently agree before using the previous sweep.
            from map_alignment import wall_scan
            from map_matching import match_scan
            matches = 0
            for _ in range(3):
                scan, geometry = next_frame()
                view = wall_scan(prepared, scan, geometry, seed)
                result = match_scan(prepared, view, geometry)
                if (result['status'] == 'matched' and result['score'] >= .75 and
                        result['margin'] >= .10 and nearby(seed, result['pose'], .10, .08)):
                    matches += 1
                elif result['status'] == 'matched' and not nearby(seed, result['pose'], .15, .12):
                    raise NeedsSeed('Live position changed since the scan')
            print('Parked sweep confirmed by', matches, 'of 3 global matches', flush=True)
            if matches < 2:
                raise NeedsSeed('Fresh LiDAR could not place the parked sweep')
        self.operation_update(message='Checking aligned position with fresh LiDAR…')
        # Exclude frames captured while the map comparison was running.
        last_ms = max(last_ms, time.time()*1000)
        evidence = None
        training = []
        def full_frame():
            frame = next_frame()
            if len(training) < 6:
                training.append(frame)
            return frame
        try:
            pose = confirm_alignment(prepared, seed, full_frame)
        except ScanDisagreement as exc:
            print('Full view inconclusive, checking wall geometry:', exc, flush=True)
            self.operation_update(message='Checking distant walls against the full map…')
            from map_alignment import NoNearClutter, NarrowViewTie
            try:
                evidence = confirm_walls(prepared, live, reference_pose, seed, next_frame,
                                         deadline, instance, odom, training=training)
            except NoNearClutter:
                # Nearby clutter isn't the only reason 3-degree samples fail.
                # Retry at native resolution on fresh frames without dropping sectors.
                from map_alignment import confirm_dense, DenseMatch
                self.operation_update(message='Checking full-resolution LiDAR…')
                try:
                    pose = confirm_dense(prepared, seed, next_frame)
                except NarrowViewTie:
                    return surround()
                evidence = DenseMatch(pose, instance, list(odom), time.monotonic())
            except NarrowViewTie:
                return surround()
            else:
                pose = evidence.pose
                self.operation_update(message='Verifying the wall match…')
                self.verify_walls(prepared, evidence, round(time.time()*1000), restored=False)
        check(self.snapshot()[1], time.time()*1000)
        return pose, evidence

    def check_lease(self):
        try:
            self.sweep.check()
        except NeedsSeed as exc:
            raise AlignmentInvalidated(str(exc)) from exc

    def parked_dense(self, saved, instance, leased, *, viewpoint=None):
        from map_alignment import confirm_dense, DenseMatch
        deadline = time.monotonic()+12
        after, initial, seen = time.time()*1000, None, set()
        if viewpoint is not None:
            # A search turn has already stopped. Tie every fresh scan to its
            # measured end, not to an arbitrary first sample after alignment.
            initial = list(viewpoint.odom)
            deadline = min(deadline, viewpoint.finished + 30)
        def fresh():
            nonlocal after, initial
            if leased:
                self.check_lease()
            _, packet, scan, geometry = self.fresh_scan(after=after)
            if not scan['stamp']*1000 > after:
                raise AlignmentInvalidated('LiDAR time did not advance')
            after = scan['stamp']*1000
            odom = packet.get('odom_pose')
            if initial is None and valid_pose(odom):
                initial = list(odom)
            if (scan['id'] in seen or time.monotonic()>=deadline or self.instance!=instance
                    or not packet.get('wheels_online') or not nearby(initial,odom,.03,.04)
                    or any(abs(after-(packet.get(k) or 0))>750 for k in
                           ('odom_stamp_ms','pose_stamp_ms','pose_received_ms','map_odom_stamp_ms'))):
                raise AlignmentInvalidated('Position or timing changed during dense scan')
            seen.add(scan['id'])
            return scan, geometry
        pose = confirm_dense(saved, None, fresh)
        if leased:
            self.check_lease()
        if self.instance != instance or time.monotonic() >= deadline:
            raise AlignmentInvalidated('Parked position expired')
        return pose, DenseMatch(pose, instance, initial, time.monotonic())

    def parked_global(self, saved, instance, viewpoint):
        """Normal unseeded scan + independent fixed and global checks at the search stop."""
        from map_matching import match_scan
        after, seen = time.time()*1000, set()
        deadline = min(time.monotonic()+8, viewpoint.finished+30)
        def read(previous=None):
            nonlocal after
            self.check_lease()
            data = self.fresh_scan(previous, after)
            _, packet, scan, _ = data
            stamp = scan['stamp']*1000
            if (self.instance != instance or time.monotonic() >= deadline
                    or scan['id'] in seen or not stamp > after or not packet.get('wheels_online')
                    or not nearby(viewpoint.odom,packet.get('odom_pose'),.03,.04)
                    or any(abs(stamp-(packet.get(k) or 0))>750 for k in
                           ('odom_stamp_ms','pose_stamp_ms','pose_received_ms','map_odom_stamp_ms'))):
                raise AlignmentInvalidated('Position or timing changed during global scan')
            seen.add(scan['id'])
            after = stamp
            return data
        candidate = self.localize(saved, None, read_scan=read)
        _, _, scan, geometry = read()
        check = match_scan(saved,scan,geometry)
        self.check_lease()
        if self.instance != instance or time.monotonic() >= deadline:
            raise AlignmentInvalidated('Global scan expired')
        if (check['status'] != 'matched' or check['margin'] < .10 or
                not nearby(candidate, check['pose'], .08, .055)):
            raise NeedsSeed('Fresh scans disagree on position')
        return candidate, None

    def locate_parked(self, saved, instance):
        # Always collect a new view. Use a quick global fix if repeatable,
        # or a live independent occupancy grid before considering rotation.
        if instance and not self.active_id and not self.recovery.exists():
            try:
                self.operation_update(message='Checking full-resolution LiDAR…')
                return self.parked_dense(saved, instance, True)
            except AlignmentInvalidated:
                raise
            except NeedsSeed as exc:
                print('Parked dense match inconclusive:', exc, flush=True)
        self.operation_update(message='Checking fresh LiDAR while parked…')
        _, initial, scan, _ = self.fresh_scan(after=time.time()*1000)
        odom = initial.get('odom_pose')
        try:
            first = self.localize(saved, None)
            from map_matching import match_scan
            _, current, check, geometry = self.fresh_scan(after=time.time()*1000)
            fit = match_scan(saved, check, geometry)
            if (self.instance != instance or not current.get('wheels_online') or
                    not nearby(odom, current.get('odom_pose'), .03, .04)):
                raise AlignmentInvalidated('Position changed during map alignment')
            if (fit['status'] == 'matched' and fit['margin'] >= .10 and
                    nearby(first, fit['pose'], .08, .055)):
                return first, None
            raise NeedsSeed('Fresh scans disagree on position')
        except AlignmentInvalidated:
            raise
        except NeedsSeed:
            if self.active_id or self.recovery.exists():
                raise
            self.sweep.check()
            return self.localize_grid(saved, instance)

    def recent_saved_pose(self):
        """A same-boot save is a corroborating measurement only, never a search seed."""
        identity = self.operation.get('id')
        if self.active_id or not identity or identity != self.selected_id:
            return None
        try:
            meta = json.loads((self.directory(identity) / 'meta.json').read_text())
            age = time.time() - meta['savedMs']/1000
            if (meta['id'] == identity and not meta.get('backup') and valid_pose(meta['pose'])
                    and 0 <= age <= min(600., time.clock_gettime(time.CLOCK_BOOTTIME))
                    and nearby(self.snapshot()[1].get('odom_pose'), [0,0,0], .03, .04)):
                return list(meta['pose'])
        except (AttributeError, KeyError, OSError, TypeError, ValueError):
            pass
        return None

    def find_position(self, saved, seed, auto_scan, *, automatic=False):
        instance = self.instance
        independent = not self.active_id and not self.recovery.exists()
        # Only a visible dashboard request carrying a live scan lease may turn.
        # A retry explicitly requests a new 360. Selecting a map tries parked scans first.
        recent = self.recent_saved_pose() if not auto_scan and seed is None and instance else None
        if (not auto_scan and instance and (independent or recent) and seed is None and
                not (self.root/'parked-sweep.json').exists()):
            try:
                self.operation_update(message='Checking full-resolution LiDAR…')
                candidate, evidence = self.parked_dense(saved, instance, False)
                if recent and nearby(candidate, recent, .16, .08):
                    from map_alignment import ParkedResume
                    evidence = ParkedResume(candidate, instance, evidence.odometry,
                                            evidence.finished, recent)
                return candidate, evidence
            except AlignmentInvalidated:
                raise
            except NeedsSeed as exc:
                print('Parked dense match inconclusive:', exc, flush=True)
        if not auto_scan:
            if seed is None and not self.active_id and (self.root/'parked-sweep.json').is_file():
                return self.localize_grid(saved, instance)
            try:
                return self.localize(saved, seed), None
            except NeedsSeed:
                resume = not self.active_id and (self.root/'parked-sweep.json').is_file()
                if seed is not None or not (independent or resume) or not self.snapshot()[1].get('wheels_online'):
                    raise
                return self.localize_grid(saved, instance)
        if automatic:
            self.sweep.check()
            try:
                result = self.locate_parked(saved, instance)
            except AlignmentInvalidated:
                raise
            except NeedsSeed as exc:
                print('Parked scan inconclusive, checking turn clearance:', exc, flush=True)
            else:
                self.sweep.check()
                return result
            self.sweep.check()
            if instance != self.instance:
                raise AlignmentInvalidated('Mapping restarted during localization')
        self.operation_update(message='Checking clearance…')
        completed = None
        try:
            evidence = self.sweep.run(saved, keep_lease=True) if automatic else self.sweep.run(saved)
        except SweepUnmatched as exc:
            if not independent and not exc.views:
                raise
            completed = exc
            print('360 panorama inconclusive, trying map alignment:', exc, flush=True)
        except NeedsSeed as exc:
            self.operation_update(scanReason=str(exc))
            raise
        limit = time.monotonic()+2.5
        while self.parked('load') and time.monotonic()<limit:
            time.sleep(.08)
        if completed:
            # Let SLAM publish the last sector. The sweep has already disarmed.
            time.sleep(max(0., completed.finished + .8 - time.monotonic()))
            try:
                return self.localize_grid(saved, instance, completed)
            except AlignmentInvalidated:
                raise
            except NeedsSeed:
                if (not self.active_id and self.selected_id == self.operation.get('id') and
                        self.unverified and getattr(completed, 'end', None) and self.instance == instance):
                    from search_return import SearchPlan
                    self.operation_update(message='Looking for a clearer view…')
                    try:
                        plan = SearchPlan.propose(self, saved, completed)
                    except NeedsSeed as unavailable:
                        print('No search view:', unavailable, flush=True)
                    else:
                        if self.instance == instance and plan.current(self, self.selected_id):
                            self.search_plan = plan
                            print('Search view degrees', math.degrees(plan.delta), flush=True)
                            raise NeedsSeed('Position unverified · clearer view available')
                raise
        self.operation_update(message='Confirming 360° position…')
        self.verify_sweep(saved, evidence, round(time.time()*1000))
        # A coarse panorama can be unique but sensitive to a small correction
        # on graph load. Freeze a full and distant solution before the load,
        # so the actual restored transform can be checked on both revisions.
        identity = self.operation.get('id')
        if (instance and identity and identity == self.selected_id and
                isinstance(getattr(evidence,'views',None),tuple) and evidence.views and
                self.reference_id(identity) != identity):
            time.sleep(max(0., evidence.finished + .8 - time.monotonic()))
            try:
                verified = self.localize_grid(saved, instance, evidence, corroborate=True)
            except AlignmentInvalidated:
                raise
            except NeedsSeed as exc:
                print('Turn cross-check unavailable:',exc,flush=True)
            else:
                if verified is not None:
                    return verified
        return evidence.pose, evidence

    def verify_sweep(self, prepared, evidence, after, restored=False):
        from map_matching import sweep_support
        # This reference belongs only to this load. Require three distinct,
        # consecutive scans after disarm, and again after the ROS graph changes.
        last = evidence.final_scan['id']
        latest_stamp = after
        hits = 0
        deadline = time.monotonic() + (10 if restored else 3)
        detail = 'waiting for current transforms'
        while time.monotonic() < deadline:
            tile, packet, scan, geometry = self.fresh_scan(last, latest_stamp)
            last = scan['id']
            latest_stamp = scan['stamp'] * 1000
            if time.monotonic() - evidence.finished > 30:
                raise NeedsSeed('360° result expired')
            if (not tile or not packet.get('wheels_online') or
                    (packet.get('odom_stamp_ms') or 0) <= after or
                    (restored and min(packet.get(k) or 0 for k in
                       ('pose_stamp_ms','pose_received_ms','map_odom_stamp_ms')) <= after)):
                hits = 0
                continue
            if not nearby(evidence.odometry, packet.get('odom_pose'), .03, .04):
                raise NeedsSeed('Position changed after the 360° scan')
            position = packet.get('pose') if restored else evidence.pose
            if not nearby(evidence.pose, position, .10, .09):
                hits = 0
                detail = 'restored transform disagrees with the turn'
                continue
            ok, detail = sweep_support(prepared, evidence, scan, geometry, position)
            hits = hits + 1 if ok else 0
            if hits >= 3:
                print('360 verified', 'after load' if restored else 'before load', detail, flush=True)
                return
        print('360 verification failed', detail, flush=True)
        raise NeedsSeed('Fresh LiDAR could not confirm the 360° position')

    def verify_walls(self, prepared, evidence, after, restored):
        from map_alignment import check_wall_pose, wall_scan, structural_view
        from map_matching import match_scan
        seen = set()
        last_ms = after
        scores = []
        deadline = time.monotonic() + (10 if restored else 3)
        detail = 'waiting for current transforms'
        while time.monotonic() < deadline:
            tile, current, scan, geometry = self.fresh_scan(after=last_ms)
            last_ms = scan['stamp']*1000
            if (self.instance != evidence.instance or time.monotonic()-evidence.finished > 30
                    or scan['id'] in seen):
                raise AlignmentInvalidated('Wall evidence expired or mapping restarted')
            seen.add(scan['id'])
            if (not tile or not current.get('wheels_online') or
                    any((current.get(k) or 0) <= after or abs(last_ms-current[k]) > 750
                        for k in ('odom_stamp_ms','pose_stamp_ms','map_odom_stamp_ms','pose_received_ms'))):
                scores.clear()
                continue
            if not nearby(evidence.odometry, current.get('odom_pose'), .03, .04):
                raise AlignmentInvalidated('Robot moved after map alignment')
            pose = current.get('pose') if restored else evidence.pose
            if not nearby(evidence.pose, pose, .10, .09) or not check_wall_pose(prepared, evidence.points, pose):
                detail = 'restored transform disagrees with surrounding walls'
                scores.clear()
                continue
            try:
                view = structural_view(scan, geometry, evidence.excluded)
                view = wall_scan(prepared, view, geometry, pose, dense=bool(evidence.excluded))
            except NeedsSeed as exc:
                detail = str(exc)
                scores.clear()
                continue
            check = match_scan(prepared, view, geometry, seed=pose, verify=True)
            if check['status'] != 'matched':
                detail = 'fresh wall fit %.3f' % check['score']
                scores.clear()
                continue
            scores.append(check['score'])
            if len(scores) >= (6 if restored else 3):
                print('Distant walls verified', 'after load' if restored else 'before load',
                      len(scores), 'scans, min score', min(scores), 'pose', pose, flush=True)
                return
        print('Wall verification failed', 'after' if restored else 'before', 'load',
              detail, 'last pose', current.get('pose'), 'candidate', evidence.pose, flush=True)
        if detail == 'waiting for current transforms':
            raise AlignmentInvalidated('Waiting for current map transforms')
        raise NeedsSeed('Wall verification failed · ' + detail)

    @staticmethod
    def current_walls(grid, scan, geometry, position):
        # The independent, trusted reference supplies the global match and
        # dense checks. Also corroborate the pose in the extended floor, where
        # a duplicated wall can lower the global margin or occlude a ray.
        from wall_check import wall_check
        from map_alignment import rotation
        import numpy as np
        ox,oy,yaw = grid['origin']
        xy = (np.asarray(position[:2])-[ox,oy]) @ rotation(-yaw)
        x,y = np.floor(xy/grid['res']).astype(int)
        h,w = grid['free'].shape
        return (0 <= x < w and 0 <= y < h and grid['free'][y,x]
                and wall_check(grid, scan, geometry, position)['state']=='agree')

    def reference_fix(self, reference, current, instance):
        candidate, evidence = self.parked_dense(reference, instance, False)
        after = time.time()*1000
        for _ in range(3):
            _, packet, scan, geometry = self.fresh_scan(after=after)
            after = scan['stamp']*1000
            if (self.instance!=instance or not packet.get('wheels_online') or
                    not nearby(evidence.odometry,packet.get('odom_pose'),.03,.04)):
                raise AlignmentInvalidated('Position changed during floor comparison')
            if not self.current_walls(current,scan,geometry,candidate):
                raise NeedsSeed('Saved floor disagrees with the verified reference')
        return candidate,evidence

    def restore(self, path, prepared, candidate, sweep_match=None, *, active_grid=None):
        from map_matching import match_scan
        from map_alignment import WallMatch, DenseMatch, dense_restore_support, SurroundMatch, check_wall_pose
        from map_alignment import ParkedResume, parked_resume_support
        from floor_consensus import FloorMatch
        consensus = isinstance(sweep_match, FloorMatch)
        resume = isinstance(sweep_match, ParkedResume)
        surround = isinstance(sweep_match, SurroundMatch)
        dense_only = isinstance(sweep_match, DenseMatch)
        with self.drive_lock:
            reason = self.parked('load')
            if reason:
                raise RuntimeError(reason)
        before = self.snapshot()[1].get('odom_pose')
        instance = self.instance
        self.wall_restore = isinstance(sweep_match, WallMatch)
        try:
            if self.wall_restore:
                # Give the ROS sensor publisher a full scan interval to switch
                # to the same distance band used to confirm the parked pose.
                time.sleep(.3)
                with self.drive_lock:
                    reason = self.parked('load')
                    if reason:
                        raise RuntimeError(reason)
            # Parse before asking ROS to replace the graph. Install the
            # corresponding evidence in the same epoch switch, even on rollback.
            install = self.restore_floor(path) if self.restore_floor else self.invalidate
            self.ros('load', path, candidate)
            install()
            after = round(time.time()*1000)
            if self.wall_restore:
                self.verify_walls(prepared, sweep_match, after, restored=True)
                return
        finally:
            self.wall_restore = False
        if sweep_match is not None and not dense_only:
            self.verify_sweep(prepared, sweep_match, after, restored=True)
            return
        last, last_ms = None, after
        matches = global_checks = 0
        resume_globals, resume_checks = 0, []
        high_res = []
        supported = []
        best_streak = best_support = 0
        anchor_streak = 0
        seen = set()
        # A load acknowledgement precedes the first optimized transform.
        # Large graphs can still publish the old frame during that solve.
        # Wait once for a synchronized view near the requested pose, then
        # start the verification window. Never renew it on a later gap.
        reported = None
        awaiting_frame = True
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            tile, pose, scan, geometry = self.fresh_scan(last, last_ms)
            now = time.monotonic()
            if now >= deadline:
                break
            last, last_ms = scan['id'], scan['stamp']*1000
            if last in seen or self.instance != instance:
                raise AlignmentInvalidated('Mapping restarted or LiDAR frame repeated')
            seen.add(last)
            reported = pose.get('pose')
            if (before is not None and pose.get('wheels_online') and
                    not nearby(before, pose.get('odom_pose'), .03, .04)):
                raise AlignmentInvalidated('Robot moved during map restoration')
            times = [pose.get(k) or 0 for k in ('pose_stamp_ms', 'pose_received_ms', 'map_odom_stamp_ms', 'odom_stamp_ms')]
            if (not tile or not pose.get('wheels_online') or min(times) <= after or
                    any(abs(last_ms-t)>750 for t in times) or not nearby(candidate, reported, .35, .35)):
                matches = global_checks = resume_globals = 0
                supported.clear()
                resume_checks.clear()
                high_res.clear()
                anchor_streak = 0
                continue
            if awaiting_frame:
                awaiting_frame = False
                deadline = now + 10
            if consensus:
                # Verify the actual ROS result and the frozen candidate with
                # six additional consecutive raw scans from after graph load.
                if (time.monotonic()-sweep_match.finished > 30 or
                        not nearby(sweep_match.odometry,pose.get('odom_pose'),.03,.04)):
                    raise AlignmentInvalidated('Surrounding wall evidence expired')
                anchored = sweep_match.corroborates(prepared,scan,geometry,candidate)
                anchor_streak = anchor_streak + 1 if anchored else 0
                if anchored and sweep_match.verify_transform(prepared,scan,geometry,reported):
                    if supported and not nearby(supported[0],reported,.01,.01):
                        supported.clear()
                    supported.append(list(reported))
                    if len(supported)>=6:
                        print('Verified ROS pose in both revisions',reported,flush=True)
                        return
                else:
                    supported.clear()
                continue
            if active_grid is not None:
                # A trusted older map may resolve a duplicate corridor. Its
                # coordinates must still agree with the actual graph we loaded.
                if not self.current_walls(active_grid,scan,geometry,reported):
                    global_checks = 0
                    high_res.clear()
                    supported.clear()
                    continue
            # A restored graph can snap to its last optimized node. For a recent
            # parked save, independently verify that node AND the actual ROS
            # transform. Never substitute the saved coordinates for the live pose.
            if resume and nearby(sweep_match.saved_pose, reported, .04, .05):
                anchor = sweep_match.saved_pose
                if (time.monotonic()-sweep_match.finished > 30 or
                        not nearby(sweep_match.odometry, pose.get('odom_pose'), .03, .04)):
                    raise AlignmentInvalidated('Parked restore evidence expired')
                matches = global_checks = 0
                high_res.clear()
                supported.clear()
                if resume_globals < 2:
                    fit = match_scan(prepared, scan, geometry, degrees_per_bin=.5)
                    if (fit['status'] != 'matched' or fit['rays'] < 60 or fit['margin'] < .10 or
                            not nearby(fit['pose'], candidate, .10, .08) or
                            not nearby(fit['pose'], reported, .14, .08)):
                        raise NeedsSeed('Fresh global scan disagrees with parked restore')
                    resume_globals += 1
                elif (parked_resume_support(prepared, scan, geometry, anchor, reported)
                      and dense_restore_support(prepared, scan, geometry, candidate, candidate)):
                    if resume_checks and not nearby(resume_checks[0], reported, .01, .01):
                        resume_checks.clear()
                    resume_checks.append(list(reported))
                    if len(resume_checks) >= 6:
                        print('Parked restore verified by 2 global and 6 three-pose checks,',
                              'reported', reported, 'saved', anchor, 'candidate', candidate, flush=True)
                        return
                else:
                    resume_checks.clear()
                continue
            resume_globals = 0
            resume_checks.clear()
            result = match_scan(prepared, scan, geometry, seed=reported, verify=True)
            matches = matches+1 if result['status'] == 'matched' else 0
            if matches >= 2 and not dense_only:
                return
            # A coarse ray near an edge can dominate a 3-degree sector.
            # Check the full measured resolution at the *actual* ROS transform,
            # after two distinct, unseeded scans agree with both poses.
            if before is None or not nearby(candidate, reported, .10, .08):
                global_checks = 0
                high_res.clear()
                supported.clear()
                continue
            if surround:
                if (self.instance != sweep_match.instance or time.monotonic()-sweep_match.finished>30 or
                        not nearby(sweep_match.odometry,pose.get('odom_pose'),.03,.04)):
                    raise AlignmentInvalidated('Surrounding map verification expired')
                if not (check_wall_pose(prepared,sweep_match.points,reported) and
                        check_wall_pose(prepared,sweep_match.far,reported)):
                    global_checks=0
                    high_res.clear()
                    supported.clear()
                    continue
            if global_checks < 2:
                if surround:
                    fit=match_scan(prepared,scan,geometry,degrees_per_bin=.5,include_peak=True)
                    if (fit['rays']<60 or fit['score']<.60 or
                            not nearby(fit.get('peak'),candidate,.14,.08) or
                            not nearby(fit.get('peak'),reported,.14,.08)):
                        raise NeedsSeed('Live view disagrees with surrounding walls after load')
                    global_checks+=1
                    continue
                fit = match_scan(prepared, scan, geometry, degrees_per_bin=.5 if dense_only else 3)
                if dense_only and (fit['rays'] < 60 or fit['status'] == 'ambiguous'):
                    global_checks = 0
                    continue
                if fit['status'] == 'matched':
                    if not (nearby(fit['pose'], candidate, .10, .08) and
                            nearby(fit['pose'], reported, .10, .08)):
                        raise NeedsSeed('Restored transform disagrees with live scans')
                    if fit['margin'] >= .10:
                        global_checks += 1
                continue
            dense = match_scan(prepared, scan, geometry, seed=reported, verify=True, degrees_per_bin=.5)
            if dense['status'] == 'matched' and dense['rays'] >= 60:
                high_res.append(dense['score'])
                best_streak = max(best_streak, len(high_res))
            else:
                high_res.clear()
            if len(high_res) >= 6:
                print('Restored pose verified by 2 global and 6 dense checks, min',
                      min(high_res), 'reported', reported, 'candidate', candidate, flush=True)
                return
            # A graph load can move the scan-matched transform a few cm.
            # Require a separate, uninterrupted six-frame verification at
            # both positions. Never mix partial passes from the two methods.
            if (dense_only and dense['rays'] >= 60 and
                    dense_restore_support(prepared, scan, geometry, candidate, reported)):
                if supported and not nearby(supported[0], reported, .01, .01):
                    supported.clear()
                supported.append(list(reported))
                best_support = max(best_support, len(supported))
                if len(supported) >= 6:
                    print('Restored pose verified by 2 global and 6 paired wall checks,',
                          'reported', reported, 'candidate', candidate, flush=True)
                    return
            else:
                supported.clear()
        print('Restored pose timeout, globals', global_checks, 'best dense', best_streak,
              'best paired', best_support, 'reported', reported, 'candidate', candidate, flush=True)
        if awaiting_frame:
            raise RuntimeError('Timed out waiting for the restored map and position')
        if consensus and anchor_streak >= 6 and nearby(candidate, reported, .10, .08):
            raise FloorRestoreMismatch('Saved walls agree but the restored position is unverified')
        raise RuntimeError('Restored pose could not be verified with fresh LiDAR and map transforms')

    def retry_parked_floor(self, target, current, evidence):
        # Do not align the newly loaded graph against itself. This is the same
        # unseeded, raw-scan path as a stationary load on the pinned reference.
        # Keep the original rollback graph until the second load is verified.
        self.operation_update(message='Rechecking position while parked…')
        def check():
            _, packet, _, _ = self.fresh_scan(after=time.time()*1000)
            if (self.instance != evidence.instance or self.selected_id != target.name or
                    not packet.get('wheels_online') or
                    not nearby(evidence.odometry, packet.get('odom_pose'), .03, .04) or
                    not nearby(evidence.pose, packet.get('pose'), .10, .08)):
                raise AlignmentInvalidated('Position changed during stationary retry')
            return packet['pose']
        check()
        candidate, dense = self.reference_fix(evidence.reference, current, evidence.instance)
        reported = check()
        if (not nearby(candidate, evidence.pose, .10, .08) or
                not nearby(candidate, reported, .10, .08) or
                not nearby(evidence.odometry, dense.odometry, .03, .04)):
            raise NeedsSeed('Independent scans disagree on the saved position')
        print('Retrying stationary restore from independent LiDAR', candidate, flush=True)
        self.restore(target, evidence.reference, candidate, sweep_match=dense, active_grid=current)

    def run(self, action, identity, name, seed, auto_scan=False, search=None, automatic=False, *, correction=None, extension=None):
        try:
            if action == 'save':
                path, _ = self.save(name, replaces=identity)
                try:
                    if extension is not None:
                        from adaptive_floor import vetted_preview
                        self.write_json(path/'extension.json',
                                        vetted_preview(self.preview(path.name), *extension))
                    with self.condition:
                        if self.unverified or (identity and self.active_id != identity):
                            raise RuntimeError('Map changed during save')
                        self.write_json(self.selection, {'id': path.name})
                        self.selected_id = self.active_id = path.name
                        self.position_status = None
                except Exception:
                    shutil.rmtree(path, ignore_errors=True)
                    raise
                self.operation_update(id=path.name, state='done', message='Map saved')
                return
            from map_matching import prepare_map
            target = self.directory(identity)
            saved = prepare_map(self.preview(identity))
            active_grid = reference_match = None
            if (correction is None and not search and not auto_scan and seed is None and self.instance
                    and not self.active_id and identity==self.selected_id and not self.recovery.exists()
                    and not (self.root/'parked-sweep.json').exists()):
                reference = self.reference_id(identity)
                if reference != identity:
                    trusted = prepare_map(self.preview(reference))
                    try:
                        reference_match = self.reference_fix(trusted,saved,self.instance)
                        active_grid, saved = saved, trusted
                    except AlignmentInvalidated:
                        raise
                    except NeedsSeed as exc:
                        print('Trusted reference inconclusive:', exc, flush=True)
            if reference_match:
                candidate, sweep_match = reference_match
            elif correction is not None:
                # Internal evidence is never a public seed or a motion lease.
                instance, expected, odom = correction
                if (self.instance != instance or not self.position_lost or self.unverified
                        or self.active_id != identity or self.selected_id != identity
                        or self.recovery.exists() or auto_scan or search or automatic):
                    raise AlignmentInvalidated('Reference changed before correction')
                reference = self.reference_id(identity)
                if reference != identity:
                    active_grid, saved = saved, prepare_map(self.preview(reference))
                    candidate, sweep_match = self.reference_fix(saved,active_grid,instance)
                else:
                    candidate, sweep_match = self.parked_dense(saved, instance, False)
                if (not nearby(odom,sweep_match.odometry,.03,.04)
                        or not nearby(candidate,expected,.10,.08)):
                    raise AlignmentInvalidated('Parked scans disagree with the live estimate')
            elif not search:
                try:
                    candidate, sweep_match = self.find_position(saved, seed, auto_scan, automatic=automatic)
                except AlignmentInvalidated:
                    raise
                except NeedsSeed:
                    if not automatic or not self.search_plan:
                        raise
                    # Only the just-completed turn may supply a search plan.
                    # No background retries or new leases on timeout or Stop.
                    search, self.search_plan = self.search_plan, None
                    self.sweep.check()
                    self.operation_update(search=True, message='Checking search clearance…')
            if search:
                candidate, sweep_match, outbound = search.locate(self, saved)
            elif self.sweep and auto_scan:
                if automatic:
                    self.sweep.check()
                self.sweep.cancel()
            previous_id = self.active_id
            previously_unverified = self.unverified
            if self.recovery.exists():
                # After an interrupted load the live graph may already be wrong.
                # Keep the last verified backup until this recovery succeeds.
                prior = json.loads(self.recovery.read_text())
                backup, old_pose = self.directory(prior['id']), prior['pose']
            else:
                self.operation_update(message='Saving the current map before replacement')
                name = 'Recovery ' + time.strftime('%Y-%m-%d %H-%M-%S')
                backup, old_pose = self.save(name, backup=True)
                self.write_json(self.recovery, {'id': backup.name, 'pose': old_pose})
                self.unverified = True
            # Verify that saving the backup did not invalidate the parked pose.
            from map_alignment import WallMatch, DenseMatch
            if isinstance(sweep_match, (WallMatch,DenseMatch)):
                _, parked, _, _ = self.fresh_scan(after=time.time()*1000)
                if (self.instance != sweep_match.instance or not parked.get('wheels_online') or
                        time.monotonic()-sweep_match.finished > 30 or
                        not nearby(sweep_match.odometry, parked.get('odom_pose'), .03, .04)):
                    raise AlignmentInvalidated('Position changed before map load')
            if search:
                self.sweep.check()
                search.verify_parked(self, outbound)
            try:
                self.operation_update(message='Verifying saved map…')
                if active_grid is None:
                    try:
                        self.restore(target, saved, candidate, sweep_match=sweep_match)
                    except FloorRestoreMismatch:
                        if search or correction is not None or seed is not None or previous_id is not None:
                            raise
                        self.retry_parked_floor(target, saved, sweep_match)
                else:
                    self.restore(target, saved, candidate, sweep_match=sweep_match,active_grid=active_grid)
            except Exception as error:
                self.operation_update(message='Restoring the previous map')
                try:
                    previous = prepare_map(self.preview(backup.name))
                    restored_pose = self.localize(previous, old_pose)
                    self.restore(backup, previous, restored_pose)
                except Exception as rollback_error:
                    raise RuntimeError(f'{error}. Recovery needs localization: {rollback_error}') from rollback_error
                self.recovery.unlink()
                self.active_id, self.unverified = previous_id, previously_unverified
                raise RuntimeError(f'{error}. The previous map was restored and verified') from error
            if search:
                from map_alignment import WallMatch
                # Keep the confirmed wall band through the return. Only the
                # SLAM input is filtered. Clearance always uses every raw hit.
                self.wall_restore = isinstance(sweep_match, WallMatch)
                try:
                    search.return_to_start(self, saved, candidate, outbound)
                finally:
                    self.wall_restore = False
            self.write_json(self.selection, {'id': identity})
            self.recovery.unlink()
            self.selected_id = self.active_id = identity
            with self.condition:
                self.unverified = self.awaiting_restore = self.position_lost = False
                self.position_status = None
                self.operation_update(state='done', message='Map loaded and position verified')
            if correction is not None:
                print('Live localization: map corrected and verified', identity, flush=True)
        except Exception as error:
            state = 'needs_seed' if isinstance(error, NeedsSeed) else 'error'
            message = str(error)
            print('Map operation ended', action, state, message, flush=True)
            if auto_scan or search:
                try:
                    self.sweep.cancel()
                except RuntimeError as stop_error:
                    state = 'error'
                    if str(stop_error) not in message:
                        message = f'{stop_error} Scan interrupted: {message}'
            self.operation_update(state=state, message=message[:220])
        finally:
            with self.condition:
                self.condition.notify_all()

    def reset_done(self):
        with self.condition:
            self.search_plan = None
            self.recovery.unlink(missing_ok=True)
            self.selection.unlink(missing_ok=True)
            self.selected_id, self.awaiting_restore = None, False
            self.active_id, self.unverified = None, False
            self.position_lost, self.position_status = False, None
            self.operation = {'state': 'idle', 'action': None, 'id': None, 'message': ''}


def import_graph(root, name, graph, tile_file, pose_file, select):
    from map_matching import prepare_map
    if not 1 <= len(name.strip()) <= 64 or not name.isprintable() or '/' in name or chr(92) in name:
        raise ValueError('Invalid map name')
    tile = json.loads(tile_file.read_text())
    tile = {k: tile[k] for k in ('width', 'height', 'origin', 'resolution', 'png')}
    prepare_map(tile)
    pose = json.loads(pose_file.read_text())['pose']
    if not valid_pose(pose):
        raise ValueError('Invalid saved pose')
    library = MapLibrary(root, None, None, None, None)
    if any(row['name'].casefold() == name.strip().casefold() for row in library.rows()):
        raise ValueError('Map name is already in the library')
    identity = uuid.uuid4().hex
    dest = root / identity
    dest.mkdir(mode=0o700, parents=True)
    try:
        for ext in ('data', 'posegraph'):
            source = Path(str(graph) + '.' + ext)
            if not source.is_file() or not source.stat().st_size:
                raise ValueError('The complete serialized graph is required')
            shutil.copyfile(source, dest / ('graph.' + ext))
        library.write_json(dest / 'preview.json', tile)
        library.write_json(dest / 'meta.json', {'id': identity, 'name': name.strip(), 'pose': pose,
                            'backup': False, 'savedMs': round(time.time()*1000)})
        if select:
            library.write_json(library.selection, {'id': identity})
    except Exception:
        shutil.rmtree(dest, ignore_errors=True)
        raise
    return identity


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Import an existing SLAM Toolbox pose graph and matching occupancy grid')
    parser.add_argument('action', choices=('import',))
    parser.add_argument('--root', type=Path, default=Path.home()/'demobot-maps'/'library')
    parser.add_argument('--name', required=True)
    parser.add_argument('--graph', required=True, type=Path, help='Graph filename without .posegraph or .data')
    parser.add_argument('--tile', required=True, type=Path)
    parser.add_argument('--pose', required=True, type=Path)
    parser.add_argument('--select', action='store_true', help='Verify and restore this map on dashboard startup')
    args = parser.parse_args()
    print(import_graph(args.root, args.name, args.graph, args.tile, args.pose, args.select))
