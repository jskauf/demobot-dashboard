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


class NeedsSeed(Exception):
    pass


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

    @property
    def loading(self):
        with self.condition:
            return self.operation['state'] == 'working' and self.operation['action'] == 'load'

    @property
    def blocked(self):
        return self.loading or self.unverified

    def rows(self):
        rows = []
        for path in self.root.glob('*/meta.json'):
            if path.parent.is_symlink() or not re.fullmatch(r'[0-9a-f]{32}', path.parent.name):
                continue
            try:
                meta = json.loads(path.read_text())
                rows.append({k: meta[k] for k in ('id','name','savedMs','backup')})
            except (KeyError, OSError, ValueError):
                continue
        return sorted(rows, key=lambda x: x['savedMs'], reverse=True)

    def status(self):
        rows = self.rows()
        with self.condition:
            return {'maps': rows, 'activeId': self.active_id, 'selectedId': self.selected_id, 'navigationBlocked': self.blocked,
                    'operation': dict(self.operation)}

    def directory(self, identity):
        path = self.root / map_id(identity)
        if path.is_symlink() or not (path / 'meta.json').is_file():
            raise FileNotFoundError('Saved map unavailable')
        return path

    def preview(self, identity):
        return json.loads((self.directory(identity) / 'preview.json').read_text())

    def operation_update(self, **fields):
        with self.condition:
            self.operation.update(fields)

    def begin(self, action, data):
        name, identity, seed = data.get('name'), data.get('id'), data.get('seed')
        if action == 'save':
            if (not isinstance(name, str) or not 1 <= len(name.strip()) <= 64 or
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
            if self.operation['state'] == 'working':
                return 409, {'error': 'A map operation is already running'}
            reason = self.parked(action)
            if reason:
                return 409, {'error': reason}
            if action == 'save' and self.unverified:
                return 409, {'error': 'Relocalize or reset the map before saving'}
            if name and any(row['name'].casefold() == name.casefold() for row in self.rows()):
                return 409, {'error': 'That map name is already in use'}
            self.operation = {'state': 'working', 'action': action, 'id': identity,
                              'message': 'Saving map' if action == 'save' else 'Matching live LiDAR to the saved map'}
            if action == 'load':
                self.awaiting_restore = False
            threading.Thread(target=self.run, args=(action, identity, name, seed), daemon=True).start()
            return 202, dict(self.operation)

    def bridge(self, result, instance=None):
        restore = None
        with self.condition:
            restarted = False
            if isinstance(instance, str) and re.fullmatch(r'[0-9a-f]{32}', instance) and self.instance != instance:
                restarted = self.instance is not None
                self.instance = instance
                if self.selected_id:
                    self.active_id = None
                    self.unverified = self.awaiting_restore = True
                if restarted and self.request:
                    self.answer = {'ok': False, 'reason': 'ROS restarted during the map operation'}
                    self.condition.notify_all()
            if (self.instance and self.awaiting_restore and self.operation['state'] != 'working'
                    and time.monotonic() >= self.next_attempt):
                restore = self.selected_id
                self.next_attempt = time.monotonic() + 1.0
            if (self.request and isinstance(result, dict) and result.get('id') == self.request['id']
                    and type(result.get('ok')) is bool):
                self.answer = result
                self.condition.notify_all()
            request = None if self.answer is not None else self.request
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

    def save(self, name, backup=False):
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

    def localize(self, prepared, seed):
        from map_matching import match_scan
        _, _, scan, geometry = self.fresh_scan()
        found = match_scan(prepared, scan, geometry, seed=seed)
        if found['status'] != 'matched':
            raise NeedsSeed(found['reason'])
        if not valid_pose(found.get('pose')):
            raise RuntimeError('Scan matcher returned an invalid pose')
        candidate = [float(value) for value in found['pose']]
        _, _, check, geometry = self.fresh_scan(scan['id'])
        confirmation = match_scan(prepared, check, geometry, seed=candidate, verify=True)
        if confirmation['status'] != 'matched':
            raise NeedsSeed(confirmation['reason'])
        return candidate

    def restore(self, path, prepared, candidate):
        from map_matching import match_scan
        with self.drive_lock:
            reason = self.parked('load')
            if reason:
                raise RuntimeError(reason)
        self.ros('load', path, candidate)
        self.invalidate()
        after = round(time.time()*1000)
        last = None
        matches = 0
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            tile, pose, scan, geometry = self.fresh_scan(last, after)
            last = scan['id']
            reported = pose.get('pose')
            if (not tile or not nearby(candidate, reported, .35, .35) or
                    min(pose.get(k) or 0 for k in ('pose_stamp_ms', 'pose_received_ms', 'map_odom_stamp_ms')) <= after):
                matches = 0
                continue
            result = match_scan(prepared, scan, geometry, seed=reported, verify=True)
            matches = matches+1 if result['status'] == 'matched' else 0
            if matches >= 2:
                return
        raise RuntimeError('Restored pose could not be verified with fresh LiDAR and map transforms')

    def run(self, action, identity, name, seed):
        try:
            if action == 'save':
                path, _ = self.save(name)
                self.write_json(self.selection, {'id': path.name})
                self.selected_id = self.active_id = path.name
                self.operation_update(id=path.name, state='done', message='Map saved')
                return
            from map_matching import prepare_map
            target = self.directory(identity)
            saved = prepare_map(self.preview(identity))
            candidate = self.localize(saved, seed)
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
            try:
                self.operation_update(message='Restoring graph and verifying live LiDAR')
                self.restore(target, saved, candidate)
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
            self.write_json(self.selection, {'id': identity})
            self.recovery.unlink()
            self.selected_id = self.active_id = identity
            self.unverified = self.awaiting_restore = False
            self.operation_update(state='done', message='Map loaded and position verified')
        except NeedsSeed as error:
            self.operation_update(state='needs_seed', message=str(error)[:220])
        except Exception as error:
            self.operation_update(state='error', message=str(error)[:220])
        finally:
            with self.condition:
                self.condition.notify_all()

    def reset_done(self):
        with self.condition:
            self.recovery.unlink(missing_ok=True)
            self.selection.unlink(missing_ok=True)
            self.selected_id, self.awaiting_restore = None, False
            self.active_id, self.unverified = None, False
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
