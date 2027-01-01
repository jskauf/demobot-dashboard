"""Accept only internally verified observations, never client positioning requests."""
from collections import deque
import math
import threading
import time

from drift_review import project, fresh_frame, residual_conflict
from map_library import nearby, valid_pose


class PositionGuard:
    def __init__(self, library, ticket, suspend_autonomy, stop):
        self.lib, self.ticket, self.suspend, self.stop = library, ticket, suspend_autonomy, stop
        self.last_key = self.first_bad = self.worker = None
        self.samples = 0
        self.failed_key = None
        self.stable = deque(maxlen=12)

    def context(self):
        lib = self.lib
        with lib.condition:
            ticket = self.ticket()
            if (ticket is None or self.stop.is_set() or lib.unverified or lib.awaiting_restore
                    or lib.operation['state']=='working' or not lib.instance
                    or not lib.active_id or lib.active_id != lib.selected_id):
                return None
            return lib.instance, lib.active_id, ticket

    def report(self, key, observation):
        # The sampler never takes the drive lock or waits for the ROS service.
        lib = self.lib
        with lib.condition:
            if not key or key != self.context():
                return
            if self.last_key != key:
                self.last_key, self.first_bad = key, None
                self.samples = 0
                self.stable.clear()
            stamp = observation.get('stamp')
            if stamp is not None:
                self.samples += 1
            if observation['drift'] and observation['state']=='disagree':
                if self.first_bad is None:
                    self.first_bad = time.monotonic()
                    print('Live localization: checking persistent wall disagreement', key[1], flush=True)
            elif not observation['drift']:
                self.first_bad = None
            # Never begin recovery from uncertainty alone. Only continue a
            # confirmed drift episode observed in this same map session.
            conflict = observation['state']=='disagree' or (
                self.first_bad is not None and residual_conflict(observation))
            status = {k: observation.get(k) for k in ('state','drift','support','known','hits','median','rays','stamp','scan_id',
                     'source','extensionKnown','extensionSupport','newWallCells',
                     'raw_state','occluded','visible_support','visible_known','visible_sectors',
                     'visible_state','matching_sectors')}
            status.update(samples=self.samples, ambiguous=bool(self.first_bad is not None
                          and time.monotonic()-self.first_bad>=6 and conflict))
            # DriftReview already requires four independent disagreements
            # and clears only on six matches. Do not wait another six seconds
            # for the ambiguity label before braking an active waypoint.
            status['wallConflict'] = bool(status['drift'] or status['ambiguous'])
            # Relative voice moves use the already verified map frame. A
            # parked sequence can corroborate it even when a partial view
            # lacks the wall coverage for a fresh global fix.
            if (not lib.position_status or not stamp or observation['drift'] or
                    observation['state'] not in ('agree','uncertain') or
                    (observation.get('known') or 0)<60 or (observation.get('sectors') or 0)<3 or
                    (observation.get('support') or 0)<.55 or
                    not 0 <= observation.get('median',math.inf) <= .10 or
                    not all(valid_pose(observation.get(k)) for k in ('pose','odom'))):
                self.stable.clear()
            else:
                if self.stable and (not 0 < stamp-self.stable[-1]['stamp'] <= .45 or
                        observation['scan_id']<=self.stable[-1]['scan_id'] or
                        any(not nearby(self.stable[0][k],observation[k],.025,.035) for k in ('pose','odom'))):
                    self.stable.clear()
                if self.stable and self.stable[-1].get('source') != observation.get('source'):
                    self.stable.clear()
                self.stable.append(observation)
                while self.stable and stamp-self.stable[0]['stamp']>1.4:
                    self.stable.popleft()
            status['stationarySupport'] = len(self.stable)>=5 and .6<=stamp-self.stable[0]['stamp']<=1.4
            if observation.get('frameVote'):
                status['frameVote'] = observation['frameVote']
            if observation.get('frameProof') and not status['drift']:
                status['frameProof'] = dict(observation['frameProof'], key=key)
            if observation.get('alignment'):
                status['alignment'] = dict(observation['alignment'], instance=key[0], map=key[1], ticket=key[2])
            lib.position_status = status
            if (observation.get('confirmed') is not True or not observation['drift']
                    or not conflict or self.failed_key == key
                    or (self.worker and self.worker.is_alive())
                    or not stamp or not -.02 <= time.time()-stamp <= .35
                    or not all(valid_pose(observation.get(k)) for k in ('proposal','pose','odom'))
                    or nearby(observation['proposal'],observation['pose'],.18,.12)
                    or not .60 <= observation.get('heldout',0) <= 1.):
                return
            self.worker = threading.Thread(target=self._recover, args=(key,observation),
                                           name='parked-localization', daemon=True)
            self.worker.start()

    def _current(self, observation):
        tile, packet, scan, geometry = self.lib.snapshot()
        live = fresh_frame(packet,scan,geometry,time.time()) if tile else None
        if (not live or live.stamp < observation['stamp'] or
                live.stamp-observation['stamp']>3. or
                not nearby(observation['odom'],live.odom,.35,.65) or
                not nearby(project(observation['pose'],observation['odom'],live.odom),live.pose,.12,.08)):
            return None
        return project(observation['proposal'],observation['odom'],live.odom), live.odom

    def _recover(self, key, observation):
        lib = self.lib
        with lib.drive_lock:
            with lib.condition:
                if (self.context()!=key or self._current(observation) is None
                        or time.time()-observation['stamp']>.55):
                    return
                lib.position_lost = True
            # Only an active autonomous controller is stopped here. Never
            # issue an arm, turn, forward command, or resume an old route.
            self.suspend()
        print('Live localization: confirmed drift, waiting for stationary verification',
              round(math.dist(observation['pose'][:2],observation['proposal'][:2]),3),flush=True)
        deadline = time.monotonic()+3.
        while time.monotonic()<deadline and not self.stop.wait(.10):
            with lib.drive_lock, lib.condition:
                if self.context()!=key or not lib.position_lost:
                    return
                if lib.parked('load'):
                    continue
                estimate = self._current(observation)
                if not estimate:
                    return
                # Reserve exactly one load for this evidence. Keep the block
                # on an inconclusive restore until explicit re-localization.
                self.failed_key = key
                lib.search_plan = None
                lib.operation = dict(state='working',action='load',id=key[1],continuous=True,
                                     message='Verifying correction while parked…')
                break
        else:
            return
        lib.run('load',key[1],None,None,correction=(key[0],*estimate))
