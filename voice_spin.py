"""One in-place voice turn using the already authorized dashboard drive."""
import math
import threading
import time

from map_library import NeedsSeed, valid_pose
from map_sweep import CLEARANCE, vet
from voice_wiggle import check_inputs, mapped_turn_clear


class VoiceSpin:
    def __init__(self, lock, status, inputs, send, report, level):
        self.lock, self.status, self.inputs = lock, status, inputs
        self.send, self.report, self.level = send, report, level
        self.cancelled = threading.Event()
        self.moving = False
        self.stop_error = False
        self.degrees = None
        self.requested = time.monotonic()
        self.requested_ms = time.time()*1000

    def _zero(self):
        if self.moving:
            self.moving = False
            try:
                code, reply = self.send(0)
                self.stop_error = code != 200 or (reply.get('armed') and not reply.get('mine'))
            except Exception:
                self.stop_error = True

    def cancel(self):
        with self.lock:
            self.cancelled.set()
            self._zero()

    def run(self):
        try:
            reason = self._turn()
        except NeedsSeed as error:
            reason = 'Turn stopped · ' + str(error).removeprefix('Scan paused. ')
        finally:
            with self.lock:
                self._zero()
        if self.stop_error:
            return 'Stop unconfirmed. Check the physical E-stop.'
        if self.degrees is not None:
            print('Voice turn measured', round(self.degrees, 1), 'degrees:', reason, flush=True)
        return reason

    def _turn(self):
        origin = checked_id = center = braking = None
        peak = 0.
        while not self.cancelled.is_set():
            with self.lock:
                if self.cancelled.is_set():
                    break
                motor = self.status()
                if not motor:
                    raise NeedsSeed('Drive authorization changed')
                data, (tile_id, tile), layout, gyro = self.inputs()
                data = dict(data, drive=motor)
                now, wall = time.monotonic(), time.time()
                if now-self.requested > 24:
                    raise NeedsSeed('Turn timed out')
                vet(data, gyro, layout, now, wall, level=self.level)
                problem = check_inputs(data, layout, False)
                if problem:
                    raise NeedsSeed(problem)
                mapping = data['mapping']
                pose, odom = mapping['pose'], mapping['odom_pose']
                if (not valid_pose(pose) or not valid_pose(odom) or not tile or tile_id != mapping['id']
                        or not 0 <= wall-(mapping.get('wheel_stamp_ms') or 0)/1000 <= .9):
                    raise NeedsSeed('Waiting for map and wheel feedback')
                rpm = motor['rpm']
                if len(rpm) != 2 or not all(math.isfinite(r) and abs(r)<=9 for r in rpm) or abs(sum(rpm)) > 2:
                    raise NeedsSeed('Unexpected wheel speed')
                if origin is None:
                    if now-self.requested > 1.1:
                        raise NeedsSeed('Park BotBox first')
                    # Wait for the preceding wake wiggle to settle at zero.
                    if (rpm == [0,0] and abs(gyro['rate']) < .03 and gyro['stamp'] > self.requested
                            and min(motor['rpm_stamp_ms'],mapping['wheel_stamp_ms']) > self.requested_ms):
                        origin = gyro['yaw']
                        epoch = gyro['epoch']
                        base, previous_pose = list(odom), list(pose)
                        start_pose = list(pose)
                        first = progress = now
                        first_scan = data['lidar']['id']
                if origin is not None:
                    turn = gyro['yaw']-origin
                    self.degrees = math.degrees(turn)
                    # Measure one revolution in the continuous gyro frame.
                    # Wheel odometry tracks translation. SLAM can revise its
                    # map transform while the axle stays in the same place.
                    travel = math.dist(base[:2], odom[:2])
                    heading_error = abs(math.remainder(odom[2]-base[2]-turn, math.tau))
                    map_step = math.dist(previous_pose[:2], pose[:2])
                    previous_pose = list(pose)
                    if epoch != gyro['epoch']:
                        raise NeedsSeed('Gyro restarted')
                    if turn < -.04 or turn < peak-.035:
                        raise NeedsSeed('Turn reversed')
                    if turn > math.tau+.08:
                        raise NeedsSeed('Turn exceeded 360°')
                    if abs(gyro['rate']) > .58:
                        raise NeedsSeed(f"Turn too fast ({math.degrees(gyro['rate']):.1f}°/s)")
                    if abs(turn-peak) > .15:
                        raise NeedsSeed(f'Gyro angle jumped {math.degrees(turn-peak):.1f}°')
                    if travel > .04:
                        raise NeedsSeed(f'Wheels moved off center by {travel*100:.1f} cm')
                    if heading_error > .14:
                        raise NeedsSeed(f'Heading readings differ by {math.degrees(heading_error):.1f}°')
                    # A SLAM correction changes map coordinates without
                    # changing integrated yaw. Bound both a single step and
                    # cumulative displacement, then cover BOTH centers.
                    shift = math.dist(start_pose[:2], pose[:2])
                    if max(map_step,shift) > .12:
                        raise NeedsSeed(f'Map position jumped {max(map_step,shift)*100:.1f} cm')
                    if map_step > .04:
                        if travel > .02 or heading_error > .08 or abs(sum(rpm)) > 1:
                            raise NeedsSeed('Map correction with uncertain wheel motion')
                        print('Voice turn: rechecking map step cm',round(map_step*100,1),
                              'wheel displacement cm',round(travel*100,2),flush=True)
                    if not self.moving and braking is None:
                        if (rpm != [0,0] or abs(gyro['rate']) >= .03 or abs(turn) > .015
                                or now-self.requested > 1.25):
                            raise NeedsSeed('Robot moved before spin')
                    if center is None or checked_id != tile_id or math.dist(center[:2], pose[:2]) > .01:
                        center = list(pose)
                        radius = max(math.hypot(*p) for p in layout['footprint']) + CLEARANCE
                        # Enclose the full sweep at the original and corrected
                        # centers, including the existing wheel-travel margin.
                        midpoint = [(a+b)/2 for a,b in zip(start_pose[:2],center[:2])] + [center[2]]
                        if not mapped_turn_clear(tile, midpoint, radius + .04 + shift/2):
                            raise NeedsSeed('Turning space not clear on map')
                        checked_id = tile_id
                    if turn-peak >= .015:
                        peak, progress = turn, now
                    remaining = math.tau-turn
                    if braking is not None or remaining <= .014:
                        if braking is None:
                            self._zero()
                            braking = wall
                        if self.stop_error:
                            raise NeedsSeed('Stop unconfirmed')
                        if (rpm == [0,0] and abs(gyro['rate']) < .025
                                and min(motor['rpm_stamp_ms'], mapping['wheel_stamp_ms']) > braking*1000):
                            return '360° turn complete' if abs(remaining) < .05 else 'Check final angle'
                        if wall-braking > 1.5:
                            raise NeedsSeed('Wheels did not settle')
                    elif now-first >= .12 and (self.moving or first_scan != data['lidar']['id']):
                        if now-progress > .85:
                            raise NeedsSeed('Turn stalled')
                        if time.monotonic()-gyro['stamp'] >= .15:
                            raise NeedsSeed('Gyro delayed')
                        # With 20/40 RPM levels and 0.6 gain this requests 8 RPM
                        # per wheel, tapering to 3 near the end. Never translate.
                        speed = .25 if remaining < .14 else 2/3
                        self.moving = True
                        code, reply = self.send(-speed/(self.level+1))
                        if (code != 200 or not reply.get('mine') or not reply.get('armed')
                                or reply.get('estop') or reply.get('fault')):
                            raise NeedsSeed('Drive interrupted')
                    self.report(f'Turning · {max(0,round(math.degrees(turn)))}° / 360°')
            self.cancelled.wait(.05)
        return 'Turn cancelled'
