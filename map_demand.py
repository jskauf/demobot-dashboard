"""Bound full-floor rasterization. Scan matching, TF and local edits stay live."""
import math


def frontier_ahead(grid, pose, direction):
    """Probe a narrow swept corridor for sustained unknowns or a grid edge.

    Coordinates are in the map frame. ROS cells are signed int8. This is
    solely a scheduling hint and never supplies a drive clearance.
    """
    x, y, heading = pose
    resolution, yaw, ox, oy, width, height, cells = grid
    c, s = math.cos(yaw), math.sin(yaw)
    gx = (c*(x-ox) + s*(y-oy))/resolution
    gy = (c*(y-oy) - s*(x-ox))/resolution
    dx = direction*math.cos(heading-yaw)/resolution
    dy = direction*math.sin(heading-yaw)/resolution
    # At most 36 cell reads, independent of the floor's area. A few isolated
    # pinholes between beams do not justify another full rebuild.
    for sideways in (0, -.15, .15):
        unknown = 0
        for i in range(1, 13):
            ahead = i*.125
            ix = math.floor(gx + dx*ahead - dy*sideways)
            iy = math.floor(gy + dy*ahead + dx*sideways)
            if not (0 <= ix < width and 0 <= iy < height):
                return True
            value = cells[iy*width+ix]
            if value >= 66:
                break
            unknown = unknown+1 if value < 0 else 0
            if unknown >= 3:
                return True
    return False


class MapDemand:
    # Two identical acknowledged grids establish a stable reference. After
    # resubscribing always wait for a new grid, even if it has the same stamp.
    def __init__(self):
        self.epoch = self.signature = None
        self.identical = False
        self.parked_since = self.sleep_since = None
        self.refresh = False
        self.moving = self.requested = False
        self.still_since = None
        self.next_probe = self.next_request = -math.inf

    def accepted(self, epoch, signature):
        self.identical = self.epoch == epoch and signature == self.signature and signature is not None
        self.epoch, self.signature = epoch, signature
        self.requested = False

    @staticmethod
    def active_motion(wheels, gyro, now):
        """Return the signed wheel sum, zero for a turn, or None if at rest/unavailable."""
        try:
            if not (wheels and wheels['online'] and wheels['armed'] is True and
                    -.001 <= now - wheels['rpm_mono_ms']/1000 <= .7):
                return None
            rpm = wheels['rpm']
            odom = wheels.get('odom_rpm', rpm)
            if not all(len(pair) == 2 and all(math.isfinite(r) for r in pair)
                       for pair in (rpm, odom)):
                return None
            if any(rpm) or any(odom):
                return sum(rpm if any(rpm) else odom)
            if gyro and -.001 <= now - gyro['stamp'] <= .18 and abs(gyro['rate']) >= math.radians(1):
                return 0
        except (KeyError, TypeError, ValueError, OverflowError):
            pass
        return None

    @staticmethod
    def stationary(wheels, gyro, now):
        try:
            return bool(wheels and gyro and wheels['online'] and wheels['armed'] is False
                        and wheels['rpm'] == [0,0] and wheels.get('odom_rpm',[0,0]) == [0,0]
                        and -.001 <= now - wheels['rpm_mono_ms']/1000 <= .7
                        and -.001 <= now - gyro['stamp'] <= .18
                        and abs(gyro['rate']) < math.radians(1))
        except (KeyError, TypeError, ValueError, OverflowError):
            return False

    def needed(self, now, epoch, wheels, gyro, healthy, *, frontier=None):
        # Never suppress the first map, reset/load/save, or bridge recovery.
        if not healthy or self.epoch != epoch:
            self.moving = self.requested = False
            self.still_since = self.parked_since = self.sleep_since = None
            self.refresh = self.identical = False
            self.next_request = -math.inf
            return True
        motion = self.active_motion(wheels, gyro, now)
        if motion is not None:
            self.moving = True
            self.still_since = self.parked_since = self.sleep_since = None
            self.identical = False
            # Keep the last acknowledged floor while moving. The independent
            # scan workers keep observing walls, obstacles and clear beams.
            # A frontier can require a larger base or new explored cells.
            if (motion and self.refresh and not self.requested and frontier is not None
                    and now >= max(self.next_probe, self.next_request)):
                self.next_probe = now + .5
                if frontier(1 if motion > 0 else -1):
                    self.requested = True
                    self.refresh = False
                    self.next_request = now + 12
            return self.requested
        if self.moving:
            # Bridge brief zero-RPM transitions between steering commands.
            # A disarm or sustained stop should always catch the floor up,
            # even if no new graph notification was received.
            if self.still_since is None:
                self.still_since = now
            if wheels and wheels.get('armed') is True and now-self.still_since < .75:
                return self.requested
            self.moving = False
            self.refresh = True
        if (self.refresh
                or not self.stationary(wheels, gyro, now)):
            self.parked_since = self.sleep_since = None
            self.refresh = self.identical = False
            return True
        if self.parked_since is None:
            self.parked_since = now
        if self.sleep_since is not None and now - self.sleep_since >= 12:
            # Repair a missed change notification. Never expire the base map.
            self.sleep_since = None
            self.identical = False
            return True
        if not self.identical or now - self.parked_since < 2:
            return True
        if self.sleep_since is None:
            self.sleep_since = now
        return False
