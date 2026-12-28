"""Suspend only repeated full-floor rasterization. The scan and TF streams stay live."""
import math


class MapDemand:
    # Two identical acknowledged grids establish a stable reference. After
    # resubscribing always wait for a new grid, even if it has the same stamp.
    def __init__(self):
        self.epoch = self.signature = None
        self.identical = False
        self.parked_since = self.sleep_since = None
        self.refresh = False

    def accepted(self, epoch, signature):
        self.identical = self.epoch == epoch and signature == self.signature and signature is not None
        self.epoch, self.signature = epoch, signature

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

    def needed(self, now, epoch, wheels, gyro, healthy):
        if (not healthy or self.epoch != epoch or self.refresh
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
