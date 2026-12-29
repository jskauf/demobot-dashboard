"""Offline timing and fault regressions. All bus and drive operations are mocked."""
from itertools import product
import unittest
from unittest.mock import MagicMock, Mock, patch
from sonar_schedule import MAX_AGE, SonarSchedule

DRIVE = dict(online=True, armed=True, fault=0, estop=False, rpm=[-2, -2])
LIVE = dict(state='live', meters=.45)
FAR = dict(state='out_of_range', meters=None, limit='far', raw_um=4600000)


def simulate(directions, duration=.131):
    s = SonarSchedule()
    log = []
    now = 10.
    for linear in directions:
        def read(c):
            nonlocal now
            log.append(c)
            s.complete(c, now, now+duration, FAR if c == 3 else LIVE)
            now += duration
        for channel in s.sweep():
            read(channel)
        state = dict(DRIVE, rpm=[linear*2, linear*2])
        channel = s.extra_channel(now, (now, linear, 0), state, set(), .374)
        if channel is not None:
            read(channel)
    return log


class Timing(unittest.TestCase):
    def test_reverse_both_rears_and_preserve_baseline_elsewhere(self):
        self.assertEqual(simulate([0, 0]), [0, 3, 1, 4, 2]*2)
        self.assertEqual(simulate([-1]*4), [0, 3, 1, 4, 2, 3, 0, 4, 1, 3, 2, 4]*2)
        self.assertEqual(simulate([-1]*4, .16), [0, 3, 1, 4, 2]*4)

    def test_forward_priority_and_transitions(self):
        self.assertEqual(simulate([1, 1]), [0, 3, 1, 4, 2, 1]*2)
        self.assertEqual(simulate([1], .16), [0, 3, 1, 4, 2])
        for directions in product((0, 1, -1), repeat=5):
            trace = simulate(directions, .078)
            for i in range(len(trace)-5):
                self.assertEqual(set(trace[i:i+6]), set(range(5)))
            for a, b in zip(trace, trace[1:]):
                self.assertNotEqual(a, b)

    def test_forward_requires_requested_and_measured_advancement(self):
        s, now = SonarSchedule(), 10.
        for c in s.sweep():
            s.complete(c, now, now+.078, LIVE)
            now += .078
        forward = dict(DRIVE, rpm=[10, 14])
        def priority(v=.4, w=.3, track=.374, status=forward, blocked=(), age=0.):
            return s.extra_channel(now, (now-age, v, w), status, blocked, track)
        self.assertEqual(priority(), 1)
        for rpm in ([0, 0], [0, 3], [-1, 4], [3, -1], [float('nan'), 4], [4], None):
            self.assertIsNone(priority(status=dict(forward, rpm=rpm)))
        for args in (dict(w=3.), dict(w=-3.), dict(v=0.), dict(track=None),
                     dict(blocked={4}), dict(age=.501), dict(age=-.01),
                     dict(status=dict(forward, estop=True))):
            self.assertIsNone(priority(**args))
        s.finished[2] = now-.06  # Six budgeted slots would leave it stale.
        self.assertIsNone(priority())

    def test_all_direction_changes_over_eight_sweeps(self):
        for directions in product((0, -1), repeat=8):
            trace = simulate(directions)
            for i in range(len(trace) - 5):
                self.assertEqual(set(trace[i:i+6]), set(range(5)))
            for a, b in zip(trace, trace[1:]):
                self.assertNotEqual(a, b)
                self.assertFalse(a >= 3 and b >= 3)
                self.assertFalse(1 in (a,b) and max(a,b) < 3)

    def test_no_extra_on_delay_or_fault(self):
        for bad in (LIVE, {'state':'unavailable'}, {'state':'no_echo'}, {'state':'out_of_range','limit':'near'}):
            s, now = SonarSchedule(), 1.
            for c in s.sweep():
                s.complete(c, now, now+.13, bad if c == 0 else LIVE)
                now += .13
            self.assertEqual(s.extra_channel(now, (now,-1,0), DRIVE, set()), 3 if bad is LIVE else None)
            for motion, state, blocked in [
                ((now-.501,-1,0), DRIVE, set()), ((now,-1,.1), DRIVE, set()),
                ((now,-1,0), dict(DRIVE, armed=False), set()),
                ((now,-1,0), dict(DRIVE, online=False), set()),
                ((now,-1,0), dict(DRIVE, rpm=[2,2]), set()),
                ((now,-1,0), dict(DRIVE, fault=1), set()),
                ((now,-1,0), dict(DRIVE, estop=True), set()),
                ((now,-1,0), DRIVE, {3}), ((now,-1,0), None, set())]:
                self.assertFalse(s.extra_channel(now, motion, state, blocked))
            self.assertFalse(s.extra_channel(now+.06, (now,-1,0), DRIVE, set()))


class Bus(unittest.TestCase):
    def setUp(self):
        import dashboard
        self.d = dashboard

    def test_stale_becomes_unavailable(self):
        with patch.object(self.d, 'samples', {}), patch.object(self.d.time, 'monotonic', return_value=100.) as t:
            self.d.record('ultrasonic_2', LIVE)
            self.assertEqual(self.d.telemetry()['ultrasonic']['2']['state'], 'live')
            t.return_value += MAX_AGE+.001
            self.assertEqual(self.d.telemetry()['ultrasonic']['2'], dict(id=0, state='unavailable', meters=None))

    def test_serial_wait_and_busy_mux(self):
        bus = Mock()
        bus.read_byte.side_effect = [8, 0, 0, 8, 8]
        with patch.object(self.d, 'stop_event') as event, patch.object(self.d, 'i2c_msg') as msg:
            event.wait.return_value = False
            msg.read.return_value = (4600000).to_bytes(3, 'big')
            self.assertEqual(self.d.read_range(bus, 3), FAR)
            self.assertEqual([c.args[0] for c in event.wait.call_args_list], [.060,.006,.006])
            bus.write_byte.assert_called_once_with(0x70,8)
            bus.read_byte.side_effect = [8, 0]
            with patch.object(self.d.time, 'monotonic', side_effect=[10.,10.321]):
                with self.assertRaises(OSError):
                    self.d.read_range(bus, 3)

    def test_cancel_bus_change_and_late_ready(self):
        bus = Mock()
        with patch.object(self.d, 'stop_event') as event, patch.object(self.d, 'i2c_msg') as msg:
            event.wait.side_effect = [False, True]
            bus.read_byte.side_effect = [8, 0]
            self.assertIsNone(self.d.read_range(bus, 3))
            msg.read.assert_not_called()
            event.wait.side_effect = None
            event.wait.return_value = False
            bus.read_byte.side_effect = [8, 8]
            with patch.object(self.d.time, 'monotonic', side_effect=[10., 10.321]):
                with self.assertRaises(OSError):
                    self.d.read_range(bus, 3)
            msg.read.assert_not_called()
            bus.read_byte.side_effect = [8, 8, 4]
            msg.read.return_value = (750000).to_bytes(3, 'big')
            with self.assertRaises(OSError):
                self.d.read_range(bus, 3)

    def test_confirmation_bus_fault_keeps_close_echo(self):
        close = dict(state='live', meters=.10)
        with patch.object(self.d, 'sonar_stops', set()), patch.object(self.d, 'stop_approach') as stop, patch.object(self.d, 'read_range', side_effect=OSError):
            self.assertEqual(self.d.check_sonar_stop(Mock(), 1, close), close)
            stop.assert_called_once()
            self.assertEqual(self.d.sonar_stops, {1})

    def test_close_confirmation_and_latch(self):
        close = dict(state='live', meters=.09)
        bus = Mock()
        with patch.object(self.d, 'sonar_stops', set()), patch.object(self.d, 'stop_approach') as stop, \
                patch.object(self.d, 'read_range', return_value={'state':'no_echo'}) as read:
            self.d.check_sonar_stop(bus,3,close)
            read.assert_called_once_with(bus,3)
            stop.assert_called_once()
            for state in ('no_echo','unavailable','out_of_range'):
                self.d.check_sonar_stop(bus,3,dict(state=state,meters=None))
                self.assertEqual(self.d.sonar_stops,{3})
            self.d.check_sonar_stop(bus,3,LIVE)
            self.assertFalse(self.d.sonar_stops)

    def test_collection_loop_extra_then_i2c_error(self):
        clock, seen, bus, event = [10.], [], MagicMock(), Mock()
        event.is_set.side_effect = lambda: len(seen) >= 7
        def read(_, channel):
            seen.append(channel)
            if len(seen) == 7:
                raise OSError('test')
            clock[0] += .13
            self.d.last_web_motion = (clock[0], -.25, 0.)
            return LIVE
        with patch.multiple(self.d, SMBus=Mock(return_value=bus), stop_event=event, samples={},
                            last_web_motion=(0.,0.,0.), read_range=read, sonar_stops=set()), \
                patch.object(self.d.time, 'monotonic', side_effect=lambda:clock[0]), \
                patch.object(self.d, 'sample', return_value=(1, DRIVE)), patch.object(self.d.fcntl, 'flock'):
            self.d.measure_ranges()
            self.assertEqual(seen, [0,3,1,4,2,3,0])
            self.assertEqual(self.d.samples['ultrasonic_0'][2], dict(state='unavailable', reason='i2c', meters=None))
            event.wait.assert_called_once_with(.12)
            bus.__enter__.return_value.write_byte.assert_called_once_with(0x70,0)
