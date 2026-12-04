"""Exercise the voice lease and command paths without a microphone, ROS, or motors."""
import json
from pathlib import Path
import subprocess
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

from voice_service import VoiceService


class VoiceTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.drive = {'online': True, 'armed': True, 'level': 1, 'driver': None, 'estop': False, 'fault': 0}
        self.motor = Mock(side_effect=lambda path: (200, dict(self.drive)) if path == '/status' else self.fail(path))
        self.routes = Mock(proc=None)
        self.routes.start.return_value = (200, {})
        self.map_state = [7, False]
        self.send = Mock(side_effect=AssertionError('Unexpected motor command'))
        self.voice = VoiceService(Path('.'), threading.RLock(), self.routes, self.motor, Mock(), self.send,
                                  lambda: tuple(self.map_state), clock=lambda: self.now)
        listener_patch = patch.object(self.voice, 'listen')
        self.listener = listener_patch.start()
        self.addCleanup(listener_patch.stop)
        wiggle_patch = patch.object(self.voice, 'make_wiggle')
        self.wiggle = wiggle_patch.start()
        self.addCleanup(wiggle_patch.stop)
        self.wiggle.return_value.run.return_value = 'Heard · wake wiggle complete'
        self.key = {'id': 'thisclient01', 'draftId': '1234567890abcdef'}
        self.auth = {**self.key, 'pin': 'secret', 'level': 1, 'driveAuthorized': True}
        self.draft = {**self.auth, 'goals': [[1.0, 2.0]], 'first': 0, 'loopToStart': True,
                      'startPose': [0, 0, 0], 'mapTicket': 7}

    def enroll(self, data=None, confirm=True):
        self.voice.armed(self.key['id'], self.auth['pin'])
        code, result = self.voice.enable(data or self.draft)
        self.assertEqual(code, 200, result)
        self.refresh = {**self.key, 'lease': result['lease']}
        if confirm:
            self.assertEqual(self.voice.refresh(self.refresh)[0], 200)
        return self.voice.session

    def event(self, s, kind, **fields):
        self.voice.handle(s, {'event': kind, 'monotonic_ms': self.now * 1000, **fields})

    def spoken_start(self, s):
        self.event(s, 'wake')
        self.event(s, 'command', command='go_to_waypoint')

    def test_listen_without_arm_or_goals(self):
        self.drive['armed'] = False
        code, status = self.voice.enable(self.key)
        self.assertEqual(code, 200)
        self.voice.refresh({**self.key, 'lease': status['lease']})
        s = self.voice.session
        self.event(s, 'ready')
        self.event(s, 'levels', left_dbfs=-12.4, right_dbfs=-28.2)
        self.event(s, 'heard', text='hey bot box')
        self.spoken_start(s)
        self.assertFalse(self.voice.status()['routeSelected'])
        self.assertEqual(self.voice.status()['levels'], [-12.4, -28.2])
        self.assertEqual(self.voice.status()['phrase'], 'hey bot box')
        self.motor.assert_not_called()
        self.routes.start.assert_not_called()
        self.wiggle.assert_not_called()

    def test_guarded_arm_requires_idle_route_stationary_wheels_and_same_owner(self):
        state = {**self.drive, 'armed': False, 'rpm': [0, 0], 'rpm_stamp_ms': round(time.time()*1000)}
        owner = self.key['id']
        def blocker(updates=None, last_motion=(0, 0, 0)):
            return self.voice.arm_blocker(owner, {**state, **(updates or {})}, last_motion)
        self.assertTrue(self.voice.status()['supportsVoiceArm'])
        self.assertFalse(blocker())
        for updates in ({'rpm': [1, 0]}, {'level': 2}, {'rpm_stamp_ms': state['rpm_stamp_ms']-800},
                        {'driver': 'gamepad'}, {'armed': True}, {'web_arm_session': 'existing'}):
            self.assertTrue(blocker(updates), updates)
        self.assertTrue(blocker(last_motion=(self.now, .3, 0)))
        self.routes.proc = object()
        self.assertTrue(blocker())
        self.routes.proc = None
        self.voice.armed('otherowner01', 'other')
        self.assertTrue(blocker())
        self.voice.armed(owner, 'sim-pin')
        self.assertFalse(blocker({'armed': True, 'driver': 'web:' + owner}))
        self.voice.enable({**self.key, 'id': 'otherowner02'})
        self.assertTrue(blocker())
        self.motor.assert_not_called()
        self.send.assert_not_called()

    def test_armed_exact_selection_consumed_once(self):
        s = self.enroll()
        self.event(s, 'command', command='go_to_waypoint')
        self.routes.start.assert_not_called()
        self.event(s, 'wake')
        self.routes.start.assert_not_called()
        self.event(s, 'command', command='go_to_waypoint')
        self.spoken_start(s)
        self.routes.start.assert_called_once()
        self.assertEqual(self.routes.start.call_args.args[0]['goals'], [[1.0, 2.0]])
        self.assertTrue(self.voice.status()['enabled'])
        self.assertFalse(self.voice.status()['driveAuthorized'])
        self.assertFalse(self.voice.status()['routeSelected'])
        text = json.dumps(self.voice.status())
        for secret in ('secret', self.refresh['lease'], self.key['id'], self.key['draftId']):
            self.assertNotIn(secret, text)

    def test_draft_edit_out_of_order_cancel_and_late_callbacks(self):
        self.voice.disable(self.key)
        self.assertEqual(self.voice.enable(self.key)[0], 409)
        self.key['draftId'] = '1234567890abcdee'
        s = self.enroll({**self.draft, **self.key})
        self.voice.disable(self.key)
        self.spoken_start(s)
        self.assertEqual(self.voice.refresh(self.refresh)[0], 409)
        self.routes.start.assert_not_called()

    def test_expiry_or_unconfirmed_first_wake_cannot_move(self):
        s = self.enroll(confirm=False)
        self.event(s, 'wake')
        self.voice.refresh(self.refresh)
        self.event(s, 'command', command='go_to_waypoint')
        self.routes.start.assert_not_called()
        self.now += 1.9
        self.spoken_start(s)
        self.assertEqual(self.voice.refresh(self.refresh)[0], 409)
        self.routes.start.assert_not_called()

    def test_wrong_arm_pin_owner_or_map_is_rejected(self):
        self.assertEqual(self.voice.enable(self.draft)[0], 409)
        self.voice.armed(self.key['id'], 'secret')
        self.assertEqual(self.voice.enable({**self.draft, 'draftId': '1111111111111111', 'pin': 'wrong'})[0], 409)
        self.drive['driver'] = 'gamepad'
        self.assertEqual(self.voice.enable({**self.draft, 'draftId': '2222222222222222'})[0], 409)
        self.drive['driver'] = None
        self.map_state[0] = 8
        self.assertEqual(self.voice.enable({**self.draft, 'draftId': '3333333333333333'})[0], 409)

    def test_disarm_stop_cancel_change_and_reset_revoke(self):
        for case in ('stop', 'change', 'disarm', 'map'):
            with self.subTest(case=case):
                self.key['draftId'] = ('0' * 15) + str(['stop', 'change', 'disarm', 'map'].index(case))
                s = self.enroll({**self.draft, **self.key})
                self.event(s, 'wake')
                if case == 'disarm':
                    self.voice.watch({**self.drive, 'armed': False})
                elif case == 'map':
                    self.map_state[0] += 1
                elif case == 'stop':
                    self.voice.cancel('Drive stopped', forget_arm=True)
                else:
                    self.voice.disable(self.key)
                self.event(s, 'command', command='go_to_waypoint')
                self.routes.start.assert_not_called()
                self.voice.cancel('Done')
                self.map_state[0] = 7

    def test_long_lived_monitor_fails_closed_on_stale_audio(self):
        s = self.enroll()
        for _ in range(90):
            self.now += .5
            self.assertEqual(self.voice.refresh(self.refresh)[0], 200)
        self.voice.handle(s, {'event': 'wake', 'monotonic_ms': (self.now-2) * 1000})
        self.event(s, 'command', command='go_to_waypoint')
        self.wiggle.assert_not_called()
        self.routes.start.assert_not_called()

    def test_wiggle_can_listen_without_route_and_cancel_command(self):
        s = self.enroll(self.auth)
        self.event(s, 'wake')
        self.wiggle.return_value.run.assert_called_once()
        self.event(s, 'command', command='cancel')
        self.event(s, 'command', command='go_to_waypoint')
        self.routes.start.assert_not_called()

    def test_worker_event_latency_and_five_second_command_window(self):
        s = self.enroll()
        self.voice.handle(s, {'event':'wake', 'monotonic_ms': self.now*1000-1501})
        self.wiggle.assert_not_called()
        self.voice.handle(s, {'event':'wake', 'monotonic_ms': self.now*1000-1500})
        self.wiggle.assert_called_once()
        self.event(s, 'wake')
        for _ in range(10):
            self.now += .5
            self.voice.refresh(self.refresh)
        self.event(s, 'command', command='go_to_waypoint')
        self.routes.start.assert_not_called()
        self.event(s, 'wake')
        for _ in range(9):
            self.now += .5
            self.voice.refresh(self.refresh)
        self.now += .499
        self.event(s, 'command', command='go_to_waypoint')
        self.routes.start.assert_called_once()

    def test_real_worker_process_shutdown(self):
        line = json.dumps({'event':'ready'})
        script = f'import time; print({line!r}, flush=True); time.sleep(5)'
        proc = subprocess.Popen([sys.executable, '-c', script], stdout=subprocess.PIPE, text=True, start_new_session=True)
        self.addCleanup(lambda: proc.kill() if proc.poll() is None else None)
        svc = VoiceService(Path('.'), threading.RLock(), self.routes, self.motor, Mock(), self.send,
                           lambda: (0, False), launch=lambda: proc)
        self.addCleanup(lambda: svc.cancel('Test cleanup'))
        self.assertEqual(svc.enable(self.key)[0], 200)
        deadline = time.monotonic()+1.5
        while svc.status()['state'] == 'starting' and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(svc.status()['state'], 'listening')
        self.assertEqual(svc.disable(self.key)[0], 200)
        self.assertIsNotNone(proc.wait(timeout=1.5))


if __name__ == '__main__':
    unittest.main()
