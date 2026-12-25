"""Offline tests of the voice service through the route subprocess boundary."""
import io
import json
import math
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import Mock, patch

from map_library import NeedsSeed
from route_service import RouteService, validate_start
from voice_service import VoiceService


class VoiceMovement(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.routes = RouteService(Path('.'), self.lock)
        self.routes.monitor = self.routes.reap_stopped = Mock()
        proc = patch('route_service.subprocess.Popen')
        self.spawn = proc.start()
        self.addCleanup(proc.stop)
        self.proc = self.spawn.return_value
        self.proc.stdin = io.StringIO()
        self.now = 100.
        self.ms = round(time.time()*1000)
        self.drive = dict(online=True, armed=True, driver=None, level=0, estop=False, fault=0,
                          web_arm_session='arm-epoch', rpm=[0, 0], rpm_stamp_ms=self.ms)
        self.motor = Mock(side_effect=lambda path, *args: (200, {**self.drive, **({'mine': False} if args else {})}))
        self.ticket = (7, False)
        self.mapping = dict(id=2, reset=dict(ticket=7, pending=False), pose=[1., 2., math.pi/2],
                            pose_stamp_ms=self.ms, pose_received_ms=self.ms, wheels_online=True)
        self.data = dict(mapping=self.mapping, ros={'online': True}, lidar={'id': 3, 'stamp': self.ms/1000})
        self.inputs = Mock(return_value=(self.data, (2, {'png': 'placeholder'}), {}))
        self.voice = VoiceService(Path('.'), self.lock, self.routes, self.motor, Mock(), Mock(),
                                  lambda: self.ticket, clock=lambda: self.now, move_inputs=self.inputs)
        self.voice.listen = Mock()
        self.voice.make_wiggle = Mock()
        self.key = dict(id='abcdefgh', draftId='1234567890abcdef')
        self.voice.armed('abcdefgh', 'secret')

    def enable(self, *, level=0, authorized=True, confirm=True, selected=False):
        self.drive['level'] = level
        route = dict(goals=[[5, 6]], mapTicket=7, loopToStart=True) if selected else {}
        code, result = self.voice.enable(dict(**self.key, level=level, driveAuthorized=authorized,
                                               pin='secret', **route))
        self.assertEqual(code, 200)
        self.s = self.voice.session
        if confirm:
            self.assertEqual(200, self.voice.refresh({**self.key, 'lease': result['lease']})[0])

    def speak(self, command='move 2 forward', wake=True, delay=0):
        if wake:
            self.voice.handle(self.s, dict(event='wake', inline=True, monotonic_ms=self.now*1000))
        self.voice.handle(self.s, dict(event='command', command=command, monotonic_ms=self.now*1000-delay))

    def test_one_shot_and_reuse_without_changing_draft(self):
        self.enable(selected=True)
        for n, (direction, dx, dy) in enumerate([('forward', 0, 1), ('backward', 0, -1),
                                               ('left', -1, 0), ('right', 1, 0)]):
            feet = (1, 2, 3, 10)[n]
            self.proc.stdin = io.StringIO()
            self.speak(f'move {feet} {direction}')
            self.assertIs(self.routes.proc, self.proc, self.voice.status()['reason'])
            self.voice.watch(self.drive)
            self.assertIs(self.voice.session, self.s)
            self.speak()
            payload = json.loads(self.proc.stdin.getvalue())
            self.assertTrue(payload['voiceMove'])
            self.assertEqual((payload['voiceTicket'], payload['voiceArm']), (7, 'arm-epoch'))
            self.assertEqual(payload['level'], 0)
            self.assertFalse(payload['loopToStart'])
            self.assertEqual(len(payload['goals']), 1)
            self.assertAlmostEqual(payload['goals'][0][0], 1+dx*feet*.3048)
            self.assertAlmostEqual(payload['goals'][0][1], 2+dy*feet*.3048)
            self.assertNotIn('secret', json.dumps(self.routes.status()))
            self.assertNotIn('arm-epoch', json.dumps(self.routes.status()))
            self.routes.proc = None
            self.voice.watch(self.drive)
            self.assertEqual(self.s.route['goals'], [[5, 6]])
            self.assertIsNone(self.s.move_proc)
            self.speak()  # wake queued before stop
            self.now += .1
            self.speak(wake=False)
            self.spawn.assert_called()
            self.assertEqual(n+1, self.spawn.call_count)
        self.voice.make_wiggle.assert_not_called()

    def test_spoken_stop_revokes_route(self):
        self.enable()
        self.speak()
        self.voice.handle(self.s, dict(event='heard', text='stop moving'))
        self.assertTrue(self.routes.cancelled)
        self.assertFalse(self.routes.token)
        self.assertEqual(self.motor.call_args.args[1]['v'], 0)
        self.assertEqual(self.motor.call_args.args[1]['w'], 0)

    def test_declined_zero_with_an_owner_does_not_start(self):
        self.enable()
        self.drive['driver'] = 'web:abcdefgh'
        self.speak()
        self.spawn.assert_not_called()

    def test_disabling_voice_stops_move(self):
        self.enable()
        self.speak()
        self.voice.disable(self.key)
        self.assertTrue(self.routes.cancelled)

    def test_changed_map_cancels(self):
        self.enable()
        self.speak()
        self.ticket = (7, True)
        self.voice.watch(self.drive)
        self.assertTrue(self.routes.cancelled)

    def test_must_be_fresh_woken_and_exact(self):
        self.enable()
        self.speak(wake=False)
        self.speak(delay=1600)
        for cmd in ['move 0 forward', 'move 11 backward', 'move -1 right', 'move 1.5 left',
                    'move 2 right and', 'move 01 right', 'move 5 reverse', {}, None]:
            self.speak(cmd)
        self.spawn.assert_not_called()

    def test_sensor_and_drive_conflicts_block(self):
        self.enable()
        for target, values in [(self.drive, dict(armed=False, online=False, level=1, estop=True, fault=2,
                                                  driver='remote', web_arm_session='new', follow_active=True,
                                                  rpm=[1, 1], rpm_stamp_ms=self.ms-1000)),
                               (self.mapping, dict(id=3, reset={'ticket': 8}, pose=[0, math.nan, 0],
                                                   pose_stamp_ms=self.ms-500, pose_received_ms=self.ms-500,
                                                   wheels_online=False)),
                               (self.data, dict(ros={}, lidar={'id': 3, 'stamp': self.ms/1000-1}))]:
            for field, value in values.items():
                with self.subTest(field=field), patch.dict(target, {field: value}):
                    self.speak()
                    self.spawn.assert_not_called()
        self.inputs.side_effect = NeedsSeed('Position unverified')
        self.speak()
        self.assertEqual(self.voice.status()['reason'], 'Position unverified')
        self.spawn.assert_not_called()

    def test_microphone_only_does_not_drive(self):
        self.enable(authorized=False)
        self.speak()
        self.spawn.assert_not_called()

    def test_medium_does_not_drive(self):
        self.enable(level=1)
        self.speak()
        self.spawn.assert_not_called()

    def test_unconfirmed_does_not_drive(self):
        self.enable(confirm=False)
        self.speak()
        self.spawn.assert_not_called()

    def test_web_route_cannot_inject_voice_flags(self):
        request = dict(id='abcdefgh', goals=[[1, 0]], level=0, loopToStart=False, voiceMove=True,
                       voiceTicket=7, voiceArm='arm-epoch')
        self.assertFalse(any(k.startswith('voice') for k in validate_start(request)))


if __name__ == '__main__':
    unittest.main()
