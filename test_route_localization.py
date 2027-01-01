"""Simulated motion only. No motor device or robot network connection."""
import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
from map_library import MapLibrary
from route_localization import RouteLocalization
from test_onboard import load_modules


class DispatchBrake(unittest.TestCase):
    def setUp(self):
        self.gate = g = RouteLocalization()
        self.s = s = NS(token='test-route', arm_session='arm', owner='test', pin='',
                         state=dict(running=True), cancelled=False, proc=object(), stop=Mock())
        self.lib = lib = NS(active_id='map', instance='ros', blocked=False,
                            position_status={'state':'disagree','drift':True})
        self.drive = dict(armed=True,online=True,web_arm_session='arm',mine=True,rpm=[0,0])
        self.d = NS(routes=s, map_library=lib, lock=threading.Lock(), invalidate_decision=Mock(),
                    map_reset=dict(ticket=3,pending=False), botdrive=Mock(return_value=(200,self.drive)),
                    sample=lambda *_:(1,self.drive))
        self.now = self.enterContext(patch('route_localization.time.time',return_value=100.))
        self.tick = self.enterContext(patch('route_localization.time.monotonic',return_value=90.))

    def settle(self):
        self.now.return_value=101.
        self.drive['rpm_stamp_ms']=100950
        self.lib.position_status=dict(state='agree',drift=False,stationarySupport=True,stamp=100.9)

    def test_brakes_once_even_if_runner_is_blocked_and_requires_a_fresh_epoch(self):
        g,d=self.gate,self.d
        self.assertFalse(g.poll(d))
        self.assertFalse(g.poll(d,moving=True))
        self.assertEqual(d.botdrive.call_count,1)
        path,cmd=d.botdrive.call_args.args
        self.assertEqual((path,cmd['v'],cmd['w']),('/cmd',0,0))
        self.assertIsNone(g.snapshot('other'))
        self.assertEqual(g.snapshot('test-route'),dict(epoch=1,blocked=True,checked=0))
        self.settle()
        self.assertFalse(g.poll(d,moving=True))
        self.assertFalse(g.poll(d,moving=True,echo=True))
        self.assertFalse(g.poll(d,moving=True,echo=2))
        self.assertTrue(g.poll(d,moving=True,echo=1))
        self.lib.position_status['wallConflict']=True
        self.assertFalse(g.poll(d,moving=True,echo=1))
        self.assertEqual(g.snapshot('test-route')['epoch'],2)
        self.assertEqual(d.botdrive.call_count,2)

    def test_missing_old_or_moving_evidence_cannot_resume(self):
        g,d=self.gate,self.d
        g.poll(d)
        for field in (dict(stamp=100.1),dict(drift=True),dict(state='unknown'),
                      dict(stationarySupport=False),dict(wallConflict=True)):
            self.settle();self.lib.position_status.update(field)
            self.assertFalse(g.poll(d,moving=True,echo=g.epoch))
        for field in (dict(rpm=[1,0]),dict(armed=False),dict(web_arm_session='stale'),
                      dict(fault=3),dict(estop=True),dict(rpm_stamp_ms=100000)):
            self.settle();self.drive.update(field)
            self.assertFalse(g.poll(d,moving=True,echo=g.epoch))
        self.lib.position_status={}
        self.assertFalse(g.poll(d,moving=True,echo=g.epoch))
        self.tick.return_value+=8
        self.assertFalse(g.poll(d))
        self.s.stop.assert_called_once()
        d.botdrive.assert_called_with('/stop',{})

    def test_brake_failure_or_map_change_cancels(self):
        self.d.botdrive.return_value=503,{}
        self.assertFalse(self.gate.poll(self.d))
        self.s.stop.assert_called_once()
        self.d.botdrive.assert_called_with('/stop',{})
        self.s.stop.reset_mock()
        self.d.map_reset['ticket']+=1
        self.assertFalse(self.gate.poll(self.d))
        self.s.stop.assert_called_once()

    def test_manual_takeover_never_gets_a_late_zero(self):
        self.s.cancelled=True
        self.assertFalse(self.gate.poll(self.d))
        self.d.botdrive.assert_not_called()

    def test_voice_does_not_auto_resume(self):
        self.s.state.update(voiceMove=True)
        self.assertFalse(self.gate.poll(self.d))
        self.s.stop.assert_called_once()
        self.d.botdrive.assert_called_once_with('/stop',{})


class MapSaveInterlock(unittest.TestCase):
    def setUp(self):
        self.d,_=load_modules()
        self.folder=tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        d=self.d
        self.lib=MapLibrary(self.folder.name,d.drive_lock,None,None,None)
        self.lib.active_id='map'
        self.drive=dict(armed=False,online=True,rpm=[0,0],rpm_stamp_ms=round(time.time()*1000)-20)
        self.motor=Mock(return_value=(200,dict(self.drive,mine=True)))
        self.enterContext(patch.multiple(d,botdrive=self.motor,map_library=self.lib,
                                        sample=lambda *_:(0,self.drive),sonar_stops=set(),
                                        robot_geometry=json.loads(Path(__file__).with_name("geometry.json").read_text()),last_web_motion=(0,0,0)))
    def test_save_requires_disarm_even_with_stale_unarmed_stream(self):
        self.assertEqual(self.d.map_parked('save'),'')
        self.motor.return_value=(200,dict(self.drive,armed=True))
        self.assertTrue(self.d.map_parked('save'))
        self.drive['armed']=True
        self.assertTrue(self.d.map_parked('save'))

    def test_save_rejects_manual_movement_but_permits_zero(self):
        self.lib.operation=dict(action='save',state='working')
        self.assertEqual(self.d.forward_motion(dict(id='test',v=.1,w=0))[0],409)
        self.motor.assert_not_called()
        self.assertEqual(self.d.forward_motion(dict(id='test',v=0,w=0))[0],200)
        self.motor.assert_called_once()
        self.lib.operation_update(state='done')
        self.assertTrue(self.lib.waiting_after_save)
        self.lib.position_status=dict(state='agree',stamp=time.time()-1)
        self.assertTrue(self.lib.waiting_after_save)
        self.lib.position_status=dict(state='agree',stamp=time.time()+.001)
        self.assertFalse(self.lib.waiting_after_save)
