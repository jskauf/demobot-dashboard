"""No device access. Drive and sensor clocks are synthetic."""
from types import SimpleNamespace
from unittest.mock import patch, Mock
import unittest
import threading
from pathlib import Path
import math
from io import BytesIO
from base64 import b64encode
from PIL import Image
from test_map_sweep import Bot
from test_voice_listener import speech
from voice_spin import VoiceSpin
from voice_listener import SPIN, WAKE, WakeGate
from voice_service import VoiceService


class Sim(Bot):
    def __init__(self, case='ok', level=1):
        super().__init__(case)
        self.level = level
        self.armed = True
        self.sends = []
        self.lock = threading.RLock()
        image = Image.new('L',(200,200),255)
        if case == 'map':
            image.putpixel((101,101),0)
        encoded = BytesIO()
        image.save(encoded,'PNG')
        self.tile = {'png': b64encode(encoded.getvalue()).decode(), 'origin':[-2,-2,0], 'resolution':.02}
        self.spin = VoiceSpin(self.lock, self.status, self.read, self.turn, lambda message:None, level)

    def read(self):
        data, gyro, layout = super().inputs()
        data['drive'].update(level=self.level)
        m=data['mapping']
        m.update(pose=m['odom_pose'][:], pose_stamp_ms=self.time*1000-65, pose_received_ms=self.time*1000-45)
        if self.case == 'pre_wiggle_sample':
            m['wheel_stamp_ms'] = self.spin.requested_ms
        if self.case == 'fast_gyro' and self.angle>.2:
            gyro['rate'] = .75
        if self.case == 'pre_turn_motion' and self.time>1000.14:
            gyro['rate'] = .12
        if self.case == 'slip' and self.angle>.2:
            m['odom_pose'][0]=.06
        if self.case == 'pose_shift' and self.angle>.2:
            m['pose'][1]=.16
        if self.case == 'step74' and self.angle>.2:
            m['pose'][1]=.074
        if self.case in ('map_correction','map_correction_blocked'):
            m['pose'][1]=min(.065, self.angle*.04)
        if self.case == 'heading' and self.angle>.2:
            m['odom_pose'][2]+=.18
        return data, (1,self.tile), layout, gyro

    def status(self):
        if self.case == 'revoked' and self.angle > .22:
            return None
        return self.read()[0]['drive']

    def turn(self, w):
        self.sends.append(w)
        self.velocity=-w*(self.level+1)*.57
        return (409 if self.case == 'rejected' and w else 200), {'mine': True, 'armed': True}

    def simulate(self):
        def advance(dt):
            if self.case!='stall': self.angle+=self.velocity*dt
            self.time+=dt
            if self.case=='cancel' and self.angle>.15: self.spin.cancel()
        self.spin.requested = self.time
        self.spin.requested_ms = self.time*1000
        self.spin.cancelled.wait = advance
        clock=SimpleNamespace(time=lambda:self.time, monotonic=lambda:self.time)
        with patch('voice_spin.time',clock),patch('voice_wiggle.time',clock):
            return self.spin.run()


class TestSpin(unittest.TestCase):
    def test_stationary_axle_with_map_corrections(self):
        b=Sim('map_correction')
        self.assertEqual(b.simulate(),'360° turn complete')
        self.assertAlmostEqual(b.angle, math.tau, delta=.02)
        self.assertEqual(b.sends.count(0), 1)
        # Even when the tile ID does not change, recheck at the corrected center.
        b=Sim('map_correction_blocked')
        with patch('voice_spin.mapped_turn_clear',side_effect=lambda tile,p,r: p[1]<.0225):
            self.assertIn('Turning space not clear',b.simulate())
        self.assertLess(b.angle,1.6)
        self.assertEqual(b.sends[-1],0)

    def test_recheck_74mm_step(self):
        for level in (0,1):
            b=Sim('step74',level)
            self.assertEqual(b.simulate(),'360° turn complete')
            self.assertAlmostEqual(b.angle,math.tau,delta=.02)
            self.assertEqual(b.sends.count(0),1)
        b=Sim('step74')
        with patch('voice_spin.mapped_turn_clear',side_effect=lambda tile,p,r: p[1]<.03):
            self.assertIn('Turning space not clear',b.simulate())
        self.assertEqual(b.sends[-1],0)

    def test_specific_motion_stop_causes(self):
        for case,reason in [('heading','Heading readings'),('slip','off center'),
                            ('pose_shift','Map position jumped'),('epoch','Gyro restarted'),
                            ('fast_gyro','Turn too fast')]:
            b=Sim(case)
            self.assertIn(reason,b.simulate())
            self.assertEqual(b.sends[-1],0)

    def test_one_measured_turn_both_levels(self):
        for level in [0,1]:
            b=Sim(level=level)
            self.assertEqual(b.simulate(),'360° turn complete')
            self.assertAlmostEqual(b.angle,math.tau,delta=.02)
            self.assertTrue(16 < b.time-1000 < 19)
            self.assertEqual(b.sends[-1],0)
            self.assertTrue(all(-8 <= w*(level+1)*12 < 0 for w in b.sends[:-1]))
            self.assertEqual(b.log,[])

    def test_interlocks_zero_and_do_not_retry(self):
        for case in ['blocked','map','missing','stale','epoch','obstacle','estop','stall','slip',
                     'pose_shift','revoked','cancel','rejected','fast_gyro','pre_wiggle_sample','pre_turn_motion']:
            with self.subTest(case=case):
                b=Sim(case)
                self.assertNotIn('complete', b.simulate())
                self.assertLess(b.angle,.42)
                if case in ['map','missing','blocked','pre_wiggle_sample','pre_turn_motion']:
                    self.assertFalse(b.sends)
                else:
                    self.assertEqual(b.sends[-1],0)
                    self.assertEqual(b.sends.count(0),1)

    def test_exact_one_shot_only(self):
        g=WakeGate()
        def actions(phrase,t,scores=None):
            return [e for e in g.final(speech(phrase,scores),t) if e['event'] in ('wake','command')]
        self.assertFalse(actions(SPIN,1))
        self.assertEqual([e['event'] for e in actions(WAKE+' '+SPIN,2)], ['wake','command'])
        self.assertFalse(actions(SPIN,2.1))
        self.assertFalse(actions(WAKE+' '+SPIN,3,[.99,.99,.99,.25,.99]))
        for phrase in ('never spin around','go around','do not spin around','spin around later','spin around twice'):
            actions(WAKE,4)
            self.assertFalse(actions(phrase,5))
            self.assertFalse(actions(SPIN,6))
        actions(WAKE,7)
        self.assertFalse(actions(SPIN,12))
        actions(WAKE,13)
        self.assertEqual(actions(SPIN,14)[0]['command'],'spin_around')

    def test_voice_authorization_cancellation_and_no_repeats(self):
        for mode in ('enabled','mic','unconfirmed','expired','blocked','other_owner'):
            with self.subTest(mode=mode), patch('voice_spin.VoiceSpin') as runner:
                d={'armed':True, 'level':1, 'online':True, 'web_arm_session':'session'}
                api=VoiceService(Path('.'),threading.RLock(),Mock(proc=None),lambda path:(200,d),Mock(),Mock(),
                                 lambda:(7,mode=='blocked'),clock=lambda:99.,spin_inputs=Mock())
                api.listen=Mock()
                api.make_wiggle=Mock()
                data={'id':'abcd0123','draftId':'0'*16,'driveAuthorized':mode!='mic','level':1}
                api.armed('abcd0123','')
                code, result=api.enable(data)
                self.assertEqual(code,200)
                if mode!='unconfirmed':
                    api.refresh({**data,'lease':result['lease']})
                if mode=='expired':
                    api.session.expires=98.
                if mode=='other_owner':
                    d['driver']='gamepad'
                g=WakeGate()
                entered=threading.Event()
                release=threading.Event()
                def spin_run():
                    entered.set()
                    release.wait(2)
                    return 'done'
                runner.return_value.run.side_effect=spin_run
                def request():
                    for event in g.final(speech(WAKE+' '+SPIN),99.):
                        if api.session:
                            api.handle(api.session,event)
                request()
                api.make_wiggle.assert_not_called()
                if mode in ('enabled','other_owner'):
                    self.assertTrue(entered.wait(.5))
                    self.assertEqual(api.status()['state'],'spinning')
                    self.assertEqual(bool(runner.call_args.args[1]()),mode=='enabled')
                    request()
                    runner.assert_called_once()
                    api.handle(api.session,{'event':'heard','text':'stop'})
                    runner.return_value.cancel.assert_called_once()
                    release.set()
                else:
                    runner.assert_not_called()
                api.cancel('test cleanup')
                api.send.assert_not_called()
