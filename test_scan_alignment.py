"""Parked and moving replays in memory. No motors, ROS or network."""
import json
import math
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

from drift_review import Frame, at_scan_time, fresh_frame
from live_position import LivePosition
from scan_alignment import Alignment, Check, Sweep, direction, growing, persistent_offset
from travel_model import TravelModel, MAX_BIAS, SLEW

GEOM=json.loads(Path(__file__).with_name('geometry.json').read_text())


def sample(i, x=0., points=None):
    if points is None:
        points = [[k,1,32] for k in range(60)]
    raw = [x,0.,0.]
    return Frame(dict(id=i,stamp=1.+i*.1,points=points),GEOM,raw.copy(),raw.copy(),raw)


class Calibration(unittest.TestCase):
    def setUp(self):
        # Fixed, non-symmetric constellation with a known translation.
        rng = np.random.default_rng(283)
        self.cloud = rng.uniform([1.2,-1.5],[3.5,1.5],size=(120,2))

    def pair(self, angle=1.25, distance=.92):
        rad = math.radians(angle)
        movement = distance*np.array([math.cos(rad),-math.sin(rad)])
        return ([Sweep(sample(i), self.cloud) for i in range(5)],
                [Sweep(sample(i,distance), self.cloud-movement) for i in range(6,11)])

    def test_detect_both_signs_and_two_baselines(self):
        for a in [-1.4,0.,1.2]:
            for d in [.56,.92]:
                result = direction(*self.pair(a,d))
                self.assertIsNotNone(result)
                self.assertAlmostEqual(math.degrees(result),a,delta=.05)

    def test_reject_excessive_translation_heading_or_bad_overlap(self):
        self.assertIsNone(direction(*self.pair(3.3)))
        self.assertIsNone(direction(*self.pair(distance=.39)))
        before,after=self.pair()
        for s in after:
            s.points += [1.,2.]
        self.assertIsNone(direction(before,after))
        before,after=self.pair()
        after[-1].raw[2]=.18
        self.assertIsNone(direction(before,after))

    def test_flat_wall_is_not_calibration_evidence(self):
        self.cloud[:,0]=2.
        self.assertIsNone(direction(*self.pair()))

    def test_require_independent_agreement_expire_and_reject_conflict(self):
        a=Alignment()
        a.samples.append((5.,math.radians(1.3)))
        self.assertIsNone(a.estimate(6.))
        a.samples.append((11.,math.radians(1.1)))
        self.assertAlmostEqual(math.degrees(a.estimate(12.)),1.2)
        self.assertIsNone(a.estimate(312.))
        a.samples.append((18.,math.radians(-1.)))
        self.assertIsNone(a.estimate(19.))

    def test_no_reuse_after_motion_boundary_or_duplicate(self):
        a=Alignment()
        for i in range(1,6):a.observe(None,sample(i))
        self.assertIsNotNone(a.reference)
        self.assertIsNone(a.observe(None,sample(5)))
        self.assertFalse(a.batch)
        a.observe(None,sample(12))
        self.assertIsNone(a.reference)
        self.assertEqual(len(a.batch),1)
        a.observe(None,sample(13,.4,[]))
        self.assertEqual(len(a.batch),0)

    def test_growth_needs_consistent_validation_and_forward_motion(self):
        def rows(dy,valid=True,offset=0):
            return [Check([i*.1,0.,0.],offset+dy*i,.14,valid) for i in range(15)]
        self.assertTrue(growing(rows(.009)))
        self.assertTrue(growing(rows(-.009)))
        self.assertFalse(growing(rows(0,offset=.13)))
        self.assertFalse(growing(rows(.009,False)))
        self.assertFalse(growing(rows(-.009,offset=.16)))
        self.assertFalse(growing(rows(.009)[:7]))

    def test_early_edit_guard_requires_consistent_held_out_evidence(self):
        def checks(side=.08, gain=.21, travel=.05):
            return [Check([i*travel,0.,0.],side,gain,True) for i in range(6)]
        for offset in [.08,-.08]:
            self.assertTrue(persistent_offset(checks(offset)))
        for items in [checks()[:5], checks(.05), checks(gain=.1),
                      checks(travel=.0), checks(travel=-.05)]:
            self.assertFalse(persistent_offset(items))
        for key, value in [('valid',False), ('side',-.08), ('side',.15),
                           ('odom',[.25,.0,.2])]:
            rows=checks()
            setattr(rows[-1],key,value)
            self.assertFalse(persistent_offset(rows))

    def test_early_edit_guard_checks_current_walls_and_holds_across_turn(self):
        a=Alignment()
        a.checks.extend(Check([i*.05,0.,0.],.08,.23,True) for i in range(6))
        a.samples.extend([(1.,.01),(2.,.01)])
        angles=np.linspace(-1.2,1.2,120)
        sweep=Sweep(sample(1),np.column_stack((np.cos(angles),np.sin(angles))))
        def observe(miss, known=True):
            n=len(sweep.points)
            with patch('scan_alignment.ray_evidence', return_value=(
                    np.full(n,known), np.full(n,known), np.full(n,miss))):
                a.check_edits(None,sweep)
            return a.defer_edits
        # Even a sustained better fit cannot freeze edits at a good pose.
        self.assertFalse(observe(.021))
        self.assertFalse(observe(.10,False))
        self.assertTrue(observe(.06))
        a.break_chain()
        self.assertTrue(observe(.02))
        self.assertTrue(observe(.06,False))
        self.assertTrue(observe(.02))
        self.assertFalse(observe(.02))
        self.assertAlmostEqual(a.estimate(3.),.01)

    def test_raw_input_is_aligned_independently(self):
        def packet(t,x):
            return dict(odom_pose=[x,.001,0.],raw_odom_pose=[x,0.,0.],pose=[x,0.,0.],
                        wheels_online=True,pose_stamp_ms=t,odom_stamp_ms=t,
                        map_odom_stamp_ms=t,pose_received_ms=t)
        a,b=packet(1010,0.),packet(1060,.02)
        p=at_scan_time(b,[a,b],1.035)
        f=fresh_frame(p,dict(stamp=1.035,id=10),GEOM,1.10)
        self.assertAlmostEqual(f.raw_odom[0],.01)
        self.assertEqual(f.raw_odom[1],0.)
        self.assertEqual(f.odom[1],.001)
        self.assertIsNone(fresh_frame(b,dict(stamp=1.035,id=10),GEOM,1.10).raw_odom)
        a.pop('raw_odom_pose')
        self.assertIsNone(at_scan_time(b,[a,b],1.035)['raw_odom_pose'])

    def test_slow_result_cannot_cross_reset(self):
        m=LivePosition(Mock(),Mock(),Mock(),Mock())
        m.stop=threading.Event()
        entered,release=threading.Event(),threading.Event()
        def work(*args):
            entered.set()
            release.wait(2.)
            return dict(stamp=time.time(),travelDeg=1.3)
        with patch('live_position.Alignment') as service:
            service.return_value.observe.side_effect=work
            frame=sample(1)
            frame.scan['stamp']=time.time()
            m.align_job=(m.session,{},frame)
            thread=threading.Thread(target=m._align,daemon=True)
            thread.start()
            self.assertTrue(entered.wait(1.))
            m._reset(('new','map',2))
            release.set()
            time.sleep(.03)
            m.stop.set()
            thread.join(1.)
            self.assertFalse(thread.is_alive())
            self.assertIsNone(m.alignment)


class Prediction(unittest.TestCase):
    def test_ros_callback_uses_calibrated_translation_and_unmodified_heading(self):
        from test_control_timing import method
        clock=Mock()
        msg=Mock()
        update=method('mapping_ros.py','update_odometry',dict(
            time=clock,math=math,stamp_ms=lambda stamp:100,TransformStamped=Mock(),
            Odometry=lambda:msg,set_yaw=Mock()))
        n=Mock(x=0.,y=0.,heading=0.,travel=TravelModel(),gyro_epoch=None,clock_time=0.,
               linear_speed=.1,turn_speed=0.,wheel_stamp_ms=100,wheel_sample_id=1)
        for i in range(1,101):
            now=i*.025
            clock.monotonic.return_value=n.last_speed=now
            n.gyro=dict(stamp=now,rate=0.,yaw=.5,epoch='test')
            n.travel.receive(math.radians(1.25),now)
            update(n)
        self.assertLess(n.y,-.003)
        self.assertEqual(n.travel.raw_y,0.)
        self.assertEqual(n.heading,0.)
        self.assertAlmostEqual(msg.twist.twist.linear.y,-.1*math.sin(math.radians(1.25)))
        n.gyro=None
        clock.monotonic.return_value+=.025
        old=n.y
        update(n)
        self.assertEqual(n.y,old)
        self.assertEqual(n.travel.used,0.)

    def test_gradual_forward_only_and_raw_track_independent(self):
        a=TravelModel()
        angle=math.radians(1.4)
        for i in range(100):
            now=i*.025
            a.receive(angle,now)
            old=a.applied
            self.assertTrue(0 < a.step(0.,.1,0.,.025,now,True)<=angle)
            self.assertLessEqual(a.applied-old,.025*SLEW+1e-12)
        self.assertAlmostEqual(a.applied,angle)
        self.assertAlmostEqual(a.raw_x,.25)
        self.assertEqual(a.raw_y,0.)
        for speed,rate,ok in [(-.2,0,True),(0,.1,True),(.1,.3,True),(.1,0,False)]:
            self.assertEqual(a.step(0.,speed,rate,.025,now,ok),0.)

    def test_invalid_or_expired_bias_cannot_keep_steering_prediction(self):
        a=TravelModel()
        for angle in [math.nan,math.inf,True,MAX_BIAS+.0001,None]:
            a.receive(angle,0.)
            self.assertEqual(a.step(0.,.1,0.,.025,.01,True),0.)
        a.receive(.02,1.)
        self.assertGreater(a.step(0.,.1,0.,.025,1.1,True),0.)
        self.assertEqual(a.step(0.,.1,0.,.025,2.,True),0.)
        a.receive(.02,2.)
        a.step(0.,.1,0.,.025,2.1,True)
        a.receive(.02,2.2,reset=True)
        self.assertEqual(a.applied,0.)
        self.assertEqual(a.target,0.)

    def test_only_current_verified_map_can_send_bias(self):
        import dashboard as d
        key=('a'*32,'b'*32,7)
        now=time.time()
        state=dict(instance=key[0],map=key[1],ticket=key[2],stamp=now,travelDeg=1.25,protectMap=True)
        lib=Mock(blocked=False,active_id=key[1],instance=key[0])
        lib.bridge.return_value=None
        packet=dict(ticket=7,wheels_online=True,map_bridge_instance=key[0])
        with (patch.object(d,'map_library',lib),patch.object(d,'samples',{}),
              patch.object(d,'pose_history',[]),
              patch.object(d,'map_reset',dict(ticket=7,pending=False,error=None))):
            def read(align,**flags):
                lib.position_status=dict(state='agree',alignment=align,**flags)
                h=Mock()
                d.Handler.receive_mapping(h,packet,[0.,0.,0.])
                return h.send.call_args.args[1].get('travel_bias')
            self.assertAlmostEqual(read(state),math.radians(1.25))
            self.assertFalse(d.floor_trusted())
            self.assertIsNone(read(state,drift=True))
            for fields in [dict(ticket=8),dict(instance='old'),dict(map='old'),dict(stamp=now-2)]:
                self.assertIsNone(read(dict(state,**fields)))
                self.assertTrue(d.floor_trusted())
            lib.blocked=True
            self.assertIsNone(read(state))
