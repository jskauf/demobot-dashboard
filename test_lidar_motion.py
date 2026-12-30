"""Offline checks against known motion, with the real ROS publish callback."""
import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import threading
import unittest
from unittest.mock import Mock, patch

from lidar_motion import deskew, motion_window, midpoint_odom, missed_odometry
from lidar_rates import MappingSweeps
from test_control_timing import method

MOUNT = json.loads(Path('geometry.json').read_text())['lidar']


def scan(turn=.4, speed=.0, period=.1, inverted=True):
    slots = [0, 12, 70, 290, 352, 359]
    # Unwrapped heading crosses pi during both clockwise and CCW turns.
    motion = [(t, -speed*t*.001, 0., math.remainder(math.pi+turn*t*.001,math.tau))
              for t in range(-75,76,25)]
    points = [[(-i if inverted else i)%360,2.,47] for i in slots]
    return dict(id=71,stamp=1.,period=period,points=points,slots=slots,slot_count=360,motion=motion)


class Motion(unittest.TestCase):
    def test_wall_and_mount_geometry_at_multiple_rates_and_directions(self):
        # Independently construct raw intersections with a stationary wall.
        for hz in (9,10,12):
            for turn in (-.4,0,.4):
                for inverted in (True,False):
                    packet = scan(turn, .12, 1/hz, inverted)
                    mount = dict(MOUNT,inverted=inverted,yaw_deg=6)
                    yaw=math.radians(mount['yaw_deg'])
                    def endpoint(angle,r,t):
                        h=math.pi+turn*t
                        return (-.12*t+mount['x']*math.cos(h)-mount['y']*math.sin(h)
                                +r*math.cos(h+yaw-math.radians(angle)))
                    for (i,ray) in zip(packet['slots'],packet['points']):
                        t=(i/360-.5)/hz
                        x=endpoint(ray[0],0,t)
                        ray[1]=(-1.5-x)/(endpoint(ray[0],1,t)-x)
                    before=copy.deepcopy(packet)
                    out=deskew(packet,mount)
                    self.assertEqual(len(out),len(packet['points']))
                    self.assertEqual(packet,before)
                    for a,r,q in out:
                        self.assertAlmostEqual(endpoint(a,r,0),-1.5,places=8)
                        self.assertEqual(q,47)

    def test_both_sides_of_forward_seam_are_almost_one_sweep_apart(self):
        s=scan()
        out=deskew(s,dict(MOUNT,x=0,y=0))
        self.assertAlmostEqual(out[0][0], math.degrees(.02))
        self.assertAlmostEqual(math.remainder(out[-1][0],360),1-math.degrees(.04*179/360))
        self.assertIsNotNone(deskew(dict(s,motion=s['motion'][:-2]),MOUNT))
        accelerating=s['motion'][:-2]
        accelerating[-1]=(25,0,0,-math.pi+.02)
        self.assertIsNone(deskew(dict(s,motion=accelerating),MOUNT))

    def test_invalid_or_discontinuous_input_falls_back_as_one_scan(self):
        s=scan()
        for change in [dict(motion=None), dict(motion=s['motion'][3:]),dict(motion=s['motion'][:-3]),
                       dict(motion=s['motion'][:2]+s['motion'][5:]),
                       dict(motion=s['motion'][:2]+[(0,1.,1.,2.)]+s['motion'][4:]),
                       dict(motion=s['motion'][:3]+[(0,0.,0.,float('nan'))]+s['motion'][4:]),
                       dict(motion=scan(0)['motion']),dict(period=.2),dict(slot_count=None),
                       dict(slots=s['slots'][1:]),dict(slots=sorted(s['slots'],reverse=True)),
                       dict(slots=[0,12,70,71,352,359])]:
            self.assertIsNone(deskew(dict(s,**change),MOUNT))

    def test_odom_window_cannot_mix_map_resets_or_missing_odometry(self):
        history=[(4,dict(odom_stamp_ms=1000+k,wheels_online=True,odom_pose=[0.,0.,.0004*k]))
                 for k in range(-100,80,25)]
        s=scan()
        def result():
            return deskew(dict(s,motion=motion_window(history,4,1000,.10)),MOUNT)
        self.assertIsNotNone(result())
        saved=history[3]
        history[3]=(3,saved[1])
        self.assertIsNone(result())
        history[3]=(4,dict(saved[1],wheels_online=False))
        self.assertIsNone(result())

    def test_midpoint_requires_continuous_bracketing_odometry(self):
        a,b=(-20,0,0,math.pi-.01),(20,.004,0,-math.pi+.01)
        x,y,yaw=midpoint_odom([a,b])
        self.assertAlmostEqual(x,.002)
        self.assertAlmostEqual(y,0)
        self.assertAlmostEqual(yaw,math.pi)
        for rows in ([],[a],[b],[b,a],[a,(85,0,0,math.pi)],
                     [a,(20,.2,0,math.pi)],[a,(20,0,0,0)],[a,(20,math.nan,0,0)]):
            self.assertIsNone(midpoint_odom(rows))

    def test_gap_limit_is_midpoint_only(self):
        for gap in [69,74,76,80,81,125]:
            rows=[(-40,0,0,-.01),(gap-40,0,0,.01)]
            self.assertEqual(midpoint_odom(rows) is not None,gap<=80)
        s=scan()
        s['motion']=[r for r in s['motion'] if r[0] not in (-25,0)]
        self.assertIsNotNone(midpoint_odom(s['motion']))
        self.assertIsNone(deskew(s,MOUNT))

    def test_fill_uses_original_samples_without_faking_a_live_pose(self):
        gap=[[975,True,.002,0,.01],[1000,True,.004,0,.02]]
        prior=dict(wheels_online=True,odom_pose=[0,0,0],odom_stamp_ms=950)
        now=dict(wheels_online=True,odom_pose=[.006,0,.03],odom_stamp_ms=1025)
        for bad in [gap[::-1],gap*3,[[945,True,0,0,0]],[[1025,True,0,0,0]],
                    [[975,True,math.nan,0,0]], [[975,1,0,0,0]]]:
            self.assertFalse(missed_odometry(bad,950,1025))
        def window():
            item=dict(now,_missed_odometry=missed_odometry(gap,950,1025))
            return motion_window([(2,prior),(2,item)],2,990,.10)
        self.assertEqual([x[0] for x in window()],[-40,-15,10,35])
        self.assertAlmostEqual(midpoint_odom(window())[0],.0032)
        gap[0][1]=False
        self.assertIsNone(midpoint_odom(window()))

    def test_mapping_defers_history_across_an_inflight_upload_only_in_same_session(self):
        clock=Mock()
        clock.monotonic.return_value=1.
        clock.time.return_value=1.
        class Missing(Exception): pass
        post=Mock()
        send=method('mapping_ros.py','update_dashboard',
                    dict(time=clock,math=math,Time=Mock(),TransformException=Missing,post_mapping=post))
        for ticket in [1,2]:
            n=Mock(reset_future=None,server_ticket=1,missed_odometry=[],reset_done=None,odom_wheels=(1,2),
                   x=0.,y=0.,heading=.2,last_speed=.97,graph_op=None,loaded_after_ms=0)
            n.buffer.lookup_transform.side_effect=Missing()
            from correction_clock import CorrectionClock
            n.correction_clock=CorrectionClock()
            n.pose_future.done.return_value=False
            for k in range(6):
                n.odom_stamp_ms=800+25*k
                send(n)
            n.io.submit.assert_not_called()
            n.pose_future.done.return_value=True
            n.pose_future.result.return_value=dict(reset=0,ticket=ticket)
            n.odom_stamp_ms=950
            send(n)
            packet=n.io.submit.call_args.args[2]
            self.assertEqual(packet['odom_stamp_ms'],950)
            self.assertEqual([r[0] for r in packet.get('missed_odometry',[])],
                             [825,850,875,900,925] if ticket==1 else [])
            self.assertFalse(n.missed_odometry)

    def test_only_ros_bridge_receives_motion_window(self):
        import dashboard as d
        s=scan()
        history=[(4,dict(odom_stamp_ms=1000+t,wheels_online=True,odom_pose=[x,y,h]))
                 for t,x,y,h in s['motion']]
        with patch.object(d,'pose_history',history),patch.object(d,'samples',{}), \
                patch.object(d,'map_reset',dict(ticket=4,pending=False,error=None)):
            d.record('lidar',s)
            d.record('map_pose',history[-1][1])
            packet=d.telemetry()['lidar']
            self.assertNotIn('slots',packet)
            self.assertEqual(packet['scan_ticket'],4)
            self.assertAlmostEqual(abs(packet['scan_odom'][2]),math.pi)
            self.assertNotIn('motion',d.telemetry(compact=True)['lidar'])
            self.assertIsNotNone(deskew(d.telemetry(sensor_bridge=True)['lidar'],MOUNT))
            d.map_reset['pending']=True
            self.assertNotIn('scan_odom',d.telemetry()['lidar'])
            self.assertNotIn('motion',d.telemetry(sensor_bridge=True)['lidar'])

    def publish(self, packet, now=1.08, latest=0, sent=1_080_000_000, **kw):
        env=dict(deepcopy=copy.deepcopy,math=math,time=NS(time=lambda:now,time_ns=lambda:sent),deskew=deskew,
                 LaserScan=NS,Time=Mock(),LIDAR_MOUNT=MOUNT,in_footprint=lambda *_:False)
        node=NS(parked_anchor=None,mapping_sweeps=MappingSweeps(),slam_inputs={},slam_scan=Mock(),
                slam_latest_ns=latest,slam_skipped=0,slam_lock=threading.Lock(),get_logger=Mock(),
                corrected=0,scan_count=0,dense_scans=0,filled=0)
        def raw(key,sid,msg,*args):
            msg.header=NS(stamp=NS(sec=1,nanosec=0))
            node.raw=msg
        node.publish=raw
        node.bin_scan=method('sensor_ros.py','bin_scan',env).__func__
        method('sensor_ros.py','publish_scan',env)(node,packet,**kw)
        sent_message=node.slam_scan.publish.call_args
        return node,sent_message.args[0] if sent_message else None

    def test_raw_message_stays_unmodified_and_ineligible_scans_fall_back(self):
        s=scan()
        node,out=self.publish(s)
        self.assertIsNot(out,node.raw)
        self.assertEqual(node.raw.ranges[360],2.)
        self.assertNotEqual(out.ranges,node.raw.ranges)
        self.assertEqual(node.slam_inputs,{10**9:(71,True,1_080_000_000)})
        for kw in [dict(steady=[4,0,0,0]),dict(wall_restore=True)]:
            original,unchanged=self.publish(s,**kw)
            self.assertEqual(original.raw.ranges,unchanged.ranges)
            self.assertEqual(original.corrected,0)
        s['slots']=None
        original,unchanged=self.publish(s)
        self.assertIs(original.raw,unchanged)

    def test_age_checked_after_deskew_and_out_of_order_inputs_skip_only_slam(self):
        for kw in [dict(latest=10**9),dict(latest=1_100_000_000),
                   dict(sent=999_999_999),dict(sent=1_200_000_000),
                   dict(now=1.45,sent=1_450_000_000)]:
            node,out=self.publish(scan(),**kw)
            self.assertIsNone(out)
            self.assertEqual(node.slam_skipped,1)
            self.assertFalse(node.slam_inputs)
            self.assertEqual(node.raw.ranges[360],2.)
        node,out=self.publish(scan(),latest=999_999_999,sent=1_199_999_999)
        self.assertIsNotNone(out)
        self.assertEqual(node.slam_latest_ns,10**9)

    def test_restore_only_excludes_near_hits_from_slam(self):
        s=scan()
        s['points'][0]=(0,.9,47)
        node,out=self.publish(s,wall_restore=True)
        self.assertEqual(node.raw.ranges[360],.9)
        self.assertTrue(math.isnan(out.ranges[360]))

    def test_only_pose_echoes_with_an_exact_timestamp_are_correlated(self):
        n=NS(slam_inputs={10**9:(71,True,1_080_000_000)},slam_lock=threading.Lock(),get_logger=Mock())
        echo=method('sensor_ros.py','slam_pose',dict(math=math,time=NS(time_ns=lambda:10_450_000_000)))
        msg=NS(header=NS(frame_id='map',stamp=NS(sec=1,nanosec=1)),
               pose=NS(pose=NS(position=NS(x=0.,y=0.),orientation=NS(z=0.,w=1.))))
        info=dict(source_timestamp=10_200_000_000)
        echo(n,msg,info)
        n.get_logger.assert_not_called()
        msg.header.stamp.nanosec=0
        echo(n,msg,info)
        echo(n,msg,info)
        n.get_logger.return_value.info.assert_called_once()
        line=n.get_logger.return_value.info.call_args.args[0]
        self.assertIn('input_age_ms=80.00 result_age_ms=9200.00 dispatch_ms=250.00 callback_age_ms=9450.00',line)
        for invalid in ({},NS(source_timestamp=0),NS(source_timestamp=10_500_000_000)):
            n.slam_inputs[10**9]=(72,True,1_080_000_000)
            echo(n,msg,invalid)
            self.assertIn('result_age_ms=unknown',n.get_logger.return_value.info.call_args.args[0])
