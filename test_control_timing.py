"""Offline only. No hardware, ROS daemon, routes, or live network I/O."""
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO
from pathlib import Path
import ast, json, math, time, threading, unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from control_timing import DriveSnapshots, next_slot


def reply(seq=1, generation='g1', wheel=1, **kw):
    return dict(drive_generation=generation, drive_seq=seq, rpm_stamp_ms=999+wheel,
        rpm_sample_id=wheel, rpm_mono_ms=999.+wheel, rpm=[2,2], **kw)


class Timing(unittest.TestCase):
    def test_skipped_slots(self):
        self.assertAlmostEqual(next_slot(10.,.05,10.012),10.05)
        self.assertAlmostEqual(next_slot(10.,.05,10.154),10.20)
        t=0.
        for _ in range(1000):t=next_slot(t,.05,t+.009)
        self.assertAlmostEqual(t,50.)

    def test_late_poll_after_stop(self):
        s=DriveSnapshots()
        r=reply(2,armed=False,mine=True)
        got=s.accept(r,1,1.1,1100)
        self.assertNotIn('mine',got)
        self.assertIsNone(s.accept(reply(1,armed=True),.9,1.2,1200))
        self.assertIsNone(s.accept(reply(2),1.1,1.2,1200))
        r['rpm'][0]=25
        self.assertEqual(got['rpm'],[2,2])

    def test_repeated_status_preserves_source_time(self):
        s=DriveSnapshots()
        first=s.accept(reply(),1,1.01,1010)
        again=s.accept(reply(2),1.02,1.08,1080)
        self.assertEqual(first['rpm_stamp_ms'],again['rpm_stamp_ms'])
        self.assertLess(first['status_received_ms'],again['status_received_ms'])
        self.assertGreater(s.accept(reply(3,wheel=2),1.1,1.2,1200)['rpm_sample_id'],1)

    def test_restart_and_late_previous_process(self):
        s=DriveSnapshots()
        s.accept(reply(800,wheel=4),1,1.02,1020)
        r=s.accept(reply(1,'g2'),1.03,1.05,1050)
        self.assertEqual(r['rpm_sample_id'],1)
        self.assertIsNone(s.accept(reply(802),1.01,1.07,1070))
        self.assertIsNone(s.accept({},1.08,1.09,1090))

    def test_regression_does_not_hide_fault(self):
        s=DriveSnapshots()
        s.accept(reply(1,wheel=6),1,1.05,1050)
        for i,bad in enumerate([reply(2, wheel=5),{**reply(3,wheel=6),'rpm':[4,5]},
                                {**reply(4,wheel=7),'rpm_mono_ms':99999},
                                {**reply(5,wheel=7),'rpm':[math.nan,3]}]):
            got=s.accept({**bad,'fault':42,'estop':True},1.1,1.2,1200)
            self.assertIsNone(got['rpm_stamp_ms'])
            self.assertTrue(got['estop'])
            self.assertEqual(got['fault'],42)

    def test_original_service_during_upgrade(self):
        r=reply()
        for k in ['drive_generation','drive_seq','rpm_mono_ms']:del r[k]
        s=DriveSnapshots()
        self.assertTrue(s.accept(r,1,1.05,1050)['rpm'])
        self.assertIsNone(s.accept(r,.9,1.06,1060))


def method(path,name,env):
    # Isolate the real callback from ROS 2 imports and device initialization.
    tree=ast.parse(Path(__file__).with_name(path).read_text())
    node=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name==name)
    exec(compile(ast.Module(body=[node],type_ignores=[]),path,'exec'),env)
    return env[name]


class Bridge(unittest.TestCase):
    def test_odometry_uses_source_age(self):
        now=Mock()
        now.monotonic.return_value=1.06
        od=SimpleNamespace(wheel_sample_id=None,wheel_generation=None)
        data={'gyro':None,'wheels':reply(1,online=True)}
        def read(*a,**kw):return BytesIO(json.dumps(data).encode())
        poll=method('mapping_ros.py','read_motion',dict(json=json,time=now,math=math,urlopen=read,
              GEOMETRY={'wheel_radius_m':.1,'wheel_track_m':.3},DASHBOARD='test'))
        poll(od)
        self.assertAlmostEqual(od.last_speed,1.)
        now.monotonic.return_value=1.25
        poll(od)
        self.assertAlmostEqual(od.last_speed,1.)
        data['wheels']=reply(2,'g2',1,online=False)
        poll(od)
        self.assertIsNone(od.wheel_stamp_ms)
        self.assertLess(od.last_speed,0)

    def test_display_decoder_keeps_latest_and_resets(self):
        worker=Mock()
        now=Mock()
        trail=SimpleNamespace(future=None,pending=('a',0),worker=worker,next_preview=0.)
        poll=method('mapping_ros.py','poll',dict(time=now,decode_trajectory=object()))
        now.monotonic.return_value=10.
        poll(trail)
        trail.future.done.return_value=True
        trail.pending=('b',0)
        now.monotonic.return_value=10.3
        poll(trail)
        self.assertEqual(worker.submit.call_count,1)
        trail.pending=('c',0)
        now.monotonic.return_value=11.01
        poll(trail)
        self.assertEqual(worker.submit.call_args.args[1],'c')
        method('mapping_ros.py','clear',{})(trail)
        self.assertTrue(trail.discard)
        self.assertIsNone(trail.pending)
        self.assertEqual(trail.next_preview,0.)

    def test_camera_does_not_block_scan(self):
        block=threading.Event()
        entered=threading.Event()
        def read(url,**kw):
            if isinstance(url,str):
                entered.set()
                block.wait(.6)
                raise TimeoutError
            return BytesIO(json.dumps(dict(revision=4,lidar={'id':5},ultrasonic={},
                thermal={'cpu_id':0,'imu_id':0})).encode())
        from urllib.request import Request
        env=dict(time=time,json=json,urlopen=read,Request=Request,DASHBOARD='http://localhost',TOKEN='dummy')
        camera=method('sensor_ros.py','publish_camera',env)
        sensors=method('sensor_ros.py','publish_samples',env)
        node=SimpleNamespace(seen={},last_heartbeat=time.monotonic(),publish_scan=Mock(),revision=0)
        with ThreadPoolExecutor(2) as workers:
            job=workers.submit(camera,node)
            self.assertTrue(entered.wait(.2))
            try:
                workers.submit(sensors,node).result(timeout=.25)
                self.assertFalse(job.done())
                node.publish_scan.assert_called_once_with({'id':5},False,None)
                self.assertEqual(node.revision,4)
            finally:block.set()


if __name__=='__main__':unittest.main()
