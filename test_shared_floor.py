"""No hardware acquisition. Exercise the real bridge and the read-only scan worker."""
from collections import deque
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import patch
import dashboard as d
from floor_occupancy import LiveFloor


class FloorBridge(unittest.TestCase):
    def setUp(self):
        for p in (patch.object(d,'samples',{}),patch.object(d,'pose_history',deque(maxlen=12)),
                  patch.object(d,'live_floor',LiveFloor()),patch.object(d,'map_reset',dict(ticket=8,pending=False,error=None)),
                  patch.object(d.routes,'occupancy',None),patch.object(d.follow,'occupancy',None)):
            p.start()
            self.addCleanup(p.stop)

    def test_capture_time(self):
        now=round(time.time()*1000)
        def pose(ms,x):
            d.record('map_pose',dict(wheels_online=True,pose_stamp_ms=ms,odom_stamp_ms=ms,
                                     odom_pose=[x,0,0],pose=[x,0,0]))
        pose(now-100,0)
        scan=d.record('lidar',dict(stamp=(now-75)/1000,points=[[0,1.,45]],period=.1))
        self.assertIsNone(d.floor_snapshot(None))
        pose(now-50,.02)
        data=d.floor_snapshot(None)
        self.assertEqual(data['mapping']['odom_pose'],[.01,0,0])
        self.assertEqual(data['lidar']['id'],scan)
        self.assertIsNone(d.floor_snapshot(scan))
        d.map_reset['ticket']+=1
        self.assertIsNone(d.floor_snapshot(None))

    def test_feed(self):
        now=round(time.time()*1000)
        d.record('map_pose',dict(wheels_online=True,pose=[0,0,0]))
        d.record('map',{})
        sid=d.record('lidar',dict(stamp=(now-50)/1000,points=[[0,1.,45]]*235,period=.1))
        floor=dict(ticket=8,scanId=sid,stampMs=now-50,points=[[1,2]])
        nav=dict(ticket=8,scanId=sid,stampMs=now-50,obstacles=[[1,2,0]],remembered=[[1,1,0]])
        d.live_floor.current=floor
        for service in (d.routes,d.follow):
            service.occupancy=nav
            self.assertNotIn('navigation',d.telemetry())
            for data in [d.telemetry(compact=True),d.telemetry(viewer=True)]:
                self.assertIs(data['mapping']['floor'],floor)
                self.assertIs(data['navigation'],nav)
                self.assertEqual(len(data['lidar']['points']),235)
            service.occupancy=None
            self.assertNotIn('navigation',d.telemetry(compact=True))
        d.follow.occupancy=nav
        d.map_reset['pending']=True
        reset=d.telemetry(compact=True)
        self.assertIsNone(reset['mapping']['floor'])
        self.assertNotIn('navigation',reset)

    def test_real_worker(self):
        floor=LiveFloor()
        stop=threading.Event()
        def next_scan(last):
            sid=(last or 0)+1
            ms=10000+100*sid
            if sid==12:
                stop.set()
                return
            floor.changed.set()
            return dict(clock_ms=ms+50,lidar=dict(id=sid,points=[[0,3,45]],stamp=ms/1000),
                        mapping=dict(wheels_online=True,odom_pose=[0,0,0],reset=dict(ticket=4),
                                     pose_stamp_ms=ms,odom_stamp_ms=ms))
        floor.changed.set()
        floor._collect(['node',str(Path(__file__).with_name('floor_worker.js'))],next_scan,stop)
        self.assertEqual(floor.read(4,11,11200)['points'],[[3.051,-.009]])
        self.assertIsNone(floor.read(4,10,11200))
        self.assertIsNone(floor.read(5,11,11200))
        self.assertIsNone(floor.read(4,11,11500))
