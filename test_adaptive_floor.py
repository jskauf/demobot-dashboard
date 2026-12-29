"""Offline coverage, save and time-alignment regression checks."""
from base64 import b64encode
from io import BytesIO
from pathlib import Path
import json
import math
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from adaptive_floor import FloorExtension, vetted_preview
from drift_review import Frame, at_scan_time
from map_library import MapLibrary
from map_matching import prepare_map
from wall_check import wall_check


def grid(known):
    return dict(free=np.full((401,401),known,dtype=bool),
                distance=np.full((401,401),.02 if known else .9,dtype=np.float32),
                res=.01, origin=[-2.,-2.,0.])


def sample(i, x=0.):
    geo=dict(footprint=[[.1,.1],[.1,-.1],[-.1,-.1],[-.1,.1]],
             lidar=dict(x=0.,y=0.,yaw_deg=0.,wheel_masks_deg=[]))
    scan=dict(id=i,stamp=10+i*.10,points=[[d,1.,28] for d in range(360)])
    return Frame(scan,geo,[x,0.,0.],[x,0.,0.])


def tile(extra=False):
    rgb=np.full((160,160,3),177,dtype=np.uint8)
    rgb[10:15,:]=40
    if extra:
        rgb[80,80]=40
        rgb[125,95]=40
    buf=BytesIO()
    Image.fromarray(rgb[::-1]).save(buf,format='PNG')
    return dict(width=160,height=160,resolution=.01,origin=[0,0,0],
                png=b64encode(buf.getvalue()).decode())


class FloorTests(unittest.TestCase):
    def test_requires_distinct_scan_times(self):
        ext=FloorExtension(grid(True))
        for i in (1,1,1,1,2,3,4):
            d=dict(state='unknown',drift=False)
            ext.observe(grid(False),sample(i),d)
            self.assertEqual(d['state'],'agree' if i==4 else 'unknown')
        self.assertEqual(d['source'],'saved-extension')

    def test_preserves_dissent_and_drift(self):
        ext=FloorExtension(grid(True))
        for i in range(1,10):
            state=['disagree','uncertain','unknown'][i%3]
            d=dict(state=state,drift=state=='unknown')
            ext.observe(grid(False),sample(i),d)
            self.assertEqual(d['state'],state)
            self.assertEqual(d['source'],'reference')
        for i in range(12,19):
            d=dict(state='unknown',drift=False)
            base=grid(False);base['free'][:,299:]=True
            ext.observe(base,sample(i),d)
            self.assertEqual(d['state'],'unknown')

    def test_witnesses_independent_poses_required(self):
        ext=FloorExtension(grid(False))
        for i in range(20):
            f=sample(i);ext.learn(np.array([[.805,.805]]*80),f)
        self.assertFalse(ext.confirmed)
        for i in range(2):
            ext.learn(np.array([[.555,.805]]),sample(i+20,.25))
        self.assertEqual(ext.confirmed,{(13,13)})

    def test_save_protects_raw_map_and_old_reference(self):
        parent='a'*32
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            (root/parent).mkdir()
            (root/'trusted-reference.json').write_text(json.dumps(dict(id=parent)))
            (root/parent/'meta.json').write_text(json.dumps(dict(id=parent,backup=False)))
            (root/parent/'preview.json').write_text(json.dumps(tile()))
            lib=MapLibrary(root,threading.RLock(),lambda:None,lambda a:'',lambda:None)
            lib.active_id=lib.selected_id=parent
            new=root/('b'*32)
            new.mkdir()
            (new/'meta.json').write_text(json.dumps(dict(id=new.name,replaces=parent,backup=False)))
            (new/'preview.json').write_text(json.dumps(tile(True)))
            with patch.object(lib,'save',return_value=(new,[0,0,0])):
                lib.run('save',parent,'floor',None,extension=(prepare_map(tile()),{(13,13)}))
            self.assertEqual(lib.operation['state'],'done')
            self.assertEqual(lib.reference_id(new.name),parent)
            self.assertEqual(lib.preview(new.name),tile(True))
            self.assertEqual(lib.preview(parent),tile())
            verified=prepare_map(lib.extension_preview(new.name))
            self.assertEqual(verified['distance'][80,80],0)
            self.assertGreater(verified['distance'][125,95],.12)
            self.assertEqual(verified['distance'][11,2],0)

    def test_scan_rewinds_only_wheel_motion_during_map_correction(self):
        a=dict(wheels_online=True,pose_stamp_ms=1000,odom_stamp_ms=1000,pose=[0,0,0],odom_pose=[0,0,0])
        b=dict(a,pose_stamp_ms=1050,odom_stamp_ms=1050,pose=[.07,0,0],odom_pose=[.02,0,0],
               map_odom_stamp_ms=1350,map_odom=[4,7,.5],
               _missed_odometry=[dict(odom_stamp_ms=1025,wheels_online=True,odom_pose=[.012,0,0])])
        aligned=at_scan_time(b,[a,b],1.025,.1)
        self.assertAlmostEqual(aligned['odom_pose'][0],.012)
        self.assertAlmostEqual(aligned['pose'][0],.062)
        self.assertEqual(aligned['pose_stamp_ms'],1025)
        b['_missed_odometry'][0]['wheels_online']=False
        self.assertIs(at_scan_time(b,[a,b],1.025,.1),b)

    def test_pose_alignment_and_wrap(self):
        def pose(t,x,yaw):
            return dict(wheels_online=True,pose_stamp_ms=t,odom_stamp_ms=t,
                        pose=[x,0,yaw],odom_pose=[x,0,yaw])
        a,b=pose(1000,.1,3.13),pose(1050,.12,-3.13)
        result=at_scan_time(b,[a,b],1.025)
        self.assertAlmostEqual(result['pose'][0],.11)
        self.assertAlmostEqual(abs(result['pose'][2]),math.pi)
        self.assertIs(at_scan_time(b,[a,b],1.07),b)
        b['pose'][0]=1.5
        self.assertIs(at_scan_time(b,[a,b],1.025),b)
        b['wheels_online']=False
        self.assertIs(at_scan_time(b,[a,b],1.025),b)
