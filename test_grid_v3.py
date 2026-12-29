"""Offline parity checks for direct Follow's native occupancy crop."""
import base64
import importlib.util
import json
import math
from pathlib import Path
import random
import shutil
import subprocess
import threading
import time
import unittest
import zlib

ROOT = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location('grid_under_test', ROOT / 'follow_grid.py')
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)
crop_grid = module.crop_grid


def pack(data):
    return base64.b64encode(zlib.compress(data, 1)).decode('ascii')


def grid(width, height, yaw=0, resolution=.01):
    return dict(id=77, width=width, height=height, resolution=resolution,
                origin=[-2.51, 3.117, yaw], cells=pack(bytes(width*height)))


def position(g, x, y):
    ox, oy, yaw = g['origin']
    c, s = math.cos(yaw), math.sin(yaw)
    return [ox + g['resolution']*(x*c-y*s), oy + g['resolution']*(x*s+y*c), -.84]


def decoded(g):
    return zlib.decompress(base64.b64decode(g['cells'], validate=True))


class CropTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which('node'), 'Node required')
    def test_background_window_expires_on_reset_replacement_and_travel(self):
        from follow_service import FollowService
        cache=module.FollowWindows()
        closed=threading.Event()
        thread=threading.Thread(target=cache.run,args=(ROOT,shutil.which('node'),closed,FollowService._exchange))
        thread.start()
        try:
            g=grid(700,701)
            p=position(g,350,350)
            cache.offer(g,p,4)
            deadline=time.monotonic()+2
            while cache.ready is None and time.monotonic()<deadline:
                time.sleep(.01)
            self.assertIn('prepared',cache.window(g,p,4))
            self.assertIn('cells',cache.window(g,p,5))
            self.assertIn('cells',cache.window(dict(g),p,4))
            self.assertIn('cells',cache.window(g,position(g,410,350),4))
        finally:
            closed.set()
            thread.join(2)
        self.assertFalse(thread.is_alive())

    def test_native_pivot_includes_tangent_cells_and_unknowns(self):
        for yaw in (0,1.13,-.72):
            g=grid(200,190,yaw)
            p=position(g,100,100)
            self.assertFalse(module.clear_pivot(g,p,.48))
            g.update(raw_cells=bytes(200*190))
            self.assertTrue(module.clear_pivot(g,p,.48))
            self.assertFalse(module.clear_pivot(g,position(g,48,90),.48))
            for x,y,v,clear in [(51,100,255,False),(100,148,100,False),(100,99,17,False),
                                (135,135,100,True),(134,133,255,False)]:
                cells=bytearray(200*190)
                cells[y*200+x]=v
                g['raw_cells']=bytes(cells)
                self.assertEqual(module.clear_pivot(g,p,.48),clear)

    def test_cached_bytes_are_not_serialized_or_inflated_again(self):
        g = grid(2048, 1600)
        pose = position(g, 891.4, 798.1)
        expected = crop_grid(g, pose)
        g['raw_cells'] = decoded(g)
        del g['cells']
        out = crop_grid(g, pose)
        self.assertEqual(expected, out)
        self.assertNotIn('raw_cells', out)
        self.assertEqual(json.loads(json.dumps(out)), out)
        self.assertLess(out['width']*out['height'], 200000)
        self.assertEqual(out['crop_center'], pose[:2])
        self.assertEqual(out['stride'], 4)
        self.assertEqual(out['id'], g['id'])

    def test_rotated_origins_alignment_and_partial_native_edges(self):
        for w,h,s in ((639,581,1),(641,583,2),(1285,925,3),(2047,1085,4)):
            g = grid(w,h,yaw=-.86)
            source = bytes(range(256))*(w*h//256+1)
            g['raw_cells'] = source[:w*h]
            for x,y in ((.1,.2),(w-.7,h-1.4),(w/2,h/2),(w+.2,h/2)):
                with self.subTest(width=w,x=x,y=y):
                    out=crop_grid(g, position(g,x,y))
                    ox,oy=out['crop_offset']
                    cw,ch=out['width'],out['height']
                    self.assertEqual(out['stride'],s)
                    self.assertEqual(ox%s,0)
                    self.assertEqual(oy%s,0)
                    self.assertEqual(out['source_size'],[w,h])
                    self.assertTrue(ox+cw==w or cw%s==0)
                    self.assertTrue(oy+ch==h or ch%s==0)
                    self.assertEqual(out['origin'][2],g['origin'][2])
                    for a,b in zip(out['origin'][:2],position(g,ox,oy)):
                        self.assertAlmostEqual(a,b,12)
                    data=decoded(out)
                    self.assertEqual(len(data),cw*ch)
                    for row in range(ch):
                        first=(oy+row)*w+ox
                        self.assertEqual(data[row*cw:(row+1)*cw],source[first:first+cw])
                    if x>w-1 and y>h-2:
                        self.assertEqual((ox+cw,oy+ch),(w,h))

    def test_crop_covers_full_direct_reach_plus_native_gap_halo(self):
        for step in (.01,.021,.05,.20):
            g = grid(1933, 1001, yaw=.35, resolution=step)
            x,y=1024.76,499.61
            out = crop_grid(g,position(g,x,y))
            ox,oy=out['crop_offset']
            pad=min(x-ox,y-oy,ox+out['width']-x,oy+out['height']-y)
            reach=(.85 + .13 + .46 + out['crop_radius'])/step
            self.assertGreaterEqual(pad, reach+5+2*out['stride'])

    def test_invalid_or_truncated_input_fails_closed(self):
        g=grid(32,35)
        for changes in (dict(width=0),dict(height=2049),dict(origin=[1,2,float('nan')]),
                        dict(resolution=.009),dict(raw_cells=bytes(32*35-1)),dict(cells='not base64'),
                        dict(cells=pack(bytes(32*35+1))),dict(cells=g['cells'][:-4])):
            with self.assertRaises((ValueError,zlib.error)):
                crop_grid(dict(g,**changes),[0,0,0])
        for pose in (None,[],[0,0,float('inf')],[False,2,3]):
            with self.assertRaises(ValueError):
                crop_grid(g,pose)


# Exercise the production grid decoder and planner. Compare all complete cells
# except the outer artificial halo. True map edges must match right up to the
# last complete stride. Also compare the planner's exact answer near the
# maximum allowed displacement from the original window center.
NODE_PARITY = r"""
const fs = require('node:fs');
const assert = require('node:assert/strict');
const {unpackGrid,prepareWindow} = require('./follow_runner.js');
const {createWaypointPlanner} = require('./web/map.js');
const layout = require('./geometry.json');
const fixtures=JSON.parse(fs.readFileSync(0,'utf8'));
for (const {source,local,pose,obstacles=[]} of fixtures) {
  const full = unpackGrid(source), crop = unpackGrid(local);
  const cached={...local,prepared:prepareWindow(local)};
  delete cached.cells;
  assert.deepEqual(unpackGrid(cached),crop);
  assert.throws(()=>unpackGrid({...cached,id:local.id+1}));
  assert.throws(()=>unpackGrid({...cached,prepared:{...cached.prepared,bytes:'eA=='}}));
  assert.equal(crop.step,full.step);
  assert.equal(crop.detail,full.detail);
  const [x0,y0]=local.crop_offset, stride=local.stride;
  for(let y=0;y<crop.height;y++) for(let x=0;x<crop.width;x++) {
    if ((x0>0 && x*stride<5) || (y0>0 && y*stride<5) ||
        (x0+local.width<source.width && local.width-(x+1)*stride<5) ||
        (y0+local.height<source.height && local.height-(y+1)*stride<5)) continue;
    const i=y*crop.width+x, j=(y0/stride+y)*full.width+x0/stride+x;
    assert.equal(crop.free[i],full.free[j]);
    assert.equal(crop.unknown[i],full.unknown[j]);
  }
  const a=createWaypointPlanner(), b=createWaypointPlanner();
  a.prepare(full,true); b.prepare(crop,true);
  function compare(q) {
    const {blocker:first,...base}=a.plan(q), {blocker:second,...candidate}=b.plan(q);
    assert.deepEqual(candidate,base);
    assert.equal(first?.source,second?.source);
    if(first?.cell) {
      // Coordinates of the cell index are relative to the planner's grid.
      // Its center in world space is independent of the crop.
      assert.deepEqual(second.cell.map((x,i)=>x+local.crop_offset[i]/stride),first.cell);
    }
    for(const key of ['x','y','alongM','lateralM','distanceM']) {
      if(typeof first?.[key]==='number') assert.ok(Math.abs(first[key]-second[key])<1e-9);
    }
  }
  for (let j=0;j<12;j++) {
    const theta=j===0?pose[2]:j*Math.PI/6+.043, r=j===0?0:local.crop_radius;
    const x=pose[0]+r*Math.cos(theta), y=pose[1]+r*Math.sin(theta);
    for(const aim of [0,1,-1]) {
      const q={pose:[x,y,theta],radius:.452,footprint:layout.footprint,
        obstacles,remembered:[],aim,error:aim*.14,tracking:true,tag:true,
        allowApproach:true,directOnly:true,advance:.85};
      compare(q);
      q.remembered=[[x+.51,y+.05,0,'LiDAR']];
      compare(q);
    }
  }
}
"""


@unittest.skipUnless(shutil.which('node'),'Local Node runtime required')
class PlannerTests(unittest.TestCase):
    def compare(self, fixtures):
        check=subprocess.run(['node','-e',NODE_PARITY], cwd=ROOT, text=True,
                             input=json.dumps(fixtures), capture_output=True, timeout=15)
        self.assertEqual(check.returncode,0,check.stderr)

    def test_identical_grants_and_native_masks(self):
        rng=random.Random(48)
        fixtures=[]
        for w,h in [(589,627),(875,643),(1493,951),(1957,1087)]:
            for x,y in [(w//2,h//2),(w-56,h-98)]:
                g=grid(w,h,yaw=rng.uniform(-math.pi,math.pi))
                data=bytearray(w*h)
                # Real edges, isolated unknowns, multi-cell gaps, and the
                # full-map red-channel free/blocked cut at 16/17.
                for dx,dy,c in [(28,0,255),(-42,20,255),(-43,20,255),
                                (31,52,16),(34,-91,17),(0,-32,255)]:
                    data[(y+dy)*w+x+dx]=c
                for _ in range(250):
                    data[rng.randrange(w*h)]=rng.choice([0,16,17,76,100,255])
                data[2*w+1]=data[(h-2)*w+w-6]=255
                g['cells']=pack(data)
                pose=position(g,x+.29,y+.37)
                fixtures.append(dict(source=g,local=crop_grid(g,pose),pose=pose))
        self.compare(fixtures)

    def test_recorded_floor_revisions_with_measured_poses(self):
        path=ROOT.parent/'run2'
        files=[('map.json','red.bin'),('grid-82459.json','sample.bin')]
        if not all((path/name).is_file() for name in ['sensor.jsonl',*sum(files,())]):
            self.skipTest('Optional run2 capture is not bundled with the firmware')
        readings=[json.loads(line) for line in (path/'sensor.jsonl').read_text().splitlines()]
        mount=json.loads((ROOT/'geometry.json').read_text())['lidar']
        fixtures=[]
        for metadata,red_path in files:
            meta=json.loads((path/metadata).read_text())
            g=meta.get('map',meta)
            g.pop('png')
            # These recordings contain exactly three classes, so the native
            # cells can be recovered from the display channel without loss.
            w,h=g['width'],g['height']
            red=(path/red_path).read_bytes()
            self.assertEqual(set(red), {18,40,177})
            self.assertEqual(len(red), w*h)
            native=red.translate(bytes.maketrans(bytes([18,40,177]),bytes([255,100,0])))
            g['cells']=pack(b''.join(native[i:i+w] for i in range(w*(h-1),-1,-w)))
            samples=[row for row in readings if row['grid']==g['id']]
            self.assertTrue(samples)
            for sample in samples:
                pose=sample['pose']
                x,y,yaw=pose
                c,s=math.cos(yaw),math.sin(yaw)
                obstacles=[]
                for angle,r,*_ in sample['points']:
                    if not .12<=r<2.5 or any(a<=angle<=b for a,b in mount['wheel_masks_deg']):
                        continue
                    ray=math.radians(mount['yaw_deg']-angle)
                    u=mount['x']+r*math.cos(ray)
                    v=mount['y']+r*math.sin(ray)
                    obstacles.append([x+c*u-s*v,y+s*u+c*v,0,'LiDAR'])
                fixtures.append(dict(source=g,local=crop_grid(g,pose),pose=pose,obstacles=obstacles))
        self.compare(fixtures)


if __name__=='__main__':
    unittest.main()
