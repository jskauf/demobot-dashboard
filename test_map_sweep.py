import json
import math
from pathlib import Path
import threading
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from map_sweep import MapSweep, NeedsSeed, panorama
import test_map_matching as fixtures
from map_matching import match_scan

class Bot:
    def __init__(self,case):
        self.time=1000.
        self.angle=self.velocity=0.
        self.armed=False
        self.log=[]
        self.case=case
        self.geo=json.loads(Path('geometry.json').read_text())
        self.runner=MapSweep(threading.RLock(),self.inputs,self.drive,self.send,lambda **x: None)
    def inputs(self):
        drive={'online':True,'armed':self.armed,'level':0,'rpm_stamp_ms':self.time*1000-100,'rpm':[-6,6] if self.velocity else [0,0]}
        scan={'points':[[d%360,2,10] for d in range(-69,70,2)],'id':int(self.time*10),'stamp':self.time-.1}
        data={'drive':drive,'lidar':scan,'ros':{'online':True},'ultrasonic':{str(i):{'state':'live','meters':2} for i in range(5)},
              'mapping':{'id':1,'odom_pose':[0,0,math.remainder(self.angle,math.tau)],'reset':{'pending':False},'wheels_online':True,'wheel_stamp_ms':drive['rpm_stamp_ms'],'odom_stamp_ms':self.time*1000-100}}
        gyro={'yaw':self.angle,'stamp':self.time,'rate':self.velocity,'epoch':99}
        if self.case=='old_rpm' or self.case=='phase' and self.time<1002:
            drive['rpm_stamp_ms']=self.time*1000-410
        if self.case=='stuck_feedback':
            data['mapping']['wheel_stamp_ms']=1000000
        if self.case=='far':
            data['ultrasonic']['3']={'state':'out_of_range','limit':'far','raw_um':7941068,'meters':None}
        if self.case=='blocked': data['ultrasonic']['0']['meters']=.32
        if self.case=='missing': data['ultrasonic']['4']['state']='out_of_range'
        if self.angle>.32:
            if self.case=='obstacle':scan['points'].append([0,.43,10])
            if self.case=='stale':gyro['stamp']-=1
            if self.case=='estop':drive['estop']=True
            if self.case=='owner':drive['driver']='remote'
            if self.case=='epoch':gyro['epoch']+=1
        return data,gyro,self.geo
    def drive(self,path,args=None):
        self.log.append(path)
        if path=='/stop':self.armed=False;self.velocity=0
        if path=='/arm':
            if self.case=='phase':assert self.time >= 1002
            self.armed=True
        return 200,self.inputs()[0]['drive']
    def send(self,owner,w):
        assert self.armed and w in (0,-.5,-.25)
        self.velocity=-w*.57
        return 200,{'mine':True,'armed':True}
    def sleep(self,dt):
        if self.case!='stall': self.angle+=self.velocity*dt
        self.time+=dt
        if self.case=='cancel' and self.angle>.1:self.runner.cancel()
        if self.case!='timeout' or self.angle<.2:self.runner.beat('a'*32)
    def simulate(self):
        clock=SimpleNamespace(time=lambda:self.time,monotonic=lambda:self.time,sleep=self.sleep)
        with patch('map_sweep.time',clock),patch('map_sweep.match_scan',return_value={'status':'matched','pose':[2,1,0]}) as match:
            self.runner.request('a'*32)
            value=self.runner.run(None)
            assert len(match.call_args.args[1]['points'])>=100
            return value.pose

class TestSweep(unittest.TestCase):
    def test_complete(self):
        b=Bot('ok')
        self.assertEqual(b.simulate(),[2,1,0])
        self.assertFalse(b.armed)
        self.assertEqual(b.log,['/status','/arm','/stop'])
        self.assertAlmostEqual(b.angle,math.tau,delta=.025)
        print('Simulation:',round(math.degrees(b.angle),1),'degrees,',round(b.time-1000,1),'seconds')
    def test_guard(self):
        for why in ['blocked','missing','estop','obstacle','stale','timeout','cancel','stall','epoch','owner']:
            with self.subTest(why=why):
                b=Bot(why)
                with self.assertRaises(NeedsSeed): b.simulate()
                self.assertFalse(b.armed)
                if why in ['blocked','missing']:self.assertEqual(b.log,[])
                else:self.assertEqual(b.log[-1],'/stop')
                self.assertLess(b.angle,.6)
    def test_fresh_wheel_phase_before_and_after_arm(self):
        self.assertEqual(Bot('phase').simulate(), [2,1,0])
        for case in ('old_rpm', 'stuck_feedback'):
            b=Bot(case)
            with self.assertRaisesRegex(NeedsSeed, 'wheel'):
                b.simulate()
            self.assertFalse(b.armed)
            self.assertEqual(b.angle, 0)
            self.assertEqual(b.log, [] if case=='old_rpm' else ['/status','/arm','/stop'])

    def test_turn_clearance_at_actual_sensor_offsets(self):
        from map_sweep import vet
        b = Bot('ok')
        data,gyro,layout = b.inputs()
        body = max(math.hypot(*point) for point in layout['footprint'])
        self.assertAlmostEqual(body,.396807,places=5)
        data['ultrasonic']['2']['meters'] = .436752
        data['lidar']['points'].append([29.8,.491,47])
        vet(data,gyro,layout,b.time,b.time)
        for margin in [.099, .101]:
            r = body + margin
            data['lidar']['points'][-1] = [0,math.sqrt(r*r-layout['lidar']['y']**2)-layout['lidar']['x'],30]
            if margin < .1:
                with self.assertRaisesRegex(NeedsSeed,'LiDAR'): vet(data,gyro,layout,b.time,b.time)
            else: vet(data,gyro,layout,b.time,b.time)
        for margin in [.099, .101]:
            r = body + margin
            sensor = layout['ultrasonic'][1]
            data['ultrasonic']['1']['meters'] = math.sqrt(r*r-sensor['y']**2)-sensor['x']
            if margin < .1:
                with self.assertRaisesRegex(NeedsSeed,'Front center'): vet(data,gyro,layout,b.time,b.time)
            else: vet(data,gyro,layout,b.time,b.time)

    def test_far_echo_does_not_block_turn(self):
        b = Bot('far')
        self.assertEqual(b.simulate(),[2,1,0])
        self.assertAlmostEqual(b.angle,math.tau,delta=.025)
        self.assertFalse(b.armed)

    def test_far_is_distinct_from_near_missing_and_faults(self):
        from map_sweep import vet
        b = Bot('far')
        data,gyro,layout = b.inputs()
        data['ultrasonic']['0'] = dict(data['ultrasonic']['3'])
        vet(data,gyro,layout,b.time,b.time)
        data['ultrasonic']['4']['meters'] = .08
        with self.assertRaisesRegex(NeedsSeed,'Rear left'):
            vet(data,gyro,layout,b.time,b.time)
        data['ultrasonic']['4']['meters'] = 2.
        for bad in [{}, {'state':'out_of_range','limit':'near','raw_um':12000},
                    {'state':'out_of_range','limit':'far','raw_um':0xffffff},
                    {'state':'out_of_range','limit':'far','raw_um':12000},
                    {'state':'no_echo'}, {'state':'unavailable'}]:
            data['ultrasonic']['3'] = bad
            with self.assertRaisesRegex(NeedsSeed,'Rear right'):
                vet(data,gyro,layout,b.time,b.time)
        data['ultrasonic']['3'] = dict(data['ultrasonic']['0'])
        data['lidar']['points'].append([0,.25,20])
        with self.assertRaisesRegex(NeedsSeed,'LiDAR'):
            vet(data,gyro,layout,b.time,b.time)

    def test_real_matcher(self):
        f=fixtures.SavedMapMatchTest()
        f.setUp()
        views=[]
        h=f.local[2]
        for i in range(9):
            f.local[2]=h+i*math.pi/4
            views.append((f.local[2],f.raycast()))
        lidar,layout=panorama(views,f.local[2],f.geometry)
        result=match_scan(f.grid(False),lidar,layout)
        self.assertEqual(result['status'],'matched',result)
        self.assertLess(math.dist(result['pose'][:2],f.expected()[:2]),.08)
        self.assertLess(abs(math.remainder(result['pose'][2]-f.expected()[2],math.tau)),.08)
        self.assertNotEqual(match_scan(f.grid(True),lidar,layout)['status'],'matched')
