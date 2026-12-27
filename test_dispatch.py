"""Real Follow supervisor + worker with deterministic inputs and a fake drive."""
import unittest
from unittest.mock import patch
from test_retry_v3 import PacedSim, service

class ReceiptSim(PacedSim):
    def wait(self, seconds):
        self.t+=round(seconds*1000)
        if self.i*PERIOD>=2000:self.f.stop('End simulation')
        elif self.i%3==0:assert self.beat()==200
    def packet(self, last):
        p=super().packet(last)
        # 10 Hz LiDAR, 10 Hz wheel feedback, variable control, 5 Hz tag
        p['sensors']['drive']['rpm_sample_id']=self.i*PERIOD//100+1
        p['sensors']['lidar'].update(id=self.i*PERIOD//100+1,stamp=(self.wall()-60-(self.i*PERIOD)%100)/1000)
        return p

# Count only frames captured after enable, allowing the 35 ms pipeline delay.
PERIOD=service.FOLLOW_PERIOD_MS
FIRST=35//PERIOD+4
# From rest, the acceleration slew limit is 16 normalized units/s².
FIRST_STEP=16*(PERIOD/1000)**2

class TestDispatch(unittest.TestCase):
    def run_sim(self, init):
        s=ReceiptSim()
        with patch.object(service,'mono',lambda:s.t),patch.object(service,'wall',s.wall):
            self.assertEqual(s.start(),200)
            self.assertEqual(s.beat(),200)
            init(s)
            s.run()
        return s,{e['seq']:e for e in s.f.events if 'seq' in e}

    def test_grid_substitution_cannot_bank_a_ramp(self):
        for hold in (1,7,1500//PERIOD):
            def start(s):s.f.latest_grid=lambda _data:False if FIRST<=s.i<FIRST+hold else None
            s,events=self.run_sim(start)
            self.assertEqual(s.moving()[0],FIRST+hold)
            self.assertAlmostEqual(events[FIRST+hold]['v'],FIRST_STEP)
            for n in range(FIRST,FIRST+hold):
                self.assertGreater(events[n]['requestedV'],0)
                self.assertEqual((events[n]['v'],events[n]['leaseMs']),(0,0))
            if hold*PERIOD==1500:self.assertEqual(s.f.status()['reason'],'End simulation')

    def test_stall_requires_accepted_motion_and_survives_repeated_holds(self):
        def block(s):s.f.latest_grid=lambda _:False
        s,events=self.run_sim(block)
        self.assertEqual(s.moving(),[])
        self.assertEqual(s.f.status()['reason'],'End simulation')
        self.assertGreater(len(events),30)
        def occasional(s):s.f.latest_grid=lambda _:False if s.i%4==0 else None
        s,events=self.run_sim(occasional)
        self.assertIn('pose did not advance',s.f.status()['reason'])
        # The stall fires on the first accepted interval strictly past 1.2 s.
        self.assertEqual(len(s.moving())*PERIOD, 1200 + PERIOD)
        self.assertGreater(len(events),30)

    def test_final_drive_hold_cannot_bank_motion(self):
        def init(s):
            original=s.f.send
            def send(cmd,grid,ticket):
                if 3<=s.i<=12:
                    code,ack=original(dict(cmd,v=0,w=0),grid,ticket)
                    return code,dict(ack,held_for_grid=True)
                return original(cmd,grid,ticket)
            s.f.send=send
        s,events=self.run_sim(init)
        self.assertEqual(s.moving()[0],13)
        self.assertAlmostEqual(events[13]['v'],FIRST_STEP)
        self.assertEqual(events[12]['reason'],'Rechecking new map')

    def test_no_movement_on_missing_or_out_of_order_receipt(self):
        for missing in (True,False):
            def init(s):
                send=s.f._exchange
                def exchange(proc,p,timeout):
                    if p.get('seq')==FIRST+1:
                        if missing: p.pop('dispatch')
                        else:p['dispatch']['seq']-=1
                    return send(proc,p,timeout)
                s.f._exchange=exchange
            s,events=self.run_sim(init)
            self.assertEqual(s.moving(),[FIRST])
            self.assertFalse(s.f.status()['active'])
            self.assertIsNone(s.token)
            self.assertTrue(s.commands[-1][1]['end_follow'])

    def test_frozen_wheels_with_accepted_commands_still_stop(self):
        s,events=self.run_sim(lambda s:None)
        self.assertIn('pose did not advance',s.f.status()['reason'])
        # The stall fires on the first accepted interval strictly past 1.2 s.
        self.assertEqual(len(s.moving())*PERIOD, 1200 + PERIOD)
        self.assertEqual(s.moving()[0],FIRST)
        self.assertIsNone(s.token)
