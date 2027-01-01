from pathlib import Path
import json
import tempfile
import unittest
from unittest.mock import patch
from map_autosave import Autosave, INTERVAL, KEEP_PREVIOUS, MARKER, retain, candidate


class TestAuto(unittest.TestCase):
    def setUp(self):
        td=tempfile.TemporaryDirectory()
        self.addCleanup(td.cleanup)
        self.root=Path(td.name)
        self.old='a'*32
        self.new='b'*32
        self.row=dict(id=self.old,name='Floor',savedMs=800000,backup=False)
        self.maps=dict(activeId=self.old,selectedId=self.old,navigationBlocked=False,operation={'state':'done'},
                       maps=[self.row],localization={'state':'agree'})
        self.packet=dict(clock_ms=1200000,ros={'online':True},lidar={'stamp':1200},
                         mapping=dict(id=701,pose=[1,2,0],pose_stamp_ms=1199900,
                                      wheels_online=True,reset={'ticket':12,'pending':False}),
                         drive=dict(online=True,armed=False,rpm_stamp_ms=1199900,rpm=[0,0]))
        self.tile=dict(id=701,width=1,height=1,resolution=.01,origin=[0,0,0],png='changed')
        self.busy=dict(running=False,enabled=False,active=False)
        self.posts=[]
        self.watch=Autosave(self.root,self.api)
        self.add(self.row,dict(self.tile,png='original'))

    def add(self,meta,tile):
        folder=self.root/meta['id']
        folder.mkdir()
        (folder/'meta.json').write_text(json.dumps(meta))
        (folder/'preview.json').write_text(json.dumps(tile))
        for suffix in ('data','posegraph'):
            (folder/('graph.'+suffix)).write_text('graph')

    def api(self,path,body=None):
        if body is not None:
            self.assertEqual(path,'maps/save')
            self.posts.append(body)
            row=dict(self.row,id=self.new,savedMs=1200000)
            self.add(dict(row,replaces=self.old),self.tile)
            self.maps.update(activeId=self.new,selectedId=self.new,maps=[row],operation=dict(state='done',action='save',id=self.new))
            return dict(state='working',action='save')
        return {'maps':self.maps,'telemetry':self.packet,'map':self.tile}.get(path,self.busy)

    def test_changed_map_saved_once_and_previous_preserved(self):
        self.watch.tick(0)
        self.watch.tick(7)
        self.assertFalse(self.posts)
        self.assertEqual(self.watch.tick(9),self.new)
        self.assertTrue((self.root/self.new/MARKER).exists())
        self.assertTrue((self.root/self.old/'graph.posegraph').exists())
        self.watch.tick(10+INTERVAL)
        self.watch.tick(25+INTERVAL)
        self.assertEqual(self.posts,[dict(id=self.old,savedMs=self.row['savedMs'])])

    def test_skips_identical_map_after_restart(self):
        self.tile.update(png='original')
        self.watch.tick(0); self.watch.tick(10)
        self.tile['id']=self.packet['mapping']['id']=702
        self.watch.tick(20);self.watch.tick(30)
        self.assertFalse(self.posts)

    def test_route_voice_follow_wait_for_park(self):
        for i,k in enumerate(self.busy):
            self.busy[k]=True
            self.watch.tick(20*i);self.watch.tick(20*i+10)
            self.busy[k]=False
        self.assertFalse(self.posts)
        self.watch.tick(70);self.watch.tick(80)
        self.assertEqual(len(self.posts),1)

    def test_armed_at_zero_rpm_resets_quiet_window(self):
        drive=self.packet['drive']
        self.watch.tick(0)
        drive['armed']=True
        self.watch.tick(9)
        self.watch.tick(20)
        drive['armed']=False
        self.watch.tick(21)
        self.assertFalse(self.posts)
        self.assertEqual(self.watch.tick(30),self.new)

    def test_arm_during_fingerprint_rejects_last_check(self):
        self.watch.tick(0)
        def arm_during_api(path,body=None):
            if path=='map':
                self.packet['drive']['armed']=True
            return self.api(path,body)
        self.watch.api=arm_during_api
        self.watch.tick(10)
        self.assertFalse(self.posts)

    def test_missing_armed_does_not_confirm_park(self):
        del self.packet['drive']['armed']
        self.assertIsNone(candidate(self.maps,self.packet))

    def test_unverified_motion_lost_driver_stale_drift_do_not_save(self):
        for doc,key,value in [(self.maps,'navigationBlocked',True),(self.maps,'driftConfirmed',True),
            (self.maps,'activeId',None),(self.maps,'operation',{'state':'working'}),
            (self.maps,'localization',dict(drift=True)),(self.maps,'localization',dict(ambiguous=True)),
            (self.packet['drive'],'armed',None),(self.packet['drive'],'follow_active',True),
            (self.packet['drive'],'rpm',[1,1]),(self.packet['drive'],'driver','web:owner'),
            (self.packet['drive'],'rpm_stamp_ms',100),(self.packet['mapping'],'wheels_online',False),
            (self.packet['mapping'],'pose_stamp_ms',0),(self.packet['lidar'],'stamp',800)]:
            with patch.dict(doc,{key:value}):
                self.assertIsNone(candidate(self.maps,self.packet),key)

    def test_new_manual_save_resets_timer(self):
        self.row['savedMs']=1199000
        self.watch.tick(0);self.watch.tick(9)
        self.assertFalse(self.posts)

    def test_motion_during_quiet_window_and_disk_space_defer(self):
        self.watch.tick(0)
        self.packet['mapping']['pose']=[1.1,2,0]
        self.watch.tick(9)
        with patch('map_autosave.shutil.disk_usage') as disk:
            disk.return_value.free=0
            with self.assertRaises(ValueError):
                self.watch.tick(20)
        self.assertFalse(self.posts)

    def test_retention_only_automatic_graph_pairs(self):
        parent=self.old
        ids=[]
        for i in range(9):
            k=f'{i:032x}'
            self.add(dict(self.row,id=k,replaces=parent,savedMs=i),self.tile)
            (self.root/k/MARKER).write_text(json.dumps(dict(id=k,parent=parent,savedMs=i)))
            parent=k
            ids.append(k)
        (self.root/'trusted-reference.json').write_text(json.dumps(dict(id=ids[1])))
        (self.root/'recovery.json').write_text(json.dumps(dict(id=ids[2])))
        retain(self.root,ids[-1])
        self.assertTrue((self.root/self.old/'graph.data').exists())
        for k in ids:
            self.assertTrue((self.root/k/'meta.json').exists())
            keep=k in ids[-(KEEP_PREVIOUS+1):] or k in ids[1:3]
            for suffix in ('data','posegraph'):
                self.assertEqual((self.root/k/('graph.'+suffix)).exists(),keep)
