import math
import time
import unittest
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch, Mock
from dataclasses import replace
from test_map_sweep import Bot
import test_map_library
from map_sweep import NeedsSeed, TurnEnd
from search_return import SearchPlan, same_scene


class SearchBot(Bot):
    def send(self, owner, w):
        assert self.armed and w in (0, -.5, -.25, .25, .5)
        self.velocity = -w*.57
        return 200, {'mine':True, 'armed':True}

    @contextmanager
    def setup_search(self):
        # Start and renew the lease on the same clock, even on a freshly booted Pi.
        clock = SimpleNamespace(time=lambda: self.time, monotonic=lambda: self.time, sleep=self.sleep)
        with patch('map_sweep.time', clock):
            self.runner.request('a'*32)
            self.start = TurnEnd(0., 99, [0,0,0], self.time, self.inputs()[0]['lidar'])
            yield


class Turns(unittest.TestCase):
    def test_both_directions_stop_between_and_return(self):
        for delta in (-math.pi/4, math.pi/2):
            b=SearchBot('ok')
            with b.setup_search():
                *_,end = b.runner.search_turn(delta,b.start,'Searching')
                self.assertFalse(b.armed)
                self.assertAlmostEqual(b.angle,delta,delta=.02)
                *_,back = b.runner.search_turn(-end.yaw,end,'Returning')
                self.assertAlmostEqual(back.yaw,0.,delta=.02)
                self.assertFalse(b.armed)
                self.assertEqual(b.log, ['/status','/arm','/stop']*2)
                b.runner.cancel()
                self.assertFalse(b.runner.searching)

    def test_cancel_before_return(self):
        for cancel in ('stop','expiry','moved','gyro'):
            b=SearchBot('ok')
            with b.setup_search():
                *_,end=b.runner.search_turn(-.78,b.start,'Searching')
                if cancel=='stop':b.runner.cancel()
                if cancel=='expiry':b.time+=2
                if cancel=='moved':b.angle+=.1
                if cancel=='gyro':end=replace(end,epoch=33)
                with self.assertRaises(NeedsSeed):
                    b.runner.search_turn(.78,end,'Returning')
                self.assertEqual(b.log.count('/arm'),1)
                self.assertFalse(b.armed)

    def test_interlocks(self):
        for reason in ('obstacle','estop','stale','cancel','stall','timeout','blocked','owner','epoch'):
            b=SearchBot(reason)
            with b.setup_search(),self.assertRaises(NeedsSeed):
                b.runner.search_turn(.8,b.start,'Searching')
            self.assertFalse(b.armed)
            self.assertLess(b.angle,.5)

    def test_scene_and_bounds(self):
        b=SearchBot('ok')
        with b.setup_search():
            self.assertTrue(same_scene(b.start.scan,b.start.scan,b.geo))
            self.assertFalse(same_scene(b.start.scan,{'points':[]},b.geo))
            for delta in (math.nan,0.,1.6,-1.6):
                with self.assertRaises(NeedsSeed):b.runner.search_turn(delta,b.start,'Searching')
            self.assertEqual(b.log,[])


class Searches(unittest.TestCase):
    setUp=test_map_library.LibraryTests.setUp
    open=test_map_library.LibraryTests.open
    start=test_map_library.LibraryTests.start

    def plan(self):
        lib=self.library
        target=self.start('save',{'name':'Main'})['id']
        lib.active_id=None
        lib.unverified=True
        lib.instance='ros'
        lib.sweep=Mock()
        parked = {'wheels_online': True, 'odom_pose': [0,0,0], 'odom_stamp_ms': 10000}
        lib.fresh_scan = Mock(return_value=({}, parked, {'stamp': 10.}, {}))
        lib.operation.update(state='needs_seed',id=target)
        lib.search_plan=SearchPlan(target,'ros',TurnEnd(0.,99,[0,0,0],time.monotonic(),{}),-.78,[0,0,0],None)
        return dict(id=target,scanKey='a'*32,search=True)

    def test_only_one_explicit_current_request(self):
        req=self.plan()
        lib=self.library
        self.assertTrue(lib.status()['operation']['searchReady'])
        for bad in [dict(req,search=1),dict(req,scanKey=None),dict(req,seed=[1,2,3])]:
            with self.assertRaises(ValueError):lib.begin('load',bad)
        lib.instance='different'
        self.assertEqual(lib.begin('load',req)[0],409)
        lib.instance='ros'
        with patch('map_matching.prepare_map'),patch.object(SearchPlan,'locate',side_effect=NeedsSeed('blocked')):
            self.assertEqual(self.start('load',req)['state'],'needs_seed')
            self.assertEqual(lib.begin('load',req)[0],409)
            self.assertTrue(lib.blocked)
            lib.sweep.cancel.assert_called_once()
            lib.sweep.run.assert_not_called()

    def test_load_then_return_and_fail_closed(self):
        for failed in [False,True]:
            if failed:self.setUp()
            req=self.plan()
            lib=self.library
            order=[]
            def restored(*a,**kw):
                self.assertTrue(lib.blocked)
                order.append('restore')
            def back(*a):
                self.assertTrue(lib.blocked)
                order.append('return')
                if failed:raise NeedsSeed('Stop')
                lib.sweep.cancel()
            with patch('map_matching.prepare_map'),patch.object(SearchPlan,'locate',return_value=([1,2,3],None,lib.search_plan.start)),patch.object(lib,'restore',side_effect=restored),patch.object(SearchPlan,'return_to_start',side_effect=back):
                result=self.start('load',req)
                self.assertEqual(order,['restore','return'])
                self.assertEqual(lib.blocked,failed)
                self.assertEqual(result['state'],'needs_seed' if failed else 'done')

    def test_return_retains_distant_wall_mode_and_cleans_up(self):
        from map_alignment import WallMatch
        req=self.plan()
        lib=self.library
        evidence=WallMatch([1,2,3],'ros',[0,0,0],time.monotonic(),None)
        def back(*a):
            self.assertTrue(lib.wall_restore)
            raise NeedsSeed('cancelled')
        with patch('map_matching.prepare_map'),patch.object(SearchPlan,'locate',return_value=([1,2,3],evidence,lib.search_plan.start)),patch.object(lib,'restore'),patch.object(SearchPlan,'return_to_start',side_effect=back):
            self.assertEqual(self.start('load',req)['message'],'cancelled')
            self.assertFalse(lib.wall_restore)
            self.assertTrue(lib.blocked)
            self.assertTrue(lib.recovery.exists())
            self.assertFalse(lib.status()['operation'].get('searchReady'))

    def test_recovery_cannot_use_the_current_grid(self):
        req=self.plan()
        lib=self.library
        lib.recovery.write_text('{}')
        self.assertFalse(lib.status()['operation'].get('searchReady'))
        self.assertEqual(lib.begin('load',req)[0],409)
        lib.search_plan=replace(lib.search_plan,completed=object())
        self.assertTrue(lib.status()['operation']['searchReady'])
        lib.search_plan=replace(lib.search_plan,start=replace(lib.search_plan.start,finished=time.monotonic()-20))
        self.assertFalse(lib.status()['operation'].get('searchReady'))
