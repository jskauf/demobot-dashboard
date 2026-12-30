"""Hardware-free tests of durable map proposals and publication guards."""
from base64 import b64encode, b64decode
import os
import queue
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import zlib

from floor_revision import Worker, enqueue_frame, _process, FRAME_AGE
from floor_updates import Edits, Evidence
from map_display import GridTile
from test_floor_updates import grid, sweep, geometry, at


def source(occupied=False):
    base = grid(occupied)
    raw = base['raw_cells']
    return dict(base, tile=GridTile(base, raw), cells=b64encode(zlib.compress(raw)).decode())


def dashboard():
    base = source()
    state = {'source_grid':(10,base), 'follow_grid':(11,dict(base,id=11))}
    d = SimpleNamespace(floor_frames=queue.Queue(maxsize=1), lock=threading.RLock(),
                        stop_event=threading.Event(), floor_edits=Edits(), robot_geometry=geometry,
                        map_library=SimpleNamespace(instance='a',active_id='b'),
                        map_reset=dict(ticket=3, pending=False), floor_trusted=Mock(return_value=True),
                        sample=lambda k, age:state[k], state=state, publish_grid=Mock())
    return d


class Guards(unittest.TestCase):
    def test_latest_only(self):
        d = dashboard()
        for j in range(15):
            enqueue_frame(d,3,sweep(j,.5),[0,0,0])
        self.assertEqual(d.floor_frames.qsize(),1)
        self.assertEqual(d.floor_frames.get_nowait()[1]['stamp'],14)

    def test_fresh_precondition(self):
        for delay in (FRAME_AGE+.01, -.1):
            with self.subTest(delay=delay):
                d,worker = dashboard(),Mock()
                enqueue_frame(d,3,sweep(time.time()-delay,.5),[0,0,0])
                _process(d,worker,d.floor_frames.get_nowait())
                worker.observe.assert_not_called()
                worker.reset.assert_called_once()

    def test_epoch_queued_before_switch(self):
        d,worker = dashboard(),Mock()
        enqueue_frame(d,3,sweep(time.time(),.5),[0,0,0])
        d.map_library.active_id='new'
        _process(d,worker,d.floor_frames.get_nowait())
        worker.observe.assert_not_called()

    def test_no_publish_across_changed_input(self):
        changes={
            'trust':lambda d:setattr(d.floor_trusted,'return_value',False),
            'pending':lambda d:d.map_reset.update(pending=True),
            'ticket':lambda d:d.map_reset.update(ticket=4),
            'instance':lambda d:setattr(d.map_library,'instance','other'),
            'map':lambda d:setattr(d.map_library,'active_id','other'),
            'edits':lambda d:setattr(d,'floor_edits',Edits()),
            'base':lambda d:d.state.update(source_grid=(10,source(True))),
            'revision':lambda d:d.state.update(source_grid=(20,d.state['source_grid'][1])),
            'grid':lambda d:d.state.update(follow_grid=(12,source())),
            'stop':lambda d:d.stop_event.set(),
            'expired':lambda d:None,
            'clean':lambda d:None,
        }
        for name,change in changes.items():
            with self.subTest(name=name):
                d,worker=dashboard(),Mock()
                stamp=time.time()
                enqueue_frame(d,3,sweep(stamp,.5),[0,0,0])
                proposed=Edits(hit=[[1,0]])
                def observe(*args):
                    self.assertFalse(d.lock._is_owned())
                    change(d)
                    updated=source(True)
                    return proposed,(updated['tile'],updated)
                worker.observe.side_effect=observe
                with patch('floor_revision.time.time',side_effect=[stamp,stamp+(.3 if name=='expired' else .01)]):
                    _process(d,worker,d.floor_frames.get_nowait())
                if name=='clean':
                    d.publish_grid.assert_called_once()
                    self.assertIs(d.floor_edits,proposed)
                else:
                    self.assertIsNot(d.floor_edits,proposed)
                    worker.reset.assert_called_once()
                    d.publish_grid.assert_not_called()


class Isolated(unittest.TestCase):
    def setUp(self):
        self.worker=Worker()
        self.addCleanup(self.worker.close)
        self.worker.start(threading.Event())
        self.assertNotEqual(self.worker.process.pid,os.getpid())

    def test_same_votes_growth_and_output_as_reference(self):
        base,seed=source(),Edits()
        reference=Evidence(seed)
        updates=0
        for i in range(14):
            if i==6:
                base=source()
                # A new immutable tile revision should not erase the world votes.
            frame=sweep(100+i*.1,1-i*.015)
            pose=[i*.015,0,0]
            reference.observe(base,frame,pose,geometry)
            r=self.worker.observe((2,'a','b'),base,seed,frame,pose,geometry)
            if r:
                updates+=1
                seed,(tile,packet)=r
                self.assertEqual(tile.raw_cells,reference.freeze().apply(base))
                self.assertEqual(zlib.decompress(b64decode(packet['cells'])),tile.raw_cells)
                self.assertEqual(tile.raw_cells,packet['raw_cells'])
                self.assertIs(tile,packet['tile'])
                self.assertFalse(seed.hit.flags.writeable)
                self.assertFalse(seed.clear.flags.writeable)
                self.assertEqual(at(base,tile.raw_cells),100)
        self.assertEqual(updates,1)

    def test_fresh_epoch_seed_and_invalidated_votes(self):
        base,seed=source(True),Edits(hit=[[1.0,0.0]])
        for i in range(6):
            if i==2:
                self.worker.reset()
            r=self.worker.observe((2,'a' if i<4 else 'b','b'),base,seed,sweep(100+i*.1,1.7),[0,0,0],geometry)
            self.assertIsNone(r)
        r=self.worker.observe((2,'b','b'),base,seed,sweep(100.6,1.7),[0,0,0],geometry)
        self.assertIsNotNone(r)
        edits,(tile,packet)=r
        self.assertEqual(at(base,tile.raw_cells),0)
        self.assertTrue(len(edits.clear))
        self.assertEqual(edits.apply(base),tile.raw_cells)

    def test_disputed_floor_is_local_only_and_cannot_seed_trusted_votes(self):
        d=dashboard()
        grid=source(True)
        d.state.update(source_grid=(10,grid),follow_grid=(11,dict(grid,id=11)))
        d.record=Mock()
        d.empty_floor=Edits()
        committed=d.floor_edits
        d.floor_trusted.return_value=False
        d.map_library.position_status=dict(state='disagree',drift=True)
        def feed(i):
            stamp=100+i*.1
            with patch('floor_revision.time.time',return_value=stamp+.05):
                enqueue_frame(d,3,sweep(stamp,1.7),[0,0,0])
                _process(d,self.worker,d.floor_frames.get_nowait())
        for i in range(3):
            feed(i)
            mask=d.record.call_args.args[1]
            self.assertEqual(mask['id'],11)
            self.assertEqual(mask['cells'],[] if i<2 else [200*400+300])
        self.assertIs(d.floor_edits,committed)
        self.assertEqual(at(grid,grid['raw_cells']),100)
        d.state.update(follow_grid=(12,dict(grid,id=12)))
        feed(3)
        self.assertEqual(d.record.call_args.args[1]['cells'],[])
        d.floor_trusted.return_value=True
        feed(4)
        feed(5)
        d.publish_grid.assert_not_called()
        feed(6)
        d.publish_grid.assert_called_once()

    def test_worker_loss_preserves_committed_grid(self):
        d=dashboard()
        committed=d.floor_edits
        self.worker.process.kill()
        self.worker.process.wait(timeout=2)
        enqueue_frame(d,3,sweep(time.time(),.5),[0,0,0])
        with self.assertRaises((OSError,EOFError)):
            _process(d,self.worker,d.floor_frames.get_nowait())
        self.assertIs(d.floor_edits,committed)
        d.publish_grid.assert_not_called()


if __name__=='__main__':
    unittest.main()
