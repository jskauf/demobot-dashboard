"""Private map snapshot transport. All workers, clocks and drives are simulated."""
import io
import json
import os
import shutil
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from follow_service import FollowService, MAX_REPLY_BYTES
from route_service import RouteService

FRAME = dict(ticket=9, mapId=1, scanId=2, stampMs=100, obstacles=[[.2,.3,0]], remembered=[])


class Replies(unittest.TestCase):
    def setUp(self):
        r,w=os.pipe()
        self.pipe=SimpleNamespace(stdout=os.fdopen(r,'rb'))
        self.write=os.fdopen(w,'wb',buffering=0)
        self.addCleanup(self.pipe.stdout.close)
        self.addCleanup(self.write.close)

    def test_long_reply_and_next_line(self):
        frame=dict(FRAME, remembered=[[1.111,2.222,.05]]*2000)
        data=json.dumps({'occupancy':frame}).encode()+b'\n{"seq":5}\n'
        self.assertGreater(len(data),16384)
        writer=threading.Thread(target=self.write.write,args=(data,))
        writer.start()
        self.assertEqual(FollowService._read_reply(self.pipe,1)['occupancy'],frame)
        self.assertEqual(FollowService._read_reply(self.pipe,1),{'seq':5})
        writer.join(1)
        self.assertFalse(writer.is_alive())

    def test_partial_line_timeout_retains_late_recheck_and_eof_fails(self):
        self.write.write(b'{"seq":')
        with self.assertRaises(TimeoutError):
            FollowService._read_reply(self.pipe,.01)
        self.write.write(b'7}\n{"more"')
        self.write.close()
        self.assertEqual(FollowService._read_reply(self.pipe,1),{'seq':7})
        with self.assertRaises(ValueError):
            FollowService._read_reply(self.pipe,1)

    def test_oversized_unterminated_line(self):
        self.pipe._reply_buffer=bytearray(MAX_REPLY_BYTES)
        with self.assertRaises(ValueError):
            FollowService._read_reply(self.pipe,1)


class ServiceState(unittest.TestCase):
    def test_route_snapshot_is_private_and_clears_on_exit(self):
        s=RouteService(Path('.'),threading.RLock())
        seen=[]
        def event():
            seen.append(s.occupancy)
        s.event=event
        records=[dict(running=True,occupancy=FRAME),dict(running=True),
                 dict(running=True,occupancy=None),dict(running=True,occupancy=FRAME),
                 dict(running=False,occupancy=FRAME)]
        out=io.StringIO(''.join(json.dumps(x)+'\n' for x in records))
        s.proc=SimpleNamespace(stdout=out,stdin=io.StringIO(),wait=lambda:None)
        s.monitor(s.proc)
        self.assertEqual(seen,[FRAME,FRAME,None,FRAME,None])
        self.assertIs(seen[0],seen[1])
        self.assertIsNone(s.occupancy)
        self.assertNotIn('occupancy',s.status())

    @unittest.skipUnless(shutil.which('node'),'Local Node required')
    def test_follow_snapshot_never_logged_or_sent_to_driver(self):
        from test_follow_service import Sim, service
        s=Sim()
        snapshots=[]
        exchange=s.f._exchange
        def sample(worker,packet,timeout):
            result=exchange(worker,packet,timeout)
            result.pop('occupancy',None)
            if s.i==1:result['occupancy']=FRAME
            if s.i==3:result['occupancy']=None
            return result
        s.f._exchange=sample
        s.on_wait=lambda:snapshots.append(s.f.occupancy)
        with patch.object(service,'mono',lambda:s.t),patch.object(service,'wall',s.wall):
            self.assertEqual(s.start(),200)
            self.assertEqual(s.beat(),200)
            s.run()
        self.assertEqual(snapshots[:3],[FRAME,FRAME,None])
        self.assertIsNone(s.f.occupancy)
        self.assertNotIn('occupancy',json.dumps(s.f.status(True)))
        self.assertNotIn('occupancy',json.dumps(s.commands))
