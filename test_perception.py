"""No hardware access. Exercise the actual framing, cache and GET boundary."""
import json
import socket
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import control_bus
import perception
from test_uwb import packet
from uwb import Ranges, read_frames


class Isolation(unittest.TestCase):
    def test_only_observation_reads_cross_the_secondary_socket(self):
        delegate = Mock(return_value=({'status':200},b'ok'))
        dispatch = perception.read_only(delegate)
        for op,path in [('web','/api/uwb?epoch=a'),('web','/api/camera-preview.jpg'),
                        ('web','/api/camera.jpg?after=7'),('ros','/api/camera.jpg')]:
            self.assertEqual(dispatch(dict(op=op,method='GET',path=path),b'')[0]['status'],200)
        for op,path,verb,data in [('web','/api/drive/stop','GET',b''),
                                  ('ros','/api/uwb','GET',b''),
                                  ('web','/api/uwb','POST',b''),
                                  ('command','/api/camera.jpg','GET',b''),
                                  ('web','/api/camera.jpg','GET',b'injected'),
                                  ('web','/api/follow/status','GET',b'')]:
            self.assertEqual(dispatch(dict(op=op,method=verb,path=path),data)[0]['status'],403)
        self.assertEqual(delegate.call_count,4)

    def test_web_ros_and_drive_use_independent_connections(self):
        from test_onboard import load_modules
        d, web = load_modules()
        gateway=SimpleNamespace(command='GET',client_address=('127.0.0.1',9),
                                request=Mock(getsockname=lambda:('127.0.0.1',8090)),headers={})
        with patch.object(web,'perception') as pictures, patch.object(web,'link') as control:
            for path in ['/api/camera.jpg?after=22','/api/uwb','/api/camera-preview.jpg']:
                web.Gateway.exchange(gateway,path)
            web.Gateway.exchange(gateway,'/api/route/status')
            gateway.command='POST'
            web.Gateway.exchange(gateway,'/api/drive/stop',b'{}')
            self.assertEqual(pictures.call.call_count,3)
            self.assertEqual(control.call.call_count,2)
        with patch.object(control_bus,'camera_bridge') as cam,patch.object(control_bus,'bridge') as ctl:
            cam.call.return_value=({'status':200,'headers':{}},b'frame')
            self.assertEqual(control_bus.open_bridge('http://127.0.0.1/api/camera.jpg?after=4').read(),b'frame')
            ctl.call.assert_not_called()

    def test_frames_arrive_whole_despite_fragmentation_and_replug(self):
        port,peer=socket.socketpair()
        with port,peer:
            stream=read_frames(port,threading.Event())
            raw=packet(1,17)+packet(2,18,'status="RX_TIMEOUT"')
            peer.sendall(raw[:13])
            thread=threading.Timer(.01,peer.sendall,args=(raw[13:],))
            thread.start()
            self.assertEqual(next(stream),(1,17,73,'SUCCESS'))
            thread.join()
            self.assertEqual(next(stream),(2,18,None,'RX_TIMEOUT'))
            peer.shutdown(socket.SHUT_WR)
            with self.assertRaises(OSError):
                next(stream)

    def test_parked_metadata_then_active_observations_and_expiry(self):
        feed=perception.Inputs()
        radio=Ranges()
        radio.link(1,True)
        radio.record(1,(3,9,93,'SUCCESS'))
        camera={'frame':4,'stamp':110,'reid':[[.1,.9]]}
        bearings=Mock()
        bearings.read.return_value=(camera,'boxes')
        stop=threading.Event()
        app=SimpleNamespace(record=Mock(),uwb=radio,bearings=bearings,stop_event=stop,
                            sample=lambda key:(4,b'not sent to supervisor'))
        def serve():
            try:perception.serve_inputs(b,app)
            except EOFError:pass
        a,b=socket.socketpair()
        with a,b:
            th=threading.Thread(target=serve,daemon=True)
            th.start()
            self.assertEqual(a.recv(1),b'R')
            feed.exchange(a,dict(pin='secret',driver='owner',armed=False,web_arm_session='private'))
            record=app.record.call_args.args[1]
            self.assertIs(record['driver'],True)
            self.assertFalse({'pin','web_arm_session'} & set(record))
            self.assertEqual(feed.camera_id(),4)
            bearings.read.assert_not_called()
            self.assertFalse(feed.radio()['rows'])
            feed.enable(True)
            feed.exchange(a,None)
            self.assertEqual(feed.read(),(camera,'boxes'))
            self.assertEqual(feed.radio()['rows'][0][0],radio.events[0][0])
            self.assertEqual(feed.radio()['online'],[1])
            with patch('perception.time.monotonic',return_value=time.monotonic()+.5):
                self.assertIsNone(feed.read()[0])
                self.assertEqual(feed.radio()['online'],[])
                self.assertEqual(feed.camera_id(),0)
            feed.enable(False)
            self.assertIsNone(feed.read()[0])
            self.assertEqual(feed.radio()['rows'],[])
            feed.exchange(a,None)
            bearings.enable.assert_called_with(False)
            a.shutdown(socket.SHUT_WR)
            th.join(.5)
            self.assertFalse(th.is_alive())

    def test_late_result_cannot_cross_follow_sessions(self):
        feed=perception.Inputs()
        feed.enable(True)
        def response(*args):
            feed.enable(False)
            feed.enable(True)
            return {'generation':1,'frame':7},json.dumps(dict(camera={'frame':7},reason='boxes',radio={'rows':[[1]]}))
        with patch('perception.read_packet',side_effect=response),patch('perception.send_packet'):
            feed.exchange(Mock(),None)
        self.assertIsNone(feed.read()[0])
        self.assertFalse(feed.radio()['rows'])

    def test_blocked_child_does_not_hold_control_lock(self):
        waiting,release=threading.Event(),threading.Event()
        feed=perception.Inputs()
        def delayed(*args):
            waiting.set()
            release.wait(1)
            return {'frame':1,'generation':0},b''
        with patch('perception.read_packet',side_effect=delayed),patch('perception.send_packet'):
            th=threading.Thread(target=feed.exchange,args=(Mock(),None))
            th.start()
            self.assertTrue(waiting.wait(.4))
            try:
                self.assertTrue(feed.lock.acquire(timeout=.01))
                feed.lock.release()
                feed.enable(False)
                self.assertEqual(feed.read(),(None,'unavailable'))
            finally:
                release.set()
                th.join()
