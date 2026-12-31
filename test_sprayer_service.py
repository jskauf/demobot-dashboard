import json
import socket
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from sprayer_can import command, FRAME
from sprayer_service import drive_block, SprayerService
from test_sprayer_can import reply


class FakeCAN:
    def __init__(self):
        self.out = []

    def send(self, packet):
        self.out.append(packet)
        return len(packet)


class Bench(unittest.TestCase):
    def setUp(self):
        self.now = 100
        self.reason = ''
        self.service = SprayerService(lambda: self.reason, clock=lambda: self.now)
        self.bus = FakeCAN()

    def connect(self):
        self.service.receive(reply(faults=1))
        code, data = self.service.request(dict(action='enable'))
        self.assertEqual(code, 200)
        self.session = data['session']
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out, [command(0, 0, 1)])
        self.now += .01
        self.service.receive(reply(1,1))
        self.assertTrue(self.service.status()['ready'])

    def hold(self, seq=1, speeds=(25,40), age=0):
        return self.service.request(dict(action='hold',session=self.session,seq=seq,
                                         speeds=list(speeds),timeMs=int(self.now*1000)-age))[0]

    def active(self):
        self.connect()
        self.assertEqual(self.hold(),200)
        self.now += .091
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1],command(25,40,2))
        self.service.receive(reply(2,2,3,25,40))
        self.assertEqual(self.service.status()['applied'],[25,40])

    def test_ownership_release_reordered_stop(self):
        self.active()
        self.assertNotIn('session',self.service.status())
        self.assertEqual(self.service.request(dict(action='enable'))[0],409)
        self.assertEqual(self.hold(3,(0,0)),200)
        self.assertEqual(self.hold(2),409)
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1],command(0,0,3))
        self.service.receive(reply(3,3))
        self.assertTrue(self.service.status()['ready'])
        self.service.stop()
        self.assertEqual(self.hold(4),409)

    def test_interlocks(self):
        base=dict(online=True, armed=False, rpm=[0,0], estop=False, fault=0, rpm_stamp_ms=900)
        self.assertFalse(drive_block(base,1000))
        for update in (dict(online=False),dict(rpm_stamp_ms=0),dict(fault=1),
                       dict(estop=True),dict(armed=True),dict(rpm=[0,1]),dict(odom_rpm=[0.1,0]),
                       dict(follow_active=True)):
            self.assertTrue(drive_block({**base,**update},1000))
        self.active()
        self.reason='E-stop'
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1],command(0,0,3))
        self.reason=''
        self.assertFalse(self.service.status()['enabled'])
        self.assertEqual(self.hold(2),409)

    def test_pin_fault_and_other_controller(self):
        self.service.pin='test'
        self.service.receive(reply())
        self.assertEqual(self.service.request(dict(action='enable'))[0],403)
        self.service.receive(reply(faults=2))
        self.assertEqual(self.service.request(dict(action='enable',pin='test'))[0],409)
        self.service.receive(reply())
        self.service.receive(command(0,0,1))
        self.assertEqual(self.service.status()['reason'],'Another sprayer controller detected')
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out,[])

    def test_heartbeat_loss_does_not_resume(self):
        self.active()
        self.now+=.1
        self.service.transmit(self.bus)
        self.service.receive(reply(3,3,3,25,40))
        self.now+=.07
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1],command(0,0,4))
        self.assertFalse(self.service.status()['enabled'])
        self.service.receive(reply(4,4))
        self.assertEqual(self.hold(2),409)

    def test_idle_board_timeout_allows_fresh_off_handshake(self):
        self.active()
        self.service.stop()
        self.service.transmit(self.bus)
        self.service.receive(reply(3,3))
        self.now += .6
        self.service.receive(reply(3,3,faults=1))
        self.assertEqual(self.service.request(dict(action='enable'))[0],200)
        self.assertFalse(self.service.status()['ready'])
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1],command(0,0,4))
        self.service.receive(reply(4,4))
        self.assertTrue(self.service.status()['ready'])

    def test_malformed_feedback_still_sends_off(self):
        self.active()
        self.service.receive(b'invalid')
        self.assertFalse(self.service.status()['online'])
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1],command(0,0,3))
        self.assertFalse(self.service.status()['enabled'])

    def test_unplug_reconnect(self):
        self.active()
        self.now += .31
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1],command(0,0,3))
        self.assertFalse(self.service.status()['online'])
        before = list(self.bus.out)
        self.service.receive(reply())
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out, before)
        self.assertFalse(self.service.status()['enabled'])
        self.assertEqual(self.hold(2),409)

    def test_heartbeat_while_awaiting_idle_timeout_reset(self):
        idle = reply(240, 255, faults=1)
        self.service.receive(idle)
        self.assertEqual(self.service.request(dict(action='enable'))[0], 200)
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out, [command(0, 0, 241)])
        self.now += .01
        self.service.receive(idle)
        self.assertFalse(self.service.status()['ready'])
        self.now += .09
        self.service.receive(reply(241, 0))
        status = self.service.status()
        self.assertTrue(status['ready'])
        self.assertEqual((status['sequence'], status['commands'], status['feedbackAgeMs']), (241, 0, 0))

    def test_wrong_zero_ack_cannot_enable(self):
        # v1 echoes raw speed bytes even with flags cleared. They must
        # also be zero in the reply to our specific OFF handshake.
        self.service.receive(reply())
        self.service.request(dict(action='enable'))
        self.service.transmit(self.bus)
        self.service.receive(reply(1, 1, first=25))
        self.assertFalse(self.service.status()['enabled'])

    def test_unexpected_on_during_owned_session_sends_off_only(self):
        self.connect()
        self.service.receive(reply(1, 1, 1, 25))
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1], command(0, 0, 2))
        self.assertFalse(self.service.status()['enabled'])
        self.assertEqual(self.hold(), 409)

    def test_stop_retries_only_on_new_active_feedback(self):
        self.active()
        self.assertEqual(self.service.request({'action':'stop'})[1], {'stopRequested':True})
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1], command(0, 0, 3))
        self.now += .105
        self.service.transmit(self.bus)
        self.assertEqual(len(self.bus.out), 3)
        self.service.receive(reply(2, 2, 3, 25, 40))
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1], command(0, 0, 4))
        self.service.receive(reply(4, 3))
        self.now += .11
        self.service.transmit(self.bus)
        self.assertEqual(len(self.bus.out), 4)
        self.assertFalse(self.service.status()['enabled'])
        self.assertFalse(self.service.node.ready)

    def test_delayed_old_zero_does_not_ack_stop(self):
        self.connect()
        self.hold()
        self.now += .1
        self.service.transmit(self.bus)
        self.service.stop()
        self.service.transmit(self.bus)
        self.service.receive(reply(1, 1))
        self.assertEqual(self.service.request(dict(action='enable'))[0], 409)
        self.now += .101
        self.service.receive(reply(2, 2, 3, 25, 40))
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1], command(0, 0, 4))

    def test_off_retries_bounded_and_passive_connection_never_transmits(self):
        self.active()
        self.service.stop()
        self.service.transmit(self.bus)
        for _ in range(10):
            self.now += .101
            self.service.receive(reply(2, 2, 3, 25, 40))
            self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[2:], [command(0, 0, n) for n in range(3, 8)])
        self.assertEqual(self.service.status()['reason'], 'Unexpected active pump')
        self.setUp()
        self.service.receive(reply(2, 2, 3, 25, 40))
        self.service.transmit(self.bus)
        self.assertFalse(self.bus.out)

    def test_stale_request_and_wrong_ack(self):
        self.connect()
        self.assertEqual(self.hold(age=300),409)
        self.assertFalse(self.service.status()['enabled'])
        self.setUp()
        self.active()
        self.now += .1
        self.service.transmit(self.bus)
        self.service.receive(reply(3,3,3,22,42))
        self.service.transmit(self.bus)
        self.assertEqual(self.bus.out[-1],command(0,0,4))
        self.assertFalse(self.service.status()['enabled'])

    def test_gateway_origin_and_drive_stop(self):
        import dashboard, onboard
        dispatch = onboard.dispatcher(dashboard,SimpleNamespace(port=8090,origin=[]))
        def request(body=None,origin='http://127.0.0.1:8090'):
            headers=[('Host','127.0.0.1:8090'),('Origin',origin),('Content-Type','application/json'),
                     ('X-DemoBot-Drive','1')]
            meta,raw=dispatch(dict(op='web',method='POST' if body else 'GET',path='/api/sprayer',
                                    headers=headers),json.dumps(body).encode())
            return meta['status'],json.loads(raw)
        with patch.object(dashboard,'sprayer',self.service):
            self.service.receive(reply())
            self.assertEqual(request(dict(action='enable'),'http://wrong.test')[0],403)
            self.assertTrue(request()[1]['online'])
            self.assertEqual(request(dict(action='enable'))[0],200)
            with patch.object(dashboard,'urlopen',side_effect=OSError()):
                dashboard.botdrive('/stop',{})
            self.assertFalse(request()[1]['enabled'])

    def test_socket_worker_no_hardware(self):
        a,b=socket.socketpair(type=socket.SOCK_DGRAM)
        self.addCleanup(b.close)
        a.setblocking(False)
        stop=threading.Event()
        svc=SprayerService(lambda:'')
        thread=threading.Thread(target=svc.run,args=(stop,'fake',lambda _:a),daemon=True)
        thread.start()
        self.addCleanup(thread.join,1)
        self.addCleanup(stop.set)
        b.settimeout(.45)
        def await_flag(name):
            deadline=time.monotonic()+.2
            while not svc.status()[name] and time.monotonic()<deadline:
                time.sleep(.002)
            self.assertTrue(svc.status()[name])
        b.send(reply())
        await_flag('online')
        self.assertEqual(svc.status()['enabled'],False)
        code,data=svc.request(dict(action='enable'))
        self.assertEqual(code,200)
        self.assertEqual(b.recv(16),command(0,0,1))
        b.send(reply(1,1))
        await_flag('ready')
        self.assertEqual(svc.request(dict(action='hold',session=data['session'],seq=1,
                         timeMs=svc.status()['clockMs'],speeds=[0,20]))[0],200)
        self.assertEqual(b.recv(16),command(0,20,2))
        b.send(reply(2,2,2,0,20))
        stop.set()
        self.assertEqual(FRAME.unpack(b.recv(16))[2][:3],bytes(3))
        thread.join(1)
        self.assertFalse(thread.is_alive())
