"""Offline transport and integration tests, always using fake drive and sensors."""
import json
import os
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch,Mock
from urllib.request import Request
import control_bus
import onboard
import test_route_startup as fixture

def load_modules():
    with patch.dict('sys.modules', {'smbus2':Mock(),'drive_stream':Mock()}):
        import dashboard as d
        import web_gateway as web
    return d,web

def serve(case, dispatch):
    folder=tempfile.TemporaryDirectory()
    case.addCleanup(folder.cleanup)
    address=Path(folder.name)/'s'
    svc=control_bus.Service(dispatch,address)
    thread=threading.Thread(target=svc.serve_forever,args=(.01,),daemon=True)
    thread.start()
    case.addCleanup(svc.server_close)
    case.addCleanup(svc.shutdown)
    return address

class LocalRunner(fixture.Startup):
    def setUp(self):
        super().setUp()
        # No HTTP fallback. Assert every route call uses the private channel.
        ctx=patch.dict(os.environ, BOTBOX_DASHBOARD_URL='http://127.0.0.1:1')
        ctx.start()
        self.addCleanup(ctx.stop)
        self.d=NS(Handler=object,drive_lock=self.service.lock,lock=threading.RLock(),
                  routes=self.service,robot_geometry=self.geometry,stop_event=threading.Event(),
                  map_reset=dict(ticket=self.ticket,pending=False),motor_link=NS(timing={}),
                  telemetry=self.telemetry,forward_motion=self.forward)
        def sample(k,*args):
            if k=='map':return self.revision,self.tile
            if k=='follow_grid':return self.revision,self.raw
            if k=='drive_status':return 1,self.drive()
            raise AssertionError(k)
        self.d.sample=sample
        handle=onboard.dispatcher(self.d,NS(port=8090,origin=[]))
        def run(meta,body):
            self.calls.append({'snapshot':'/api/telemetry','layout':'/api/layout','grid':'/api/route/grid',
                               'command':'/api/drive/cmd'}[meta['op']])
            self.d.map_reset['ticket']=self.ticket
            out=handle(meta,body)
            if meta['op']=='grid':
                time.sleep(self.grid_delay)
                self.ready.set()
            return out
        self.service.control_path=serve(self,run)
        self.addCleanup(self.shutdown)

    def forward(self,command,token):
        self.assertEqual(token,self.service.token)
        self.assertEqual(command['pin'],'sim-pin')
        self.commands.append((command['v'],command['w']))
        return 200,dict(self.drive(),mine=True)

    def test_live_conflict_brakes_inflight_command_and_replans_same_waypoint(self):
        from route_localization import RouteLocalization
        gate=RouteLocalization()
        d=self.d
        d.invalidate_decision=Mock()
        d.map_library=NS(instance='ros',active_id='map',position_status={},blocked=False)
        def motor(path,data):
            self.assertEqual(path,'/cmd')
            self.commands.append((data['v'],data['w']))
            return 200,dict(self.drive(),mine=True)
        d.botdrive=motor
        def forward(command,token):
            if command['v'] or command['w']:
                if len(self.commands)==2:
                    # The controller read a clear snapshot before the worker
                    # reported the conflict. Exercise the final dispatch check.
                    d.map_library.position_status=dict(state='disagree',drift=True)
                if not gate.poll(d,moving=True,echo=command.get('_wall_epoch')):
                    return 200,dict(self.drive(),mine=True,wallHeld=True)
            return self.forward(command,token)
        d.forward_motion=forward
        def read():
            t=self.telemetry()
            with d.drive_lock:
                if d.map_library.position_status.get('state')=='agree':
                    d.map_library.position_status['stamp']=time.time()-.01
                gate.poll(d)
                check=gate.snapshot(d.routes.token)
                t['mapping']['wheel_stamp_ms']=t['clock_ms']-5
                if check:t['mapping']['wall_check']=check
            return t
        d.telemetry=read
        inputs=dict(id='abcdefgh',pin='sim-pin',level=0,loopToStart=False,
                    startPose=[0,0,0],goals=[[1.,0]])
        code,reply=self.service.start(inputs,lambda *_:(200,self.drive()))
        self.assertEqual(code,200)
        self.wait_for(lambda:gate.pending)
        self.wait_for(lambda:self.service.state.get('motion')=='holding')
        self.assertEqual(self.commands[-1],(0,0))
        self.assertTrue(all(pair==(0,0) for pair in self.commands[2:]))
        d.map_library.position_status=dict(state='agree',drift=False,stationarySupport=True)
        self.wait_for(lambda:not gate.pending and self.commands[-1][0]>0)
        self.assertEqual(self.service.state['routeId'],reply['routeId'])
        self.assertEqual(self.service.state['goals'],inputs['goals'])
        self.shutdown()
        self.assertEqual(self.commands[-1],(0,0))

    def test_route_trace_separates_supervisor_delay_from_motor_timing(self):
        # Exercise the real Node runner, private socket and Python dispatcher.
        forward=self.forward
        def delayed(command,token):
            time.sleep(.012)
            return forward(command,token)
        self.d.forward_motion=delayed
        self.start()
        self.wait_for(lambda:len(self.commands)>=3)
        self.shutdown()
        path=Path.home()/'.cache'/'demobot-routes'/'route-0.jsonl'
        raw=path.read_text()
        self.assertNotIn('sim-',raw)
        rows=[json.loads(s)[0] for s in raw.splitlines()]
        r=next(row for row in rows if row.get('motion')=='driving' and 'previousEndUs' in row)
        for fields in ('tickStartUs snapshotEnqueuedUs snapshotWriteUs snapshotReplyUs snapshotResumeUs '
                       'commandEnqueuedUs commandWriteUs commandReplyUs commandResumeUs',
                       'snapshotReceivedUs snapshotReadyUs commandReceivedUs commandQueuedUs '
                       'commandLockedUs commandValidatedUs commandAckUs commandUnlockedUs commandDispatchedUs commandReadyUs'):
            stamps=[r[k] for k in fields.split()]
            self.assertEqual(stamps,sorted(stamps))
        self.assertLessEqual(r['schedulerDueUs'],r['schedulerStartUs'])
        self.assertLessEqual(r['schedulerStartUs'],r['tickStartUs'])
        self.assertGreaterEqual(r['previousWorkUs'],0)
        self.assertGreaterEqual(r['skippedSlots'],0)
        for op in ('snapshot','command'):
            self.assertLessEqual(r[op+'WaitUs'],r[op+'FirstUs'])
            self.assertLessEqual(r[op+'FirstUs'],r[op+'ReceivedUs'])
            self.assertGreaterEqual(r[op+'HandlerCpuUs'],0)
            self.assertEqual(r[op+'OutsideUs']+r[op+'ReadyUs']-r[op+'ReceivedUs'],
                             r[op+'ReplyUs']-r[op+'WriteUs'])
            self.assertGreaterEqual(r[op+'OutsideUs'],0)
        self.assertGreaterEqual(r['commandPostAckCpuUs'], 0)
        self.assertNotIn('commandPrevQueueUs', r)
        if 'commandVoluntary' in r:
            self.assertGreaterEqual(r['commandVoluntary'],0)
            self.assertGreaterEqual(r['commandInvoluntary'],0)
        self.assertGreaterEqual(r['commandAckUs']-r['commandValidatedUs'],11000)
        self.assertLessEqual(r['planRequestedUs'],r['planAcceptedUs'])
        self.assertLessEqual(r['gridRequestedUs'],r['gridAcceptedUs'])
        self.assertEqual(r['planGridId'],r['requestedMapId'])
        self.assertLessEqual(r['previousEndUs'],r['tickStartUs'])

    def test_repeat_sweeps_keep_full_points_and_original_age_in_trace(self):
        first = self.telemetry()['lidar']
        first.update(count=len(first['points']))
        def snapshot():
            packet = self.telemetry()
            packet['lidar'] = first
            return packet
        self.d.telemetry = snapshot
        self.start()
        self.wait_for(lambda:len(self.commands)>=3)
        self.shutdown()
        path=Path.home()/'.cache'/'demobot-routes'/'route-0.jsonl'
        rows=[json.loads(line) for line in path.read_text().splitlines()]
        reused=[(r,u) for r,u in rows if r.get('snapshotReused')]
        self.assertGreaterEqual(len(reused),2)
        self.assertGreater(reused[-1][0]['scanAgeMs'],reused[0][0]['scanAgeMs'])
        for _,u in reused:
            self.assertEqual(u['lidar']['points'],first['points'])
            self.assertEqual(u['lidar']['stamp'],first['stamp'])
        self.assertNotIn('reuse_points',first)

    def test_passive_arrival_check_cannot_reactivate_a_finished_route(self):
        service=self.service
        service.state.update(routeId='done',running=False,startPose=[0,0,0],
                             pose=[.04,0,.02],odomPose=[1,1,0])
        service.settled_read=Mock(return_value=dict(pose=[.059,0,.04],odom_pose=[1,1,0]))
        with patch('builtins.print') as output:
            service.settled_check('replaced',5)
            service.settled_read.assert_not_called()
            service.settled_check('done',5)
            event=json.loads(output.call_args.args[0].removeprefix('Waypoint settled '))
            self.assertEqual((event['arrivalCm'],event['settledCm'],event['odomChangeCm']),(4.,5.9,0.))
        self.assertFalse(service.state['running'])
        self.assertFalse(self.commands)

    def test_final_zero_can_pass_a_pending_sensor_read(self):
        entered, release = threading.Event(), threading.Event()
        def read():
            if any(v or w for v,w in self.commands):
                entered.set()
                release.wait(.55)
            return self.telemetry()
        self.d.telemetry=read
        self.start()
        try:
            self.assertTrue(entered.wait(3))
            self.service.stop('Simulation ended')
            self.wait_for(lambda:self.commands[-1]==(0,0), seconds=.4)
        finally:
            release.set()
        self.wait_for(lambda:self.service.proc is None)
        self.assertEqual(self.commands.count((0,0)),1)
        self.assertEqual(self.commands[-1],(0,0))

    def test_stop_during_delayed_reply(self):
        entered=threading.Event()
        release=threading.Event()
        def delay(command,token):
            out=self.forward(command,token)
            if command['v'] or command['w']:
                entered.set()
                release.wait(.25)
            return out
        self.d.forward_motion=delay
        self.start()
        self.assertTrue(entered.wait(3))
        def stop(data,cmd):
            self.commands.append((cmd['v'],cmd['w']))
            return 200,self.drive()
        x=threading.Thread(target=self.service.operator_stop,args=(stop,))
        x.start()
        time.sleep(.01)
        release.set()
        x.join(2)
        self.wait_for(lambda:self.service.proc is None)
        self.assertEqual(self.commands[-1],(0,0))
        self.assertEqual(sum(bool(v or w) for v,w in self.commands),1)

    def test_no_motion_after_expiry_reset_or_session_change(self):
        self.service.token='valid'
        self.service.owner='abcdefgh'
        self.service.arm_session='sim-arm'
        self.service.state.update(running=True,level=0)
        p=dict(token='valid',id='abcdefgh',v=.1,w=.1,ticket=5,level=0,time_ms=int(time.time()*1000))
        with patch.object(self.service,'proc',object()):
            for fields in [dict(token='bad'),dict(ticket=8),dict(level=2),dict(time_ms=0),
                           dict(w=1), dict(v=float('nan')),dict(id='wrong')]:
                self.assertGreaterEqual(onboard.command(self.d,dict(p,**fields))[0]['status'],400)
            self.service.arm_session='old'
            self.assertEqual(onboard.command(self.d,p)[0]['status'],409)
        self.service.state.update(running=False)
        self.assertFalse(self.commands)

class Boundary(unittest.TestCase):
    def test_scan_hint_is_exact_private_and_never_caches_live_state(self):
        packet=dict(lidar=dict(id=22,stamp=1.2,points=[[0,1,42]],count=1),
                    drive=dict(estop=True),mapping=dict(reset=dict(ticket=3,pending=False)))
        for key in [None,[],[3,21,1.2,1],[4,22,1.2,1],[3,22,1.3,1],[3,22,1.2,2]]:
            self.assertIs(onboard.route_snapshot(packet,key),packet)
        key=[3,22,1.2,1]
        reply=onboard.route_snapshot(packet,key)
        self.assertTrue(reply['drive']['estop'])
        self.assertNotIn('points',reply['lidar'])
        self.assertTrue(reply['lidar']['reuse_points'])
        self.assertIn('points',packet['lidar'])
        packet['mapping']['reset']['pending']=True
        self.assertIs(onboard.route_snapshot(packet,key),packet)

    def setUp(self):
        self.d,self.web=load_modules()
        self.dispatch=onboard.dispatcher(self.d,NS(port=8090,origin=[]))
        self.address=serve(self,self.dispatch)
        self.client=control_bus.Peer(self.address)
        self.addCleanup(self.client.close)

    def test_internal_sensor_isolation(self):
        self.assertEqual(self.address.stat().st_mode & 0o777,0o600)
        with patch.object(control_bus,'bridge',self.client),patch.object(self.d,'ros_token','abc'):
            base='http://127.0.0.1:8090'
            with self.assertRaises(OSError):
                control_bus.open_bridge(Request(base+'/internal/ros',data=b''))
            with control_bus.open_bridge(Request(base+'/internal/ros',data=b'',headers={'Authorization':'Bearer abc'})) as r:
                self.assertEqual(r.status,204)
            with control_bus.open_bridge(base+'/api/odometry-input') as r:
                self.assertIn('wheels',json.load(r))
            with self.assertRaises(OSError):
                control_bus.open_bridge(Request(base+'/api/drive/arm',data=b'{}'))
        with self.assertRaises(OSError):
            self.client.call({'op':'bad'},b'x'*2_000_001)

    def test_web_isolation_and_origin(self):
        origin='http://127.0.0.1:8090'
        headers=[('Origin',origin),('Host','127.0.0.1:8090'),('X-DemoBot-Drive','1'),('Content-Type','application/json')]
        req=dict(op='web',method='POST',path='/api/drive/cmd',peer='192.0.2.2',local='127.0.0.1')
        data=b'{"id":"abcdefgh","v":0,"w":0}'
        with patch.object(self.d,'forward_motion',return_value=(200,{'mine':True})) as send:
            for wrong in [headers[1:],headers+[('X-DemoBot-Route','forged')]]:
                self.assertEqual(self.client.call(dict(req,headers=wrong),data)[0]['status'],403)
            self.assertFalse(send.called)
            self.assertEqual(self.client.call(dict(req,headers=headers),data)[0]['status'],200)
            self.assertEqual(send.call_count,1)

    def test_slow_viewer_does_not_delay_control(self):
        event=threading.Event()
        ready=threading.Event()
        def serving(m,b):
            if m['op']=='live':
                ready.set()
                event.wait(2)
            return self.dispatch(m,b)
        c=control_bus.Peer(serve(self,serving))
        self.addCleanup(c.close)
        def view():
            try:c.call(dict(op='live'),timeout=3)
            finally:c.close()
        worker=threading.Thread(target=view)
        worker.start()
        try:
            self.assertTrue(ready.wait(1))
            self.assertEqual(c.call(dict(op='snapshot'),timeout=.4)[0]['status'],200)
            self.assertTrue(worker.is_alive())
        finally:
            event.set()
            worker.join(2)

if __name__=='__main__':
    unittest.main()
