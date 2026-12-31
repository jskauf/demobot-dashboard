"""Battery diversion tests. The real route runner sees only synthetic sensors and motors."""
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from battery_guard import BatteryGuard, home_target
import onboard
import test_onboard as local
import test_route_startup as fixture


def status(state='reserve', **kwargs):
    s = dict(armed=True, online=True, level=0, driver='web:abcdefgh', web_arm_session='sim-arm',
             fault=0, estop=False, rpm=[0,0], rpm_stamp_ms=round(time.time()*1000)-5,
             battery=dict(state=state, auto_return=True, locked=state in ('critical','reserve')))
    return {**s, **kwargs}


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.pose = dict(home=[1., 0.], home_ticket=5)
        self.lib = NS(blocked=False, active_id='verified-floor', wall_conflict=False,
                      position_status=dict(state='agree',stamp=time.time()))
        self.route = NS(owner='abcdefgh', proc=object(), cancelled=False, arm_session='sim-arm',
                        state=dict(routeId='one', level=0, motion='driving', running=True),stop=Mock())
        self.d = NS(map_library=self.lib, sample=lambda *a: (1,self.pose), map_reset=dict(ticket=5,pending=False),
                    routes=self.route, floor_trusted=lambda:True, sweep=Mock(key=None), voice=Mock(session=None),
                    follow=Mock(session=None), sonar_stops=set(), sprayer=Mock(), stop_event=Mock(),
                    drive_turn_gain=.6, scan_speed_ok=True, botdrive=Mock(return_value=(200,status(armed=False))))
        self.d.stop_event.is_set.return_value=False
        self.route.battery_target = home_target(self.d)
        self.g = BatteryGuard()

    def test_no_motion_from_rest_or_different_mode(self):
        for change in [dict(level=1), dict(estop=True), dict(fault=3), dict(driver=None),
                       dict(driver='remote'),dict(follow_active=True),dict(web_arm_session='new'),
                       dict(armed=False),dict(online=False),dict(battery=dict(state='reserve',auto_return=False))]:
            self.g = BatteryGuard()
            self.g.watch(self.d,status(**change))
            self.assertIsNone(self.g.trip)
            self.assertFalse(self.g.permit(self.d,status(),'abc',True))
        self.route.state.update(motion='holding')
        self.g.watch(self.d,status())
        self.assertIsNone(self.g.trip)
        self.assertTrue(all(call.args[0]=='/stop' for call in self.d.botdrive.call_args_list))

    def test_no_queued_launch_or_armed_idle(self):
        self.route.proc=None
        self.g.watch(self.d,status(armed=False))
        self.d.botdrive.assert_not_called()
        self.g.watch(self.d,status())
        self.d.botdrive.assert_called_once_with('/stop',{})
        self.assertFalse(self.g.report(status())['returning'])

    def test_same_lease_only_then_cancel_on_lost_proof(self):
        g,d = self.g, self.d
        g.watch(d,status())
        self.assertTrue(g.report(status())['returning'])
        self.assertFalse(g.permit(d,status(),None,True))
        self.assertFalse(g.permit(d,status(),'abc',False))
        self.assertTrue(g.permit(d,status(),'abc',True))
        self.assertFalse(g.permit(d,status('normal'),'abc',True))
        self.pose['home'][0]=1.1
        self.assertFalse(g.permit(d,status(),'abc',True))
        g.watch(d,status())
        d.botdrive.assert_called_once_with('/stop',{})
        self.assertIsNone(g.trip)

    def test_blocked_verification_and_changed_sessions(self):
        for fail in (lambda d: setattr(d,'floor_trusted',lambda:False),
                     lambda d: d.map_reset.update(pending=True),
                     lambda d: d.map_reset.update(ticket=6),
                     lambda d: setattr(d.map_library,'wall_conflict',True),
                     lambda d: setattr(d.map_library,'active_id','other'),
                     lambda d: d.map_library.position_status.update(stamp=time.time()-5),
                     lambda d: d.map_library.position_status.update(state='uncertain'),
                     lambda d: d.sonar_stops.add(2),
                     lambda d: setattr(d.routes,'battery_target',None),
                     lambda d: setattr(d.voice,'session',object()),
                     lambda d: d.routes.state.update(voiceMove=True)):
            self.setUp()
            fail(self.d)
            self.g.watch(self.d,status())
            self.assertIsNone(self.g.trip)
            self.d.botdrive.assert_called_once_with('/stop',{})

    def test_finish_deadline_and_critical(self):
        for terminal in ('arrived', 'timeout', 'handshake', 'critical', 'lost'):
            self.setUp()
            self.g.watch(self.d,status())
            self.route.state['batteryHome'] = terminal != 'handshake'
            if terminal == 'arrived':
                self.route.state.update(reason='Arrived home', running=False, motion='stopped')
                self.route.proc=None
            if terminal in ('timeout','handshake'):
                self.g.started -= 181 if terminal == 'timeout' else 6
            s = None if terminal=='lost' else status('critical' if terminal=='critical' else 'reserve')
            self.g.watch(self.d,s)
            self.d.botdrive.assert_called_once_with('/stop',{})
            self.assertIsNone(self.g.trip)
            if terminal == 'arrived':
                self.assertIn('Arrived',self.g.report(status())['message'])

    def test_browser_cannot_set_home_or_lease(self):
        from route_service import validate_start
        payload=dict(id='abcdefgh', goals=[[10,20]], level=0, loopToStart=False,
                     batteryHome=True,batteryTarget=dict(home=[11,22],ticket=5),routeToken='forged')
        self.assertFalse({'batteryHome','batteryTarget','routeToken'}.intersection(validate_start(payload)))


class Pipeline(unittest.TestCase):
    def setUp(self):
        import dashboard as d
        self.d = d
        f = self.f = fixture.Startup()
        f.setUp()
        self.addCleanup(f.doCleanups)
        self.state='normal'
        self.x=0.
        self.target=[.4,0.]
        self.calls=[]
        self.diversions=[]
        self.disarmed=False
        self.lib=NS(active_id='office',blocked=False,loading=False,wall_conflict=False,
                    position_status=dict(state='agree',stamp=time.time()))
        def drive():
            return status(self.state, armed=not self.disarmed, mine=True)
        def telemetry(**options):
            v=f.telemetry()
            v['drive']=drive()
            stamp=v['clock_ms']
            v['lidar'].update(period=.1,timed=True,stamp=(stamp-55)/1000)
            v['mapping'].update(home=self.target[:],home_ticket=5,pose=[self.x,0,0],
                                odom_pose=[self.x,0,0],wheel_stamp_ms=stamp-10)
            return v
        def sample(k,*args):
            if k=='map':return f.revision,f.tile
            if k=='follow_grid':return f.revision,f.raw
            if k=='drive_status':return 1,drive()
            if k=='map_pose':return 1,telemetry()['mapping']
            raise AssertionError(k)
        def motor(path, data=None):
            if path=='/stop':
                self.disarmed=True
            if path=='/cmd' and (data.get('v') or data.get('w')) and self.state=='reserve':
                self.diversions.append((data.get('battery_home'),data.get('arm_session')))
            self.calls.append((path, (data or {}).get('v'), (data or {}).get('w')))
            return 200,drive()
        self.drive=drive
        scope=patch.multiple(d, routes=f.service, drive_lock=f.service.lock, battery=BatteryGuard(),
            botdrive=motor, sample=sample, telemetry=telemetry, map_library=self.lib,
            floor_trusted=lambda:True, map_reset=dict(pending=False,ticket=f.ticket),
            robot_geometry=f.geometry, scan_speed_ok=True, sonar_stops=set(),
            voice=Mock(session=None),follow=Mock(session=None),sweep=Mock(key=None),sprayer=Mock(),
            last_web_motion=(0.,0.,0.), motor_link=NS(timing={}))
        scope.start()
        self.addCleanup(scope.stop)
        f.service.control_path=local.serve(self,onboard.dispatcher(d,NS(port=8090,origin=[])))
        self.addCleanup(f.shutdown)

    def watch(self):
        with self.d.drive_lock:
            self.lib.position_status.update(stamp=time.time())
            self.d.battery.watch(self.d,self.drive())

    def test_live_handoff_finishes_and_disarms_without_new_route(self):
        d,f=self.d,self.f
        code,initial=f.service.start(dict(id='abcdefgh',level=0,goals=[[1.5,0]],loopToStart=True),
                             d.botdrive,battery_target=home_target(d))
        self.assertEqual(code,200)
        f.wait_for(lambda:f.service.state.get('motion')=='driving')
        index=len(self.calls)
        self.state='reserve'
        # Exercise the race where the runner sees reserve before watch_drive.
        f.wait_for(lambda:f.service.state.get('batteryHome') or not f.service.state['running'])
        self.assertTrue(f.service.state.get('batteryHome'),f.service.state)
        f.wait_for(lambda:any(v for _,v,_ in self.calls[index:]))
        self.assertEqual(self.calls[index],('/cmd',0,0))
        self.assertEqual(f.service.state['routeId'],initial['routeId'])
        self.assertEqual(f.service.state['goals'],[self.target])
        self.assertFalse(f.service.state['loopToStart'])
        for x in [.05,.1,.15,.2,.25,.3]:
            self.x=x
            self.watch()
            time.sleep(.06)
        f.wait_for(lambda:not f.service.state['running'])
        self.watch()
        self.assertEqual(f.service.state['reason'],'Arrived home')
        self.assertEqual(set(self.diversions),{(True,'sim-arm')})
        self.assertEqual(self.calls[-1][0],'/stop')
        self.assertTrue(self.disarmed)
        self.assertFalse(any(row[0] in ('/arm','/speed') for row in self.calls))

    def test_stop_while_braking_does_not_restart(self):
        d,f=self.d,self.f
        code,_=f.service.start(dict(id='abcdefgh',level=0,goals=[[1.5,0]],loopToStart=False),
                               d.botdrive,battery_target=home_target(d))
        self.assertEqual(code,200)
        f.wait_for(lambda:f.service.state.get('motion')=='driving')
        with d.drive_lock:
            self.state='reserve'
            self.watch()
            f.service.operator_stop(d.botdrive)
            i=len(self.calls)
        f.wait_for(lambda:f.service.proc is None)
        self.watch()
        self.assertFalse(any(v or w for _,v,w in self.calls[i:]))
        self.assertTrue(self.disarmed)
