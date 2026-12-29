"""Local HTTP simulator for the one-shot planner. No hardware connections."""

from base64 import b64encode
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch
import zlib

from route_service import RouteService

ROOT = Path(__file__).resolve().parent


class StatusLog(unittest.TestCase):
    def test_monitor_flushes_after_releasing_drive_lock(self):
        from io import StringIO
        service = RouteService(ROOT, threading.Lock())
        proc = service.proc = Mock()
        proc.stdout = StringIO('{"running":false,"reason":"Stopped","pin":"private"}\n')
        proc.stdin = StringIO()
        captured = []
        def emit(entry):
            if entry:
                self.assertFalse(service.lock.locked())
                captured.append(entry[1])
        with patch.object(service,'write_event',emit):
            service.monitor(proc)
        self.assertEqual(captured, list(service.events))
        self.assertEqual(captured[0]['reason'], 'Stopped')
        self.assertNotIn('pin', captured[0])


class DashboardGrid(unittest.TestCase):
    def test_actual_map_pair_and_loopback_guard(self):
        # Import the HTTP handler with hardware and streaming disabled.
        with patch.dict('sys.modules', {'smbus2':Mock(), 'drive_stream':Mock()}):
            import dashboard as d
        handler = d.Handler.__new__(d.Handler)
        handler.path = '/api/route/grid'
        handler.send = Mock()
        handler.client_address = ('192.0.2.1', 9999)
        handler.headers = {'X-BotBox-Grid':'1'}

        def read(status):
            handler.do_GET()
            self.assertEqual(handler.send.call_args.args[0],status)
            return handler.send.call_args.args[1]

        with patch.object(d,'samples',{}), patch.object(d,'bulk_revision',0), \
                patch.object(d,'map_reset',dict(ticket=0,pending=False)):
            read(403)
            handler.client_address = ('127.0.0.1', 9999)
            read(503)
            for raw in (bytes(range(256))*32, bytes([0,255,100,0])*2048):
                payload = dict(width=256, height=32, resolution=.01, origin=[2.3,-4.5,.1],
                               cells=b64encode(zlib.compress(raw, 2)).decode())
                handler.receive_bulk(dict(ticket=0,revision=d.bulk_revision+1,map=payload))
                binary = read(200)
                handler.path = '/api/map'
                tile = read(200)
                self.assertNotIn('raw_cells', tile)
                self.assertNotIn('cells', tile)
                handler.path = '/api/route/grid'
                script = """
                    const {gridHeader,decodeGrid}=require('./route_grid.js');
                    const {decodeMapPixels}=require('./map_png.js');
                    const {gridFromPixels}=require('./web/map.js');
                    const data=JSON.parse(require('node:fs').readFileSync(0,'utf8'));
                    const g=gridHeader(Buffer.from(data.packet,'base64')), t=data.tile;
                    require('node:assert/strict').deepEqual(decodeGrid(g),
                        gridFromPixels(decodeMapPixels(t),t.width,t.height,t,1));
                """
                subprocess.run(['node','-e',script],cwd=ROOT,check=True,
                               input=json.dumps(dict(packet=b64encode(binary).decode(),tile=tile)),text=True)
            d.map_reset.update(ticket=1,pending=True)
            read(503)


@unittest.skipUnless(shutil.which('node'), 'Local Node runtime required')
class Startup(unittest.TestCase):
    def setUp(self):
        self.service = RouteService(ROOT, threading.RLock())
        self.geometry = json.loads((ROOT/'geometry.json').read_text())
        self.calls = []
        self.commands = []
        self.ready = threading.Event()
        self.ticket = 5
        self.revision = 23
        self.grid_delay = 0
        self.map()
        fixture = self

        class Handler(BaseHTTPRequestHandler):
            def send(self, data, kind='application/json'):
                body = data if isinstance(data, bytes) else json.dumps(data).encode()
                self.send_response(200)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                fixture.calls.append(self.path)
                if self.path == '/api/route/grid':
                    packet = fixture.packet
                    time.sleep(fixture.grid_delay)
                    self.send(packet, 'application/octet-stream')
                    fixture.ready.set()
                elif self.path == '/api/layout':
                    self.send(fixture.geometry)
                elif self.path == '/api/telemetry':
                    self.send(fixture.telemetry())
                else:
                    self.send_error(404)

            def do_POST(self):
                fixture.calls.append(self.path)
                if self.path == '/api/drive/cmd' and self.headers['X-DemoBot-Route'] == fixture.service.token:
                    cmd = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                    fixture.commands.append((cmd['v'], cmd['w']))
                    self.send(fixture.drive())
                else:
                    self.send_error(403)

            def log_message(self, *args):
                pass

        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=server.serve_forever, args=(.02,), daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        env = patch.dict('os.environ', HOME=home.name,
                         BOTBOX_DASHBOARD_URL='http://127.0.0.1:%d' % server.server_port)
        env.start()
        self.addCleanup(env.stop)
        self.addCleanup(self.shutdown)

    def shutdown(self):
        self.service.discard_standby()
        self.service.stop('Simulation ended')
        self.wait_for(lambda: self.service.proc is None)

    def map(self, blocked=False, width=180, height=200, resolution=.05):
        tile = dict(width=width, height=height, resolution=resolution,
                    origin=[-width*resolution/2, -height*resolution/2, 0])
        data = bytes([100 if blocked else 0]) * (width*height)
        raw = dict(tile, id=self.revision, raw_cells=data, cells=b64encode(zlib.compress(data, 2)).decode())
        self.packet = self.service.grid_packet(self.revision, tile, raw, self.ticket)
        self.raw, self.tile = raw, tile

    def drive(self):
        return dict(armed=True, online=True, rpm=[0,0], level=0, web_arm_session='sim-arm',
                    rpm_stamp_ms=round(time.time()*1000)-20)

    def telemetry(self):
        ms = round(time.time()*1000)
        return dict(clock_ms=ms, drive=self.drive(), ros={'online':True},
                    mapping=dict(id=self.revision, pose=[0,0,0], odom_pose=[0,0,0], pose_stamp_ms=ms,
                                 odom_stamp_ms=ms, wheels_online=True, pose_received_ms=ms,
                                 reset=dict(ticket=self.ticket, pending=False)),
                    lidar=dict(id=ms, stamp=ms/1000, points=[[i-30,4] for i in range(60)]),
                    ultrasonic={i:dict(id=ms, meters=1, state='live') for i in range(5)})

    def wait_for(self, condition, seconds=4):
        deadline = time.monotonic()+seconds
        while not condition() and time.monotonic() < deadline:
            time.sleep(.005)
        self.assertTrue(condition(), self.service.state)

    def warm(self):
        self.service.prepare_voice()
        self.assertTrue(self.ready.wait(3))
        time.sleep(.15)
        self.assertIsNone(self.service.proc)
        self.assertFalse(self.service.token)
        self.assertEqual(sorted(self.calls), ['/api/layout', '/api/route/grid'])

    def start(self):
        request = dict(id='abcdefgh', pin='sim-pin', level=0, loopToStart=False,
                       startPose=[0,0,0], goals=[[.6096,0]])
        code, _ = self.service.start(request, lambda *_: (200,self.drive()), voice_move=(5, 'sim-arm'))
        self.assertEqual(code, 200)
        self.assertIsNone(self.service.standby)

    def test_cold_and_warm(self):
        for warm in (False, True):
            self.ready.clear()
            self.calls.clear()
            self.commands.clear()
            if warm:
                self.warm()
            self.start()
            self.wait_for(lambda:'startToMotionMs' in self.service.state)
            self.assertEqual(self.service.state['standby'], warm)
            self.assertEqual(self.service.state['gridCacheHit'], warm)
            self.assertLessEqual(self.service.state['startToGridMs'], self.service.state['startToMotionMs'])
            self.assertNotIn('sim-', json.dumps(self.service.status()))
            self.shutdown()
            self.assertEqual(self.commands[-1], (0,0))

    def test_rejected_authorization_leaves_standby_idle_and_revocable(self):
        self.warm()
        idle = self.service.standby
        request = dict(id='abcdefgh', level=0, loopToStart=False, goals=[[.6096,0]])
        code, _ = self.service.start(request, lambda *_: (409, {}))
        self.assertEqual(code, 409)
        self.assertIs(self.service.standby, idle)
        self.service.discard_standby()
        self.assertEqual(idle.wait(timeout=3), 0)
        self.assertFalse(self.commands)
        self.assertIsNone(self.service.proc)
        self.assertFalse(self.service.token)

    def test_new_wall_replaces_warm_map(self):
        self.warm()
        self.revision += 1
        self.map(blocked=True)
        self.start()
        self.wait_for(lambda:self.service.proc is None)
        self.assertFalse(self.commands)
        self.assertFalse(self.service.state.get('gridCacheHit'))

    def test_superseded_delayed_result_cannot_launch(self):
        self.grid_delay = .18
        self.start()
        self.wait_for(lambda:'/api/route/grid' in self.calls)
        self.revision += 1
        self.map(blocked=True)
        self.wait_for(lambda:self.service.proc is None)
        self.assertGreaterEqual(self.calls.count('/api/route/grid'), 2)
        self.assertFalse(self.commands)

    def test_reset_after_warming(self):
        self.warm()
        self.ticket += 1
        self.map()
        self.start()
        self.wait_for(lambda:self.service.proc is None)
        self.assertFalse(self.commands)

    def test_mismatched_snapshots_refused(self):
        for raw, ticket in [(self.raw,None), (dict(self.raw,id=45),5),
                            (dict(self.raw,origin=[2,0,0]),5), (dict(self.raw,raw_cells=b''),5)]:
            with self.assertRaises(ValueError):
                self.service.grid_packet(self.revision,self.tile,raw,ticket)
