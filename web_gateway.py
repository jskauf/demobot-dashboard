"""Public presentation process. No sensor collectors or motion loops start here."""
from concurrent.futures import ThreadPoolExecutor
from compute_pool import presentation_thread
from io import BytesIO
from ipaddress import ip_network
import json
import signal
import sys
import threading
import time
from PIL import Image
from control_bus import Peer, PERCEPTION_ADDRESS
import dashboard as app
from map_display import render_map

link = Peer()
perception = Peer(PERCEPTION_ADDRESS)
image_lock = threading.Lock()
last_map = None
# A keep-alive HTTP thread can later receive Stop. Restrict only dedicated
# renderers. Use separate workers so a large map cannot stall camera previews.
maps = ThreadPoolExecutor(max_workers=1, initializer=presentation_thread)
previews = ThreadPoolExecutor(max_workers=1, initializer=presentation_thread)

class DisplayFrames:
    """Share work across browsers without holding a lock during network writes."""
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = None
        self.started = 0.

    def get(self, exchange, driving, detect, previous):
        with self.lock:
            now = time.monotonic()
            if self.latest and now-self.started < .055:
                key, frame, boxes, stamp = self.latest
                if key != previous and (not detect or boxes is not None):
                    return self.latest
                if key == previous:
                    return previous, None, None, 0
            meta, data = exchange('/api/camera.jpg?after='+str(previous),
                                  headers=[('X-BotBox-People','1')] if detect else [])
            if meta['status'] != 200:
                return previous, None, None, 0
            fields = meta['headers']
            key = int(fields['X-Frame-Id'])
            stamp = int(fields.get('X-Capture-Ms') or 0)
            boxes = fields.get('X-Person-Boxes','null').encode('ascii') if detect else None
            if self.latest and key == self.latest[0] and stamp == self.latest[3]:
                frame = self.latest[1]
                boxes = boxes or self.latest[2]
            else:
                frame = (Gateway.preview(data, app.DRIVING_CAMERA_SIZE) if driving
                         else app.parked_display(bytes(data)))
            self.latest = key, frame, boxes, stamp
            self.started = now
            return self.latest


display_frames = {False: DisplayFrames(), True: DisplayFrames()}


class Gateway(app.Handler):
    # One response body per client request. Never hold a supervisor lock or
    # a control-path socket while talking to a slow browser.
    disable_nagle_algorithm = True

    def exchange(self, path, body=b'', headers=None):
        selected = ('Host','Origin','Content-Type','X-DemoBot-Drive','X-DemoBot-Map',
                    'X-DemoBot-Route','X-BotBox-Grid','X-BotBox-People','X-BotBox-Bearing')
        fields = ([(k,self.headers[k]) for k in selected if k in self.headers] if headers is None else headers)
        source = perception if self.command == 'GET' and path.partition('?')[0] in (
            '/api/camera.jpg', '/api/camera-preview.jpg', '/api/uwb') else link
        return source.call(dict(op='web',method=self.command,path=path,headers=fields,
                              peer=self.client_address[0],local=self.request.getsockname()[0]),
                         body,timeout=8.)

    def forward(self, body=b''):
        try:
            meta, data = self.exchange(self.path, body)
        except OSError:
            self.send(503,{'error':'Controller unavailable'})
            return
        self.send(meta['status'],bytes(data),meta['kind'],meta['headers'])

    def live_bytes(self):
        return link.call({'op':'live'})[1]

    def stream_camera(self, driving):
        # This response owns its connection until disconnect. Keep encoding
        # here so the existing per-thread video CPU budget is still accurate.
        self.close_connection = True
        presentation_thread()
        return super().stream_camera(driving)

    def stream_frame(self, driving, with_people, previous):
        return display_frames[driving].get(self.exchange, driving, with_people, previous)

    @staticmethod
    def preview(data,size):
        with Image.open(BytesIO(data)) as source:
            source.draft('RGB',app.DRIVING_CAMERA_SIZE)
            output=BytesIO()
            source.resize(size,Image.Resampling.BILINEAR).save(output,format='JPEG',quality=52)
            return output.getvalue()

    def display_map(self):
        global last_map
        with image_lock:
            info,raw=link.call(dict(op='display',after=last_map and last_map['id']),timeout=4)
            if info['status']==200:
                last_map=dict(maps.submit(render_map, info['geometry'], bytes(raw)).result(),id=info['id'])
            tile=last_map if info['status'] in (200,204) else None
        if tile is None:
            self.send(503,{'error':'Waiting for SLAM map'})
        else:
            self.send(200,tile)

    def do_GET(self):
        if self.path.startswith('/internal/'):
            self.send(403,{'error':'Private sensor channel only'})
        elif self.path=='/api/map':
            self.display_map()
        elif self.path.split('?')[0]=='/api/camera-preview.jpg':
            meta,data=self.exchange(self.path.replace('camera-preview.jpg','camera.jpg',1))
            headers=meta['headers']
            if meta['status']==200 and data:
                data=previews.submit(self.preview,data,app.SLOW_CAMERA_SIZE).result()
            if meta['status'] in (200,204):
                headers.update({'X-Frame-Width':str(app.SLOW_CAMERA_SIZE[0]),
                                'X-Frame-Height':str(app.SLOW_CAMERA_SIZE[1])})
            self.send(meta['status'],bytes(data),meta['kind'],headers)
        elif self.path in ('/api/live','/api/camera-stream','/api/camera-stream?driving=1') or not self.path.startswith('/api/'):
            super().do_GET()
        else:
            self.forward()

    def do_POST(self):
        try:
            if self.headers.get('Transfer-Encoding') or len(self.headers.get_all('Content-Length',[]))>1:
                raise ValueError
            size=int(self.headers.get('Content-Length',0))
            if not 0 <= size <= 4096:
                raise ValueError
            body=self.rfile.read(size)
            if len(body)!=size:
                raise ValueError
        except (ValueError,OverflowError):
            self.close_connection=True
            self.send(400,{'error':'Invalid request size'})
            return
        self.forward(body)

    def finish(self):
        try:
            super().finish()
        finally:
            link.close()
            perception.close()

def run(config):
    servers=[app.DashboardServer((address,config['port']),Gateway) for address in config['listen']]
    for server in servers:
        server.networks=tuple(ip_network(x) for x in config['networks'])
        server.origins=frozenset(config['origins'])
        threading.Thread(target=server.serve_forever,daemon=True).start()
    for sig in (signal.SIGTERM,signal.SIGINT):
        signal.signal(sig,lambda *_:app.stop_event.set())
    app.stop_event.wait()
    for server in servers:
        server.shutdown()
        server.server_close()

if __name__=='__main__':
    run(json.loads(sys.argv[1]))
