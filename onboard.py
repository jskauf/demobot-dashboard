"""Control-side entry points. No browser, web listener or renderer in a motion cycle."""
from email.message import Message
from io import BytesIO
import json
import math
import time
from types import SimpleNamespace
from control_bus import mark_ack, profile

def result(code, body, kind='application/json', headers=None):
    if not isinstance(body, bytes):
        body = json.dumps(body, allow_nan=False, separators=(',', ':')).encode()
    return dict(status=code,kind=kind,headers=headers or {}), body

def reject(reason, code=409):
    return dict(status=code,error=reason,kind='application/json',headers={}), b''

def route_snapshot(packet, cached):
    """Omit only the immutable points already held by this private reader."""
    if not isinstance(cached,list) or len(cached)!=4:
        return packet
    scan = packet.get('lidar') or {}
    reset = (packet.get('mapping') or {}).get('reset') or {}
    ticket,sid,stamp,points = reset.get('ticket'),scan.get('id'),scan.get('stamp'),scan.get('points')
    if (reset.get('pending') is not False or type(ticket) is not int or ticket<0
            or type(sid) is not int or sid<=0 or type(stamp) not in (int,float) or not math.isfinite(stamp)
            or not points or len(points)!=scan.get('count')
            or cached != [ticket,sid,stamp,len(points)]):
        return packet
    # Clock, acquisition time, odometry anchor, floor and safety data are
    # always from the latest telemetry read. Never mutate shared samples.
    compact = dict(scan,reuse_points=True)
    del compact['points']
    return dict(packet,lidar=compact)

def snapshot_reply(d, cached):
    if not hasattr(d, 'prepared_points'):
        return result(200,route_snapshot(d.telemetry(),cached))
    packet = route_snapshot(d.telemetry(decision=True),cached)
    if profile.builder is not None and cached is None:
        return result(200, profile.builder.encode(packet, d.prepared_points))
    return _telemetry_reply(packet, d.prepared_points)


def _telemetry_reply(packet, prepared):
    # Viewer packets include fields deliberately absent from route snapshots.
    # Share only the exact immutable array, never the surrounding message.
    scan = packet.get('lidar')
    if prepared is None or not scan or scan.get('points') is not prepared[0]:
        # Either reuse_points is set, or a new sweep raced this read. In the
        # latter case encode the original snapshot, never a newer set of rays.
        return result(200,packet)
    # Both objects are freshly built. Reuse only the JSON array created from
    # this exact immutable sweep. Keep ordinary JSON and the same wire format.
    fields = dict(packet)
    fields.pop('lidar')
    dynamic = dict(scan)
    dynamic.pop('points')
    def encode(obj):
        return json.dumps(obj,separators=(',',':'),allow_nan=False).encode()
    body = encode(fields)[:-1]+b',"lidar":'+encode(dynamic)[:-1]+b',"points":'+prepared[1]+b'}}'
    return result(200,body)


def command(d, request):
    """Route requests are a subset of ordinary drive commands. The runner
    cannot arm, select a speed, supply a PIN or mint an operator lease.
    """
    v,w = request.get('v'),request.get('w')
    token,source = request.get('token'),request.get('id')
    issued = request.get('time_ms')
    if (not isinstance(token,str) or not isinstance(source,str) or
            not all(type(x) in (float,int) and math.isfinite(x) and abs(x)<=1 for x in (v,w))
            or abs(v)+abs(w)>1.000001):
        return reject('Invalid route request',400)
    moving = bool(v or w)
    queued = time.monotonic_ns()
    with d.drive_lock:
        locked = time.monotonic_ns()
        wait = round((locked-queued)/1e6,3)
        if not d.routes.valid_command(token,source,moving):
            return reject('The onboard route has ended')
        if moving:
            if type(issued) is not int or not -200 <= time.time()*1000-issued <= 475:
                return reject('Drive command expired')
            if (d.stop_event.is_set() or d.map_reset['pending'] or
                    request.get('ticket') != d.map_reset['ticket']):
                return reject('Map reset or controller unavailable')
            drive = d.sample('drive_status',.55)[1]
            if (not drive or not drive.get('online') or not drive.get('armed') or
                    drive.get('estop') or drive.get('fault') or drive.get('level') != request.get('level')
                    or request.get('level') != d.routes.state.get('level')
                    or drive.get('web_arm_session') != d.routes.arm_session):
                return reject('Drive authorization changed')
        validated = time.monotonic_ns()
        cmd = dict(id=source,pin=d.routes.pin,v=v,w=w)
        if moving and type(request.get('wallEpoch')) is int:
            cmd['_wall_epoch'] = request['wallEpoch']
        if request.get('batteryHome') is True:
            code,reply = d.forward_motion(cmd,token,battery_home=True)
        else:
            code,reply = d.forward_motion(cmd,token)
        acknowledged = time.monotonic_ns()
        mark_ack()
        if code != 200:
            return reject(reply.get('error','Drive command rejected'),code)
        state = {k:reply.get(k) for k in ('armed','online','mine','fault','estop')}
        if reply.get('wallHeld'):
            state['wallHeld'] = True
        state['timing'] = dict(d.motor_link.timing,lockWaitMs=wait)
        if request.get('profile') is True:
            state['timing'].update(commandQueuedUs=queued//1000,commandLockedUs=locked//1000,
                                   commandValidatedUs=validated//1000,commandAckUs=acknowledged//1000)
    if request.get('profile') is True:
        state['timing']['commandUnlockedUs'] = time.monotonic_ns()//1000
    return result(200,state)

def dispatcher(d, options):
    """Keep origin, peer address, reset and ownership checks in one place.
    The gateway copies the actual socket endpoints, never forwarding headers.
    """
    server = SimpleNamespace(server_port=options.port,origins=frozenset(options.origin))
    class Operation(d.Handler):
        def __init__(self,meta,body):
            self.server=server
            self.command=meta['method']
            self.path=meta['path']
            self.rfile=BytesIO(body)
            self.headers=Message()
            for k,v in meta['headers']:
                if k.lower() != 'content-length':
                    self.headers[k]=v
            self.headers['Content-Length']=str(len(body))
            self.client_address=(meta.get('peer','127.0.0.1'),0)
            self.request=SimpleNamespace(getsockname=lambda:(meta.get('local','127.0.0.1'),options.port))
            self.reply=None

        def send(self,code,payload,kind='application/json',headers=None):
            # Defer serialization and all network I/O until after releasing
            # any locks taken while validating the operation.
            self.reply=(code,payload,kind,headers)

    def dispatch(meta,body):
        op=meta['op']
        if op=='snapshot':
            slot = getattr(d.routes, 'decision_slot', None) if meta.get('profile') is True else None
            if slot is None:
                return snapshot_reply(d,meta.get('cachedScan'))
            # Observe a fallback as it enters the supervisor. Only metadata
            # changes. Always collect the normal fresh socket snapshot.
            building, waiting, published = slot.building, slot.wake.is_set(), slot.published
            header, data = snapshot_reply(d,meta.get('cachedScan'))
            header.update(slot_building=building, slot_waiting=waiting,
                          slot_published_during_read=slot.published!=published)
            return header, data
        if op=='layout':
            return result(200,d.robot_geometry)
        if op=='command':
            return command(d,meta)
        if op=='grid':
            with d.lock:
                revision,tile=d.sample('map',math.inf)
                raw=d.sample('follow_grid',math.inf)[1]
                ticket=None if d.map_reset['pending'] else d.map_reset['ticket']
            try:
                packet=d.routes.grid_packet(revision,tile,raw,ticket)
            except (KeyError,TypeError,ValueError,OverflowError):
                return reject('Waiting for matching occupancy data',503)
            return result(200,packet,'application/octet-stream')
        if op=='live':
            packet = d.telemetry(compact=True)
            return _telemetry_reply(packet, getattr(d, 'prepared_points', None))
        if op=='display':
            revision,tile=d.sample('map',math.inf)
            if tile is None:
                return result(503,{'error':'Waiting for SLAM map'})
            if revision==meta.get('after'):
                return dict(status=204,id=revision),b''
            return dict(status=200,id=revision,geometry=tile.geometry()),tile.raw_cells
        if op not in ('ros','web') or meta.get('method') not in ('GET','POST'):
            return result(400,{'error':'Invalid operation'})
        path=meta['path']
        if op=='ros':
            if path.split('?')[0] not in ('/internal/sensors','/internal/ros','/internal/mapping',
                    '/internal/mapping/bulk','/api/odometry-input','/api/camera.jpg'):
                return result(403,{'error':'Unsupported bridge operation'})
        elif (not path.startswith('/api/') or path.startswith(('/api/live','/api/camera-stream'))
              or path=='/api/map'):
            return result(404,{'error':'Not found'})
        handler=Operation(meta,body)
        if handler.headers.get('X-DemoBot-Route') is not None:
            return result(403,{'error':'Use the private route channel'})
        if handler.command=='GET':
            handler.do_GET()
        else:
            handler.do_POST()
        if not handler.reply:
            raise ValueError('No response')
        return result(*handler.reply)
    return dispatch
