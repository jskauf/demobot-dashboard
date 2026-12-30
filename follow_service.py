"""Supervised Pi-local Follow. The browser sends consent and never supplies motor targets."""
import json
import math
import re
import secrets
import select
import shutil
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

FOLLOW_HZ = 40
FOLLOW_PERIOD_MS = 1000 // FOLLOW_HZ
MAX_REPLY_BYTES = 1024 * 1024

def mono():
    return time.monotonic_ns() // 1_000_000

def wall():
    return time.time_ns() // 1_000_000

def number(v, lo, hi):
    return type(v) in (int, float) and math.isfinite(v) and lo <= v <= hi

class BearingFeed:
    """Process the latest raw image once. A slow video consumer cannot queue work."""
    def __init__(self, source, detector):
        self.source = source
        self.detector = detector
        self.condition = threading.Condition()
        self.enabled = False
        self.generation = 0
        self.last = None
        self.boxes = {}
        self.frames = deque(maxlen=30)
        self.reason = 'idle'

    def enable(self, value):
        with self.condition:
            self.enabled = value
            self.generation += 1
            self.last = None
            self.frames.clear()
            self.boxes.clear()
            self.condition.notify_all()

    def read(self):
        with self.condition:
            return self.last, self.reason

    def for_video(self, frame):
        with self.condition:
            if not self.enabled:
                return None
            self.condition.wait_for(lambda: frame in self.boxes or not self.enabled, timeout=.055)
            return self.boxes.get(frame, b'null')

    def run(self, shutdown):
        processed = 0
        while not shutdown.is_set():
            with self.condition:
                if not self.enabled:
                    self.condition.wait(.25)
                    continue
                generation = self.generation
            frame, jpeg, stamp, *cadence = self.source()
            if not frame or frame <= processed or stamp is None:
                shutdown.wait(.004)
                continue
            processed = frame
            try:
                descriptors, torso = [], []
                data = self.detector.boxes(jpeg, frame_id=frame, captured_ms=stamp,
                                           bearing_only=True, descriptors=descriptors, torso=torso)
                rows = json.loads(data)
                valid = isinstance(rows, list) and rows and isinstance(rows[-1], dict) and rows[-1].get('poseMs') == stamp
                if valid:
                    valid = all(isinstance(b,list) and len(b)==5 and all(number(n,0,1) for n in b)
                                and b[0]<b[2] and b[1]<b[3] for b in rows[:-1])
            except Exception:
                valid = False
            with self.condition:
                if not self.enabled or generation != self.generation:
                    descriptors = None
                    continue
                if valid:
                    self.last = {'frame':frame, 'stamp':stamp, 'boxes':rows[:-1]}
                    if cadence and number(cadence[0],20,80):
                        self.last['periodMs'] = cadence[0]
                    if descriptors and len(descriptors) == len(rows)-1:
                        # Forward only through the private worker pipe. Video
                        # consumers receive the detector's stripped box bytes.
                        self.last['reid'] = descriptors
                        if len(torso)==1 and len(descriptors)==1 and descriptors[0] and number(torso[0],0,1):
                            self.last['torsoX'] = torso[0]
                    self.frames.append(stamp)
                    self.reason = 'boxes' if len(rows)>1 else 'empty'
                else:
                    self.reason = getattr(self.detector, 'reason', 'unavailable')
                self.boxes[frame] = data if valid else b'null'
                descriptors = None
                if len(self.boxes)>6:
                    del self.boxes[next(iter(self.boxes))]
                self.condition.notify_all()

class FollowService:
    def __init__(self, root, lock, drive, send, snapshot, interlock, camera, *, latest_grid=None, windows=None):
        self.root, self.lock, self.drive, self.send = root, lock, drive, send
        self.snapshot, self.interlock, self.camera = snapshot, interlock, camera
        self.latest_grid = latest_grid
        self.windows = windows
        self.session = None
        self.occupancy = None  # Private, replace-only snapshot outside debug events.
        self.state = dict(active=False, reason='Ready')
        self.events = deque(maxlen=60 * FOLLOW_HZ)
        self.used = deque(maxlen=64)
        self.last_transition = None

    def status(self, trace=False):
        with self.lock:
            return dict(self.state, events=list(self.events)) if trace else self.state.copy()

    @staticmethod
    def _packet(s, v=0., w=0., **kwargs):
        return dict(id=s['id'], pin=s['pin'], follow=s['token'], arm_session=s['arm'],
                    seq=s['seq'], v=v, w=w, **kwargs)

    def stop(self, why='Following stopped'):
        with self.lock:
            self.occupancy = None
            s, self.session = self.session, None
            if s is None:
                return
            self.camera.enable(False)
            s['closed'].set()
            status,ack = self.drive('/cmd',self._packet(s,end_follow=True))
            confirmed = status==200 and (ack.get('mine') or ack.get('armed') is False)
            if not confirmed:
                why += ' · brake unconfirmed'
            self.state = dict(active=False, reason=why, brakeAck=confirmed)
            self._event(dict(reason=why, active=False, v=0,w=0,ack=confirmed))

    def _event(self, info):
        event = dict(info, at=wall())
        self.events.append(event)
        key = (str(info['reason']).split(' · ')[0],info.get('active'))
        if key!=self.last_transition:
            self.last_transition=key
            print('Follow '+json.dumps(event,separators=(',',':'),ensure_ascii=False),flush=True)

    def request(self, action, data):
        if not isinstance(data,dict) or not isinstance(data.get('key'),str) or not re.fullmatch('[a-f0-9]{32}',data['key']):
            raise ValueError
        key = data['key']
        with self.lock:
            if action=='start':
                return self._start(key,data)
            s=self.session
            if action=='stop':
                if s and key!=s['key']:
                    return 409,{'error':'Follow owner changed'}
                if s:
                    self.stop()
                if key not in self.used:
                    self.used.append(key)
                return 200,self.state.copy()
            if action!='beat' or not s or key!=s['key']:
                return 409,{'error':self.state['reason'] if not s else 'Follow owner changed'}
            if mono()>=s['expires']:
                self.stop('Follow supervision expired')
                return 409,{'error':self.state['reason']}
            if (type(data.get('beat')) is not int or data['beat']<=s['beat'] or
                    type(data.get('focused')) is not bool or not number(data.get('sent'),wall()-350,wall()+150)):
                return 409,{'error':'Stale supervision'}
            s['beat']=data['beat']
            s['expires']=mono()+max(0,450-max(0,wall()-data['sent']))
            if s['enabled']!=data['focused']:
                self.occupancy = None
                s['generation']+=1
                s['after']=wall()
                s['enabled']=data['focused']
                if not s['enabled']:
                    s['seq']+=1
                    code, ack = self.drive('/cmd',self._packet(s,deadline_ms=mono()+120))
                    if code!=200 or not ack.get('mine'):
                        self.stop('Pause unconfirmed')
                        return 409,{'error':self.state['reason']}
                    self.state=dict(active=True,reason='Paused · return to dashboard')
            return 200,self.state.copy()

    def _start(self,key,data):
        if self.session or key in self.used:
            return 409,{'error':'Follow already active or cancelled'}
        owner,pin,arm=data.get('id'),data.get('pin',''),data.get('arm')
        if (not isinstance(owner,str) or not re.fullmatch('[a-z0-9]{8,12}',owner)
                or not isinstance(arm,str) or not arm or not isinstance(pin,str) or len(pin)>48
                or not number(data.get('spacing'),1,50) or not number(data.get('height'),0,239)):
            raise ValueError
        reason=self.interlock()
        if reason:return 409,{'error':reason}
        code,d=self.drive('/status',None)
        if (code!=200 or not d.get('follow_capable') or not d.get('armed') or not d.get('online')
            or arm!=d.get('web_arm_session') or d.get('estop') or d.get('fault') or d.get('level')!=1
            or d.get('rpm')!=[0,0] or not number(d.get('rpm_stamp_ms'),wall()-350,wall()+50)
            or d.get('driver') not in ('',None,'web:'+owner)):
            return 409,{'error':'Park, arm this dashboard and select Medium'}
        node=shutil.which('node') or str(Path.home()/'.local/bin/node')
        if not Path(node).is_file():return 503,{'error':'Follow worker unavailable'}
        s=dict(id=owner,key=key,pin=pin,arm=arm,seq=0,enabled=False,beat=0,after=wall(),generation=0,
               height=data['height'],spacing=data['spacing'],token=secrets.token_hex(16),closed=threading.Event())
        self.used.append(key)
        code,result=self.drive('/cmd',self._packet(s,start_follow=True,deadline_ms=mono()+250))
        if code!=200 or not result.get('mine'):
            return 409,{'error':'Drive did not grant Follow control'}
        s['expires']=mono()+450
        self.occupancy=None
        self.session=s
        self.state=dict(active=True,reason='Looking for tag wearer')
        self.camera.enable(True)
        try:
            threading.Thread(target=self._run,args=(s,node),daemon=True).start()
        except Exception:
            self.stop('Follow worker unavailable')
            raise
        return 200,self.state.copy()

    @staticmethod
    def _exchange(worker,packet,timeout):
        worker.stdin.write(json.dumps(packet,separators=(',',':'),allow_nan=False).encode()+b'\n')
        worker.stdin.flush()
        return FollowService._read_reply(worker,timeout)

    @staticmethod
    def _read_reply(worker,timeout):
        # Wait for each chunk against the original deadline. A late recheck
        # can resume a partial line, and no reply can grow without bound.
        deadline = time.monotonic() + timeout
        if not hasattr(worker, '_reply_buffer'):
            worker._reply_buffer = bytearray()
        data = worker._reply_buffer
        start = 0
        while True:
            end = data.find(b'\n', start)
            if end >= 0:
                line = data[:end]
                del data[:end+1]
                return json.loads(line)
            if len(data) >= MAX_REPLY_BYTES:
                raise ValueError('Oversized Follow worker reply')
            left = timeout if not start else deadline - time.monotonic()
            if left <= 0 or not select.select([worker.stdout],[],[],left)[0]:
                raise TimeoutError('Follow worker delayed')
            start = len(data)
            chunk = worker.stdout.read1(min(65536, MAX_REPLY_BYTES-start))
            if not chunk:
                raise ValueError('Incomplete Follow worker reply')
            data.extend(chunk)

    def _run(self,s,node):
        worker=None
        why='Follow worker unavailable'
        try:
            started=mono()
            if self.windows:
                s['windows']=self.windows()
                threading.Thread(target=s['windows'].run,args=(self.root,node,s['closed'],self._exchange),
                                 daemon=True,name='follow-windows').start()
            worker=subprocess.Popen([node,str(self.root/'follow_runner.js'),'--ready'],cwd=self.root,
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=-1)
            # A cold Node import is separate from deciding on a sensor packet.
            # The robot stays at zero until the worker is ready, the original
            # lease is current and a fresh observation passes every check.
            if self._read_reply(worker,.35) != {'ready': True}:
                raise ValueError('Follow worker initialization failed')
            startup=mono()-started
            grid=None
            hold_trigger=None
            pending_check=None
            # Private receipt for the previous decision. Only the supervisor
            # knows what survived the final map check and the driver's ACK.
            dispatch=None
            while not s['closed'].is_set():
                if pending_check:
                    # A zero was sent on the missed cycle. Discard that one
                    # response before taking fresh observations. A hung or
                    # out-of-order worker still revokes Follow entirely.
                    missed,limit=pending_check
                    left=limit-mono()
                    if left<=0:raise TimeoutError('Map check stalled')
                    late=self._read_reply(worker,left/1000)
                    if late.get('seq')!=missed:raise ValueError('Mismatched late map check')
                    pending_check=None
                start=mono()
                with self.lock:
                    if s is not self.session:return
                    if start>=s['expires']:
                        why='Follow supervision expired'
                        break
                    why=self.interlock()
                    if why:break
                    generation=s['generation']
                    enabled=s['enabled']
                    s['seq']+=1
                    seq=s['seq']
                packet=self.snapshot(grid)
                d=packet['sensors']
                observation=packet.pop('_bearing',None)
                camera,health=observation if observation is not None else self.camera.read()
                packet.update(mono=start,seq=seq,enabled=enabled,after=s['after'],generation=generation,
                              spacing=s['spacing'],height=s['height'],camera=camera,dispatch=dispatch)
                out=self._exchange(worker,packet,.24)
                new_frame='occupancy' in out
                frame=out.pop('occupancy', None)
                if out.get('seq')!=seq or not out.get('active'):
                    why=out.get('reason') or 'Follow controller stopped'
                    break
                out['workerStartMs']=startup
                out['requestedV'],out['requestedW']=out['v'],out['w']
                grid=out['gridId']
                dispatch_grid=grid
                hold=None
                out['gridRefresh']=packet.get('grid') is not None
                out['preparedGrid']=bool((packet.get('grid') or {}).get('prepared'))
                out['gridShape']=([packet['grid']['width'],packet['grid']['height']]
                                  if packet.get('grid') else None)
                # At most one map-only retry and no change to any clock or
                # deadline. Never wait on the planner while holding drive_lock.
                if (self.latest_grid and enabled and (out['v'] or out['w']) and
                        grid==d['mapping']['id'] and start+out['remaining']-mono()>25):
                    updated=self.latest_grid(d)
                    if updated:
                        check=dict(recheck=True,seq=seq,previous=grid,grid=updated,
                                   ticket=d['mapping']['reset']['ticket'])
                        due=start+min(45,out['remaining']-12)
                        budget=due-mono()
                        reply=None
                        if budget>0:
                            try:
                                reply=self._exchange(worker,check,budget/1000)
                            except TimeoutError:
                                pending_check=(seq,start+240)
                            else:
                                if reply.get('seq')!=seq:raise ValueError('Mismatched map check')
                        out['recheckLate']=reply is None or mono()>due
                        if (not out['recheckLate'] and reply.get('approved') is True
                                and reply.get('gridId')==updated['id']):
                            dispatch_grid=updated['id']
                            out['recheckedFrom']=grid
                            out['gridId']=dispatch_grid
                        else:
                            hold='grid'
                            out.update(v=0,w=0,reason='Rechecking new map',blocked=True)
                    elif updated is False:
                        hold='grid'
                        out.update(v=0,w=0,reason='Rechecking new map',blocked=True)
                with self.lock:
                    if s is not self.session:return
                    if generation!=s['generation']:
                        dispatch=None
                        continue
                    why=self.interlock()
                    if why:break
                    now=mono()
                    if now>=s['expires']:
                        why='Follow supervision expired'
                        break
                    v,w=out['v'],out['w']
                    if not number(v,0,.52) or not number(w,-.625,.625) or v+.6*abs(w)>.520000001:
                        why='Invalid follow demand'
                        break
                    until=min(start+out['remaining'],s['expires'])
                    if not enabled or until-now<12 or grid!=d['mapping']['id']:
                        if v or w:
                            hold='grid' if grid!=d['mapping']['id'] else 'expired'
                            out['reason']='Rechecking new map' if hold=='grid' else 'Rechecking fresh sensor data'
                        v=w=0
                    if not (v or w):until=now+140
                    command=self._packet(s,v,w,deadline_ms=until)
                    code,ack=self.send(command,dispatch_grid,d['mapping']['reset']['ticket'])
                    if code!=200 or not ack.get('mine'):
                        why=ack.get('error') or 'Drive authority changed'
                        break
                    if ack.get('held_for_grid'):
                        hold='grid'
                        v=w=0
                        out['reason']='Rechecking new map'
                    # Do not acknowledge the worker's proposed request if
                    # either recheck substituted a brake. Preserve the actual
                    # lease, including shortening by the supervision deadline.
                    accepted_at=mono()
                    dispatch=dict(seq=seq,v=v,w=w,at=accepted_at,until=until)
                    if hold:
                        dispatch['hold']=out['dispatchHold']=hold
                    out['acceptedMs']=accepted_at-start
                    out['leaseMs']=max(0,until-accepted_at) if (v or w) else 0
                    # Preserve the initial cause separately while the displayed
                    # reason tracks the current condition on every decision.
                    hold_trigger=None if (v or w) else (hold_trigger or out['reason'])
                    out['holdTrigger']=hold_trigger
                    if new_frame:
                        self.occupancy=frame if enabled and isinstance(frame,dict) else None
                    self.state=dict(active=True,control_hz=FOLLOW_HZ,reason=out['reason'],target=out.get('target'),gridId=dispatch_grid,
                                    holdTrigger=hold_trigger,recoveryCause=out.get('recoveryCause'),
                                    cameraAgeMs=out.get('cameraAgeMs'),scanAgeMs=out.get('scanAgeMs'),
                                    searchLeaseMs=out.get('searchLeaseMs'),leaseMs=out['leaseMs'],
                                    stamp=out.get('stamp'),vision=out.get('vision'),time=wall())
                    self._event({**out,'v':v,'w':w,'ack':True,'detector':health,'computeMs':now-start,
                                 'tickMs':mono()-start,'rpm':ack.get('rpm'),'rpmStamp':ack.get('rpm_stamp_ms'),
                                 'poseStamp':d['mapping'].get('pose_stamp_ms'),'scan':d['lidar'].get('id')})
                # Charge work to this cycle. Never burst through a missed deadline.
                s['closed'].wait(max(.001,(FOLLOW_PERIOD_MS-(mono()-start))/1000))
        except TimeoutError:
            why='Follow worker delayed'
        except Exception as exc:
            why='Follow worker interrupted'
            print(why,type(exc).__name__,str(exc)[:140],flush=True)
        finally:
            with self.lock:
                if s is self.session:self.stop(why or 'Following stopped')
            if worker is not None:
                if worker.poll() is None:worker.terminate()
                try:worker.wait(.5)
                except subprocess.TimeoutExpired:
                    worker.kill()
                    worker.wait()
                worker.stdin.close()
                worker.stdout.close()
