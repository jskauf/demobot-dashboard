"""Use the regular, version-checked map save path. No drive or load requests."""
import hashlib
import http.client
import json
import math
from pathlib import Path
import re
import shutil
import time

INTERVAL = 300
QUIET = 8
KEEP_PREVIOUS = 3
ROOT = Path.home() / 'demobot-maps/library'
MARKER = 'automatic-save.json'


def api(resource, body=None):
    conn = http.client.HTTPConnection('127.0.0.1',8090,timeout=4)
    try:
        if body is None:
            conn.request('GET','/api/'+resource)
        else:
            if resource != 'maps/save':
                raise ValueError('Only map saves are supported')
            conn.request('POST','/api/maps/save',json.dumps(body),{
                'Origin':'http://127.0.0.1:8090','Content-Type':'application/json','X-DemoBot-Map':'1'})
        response = conn.getresponse()
        data = json.loads(response.read())
        if response.status not in (200,202):
            raise ValueError(data.get('error','Map request declined'))
        return data
    finally:
        conn.close()


def directory(root, identity):
    if not re.fullmatch('[0-9a-f]{32}',identity):
        raise ValueError('Invalid floor ID')
    path=root/identity
    if path.is_symlink() or not path.is_dir():
        raise ValueError('Missing floor')
    return path


def read(path):
    if path.is_symlink():
        raise ValueError('Unexpected map link')
    return json.loads(path.read_text())


def fingerprint(tile):
    # A new ROS sequence or a person walking by is not a change to the graph.
    geometry = [tile[k] for k in ('width','height','resolution','origin')]
    return (geometry,hashlib.sha256(tile['png'].encode('ascii')).digest())


def retain(root, newest):
    # This floor's predecessor chain is needed for the dropdown and trusted
    # wall reference. Keep all metadata, previews, manual and recovery maps.
    # Only retire the large graph pair of older saves made by this service.
    protected = {newest}
    for name in ('selected.json','trusted-reference.json','recovery.json'):
        if (root/name).exists():
            protected.add(read(root/name)['id'])
    identity=newest
    seen=set()
    count=0
    while identity and identity not in seen:
        seen.add(identity)
        folder=directory(root, identity)
        meta=read(folder/'meta.json')
        if meta['id']!=identity or meta['backup']:
            return
        parent=meta.get('replaces')
        marker=folder/MARKER
        if identity not in protected and marker.is_file() and parent and read(marker)=={
            'id':identity,'parent':parent,'savedMs':meta['savedMs']}:
            count+=1
            if count>KEEP_PREVIOUS:
                for ext in ('data','posegraph'):
                    graph=folder/('graph.'+ext)
                    if graph.is_file() and not graph.is_symlink():
                        graph.unlink()
        identity=parent


def candidate(status, sample):
    m=sample['mapping']
    drive=sample.get('drive') or {}
    identity=status.get('activeId')
    check=status.get('localization') or {}
    now=sample['clock_ms']
    if (not identity or identity!=status.get('selectedId') or status.get('navigationBlocked',True)
            or status.get('driftConfirmed') or status['operation']['state']=='working'
            or check.get('drift') or check.get('ambiguous') or check.get('state') in ('disagree','unavailable')
            or not m.get('pose') or not m.get('id') or not m.get('wheels_online') or m['reset']['pending']
            or not sample.get('ros',{}).get('online') or not drive.get('online') or drive.get('fault')
            or drive.get('armed') is not False or drive.get('rpm')!=[0,0]
            or drive.get('follow_active') or drive.get('driver')
            or not 0<=now-(drive.get('rpm_stamp_ms') or 0)<=500
            or not 0<=now-(m.get('pose_stamp_ms') or 0)<=350
            or not 0<=now-(sample['lidar'].get('stamp') or 0)*1000<=350):
        return
    return next((row for row in status['maps'] if row['id']==identity and not row['backup']),None)


class Autosave:
    def __init__(self, root=ROOT, call=api):
        self.root,self.api=root,call
        self.quiet=None
        self.seen=None
        self.retry=0

    def idle(self):
        return (not self.api('route/status')['running'] and not self.api('follow/status')['active']
                and not self.api('voice/status')['enabled'])

    def tick(self, now):
        if now<self.retry:
            return
        sample=self.api('telemetry')
        status=self.api('maps')
        row=candidate(status,sample)
        m=sample['mapping']
        if not row or sample['clock_ms']-row['savedMs']<INTERVAL*1000:
            self.quiet=None
            return
        identity=row['id']
        key=(identity,m['reset']['ticket'],m['id'])
        if key==self.seen:
            self.quiet=None
            return
        if not self.quiet or self.quiet[0]!=key or math.dist(self.quiet[2][:2],m['pose'][:2])>.02:
            self.quiet=(key,now,m['pose'])
            return
        if now-self.quiet[1]<QUIET:
            return
        self.quiet=None
        if not self.idle():
            return
        current=self.api('map')
        if current['id']!=key[2]:
            return
        folder=directory(self.root,identity)
        if fingerprint(current)==fingerprint(read(folder/'preview.json')):
            self.seen=key
            return
        if shutil.disk_usage(self.root).free<max(1024**3,3*sum(f.stat().st_size for f in folder.glob('graph.*'))):
            raise ValueError('Low storage, automatic save deferred')
        # Recheck immediately before submitting. MapLibrary rechecks identity,
        # savedMs, stationarity and localization under the dashboard drive lock.
        fresh=self.api('telemetry')
        if (fresh['mapping']['id']!=key[2] or fresh['mapping']['reset']['ticket']!=key[1]
                or candidate(self.api('maps'),fresh)!=row or not self.idle()):
            return
        self.retry=now+60
        response=self.api('maps/save',dict(id=identity,savedMs=row['savedMs']))
        if response.get('action')!='save':
            raise ValueError('Save not accepted')
        print('Saving changes to',row['name'],flush=True)
        deadline=time.monotonic()+45
        while time.monotonic()<deadline:
            status=self.api('maps')
            op=status['operation']
            if op.get('state')=='working':
                time.sleep(.5)
                continue
            new=status['activeId']
            if (op.get('state')!='done' or op.get('action')!='save' or new!=op.get('id')
                    or not new or new==identity or status['selectedId']!=new):
                raise ValueError('Automatic save not confirmed')
            dest=directory(self.root,new)
            meta=read(dest/'meta.json')
            if (meta.get('replaces')!=identity or meta['name']!=row['name'] or meta['backup']
                    or not all((dest/('graph.'+ext)).stat().st_size for ext in ('data','posegraph'))):
                raise ValueError('Map revision changed')
            with (dest/MARKER).open('x') as note:
                json.dump(dict(id=new,parent=identity,savedMs=meta['savedMs']),note)
            self.seen=(new,key[1],key[2])
            self.retry=now+INTERVAL
            print('Autosaved',meta['name'],new,flush=True)
            retain(self.root,new)
            return new
        raise TimeoutError('Save status timed out')


def main():
    watch=Autosave()
    print('Watching the active floor every five minutes. Only changed, verified maps are saved while parked and disarmed.',flush=True)
    while True:
        try:
            watch.tick(time.monotonic())
        except (OSError,http.client.HTTPException,KeyError,TypeError,ValueError) as error:
            watch.quiet=None
            watch.retry=time.monotonic()+30
            print('Autosave deferred',str(error)[:150],flush=True)
        time.sleep(3)


if __name__=='__main__':
    main()
