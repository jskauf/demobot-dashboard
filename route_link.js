'use strict';

// One ordered exchange on each private channel. A timeout discards the socket,
// never resend a command whose acceptance is unknown.
const net = require('node:net');
// Microseconds avoid loss of integer precision in long-running traces.
// Subtract durations only. The two processes may use different epochs.
const monoUs = () => Number(process.hrtime.bigint()/1000n);

function scanKey(packet) {
  const s=packet?.lidar, reset=packet?.mapping?.reset;
  if (reset?.pending!==false || !Number.isSafeInteger(reset.ticket) || reset.ticket<0 ||
      !Number.isSafeInteger(s?.id) || s.id<=0 || !Number.isFinite(s.stamp) ||
      !Number.isSafeInteger(s.count) || s.count<=0 || s.count>8192) return null;
  return [reset.ticket,s.id,s.stamp,s.count];
}

const fs = require('node:fs');
const {crc32} = require('node:zlib');
const SLOT_HEADER = 28;
const SLOT_LIFETIME_US = 25000;

class DecisionReader {
  constructor(fd) {
    this.fd = fd;
    this.header = Buffer.alloc(SLOT_HEADER);
    this.confirm = Buffer.alloc(SLOT_HEADER);
    this.body = Buffer.alloc(16384);
  }

  latest(ticket, stamps) {
    // One attempt only. A stale, torn, or unsupported read falls back to
    // the regular sensor request, never to a previously parsed snapshot.
    if (typeof crc32 !== 'function' || !Number.isSafeInteger(ticket)) return null;
    try {
      const h = this.header;
      if (fs.readSync(this.fd,h,0,h.length,0)!==h.length || !h.readUInt32LE(0)) return null;
      const n=h.readUInt32LE(4);
      const start=Number(h.readBigUInt64LE(12)), until=Number(h.readBigUInt64LE(20));
      if (n<2 || n>2000000 || !Number.isSafeInteger(start) || !Number.isSafeInteger(until) ||
          until<=start || until-start>SLOT_LIFETIME_US || monoUs()>=until) return null;
      if (n>this.body.length) this.body=Buffer.alloc(n);
      if (fs.readSync(this.fd,this.body,0,n,SLOT_HEADER)!==n) return null;
      const bytes=this.body.subarray(0,n);
      if (crc32(bytes)!==h.readUInt32LE(8)) return null;
      const value=JSON.parse(bytes);
      const reset=value.mapping?.reset, floor=value.mapping?.floor;
      if (reset?.pending!==false || reset.ticket!==ticket || !value.mapping?.id ||
          !value.drive || !value.ros || !value.ultrasonic || !scanKey(value) ||
          !Array.isArray(value.lidar.points) || value.lidar.points.length!==value.lidar.count) return null;
      const age=Date.now()-value.clock_ms;
      if (!Number.isFinite(age) || age<0 || age>25 ||
          (floor && !(Date.now()-floor.stampMs>=-20 && Date.now()-floor.stampMs<=300))) return null;
      if (fs.readSync(this.fd,this.confirm,0,h.length,0)!==h.length || !h.equals(this.confirm)) return null;
      const now=monoUs();
      if (now<start || now>=until) return null;
      stamps.sharedSnapshot=true;
      stamps.sharedAgeUs=now-start;
      stamps.snapshotBytes=n;
      return value;
    } catch {
      return null;
    }
  }
}

class RouteLink {
  constructor(path) {
    this.path = path;
    this.socket = null;
    this.pending = false;
    this.scan = null;
  }

  snapshot(reader, ticket, timeout, stamps) {
    stamps.sharedSnapshot = false;
    const value = reader?.latest(ticket, stamps);
    if (!value) return this.call('snapshot', {}, timeout, stamps);
    const key = scanKey(value);
    const same = this.scan && key.every((n,i)=>n===this.scan.key[i]);
    if (same) value.lidar.points = this.scan.points;
    else this.scan = {key, points:value.lidar.points};
    stamps.snapshotReused = !!same;
    return value;
  }

  call(op, params, timeout, stamps) {
    if (this.pending) return Promise.reject(Error('Concurrent control request'));
    if (stamps) stamps[op+'EnqueuedUs']=monoUs();
    const socket = this.socket?.destroyed ? null : this.socket;
    if (!socket) this.scan=null;
    const cachedScan=op==='snapshot' ? this.scan?.key : undefined;
    const packet = Buffer.from(JSON.stringify({op, ...params, cachedScan, profile:stamps ? true : undefined}));
    const request = Buffer.alloc(8 + packet.length);
    request.writeUInt32BE(packet.length);
    packet.copy(request, 8);
    const conn = socket || net.createConnection({path:this.path});
    this.socket = conn;
    this.pending = true;
    conn.ref();
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => fail(Error('Local controller timeout')), timeout);
      const parts = [];
      let size = 0, headerSize, expected;
      const finish = () => {
        clearTimeout(timer);
        this.pending = false;
        conn.off('close', fail);
        conn.off('data', read);
        conn.unref();
      };
      const fail = error => {
        finish();
        this.scan=null;
        conn.destroy();
        reject(error instanceof Error ? error : Error('Controller connection closed'));
      };
      const read = chunk => {
        size += chunk.length;
        parts.push(chunk);
        if (size < 8) return;
        if (expected === undefined) {
          const prefix = parts[0].length >= 8 ? parts[0] : Buffer.concat(parts, 8);
          headerSize = prefix.readUInt32BE();
          const length = prefix.readUInt32BE(4);
          if (!headerSize || headerSize > 131072 || length > 2000000) return fail(Error('Invalid control frame'));
          expected = 8 + headerSize + length;
        }
        if (size < expected) return;
        if (size !== expected) return fail(Error('Unexpected control data'));
        try {
          if (stamps) stamps[op+'ReplyUs']=monoUs();
          const data = parts.length === 1 ? parts[0] : Buffer.concat(parts);
          const header = JSON.parse(data.subarray(8, 8+headerSize));
          const body = data.subarray(8+headerSize);
          if (header.status !== 200) throw Error(header.error || 'Controller rejected request');
          const value = op === 'grid' ? body : JSON.parse(body);
          if (op==='snapshot') {
            const key=scanKey(value), scan=value.lidar, reused=scan?.reuse_points===true;
            if (reused) {
              if (!key || !cachedScan || !key.every((n,i)=>n===cachedScan[i]) ||
                  scan.points!==undefined || this.scan.points.length!==scan.count)
                throw Error('Missing matching LiDAR sweep');
              scan.points=this.scan.points;
              delete scan.reuse_points;
            } else {
              this.scan=key && Array.isArray(scan.points) && scan.points.length===scan.count ?
                {key,points:scan.points} : null;
            }
            if (stamps) {
              stamps.snapshotReused=reused;
              stamps.snapshotBytes=body.length;
            }
          }
          if (stamps) {
            stamps[op+'FirstUs']=header.first_us;
            stamps[op+'HandlerCpuUs']=header.handler_cpu_us;
            stamps[op+'SampleLockUs']=header.sample_lock_us;
            stamps[op+'PriorWriteUs']=header.previous_write_us;
            stamps[op+'ReceivedUs']=header.received_us;
            stamps[op+'ReadyUs']=header.ready_us;
            if (Number.isSafeInteger(header.received_us) && Number.isSafeInteger(header.ready_us)) {
              const service=header.ready_us-header.received_us;
              stamps[op+'OutsideUs']=stamps[op+'ReplyUs']-stamps[op+'WriteUs']-service;
            }
          }
          finish();
          resolve(value);
        } catch (error) { fail(error); }
      };
      if (!socket) conn.on('error', () => conn.destroy());
      conn.once('close', fail);
      conn.on('data', read);
      if (stamps) stamps[op+'WriteUs']=monoUs();
      conn.write(request);
      // Time in the caller vs waiting for dispatch. Returning from write
      // only means queued locally, never delivery or motor acceptance.
      if (stamps) stamps[op+'WriteReturnUs']=monoUs();
    });
  }
}
module.exports = {RouteLink,monoUs,DecisionReader};
