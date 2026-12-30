'use strict';

// One ordered exchange on each private channel. A timeout discards the socket,
// never resend a command whose acceptance is unknown.
const net = require('node:net');
// Microseconds avoid loss of integer precision in long-running traces.
// Subtract durations only. The two processes may use different epochs.
const monoUs = () => Number(process.hrtime.bigint()/1000n);

// Time spent executing the write on this thread, excluding descheduling.
// Older runtimes still report wall time. Profiling must never fail a command.
function threadUs() {
  if (typeof process.threadCpuUsage !== 'function') return undefined;
  try {
    const {user,system}=process.threadCpuUsage();
    return user+system;
  } catch { return undefined; }
}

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
const DRIVE_OFFSET = SLOT_HEADER + 2000000;
const DRIVE_LIFETIME_US = 1100000;
const SONAR_OFFSET = DRIVE_OFFSET + SLOT_HEADER + 16384;
const SONAR_LIFETIME_US = 950000;
const RETRYABLE = new Set(['map_pose','floor','lidar','changed_during_read']);
const INVALIDATORS = new Set(['drive_status','map_pose','map','trajectory','ros','lidar',
  'ultrasonic','ultrasonic_stop','floor','reset','writer_error','changed']);
function miss(stamps, reason) {
  stamps.sharedMiss = reason;
  return null;
}

class DecisionReader {
  constructor(fd) {
    this.fd = fd;
    this.header = Buffer.alloc(SLOT_HEADER);
    this.confirm = Buffer.alloc(SLOT_HEADER);
    this.body = Buffer.alloc(16384);
    this.driveHeader = Buffer.alloc(SLOT_HEADER);
    this.driveBody = Buffer.alloc(16384);
    this.sonarHeader = Buffer.alloc(SLOT_HEADER);
    this.sonarBody = Buffer.alloc(4096);
  }

  confirmed(h, offset) {
    return fs.readSync(this.fd,this.confirm,0,h.length,offset)===h.length && h.equals(this.confirm);
  }

  block(ticket, key, offset, h, body, lifetime) {
    if (fs.readSync(this.fd,h,0,h.length,offset)!==h.length || !h.readUInt32LE(0)) return null;
    const n=h.readUInt32LE(4), start=Number(h.readBigUInt64LE(12)), until=Number(h.readBigUInt64LE(20));
    if (n<2 || n>body.length || !Number.isSafeInteger(start) || !Number.isSafeInteger(until) ||
        until<=start || until-start>lifetime) return null;
    if (fs.readSync(this.fd,body,0,n,offset+SLOT_HEADER)!==n) return null;
    const bytes=body.subarray(0,n);
    if (crc32(bytes)!==h.readUInt32LE(8)) return null;
    const packet=JSON.parse(bytes), data=packet?.[key];
    if (packet?.ticket!==ticket || !data || typeof data!=='object' ||
        Array.isArray(data) || !Object.keys(data).length) return null;
    return {data, start, until, n};
  }

  latest(ticket, stamps) {
    // One attempt only. A stale, torn, or unsupported read falls back to
    // the regular sensor request, never to a previously parsed snapshot.
    if (typeof crc32 !== 'function' || !Number.isSafeInteger(ticket)) return miss(stamps,'unsupported');
    try {
      const h = this.header;
      if (fs.readSync(this.fd,h,0,h.length,0)!==h.length) return miss(stamps,'short_header');
      if (!h.readUInt32LE(0)) {
        const end=h.indexOf(0,4);
        const source=h.toString('utf8',4,end<0?h.length:end);
        return miss(stamps,INVALIDATORS.has(source)?source:'pending');
      }
      const n=h.readUInt32LE(4);
      const start=Number(h.readBigUInt64LE(12)), until=Number(h.readBigUInt64LE(20));
      if (n<2 || n>2000000 || !Number.isSafeInteger(start) || !Number.isSafeInteger(until) ||
          until<=start || until-start>SLOT_LIFETIME_US) return miss(stamps,'invalid_header');
      if (monoUs()>=until) return miss(stamps,'expired');
      if (n>this.body.length) this.body=Buffer.alloc(n);
      if (fs.readSync(this.fd,this.body,0,n,SLOT_HEADER)!==n) return miss(stamps,'short_body');
      const bytes=this.body.subarray(0,n);
      if (crc32(bytes)!==h.readUInt32LE(8)) return miss(stamps,'checksum');
      const value=JSON.parse(bytes);
      const reset=value.mapping?.reset, floor=value.mapping?.floor;
      // Nest the checks base -> sonar -> drive -> sonar -> base. All
      // three must have been valid together at the inner confirmation.
      let feedback, sonar;
      if (value._sonarBlock!==undefined) {
        if (value.ultrasonic!==null || !Number.isSafeInteger(value._sonarBlock) || value._sonarBlock<=0)
          return miss(stamps,'invalid_format');
        sonar=this.block(ticket,'ultrasonic',SONAR_OFFSET,this.sonarHeader,this.sonarBody,SONAR_LIFETIME_US);
        if (!sonar || Object.keys(sonar.data).length!==value._sonarBlock) return miss(stamps,'ultrasonic');
        for (let i=0;i<value._sonarBlock;i++) {
          const reading=sonar.data[i];
          if (!Number.isSafeInteger(reading?.id) || reading.id<=0 || !reading.state)
            return miss(stamps,'ultrasonic');
        }
        value.ultrasonic=sonar.data;
        delete value._sonarBlock;
      }
      if (value._driveBlock!==undefined) {
        if (value._driveBlock!==1 || value.drive!==null) return miss(stamps,'invalid_format');
        feedback=this.block(ticket,'drive',DRIVE_OFFSET,this.driveHeader,this.driveBody,DRIVE_LIFETIME_US);
        if (!feedback || !this.confirmed(this.driveHeader, DRIVE_OFFSET)) return miss(stamps,'drive_status');
        value.drive=feedback.data;
        delete value._driveBlock;
      }
      if (sonar && !this.confirmed(this.sonarHeader, SONAR_OFFSET)) return miss(stamps,'ultrasonic');
      if (reset?.pending!==false || reset.ticket!==ticket || !value.mapping?.id ||
          !value.drive || !value.ros || !value.ultrasonic || !scanKey(value) ||
          !Array.isArray(value.lidar.points) || value.lidar.points.length!==value.lidar.count) return miss(stamps,'incomplete');
      const age=Date.now()-value.clock_ms;
      if (!Number.isFinite(age) || age<0 || age>25 ||
          (floor && !(Date.now()-floor.stampMs>=-20 && Date.now()-floor.stampMs<=300))) return miss(stamps,'clock_or_floor');
      if (fs.readSync(this.fd,this.confirm,0,h.length,0)!==h.length || !h.equals(this.confirm)) return miss(stamps,'changed_during_read');
      const now=monoUs();
      if (now<start || now>=until) return miss(stamps,'expired_during_read');
      if (feedback) {
        if (now<feedback.start || now>=feedback.until) return miss(stamps,'drive_expired');
        stamps.sharedDriveAgeUs=now-feedback.start;
      }
      if (sonar) {
        if (now<sonar.start || now>=sonar.until) return miss(stamps,'sonar_expired');
        stamps.sharedSonarAgeUs=now-sonar.start;
      }
      stamps.sharedSnapshot=true;
      stamps.sharedAgeUs=now-start;
      stamps.snapshotBytes=n+(feedback?.n??0)+(sonar?.n??0);
      return value;
    } catch {
      return miss(stamps,'read_error');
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
    // Let one in-progress publication finish. Never wait on Stop, faults,
    // missing inputs or expiration, and never reuse an earlier decision.
    if (!value && reader && !stamps.sharedRetry && RETRYABLE.has(stamps.sharedMiss) && timeout>2) {
      stamps.sharedRetry=stamps.sharedMiss;
      delete stamps.sharedMiss;
      const started=monoUs();
      return new Promise(resolve=>setTimeout(resolve,1)).then(()=>{
        const elapsed=monoUs()-started;
        stamps.sharedRetryUs=elapsed;
        if (elapsed>=timeout*1000) throw Error('Local controller timeout');
        return this.snapshot(reader,ticket,timeout-Math.ceil(elapsed/1000),stamps);
      });
    }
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
              stamps.slotBuilding=header.slot_building;
              stamps.slotWaiting=header.slot_waiting;
              stamps.slotPublishedDuringRead=header.slot_published_during_read;
            }
          }
          if (stamps) {
            stamps[op+'WaitUs']=header.wait_us;
            stamps[op+'FirstUs']=header.first_us;
            stamps[op+'HandlerCpuUs']=header.handler_cpu_us;
            stamps[op+'SampleLockUs']=header.sample_lock_us;
            stamps[op+'PriorWriteUs']=header.previous_write_us;
            stamps[op+'ReceivedUs']=header.received_us;
            stamps[op+'ReadyUs']=header.ready_us;
            stamps[op+'DispatchedUs']=header.dispatched_us;
            if (op==='command') {
              stamps.commandPostAckCpuUs=header.post_ack_cpu_us;
              stamps.commandVoluntary=header.voluntary;
              stamps.commandInvoluntary=header.involuntary;
            }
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
      const cpu=stamps && op==='command' ? threadUs() : undefined;
      if (stamps) stamps[op+'WriteUs']=monoUs();
      conn.write(request);
      // Time in the caller vs waiting for dispatch. Returning from write
      // only means queued locally, never delivery or motor acceptance.
      if (stamps) stamps[op+'WriteReturnUs']=monoUs();
      if (cpu!==undefined) {
        const elapsed=threadUs()-cpu;
        if (Number.isFinite(elapsed) && elapsed>=0) stamps.commandWriteCpuUs=elapsed;
      }
    });
  }
}
module.exports = {RouteLink,monoUs,DecisionReader};
