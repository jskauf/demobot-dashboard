'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const {crc32} = require('node:zlib');
const {DecisionReader, RouteLink, monoUs} = require('./route_link.js');

function fixture(t) {
  const data = {drive:{armed:true},ros:{online:true},ultrasonic:{},
    mapping:{reset:{ticket:7,pending:false},id:4},
    lidar:{id:12,stamp:123,count:1,points:[[1,2,3]]}};
  const reader = new DecisionReader(8);
  let header, body, race = false, patch, patchRace=false;
  function write(age=0, life=25000) {
    data.clock_ms=Date.now();
    const start=monoUs()-age;
    body=Buffer.from(JSON.stringify(data));
    header=Buffer.alloc(28);
    header.writeUInt32LE(1);
    header.writeUInt32LE(body.length,4);
    header.writeUInt32LE(crc32(body),8);
    header.writeBigUInt64LE(BigInt(start),12);
    header.writeBigUInt64LE(BigInt(start+life),20);
    return {header,body};
  }
  function feedback(drive,ticket=7,age=0,life=1100000) {
    const raw=Buffer.from(JSON.stringify({ticket,drive}));
    const h=Buffer.alloc(28);
    const start=monoUs()-age;
    h.writeUInt32LE(1);
    h.writeUInt32LE(raw.length,4);
    h.writeUInt32LE(crc32(raw),8);
    h.writeBigUInt64LE(BigInt(start),12);
    h.writeBigUInt64LE(BigInt(start+life),20);
    patch={h,raw};
    return patch;
  }
  t.mock.method(fs,'readSync',(_,b,off,n,pos)=>{
    if (pos>=2000028) {
      if (!patch) return 0;
      if (pos===2000056 && patchRace) patch.h.writeUInt32LE(2);
      return (pos===2000028 ? patch.h : patch.raw).copy(b,off,0,n);
    }
    if (pos && race) header.writeUInt32LE(0);
    return (pos ? body : header).copy(b,off,0,n);
  });
  return {data,reader,write,feedback,changeDrive:()=>{patchRace=true;},interrupt:()=>{race=true;}};
}

test('shared reader checks publication, ticket, integrity and expiration', t=>{
  const {data,reader,write,interrupt}=fixture(t);
  const read=()=>reader.latest(7,{});
  write();
  assert.equal(reader.latest(8,{}),null);
  assert.deepEqual(read(),data);
  write(26000); assert.equal(read(),null);
  write(-50000); assert.equal(read(),null);
  write(0,30000); assert.equal(read(),null);
  write().header.writeUInt32LE(0); assert.equal(read(),null);
  write().header.writeUInt32LE(2000001,4); assert.equal(read(),null);
  write().body[1]^=1; assert.equal(read(),null);
  data.mapping.reset.pending=true; write(); assert.equal(read(),null);
  data.mapping.reset.pending=false;
  data.mapping.floor={stampMs:Date.now()-301}; write(); assert.equal(read(),null);
  delete data.mapping.floor;
  data.lidar.count=2; write(); assert.equal(read(),null);
  data.lidar.count=1; write(); interrupt(); assert.equal(read(),null);
});

test('a miss distinguishes updates, expiry and racing copies without admitting any of them', t=>{
  const {reader,write,interrupt}=fixture(t);
  function reason() {
    const stamps={};
    assert.equal(reader.latest(7,stamps),null);
    return stamps.sharedMiss;
  }
  for (const source of ['drive_status','floor','ultrasonic_stop','map_pose','unrecognized']) {
    const {header}=write();
    header.fill(0);
    header.write(source,4);
    assert.equal(reason(),source==='unrecognized'?'pending':source);
  }
  write(26000);
  assert.equal(reason(),'expired');
  write().body[2]^=1;
  assert.equal(reason(),'checksum');
  write(); interrupt();
  assert.equal(reason(),'changed_during_read');
});

test('only scan points repeat, stale header uses exactly one new socket request', t=>{
  const {data,reader,write}=fixture(t);
  const link=new RouteLink('unused');
  let calls=0;
  link.call=(op,params,timeout)=>{calls++;assert.equal(op,'snapshot');assert.equal(timeout,260);return 'fresh';};
  const read=()=>link.snapshot(reader,7,260,{});
  write();
  const a=read();
  data.drive.armed=false;
  write();
  const b=read();
  assert.equal(b.lidar.points,a.lidar.points);
  assert.equal(b.drive.armed,false);
  assert.equal(calls,0);
  write(30000);
  assert.equal(read(),'fresh');
  assert.equal(calls,1);
});

test('independent feedback immediately replaces drive without changing the base', t=>{
  const {data,reader,write,feedback}=fixture(t);
  data._driveBlock=1;
  data.drive=null;
  write();
  const read=()=>reader.latest(7,{});
  assert.equal(read(),null);
  feedback({armed:true});
  assert.equal(read().drive.armed,true);
  feedback({armed:false,estop:true});
  const result=read();
  assert.deepEqual(result.drive,{armed:false,estop:true});
  assert.equal('_driveBlock' in result,false);
  write(26000); feedback({armed:true});
  assert.equal(read(),null);
});

test('broken, stale, reset or racing drive feedback requires one fresh socket read',t=>{
  const {data,reader,write,feedback,changeDrive}=fixture(t);
  const link=new RouteLink('unused');
  let calls=0;
  link.call=op=>{calls++;assert.equal(op,'snapshot');return 'fresh';};
  function fallback() {
    const before=calls;
    assert.equal(link.snapshot(reader,7,260,{}),'fresh');
    assert.equal(calls,before+1);
  }
  data._driveBlock=1;
  const drive={armed:true};
  feedback(drive);write();fallback(); // Cannot mix an inline sample with a patch.
  data.drive=null;
  data._driveBlock=2;write();fallback();
  data._driveBlock=1;write();
  feedback(drive,8);fallback();
  feedback(drive,7,1200000);fallback();
  feedback(drive,7,-100000);fallback();
  feedback(drive,7,0,1100001);fallback();
  feedback({});fallback();
  feedback(drive).raw[4]^=1;fallback();
  feedback(drive).h.writeUInt32LE(0);fallback();
  feedback(drive).h.writeUInt32LE(16385,4);fallback();
  feedback(drive);changeDrive();fallback();
});
