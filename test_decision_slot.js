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
  let header, body, race = false;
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
  t.mock.method(fs,'readSync',(_,b,off,n,pos)=>{
    if (pos && race) header.writeUInt32LE(0);
    return (pos ? body : header).copy(b,off,0,n);
  });
  return {data,reader,write,interrupt:()=>{race=true;}};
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
