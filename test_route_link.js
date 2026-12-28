'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {EventEmitter} = require('node:events');
const net = require('node:net');
const {RouteLink} = require('./route_link');

function fixture(t) {
  const requests = [];
  const link = new RouteLink('fake');
  const points = [[1,2,3],[4,5,6]];
  const sweep = {id:27, stamp:123.45, count:2};
  let reply;
  t.mock.method(net,'createConnection',()=>Object.assign(new EventEmitter(), {
    ref(){}, unref(){}, destroy(){this.destroyed=true;},
    write(request){
      requests.push(JSON.parse(request.subarray(8)));
      const header = Buffer.from('{"status":200}');
      const data = Buffer.from(JSON.stringify(reply));
      const prefix = Buffer.alloc(8);
      prefix.writeUInt32BE(header.length);
      prefix.writeUInt32BE(data.length,4);
      this.emit('data',prefix);
      this.emit('data',Buffer.concat([header,data]));
    },
  }));
  function snapshot(extra,reset={},safety={},timing={}) {
    reply={lidar:{...sweep,...extra},mapping:{reset:{ticket:3,pending:false,...reset}},safety};
    return link.call('snapshot',{},100,timing);
  }
  return {link,points,snapshot,requests};
}

test('Only points are reused. Motion, timing and safety signals are current.',async t=>{
  const {points,snapshot,requests}=fixture(t);
  const first=await snapshot({points,scan_odom:null});
  const timing={};
  const second=await snapshot({reuse_points:true,scan_odom:[1,2,3]}, {}, {estop:true}, timing);
  assert.deepEqual(requests[1].cachedScan,[3,27,123.45,2]);
  assert.equal(second.lidar.points,first.lidar.points);
  assert.equal(second.lidar.stamp,123.45);
  assert.deepEqual(second.lidar.scan_odom,[1,2,3]);
  assert.equal(second.safety.estop,true);
  assert.equal(timing.snapshotReused,true);
  assert.ok(timing.snapshotBytes>0);
  assert.equal(second.lidar.reuse_points,undefined);
});

test('A partial reply needs an exact sweep on this connection and map session',async t=>{
  const {link,points,snapshot,requests}=fixture(t);
  for(const [patch,reset] of [[{id:28}],[{stamp:123.46}],[{count:1}],[{points}],
                             [{},{ticket:4}],[{},{pending:true}]]) {
    await snapshot({points});
    assert.equal(requests.at(-1).cachedScan,undefined);
    await assert.rejects(snapshot({...patch,reuse_points:true},reset),/Missing matching/);
    assert.equal(link.socket.destroyed,true);
  }
  await snapshot({points});
  link.socket.destroy();
  await assert.rejects(snapshot({reuse_points:true}),/Missing matching/);
  assert.equal(requests.at(-1).cachedScan,undefined);
});

test('Reset and missing data invalidate the scan hint',async t=>{
  const {points,snapshot,requests}=fixture(t);
  await snapshot({points});
  await snapshot({points},{pending:true});
  await snapshot({points});
  assert.equal(requests.at(-1).cachedScan,undefined);
  await snapshot({id:0,count:0,points:[]});
  await snapshot({points});
  assert.equal(requests.at(-1).cachedScan,undefined);
});
