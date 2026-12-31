'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {batteryBrake} = require('./route_runner.js');

function fixture() {
  const route={level:0,batteryTarget:{home:[1,2],ticket:9}};
  const sample={
    drive:{armed:true, rpm:[0,0], battery:{state:'reserve',auto_return:true}},
    mapping:{home_ticket:9,home:[1,2],reset:{ticket:9,pending:false},id:21,pose_stamp_ms:1000,odom_stamp_ms:1000},
    lidar:{period:.1,timed:true,stamp:1}
  };
  let brake;
  const calls=[];
  const tick=(ms,stamp=ms)=>{
    sample.drive.rpm_stamp_ms=stamp;
    brake=batteryBrake(route,sample,brake,ms,21,{returnHome:home=>calls.push(home)});
    return brake;
  };
  return {route,sample,tick,calls};
}

test('handoff waits for acknowledged braking, fresh stopped wheels and a full scan acquired afterward',()=>{
  const {sample,tick,calls}=fixture();
  const brake=tick(1000);
  tick(1100);
  assert.ok(!brake.ready);
  brake.sent=1101;
  tick(1200,1090);
  assert.equal(brake.still,null);
  tick(1200);
  tick(1240);
  sample.lidar.stamp=1.249; // first ray before the wheels were stopped
  tick(1310);
  assert.equal(calls.length,0);
  sample.lidar.stamp=1.26;
  tick(1350);
  tick(1420);
  assert.deepEqual(calls,[[1,2]]);
});

test('fractional movement, disabled return, changed target and expiry block the handoff',()=>{
  const {sample,tick,calls}=fixture();
  const b=tick(1000);
  b.sent=1001;
  tick(1010);
  sample.drive.odom_rpm=[0,.1];
  sample.lidar.stamp=1.22;
  tick(1290);
  assert.equal(b.still,null);
  assert.throws(()=>tick(4000));
  assert.equal(calls.length,0);
  for (const change of [f=>f.route.level=1, f=>f.route.batteryTarget=null,
    f=>f.route.voiceMove=true, f=>f.sample.mapping.home[0]=5,
    f=>f.sample.drive.battery.auto_return=false,f=>f.sample.drive.battery.state='critical',
    f=>f.sample.mapping.reset.ticket++,f=>f.sample.drive.estop=true]) {
    const f=fixture();
    change(f);
    assert.throws(()=>f.tick(1000));
  }
});

test('an incomplete return cannot become an ordinary route on a voltage rebound or missing status',()=>{
  for (const state of ['normal','low','stale',undefined]) {
    const {sample,tick}=fixture();
    tick(1000);
    sample.drive.battery.state=state;
    assert.throws(()=>tick(1300));
  }
});
