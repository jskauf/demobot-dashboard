'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {voiceMoveIssue, voicePlanIssue} = require('./route_runner.js');
const {createWaypointPlanner} = require('./web/map.js');
const {footprint} = require('./geometry.json');

const now = 120000;
const route = {voiceMove:true, voiceTicket:5, voiceArm:'epoch', voiceIssuedMs:now,
  startPose:[0,0,0], goals:[[.3048,0]], id:'abcdefgh'};
const mapping = {pose:[0,0,0], reset:{ticket:5}, wheels_online:true, id:88};
const drive = {level:0, web_arm_session:'epoch', rpm_stamp_ms:now, rpm:[0,0]};
const sample = {mapping,drive};

test('real planner returns a single exact leg for each direction', () => {
  const planner = createWaypointPlanner();
  const cells = new Uint8Array(140*140).fill(1);
  const grid = {width:140,height:140,step:.05,origin:[-3.5,-3.5,0],free:cells};
  planner.prepare(grid);
  const plan = goal => planner.plan({pose:[0,0,0],goals:[goal],first:0,returnIndex:-1,
    obstacles:[],remembered:[],radius:.455,footprint});
  for (const goal of [[.3048,0],[0,-.6096],[0,.9144],[-1.2192,0]])
    assert.equal(voicePlanIssue({...route,goals:[goal]},plan(goal)), '');
  for (let i=0;i<140;i++) cells[i*140+86]=0;
  planner.prepare(grid);
  const blocked = [1.524,0];
  assert.ok(voicePlanIssue({...route,goals:[blocked]},plan(blocked)));
});

test('detours, substitutions and unavailable plans refused only for distance commands', () => {
  const good = {legs:[[route.goals[0]]],straight:[true]};
  assert.equal(voicePlanIssue(route,good), '');
  for (const result of [{error:'Blocked'},{...good, adjusted:['substitution']},
      {...good, legs:[[[.1,0],route.goals[0]]]}, {...good, straight:[false]},
      {...good, legs:[[[.301,0]]]}, {}]) {
    assert.ok(voicePlanIssue(route,result));
    assert.equal(voicePlanIssue({},result), '');
  }
});

test('new arm, speed, stale RPM or a changed map stop the voice move', () => {
  assert.equal(voiceMoveIssue(route,sample,null,now), '');
  for (const diff of [{level:1}, {web_arm_session:'new'}, {driver:'remote'},
      {follow_active:true}, {rpm_stamp_ms:now-800}])
    assert.ok(voiceMoveIssue(route,{mapping, drive:{...drive,...diff}},now,now));
  for (const diff of [{reset:{ticket:6}}, {reset:{ticket:5,pending:true}},
      {id:0}, {wheels_online:false}, {pose:null}, {pose:[0,NaN,0]}])
    assert.ok(voiceMoveIssue(route,{drive, mapping:{...mapping,...diff}},now,now));
});

test('do not start from a changed pose, queue commands or resume after a long hold', () => {
  for (const pose of [[.04,0,0],[0,0,.06]]) {
    const moved = {drive,mapping:{...mapping,pose}};
    assert.ok(voiceMoveIssue(route,moved,null,now));
    assert.equal(voiceMoveIssue(route,moved,now,now),'');
  }
  assert.ok(voiceMoveIssue(route,{mapping,drive:{...drive,rpm:[0,1]}},null,now));
  const delayed = {...route,voiceIssuedMs:now-2600};
  assert.ok(voiceMoveIssue(delayed,sample,null,now));
  assert.ok(voiceMoveIssue(delayed,sample,now-2500,now));
  assert.equal(voiceMoveIssue(delayed,sample,now-2000,now),'');
  assert.ok(voiceMoveIssue({...route,voiceIssuedMs:now-25000},sample,now,now));
  assert.equal(voiceMoveIssue({}, {},null,now), '');
});
