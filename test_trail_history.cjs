'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {drawTrailHistory} = require('./web/map.js');

function strokes(points) {
  const out = [];
  drawTrailHistory(points,(x,y,connect)=>{
    if (!connect) out.push([]);
    out.at(-1).push([x,y]);
  });
  return out;
}

test('a graph discontinuity starts a fresh trail without drawing a cross-floor shortcut',()=>{
  const a = [[-1.465,10.087],[-.749,9.927]];
  const b = [[-12.079,-2.362],[-12.082,-2.366],[-12.044,-2.355]];
  assert.deepEqual(strokes([...a,...b]),[a,b]);
});

test('trail breaks use map distance and preserve isolated points and sparse continuous turns',()=>{
  assert.deepEqual(strokes([]),[]);
  const a = [[0,0],[0,0],[2,0],[2,-1.8]];
  const b = [[3.5,-3.3]];
  const c = [[3.5,-6],[3.5,-6.1]];
  assert.deepEqual(strokes([...a,...b,...c]),[a,b,c]);
});
