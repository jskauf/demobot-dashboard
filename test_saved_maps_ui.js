'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {savedMapPose} = require('./web/saved-maps.js');

function near(actual, expected) {
  actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-8, `component ${i}: ${v} versus ${expected[i]}`));
}
const grid = {width: 600, height: 400, resolution: .01, origin: [-3, -2, 0]};

test('image clicks convert to map meters with image Y increasing downwards', () => {
  near(savedMapPose(grid, [300, 200], [320, 200]), [0, 0, 0]);
  near(savedMapPose(grid, [100, 40], [100, 20]), [-2, 1.6, Math.PI / 2]);
  near(savedMapPose(grid, [300, 200], [300, 230]), [0, 0, -Math.PI / 2]);
});

test('a rotated grid origin rotates both the position and wrapped heading', () => {
  const tile = {...grid, origin: [5, -7, Math.PI / 2]};
  near(savedMapPose(tile, [100, 200], [80, 200]), [3, -6, -Math.PI / 2]);
});

test('a second click too close to the first never defines a heading', () => {
  assert.equal(savedMapPose(grid, [50, 30], [50, 30]), null);
  assert.equal(savedMapPose(grid, [50, 30], [53, 31]), null);
});
