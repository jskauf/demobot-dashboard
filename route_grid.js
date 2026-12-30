'use strict';

const {crc32, inflateSync} = require('node:zlib');
const {indexWallEdges} = require('./web/map.js');

function check(valid, field) {
  if (!valid) throw Error('Invalid occupancy grid ' + field);
}

function gridHeader(packet) {
  check(Buffer.isBuffer(packet) && packet.length > 5 && packet.length <= 2_000_000, 'size');
  check(crc32(packet.subarray(4)) === packet.readUInt32BE(0), 'checksum');
  const end = packet.indexOf(10, 4);
  check(end > 4 && end <= 1024 && end < packet.length-1, 'header');
  const g = JSON.parse(packet.toString('utf8', 4, end));
  check(g?.version === 1 && typeof g.instance === 'string' && /^[a-f0-9]{32}$/.test(g.instance) &&
    Number.isSafeInteger(g.id) && g.id > 0 && Number.isSafeInteger(g.ticket) && g.ticket >= 0, 'revision');
  const {width:w, height:h, resolution:r, origin} = g;
  check(Number.isSafeInteger(w) && Number.isSafeInteger(h) && w > 0 && h > 0 &&
    Math.max(w,h) <= 4096 && w*h <= 12_582_912 &&
    Math.min(w,h) >= Math.ceil(Math.max(w,h)/640), 'dimensions');
  check(Number.isFinite(r) && r >= .01 && r <= .20 &&
    Array.isArray(origin) && origin.length === 3 && origin.every(Number.isFinite), 'geometry');
  return {...g, compressed:packet.subarray(end+1)};
}

function decodeGrid(g, superseded) {
  const size = g.width*g.height;
  const {buffer, engine} = inflateSync(g.compressed, {maxOutputLength:size, info:true});
  check(buffer.length === size && engine.bytesWritten === g.compressed.length, 'cell count');
  return nativeGrid(buffer, g, superseded);
}

// Exact equivalent of gridFromPixels for dashboard.map_image's palette.
// Native rows already run from the ROS origin upward. Values 0..16 have
// red >= 155, 17..100 are occupied, and 101..255 map to unknown red 18.
function nativeGrid(raw, {width:w, height:h, resolution:r, id, origin}, superseded) {
  const stride = Math.ceil(Math.max(w,h)/640);
  const width = Math.floor(w/stride), height = Math.floor(h/stride);
  const detail = r === .01 && stride <= 4 ? stride : 1;
  const free = new Uint8Array(width*height).fill(1);
  const unknown = new Uint16Array(width*height);
  // One-based native pixel offset, only for a single solid sample on
  // otherwise completely free floor. The coarse cost grid stays blocked.
  const single = r === .01 && stride > 1 ? new Uint8Array(width*height) : null;
  function lonePixel(base, hit) {
    for (let y=0; y<stride; y++) for (let x=0; x<stride; x++) {
      const i=base+y*w+x;
      if (i!==hit && raw[i]!==0) return false;
    }
    return true;
  }
  function isolatedGap(x, y, i) {
    if (r !== .01 || x < 5 || x >= w-5 || y < 5 || y >= h-5) return false;
    // Only native zero has the fully free red value 177.
    for (let j=-5; j<=5; j++) for (let k=-5; k<=5; k++) {
      if ((j || k) && raw[i+j*w+k]) return false;
    }
    return true;
  }
  for (let gy=0; gy<height; gy++) for (let gx=0; gx<width; gx++) {
    // The planner worker cannot receive queued messages during this pass.
    // Check the shared revision at row boundaries. Never return partial cells.
    if (!gx && !(gy & 7) && superseded?.()) return null;
    const index = gy*width+gx, base = gy*stride*w+gx*stride;
    // Most of a large floor is uniformly free or unknown. Two overlapping
    // words per row check every byte for strides 4..8. A uniform unknown
    // block cannot contain a solitary pinhole. Mixed blocks take the full path.
    if (stride >= 4 && stride <= 8 && (raw[base] === 255 || raw[base] === 0)) {
      const word = raw[base] ? 0xffffffff : 0;
      let full = true;
      for (let j=0; j<stride; j++) {
        const start = base+j*w;
        if (raw.readUInt32LE(start) !== word || raw.readUInt32LE(start+stride-4) !== word) {
          full=false; break;
        }
      }
      if (full) {
        if (word) { free[index]=0; unknown[index]=(1 << (detail*detail))-1; }
        continue;
      }
    }
    let mask = 0;
    block: for (let j=0; j<stride; j++) for (let k=0; k<stride; k++) {
      const i = base+j*w+k, v = raw[i];
      if (v <= 16) continue;
      if (v <= 100) {
        if (single && v===100 && lonePixel(base,i)) single[index]=1+j*stride+k;
        free[index]=0; mask=0; break block;
      }
      if (raw[i-1] === 0 && raw[i+1] === 0 && isolatedGap(gx*stride+k,gy*stride+j,i)) continue;
      mask |= detail === 1 ? 1 : 1 << (j*stride+k);
    }
    if (mask) { unknown[index]=mask; free[index]=0; }
  }
  const grid={id, origin, step:r*stride, width, height, free, unknown, detail, single};
  if (r!==.01) return grid;
  return indexWallEdges(grid,stride,(x,y)=>raw[y*w+x]>16);
}

module.exports = {gridHeader, decodeGrid};
