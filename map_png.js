'use strict';

// The onboard planner needs one byte per cell, in exactly the same top-down
// order as PIL.convert('RGB').getchannel('R'). Accept only the non-interlaced
// indexed PNGs emitted by dashboard.map_image. A decode failure stops the route.
const {crc32, inflateSync} = require('node:zlib');
const signature = Buffer.from('89504e470d0a1a0a', 'hex');

function requireMap(ok, reason) {
  if (!ok) throw new Error('Invalid occupancy map ' + reason);
}

// Reproduce the dashboard's occupancy gradient, including Python's ties to even.
function component(a, b, i) {
  const v = a + (b - a) * (i / 100);
  return v % 1 === .5 && Math.floor(v) % 2 === 0 ? Math.floor(v) : Math.round(v);
}
const colors = Array.from({length:256}, (_, i) => i > 100 ? 0x121c23 :
  (component(177,40,i) << 16) | (component(196,63,i) << 8) | component(194,65,i));

function palette(data, depth) {
  const size = data.length / 3;
  requireMap(Number.isInteger(size) && size > 0 && size <= (1 << depth), 'palette size');
  const red = new Uint8Array(size);
  let count = 0, next = 0;
  // PIL remaps small sets of used indices in ascending order. Older PIL
  // versions pad the palette with black. A pixel must never use that padding.
  for (let i=0; i<size; i++) {
    const rgb = data.readUIntBE(i * 3, 3);
    if (!rgb) continue;
    const index = colors.indexOf(rgb, next);
    requireMap(count === i && index >= 0 && (depth !== 8 || i === index), 'palette entry');
    next = index + 1;
    red[count++] = rgb >> 16;
  }
  requireMap(count > 0, 'empty palette');
  return red.subarray(0,count);
}

function paeth(a,b,c) {
  const p = a + b - c, da = Math.abs(p-a), db = Math.abs(p-b), dc = Math.abs(p-c);
  return da <= db && da <= dc ? a : db <= dc ? b : c;
}

function unpack(rows, width, height, depth, stride, red) {
  const pixels = Buffer.allocUnsafe(width * height);
  const mask = (1 << depth) - 1;
  for (let y=0; y<height; y++) {
    const row = y * (stride+1) + 1, filter = rows[row-1];
    requireMap(filter <= 4, 'row filter');
    // For packed indices the filter operates on bytes, before unpacking.
    if (filter) {
      for (let i=row; i<row+stride; i++) {
        const left = i > row ? rows[i-1] : 0;
        const up = y ? rows[i-stride-1] : 0;
        const prior = y && i > row ? rows[i-stride-2] : 0;
        rows[i] += filter === 1 ? left : filter === 2 ? up :
          filter === 3 ? (left+up)>>1 : paeth(left,up,prior);
      }
    }
    for (let x=0; x<width; x++) {
      const bit = x * depth;
      const index = (rows[row + (bit >> 3)] >> (8 - depth - (bit & 7))) & mask;
      if (index >= red.length) throw new Error('Invalid occupancy map palette index');
      pixels[y * width + x] = red[index];
    }
  }
  return pixels;
}

function decodeMapPixels({width,height,origin,resolution,png}) {
  requireMap(Number.isInteger(width) && Number.isInteger(height) &&
    Math.min(width,height) >= 1 && Math.max(width,height) <= 4096 &&
    width * height <= 12_582_912, 'dimensions');
  requireMap(Array.isArray(origin) && origin.length === 3 && origin.every(Number.isFinite) &&
    Number.isFinite(resolution) && resolution >= .01 && resolution <= .20, 'geometry');
  requireMap(typeof png === 'string' && png.length <= 6*1024*1024, 'size');
  const file = Buffer.from(png,'base64');
  requireMap(file.toString('base64') === png && file.subarray(0,8).equals(signature),'encoding');
  let offset = 8;
  function chunk(expected) {
    requireMap(offset + 12 <= file.length, 'truncation');
    const size = file.readUInt32BE(offset), start = offset+8, end = start+size;
    requireMap(end + 4 <= file.length && file.toString('latin1',offset+4,start) === expected, 'chunk');
    requireMap(crc32(file.subarray(offset+4,end)) === file.readUInt32BE(end), 'checksum');
    offset = end+4;
    return file.subarray(start,end);
  }
  const header = chunk('IHDR');
  requireMap(header.length === 13 && header.readUInt32BE(0) === width &&
    header.readUInt32BE(4) === height && [1,2,4,8].includes(header[8]) &&
    header.readUInt32BE(9) === 0x03000000, 'header');
  const depth = header[8], red = palette(chunk('PLTE'), depth);
  const parts = [chunk('IDAT')];
  while (file.toString('latin1',offset+4,offset+8) === 'IDAT') {
    requireMap(parts.length < 256,'data chunks');
    parts.push(chunk('IDAT'));
  }
  requireMap(chunk('IEND').length === 0 && offset === file.length, 'end');
  const stride = Math.ceil(width * depth / 8), size = height * (stride+1);
  const compressed = Buffer.concat(parts);
  const {buffer,engine} = inflateSync(compressed,{maxOutputLength:size,info:true});
  requireMap(buffer.length === size && engine.bytesWritten === compressed.length, 'cell count');
  return unpack(buffer,width,height,depth,stride,red);
}
module.exports = {decodeMapPixels};
