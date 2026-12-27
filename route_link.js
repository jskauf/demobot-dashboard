'use strict';

// One ordered exchange on each private channel. A timeout discards the socket,
// never resend a command whose acceptance is unknown.
const net = require('node:net');

class RouteLink {
  constructor(path) {
    this.path = path;
    this.socket = null;
    this.pending = false;
  }

  call(op, params, timeout) {
    if (this.pending) return Promise.reject(Error('Concurrent control request'));
    const packet = Buffer.from(JSON.stringify({op, ...params}));
    const request = Buffer.alloc(8 + packet.length);
    request.writeUInt32BE(packet.length);
    packet.copy(request, 8);
    const socket = this.socket?.destroyed ? null : this.socket;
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
          const data = parts.length === 1 ? parts[0] : Buffer.concat(parts);
          const header = JSON.parse(data.subarray(8, 8+headerSize));
          const body = data.subarray(8+headerSize);
          if (header.status !== 200) throw Error(header.error || 'Controller rejected request');
          const value = op === 'grid' ? body : JSON.parse(body);
          finish();
          resolve(value);
        } catch (error) { fail(error); }
      };
      if (!socket) conn.on('error', () => conn.destroy());
      conn.once('close', fail);
      conn.on('data', read);
      conn.write(request);
    });
  }
}
module.exports = {RouteLink};
