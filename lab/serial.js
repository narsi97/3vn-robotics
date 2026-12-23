// Copyright 2026 3VN Systems
// SPDX-License-Identifier: Apache-2.0
//
// The Feetech servo bus, from a page, over Web Serial.
//
// The same packets as the C++ driver writes, byte for byte:
// src/threevn_hardware/include/threevn_hardware/feetech_protocol.hpp.
// Header FF FF, the servo's id, a length (parameters + 2), the
// instruction, the parameters, and a checksum: the low byte of the
// complement of everything after the header.
//
// This module only speaks the protocol. Whether the arm may move, and
// how fast, is decided by the lab (lab.js, "the real arm"): this layer
// sends what it is given and reports what the servos say.

// 21 is the position loop's P gain and 55 the EEPROM lock (1 shut): with
// it shut, a gain written lasts until power-off. 48, the torque limit,
// is RAM. Read on the real SO-101 servos 2026-12-12.
export const REG = { pGain: 21, torque: 40, goal: 42, torqueLimit: 48, lock: 55, present: 56 };
const INSTR = { ping: 0x01, read: 0x02, write: 0x03, syncWrite: 0x83 };
const BROADCAST = 0xfe;

export function checksum(bytes) {
  let sum = 0;
  for (let i = 2; i < bytes.length; i += 1) sum += bytes[i];
  return ~sum & 0xff;
}

export function encode(id, instruction, params = []) {
  const packet = [0xff, 0xff, id, params.length + 2, instruction, ...params];
  packet.push(checksum(packet));
  return Uint8Array.from(packet);
}

const u16 = (v) => [v & 0xff, (v >> 8) & 0xff];

// The servo's sign-and-magnitude values, as fromSignMagnitude in
// feetech_protocol.hpp: speed keeps its sign in bit 15, load in bit 10.
export function signMagnitude(raw, signBit) {
  const mask = 1 << signBit;
  const magnitude = raw & (mask - 1);
  return raw & mask ? -magnitude : magnitude;
}

// One packet for every servo: the same register, a value each. No servo
// answers a broadcast, so nothing waits for a reply.
export function syncWrite(address, length, rows) {
  const params = [address, length];
  for (const { id, data } of rows) params.push(id, ...data);
  return encode(BROADCAST, INSTR.syncWrite, params);
}

export const goalRows = (counts) => Object.entries(counts).map(([id, c]) => ({ id: Number(id), data: u16(c) }));
export const torqueRows = (ids, on) => ids.map((id) => ({ id, data: [on ? 1 : 0] }));

// The first whole reply in `buf`, as {reply: {id, error, params}, used}
// (bytes consumed), or null if there is none yet. Noise before a header,
// and a reply with a bad checksum, are skipped, as the driver skips them.
export function takeReply(buf) {
  let i = 0;
  while (i + 1 < buf.length) {
    if (buf[i] !== 0xff || buf[i + 1] !== 0xff) { i += 1; continue; }
    if (i + 4 > buf.length) return null;
    const id = buf[i + 2];
    if (id === 0xff) { i += 1; continue; }   // three FFs: the header starts one later
    const length = buf[i + 3];
    const end = i + 4 + length;               // index just past the checksum
    if (length < 2) { i += 2; continue; }
    if (end > buf.length) return null;
    const packet = buf.slice(i, end);
    if (checksum(packet.slice(0, -1)) !== packet[packet.length - 1]) { i += 2; continue; }
    return { reply: { id, error: packet[4], params: Array.from(packet.slice(5, -1)) }, used: end };
  }
  return null;
}

// A bus on one serial port: one transaction at a time, each a request
// and, unless it is a broadcast, the one reply it asked for.
export class Bus {
  // countsPerTurn bounds what a position read may say. A count outside
  // it is line noise that happened to pass the one-byte checksum, or a
  // different servo model than the profile names; either way it must
  // not be read as where the arm is, because the lab turns positions
  // into goals.
  constructor(port, countsPerTurn = 4096) {
    this.port = port;
    this.countsPerTurn = countsPerTurn;
    this.buf = new Uint8Array(0);
    this.waiting = null;   // {id, resolve, timer}
    this.chain = Promise.resolve();
    this.closed = false;
    this.onerror = null;
  }

  // Ask the person for a port (a browser dialog: only they can choose
  // one), and open it at the profile's baud.
  static async choose(baud, countsPerTurn) {
    const port = await navigator.serial.requestPort();
    await port.open({ baudRate: baud });
    const bus = new Bus(port, countsPerTurn);
    bus.listen();
    return bus;
  }

  async listen() {
    try {
      this.reader = this.port.readable.getReader();
      for (;;) {
        const { value, done } = await this.reader.read();
        if (done) break;
        const joined = new Uint8Array(this.buf.length + value.length);
        joined.set(this.buf);
        joined.set(value, this.buf.length);
        this.buf = joined;
        this.deliver();
        // Bytes that never form a reply -- a wrong baud rate, a port that
        // is not a servo bus -- would otherwise pile up for as long as the
        // page is open. The longest reply is 4 + 255 bytes, so keeping
        // that much can never cut a real one in half.
        if (this.buf.length > 4096) this.buf = this.buf.slice(-(4 + 255));
      }
    } catch (error) {
      if (!this.closed && this.onerror) this.onerror(error);
    }
  }

  deliver() {
    for (;;) {
      const got = takeReply(this.buf);
      if (!got) return;
      this.buf = this.buf.slice(got.used);
      const w = this.waiting;
      if (w && got.reply.id === w.id) {
        this.waiting = null;
        clearTimeout(w.timer);
        w.resolve(got.reply);
      }
      // A reply nobody is waiting for -- one that arrived after its
      // request timed out -- is dropped, never handed to the next.
    }
  }

  // Queue one transaction. `expect` is the id whose reply to wait for,
  // or null for a broadcast. Resolves to the reply, or null on timeout.
  send(packet, expect, timeoutMs = 40) {
    const run = async () => {
      if (this.closed) throw new Error('the bus is closed');
      const writer = this.port.writable.getWriter();
      try {
        const reply = expect === null ? Promise.resolve(null) : new Promise((resolve) => {
          this.waiting = { id: expect, resolve, timer: setTimeout(() => { this.waiting = null; resolve(null); }, timeoutMs) };
        });
        await writer.write(packet);
        return await reply;
      } finally {
        writer.releaseLock();
      }
    };
    const next = this.chain.then(run, run);
    this.chain = next.catch(() => {});
    return next;
  }

  ping(id) { return this.send(encode(id, INSTR.ping), id).then((r) => r !== null && r.error === 0); }

  // Present position in counts, or null if the servo did not answer.
  async position(id) {
    const r = await this.send(encode(id, INSTR.read, [REG.present, 2]), id);
    if (!r || r.params.length !== 2) return null;
    const count = r.params[0] | (r.params[1] << 8);
    return count < this.countsPerTurn ? count : null;
  }

  async positions(ids) {
    const out = {};
    for (const id of ids) out[id] = await this.position(id);
    return out;
  }

  // Everything the servo says about itself, in ONE read of registers
  // 56..63: position (counts), speed (counts/s), load (a share of full,
  // -1..1), volts, degrees C, and the reply's error byte. Null if the
  // servo did not answer. One transaction, as a position read is: the
  // six extra bytes cost about 60 us at a megabaud.
  async state(id) {
    const r = await this.send(encode(id, INSTR.read, [REG.present, 8]), id);
    if (!r || r.params.length !== 8) return null;
    const p = r.params;
    const position = p[0] | (p[1] << 8);
    if (position >= this.countsPerTurn) return null;
    return {
      position,
      speed: signMagnitude(p[2] | (p[3] << 8), 15),
      load: signMagnitude(p[4] | (p[5] << 8), 10) / 1000,
      volts: p[6] / 10,
      celsius: p[7],
      error: r.error,
    };
  }

  async states(ids) {
    const out = {};
    for (const id of ids) out[id] = await this.state(id);
    return out;
  }

  // One or two bytes from one servo, or null if it did not answer. Asked
  // up to three times: the real arm drops a reply now and then.
  async readValue(id, address, length = 1) {
    for (let tries = 0; tries < 3; tries += 1) {
      const r = await this.send(encode(id, INSTR.read, [address, length]), id);
      if (r && r.params.length === length) return length === 2 ? r.params[0] | (r.params[1] << 8) : r.params[0];
    }
    return null;
  }

  // Write one or two bytes to one servo and read them back: true once
  // the servo holds `value`. Never for an EEPROM-area register with the
  // lock open -- the caller checks the lock (see Arm panel).
  async setValue(id, address, value, length = 1) {
    const data = length === 2 ? u16(value) : [value & 0xff];
    for (let tries = 0; tries < 3; tries += 1) {
      await this.send(encode(id, INSTR.write, [address, ...data]), id);
      if (await this.readValue(id, address, length) === value) return true;
    }
    return false;
  }

  goals(counts) { return this.send(syncWrite(REG.goal, 2, goalRows(counts)), null); }
  torque(ids, on) { return this.send(syncWrite(REG.torque, 1, torqueRows(ids, on)), null); }

  async close() {
    this.closed = true;
    try { await this.chain; } catch (e) { /* closing anyway */ }
    try { if (this.reader) await this.reader.cancel(); } catch (e) { /* already gone */ }
    try { await this.port.close(); } catch (e) { /* already gone */ }
  }
}
