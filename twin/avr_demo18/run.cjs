'use strict';
// Executes the application image only. No bootloader, physical ports, boards,
// or sockets. UART timings end at the MCU pins; USB is simulated upstream.
const fs = require('node:fs');
const path = require('node:path');
const readline = require('node:readline');
const assert = require('node:assert/strict');
const root = path.join(__dirname, '..', '..');
const avr = require(require.resolve('avr8js', { paths: [
  path.join(root, 'out', 'avr18-node'), __dirname,
]}));
const HZ = 16_000_000;
const CYCLES_MS = HZ / 1000;
const SRAM = 2048;
const PCA = 0x40, ADS = 0x48;

function readImage(text) {
  // DEMO18 is a contiguous ATmega328P application with 16-bit addresses.
  const flash = Buffer.alloc(32 * 1024, 0xff);
  let used = 0, end = false;
  for (const line of text.trim().split(/\r?\n/)) {
    assert(!end && /^:(?:[0-9a-fA-F]{2})+$/.test(line), 'Invalid Intel HEX line');
    const bytes = Buffer.from(line.slice(1), 'hex');
    const count = bytes[0], address = bytes.readUInt16BE(1), type = bytes[3];
    assert(bytes.length === count + 5 && !(bytes.reduce((a, b) => a + b) & 255),
           'Invalid Intel HEX length or checksum');
    if (type === 1 && !address && !count) {
      end = true;
      continue;
    }
    assert(type === 0 && address === used && used + count <= flash.length,
           'Expected contiguous ATmega328P image');
    bytes.copy(flash, used, 4, 4 + count);
    used += count;
  }
  assert(used > 0 && end, 'Incomplete Intel HEX');
  const words = new Uint16Array(flash.length / 2);
  for (let i = 0; i < words.length; ++i) words[i] = flash.readUInt16LE(i * 2);
  return {words, used};
}
const image = readImage(fs.readFileSync(path.join(root, 'demo18/firmware/firmware.ino.hex'), 'ascii'));

// Peripheral subset exercised by controller.cpp. I2C traffic is interrupt
// driven. Account for nine SCL periods per byte with ACK, one for START/STOP.
class Devices {
  constructor(cpu) {
    this.cpu = cpu;
    this.twi = new avr.AVRTWI(cpu, avr.twiConfig, HZ);
    this.twi.eventHandler = this;
    this.pca = new Uint8Array(256);
    this.adsConfig = 0x0583;
    this.raw = 0;
    this.ready = 0;
    this.mv = [459, 3282, 2265]; // Fixed test vector, never a calibrated pose.
    this.transfers = 0;
  }
  later(bits, fn) {
    this.cpu.addClockEvent(fn, Math.round(HZ * bits / this.twi.sclFrequency));
  }
  start() {
    this.later(1, () => this.twi.completeStart());
  }
  connectToSlave(address, writing) {
    this.transfers++;
    this.address = address;
    this.pointer = writing;
    this.offset = 0;
    const connected = (address === ADS && !this.noAds) || (address === PCA && !this.noPca);
    this.later(9, () => this.twi.completeConnect(connected));
  }
  writeByte(value) {
    this.later(9, () => {
      if (this.pointer) {
        this.pointer = false;
        this.reg = value;
      } else if (this.address === PCA) {
        if (this.reg === 0xfd) {
          for (let i = 9; i < 70; i += 4) this.pca[i] = value;
        }
        this.pca[this.reg] = value;
        if (this.pca[0] & 0x20) this.reg++;
      } else if (this.reg === 1) {
        if (this.offset++ === 0) this.high = value;
        else {
          this.adsConfig = ((this.high & 0x7f) << 8) | value;
          const ch = (this.high >> 4) & 3;
          this.ready = this.cpu.cycles + HZ / 128;
          this.pending = Math.round((this.mv[ch] ?? 0) * 16 / 3);
        }
      }
      this.twi.completeWrite(true);
    });
  }
  readByte() {
    this.later(9, () => {
      let value;
      if (this.address === PCA) {
        value = this.pca[this.reg];
        if (this.pca[0] & 0x20) this.reg++;
      } else {
        const done = this.cpu.cycles >= this.ready;
        if (done && this.pending !== undefined) this.raw = this.pending;
        const word = this.reg === 1 ? this.adsConfig | (done ? 0x8000 : 0) : this.raw;
        value = (word >> (this.offset++ === 0 ? 8 : 0)) & 255;
      }
      this.twi.completeRead(value);
    });
  }
  stop() {
    this.later(1, () => this.twi.completeStop());
  }
}

class Uno {
  constructor() {
    this.boots = 0;
    this.reset();
  }
  reset(noAds = false, noPca = false) {
    this.boots++;
    this.ticks = [0, 0];
    const cpu = this.cpu = new avr.CPU(image.words, SRAM);
    this.stackFloor = cpu.SP;
    const clock = new avr.AVRClock(cpu, HZ);
    this.watchdog = new avr.AVRWatchdog(cpu, avr.watchdogConfig, clock);
    this.b = new avr.AVRIOPort(cpu, avr.portBConfig);
    this.c = new avr.AVRIOPort(cpu, avr.portCConfig);
    this.d = new avr.AVRIOPort(cpu, avr.portDConfig);
    this.edge = [false, false];
    for (const timer of [avr.timer0Config, avr.timer1Config, avr.timer2Config]) {
      new avr.AVRTimer(cpu, timer);
    }
    this.devices = new Devices(cpu);
    this.devices.noAds = noAds;
    this.devices.noPca = noPca;
    const serial = this.serial = new avr.AVRUSART(cpu, avr.usart0Config, HZ);
    this.tx = [];
    serial.onByteTransmit = byte => this.tx.push({byte, cycle: cpu.cycles});
    while (!(serial.rxEnable && serial.txEnable)) {
      if (cpu.cycles >= CYCLES_MS * 100) throw Error('UART did not start in 100 ms');
      this.instruction();
    }
    this.uartReady = cpu.cycles;
    // 8N1. Read back the actual divider used by the binary.
    assert(serial.bitsPerChar === 8 && serial.stopBits === 1 && !serial.parityEnabled);
    this.frame = Math.round(HZ * 10 / serial.baudRate);
  }
  instruction() {
    avr.avrInstruction(this.cpu);
    this.cpu.tick();
    this.stackFloor = Math.min(this.stackFloor, this.cpu.SP);
    if (this.stackFloor < 0x100) throw Error('SRAM stack overflow');
    if (this.cpu.data[avr.watchdogConfig.MCUSR] & 8) throw Error('AVR watchdog reset');
  }
  runTo(cycle) {
    while (this.cpu.cycles < cycle) this.instruction();
  }
  advance(ms, ticks) {
    // Front encoders. Place changes of A uniformly between commands, choosing
    // B at each transition for the opposite signs of the two firmware ISRs.
    assert(Number.isFinite(ms) && ms >= 0 && ms <= 3000, 'Bad interval');
    assert(Array.isArray(ticks) && ticks.length === 2 && ticks.every(Number.isSafeInteger));
    const duration = Math.round(ms * CYCLES_MS);
    const start = this.cpu.cycles;
    const initial = this.ticks.slice();
    const diff = ticks.map((t, i) => t - initial[i]);
    const steps = Math.max(...diff.map(Math.abs));
    assert(steps <= 10000 && steps * 256 <= duration, 'Encoder pulse rate too high');
    for (let j = 1; j <= steps; j++) {
      this.runTo(start + Math.floor(duration * j / (steps + 1)));
      for (let i = 0; i < 2; i++) {
        const level = initial[i] + Math.round(diff[i] * j / steps);
        if (level === this.ticks[i]) continue;
        const a = this.edge[i] = !this.edge[i];
        if (!i) this.b.setPin(3, diff[i] > 0 ? a : !a);
        else this.c.setPin(1, diff[i] > 0 ? !a : a);
        this.d.setPin(2 + i, a);
        this.ticks[i] = level;
      }
    }
    this.runTo(start + duration);
  }
  outputs() {
    // OCR retains its old compare value when Arduino disables PWM on brake.
    const {TCCRA, OCRA, OCRB} = avr.timer0Config;
    const {data} = this.cpu;
    const {pca} = this.devices;
    return [data[TCCRA] & 0x80 ? data[OCRA] : 0,
            data[TCCRA] & 0x20 ? data[OCRB] : 0,
            ...[4, 8, 6, 11].map(channel => {
              const low = 8 + 4 * channel;
              const high = pca[low + 1];
              return high & 0x10 ? 0 : (high << 8) | pca[low];
            })];
  }
  request({command, wait_ms = 0, mv, ticks, no_ads = false, no_pca = false, reset = false}) {
    if (reset) this.reset(no_ads, no_pca);
    if (mv !== undefined) {
      assert(Array.isArray(mv) && mv.length === 3 &&
             mv.every(v => Number.isInteger(v) && v >= -6144 && v <= 6143), 'Bad ADS input');
      this.devices.mv = mv;
    }
    this.devices.noAds = no_ads;
    this.devices.noPca = no_pca;
    this.advance(wait_ms, ticks ?? this.ticks);
    if (command === undefined) {
      return {boots: this.boots, uptime_ms: this.cpu.cycles / CYCLES_MS, outputs: this.outputs()};
    }
    assert(typeof command === 'string' && /^[ -~]{1,64}$/.test(command), 'Expected one ASCII line');
    const start = this.cpu.cycles;
    this.tx.length = 0;
    for (const byte of Buffer.from(command + '\n', 'ascii')) {
      assert(this.serial.writeByte(byte), 'UART RX disabled or busy');
      const deadline = this.cpu.cycles + this.frame * 2;
      while (this.serial.rxBusy) {
        if (this.cpu.cycles > deadline) throw Error('Stalled AVR UART RX');
        this.instruction();
      }
    }
    const rx = this.cpu.cycles;
    while (this.tx.at(-1)?.byte !== 10) {
      if (this.cpu.cycles - rx > 120 * CYCLES_MS) throw Error('Missing LF after 120 ms');
      this.instruction();
    }
    // avr8js reports transmission at UDR write. Include the final frame.
    const first = this.tx[0].cycle, last = this.tx.at(-1).cycle;
    this.runTo(last + this.frame);
    return {
      line: Buffer.from(this.tx.map(r => r.byte)).toString('ascii'),
      first_ms: (first + this.frame - start) / CYCLES_MS,
      last_ms: (last + this.frame - start) / CYCLES_MS,
      processing_s: (first - rx) / HZ,
      rx_cycles: rx - start, processing_cycles: first - rx,
      tx_cycles: last + this.frame - first, cycles: last + this.frame - start,
      boots: this.boots, uptime_ms: this.cpu.cycles / CYCLES_MS,
      uart_ready_ms: this.uartReady / CYCLES_MS, baud: this.serial.baudRate,
      i2c_hz: this.devices.twi.sclFrequency, i2c_transfers: this.devices.transfers,
      peak_stack_bytes: this.cpu.data.length - 1 - this.stackFloor,
      watchdog: this.watchdog.enabled, outputs: this.outputs(),
    };
  }
}

async function main() {
  const uno = new Uno();
  if (process.argv[2] === '--stdio') {
    for await (const line of readline.createInterface({input: process.stdin, crlfDelay: Infinity})) {
      try {
        console.log(JSON.stringify(uno.request(JSON.parse(line))));
      } catch (e) {
        console.log(JSON.stringify({error: e.message}));
        process.exitCode = 1;
        break;
      }
    }
    return;
  }
  const hello = uno.request({command: 'HELLO', wait_ms: 50});
  const replies = Array.from({length: 12}, () => uno.request({command: 'STATUS', wait_ms: 21}));
  console.log(JSON.stringify({image_bytes: image.used, hz: HZ, sram: SRAM, hello, replies}, null, 2));
}
module.exports = {Uno, readImage};
if (require.main === module) main();
