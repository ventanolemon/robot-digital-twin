'use strict';
// Matched-duration control. Replay no faults and assume stable, constant ADC
// inputs. Neither USB transport nor the Raspberry Pi runs in this baseline.
const assert = require('node:assert/strict');
const {Uno} = require('./run.cjs');

function check(target_ms, mv) {
  const uno = new Uno();
  const hello = uno.request({command: 'HELLO', wait_ms: 80, mv});
  assert.equal(hello.line, 'DEMO18 1\r\n');
  const start = hello.uptime_ms;
  let count = 0, lastScan = -1, longestAge = 0, t = start;
  const ranges = {};
  while (t - start < target_ms) {
    const r = uno.request({command: 'STATUS', wait_ms: count ? 21 : 0});
    t = r.uptime_ms;
    const fields = r.line.trim().split(' ');
    assert.deepEqual(fields.slice(0, 2), ['S', 'IDLE']);
    assert.deepEqual(fields.slice(3).map(Number), [...mv, 0, 0, 0, 0]);
    assert(r.line.endsWith('\r\n') && r.line.length <= 120);
    assert(r.outputs.every(value => value === 0));
    const scan = Number(fields[2]);
    assert(scan >= lastScan && t - scan < 200);
    lastScan = scan;
    longestAge = Math.max(longestAge, t - scan);
    for (const name of ['first_ms', 'last_ms', 'processing_cycles', 'peak_stack_bytes']) {
      const bounds = ranges[name] ??= [Infinity, -Infinity];
      bounds[0] = Math.min(bounds[0], r[name]);
      bounds[1] = Math.max(bounds[1], r[name]);
    }
    ++count;
  }
  return {target_ms, elapsed_ms: t - start, mv, count, ranges, max_scan_age_ms: longestAge};
}

console.log(JSON.stringify({
  scope: 'Firmware+UART, 21 ms idle after each response, no USB or host, constant ADC inputs',
  cases: [check(126322, [378, 3285, 2277]), check(51969, [459, 3282, 2265])],
}, null, 2));
