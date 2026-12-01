/* Run:  node tests/test_core.js [path/to/core.js]
 * Verifies the ECU logic and the closed-loop scenarios. Also writes
 * tests/replay.csv which tests/test_ecu.cpp replays through the C++ ECU. */
'use strict';
const fs = require('fs');
const path = require('path');
const core = require(path.resolve(process.argv[2] || path.join(__dirname, '../web/core.js')));
const { MODE, SCENARIOS, runScenario, defaultParams, ecuInit, ecuStep } = core;

let pass = 0, fail = 0;
function check(name, cond, extra) {
  if (cond) { pass++; console.log('  PASS  ' + name); }
  else { fail++; console.log('  FAIL  ' + name + (extra ? '   -> ' + extra : '')); }
}
const fmt = (r) => r.outcome + (r.impact !== undefined ? ' @' + r.impact.toFixed(1) + ' km/h' : '') +
  '  minGap=' + (r.minGap === null ? '-' : r.minGap.toFixed(2)) + ' m' +
  '  fcw@' + (r.firstFcwT === null ? '-' : r.firstFcwT.toFixed(2)) +
  '  brake@' + (r.firstBrakeT === null ? '-' : r.firstBrakeT.toFixed(2)) +
  '  peak=' + r.peakDecel.toFixed(1);

console.log('\n== Closed-loop scenarios, dry road, AEB ON (noise on, 5 seeds) ==');
for (const sc of SCENARIOS) {
  let allOk = true, worst = null;
  for (let seed = 1; seed <= 5; seed++) {
    const r = runScenario(sc, { seed }).result;
    if (r.outcome === 'COLLISION') allOk = false;
    if (!worst || (r.minGap !== null && r.minGap < worst.minGap)) worst = r;
  }
  console.log('  ' + sc.id.padEnd(8) + fmt(worst));
  check(sc.id + ': no collision (5 seeds)', allOk);
}

console.log('\n== Same scenarios, AEB OFF (the control group) ==');
for (const sc of SCENARIOS) {
  if (sc.id === 'dropout') continue;
  const r = runScenario(sc, { seed: 1, aebOff: true }).result;
  console.log('  ' + sc.id.padEnd(8) + fmt(r));
  if (sc.id === 'slow') check(sc.id + ': collides without AEB', r.outcome === 'COLLISION');
  else check(sc.id + ': collides without AEB', r.outcome === 'COLLISION');
}

console.log('\n== Wet road (max decel 5.5 m/s2, ECU still assumes 8) - informational ==');
for (const sc of SCENARIOS) {
  const r = runScenario(sc, { seed: 1, wet: true }).result;
  console.log('  ' + sc.id.padEnd(8) + fmt(r));
}

console.log('\n== ECU unit tests ==');
const P = defaultParams();
function step(s, o) { return ecuStep(s, Object.assign({ enabled: true, ok: true, tgt: true, d: 50, vr: 0, ve: 20, dt: 0.02 }, o), P); }

let s = ecuInit();
let out = step(s, { tgt: false });
check('no target -> READY, no brake', out.mode === MODE.READY && out.brake === 0);

s = ecuInit();
for (let i = 0; i < 5; i++) out = step(s, { d: 50, vr: 5 });   /* TTC 10 s */
check('TTC 10 s -> READY', out.mode === MODE.READY);
s = ecuInit();
for (let i = 0; i < 5; i++) out = step(s, { d: 12, vr: 5 });   /* TTC 2.4 s, stopping dist (4 m/s2)=12.1 -> not yet.. */
check('TTC 2.4 s -> WARN or higher', out.mode >= MODE.WARN);
s = ecuInit();
for (let i = 0; i < 5; i++) out = step(s, { d: 18, vr: 5 });   /* TTC 3.6 -> ok */
check('TTC 3.6 s -> READY', out.mode === MODE.READY);
s = ecuInit();
for (let i = 0; i < 5; i++) out = step(s, { d: 10, vr: 10, ve: 20 });
check('d=10 m, closing 10 m/s -> FULL brake', out.mode === MODE.BRAKE_FULL && out.brake === P.a_full);

s = ecuInit();
for (let i = 0; i < 5; i++) out = step(s, { d: 10, vr: 10 });
for (let i = 0; i < 5; i++) out = step(s, { d: 12, vr: 0.1 });   /* threat gone */
check('threat resolved -> HOLD with hold brake', out.mode === MODE.HOLD && out.brake === P.a_hold);
for (let i = 0; i < 120; i++) out = step(s, { d: 30, vr: 0 });   /* 2.4 s */
check('HOLD times out -> READY', out.mode === MODE.READY);

s = ecuInit();
out = step(s, { enabled: false, d: 5, vr: 10 });
check('disabled -> OFF, never brakes', out.mode === MODE.OFF && out.brake === 0);

s = ecuInit();
for (let i = 0; i < 5; i++) out = step(s, { ok: true });
for (let i = 0; i < 10; i++) out = step(s, { ok: false });   /* 0.2 s: glitch only */
check('short radar glitch (0.2 s) -> not FAULT', out.mode !== MODE.FAULT);
for (let i = 0; i < 10; i++) out = step(s, { ok: false });   /* 0.4 s total */
check('radar silent > 0.3 s -> FAULT, no brake', out.mode === MODE.FAULT && out.brake === 0);
for (let i = 0; i < 10; i++) out = step(s, { ok: true, tgt: false });  /* 0.2 s healthy */
check('still FAULT until 0.5 s healthy', out.mode === MODE.FAULT);
for (let i = 0; i < 20; i++) out = step(s, { ok: true, tgt: false });
check('recovers to READY after healthy frames', out.mode === MODE.READY);

s = ecuInit();
for (let i = 0; i < 5; i++) out = step(s, { d: 25, vr: 10, ve: 0.5 });
check('ego below v_min -> AEB inactive', out.brake === 0);

/* ---- write replay file for the C++ cross-check ---- */
const lines = [];
const logs = [];
for (const sc of SCENARIOS) {
  for (const extra of [{ seed: 3 }, { seed: 4, wet: true }, { seed: 5, aebOff: true }]) {
    const log = [];
    runScenario(sc, extra, P, log);
    logs.push(...log);
  }
}
for (const e of logs) {
  if (e.reset) { lines.push('R ' + e.id); continue; }
  const i = e.inp, o = e.out;
  lines.push(['S', i.enabled ? 1 : 0, i.ok ? 1 : 0, i.tgt ? 1 : 0, i.d, i.vr, i.ve, i.dt,
              o.mode, o.brake, o.ttc, o.d, o.vr, o.fcw ? 1 : 0].join(' '));
}
fs.writeFileSync(path.join(__dirname, 'replay.csv'), lines.join('\n') + '\n');
console.log('\nwrote tests/replay.csv (' + lines.length + ' lines)');

console.log('\n' + pass + ' passed, ' + fail + ' failed');
process.exit(fail ? 1 : 0);
