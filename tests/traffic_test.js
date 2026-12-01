// Checks the vehicle layer: traffic, lane changes, ACC, lane keeping, blind-spot assist.
const A = require('../web/core.js');
let fails = 0;
const ok = (c, m) => { console.log((c ? 'ok    ' : 'FAIL  ') + m); if (!c) fails++; };
function mk(seed, egoKmh) {
  const sim = A.createSim(Object.assign({}, A.TRAFFIC_DRIVE, { egoKmh }), { seed }); sim.S.drv.auto = true; sim.S.vset = egoKmh / 3.6;
  return { sim, S: sim.S, ecu: A.ecuInit() };
}
function step(o, n) {
  for (let i = 0; i < n && !o.S.done; i++) {
    const f = o.sim.sense();
    const out = A.ecuStep(o.ecu, { enabled: true, ok: f.ok, tgt: f.tgt, d: f.d, vr: f.vr, ve: f.ve, dt: 0.02 }, A.defaultParams());
    o.sim.advance(0.02, out, true);
  }
}
// 1. ten minutes of traffic at a sensible speed, with ACC on: no crash, cars keep flowing
for (const seed of [1, 2, 3]) {
  const o = mk(seed, 90); o.S.acc.on = true; o.S.acc.vset = 90 / 3.6; step(o, 30000);
  ok(!o.S.done && o.S.t >= 599, 'seed ' + seed + ': 10 min with ACC on, no collision (passed ' + o.S.passed + ' cars)');
}
// 1b. dense traffic: the vehicle mix is varied, nobody overlaps, and ACC still survives 10 minutes
for (const [count, seed] of [[8, 11], [22, 12], [34, 13]]) {
  const sim = A.createSim(Object.assign({}, A.TRAFFIC_DRIVE, { egoKmh: 80 }), { seed, count }); sim.S.drv.auto = true; sim.S.vset = 80 / 3.6; sim.S.acc.on = true; sim.S.acc.vset = 80 / 3.6;
  const o = { sim, S: sim.S, ecu: A.ecuInit() }; const types = new Set(o.S.traffic.map((c) => c.type));
  let overlap = 0;
  for (let k = 0; k < 30 && !o.S.done; k++) {
    step(o, 1000);
    const T = o.S.traffic;
    for (let i = 0; i < T.length; i++) for (let j = i + 1; j < T.length; j++) if (Math.abs(T[i].y - T[j].y) < 1.3 && T[i].s < T[j].s + T[j].len - 0.3 && T[j].s < T[i].s + T[i].len - 0.3) overlap++;
  }
  ok(o.S.traffic.length === count, count + ' vehicles in traffic (' + [...types].join(', ') + ')');
  ok(!o.S.done && o.S.t >= 599, count + ' vehicles: 10 min with ACC, no collision (passed ' + o.S.passed + ')');
  ok(overlap < 5, count + ' vehicles: cars never drive through each other (' + overlap + ' overlapping samples)');
}
// 1c. road events: broken-down car, roadworks, ambulance
for (const [kind, kmhEgo, seed] of [['stalled', 90, 21], ['stalled', 130, 22], ['works', 110, 23]]) {
  const o = mk(seed, kmhEgo); step(o, 600);                                     // let the traffic settle
  const S = o.S, ln = Math.round(S.ey / 3.5) + 1; o.sim.spawnEvent(kind); step(o, 5);
  const obj = S.traffic.find((c) => c.stalled); const lane = obj.lane;
  ok(!!obj && obj.v === 0 && Math.abs(obj.y - ln * 3.5 + 3.5) < 0.1, kind + ': an obstacle stands in your lane, ' + (obj.s - S.se).toFixed(0) + ' m ahead');
  for (let i = 0; i < 4000 && !S.done && S.ve > 0.3; i += 10) step(o, 10);        // the distracted driver does nothing: the ECU must stop the car
  ok(!S.done && S.ve <= 0.3, kind + ' at ' + kmhEgo + ' km/h: ECU stops the car in time, ' + o.sim.gap().toFixed(1) + ' m short of the obstacle');
  const inLaneCars = S.traffic.filter((c) => !c.stalled && Math.abs(c.y - obj.y) < 2.3 && c.s < obj.s && obj.s - c.s < 60);
  ok(inLaneCars.length === 0 || inLaneCars.every((c) => c.v < 2 || c.lc || c.pre > 0), kind + ': other traffic moves out of the blocked lane (' + inLaneCars.length + ' still queuing)');
}
{
  const o = mk(24, 90); step(o, 600); const S = o.S;
  S.traffic.forEach((c) => { if (Math.abs(c.y - S.ey) < 2.3) { c.gone = true; } }); step(o, 2);
  ok(o.sim.spawnEvent('ambulance'), 'ambulance with siren appears behind you');
  const am = S.traffic.find((c) => c.siren); let min = 1e9;
  for (let i = 0; i < 4000 && !S.done; i += 25) { step(o, 25); const a2 = S.traffic.find((c) => c.siren); if (a2 && a2.passed) break; if (a2) min = Math.min(min, S.se - (a2.s + a2.len)); }
  ok(!S.done && am.passed, 'ambulance catches up and passes without a collision (closest ' + min.toFixed(1) + ' m behind us), ' + S.events.filter((e) => /Ambulance/.test(e.txt)).length + ' events logged');
  step(o, 6000); ok(!S.traffic.some((c) => c.siren), 'ambulance drives away and is removed from the road');
}
// 2. the ECU only sees the closest car in our lane
{
  const o = mk(4, 80); const S = o.S; S.traffic.forEach((c, i) => { c.y = 3.5; c.lane = 2; c.s = S.se + 60 + i * 40; c.lcIn = 99; });
  S.traffic[0].y = 0; S.traffic[0].lane = 1; S.traffic[0].s = S.se + 50; S.traffic[0].v = S.ve; S.traffic[0].vDes = S.ve; step(o, 3);
  ok(S.cipv === S.traffic[0].id && Math.abs(o.sim.gap() - 45.5) < 1.5, 'radar locks onto the closest car in our lane, gap ' + o.sim.gap().toFixed(1) + ' m');
}
// 3. lane change and blind-spot assist
{
  const o = mk(5, 80); const S = o.S; S.traffic.forEach((c) => { c.s = S.se + 300; c.lcIn = 99; });
  S.traffic[0].y = -3.5; S.traffic[0].lane = 0; S.traffic[0].s = S.se - 5; S.traffic[0].v = S.ve; S.traffic[0].vDes = S.ve; step(o, 5);
  ok(S.bsm.l && !S.bsm.r, 'blind-spot monitor sees the car beside us on the left');
  ok(o.sim.laneChange(-1) === false && S.bsmFlash > 0, 'lane change into the blind spot is blocked');
  ok(o.sim.laneChange(1) === true, 'lane change to the free side is accepted'); step(o, 200);
  ok(S.laneIdx === 1 && Math.abs(S.ey - 3.5) < 0.1, 'we end up centred in the right lane (ey ' + S.ey.toFixed(2) + ')');
}
// 4. lane keeping vs drifting
for (const lka of [false, true]) {
  const o = mk(6, 80); const S = o.S; S.traffic.forEach((c) => { c.s = S.se + 400; c.lcIn = 99; }); S.lka.on = lka; S.drift = 0.6; step(o, 250);
  if (lka) ok(Math.abs(S.ey) < 0.6 && S.ldw === 0, 'lane keeping holds the lane against a drift (offset ' + S.ey.toFixed(2) + ' m)');
  else ok(S.events.some((e) => /Lane departure/.test(e.txt)) && Math.abs(S.ey) > 1.5, 'without lane keeping the drift triggers the lane departure warning and the car leaves its lane (offset ' + S.ey.toFixed(2) + ' m)');
}
// 5. ACC follows a slower car at a time gap and cancels on the brake
{
  const o = mk(7, 100); const S = o.S; S.traffic.forEach((c) => { c.s = S.se + 500; c.lcIn = 99; });
  const lead = S.traffic[0]; lead.y = 0; lead.lane = 1; lead.s = S.se + 90; lead.v = 70 / 3.6; lead.vDes = 70 / 3.6;
  S.acc.on = true; S.acc.vset = 110 / 3.6; S.acc.tgap = 1.6; step(o, 2500);
  const gap = o.sim.gap(), want = 5 + 1.6 * S.ve;
  ok(S.acc.state === 'follow' && Math.abs(gap - want) < 8 && Math.abs(S.ve - lead.v) < 1, 'ACC follows at ' + (S.ve * 3.6).toFixed(0) + ' km/h, gap ' + gap.toFixed(1) + ' m (target ' + want.toFixed(1) + ')');
  S.drv.auto = false; S.drv.brk = 0.3; step(o, 2); ok(!S.acc.on, 'pressing the brake cancels ACC');
}
console.log(fails ? fails + ' FAILED' : 'all traffic checks passed'); process.exit(fails ? 1 : 0);
