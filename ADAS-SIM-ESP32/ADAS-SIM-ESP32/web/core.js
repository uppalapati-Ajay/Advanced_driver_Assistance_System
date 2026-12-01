/* =====================================================================
 * core.js  -  ADAS ECU (FCW + AEB) and vehicle/road simulation engine
 * Pure logic, no DOM. Runs in the browser and in Node (tests).
 * ECU part is a line-by-line port of ecu/adas_logic.h
 * ===================================================================== */
(function (root) {
  'use strict';

  /* ---------------------------- ECU --------------------------------- */
  const MODE = { OFF: 0, READY: 1, WARN: 2, BRAKE_PART: 3, BRAKE_FULL: 4, HOLD: 5, FAULT: 6 };
  const MODE_NAME = ['OFF', 'READY', 'WARNING', 'BRAKING 50%', 'FULL BRAKING', 'HOLD', 'RADAR FAULT'];

  function defaultParams() {
    return {
      a_part: 4.0, a_full: 8.0, a_hold: 3.0,
      a_lead: 4.0, t_lag: 0.25, margin: 2.0, ttc_warn: 2.7,
      v_min: 1.4, rel_min: 0.5, hold_time: 2.0,
      timeout: 0.3, recover: 0.5,
      alpha: 0.6, gamma: 0.5, jump: 4.0
    };
  }

  function newOut() { return { mode: MODE.READY, brake: 0, ttc: -1, d: 0, vr: 0, fcw: false }; }

  function ecuInit() {
    return { init: false, d: 0, vr: 0, lost_t: 0, ok_t: 0, hold_t: 0, level: 0, fault: false, last: newOut() };
  }

  function ecuReset(s) {
    s.init = false; s.d = 0; s.vr = 0; s.lost_t = 0; s.ok_t = 0; s.hold_t = 0;
    s.level = 0; s.fault = false; s.last = newOut();
  }

  /* Distance needed to stop with deceleration a.
   *  rel : lead keeps its speed              -> remove the closing speed vr
   *  abs : lead may brake at p.a_lead (RSS)  -> ego stopping path minus lead stopping path
   * Partial braking (worst = false) only reacts to rel; full braking (worst = true)
   * also protects against a lead car that starts braking hard. */
  function stopDist(p, ve, vr, a, worst) {
    const rel = vr * vr / (2 * a) + vr * p.t_lag + p.margin;
    if (!worst) return rel;
    let vl = ve - vr; if (vl < 0) vl = 0;
    const abs = ve * ve / (2 * a) + ve * p.t_lag + p.margin - vl * vl / (2 * p.a_lead);
    return abs > rel ? abs : rel;
  }

  /* in: {enabled, ok, tgt, d, vr, ve, dt}  ->  out: {mode, brake, ttc, d, vr, fcw} */
  function ecuStep(s, inp, p) {
    const o = newOut();
    const dt = inp.dt;

    if (!inp.enabled) { ecuReset(s); o.mode = MODE.OFF; s.last = o; return o; }

    if (!inp.ok) { s.lost_t += dt; s.ok_t = 0; } else { s.lost_t = 0; s.ok_t += dt; }
    if (s.lost_t > p.timeout) s.fault = true;
    if (s.fault && s.ok_t > p.recover) s.fault = false;
    if (s.fault) {
      s.init = false; s.level = 0; s.hold_t = 0;
      o.mode = MODE.FAULT; s.last = o; return o;
    }
    if (!inp.ok) return Object.assign({}, s.last);

    let closing = false;
    const valid = inp.tgt && inp.ve > p.v_min;
    if (!valid) {
      s.init = false;
      if (s.level >= 2) { s.level = 0; s.hold_t = p.hold_time; } else { s.level = 0; }
    } else {
      const dp = s.d - s.vr * dt;
      const r = inp.d - dp;
      if (!s.init || Math.abs(r) > p.jump) { s.d = inp.d; s.vr = inp.vr; s.init = true; }
      else { s.d = dp + p.alpha * r; s.vr = s.vr + p.gamma * (inp.vr - s.vr); }
      o.d = s.d; o.vr = s.vr;
      closing = s.vr > p.rel_min;

      let nl = 0;
      if (closing) {
        o.ttc = s.d / s.vr;
        if (o.ttc < p.ttc_warn) nl = 1;
        if (s.d <= stopDist(p, inp.ve, s.vr, p.a_part, false)) nl = 2;
        if (s.d <= stopDist(p, inp.ve, s.vr, p.a_full, true)) nl = 3;
      }
      if (s.level >= 2) {
        if (!closing) { s.level = 0; s.hold_t = p.hold_time; }
        else if (nl > s.level) s.level = nl;
      } else { s.level = nl; }
    }

    if (s.level === 3) { o.mode = MODE.BRAKE_FULL; o.brake = p.a_full; o.fcw = true; }
    else if (s.level === 2) { o.mode = MODE.BRAKE_PART; o.brake = p.a_part; o.fcw = true; }
    else if (s.hold_t > 0) { o.mode = MODE.HOLD; o.brake = p.a_hold; }
    else if (s.level === 1) { o.mode = MODE.WARN; o.fcw = true; }
    else { o.mode = MODE.READY; }

    if (s.hold_t > 0) { s.hold_t -= dt; if (s.hold_t < 0) s.hold_t = 0; }

    s.last = o;
    return o;
  }

  /* ------------------------- random numbers ------------------------- */
  function mulberry32(a) {
    return function () {
      a |= 0; a = a + 0x6D2B79F5 | 0;
      let t = Math.imul(a ^ a >>> 15, 1 | a);
      t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t;
      return ((t ^ t >>> 14) >>> 0) / 4294967296;
    };
  }
  function gauss(rnd) {
    let u = 0, v = 0;
    while (u === 0) u = rnd();
    v = rnd();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }
  const r2 = (x) => Math.round(x * 100) / 100;

  /* ----------------------------- world ------------------------------ */
  const EGO_LEN = 4.5, RANGE = 100, LANE_HALF = 1.75, TAU_BRAKE = 0.12;
  const G_DRY = 9.0, G_WET = 5.5;   /* max achievable deceleration [m/s^2] */
  const kmh = (v) => v / 3.6;
  const smooth = (u) => { u = Math.max(0, Math.min(1, u)); return u * u * (3 - 2 * u); };

  const SCENARIOS = [
    { id: 'city', name: 'City - stopped car', icon: '1',
      desc: 'Ego 50 km/h, distracted driver, stationary car in the lane 60 m ahead.',
      egoKmh: 50, gap: 60, leadKmh: 0, obj: 'car', tmax: 14 },
    { id: 'highway', name: 'Highway - queue ahead', icon: '2',
      desc: 'Ego 90 km/h approaching stopped traffic. Radar sees it at 100 m.',
      egoKmh: 90, gap: 140, leadKmh: 0, obj: 'car', tmax: 14 },
    { id: 'slow', name: 'Slow truck', icon: '3',
      desc: 'Ego 70 km/h closing on a truck doing 30 km/h.',
      egoKmh: 70, gap: 90, leadKmh: 30, obj: 'truck', tmax: 20 },
    { id: 'brake', name: 'Lead car hard brake', icon: '4',
      desc: 'Both at 60 km/h, 22 m apart. Lead brakes at 6 m/s^2 until stopped.',
      egoKmh: 60, gap: 22, leadKmh: 60, obj: 'car', tmax: 12,
      leadAccel: (t, S) => (t >= 1.0 && S.vl > 0 ? -6 : 0) },
    { id: 'cutin', name: 'Cut-in', icon: '5',
      desc: 'Ego 60 km/h. A 30 km/h car cuts in from the next lane at ~12 m.',
      egoKmh: 60, gap: 29, leadKmh: 30, obj: 'car', tmax: 12,
      leadX: (t) => 3.5 * (1 - smooth((t - 1.5) / 1.0)) },
    { id: 'ped', name: 'Pedestrian crossing', icon: '6',
      desc: 'Ego 30 km/h. A pedestrian steps out from the kerb at 1.4 m/s.',
      egoKmh: 30, gap: 30, leadKmh: 0, obj: 'ped', tmax: 12,
      leadX: (t) => 5.0 - 1.4 * t },
    { id: 'dropout', name: 'Radar dropout', icon: '7',
      desc: 'Like City, but the radar goes silent for 1.2 s. Watch FAULT and recovery.',
      egoKmh: 50, gap: 75, leadKmh: 0, obj: 'car', tmax: 14, fault: [0.4, 1.6] }
  ];

  /* Not part of the automatic test list: the person drives with the pedals. */
  const FREE_DRIVE = { id: 'drive', name: 'Free drive - you use the pedals', icon: '8',
      desc: 'You start at 0 km/h with a stopped car 160 m ahead. Accelerate with the slider or the up arrow, brake with the down arrow, and watch when the ECU steps in.',
      egoKmh: 0, gap: 160, leadKmh: 0, obj: 'car', tmax: 120 };

  /* Traffic: three lanes, a dozen cars that follow each other, change lanes and cut in. You drive; the ECU watches the
   * closest car in your lane. ACC, lane keeping and blind-spot monitoring run in the vehicle layer around the ECU. */
  const TRAFFIC_DRIVE = { id: 'traffic', name: 'Highway traffic - you drive', icon: '9',
      desc: 'Three lanes of moving traffic. Accelerate, change lane with the left and right arrows, switch on ACC with C, and let the ECU brake when a car cuts in.',
      egoKmh: 60, gap: 400, leadKmh: 0, obj: 'car', tmax: 900, traffic: true };

  const LANES = [-3.5, 0, 3.5], ROAD_HALF = 5.25, EGO_W = 1.85;
  /* speed limits along the road: a repeating 4.6 km stretch (metres from the start, limit in km/h) */
  const LIMIT_ZONES = [[1100, 130], [1900, 100], [2500, 80], [3400, 100], [4600, 130]];
  function limitInfo(pos) {
    const per = LIMIT_ZONES[LIMIT_ZONES.length - 1][0], base = Math.floor(pos / per) * per, p = pos - base;
    for (let i = 0; i < LIMIT_ZONES.length; i++) if (p < LIMIT_ZONES[i][0]) {
      const nx = LIMIT_ZONES[(i + 1) % LIMIT_ZONES.length];
      return { v: LIMIT_ZONES[i][1], nextAt: base + LIMIT_ZONES[i][0], nextV: i + 1 < LIMIT_ZONES.length ? nx[1] : LIMIT_ZONES[0][1] };
    }
    return { v: 130, nextAt: base + per, nextV: 130 };
  }

  /* ----------------------------- sim -------------------------------- */
  function createSim(sc, opt) {
    const o = Object.assign({ wet: false, noise: true, seed: 7 }, opt || {});
    const rnd = mulberry32(o.seed);
    const S = {
      sc, t: 0, n: 0,
      se: 0, ve: kmh(sc.egoKmh), ae: 0,         /* ego position, speed, achieved accel */
      sl: EGO_LEN + sc.gap, vl: kmh(sc.leadKmh), X: sc.leadX ? sc.leadX(0) : 0,
      vset: kmh(sc.egoKmh), vmax: kmh(sc.egoKmh),
      drv: { auto: true, thr: 0, brk: 0 },       /* auto = distracted driver holds speed; else pedals 0..1 */
      wet: o.wet, noise: o.noise,
      manualFault: 0,                            /* seconds of injected radar fault left */
      done: false, result: null,
      brakedOnce: false, firstFcwT: null, firstBrakeT: null, ttcAtBrake: null,
      minGap: Infinity, peakDecel: 0, hist: [], lastHist: -1, lastOut: null,
      /* vehicle layer (only used when the scenario has traffic) */
      ey: 0, evy: 0, laneIdx: 0, laneTo: 0, lcActive: false, blink: 0, blinkT: 0, traffic: [], cipv: null, objType: null,
      acc: { on: false, vset: kmh(100), tgap: 1.6, state: 'off', takeover: false },
      lka: { on: false }, bsmAssist: true, drift: 0, ldw: 0, ldwSide: 0, bsm: { l: false, r: false }, bsmIds: [], bsmFlash: 0,
      events: [], eventN: 0, passed: 0, limit: 130, over: false, evId: 0, ambD: null, ambBlock: 0
    };
    const trnd = mulberry32((o.seed ^ 0x51ed) >>> 0);
    const addEvent = (txt, kind) => { S.eventN++; S.events.push({ n: S.eventN, t: S.t, txt, kind: kind || 'info' }); if (S.events.length > 40) S.events.shift(); };

    function gap() { return S.sl - (S.se + EGO_LEN); }
    function inLane() { return Math.abs(S.X) < LANE_HALF; }
    function faultNow() {
      return S.manualFault > 0 || (sc.fault && S.t >= sc.fault[0] && S.t < sc.fault[1]);
    }

    /* radar frame as the ECU would receive it */
    function sense() {
      const g = gap();
      const tgt = inLane() && g > 0 && g <= RANGE;
      const ok = !faultNow();
      const nz = S.noise;
      const d = tgt ? g + (nz ? gauss(rnd) * 0.12 : 0) : 0;
      const vr = tgt ? (S.ve - S.vl) + (nz ? gauss(rnd) * 0.15 : 0) : 0;
      const ve = S.ve + (nz ? gauss(rnd) * 0.02 : 0);
      return { ok, tgt: ok ? tgt : false, d: r2(Math.max(0, d)), vr: r2(vr), ve: r2(Math.max(0, ve)) };
    }

    /* ---------- traffic ---------- */
    const smoothstep = smooth;
    function laneClear(l, s, len, v, selfCar, gapAhead, gapBehind) {
      const y = LANES[l];
      const all = S.traffic.concat([{ id: 0, y: S.ey, s: S.se, len: EGO_LEN, v: S.ve }]);
      for (const c of all) {
        if (c === selfCar || (selfCar && c.id === selfCar.id)) continue;
        if (Math.abs(c.y - y) > 2.3) continue;
        if (c.stalled && c.s - (s + len) < 150 && c.s + c.len > s - 5) return false;                  /* a blocked lane is no place to merge into */
        const ahead = c.s - (s + len), behind = s - (c.s + c.len);
        if (ahead > -len - c.len && ahead < gapAhead + Math.max(0, v - c.v) * 2.0) return false;       /* we would catch up with it */
        if (behind > -len - c.len && behind < gapBehind + Math.max(0, c.v - v) * 1.3) return false;     /* it would catch up with us */
      }
      return true;
    }
    /* vehicle kinds: real lengths and widths (metres), typical speeds (km/h), and how common each one is */
    const KINDS = [
      { type: 'car', len: 4.5, w: EGO_W, lo: 76, hi: 112, share: 0.40 },
      { type: 'suv', len: 4.8, w: 1.95, lo: 74, hi: 108, share: 0.17 },
      { type: 'van', len: 5.3, w: 2.0, lo: 70, hi: 96, share: 0.07 },
      { type: 'truck', len: 12, w: 2.5, lo: 60, hi: 74, share: 0.11 },
      { type: 'bus', len: 12, w: 2.55, lo: 70, hi: 82, share: 0.05 },
      { type: 'moto', len: 2.1, w: 0.8, lo: 88, hi: 125, share: 0.08 },
      { type: 'taxi', len: 4.5, w: EGO_W, lo: 70, hi: 100, share: 0.07 },
      { type: 'police', len: 4.7, w: 1.9, lo: 100, hi: 112, share: 0.05 }
    ];
    function pickKind() { let r = trnd(), acc = 0; for (const k of KINDS) { acc += k.share; if (r < acc) return k; } return KINDS[0]; }
    function makeCar(id, lane, s, front) {
      const k = pickKind(), vDes = kmh(k.lo + trnd() * (k.hi - k.lo));
      return { id, lane, y: LANES[lane], s, v: Math.min(vDes, front ? vDes : S.ve + 3), vDes, len: k.len, w: k.w, type: k.type,
        lc: null, pre: 0, dir: 0, lcIn: 5 + trnd() * 9, hue: Math.floor(trnd() * 10), brakeLit: false };
    }
    const COUNT = Math.max(4, Math.min(34, Math.round(o.count || sc.count || 14)));
    const SPAN = Math.max(330, COUNT * 22);                      /* how far ahead the traffic is kept */
    function initTraffic() {
      const slots = [[], [], []];
      let tries = 0;
      while (S.traffic.length < COUNT && tries++ < 900) {
        const lane = Math.floor(trnd() * 3), front = trnd() < 0.78;
        const s = front ? S.se + 55 + trnd() * SPAN : S.se - 55 - trnd() * (40 + COUNT * 3);
        if (slots[lane].some((q) => Math.abs(q - s) < 26)) continue;
        slots[lane].push(s);
        S.traffic.push(makeCar(S.traffic.length + 1, lane, s, front));
      }
    }
    if (sc.traffic) initTraffic();

    function stepTraffic(dt) {
      for (const c of S.traffic) {
        if (c.temp && (c.s > S.se + 450 || c.s + c.len < S.se - 260)) { c.gone = true; continue; }
        if (c.stalled) { c.v = 0; c.brakeLit = false; continue; }                                    /* broken-down car, roadworks: they do not move */
        // leader: nearest car (or you) that overlaps sideways and is ahead
        let lg = 1e9, lv = c.vDes;
        const others = S.traffic.concat([{ id: 0, y: S.ey, s: S.se, len: EGO_LEN, v: S.ve }]);
        for (const q of others) {
          if (q === c || Math.abs(q.y - c.y) > 2.1) continue;
          const g = q.s - (c.s + c.len);
          if (q.s > c.s && g < lg) { lg = Math.max(0.1, g); lv = q.v; }
        }
        if (!c.lc && c.pre <= 0 && c.lcIn > 0.4) {                                                    /* real drivers move out early for a stopped or much slower leader, and for a siren behind */
          let yield_ = false;
          if (lg < 110 && lv < c.v - 4) yield_ = true;
          if (!yield_ && !c.siren) for (const q of S.traffic) if (q.siren && Math.abs(q.y - c.y) < 2.1 && q.s < c.s && c.s - q.s < 120) { yield_ = true; break; }
          if (yield_) c.lcIn = 0.3;
        }
        const A = c.siren ? 2.6 : 1.5, B = 2.2, sStar = 2.5 + Math.max(0, c.v * 1.3 + c.v * (c.v - lv) / (2 * Math.sqrt(A * B)));
        let a = A * (1 - Math.pow(c.v / c.vDes, 4) - Math.pow(sStar / lg, 2));
        a = Math.max(-9, Math.min(A, a));
        c.brakeLit = a < -1.2;
        c.v = Math.max(0, c.v + a * dt); c.s += c.v * dt;
        // lane changes: a short blinker warning, then a smooth 2.4 s move
        if (c.lc) {
          const u = (S.t - c.lc.t0) / 2.4;
          c.y = c.lc.y0 + (c.lc.y1 - c.lc.y0) * smoothstep(u);
          if (u >= 1) { c.y = c.lc.y1; c.lane = c.lc.l; c.lc = null; c.dir = 0; c.lcIn = 7 + trnd() * 12; }
        } else if (c.pre > 0) {
          c.pre -= dt;
          if (c.pre <= 0) {
            const l = c.lane + c.dir;
            if (l >= 0 && l <= 2 && laneClear(l, c.s, c.len, c.v, c, 9, 8)) c.lc = { y0: c.y, y1: LANES[l], t0: S.t, l };
            else { c.dir = 0; c.lcIn = 3; }
          }
        } else {
          c.lcIn -= dt;
          if (c.lcIn <= 0) {
            const egoLane = Math.round(S.ey / 3.5) + 1;
            const opts = [c.lane - 1, c.lane + 1].filter((l) => l >= 0 && l <= 2);
            const toEgo = opts.find((l) => l === egoLane);
            const l = toEgo !== undefined && trnd() < 0.55 ? toEgo : opts[Math.floor(trnd() * opts.length)];
            if (l !== undefined && laneClear(l, c.s, c.len, c.v, c, 9, 8)) { c.dir = l - c.lane; c.pre = 0.9; }
            else c.lcIn = 2 + trnd() * 3;
          }
        }
        if (c.temp && (c.s > S.se + 450 || c.s + c.len < S.se - 260)) { c.gone = true; continue; }
        // keep the stream going: cars far away are moved to the other end of the road
        if (!c.temp && (c.s > S.se + SPAN + 100 || c.s < S.se - 190)) {
          const ahead = c.s < S.se - 190, s2 = ahead ? S.se + SPAN - 80 + trnd() * 70 : S.se - 140 - trnd() * 40;
          for (let l = 0; l < 3; l++) { const lt = (Math.floor(trnd() * 3) + l) % 3;
            if (laneClear(lt, s2, c.len, c.vDes, c, 30, 35)) { c.s = s2; c.lane = lt; c.y = LANES[lt]; c.lc = null; c.pre = 0; c.v = ahead ? c.vDes * 0.97 : Math.max(c.vDes, S.ve + 2); c.lcIn = 4 + trnd() * 8; S.passed++; break; } }
        }
      }
      if (S.traffic.some((c) => c.gone)) S.traffic = S.traffic.filter((c) => !c.gone);
    }

    /* road events you can trigger: a broken-down car, roadworks that close your lane, an ambulance with its siren on */
    function spawnEvent(kind) {
      if (!sc.traffic || S.done) return false;
      const ln = Math.max(0, Math.min(2, Math.round(S.ey / 3.5) + 1)), base = { lc: null, pre: 0, dir: 0, lcIn: 99, brakeLit: false, temp: true };
      const clearLane = (lane, s0, s1) => S.traffic.forEach((c) => { if (Math.abs(c.y - LANES[lane]) < 2.3 && c.s + c.len > s0 && c.s < s1 && !c.temp) c.gone = true; });
      if (kind === 'stalled') {
        const s0 = S.se + EGO_LEN + Math.max(170, S.ve * 7.5), k = [KINDS[0], KINDS[1], KINDS[2]][Math.floor(trnd() * 3)];
        clearLane(ln, s0 - 45, s0 + 45);
        S.traffic.push(Object.assign({ id: 1000 + (++S.evId), lane: ln, y: LANES[ln], s: s0, v: 0, vDes: 0, len: k.len, w: k.w, type: k.type, hue: Math.floor(trnd() * 10), stalled: true, hazard: true }, base));
        addEvent('Broken-down car ahead in your lane: change lane or brake', 'warn'); return true;
      }
      if (kind === 'works') {
        const s0 = S.se + EGO_LEN + Math.max(260, S.ve * 10), len = 200;
        clearLane(ln, s0 - 70, s0 + len);
        S.traffic.push(Object.assign({ id: 1000 + (++S.evId), lane: ln, y: LANES[ln], s: s0, v: 0, vDes: 0, len, w: 3.0, type: 'works', hue: 6, stalled: true, works: true }, base));
        addEvent('Roadworks ahead: your lane is closed, move over', 'warn'); return true;
      }
      if (kind === 'ambulance') {
        if (S.traffic.some((c) => c.siren)) return false;
        const s0 = S.se - 170, v0 = Math.max(S.ve + 10, kmh(120));
        for (let i = 0; i < 3; i++) {
          const lane = (ln + i) % 3; clearLane(lane, s0 - 40, s0 + 40);
          S.traffic.push(Object.assign({ id: 1000 + (++S.evId), lane, y: LANES[lane], s: s0, v: v0, vDes: kmh(150), len: 5.8, w: 2.05, type: 'ambulance', hue: 8, siren: true }, base, { lcIn: 4 }));
          addEvent('Ambulance with siren behind you: move over', 'warn'); return true;
        }
      }
      return false;
    }

    /* advance the world by dt using the ECU decision */
    function advance(dt, out, enabled) {
      S.t += dt; S.n += 1;
      if (S.manualFault > 0) S.manualFault = Math.max(0, S.manualFault - dt);

      /* ego: a distracted driver holds the set speed, or the person uses the pedals.
       * Either way the AEB request overrides when it asks for more braking. */
      let aDrv;
      if (S.drv.auto) aDrv = Math.max(-1, Math.min(2.0, 1.0 * (S.vset - S.ve)));
      else {
        /* engine: 7 m/s^2 from standstill, fading with speed (0 to 100 km/h in about 5.5 s at full throttle);
         * then rolling drag, and a brake pedal that can reach the tyre limit (G_DRY / G_WET applies below) */
        aDrv = S.drv.thr * 8.5 * Math.max(0, 1 - S.ve / 58) - (0.15 + 0.0009 * S.ve * S.ve) - S.drv.brk * 9.5;
        if (S.ve > kmh(130) && aDrv > 0) aDrv = 0;                                  /* speed limiter */
        if (S.ve < 0.02 && aDrv < 0) aDrv = 0;                                      /* parked stays parked */
      }
      /* adaptive cruise control: holds the set speed, and locks onto the car ahead to keep a time gap.
       * Pressing the brake cancels it, pressing the accelerator overrides it (like a real car). */
      S.acc.takeover = false;
      if (S.acc.on) {
        if (!S.drv.auto && S.drv.brk > 0.05) { S.acc.on = false; S.acc.state = 'off'; addEvent('ACC cancelled: you pressed the brake', 'info'); }
        else {
          const g = gap(), hasLead = S.cipv !== null && g > 0 && g < 120;
          const aSet = Math.max(-2.5, Math.min(2.0, 0.55 * (S.acc.vset - S.ve)));
          let aAcc = aSet; S.acc.state = 'cruise';
          if (hasLead) {
            const want = 5 + S.acc.tgap * S.ve;
            const aFol = Math.max(-6, Math.min(2.0, 0.16 * (g - want) + 0.85 * (S.vl - S.ve)));
            if (aFol < aSet) { aAcc = aFol; S.acc.state = 'follow'; }
            if (aFol < -3.5) { aAcc = -3.5; S.acc.takeover = true; }               /* ACC cannot brake harder than 3.5 m/s^2: you must take over */
          }
          aDrv = (!S.drv.auto && S.drv.thr > 0.02) ? Math.max(aAcc, aDrv) : aAcc;
          if (S.ve < 0.02 && aDrv < 0) aDrv = 0;
        }
      } else S.acc.state = 'off';
      let aCmd = out.brake > 0 ? Math.min(aDrv, -out.brake) : aDrv;
      const aMin = -(S.wet ? G_WET : G_DRY);
      if (aCmd < aMin) aCmd = aMin;
      S.ae += (aCmd - S.ae) * (1 - Math.exp(-dt / TAU_BRAKE));
      S.ve = Math.max(0, S.ve + S.ae * dt);
      if (S.ve > S.vmax) S.vmax = S.ve;
      S.se += S.ve * dt;
      if (-S.ae > S.peakDecel) S.peakDecel = -S.ae;

      /* lead / obstacle */
      if (sc.traffic) vehicleLayer(dt);
      else {
        const al = sc.leadAccel ? sc.leadAccel(S.t, S) : 0;
        S.vl = Math.max(0, S.vl + al * dt);
        S.sl += S.vl * dt;
        S.X = sc.leadX ? sc.leadX(S.t) : 0;
      }

      const g = gap();
      if (inLane() && g < S.minGap) S.minGap = g;

      /* events */
      S.lastOut = out;
      if (out.fcw && S.firstFcwT === null) S.firstFcwT = S.t;
      if (out.brake > 0 && out.mode >= MODE.BRAKE_PART && out.mode <= MODE.BRAKE_FULL) {
        S.brakedOnce = true;
        if (S.firstBrakeT === null) { S.firstBrakeT = S.t; S.ttcAtBrake = out.ttc; }
      }

      if (S.t - S.lastHist >= 0.1 - 1e-9) {
        S.lastHist = S.t;
        S.hist.push({ t: S.t, ve: S.ve, vl: S.vl, gap: inLane() ? Math.min(g, 140) : NaN,
                      brake: -S.ae, req: out.brake, mode: out.mode });
        if (S.hist.length > 400) S.hist.shift();
      }

      /* end conditions */
      if (!S.done) {
        if (sc.traffic && S.hitCar) {
          S.done = true; S.result = { outcome: 'COLLISION', impact: Math.max(0, S.ve - S.hitCar.v) * 3.6 }; S.ve = Math.min(S.ve, S.hitCar.v);
        } else if (sc.traffic) {
          if (S.t >= sc.tmax) { S.done = true; S.result = { outcome: S.brakedOnce ? 'AVOIDED' : 'NO BRAKING NEEDED' }; }
        } else if (inLane() && g <= 0) {
          S.done = true;
          const impact = Math.max(0, S.ve - S.vl) * 3.6;
          S.result = { outcome: 'COLLISION', impact };
          S.ve = Math.min(S.ve, S.vl);
        } else if (S.ve < 0.05 && S.t > 0.5 && S.vmax > 1.0) {
          S.done = true; S.result = { outcome: 'AVOIDED' };
        } else if (S.brakedOnce && out.mode === MODE.READY) {
          S.done = true; S.result = { outcome: 'AVOIDED' };
        } else if (S.t >= sc.tmax) {
          S.done = true; S.result = { outcome: S.brakedOnce ? 'AVOIDED' : 'NO BRAKING NEEDED' };
        }
        if (S.done) {
          Object.assign(S.result, {
            minGap: isFinite(S.minGap) ? S.minGap : null,
            firstFcwT: S.firstFcwT, firstBrakeT: S.firstBrakeT, ttcAtBrake: S.ttcAtBrake,
            peakDecel: S.peakDecel, time: S.t, aebOn: enabled
          });
        }
      }
    }

    /* ---------- the vehicle layer: lane changes, lane keeping, blind spot, locking onto the car ahead ---------- */
    function laneCentre(y) { return Math.max(-1, Math.min(1, Math.round(y / 3.5))) * 3.5; }
    function laneChange(dir) {                                                       /* -1 left, +1 right */
      if (!sc.traffic || S.done) return false;
      const target = (S.lcActive ? S.laneTo : S.laneIdx) + dir;
      if (target < -1 || target > 1) { addEvent('No lane that way', 'info'); return false; }
      if (S.lcActive && target !== S.laneTo) { S.laneTo = S.laneIdx; S.blink = 0; return true; }                    /* second tap cancels */
      const side = dir < 0 ? 'l' : 'r';
      if (S.bsmAssist && S.bsm[side]) { S.bsmFlash = 1.6; addEvent('Blind spot: lane change blocked', 'warn'); return false; }
      S.laneTo = target; S.lcActive = true; S.blink = dir; S.blinkT = 0;
      return true;
    }
    function vehicleLayer(dt) {
      /* lateral motion */
      const home = S.laneTo * 3.5;
      let vyCmd = 0;
      if (S.lcActive) {
        vyCmd = Math.max(-2.2, Math.min(2.2, 1.5 * (home - S.ey)));
        if (S.bsmAssist && ((S.laneTo > S.laneIdx && S.bsm.r) || (S.laneTo < S.laneIdx && S.bsm.l)) && Math.abs(S.ey - S.laneIdx * 3.5) < 1.6) {
          S.laneTo = S.laneIdx; S.bsmFlash = 1.6; addEvent('Blind spot: steered you back', 'warn');
        }
        if (Math.abs(home - S.ey) < 0.06) { S.laneIdx = S.laneTo; S.lcActive = false; S.blinkT = 0.7; }
      } else if (S.lka.on) vyCmd = -Math.max(-1.2, Math.min(1.2, 1.6 * (S.ey - laneCentre(S.ey)))) + S.drift;
      else vyCmd = S.drift;
      S.evy += (vyCmd - S.evy) * (1 - Math.exp(-dt / 0.3));
      S.ey = Math.max(-4.9, Math.min(4.9, S.ey + S.evy * dt));
      if (!S.lcActive) { const li = Math.round(S.ey / 3.5); if (Math.abs(S.ey - li * 3.5) < 0.9) { S.laneIdx = Math.max(-1, Math.min(1, li)); S.laneTo = S.laneIdx; } }
      if (!S.lcActive && S.blink !== 0) { S.blinkT -= dt; if (S.blinkT <= 0) S.blink = 0; }

      stepTraffic(dt);
      const li = limitInfo(S.se); S.limitNext = li;
      if (li.v !== S.limit) { S.limit = li.v; addEvent('Speed limit ' + li.v, 'info'); }
      S.over = S.ve * 3.6 > S.limit + 4;

      /* lock onto the closest car in the path (this is the only car the ECU sees) */
      let best = null, bg = 1e9; S.hitCar = null;
      for (const c of S.traffic) {
        const dy = Math.abs(c.y - S.ey);
        const g2 = c.s - (S.se + EGO_LEN);
        if (dy < (c.w + EGO_W) / 2 && c.s < S.se + EGO_LEN && c.s + c.len > S.se) S.hitCar = c;
        if (dy < LANE_HALF && g2 > -1 && g2 < bg) { bg = g2; best = c; }
      }
      if (best) { S.sl = best.s; S.vl = best.v; S.X = best.y - S.ey; S.objType = best.type; S.cipv = best.id; }
      else { S.sl = S.se + EGO_LEN + 1000; S.vl = S.ve; S.X = 0; S.objType = null; S.cipv = null; }

      /* blind spot monitor: a car beside you or closing from behind in the next lane */
      let l = false, r = false; S.bsmIds = [];
      for (const c of S.traffic) {
        const dy = c.y - S.ey;
        if (Math.abs(dy) < 2.0 || Math.abs(dy) > 5.2 || c.works) continue;
        const inZone = c.s < S.se + EGO_LEN + 2 && c.s + c.len > S.se - 32 && (c.s + c.len > S.se || c.v > S.ve - 1.5);
        if (inZone) { if (dy < 0) l = true; else r = true; S.bsmIds.push(c.id); }
      }
      S.bsm.l = l; S.bsm.r = r;
      const am = S.traffic.find((c) => c.siren);                                   /* ambulance: how far behind, did it get through */
      if (am) {
        S.ambD = S.se - (am.s + am.len);
        if (S.ambD > 0 && S.ambD < 26 && Math.abs(am.y - S.ey) < 2.5) S.ambBlock += dt; else S.ambBlock = Math.max(0, S.ambBlock - dt * 0.5);
        if (S.ambBlock > 6 && !am.warned) { am.warned = true; addEvent('You are blocking the ambulance: move over', 'warn'); }
        if (!am.passed && am.s > S.se + 22) { am.passed = true; addEvent(am.warned ? 'Ambulance got through, finally' : 'Ambulance passed: well done', 'ok'); }
      } else S.ambD = null;
      if (S.bsmFlash > 0) S.bsmFlash = Math.max(0, S.bsmFlash - dt);

      /* lane departure warning: drifting over the line without a blinker */
      const off = S.ey - laneCentre(S.ey);
      const drifting = !S.lcActive && S.blink === 0 && Math.abs(off) > 0.7;
      S.ldw = drifting ? Math.min(1, (Math.abs(off) - 0.7) / 0.5 + 0.35) : 0; S.ldwSide = off < 0 ? -1 : 1;
      if (drifting && !S._ldwOn) addEvent('Lane departure warning', 'warn');
      S._ldwOn = drifting;
      if (S.acc.takeover && !S._toOn) addEvent('ACC: brake yourself!', 'warn');
      S._toOn = S.acc.takeover;
    }
    function setAcc(on) {
      if (on && S.ve < kmh(25)) { addEvent('ACC needs more than 25 km/h', 'info'); return false; }
      S.acc.on = on; if (on) { S.acc.vset = Math.max(kmh(30), Math.min(kmh(130), Math.round(S.ve * 3.6 / 5) * 5 / 3.6)); addEvent('ACC on at ' + Math.round(S.acc.vset * 3.6) + ' km/h', 'ok'); }
      else addEvent('ACC off', 'info');
      return true;
    }

    return { S, sense, advance, gap, inLane, laneChange, setAcc, addEvent, spawnEvent };
  }

  /* run a whole scenario closed-loop with the internal ECU (used by tests) */
  function runScenario(sc, opt, params, log) {
    const sim = createSim(sc, opt);
    const ecu = ecuInit();
    const enabled = !(opt && opt.aebOff);
    const dt = 0.02;
    let steps = 0;
    if (log) log.push({ reset: true, id: sc.id });
    while (!sim.S.done && steps < 5000) {
      const f = sim.sense();
      const inp = { enabled, ok: f.ok, tgt: f.tgt, d: f.d, vr: f.vr, ve: f.ve, dt };
      const out = ecuStep(ecu, inp, params || defaultParams());
      if (log) log.push({ inp, out });
      sim.advance(dt, out, enabled);
      steps++;
    }
    return sim.S;
  }

  const api = {
    MODE, MODE_NAME, defaultParams, ecuInit, ecuReset, ecuStep, stopDist,
    SCENARIOS, FREE_DRIVE, TRAFFIC_DRIVE, LANES, ROAD_HALF, limitInfo, createSim, runScenario, mulberry32, gauss, r2,
    EGO_LEN, RANGE, LANE_HALF, G_DRY, G_WET
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.ADAS = api;
})(typeof window !== 'undefined' ? window : globalThis);
