/* =====================================================================
 * dashboard.js - ADAS live dashboard
 *   Demo mode : runs the browser ECU + road simulation (core.js) and shows it.
 *   Live mode : listens to  adas/<id>/sensor  and  adas/<id>/cmd  over MQTT
 *               (the road simulator publishes sensor frames, your ESP32 answers).
 * ===================================================================== */
(function () {
  'use strict';
  const A = window.ADAS;
  const $ = (id) => document.getElementById(id);
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const root = document.documentElement;

  /* ------------------------------ settings --------------------------- */
  const WIN = 20;                    // seconds shown in the charts
  const TTC_MARKS = [2.7];           // reference lines on the TTC chart (add 4.0 if your ECU warns at 4 s)
  const BROKERS = {
    hivemq: { host: 'broker.hivemq.com', wss: 'wss://broker.hivemq.com:8884/mqtt' },
    emqx: { host: 'broker.emqx.io', wss: 'wss://broker.emqx.io:8084/mqtt' }
  };
  const C = { you: '#3987e5', ecu: '#d95926', world: '#aab6c6', grid: '#1b2430', txt: '#6f7e93' };

  const STATES = {
    '-1': { n: 'Standby', c: '#5b6b82', s: 'Press Start to begin' },
    '-2': { n: 'ECU silent', c: '#e0b84a', s: 'Frames arrive but nothing answers' },
    0: { n: 'AEB off', c: '#8a96a8', s: 'Driver switched the system off' },
    1: { n: 'Ready', c: '#3ddc97', s: 'No threat ahead' },
    2: { n: 'Warning', c: '#ffbf3c', s: '' },
    3: { n: 'Braking', c: '#ff7a45', s: '' },
    4: { n: 'Full braking', c: '#ff4157', s: '' },
    5: { n: 'Holding', c: '#ff9d5c', s: 'Threat gone, holding the brake' },
    6: { n: 'Radar fault', c: '#a78bfa', s: 'Radar signal lost, no braking' }
  };
  const stateOf = (m) => STATES[String(m)] || STATES['-1'];

  /* ------------------------------- state ----------------------------- */
  const S = {
    paused: false, perf: { road: 0, scope: 0, charts: 0, dom: 0 }, trail: [], sweep: 0, leadBrakeUntil: 0, prevVo: null, mode: -1, hist: [], run: null, hover: null,
    tgt: { ve: 0, d: null, vr: 0, vo: null, ttc: null, req: 0, dec: 0, tgt: false, x: 0, obj: 'car', ok: true, mode: -1 },
    disp: { ve: 0, d: 0, close: 0, vo: 0, req: 0, dec: 0, urg: 0, ttc: 0 },
    frames: [], pulse: 0, ecuMs: null, scnName: '', bannerT: 0, dm: -1, tickAt: 0
  };

  /* --------------------------- static SVG bits ----------------------- */
  const ticks = $('ticks'), tickEls = [];
  for (let i = 0; i < 60; i++) {
    const a = (i / 60) * Math.PI * 2 - Math.PI / 2, long = i % 5 === 0;
    const r0 = long ? 132 : 135, r1 = 142;
    const l = document.createElementNS('http://www.w3.org/2000/svg', 'line');
    l.setAttribute('x1', 150 + r0 * Math.cos(a)); l.setAttribute('y1', 150 + r0 * Math.sin(a));
    l.setAttribute('x2', 150 + r1 * Math.cos(a)); l.setAttribute('y2', 150 + r1 * Math.sin(a));
    l.setAttribute('stroke', '#1b2430'); l.setAttribute('stroke-width', long ? 2.5 : 1.5); l.setAttribute('stroke-linecap', 'round');
    ticks.appendChild(l); tickEls.push(l);
  }
  const ARC_LEN = 2 * Math.PI * 118;

  const pol = (r, deg) => { const a = deg * Math.PI / 180; return [150 + r * Math.cos(a), 150 + r * Math.sin(a)]; };
  const arcPath = (r, a0, a1) => {
    const p0 = pol(r, a0), p1 = pol(r, a1);
    return 'M' + p0[0].toFixed(2) + ' ' + p0[1].toFixed(2) + 'A' + r + ' ' + r + ' 0 ' + ((a1 - a0) > 180 ? 1 : 0) + ' 1 ' + p1[0].toFixed(2) + ' ' + p1[1].toFixed(2);
  };
  $('dialTrack').setAttribute('d', arcPath(118, 150, 390));
  $('rpmTrack').setAttribute('d', arcPath(131, 150, 390));
  $('rpmRed').setAttribute('d', arcPath(131, 150 + 240 * 5.8 / 7, 390));
  const dt = $('dialTicks');
  for (let v = 0; v <= 120; v += 10) {
    const ang = 150 + 240 * v / 120, long = v % 20 === 0;
    const p0 = pol(long ? 96 : 100, ang), p1 = pol(106, ang);
    const l = document.createElementNS('http://www.w3.org/2000/svg', 'line');
    l.setAttribute('x1', p0[0]); l.setAttribute('y1', p0[1]); l.setAttribute('x2', p1[0]); l.setAttribute('y2', p1[1]);
    l.setAttribute('stroke', long ? '#6f7e93' : '#2a3342'); l.setAttribute('stroke-width', long ? 2.5 : 1.5);
    dt.appendChild(l);
    if (long) {
      const tp = pol(80, ang), t = document.createElementNS('http://www.w3.org/2000/svg', 'text');
      t.setAttribute('x', tp[0]); t.setAttribute('y', tp[1] + 4); t.setAttribute('text-anchor', 'middle');
      t.setAttribute('font-size', 12); t.setAttribute('fill', '#6f7e93'); t.textContent = v;
      dt.appendChild(t);
    }
  }

  /* ------------------------------- runs ------------------------------ */
  function newRun(name) {
    S.hist.length = 0;
    S.run = { name, t: 0, minGap: null, peak: 0, warnT: null, brakeT: null, n: 0 };
    S.trail.length = 0; S.prevVo = null; S.leadBrakeUntil = 0;
    S.mode = -1; S.scnName = name; S.frames.length = 0;
    S.tgt = { ve: 0, d: null, vr: 0, vo: null, ttc: null, req: 0, dec: 0, tgt: false, x: 0, obj: 'car', ok: true, mode: -1 };
    $('log').innerHTML = '<li class="empty">State changes appear here as the ECU makes decisions.</li>';
    hideBanner();
  }

  function addLog(from, to, s) {
    const log = $('log');
    const e = log.querySelector('.empty'); if (e) e.remove();
    const st = stateOf(to), li = document.createElement('li');
    const bits = [];
    if (from !== -1) bits.push('from ' + stateOf(from).n.toLowerCase());
    else bits.push('run started');
    if (s.d !== null) bits.push('gap ' + s.d.toFixed(1) + ' m');
    if (s.ttc !== null) bits.push('TTC ' + s.ttc.toFixed(1) + ' s');
    li.innerHTML = '<i style="background:' + st.c + ';color:' + st.c + '"></i><div><b style="color:' + st.c + '">' + st.n +
      '</b><small>' + bits.join(', ') + '</small></div><time>t = ' + s.t.toFixed(2) + ' s</time>';
    log.insertBefore(li, log.firstChild);
    while (log.children.length > 40) log.removeChild(log.lastChild);
  }

  function ingest(s) {
    const r = S.run;
    S.hist.push(s); if (S.hist.length > 3000) S.hist.shift();
    r.t = s.t; r.n++;
    if (s.d !== null && (r.minGap === null || s.d < r.minGap)) r.minGap = s.d;
    if (s.dec > r.peak) r.peak = s.dec;
    if (r.warnT === null && (s.mode === 2 || s.mode === 3 || s.mode === 4)) r.warnT = s.t;
    if (r.brakeT === null && (s.mode === 3 || s.mode === 4)) r.brakeT = s.t;
    S.tgt = { ve: s.ve, d: s.d, vr: s.vr, vo: s.vo, ttc: s.ttc, req: s.req, dec: s.dec, tgt: s.d !== null, x: s.x || 0, obj: s.obj || 'car', ok: s.ok !== false, mode: s.mode };
    S.frames.push(performance.now()); if (S.frames.length > 80) S.frames.shift();
    S.pulse = performance.now();
    if (s.d !== null) { S.trail.push({ d: s.d, x: s.x || 0 }); if (S.trail.length > 60) S.trail.shift(); }
    if (s.vo !== null && S.prevVo !== null && (S.prevVo - s.vo) / 0.05 > 2) S.leadBrakeUntil = performance.now() + 350;
    S.prevVo = s.vo;
    if (s.mode !== S.mode) { if (s.mode >= 0) addLog(S.mode, s.mode, s); S.mode = s.mode; }
  }

  /* ------------------------------ banner ----------------------------- */
  function showBanner(title, sub, bad) {
    $('banTitle').textContent = title; $('banSub').textContent = sub;
    const b = $('banner'); b.classList.toggle('bad', !!bad); b.classList.add('show');
  }
  function hideBanner() { $('banner').classList.remove('show'); }

  /* ------------------------------ the simulator ---------------------- */
  // The page is the whole system: world + radar (core.js), the driver's pedals, and the ECU,
  // which is either the browser copy of the C logic or your ESP32 in Wokwi, reached over MQTT.
  const SCN = A.SCENARIOS.concat([A.FREE_DRIVE, A.TRAFFIC_DRIVE]);
  const worldNow = () => (E.sim && E.sim.S.sc.traffic ? E.sim.S : null);      // the vehicle layer (traffic, lanes) exists only in the traffic scenario
  const E = {
    phase: 'idle',                    // idle | run | done
    scIdx: 0, auto: true,             // auto = play the scenarios one after another
    ecu: 'browser',                   // browser | wokwi
    driver: 'auto',                   // auto = distracted driver, you = pedals
    aeb: true, wet: false, noise: true, view: 'chase',
    sim: null, ecuState: null, params: A.defaultParams(),
    acc: 0, sacc: 0, hold: 0, seed: 3, ts: 1,
    tsMode: 'real', tsAuto: 1, count: 14, weather: 'clear',
    thr: 0, brk: 0, keys: { up: false, down: false, btn: false, drift: false }, driftDir: 1, evSeen: 0,
    client: null, connected: false, pending: null, n: 0, simId: 'ajay4821', broker: 'hivemq', connectAt: 0, lastErr: ''
  };
  const topic = (k) => 'adas/' + E.simId + '/' + k;

  const sel = $('scnSel');
  sel.innerHTML = '<option value="-1">Play all scenarios, one after another</option>' +
    SCN.map((sc, i) => '<option value="' + i + '">' + sc.name + '</option>').join('');

  function syncPedalUi() {
    const thr = $('thr');
    if (document.activeElement !== thr) thr.value = Math.round(E.thr * 100);
    thr.style.setProperty('--p', Math.round(E.thr * 100) + '%');
    $('thrVal').textContent = Math.round(E.thr * 100) + ' %';
    $('brkBar').style.width = Math.round(E.brk * 100) + '%';
  }

  function holdThrottle() {          // the pedal position that just keeps the current speed
    const v = E.sim ? E.sim.S.ve : 0;
    E.thr = v < 0.5 ? 0 : clamp((0.15 + 0.0009 * v * v) / 3.2, 0, 1);
    E.brk = 0; syncPedalUi();
  }

  function applyWorld(s2) {
    s2.drv.auto = E.driver === 'auto'; s2.drv.thr = E.thr; s2.drv.brk = E.brk;
    s2.wet = E.wet; s2.noise = E.noise;
    s2.drift = E.keys.drift ? 0.6 * (E.driftDir || 1) : 0;
  }

  function buildSim() {
    const sc = SCN[E.scIdx];
    E.sim = A.createSim(sc, { wet: E.wet, noise: E.noise, seed: E.seed, count: E.count });
    E.ecuState = A.ecuInit();
    E.acc = 0; E.sacc = 0; E.pending = null; E.n = 0; E.sent = new Map(); E.cmd = null; E.cmdAt = 0; E.lastRx = 0; E.lastRxN = 0; E.firstSendAt = 0; E.sinceSent = 0.05; E.silentFor = 0;
    if (E.driver === 'you') holdThrottle(); else { E.thr = 0; E.brk = 0; syncPedalUi(); }
    applyWorld(E.sim.S);
    $('scnDesc').textContent = sc.desc;
    document.body.classList.toggle('traffic', !!sc.traffic); $('assist').classList.toggle('hide', !sc.traffic);
    E.evSeen = 0; E.sim.S.bsmAssist = $('tBsm').classList.contains('on'); E.sim.S.lka.on = $('tLka').classList.contains('on');
    sel.value = E.auto ? '-1' : String(E.scIdx);
  }

  function idleSample() {            // show the starting situation before Start is pressed
    const s2 = E.sim.S, g = E.sim.gap(), has = E.sim.inLane() && g > 0 && g <= A.RANGE;
    S.tgt = { ve: s2.ve, d: has ? g : null, vr: has ? s2.ve - s2.vl : 0, vo: has ? s2.vl : null, ttc: null, req: 0, dec: 0, tgt: has, x: s2.X, obj: s2.objType || s2.sc.obj, ok: true, mode: -1 };
    S.disp.ve = s2.ve; S.disp.d = has ? g : 0; S.disp.close = S.tgt.vr; S.disp.vo = s2.vl; S.disp.req = 0; S.disp.dec = 0; S.disp.urg = 0;
  }

  function resetRun() {
    E.phase = 'idle'; FX.parts.length = 0; FX.shake = 0; FX.flash = 0; FX.shield = 0; FX.impact = false; FX.hadTgt = false;
    newRun(SCN[E.scIdx].name); buildSim(); idleSample();
    $('bStart').innerHTML = '&#9654; Start';
  }

  function startRun() {
    bootT0 = performance.now() + 100;
    if (E.ecu === 'wokwi' && !(E.client && E.connected)) wokConnect();
    E.seed = (E.seed * 1103515245 + 12345) & 0x7fffffff;          // a new noise realisation each run
    FX.parts.length = 0; FX.shake = 0; FX.flash = 0; FX.shield = 0; FX.impact = false; FX.hadTgt = false;
    newRun(SCN[E.scIdx].name); buildSim();
    S.tripReset = true; sfxStart(); E.phase = 'run'; S.paused = false; $('bPause').textContent = 'Pause';
    $('bStart').innerHTML = '&#8635; Restart';
    const sc0 = SCN[E.scIdx], intro = $('intro');
    $('introT').textContent = sc0.name; $('introD').textContent = sc0.desc;
    intro.classList.remove('go'); void intro.offsetWidth; intro.classList.add('go');
  }

  function finishRun() {
    const s2 = E.sim.S, r = s2.result;
    E.phase = 'done'; E.hold = 3.4; E.pending = null; if (E.sent) E.sent.clear();
    if (r.outcome === 'COLLISION') { showBanner('Collision', 'Impact at ' + r.impact.toFixed(0) + ' km/h', true); FX.impact = true; sfxCrash(); }
    else if (r.outcome === 'AVOIDED') {
      showBanner('Collision avoided', 'Closest approach ' + Math.max(0, r.minGap === null ? 0 : r.minGap).toFixed(1) + ' m' + (r.firstBrakeT !== null ? ', braking started at ' + r.firstBrakeT.toFixed(1) + ' s' : ''));
      if (r.firstBrakeT !== null) FX.shield = 1;
    } else showBanner('No braking needed', 'The ECU stayed in control without intervening');
    $('bStart').innerHTML = '&#8635; Run again';
  }

  /* one stored sample per 50 ms of simulated time */
  function sample(s2, f, out) {
    ingest({
      t: s2.t, ve: s2.ve, vo: f.tgt ? s2.vl : null, d: f.tgt ? f.d : null, vr: f.tgt ? f.vr : 0,
      ttc: out.ttc > 0 ? out.ttc : null, req: out.brake || 0, dec: Math.max(0, -s2.ae), mode: out.mode,
      x: s2.X, obj: s2.objType || s2.sc.obj, ok: f.ok
    });
  }

  function updatePedals(dtS) {
    if (E.driver === 'you') {
      if (E.keys.up) E.thr = clamp(E.thr + 6 * dtS, 0, 1); else if (E.keys.upWas) { E.thr = clamp(E.thr - 4 * dtS, 0, 1); if (E.thr === 0) E.keys.upWas = false; }   // the pedal springs back when you let go
      if (E.keys.down || E.keys.btn) E.brk = clamp(E.brk + 12 * dtS, 0, 1); else E.brk = clamp(E.brk - 14 * dtS, 0, 1);
    } else E.brk = 0;
    syncPedalUi();
  }

  function engineTick(dtS, now) {
    updatePedals(dtS);
    if (E.sim && E.phase === 'idle') applyWorld(E.sim.S);
    if (E.phase === 'done') {
      if (E.auto && !S.paused) { E.hold -= dtS; if (E.hold <= 0) { E.scIdx = (E.scIdx + 1) % A.SCENARIOS.length; startRun(); } }
      return;
    }
    if (E.phase !== 'run' || S.paused) return;
    const s2 = E.sim.S;
    if (E.ecu === 'browser') {
      E.acc = Math.min(E.acc + dtS * E.ts, 0.25 * E.ts);
      while (E.acc >= 0.02 && !s2.done) {
        applyWorld(s2);
        const f = E.sim.sense();
        const out = A.ecuStep(E.ecuState, { enabled: E.aeb, ok: f.ok, tgt: f.tgt, d: f.d, vr: f.vr, ve: f.ve, dt: 0.02 }, E.params);
        E.sim.advance(0.02, out, E.aeb);
        E.acc -= 0.02; E.sacc += 0.02;
        if (E.sacc >= 0.05 - 1e-9) { E.sacc = 0; sample(s2, f, out); }
      }
      if (s2.done) finishRun();
    } else wokStep(now, dtS);
  }

  /* ---- ESP32 in Wokwi, real time: the car is simulated at 50 Hz on the wall clock, a radar frame goes out every
   *      50 ms of simulated time, and the newest brake command that comes back is applied (like a CAN message).
   *      A command older than 0.5 s is ignored, which is what a real ECU watchdog does. ---- */
  const NO_CMD = { mode: 1, brake: 0, ttc: -1, d: 0, vr: 0, fcw: false };
  function wokStep(now, dtS) {
    if (!(E.client && E.connected)) { E.acc = 0; return; }
    const s2 = E.sim.S;
    let ts = E.ts;
    if (E.tsMode === 'auto' && S.ecuMs !== null) {          // slow the simulation only as much as the network delay needs
      const target = clamp(0.07 / (S.ecuMs / 1000), 0.3, 1);
      E.tsAuto += (target - E.tsAuto) * Math.min(1, dtS * 1.5); ts = E.ts * E.tsAuto;
    } else E.tsAuto = 1;
    E.acc = Math.min(E.acc + dtS * ts, 0.25 * E.ts);
    for (const [k, t0] of E.sent) if (now - t0 > 700) E.sent.delete(k);          // lost frames are forgotten
    while (E.acc >= 0.02 && !s2.done) {
      applyWorld(s2);
      const f = E.sim.sense();
      const fresh = E.cmd && now - E.cmdAt < 500;
      const out = fresh ? E.cmd : NO_CMD;
      E.sim.advance(0.02, out, E.aeb);
      E.acc -= 0.02; E.sacc += 0.02;
      if (E.sacc >= 0.05 - 1e-9) {
        E.sacc = 0; E.sinceSent += 0.05;
        if (E.sent.size < 5) {                                                   // never queue more than 5 frames
          E.n += 1;
          if (!E.firstSendAt) E.firstSendAt = now;
          const frame = { n: E.n, rst: E.n === 1 ? 1 : 0, dt: +E.sinceSent.toFixed(3), en: E.aeb ? 1 : 0, ok: f.ok ? 1 : 0, tgt: f.tgt ? 1 : 0, d: f.d, vr: f.vr, ve: f.ve };
          E.sinceSent = 0; E.sent.set(E.n, now);
          E.client.publish(topic('sensor'), JSON.stringify(frame));
        }
        sample(s2, f, out);
      }
    }
    E.silentFor = E.firstSendAt ? now - Math.max(E.lastRx || 0, E.firstSendAt) : 0;
    if (s2.done) finishRun();
  }

  function wokReply(j, now) {
    if (E.phase !== 'run' || !E.sent.has(j.n) && !(j.n > (E.lastRxN || 0))) return;
    const t0 = E.sent.get(j.n);
    if (t0 !== undefined) { const ms = now - t0; S.ecuMs = S.ecuMs === null ? ms : S.ecuMs * 0.8 + ms * 0.2; }
    for (const k of [...E.sent.keys()]) if (k <= j.n) E.sent.delete(k);
    if (j.n < (E.lastRxN || 0)) return;                                          // an old reply that arrived late
    E.lastRxN = j.n; E.lastRx = now; E.cmdAt = now;
    E.cmd = { mode: j.m, brake: j.b || 0, ttc: j.ttc, d: j.d, vr: j.vr, fcw: !!j.f };
  }

  function wokConnect() {
    wokClose();
    if (!window.mqtt) return;
    E.connectAt = performance.now(); E.lastErr = '';
    const c = window.mqtt.connect(BROKERS[E.broker].wss, { clientId: 'adas-dash-' + Math.random().toString(16).slice(2, 10), reconnectPeriod: 2000, connectTimeout: 8000 });
    E.client = c;
    c.on('connect', () => { E.connected = true; c.subscribe(topic('cmd')); });
    c.on('close', () => { E.connected = false; });
    c.on('error', (err) => { E.lastErr = (err && err.message) || 'error'; });
    c.on('message', (t, m) => { let j; try { j = JSON.parse(m.toString()); } catch (e) { return; } wokReply(j, performance.now()); });
  }
  function wokClose() { if (E.client) { try { E.client.end(true); } catch (e) { /* ignore */ } } E.client = null; E.connected = false; E.pending = null; }

  /* ------------------------------ UI wiring -------------------------- */
  function setSeg(id, attr, val) { [...$(id).children].forEach((b) => b.classList.toggle('on', b.dataset[attr] === String(val))); }

  function setEcu(src) {
    E.ecu = src; setSeg('ecuSeg', 'ecu', src);
    $('idField').classList.toggle('hide', src !== 'wokwi');
    if (src === 'wokwi') { E.simId = $('simId').value.trim() || 'ajay4821'; updateTopics(); wokConnect(); }
    else wokClose();
    resetRun();
  }
  function setDriver(d) {
    E.driver = d; setSeg('drvSeg', 'd', d);
    $('pedals').classList.toggle('off', d === 'auto');
    $('pedalsNote').classList.toggle('hide', d !== 'auto');
    if (E.sim) { if (d === 'you') holdThrottle(); else { E.thr = 0; E.brk = 0; syncPedalUi(); } }
  }
  function updateTopics() { $('topicTxt').textContent = 'adas/' + E.simId + '/sensor'; }
  function toggle(key, id) { E[key] = !E[key]; $(id).classList.toggle('on', E[key]); }
  function injectFault() { if (E.sim && E.phase === 'run') E.sim.S.manualFault = 1.5; }
  function togglePause() { S.paused = !S.paused; $('bPause').textContent = S.paused ? 'Resume' : 'Pause'; }

  sel.onchange = () => {
    sel.blur();                       // so Space starts the run instead of reopening the list
    const v = +sel.value;
    if (v < 0) { E.auto = true; E.scIdx = 0; setDriver('auto'); startRun(); }
    else { E.auto = false; E.scIdx = v; setDriver(SCN[v].id === 'drive' || SCN[v].id === 'traffic' ? 'you' : E.driver); resetRun(); }
  };
  $('ecuSeg').onclick = (e) => { const s = e.target.dataset.ecu; if (s && s !== E.ecu) setEcu(s); };
  $('drvSeg').onclick = (e) => { const d = e.target.dataset.d; if (d && d !== E.driver) { E.auto = false; setDriver(d); resetRun(); } };
  $('viewSeg').onclick = (e) => { const v = e.target.dataset.v; if (v) { E.view = v; setSeg('viewSeg', 'v', v); FX.parts.length = 0; } };
  $('bStart').onclick = startRun;
  $('bReset').onclick = () => { E.auto = false; resetRun(); };
  $('bPause').onclick = togglePause;
  $('tAeb').onclick = () => toggle('aeb', 'tAeb');
  $('tWet').onclick = () => toggle('wet', 'tWet');
  function setWeather(wx) {                                            // rain, storm and snow also make the road slippery
    if (!['clear', 'rain', 'fog', 'storm', 'snow'].includes(wx)) wx = 'clear';
    E.weather = wx; $('wxSel').value = wx;
    const wet = wx === 'rain' || wx === 'storm' || wx === 'snow';
    if (E.wet !== wet) toggle('wet', 'tWet');
    FX.nextBolt = performance.now() + 2500;
  }
  $('wxSel').onchange = () => { setWeather($('wxSel').value); $('wxSel').blur(); };
  $('tNoise').onclick = () => toggle('noise', 'tNoise');
  $('bFault').onclick = injectFault;
  $('themes').onclick = (e) => { const t = e.target.dataset.th; if (t) { setTheme(t); sfxChime(true); } };
  /* lane, cruise and blind-spot controls (traffic scenario) */
  const live = () => E.sim && E.sim.S.sc.traffic && E.phase === 'run';
  const GAPS = [1.0, 1.6, 2.4];
  function laneGo(d) { if (live()) E.sim.laneChange(d); }
  function accToggle() { if (live()) E.sim.setAcc(!E.sim.S.acc.on); }
  function accSet(dv) { if (!E.sim || !E.sim.S.sc.traffic) return; const a = E.sim.S.acc; a.vset = clamp(Math.round((a.vset * 3.6 + dv) / 5) * 5 / 3.6, 30 / 3.6, 130 / 3.6); }
  function gapCycle() { if (!E.sim) return; const a = E.sim.S.acc; a.tgap = GAPS[(GAPS.indexOf(a.tgap) + 1) % 3]; }
  function lkaToggle() { if (!E.sim) return; const on = !E.sim.S.lka.on; E.sim.S.lka.on = on; $('tLka').classList.toggle('on', on); if (live()) E.sim.addEvent(on ? 'Lane keeping on' : 'Lane keeping off', on ? 'ok' : 'info'); }
  function bsmToggle() { if (!E.sim) return; const on = !E.sim.S.bsmAssist; E.sim.S.bsmAssist = on; $('tBsm').classList.toggle('on', on); if (live()) E.sim.addEvent(on ? 'Blind-spot assist on' : 'Blind-spot assist off', on ? 'ok' : 'info'); }
  function roadEvent(kind) {                                           // trigger a broken-down car, roadworks or an ambulance in the traffic scenario
    if (!SCN[E.scIdx].traffic) { const sel2 = $('scnSel'); sel2.value = String(SCN.findIndex((c) => c.traffic)); sel2.dispatchEvent(new Event('change')); }
    const go = () => { if (E.sim && E.phase === 'run' && E.sim.spawnEvent) E.sim.spawnEvent(kind); };
    if (E.phase !== 'run') { startRun(); setTimeout(go, 1500); } else go();
  }
  $('evStall').onclick = () => roadEvent('stalled'); $('evWorks').onclick = () => roadEvent('works'); $('evAmb').onclick = () => roadEvent('ambulance');
  function driftSet(on) { if (on && !E.keys.drift) E.driftDir = Math.random() < 0.5 ? -1 : 1; E.keys.drift = on; $('bDrift').classList.toggle('hold', on); }
  $('bLeft').onclick = () => laneGo(-1); $('bRight').onclick = () => laneGo(1);
  $('tAcc').onclick = accToggle; $('bSetDn').onclick = () => accSet(-5); $('bSetUp').onclick = () => accSet(5); $('bGap').onclick = gapCycle;
  $('tLka').onclick = lkaToggle; $('tBsm').onclick = bsmToggle;
  const bd = $('bDrift');
  bd.addEventListener('pointerdown', (e) => { driftSet(true); try { bd.setPointerCapture(e.pointerId); } catch (x) { /* ignore */ } });
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach((ev) => bd.addEventListener(ev, () => driftSet(false)));
  $('denSel').onchange = () => { E.count = +$('denSel').value; if (E.phase !== 'run') { buildSim(); } else { startRun(); } };
  $('tsSel').onchange = () => { E.tsMode = $('tsSel').value; E.tsAuto = 1; };
  $('brokerSel').onchange = () => { E.broker = $('brokerSel').value; updateTopics(); if (E.ecu === 'wokwi') { wokConnect(); resetRun(); } };
  $('simId').onchange = () => { E.simId = $('simId').value.trim() || 'ajay4821'; updateTopics(); if (E.ecu === 'wokwi') { wokConnect(); resetRun(); } };
  $('thr').oninput = () => { E.thr = +$('thr').value / 100; E.keys.upWas = false; syncPedalUi(); };
  $('thr').onchange = () => $('thr').blur();
  $('bLift').onclick = () => { E.thr = 0; E.keys.upWas = false; syncPedalUi(); };
  const brkBtn = $('brkBtn');
  brkBtn.addEventListener('pointerdown', (e) => { E.keys.btn = true; try { brkBtn.setPointerCapture(e.pointerId); } catch (x) { /* ignore */ } });
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach((ev) => brkBtn.addEventListener(ev, () => { E.keys.btn = false; }));

  // after a mouse click the button gives up focus, so Space and the arrow keys keep driving the car
  document.addEventListener('click', (e) => { const b = e.target.closest && e.target.closest('button'); if (b && e.detail > 0) b.blur(); });
  window.addEventListener('keydown', (e) => {
    const tag = e.target.tagName;
    if (tag === 'INPUT' && e.target.type === 'text') return;
    if (tag === 'SELECT') return;
    const k = e.key;
    if (k === 'ArrowUp') { E.keys.up = true; E.keys.upWas = true; e.preventDefault(); }
    else if (k === 'ArrowDown') { E.keys.down = true; e.preventDefault(); }
    else if (k === ' ') { if (tag === 'BUTTON') return; e.preventDefault(); startRun(); }
    else if (k === 'p' || k === 'P') togglePause();
    else if (k === 'r' || k === 'R') { E.auto = false; resetRun(); }
    else if (k === 'a' || k === 'A') toggle('aeb', 'tAeb');
    else if (k === 'w' || k === 'W') toggle('wet', 'tWet');
    else if (k === '1') roadEvent('stalled'); else if (k === '2') roadEvent('works'); else if (k === '3') roadEvent('ambulance');
    else if (k === 'x' || k === 'X') setWeather(['clear', 'rain', 'fog', 'storm', 'snow'][(['clear', 'rain', 'fog', 'storm', 'snow'].indexOf(E.weather) + 1) % 5]);
    else if (k === 'v' || k === 'V') { const o = ['chase', 'cab', 'top'], v = o[(o.indexOf(E.view) + 1) % 3]; E.view = v; setSeg('viewSeg', 'v', v); FX.parts.length = 0; }
    else if (k === 'm' || k === 'M') setSound(!AU.on);
    else if (k === 'n' || k === 'N') toggle('noise', 'tNoise');
    else if (k === 'f' || k === 'F') injectFault();
    else if (k === 'ArrowLeft') { laneGo(-1); e.preventDefault(); }
    else if (k === 'ArrowRight') { laneGo(1); e.preventDefault(); }
    else if (k === 'c' || k === 'C') accToggle();
    else if (k === '[') accSet(-5);
    else if (k === ']') accSet(5);
    else if (k === 't' || k === 'T') gapCycle();
    else if (k === 'l' || k === 'L') lkaToggle();
    else if (k === 'b' || k === 'B') bsmToggle();
    else if ((k === 'd' || k === 'D') && !e.repeat) driftSet(true);
  });
  window.addEventListener('keyup', (e) => { if (e.key === 'd' || e.key === 'D') driftSet(false); });
  window.addEventListener('keyup', (e) => { if (e.key === 'ArrowUp') E.keys.up = false; if (e.key === 'ArrowDown') E.keys.down = false; });
  window.addEventListener('blur', () => { E.keys.up = false; E.keys.down = false; E.keys.btn = false; });

  function setChip(kind, text) { $('chip').className = 'chip ' + kind; $('chipTxt').textContent = text; }

  /* what the dashboard shows as the current state */
  function displayMode() {
    if (E.phase === 'idle') return -1;
    if (E.ecu === 'wokwi' && E.phase === 'run' && E.silentFor > 1500) return -2;
    return S.mode;
  }

  /* ------------------------------ road canvas ------------------------ */
  const rc = $('road'), rx = rc.getContext('2d');
  let RW = 0, RH = 0, scroll = 0;

  const Q = { lite: /[?&]lite=1/.test(location.search), ema: 16, bad: 0 };   // lite = lower resolution and fewer redraws, switched on by itself on a slow computer
  function layout() {
    document.documentElement.classList.toggle('lite', !!Q.lite);
    const dpr = Q.lite ? 1 : Math.min(window.devicePixelRatio || 1, 1.5);
    const r = rc.parentElement.getBoundingClientRect();
    RW = r.width; RH = r.height;
    rc.width = RW * dpr; rc.height = RH * dpr; rx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const sr = scv.getBoundingClientRect();
    SW = sr.width; SH = sr.height; scv.width = SW * dpr; scv.height = SH * dpr; sg.setTransform(dpr, 0, 0, dpr, 0, 0);
    CH.forEach((c) => {
      const cv = c.cv, w = cv.clientWidth, h = cv.clientHeight;
      cv.width = w * dpr; cv.height = h * dpr; c.w = w; c.h = h; c.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    });
  }

  function rr(c, x, y, w, h, r) {
    r = Math.min(r, w / 2, h / 2);
    c.beginPath(); c.moveTo(x + r, y); c.arcTo(x + w, y, x + w, y + h, r); c.arcTo(x + w, y + h, x, y + h, r);
    c.arcTo(x, y + h, x, y, r); c.arcTo(x, y, x + w, y, r); c.closePath();
  }

  function drawRoad(dtS, now, dm) {
    const w = RW, h = RH, st = stateOf(dm), T = S.tgt;
    rx.clearRect(0, 0, w, h);
    rx.fillStyle = TH.topBg; rx.fillRect(0, 0, w, h);
    const roadW = Math.min(w * 0.82, 400), laneW = roadW / 3, cx = w / 2, x0 = cx - roadW / 2, W = worldNow();
    const ecx = cx + (W ? S.disp.ey : 0) * (laneW / 3.5);          // your car slides across the lanes
    rx.fillStyle = TH.topRoad; rx.fillRect(x0, 0, roadW, h);
    rx.fillStyle = '#2a3342'; rx.fillRect(x0 - 3, 0, 3, h); rx.fillRect(x0 + roadW, 0, 3, h);

    scroll += S.disp.ve * dtS * 8;
    const period = 84, dash = 42;
    rx.fillStyle = 'rgba(234,240,247,.5)';
    for (let k = -1; k <= 1; k += 2) {
      const lx = cx + k * laneW / 2 - 1.5;
      for (let y = (scroll % period) - period; y < h; y += period) rx.fillRect(lx, y, 3, dash);
    }
    const fade = rx.createLinearGradient(0, 0, 0, 160);
    fade.addColorStop(0, TH.topBg); fade.addColorStop(1, 'rgba(0,0,0,0)');
    rx.fillStyle = fade; rx.fillRect(0, 0, w, 160);

    const carW = laneW * 0.54, carH = carW * 2.15;
    const egoY = h - carH / 2 - 46, frontY = egoY - carH / 2;
    const maxPx = frontY - 70 - carH;
    const dm2 = (d) => Math.sqrt(clamp(d, 0, 100) / 100) * maxPx;

    // range marks
    rx.font = '12px Barlow, system-ui, sans-serif'; rx.textAlign = 'left'; rx.fillStyle = '#4b5a6e';
    [10, 25, 50, 100].forEach((d) => {
      const y = frontY - dm2(d);
      rx.fillRect(x0 + roadW + 6, y, 10, 1.5);
      rx.fillText(d + ' m', x0 + roadW + 20, y + 4);
    });

    // radar beam
    const radarOn = dm !== 6 && dm !== -2;
    if (radarOn) {
      const reach = frontY - 24, half = 17 * Math.PI / 180, top = -Math.PI / 2;
      const g = rx.createRadialGradient(ecx, frontY, 10, ecx, frontY, reach);
      g.addColorStop(0, 'rgba(57,135,229,.22)'); g.addColorStop(1, 'rgba(57,135,229,0)');
      rx.fillStyle = g; rx.beginPath(); rx.moveTo(ecx, frontY); rx.arc(ecx, frontY, reach, top - half, top + half); rx.closePath(); rx.fill();
      for (let i = 0; i < 3; i++) {
        const p = ((now / 1500) + i / 3) % 1;
        rx.strokeStyle = 'rgba(111,183,255,' + (0.38 * (1 - p)).toFixed(3) + ')'; rx.lineWidth = 2;
        rx.beginPath(); rx.arc(ecx, frontY, p * reach, top - half, top + half); rx.stroke();
      }
      const a = top + Math.sin(now / 420) * half * 0.9;
      rx.strokeStyle = 'rgba(111,183,255,.35)'; rx.lineWidth = 1.5;
      rx.beginPath(); rx.moveTo(ecx, frontY); rx.lineTo(ecx + Math.cos(a) * reach, frontY + Math.sin(a) * reach); rx.stroke();
    } else if (dm === 6 || dm === -2) {
      rx.fillStyle = 'rgba(167,139,250,.07)'; rx.fillRect(x0, 0, roadW, frontY);
      rx.fillStyle = st.c; rx.font = '700 22px "Barlow Condensed", system-ui'; rx.textAlign = 'center';
      rx.fillText(dm === 6 ? 'No radar signal' : 'Waiting for the ECU', ecx, frontY * 0.5);
    }

    // the rest of the traffic
    if (W) {
      for (const c of W.traffic) {
        const gp = c.s - (W.se + A.EGO_LEN);
        if (gp > 100 || gp < -3 - (h - frontY) / (carH / A.EGO_LEN)) continue;
        if (radarOn && T.tgt && T.d !== null && c.id === W.cipv) continue;
        const px2 = cx + c.y * (laneW / 3.5), tw2 = carW * c.w / 1.85, th2 = carH * c.len / A.EGO_LEN;
        const rearY2 = gp > 0 ? frontY - dm2(gp) : frontY - gp * (carH / A.EGO_LEN), hu = HUES[c.hue % HUES.length];
        const gq = rx.createLinearGradient(px2 - tw2 / 2, 0, px2 + tw2 / 2, 0); gq.addColorStop(0, hu[0]); gq.addColorStop(0.5, hu[1]); gq.addColorStop(1, hu[0]);
        rx.fillStyle = gq; rr(rx, px2 - tw2 / 2, rearY2 - th2, tw2, th2, Math.min(9, tw2 / 2)); rx.fill();
        rx.fillStyle = 'rgba(8,12,18,.55)'; rr(rx, px2 - tw2 * 0.36, rearY2 - th2 * 0.78, tw2 * 0.72, th2 * 0.2, 5); rx.fill();
        rx.fillStyle = c.brakeLit ? '#ff4157' : '#8f1f2b'; rx.fillRect(px2 - tw2 / 2 + 4, rearY2 - 7, tw2 * 0.22, 5); rx.fillRect(px2 + tw2 / 2 - 4 - tw2 * 0.22, rearY2 - 7, tw2 * 0.22, 5);
        if (c.dir && Math.floor(now / 320) % 2 === 0) { rx.fillStyle = '#ffb020'; rx.fillRect(c.dir < 0 ? px2 - tw2 / 2 : px2 + tw2 / 2 - 7, rearY2 - 9, 7, 7); }
        if (W.bsmIds.indexOf(c.id) >= 0) { rx.strokeStyle = '#ffb020'; rx.lineWidth = 2.5; rr(rx, px2 - tw2 / 2 - 4, rearY2 - th2 - 4, tw2 + 8, th2 + 8, 11); rx.stroke(); }
      }
    }

    // object ahead
    if (radarOn && T.tgt && T.d !== null) {
      const d = S.disp.d;
      const rearY = frontY - dm2(d);
      const px = ecx + (T.x || 0) * (laneW / 3.5);
      const type = T.obj;
      const danger = dm >= 2 && dm <= 5;
      if (type === 'ped') {
        const cy = rearY - 10;
        rx.fillStyle = '#ffd24a'; rx.beginPath(); rx.ellipse(px, cy, 13, 7, 0, 0, 6.3); rx.fill();
        rx.fillStyle = '#f2c6a0'; rx.beginPath(); rx.arc(px, cy, 5.5, 0, 6.3); rx.fill();
      } else {
        const lcT = W && W.traffic.find((c) => c.id === W.cipv);
        const tw = lcT ? carW * lcT.w / 1.85 : type === 'truck' ? carW * 1.2 : carW, th = lcT ? carH * lcT.len / A.EGO_LEN : type === 'truck' ? carH * 1.7 : carH;
        const ty = rearY - th;
        const g = rx.createLinearGradient(px - tw / 2, 0, px + tw / 2, 0);
        g.addColorStop(0, type === 'truck' ? '#9aa6b6' : '#7e8a9b'); g.addColorStop(.5, type === 'truck' ? '#cdd6e2' : '#b3bfce'); g.addColorStop(1, type === 'truck' ? '#9aa6b6' : '#7e8a9b');
        rx.fillStyle = g; rr(rx, px - tw / 2, ty, tw, th, 9); rx.fill();
        rx.fillStyle = 'rgba(8,12,18,.55)'; rr(rx, px - tw * 0.36, ty + th * (type === 'truck' ? 0.06 : 0.18), tw * 0.72, th * (type === 'truck' ? 0.1 : 0.2), 5); rx.fill();
        const lit = performance.now() < S.leadBrakeUntil ? 1 : 0;
        rx.fillStyle = lit ? '#ff4157' : '#8f1f2b';
        rx.fillRect(px - tw / 2 + 4, rearY - 7, tw * 0.22, 5); rx.fillRect(px + tw / 2 - 4 - tw * 0.22, rearY - 7, tw * 0.22, 5);
      }
      if (danger) {
        const pulse = (Math.sin(now / 160) + 1) / 2;
        rx.strokeStyle = st.c; rx.globalAlpha = 0.35 + 0.5 * pulse; rx.lineWidth = 3;
        const rad = type === 'ped' ? 24 : (carH * 0.8 + 6 * pulse);
        rx.beginPath(); rx.arc(px, rearY - (type === 'ped' ? 10 : carH / 2), rad, 0, 6.3); rx.stroke(); rx.globalAlpha = 1;
      }
      // gap bracket
      rx.save(); rx.setLineDash([8, 6]); rx.strokeStyle = st.c; rx.lineWidth = 2.5;
      rx.beginPath(); rx.moveTo(ecx, frontY); rx.lineTo(px, rearY); rx.stroke(); rx.restore();
      const label = d.toFixed(1) + ' m', my = (frontY + rearY) / 2;
      rx.font = '700 18px "Barlow Condensed", system-ui'; const tw2 = rx.measureText(label).width + 18;
      rx.fillStyle = 'rgba(8,12,18,.9)'; rr(rx, (ecx + px) / 2 - tw2 / 2, my - 14, tw2, 28, 9); rx.fill();
      rx.strokeStyle = st.c; rx.lineWidth = 1.5; rx.stroke();
      rx.fillStyle = '#eaf0f7'; rx.textAlign = 'center'; rx.fillText(label, (ecx + px) / 2, my + 6);
    }

    // your car
    const brakeOn = S.disp.dec > 0.6 || S.disp.req > 0.1;
    rx.save();
    if (dm === 4) rx.translate((Math.random() - .5) * 2, 0);
    if (brakeOn) {
      const gl = rx.createRadialGradient(ecx, egoY + carH / 2, 2, ecx, egoY + carH / 2, carW * 1.7);
      gl.addColorStop(0, 'rgba(255,40,60,.55)'); gl.addColorStop(1, 'rgba(255,40,60,0)');
      rx.fillStyle = gl; rx.fillRect(ecx - carW * 2, egoY, carW * 4, carH);
    }
    const gb = rx.createLinearGradient(ecx - carW / 2, 0, ecx + carW / 2, 0);
    gb.addColorStop(0, '#2a67b8'); gb.addColorStop(.5, '#4a9bff'); gb.addColorStop(1, '#2a67b8');
    rx.fillStyle = gb; rr(rx, ecx - carW / 2, egoY - carH / 2, carW, carH, 11); rx.fill();
    rx.fillStyle = 'rgba(7,11,17,.7)'; rr(rx, ecx - carW * 0.38, egoY - carH * 0.3, carW * 0.76, carH * 0.17, 6); rx.fill();
    rr(rx, ecx - carW * 0.36, egoY + carH * 0.1, carW * 0.72, carH * 0.14, 6); rx.fill();
    rx.fillStyle = brakeOn ? '#ff3b4f' : '#8f1f2b';
    rx.fillRect(ecx - carW / 2 + 4, egoY + carH / 2 - 7, carW * 0.26, 5); rx.fillRect(ecx + carW / 2 - 4 - carW * 0.26, egoY + carH / 2 - 7, carW * 0.26, 5);
    rx.restore();
  }

  /* ------------------- chase camera (pseudo-3D) + effects ------------- */
  /* ---- themes: colours for the road scene (the page colours are CSS variables, set by data-theme) ---- */
  const THEMES = {
    aurora: { sky: ['#04051c', '#0b0c3e', '#1b1370'], star: '214,226,255', bld: '#0a0b32', win: 'rgba(110,230,255,.34)', ground: ['#0a0b2a', '#05061a'], asph: ['#10113a', '#1b1d52'], topBg: '#070824', topRoad: '#12143c', fx: 'aurora' },
    sunset: { sky: ['#13052c', '#4a1262', '#e0507a'], star: '255,222,240', bld: '#1d0a38', win: 'rgba(255,196,96,.42)', ground: ['#1c0a33', '#0d0520'], asph: ['#1d1036', '#2e1a4a'], topBg: '#12061f', topRoad: '#221238', fx: 'sun' },
    classic: { sky: ['#03060a', '#08101a', '#0d1824'], star: '210,225,245', bld: '#0a1119', win: 'rgba(255,214,140,.30)', ground: ['#0b1219', '#070a0f'], asph: ['#10171f', '#1b232e'], topBg: '#090d12', topRoad: '#141a23', fx: '' }
  };
  let TH = THEMES.aurora;
  function setTheme(name) {
    if (!THEMES[name]) name = 'aurora';
    TH = THEMES[name]; document.documentElement.dataset.theme = name;
    document.querySelector('meta[name=theme-color]') || document.head.insertAdjacentHTML('beforeend', '<meta name="theme-color" content="#05061a">');
    [...document.querySelectorAll('#themes button')].forEach((b) => b.classList.toggle('on', b.dataset.th === name));
    try { localStorage.setItem('adas-theme', name); } catch (e) { /* private window: fine */ }
  }
  const REDUCED = !!(window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches);
  const FX = { parts: [], shake: 0, flash: 0, shield: 0, impact: false, lockT: -1e9, hadTgt: false, odo: 0, smoke: 0, geo: null };
  const hexA = (h, a) => { const n = parseInt(h.slice(1), 16); return 'rgba(' + (n >> 16) + ',' + ((n >> 8) & 255) + ',' + (n & 255) + ',' + a + ')'; };
  let rs = 11; const srnd = () => (rs = (rs * 16807) % 2147483647) / 2147483647;
  const STARS = Array.from({ length: 50 }, () => ({ x: srnd(), y: srnd() * 0.85, r: 0.5 + srnd() * 1.1, a: 0.2 + srnd() * 0.5 }));
  const SKYLINE = []; for (let x = -0.02; x < 1.02;) { const bw = 0.03 + srnd() * 0.06; SKYLINE.push({ x, w: bw, h: 0.04 + srnd() * 0.15, k: srnd() }); x += bw + srnd() * 0.008; }
  const HT = new Float32Array(4096); { let r = 1234567; for (let i = 0; i < 4096; i++) { r = (r * 16807) % 2147483647; HT[i] = r / 2147483647; } }
  const hash = (n) => HT[((n * 1013.7 + 4096000) | 0) & 4095];
  const Z0 = 9.5;                                                      // metres from camera to the front bumper
  const zOf = (q) => (q >= 0 ? Z0 + 1.1 * Math.pow(q, 0.8) : Math.max(1.2, Z0 + q));   // gentle depth compression

  const HUES = [['#9a3b3b', '#e07a7a'], ['#2f7d5c', '#6fd1a2'], ['#8a7a2c', '#e0cc66'], ['#5d4a98', '#aa90e6'], ['#7e8a9b', '#b9c4d3'], ['#2c7684', '#5ec8dc'],
    ['#a85a1e', '#f0a05a'], ['#2f4f9a', '#6f96ea'], ['#b8c0cc', '#f2f5f9'], ['#2a2f38', '#6a7584']];
  const BODYH = { ambulance: 1.22, works: 1.0, car: 0.8, suv: 0.98, van: 1.22, truck: 1.45, bus: 1.5, moto: 2.3, taxi: 0.85, police: 0.84 };   // height of the vehicle as a multiple of its width
  function carRear(g, cx, by, w, o) {
    // rear view of a car, w = body width in px, by = ground contact line
    const shadow = g.createRadialGradient(cx, by, 1, cx, by, w * 0.7);
    shadow.addColorStop(0, 'rgba(0,0,0,.55)'); shadow.addColorStop(1, 'rgba(0,0,0,0)');
    g.fillStyle = shadow; g.beginPath(); g.ellipse(cx, by, w * 0.7, w * 0.11, 0, 0, 6.3); g.fill();
    if (o.glow > 0.02) {
      const gl = g.createRadialGradient(cx, by - w * 0.4, 2, cx, by - w * 0.4, w * 1.1);
      gl.addColorStop(0, 'rgba(255,40,60,' + (0.5 * o.glow).toFixed(3) + ')'); gl.addColorStop(1, 'rgba(255,40,60,0)');
      g.fillStyle = gl; g.fillRect(cx - w * 1.2, by - w * 1.5, w * 2.4, w * 1.6);
    }
    const lit = o.glow > 0.4;
    if (o.type === 'truck') {
      const tw = w, th = w * 1.35;
      g.fillStyle = '#05080c'; g.fillRect(cx - tw * 0.4, by - tw * 0.16, tw * 0.18, tw * 0.16); g.fillRect(cx + tw * 0.22, by - tw * 0.16, tw * 0.18, tw * 0.16);
      const gb = g.createLinearGradient(cx - tw / 2, 0, cx + tw / 2, 0);
      gb.addColorStop(0, '#8d99aa'); gb.addColorStop(0.5, '#d3dbe6'); gb.addColorStop(1, '#8d99aa');
      g.fillStyle = gb; rr(g, cx - tw / 2, by - th - tw * 0.1, tw, th, tw * 0.03); g.fill();
      g.strokeStyle = 'rgba(8,12,18,.5)'; g.lineWidth = Math.max(1, tw * 0.012);
      g.beginPath(); g.moveTo(cx, by - th - tw * 0.1); g.lineTo(cx, by - tw * 0.1); g.stroke();
      g.fillStyle = '#2a323d'; g.fillRect(cx - tw / 2, by - tw * 0.2, tw, tw * 0.1);
      g.fillStyle = lit ? '#ff3b4f' : '#8f1f2b';
      g.fillRect(cx - tw * 0.47, by - tw * 0.36, tw * 0.1, tw * 0.1); g.fillRect(cx + tw * 0.37, by - tw * 0.36, tw * 0.1, tw * 0.1);
      return;
    }
    if (o.type === 'bus' || o.type === 'van' || o.type === 'ambulance') {
      const bus = o.type === 'bus', amb = o.type === 'ambulance', th = w * (bus ? 1.5 : 1.22), hu = HUES[(o.hue || 0) % HUES.length], bc = amb ? ['#c9d0da', '#ffffff'] : bus ? (o.hue % 2 ? ['#b3261e', '#ef6a60'] : ['#1d5fa8', '#5aa2f0']) : hu;
      g.fillStyle = '#05080c'; g.fillRect(cx - w * 0.42, by - w * 0.17, w * 0.17, w * 0.17); g.fillRect(cx + w * 0.25, by - w * 0.17, w * 0.17, w * 0.17);
      const gb = g.createLinearGradient(cx - w / 2, 0, cx + w / 2, 0); gb.addColorStop(0, bc[0]); gb.addColorStop(0.5, bc[1]); gb.addColorStop(1, bc[0]);
      g.fillStyle = gb; rr(g, cx - w / 2, by - th - w * 0.08, w, th, w * 0.05); g.fill();
      g.fillStyle = '#0c141d'; rr(g, cx - w * 0.4, by - th + (bus ? w * 0.12 : w * 0.02), w * 0.8, th * (bus ? 0.36 : 0.3), w * 0.03); g.fill();
      g.strokeStyle = 'rgba(190,220,255,.18)'; g.lineWidth = Math.max(1, w * 0.012); g.beginPath(); g.moveTo(cx, by - th + (bus ? w * 0.12 : w * 0.02)); g.lineTo(cx, by - th + (bus ? w * 0.12 : w * 0.02) + th * (bus ? 0.36 : 0.3)); g.stroke();
      if (bus) { g.fillStyle = 'rgba(255,200,90,.9)'; rr(g, cx - w * 0.22, by - th - w * 0.02, w * 0.44, w * 0.07, w * 0.02); g.fill(); }      // destination sign
      if (amb) {                                                       // ambulance: red stripe, a cross, and a roof bar flashing red and blue
        g.fillStyle = '#d62839'; g.fillRect(cx - w / 2, by - th * 0.5, w, w * 0.09);
        g.fillStyle = '#d62839'; g.fillRect(cx - w * 0.04, by - th * 0.8, w * 0.08, w * 0.26); g.fillRect(cx - w * 0.13, by - th * 0.8 + w * 0.09, w * 0.26, w * 0.08);
        const ph = (performance.now() / 120 | 0) % 4, redOn = ph === 0 || ph === 1;
        g.fillStyle = '#10151d'; g.fillRect(cx - w * 0.4, by - th - w * 0.14, w * 0.8, w * 0.08);
        g.save(); g.shadowBlur = Math.max(6, w * 0.3);
        g.shadowColor = '#ff2a3a'; g.fillStyle = redOn ? '#ff5260' : '#3a0d12'; g.fillRect(cx - w * 0.4, by - th - w * 0.14, w * 0.4, w * 0.08);
        g.shadowColor = '#2a7bff'; g.fillStyle = redOn ? '#0b1b3d' : '#62a4ff'; g.fillRect(cx, by - th - w * 0.14, w * 0.4, w * 0.08); g.restore();
        const gx = cx + (redOn ? -1 : 1) * w * 0.2, gl = g.createRadialGradient(gx, by - th, 1, gx, by - th, w * 1.6);
        gl.addColorStop(0, redOn ? 'rgba(255,50,70,.45)' : 'rgba(70,140,255,.45)'); gl.addColorStop(1, 'rgba(0,0,0,0)');
        g.save(); g.globalCompositeOperation = 'lighter'; g.fillStyle = gl; g.fillRect(cx - w * 1.8, by - th - w * 1.6, w * 3.6, w * 3.2); g.restore();
      }
      g.fillStyle = 'rgba(5,8,12,.5)'; g.fillRect(cx - w / 2, by - w * 0.22, w, w * 0.1);
      g.save(); if (lit) { g.shadowColor = '#ff2a40'; g.shadowBlur = Math.max(4, w * 0.16); }
      g.fillStyle = lit ? '#ff4258' : '#8f1f2b'; rr(g, cx - w * 0.47, by - w * 0.46, w * 0.1, w * 0.2, w * 0.02); g.fill(); rr(g, cx + w * 0.37, by - w * 0.46, w * 0.1, w * 0.2, w * 0.02); g.fill(); g.restore();
      g.fillStyle = '#cfd8e4'; rr(g, cx - w * 0.1, by - w * 0.34, w * 0.2, w * 0.07, w * 0.01); g.fill();
      if (o.blink) { g.fillStyle = '#ffb020'; g.fillRect(o.blink < 0 ? cx - w * 0.5 : cx + w * 0.4, by - w * 0.5, w * 0.1, w * 0.1); }
      return;
    }
    if (o.type === 'moto') {                                           // a rider seen from behind: w is the bike's width
      const u = w * 1.1;
      g.fillStyle = '#080b10'; rr(g, cx - u * 0.14, by - u * 0.95, u * 0.28, u * 0.95, u * 0.1); g.fill();                    // tyre
      g.fillStyle = '#2b3340'; rr(g, cx - u * 0.3, by - u * 1.3, u * 0.6, u * 0.45, u * 0.1); g.fill();                        // seat and mudguard
      g.fillStyle = '#d0d7e2'; rr(g, cx - u * 0.1, by - u * 0.82, u * 0.2, u * 0.08, u * 0.02); g.fill();                    // plate
      const hu = HUES[(o.hue || 0) % HUES.length];
      g.fillStyle = hu[0]; rr(g, cx - u * 0.5, by - u * 2.15, u * 1.0, u * 0.95, u * 0.3); g.fill();                         // jacket
      g.fillStyle = hu[1]; g.fillRect(cx - u * 0.5, by - u * 1.7, u * 1.0, u * 0.1);
      g.fillStyle = '#10151d'; g.beginPath(); g.arc(cx, by - u * 2.5, u * 0.34, 0, 6.3); g.fill();                             // helmet
      g.fillStyle = 'rgba(255,255,255,.18)'; g.beginPath(); g.arc(cx - u * 0.1, by - u * 2.6, u * 0.12, 0, 6.3); g.fill();
      g.save(); if (lit) { g.shadowColor = '#ff2a40'; g.shadowBlur = Math.max(4, u * 0.3); }
      g.fillStyle = lit ? '#ff4258' : '#8f1f2b'; rr(g, cx - u * 0.13, by - u * 1.22, u * 0.26, u * 0.12, u * 0.03); g.fill(); g.restore();
      if (o.blink) { g.fillStyle = '#ffb020'; g.fillRect(o.blink < 0 ? cx - u * 0.42 : cx + u * 0.3, by - u * 1.2, u * 0.12, u * 0.12); }
      return;
    }
    const suv = o.type === 'suv', cabTop = suv ? 0.96 : 0.8, cabHw = suv ? 0.37 : 0.31;
    let base = o.ego ? ['#2a67b8', '#4a9bff'] : (o.hue !== undefined ? HUES[o.hue % HUES.length] : ['#7e8a9b', '#b9c4d3']);
    if (o.type === 'taxi') base = ['#c9a000', '#ffd93a']; else if (o.type === 'police') base = ['#cfd6e0', '#f6f9fc'];
    g.fillStyle = '#05080c'; g.fillRect(cx - w * 0.46, by - w * 0.16, w * 0.17, w * 0.16); g.fillRect(cx + w * 0.29, by - w * 0.16, w * 0.17, w * 0.16);
    const gb = g.createLinearGradient(cx - w / 2, 0, cx + w / 2, 0);
    gb.addColorStop(0, base[0]); gb.addColorStop(0.5, base[1]); gb.addColorStop(1, base[0]);
    // cabin
    g.fillStyle = gb; g.beginPath();
    g.moveTo(cx - w * 0.43, by - w * 0.52); g.lineTo(cx - w * cabHw, by - w * cabTop); g.lineTo(cx + w * cabHw, by - w * cabTop); g.lineTo(cx + w * 0.43, by - w * 0.52); g.closePath(); g.fill();
    const gw = g.createLinearGradient(0, by - w * (cabTop - 0.02), 0, by - w * 0.54);
    gw.addColorStop(0, '#0e1722'); gw.addColorStop(1, '#070b11');
    g.fillStyle = gw; g.beginPath();
    g.moveTo(cx - w * 0.36, by - w * 0.55); g.lineTo(cx - w * (cabHw - 0.04), by - w * (cabTop - 0.04)); g.lineTo(cx + w * (cabHw - 0.04), by - w * (cabTop - 0.04)); g.lineTo(cx + w * 0.36, by - w * 0.55); g.closePath(); g.fill();
    // body
    g.fillStyle = gb; rr(g, cx - w / 2, by - w * 0.56, w, w * 0.42, w * 0.09); g.fill();
    g.fillStyle = 'rgba(5,8,12,.55)'; rr(g, cx - w * 0.48, by - w * 0.2, w * 0.96, w * 0.08, w * 0.03); g.fill();
    // lights + plate
    g.save();
    if (lit) { g.shadowColor = '#ff2a40'; g.shadowBlur = Math.max(4, w * 0.18); }
    g.fillStyle = lit ? '#ff4258' : '#8f1f2b';
    rr(g, cx - w * 0.48, by - w * 0.47, w * 0.24, w * 0.1, w * 0.02); g.fill();
    rr(g, cx + w * 0.24, by - w * 0.47, w * 0.24, w * 0.1, w * 0.02); g.fill();
    if (lit) g.fillRect(cx - w * 0.14, by - w * (cabTop - 0.02), w * 0.28, w * 0.03);
    g.restore();
    if (o.type === 'taxi') {                                           // roof sign
      g.fillStyle = '#fff6c2'; rr(g, cx - w * 0.12, by - w * (cabTop + 0.1), w * 0.24, w * 0.1, w * 0.02); g.fill();
      g.fillStyle = '#1a1a1a'; g.fillRect(cx - w * 0.08, by - w * (cabTop + 0.06), w * 0.16, w * 0.015);
    } else if (o.type === 'police') {                                  // light bar: red and blue take turns, with a glow on the road
      const ph = (performance.now() / 140 | 0) % 2;
      g.fillStyle = '#1a1f29'; g.fillRect(cx - w * 0.3, by - w * (cabTop + 0.07), w * 0.6, w * 0.07);
      g.save(); g.shadowBlur = Math.max(6, w * 0.3);
      g.shadowColor = '#ff2a3a'; g.fillStyle = ph ? '#ff4a58' : '#4a1018'; g.fillRect(cx - w * 0.3, by - w * (cabTop + 0.07), w * 0.3, w * 0.07);
      g.shadowColor = '#2a7bff'; g.fillStyle = ph ? '#0e2147' : '#5aa0ff'; g.fillRect(cx, by - w * (cabTop + 0.07), w * 0.3, w * 0.07); g.restore();
      g.fillStyle = '#1c3d8f'; g.fillRect(cx - w * 0.45, by - w * 0.36, w * 0.9, w * 0.05);
      const pg = g.createRadialGradient(cx + (ph ? -1 : 1) * w * 0.15, by - w * cabTop, 1, cx, by - w * cabTop, w * 1.2);
      pg.addColorStop(0, ph ? 'rgba(255,50,70,.28)' : 'rgba(60,130,255,.30)'); pg.addColorStop(1, 'rgba(0,0,0,0)');
      g.save(); g.globalCompositeOperation = 'lighter'; g.fillStyle = pg; g.fillRect(cx - w * 1.3, by - w * 1.9, w * 2.6, w * 2.2); g.restore();
    }
    if (o.haz) {                                                       // hazard lights: both indicators
      g.save(); g.shadowColor = '#ffb020'; g.shadowBlur = Math.max(5, w * 0.24); g.fillStyle = '#ffb020'; rr(g, cx - w * 0.5, by - w * 0.4, w * 0.1, w * 0.1, w * 0.02); g.fill(); rr(g, cx + w * 0.4, by - w * 0.4, w * 0.1, w * 0.1, w * 0.02); g.fill(); g.restore();
    }
    if (o.blink) {                                                     // indicator: amber on the side it is turning to
      g.save(); g.shadowColor = '#ffb020'; g.shadowBlur = Math.max(4, w * 0.2); g.fillStyle = '#ffb020';
      const bx = o.blink < 0 ? cx - w * 0.5 : cx + w * 0.5 - w * 0.1; rr(g, bx, by - w * 0.4, w * 0.1, w * 0.1, w * 0.02); g.fill(); g.restore();
    }
    g.fillStyle = '#cfd8e4'; rr(g, cx - w * 0.11, by - w * 0.37, w * 0.22, w * 0.07, w * 0.01); g.fill();
    if (o.wet) {                                                       // tail lights mirrored in the wet road
      [-0.36, 0.36].forEach((k) => {
        const rg = g.createLinearGradient(0, by, 0, by + w * 0.55);
        rg.addColorStop(0, lit ? 'rgba(255,60,80,.5)' : 'rgba(180,40,55,.22)'); rg.addColorStop(1, 'rgba(255,60,80,0)');
        g.fillStyle = rg; g.fillRect(cx + k * w - w * 0.1, by, w * 0.2, w * 0.55);
      });
    }
  }

  function carFront(g, cx, by, w, o) {                                // an oncoming vehicle seen from the front, headlights on
    const tp = o.type, hh = w * (tp === 'truck' ? 1.45 : tp === 'bus' ? 1.5 : tp === 'van' ? 1.2 : tp === 'suv' ? 0.95 : 0.78), boxy = tp === 'truck' || tp === 'bus' || tp === 'van';
    const hu = HUES[o.hue % HUES.length], bc = tp === 'taxi' ? ['#c9a000', '#ffd93a'] : tp === 'truck' ? ['#8d99aa', '#d3dbe6'] : tp === 'bus' ? ['#1d5fa8', '#5aa2f0'] : hu;
    g.fillStyle = 'rgba(0,0,0,.4)'; g.beginPath(); g.ellipse(cx, by, w * 0.6, Math.max(1, w * 0.08), 0, 0, 6.3); g.fill();
    if (w > 7) {
      g.fillStyle = '#05080c'; g.fillRect(cx - w * 0.44, by - w * 0.16, w * 0.16, w * 0.16); g.fillRect(cx + w * 0.28, by - w * 0.16, w * 0.16, w * 0.16);
      const gb = g.createLinearGradient(cx - w / 2, 0, cx + w / 2, 0); gb.addColorStop(0, bc[0]); gb.addColorStop(0.5, bc[1]); gb.addColorStop(1, bc[0]);
      g.fillStyle = gb;
      if (boxy) { rr(g, cx - w / 2, by - hh - w * 0.08, w, hh, w * 0.05); g.fill(); g.fillStyle = '#0d1a28'; rr(g, cx - w * 0.43, by - hh + (tp === 'truck' ? w * 0.12 : w * 0.03), w * 0.86, hh * 0.34, w * 0.04); g.fill(); }
      else {
        const ct = tp === 'suv' ? 0.95 : 0.78;
        g.beginPath(); g.moveTo(cx - w * 0.43, by - w * 0.52); g.lineTo(cx - w * 0.33, by - w * ct); g.lineTo(cx + w * 0.33, by - w * ct); g.lineTo(cx + w * 0.43, by - w * 0.52); g.closePath(); g.fill();
        g.fillStyle = '#12243a'; g.beginPath(); g.moveTo(cx - w * 0.37, by - w * 0.54); g.lineTo(cx - w * 0.29, by - w * (ct - 0.04)); g.lineTo(cx + w * 0.29, by - w * (ct - 0.04)); g.lineTo(cx + w * 0.37, by - w * 0.54); g.closePath(); g.fill();
        g.fillStyle = gb; rr(g, cx - w / 2, by - w * 0.56, w, w * 0.42, w * 0.09); g.fill();
      }
      g.fillStyle = 'rgba(5,8,12,.6)'; g.fillRect(cx - w * 0.4, by - w * 0.24, w * 0.8, w * 0.07);                       // bumper and grille
    } else { g.fillStyle = bc[0]; g.fillRect(cx - w / 2, by - hh, w, hh); }
    g.save(); g.globalCompositeOperation = 'lighter';
    const hl = Math.max(2.5, w * 0.12);
    [-0.31, 0.31].forEach((k) => {
      const hx = cx + k * w, hy = by - w * 0.36, gl = g.createRadialGradient(hx, hy, 0, hx, hy, w * (boxy ? 0.8 : 0.7));
      gl.addColorStop(0, 'rgba(255,248,220,.85)'); gl.addColorStop(0.18, 'rgba(255,240,200,.35)'); gl.addColorStop(1, 'rgba(255,240,200,0)');
      g.fillStyle = gl; g.fillRect(hx - w, hy - w, w * 2, w * 2);
      g.fillStyle = '#fffdf0'; g.fillRect(hx - hl, hy - hl * 0.5, hl * 2, hl);
    });
    const rg = g.createLinearGradient(0, by, 0, by + w * 0.9); rg.addColorStop(0, 'rgba(255,240,200,.22)'); rg.addColorStop(1, 'rgba(255,240,200,0)');   // light thrown on the road
    g.fillStyle = rg; g.beginPath(); g.moveTo(cx - w * 0.5, by); g.lineTo(cx + w * 0.5, by); g.lineTo(cx + w * 0.9, by + w * 0.9); g.lineTo(cx - w * 0.9, by + w * 0.9); g.closePath(); g.fill();
    g.restore();
    if (tp === 'taxi') { g.fillStyle = '#fff6c2'; rr(g, cx - w * 0.12, by - w * 0.9, w * 0.24, w * 0.1, w * 0.02); g.fill(); }
  }
  const ONC = [];                                                      // traffic on the other carriageway: seen, never met
  const ONC_KINDS = ['car', 'car', 'car', 'suv', 'suv', 'van', 'truck', 'bus', 'taxi'], ONC_W = { car: 1.85, suv: 1.95, van: 2.0, truck: 2.5, bus: 2.55, taxi: 1.85 };
  function newOnc(o, far) {
    const tp = ONC_KINDS[Math.floor(Math.random() * ONC_KINDS.length)];
    o.type = tp; o.w = ONC_W[tp]; o.lane = Math.random() < 0.55 ? 0 : 1; o.hue = Math.floor(Math.random() * 10);
    o.v = (tp === 'truck' ? 17 : tp === 'bus' ? 21 : 24) + Math.random() * 9; o.q = far ? 90 + Math.random() * 330 : 400 + Math.random() * 120; return o;
  }
  function whoosh(vol, side, dur) {                                    // a passing vehicle: filtered noise whose pitch falls as it goes by
    if (!AU.on || !AU.ctx || !AU.nb) return;
    const c = AU.ctx, t = c.currentTime, n = c.createBufferSource(), f = c.createBiquadFilter(), g = c.createGain();
    n.buffer = AU.nb; f.type = 'bandpass'; f.Q.value = 0.9; f.frequency.setValueAtTime(1500, t); f.frequency.exponentialRampToValueAtTime(380, t + dur);
    g.gain.setValueAtTime(0.0001, t); g.gain.exponentialRampToValueAtTime(vol, t + dur * 0.28); g.gain.exponentialRampToValueAtTime(0.0001, t + dur);
    let out = g; if (c.createStereoPanner) { const p = c.createStereoPanner(); p.pan.value = clamp(side, -1, 1); g.connect(p); out = p; }
    n.connect(f); f.connect(g); out.connect(AU.m); n.start(t); n.stop(t + dur + 0.05);
  }
  function fireImpact() { FX.impact = true; }
  function spawnSmoke(cx, y, w) {
    FX.parts.push({ k: 'smoke', x: cx + (Math.random() < 0.5 ? -1 : 1) * w * 0.36 + (Math.random() - 0.5) * 6, y: y - 4, vx: (Math.random() - 0.5) * 34, vy: 18 + Math.random() * 40, r: w * 0.07, gr: 34 + Math.random() * 22, life: 0, max: 0.8 + Math.random() * 0.5 });
  }
  function spawnDebris(x, y, n) {
    for (let i = 0; i < n; i++) {
      const a = -Math.PI * (0.05 + Math.random() * 0.9), sp = 90 + Math.random() * 360;
      FX.parts.push({ k: 'spark', x, y, vx: Math.cos(a) * sp, vy: Math.sin(a) * sp, life: 0, max: 0.6 + Math.random() * 0.8, c: Math.random() < 0.4 ? '#fff4c2' : (Math.random() < 0.5 ? '#ffb02e' : '#ff6a3a'), r: 1.5 + Math.random() * 2.5 });
    }
  }
  function stepParts(g, dtS) {
    for (let i = FX.parts.length - 1; i >= 0; i--) {
      const p = FX.parts[i]; p.life += dtS;
      if (p.life >= p.max) { FX.parts.splice(i, 1); continue; }
      const k = p.life / p.max;
      if (p.k === 'smoke') {
        p.x += p.vx * dtS; p.y += p.vy * dtS; p.r += p.gr * dtS;
        const gr = g.createRadialGradient(p.x, p.y, 0, p.x, p.y, p.r);
        gr.addColorStop(0, 'rgba(190,200,215,' + (0.32 * (1 - k)).toFixed(3) + ')'); gr.addColorStop(1, 'rgba(190,200,215,0)');
        g.fillStyle = gr; g.beginPath(); g.arc(p.x, p.y, p.r, 0, 6.3); g.fill();
      } else {
        p.vy += 620 * dtS; p.x += p.vx * dtS; p.y += p.vy * dtS;
        g.globalCompositeOperation = 'lighter'; g.fillStyle = p.c; g.globalAlpha = 1 - k;
        g.beginPath(); g.arc(p.x, p.y, p.r * (1 - k * 0.5), 0, 6.3); g.fill();
        g.globalAlpha = 1; g.globalCompositeOperation = 'source-over';
      }
    }
  }

  /* two small mirrors at the top corners: the next lane on each side, 35 m behind to 10 m ahead */
  function drawCockpit(g, w, h, hor, now, ds, W, st, brakeOn, blink, wxm) {   // the view from the driver's seat
    const cx = w / 2, hoodY = h * 0.8, wet = wxm === 'rain' || wxm === 'storm' || wxm === 'snow';
    // bonnet, with the sky glow sliding along it
    const hg = g.createLinearGradient(0, hoodY, 0, h); hg.addColorStop(0, '#3f86e0'); hg.addColorStop(0.35, '#2a67b8'); hg.addColorStop(1, '#0f2a58');
    g.fillStyle = hg; g.beginPath(); g.moveTo(0, h); g.lineTo(0, h * 0.93); g.quadraticCurveTo(w * 0.22, hoodY + 6, cx, hoodY); g.quadraticCurveTo(w * 0.78, hoodY + 6, w, h * 0.93); g.lineTo(w, h); g.closePath(); g.fill();
    const sh = g.createRadialGradient(cx, hoodY + 8, 4, cx, hoodY + 8, w * 0.5); sh.addColorStop(0, hexA(st.c, 0.35)); sh.addColorStop(1, hexA(st.c, 0));
    g.fillStyle = sh; g.fillRect(0, hoodY - 4, w, h - hoodY + 4);
    g.strokeStyle = 'rgba(255,255,255,.35)'; g.lineWidth = 1.5; g.beginPath(); g.moveTo(0, h * 0.93); g.quadraticCurveTo(w * 0.22, hoodY + 6, cx, hoodY); g.quadraticCurveTo(w * 0.78, hoodY + 6, w, h * 0.93); g.stroke();
    if (brakeOn) { g.fillStyle = 'rgba(255,50,70,.08)'; g.fillRect(0, hoodY, w, h - hoodY); }
    // roof lining and pillars
    const pg = g.createLinearGradient(0, 0, 0, h * 0.09); pg.addColorStop(0, '#05070b'); pg.addColorStop(1, 'rgba(5,7,11,0)');
    g.fillStyle = pg; g.fillRect(0, 0, w, h * 0.09);
    g.fillStyle = '#070a0f'; g.beginPath(); g.moveTo(0, 0); g.lineTo(w * 0.13, 0); g.lineTo(w * 0.035, h * 0.9); g.lineTo(0, h * 0.94); g.closePath(); g.fill();
    g.beginPath(); g.moveTo(w, 0); g.lineTo(w * 0.87, 0); g.lineTo(w * 0.965, h * 0.9); g.lineTo(w, h * 0.94); g.closePath(); g.fill();
    g.strokeStyle = 'rgba(255,255,255,.08)'; g.lineWidth = 1.2; g.beginPath(); g.moveTo(w * 0.13, 0); g.lineTo(w * 0.035, h * 0.9); g.moveTo(w * 0.87, 0); g.lineTo(w * 0.965, h * 0.9); g.stroke();
    // wipers sweep when it is wet
    if (wet && !REDUCED) {
      const per = wxm === 'storm' ? 700 : 1500, ph = (now % per) / per, ang = (ph < 0.5 ? ph * 2 : 2 - ph * 2), base = Math.PI * 1.02;
      g.save(); g.strokeStyle = '#06090d'; g.lineWidth = 3.2; g.lineCap = 'round';
      [[w * 0.3, 0.0], [w * 0.62, 0.0]].forEach(([px]) => {
        const a = base + ang * Math.PI * 0.82, len = w * 0.3; g.beginPath(); g.moveTo(px, hoodY + 4); g.lineTo(px + Math.cos(a) * len, hoodY + 4 + Math.sin(a) * len); g.stroke();
      }); g.restore();
    }
    // rear-view mirror: the cars behind you, headlights on
    const mw = w * 0.22, mh = h * 0.1, mx = cx - mw / 2, my = h * 0.045;
    g.fillStyle = '#05070b'; rr(g, mx - 4, my - 4, mw + 8, mh + 8, 8); g.fill();
    g.save(); rr(g, mx, my, mw, mh, 6); g.clip();
    const mg = g.createLinearGradient(0, my, 0, my + mh); mg.addColorStop(0, TH.sky[1]); mg.addColorStop(0.5, TH.sky[2]); mg.addColorStop(0.5, TH.asph[0]); mg.addColorStop(1, TH.asph[1]);
    g.fillStyle = mg; g.fillRect(mx, my, mw, mh);
    g.strokeStyle = 'rgba(234,240,247,.5)'; g.lineWidth = 1; g.beginPath(); g.moveTo(mx + mw * 0.2, my + mh); g.lineTo(mx + mw * 0.46, my + mh * 0.5); g.moveTo(mx + mw * 0.8, my + mh); g.lineTo(mx + mw * 0.54, my + mh * 0.5); g.stroke();
    if (W) {
      const behind = W.traffic.map((c) => ({ c, d: W.se - (c.s + c.len) })).filter((o) => o.d > 0.5 && o.d < 90).sort((a, b) => b.d - a.d);
      for (const { c, d } of behind) {
        const k = clamp(mw * 0.5 / (d * 0.18 + 3.2), 1.5, mw * 0.2), lat = c.y - W.ey, x = mx + mw / 2 + lat * (mw * 0.065) * (1 / (1 + d * 0.015)), yb = my + mh * 0.5 + (mh * 0.5) * clamp(1 / (1 + d * 0.12), 0.04, 1);
        const bw = c.w * k, bh = (BODYH[c.type] || 0.8) * bw * (c.type === 'moto' ? 0.5 : 1), hu = HUES[c.hue % HUES.length];
        g.fillStyle = c.type === 'police' || c.siren ? '#e8edf4' : c.type === 'taxi' ? '#ffd93a' : hu[0]; g.fillRect(x - bw / 2, yb - bh, bw, bh);
        g.fillStyle = 'rgba(255,248,215,.95)'; const dr = Math.max(1.2, bw * 0.1); g.fillRect(x - bw * 0.38, yb - bh * 0.35, dr * 1.6, dr); g.fillRect(x + bw * 0.38 - dr * 1.6, yb - bh * 0.35, dr * 1.6, dr);
        if (c.type === 'police' || c.siren) { g.fillStyle = (now / 140 | 0) % 2 ? '#ff4a58' : '#4a9bff'; g.fillRect(x - bw * 0.3, yb - bh - dr, bw * 0.6, dr); }
      }
    }
    g.restore(); g.strokeStyle = 'rgba(255,255,255,.18)'; g.lineWidth = 1; rr(g, mx, my, mw, mh, 6); g.stroke();
    // steering wheel: it turns with the car's sideways motion, and a stitch on the rim shows the angle
    const steer = W ? clamp(W.evy * 0.32 + (W.lka && W.lka.on ? 0 : 0), -0.8, 0.8) : 0, wcy = h * 1.0, wrx = Math.min(w * 0.21, h * 0.36), wry = wrx * 0.62;
    g.save(); g.translate(cx, wcy); g.scale(1, 0.62); g.rotate(steer);
    g.lineWidth = wrx * 0.16; g.strokeStyle = '#0b0e14'; g.beginPath(); g.arc(0, 0, wrx * 0.93, 0, 6.3); g.stroke();
    g.lineWidth = wrx * 0.015; g.strokeStyle = 'rgba(255,255,255,.16)'; g.beginPath(); g.arc(0, 0, wrx * 1.0, Math.PI * 1.1, Math.PI * 1.9); g.stroke();
    g.strokeStyle = '#141a24'; g.lineWidth = wrx * 0.13; g.beginPath(); g.moveTo(-wrx * 0.85, 0); g.lineTo(-wrx * 0.2, 0); g.moveTo(wrx * 0.85, 0); g.lineTo(wrx * 0.2, 0); g.moveTo(0, wrx * 0.2); g.lineTo(0, wrx * 0.85); g.stroke();
    g.fillStyle = '#10151e'; g.beginPath(); g.arc(0, 0, wrx * 0.26, 0, 6.3); g.fill();
    g.strokeStyle = st.c; g.lineWidth = wrx * 0.05; g.beginPath(); g.moveTo(0, -wrx * 0.93 - wrx * 0.09); g.lineTo(0, -wrx * 0.93 + wrx * 0.09); g.stroke();
    g.restore();
    // turn signal repeater on the dash
    if (blink) { g.fillStyle = '#ffb020'; g.save(); g.shadowColor = '#ffb020'; g.shadowBlur = 12; g.beginPath(); const tx = cx + blink * w * 0.13, ty = hoodY - 14; g.moveTo(tx + blink * 12, ty); g.lineTo(tx - blink * 6, ty - 9); g.lineTo(tx - blink * 6, ty + 9); g.closePath(); g.fill(); g.restore(); }
  }
  function drawMirrors(g, w, now, W) {
    const bw = 72, bh = 104, y0 = 56;
    [-1, 1].forEach((side) => {
      const x0 = side < 0 ? 10 : w - bw - 10, flagged = side < 0 ? W.bsm.l : W.bsm.r, edge = W.laneIdx + side < -1 || W.laneIdx + side > 1;
      const blk = W.bsmFlash > 0 && (Math.floor(now / 110) % 2 === 0);
      g.fillStyle = 'rgba(6,10,15,.8)'; rr(g, x0, y0, bw, bh, 10); g.fill();
      g.strokeStyle = blk ? '#ff4157' : flagged ? '#ffb020' : '#223046'; g.lineWidth = flagged || blk ? 2.5 : 1.2; g.stroke();
      if (flagged) { g.fillStyle = 'rgba(255,176,32,' + (0.12 + 0.1 * Math.sin(now / 120)).toFixed(3) + ')'; rr(g, x0, y0, bw, bh, 10); g.fill(); }
      g.save(); rr(g, x0, y0, bw, bh, 10); g.clip();
      g.fillStyle = '#5d6e84'; g.font = '600 10px Barlow, system-ui, sans-serif'; g.textAlign = 'center'; g.fillText(side < 0 ? 'LEFT LANE' : 'RIGHT LANE', x0 + bw / 2, y0 + bh - 5);
      g.strokeStyle = '#2a3342'; g.lineWidth = 1; g.setLineDash([5, 6]); g.beginPath(); g.moveTo(x0 + bw / 2, y0); g.lineTo(x0 + bw / 2, y0 + bh); g.stroke(); g.setLineDash([]);
      const k = (bh - 8) / 45;                                           // px per metre
      const ey = (rel) => y0 + 4 + (10 - rel) * k;
      if (edge) { g.fillStyle = '#1a2230'; g.fillRect(x0, y0, bw, bh); }
      // your car, in the lane beside the mirror
      const exx = side < 0 ? x0 + bw - 12 : x0 + 12;
      g.fillStyle = '#4a9bff'; rr(g, exx - 7, ey(2.25), 14, 4.5 * k, 3); g.fill();
      for (const c of W.traffic) {
        const dy = c.y - W.ey - side * 3.5; if (Math.abs(dy) > 1.9) continue;
        const rel = c.s + c.len / 2 - (W.se + A.EGO_LEN / 2); if (rel < -38 || rel > 14) continue;
        const cxm = x0 + bw / 2 + dy * 8 + (side < 0 ? -9 : 9) * 0, hot = W.bsmIds.indexOf(c.id) >= 0;
        g.fillStyle = hot ? '#ffb020' : '#8a98ab'; rr(g, cxm - 7, ey(rel + c.len / 2), 14, c.len * k, 3); g.fill();
      }
      g.restore();
    });
  }
  function drawChase(dtS, now, dm) {
    const g = rx, w = RW, h = RH, st = stateOf(dm), T = S.tgt, ds = S.disp;
    const radarOn = dm !== 6 && dm !== -2;
    const hasLead = radarOn && T.tgt && T.d !== null;
    const danger = dm >= 2 && dm <= 5;
    g.clearRect(0, 0, w, h);
    g.save();
    if (!REDUCED && FX.shake > 0.1) g.translate((Math.random() - 0.5) * FX.shake, (Math.random() - 0.5) * FX.shake);

    const cx = w / 2, W = worldNow(), camX = W ? ds.ey : 0;
    const spd = clamp(ds.ve / 30, 0, 1);
    const bob = REDUCED ? 0 : Math.sin(FX.odo * 2.1) * spd * 1.1 + Math.sin(FX.odo * 5.3) * spd * 0.5;     // road texture
    const sway = REDUCED ? 0 : Math.sin(FX.odo * 0.27) * spd * 3.2;                                        // gentle drift
    const wxm = E.weather !== 'clear' ? E.weather : (E.wet ? 'rain' : 'clear');
    const cab = E.view === 'cab';                                      // cockpit: eyes at driver height, no car body in front of the camera
    const hor = (cab ? h * 0.4 : h * 0.33) - clamp(ds.dec, 0, 9) * (cab ? 2.2 : 1.5) + bob;           // the camera nose-dives under braking
    const carW = cab ? Math.min(w * 0.36, 230) : Math.min(w * 0.26, 150), egoBy = cab ? h * 1.0 : h - 36;
    const F = Z0 * 0.53 * carW / 1.85, K = (egoBy - hor) * Z0 * 0.53;   // perspective constants
    const Y = (q) => hor + K / zOf(q), Sx = (q) => F / zOf(q);
    const quad = (xl, xr, q0, q1, rel) => {                          // rel = measured from your car, not from the road
      const a = Sx(q0), b = Sx(q1), y0 = Y(q0), y1 = Y(q1), o = rel ? 0 : camX;
      g.beginPath(); g.moveTo(cx + (xl - o) * a, y0); g.lineTo(cx + (xr - o) * a, y0); g.lineTo(cx + (xr - o) * b, y1); g.lineTo(cx + (xl - o) * b, y1); g.closePath();
    };
    FX.odo += ds.ve * dtS;

    g.save(); g.translate(sway, 0);                                   // the world moves, your car stays put
    // sky, stars, skyline
    const sky = g.createLinearGradient(0, 0, 0, hor);
    sky.addColorStop(0, TH.sky[0]); sky.addColorStop(0.7, TH.sky[1]); sky.addColorStop(1, TH.sky[2]);
    g.fillStyle = sky; g.fillRect(-14, 0, w + 28, hor + 2);
    STARS.forEach((s) => { g.fillStyle = 'rgba(' + TH.star + ',' + (s.a * (0.7 + 0.3 * Math.sin(now / 900 + s.x * 40))).toFixed(3) + ')'; g.fillRect(s.x * w, s.y * hor, s.r, s.r); });
    const glow = g.createRadialGradient(cx, hor, 4, cx, hor, w * 0.75);
    glow.addColorStop(0, hexA(st.c, 0.38)); glow.addColorStop(1, hexA(st.c, 0));
    g.fillStyle = glow; g.fillRect(-14, 0, w + 28, hor + 2);
    if (TH.fx === 'aurora' && !REDUCED) {                              // ribbons of northern light drifting across the sky
      g.save(); g.globalCompositeOperation = 'lighter';
      for (let k = 0; k < 3; k++) {
        const base = hor * (0.2 + k * 0.13), amp = hor * (0.07 + k * 0.02), fr = 2.2 + k * 0.7, ph = now / (3400 + k * 900), th = hor * 0.24, col = k === 0 ? '56,225,255' : k === 1 ? '166,107,255' : '44,242,176';
        const gg = g.createLinearGradient(0, base - amp, 0, base + th + amp);
        gg.addColorStop(0, 'rgba(' + col + ',0)'); gg.addColorStop(0.35, 'rgba(' + col + ',.22)'); gg.addColorStop(1, 'rgba(' + col + ',0)');
        g.fillStyle = gg; g.beginPath();
        for (let i = 0; i <= 16; i++) { const x = (i / 16) * (w + 28) - 14, y = base + Math.sin(i / 16 * fr * 6.283 + ph * 6.283) * amp; if (i === 0) g.moveTo(x, y); else g.lineTo(x, y); }
        for (let i = 16; i >= 0; i--) g.lineTo((i / 16) * (w + 28) - 14, base + th + Math.sin(i / 16 * fr * 6.283 + ph * 6.283 + 0.6) * amp * 0.8);
        g.closePath(); g.fill();
      }
      g.restore();
    } else if (TH.fx === 'sun') {                                      // a striped sun setting behind the skyline
      const sr = Math.min(hor * 0.62, w * 0.22), sx = cx, sy = hor * 0.7;
      const halo = g.createRadialGradient(sx, sy, sr * 0.6, sx, sy, sr * 2.2); halo.addColorStop(0, 'rgba(255,90,160,.40)'); halo.addColorStop(1, 'rgba(255,90,160,0)');
      g.fillStyle = halo; g.fillRect(sx - sr * 2.2, sy - sr * 2.2, sr * 4.4, sr * 4.4);
      const sg2 = g.createLinearGradient(0, sy - sr, 0, sy + sr); sg2.addColorStop(0, '#ffe66a'); sg2.addColorStop(0.5, '#ff7a5a'); sg2.addColorStop(1, '#ff2f9a');
      g.fillStyle = sg2; g.beginPath(); g.arc(sx, sy, sr, 0, 6.3); g.fill();
      g.fillStyle = sky; for (let i = 0; i < 6; i++) g.fillRect(sx - sr - 1, sy + sr * (0.02 + i * 0.17) + Math.sin(now / 900 + i) * 1.2, sr * 2 + 2, 1.5 + i * 1.7);
    }
    if (!REDUCED) {                                                    // an aeroplane crossing the sky, and the odd shooting star
      const P = FX.plane || (FX.plane = { x: -2, wait: 6 }), M = FX.meteor || (FX.meteor = { t: -1, wait: 9 });
      if (P.x < -1) { P.wait -= dtS; if (P.wait <= 0) { P.dir = Math.random() < 0.5 ? 1 : -1; P.x = P.dir > 0 ? -0.05 : 1.05; P.y = 0.14 + Math.random() * 0.18; } }
      else {
        P.x += P.dir * dtS / 34; const px = P.x * w, py = P.y * hor + (P.x - 0.5) * hor * 0.04;
        if (P.x < -0.08 || P.x > 1.08) { P.x = -2; P.wait = 25 + Math.random() * 30; }
        else {
          g.save(); g.globalCompositeOperation = 'lighter';
          const fl = (now % 1300) < 90, rd = (now % 900) < 450;
          g.fillStyle = rd ? 'rgba(255,60,60,.95)' : 'rgba(255,60,60,.35)'; g.fillRect(px - 2, py - 1, 3, 3);
          g.fillStyle = fl ? 'rgba(255,255,255,1)' : 'rgba(180,200,230,.45)'; g.fillRect(px + 5 * P.dir, py, 2, 2);
          g.fillStyle = 'rgba(120,255,160,.7)'; g.fillRect(px + 13 * P.dir, py - 1, 2, 2);
          if (fl) { const gl = g.createRadialGradient(px + 5 * P.dir, py, 0, px + 5 * P.dir, py, 14); gl.addColorStop(0, 'rgba(255,255,255,.5)'); gl.addColorStop(1, 'rgba(255,255,255,0)'); g.fillStyle = gl; g.fillRect(px - 12, py - 14, 36, 28); }
          g.restore();
        }
      }
      if (M.t < 0) { M.wait -= dtS; if (M.wait <= 0) { M.t = 0; M.x = 0.15 + Math.random() * 0.7; M.y = 0.05 + Math.random() * 0.3; M.d = Math.random() < 0.5 ? 1 : -1; } }
      else {
        M.t += dtS / 0.7; if (M.t >= 1) { M.t = -1; M.wait = 7 + Math.random() * 14; }
        else {
          const mx = (M.x + M.d * M.t * 0.18) * w, my = (M.y + M.t * 0.22) * hor, tl = 46 * (1 - Math.abs(M.t - 0.4));
          const mg = g.createLinearGradient(mx, my, mx - M.d * tl, my - tl * 1.2); mg.addColorStop(0, 'rgba(255,255,255,' + (0.9 * (1 - M.t)).toFixed(3) + ')'); mg.addColorStop(1, 'rgba(255,255,255,0)');
          g.strokeStyle = mg; g.lineWidth = 1.8; g.beginPath(); g.moveTo(mx, my); g.lineTo(mx - M.d * tl, my - tl * 0.9); g.stroke();
        }
      }
    }
    SKYLINE.forEach((b) => {
      const bx = b.x * w, bw = b.w * w, bh = b.h * hor * 2.1;
      g.fillStyle = TH.bld; g.fillRect(bx, hor - bh, bw, bh + 1);
      if (bw > 14) for (let wy = hor - bh + 5; wy < hor - 6; wy += 7) for (let wx = bx + 4; wx < bx + bw - 4; wx += 6)
        if (hash(wx * 0.37 + wy * 1.7 + b.k * 50) > 0.84) { g.fillStyle = TH.win; g.fillRect(wx, wy, 2, 3); }
    });

    // ground and road
    const gr = g.createLinearGradient(0, hor, 0, h); gr.addColorStop(0, TH.ground[0]); gr.addColorStop(1, TH.ground[1]);
    g.fillStyle = gr; g.fillRect(-14, hor, w + 28, h - hor + 2);
    if (wxm === 'snow') { g.fillStyle = 'rgba(225,238,255,.16)'; g.fillRect(-14, hor, w + 28, h - hor + 2); }
    quad(-5.25, 5.25, -9, 140);
    const as = g.createLinearGradient(0, hor, 0, h); as.addColorStop(0, TH.asph[0]); as.addColorStop(1, TH.asph[1]);
    g.fillStyle = as; g.fill();
    if (E.wet) {                                                       // wet asphalt mirrors the sky glow
      const sh = g.createLinearGradient(0, hor, 0, h);
      sh.addColorStop(0, hexA(st.c, 0.30)); sh.addColorStop(0.5, 'rgba(120,160,220,.07)'); sh.addColorStop(1, 'rgba(120,160,220,.02)');
      quad(-5.25, 5.25, -9, 140); g.fillStyle = sh; g.fill();
    }
    g.fillStyle = 'rgba(234,240,247,.75)'; quad(-5.3, -5.12, -9, 140); g.fill(); quad(5.12, 5.3, -9, 140); g.fill();
    const off = FX.odo % 12;
    g.fillStyle = 'rgba(234,240,247,.55)';
    for (let q0 = -off - 12; q0 < 135; q0 += 12) {
      if (q0 + 5 < -8) continue;
      quad(-1.84, -1.66, q0, q0 + 5); g.fill(); quad(1.66, 1.84, q0, q0 + 5); g.fill();
    }
    if (W && W.ldw > 0) {                                              // lane departure: the line you are crossing flashes red
      const li = Math.max(-1, Math.min(1, Math.round(W.ey / 3.5))), xl = li * 3.5 + W.ldwSide * 1.75, fl = (Math.sin(now / 80) + 1) / 2;
      g.fillStyle = 'rgba(255,65,87,' + (0.3 + 0.55 * fl).toFixed(3) + ')'; quad(xl - 0.2, xl + 0.2, -8, 80); g.fill();
      g.fillStyle = 'rgba(255,65,87,' + (0.08 * W.ldw * fl).toFixed(3) + ')'; quad(xl - 1.6, xl + 1.6, -8, 60); g.fill();
    }

    // the other carriageway, a concrete median, then a guardrail on our side
    const band = (x, h0, h1, q0, q1) => {                             // a flat strip standing on the roadside: x across, h0..h1 metres high
      const a = Sx(q0), b = Sx(q1), y0 = Y(q0), y1 = Y(q1);
      g.beginPath(); g.moveTo(cx + (x - camX) * a, y0 - h0 * a); g.lineTo(cx + (x - camX) * b, y1 - h0 * b); g.lineTo(cx + (x - camX) * b, y1 - h1 * b); g.lineTo(cx + (x - camX) * a, y0 - h1 * a); g.closePath();
    };
    {
      quad(-14.6, -7.2, -9, 140); const as2 = g.createLinearGradient(0, hor, 0, h); as2.addColorStop(0, TH.asph[0]); as2.addColorStop(1, TH.asph[1]); g.fillStyle = as2; g.fill();
      if (E.wet) { quad(-14.6, -7.2, -9, 140); g.fillStyle = 'rgba(120,160,220,.06)'; g.fill(); }
      g.fillStyle = 'rgba(234,240,247,.6)'; quad(-14.6, -14.45, -9, 140); g.fill(); quad(-7.35, -7.2, -9, 140); g.fill();
      g.fillStyle = 'rgba(234,240,247,.45)'; for (let q0 = -off - 12; q0 < 135; q0 += 12) { if (q0 + 5 < -8) continue; quad(-11.05, -10.87, q0, q0 + 5); g.fill(); }
      const dtc = Math.min(dtS, 0.05);
      while (ONC.length < 16) ONC.push(newOnc({}, true));
      for (const o of ONC) {
        const was = o.q; o.q -= (Math.max(0, ds.ve) + o.v) * dtc;
        if (was > 0 && o.q <= 0 && ds.ve > 4) whoosh(clamp((ds.ve + o.v) / 90, 0.05, 0.4) * (o.type === 'truck' || o.type === 'bus' ? 1.3 : 1) * 0.5, -0.8, 0.9);
        if (o.q < -14) newOnc(o, false);
      }
      ONC.slice().sort((a, b) => b.q - a.q).forEach((o) => {
        if (o.q > 330) return;
        const s = Sx(o.q), by = Y(o.q), x = cx + ((o.lane ? -12.6 : -9.3) - camX) * s; if (x < -o.w * s * 2) return;
        if (wxm === 'fog') g.globalAlpha = clamp(1.3 - o.q / 80, 0.1, 1);
        carFront(g, x, by, o.w * s, o); g.globalAlpha = 1;
      });
      // median: a concrete barrier with amber reflectors that flick past
      const bg = g.createLinearGradient(0, hor, 0, h); bg.addColorStop(0, '#2c3446'); bg.addColorStop(1, '#4a566c');
      band(-6.3, 0, 0.85, -8, 140); g.fillStyle = bg; g.fill();
      g.strokeStyle = 'rgba(200,215,235,.35)'; g.lineWidth = 1.2; g.beginPath();
      { const a = Sx(-8), b = Sx(140); g.moveTo(cx + (-6.3 - camX) * a, Y(-8) - 0.85 * a); g.lineTo(cx + (-6.3 - camX) * b, Y(140) - 0.85 * b); } g.stroke();
      const mo = FX.odo % 12;
      for (let q = -mo - 12; q < 110; q += 12) { if (q < -6) continue; const sq = Sx(q), yq = Y(q), rx0 = cx + (-6.3 - camX) * sq; g.fillStyle = 'rgba(8,12,18,.45)'; g.fillRect(rx0 - sq * 0.02, yq - 0.85 * sq, Math.max(1, sq * 0.04), 0.85 * sq);
        g.save(); g.globalCompositeOperation = 'lighter'; g.fillStyle = 'rgba(255,176,40,.9)'; g.fillRect(rx0 - sq * 0.07, yq - 0.7 * sq, sq * 0.14, sq * 0.1); g.restore(); }
      // guardrail on the right with posts and white reflectors
      band(5.75, 0.48, 0.72, -8, 140); g.fillStyle = '#9aa6b8'; g.fill();
      band(5.75, 0.5, 0.54, -8, 140); g.fillStyle = 'rgba(255,255,255,.35)'; g.fill();
      const go = FX.odo % 4;
      for (let q = -go - 4; q < 100; q += 4) { if (q < -6) continue; const sq = Sx(q), yq = Y(q); g.fillStyle = '#3a4350'; g.fillRect(cx + (5.75 - camX) * sq - sq * 0.05, yq - 0.72 * sq, Math.max(1, sq * 0.1), 0.72 * sq); }
      const ro = FX.odo % 16;
      g.save(); g.globalCompositeOperation = 'lighter';
      for (let q = -ro - 16; q < 130; q += 16) { if (q < -6) continue; const sq = Sx(q), yq = Y(q); const gl = g.createRadialGradient(cx + (5.75 - camX) * sq, yq - 0.6 * sq, 0, cx + (5.75 - camX) * sq, yq - 0.6 * sq, Math.max(4, sq * 0.5)); gl.addColorStop(0, 'rgba(255,255,255,.9)'); gl.addColorStop(1, 'rgba(255,255,255,0)'); g.fillStyle = gl; g.fillRect(cx + (5.75 - camX) * sq - sq * 0.5, yq - 0.6 * sq - sq * 0.5, sq, sq); }
      g.restore();
    }

    // roadside buildings, then lamp posts
    const bOff = FX.odo % 26, bi0 = Math.floor(FX.odo / 26);
    for (let k = 7; k >= -1; k--) {
      const q = k * 26 - bOff; if (q < -8) continue;
      for (let side = -1; side <= 1; side += 2) {
        const id = (bi0 + k) * 2 + (side > 0 ? 1 : 0), hh = 7 + hash(id) * 14, bw2 = 7 + hash(id + 9) * 4, edge = side < 0 ? 16.5 : 8.2;
        const s = Sx(q), x0 = cx + (side * (edge + bw2 / 2) - bw2 / 2 - camX) * s, y0 = Y(q);
        g.fillStyle = '#0a1018'; g.fillRect(x0, y0 - hh * s, bw2 * s, hh * s);
        g.fillStyle = 'rgba(255,255,255,.035)'; g.fillRect(x0, y0 - hh * s, bw2 * s, Math.max(1, s * 0.25));
        if (s > 5) for (let wy = 2; wy < hh - 1; wy += 3) for (let wx = 0.8; wx < bw2 - 1; wx += 2.2)
          if (hash(id * 7 + wy * 3.3 + wx * 5.1) > 0.62) { g.fillStyle = 'rgba(255,208,130,.34)'; g.fillRect(x0 + wx * s, y0 - (wy + 1.3) * s, 1.1 * s, 1.5 * s); }
      }
    }
    if (W && W.limitNext && W.limitNext.nextAt) {                       // roadside speed-limit sign, seen from far away
      const q = W.limitNext.nextAt - W.se;
      if (q > 4 && q < 140) {
        const s = Sx(q), y0 = Y(q), sx = cx + (7.2 - camX) * s, r = Math.max(8, 1.9 * s), top = y0 - 4.4 * s;
        g.strokeStyle = '#4a5568'; g.lineWidth = Math.max(1, s * 0.14); g.beginPath(); g.moveTo(sx, y0); g.lineTo(sx, top + r); g.stroke();
        g.fillStyle = '#f4f6fb'; g.beginPath(); g.arc(sx, top, r, 0, 6.3); g.fill();
        g.strokeStyle = '#e5243b'; g.lineWidth = Math.max(2, r * 0.26); g.beginPath(); g.arc(sx, top, r * 0.82, 0, 6.3); g.stroke();
        g.fillStyle = '#10141c'; g.font = '700 ' + Math.round(r * 0.95) + 'px Oxanium, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
        g.fillText(String(W.limitNext.nextV), sx, top + r * 0.06); g.textBaseline = 'alphabetic';
      }
    }
    for (let k = Math.floor((FX.odo - 20) / 900); k <= Math.floor((FX.odo + 300) / 900); k++) {   // overhead sign gantry every 900 m
      const q = k * 900 + 420 - FX.odo; if (q < 2 || q > 300) continue;
      const s = Sx(q), y0 = Y(q), xl = cx + (-6.9 - camX) * s, xr = cx + (6.7 - camX) * s, bt = y0 - 6.4 * s, bh = 0.55 * s;
      g.fillStyle = '#2b3342'; g.fillRect(xl - 0.2 * s, bt, 0.4 * s, 6.4 * s); g.fillRect(xr - 0.2 * s, bt, 0.4 * s, 6.4 * s); g.fillRect(xl - 0.2 * s, bt, xr - xl + 0.4 * s, bh);
      const txt = [['Airport', '12 km'], ['City centre', '25 km'], ['Rest area', '2 km'], ['Toll plaza', '5 km']][((k % 4) + 4) % 4];
      [[-4.2, txt[0]], [1.9, txt[1]]].forEach(([x0, t]) => {
        const px = cx + (x0 - camX) * s, pw = 5.4 * s, ph = 2.1 * s, py = bt + bh;
        g.fillStyle = '#0a6b47'; g.fillRect(px, py, pw, ph); g.strokeStyle = 'rgba(255,255,255,.85)'; g.lineWidth = Math.max(1, 0.08 * s); g.strokeRect(px + 0.1 * s, py + 0.1 * s, pw - 0.2 * s, ph - 0.2 * s);
        if (s > 3.2) { g.fillStyle = '#fff'; g.font = '700 ' + Math.round(0.9 * s) + 'px Barlow Condensed, system-ui, sans-serif'; g.textAlign = 'center'; g.fillText(t, px + pw / 2, py + 1.35 * s); }
      });
      const lg = g.createLinearGradient(0, bt + bh, 0, bt + bh + 8 * s); lg.addColorStop(0, 'rgba(210,255,235,.16)'); lg.addColorStop(1, 'rgba(210,255,235,0)');
      g.fillStyle = lg; g.fillRect(xl, bt + bh, xr - xl, 8 * s);
    }
    const pOff = FX.odo % 30;
    for (let k = 4; k >= -1; k--) {
      const q = k * 30 - pOff + 4; if (q < -7) continue;
      const s = Sx(q), y0 = Y(q);
      for (let side = -1; side <= 1; side += 2) {
        const px = cx + (side * 6.3 - camX) * s, top = y0 - 6.4 * s;
        g.strokeStyle = '#2a3342'; g.lineWidth = Math.max(1, s * 0.16);
        g.beginPath(); g.moveTo(px, y0); g.lineTo(px, top); g.lineTo(px - side * 1.6 * s, top - 0.2 * s); g.stroke();
        const lx = px - side * 1.6 * s, rad = Math.max(6, s * 2.6);
        const lg = g.createRadialGradient(lx, top, 0, lx, top, rad);
        lg.addColorStop(0, 'rgba(255,226,160,.8)'); lg.addColorStop(0.25, 'rgba(255,226,160,.22)'); lg.addColorStop(1, 'rgba(255,226,160,0)');
        g.fillStyle = lg; g.fillRect(lx - rad, top - rad, rad * 2, rad * 2);
        if (E.wet && q > 10) {                                         // reflection streak on the wet road
          const rx0 = cx + (side * 3.4 - camX) * s, hh2 = Math.min(9 * s, 70), ww2 = Math.min(1.0 * s, 9), rg = g.createLinearGradient(0, y0, 0, y0 + hh2);
          rg.addColorStop(0, 'rgba(255,226,160,.22)'); rg.addColorStop(1, 'rgba(255,226,160,0)');
          g.fillStyle = rg; g.fillRect(rx0 - ww2 / 2, y0, ww2, hh2);
        }
      }
    }
    const haze = g.createLinearGradient(0, hor - 6, 0, hor + 90);
    haze.addColorStop(0, hexA(TH.sky[2], 0.72)); haze.addColorStop(1, hexA(TH.sky[2], 0));
    g.fillStyle = haze; g.fillRect(-14, hor - 6, w + 28, 96);

    // your headlights light the road ahead
    {
      const hy0 = Y(5), hy1 = Y(32), hcx = cx, hrx = 4.2 * Sx(14), hry = Math.max(8, (hy0 - hy1) / 2);
      g.save(); g.translate(hcx, (hy0 + hy1) / 2); g.scale(1, hry / hrx);
      const hg = g.createRadialGradient(0, 0, 0, 0, 0, hrx);
      hg.addColorStop(0, 'rgba(255,244,214,' + (E.wet ? 0.22 : 0.15) + ')'); hg.addColorStop(1, 'rgba(255,244,214,0)');
      g.fillStyle = hg; g.beginPath(); g.arc(0, 0, hrx, 0, 6.3); g.fill(); g.restore();
    }

    // radar cone and pulses on the road surface
    if (radarOn) {
      const half = 17 * Math.PI / 180, far = 105;
      const cg = g.createLinearGradient(0, Y(0), 0, Y(far)); cg.addColorStop(0, 'rgba(70,150,255,.20)'); cg.addColorStop(1, 'rgba(70,150,255,0)');
      g.fillStyle = cg; g.beginPath(); g.moveTo(cx, Y(0));
      g.lineTo(cx - far * Math.sin(half) * Sx(far * Math.cos(half)), Y(far * Math.cos(half)));
      g.lineTo(cx + far * Math.sin(half) * Sx(far * Math.cos(half)), Y(far * Math.cos(half))); g.closePath(); g.fill();
      for (let i = 0; i < 3; i++) {
        const p = ((now / 1700) + i / 3) % 1, r = 2 + p * (far - 2);
        g.strokeStyle = 'rgba(120,190,255,' + (0.5 * (1 - p)).toFixed(3) + ')'; g.lineWidth = 2; g.beginPath();
        for (let a = -half; a <= half + 1e-6; a += half / 8) { const qq = r * Math.cos(a), xx = r * Math.sin(a); const X = cx + xx * Sx(qq), Yy = Y(qq); if (a === -half) g.moveTo(X, Yy); else g.lineTo(X, Yy); }
        g.stroke();
      }
    }

    // stopping-distance line: where the car would stop if it braked this instant
    const stopD = ds.ve * 0.25 + ds.ve * ds.ve / 16;
    if (radarOn && ds.ve > 3 && stopD < 110) {
      const bad = hasLead && ds.d < stopD;
      g.fillStyle = bad ? 'rgba(255,65,87,.8)' : 'rgba(234,240,247,.38)'; quad(-1.9, 1.9, stopD, stopD + 0.7, true); g.fill();
      g.font = '600 12px Barlow, system-ui, sans-serif'; g.textAlign = 'left'; g.fillStyle = bad ? '#ff8a97' : '#8a98ab';
      const lx = Math.min(w - 118, cx + 2.1 * Sx(stopD) + 6);
      g.fillText('Stops here, ' + stopD.toFixed(0) + ' m', lx, Y(stopD) - 4);
    }

    // roadworks and broken-down cars: cones, a barrier with an arrow board, hazard triangle
    if (W) {
      for (const c of W.traffic) {
        if (!c.stalled) continue;
        const gp = c.s - (W.se + A.EGO_LEN);
        if (c.works) {
          if (gp > 330 || gp + c.len < -8) continue;
          const dirm = c.lane >= 1 ? -1 : 1, items = [];
          for (let q = Math.max(gp - 80, -7); q < gp; q += 8) { const t = (q - (gp - 80)) / 80; items.push([q, c.y - dirm * 1.65 + dirm * 3.3 * t]); }       // taper: cones lead you across to the open lane
          for (let q = Math.max(gp, -7); q < Math.min(gp + c.len, 190); q += 12) items.push([q, c.y + dirm * 1.65]);                                          // then a line of cones along the closed lane
          items.sort((a, b) => b[0] - a[0]);
          if (gp > 1 && gp < 260) {                                    // the barrier across the lane, with an arrow board and amber beacons
            const s = Sx(gp), by = Y(gp), x0 = cx + (c.y - 1.6 - camX) * s, bw = 3.2 * s;
            g.fillStyle = 'rgba(0,0,0,.4)'; g.fillRect(x0, by - 0.05 * s, bw, 0.12 * s);
            for (let k = 0; k < 8; k++) { g.fillStyle = k % 2 ? '#f4f6fb' : '#e5243b'; g.fillRect(x0 + bw * k / 8, by - 0.95 * s, bw / 8, 0.42 * s); }
            g.fillStyle = '#d8dde6'; g.fillRect(x0, by - 0.53 * s, bw, 0.2 * s);
            g.fillStyle = '#2a3342'; g.fillRect(x0 + 0.2 * s, by - 0.33 * s, 0.1 * s, 0.33 * s); g.fillRect(x0 + bw - 0.3 * s, by - 0.33 * s, 0.1 * s, 0.33 * s);
            const ax = x0 + bw / 2, aw = 2.3 * s, ah = 1.15 * s, ay = by - 1.1 * s - ah;
            g.fillStyle = '#10141c'; g.fillRect(ax - aw / 2, ay, aw, ah); g.strokeStyle = '#3a4352'; g.lineWidth = Math.max(1, 0.06 * s); g.strokeRect(ax - aw / 2, ay, aw, ah);
            g.fillStyle = '#2a3342'; g.fillRect(ax - 0.05 * s, ay + ah, 0.1 * s, 0.2 * s);
            const ph = (now / 220 | 0) % 4;
            g.save(); g.shadowColor = '#ffb020'; g.shadowBlur = Math.min(14, s * 0.5);
            for (let k = 0; k < 4; k++) { g.fillStyle = k <= ph ? '#ffb020' : '#3a2a08'; const cxk = ax - dirm * (0.7 - k * 0.45) * s; g.beginPath(); g.moveTo(cxk - dirm * 0.18 * s, ay + 0.2 * s); g.lineTo(cxk + dirm * 0.18 * s, ay + ah / 2); g.lineTo(cxk - dirm * 0.18 * s, ay + ah - 0.2 * s); g.lineWidth = Math.max(1.5, 0.12 * s); g.strokeStyle = g.fillStyle; g.stroke(); }
            g.restore();
            const bl = (now / 300 | 0) % 2;
            g.save(); g.globalCompositeOperation = 'lighter';
            [x0 + 0.1 * s, x0 + bw - 0.1 * s].forEach((bx, i) => { const on = (i + bl) % 2 === 0, gl = g.createRadialGradient(bx, by - 1.05 * s, 0, bx, by - 1.05 * s, Math.max(5, 0.9 * s)); gl.addColorStop(0, on ? 'rgba(255,190,60,.95)' : 'rgba(255,190,60,.12)'); gl.addColorStop(1, 'rgba(255,190,60,0)'); g.fillStyle = gl; g.fillRect(bx - s, by - 2 * s, 2 * s, 2 * s); });
            g.restore();
            if (s > 7) for (let k = 0; k < 3; k++) {                    // workers in hi-vis vests behind the barrier
              const wq = gp + 12 + k * 5, ws = Sx(wq), wy = Y(wq), wx = cx + (c.y + (k - 1) * 0.9 - camX) * ws;
              g.fillStyle = '#10141c'; g.fillRect(wx - 0.12 * ws, wy - 0.8 * ws, 0.24 * ws, 0.8 * ws);
              g.fillStyle = '#ff8a1a'; rr(g, wx - 0.28 * ws, wy - 1.45 * ws, 0.56 * ws, 0.7 * ws, 0.12 * ws); g.fill();
              g.fillStyle = '#f4e84a'; g.fillRect(wx - 0.28 * ws, wy - 1.2 * ws, 0.56 * ws, 0.08 * ws);
              g.fillStyle = '#f2d4b0'; g.beginPath(); g.arc(wx, wy - 1.62 * ws, 0.17 * ws, 0, 6.3); g.fill();
              g.fillStyle = '#ffd23a'; g.beginPath(); g.arc(wx, wy - 1.68 * ws, 0.19 * ws, Math.PI, 0); g.fill();
            }
          }
          items.forEach(([q, x]) => {
            const s = Sx(q), y0 = Y(q), px = cx + (x - camX) * s;
            g.fillStyle = 'rgba(0,0,0,.35)'; g.fillRect(px - 0.2 * s, y0 - 0.03 * s, 0.4 * s, 0.07 * s);
            g.fillStyle = '#ff7a1a'; g.beginPath(); g.moveTo(px - 0.17 * s, y0); g.lineTo(px + 0.17 * s, y0); g.lineTo(px + 0.05 * s, y0 - 0.75 * s); g.lineTo(px - 0.05 * s, y0 - 0.75 * s); g.closePath(); g.fill();
            g.fillStyle = '#f4f6fb'; g.fillRect(px - 0.1 * s, y0 - 0.45 * s, 0.2 * s, 0.1 * s);
            g.save(); g.globalCompositeOperation = 'lighter'; const gg = g.createRadialGradient(px, y0 - 0.4 * s, 0, px, y0 - 0.4 * s, Math.max(3, 0.7 * s)); gg.addColorStop(0, 'rgba(255,140,40,.35)'); gg.addColorStop(1, 'rgba(255,140,40,0)'); g.fillStyle = gg; g.fillRect(px - s, y0 - 1.2 * s, 2 * s, 1.6 * s); g.restore();
          });
        } else if (c.hazard) {
          const q = gp - 30; if (q < 1 || q > 200) continue;
          const s = Sx(q), y0 = Y(q), px = cx + (c.y - camX) * s, tw = 0.9 * s;
          g.fillStyle = 'rgba(0,0,0,.35)'; g.fillRect(px - tw / 2, y0 - 0.03 * s, tw, 0.07 * s);
          g.strokeStyle = '#e5243b'; g.lineWidth = Math.max(1.5, 0.12 * s); g.beginPath(); g.moveTo(px - tw / 2, y0); g.lineTo(px + tw / 2, y0); g.lineTo(px, y0 - 0.8 * s); g.closePath(); g.stroke();
          g.fillStyle = 'rgba(229,36,59,.25)'; g.fill();
        }
      }
    }

    // the rest of the traffic (the car your ECU is watching is drawn below, with its lock)
    if (W) {
      for (const c of W.traffic) {                                      // a car overtaking you, or one you overtake, whooshes past
        const rel = c.s + c.len / 2 - (W.se + A.EGO_LEN / 2), lat = c.y - W.ey;
        if (c._rel !== undefined && c._rel * rel < 0 && Math.abs(rel - c._rel) < 8 && Math.abs(lat) < 6.5 && Math.abs(lat) > 1.2) {
          const dv = Math.abs(c.v - ds.ve); if (dv > 2.5) whoosh(clamp(dv / 25, 0.05, 0.35) * (c.type === 'truck' || c.type === 'bus' ? 1.4 : 1) * 0.5, clamp(lat / 4, -1, 1), 0.8);
        }
        c._rel = rel;
      }
      const list = W.traffic.filter((c) => { const gp = c.s - (W.se + A.EGO_LEN); return !c.works && gp > -0.5 && gp < 190 && !(hasLead && c.id === W.cipv); }).sort((a, b) => b.s - a.s);
      for (const c of list) {
        const gp = c.s - (W.se + A.EGO_LEN), sc2 = Sx(gp), by2 = Y(gp), lx2 = cx + (c.y - W.ey) * sc2, bw2 = c.w * sc2;
        if (lx2 < -bw2 || lx2 > w + bw2) continue;
        if (wxm === 'fog') g.globalAlpha = clamp(1.25 - gp / 65, 0.08, 1);
        carRear(g, lx2, by2, bw2, { type: c.type, hue: c.hue, haz: c.hazard && (now / 450 | 0) % 2 === 0, glow: c.brakeLit ? 1 : 0, wet: E.wet, blink: c.dir && (Math.floor(now / 320) % 2 === 0) ? Math.sign(c.dir) : 0 });
        g.globalAlpha = 1;
      }
    }

    // object ahead
    let lead = null;
    if (hasLead) {
      if (!FX.hadTgt) FX.lockT = now;
      const d = Math.max(0, ds.d), s = Sx(d), by = Y(d), lx = cx + (T.x || 0) * s;
      const type = T.obj, brakeLit = performance.now() < S.leadBrakeUntil;
      // glowing road carpet between you and the object
      const al = 0.14 + 0.3 * ds.urg;
      const cg2 = g.createLinearGradient(0, Y(0), 0, by); cg2.addColorStop(0, hexA(st.c, 0)); cg2.addColorStop(1, hexA(st.c, al));
      g.fillStyle = cg2; quad(-1.5, 1.5, 0, d, true); g.fill();
      const ph = (now / 1000) * (0.9 + Math.min(1.6, ds.close / 6));
      for (let k = 0; k < 24; k++) {
        const qq = ((k + (ph % 1)) * 4.5);
        if (qq > d - 1.4) break;
        const fade = Math.min(1, (d - qq) / 10), sc = Sx(qq), yb = Y(qq), yt = Y(qq + 1.6);
        g.strokeStyle = hexA(st.c, (0.7 * fade).toFixed(3)); g.lineWidth = Math.max(1.2, sc * 0.1);
        g.beginPath(); g.moveTo(cx - 1.1 * sc, yb); g.lineTo(cx, yt); g.lineTo(cx + 1.1 * sc, yb); g.stroke();
      }
      if (type === 'ped') {
        const sc = s, bob = Math.sin(now / 130) * 0.05 * sc;
        g.fillStyle = 'rgba(0,0,0,.45)'; g.beginPath(); g.ellipse(lx, by, 0.5 * sc, 0.12 * sc, 0, 0, 6.3); g.fill();
        g.strokeStyle = '#1b2330'; g.lineWidth = Math.max(2, 0.2 * sc); g.lineCap = 'round';
        g.beginPath(); g.moveTo(lx - 0.14 * sc, by - 0.9 * sc); g.lineTo(lx - 0.14 * sc + bob * 2, by); g.moveTo(lx + 0.14 * sc, by - 0.9 * sc); g.lineTo(lx + 0.14 * sc - bob * 2, by); g.stroke();
        g.fillStyle = '#ffd24a'; rr(g, lx - 0.34 * sc, by - 1.5 * sc, 0.68 * sc, 0.72 * sc, 0.2 * sc); g.fill();
        g.fillStyle = '#f0c8a4'; g.beginPath(); g.arc(lx, by - 1.72 * sc, 0.2 * sc, 0, 6.3); g.fill();
        lead = { x: lx, top: by - 1.95 * sc, bot: by, w: 0.9 * sc };
      } else if (type === 'works') {
        lead = { x: lx, top: by - 1.3 * s, bot: by, w: 3.0 * s };
      } else {
        const lc = W && W.traffic.find((c) => c.id === W.cipv);
        const bw = (lc ? lc.w : type === 'truck' ? 2.5 : 1.85) * s;
        if (wxm === 'fog') g.globalAlpha = clamp(1.25 - d / 60, 0.12, 1);
        carRear(g, lx, by, bw, { type, hue: lc ? lc.hue : undefined, haz: lc && lc.hazard && (now / 450 | 0) % 2 === 0, glow: brakeLit ? 1 : 0, wet: E.wet, blink: lc && lc.dir && (Math.floor(now / 320) % 2 === 0) ? Math.sign(lc.dir) : 0 });
        g.globalAlpha = 1;
        lead = { x: lx, top: by - (BODYH[type] || 0.8) * bw, bot: by, w: Math.max(bw, 0.9 * s) };
      }
      FX.geo = { x: lx, y: by };
    }
    FX.hadTgt = hasLead;
    if (wxm === 'fog') {                                               // fog: the horizon dissolves, distant things fade (the radar is not affected)
      const fg = g.createLinearGradient(0, 0, 0, hor + (egoBy - hor) * 0.62);
      fg.addColorStop(0, hexA(TH.sky[1], 0.55)); fg.addColorStop(Math.max(0.05, (hor - 30) / (hor + (egoBy - hor) * 0.62)), hexA(TH.sky[2], 0.9)); fg.addColorStop(Math.min(0.98, hor / (hor + (egoBy - hor) * 0.62) + 0.06), 'rgba(200,215,235,.72)'); fg.addColorStop(1, 'rgba(200,215,235,0)');
      g.fillStyle = fg; g.fillRect(-14, 0, w + 28, hor + (egoBy - hor) * 0.62);
    }

    // target lock brackets and the gap label
    if (lead) {
      const k = 1 + 1.3 * Math.exp(-(now - FX.lockT) / 170), bx = lead.x, by2 = (lead.top + lead.bot) / 2;
      const hs = Math.max(lead.w * 0.78, 30) * k, hv = Math.max((lead.bot - lead.top) * 0.62, 28) * k, L = Math.min(hs, hv) * 0.42;
      g.save(); g.strokeStyle = st.c; g.lineWidth = 2.6; g.lineCap = 'round'; g.shadowColor = st.c; g.shadowBlur = 12;
      [[-1, -1], [1, -1], [-1, 1], [1, 1]].forEach(([sx2, sy]) => {
        const x0 = bx + sx2 * hs, y0 = by2 + sy * hv;
        g.beginPath(); g.moveTo(x0 - sx2 * L, y0); g.lineTo(x0, y0); g.lineTo(x0, y0 - sy * L); g.stroke();
      });
      g.restore();
      const l1 = ds.d.toFixed(1) + ' m', l2 = T.ttc !== null ? T.ttc.toFixed(1) + ' s' : '';
      g.font = '700 19px "Barlow Condensed", system-ui, sans-serif'; g.textAlign = 'center';
      const lw = Math.max(g.measureText(l1).width, l2 ? g.measureText(l2).width + 40 : 0) + 22;
      const ly = Math.max(52, by2 - hv - 40);
      g.fillStyle = 'rgba(8,12,18,.9)'; rr(g, bx - lw / 2, ly, lw, l2 ? 46 : 28, 10); g.fill();
      g.strokeStyle = st.c; g.lineWidth = 1.6; g.stroke();
      g.fillStyle = '#eaf0f7'; g.fillText(l1, bx, ly + 20);
      if (W && W.acc.on && W.acc.state === 'follow') { g.fillStyle = '#3ddc97'; g.font = '700 12px Barlow, system-ui, sans-serif'; g.fillText('ACC LOCKED ON', bx, ly - 6); g.font = '700 19px "Barlow Condensed", system-ui, sans-serif'; }
      if (l2) { g.fillStyle = st.c; g.font = '600 14px Barlow, system-ui, sans-serif'; g.fillText('TTC ' + l2, bx, ly + 38); }
    }

    g.restore();                                                       // end of the swaying world

    // your car
    const brakeOn = ds.dec > 0.6 || ds.req > 0.1;
    const dive = clamp(ds.dec / 9, 0, 1) * 5, rock = dm === 4 && !REDUCED ? (Math.random() - 0.5) * 1.6 : 0;
    const yaw = W ? clamp(W.evy * 0.035, -0.1, 0.1) : 0, egoBlink = W && W.blink && (Math.floor(now / 340) % 2 === 0) ? W.blink : 0;
    if (!cab) {
    g.save(); g.translate(cx + rock, egoBy + dive); g.rotate(yaw); g.translate(-(cx + rock), -(egoBy + dive));
    carRear(g, cx + rock, egoBy + dive, carW, { ego: true, glow: brakeOn ? 1 : 0, wet: E.wet, blink: egoBlink });
    g.restore();
    } else drawCockpit(g, w, h, hor, now, ds, W, st, brakeOn, egoBlink, wxm);
    if (!cab && !REDUCED && ds.dec > 4.5 && ds.ve > 3) { FX.smoke += dtS * 46; while (FX.smoke >= 1) { FX.smoke -= 1; spawnSmoke(cx, egoBy + dive, carW); } }

    // impact, shield ring, particles
    if (FX.impact && FX.geo) { spawnDebris(FX.geo.x, FX.geo.y - carW * 0.2, 90); FX.flash = 1; FX.shake = 26; FX.impact = false; }
    if (FX.shield > 0) {
      const p = 1 - FX.shield, rx2 = (0.15 + p * 0.85) * w * 0.55;
      g.strokeStyle = 'rgba(61,220,151,' + (0.8 * FX.shield).toFixed(3) + ')'; g.lineWidth = 5 * FX.shield + 1;
      g.beginPath(); g.ellipse(cx, Y(0) + 8, rx2, rx2 * 0.22, 0, 0, 6.3); g.stroke();
    }
    stepParts(g, dtS);

    // speed lines
    if (!REDUCED && ds.ve > 8) {
      const a = clamp((ds.ve - 8) / 26, 0, 1) * 0.2, vy = hor + 6;
      g.lineWidth = 1.4;
      for (let i = 0; i < 26; i++) {
        const ang = Math.PI * (0.06 + 0.88 * hash(i * 3.1)), p = ((now / 700) * (0.5 + ds.ve / 30) + hash(i * 1.7)) % 1;
        const r0 = 40 + p * w * 0.9, r1 = r0 + 20 + p * 90;
        g.strokeStyle = 'rgba(190,215,255,' + (a * (1 - p)).toFixed(3) + ')';
        g.beginPath(); g.moveTo(cx + Math.cos(ang) * r0, vy + Math.sin(ang) * r0 * 0.9); g.lineTo(cx + Math.cos(ang) * r1, vy + Math.sin(ang) * r1 * 0.9); g.stroke();
      }
    }
    // weather
    if (wxm === 'rain' || wxm === 'storm') {
      const st2 = wxm === 'storm';
      g.fillStyle = st2 ? 'rgba(4,7,14,.38)' : 'rgba(6,10,16,.22)'; g.fillRect(0, 0, w, hor);
      if (!REDUCED) {
        g.strokeStyle = st2 ? 'rgba(190,210,240,.38)' : 'rgba(175,200,235,.30)'; g.lineWidth = st2 ? 1.3 : 1.1; g.beginPath();
        const fall = 0.7 + ds.ve / 40, n = st2 ? 300 : 150;
        for (let i = 0; i < n; i++) {
          const sp = 0.55 + hash(i * 1.9) * 0.7, x = (hash(i * 3.3) * (w + 60) - 20 + now * (st2 ? 0.11 : 0.05) * sp) % (w + 60), y = (hash(i * 7.7) * h + now * 0.62 * sp * fall) % (h + 20) - 10;
          g.moveTo(x, y); g.lineTo(x - (st2 ? 6.5 : 3.5) * fall, y + 13 * sp);
        }
        g.stroke();
        if (hor < h) {                                                // splashes where the drops hit the road
          g.strokeStyle = 'rgba(200,220,245,.22)'; g.lineWidth = 1; g.beginPath();
          for (let i = 0; i < 26; i++) { const p = ((now / 380) + hash(i * 2.3)) % 1, x = hash(i * 5.1) * w, y = hor + 20 + hash(i * 8.9) * (h - hor - 40); g.moveTo(x + 2 + p * 7, y); g.ellipse(x, y, 2 + p * 7, (2 + p * 7) * 0.3, 0, 0, 6.3); }
          g.stroke();
        }
      }
      if (st2) {                                                      // lightning: a jagged bolt, a double flash, thunder a moment later
        if (!FX.nextBolt) FX.nextBolt = now + 3000;
        if (now > FX.nextBolt && FX.boltT === undefined || (FX.boltT !== undefined && now - FX.boltT > 400 && now > FX.nextBolt)) {
          FX.boltT = now; FX.nextBolt = now + 4500 + Math.random() * 7000; FX.boltX = 0.15 + Math.random() * 0.7;
          FX.boltPts = [[FX.boltX, 0]]; let bx = FX.boltX, by0 = 0; while (by0 < 0.95) { by0 += 0.07 + Math.random() * 0.08; bx += (Math.random() - 0.5) * 0.1; FX.boltPts.push([bx, by0]); }
          setTimeout(sfxThunder, 350 + Math.random() * 1700);
        }
        const bt = FX.boltT !== undefined ? now - FX.boltT : 1e9, fl = bt < 70 ? 1 : bt < 120 ? 0.15 : bt < 200 ? 0.7 : bt < 280 ? 0.2 : 0;
        if (fl > 0 && !REDUCED) {
          g.fillStyle = 'rgba(205,220,255,' + (0.3 * fl).toFixed(3) + ')'; g.fillRect(0, 0, w, h);
          g.save(); g.globalCompositeOperation = 'lighter'; g.strokeStyle = 'rgba(235,240,255,' + fl.toFixed(2) + ')'; g.shadowColor = '#9db8ff'; g.shadowBlur = 18; g.lineWidth = 2.4; g.beginPath();
          FX.boltPts.forEach((pt, k) => { const X = pt[0] * w, Y2 = pt[1] * hor; if (k === 0) g.moveTo(X, Y2); else g.lineTo(X, Y2); }); g.stroke(); g.restore();
        }
      }
    } else if (wxm === 'snow' && !REDUCED) {
      g.fillStyle = 'rgba(210,225,245,.10)'; g.fillRect(0, 0, w, hor);
      g.fillStyle = 'rgba(245,250,255,.85)';
      for (let i = 0; i < 170; i++) {
        const sp = 0.5 + hash(i * 1.9) * 0.8, z = 0.5 + hash(i * 4.7), x = (hash(i * 3.3) * (w + 40) + Math.sin(now / 1100 + i) * 14 * sp - ds.ve * 0.4 * 0) % (w + 40), y = (hash(i * 7.7) * h + now * 0.07 * sp * z) % h;
        g.globalAlpha = 0.35 + 0.5 * hash(i * 9.1); g.beginPath(); g.arc(x, y, 0.9 + z * 1.5, 0, 6.3); g.fill();
      }
      g.globalAlpha = 1;
    }
    if (wxm !== 'clear' && wxm !== 'rain' && radarOn) {                 // a note on what the radar can still do
      const msg = wxm === 'fog' ? 'FOG - camera sees 60 m, radar unaffected' : wxm === 'storm' ? 'STORM - wet road, longer braking distance' : 'SNOW - slippery road, longer braking distance';
      g.font = '700 12px Barlow, system-ui, sans-serif'; g.textAlign = 'center'; const tw3 = g.measureText(msg).width + 22;
      g.fillStyle = 'rgba(8,12,18,.72)'; rr(g, cx - tw3 / 2, h - 30, tw3, 22, 11); g.fill(); g.fillStyle = '#cfe0f5'; g.fillText(msg, cx, h - 15);
    }
    if (W && E.phase === 'run') {                                      // road-event banners and the flashing wash of an emergency vehicle
      let msg = null, col = '#ffb020', flash = false;
      const amb = W.ambD;
      if (amb !== null && amb !== undefined && amb > -3) {
        msg = 'AMBULANCE ' + Math.max(0, Math.round(amb)) + ' m BEHIND - MOVE OVER'; flash = true;
        if (!REDUCED && amb < 70) { const ph = (now / 120 | 0) % 4 < 2; g.fillStyle = ph ? 'rgba(255,40,60,' + (0.07 * (1 - Math.max(0, amb) / 70)).toFixed(3) + ')' : 'rgba(60,130,255,' + (0.07 * (1 - Math.max(0, amb) / 70)).toFixed(3) + ')'; g.fillRect(0, 0, w, h); }
      } else {
        let best = null;
        for (const c of W.traffic) { const gp = c.s - (W.se + A.EGO_LEN); if (c.stalled && gp > 0 && gp < 330 && Math.abs(c.y - W.ey) < 2.3 && (!best || gp < best.gp)) best = { c, gp }; }
        if (best) { msg = (best.c.works ? 'ROADWORKS ' + Math.round(best.gp) + ' m - LANE CLOSED' : 'BROKEN-DOWN CAR ' + Math.round(best.gp) + ' m AHEAD'); col = best.gp < 100 ? '#ff4157' : '#ffb020'; flash = best.gp < 100; }
      }
      if (msg) {
        g.font = '700 14px Barlow, system-ui, sans-serif'; g.textAlign = 'center';
        const tw4 = g.measureText(msg).width + 30, ty = cab ? h * 0.19 : 70, on = !flash || (now / 260 | 0) % 2 === 0;
        g.fillStyle = 'rgba(8,12,18,.86)'; rr(g, cx - tw4 / 2, ty, tw4, 28, 14); g.fill();
        g.strokeStyle = amb !== null && amb !== undefined && amb > -3 ? ((now / 200 | 0) % 2 ? '#ff4157' : '#4a9bff') : col; g.lineWidth = 2; g.stroke();
        g.fillStyle = on ? '#fff' : '#9aa6b6'; g.fillText(msg, cx, ty + 19);
      }
    }
    if (W) drawMirrors(g, w, now, W);
    // edge vignette
    const vg = g.createRadialGradient(cx, h * 0.55, h * 0.35, cx, h * 0.55, Math.max(w, h) * 0.75);
    vg.addColorStop(0, 'rgba(0,0,0,0)'); vg.addColorStop(1, 'rgba(0,0,0,.5)');
    g.fillStyle = vg; g.fillRect(0, 0, w, h);

    // status text when the radar is not delivering
    if (!radarOn) {
      g.fillStyle = 'rgba(6,9,13,.55)'; g.fillRect(0, 0, w, h);
      g.fillStyle = st.c; g.font = '700 24px "Barlow Condensed", system-ui'; g.textAlign = 'center';
      g.fillText(dm === 6 ? 'No radar signal' : 'Waiting for the ECU', cx, hor + (h - hor) * 0.35);
    }
    g.restore();

  }

  const flashEl = $('flash');
  function fxDecay(dtS, dm) {
    FX.shake = Math.max(dm === 4 ? 1.6 : 0, FX.shake - dtS * 60);
    FX.flash = Math.max(0, FX.flash - dtS * 2.4);
    FX.shield = Math.max(0, FX.shield - dtS * 1.1);
    flashEl.style.opacity = (FX.flash * 0.55).toFixed(3);
  }

  /* ------------------------------ radar scope ------------------------ */
  const scv = $('scope'), sg = scv.getContext('2d');
  let SW = 0, SH = 0;
  function drawScope(dtS, now, dm) {
    const g = sg, w = SW, h = SH, st = stateOf(dm), T = S.tgt, ds = S.disp;
    g.clearRect(0, 0, w, h);
    const apx = w / 2, apy = h - 26, R = Math.min(h - 50, (w / 2 - 14) / 0.87), FOV = 60 * Math.PI / 180;
    const P = (r, th) => [apx + r * Math.sin(th), apy - r * Math.cos(th)];
    const radarOn = dm !== 6 && dm !== -2;
    // fan
    const bg = g.createRadialGradient(apx, apy, 10, apx, apy, R);
    bg.addColorStop(0, '#0b1823'); bg.addColorStop(1, '#070d14');
    g.fillStyle = bg; g.beginPath(); g.moveTo(apx, apy); g.arc(apx, apy, R, -Math.PI / 2 - FOV, -Math.PI / 2 + FOV); g.closePath(); g.fill();
    g.strokeStyle = '#1a2736'; g.lineWidth = 1.2; g.stroke();
    // beam cone
    const half = 17 * Math.PI / 180;
    g.fillStyle = radarOn ? 'rgba(70,150,255,.07)' : 'rgba(167,139,250,.05)';
    g.beginPath(); g.moveTo(apx, apy); g.arc(apx, apy, R, -Math.PI / 2 - half, -Math.PI / 2 + half); g.closePath(); g.fill();
    // rings and spokes
    g.font = '11.5px Barlow, system-ui, sans-serif'; g.textAlign = 'left';
    [10, 25, 50, 100].forEach((m) => {
      const r = Math.sqrt(m / 100) * R;
      g.strokeStyle = '#1b2a3b'; g.lineWidth = 1; g.beginPath(); g.arc(apx, apy, r, -Math.PI / 2 - FOV, -Math.PI / 2 + FOV); g.stroke();
      const p = P(r, FOV); g.fillStyle = '#5d6e84'; g.fillText(m + ' m', p[0] + 6, p[1] + 3);
    });
    g.strokeStyle = '#142030';
    for (let a = -60; a <= 60; a += 15) { const p = P(R, a * Math.PI / 180); g.beginPath(); g.moveTo(apx, apy); g.lineTo(p[0], p[1]); g.stroke(); }
    // sweep
    if (radarOn) {
      const ph = now / 1000 * (Math.PI * 2 / 3.4), th = Math.sin(ph) * FOV * 0.95, dir = Math.cos(ph) >= 0 ? 1 : -1;
      for (let i = 0; i < 48; i++) {
        const t2 = th - dir * i * 0.0125, p = P(R, t2);
        g.strokeStyle = 'rgba(90,170,255,' + (0.26 * (1 - i / 48)).toFixed(3) + ')'; g.lineWidth = 3.5;
        g.beginPath(); g.moveTo(apx, apy); g.lineTo(p[0], p[1]); g.stroke();
      }
      S.sweep = th;
    }
    // path the object has taken
    const bearing = (x, d) => clamp(Math.atan2(x, Math.max(d, 1)) * 2.2, -FOV * 0.92, FOV * 0.92);
    const Wd = worldNow();
    if (radarOn && Wd) {                                                 // every vehicle the radar can see; the ECU only uses the one in your path
      for (const c of Wd.traffic) {
        const gp = c.s - (Wd.se + A.EGO_LEN); if (gp < 1 || gp > 100) continue;
        const p = P(Math.sqrt(gp / 100) * R, bearing(c.y - Wd.ey, gp)), mine = c.id === Wd.cipv;
        if (mine) continue;
        g.fillStyle = 'rgba(160,184,214,.22)'; g.beginPath(); g.arc(p[0], p[1], 8, 0, 6.3); g.fill();
        g.fillStyle = '#9db4d0'; rr(g, p[0] - 3, p[1] - 4.5, 6, 9, 2); g.fill();
      }
    }
    if (radarOn) {
      const tr = S.trail;
      for (let i = 0; i < tr.length; i += 2) {
        const pnt = tr[i], r = Math.sqrt(clamp(pnt.d, 0, 100) / 100) * R, p = P(r, bearing(pnt.x, pnt.d));
        g.fillStyle = hexA(st.c.length === 7 ? st.c : '#aab6c6', (0.08 + 0.4 * i / tr.length).toFixed(3));
        g.beginPath(); g.arc(p[0], p[1], 2.2, 0, 6.3); g.fill();
      }
      if (T.tgt && T.d !== null) {
        const d = ds.d, r = Math.sqrt(clamp(d, 0, 100) / 100) * R, th = bearing(T.x || 0, d), p = P(r, th);
        const near = S.sweep === undefined ? 0 : Math.exp(-Math.pow((S.sweep - th) / 0.14, 2));
        const pulse = (now / 700) % 1;
        g.strokeStyle = hexA(st.c, (0.7 * (1 - pulse)).toFixed(3)); g.lineWidth = 2;
        g.beginPath(); g.arc(p[0], p[1], 8 + pulse * 22, 0, 6.3); g.stroke();
        const bl = g.createRadialGradient(p[0], p[1], 0, p[0], p[1], 20 + 10 * near);
        bl.addColorStop(0, hexA(st.c, 0.9)); bl.addColorStop(0.35, hexA(st.c, 0.3)); bl.addColorStop(1, hexA(st.c, 0));
        g.fillStyle = bl; g.beginPath(); g.arc(p[0], p[1], 20 + 10 * near, 0, 6.3); g.fill();
        g.fillStyle = '#fff'; g.beginPath(); g.arc(p[0], p[1], 3.6, 0, 6.3); g.fill();
        // closing-speed arrow toward your car
        if (ds.close > 0.5) {
          const L = clamp(ds.close * 3.2, 10, 46), ex = p[0], ey = p[1] + L;
          g.strokeStyle = hexA(st.c, 0.9); g.lineWidth = 2.2; g.beginPath(); g.moveTo(ex, p[1] + 12); g.lineTo(ex, ey + 12); g.stroke();
          g.beginPath(); g.moveTo(ex - 5, ey + 5); g.lineTo(ex, ey + 13); g.lineTo(ex + 5, ey + 5); g.stroke();
        }
        g.font = '700 16px "Barlow Condensed", system-ui, sans-serif'; g.textAlign = 'left'; g.fillStyle = '#eaf0f7';
        g.fillText(d.toFixed(1) + ' m', p[0] + 14, p[1] - 10);
      }
    } else {
      for (let i = 0; i < 160; i++) { const r = Math.random() * R, th = (Math.random() * 2 - 1) * FOV, p = P(r, th); g.fillStyle = 'rgba(167,139,250,' + (Math.random() * 0.35).toFixed(2) + ')'; g.fillRect(p[0], p[1], 2, 2); }
      g.fillStyle = st.c; g.font = '700 24px "Barlow Condensed", system-ui'; g.textAlign = 'center';
      g.fillText(dm === 6 ? 'No signal' : 'ECU silent', apx, apy - R * 0.45);
    }
    // your car at the apex
    g.fillStyle = '#4a9bff'; rr(g, apx - 11, apy - 4, 22, 30, 6); g.fill();
    g.fillStyle = 'rgba(7,11,17,.7)'; rr(g, apx - 7, apy + 2, 14, 7, 3); g.fill();
  }

  /* ------------------------------ braking gauge ---------------------- */
  const GR = 112, gTicks = $('gTicks');
  $('gTrack').setAttribute('d', arcPath(GR, 150, 390));
  $('gRed').setAttribute('d', arcPath(GR, 150 + 240 * 0.8, 390));
  for (let v = 0; v <= 10; v += 1) {
    const ang = 150 + 24 * v, long = v % 2 === 0;
    const p0 = pol(long ? 88 : 94, ang), p1 = pol(100, ang);
    const l = document.createElementNS('http://www.w3.org/2000/svg', 'line');
    l.setAttribute('x1', p0[0]); l.setAttribute('y1', p0[1]); l.setAttribute('x2', p1[0]); l.setAttribute('y2', p1[1]);
    l.setAttribute('stroke', long ? '#6f7e93' : '#2a3342'); l.setAttribute('stroke-width', long ? 2.4 : 1.4); gTicks.appendChild(l);
    if (long) {
      const tp = pol(72, ang), t = document.createElementNS('http://www.w3.org/2000/svg', 'text');
      t.setAttribute('x', tp[0]); t.setAttribute('y', tp[1] + 4); t.setAttribute('text-anchor', 'middle'); t.setAttribute('font-size', 12); t.setAttribute('fill', '#6f7e93'); t.textContent = v; gTicks.appendChild(t);
    }
  }
  function updateGauge(d, dtS) {
    const v = clamp(spring(SPR.gauge, clamp(d.dec, 0, 10), dtS || 0.016, 120, 10), 0, 10.5), r = clamp(spring(SPR.req, clamp(d.req, 0, 10), dtS || 0.016, 200, 16), 0, 10.5);
    $('gFill').setAttribute('d', v > 0.04 ? arcPath(GR, 150, 150 + 24 * v + 0.6) : '');
    const a = 150 + 24 * r, t = pol(GR + 9, a), b1 = pol(GR + 24, a - 3.4), b2 = pol(GR + 24, a + 3.4);
    $('gReq').setAttribute('points', t.map((n) => n.toFixed(1)).join(',') + ' ' + b1.map((n) => n.toFixed(1)).join(',') + ' ' + b2.map((n) => n.toFixed(1)).join(','));
    $('gReq').style.opacity = d.req > 0.05 ? 1 : 0.25;
    $('gNum').textContent = (d.dec / 9.81).toFixed(2) + ' g';
    $('gSub').textContent = d.dec.toFixed(1) + ' m/s²';
  }

  /* ------------------------------ charts ----------------------------- */
  const CH = [
    { el: 'chSpeed', title: 'Speed (km/h)', max: 120, series: [{ k: 've', c: C.you, sc: 3.6, w: 2.4, fill: 1 }, { k: 'vo', c: C.world, sc: 3.6, w: 2, dash: [6, 5] }], fmt: (v) => v.toFixed(0) },
    { el: 'chGap', title: 'Gap to object (m)', max: 120, series: [{ k: 'd', c: C.world, w: 2.4, fill: 1 }], fmt: (v) => v.toFixed(0) },
    { el: 'chTtc', title: 'Time to collision (s)', max: 8, series: [{ k: 'ttc', c: C.world, w: 2.4 }], marks: TTC_MARKS, fmt: (v) => v.toFixed(0) },
    { el: 'chBrk', title: 'Braking (m/s²)', max: 8, series: [{ k: 'req', c: C.ecu, w: 2, dash: [5, 4] }, { k: 'dec', c: C.you, w: 2.4, fill: 1 }], strip: true, fmt: (v) => v.toFixed(0) }
  ];
  CH.forEach((c) => { const box = $(c.el); c.box = box; c.cv = box.querySelector('canvas'); c.ctx = c.cv.getContext('2d'); });

  const PADL = 46, PADR = 10;
  function tRange() { const last = S.hist.length ? S.hist[S.hist.length - 1].t : 0; const tmax = Math.max(WIN, last); return [tmax - WIN, tmax]; }

  function drawChart(c, tmin, tmax) {
    const g = c.ctx, w = c.w, h = c.h;
    g.clearRect(0, 0, w, h);
    const top = 22, bot = c.strip ? 40 : 6, pw = w - PADL - PADR, ph = h - top - bot;
    const X = (t) => PADL + (t - tmin) / WIN * pw;
    const Y = (v) => top + ph * (1 - clamp(v, 0, c.max) / c.max);
    g.font = '11px Barlow, system-ui, sans-serif'; g.textAlign = 'right';
    for (let i = 0; i <= 4; i++) {
      const v = c.max * i / 4, y = Y(v);
      g.strokeStyle = C.grid; g.lineWidth = 1; g.beginPath(); g.moveTo(PADL, y + .5); g.lineTo(w - PADR, y + .5); g.stroke();
      g.fillStyle = C.txt; g.fillText(c.fmt(v), PADL - 8, y + 4);
    }
    g.textAlign = 'left'; g.fillStyle = '#aab6c6'; g.font = '600 13px Barlow, system-ui, sans-serif'; g.fillText(c.title, PADL, 14);

    if (c.marks) c.marks.forEach((m) => {
      g.fillStyle = 'rgba(255,65,87,.07)'; g.fillRect(PADL, Y(m), pw, Y(0) - Y(m));
      g.setLineDash([5, 5]); g.strokeStyle = 'rgba(255,122,69,.6)'; g.lineWidth = 1.5; g.beginPath(); g.moveTo(PADL, Y(m)); g.lineTo(w - PADR, Y(m)); g.stroke(); g.setLineDash([]);
      g.fillStyle = '#ff9d6e'; g.textAlign = 'right'; g.font = '12px Barlow, system-ui, sans-serif'; g.fillText(m + ' s limit', w - PADR - 4, Y(m) - 5);
    });

    // find first visible index
    let i0 = S.hist.length; while (i0 > 0 && S.hist[i0 - 1].t >= tmin - 0.1) i0--;
    c.series.forEach((s) => {
      g.save(); g.beginPath(); g.rect(PADL, 0, pw, h); g.clip();
      g.lineWidth = s.w; g.strokeStyle = s.c; g.lineJoin = 'round'; g.setLineDash(s.dash || []);
      let pen = false, lastX = 0, firstX = 0;
      g.beginPath();
      for (let i = i0; i < S.hist.length; i++) {
        const p = S.hist[i], raw = p[s.k];
        if (raw === null || raw === undefined) { pen = false; continue; }
        const x = X(p.t), y = Y(raw * (s.sc || 1));
        if (!pen) { g.moveTo(x, y); pen = true; firstX = x; } else g.lineTo(x, y);
        lastX = x;
      }
      g.stroke(); g.setLineDash([]);
      if (s.fill && pen) {
        const grad = g.createLinearGradient(0, top, 0, top + ph);
        grad.addColorStop(0, s.c + '38'); grad.addColorStop(1, s.c + '00');
        g.lineTo(lastX, Y(0)); g.lineTo(firstX, Y(0)); g.closePath(); g.fillStyle = grad; g.fill();
      }
      g.restore();
    });

    // a pulsing dot rides the newest sample of every line
    if (S.hist.length) {
      const lp = S.hist[S.hist.length - 1], ph = (performance.now() / 900) % 1;
      c.series.forEach((s) => {
        const raw = lp[s.k]; if (raw === null || raw === undefined || lp.t < tmin) return;
        const x = X(lp.t), y = Y(raw * (s.sc || 1));
        g.fillStyle = s.c; g.globalAlpha = 0.35 * (1 - ph); g.beginPath(); g.arc(x, y, 4 + ph * 9, 0, 6.3); g.fill(); g.globalAlpha = 1;
        g.beginPath(); g.arc(x, y, 3.6, 0, 6.3); g.fill();
        g.strokeStyle = '#0d1117'; g.lineWidth = 1.5; g.stroke();
      });
    }

    if (c.strip) {   // state band + time axis
      const by = top + ph + 8;
      for (let i = Math.max(1, i0); i < S.hist.length; i++) {
        const a = S.hist[i - 1], b = S.hist[i];
        g.fillStyle = stateOf(b.mode).c; g.globalAlpha = 0.9;
        g.fillRect(X(a.t), by, Math.max(1, X(b.t) - X(a.t) + 0.6), 9);
      }
      g.globalAlpha = 1;
      g.fillStyle = C.txt; g.font = '11px Barlow, system-ui, sans-serif'; g.textAlign = 'center';
      for (let t = Math.ceil(tmin / 5) * 5; t <= tmax; t += 5) g.fillText(t + ' s', X(t), h - 6);
      g.textAlign = 'left'; g.fillText('State', 4, by + 8);
    }

    // hover crosshair
    if (S.hover !== null && S.hover >= tmin && S.hover <= tmax) {
      const x = X(S.hover);
      g.strokeStyle = 'rgba(234,240,247,.45)'; g.lineWidth = 1; g.beginPath(); g.moveTo(x + .5, top - 4); g.lineTo(x + .5, top + ph + 4); g.stroke();
      const p = nearest(S.hover);
      if (p) c.series.forEach((s) => {
        const raw = p[s.k]; if (raw === null || raw === undefined) return;
        g.fillStyle = s.c; g.strokeStyle = '#0d1117'; g.lineWidth = 2;
        g.beginPath(); g.arc(X(p.t), Y(raw * (s.sc || 1)), 4.5, 0, 6.3); g.fill(); g.stroke();
      });
    }
  }

  function nearest(t) {
    let best = null, bd = 1e9;
    for (let i = S.hist.length - 1; i >= 0; i--) {
      const dd = Math.abs(S.hist[i].t - t);
      if (dd < bd) { bd = dd; best = S.hist[i]; } else if (S.hist[i].t < t) break;
    }
    return bd < 0.4 ? best : null;
  }

  const tip = $('tip');
  CH.forEach((c) => {
    const move = (e) => {
      const r = c.cv.getBoundingClientRect(), [tmin] = tRange();
      const x = e.clientX - r.left;
      S.hover = tmin + clamp((x - PADL) / (r.width - PADL - PADR), 0, 1) * WIN;
      const p = nearest(S.hover);
      if (!p) { tip.style.opacity = 0; return; }
      const f = (v, u, dp) => (v === null || v === undefined ? '--' : v.toFixed(dp) + ' ' + u);
      const st = stateOf(p.mode);
      tip.innerHTML = '<b style="color:' + st.c + '">' + st.n + '</b> <span style="color:#6f7e93">at t = ' + p.t.toFixed(2) + ' s</span>' +
        '<div class="r">Your car <em>' + f(p.ve * 3.6, 'km/h', 0) + '</em></div>' +
        '<div class="r">Object <em>' + f(p.vo === null ? null : p.vo * 3.6, 'km/h', 0) + '</em></div>' +
        '<div class="r">Gap <em>' + f(p.d, 'm', 1) + '</em></div>' +
        '<div class="r">Time to collision <em>' + f(p.ttc, 's', 2) + '</em></div>' +
        '<div class="r">ECU request <em>' + f(p.req, 'm/s²', 1) + '</em></div>' +
        '<div class="r">Actual braking <em>' + f(p.dec, 'm/s²', 1) + '</em></div>';
      const tw = tip.offsetWidth, th = tip.offsetHeight;
      tip.style.left = Math.min(window.innerWidth - tw - 8, e.clientX + 16) + 'px';
      tip.style.top = Math.min(window.innerHeight - th - 8, e.clientY + 16) + 'px';
      tip.style.opacity = 1;
    };
    c.box.addEventListener('pointermove', move);
    c.box.addEventListener('pointerleave', () => { S.hover = null; tip.style.opacity = 0; });
  });

  /* ------------------------------ main loop -------------------------- */
  const el = {
    stateName: $('stateName'), stateSub: $('stateSub'), arc: $('arc'), ripple: $('ripple'),
    fGap: $('fGap'), fClose: $('fClose'), fObj: $('fObj'),
    dialFill: $('dialFill'), needle: $('needle'), dialNum: $('dialNum'),
    bReq: $('bReq'), bAct: $('bAct'), vReq: $('vReq'), vAct: $('vAct'),
    ttcMk: $('ttcMk'), ttcBig: $('ttcBig'),
    rpmFill: $('rpmFill'), dialGear: $('dialGear'), gapSec: $('gapSec'),
    gb: [...document.querySelectorAll('#gb i')],
    tt: { aeb: $('ttAeb'), fcw: $('ttFcw'), brk: $('ttBrk'), rad: $('ttRad'), abs: $('ttAbs'), wet: $('ttWet'), ecu: $('ttEcu') },
    tTrip: $('tTrip'), tAvg: $('tAvg'), tTime: $('tTime'), tG: $('tG'),
    hud: $('hud'), hLim: $('hLim'), hSp: $('hSp'), hGap: $('hGap'), hAcc: $('hAcc'), hAccT: $('hAccT'), hAccS: $('hAccS'),
    blL: $('blL'), blR: $('blR'), accMark: $('accMark'), accSet: $('accSet'), tAcc: $('tAcc'), bGap: $('bGap'), gapTxt: $('gapTxt'),
    nodes: [...document.querySelectorAll('#pipe .node')].map((n) => n.querySelector('i')),
    pSense: $('pSense'), pFilt: $('pFilt'), pTtc: $('pTtc'), pDec: $('pDec')
  };
  // write to the page only when something changed: layout work is the expensive part of a DOM update
  const setT = (e, v) => { if (e._t !== v) { e._t = v; e.textContent = v; } };
  const setH = (e, v) => { if (e._h !== v) { e._h = v; e.innerHTML = v; } };
  const setA = (e, k, v) => { const key = '_a' + k; if (e[key] !== v) { e[key] = v; e.setAttribute(k, v); } };
  let bootT0 = performance.now() + 350, lastDm = null, last = performance.now(), gearNow = 1, rpmV = 0, limShown = 0, overAt = 0, trip = 0, tripT = 0, bulbUntil = performance.now() + 1600, ringA = 0, chartAt = 0, scopeAt = 0;
  const SPR = { needle: { x: 0, v: 0 }, gauge: { x: 0, v: 0 }, req: { x: 0, v: 0 } };
  const spring = (o, target, dtS, k, c) => { const n = Math.max(1, Math.ceil(dtS / 0.01)), h2 = dtS / n; for (let i = 0; i < n; i++) { o.v += (k * (target - o.x) - c * o.v) * h2; o.x += o.v * h2; } return o.x; };
  const sweepEl = $('sweep'), spin1 = $('spin1'), spin2 = $('spin2'), trackEl = $('track');
  const sm = (cur, target, k, dtS) => cur + (target - cur) * (1 - Math.exp(-k * dtS));

  /* ------------------------------ sound (optional) ------------------- */
  // Made live with the Web Audio API, no sound files. The engine is two looped recordings that the page builds itself
  // (one for low revs, one for high revs). Each is a train of exhaust pulses at the cylinder firing rate. Playback speed
  // follows the rpm, so the pitch rises and falls with the car, and the two are cross-faded. On top: intake noise under
  // load, wind and road noise, tyre squeal, exhaust pops on lift-off, indicators, rumble strip and the ADAS warnings.
  const AU = { on: false, ctx: null, vol: 0.8, shiftUntil: 0, thrHi: 0, popAt: 0, tickPh: -1, rumbleAt: 0 };
  function noiseBuf(c) { const b = c.createBuffer(1, c.sampleRate * 2, c.sampleRate), d = b.getChannelData(0); let l = 0; for (let i = 0; i < d.length; i++) { l = l * 0.7 + (Math.random() * 2 - 1) * 0.3; d[i] = l; } return b; }
  function makeLoop(c, rpm0, bright) {
    const sr = c.sampleRate, f0 = rpm0 / 30, pulses = 8, T = sr / f0, len = Math.round(T * pulses), TAU = Math.PI * 2;
    const buf = c.createBuffer(1, len, sr), d = buf.getChannelData(0);
    for (let k = 0; k < pulses; k++) {
      const t0 = Math.round(k * T), amp = 0.8 + Math.random() * 0.4, tail = Math.round(T * 2.4);   // each cylinder fires a little differently
      for (let i = 0; i < tail; i++) {
        const t = i / sr, e = Math.exp(-t * f0 * (1.0 + 0.9 * bright));
        const v = e * (Math.sin(TAU * f0 * t) * 0.9 + Math.sin(TAU * f0 * 2 * t + 0.6) * (0.55 + 0.4 * bright) +
                       Math.sin(TAU * f0 * 3 * t + 1.1) * (0.3 + 0.7 * bright) + Math.sin(TAU * f0 * 4.5 * t) * (0.12 + 0.6 * bright)) +
                  (Math.random() * 2 - 1) * e * e * (0.25 + 0.45 * bright);
        d[(t0 + i) % len] += v * amp;
      }
    }
    let pk = 0; for (let i = 0; i < len; i++) pk = Math.max(pk, Math.abs(d[i])); for (let i = 0; i < len; i++) d[i] = d[i] / pk * 0.8;
    return buf;
  }
  function soundOn() {
    const AC = window.AudioContext || window.webkitAudioContext; if (!AC) return false;
    if (!AU.ctx) {
      const c = AU.ctx = new AC();
      AU.m = c.createGain(); AU.m.gain.value = AU.vol;
      const comp = c.createDynamicsCompressor(); AU.m.connect(comp); comp.connect(c.destination);
      AU.nb = noiseBuf(c);
      const loopNoise = (node) => { const n = c.createBufferSource(); n.buffer = AU.nb; n.loop = true; n.connect(node); n.start(); return n; };
      // engine: two loops, cross-faded by rpm, through a low-pass that opens up with the throttle
      const mk = (rpm0, br) => { const n = c.createBufferSource(); n.buffer = makeLoop(c, rpm0, br); n.loop = true; n.start(); return n; };
      AU.sLow = mk(1500, 0.25); AU.sHigh = mk(4500, 1);
      AU.gl = c.createGain(); AU.gh = c.createGain(); AU.gl.gain.value = 0; AU.gh.gain.value = 0;
      AU.elp = c.createBiquadFilter(); AU.elp.type = 'lowpass'; AU.elp.frequency.value = 900; AU.elp.Q.value = 0.9;
      AU.eg = c.createGain(); AU.eg.gain.value = 0;
      AU.sLow.connect(AU.gl); AU.sHigh.connect(AU.gh); AU.gl.connect(AU.elp); AU.gh.connect(AU.elp); AU.elp.connect(AU.eg); AU.eg.connect(AU.m);
      // intake roar under load
      AU.ib = c.createBiquadFilter(); AU.ib.type = 'bandpass'; AU.ib.frequency.value = 700; AU.ib.Q.value = 0.8; AU.ig = c.createGain(); AU.ig.gain.value = 0;
      loopNoise(AU.ib); AU.ib.connect(AU.ig); AU.ig.connect(AU.m);
      // wind and road
      AU.wl = c.createBiquadFilter(); AU.wl.type = 'lowpass'; AU.wl.frequency.value = 400; AU.wg = c.createGain(); AU.wg.gain.value = 0;
      loopNoise(AU.wl); AU.wl.connect(AU.wg); AU.wg.connect(AU.m);
      // tyre squeal
      AU.tb = c.createBiquadFilter(); AU.tb.type = 'bandpass'; AU.tb.frequency.value = 1900; AU.tb.Q.value = 7; AU.tg = c.createGain(); AU.tg.gain.value = 0;
      loopNoise(AU.tb); AU.tb.connect(AU.tg); AU.tg.connect(AU.m);
      // warning tones
      AU.t1 = c.createOscillator(); AU.t1.type = 'sine'; AU.t2 = c.createOscillator(); AU.t2.type = 'square';
      AU.cg = c.createGain(); AU.cg.gain.value = 0; AU.sg = c.createGain(); AU.sg.gain.value = 0;
      AU.t1.connect(AU.cg); AU.t2.connect(AU.sg); AU.cg.connect(AU.m); AU.sg.connect(AU.m); AU.t1.start(); AU.t2.start();
    }
    if (AU.ctx.state === 'suspended') AU.ctx.resume();
    return true;
  }
  function blip(f0, f1, dur, vol, type) {          // one-shot tone that glides from f0 to f1
    if (!AU.on || !AU.ctx) return;
    const c = AU.ctx, t = c.currentTime, o = c.createOscillator(), g = c.createGain();
    o.type = type || 'sine'; o.frequency.setValueAtTime(f0, t); o.frequency.exponentialRampToValueAtTime(Math.max(20, f1), t + dur);
    g.gain.setValueAtTime(vol, t); g.gain.exponentialRampToValueAtTime(0.0001, t + dur);
    o.connect(g); g.connect(AU.m); o.start(t); o.stop(t + dur + 0.05);
  }
  function burst(freq, dur, vol, q) {              // one-shot noise burst through a low-pass
    if (!AU.on || !AU.ctx) return;
    const c = AU.ctx, t = c.currentTime, n = c.createBufferSource(), f = c.createBiquadFilter(), g = c.createGain();
    n.buffer = AU.nb; f.type = 'lowpass'; f.Q.value = q || 0.7; f.frequency.setValueAtTime(freq, t); f.frequency.exponentialRampToValueAtTime(120, t + dur);
    g.gain.setValueAtTime(vol, t); g.gain.exponentialRampToValueAtTime(0.0001, t + dur);
    n.connect(f); f.connect(g); g.connect(AU.m); n.start(t); n.stop(t + dur + 0.05);
  }
  function sfxShift(up) { if (!AU.on || !AU.ctx) return; AU.shiftUntil = AU.ctx.currentTime + 0.17; blip(up ? 520 : 380, 180, 0.08, 0.02, 'triangle'); }
  function sfxAeb() { blip(150, 45, 0.28, 0.5, 'sine'); burst(1600, 0.22, 0.12); }
  function sfxCrash() { blip(110, 28, 0.9, 0.9, 'sine'); burst(3000, 0.9, 0.5); setTimeout(() => burst(1800, 0.5, 0.25), 140); }
  function sfxStart() { blip(300, 900, 0.18, 0.05, 'triangle'); setTimeout(() => blip(600, 1200, 0.12, 0.05, 'triangle'), 140); }
  function sfxChime(up) { blip(up ? 660 : 880, up ? 990 : 520, 0.16, 0.09, 'sine'); setTimeout(() => blip(up ? 990 : 660, up ? 1320 : 400, 0.2, 0.08, 'sine'), 120); }
  function sfxThunder() { burst(420, 2.6, 0.55, 0.8); setTimeout(() => burst(240, 1.8, 0.35, 0.8), 380); }
  function sfxBsm() { blip(1500, 1500, 0.09, 0.07, 'square'); setTimeout(() => blip(1500, 1500, 0.09, 0.07, 'square'), 140); }
  let beepT = 0;
  function updateSound(dtS, kph, rpm, thr, dm) {
    if (!AU.on || !AU.ctx) return;
    const c = AU.ctx, t = c.currentTime, live = E.phase === 'run' && !S.paused, run = live && rpm > 100, Wz = worldNow();
    if (!AU.rain && AU.nb) {                                           // a bed of rain noise that fades in and out with the weather
      const n = c.createBufferSource(), hp = c.createBiquadFilter(), lp = c.createBiquadFilter(), gg = c.createGain();
      n.buffer = AU.nb; n.loop = true; hp.type = 'highpass'; hp.frequency.value = 1400; lp.type = 'lowpass'; lp.frequency.value = 7000; gg.gain.value = 0;
      n.connect(hp); hp.connect(lp); lp.connect(gg); gg.connect(AU.m); n.start(); AU.rain = gg;
    }
    if (!AU.sir && AU.m) {                                             // siren: two tones, Doppler-shifted, louder as it gets close
      const o = c.createOscillator(), lp = c.createBiquadFilter(), gg = c.createGain(), pn = c.createStereoPanner ? c.createStereoPanner() : null;
      o.type = 'sawtooth'; o.frequency.value = 800; lp.type = 'lowpass'; lp.frequency.value = 2600; gg.gain.value = 0;
      o.connect(lp); lp.connect(gg); if (pn) { gg.connect(pn); pn.connect(AU.m); } else gg.connect(AU.m); o.start(); AU.sir = { o, g: gg, p: pn };
    }
    if (AU.sir) {
      const am = Wz && live ? Wz.traffic.find((x) => x.siren) : null;
      if (am) {
        const rel = am.s - Wz.se, d = Math.abs(rel), vrad = (am.v - Wz.ve) * (rel < 0 ? 1 : -1), f0 = (performance.now() / 550 | 0) % 2 ? 960 : 770;
        AU.sir.o.frequency.setTargetAtTime(f0 * 343 / Math.max(120, 343 - vrad), t, 0.025);
        AU.sir.g.gain.setTargetAtTime(Math.pow(clamp(1 - d / 380, 0, 1), 1.6) * 0.1, t, 0.12);
        if (AU.sir.p) AU.sir.p.pan.setTargetAtTime(clamp((am.y - Wz.ey) / 7, -1, 1), t, 0.1);
      } else AU.sir.g.gain.setTargetAtTime(0, t, 0.15);
    }
    if (AU.rain) AU.rain.gain.setTargetAtTime(live ? (E.weather === 'storm' ? 0.2 : E.weather === 'rain' ? 0.11 : E.weather === 'clear' && E.wet ? 0.07 : 0) : 0, t, 0.4);
    // engine: pitch follows the rpm, the two loops cross-fade, the filter opens with the throttle
    AU.sLow.playbackRate.setTargetAtTime(clamp(rpm / 1500, 0.25, 4.2), t, 0.03); AU.sHigh.playbackRate.setTargetAtTime(clamp(rpm / 4500, 0.25, 2.4), t, 0.03);
    AU.gl.gain.setTargetAtTime(clamp(1 - (rpm - 1800) / 2600, 0, 1), t, 0.05); AU.gh.gain.setTargetAtTime(clamp((rpm - 1500) / 2800, 0, 1), t, 0.05);
    AU.elp.frequency.setTargetAtTime(650 + rpm * 0.7 + thr * 3200, t, 0.06);
    const duck = t < AU.shiftUntil ? 0.2 : 1;                       // the note dips while the gear changes
    AU.eg.gain.setTargetAtTime(run ? (0.2 + thr * 0.42 + clamp(rpm / 7000, 0, 1) * 0.12) * duck : 0, t, 0.05);
    AU.ib.frequency.setTargetAtTime(450 + rpm * 0.28, t, 0.08); AU.ig.gain.setTargetAtTime(run ? thr * thr * (0.05 + rpm / 6000 * 0.09) : 0, t, 0.06);
    // exhaust pops when you come off the throttle at high revs
    AU.thrHi = Math.max(thr, AU.thrHi - dtS * 1.2);
    if (run && AU.thrHi > 0.7 && thr < 0.12 && rpm > 3000 && t > AU.popAt) {
      AU.popAt = t + 2.5; AU.thrHi = 0;
      [0, 70, 150, 260].forEach((ms, i) => setTimeout(() => burst(900 + Math.random() * 500, 0.05 + Math.random() * 0.04, 0.16 - i * 0.025, 4), ms));
    }
    // wind and road noise grow with speed
    const sp = clamp(kph / 130, 0, 1);
    AU.wl.frequency.setTargetAtTime(250 + sp * 2600, t, 0.2); AU.wg.gain.setTargetAtTime(live ? sp * sp * 0.2 + sp * 0.02 : 0, t, 0.2);
    // tyres squeal under hard braking, a little earlier on a wet road
    const dec = S.disp.dec, sq = live && kph > 18 ? clamp((dec - (E.wet ? 4.2 : 7)) / 2.5, 0, 1) : 0;
    AU.tb.frequency.setTargetAtTime(1500 + kph * 9, t, 0.1); AU.tg.gain.setTargetAtTime(sq * 0.07, t, 0.05);
    // indicators tick-tock, rumble strip when you leave the lane
    if (Wz && live && Wz.blink) { const ph = Math.floor(t / 0.34); if (ph !== AU.tickPh) { AU.tickPh = ph; blip(ph % 2 ? 1900 : 1500, 900, 0.025, 0.06, 'square'); } }
    if (Wz && live && Wz.ldw > 0 && t > AU.rumbleAt) { AU.rumbleAt = t + 0.075; burst(240, 0.06, 0.2, 2); }
    // warnings
    beepT += dtS;
    let tone = 0, sq2 = 0, f1 = 880;
    if (dm === 2) { const p = beepT % 1.1; if (p < 0.13) { tone = 0.1; f1 = 880; } else if (p > 0.18 && p < 0.31) { tone = 0.1; f1 = 1175; } }   // ding-dong
    else if (dm === 3) sq2 = beepT % 0.2 < 0.1 ? 0.045 : 0;
    else if (dm === 4) sq2 = beepT % 0.12 < 0.07 ? 0.06 : 0;
    else if (dm === 6) { const p = beepT % 2.2; if (p < 0.2) { tone = 0.07; f1 = 440; } else if (p > 0.3 && p < 0.5) { tone = 0.07; f1 = 330; } }
    if (Wz && Wz.acc.takeover && !sq2) sq2 = beepT % 0.16 < 0.08 ? 0.05 : 0;                                  // ACC says: you brake now
    AU.t1.frequency.setValueAtTime(f1, t); AU.t2.frequency.setValueAtTime(1800, t);
    AU.cg.gain.setTargetAtTime(S.paused ? 0 : tone, t, 0.008); AU.sg.gain.setTargetAtTime(S.paused ? 0 : sq2, t, 0.008);
  }
  function setSound(on) {
    AU.on = on;
    if (on && !soundOn()) AU.on = false;
    if (!AU.on && AU.ctx) { const t = AU.ctx.currentTime; [AU.eg, AU.ig, AU.wg, AU.tg, AU.cg, AU.sg].forEach((g) => g.gain.setTargetAtTime(0, t, 0.03)); }
    $('bSound').textContent = AU.on ? 'Sound on' : 'Sound off'; $('bSound').classList.toggle('on', AU.on);
    $('vol').classList.toggle('hide', !AU.on);
  }
  $('bSound').onclick = () => setSound(!AU.on);
  $('vol').oninput = (e) => { AU.vol = e.target.value / 100; if (AU.m) AU.m.gain.setTargetAtTime(AU.vol, AU.ctx.currentTime, 0.02); };

  /* ------------------------------ event log + feature cards ----------- */
  function addEventLog(ev) {
    const log = $('log'), e0 = log.querySelector('.empty'); if (e0) e0.remove();
    const col = ev.kind === 'warn' ? '#ffbf3c' : ev.kind === 'ok' ? '#3ddc97' : '#8a96a8', li = document.createElement('li');
    li.className = 'ev'; li.innerHTML = '<i style="background:' + col + ';color:' + col + '"></i><div><b style="color:' + col + '">' + ev.txt + '</b></div><time>t = ' + ev.t.toFixed(1) + ' s</time>';
    log.insertBefore(li, log.firstChild); while (log.children.length > 40) log.removeChild(log.lastChild);
    if (/^ACC on/.test(ev.txt)) sfxChime(true); else if (/^ACC (off|cancelled)/.test(ev.txt)) sfxChime(false); else if (/^Blind spot/.test(ev.txt)) sfxBsm();
  }
  const IC = {
    fcw: '<path d="M12 3 L22 20 H2 Z"/><path d="M12 10v5M12 17.4v.2"/>',
    aeb: '<rect x="3" y="10" width="18" height="7" rx="2.5"/><circle cx="7.5" cy="19" r="1.6"/><circle cx="16.5" cy="19" r="1.6"/><path d="M12 2.5v4M8 4l1.5 2.5M16 4l-1.5 2.5"/>',
    acc: '<path d="M3 17a9 9 0 1 1 18 0"/><path d="M12 17l4-5"/><circle cx="12" cy="17" r="1.2"/>',
    lka: '<path d="M7 3L4 21M17 3l3 18"/><path d="M12 5v3M12 11v3M12 17v3"/>',
    bsm: '<path d="M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12z"/><circle cx="12" cy="12" r="3"/>',
    ped: '<circle cx="12" cy="5" r="2"/><path d="M12 8v6M8 11l4-1 4 1M12 14l-3 7M12 14l3 7"/>',
    safe: '<path d="M12 3l8 3v6c0 5-3.5 8-8 9-4.5-1-8-4-8-9V6z"/><path d="M9 12l2 2 4-4"/>',
    tsr: '<path d="M8 3h8l5 5v8l-5 5H8l-5-5V8z"/><path d="M9 12h6"/>',
    eva: '<path d="M5 18v-5a7 7 0 0 1 14 0v5"/><path d="M3 18h18v3H3z"/><path d="M12 3v2M4.5 6l1.4 1.4M19.5 6l-1.4 1.4"/>',
    haz: '<path d="M9 21h6M10 21l1.2-14h1.6L14 21"/><path d="M9.5 14h5M10 10h4"/>',
    drow: '<path d="M5 8h5l-5 6h5"/><path d="M13 5h6l-6 8h6"/>',
    rcta: '<path d="M4 12h16M14 6l6 6-6 6"/>',
    park: '<rect x="4" y="3" width="16" height="18" rx="3"/><path d="M10 17V8h3a2.5 2.5 0 0 1 0 5h-3"/>',
    jam: '<rect x="3" y="8" width="7" height="8" rx="2"/><rect x="14" y="8" width="7" height="8" rx="2"/><path d="M10 12h4"/>',
    v2x: '<circle cx="12" cy="12" r="2"/><path d="M6 6a8 8 0 0 0 0 12M18 6a8 8 0 0 1 0 12M3.5 3.5a12 12 0 0 0 0 17M20.5 3.5a12 12 0 0 1 0 17"/>'
  };
  const RUN = { e: 'your ESP32 ECU', v: 'the car for now, the ESP32 in a later step', s: 'planned' };
  const FEATS = [
    { id: 'fcw', n: 'Forward collision warning', ic: 'fcw', run: 'e', t: 'Beeps and flashes when you are closing on a car or person ahead too fast.' },
    { id: 'aeb', n: 'Automatic emergency braking', ic: 'aeb', run: 'e', t: 'Brakes the car for you when a crash is about to happen and you have not reacted.' },
    { id: 'ped', n: 'Pedestrian detection', ic: 'ped', run: 'e', t: 'Sees a person stepping into the road and brakes the same way as for a car.' },
    { id: 'safe', n: 'Radar fail-safe', ic: 'safe', run: 'e', t: 'If the radar or the ECU goes quiet, it says so and does not brake on guesses.' },
    { id: 'acc', n: 'Adaptive cruise control', ic: 'acc', run: 'v', t: 'Holds your set speed, locks onto the car ahead and keeps a time gap. Brake to cancel.' },
    { id: 'lka', n: 'Lane departure warning and keeping', ic: 'lka', run: 'v', t: 'Warns when you drift over a line without a blinker, and steers you back to the middle.' },
    { id: 'bsm', n: 'Blind-spot monitor', ic: 'bsm', run: 'v', t: 'Lights the mirror when a car is beside you or closing from behind, and blocks an unsafe lane change.' },
    { id: 'tsr', n: 'Speed limit assist', ic: 'tsr', run: 'v', t: 'Reads speed-limit signs with a camera, shows the limit and warns when you are more than 4 km/h over.' },
    { id: 'eva', n: 'Emergency vehicle alert', ic: 'eva', run: 'v', t: 'Hears a siren and sees flashing lights behind you, and tells you to move over and let it through.' },
    { id: 'haz', n: 'Road hazard warning', ic: 'haz', run: 'e', t: 'Warns about a broken-down car or roadworks in your lane long before the radar must brake.' },
    { id: 'drow', n: 'Driver drowsiness alert', ic: 'drow', run: 's', soon: 1, t: 'Notices a tired driver from steering and eyes, and suggests a break.' },
    { id: 'rcta', n: 'Rear cross-traffic alert', ic: 'rcta', run: 's', soon: 1, t: 'Warns about cars passing behind you when you reverse out of a space.' },
    { id: 'park', n: 'Automatic parking', ic: 'park', run: 's', soon: 1, t: 'Finds a space with ultrasonic sensors and steers the car into it.' },
    { id: 'jam', n: 'Traffic jam pilot', ic: 'jam', run: 's', soon: 1, t: 'Drives itself in slow stop-and-go traffic, with ACC and lane keeping together.' },
    { id: 'v2x', n: 'Car-to-car messages (V2X)', ic: 'v2x', run: 's', soon: 1, t: 'Cars tell each other about hard braking and hazards before the radar can see them.' }
  ];
  const FC = {};
  $('fgrid').innerHTML = FEATS.map((f) => '<div class="fc' + (f.soon ? ' soon' : '') + '" id="fc_' + f.id + '"><div class="top"><span class="ic"><svg viewBox="0 0 24 24">' + IC[f.ic] + '</svg></span><h3>' + f.n + '</h3><span class="st">' + (f.soon ? 'Coming later' : 'Standby') + '</span></div><p>' + f.t + '</p><span class="run">Runs on: <b>' + RUN[f.run] + '</b></span></div>').join('');
  FEATS.forEach((f) => { const e = $('fc_' + f.id); FC[f.id] = { el: e, st: e.querySelector('.st'), cls: f.soon ? 'soon' : '', lab: null, base: f.soon ? 'soon' : '' }; });
  function setFeat(id, cls, lab) {
    const c = FC[id]; if (!c || c.base === 'soon') return;
    if (c.cls !== cls) { c.cls = cls; c.el.className = 'fc' + (cls ? ' ' + cls : ''); }
    if (c.lab !== lab) { c.lab = lab; c.st.textContent = lab; }
  }
  function featUpdate(dm) {
    const Wf = worldNow(), run = E.phase === 'run', radarOk = dm !== 6 && dm !== -2, T = S.tgt;
    if (!E.aeb) { setFeat('fcw', '', 'Switched off'); setFeat('aeb', '', 'Switched off'); }
    else {
      setFeat('fcw', dm >= 2 && dm <= 5 ? 'warn' : run && radarOk ? 'on' : '', dm === 2 ? 'WARNING' : dm >= 3 && dm <= 5 ? 'Warned' : run ? (radarOk ? 'Watching' : 'No radar') : 'Standby');
      setFeat('aeb', dm >= 3 && dm <= 5 ? 'act' : run && radarOk ? 'on' : '', dm >= 3 && dm <= 5 ? 'BRAKING' : run ? (radarOk ? 'Armed' : 'No radar') : 'Standby');
    }
    const pedAhead = run && radarOk && T.tgt && T.obj === 'ped';
    setFeat('ped', pedAhead ? (dm >= 3 ? 'act' : 'warn') : run && radarOk && E.aeb ? 'on' : '', pedAhead ? (dm >= 3 ? 'BRAKING' : 'PERSON AHEAD') : run ? 'Watching' : 'Standby');
    setFeat('safe', dm === 6 || dm === -2 ? 'warn' : run ? 'on' : '', dm === 6 ? 'RADAR FAULT' : dm === -2 ? 'ECU SILENT' : run ? 'Healthy' : 'Standby');
    {
      const amb = Wf && run && Wf.ambD !== null && Wf.ambD !== undefined ? Wf.ambD : null;
      if (!Wf) setFeat('eva', '', 'Traffic scenario'); else if (!run) setFeat('eva', '', 'Standby');
      else setFeat('eva', amb !== null && amb > 0 ? 'warn' : 'on', amb !== null && amb > 0 ? 'SIREN ' + Math.round(amb) + ' m' : amb !== null ? 'Passed' : 'Listening');
      let hz = null; if (Wf && run) for (const c of Wf.traffic) { const gp = c.s - (Wf.se + A.EGO_LEN); if (c.stalled && gp > 0 && gp < 450 && Math.abs(c.y - Wf.ey) < 2.3 && (hz === null || gp < hz)) hz = gp; }
      if (!Wf) setFeat('haz', '', 'Traffic scenario'); else if (!run) setFeat('haz', '', 'Standby'); else setFeat('haz', hz !== null ? (hz < 120 ? 'act' : 'warn') : 'on', hz !== null ? 'AHEAD ' + Math.round(hz) + ' m' : 'Watching');
    }
    if (Wf && run) setFeat('tsr', Wf.over ? 'warn' : 'on', Wf.over ? 'OVER ' + Wf.limit : 'Limit ' + Wf.limit); else setFeat('tsr', '', Wf ? 'Standby' : 'Traffic scenario');
    if (!Wf) { setFeat('acc', '', 'Traffic scenario'); setFeat('lka', '', 'Traffic scenario'); setFeat('bsm', '', 'Traffic scenario'); return; }
    setFeat('acc', Wf.acc.takeover ? 'act' : Wf.acc.on ? 'on' : '', Wf.acc.takeover ? 'TAKE OVER' : Wf.acc.state === 'follow' ? 'Following' : Wf.acc.on ? 'Cruising ' + Math.round(Wf.acc.vset * 3.6) : 'Off (C)');
    setFeat('lka', Wf.ldw > 0 ? 'warn' : Wf.lka.on ? 'on' : '', Wf.ldw > 0 ? 'LANE DEPARTURE' : Wf.lka.on ? 'Keeping lane' : 'Warning only');
    const bs = Wf.bsm.l && Wf.bsm.r ? 'BOTH SIDES' : Wf.bsm.l ? 'LEFT SIDE' : Wf.bsm.r ? 'RIGHT SIDE' : '';
    setFeat('bsm', Wf.bsmFlash > 0 ? 'act' : bs ? 'warn' : Wf.bsmAssist ? 'on' : '', Wf.bsmFlash > 0 ? 'BLOCKED' : bs ? 'CAR ' + bs : Wf.bsmAssist ? 'Watching' : 'Warning only');
  }

  function frame(now) {
    const now0 = performance.now();
    const rawMs = now - last, dtS = Math.min(0.05, rawMs / 1000); last = now;
    if (!Q.lite && E.phase === 'run' && !S.paused) {                       // a slow computer: drop to the lite look by itself
      Q.ema += (Math.min(rawMs, 100) - Q.ema) * 0.06;
      Q.bad = Q.ema > 27 ? Q.bad + dtS : 0;
      if (Q.bad > 2.5) { Q.lite = true; layout(); }
    }
    engineTick(dtS, now);

    const T = S.tgt, d = S.disp, dm = displayMode();
    const st = stateOf(dm);
    // smooth the numbers
    d.ve = sm(d.ve, T.ve, 12, dtS);
    if (T.d !== null) d.d = sm(d.d || T.d, T.d, 14, dtS);
    d.close = sm(d.close, T.vr || 0, 10, dtS);
    d.vo = sm(d.vo, T.vo === null ? 0 : T.vo, 10, dtS);
    d.req = sm(d.req, T.req, 14, dtS);
    d.dec = sm(d.dec, T.dec, 12, dtS);
    const Wf2 = worldNow(); d.ey = Wf2 ? sm(d.ey || 0, Wf2.ey, 30, dtS) : 0;
    const hasTtc = T.ttc !== null && dm >= 1 && dm <= 5 && dm !== 1;
    const urgT = hasTtc ? clamp(1 - T.ttc / 6, 0.04, 1) : (dm === 1 ? 0.02 : 0);
    d.urg = sm(d.urg, urgT, 8, dtS);

    // state change
    if (dm !== lastDm) {
      root.style.setProperty('--state', st.c);
      document.body.classList.toggle('danger', dm === 3 || dm === 4);
      if (lastDm !== null) {
        el.ripple.classList.remove('go'); void el.ripple.offsetWidth; el.ripple.classList.add('go');
        el.stateName.classList.remove('pop'); void el.stateName.offsetWidth; el.stateName.classList.add('pop');
        if (dm >= 0) { sweepEl.style.background = 'linear-gradient(90deg,transparent,' + st.c + ' 50%,transparent)'; sweepEl.style.boxShadow = '0 0 22px ' + st.c; sweepEl.classList.remove('go'); void sweepEl.offsetWidth; sweepEl.classList.add('go'); }
      }
      if ((dm === 3 || dm === 4) && lastDm !== 3 && lastDm !== 4) sfxAeb();
      lastDm = dm;
    }
    setT(el.stateName, st.n);
    let sub = st.s;
    if (dm >= 2 && dm <= 4) sub = T.ttc !== null ? T.ttc.toFixed(1) + ' s to impact' : 'Object ahead';
    setT(el.stateSub, sub);

    // spinning rings: calm when ready, racing when the ECU is fighting for the car
    ringA += dtS * (12 + d.urg * 190 + (dm === 4 ? 160 : 0));
    spin1.setAttribute('transform', 'rotate(' + ringA.toFixed(1) + ' 150 150)');
    spin2.setAttribute('transform', 'rotate(' + (-ringA * 0.6).toFixed(1) + ' 150 150)');
    trackEl.classList.toggle('hot', dm >= 2 && dm <= 5);

    // ring
    el.arc.setAttribute('stroke-dasharray', (d.urg * ARC_LEN).toFixed(1) + ' 999');
    const lit = Math.round(d.urg * 60);
    tickEls.forEach((t, i) => setA(t, 'stroke', i < lit ? st.c : '#1b2430'));

    // facts
    const has = T.tgt && T.d !== null;
    setH(el.fGap, has ? d.d.toFixed(1) + '<small>m</small>' : '--<small>m</small>');
    setH(el.fClose, has ? d.close.toFixed(1) + '<small>m/s</small>' : '--<small>m/s</small>');
    setH(el.fObj, has && T.vo !== null ? Math.round(d.vo * 3.6) + '<small>km/h</small>' : '--<small>km/h</small>');

    // dial
    const bp = (performance.now() - bootT0) / 1500, boot = bp >= 0 && bp < 1 && !REDUCED ? Math.sin(bp * Math.PI) : 0;   // start-up sweep: every needle runs to the end and back, like a real cluster
    const kmh = clamp(spring(SPR.needle, clamp(Math.max(d.ve * 3.6, boot * 120), 0, 120), dtS, 150, 11), 0, 124), ang = 150 + 240 * kmh / 120;
    el.dialFill.setAttribute('d', kmh > 0.5 ? arcPath(118, 150, Math.max(150.5, ang)) : '');
    const np = pol(74, ang); el.needle.setAttribute('x2', np[0].toFixed(1)); el.needle.setAttribute('y2', np[1].toFixed(1));
    setT(el.dialNum, String(Math.round(Math.max(d.ve * 3.6, boot * 120))));
    el.dialNum.style.fill = d.ve * 3.6 > 110 ? '#ff9d6e' : '#eaf0f7';

    // brake meters
    el.bReq.style.width = clamp(d.req / 9, 0, 1) * 100 + '%'; el.bAct.style.width = clamp(d.dec / 9, 0, 1) * 100 + '%';
    setT(el.vReq, d.req.toFixed(1)); setT(el.vAct, d.dec.toFixed(1));

    // ttc strip
    if (hasTtc || (T.ttc !== null && dm === 1)) {
      el.ttcMk.style.left = (1 - clamp(T.ttc, 0, 6) / 6) * 100 + '%'; el.ttcMk.style.opacity = 1;
      setT(el.ttcBig, T.ttc.toFixed(1) + ' s'); el.ttcBig.style.color = st.c;
    } else {
      el.ttcMk.style.opacity = 0.15; el.ttcMk.style.left = '0%'; el.ttcBig.textContent = '--'; el.ttcBig.style.color = 'var(--ink-3)';
    }

    // pipeline: a pulse runs through the four stages each time a frame is processed
    const since = now - S.pulse;
    el.nodes.forEach((n, i) => {
      const k = S.paused || dm < 0 ? 0 : clamp(1 - (since - i * 55) / 260, 0, 1);
      n.style.background = k > 0.05 ? st.c : '#1b2430';
      n.style.boxShadow = k > 0.05 ? '0 0 ' + (16 * k).toFixed(1) + 'px ' + st.c : 'none';
      n.style.borderColor = k > 0.05 ? st.c : '#2a3342';
    });
    setT(el.pSense, has ? T.d.toFixed(1) + ' m' : '--');
    setT(el.pFilt, has ? d.close.toFixed(1) + ' m/s' : '--');
    setT(el.pTtc, T.ttc !== null ? T.ttc.toFixed(1) + ' s' : '--');
    setT(el.pDec, st.n);

    // ---- instrument cluster: gearbox, rev counter, warning lights, trip computer
    const kph = d.ve * 3.6, running = E.phase === 'run' && !S.paused;
    const TOP = [32, 58, 88, 118, 170];                                  // km/h at the rev limiter in each gear
    if (kph < 1) gearNow = 1;
    else {
      const g0 = gearNow;
      if (gearNow < 5 && kph > TOP[gearNow - 1] * 0.9) gearNow++;
      else if (gearNow > 1 && kph < TOP[gearNow - 2] * 0.62) gearNow--;
      if (gearNow !== g0) sfxShift(gearNow > g0);
    }
    const thrIn = E.driver === 'you' ? E.thr : (kph > 1 ? 0.35 : 0);
    const rpmT = kph < 1 ? 850 + thrIn * 2200 : clamp(850 + (kph / TOP[gearNow - 1]) * 5200 + thrIn * 450, 850, 6900);
    const bpR = (performance.now() - bootT0) / 1500, bootR = bpR >= 0 && bpR < 1 && !REDUCED ? Math.sin(bpR * Math.PI) : 0;
    rpmV = sm(rpmV, bootR > 0 ? bootR * 7000 : dm === -1 && kph < 1 ? 0 : rpmT, bootR > 0 ? 14 : 9, dtS);
    el.rpmFill.setAttribute('d', rpmV > 60 ? arcPath(131, 150, Math.max(150.6, 150 + 240 * clamp(rpmV / 7000, 0, 1))) : '');
    el.rpmFill.setAttribute('stroke', rpmV > 5800 ? '#ff4157' : '#7fb0f0');
    setT(el.dialGear, dm === -1 && kph < 1 ? 'P  ·  parked' : 'D' + gearNow + '  ·  ' + (Math.round(rpmV / 50) * 50) + ' rpm');
    if (S.tripReset) { trip = 0; tripT = 0; S.tripReset = false; }
    if (running) { trip += d.ve * dtS; tripT += dtS; }
    setT(el.tTrip, (trip / 1000).toFixed(2));
    setT(el.tAvg, String(tripT > 0.5 ? Math.round(trip / tripT * 3.6) : 0));
    setT(el.tTime, Math.floor(tripT / 60) + ':' + String(Math.floor(tripT % 60)).padStart(2, '0'));
    setT(el.tG, (d.dec / 9.81).toFixed(2));
    // time gap: seconds of travel between you and the object, five bars
    const tg = has && d.ve > 1.5 ? d.d / d.ve : null;
    setT(el.gapSec, tg === null ? '--' : tg.toFixed(1) + ' s');
    const gcol = tg === null ? '#1c2635' : tg < 0.8 ? '#ff4157' : tg < 1.5 ? '#ffbf3c' : '#3ddc97';
    el.gb.forEach((b, i) => setA(b, 'style', 'background:' + (tg !== null && tg > i * 0.5 + 0.15 ? gcol : '#1c2635')));
    // warning lights, with a short bulb check at power-on like a real car
    const bulb = now < bulbUntil, tl = el.tt;
    const lamp = (e, on, c, blink) => { const k = (bulb || on ? 'tt on' : 'tt') + (on && blink ? ' blink' : ''); if (e._k !== k) { e._k = k; e.className = k; } if (c && e._c !== c) { e._c = c; e.style.setProperty('--c', c); } };
    lamp(tl.aeb, E.aeb, E.aeb ? '#3ddc97' : '#8a96a8');
    lamp(tl.fcw, dm === 2, '#ffbf3c', true);
    lamp(tl.brk, dm === 3 || dm === 4 || dm === 5, '#ff4157', dm === 4);
    lamp(tl.rad, dm === 6, '#a78bfa', true);
    lamp(tl.abs, d.dec > (E.wet ? 4.8 : 8.2) && kph > 8, '#ffbf3c', true);
    lamp(tl.wet, E.wet, '#5db3ff');
    lamp(tl.ecu, dm >= 0 && E.phase === 'run', dm === -2 ? '#e0b84a' : '#3ddc97', dm === -2);
    // windscreen head-up display
    setT(el.hSp, String(Math.round(kph)));
    {                                                                  // speed-limit sign on the windscreen
      const Wc0 = worldNow(), lim = Wc0 ? Wc0.limit : 130, over = !!(Wc0 && Wc0.over && E.phase === 'run');
      if (lim !== limShown) { limShown = lim; setT(el.hLim, String(lim)); el.hLim.classList.remove('pop'); void el.hLim.offsetWidth; el.hLim.classList.add('pop'); }
      if (el.hLim._o !== over) { el.hLim._o = over; el.hLim.classList.toggle('over', over); if (over && now - overAt > 6000) { overAt = now; sfxChime(false); } }
    }
    setT(el.hGap, has ? d.d.toFixed(0) + ' m' : '--');
    const hw = dm === 2 || dm === 3 || dm === 4; if (el.hud._w !== hw) { el.hud._w = hw; el.hud.classList.toggle('warn', hw); }
    // assist cluster: indicators, ACC marker on the speedometer, ACC chip on the windscreen, controls in the deck
    const Wc = worldNow(), blk = Wc && Wc.blink && Math.floor(now / 340) % 2 === 0 ? Wc.blink : 0;
    setA(el.blL, 'fill', blk < 0 ? '#ffb020' : '#1c2635'); setA(el.blR, 'fill', blk > 0 ? '#ffb020' : '#1c2635');
    if (Wc && Wc.acc.on) {
      const ap = pol(128, 150 + 240 * clamp(Wc.acc.vset * 3.6, 0, 120) / 120);
      setA(el.accMark, 'cx', ap[0].toFixed(1)); setA(el.accMark, 'cy', ap[1].toFixed(1)); setA(el.accMark, 'opacity', '1');
      setT(el.hAccT, 'ACC ' + Math.round(Wc.acc.vset * 3.6)); setT(el.hAccS, Wc.acc.state === 'follow' ? 'following, ' + Wc.acc.tgap.toFixed(1) + ' s gap' : 'cruising');
      if (el.hAcc._v !== 1) { el.hAcc._v = 1; el.hAcc.classList.remove('hide'); }
    } else {
      setA(el.accMark, 'opacity', '0');
      if (el.hAcc._v !== 0) { el.hAcc._v = 0; el.hAcc.classList.add('hide'); }
    }
    if (Wc) {
      setT(el.accSet, String(Math.round(Wc.acc.vset * 3.6)));
      const on = Wc.acc.on; if (el.tAcc._v !== on) { el.tAcc._v = on; el.tAcc.classList.toggle('on', on); }
      const gi = GAPS.indexOf(Wc.acc.tgap) + 1; if (el.bGap._v !== gi) { el.bGap._v = gi; [...el.bGap.querySelectorAll('i')].forEach((q, i) => q.classList.toggle('on', i < gi)); el.gapTxt.textContent = Wc.acc.tgap.toFixed(1) + ' s'; }
      if (Wc.eventN > E.evSeen) { for (const ev of Wc.events) if (ev.n > E.evSeen) addEventLog(ev); E.evSeen = Wc.eventN; }
    }
    updateSound(dtS, kph, rpmV, thrIn, dm);

    const p0 = performance.now();
    if (E.view === 'top') { drawRoad(dtS, now, dm); if (FX.impact) { FX.flash = 1; FX.shake = 26; FX.impact = false; } }
    else drawChase(dtS, now, dm);
    fxDecay(dtS, dm);
    const p1 = performance.now();
    if (now - scopeAt > (Q.lite ? 70 : 30)) { drawScope(Math.max(dtS, (now - scopeAt) / 1000), now, dm); scopeAt = now; }
    updateGauge(d, dtS);
    const p2 = performance.now();
    if (now - chartAt > (Q.lite ? 90 : 40)) { const [tmin, tmax] = tRange(); CH.forEach((c) => drawChart(c, tmin, tmax)); chartAt = now; }
    const p3 = performance.now();
    const pf = S.perf; pf.road += ((p1 - p0) - pf.road) * 0.05; pf.scope += ((p2 - p1) - pf.scope) * 0.05; pf.charts += ((p3 - p2) - pf.charts) * 0.05; pf.dom += ((p0 - now0) - pf.dom) * 0.05;

    if (now - S.tickAt > 250) { S.tickAt = now; slowTick(now, dm); }
    requestAnimationFrame(frame);
  }

  function slowTick(now, dm) {
    featUpdate(dm);
    // stats
    const r = S.run;
    if (r) {
      $('sMin').innerHTML = r.minGap === null ? '--<small>m</small>' : Math.max(0, r.minGap).toFixed(1) + '<small>m</small>';
      $('sPeak').innerHTML = r.peak > 0.05 ? r.peak.toFixed(1) + '<small>m/s&sup2;</small>' : '--<small>m/s&sup2;</small>';
      $('sWarn').innerHTML = r.warnT === null ? '--<small>s</small>' : r.warnT.toFixed(1) + '<small>s</small>';
      $('sBrake').innerHTML = r.brakeT === null ? '--<small>s</small>' : r.brakeT.toFixed(1) + '<small>s</small>';
    }
    const recent = S.frames.filter((t) => now - t < 1000).length;
    $('sRate').innerHTML = (recent ? recent : '--') + '<small>Hz</small>';
    $('sEcu').innerHTML = E.ecu === 'browser' ? '0<small>ms (in browser)</small>' : (S.ecuMs === null ? '--' : Math.round(S.ecuMs)) + '<small>ms</small>';

    // chip
    if (E.ecu === 'browser') setChip('ok', 'browser ECU' + (E.phase === 'run' ? ', running' : ''));
    else if (!window.mqtt) setChip('err', 'MQTT library not loaded (offline?)');
    else if (!E.connected) setChip(now - E.connectAt > 6000 ? 'err' : 'wait', now - E.connectAt > 6000 ? 'cannot reach ' + BROKERS[E.broker].host + ' from this browser: try the other broker' : 'connecting to broker');
    else if (E.phase !== 'run') setChip('wait', 'broker connected, press Start');
    else if (E.phase === 'run' && E.silentFor > 2500) setChip('err', 'no reply: is Wokwi running? SIM_ID = ' + E.simId);
    else setChip(S.ecuMs !== null && S.ecuMs > 160 && E.tsMode === 'real' ? 'wait' : 'ok', 'ESP32 live, ' + (S.ecuMs === null ? '--' : Math.round(S.ecuMs)) + ' ms round trip' + (E.tsMode === 'auto' && E.tsAuto < 0.98 ? ', slow-motion ' + E.tsAuto.toFixed(2) + 'x' : (S.ecuMs !== null && S.ecuMs > 160 && E.tsMode === 'real' ? ': slow network, try Time = Auto' : '')));

    // table
    if ($('tbl').open) {
      const rows = S.hist.slice(-12).reverse().map((p) =>
        '<tr><td>' + p.t.toFixed(2) + ' s</td><td>' + Math.round(p.ve * 3.6) + ' km/h</td><td>' + (p.d === null ? '--' : p.d.toFixed(1) + ' m') +
        '</td><td>' + (p.ttc === null ? '--' : p.ttc.toFixed(2) + ' s') + '</td><td>' + p.req.toFixed(1) + '</td><td>' + p.dec.toFixed(1) + '</td><td>' + stateOf(p.mode).n + '</td></tr>').join('');
      $('tbody').innerHTML = rows;
    }
  }

  /* ------------------------------ start ------------------------------ */
  new ResizeObserver(layout).observe(rc.parentElement);
  new ResizeObserver(layout).observe($('chSpeed'));
  window.addEventListener('resize', layout);
  layout();

  const q = new URLSearchParams(location.search);
  if (q.get('id')) { $('simId').value = q.get('id'); E.simId = q.get('id'); }
  document.querySelectorAll('.panel').forEach((p, i) => { p.style.animationDelay = (i * 70) + 'ms'; });
  updateTopics(); syncPedalUi(); setDriver('auto');
  if (q.get('ecu') === 'wokwi') { E.auto = false; setEcu('wokwi'); }
  else { E.auto = true; E.scIdx = 0; startRun(); }          // opens with the scenarios playing, so the page is alive
  window.__dash = { S, E, FX, SCN, startRun, resetRun, setEcu, setDriver, ingest, newRun };   // handle for tests
  (function initTheme() {
    let t = 'aurora'; try { t = localStorage.getItem('adas-theme') || t; } catch (e) { /* ignore */ }
    const q = /[?&]theme=(\w+)/.exec(location.search); if (q) t = q[1];
    setTheme(t);
  })();
  requestAnimationFrame(frame);
})();
