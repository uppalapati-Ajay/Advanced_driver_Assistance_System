// Browser dashboard <-> real firmware, lock-step over a mock MQTT bridge.
// usage: ECU_HOST=/path/to/host_binary node tests/e2e_wokwi_host.js   (needs Playwright)
const { chromium } = require('playwright');
const { spawn } = require('child_process');
const SP = process.env.SP || '/tmp';
(async () => {
  const ecu = spawn(process.env.ECU_HOST || '/tmp/adas_ecu_host', [], { stdio: ['pipe', 'pipe', 'ignore'] });
  let buf = '', waiters = [];
  ecu.stdout.on('data', d => { buf += d; let i; while ((i = buf.indexOf('\n')) >= 0) { const l = buf.slice(0, i); buf = buf.slice(i + 1); const w = waiters.shift(); if (w) w(l); } });
  const ask = (msg) => new Promise(res => { waiters.push(res); ecu.stdin.write(msg + '\n'); });
  let frames = 0;
  const b = await chromium.launch();
  const pg = await b.newPage({ viewport: { width: 1500, height: 1000 } });
  const errs = [];
  pg.on('pageerror', e => errs.push(e.message));
  await pg.exposeFunction('__bridge', async (topic, msg) => {
    if (!topic.endsWith('/sensor')) return null;
    frames++;
    const line = await ask(msg);
    return line.slice(line.indexOf(' ') + 1);
  });
  await pg.addInitScript(() => {
    window.mqtt = { connect() {
      const h = {};
      const c = { on(ev, fn) { h[ev] = fn; return c; }, subscribe() {}, end() {},
        publish(topic, msg) { window.__bridge(topic, msg).then(r => { if (r) setTimeout(() => h.message && h.message('adas/x/cmd', { toString: () => r }), 1); }); } };
      setTimeout(() => h.connect && h.connect(), 5);
      return c;
    } };
  });
  await pg.goto('file://' + require('path').resolve(__dirname, '../web/dashboard.html'));
  await pg.waitForTimeout(300);
  await pg.evaluate(() => { window.__dash.E.auto = false; window.__dash.setEcu('wokwi'); window.__dash.E.ts = 6; });
  const names = ['city', 'highway', 'slow', 'brake', 'cutin', 'ped', 'dropout'];
  for (let i = 0; i < 7; i++) {
    await pg.evaluate((i) => { const D = window.__dash; D.E.scIdx = i; D.resetRun(); D.startRun(); }, i);
    await pg.waitForFunction(() => window.__dash.E.phase === 'done', null, { timeout: 90000, polling: 100 });
    const r = await pg.evaluate(() => window.__dash.E.sim.S.result);
    console.log(names[i].padEnd(8), r.outcome, 'minGap=' + (r.minGap === null ? '-' : r.minGap.toFixed(2)));
  }
  console.log('MQTT frames exchanged:', frames, ' errors:', errs.length ? errs : 'none');
  // visible ESP32 run at normal speed for a screenshot
  await pg.evaluate(() => { const D = window.__dash; D.E.ts = 1; D.E.scIdx = 3; D.resetRun(); D.startRun(); });
  await pg.waitForFunction(() => window.__dash.S.mode >= 3, null, { timeout: 30000, polling: 100 });
  await pg.waitForTimeout(500);
  await pg.screenshot({ path: SP + '/e1_esp.png' });
  console.log('chip:', await pg.textContent('#chipTxt'));
  await b.close(); ecu.kill();
})();
