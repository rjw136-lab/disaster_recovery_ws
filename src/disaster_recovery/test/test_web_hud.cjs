// Browser regression tests. Run with Node and Puppeteer, no ROS graph or network required.
const { test, before, after } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const puppeteer = require('puppeteer');

const web = path.join(__dirname, '..', 'web');
const html = fs.readFileSync(path.join(web, 'phase4_telemetry_hud.html'));
const css = fs.readFileSync(path.join(web, 'hud.css'));
const fresh = { age_s: 0.1, online: true };
const snapshot = {
  robot: { x: 1.25, y: 0.25, yaw: 0, v: 0.1, w: 0 }, trail: [], scan_pts: [],
  robot_online: true, robot_ever_seen: true, pose_online: true, state: 'NORMAL_TELEOP',
  topics: { '/recovery/status': fresh, '/odom': fresh, '/heartbeat': fresh },
  gas: 0, gas_sensor_ok: null, min_lidar: 3.5, loop_hz: 10, uptime_s: 12.5,
  heartbeat_enabled: true, heartbeat_seq: 0, cbf: null, cbf_ms: 0, cbf_intv: 0,
};
let browser;
before(async () => { browser = await puppeteer.launch({ headless: true, pipe: true }); });
after(async () => { await browser?.close(); });

async function openHud(t) {
  const page = await browser.newPage();
  const errors = [];
  page.on('pageerror', err => errors.push(err.message));
  t.after(async () => { await page.close(); assert.deepEqual(errors, []); });
  await page.setRequestInterception(true);
  const commands = [];
  page.on('request', req => {
    const route = new URL(req.url()).pathname;
    if (route === '/') return req.respond({ contentType: 'text/html', body: html });
    if (route === '/hud.css') return req.respond({ contentType: 'text/css', body: css });
    if (route === '/api/map.png') return req.respond({
      contentType: 'image/svg+xml',
      body: '<svg xmlns="http://www.w3.org/2000/svg" width="32" height="32"><rect width="32" height="32" fill="#123456"/></svg>',
    });
    if (route === '/api/teleop') {
      commands.push(JSON.parse(req.postData()));
      return req.respond({ status: 204 });
    }
    return req.respond({ status: req.method() === 'POST' ? 401 : 204 });
  });
  await page.evaluateOnNewDocument(() => {
    window.EventSource = class { constructor() { window.stream = this; } };
    window.paint = () => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)));
  });
  await page.goto('http://hud.test/');
  await page.evaluate(() => window.stream.onopen());
  return {
    page, commands,
    send: data => page.evaluate(message => {
      window.stream.onmessage({ data: JSON.stringify(message) });
      return window.paint();
    }, data),
    text: id => page.$eval('#' + id, el => el.textContent.trim()),
    visible: id => page.$eval('#' + id, el => el.getClientRects().length > 0),
  };
}

test('the controller state determines the label and active phase', async t => {
  const { page, send, text } = await openHud(t);
  const cases = [
    ['INIT', /초기화/, -1], ['NORMAL_TELEOP', /수동 조종/, 0],
    ['EMERGENCY_STOP', /비상 정지/, 1], ['OBSTACLE_HOLD', /장애물.*대기/, 2],
    ['LOCAL_TD3_AVOIDANCE', /회피/, 2], ['BACKTRACKING_ROTATE', /회전/, 2],
    ['BACKTRACKING_TRANSLATE', /직진|이동/, 2], ['BACKTRACKING_HYBRID', /하이브리드/, 2],
    ['HANDOVER_TO_ARUCO', /인계/, 3], ['ARUCO_DOCKING', /도킹/, 3],
    ['MISSION_COMPLETE', /임무 완료/, 4], ['UNRECOGNIZED', /UNRECOGNIZED/, -1],
  ];
  for (const [state, label, step] of cases) {
    await send({ ...snapshot, state });
    assert.match(await text('state-text'), label);
    assert.equal(await page.evaluate(() => document.querySelector('.rail-step.active')?.id ?? ''),
      step < 0 ? '' : 'step-' + step);
  }
});

test('an event between snapshots does not replace the robot or stop rendering', async t => {
  const { send, text } = await openHud(t);
  await send(snapshot);
  await send({ new_event: { msg: 'alert <img>', tone: 'rose' } });
  assert.match(await text('event-log'), /alert <img>/);
  assert.equal(await text('pose-x'), '1.25');
  await send({ ...snapshot, robot: { ...snapshot.robot, x: 2.75 } });
  assert.equal(await text('pose-x'), '2.75');
});

test('measurements require fresh data, not just odometry or a publisher', async t => {
  const { send, text, visible } = await openHud(t);
  await send(snapshot);
  assert.doesNotMatch(await text('gas-val'), /안전|0\.00/);
  assert.doesNotMatch(await text('lidar-min-val'), /3\.50/);
  assert.ok(await visible('yolo-offline-overlay'));
  assert.doesNotMatch(await text('cbf-ms-val'), /0\.00/);
  const topics = { ...snapshot.topics, '/gas/level': fresh, '/detection/image': fresh };
  await send({ ...snapshot, topics, gas_sensor_ok: true, yolo_online: true });
  assert.match(await text('gas-val'), /0\.00/);
  assert.ok(!(await visible('yolo-offline-overlay')));
  await send({ ...snapshot, topics, gas_sensor_ok: false });
  assert.match(await text('gas-val'), /오류/);
  await send({ ...snapshot, topics: { '/odom': fresh, '/recovery/status': { online: false, age_s: 5 } } });
  assert.match(await text('state-text'), /지연|중단/);
  assert.doesNotMatch(await text('state-text'), /수동|복귀/);
});

test('live diagnostics preserve the wire values and do not leak into the next status', async t => {
  const { send, text } = await openHud(t);
  await send({ ...snapshot, fault: 'GAS_SENSOR_STALE (2.5s)', cbf_ms: 0.234, cbf_intv: 12,
    cbf: { total_steps: 84, intervention_steps: 12, mean_solve_ms: 0.234, max_solve_ms: 1.527,
      v_sign_reversals: 3, v_stall_toggles: 2, reverse_steps: 8, max_slack_seen: 0.0043, mq2_escape_steps: 1 },
    onboard_yolo_online: true, onboard_yolo: { state: 'ACTIVE', drops: { tf: 9 },
      latency_ms: { last: { infer: 153.25 }, avg: { total: 192.64 } } },
  });
  assert.match(await text('fault-val'), /지연|중단/);
  const diag = await text('diagnostics');
  for (const value of ['0.0043', '1.527', '153.25', '192.64', 'GAS_SENSOR_STALE']) {
    assert.ok(diag.includes(value), value);
  }
  assert.match(diag, /TF\s*9/);
  await send(snapshot);
  assert.doesNotMatch(await text('diagnostics'), /0\.0043|1\.527|153\.25|192\.64|GAS_SENSOR_STALE/);
});

test('HTTP disconnection never falls back to simulated telemetry', async t => {
  const { page, send, text, visible } = await openHud(t);
  await send(snapshot);
  await page.evaluate(() => { window.stream.onerror(); return window.paint(); });
  assert.match(await text('source-badge'), /재연결/);
  assert.ok(!(await visible('demo-controls')));
  assert.ok(await visible('yolo-offline-overlay'));
  assert.doesNotMatch(await text('event-log'), /데모 시작/);
  assert.doesNotMatch(await text('state-text'), /수동|복귀/);
  assert.doesNotMatch(await text('pose-x'), /1\.25|8\./);
  await page.evaluate(() => window.stream.onopen());
  await send(snapshot);
  assert.equal(await text('pose-x'), '1.25');
});

test('a rejected H request does not claim a changed heartbeat', async t => {
  const { page, send, text } = await openHud(t);
  await send(snapshot);
  const previous = await text('blackout-h-label');
  // Wait out the short keyboard debounce used for repeated H presses.
  await page.waitForFunction(() => performance.now() > 300);
  await page.keyboard.press('h');
  await page.waitForSelector('#auth-status-badge', { visible: true, timeout: 2000 });
  assert.equal(await text('blackout-h-label'), previous);
  assert.doesNotMatch(await text('event-log'), /단절 발동/);
});

test('gate status takes priority over the frozen frame and can expire', async t => {
  const { send, text, visible } = await openHud(t);
  const sg = { state: 'BLOCKED', cam_fwd_msgs: 12, cam_drop_msgs: 8, audio_fwd_msgs: 4,
    audio_drop_msgs: 2, cam_drop_bytes: 2048, heartbeat_age_s: 4.3 };
  await send({ ...snapshot, stream_gate_online: true, stream_gate: sg });
  assert.ok(await visible('gate-blocked-overlay'));
  assert.ok(!(await visible('yolo-offline-overlay')));
  const expired = { online: false, age_s: 4.1 };
  const topics = { ...snapshot.topics, '/stream_gate/status': expired, '/onboard_yolo/status': expired };
  await send({ ...snapshot, topics, stream_gate_online: false, stream_gate: sg, onboard_yolo_online: false });
  assert.ok(!(await visible('gate-blocked-overlay')));
  assert.ok(await visible('yolo-offline-overlay'));
  assert.doesNotMatch(await text('gate-counts-sub'), /12\/8/);
  for (const id of ['gate-pill', 'gate-state-badge', 'onboard-pill', 'onboard-state-badge']) {
    assert.match(await text(id), /지연/);
  }
});

test('a latched map remains visible without displaying an unobserved robot pose', async t => {
  const { page, send, text, visible } = await openHud(t);
  const map_meta = { rev: 1, width: 32, height: 32, resolution: 0.05, origin_x: -0.8, origin_y: -0.8 };
  await send({ ...snapshot, robot_ever_seen: false, pose_online: false, topics: {}, map_meta });
  assert.equal(await text('pose-x'), '—');
  assert.ok(await visible('map-message'));
  await page.waitForFunction(() => {
    const canvas = document.getElementById('tactical-canvas');
    const center = canvas.getContext('2d').getImageData(canvas.width / 2, canvas.height / 2, 1, 1);
    return center.data.join() === '18,52,86,255';
  }, { timeout: 1500 });
  await send({ ...snapshot, map_meta });
  assert.ok(!(await visible('map-message')));
  assert.equal(await text('pose-x'), '1.25');
});

test('losing SSE releases a held direction and reconnect never replays it', async t => {
  const { page, send, commands } = await openHud(t);
  await send(snapshot);
  await page.keyboard.down('w');
  await page.waitForResponse(res => res.url().endsWith('/api/teleop'), { timeout: 1500 });
  assert.ok(commands.some(c => c.v > 0));
  await page.evaluate(() => window.stream.onerror());
  await page.evaluate(() => window.stream.onopen());
  await send(snapshot);
  await new Promise(resolve => setTimeout(resolve, 250));
  assert.deepEqual(commands.at(-1), { v: 0, w: 0 });
  assert.ok(commands.slice(commands.findIndex(c => c.v === 0)).every(c => c.v === 0 && c.w === 0));
  await page.keyboard.up('w');
});

test('an open but silent stream expires even if log messages keep arriving', async t => {
  const { page, send, text } = await openHud(t);
  await send(snapshot);
  await page.evaluate(() => {
    window.stream.close = () => {};
    const stream = window.stream;
    window.keepLogging = setInterval(() => stream.onmessage({ data: '{"new_event":{"msg":"log"}}' }), 250);
  });
  await page.waitForFunction(() => document.querySelector('#pose-x').textContent === '—', { timeout: 5500 });
  await page.evaluate(() => clearInterval(window.keepLogging));
  assert.match(await text('source-badge'), /재연결/);
});

test('narrow viewports show all map, gate and onboard readouts', async t => {
  const { page, send } = await openHud(t);
  const stream_gate = { state: 'OPEN', cam_fwd_bytes: 278400, cam_drop_bytes: 1024, cam_fwd_msgs: 3212,
    cam_drop_msgs: 80, audio_fwd_msgs: 3044, audio_drop_msgs: 90, heartbeat_age_s: 0.1 };
  const onboard_yolo = { state: 'ACTIVE', rate_hz: 2.5, temp_c: 65.6, total_ms_avg: 120.4,
    frames: 1921, published: 317, tracks: 5 };
  await send({ ...snapshot, stream_gate_online: true, stream_gate, onboard_yolo_online: true, onboard_yolo,
    cross_mode: 'YIELD', map_meta: { rev: 0 }, robot_model: { loaded: true, name: 'turtlebot3_burger' } });
  for (const width of [320, 390, 768, 1280]) {
    await page.setViewport({ width, height: 800 });
    const clipped = await page.evaluate(() =>
      [...document.querySelectorAll('.readout, .tile > div, .console, .diag-grid .mono, .app')]
        .filter(el => el.scrollWidth > el.clientWidth + 1).map(el => el.id || el.className));
    assert.deepEqual(clipped, [], String(width));
  }
});
