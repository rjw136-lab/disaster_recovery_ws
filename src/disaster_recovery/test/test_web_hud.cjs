// Browser regression tests. Run with Node and Puppeteer, no ROS graph or network required.
const { test, before, after } = require('node:test');
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const fs = require('node:fs');
const http = require('node:http');
const path = require('node:path');
const puppeteer = require('puppeteer');

const web = path.join(__dirname, '..', 'web');
const html = fs.readFileSync(path.join(web, 'phase4_telemetry_hud.html'));
const css = fs.readFileSync(path.join(web, 'hud.css'));
const view3d = fs.readFileSync(path.join(web, 'view3d.js'));
const fresh = { age_s: 0.1, online: true };
const snapshot = {
  robot: { x: 1.25, y: 0.25, yaw: 0, v: 0.1, w: 0 }, trail: [], scan_pts: [],
  robot_online: true, robot_ever_seen: true, pose_online: true, state: 'NORMAL_TELEOP',
  topics: { '/recovery/status': fresh, '/odom': fresh, '/heartbeat': fresh },
  gas: 0, gas_sensor_ok: null, min_lidar: 3.5, loop_hz: 10, uptime_s: 12.5,
  heartbeat_enabled: true, heartbeat_seq: 0, cbf: null, cbf_ms: 0, cbf_intv: 0,
};
// The 3D pages are drawn by the processor, which every computer can do. HUD_TEST_ANGLE=gl-egl uses the graphics card.
const angle = process.env.HUD_TEST_ANGLE || 'swiftshader';
const onCard = [`--use-angle=${angle}`, angle === 'swiftshader' ? '--enable-unsafe-swiftshader' : '--ignore-gpu-blocklist'];
let browser, browser3d;
before(async () => {
  browser = await puppeteer.launch({ headless: true, pipe: true, args: ['--disable-3d-apis'] });
  await new Promise(resolve => drawn.server.listen(0, '127.0.0.1', resolve));
  browser3d = await puppeteer.launch({ headless: true, pipe: true, args: [...onCard,
    '--disable-features=LocalNetworkAccessChecks,LocalNetworkAccessChecksWebSockets',      // the page itself comes from no address
    `--host-resolver-rules=MAP hud.test 127.0.0.1:${drawn.server.address().port}`] });
  const painter = await browser3d.newPage();
  for (const colour of ['#ff8000', '#0080ff']) {
    drawn.jpeg[colour] = Buffer.from((await painter.evaluate(fill => {
      const canvas = Object.assign(document.createElement('canvas'), { width: 1536, height: 896 }), c = canvas.getContext('2d');
      c.fillStyle = fill;
      c.fillRect(0, 0, 1536, 896);
      return canvas.toDataURL('image/jpeg');
    }, colour)).split(',')[1], 'base64');
  }
  await painter.close();
});
after(async () => { await browser?.close(); await browser3d?.close(); drawn.server.close(); });

// The pictures that the GPU server draws reach the page over a real WebSocket. Tests run one after another, so one
// server is enough. `feed` is the JPEG it keeps sending, or null for a line that stays open without a word.
const drawn = { server: http.createServer((_, res) => { res.writeHead(404); res.end(); }), jpeg: {}, lines: new Set(), others: new Set(), opened: 0, feed: null, about: null, refuse: false };
drawn.server.on('upgrade', (req, line) => {
  if (drawn.refuse) return line.end('HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n');
  const accept = crypto.createHash('sha1').update(req.headers['sec-websocket-key'] + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest('base64');
  line.write(`HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: ${accept}\r\n\r\n`);
  const lines = req.url === '/video/drive' ? drawn.lines : drawn.others;
  lines.add(line);
  if (lines === drawn.lines) drawn.opened += 1;
  const timer = setInterval(() => {
    if (!drawn.feed) return;
    const message = (kind, body) => {
      const n = body.length;                         // a browser ends the line when a short length takes the long form
      return Buffer.concat([Buffer.from(n < 126 ? [kind, n] : [kind, 126, n >> 8, n & 255]), body]);
    };
    if (lines === drawn.others && drawn.about) line.write(message(0x81, Buffer.from(JSON.stringify(drawn.about))));
    line.write(message(0x82, drawn.feed));
  }, 50);
  const gone = () => { clearInterval(timer); lines.delete(line); line.destroy(); };
  line.on('data', gone).on('close', gone).on('error', gone);
});

// Pictures the page may ask for: one colour each, so that a test can find them again on the screen
const svg = (w, h, colour) => ({ contentType: 'image/svg+xml',
  body: `<svg xmlns="http://www.w3.org/2000/svg" width="${w}" height="${h}"><rect width="${w}" height="${h}" fill="${colour}"/></svg>` });

async function openHud(t, { use = browser, answers = {}, script = view3d } = {}) {
  const context = await use.createBrowserContext();
  const page = await context.newPage();
  const errors = [];
  page.on('pageerror', err => errors.push(err.message));
  page.on('console', msg => { if (msg.text().startsWith('view3d')) errors.push(msg.text()); });
  t.after(async () => { await context.close(); assert.deepEqual(errors, []); });
  await page.setRequestInterception(true);
  const commands = [], orders = [];
  page.on('request', req => {
    const route = new URL(req.url()).pathname;
    if (route === '/') return req.respond({ contentType: 'text/html', body: html });
    if (route === '/hud.css') return req.respond({ contentType: 'text/css', body: css });
    if (route === '/view3d.js') return req.respond({ contentType: 'text/javascript', body: script });
    if (typeof answers[route] === 'function') return answers[route](req);
    if (answers[route]) return req.respond(answers[route]);
    if (route === '/api/map.png') return req.respond(svg(32, 32, '#123456'));
    if (route === '/api/walls.json') return req.respond({ contentType: 'application/json', body: '[]' });
    if (route === '/api/teleop') {
      const { v, w, ...order } = JSON.parse(req.postData());
      commands.push({ v, w });
      orders.push(order);
      return req.respond({ status: 204 });
    }
    return req.respond({ status: req.method() === 'POST' ? 401 : 204 });
  });
  await page.evaluateOnNewDocument(() => {
    window.EventSource = class {
      constructor() { this.closed = false; window.stream = this; }
      close() { this.closed = true; }
    };
    window.paint = () => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)));
  });
  await page.goto('http://hud.test/');
  await page.evaluate(() => window.stream.onopen());
  return {
    page, commands, orders,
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

test('an H return distinguishes a stop command, missing commands and the switch back to WASD', async t => {
  const { send, text, visible } = await openHud(t);
  const paused = { ...snapshot, heartbeat_enabled: false, state: 'BACKTRACKING_HYBRID', fault: 'HEARTBEAT_TIMEOUT',
    robot: { ...snapshot.robot, v: 0, w: 0 }, topics: { ...snapshot.topics, '/cmd_vel': fresh } };
  await send(paused);
  assert.match(await text('state-text'), /복귀 요청.*정지 명령/);
  assert.match(await text('return-note'), /H.*WASD/);
  await send({ ...paused, topics: snapshot.topics });
  assert.match(await text('state-text'), /명령 미수신/);
  await send({ ...paused, robot: { ...paused.robot, w: -0.2 } });
  assert.match(await text('state-text'), /하이브리드/);
  await send({ ...paused, state: 'GAS_ESCAPE', fault: 'GAS_HAZARD' });
  assert.match(await text('state-text'), /가스/);
  assert.doesNotMatch(await text('return-note'), /H.*WASD/);
  await send(snapshot);
  assert.ok(!(await visible('return-note')));
});

test('a blocked H return stays incomplete and names the operator handover', async t => {
  const { send, text } = await openHud(t);
  await send({ ...snapshot, heartbeat_enabled: false, state: 'BACKTRACKING_HYBRID',
    fault: 'HEARTBEAT_TIMEOUT (3.1s > 3s) RETURN_BLOCKED', robot: { ...snapshot.robot, v: 0, w: 0 },
    topics: { ...snapshot.topics, '/cmd_vel': fresh } });
  assert.match(await text('state-text'), /복귀 정체/);
  assert.match(await text('fault-val'), /근접 장애물/);
  assert.match(await text('return-note'), /H.*WASD/);
  await send(snapshot);
  assert.doesNotMatch(await text('state-text'), /복귀 정체/);
});

test('an H return with zero commands names late scans and odometry even while the topic still says online', async t => {
  const { page, send, text } = await openHud(t);
  const topic = age_s => ({ age_s, online: age_s <= 3 });
  const paused = (scan, odom) => ({ ...snapshot, heartbeat_enabled: false, state: 'BACKTRACKING_HYBRID',
    fault: 'HEARTBEAT_TIMEOUT', robot: { ...snapshot.robot, v: 0, w: 0 },
    topics: { ...snapshot.topics, '/cmd_vel': fresh, '/scan': topic(scan), '/odom': topic(odom) } });
  for (const age of [0.79, 2.104, 3.967]) {
    await send(paused(age, 0.03));
    assert.match(await text('state-text'), /라이다 수신 지연.*복귀 대기/);
    assert.ok((await text('return-note')).includes('라이다 ' + age + '초'));
    assert.match(await text('return-note'), /H.*WASD/);
  }
  await send(paused(0.5, 0.501));
  assert.match(await text('state-text'), /주행계 수신 지연.*복귀 대기/);
  assert.doesNotMatch(await text('state-text'), /라이다/);
  await send(paused(2.1, 1.3));
  assert.match(await text('state-text'), /라이다.*주행계.*복귀 대기/);
  assert.match(await text('return-note'), /라이다 2\.1초.*주행계 1\.3초/);
  assert.ok(await page.$eval('#state-text', el => el.scrollWidth <= el.clientWidth));
  await send(paused(0.5, 0.5));
  assert.match(await text('state-text'), /복귀 요청.*정지 명령/);
  assert.doesNotMatch(await text('return-note'), /라이다|주행계/);
  const delayed = paused(0.8, 0.03);
  await send({ ...delayed, robot: { ...delayed.robot, w: 0.2 } });
  assert.match(await text('state-text'), /하이브리드/);
  await send({ ...delayed, topics: { ...delayed.topics, '/cmd_vel': { online: false } } });
  assert.match(await text('state-text'), /명령 미수신/);
});

test('a single-model person candidate from an old server does not raise an alarm or hide audio and confirmed alerts', async t => {
  const { send, text, visible } = await openHud(t);
  const candidate = '사람일 수 있음 · 거리 3.4 m (신뢰도 31 %)';
  await send({ ...snapshot, victim_alert: candidate });
  await send({ new_event: { msg: candidate, tone: 'rose' } });
  assert.ok(!(await visible('alert-banner')));
  assert.doesNotMatch(await text('event-log'), /사람일 수 있음/);
  await send({ ...snapshot, victim_alert: candidate, audio_alert: '구조 요청' });
  assert.equal(await text('alert-banner-text'), '구조 요청');
  await send({ ...snapshot, victim_alert: 'SURVIVOR_DETECTED|Confidence:0.89' });
  assert.match(await text('alert-banner-text'), /사람 발견.*89/);
  await send({ new_event: { msg: '사람 발견', tone: 'rose' } });
  assert.match(await text('event-log'), /사람 발견/);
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
    const stream = window.stream;
    window.expiringStream = stream;
    window.keepLogging = setInterval(() => stream.onmessage({ data: '{"new_event":{"msg":"log"}}' }), 250);
  });
  await page.waitForFunction(() => document.querySelector('#pose-x').textContent === '—', { timeout: 5500 });
  await page.evaluate(() => clearInterval(window.keepLogging));
  assert.ok(await page.evaluate(() => window.expiringStream.closed && window.expiringStream !== window.stream));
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
  await page.evaluate(() => { for (const id of ['diag', 'sensors', 'log']) document.querySelector(`[data-panel="${id}"]`).click(); });
  for (const width of [320, 390, 768, 1280]) {
    await page.setViewport({ width, height: 800 });
    const stop = await page.$eval('#btn-stop', el => el.getBoundingClientRect().toJSON());
    assert.ok(stop.left >= 0 && stop.right <= width && stop.bottom <= 800 && stop.width > 60, 'stop in reach at ' + width);
    const clipped = await page.evaluate(() =>
      [...document.querySelectorAll('.readout, .tile > div, .console, .diag-grid .mono, .app')]
        .filter(el => el.scrollWidth > el.clientWidth + 1).map(el => el.id || el.className));
    assert.deepEqual(clipped, [], String(width));
  }
});

// ---- driving keys ----
const drives = c => c.v !== 0 || c.w !== 0;
const wait = ms => new Promise(resolve => setTimeout(resolve, ms));

test('SPACE stops whatever has the focus, and a held key needs a new press', async t => {
  const { page, send, commands } = await openHud(t);
  await send(snapshot);
  await page.focus('#speed-v');
  await page.keyboard.down('w');                 // letters drive even with the speed slider focused
  await wait(200);
  assert.ok(commands.some(drives));
  await page.keyboard.down('Space');
  await wait(60);
  assert.deepEqual(commands.at(-1), { v: 0, w: 0 });
  await page.keyboard.down('d');                 // ignored while stop is held
  await page.keyboard.up('Space');
  const stopped = commands.length;
  await wait(250);                               // W is still down
  assert.ok(!commands.slice(stopped).some(drives));
  await page.keyboard.up('w');
  await page.keyboard.up('d');
  await page.keyboard.down('w');
  await wait(60);
  assert.ok(drives(commands.at(-1)));
  await page.keyboard.up('w');
});

test('SPACE never clicks the focused button', async t => {
  const { page, send } = await openHud(t);
  await send(snapshot);
  await page.focus('#btn-clear-trail');
  await page.keyboard.press('Space');
  assert.doesNotMatch(await page.$eval('#event-log', el => el.textContent), /궤적/);
});

test('shortcuts of the browser do not drive the robot', async t => {
  const { page, send, commands } = await openHud(t);
  await send(snapshot);
  await page.keyboard.down('Control');
  await page.keyboard.down('d');
  await wait(120);
  assert.ok(!commands.some(drives));
  await page.keyboard.up('d');
  await page.keyboard.up('Control');
});

test('a hidden page lets go of the keys', async t => {
  const { page, send, commands } = await openHud(t);
  await send(snapshot);
  await page.keyboard.down('w');
  await wait(120);
  await page.evaluate(() => {
    Object.defineProperty(document, 'hidden', { value: true });
    document.dispatchEvent(new Event('visibilitychange'));
  });
  await wait(250);
  assert.deepEqual(commands.at(-1), { v: 0, w: 0 });
  await page.keyboard.up('w');
});

test('every command has a number, so that the node can tell a late one', async t => {
  const { page, send, orders } = await openHud(t);
  await send(snapshot);
  await page.keyboard.down('w');
  await wait(250);
  await page.keyboard.up('w');
  await wait(80);
  assert.ok(orders.length > 4 && orders[0].page.length > 5);
  assert.ok(orders.every((o, i) => o.page === orders[0].page && o.seq === i + 1), JSON.stringify(orders));
});

test('every command says when the key was held by the clock of the control PC, and a refused one is told of', async t => {
  let why = '', clock = null;
  const sent = [], ahead = 7000 - Date.now() / 1000;       // that clock counts from somewhere else
  const { page, send, text } = await openHud(t, { answers: { '/api/teleop': req => {
    sent.push([JSON.parse(req.postData()), Date.now() / 1000]);
    return req.respond({ status: why ? 409 : 204, headers: { 'X-Why': why, ...(clock && { 'X-Clock': String(clock()) }) } });
  } } });
  await page.keyboard.press('Space');
  await until(() => sent.length > 0);
  assert.ok(!('at' in sent[0][0]), 'nobody has told the clock yet');
  await send({ ...snapshot, clock_s: ahead + Date.now() / 1000 - 0.5 });       // this state was half a second on its way
  for (let k = 0; k < 3; k++) await send({ ...snapshot, clock_s: ahead + Date.now() / 1000 });
  sent.length = 0;
  await page.keyboard.down('w');
  await wait(300);
  assert.ok(sent.length > 2 && sent.every(([{ at }, came]) => Math.abs(at - came - ahead) < 0.15), JSON.stringify(sent));
  assert.ok(sent.every(([{ since }]) => since === sent[0][0].since) && Math.abs(sent[0][0].since - sent[0][0].at) < 0.05, 'since when the key is down');
  assert.doesNotMatch(await text('event-log'), /통신이 늦어/);
  why = 'late';
  await wait(400);
  assert.equal((await text('event-log')).match(/통신이 늦어/g).length, 1, 'once, not twelve times a second');
  why = '';
  await page.keyboard.up('w');

  await page.evaluate(() => window.stream.onerror());          // from now on every state is 0.65 s on its way
  await page.evaluate(() => window.stream.onopen());
  await send({ ...snapshot, clock_s: ahead + Date.now() / 1000 - 0.65 });
  clock = () => ahead + Date.now() / 1000;                      // the answers to the commands are quick
  await page.keyboard.down('w');
  await wait(300);
  assert.ok(Math.abs(sent.at(-1)[0].at - sent.at(-1)[1] - ahead) < 0.15, JSON.stringify(sent.at(-1)));

  why = 'stopped';                                              // someone else presses stop
  await until(() => sent.at(-1)[0].v === 0);
  why = '';
  sent.length = 0;
  await wait(300);
  assert.ok(sent.every(([{ v }]) => v === 0), 'the key is still down, but it must be pressed anew');
  assert.match(await text('event-log'), /다른 화면에서 로봇을 정지시켰다/);
  await send(snapshot);
  await page.keyboard.up('w');
  await page.keyboard.down('w');
  await until(() => sent.at(-1)?.[0].v > 0);
  await page.keyboard.up('w');
});

test('a key that was pressed and let go while the page was busy does not move the robot', async t => {
  const { page, send, commands } = await openHud(t);
  await send(snapshot);
  await page.evaluate(() => {                        // as the browser delivers it after a second in which nothing ran
    const event = (kind, ago) => { const e = new KeyboardEvent(kind, { code: 'KeyW', key: 'w', bubbles: true }); Object.defineProperty(e, 'timeStamp', { value: performance.now() - ago }); return e; };
    window.dispatchEvent(event('keydown', 870));
    window.dispatchEvent(event('keyup', 810));
  });
  await wait(100);
  assert.ok(commands.every(c => c.v === 0), JSON.stringify(commands));
  await page.keyboard.down('w');
  await wait(100);
  assert.ok(commands.some(c => c.v > 0));
  const before = commands.length;
  await page.evaluate(() => { for (const end = performance.now() + 600; performance.now() < end;); });
  await page.keyboard.up('w');
  await wait(150);
  assert.ok(commands.length > before);
});

test('a stop that is held stays held when a panel is opened or another stop is let go', async t => {
  const { page, send, commands } = await openHud(t);
  await send(snapshot);
  await page.keyboard.down('Space');
  await page.click('[data-panel="diag"]');
  await page.click('#btn-stop');
  const before = commands.length;
  await page.keyboard.down('w');
  await wait(200);
  assert.ok(!commands.slice(before).some(drives));
  await page.keyboard.up('w');
  await page.keyboard.up('Space');
  await page.keyboard.down('w');
  await wait(60);
  assert.ok(drives(commands.at(-1)));
  await page.keyboard.up('w');
});

test('a direction button lets go wherever the finger is lifted', async t => {
  const { page, send, commands } = await openHud(t);
  await send(snapshot);
  const touch = (target, type) => page.evaluate((to, kind) => {
    const el = to ? document.querySelector(to) : document.body;
    el.dispatchEvent(new PointerEvent(kind, { pointerId: 7, bubbles: true, cancelable: true }));
  }, target, type);
  await touch('#key-up', 'pointerdown');           // the browser knows no pointer 7: the capture fails
  await wait(120);
  assert.ok(!commands.some(drives));
  await page.evaluate(() => { document.querySelector('#key-up').setPointerCapture = () => {}; });
  await touch('#key-up', 'pointerdown');
  await wait(120);
  assert.ok(commands.some(drives));
  await touch('', 'pointerup');
  await wait(60);
  const stopped = commands.length;
  await wait(200);
  assert.ok(!commands.slice(stopped - 1).some(drives));
});

test('the menu of the right mouse button lets go of the keys', async t => {
  const { page, send, commands } = await openHud(t);
  await send(snapshot);
  await page.keyboard.down('w');
  await wait(100);
  assert.ok(commands.some(drives));
  await page.evaluate(() => document.body.dispatchEvent(new MouseEvent('contextmenu', { bubbles: true, cancelable: true })));
  await wait(60);
  const stopped = commands.length;
  await wait(200);
  assert.ok(!commands.slice(stopped - 1).some(drives));
  await page.keyboard.up('w');
});

test('ENTER on a focused stop button stops', async t => {
  const { page, send, commands } = await openHud(t);
  await send(snapshot);
  for (const button of ['#btn-stop', '#key-stop']) {
    await page.keyboard.down('w');
    await wait(100);
    assert.ok(drives(commands.at(-1)));
    await page.focus(button);
    await page.keyboard.press('Enter');
    await wait(60);
    const stopped = commands.length;
    await wait(200);
    assert.ok(!commands.slice(stopped - 1).some(drives), button);
    await page.keyboard.up('w');
  }
});

test('the direction keys wait for data of the robot', async t => {
  assert.equal((String(html).match(/class="keycap" disabled/g) || []).length, 4);
  const { page, commands } = await openHud(t);
  await page.keyboard.down('w');
  await wait(120);
  assert.ok(!commands.some(drives));
  await page.keyboard.up('w');
});

test('a 3D view that fails leaves the map from above and the rest of the page', async t => {
  const { page, send, text, commands } = await openHud(t, { use: browser3d, script: 'window.createView3D = () => { throw new Error("shader"); };' });
  await send({ ...snapshot, state: 'NORMAL_TELEOP' });
  assert.notEqual(await text('state-text'), '');
  assert.match(await page.$eval('#event-log', el => el.textContent), /위에서 본 지도/);
  await page.keyboard.down('w');
  await wait(100);
  await page.keyboard.up('w');
  await wait(80);
  assert.ok(commands.some(drives));
  assert.deepEqual(commands.at(-1), { v: 0, w: 0 });
});

test('a shape that arrives after its map was replaced is not shown', async t => {
  let answer = null;
  const { page, send } = await openHud(t, { use: browser3d, answers: {
    '/api/camera.json': { contentType: 'application/json', body: '{"rows":2,"cols":2}' },
    '/api/shape.bin': req => { answer = () => req.respond({ contentType: 'application/octet-stream', body: Buffer.alloc(8) }); },
    '/api/shape.jpg': svg(8, 8, '#ff0000'),
  }, script: String(view3d) + ';{ const make = window.createView3D; window.shapes = 0; window.createView3D = c => { const v = make(c); v.setShape = () => { window.shapes += 1; }; return v; }; }' });
  const shape = (rev, map) => ({ ...snapshot, scene: { depth: 'ok', floor: null, shape: { rev, map, pose: [0, 0, 0], age_s: 0 }, pins: [] } });
  await send(shape(5, 0));
  while (!answer) await wait(20);
  await send(shape(6, 1));
  answer();
  await wait(150);
  assert.equal(await page.evaluate(() => window.shapes), 0);
  answer = null;
  await send(shape(6, 1));
  while (!answer) await wait(20);
  answer();
  await wait(150);
  assert.equal(await page.evaluate(() => window.shapes), 1);
});

// ---- panels ----
test('closing the driving panel stops the robot and switches the keys off; stop stays in reach', async t => {
  const { page, send, commands, visible } = await openHud(t);
  await page.setViewport({ width: 1400, height: 850 });
  await send(snapshot);
  assert.ok(await visible('panel-drive'));
  await page.keyboard.down('w');
  await wait(120);
  await page.click('[data-close="drive"]');
  await wait(120);
  assert.deepEqual(commands.at(-1), { v: 0, w: 0 });
  await page.keyboard.up('w');
  const before = commands.length;
  await page.keyboard.press('a');
  await wait(100);
  assert.ok(!commands.slice(before).some(drives));
  for (const id of ['btn-stop', 'state-text', 'heartbeat-status', 'strip-lidar', 'strip-gas', 'yolo-offline-overlay']) assert.ok(await visible(id), id);
  await page.click('#btn-stop');
  await wait(60);
  assert.ok(commands.length > before);
  await page.click('[data-panel="drive"]');
  await page.keyboard.down('a');
  await wait(60);
  assert.ok(drives(commands.at(-1)));
  await page.keyboard.up('a');
});

test('the page says that stop does not reach the motors during the autonomous return', async t => {
  const { send, visible } = await openHud(t);
  await send(snapshot);
  assert.ok(!(await visible('return-note')));
  await send({ ...snapshot, state: 'BACKTRACKING_HYBRID' });
  assert.ok(await visible('return-note'));
});

test('a panel can be moved and never leaves the window', async t => {
  const { page, send } = await openHud(t);
  await page.setViewport({ width: 1400, height: 850 });
  await send(snapshot);
  const place = () => page.$eval('#panel-drive', el => { const b = el.getBoundingClientRect(); return [b.left, b.top, b.right, b.bottom]; });
  const [x, y] = await place();
  await page.mouse.move(x + 60, y + 15);
  await page.mouse.down();
  await page.mouse.move(x + 360, y - 85, { steps: 4 });
  const moved = await place();
  assert.ok(Math.abs(moved[0] - x - 300) < 2 && Math.abs(moved[1] - y + 100) < 2, String(moved));
  await page.mouse.move(-500, -500);
  await page.mouse.up();
  const [left, top] = await place();
  assert.ok(left >= 0 && top >= 0);
});

const boxOf = (page, id) => page.evaluate(i => document.getElementById(i).getBoundingClientRect().toJSON(), id);
const apart = (a, b) => a.right <= b.left || b.right <= a.left || a.bottom <= b.top || b.bottom <= a.top;

test('the diagnosis and sensor panels open beside the camera and leave the buttons free', async t => {
  const { page, send } = await openHud(t);
  for (const [width, height] of [[1600, 900], [1920, 1080], [1366, 650], [1000, 800]]) {
    await page.setViewport({ width, height });
    await send(snapshot);
    if (width === 1600) for (const id of ['diag', 'sensors']) await page.click(`[data-panel="${id}"]`);
    for (const beside of [false, true]) {
      await page.click('#btn-camera-size');
      if (beside) await page.click('#btn-camera-size');
      const camera = await boxOf(page, 'vision-card'), diag = await boxOf(page, 'panel-diag'), sensors = await boxOf(page, 'panel-sensors');
      const dock = await page.$eval('.map-overlay.dock', el => el.getBoundingClientRect().toJSON());
      assert.ok(diag.height > 100 && sensors.height > 100, `${width}: a panel is closed`);
      assert.ok(diag.left >= 0 && sensors.left >= 0, `${width}: a panel leaves the window`);
      if (width === 1000) continue;                        // too small for all of them beside each other
      for (const [name, box] of [['diagnosis', diag], ['sensors', sensors]]) assert.ok(apart(camera, box), `${width}: the ${name} panel covers the camera`);
      assert.ok(apart(dock, diag), `${width}: the diagnosis panel covers the buttons`);
    }
  }
});

test('the camera window is dragged to a size, stands beside the map, and the browser remembers both', async t => {
  const { page, send, text } = await openHud(t);
  await page.setViewport({ width: 1920, height: 950 });
  await send(snapshot);
  const camera = () => boxOf(page, 'vision-card'), view = () => boxOf(page, 'view'), grip = async () => { const b = await boxOf(page, 'camera-grip'); return [b.left + 12, b.top + 12]; };
  const drag = async (dx, dy) => { const [x, y] = await grip(); await page.mouse.move(x, y); await page.mouse.down(); await page.mouse.move(x + dx, y + dy, { steps: 4 }); await page.mouse.up(); };
  assert.equal((await camera()).width, 410);
  await drag(-60, 0);
  assert.equal((await camera()).width, 470);
  await drag(0, -80);                                      // upwards: 80 px lower is 60 px narrower
  assert.equal((await camera()).width, 410);
  await drag(1500, 0);
  assert.equal((await camera()).width, 190);
  await drag(-1500, 0);                                    // it never leaves the window
  const largest = await camera(), stage = await page.$eval('.stage', el => el.getBoundingClientRect().toJSON());
  assert.ok(largest.width > 500 && largest.bottom <= stage.bottom, JSON.stringify(largest));

  await page.click('#btn-camera-size');
  assert.equal(await text('btn-camera-size'), '작은 창으로');
  assert.ok((await view()).right <= (await camera()).left && (await camera()).right <= stage.right + 1);
  await page.reload({ waitUntil: 'domcontentloaded' });
  assert.ok((await view()).right <= (await camera()).left);
  await page.click('#btn-camera-size');
  assert.equal((await camera()).width, largest.width);
  assert.equal((await view()).width, stage.width);

  await page.click('#btn-camera-size');
  await page.setViewport({ width: 1000, height: 700 });    // a small window makes the camera small, but only as long as it is
  await page.reload({ waitUntil: 'domcontentloaded' });
  await page.setViewport({ width: 1920, height: 950 });
  await page.click('#btn-camera-size');
  assert.equal((await camera()).width, largest.width);
  await page.click('#btn-camera-size');

  await page.setViewport({ width: 800, height: 900 });     // a narrow window: one below the other, as before
  const [map, below] = [await view(), await camera()];
  assert.ok(map.width > 700 && below.width > 700 && below.height > 300 && map.bottom <= below.top, JSON.stringify([map, below]));
});

test('dragging the camera window does not turn the view, and the arrow keys still drive', async t => {
  const turned = [];
  const { page, send, commands } = await openHud(t, { answers: { '/api/drive_view': req => { turned.push(req.postData()); req.respond({ status: 204 }); } } });
  await page.setViewport({ width: 1920, height: 950 });
  await send(snapshot);
  const b = await boxOf(page, 'camera-grip'), before = turned.length;
  await page.mouse.move(b.left + 10, b.top + 10);
  await page.mouse.down();
  await page.mouse.move(b.left - 80, b.top + 90, { steps: 5 });
  await page.mouse.up();
  assert.equal(turned.length, before);
  await page.keyboard.down('ArrowUp');
  await send(snapshot);
  await page.keyboard.up('ArrowUp');
  assert.ok(commands.some(c => c.v > 0), JSON.stringify(commands));
});

// ---- the map ----
const mapMeta = { rev: 1, width: 64, height: 64, resolution: 0.05, origin_x: -1.6, origin_y: -1.6 };
// Read within the frame that drew the picture: a WebGL canvas is empty afterwards
const pixels = (page, id, test) => page.evaluate((canvasId, body) => new Promise(resolve => requestAnimationFrame(() => {
  const canvas = document.getElementById(canvasId), copy = document.createElement('canvas');
  copy.width = canvas.width; copy.height = canvas.height;
  const g = copy.getContext('2d');
  g.drawImage(canvas, 0, 0);
  const { data } = g.getImageData(0, 0, copy.width, copy.height), hit = new Function('r', 'g', 'b', 'return ' + body);
  let n = 0, sx = 0, sy = 0;
  for (let i = 0; i < data.length; i += 4) if (hit(data[i], data[i + 1], data[i + 2])) { n++; sx += i / 4 % copy.width; sy += Math.floor(i / 4 / copy.width); }
  resolve({ n, x: sx / n / copy.width, y: sy / n / copy.height });
})), id, test);

test('robot, scan and start are drawn where they are in the map, not where the wheels say', async t => {
  const { page, send, text, visible } = await openHud(t);
  const map_from_odom = { x: 2, y: 1, yaw: Math.PI / 2, online: true };
  await send({ ...snapshot, map_meta: mapMeta, map_from_odom, topics: { ...snapshot.topics, '/scan': fresh } });
  await page.waitForFunction(() => document.getElementById('map-badge').textContent.includes('SLAM'), { timeout: 1500 }).catch(() => {});
  await send({ ...snapshot, map_meta: mapMeta, map_from_odom });
  // odom (1.25, 0.25) turned by 90 degrees and moved by (2, 1)
  assert.deepEqual([await text('pose-x'), await text('pose-y'), await text('pose-yaw')], ['1.75', '2.25', '90']);
  assert.equal(await text('dist-base'), '1.27');
  assert.ok(!(await visible('map-note')));
  await send({ ...snapshot, map_meta: mapMeta, map_from_odom: { ...map_from_odom, online: false } });
  assert.ok(await visible('map-note'));
  await send({ ...snapshot, map_meta: mapMeta, map_from_odom: null });
  assert.match(await text('map-note'), /바퀴/);
});

test('without WebGL the map is shown from above', async t => {
  const { page, send, visible, text } = await openHud(t);
  await send(snapshot);
  assert.ok(!(await visible('view3d-canvas')));
  assert.match(await text('event-log'), /WebGL/);
  await page.click('#btn-view');
  assert.ok(!(await visible('view3d-canvas')));
});

test('from behind: the photographed floor, walls and the present picture stand in their place', async t => {
  const rows = 40, cols = 30, depth = new Uint16Array(rows * cols);
  for (let r = 14; r < 24; r++) for (let c = 10; c < 20; c++) depth[r * cols + c] = 1200;
  // A lens 0.11 m high that looks straight ahead: right = -y, down = -z, forward = x
  const cam = { rows, cols, width: 480, height: 640, fx: 530, fy: 530, cx: 240, cy: 320,
    foot_from_cam: [[0, 0, 1, 0.1], [-1, 0, 0, 0], [0, -1, 0, 0.11]] };
  const wall = [2.5, -1.5, 1, 2.6, -1.5, 1, 2.6, 1.5, 1, 2.5, 1.5, 1];
  const { page, send, visible, text } = await openHud(t, { use: browser3d, answers: {
    '/api/walls.json': { contentType: 'application/json', body: JSON.stringify([wall]) },
    '/api/floor/0_0.webp': svg(400, 400, '#00ff00'),
    '/api/camera.json': { contentType: 'application/json', body: JSON.stringify(cam) },
    '/api/shape.bin': { contentType: 'application/octet-stream', body: Buffer.from(depth.buffer) },
    '/api/shape.jpg': svg(480, 640, '#ff00ff'),
    '/api/pins/7.jpg': svg(480, 640, '#0000ff'),
  } });
  await page.setViewport({ width: 1400, height: 850 });
  const scene = { depth: 'ok', floor: { tile_m: 4, tiles: [[0, 0, 3]] }, shape: { rev: 1, pose: [0.5, 1, 0], age_s: 0.1 },
    pins: [{ id: 7, x: 1.6, y: 0.4, yaw: 0, person: false, age_s: 75 }] };
  const semantic_objects = [{ marker_id: 3, class_name: 'person', x: 1.7, y: -0.8, radius: 0.4, channel: 2 }];
  const data = { ...snapshot, robot: { x: 0.5, y: 1, yaw: 0, v: 0, w: 0 }, map_meta: mapMeta, scene, semantic_objects,
    map_from_odom: { x: 0, y: 0, yaw: 0, online: true } };
  await send(data);
  await page.waitForFunction(() => performance.getEntriesByType('resource').some(e => e.name.includes('shape.bin')), { timeout: 3000 });
  await wait(500);
  await send(data);
  assert.ok(await visible('view3d-canvas'));
  const floor = await pixels(page, 'view3d-canvas', 'g > 120 && r < 90 && b < 90');
  const thing = await pixels(page, 'view3d-canvas', 'r > 120 && b > 120 && g < 90');
  if (process.env.HUD_SHOT) await page.screenshot({ path: process.env.HUD_SHOT });
  assert.ok(floor.n > 20000, JSON.stringify(floor));
  assert.ok(thing.n > 500, JSON.stringify(thing));
  assert.ok(Math.abs(thing.x - 0.5) < 0.05, 'straight ahead of the robot: ' + JSON.stringify(thing));
  const [person, home] = await page.evaluate(() => [...document.querySelectorAll('#view-labels .tag')].map(e => e.textContent).sort().reverse());
  assert.match(home + person, /시작점/);
  assert.match(home + person, /사람 · 거리 2\.2 m/);
  await page.click('.pin');
  assert.ok(await visible('photo-img'));
  assert.match(await text('photo-text'), /1분/);
  await page.click('#btn-view');                     // from above, and back again
  await send(data);
  assert.ok(!(await visible('view3d-canvas')));
  assert.ok((await pixels(page, 'tactical-canvas', 'g > 200 && r < 60 && b < 60')).n > 20000);
  await page.click('#btn-view');
  await send(data);
  assert.ok(await visible('view3d-canvas'));
});

// One block of ReliefMap.mesh: an upright sheet across the block, 0.3 m high, in one colour
function sheet(x, y0, y1, colour) {
  const body = Buffer.alloc(8 + 4 * 12 + 12), mm = (v) => Math.round(1000 * (v + 0.1));
  body.writeUInt32LE(4, 0); body.writeUInt32LE(6, 4);
  [[y0, 0], [y1, 0], [y1, 0.3], [y0, 0.3]].forEach(([y, z], i) => {
    [mm(x), mm(y), Math.round(1000 * z), 0].forEach((v, k) => body.writeUInt16LE(v, 8 + i * 8 + k * 2));
    [...colour, 255].forEach((v, k) => body.writeUInt8(v, 40 + i * 4 + k));
  });
  [0, 1, 2, 0, 2, 3].forEach((v, i) => body.writeUInt16LE(v, 56 + i * 2));
  return body;
}
const straightAhead = { rows: 40, cols: 30, width: 480, height: 640, fx: 530, fy: 530, cx: 240, cy: 320,
  foot_from_cam: [[0, 0, 1, 0.1], [-1, 0, 0, 0], [0, -1, 0, 0.11]] };

test('things passed earlier stay, are loaded once, give way to the present picture and go when no longer named', async t => {
  const block = new Uint16Array(40 * 30).fill(1200), asked = [];
  const { page, send, visible } = await openHud(t, { use: browser3d, answers: {
    '/api/camera.json': { contentType: 'application/json', body: JSON.stringify(straightAhead) },
    '/api/relief/1_0.bin': (req) => { asked.push(new URL(req.url()).search); return req.respond({ contentType: 'application/octet-stream', body: sheet(0.8, 0.8, 1.0, [255, 0, 255]) }); },
    '/api/shape.bin': { contentType: 'application/octet-stream', body: Buffer.from(block.buffer) }, '/api/shape.jpg': svg(480, 640, '#ffff00'),
  } });
  await page.setViewport({ width: 1400, height: 850 });
  const data = (scene) => ({ ...snapshot, robot: { x: 0.5, y: 0.9, yaw: 0, v: 0, w: 0 }, map_from_odom: { x: 0, y: 0, yaw: 0, online: true },
    scene: { depth: 'ok', floor: null, shape: null, pins: [], relief: { block_m: 1, blocks: [] }, ...scene } });
  const old = 'r > 90 && b > 90 && g < 90', now = 'r > 120 && g > 120 && b < 90', named = (rev) => ({ relief: { block_m: 1, blocks: [[1, 0, rev]] } });
  for (let i = 0; i < 4; i++) { await send(data(named(2))); await wait(150); }
  assert.ok(await visible('view3d-canvas'));
  const seen = await pixels(page, 'view3d-canvas', old);
  assert.ok(seen.n > 500 && Math.abs(seen.x - 0.5) < 0.05, 'where it stood: ' + JSON.stringify(seen));
  assert.deepEqual(asked, ['?rev=2']);
  const both = { ...named(2), shape: { rev: 1, map: 0, pose: [0.5, 0.9, 0], age_s: 0 } };
  for (let i = 0; i < 3; i++) { await send(data(both)); await wait(150); }
  assert.ok((await pixels(page, 'view3d-canvas', now)).n > 500, 'the present picture');
  assert.ok((await pixels(page, 'view3d-canvas', old)).n < 30, 'not both at once');
  await send(data(named(3))); await wait(200);
  assert.deepEqual(asked, ['?rev=2', '?rev=3']);
  for (let i = 0; i < 2; i++) { await send(data({})); await wait(150); }
  assert.equal((await pixels(page, 'view3d-canvas', old)).n, 0);
});

test('where a photographed thing stands the plain wall of the LiDAR map gives way, elsewhere it stays', async t => {
  const { page } = await openHud(t, { use: browser3d });
  const bytes = [...sheet(0.5, 0.02, 0.98, [255, 0, 255])];
  const [plain, both, off] = await page.evaluate((data) => {
    const canvas = document.createElement('canvas'); canvas.width = 800; canvas.height = 450; canvas.style.width = '800px'; canvas.style.height = '450px'; document.body.append(canvas);
    const view = window.createView3D(canvas), gl = canvas.getContext('webgl');
    view.setWalls([[1.45, 0, 1, 1.55, 0, 1, 1.55, 1, 1, 1.45, 1, 1], [1.45, -1, 1, 1.55, -1, 1, 1.55, -0.4, 1, 1.45, -0.4, 1]]);
    const count = (showPhoto, showWalls = true) => {
      for (let i = 0; i < 40; i++) view.draw({ robot: { x: 0, y: 0, yaw: 0 }, home: null, trail: [], scan: [], objects: [], showWalls, showPhoto, shapeFade: 0 }, 0.1);
      const out = new Uint8Array(canvas.width * canvas.height * 4); gl.readPixels(0, 0, canvas.width, canvas.height, gl.RGBA, gl.UNSIGNED_BYTE, out);
      let left = 0, right = 0;
      for (let i = 0; i < out.length; i += 4) if (out[i] > 100 && out[i + 1] > 100 && out[i + 2] > 100 && Math.abs(out[i] - out[i + 1]) < 40) ((i / 4) % canvas.width < 400) ? left++ : right++;
      return [left, right];
    };
    // Only count the walls. The pearl shell also passes the grey pixel test.
    const background = count(false, false);
    const walls = showPhoto => count(showPhoto).map((n, i) => n - background[i]);
    const plain = walls(true);
    view.setRelief('1_0', 1, 0, new Uint8Array(data).buffer);
    return [plain, walls(true), walls(false)];
  }, bytes);
  const why = JSON.stringify({ plain, both, off });
  assert.ok(plain[0] > 1000 && plain[1] > 500, why);
  assert.ok(both[0] < 0.1 * plain[0] && both[1] > 0.9 * plain[1], why);
  assert.ok(off[0] > 0.95 * plain[0], 'with the photos switched off the walls are all there: ' + why);
});

test('of the things passed earlier the nearest are loaded first', async t => {
  const asked = [], answers = {};
  for (const i of [1, 3, 5]) answers[`/api/relief/${i}_0.bin`] = (req) => { asked.push(i); return req.respond({ contentType: 'application/octet-stream', body: sheet(0.8, 0.1, 0.9, [255, 0, 255]) }); };
  const { send } = await openHud(t, { use: browser3d, answers });
  const data = { ...snapshot, robot: { x: 0.5, y: 0.5, yaw: 0, v: 0, w: 0 }, map_from_odom: { x: 0, y: 0, yaw: 0, online: true },
    scene: { depth: 'ok', floor: null, shape: null, pins: [], relief: { block_m: 1, blocks: [[5, 0, 1], [1, 0, 1], [3, 0, 1]] } } };
  for (let i = 0; i < 5; i++) { await send(data); await wait(100); }
  assert.deepEqual(asked, [1, 3, 5]);
});

test('a photographed wall close behind the robot hides neither the robot nor the LiDAR points on it', async t => {
  const { page } = await openHud(t, { use: browser3d });
  const seen = await page.evaluate((data) => {
    const canvas = document.createElement('canvas'); canvas.width = 800; canvas.height = 450; canvas.style.width = '800px'; canvas.style.height = '450px'; document.body.append(canvas);
    const view = window.createView3D(canvas), gl = canvas.getContext('webgl');
    const scan = Array.from({ length: 60 }, (_, i) => ({ x: 0.52, y: 0.05 + 0.015 * i }));
    const drawn = (points) => {
      for (let i = 0; i < 40; i++) view.draw({ robot: { x: 0.4, y: 0.5, yaw: 0 }, home: null, trail: [], scan: points, objects: [], showWalls: true, showPhoto: true, shapeFade: 0 }, 0.1);
      const out = new Uint8Array(canvas.width * canvas.height * 4); gl.readPixels(0, 0, canvas.width, canvas.height, gl.RGBA, gl.UNSIGNED_BYTE, out); return out;
    };
    const count = (out, is) => { let n = 0; for (let i = 0; i < out.length; i += 4) if (is(out[i], out[i + 1], out[i + 2])) n++; return n; };
    const grey = (r, g, b) => r > 60 && Math.abs(r - g) < 30 && Math.abs(g - b) < 45, blue = (r, g, b) => b > 200 && r < 130 && g > 155;   // not the blended rim
    const free = drawn([]), points = drawn(scan);
    view.setRelief('0_0', 0, 0, new Uint8Array(data).buffer);
    return { robot: [count(free, grey), count(drawn([]), grey)], points: [count(points, blue), count(drawn(scan), blue)] };
  }, [...sheet(0.5, 0.02, 0.98, [255, 0, 255])]);
  const why = JSON.stringify(seen);
  assert.ok(seen.robot[0] > 300 && seen.points[0] > 100, why);
  assert.ok(seen.robot[1] > 0.95 * seen.robot[0] && seen.points[1] > 0.95 * seen.points[0], why);
});

test('a photographed thing at the edge of the cells around the robot leaves the walls beyond them alone', async t => {
  const { page } = await openHud(t, { use: browser3d });
  const [alone, both] = await page.evaluate((data) => {
    const canvas = document.createElement('canvas'); canvas.width = 800; canvas.height = 450; canvas.style.width = '800px'; canvas.style.height = '450px'; document.body.append(canvas);
    const view = window.createView3D(canvas), gl = canvas.getContext('webgl');
    view.setWalls([[13.2, 0.2, 1, 15.2, 0.2, 1, 15.2, 0.8, 1, 13.2, 0.8, 1]]); view.orbit(0.6, 0.2); view.zoom(3.5);
    const count = () => {                                        // the cells are placed around x = 0 first; then the robot goes on
      for (const x of [0, 2.9]) for (let i = 0; i < 40; i++) view.draw({ robot: { x, y: 0.5, yaw: 0 }, home: null, trail: [], scan: [], objects: [], showWalls: true, showPhoto: true, shapeFade: 0 }, 0.1);
      const out = new Uint8Array(canvas.width * canvas.height * 4); gl.readPixels(0, 0, canvas.width, canvas.height, gl.RGBA, gl.UNSIGNED_BYTE, out);
      let n = 0; for (let i = 0; i < out.length; i += 4) if (out[i] > 70 && Math.abs(out[i] - out[i + 2]) < 40 && (i / 4 / canvas.width) > 250) n++;
      return n;
    };
    const alone = count();
    view.setRelief('12_0', 12, 0, new Uint8Array(data).buffer);
    return [alone, count()];
  }, [...sheet(0.72, 0.32, 0.68, [255, 0, 255])]);
  assert.ok(alone > 60 && both > 0.9 * alone, JSON.stringify({ alone, both }));
});

test('a person between the viewer and the robot does not hide the robot', async t => {
  const { page } = await openHud(t, { use: browser3d });
  const seen = await page.evaluate(() => {
    const canvas = document.createElement('canvas'); canvas.width = 600; canvas.height = 400; canvas.style.width = '600px'; canvas.style.height = '400px';
    document.body.append(canvas);
    const view = window.createView3D(canvas), gl = canvas.getContext('webgl');
    const drawn = (objects) => {
      for (let i = 0; i < 60; i++) view.draw({ robot: { x: 0, y: 0, yaw: 0 }, home: { x: 5, y: 5 }, trail: [], scan: [], objects, showWalls: false, shapeFade: 0 }, 0.1);
      const [ax, ay] = view.project(0, 0, 0.1), size = 24, out = new Uint8Array(size * size * 4), k = canvas.width / canvas.clientWidth;
      gl.readPixels(Math.round(ax * k) - size / 2, canvas.height - Math.round(ay * k) - size / 2, size, size, gl.RGBA, gl.UNSIGNED_BYTE, out);
      return out;
    };
    const free = drawn([]), hidden = drawn([{ x: -0.35, y: 0, radius: 0.3, unsure: false, colour: [0.97, 0.44, 0.44], body: 'person' }]);
    let same = 0;
    for (let i = 0; i < free.length; i += 4) if (Math.abs(free[i] - hidden[i]) + Math.abs(free[i + 1] - hidden[i + 1]) < 24) same++;
    return same / (free.length / 4);
  });
  assert.ok(seen > 0.7, `only ${Math.round(seen * 100)} % of the robot can be seen`);
});

test('a person covers little of the map', async t => {
  const { page } = await openHud(t, { use: browser3d });
  const covered = await page.evaluate(() => {
    const canvas = document.createElement('canvas'); canvas.width = 800; canvas.height = 450; canvas.style.width = '800px'; canvas.style.height = '450px';
    document.body.append(canvas);
    const view = window.createView3D(canvas), gl = canvas.getContext('webgl');
    const drawn = (objects) => {
      for (let i = 0; i < 60; i++) view.draw({ robot: { x: 0, y: 0, yaw: 0 }, home: { x: 9, y: 9 }, trail: [], scan: [], objects, showWalls: false, shapeFade: 0 }, 0.1);
      const out = new Uint8Array(canvas.width * canvas.height * 4);
      gl.readPixels(0, 0, canvas.width, canvas.height, gl.RGBA, gl.UNSIGNED_BYTE, out);
      return out;
    };
    const person = (x, y) => [{ x, y, radius: 0.55, unsure: false, colour: [0.97, 0.44, 0.44], body: 'person' }];
    const free = drawn([]);
    return [[0.5, 0.3], [-0.6, 0.3], [1.2, 0]].map(([x, y]) => {
      const seen = drawn(person(x, y));
      let changed = 0;
      for (let i = 0; i < free.length; i += 4) if (Math.abs(free[i] - seen[i]) + Math.abs(free[i + 1] - seen[i + 1]) > 30) changed++;
      return Math.round(1000 * changed / (free.length / 4)) / 10;
    });
  });
  assert.ok(Math.max(...covered) < 3.5 && Math.min(...covered) > 0.2, `covered %: ${covered}`);
});

const watched = { ...snapshot, drive_view: { state: 'ok', photo_age_s: 0.2, things: [] } };
const appears = page => page.waitForFunction(() => !document.getElementById('drive-view').classList.contains('hidden'), { timeout: 3000 });
const until = async what => { for (const end = Date.now() + 3000; !what();) { assert.ok(Date.now() < end, String(what)); await wait(20); } };
async function openDrawn(t, options) {
  Object.assign(drawn, { feed: drawn.jpeg['#ff8000'], about: null, refuse: false, opened: 0 });
  const hud = await openHud(t, { use: browser3d, ...options });
  return { ...hud, middle: () => hud.page.$eval('#drive-view', e => [...e.getContext('2d').getImageData(700, 400, 1, 1).data.slice(0, 3)]) };
}

test('the view that the server draws lies over the 3D structure, and the button switches it off for good', async t => {
  const { page, send, visible, text, middle } = await openDrawn(t);
  await send(watched);
  await appears(page);
  await send(watched);
  assert.equal(await text('btn-drive'), 'AI 화면 켜짐');
  assert.ok(!(await visible('view3d-canvas')));
  assert.ok((await middle())[0] > 240);
  drawn.feed = drawn.jpeg['#0080ff'];
  await page.waitForFunction(() => document.getElementById('drive-view').getContext('2d').getImageData(700, 400, 1, 1).data[2] > 240, { timeout: 3000 });
  await page.click('#btn-drive');
  await send(watched);
  assert.equal(await text('btn-drive'), 'AI 화면 꺼짐');
  assert.ok(!(await visible('drive-view')));
  assert.ok(await visible('view3d-canvas'));
  await until(() => drawn.lines.size === 0);         // the server may stop drawing
  await wait(300);
  assert.equal(drawn.opened, 1);
});

test('the pictures of the detector come over a line of their own and end with the connection', async t => {
  const { page, send, visible } = await openDrawn(t);
  await send({ ...snapshot, yolo_online: true, topics: { ...snapshot.topics, '/detection/image': fresh } });
  await page.waitForFunction(() => document.getElementById('yolo-mjpeg').naturalWidth === 1536, { timeout: 3000 });
  assert.ok(await visible('yolo-mjpeg'));
  await page.evaluate(() => window.stream.onerror());
  await until(() => drawn.others.size === 0);
  assert.equal(await page.$eval('#yolo-mjpeg', e => e.getAttribute('src')), null);
});

test('a camera that stops is said to have stopped, and its people and distances go', async t => {
  const { page, send, text } = await openDrawn(t);
  drawn.about = { size: [480, 640], boxes: [{ name: 'person', word: '사람', box: [100, 200, 180, 420], distance_m: 1.5, low: false, height_m: 1.2 }] };
  const live = { ...snapshot, yolo_online: true, yolo_by: ['YOLO26x'], yolo_count: 1, yolo_fps: 5 };
  const stopped = () => page.$eval('.feed', e => e.classList.contains('stopped'));
  await send(live);
  await page.waitForFunction(() => document.querySelector('#yolo-boxes text'), { timeout: 3000 });
  assert.ok(!(await stopped()));
  drawn.feed = null;                                 // the photos stop; everything else goes on
  await wait(700);
  await send(live);
  assert.ok(!(await stopped()), 'the photos come five times a second, sometimes a little later');
  await wait(900);
  await send(live);
  assert.ok(await stopped());
  assert.match(await text('feed-stopped'), /^카메라 멈춤 · \d+초 전 사진$/);
  assert.equal(await page.$$eval('#yolo-boxes text', all => all.length), 0);
  drawn.feed = drawn.jpeg['#0080ff'];
  await page.waitForFunction(() => !document.querySelector('.feed.stopped') && document.querySelector('#yolo-boxes text'), { timeout: 3000 });
  // Without the server the control PC repeats its last picture: then the age that it tells counts
  await send({ ...live, yolo_by: [], topics: { ...snapshot.topics, '/detection/image': { ...fresh, age_s: 2.1 } } });
  await wait(100);
  assert.ok(await stopped());
});

test('a long name over the photo does not leave it, and none lies on another', async t => {
  const { page, send } = await openDrawn(t);
  const long = (x0, x1) => ({ name: 'low_obstacle', word: '낮은 장애물', box: [x0, 300, x1, 330], distance_m: 1.4, low: true, height_m: 0.12 });
  drawn.about = { size: [480, 640], boxes: [long(200, 260), long(262, 330), long(2, 40), long(440, 478)] };
  await send({ ...snapshot, yolo_online: true, yolo_by: ['YOLO26x'] });
  await page.waitForFunction(() => document.querySelectorAll('#yolo-boxes text').length === 4, { timeout: 3000 });
  const ends = await page.$$eval('#yolo-boxes text', all => all.map(e => { const b = e.getBBox(); return [b.x, b.x + b.width, b.y, b.y + b.height]; }));
  assert.ok(ends.every(([left, right, top, bottom]) => left >= 0 && right <= 480 && top >= 0 && bottom <= 640), JSON.stringify(ends));
  const apart = (a, b) => a[1] <= b[0] + 0.1 || b[1] <= a[0] + 0.1 || a[3] <= b[2] + 0.1 || b[3] <= a[2] + 0.1;
  assert.ok(ends.every((a, i) => ends.slice(i + 1).every(b => apart(a, b))), 'names on one another cannot be read: ' + JSON.stringify(ends));
});

test('camera labels follow the same objects across reordered detections, small jitter and an empty frame', async t => {
  const { page, send } = await openDrawn(t);
  const bin = (x, y, d) => ({ name: 'trash bin/can', word: '휴지통', box: [x, y, x + 80, y + 100], distance_m: d });
  const scene = boxes => ({ size: [480, 640], boxes });
  const read = () => page.evaluate(() => [...document.querySelectorAll('#yolo-boxes g')].map(g => ({
    x: +g.querySelector('rect').getAttribute('x'), label: g.textContent, row: g.querySelector('text')?.getBBox().y,
  })).sort((a, b) => a.x - b.x));
  drawn.about = scene([bin(154, 120, 3.34), bin(252, 120, 1.46)]);
  await send({ ...snapshot, yolo_online: true, yolo_by: ['YOLO26x'] });
  await page.waitForFunction(() => document.querySelectorAll('#yolo-boxes text').length === 2, { timeout: 3000 });
  const start = await read();
  assert.notEqual(start[0].row, start[1].row);
  drawn.about = scene([bin(249, 117, 1.44), bin(157, 123, 3.36)]);
  await page.waitForFunction(() => +document.querySelector('#yolo-boxes rect').getAttribute('x') > 220, { timeout: 3000 });
  const next = await read();
  assert.deepEqual(next, start);
  drawn.about = scene([bin(192, 140, 2.4)]);
  await page.waitForFunction(() => document.querySelectorAll('#yolo-boxes rect').length === 1, { timeout: 3000 });
  const [moved] = await read();
  assert.equal(moved.x, 192);
  assert.match(moved.label, /2\.4 m/);
  drawn.about = scene([]);
  await page.waitForFunction(() => !document.querySelector('#yolo-boxes g'), { timeout: 3000 });
  drawn.about = scene([bin(194, 140, 2.46)]);
  await page.waitForFunction(() => document.querySelector('#yolo-boxes text'), { timeout: 3000 });
  const [freshBin] = await read();
  assert.equal(freshBin.x, 194);
  assert.match(freshBin.label, /2\.5 m/);
});

test('crowded camera labels leave room for their strokes and keep the person and every box', async t => {
  const { page, send } = await openDrawn(t);
  const boxes = Array.from({ length: 20 }, (_, i) => ({
    name: 'low_obstacle', word: '낮은 장애물', box: [90 + i, 33, 150 + i, 70], low: true, distance_m: 3.65, height_m: 0.13,
  }));
  boxes.push({ name: 'person', word: '사람?', box: [98, 33, 205, 280], distance_m: 3.6 });
  drawn.about = { size: [480, 640], boxes };
  await send({ ...snapshot, yolo_online: true, yolo_by: ['YOLO26x'] });
  await page.waitForFunction(() => document.querySelectorAll('#yolo-boxes rect').length === 21, { timeout: 3000 });
  const labels = await page.evaluate(() => [...document.querySelectorAll('#yolo-boxes text')].map(el => {
    const { x, y, width, height } = el.getBBox();
    return { l: x - 3, r: x + width + 3, t: y - 3, b: y + height + 3, word: el.textContent,
      dash: getComputedStyle(el.parentElement.querySelector('rect')).strokeDasharray };
  }));
  assert.ok(labels.length >= 8);
  assert.ok(labels.some(label => label.word.startsWith('사람?') && /[1-9]/.test(label.dash)));
  assert.ok(labels.every(a => a.l >= 0 && a.r <= 480 && a.t >= 0 && a.b <= 640), JSON.stringify(labels));
  const apart = (a, b) => a.r <= b.l || b.r <= a.l || a.b <= b.t || b.b <= a.t;
  assert.ok(labels.every((a, i) => labels.slice(i + 1).every(b => apart(a, b))), JSON.stringify(labels));
});

test('the server is told how wide the window of the drawn view is, also beside the camera and by every new line', async t => {
  const wide = [];
  const { page, send } = await openDrawn(t, { answers: { '/api/drive_view': req => { wide.push(JSON.parse(req.postData()).wide); return req.respond({ status: 204 }); } } });
  const is = () => page.$eval('#view', e => e.clientWidth / e.clientHeight);
  const right = async () => { const now = await is(); await until(() => Math.abs(wide.at(-1) / now - 1) < 0.03); return now; };
  await page.setViewport({ width: 1280, height: 900 });
  await send(watched);
  await appears(page);
  const alone = await right();
  await page.click('#btn-camera-size');
  assert.ok((await right()) < 0.7 * alone);
  await wait(200);
  const told = wide.length;
  await send(watched);
  await wait(300);
  assert.equal(wide.length, told, 'only when it changes');
  await page.waitForFunction(() => document.getElementById('drive-view').style.objectFit === 'contain', { timeout: 3000 });    // this server draws wide ones all the same
  await page.click('#btn-camera-size');
  await page.waitForFunction(() => document.getElementById('drive-view').style.objectFit === 'cover', { timeout: 3000 });
  await page.click('#btn-camera-size');
  await right();
  for (const line of drawn.lines) line.destroy();       // the control PC was started again and has forgotten it
  await send(watched);
  const before = wide.length;
  await until(() => wide.length > before);
});

test('what the drawn view hides is loaded only now and then', async t => {
  let asked = 0;
  const { page, send } = await openDrawn(t, { answers: { '/api/floor/0_0.webp': req => { asked += 1; return req.respond({ status: 404 }); } } });
  await send(watched);
  await appears(page);
  await wait(100);
  for (let rev = 1; rev <= 8; rev++) {
    await send({ ...watched, scene: { ...snapshot.scene, floor: { tile_m: 2, tiles: [[0, 0, rev]] } } });
    await wait(100);
  }
  assert.ok(asked <= 1, `${asked} times in 0.8 s`);
});

test('the camera window shows what the V100 server has found over the photo, and whose word it is', async t => {
  const { page, send, text } = await openDrawn(t);
  drawn.about = { size: [480, 640], boxes: [
    { name: 'person', word: '사람?', box: [100, 200, 180, 420], distance_m: 1.84 },
    { name: 'low_obstacle', word: '낮은 장애물', box: [300, 500, 400, 540], distance_m: 0.31, low: true, height_m: 0.04 },
    { name: 'chair', word: '<b>의자', box: [400, 4, 480, 90], distance_m: null, low: false, height_m: 0.9 }] };
  await send({ ...snapshot, yolo_online: true, yolo_by: ['YOLO26x', 'H2-DETR-X'], yolo_count: 2, yolo_fps: 4.7 });
  await page.waitForFunction(() => document.querySelectorAll('#yolo-boxes text').length === 3, { timeout: 3000 });
  const seen = await page.evaluate(() => ({
    words: [...document.querySelectorAll('#yolo-boxes text')].map(e => e.textContent),
    boxes: [...document.querySelectorAll('#yolo-boxes rect')].map(e => ['x', 'y', 'width', 'height'].map(k => Number(e.getAttribute(k)))),
    colours: [...document.querySelectorAll('#yolo-boxes rect')].map(e => getComputedStyle(e).stroke),
    view: document.getElementById('yolo-boxes').getAttribute('viewBox'),
    inside: [...document.querySelectorAll('#yolo-boxes text')].every(e => { const b = e.getBBox(); return b.x >= 0 && b.x + b.width <= 480 && b.y >= -2; }),
  }));
  assert.deepEqual(seen, { words: ['사람? · 거리 1.8 m', '낮은 장애물 · 높이 4 cm · 거리 0.3 m', '<b>의자'], boxes: [[100, 200, 80, 220], [300, 500, 100, 40], [400, 4, 80, 86]],
    colours: ['rgb(255, 120, 60)', 'rgb(255, 205, 40)', 'rgb(70, 200, 255)'], view: '0 0 480 640', inside: true });
  assert.deepEqual([await text('yolo-obj-count'), await text('yolo-fps-badge'), await text('yolo-models')], ['2개', 'V100 검출 4.7 FPS', 'YOLO26x + H2-DETR-X']);
  await page.waitForFunction(() => /^영상 [0-9]+[.][0-9] FPS$/.test(document.getElementById('camera-fps-badge')?.textContent), { timeout: 3000 });
  drawn.about = {};                                  // the server is gone: the control PC draws into the picture itself
  await page.waitForFunction(() => !document.querySelector('#yolo-boxes text'), { timeout: 3000 });
  await send({ ...snapshot, yolo_online: true, yolo_by: [], yolo_fps: 15, topics: { ...snapshot.topics, '/detection/image': fresh } });
  assert.deepEqual([await text('yolo-fps-badge'), await text('yolo-models')], ['WSL 출력 15.0 FPS', 'WSL YOLO26n']);
});

test('where the map remembers a person nobody seems to stand, and a thing has the name that the server gave it', async t => {
  const { page, send } = await openHud(t, { use: browser3d });
  const at = { x: 1.25, y: 1.25, radius: 0.55 }, person = { ...at, marker_id: 50003, class_name: 'person', channel: 2 };
  const shown = async o => {
    await send({ ...snapshot, semantic_objects: [o] });
    await wait(150);
    return page.evaluate(() => [...document.querySelectorAll('#view-labels .tag:not(.home)')].map(e => [e.textContent, e.classList.contains('person')]));
  };
  assert.deepEqual(await shown({ ...person, seen_s: 1 }), [['사람 · 거리 1.0 m', true]]);
  assert.deepEqual(await shown({ ...person, seen_s: 830 }), [['사람 본 곳 · 13분 전', false]]);
  assert.deepEqual(await shown({ ...at, marker_id: 200004, class_name: 'cabinet/shelf', word: '책장·수납장', channel: 1 }), [['책장·수납장 · 거리 1.0 m', false]]);
});

test('a thing is drawn as high and as wide as it is, and what the LiDAR looks over is yellow and tells its height', async t => {
  const { page, send } = await openHud(t, { use: browser3d });
  const at = { marker_id: 200005, class_name: 'low_obstacle', word: '낮은 장애물', x: 1.25, y: 0.25, channel: 1, radius: 0.15, yaw: 0 };
  const drawnAs = async o => {                       // how many points of the picture have the thing's colour
    await send({ ...snapshot, robot: { x: 0.25, y: 0.25, yaw: 0, v: 0, w: 0 }, scan_pts: [], semantic_objects: [o] });
    await wait(200);
    const colour = o.low ? 'r > 80 && g > 60 && b < 60' : 'r < 50 && g > 65 && b > 70';
    return { ...await pixels(page, 'view3d-canvas', colour), tag: await page.$eval('#view-labels .tag:not(.home)', e => [e.textContent, e.classList.contains('low')]) };
  };
  const cord = await drawnAs({ ...at, size: [0.1, 0.3], height_m: 0.03, low: true });
  assert.deepEqual(cord.tag, ['낮은 장애물 · 높이 3 cm · 거리 1.0 m', true]);
  const box = await drawnAs({ ...at, size: [0.1, 0.3], height_m: 0.15, low: true });
  const wide = await drawnAs({ ...at, size: [0.1, 0.6], height_m: 0.15, low: true });
  const aside = await drawnAs({ ...at, size: [0.1, 0.3], side: 0.25, height_m: 0.15, low: true });     // its middle lies to the left
  assert.ok(aside.x < box.x - 0.03 && Math.abs(aside.n / box.n - 1) < 0.25, JSON.stringify([box, aside]));
  assert.ok(cord.n > 100 && box.n > 2 * cord.n && wide.n > 1.6 * box.n, JSON.stringify([cord, box, wide]));
  const [shelf, tower, unknown] = [await drawnAs({ ...at, size: [0.1, 0.3], height_m: 0.28, low: false }),
    await drawnAs({ ...at, size: [0.1, 0.3], height_m: 1.2, low: false }), await drawnAs(at)];
  assert.deepEqual(shelf.tag, ['낮은 장애물 · 거리 1.0 m', false]);
  assert.ok(Math.abs(tower.n / shelf.n - 1) < 0.02, 'cut off where the walls are: ' + JSON.stringify([shelf, tower]));
  assert.ok(unknown.n < 0.6 * shelf.n, 'nobody has measured it: a flat plate, no made-up box ' + JSON.stringify([unknown, shelf]));
  if (process.env.HUD_SHOT) {                        // to look at: a cord, a box, a shelf, a person, and a thing of unknown height
    const more = [[1.0, -0.35, 0.03, [0.1, 0.5]], [1.3, 0.2, 0.15, [0.15, 0.2]], [1.5, 0.8, 0.55, [0.4, 0.46]]].map(([x, y, height_m, size], i) => ({ ...at, marker_id: 200010 + i, x, y, size, height_m, low: height_m < 0.17, word: ['낮은 장애물', '상자', '책장·수납장'][i] }));
    await page.setViewport({ width: 1500, height: 850 });
    await send({ ...snapshot, robot: { x: 0.25, y: 0.25, yaw: 0, v: 0, w: 0 }, scan_pts: [], semantic_objects: [...more, { ...at, marker_id: 7, x: 1.7, y: -0.5, word: '배낭' }, { marker_id: 8, class_name: 'person', x: 2, y: 0.1, channel: 2, radius: 0.55 }] });
    await wait(400);
    await page.screenshot({ path: process.env.HUD_SHOT });
  }
});

test('without the server the 3D structure is shown, and the view comes back by itself', async t => {
  const { page, send, visible, text } = await openDrawn(t);
  await send(snapshot);                              // a web server without the address of the drawing server
  assert.ok(!(await visible('btn-drive')));
  assert.ok(await visible('view3d-canvas'));
  drawn.feed = null;
  await send({ ...snapshot, drive_view: { state: 'unreachable: TimeoutError', photo_age_s: null, things: [] } });
  assert.match(await text('btn-drive'), /응답 없음/);
  assert.ok(await visible('view3d-canvas'));
  drawn.feed = drawn.jpeg['#ff8000'];
  await send(watched);
  await appears(page);
});

test('a picture that stands still gives way to the 3D structure although the line and the state look good', async t => {
  const { page, send, visible, text } = await openDrawn(t);
  await send(watched);
  await appears(page);
  drawn.feed = null;
  await wait(1700);
  await send(watched);
  assert.ok(!(await visible('drive-view')));
  assert.ok(await visible('view3d-canvas'));
  assert.equal(await text('btn-drive'), 'AI 화면 기다리는 중');
  drawn.feed = drawn.jpeg['#ff8000'];
  await appears(page);
  assert.equal(drawn.opened, 1);
});

test('a line that breaks or is refused leaves the 3D structure on the screen and is tried again', async t => {
  const { page, send, visible } = await openDrawn(t);
  drawn.refuse = true;
  await send(watched);
  await wait(300);
  await send(watched);
  assert.ok(!(await visible('drive-view')));
  assert.ok(await visible('view3d-canvas'));
  drawn.refuse = false;
  await appears(page);
  for (const line of drawn.lines) line.destroy();
  await page.waitForFunction(() => document.getElementById('drive-view').classList.contains('hidden'), { timeout: 1000 });
  assert.ok(await visible('view3d-canvas'));
});

test('a page that stays in the background gives its line back, and takes it again', async t => {
  const { page, send, text } = await openHud(t);
  await page.evaluate(() => { window.ended = 0; window.stream.close = () => { window.ended += 1; }; });
  await send(snapshot);
  const hide = hidden => page.evaluate(value => {
    Object.defineProperty(document, 'hidden', { configurable: true, get: () => value });
    document.dispatchEvent(new Event('visibilitychange'));
  }, hidden);
  await hide(true);
  await wait(300);
  await hide(false);
  await send(snapshot);
  assert.equal(await page.evaluate(() => window.ended), 0, 'a short look elsewhere changes nothing');
  await page.evaluate(() => { window.first = window.stream; });
  await hide(true);
  for (let k = 0; k < 12; k++) { await send(snapshot); await wait(450); }
  assert.equal(await page.evaluate(() => window.ended), 1, 'six open tabs would keep the stop command from leaving');
  await hide(false);
  await page.waitForFunction(() => window.stream !== window.first);
  await page.evaluate(() => window.stream.onopen());
  await send(snapshot);
  assert.equal(await text('source-badge'), 'SSE 연결');
});

test('a page in the background does not make the server draw', async t => {
  const { page, send } = await openDrawn(t);
  await send(watched);
  await appears(page);
  const hide = hidden => page.evaluate(value => {
    Object.defineProperty(document, 'hidden', { configurable: true, get: () => value });
    document.dispatchEvent(new Event('visibilitychange'));
  }, hidden);
  await hide(true);
  await until(() => drawn.lines.size === 0);
  await hide(false);
  await appears(page);
});

test('mouse and wheel move the viewer of the drawn view, one request at a time and with the token', async t => {
  const looks = [], tokens = new Set();
  let open = 0, most = 0;
  const { page, send } = await openDrawn(t, { answers: { '/api/drive_view': async req => {
    looks.push(JSON.parse(req.postData()));
    tokens.add(req.headers()['x-auth-token']);
    most = Math.max(most, ++open);
    await wait(120);
    open -= 1;
    return req.respond({ status: 204 });
  } } });
  await page.evaluate(() => sessionStorage.setItem('phase4HudAuthToken', 'secret'));
  await send(watched);
  await appears(page);
  await page.mouse.move(700, 420);
  await page.mouse.down();
  await page.mouse.move(600, 460, { steps: 5 });
  await page.mouse.up();
  await page.mouse.move(300, 300);                   // the button is up: nothing turns
  await page.mouse.down({ button: 'right' });
  await page.mouse.move(500, 300);
  await page.mouse.up({ button: 'right' });
  await page.mouse.move(700, 420);
  await page.mouse.wheel({ deltaY: 120 });
  await wait(600);
  const last = looks.at(-1);
  assert.ok(Math.abs(last.turn - 0.6) < 0.02 && Math.abs(last.tilt - 0.56) < 0.02 && last.dist > 1.6, JSON.stringify(last));
  assert.equal(most, 1);
  assert.deepEqual([...tokens], ['secret']);
  await page.click('#btn-reset-view');
  await wait(400);
  const { wide, ...eye } = looks.at(-1);
  assert.deepEqual(eye, { turn: 0, tilt: 0.36, dist: 1.5 });
  assert.ok(wide > 1);
});

test('a slow view request keeps only the latest drag and zoom target without a second glide', async t => {
  const { page, send } = await openDrawn(t, { answers: { '/api/drive_view': req => req.respond({ status: 204 }) } });
  await send(watched);
  await appears(page);
  const looks = await page.evaluate(async () => {
    const view = document.getElementById('drive-view'), old = window.fetch, seen = [];
    let release;
    const hold = new Promise(resolve => { release = resolve; });
    window.fetch = async (path, options) => {
      if (path !== '/api/drive_view') return old(path, options);
      seen.push(JSON.parse(options.body));
      if (seen.length === 1) await hold;
      return new Response(null, { status: 204 });
    };
    const touch = (type, x) => view.dispatchEvent(new PointerEvent(type, {
      bubbles: true, pointerId: 7, button: 0, clientX: x, clientY: 300,
    }));
    view.parentElement.setPointerCapture = () => {};
    touch('pointerdown', 700);
    touch('pointermove', 650);
    await window.paint();
    touch('pointermove', 620);
    touch('pointermove', 670);
    view.dispatchEvent(new WheelEvent('wheel', { bubbles: true, deltaY: 60 }));
    touch('pointerup', 670);
    await window.paint();
    const during = seen.length;
    release();
    await window.paint();
    await window.paint();
    window.fetch = old;
    return { seen, during };
  });
  assert.equal(looks.during, 1);
  assert.equal(looks.seen.length, 2);
  assert.ok(Math.abs(looks.seen[0].turn - 0.30) < 1e-6);
  assert.ok(Math.abs(looks.seen[1].turn - 0.18) < 1e-6);
  assert.ok(Math.abs(looks.seen[1].dist - 1.5 * Math.exp(0.12)) < 1e-6);
});

test('a second finger does not make the viewer jump', async t => {
  const looks = [];
  const { page, send } = await openDrawn(t, { answers: { '/api/drive_view': req => { looks.push(JSON.parse(req.postData())); return req.respond({ status: 204 }); } } });
  await send(watched);
  await appears(page);
  await page.evaluate(() => {
    const view = document.getElementById('drive-view'), touch = (type, id, x) => view.dispatchEvent(
      new PointerEvent(type, { bubbles: true, pointerId: id, button: 0, clientX: x, clientY: 300 }));
    document.getElementById('drive-view').parentElement.setPointerCapture = () => {};
    touch('pointerdown', 1, 700);
    touch('pointerdown', 2, 200);
    touch('pointermove', 2, 250);
    touch('pointermove', 1, 690);
    touch('pointerup', 2, 250);
    touch('pointermove', 1, 680);
    touch('pointerup', 1, 680);
  });
  await wait(300);
  assert.ok(Math.abs(looks.at(-1).turn - 0.12) < 0.001, JSON.stringify(looks));
});

test('an old photo in the drawn view is said to be old, and a very old one is not shown', async t => {
  const { page, send, visible, text } = await openDrawn(t);
  await send(watched);
  await appears(page);
  await send({ ...watched, drive_view: { state: 'ok', photo_age_s: 4.2, things: [] } });
  assert.ok(await visible('map-note'));
  assert.match(await text('map-note'), /4초 전/);
  await send({ ...watched, drive_view: { state: 'ok', photo_age_s: 5.5, things: [] } });
  assert.ok(await visible('view3d-canvas'));
});

test('losing WebGL while driving falls back to the map from above', async t => {
  const { page, send, visible } = await openHud(t, { use: browser3d });
  await send(snapshot);
  assert.ok(await visible('view3d-canvas'));
  await page.evaluate(() => {
    document.getElementById('view3d-canvas').getContext('webgl').getExtension('WEBGL_lose_context').loseContext();
    return new Promise(resolve => setTimeout(resolve, 200));
  });
  await send(snapshot);
  assert.ok(!(await visible('view3d-canvas')));
  await page.click('#btn-view');
  await send(snapshot);
  assert.ok(await visible('view3d-canvas'));
});

test('separate resets of AI scene and map photos leave driving alone', async t => {
  const resets = [];
  const { page, send, visible, commands } = await openDrawn(t, { answers: { '/api/reset_scene': req => {
    resets.push([JSON.parse(req.postData()).target, req.headers()['x-auth-token']]);
    return req.respond({ status: 204 });
  } } });
  await page.evaluate(() => sessionStorage.setItem('phase4HudAuthToken', 'test-page'));
  await send(watched);
  await appears(page);
  assert.ok(await visible('btn-reset-ai'));
  await page.click('#btn-reset-ai');
  await until(() => resets.length === 1);
  await send(watched);
  await appears(page);
  page.once('dialog', dialog => dialog.dismiss());
  await page.click('#btn-reset-photos');
  assert.equal(resets.length, 1);
  page.once('dialog', dialog => dialog.accept());
  await page.click('#btn-reset-photos');
  await until(() => resets.length === 2);
  assert.deepEqual(resets, [['ai', 'test-page'], ['photos', 'test-page']]);
  assert.equal(commands.length, 0);
});

test('AI drawing from above is available even without local WebGL', async t => {
  const {page, send, visible, text} = await openDrawn(t, {script: Buffer.from("window.createView3D = () => null;")});
  await send(watched);
  assert.ok(await visible('btn-drive'));
  assert.match(await text('btn-drive'), /AI 화면 그리기/);
  await page.click('#btn-drive');
  await appears(page);
  await page.click('#btn-view');
  await send(watched);
  assert.ok(!(await visible('drive-view')));
  assert.ok(await visible('btn-drive'));
});

test('laser preview before the first pose does not invent a mapped pose or survive an outage', async t => {
  const {page, send, text} = await openHud(t);
  const noPose = {...snapshot, robot_ever_seen:false, pose_online:false, topics:{'/scan':fresh},
    scan_pts:[{x:0.7,y:0.1}],robot:{x:0,y:0,yaw:0}};
  await send(noPose);
  assert.match(await text('map-badge'), /로봇 기준/);
  assert.equal(await text('pose-x'), '—');
  const dots = () => page.evaluate(() => {
    const c=document.getElementById('tactical-canvas');
    const p=c.getContext('2d').getImageData(0,0,c.width,c.height).data;
    for(let i=0;i<p.length;i+=4) if(p[i]===96 && p[i+1]===165 && p[i+2]===250) return true;
    return false;
  });
  assert.ok(await dots());
  await send({...noPose,topics:{}});
  assert.ok(!await dots());
});

test('immediate first drag target does not spend a frame in the browser queue', async t => {
  const {page,send} = await openDrawn(t,{answers:{'/api/drive_view':r=>r.respond({status:204})}});
  await send(watched);
  await appears(page);
  await wait(150);
  const turns = await page.evaluate(() => {
    const view=document.getElementById('drive-view'), old=window.fetch, seen=[];
    window.fetch = (path,opts) => {
      if (path!=='/api/drive_view') return old(path,opts);
      seen.push(JSON.parse(opts.body).turn);
      return Promise.resolve(new Response(null,{status:204}));
    };
    view.parentElement.setPointerCapture=()=>{};
    for(const [type,x] of [['pointerdown',700],['pointermove',650],['pointerup',650]]) {
      view.dispatchEvent(new PointerEvent(type,{bubbles:true,pointerId:77,button:0,clientX:x,clientY:320}));
    }
    window.fetch=old;
    return seen;
  });
  assert.equal(turns.length,1);
  assert.ok(Math.abs(turns[0]-0.3)<1e-6);
});

test('360 map shows measured points, changes to camera only, and resets only the view', async t => {
  const looks = [];
  const {page,send,visible,text} = await openDrawn(t, {answers:{'/api/drive_view': req => {
    looks.push(JSON.parse(req.postData())); return req.respond({status:204});
  }}});
  const scene = age => ({...watched, drive_view:{...watched.drive_view, lidar_age_s:age, lidar_points:281, photos:4}});
  await send(scene(0.15)); await appears(page); await send(scene(0.15));
  assert.ok(await visible('btn-surround'));
  assert.match(await text('fusion-note'), /라이다.*281/);
  await page.click('#btn-surround');
  await until(() => looks.some(p => p.tilt === 1.5 && p.dist > 7));
  await send(scene(2.0));
  assert.match(await text('fusion-note'), /카메라만/);
  assert.ok(await visible('drive-view'));
  await page.click('#btn-reset-view');
  await until(() => looks.at(-1)?.dist === 1.5);
  await page.click('#btn-drive'); await send(scene(null));
  assert.ok(!(await visible('fusion-note')));
});

test('chair segmentation leaves the open back clear and preserves the range', async t => {
  const { page, send } = await openDrawn(t);
  const chair = { name:'chair', word:'의자', box:[100,100,300,300], distance_m:1.5 };
  drawn.about = {size:[480,640], boxes:[{...chair, rings:[
    [0,0,1000,0,1000,1000,0,1000], [200,200,800,200,800,800,200,800]
  ]}]};
  await send({...snapshot, yolo_online:true, yolo_by:['YOLO26x','H2-DETR-X','YOLO26n v3']});
  await page.waitForSelector('#yolo-boxes text', {timeout:3000});
  assert.equal(await page.$$eval('#yolo-boxes path', els => els.length),1);
  assert.deepEqual(await page.$eval('#yolo-boxes path', el =>
    [el.isPointInFill(new DOMPoint(110,110)),el.isPointInFill(new DOMPoint(200,200))]),[true,false]);
  assert.match(await page.$eval('#yolo-boxes text', el => el.textContent),/1.5 m/);
  drawn.about = {size:[480,640],boxes:[chair]};
  await page.waitForSelector('#yolo-boxes rect',{timeout:3000});
  assert.equal(await page.$$eval('#yolo-boxes path', els => els.length),0);
});

test('the WebGL robot has a light shell and blue seam from both driving and front views', async t => {
  const page = await browser3d.newPage();
  t.after(() => page.close());
  await page.addScriptTag({ content: String(view3d) });
  const samples = await page.evaluate(() => {
    const canvas = document.body.appendChild(document.createElement('canvas'));
    canvas.style.cssText = 'width:720px;height:600px';
    const view = window.createView3D(canvas), gl = canvas.getContext('webgl');
    const scene = { robot: { x: 0, y: 0, yaw: 0 }, trail: [], scan: [], objects: [] };
    view.zoom(.35);
    return [0, Math.PI].map(turn => {
      view.orbit(turn, 0);
      view.draw(scene, .1);
      const data = new Uint8Array(720 * 600 * 4);
      gl.readPixels(0, 0, 720, 600, gl.RGBA, gl.UNSIGNED_BYTE, data);
      let light = 0, blue = 0;
      for (let i = 0; i < data.length; i += 4) {
        if (data[i] > 165 && data[i+1] > 165 && data[i+2] > 165) light++;
        if (data[i+2] > 120 && data[i+2] > 2 * data[i+1] && data[i] < 55) blue++;
      }
      return { light, blue };
    });
  });
  for (const { light, blue } of samples) {
    assert.ok(light > 2000 && blue > 60, JSON.stringify({ light, blue }));
  }
});
