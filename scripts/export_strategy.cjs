#!/usr/bin/env node
// Build a standalone strategy poster from the existing shooting geometry.
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const { pathToFileURL } = require('node:url');

const root = path.resolve(__dirname, '..');
const folder = path.join(root, 'visualizations/strategy');
const geometry = { window: {} };
vm.createContext(geometry);
for (const name of ['top-view-data.js', 'hive-side-geometry.js']) {
  vm.runInContext(fs.readFileSync(path.join(root, 'visualizations/shooting', name), 'utf8'), geometry);
}
const { scenarios } = geometry.window.TOP_SHOTS;
const hive = geometry.window.HIVE_SIDE;
const fieldSize = geometry.window.TOP_SHOTS.source.fieldSize;
const ink = '#183340', muted = '#536b76', teal = '#087f83';
const escape = value => String(value).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&apos;' }[c]));
const text = (x, y, value, size = 20, color = ink, extra = '') =>
  `<text x="${x}" y="${y}" font-size="${size}" fill="${color}" ${extra}>${escape(value)}</text>`;
const box = (x, y, width, height, fill, extra = '') =>
  `<rect x="${x}" y="${y}" width="${width}" height="${height}" rx="18" fill="${fill}" ${extra}/>`;
const line = (x1, y1, x2, y2, color, extra = '') =>
  `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${color}" stroke-width="2" ${extra}/>`;
const points = list => list.map(([x, y]) => `${x.toFixed(3)},${y.toFixed(3)}`).join(' ');
const entries = [
  ['closest', 'A', 'Head-on · 1 in back', '#91c8ff'],
  ['farthest', 'B', 'Farthest head-on', '#c5b4f4'],
  ['corner-closest', 'C', 'Closest corner', '#7de1c3'],
  ['corner-farthest', 'D', 'Farthest corner', '#ffc17b'],
];
const field = { x: 86, y: 301, size: 532 };
const project = ([x, y]) => [field.x + x / fieldSize * field.size, field.y + (1 - y / fieldSize) * field.size];
let drawing = '';
drawing += box(0, 0, 1600, 1370, '#fbfaf7');
drawing += text(48, 48, 'BOLT BANDITS / JIMOTHEE / OUR STRATEGY', 15, teal, 'font-weight="700" letter-spacing="2"');
drawing += text(48, 112, 'Accuracy first. Every shot earns its speed.', 49, ink, 'font-weight="750"');
drawing += text(48, 158, 'Our goal: high shooting accuracy from anywhere on the field.', 27, muted);
drawing += text(48, 194, 'Use closed-loop control to turn odometry, camera data and measured wheel RPM into repeatable shots.', 21, muted);

// All poses, footprints, rim vertices and projected trajectories reuse the cached geometry.
drawing += box(48, 230, 660, 688, '#101b24');
drawing += text(76, 269, 'ONE HIVE. DIFFERENT SHOOTING SOLUTIONS.', 19, '#edf5f5', 'font-weight="700"');
drawing += `<rect x="${field.x}" y="${field.y}" width="${field.size}" height="${field.size}" fill="#142630" stroke="#627d8b" stroke-width="1.5"/>`;
for (let n = 24; n < fieldSize; n += 24) {
  const [x, y] = project([n, n]);
  drawing += line(x, field.y, x, field.y + field.size, '#29414f');
  drawing += line(field.x, y, field.x + field.size, y, '#29414f');
}
drawing += text(111, 342, 'TOP VIEW · EXISTING GEOMETRY EXAMPLES', 13, '#a3b6c3', 'letter-spacing="1"');
drawing += text(111, 389, 'Position changes the shot.', 27, '#edf5f5', 'font-weight="650"');
drawing += text(111, 424, 'Adjust heading and wheel speed;', 20, '#a3b6c3');
drawing += text(111, 455, 'keep clearance from the rim and walls.', 20, '#a3b6c3');
for (const [key, , , color] of entries) {
  const q = scenarios[key], shot = q.nominalShot;
  drawing += `<polyline points="${points(shot.shot.samples.map(project))}" fill="none" stroke="${color}" stroke-width="3"/>`;
  drawing += `<polygon points="${points(shot.footprint.map(project))}" fill="${color}18" stroke="${color}" stroke-width="1.6"/>`;
  const [x, y] = project(shot.release);
  drawing += `<circle cx="${x}" cy="${y}" r="4" fill="${color}"/>`;
}
drawing += `<polygon points="${points(hive.rimFront.map(project))}" fill="#e78f9d30" stroke="#e78f9d" stroke-width="2"/>`;
drawing += `<polygon points="${points(hive.rimBack.map(project))}" fill="none" stroke="#e78f9d" stroke-width="1"/>`;
const [hx, hy] = project(scenarios.closest.center);
drawing += text(hx + 28, hy - 27, 'HIVE OPENING', 17, '#e78f9d', 'font-weight="700"');
drawing += text(98, 729, 'C', 23, '#7de1c3', 'font-weight="750"');
drawing += text(334, 745, 'A / B', 20, '#c5b4f4', 'font-weight="750"');
drawing += text(580, 739, 'D', 23, '#ffc17b', 'font-weight="750"');
drawing += text(635, 817, '+X →', 12, '#a3b6c3');
drawing += text(635, 794, '+Y ↑', 12, '#a3b6c3');
entries.forEach(([, letter, label, color], index) => {
  const x = index % 2 ? 365 : 80, y = index < 2 ? 869 : 898;
  drawing += text(x, y, letter, 17, color, 'font-weight="750"');
  drawing += text(x + 26, y, label, 16, '#c6d6df');
});

// Embed the actual side diagram as vector data; crop only the surrounding header/inset.
const source = fs.readFileSync(path.join(root, 'visualizations/shooting/trajectory-corner-farthest.svg'));
const encoded = `data:image/svg+xml;base64,${source.toString('base64')}`;
drawing += box(734, 230, 818, 463, '#101b24');
drawing += text(762, 269, 'CONTROL THE FLIGHT, NOT JUST THE FIRING RATE', 19, '#edf5f5', 'font-weight="700"');
drawing += `<svg x="820" y="285" width="646.6" height="363" viewBox="35 150 855 480" overflow="hidden"><image width="1200" height="740" href="${encoded}"/></svg>`;
drawing += text(762, 674, 'Existing farthest-corner side view · ideal lower / upper entry limits', 16, '#a3b6c3');
drawing += box(734, 711, 818, 207, '#e8f5f1');
drawing += text(762, 751, 'Accuracy sets the pace.', 30, teal, 'font-weight="750"');
drawing += text(762, 789, 'Shooting speed must never come at the cost of accuracy.', 22, ink, 'font-weight="650"');
drawing += text(762, 828, 'Four-ball success: Jimothy 92%  /  BigJ 25%', 26, teal, 'font-weight="750"');
drawing += text(762, 859, 'Team-reported results after reducing Jimothy’s windmill speed.', 17, muted);
drawing += text(762, 887, 'Fire the next ball when aim and wheel speed are ready again.', 19, ink);

drawing += text(48, 966, 'THE CLOSED-LOOP STRATEGY', 17, teal, 'font-weight="700" letter-spacing="1.5"');
const stages = [
  [48, 340, '01', 'MEASURE', 'Odometry: position + heading', 'Camera: AprilTag distance,', 'bearing, yaw + roll · Wheel RPM'],
  [435, 340, '02', 'CORRECT', 'Estimate position and target.', 'Adjust heading and regulate', 'wheel speed for this shot.'],
  [822, 340, '03', 'CHECK READINESS', 'Target / aim solution valid?', 'Aim within its calibrated window?', 'Wheel RPM settled at target?'],
  [1209, 343, '04', 'RELEASE + RECOVER', 'Release when ready.', 'Measure the speed dip;', 'wait for recovery before feeding.'],
];
for (const [x, width, number, title, a, b, c] of stages) {
  drawing += box(x, 992, width, 164, '#ffffff', 'stroke="#d6e1da"');
  drawing += text(x + 20, 1024, number, 17, teal, 'font-weight="750"');
  drawing += text(x + 58, 1024, title, 18, ink, 'font-weight="750"');
  [a, b, c].forEach((value, i) => { drawing += text(x + 20, 1065 + i * 29, value, 18, muted); });
}
for (const x of [397, 784, 1171]) drawing += line(x, 1072, x + 27, 1072, teal, 'marker-end="url(#arrow)"');
drawing += `<path d="M 1380 1169 V 1204 H 216 V 1170" stroke="${teal}" stroke-width="2.5" fill="none" marker-end="url(#arrow)"/>`;
drawing += `<rect x="486" y="1188" width="630" height="32" fill="#fbfaf7"/>`;
drawing += text(800, 1210, 'MEASURE AGAIN → CORRECT → CONFIRM → NEXT BALL', 19, teal, 'text-anchor="middle" font-weight="700"');
drawing += text(800, 1274, 'More accurate shots. More scoring. Then more speed.', 31, ink, 'font-weight="750" text-anchor="middle"');
drawing += text(48, 1321, '“Anywhere” is the goal: expand through calibration and field tests at legal, reachable positions with a usable target view.', 17, muted);
drawing += text(48, 1350, 'Geometry illustrates aiming and clearance; it is not measured scoring coverage. Strategy describes the intended feedback and release policy.', 16, muted);
const svg = `<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="1600" height="1370" viewBox="0 0 1600 1370" role="img" aria-labelledby="title description">
<title id="title">Jimothee strategy: accuracy first through closed-loop shooting control</title>
<desc id="description">Odometry, AprilTag camera data and measured wheel RPM guide position, aim and shot speed. Check readiness before releasing each ball and measure again during recovery. Existing top and side shooting geometry illustrate shots from different positions. Shoot-from-anywhere coverage is a development goal. Shooting speed must never come at the cost of accuracy.</desc>
<defs><marker id="arrow" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 0 L 10 5 L 0 10 Z" fill="${teal}"/></marker></defs>
<style>text{font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}</style>
${drawing}
</svg>
`;
fs.mkdirSync(folder, { recursive: true });
fs.writeFileSync(path.join(folder, 'shooting-strategy.svg'), svg);
console.log('Wrote visualizations/strategy/shooting-strategy.svg');

// Chrome renders the self-contained SVG to the matching PNG and checks text bounds.
(async () => {
  const endpoint = `http://127.0.0.1:${process.env.CHROME_DEBUG_PORT || '9330'}`;
  const target = await (await fetch(`${endpoint}/json/new?about:blank`, { method: 'PUT' })).json();
  const socket = new WebSocket(target.webSocketDebuggerUrl);
  let timer;
  try {
    await new Promise((resolve, reject) => { socket.onopen = resolve; socket.onerror = reject; });
    let id = 0;
    const pending = new Map();
    let resolveLoaded;
    const loaded = new Promise(resolve => { resolveLoaded = resolve; });
    socket.onmessage = event => {
      const message = JSON.parse(event.data), request = pending.get(message.id);
      if (message.method === 'Page.loadEventFired') resolveLoaded();
      if (request) {
        pending.delete(message.id);
        message.error ? request.reject(message.error) : request.resolve(message.result);
      }
    };
    const call = (method, params = {}) => new Promise((resolve, reject) => {
      pending.set(++id, { resolve, reject });
      socket.send(JSON.stringify({ id, method, params }));
    });
    await call('Page.enable');
    const navigation = await call('Page.navigate', { url: pathToFileURL(path.join(folder, 'shooting-strategy.svg')).href });
    if (navigation.errorText) throw Error(navigation.errorText);
    await Promise.race([loaded, new Promise((_, reject) => { timer = setTimeout(() => reject(Error('Diagram did not load')), 10000); })]);
    clearTimeout(timer);
    const result = await call('Runtime.evaluate', {
      awaitPromise: true, returnByValue: true,
      expression: `(async () => {
        await document.fonts.ready;
        const svg = document.documentElement, bounds = svg.viewBox.baseVal;
        const clipped = [...svg.children].filter(e => e.localName === 'text').filter(t => {
          const b = t.getBBox();
          return b.x < 0 || b.y < 0 || b.x + b.width > bounds.width || b.y + b.height > bounds.height;
        }).map(t => t.textContent);
        if (clipped.length) throw Error('Text outside canvas: ' + clipped.join(', '));
        const url = URL.createObjectURL(new Blob([new XMLSerializer().serializeToString(svg)], {type: 'image/svg+xml'}));
        try {
          const image = new Image(); image.src = url; await image.decode();
          const canvas = document.createElementNS('http://www.w3.org/1999/xhtml', 'canvas');
          canvas.width = bounds.width * 2; canvas.height = bounds.height * 2;
          canvas.getContext('2d').drawImage(image, 0, 0, canvas.width, canvas.height);
          return canvas.toDataURL('image/png');
        } finally { URL.revokeObjectURL(url); }
      })()`
    });
    if (result.exceptionDetails) throw Error(JSON.stringify(result.exceptionDetails));
    fs.writeFileSync(path.join(folder, 'shooting-strategy.png'), Buffer.from(result.result.value.split(',')[1], 'base64'));
    console.log('Wrote visualizations/strategy/shooting-strategy.png (3200 × 2740)');
  } finally {
    clearTimeout(timer);
    socket.close();
    await fetch(`${endpoint}/json/close/${target.id}`);
  }
})().catch(error => { console.error(error); process.exitCode = 1; });
