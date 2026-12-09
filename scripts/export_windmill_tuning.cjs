#!/usr/bin/env node
// Preserve the supplied graphs and assemble an engineering case-study poster.
const fs = require('node:fs');
const path = require('node:path');
const crypto = require('node:crypto');
const { pathToFileURL } = require('node:url');
const root = path.resolve(__dirname, '..');
const folder = path.join(root, 'visualizations/windmill-tuning');
const data = JSON.parse(fs.readFileSync(path.join(folder, 'tuning-data.json'), 'utf8'));
const code = fs.readFileSync(path.join(root, data.code.path), 'utf8');
const powers = code.match(/WINDMILL_FEED_POWERS\s*=\s*\{([^}]+)\}/)?.[1].split(',').map(Number);
const index = Number(code.match(/DEFAULT_WINDMILL_POWER_INDEX\s*=\s*(\d+)/)?.[1]);
if (!powers || index !== data.code.default_index || powers[index] !== data.selected_commanded_power
    || JSON.stringify(powers) !== JSON.stringify(data.presets.map(p => p.power))) {
  throw Error('Windmill presets changed; review the selected setting and case-study metadata.');
}
if (data.presets.reduce((sum, p) => sum + p.trials, 0) !== data.sustained_feeds) throw Error('Trial counts must sum to 28.');
const images = data.sources.map(source => {
  const bytes = fs.readFileSync(path.join(root, source.path));
  if (crypto.createHash('sha256').update(bytes).digest('hex') !== source.sha256) throw Error(`Source graph changed: ${source.path}`);
  return `data:image/png;base64,${bytes.toString('base64')}`;
});
const C = { ink: '#183340', muted: '#536b76', teal: '#087f83', paper: '#fbfaf7', line: '#d6e1da' };
const esc = value => String(value).replace(/[&<>"']/g, c => ({'&':'&amp;', '<':'&lt;', '>':'&gt;', '"':'&quot;', "'":'&apos;'}[c]));
const t = (x, y, value, size = 20, fill = C.ink, extra = '') => `<text x="${x}" y="${y}" font-size="${size}" fill="${fill}" ${extra}>${esc(value)}</text>`;
const r = (x, y, width, height, fill, extra = '') => `<rect x="${x}" y="${y}" width="${width}" height="${height}" rx="16" fill="${fill}" ${extra}/>`;
// The source plot uses equally spaced preset categories, rather than a numeric power axis.
const marker = data.timing_marker;
const selectedIndex = data.presets.findIndex(p => p.power === data.selected_commanded_power);
const markerX = marker.first_preset_tick_x + selectedIndex * marker.preset_spacing_px;
const markedTimingSvg = `<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="${marker.source_width}" height="${marker.source_height}" viewBox="0 0 ${marker.source_width} ${marker.source_height}" role="img" aria-labelledby="timing-title timing-description">
<title id="timing-title">Average burst timing with best-average preset marked</title>
<desc id="timing-description">The original average burst timing graph, with a dashed vertical line at commanded windmill power minus 0.2025 in both timing panels. This preset has the lowest mean on both plotted timing markers among the tested presets.</desc>
<image width="${marker.source_width}" height="${marker.source_height}" href="${images[1]}"/>
<g id="best-average-marker" data-power="${data.selected_commanded_power}" fill="none" stroke="${C.teal}" stroke-width="4" stroke-dasharray="12 9">
${marker.plot_y_ranges.map(([y1, y2]) => `<line x1="${markerX}" y1="${y1}" x2="${markerX}" y2="${y2}"/>`).join('\n')}
</g>
${t(markerX + 36, 234, marker.label, 26, C.teal, 'font-family="DejaVu Sans,sans-serif" font-weight="700"')}
</svg>
`;
fs.writeFileSync(path.join(folder, 'windmill-average-burst-timing-marked.svg'), markedTimingSvg);
const markedTimingUrl = `data:image/svg+xml;base64,${Buffer.from(markedTimingSvg).toString('base64')}`;
let content = r(0, 0, 1800, 1700, C.paper);
content += t(52, 49, 'BOLT BANDITS / JIMOTHEE / ENGINEERING IN PRACTICE', 15, C.teal, 'font-weight="750" letter-spacing="2"');
content += t(52, 117, data.title, 53, C.ink, 'font-weight="750"');
content += t(52, 164, 'Our goal: minimize four-ball burst time while preserving shooting accuracy.', 27, C.muted);
content += r(52, 202, 1696, 113, '#e8f5f1');
content += t(79, 236, 'SELECTED WINDMILL PRESET', 15, C.teal, 'font-weight="750" letter-spacing="1.2"');
content += t(79, 291, data.selected_commanded_power.toFixed(4), 50, C.teal, 'font-weight="750"');
content += t(394, 246, 'Best average timing among the 10 tested presets', 28, C.ink, 'font-weight="700"');
content += t(394, 284, '28 sustained feeds · 2 Red TeleOp runs · selected setting already used as the default', 22, C.muted);

const steps = [
  ['1', 'ANALYZE DATA', ['Collect RPM and feed timestamps.', 'Compare traces and average timing.', 'Observe how the balls actually feed.']],
  ['2', 'ITERATE', ['Use the evidence to choose a preset.', 'Inspect dips, recovery and timing.', 'Fine-tune the windmill command.']],
  ['3', 'BUILD + DEPLOY', ['Update the selected feed setting.', 'Build and deploy the robot code.', 'Keep the version with the test notes.']],
  ['4', 'RUN + MEASURE', ['Repeat four-ball bursts on the field.', 'Record timing, RPM and shot outcomes.', 'Feed new observations into step 1.']],
];
steps.forEach(([number, title, lines], i) => {
  const x = 52 + i * 434;
  content += r(x, 349, 394, 174, '#fff', `stroke="${C.line}"`);
  content += t(x + 21, 385, number, 20, C.teal, 'font-weight="750"');
  content += t(x + 53, 385, title, 20, C.ink, 'font-weight="750"');
  lines.forEach((line, j) => { content += t(x + 21, 425 + j * 31, line, 19, C.muted); });
  if (i < 3) content += `<path d="M ${x + 403} 436 H ${x + 423}" stroke="${C.teal}" stroke-width="2" marker-end="url(#arrow)"/>`;
});
content += `<path d="M 1551 535 V 558 H 249 V 535" fill="none" stroke="${C.teal}" stroke-width="2" marker-end="url(#arrow)"/>`;
content += r(565, 542, 670, 32, C.paper);
content += t(900, 564, 'COLLECT → ANALYZE → OBSERVE → REFINE → REPEAT', 19, C.teal, 'text-anchor="middle" font-weight="750"');

content += t(52, 620, 'Read the traces. Observe the mechanism.', 28, C.ink, 'font-weight="750"');
content += t(929, 620, 'Compare repeated trials. Choose the setting.', 28, C.ink, 'font-weight="750"');
content += t(52, 656, 'One four-ball trial for each windmill preset', 21, C.muted);
content += t(929, 656, 'Individual runs and means across all 28 sustained feeds', 21, C.muted);
content += r(52, 681, 845, 793, '#fff', `stroke="${C.line}"`);
content += `<image x="66" y="695" width="817" height="742.73" href="${images[0]}"/>`;
content += t(76, 1460, 'RPM dips show load; the dashed line marks feed shutoff.', 19, C.muted);
content += r(929, 681, 819, 598, '#fff', `stroke="${C.line}"`);
content += `<image id="timing-graph" x="943" y="695" width="791" height="553.7" href="${markedTimingUrl}"/>`;
content += t(953, 1262, 'Dashed line: best average at −0.2025 in both timing panels.', 19, C.muted);

content += r(929, 1297, 819, 177, '#e8f5f1');
content += t(953, 1335, 'The data guides the choice: −0.2025', 29, C.teal, 'font-weight="750"');
content += t(953, 1374, 'Lowest mean on both timing plots in these trials.', 22, C.ink, 'font-weight="650"');
content += t(953, 1409, 'Two trials at this preset: keep measuring and fine-tuning.', 20, C.muted);
content += t(953, 1444, 'More commanded power did not consistently shorten the burst.', 20, C.muted);

content += t(900, 1532, 'Measure → understand → change → test → improve', 36, C.teal, 'font-weight="750" text-anchor="middle"');
content += t(900, 1575, 'Choose the fastest reliable four-ball burst. Accuracy sets the pace.', 29, C.ink, 'font-weight="700" text-anchor="middle"');
content += t(52, 1625, 'Timing markers: last distinct RPM-dip onset and driver feed shutoff. Confirm ball exits and scoring with field observation or video.', 18, C.muted);
content += t(52, 1655, 'Selected optimum among tested presets. Original motor-RPM data preserved; vertical markers highlight the best average.', 18, C.muted);
content += t(52, 1684, 'Sources: supplied windmill plots (commit 4340d7b) and RedTeleOp’s configured default. New observations drive the next iteration.', 17, C.muted);
const svg = `<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="1800" height="1700" viewBox="0 0 1800 1700" role="img" aria-labelledby="title description">
<title id="title">${esc(data.title)}</title>
<desc id="description">Our engineering process uses collected RPM data, analysis, field observation, code iteration, deployment and repeated four-ball tests to tune the windmill. The ten-trial RPM graph and 28-feed average timing graph are included. A dashed vertical line highlights the selected commanded power, minus 0.2025, in both timing panels. This preset has the lowest mean timing markers among tested presets. Accuracy remains the priority; final ball exits require observation.</desc>
<defs><marker id="arrow" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0 0 L10 5 L0 10 Z" fill="${C.teal}"/></marker></defs>
<style>text{font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}</style>
${content}
</svg>
`;
fs.writeFileSync(path.join(folder, 'windmill-tuning.svg'), svg);
console.log('Wrote visualizations/windmill-tuning/windmill-tuning.svg');

(async () => {
  const endpoint = `http://127.0.0.1:${process.env.CHROME_DEBUG_PORT || '9330'}`;
  const target = await (await fetch(`${endpoint}/json/new?about:blank`, {method: 'PUT'})).json();
  const socket = new WebSocket(target.webSocketDebuggerUrl);
  let timer;
  try {
    await new Promise((resolve, reject) => { socket.onopen = resolve; socket.onerror = reject; });
    let id = 0, resolveLoaded;
    const pending = new Map();
    const loaded = new Promise(resolve => { resolveLoaded = resolve; });
    socket.onmessage = event => {
      const message = JSON.parse(event.data), request = pending.get(message.id);
      if (message.method === 'Page.loadEventFired') resolveLoaded();
      if (request) { pending.delete(message.id); message.error ? request.reject(message.error) : request.resolve(message.result); }
    };
    const call = (method, params = {}) => new Promise((resolve, reject) => {
      pending.set(++id, {resolve, reject}); socket.send(JSON.stringify({id, method, params}));
    });
    await call('Page.enable');
    const navigation = await call('Page.navigate', {url: pathToFileURL(path.join(folder, 'windmill-tuning.svg')).href});
    if (navigation.errorText) throw Error(navigation.errorText);
    await Promise.race([loaded, new Promise((_, reject) => { timer = setTimeout(() => reject(Error('Diagram did not load')), 10000); })]);
    clearTimeout(timer);
    const result = await call('Runtime.evaluate', {awaitPromise: true, returnByValue: true,
      expression: `(async () => {
        await document.fonts.ready;
        const svg = document.documentElement, bounds = svg.viewBox.baseVal;
        const clipped = [...svg.children].filter(e => e.localName === 'text').filter(text => {
          const b = text.getBBox();
          return b.x < 0 || b.y < 0 || b.x + b.width > bounds.width || b.y + b.height > bounds.height;
        }).map(text => text.textContent);
        if (clipped.length) throw Error('Text outside canvas: ' + clipped.join(', '));
        const url = URL.createObjectURL(new Blob([new XMLSerializer().serializeToString(svg)], {type: 'image/svg+xml'}));
        try {
          async function rasterize(source, width, height) {
            const image = new Image(); image.src = source; await image.decode();
            const canvas = document.createElementNS('http://www.w3.org/1999/xhtml', 'canvas');
            canvas.width = width; canvas.height = height;
            canvas.getContext('2d').drawImage(image, 0, 0, width, height);
            return canvas.toDataURL('image/png');
          }
          return {
            poster: await rasterize(url, bounds.width * 2, bounds.height * 2),
            timing: await rasterize(document.getElementById('timing-graph').getAttribute('href'), ${marker.source_width}, ${marker.source_height})
          };
        } finally { URL.revokeObjectURL(url); }
      })()`});
    if (result.exceptionDetails) throw Error(JSON.stringify(result.exceptionDetails));
    fs.writeFileSync(path.join(folder, 'windmill-tuning.png'), Buffer.from(result.result.value.poster.split(',')[1], 'base64'));
    fs.writeFileSync(path.join(folder, 'windmill-average-burst-timing-marked.png'), Buffer.from(result.result.value.timing.split(',')[1], 'base64'));
    console.log('Wrote visualizations/windmill-tuning/windmill-tuning.png (3600 × 3400)');
    console.log('Wrote marked timing graph SVG/PNG (1980 × 1386)');
  } finally {
    clearTimeout(timer); socket.close(); await fetch(`${endpoint}/json/close/${target.id}`);
  }
})().catch(error => { console.error(error); process.exitCode = 1; });
