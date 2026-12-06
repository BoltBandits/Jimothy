#!/usr/bin/env node
// Render the editable SVG at 2× resolution using an existing Chrome CDP session.
const fs = require('node:fs');
const path = require('node:path');
const { pathToFileURL } = require('node:url');

(async () => {
  const folder = path.resolve(__dirname, '../visualizations/engineering');
  const endpoint = `http://127.0.0.1:${process.env.CHROME_DEBUG_PORT || '9330'}`;
  const url = pathToFileURL(path.join(folder, 'engineering-loop.svg')).href;
  const target = await (await fetch(`${endpoint}/json/new?about:blank`, { method: 'PUT' })).json();
  const socket = new WebSocket(target.webSocketDebuggerUrl);
  let navigationTimeout;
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
    const navigation = await call('Page.navigate', { url });
    if (navigation.errorText) throw Error(navigation.errorText);
    await Promise.race([loaded, new Promise((_, reject) => {
      navigationTimeout = setTimeout(() => reject(Error('Diagram did not load')), 10000);
    })]);
    clearTimeout(navigationTimeout);
    const result = await call('Runtime.evaluate', {
      awaitPromise: true, returnByValue: true,
      expression: `(async () => {
        await document.fonts.ready;
        const svg = document.documentElement;
        if (svg.localName !== 'svg') throw Error('Expected SVG document');
        const bounds = svg.viewBox.baseVal;
        if (!(bounds.width > 0 && bounds.height > 0)) throw Error('Expected a positive SVG viewBox');
        const inverse = svg.getScreenCTM().inverse();
        const clipped = [...svg.querySelectorAll('text')].filter(text => {
          const b = text.getBBox(), matrix = inverse.multiply(text.getScreenCTM());
          return [[b.x,b.y],[b.x+b.width,b.y],[b.x,b.y+b.height],[b.x+b.width,b.y+b.height]].some(([x,y]) => {
            const p = new DOMPoint(x,y).matrixTransform(matrix);
            return p.x < bounds.x || p.y < bounds.y || p.x > bounds.x + bounds.width || p.y > bounds.y + bounds.height;
          });
        }).map(t => t.textContent);
        if (clipped.length) throw Error('Text outside canvas: ' + clipped.join(', '));
        const source = new XMLSerializer().serializeToString(svg);
        const objectUrl = URL.createObjectURL(new Blob([source], {type:'image/svg+xml'}));
        try {
          const image = new Image(); image.src = objectUrl; await image.decode();
          const canvas = document.createElementNS('http://www.w3.org/1999/xhtml', 'canvas');
          canvas.width = Math.round(bounds.width * 2); canvas.height = Math.round(bounds.height * 2);
          canvas.getContext('2d').drawImage(image, 0, 0, canvas.width, canvas.height);
          return { png: canvas.toDataURL('image/png'), width: canvas.width, height: canvas.height };
        } finally { URL.revokeObjectURL(objectUrl); }
      })()`
    });
    if (result.exceptionDetails) throw Error(JSON.stringify(result.exceptionDetails));
    const image = result.result.value;
    fs.writeFileSync(path.join(folder, 'engineering-loop.png'), Buffer.from(image.png.split(',')[1], 'base64'));
    console.log(`Wrote visualizations/engineering/engineering-loop.png (${image.width} × ${image.height})`);
  } finally {
    clearTimeout(navigationTimeout);
    socket.close();
    await fetch(`${endpoint}/json/close/${target.id}`);
  }
})().catch(error => { console.error(error); process.exitCode = 1; });
