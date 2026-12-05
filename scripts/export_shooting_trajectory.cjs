#!/usr/bin/env node
/* Export the four shooting positions in side and top views to SVG and PNG.
 * Pass --top to export only the new top views.
 * Requires Chrome with --remote-debugging-port=9330 and Node 22+.
 * Creates and closes its own temporary tab, preserving existing graphs.
 */
const fs=require('node:fs'),path=require('node:path'),{pathToFileURL}=require('node:url');
const root=path.resolve(__dirname,'..'),folder=path.join(root,'visualizations/shooting');
const endpoint='http://127.0.0.1:'+(process.env.CHROME_DEBUG_PORT||'9330');
(async()=>{
 const kinds=process.argv.includes('--top')?['top']:['trajectory','top'];
 for(const kind of kinds)for(const variant of ['closest','farthest','corner-closest','corner-farthest']){
  const filename=`${kind}-${variant}.html`,viewer=kind==='top'?'topView':'trajectoryView';
  const url=pathToFileURL(path.join(folder,filename)).href+'?export=1';
  const target=await(await fetch(endpoint+'/json/new?'+encodeURIComponent(url),{method:'PUT'})).json();
  const socket=new WebSocket(target.webSocketDebuggerUrl);
  try{
    await new Promise((resolve,reject)=>{socket.onopen=resolve;socket.onerror=reject});
    let id=0;const pending=new Map();
    socket.onmessage=e=>{const m=JSON.parse(e.data),p=pending.get(m.id);if(p){pending.delete(m.id);m.error?p.reject(m.error):p.resolve(m.result)}};
    const call=(method,params={})=>new Promise((resolve,reject)=>{pending.set(++id,{resolve,reject});socket.send(JSON.stringify({id,method,params}))});
    const evaluate=async expression=>{
      const r=await call('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});
      if(r.exceptionDetails)throw Error(JSON.stringify(r.exceptionDetails));return r.result.value;
    };
    await call('Runtime.enable');
    await evaluate(`new Promise((resolve,reject)=>{
      const timeout=setTimeout(()=>{clearInterval(timer);reject(Error('Diagram did not initialize'))},10000);
      const timer=setInterval(()=>{if(window.${viewer}){clearInterval(timer);clearTimeout(timeout);resolve(true)}},50);
    })`);
    const validation=kind==='top'
      ?await evaluate(`(()=>{const s=topView.state();return {position:s.key,invalid:/NaN|Infinity/.test(topView.serialize()),checked:!!s.cadCheck,clear:!!s.cadCheck&&['left','right','nominalShot'].every(k=>s.cadCheck.checks[k].clear)}})()`)
      :await evaluate(`(()=>{const s=trajectoryView.state();return {error:s.entry.error,position:s.position?.key,blocked:s.blocked,facesOpening:s.position?.facesOpening,invalid:/NaN|Infinity/.test(trajectoryView.serialize())}})()`);
    if(validation.error||validation.blocked||validation.invalid||validation.position!==variant||(kind==='trajectory'&&variant.startsWith('corner-')&&!validation.facesOpening)||(kind==='top'&&(!validation.checked||!validation.clear)))throw Error('Invalid diagram: '+JSON.stringify(validation));
    const image=await evaluate(`(async()=>{await document.fonts.ready;return {svg:${viewer}.serialize(),png:await ${viewer}.png()}})()`);
    fs.writeFileSync(path.join(folder,`${kind}-${variant}.svg`),image.svg+'\n');
    fs.writeFileSync(path.join(folder,`${kind}-${variant}.png`),Buffer.from(image.png.split(',')[1],'base64'));
    console.log(`Wrote visualizations/shooting/${kind}-${variant}.svg and ${kind}-${variant}.png`);
  }finally{
    socket.close();await fetch(endpoint+'/json/close/'+target.id);
  }
 }
})().catch(error=>{console.error(error);process.exitCode=1});
