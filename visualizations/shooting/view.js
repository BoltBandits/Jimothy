/* Offline UI. No network dependencies or changes to robot code. */
(() => {
  'use strict';
  const D=window.SHOOTING_DATA,M=window.ShootingModel,$=id=>document.getElementById(id);
  const canvas=$('field'),ctx=canvas.getContext('2d'),size=D.cad.fieldSize;
  const pad=34,scale=(canvas.width-2*pad)/size;
  const px=x=>pad+x*scale,py=y=>canvas.height-pad-y*scale;
  const heat=document.createElement('canvas');heat.width=Math.ceil(size);heat.height=Math.ceil(size);
  const heatCtx=heat.getContext('2d');
  const colors={close:'#b79bed',logged:'#4dc9c0',sparse:'#67a0cd',unverified:'#b58940'};
  const robot={x:D.path.startPoint.x,y:D.path.startPoint.y};
  let target,mount,heading,observation;
  const fmt=(v,n=1)=>Number.isFinite(v)?v.toFixed(n):'—';
  const signed=v=>(v>=0?'+':'−')+fmt(Math.abs(v))+'°';
  function read() {
    target=M.target(D.cad,$('target').value,$('pose').value==='scoring');
    const dz=+$('goal-height').value-target.goal[2];
    target.goal[2]+=dz;target.decal[2]+=dz;
    mount={height:+$('height').value,pitch:+$('pitch').value,forward:+$('forward').value,left:+$('left').value};
    heading=$('aim').value==='auto'?null:+$('heading').value;
    $('heading-label').hidden=heading===null;$('heading-out').textContent=$('heading').value+'°';
  }
  function line(a,b,color,width=1,dash=[]) {
    ctx.beginPath();ctx.setLineDash(dash);ctx.moveTo(px(a[0]),py(a[1]));ctx.lineTo(px(b[0]),py(b[1]));
    ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();ctx.setLineDash([]);
  }
  function heatmap() {
    heatCtx.clearRect(0,0,heat.width,heat.height);
    if(!target.raised)return;
    const step=size/heat.width; // approximately one-inch samples
    for(let row=0;row<heat.height;row++)for(let col=0;col<heat.width;col++) {
      const o=M.aim((col+.5)*step,(row+.5)*step,target,mount,D.calibration,heading);
      if(!o.geometry||!o.calibrationReady||o.range>D.calibration.anchors.at(-1)[0])continue;
      if(o.coverage==='unverified'&&!$('unverified').checked)continue;
      heatCtx.fillStyle=colors[o.coverage]??colors.close;
      heatCtx.globalAlpha=o.coverage==='unverified'?.43:.82;
      heatCtx.fillRect(col,heat.height-1-row,1,1);
    }
    heatCtx.globalAlpha=1;
  }
  function drawPath() {
    let start=D.path.startPoint;
    for(const l of D.path.lines){
      const points=[start,...l.controlPoints,l.endPoint];
      const at=t=>{
        let q=points.map(p=>[p.x,p.y]);
        while(q.length>1)q=q.slice(1).map((p,i)=>[q[i][0]*(1-t)+p[0]*t,q[i][1]*(1-t)+p[1]*t]);
        return q[0];
      };
      ctx.beginPath();for(let i=0;i<=60;i++){const p=at(i/60);ctx[i?'lineTo':'moveTo'](px(p[0]),py(p[1]));}
      ctx.strokeStyle='#dcc5ff';ctx.lineWidth=2;ctx.stroke();start=l.endPoint;
    }
    ctx.fillStyle='#dcc5ff';ctx.font='12px sans-serif';ctx.fillText('AUTO START',px(D.path.startPoint.x)+7,py(D.path.startPoint.y)-10);
  }
  function draw() {
    ctx.clearRect(0,0,canvas.width,canvas.height);ctx.fillStyle='#111c24';ctx.fillRect(0,0,canvas.width,canvas.height);
    ctx.imageSmoothingEnabled=false;
    ctx.drawImage(heat,px(0),py(size),size*scale,size*scale);
    for(let i=0;i<=6;i++){let v=i*size/6;line([v,0],[v,size],'#41515d77');line([0,v],[size,v],'#41515d77');}
    ctx.strokeStyle='#8597a5';ctx.lineWidth=2;ctx.strokeRect(px(0),py(size),size*scale,size*scale);
    ctx.font='10px sans-serif';ctx.fillStyle='#99aeba';ctx.textAlign='center';
    for(let i=0;i<=6;i++){const v=i*size/6;ctx.fillText(fmt(v,0),px(v),canvas.height-13);ctx.fillText(fmt(v,0),17,py(v)+3);}
    for(const item of D.cad.outlines){
      const b=item.bounds;ctx.fillStyle='#71818d20';ctx.strokeStyle='#84949f75';ctx.lineWidth=1;
      ctx.fillRect(px(b[0]),py(b[3]),(b[2]-b[0])*scale,(b[3]-b[1])*scale);
      ctx.strokeRect(px(b[0]),py(b[3]),(b[2]-b[0])*scale,(b[3]-b[1])*scale);
    }
    for(const t of D.cad.targets){
      const display=t.key===target.key?target:M.target(D.cad,t.key,false);
      const marker=display.raised?display.goal:display.decal;
      const selected=t.key===target.key;
      ctx.fillStyle=t.alliance==='red'?'#e7828d':'#7bafe9';ctx.globalAlpha=selected?1:.4;
      ctx.beginPath();ctx.arc(px(marker[0]),py(marker[1]),selected?8:5,0,2*Math.PI);ctx.fill();
      ctx.font=(selected?'bold ':'')+'11px sans-serif';ctx.textAlign='center';
      ctx.fillText(t.label+(display.raised?'':' ↓'),px(marker[0]),py(marker[1])+(t.side<0?22:-15));ctx.globalAlpha=1;
    }
    if($('path').checked)drawPath();
    const o=observation;
    if(target.raised)line(o.camera,target.goal,'#bceee8',1.5,[5,5]);
    ctx.save();ctx.translate(px(robot.x),py(robot.y));ctx.rotate(-o.heading*Math.PI/180);
    ctx.strokeStyle='#f4f7f6';ctx.fillStyle='#233f4b';ctx.lineWidth=2;
    // Icon only: the square is not a measured robot footprint.
    ctx.fillRect(-11,-11,22,22);ctx.strokeRect(-11,-11,22,22);
    ctx.beginPath();ctx.moveTo(22,0);ctx.lineTo(9,-5);ctx.lineTo(9,5);ctx.closePath();ctx.fillStyle='#f4f7f6';ctx.fill();ctx.restore();
    ctx.fillStyle='#75e4d1';ctx.beginPath();ctx.arc(px(o.camera[0]),py(o.camera[1]),3,0,2*Math.PI);ctx.fill();
    $('position').textContent=`x ${fmt(robot.x)} / y ${fmt(robot.y)}`;
  }
  function profile(o) {
    const length=Math.max(o.ground,20),factor=Math.min(270/length,1.6),x0=30,x1=x0+o.ground*factor;
    const zy=z=>131-z*1.6,cy=zy(mount.height),gy=zy(target.goal[2]);
    const ax=x0+Math.cos(mount.pitch*Math.PI/180)*90,ay=cy-Math.sin(mount.pitch*Math.PI/180)*90;
    $('profile').innerHTML=`<path d="M15 131 H325" stroke="#52616b"/><path d="M${x0} ${cy} L${x1} ${gy}" stroke="#79d5c6" stroke-width="2"/><path d="M${x0} ${cy} L${ax} ${ay}" stroke="#8c9eac" stroke-dasharray="4 4"/><circle cx="${x0}" cy="${cy}" r="4" fill="#f2f8f7"/><circle cx="${x1}" cy="${gy}" r="5" fill="#e6aa87"/><g fill="#a9beca" font-size="10" font-family="sans-serif"><text x="${x0}" y="145">camera ${fmt(mount.height)} in</text><text x="${Math.min(x1,240)}" y="${Math.max(13,gy-10)}">opening ${fmt(target.goal[2])} in</text></g>`;
  }
  function inspect() {
    observation=M.aim(robot.x,robot.y,target,mount,D.calibration,heading);
    const o=observation;
    const inMap=o.range<=D.calibration.anchors.at(-1)[0];
    let status='Candidate position · needs field testing',cls='warn';
    if(!target.raised){status='Cell is lowered in this CAD snapshot';cls='fail';}
    else if(!o.geometry){status='Outside the modeled scoring view';cls='fail';}
    else if(!o.calibrationReady){status='Aim or minimum-range check fails';cls='fail';}
    else if(!inMap){status='Beyond the displayed 120 in range';cls='warn';}
    else if(o.coverage==='unverified'){status='Configured range · no logged speed validation';}
    else {status='Within logged range · outcomes vary';cls='';}
    $('status').className='status '+cls;$('status').textContent=status;
    const stats=[['Camera range',`${fmt(o.range)} in`],['Ground distance',`${fmt(o.ground)} in`],
      ['Shooter target',`${fmt(o.rpm)} RPM`],['Field heading',`${fmt((o.heading+360)%360)}°`],
      ['Camera roll',signed(o.roll)],['Minimum range',`${fmt(o.window.min)} in`],
      ['Camera bearing',signed(o.bearing)],['Allowed bearing',`${fmt(o.window.low)}…${fmt(o.window.high)}°`]];
    $('stats').innerHTML=target.raised?stats.map(([k,v])=>`<div class="stat"><small>${k}</small><strong>${v}</strong></div>`).join(''):'';
    $('profile').hidden=!target.raised;
    if(target.raised)profile(o);
    $('range-note').textContent=target.raised?`Opening is ${fmt(o.elevation)}° ${o.elevation>=0?'above':'below'} the optical axis. Camera field of view and tag occlusion are not known, so visibility is not guaranteed.`:'Choose the scoring-position model to explore this cell raised.';
    draw();
  }
  function update(recompute=true) {
    read();
    $('map-title').textContent=target.label;
    $('target-note').textContent=target.modeled?'Raised pose modeled by rotating the opposite raised cell 180° about the vertical hive centerline.':target.raised?'Raised cell geometry from the original CAD snapshot.':'This cell is lowered in the original CAD snapshot.';
    if(recompute)heatmap();inspect();
    const lower=(target.goal[2]-mount.height)*Math.sin(mount.pitch*Math.PI/180);
    $('diagnostic').innerHTML=target.raised&&lower>27.3
      ?`<strong>Mounting / calibration cross-check.</strong> With this ${fmt(mount.height)} in camera, ${fmt(mount.pitch,0)}° tilt, and ${fmt(target.goal[2])} in opening, a directly aimed camera has a limiting range of about <strong>${fmt(lower)} in</strong> even directly below the opening. The log includes successful straight-on shots around 25–27 in. Those readings conflict with this directly aimed geometry; verify the mounting measurements, calibration target height, and range reference before treating the map as field guidance.`
      :'This is an empirical calibration projection. A physical scoring region also depends on launcher geometry, tag visibility, robot clearance, and the actual hive state. Confirm candidate positions on the field.';
  }
  function setGoalHeight(){const t=M.target(D.cad,$('target').value,$('pose').value==='scoring');$('goal-height').value=fmt(t.goal[2],3);}
  for(const id of ['target','pose'])$(id).addEventListener('change',()=>{setGoalHeight();update();});
  for(const id of ['height','pitch','forward','left','goal-height'])$(id).addEventListener('change',()=>{
    if(!$(id).checkValidity()||$(id).value===''){$(id).reportValidity();return;}update();
  });
  for(const id of ['aim','heading','unverified'])$(id).addEventListener('input',()=>update());
  $('path').addEventListener('change',()=>update(false));
  $('start').addEventListener('click',()=>{robot.x=D.path.startPoint.x;robot.y=D.path.startPoint.y;inspect();});
  $('reset').addEventListener('click',()=>{
    for(const [id,v]of Object.entries({height:12,pitch:45,forward:0,left:0}))$(id).value=v;
    setGoalHeight();update();
  });
  function place(e){const b=canvas.getBoundingClientRect();robot.x=Math.max(0,Math.min(size,((e.clientX-b.left)*canvas.width/b.width-pad)/scale));robot.y=Math.max(0,Math.min(size,(canvas.height-pad-(e.clientY-b.top)*canvas.height/b.height)/scale));inspect();}
  canvas.addEventListener('pointerdown',e=>{canvas.focus();canvas.setPointerCapture(e.pointerId);place(e);});
  canvas.addEventListener('pointermove',e=>{if(canvas.hasPointerCapture(e.pointerId))place(e);});
  canvas.addEventListener('keydown',e=>{const d={ArrowLeft:[-1,0],ArrowRight:[1,0],ArrowUp:[0,1],ArrowDown:[0,-1]}[e.key];if(d){e.preventDefault();robot.x=Math.max(0,Math.min(size,robot.x+d[0]));robot.y=Math.max(0,Math.min(size,robot.y+d[1]));inspect();}});
  const usable=D.groups.filter(g=>g[5]),total=D.groups.reduce((s,g)=>s+g[3],0);
  $('evidence').textContent=`${D.groups.length} logged groups / ${total} shots. Speed-relevant groups cover ${fmt(Math.min(...usable.map(g=>g[0])))}–${fmt(Math.max(...usable.map(g=>g[0])))} in. The 120 in speed anchor has no recorded outcomes in this log. Shots used different speeds and approaches; range colors do not certify every position or heading.`;
  $('cad-stats').textContent=`Inside perimeter: ${fmt(size,2)} × ${fmt(size,2)} in. Raised opening center: about 58.13 in above the floor. Camera defaults: 12 in high, tilted 45° upward.`;
  setGoalHeight();update();
  // Small read-only hook for reproducible browser checks.
  window.shootingView={inspect:()=>({...observation,target:target.key,mount:{...mount}})};
})();
