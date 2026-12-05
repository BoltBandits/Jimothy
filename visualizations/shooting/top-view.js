(() => {
  'use strict';
  const D=window.SHOOTING_DATA,H=window.HIVE_SIDE,P=window.DESMOS_SHOT,Q=window.TOP_SHOTS;
  const key=document.body.dataset.position,q=Q.scenarios[key],svg=document.getElementById('diagram');
  const W=1200,V=850,F=D.cad.fieldSize,rad=Math.PI/180;
  const C={ink:'#edf5f5',muted:'#a3b6c3',left:'#7de1c3',right:'#ffc17b',robot:'#91c8ff',hive:'#e78f9d',wall:'#ff9b91'};
  if(Q.source.sha256!==H.source.sha256||JSON.stringify(Q.source.parameters)!==JSON.stringify(P))throw Error('Refresh top-view geometry for the current launch inputs.');
  const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&apos;'}[c]));
  const tag=(name,attrs,content='')=>`<${name} ${Object.entries(attrs).map(([k,v])=>`${k}="${esc(v)}"`).join(' ')}>${content}</${name}>`;
  const text=(x,y,value,attrs={})=>tag('text',{x,y,fill:C.muted,'font-size':12,...attrs},esc(value));
  const line=(a,b,color,width=1,dash='')=>tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:color,'stroke-width':width,'stroke-dasharray':dash,'stroke-linecap':'round'});
  const path=(points,color,width=1,fill='none',close=false,dash='')=>tag('path',{d:points.map((p,i)=>`${i?'L':'M'}${p[0]} ${p[1]}`).join(' ')+(close?' Z':''),stroke:color,'stroke-width':width,fill,'stroke-linejoin':'round','stroke-dasharray':dash});
  const circle=(p,r,fill,stroke='none')=>tag('circle',{cx:p[0],cy:p[1],r,fill,stroke});
  const f=(n,d=1)=>(Math.abs(n)<.5*10**-d?0:n).toFixed(d);
  const signed=(n,d=1)=>(Math.abs(n)<.5*10**-d?'':n>0?'+':'')+f(n,d);
  const xy=p=>`(${f(p[0])}, ${f(p[1])})`;
  const field={x:55,y:147,size:580};
  const project=p=>[field.x+p[0]/F*field.size,field.y+(1-p[1]/F)*field.size];
  const samples=s=>s.shot.samples.filter((_,i)=>i%2===0).map(p=>p.slice(0,2));
  const rows=[['LEFT LIMIT',q.left,C.left],['NOMINAL',q.nominalShot,C.robot],['RIGHT LIMIT',q.right,C.right]];
  const target=D.cad.targets.find(t=>t.key===H.target);
  const setback=q.setbackInches||0;
  const distance=Math.hypot(...q.center.slice(0,2).map((v,i)=>v-q.nominalShot.release[i]));
  const bandShot=bearing=>{
    const existing=[q.left,q.right,q.nominalShot,q.hiveLeft,q.hiveRight].find(s=>Math.abs(s.bearing-bearing)<1e-7);
    if(existing)return existing;
    const direction=[Math.cos(bearing*rad),Math.sin(bearing*rad)];
    const release=q.robotCenter.map((v,i)=>v+9*direction[i]);
    const shot=window.HiveEntryModel.create(H,release,P,direction).bestEntry();
    return {bearing,release,direction,shot};
  };
  const bands=q.segments.map(([a,b])=>[bandShot(a),bandShot(b)]);
  const wallLimited=q.left.constraint==='field wall'||q.right.constraint==='field wall'||q.segments.length>1;
  const nearlySingle=q.angularWidth<.001;

  function scene(p,scale,{detail=false}={}){
    let out='';
    out+=path(H.rimFront.map(p),C.hive,1.7,'#e78f9d1b',true);
    out+=path(H.rimBack.map(p),'#e78f9d99',.8,'none',true);
    out+=line(p([target.decal[0]-5.8,target.decal[1]]),p([target.decal[0]+5.8,target.decal[1]]),C.robot,2,'3 2');
    // The dashed window checks the hive alone. Solid bands also fit the entire
    // rotated square within the field, including disconnected legal intervals.
    out+=path([q.hiveRight.release,q.hiveRight.shot.entry,q.hiveLeft.shot.entry,q.hiveLeft.release].map(p),'none',0,'#a3b6c310',true);
    for(const s of [q.hiveLeft,q.hiveRight])out+=path(samples(s).map(p),'#a3b6c377',1.1,'none',false,'4 4');
    for(const [a,b] of bands)out+=path([a.release,a.shot.entry,b.shot.entry,b.release].map(p),'none',0,'#7de1c326',true);
    if(!detail){
      for(const [name,s,color] of [rows[0],rows[2]])out+=path(s.footprint.map(p),color,1,'none',true,'3 3');
      out+=path(q.nominalShot.footprint.map(p),C.robot,1.5,'#345874',true);
      out+=circle(p(q.robotCenter),2.5,C.ink);
    }
    out+=path(samples(q.nominalShot).map(p),C.robot,1.2,'none',false,'5 4');
    out+=path(samples(q.right).map(p),C.right,2.2)+path(samples(q.left).map(p),C.left,2.2);
    for(const [name,s,color] of [rows[0],rows[2]]){
      out+=circle(p(s.release),2.7,color);
      out+=circle(p(s.shot.entry),H.ballDiameter/2*scale,'none',color);
    }
    out+=circle(p(q.center),2.5,C.hive);
    if(!detail){
      const robot=p(q.robotCenter),onRight=q.robotCenter[0]>F/2;
      const label={'paint-order':'stroke',stroke:'#101b24','stroke-width':4,fill:C.robot,'font-weight':600};
      out+=text(robot[0]+(onRight?-19:19),robot[1]-25,'JIMOTHY',{...label,'text-anchor':onRight?'end':'start'});
      out+=text(...p([q.center[0]+11,q.center[1]+7]),'HIVE OPENING',{'font-size':13,fill:C.hive,'font-weight':650,'paint-order':'stroke',stroke:'#101b24','stroke-width':3});
    }
    return out;
  }

  function render(){
    let out=tag('rect',{width:W,height:V,fill:'#101b24'});
    out+=text(40,43,q.title.toUpperCase()+' / TOP VIEW',{'font-size':26,fill:C.ink,'font-weight':650});
    const placement=setback
      ?`Robot moved ${f(setback,0)} in back · Center ${xy(q.robotCenter)} in · Shooter to opening ${f(distance)} in · ${P.angleDegrees}° launch elevation`
      :`Robot center fixed at ${xy(q.robotCenter)} in · Front shooter rotates with robot · ${P.angleDegrees}° launch elevation`;
    out+=text(40,73,placement,{'font-size':14});
    for(const [x,color,label,dash] of [[40,C.left,'Left limit',''],[208,C.right,'Right limit',''],[384,C.robot,'Nominal aim','5 4'],[573,C.muted,'Hive-only limits','4 4']]){
      out+=line([x,108],[x+27,108],color,2,dash)+text(x+35,112,label,{'font-size':12,fill:color});
    }
    out+=tag('rect',{x:field.x,y:field.y,width:field.size,height:field.size,fill:'#142630',stroke:'#8198a5','stroke-width':1.5});
    for(let n=0;n<=120;n+=24){
      const x=project([n,0])[0],y=project([0,n])[1];
      if(n){out+=line([x,field.y],[x,field.y+field.size],'#29414f',.8);out+=line([field.x,y],[field.x+field.size,y],'#29414f',.8);}
      out+=text(x,field.y+field.size+19,String(n),{'text-anchor':'middle','font-size':10});
      out+=text(field.x-10,y+4,String(n),{'text-anchor':'end','font-size':10});
    }
    out+=text(field.x+field.size-1,field.y+field.size+36,'+X / inches →',{'text-anchor':'end','font-size':11});
    out+=text(field.x-10,field.y-12,'+Y ↑',{'font-size':11});
    out+=tag('defs',{},tag('clipPath',{id:'field-clip'},tag('rect',{x:field.x,y:field.y,width:field.size,height:field.size})));
    out+=tag('g',{'clip-path':'url(#field-clip)'},scene(project,field.size/F));

    // The mouth detail uses a separate, labeled scale. The main drawing always
    // includes the complete field at its true top-view scale.
    const box={x:79,y:175,width:234,height:192},zoom=6.5;
    const detail=p=>[box.x+box.width/2+(p[0]-q.center[0])*zoom,box.y+100-(p[1]-q.center[1])*zoom];
    out+=tag('rect',{...box,rx:5,fill:'#101b24',stroke:'#496271'});
    out+=tag('defs',{},tag('clipPath',{id:'detail-clip'},tag('rect',{x:box.x+1,y:box.y+28,width:box.width-2,height:box.height-50})));
    out+=tag('g',{'clip-path':'url(#detail-clip)'},scene(detail,zoom,{detail:true}));
    out+=text(box.x+12,box.y+20,'HIVE OPENING DETAIL',{'font-size':11,'font-weight':650,fill:C.ink});
    const mouthX=H.rimFront.map(v=>v[0]),mouthMin=Math.min(...mouthX),mouthMax=Math.max(...mouthX);
    const widthY=box.y+53,x0=detail([mouthMin,q.center[1]])[0],x1=detail([mouthMax,q.center[1]])[0];
    out+=line([x0,widthY],[x1,widthY],C.hive,.9);
    for(const x of [x0,x1])out+=line([x,widthY-3],[x,widthY+3],C.hive,.9);
    out+=text((x0+x1)/2,widthY-7,`${f(mouthMax-mouthMin)} in opening width`,{'text-anchor':'middle','font-size':10,fill:C.hive});
    out+=text(box.x+12,box.y+box.height-12,'Enlarged · circles = 3.6 in balls',{'font-size':10});
    out+=text(field.x,field.y+field.size+60,`Field ${f(F)} × ${f(F)} in · Hive opening ${xy(q.center)} in`,{'font-size':11});
    out+=text(field.x,field.y+field.size+79,'Left/right are relative to the robot’s nominal aim toward the hive.',{'font-size':11});

    out+=text(680,155,'AIMING LIMITS INSIDE THE FIELD',{'font-size':16,'font-weight':650,fill:C.ink});
    const cols=[680,818,902,981,1050];
    ['AIM','FIELD BEARING','TURN','WHEEL RPM','LIMITED BY'].forEach((v,i)=>out+=text(cols[i],182,v,{'font-size':10,'font-weight':600}));
    rows.forEach(([name,s,color],i)=>{
      const y=211+i*33;
      out+=line([680,y+13],[1158,y+13],'#29414f');
      [name,`${f(s.bearing,3)}°`,`${signed(s.turn,3)}°`,f(s.shot.rpm,1),s.constraint||'—'].forEach((v,j)=>out+=text(cols[j],y,v,{fill:j===0?color:C.ink,'font-size':j===4?11:12,'font-weight':j===0?650:400}));
    });
    out+=text(680,320,'EXPECTED APRILTAG CLUSTER POSE',{'font-size':16,'font-weight':650,fill:C.ink});
    out+=text(680,342,'Camera: 12 in high · pitched up 45° · moves with front shooter',{'font-size':11});
    const pc=[680,830,938,1050];
    ['AIM','ftcPose.yaw','ftcPose.roll','ftcPose.bearing'].forEach((v,i)=>out+=text(pc[i],368,v,{'font-size':11,'font-weight':600}));
    rows.forEach(([name,s,color],i)=>{
      const y=396+i*31;
      [name,`${signed(s.pose.yaw,2)}°`,`${signed(s.pose.roll,2)}°`,`${signed(s.pose.bearing,2)}°`].forEach((v,j)=>out+=text(pc[j],y,v,{fill:j===0?color:C.ink,'font-size':12,'font-weight':j===0?600:400}));
    });
    out+=text(680,488,'Field bearing: direction on the floor; 0° = +X, 90° = +Y.',{'font-size':11});
    out+=text(680,508,'Camera bearing: how far the target lies left/right of the optical axis.',{'font-size':11});
    out+=text(680,528,'Yaw and roll describe the tag frame in the pitched camera’s view.',{'font-size':11});
    out+=text(680,548,'Changing aim changes both; roll is not the robot’s lean angle.',{'font-size':11});
    out+=tag('rect',{x:668,y:568,width:501,height:160,rx:6,fill:'#192a34',stroke:'#344c5b'});
    out+=text(680,591,nearlySingle?'WALL CONTACT ALLOWS ONLY THE NOMINAL HEADING':wallLimited?'FIELD WALLS NARROW THE HIVE’S AIMING WINDOW':'FULL-BALL CLEARANCE SETS THE AIMING WINDOW',{'font-size':11,fill:wallLimited?C.wall:C.left,'font-weight':650});
    out+=text(680,614,`Hive-only bearing: ${f(q.hiveRight.bearing,3)}° to ${f(q.hiveLeft.bearing,3)}°`,{'font-size':12,fill:C.ink});
    out+=text(680,636,`In-field bands: ${q.segments.map(([a,b])=>Math.abs(a-b)<1e-6?`${f(a,3)}°`:`${f(a,3)}°–${f(b,3)}°`).join(' / ')}`,{'font-size':11,fill:C.ink});
    out+=text(680,658,`Total in-field aiming width: ${f(q.angularWidth,3)}° · robot footprint estimated 18 × 18 in`,{'font-size':11});
    out+=text(680,680,setback?`${f(setback,0)} in farther from the hive than the closest side-view position.`:q.segments.length>1?'The gap between bands crosses a wall; reposition before turning through it.':nearlySingle?'Move forward from the wall to allow left/right aiming corrections.':'RPM is optimized separately for each limiting direction.',{'font-size':11});
    out+=text(680,703,q.cadCheck?'Major hive/frame solids checked at 801 samples before entry.':'Pre-entry CAD solid check pending; aperture limits shown.',{'font-size':10});
    out+=text(680,753,'RedTeleOp uses roll to interpolate its calibrated bearing window.',{'font-size':11});
    out+=text(680,773,'For this red audience cluster: calibration approach = −ftcPose.roll.',{'font-size':11});
    out+=text(40,829,'Ideal geometric entry limits · No drag, spin, rebound or retention model · Predicted tag pose if detected; camera FOV/occlusion not modeled.',{'font-size':11});
    svg.innerHTML=tag('title',{id:'diagram-title'},esc(q.title+' — top view and predicted AprilTag pose'))+
      tag('desc',{id:'diagram-description'},esc(`Robot center fixed at ${xy(q.robotCenter)} inches. Leftmost in-field aim ${f(q.left.bearing,3)} degrees, rightmost ${f(q.right.bearing,3)} degrees, measured counterclockwise from +X. A ${P.angleDegrees} degree elevation and full ${H.ballDiameter} inch spherical-ball clearance are checked in 3D. The table predicts FTC camera yaw, roll and bearing at each aim.`))+
      tag('style',{},'text{font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}')+out;
    document.getElementById('entry-summary').textContent=`${q.title}: left ${f(q.left.bearing,3)}°, right ${f(q.right.bearing,3)}° field bearing. ${nearlySingle?'Both limits coincide because the robot rear touches the wall.':`Total in-field aiming width ${f(q.angularWidth,3)}°.`} Fixed ${P.angleDegrees}° launch elevation; wheel RPM varies with aim.`;
  }
  function serialize(){const copy=svg.cloneNode(true);copy.setAttribute('xmlns','http://www.w3.org/2000/svg');copy.setAttribute('width',W);copy.setAttribute('height',V);return '<?xml version="1.0" encoding="UTF-8"?>\n'+new XMLSerializer().serializeToString(copy);}
  async function png(){const url=URL.createObjectURL(new Blob([serialize()],{type:'image/svg+xml'}));try{const img=new Image();img.src=url;await img.decode();const canvas=document.createElement('canvas');canvas.width=W*2;canvas.height=V*2;canvas.getContext('2d').drawImage(img,0,0,canvas.width,canvas.height);return canvas.toDataURL('image/png');}finally{URL.revokeObjectURL(url)}}
  const download=(url,extension)=>{const a=document.createElement('a');a.href=url;a.download=`jimothy-hive-top-${key}.${extension}`;a.click()};
  document.getElementById('export-svg').addEventListener('click',()=>{const url=URL.createObjectURL(new Blob([serialize()],{type:'image/svg+xml'}));download(url,'svg');setTimeout(()=>URL.revokeObjectURL(url),1000)});
  document.getElementById('export-png').addEventListener('click',async()=>download(await png(),'png'));
  render();window.topView={state:()=>q,serialize,png};
})();
