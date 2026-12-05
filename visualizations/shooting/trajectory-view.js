(() => {
  'use strict';
  const D=window.SHOOTING_DATA,H=window.HIVE_SIDE,P=window.DESMOS_SHOT;
  const $=id=>document.getElementById(id),svg=$('diagram');
  const positionKey=document.body.dataset.position||new URLSearchParams(location.search).get('position');
  const positions=window.ShootingPositionModel.calculate(H,P),position=positions[positionKey];
  if(!['closest','farthest'].includes(positionKey))throw Error('Choose the closest or farthest head-on shot.');
  const model=window.HiveEntryModel.create(H,position.releaseY,P),entry=model.envelope();
  const W=1200,V=740,C={lower:'#7de1c3',upper:'#ffc17b',red:'#e78f9d',camera:'#91c8ff',muted:'#a3b6c3',ink:'#edf5f5'};
  let cameraObservation;
  const f=(n,d=1)=>Number.isFinite(n)?n.toFixed(d):'—';
  const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&apos;'}[c]));
  const tag=(name,attrs,content='')=>`<${name} ${Object.entries(attrs).map(([k,v])=>`${k}="${esc(v)}"`).join(' ')}>${content}</${name}>`;
  const text=(x,y,value,attrs={})=>tag('text',{x,y,fill:C.muted,'font-size':14,...attrs},esc(value));
  const line=(a,b,color,width=1,dash='')=>tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:color,'stroke-width':width,'stroke-dasharray':dash,'stroke-linecap':'round'});
  const path=(points,color,width=2,fill='none',close=false)=>tag('path',{d:points.map((p,i)=>`${i?'L':'M'}${f(p[0],3)} ${f(p[1],3)}`).join(' ')+(close?' Z':''),stroke:color,'stroke-width':width,fill,'stroke-linecap':'round','stroke-linejoin':'round'});
  const circle=(p,r,fill,stroke='none',width=1)=>tag('circle',{cx:p[0],cy:p[1],r,fill,stroke,'stroke-width':width});

  function hull(points){
    const sorted=points.map(p=>[p[1],p[2]]).sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
    const cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
    function half(list){const h=[];for(const p of list){while(h.length>1&&cross(h.at(-2),h.at(-1),p)<=0)h.pop();h.push(p)}return h;}
    return half(sorted).slice(0,-1).concat(half(sorted.slice().reverse()).slice(0,-1));
  }
  function render(){
    let out=tag('rect',{width:W,height:V,fill:'#101b24'});
    out+=text(40,45,position?position.title.toUpperCase()+' / SIDE VIEW':'ROBOT → HIVE / SIDE VIEW',{'font-size':26,'font-weight':650,fill:C.ink});
    out+=text(40,74,`Facing hive head-on · Field bearing 90.0° · ${f(P.angleDegrees,0)}° launch elevation · ${f(P.heightMeters,2)} m release · ${f(P.radiusMeters*1000,0)} mm wheel radius`,{'font-size':15});
    if(entry.error){svg.innerHTML=out+text(40,140,entry.error,{fill:C.upper});$('entry-summary').textContent=entry.error;return;}
    const {lower,upper,release,center,distance,radius}=entry;
    // Keep the front release as the diagram's distance reference. The robot's
    // unmeasured body extends behind it; the camera is vertically above it.
    const camera=[release[0],release[1],12],tags=D.cad.targets.find(t=>t.key===H.target);
    const cameraDistance=Math.hypot(...tags.decal.map((v,i)=>v-camera[i]));
    cameraObservation={position:camera,target:[...tags.decal],distance:cameraDistance};
    const rpmDigits=positionKey==='closest'?1:0;
    out+=line([40,111],[71,111],C.lower,3)+text(82,116,`LOWER LIMIT  ${f(lower.rpm,rpmDigits)} RPM`,{fill:C.lower,'font-size':14,'font-weight':600});
    out+=line([366,111],[397,111],C.upper,3)+text(408,116,`UPPER LIMIT  ${f(upper.rpm,rpmDigits)} RPM`,{fill:C.upper,'font-size':14,'font-weight':600});
    out+=text(1160,116,'3.6 in ball · ideal entry',{'text-anchor':'end','font-size':13});
    const all=H.profiles.flatMap(p=>p.lines.flat()),maxY=Math.max(...all.map(p=>p[1]))+7;
    const maxZ=Math.max(...all.map(p=>p[2]),...upper.samples.map(p=>p[2]),position?83:0)+9;
    const minY=position?-6:release[1]-24,scale=Math.min(1000/(maxY-minY),415/maxZ),floor=578;
    const left=(W-(maxY-minY)*scale)/2;
    const project=p=>[left+(p[1]-minY)*scale,floor-p[2]*scale];
    const side=(y,z)=>project([H.centerX,y,z]);
    const lowerCurve=lower.samples.map(project),upperCurve=upper.samples.map(project);
    // Equal horizontal and vertical scales keep the arc and hive in proportion.
    out+=path([...lowerCurve,...upperCurve.slice().reverse()],'none',0,'#7de1c316',true);
    out+=line([left-20,floor],[W-left+20,floor],'#8196a4',1.5);
    out+=tag('rect',{x:left-20,y:floor+1,width:W-2*left+40,height:9,fill:'#263641'});
    if(position){
      const wall=side(0,0),top=side(0,11);
      out+=line(wall,top,'#a3b8c5',3);
      out+=text(wall[0]-8,top[1]-12,'Inside field wall',{'text-anchor':'end','font-size':11});
      if(positionKey==='farthest')out+=text(wall[0]-8,top[1]+6,'Rear at wall',{'text-anchor':'end','font-size':11,fill:C.ink});
    }

    // Frame landmarks from the cached CAD; the CELL sections below are actual geometry.
    const leg=D.cad.outlines.filter(p=>p.name.includes('A-Frame Leg')&&p.bounds[0]<60);
    const foot0=Math.min(...leg.map(p=>p.bounds[1])),foot1=Math.max(...leg.map(p=>p.bounds[3]));
    const pivotY=(foot0+foot1)/2,barHeight=Math.max(...leg.map(p=>p.height[1]));
    out+=path([side(foot0,.6),side(pivotY,barHeight),side(foot1,.6)],'#5b7281',scale*.7);
    out+=line(side(foot0,.7),side(foot1,.7),'#738793',scale*.8);
    out+=line(side(pivotY,barHeight),side(pivotY,43.95),'#8e9fa9',scale*.7);
    out+=circle(side(pivotY,43.95),scale*1.1,'#243946','#8fa6b3',1.3);

    for(const raised of [false,true]){
      const profiles=H.profiles.filter(p=>p.raised===raised);
      const skin=profiles.filter(p=>p.name.includes('Goal Rib')||p.name.includes('Hive Goal')).flatMap(p=>p.lines.flat());
      out+=path(hull(skin).map(([y,z])=>side(y,z)),'none',0,raised?'#472b3977':'#23323b99',true);
      for(const part of profiles)for(const points of part.lines){
        out+=path(points.map(project),part.name.includes('Goal Rib')?(raised?C.red:'#845f6a'):'#80939e',part.name.includes('Goal Rib')?1.5:.85);
      }
    }
    const gate=[model.bottom,model.top].map(v=>[H.centerX,H.normal[1]*(model.front+model.back)/2+H.up[1]*v,H.normal[2]*(model.front+model.back)/2+H.up[2]*v]);
    out+=line(project(gate[0]),project(gate[1]),'#b9e6d77a',1,'4 5');
    out+=text(...side(pivotY+3,77),'RED HIVE',{'font-size':15,'font-weight':650,'letter-spacing':1.5,fill:C.red,'text-anchor':'middle'});

    // The 18-inch rear-to-release length is an explicit assumption, not CAD.
    const bodyTop=9,bodyDepth=positions?positions.robotDepth:18;
    const a=side(release[1]-bodyDepth,bodyTop),b=side(release[1]-.4,2);
    out+=tag('rect',{x:a[0],y:a[1],width:b[0]-a[0],height:b[1]-a[1],rx:4,fill:'#284553',stroke:'#8eacb9','stroke-width':1.5});
    for(const offset of [-14,-4]){const q=side(release[1]+offset,2);out+=circle(q,scale*2,'#101b24','#95a9b5',1.6)+circle(q,scale*.65,'#8198a5');}
    const angle=P.angleDegrees*Math.PI/180,gun=side(release[1]-3*Math.cos(angle),release[2]-3*Math.sin(angle));
    out+=line(gun,project(release),'#b7cbd1',scale*1.4);
    const wheelRadius=P.radiusMeters/.0254;
    out+=circle(side(release[1]-wheelRadius,release[2]-wheelRadius),wheelRadius*scale,'#364d59','#b7cbd1',1.2);
    out+=text(...side(release[1]-9,-5.5),'JIMOTHY',{'text-anchor':'middle','font-size':13,fill:C.ink,'font-weight':600});
    const launch=project(release);out+=circle(launch,3.5,C.ink);
    out+=text(launch[0]+14,launch[1]+22,`Front shooter · ${f(release[2])} in`,{'font-size':12});

    const lens=project(camera),tagCenter=project(tags.decal);
    // Camera mount and housing, pitched upward at the reported 45 degrees.
    out+=path([side(camera[1]-2,bodyTop),side(camera[1]-2,camera[2]),lens],'#91a8b6',1.8);
    out+=tag('g',{transform:`translate(${lens[0]} ${lens[1]}) rotate(-45)`},
      tag('rect',{x:-9,y:-4,width:9,height:8,rx:1.5,fill:'#345874',stroke:C.camera,'stroke-width':1.2})+
      line([0,-3],[0,3],C.camera,2));
    out+=text(lens[0]-16,lens[1]-19,'Camera · 12 in',{'text-anchor':'end',fill:C.camera,'font-size':12});
    out+=line(lens,tagCenter,C.camera,1.7,'7 5');
    const midpoint=[(lens[0]+tagCenter[0])/2,(lens[1]+tagCenter[1])/2];
    const sightAngle=Math.atan2(tagCenter[1]-lens[1],tagCenter[0]-lens[0])*180/Math.PI;
    out+=tag('g',{transform:`translate(${midpoint[0]} ${midpoint[1]}) rotate(${sightAngle})`},
      text(0,position?19:-10,`${f(cameraDistance)} in · camera to AprilTags`,{'text-anchor':'middle',fill:C.camera,'font-size':13}));
    const sticker=t=>tags.decal.map((v,i)=>v+t*tags.axes[1][i]);
    out+=line(project(sticker(-2.6)),project(sticker(2.6)),C.ink,3);
    out+=circle(tagCenter,3,C.camera);
    out+=line(tagCenter,[tagCenter[0]+49,tagCenter[1]],C.camera,1);
    out+=text(tagCenter[0]+55,tagCenter[1]+4,'AprilTags',{'font-size':12,fill:C.camera});

    out+=path(lowerCurve,C.lower,3)+path(upperCurve,C.upper,positionKey==='closest'?2:3);
    if(positionKey==='closest')out+=text(40,153,'At the closest limit, the upper and lower trajectories nearly overlap.',{'font-size':13,fill:C.ink});
    for(const [shot,color] of [[lower,C.lower],[upper,C.upper]])out+=circle(project(shot.contact),radius*scale,'#101b2440',color,1.6);
    const opening=project(center),note=side(pivotY+21,68);
    out+=line([note[0]-9,note[1]+8],[opening[0]+15,opening[1]],'#8ca3b1',1);
    out+=text(note[0],note[1],'Raised opening',{'font-size':13,fill:C.ink});
    out+=text(note[0],note[1]+20,`${f(center[2])} in at center`,{'font-size':12});

    const x0=side(release[1],0)[0],x1=side(center[1],0)[0],dy=floor+67;
    for(const x of [x0,x1])out+=line([x,floor+33],[x,dy+5],'#637d8c',1,'3 4');
    out+=line([x0,dy],[x1,dy],'#a3b8c5',1);
    out+=path([[x0+6,dy-3],[x0,dy],[x0+6,dy+3]],'#a3b8c5',1);
    out+=path([[x1-6,dy-3],[x1,dy],[x1-6,dy+3]],'#a3b8c5',1);
    out+=text((x0+x1)/2,dy-12,`${f(distance)} in · release to opening center`,{'text-anchor':'middle','font-size':13,fill:C.ink});
    out+=text(40,679,position?(positionKey==='closest'?`Ideal minimum: ${f(positions.minimumDistance,2)} in. Shown at ${f(distance)} in, rounded outward to the nearest 0.1 in.`:`Farthest centered shot: robot rear at the inside wall, using an assumed ${f(bodyDepth,0)} in rear-to-shooter length.`):'',{'font-size':12,fill:C.ink});
    out+=text(40,701,position?`Same scale in both views · ${f(bodyDepth,0)} in robot length assumed · Camera directly above front shooter`:'Shaded band: ideal entry window. Curves show ball centers; circles show the ball at limiting clearance.',{'font-size':12});
    out+=text(40,722,'Hive: actual CAD center section · Robot: schematic · Ideal entry only; no drag, spin, rebound, or retention simulation.',{'font-size':11});
    out+=window.ShootingAnnotations.launchAngle(launch,P.angleDegrees);
    if(position){
      const robotCenter=[release[0],release[1]-bodyDepth/2];
      const footprint=[[-9,-bodyDepth],[9,-bodyDepth],[9,0],[-9,0]].map(([x,y])=>[release[0]+x,release[1]+y]);
      out+=window.ShootingAnnotations.fieldPosition({fieldSize:D.cad.fieldSize,robotCenter,release,footprint,direction:[0,1],hiveCenter:center,hiveOutline:H.rimFront});
    }
    svg.innerHTML=tag('title',{id:'diagram-title'},'Side view of the robot, red hive, and ideal lower and upper entry trajectories')+
      tag('desc',{id:'diagram-description'},esc(`Robot facing the hive head-on at a field bearing of 90 degrees, measured counterclockwise from +X. Fixed ${P.angleDegrees} degree launch above horizontal, ${P.heightMeters} meter release height and ${P.radiusMeters} meter wheel radius. Shooter at the robot front, ${f(distance)} inches from the opening. ${position?`Field inset: robot center (${f(release[0])}, ${f(release[1]-bodyDepth/2)}), hive opening (${center.slice(0,2).map(v=>f(v)).join(', ')}) inches from the lower-left inside field corner. `:''}Camera vertically above the shooter at 12 inches, ${f(cameraDistance)} inches straight-line distance to the AprilTag cluster sticker center. Ideal entry limits: ${f(lower.rpm)} to ${f(upper.rpm)} wheel RPM, for a ${H.ballDiameter} inch ball.`))+
      tag('style',{},'text{font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}')+out;
    $('entry-summary').textContent=`${position?position.title+': '+f(distance)+' in from front shooter to opening center. ':''}Robot faces the hive head-on at a 90.0° field bearing. Ideal entry window: ${f(lower.rpm,rpmDigits)}–${f(upper.rpm,rpmDigits)} wheel RPM at a fixed ${f(P.angleDegrees,0)}° launch elevation.`;
  }
  function serialize(){
    const copy=svg.cloneNode(true);copy.setAttribute('xmlns','http://www.w3.org/2000/svg');copy.setAttribute('width',W);copy.setAttribute('height',V);
    return '<?xml version="1.0" encoding="UTF-8"?>\n'+new XMLSerializer().serializeToString(copy);
  }
  async function png(){
    const url=URL.createObjectURL(new Blob([serialize()],{type:'image/svg+xml'}));
    try{
      const image=new Image();image.src=url;await image.decode();
      const canvas=document.createElement('canvas');canvas.width=W*2;canvas.height=V*2;
      canvas.getContext('2d').drawImage(image,0,0,canvas.width,canvas.height);return canvas.toDataURL('image/png');
    }finally{URL.revokeObjectURL(url)}
  }
  function download(url,name){const a=document.createElement('a');a.href=url;a.download=name;a.click();}
  $('export-svg').addEventListener('click',()=>{
    const url=URL.createObjectURL(new Blob([serialize()],{type:'image/svg+xml'}));download(url,`jimothy-hive-${position?positionKey:'side-view'}.svg`);setTimeout(()=>URL.revokeObjectURL(url),1000);
  });
  $('export-png').addEventListener('click',async()=>download(await png(),`jimothy-hive-${position?positionKey:'side-view'}.png`));
  render();window.trajectoryView={state:()=>({entry,model,cameraObservation,position,positions}),serialize,png};
})();
