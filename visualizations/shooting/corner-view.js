(() => {
  'use strict';
  const H=window.HIVE_SIDE,P=window.DESMOS_SHOT,D=window.SHOOTING_DATA,G=window.CORNER_SECTIONS;
  const positions=window.CornerPositionModel.calculate(H,P,D.cad.fieldSize);
  const key=document.body.dataset.position,position=positions[key];
  const scenarios=Object.fromEntries(['corner-closest','corner-farthest'].map(k=>{
    const model=window.HiveEntryModel.create(H,positions[k].release,P),entry=model.envelope();
    return [k,{model,entry,shots:entry.error?[model.bestEntry()]:[entry.lower,entry.upper]}];
  }));
  const {model,entry,shots}=scenarios[key],blocked=Boolean(entry.error),section=G.sections[key];
  const C={ink:'#edf5f5',muted:'#a3b6c3',lower:'#7de1c3',upper:'#ffc17b',camera:'#91c8ff',red:'#e78f9d',miss:'#ff9b91'};
  const W=1200,V=740,svg=document.getElementById('diagram');
  const f=(n,d=1)=>Number.isFinite(n)?n.toFixed(d):'—';
  const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&apos;'}[c]));
  const tag=(name,attrs,content='')=>`<${name} ${Object.entries(attrs).map(([k,v])=>`${k}="${esc(v)}"`).join(' ')}>${content}</${name}>`;
  const text=(x,y,value,attrs={})=>tag('text',{x,y,fill:C.muted,'font-size':13,...attrs},esc(value));
  const line=(a,b,color,width=1,dash='')=>tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:color,'stroke-width':width,'stroke-dasharray':dash,'stroke-linecap':'round'});
  const path=(points,color,width=2,fill='none',closed=false,dash='')=>tag('path',{
    d:points.map((p,i)=>`${i?'L':'M'}${f(p[0],3)} ${f(p[1],3)}`).join(' ')+(closed?' Z':''),
    stroke:color,'stroke-width':width,fill,'stroke-linecap':'round','stroke-linejoin':'round','stroke-dasharray':dash});
  const circle=(p,r,fill,stroke='none',width=1)=>tag('circle',{cx:p[0],cy:p[1],r,fill,stroke,'stroke-width':width});
  const forward=position.direction,center=positions.center;
  const bearing=window.ShootingAnnotations.bearingDegrees(forward);
  const along=p=>(p[0]-center[0])*forward[0]+(p[1]-center[1])*forward[1];
  const maxHeight=Math.max(...Object.values(scenarios).flatMap(s=>s.shots.flatMap(q=>q.samples.map(p=>p[2]))))+2;
  // Both corner drawings use the same scale and put the aperture center at s=0.
  const minS=-Math.max(...positions.facingCorners.map(p=>p.distance))-29,maxS=60;
  const scale=Math.min(860/(maxS-minS),420/maxHeight),floor=598;
  const left=40+(860-(maxS-minS)*scale)/2;
  const side=(s,z)=>[left+(s-minS)*scale,floor-z*scale];
  const project=p=>side(along(p),p[2]);
  const release=[...position.release,P.heightMeters/.0254],releaseS=-position.distance;
  const camera=[...position.release,12],target=D.cad.targets.find(t=>t.key===H.target).decal;
  const cameraDistance=Math.hypot(...target.map((v,i)=>v-camera[i]));
  const cameraFront=H.normal.reduce((sum,v,i)=>sum+v*(camera[i]-target[i]),0)>0;
  const cameraObservation={position:camera,target,distance:cameraDistance,frontOfSticker:cameraFront};
  const attempted=blocked?shots[0]:null,check=blocked?section.checks.attempt:null;
  if(G.source.sha256!==H.source.sha256)throw Error('Corner section and opening CAD sources differ.');
  for(const [i,shot] of shots.entries()){
    const stored=section.checks[blocked?'attempt':i?'upper':'lower'];
    if(Math.abs(stored.rpm-shot.rpm)>.001)throw Error('Refresh the corner CAD sections for these launch settings.');
  }

  function render(){
    let out=tag('rect',{width:W,height:V,fill:'#101b24'});
    out+=text(40,45,position.title.toUpperCase()+' / SIDE VIEW',{'font-size':26,'font-weight':650,fill:C.ink});
    out+=text(40,74,`Facing hive from corner · Field bearing ${f(bearing)}° · ${f(P.angleDegrees,0)}° launch elevation · ${f(release[2])} in release · 50 mm wheel radius`,{'font-size':14});
    if(blocked){
      out+=line([40,109],[71,109],C.miss,3,'6 4')+text(82,114,`ATTEMPTED SHOT  ${f(attempted.rpm,0)} RPM`,{fill:C.miss,'font-weight':650});
      out+=text(40,145,'No clear rim-entry window at 72° from this corner.',{fill:C.miss,'font-size':15,'font-weight':600});
    }else{
      out+=line([40,109],[71,109],C.lower,3)+text(82,114,`LOWER LIMIT  ${f(entry.lower.rpm,0)} RPM`,{fill:C.lower,'font-weight':650});
      out+=line([366,109],[397,109],C.upper,3)+text(408,114,`UPPER LIMIT  ${f(entry.upper.rpm,0)} RPM`,{fill:C.upper,'font-weight':650});
      out+=text(40,145,'Both limits check the full ball against the tilted opening in 3D.',{'font-size':13});
    }
    out+=line([left-18,floor],[left+(maxS-minS)*scale+18,floor],'#8196a4',1.5);
    out+=tag('rect',{x:left-18,y:floor+1,width:(maxS-minS)*scale+36,height:9,fill:'#263641'});
    const wallSteps=forward.map((v,i)=>((v>0?0:positions.fieldSize)-position.release[i])/v);
    const wallS=releaseS+Math.max(...wallSteps),wall=side(wallS,0),wallTop=side(wallS,11.6);
    out+=line(wall,wallTop,'#91a9b6',2.5)+text(wall[0]-8,wallTop[1]-10,'Field wall',{'text-anchor':'end','font-size':11});

    // Projected frame context from its CAD landmarks; the frame supports are
    // mostly outside this particular vertical cutaway plane.
    for(const leg of D.cad.outlines.filter(p=>p.name.includes('A-Frame Leg'))){
      const [x0,y0,x1,y1]=leg.bounds,leftLeg=x0<70.674;
      const foot=[leftLeg?x0:x1,y0<70.674?y0:y1,.6];
      const top=[leftLeg?x1:x0,70.674,leg.height[1]];
      out+=line(project(foot),project(top),'#536c79',scale*.65);
    }
    out+=line(project([58.43141,70.674,41.7]),project([82.93141,70.674,41.7]),'#667f8d',scale*.7);
    out+=line(project([H.centerX,70.674,41.7]),project([H.centerX,70.674,43.95]),'#8095a1',scale*.7);
    out+=circle(project([H.centerX,70.674,43.95]),scale,'#243946','#8fa6b3',1);

    // Faint projected context; solid lines are actual CAD sections in the
    // vertical flight plane, so an angled shot is not drawn as a head-on shot.
    for(const part of H.profiles)for(const points of part.lines)out+=path(points.map(project),'#65717c44',.75);
    for(const part of section.parts)for(const points of part.lines){
      const color=part.frame?'#5f7b8a':part.raised?C.red:'#758a96';
      out+=path(points.map(project),color,part.frame?1.2:1.5);
    }
    const opening=project(center);
    out+=text(opening[0]+57,opening[1]-57,'RED HIVE',{'font-size':14,'font-weight':650,'letter-spacing':1.3,fill:C.red});
    out+=line([opening[0]+48,opening[1]-41],[opening[0]+4,opening[1]-5],'#8ca3b1',1);
    out+=text(opening[0]+57,opening[1]-34,`${f(center[2])} in opening center`,{'font-size':11});

    const bodyTop=9,a=side(releaseS-18,bodyTop),b=side(releaseS-.4,2);
    out+=tag('rect',{x:a[0],y:a[1],width:b[0]-a[0],height:b[1]-a[1],rx:4,fill:'#284553',stroke:'#8eacb9','stroke-width':1.5});
    for(const offset of [-14,-4]){
      const q=side(releaseS+offset,2);out+=circle(q,scale*2,'#101b24','#95a9b5',1.6)+circle(q,scale*.65,'#8198a5');
    }
    const angle=P.angleDegrees*Math.PI/180,wheel=P.radiusMeters/.0254;
    out+=line(side(releaseS-3*Math.cos(angle),release[2]-3*Math.sin(angle)),project(release),'#b7cbd1',scale*1.4);
    out+=circle(side(releaseS-wheel,release[2]-wheel),wheel*scale,'#364d59','#b7cbd1',1.2);
    out+=text(...side(releaseS-9,-6),'JIMOTHY',{'text-anchor':'middle',fill:C.ink,'font-size':12,'font-weight':600});
    out+=text(...side(releaseS+3,4),'Front shooter',{'font-size':11});

    const lens=project(camera),tagCenter=project(target);
    out+=path([side(releaseS-2,bodyTop),side(releaseS-2,12),lens],'#91a8b6',1.5);
    out+=tag('g',{transform:`translate(${lens[0]} ${lens[1]}) rotate(-45)`},tag('rect',{x:-9,y:-4,width:9,height:8,rx:1.5,fill:'#345874',stroke:C.camera,'stroke-width':1.2}));
    out+=text(lens[0]-14,lens[1]-16,'Camera · 12 in',{'text-anchor':'end',fill:C.camera,'font-size':11});
    out+=line(lens,tagCenter,C.camera,1.5,'6 5')+circle(tagCenter,2.5,C.camera);
    const mid=[(lens[0]+tagCenter[0])/2,(lens[1]+tagCenter[1])/2],aSight=Math.atan2(tagCenter[1]-lens[1],tagCenter[0]-lens[0])*180/Math.PI;
    out+=tag('g',{transform:`translate(${mid[0]} ${mid[1]}) rotate(${aSight})`},text(0,-10,`${f(cameraDistance)} in · camera → AprilTags${cameraFront?'':' (back side)'}`,{'text-anchor':'middle',fill:C.camera,'font-size':12,'paint-order':'stroke',stroke:'#101b24','stroke-width':3}));
    out+=text(tagCenter[0]+12,tagCenter[1]+16,'AprilTags',{'font-size':11,fill:C.camera});

    if(blocked){
      const collision=check.firstContactBeforeEntry;
      const stop=collision?collision.sample/800*attempted.end:attempted.end;
      const before=attempted.samples.filter((p,i)=>attempted.end*i/200<=stop);
      const after=attempted.samples.filter((p,i)=>attempted.end*i/200>stop);
      if(collision){before.push(collision.point);after.unshift(collision.point);}
      out+=path(before.map(project),C.miss,2.4,'none',false,'7 5');
      out+=path(after.map(project),'#ff9b9155',2,'none',false,'4 5');
      if(collision){
        const hit=project(collision.point);
        out+=circle(hit,H.ballDiameter/2*scale,'#ff9b9120',C.miss,1.8);
        const note=[hit[0]+95,hit[1]-80];
        out+=line([hit[0]+7,hit[1]-4],[note[0]-8,note[1]+6],C.miss,1);
        out+=text(note[0],note[1],'Rim blocks entry',{fill:C.miss,'font-size':12,'font-weight':600});
      }
    }else{
      const lower=entry.lower.samples.map(project),upper=entry.upper.samples.map(project);
      out+=path([...lower,...upper.slice().reverse()],'none',0,'#7de1c316',true);
      out+=path(lower,C.lower,3)+path(upper,C.upper,3);
      for(const [shot,color] of [[entry.lower,C.lower],[entry.upper,C.upper]])out+=circle(project(shot.contact),H.ballDiameter/2*scale,'#101b2440',color,1.6);
    }
    out+=circle(project(release),3,C.ink);
    const x0=side(releaseS,0)[0],x1=side(0,0)[0],dy=floor+67;
    for(const x of [x0,x1])out+=line([x,floor+30],[x,dy+5],'#637d8c',1,'3 4');
    out+=line([x0,dy],[x1,dy],'#a3b8c5',1);
    out+=path([[x0+6,dy-3],[x0,dy],[x0+6,dy+3]],'#a3b8c5',1)+path([[x1-6,dy-3],[x1,dy],[x1-6,dy+3]],'#a3b8c5',1);
    out+=text((x0+x1)/2,dy-12,`${f(position.distance)} in · horizontal release to opening center`,{'text-anchor':'middle',fill:C.ink,'font-size':13});
    out+=text(40,680,`Robot turned toward the hive · Estimated 18 × 18 in footprint touches both corner walls · Same scale in both corner views`,{'font-size':12,fill:C.ink});
    out+=text(40,701,blocked?'Dashed red curve is an attempted shot, not a scoring trajectory. Blue line is geometric distance; the tags face away.':'Curves bound ideal 3D rim entry for a 3.6 in ball. Contact after entry and ball retention are not simulated.',{'font-size':12});
    out+=text(40,722,'Actual CAD cutaway through flight plane · Frame: CAD landmarks · Robot: schematic · No drag, spin, rebound, or retention dynamics.',{'font-size':11});
    out+=window.ShootingAnnotations.launchAngle(project(release),P.angleDegrees);
    out+=window.ShootingAnnotations.fieldPosition({fieldSize:positions.fieldSize,robotCenter:position.robotCenter,release,footprint:position.footprint,direction:forward,hiveCenter:center,hiveOutline:H.rimFront});
    svg.innerHTML=tag('title',{id:'diagram-title'},esc(position.title+' — trajectory viewed from the side'))+
      tag('desc',{id:'diagram-description'},esc(`Side view along the flight plane from the ${key==='corner-closest'?'nearest':'farthest'} opening-facing corner to the same raised red hive. Robot faces the hive at a field bearing of ${f(bearing)} degrees, measured counterclockwise from +X. Launch elevation ${P.angleDegrees} degrees above horizontal. Field inset: robot center (${position.robotCenter.map(v=>f(v)).join(', ')}), hive opening (${center.slice(0,2).map(v=>f(v)).join(', ')}) inches from the lower-left inside field corner. Horizontal distance ${f(position.distance)} inches. Camera-to-AprilTags distance ${f(cameraDistance)} inches. ${blocked?'No clear scoring window at 72 degrees; attempted shot collides with the rim.':`Ideal wheel RPM limits ${f(entry.lower.rpm)} to ${f(entry.upper.rpm)}.`}`))+
      tag('style',{},'text{font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}')+out;
    document.getElementById('entry-summary').textContent=`${position.title}: ${f(position.distance)} in from front shooter to opening center. Robot faces the hive at a ${f(bearing)}° field bearing. `+(blocked?'No clear rim-entry window at the fixed 72° angle.':`Ideal entry window: ${f(entry.lower.rpm,0)}–${f(entry.upper.rpm,0)} wheel RPM.`);
  }
  function serialize(){const copy=svg.cloneNode(true);copy.setAttribute('xmlns','http://www.w3.org/2000/svg');copy.setAttribute('width',W);copy.setAttribute('height',V);return '<?xml version="1.0" encoding="UTF-8"?>\n'+new XMLSerializer().serializeToString(copy);}
  async function png(){
    const url=URL.createObjectURL(new Blob([serialize()],{type:'image/svg+xml'}));
    try{const image=new Image();image.src=url;await image.decode();const canvas=document.createElement('canvas');canvas.width=W*2;canvas.height=V*2;canvas.getContext('2d').drawImage(image,0,0,canvas.width,canvas.height);return canvas.toDataURL('image/png');}finally{URL.revokeObjectURL(url)}
  }
  const download=(url,suffix)=>{const a=document.createElement('a');a.href=url;a.download=`jimothy-hive-${key}.${suffix}`;a.click();};
  document.getElementById('export-svg').addEventListener('click',()=>{const url=URL.createObjectURL(new Blob([serialize()],{type:'image/svg+xml'}));download(url,'svg');setTimeout(()=>URL.revokeObjectURL(url),1000);});
  document.getElementById('export-png').addEventListener('click',async()=>download(await png(),'png'));
  render();window.trajectoryView={state:()=>({entry,model,position,positions,cameraObservation,blocked,attempted,section}),serialize,png};
})();
