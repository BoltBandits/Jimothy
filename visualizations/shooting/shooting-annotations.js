/* Shared SVG annotations; field positions use CAD inches from the inside walls. */
(() => {
  'use strict';
  const C={ink:'#edf5f5',muted:'#a3b6c3',angle:'#f5db94',robot:'#91c8ff',hive:'#e78f9d'};
  const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&apos;'}[c]));
  const tag=(name,attrs,content='')=>`<${name} ${Object.entries(attrs).map(([k,v])=>`${k}="${esc(v)}"`).join(' ')}>${content}</${name}>`;
  const text=(x,y,value,attrs={})=>tag('text',{x,y,fill:C.muted,'font-size':11,...attrs},esc(value));
  const line=(a,b,color,width=1,dash='')=>tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:color,'stroke-width':width,'stroke-dasharray':dash});
  const path=(points,attrs={})=>tag('path',{d:points.map((p,i)=>`${i?'L':'M'}${p[0]} ${p[1]}`).join(' '),fill:'none',...attrs});
  const circle=(p,r,fill)=>tag('circle',{cx:p[0],cy:p[1],r,fill});
  const f=n=>n.toFixed(1),xy=p=>`(${f(p[0])}, ${f(p[1])})`;
  const bearingDegrees=direction=>(Math.atan2(direction[1],direction[0])*180/Math.PI+360)%360;

  function launchAngle(origin,angleDegrees){
    const [x,y]=origin,a=angleDegrees*Math.PI/180,r=37;
    const at=length=>[x+length*Math.cos(a),y-length*Math.sin(a)];
    const end=at(r),tip=at(75);
    let out=tag('path',{d:`M ${x} ${y} L ${x+r} ${y} A ${r} ${r} 0 0 0 ${end[0]} ${end[1]} Z`,fill:'#f5db9414'});
    out+=line(origin,[x+99,y],C.angle,1.2,'4 3')+line(origin,tip,C.angle,1.2,'4 3');
    out+=tag('path',{d:`M ${x+r} ${y} A ${r} ${r} 0 0 0 ${end[0]} ${end[1]}`,fill:'none',stroke:C.angle,'stroke-width':1.7});
    const label={'paint-order':'stroke',stroke:'#101b24','stroke-width':4,'stroke-linejoin':'round',fill:C.angle};
    out+=text(x+54,y-22,`${f(angleDegrees).replace('.0','')}°`,{...label,'font-size':18,'font-weight':650});
    out+=text(x+54,y-5,'launch angle',{...label,'font-size':10});
    return tag('g',{id:'shooting-angle','data-angle-degrees':angleDegrees},out);
  }

  function fieldPosition({fieldSize,robotCenter,release,footprint,direction,hiveCenter,hiveOutline}){
    const x=944,y=139,width=224,height=346,mapX=x+22,mapY=y+34,size=166;
    const p=v=>[mapX+size*v[0]/fieldSize,mapY+size*(1-v[1]/fieldSize)];
    const heading=bearingDegrees(direction);
    let out=tag('rect',{x,y,width,height,rx:7,fill:'#101b24',stroke:'#344c5b'});
    out+=text(x+14,y+20,'FIELD POSITION / TOP VIEW',{'font-weight':650,'font-size':11,fill:C.ink});
    out+=tag('rect',{x:mapX,y:mapY,width:size,height:size,fill:'#142630',stroke:'#627d8b','stroke-width':1.2});
    for(const t of [.25,.5,.75]){
      out+=line([mapX+size*t,mapY],[mapX+size*t,mapY+size],'#27404e',.7);
      out+=line([mapX,mapY+size*t],[mapX+size,mapY+size*t],'#27404e',.7);
    }
    out+=text(mapX-7,mapY+10,'+Y',{'text-anchor':'end','font-size':9});
    out+=text(mapX+size+5,mapY+size+3,'+X',{'font-size':9});
    out+=text(mapX,mapY+size+14,'(0, 0)',{'font-size':9});
    out+=text(mapX+size,mapY+size+14,'inches',{'text-anchor':'end','font-size':9});
    // A separate bearing key keeps the angle readable at every robot placement,
    // including corners where an arc at the robot would leave the field box.
    const origin=[mapX+size*.64,mapY+43],r=20,a=heading*Math.PI/180;
    const tip=[origin[0]+28*Math.cos(a),origin[1]-28*Math.sin(a)];
    let bearing=line(origin,[origin[0]+32,origin[1]],C.muted,1,'3 2');
    bearing+=text(origin[0]+35,origin[1]+3,'+X',{'font-size':8});
    bearing+=path(Array.from({length:25},(_,i)=>[origin[0]+r*Math.cos(a*i/24),origin[1]-r*Math.sin(a*i/24)]),{stroke:C.angle,'stroke-width':1.3});
    bearing+=line(origin,tip,'#7de1c3',1.5);
    bearing+=path([[tip[0]-6*Math.cos(a)-3*Math.sin(a),tip[1]+6*Math.sin(a)-3*Math.cos(a)],tip,[tip[0]-6*Math.cos(a)+3*Math.sin(a),tip[1]+6*Math.sin(a)+3*Math.cos(a)]],{stroke:'#7de1c3','stroke-width':1.5});
    bearing+=text(origin[0],origin[1]+19,`${f(heading)}° bearing`,{'text-anchor':'middle','font-size':10,fill:C.angle});
    out+=tag('g',{id:'bearing-angle','data-bearing-degrees':heading},bearing);
    out+=path([...hiveOutline,hiveOutline[0]].map(p),{stroke:C.hive,'stroke-width':1.2,fill:'#e78f9d22'});
    const launch=p(release),hive=p(hiveCenter),robot=p(robotCenter);
    out+=line(launch,hive,'#7de1c3',1.2,'4 3');
    const dx=hive[0]-launch[0],dy=hive[1]-launch[1],length=Math.hypot(dx,dy),ux=dx/length,uy=dy/length;
    const arrow=[hive[0]-ux*8,hive[1]-uy*8];
    out+=path([[arrow[0]-ux*6-uy*3,arrow[1]-uy*6+ux*3],arrow,[arrow[0]-ux*6+uy*3,arrow[1]-uy*6-ux*3]],{stroke:'#7de1c3','stroke-width':1.2});
    out+=path([...footprint,footprint[0]].map(p),{stroke:C.robot,'stroke-width':1.2,fill:'#345874'});
    out+=circle(robot,2,C.ink)+circle(launch,2.3,C.robot)+circle(hive,2.5,C.hive);
    const onRight=robotCenter[0]>fieldSize/2;
    const label={'paint-order':'stroke',stroke:'#142630','stroke-width':3,'stroke-linejoin':'round','font-weight':600};
    out+=text(robot[0]+(onRight?-18:18),robot[1]-5,'Robot',{...label,fill:C.robot,'text-anchor':onRight?'end':'start'});
    out+=text(hive[0]+10,hive[1]-12,'Hive',{...label,fill:C.hive});
    out+=text(x+14,y+232,`Robot center ${xy(robotCenter)} in`,{fill:C.robot});
    out+=text(x+14,y+251,`Shooter ${xy(release)} in`);
    out+=text(x+14,y+270,`Hive opening ${xy(hiveCenter)} in`,{fill:C.hive});
    out+=text(x+14,y+292,`Field bearing: ${f(heading)}°`,{fill:C.ink,'font-weight':600});
    out+=text(x+14,y+311,'0° = +X · 90° = +Y · counterclockwise',{'font-size':9});
    out+=text(x+14,y+332,`${f(fieldSize)} in field · 18 in robot (est.)`,{'font-size':10});
    return tag('g',{id:'field-position','data-robot-center':robotCenter.join(','),'data-hive-center':hiveCenter.slice(0,2).join(','),'data-heading-degrees':heading},out);
  }
  window.ShootingAnnotations={launchAngle,fieldPosition,bearingDegrees};
})();
