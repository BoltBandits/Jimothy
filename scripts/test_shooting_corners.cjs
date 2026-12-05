const test=require('node:test'),assert=require('node:assert/strict');
const fs=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const E=require('../visualizations/shooting/hive-entry-model.js');
const M=require('../visualizations/shooting/corner-position-model.js');
const B=require('../visualizations/shooting/trajectory-model.js');
const scope={window:{}},folder=path.resolve(__dirname,'../visualizations/shooting');
for(const file of ['data.js','desmos-parameters.js','hive-side-geometry.js','corner-sections.js'])vm.runInNewContext(fs.readFileSync(path.join(folder,file),'utf8'),scope);
const {SHOOTING_DATA:D,DESMOS_SHOT:P,HIVE_SIDE:H,CORNER_SECTIONS:G}=scope.window;
const positions=M.calculate(H,P,D.cad.fieldSize),near=positions['corner-closest'],far=positions['corner-farthest'];
const model=E.create(H,near.release,P),entry=model.envelope();
const dot=(a,b)=>a.reduce((sum,v,i)=>sum+v*b[i],0);
const close=(a,b,t=1e-7)=>assert.ok(Math.abs(a-b)<t,`${a} != ${b}`);

test('turns the entire 18-inch square toward the hive and fits both walls at every corner',()=>{
  for(const p of positions.corners){
    close(dot(p.direction,p.direction),1);
    for(let i=0;i<4;i++){
      const a=p.footprint[i],b=p.footprint[(i+1)%4];
      close(Math.hypot(b[0]-a[0],b[1]-a[1]),18);
      for(const v of a)assert.ok(v>=-1e-8&&v<=positions.fieldSize+1e-8);
    }
    for(let i=0;i<2;i++){
      close(Math.min(...p.footprint.map(v=>Math.abs(v[i]-p.wall[i]))),0);
      close(p.release[i]-p.robotCenter[i],9*p.direction[i]);
      close(p.release[i]+p.distance*p.direction[i],positions.center[i]);
    }
  }
  assert.throws(()=>M.calculate(H,P,20));
});
test('selects the nearest and farthest corners on the opening side of the same raised cell',()=>{
  assert.deepEqual(near.wall,[0,0]);
  assert.deepEqual(far.wall,[D.cad.fieldSize,0]);
  close(near.distance,53.1240555967,1e-8);close(far.distance,74.0402759731,1e-8);
  assert.equal(positions.facingCorners.length,2);
  assert.ok(positions.facingCorners.every(p=>p.facesOpening&&p.distance>=near.distance&&p.distance<=far.distance));
  assert.ok(positions.corners.some(p=>!p.facesOpening&&p.distance>far.distance));
});
test('diagonal flight follows its horizontal heading and the unchanged Desmos height equation',()=>{
  assert.equal(entry.error,null);
  close(entry.release[0],near.release[0]);close(entry.release[1],near.release[1]);
  for(const shot of [entry.lower,entry.upper]){
    for(let i=0;i<=30;i++){
      const s=shot.end*i/30,point=shot.at(s);
      close(point[0],near.release[0]+s*near.direction[0]);
      close(point[1],near.release[1]+s*near.direction[1]);
      close(point[2]*B.INCH,B.heightAt(s*B.INCH,{...P,rpm:shot.rpm}));
    }
  }
  assert.ok(Math.abs(entry.lower.entry[0]-H.centerX)>2); // Entry is not forced onto the center section.
});
test('corner entry speed limits bound a clear interval, with misses outside',()=>{
  for(const shot of [entry.lower,entry.upper])close(shot.margin,0,1e-6);
  assert.ok(model.inspect((entry.lower.rpm+entry.upper.rpm)/2).margin>0);
  assert.ok(model.inspect(entry.lower.rpm-1).margin<0);
  assert.ok(model.inspect(entry.upper.rpm+1).margin<0);
});
test('diagonal sphere clears finite 3D rim walls in an independent distance check',()=>{
  const walls=[H.rimFront,H.rimBack].flatMap(w=>w.map((a,i)=>{
    const edge=w[(i+1)%w.length].map((v,j)=>v-a[j]);return {a,edge,length2:dot(edge,edge)};
  }));
  for(const p of [near,far]){
   const m=E.create(H,p.release,P),e=m.envelope();
   for(const shot of [e.lower,e.upper]){
    let minimum=Infinity;
    for(let i=0;i<=2200;i++){
      const point=shot.at(shot.start+(shot.end-shot.start)*i/2200),q=dot(point,H.normal);
      for(const {a,edge,length2} of walls){
        const delta=point.map((v,j)=>v-a[j]);
        const t=Math.max(0,Math.min(1,dot(delta,edge)/length2));
        const normal=Math.max(m.back,Math.min(m.front,q))-dot(a,H.normal);
        minimum=Math.min(minimum,Math.hypot(...delta.map((v,j)=>v-t*edge[j]-normal*H.normal[j])));
      }
    }
    assert.ok(minimum>=entry.radius-2e-5,`Ball intersects wall: ${minimum}`);
    assert.ok(minimum<entry.radius+.003);
   }
  }
});
test('farthest opening-facing corner has a clear shooting window at the fixed elevation',()=>{
  const m=E.create(H,far.release,P);
  const e=m.envelope();
  assert.equal(e.error,null);
  assert.ok(m.inspect((e.lower.rpm+e.upper.rpm)/2).margin>0);
  assert.ok(m.inspect(e.lower.rpm-1).margin<0);
  assert.ok(m.inspect(e.upper.rpm+1).margin<0);
  for(const shot of [e.lower,e.upper])close(shot.margin,0,1e-6);
  assert.ok(far.facesOpening);
});
test('a more distant corner behind the hive is excluded from the facing-corner views',()=>{
  const back=positions.corners.find(p=>p.wall[0]===D.cad.fieldSize&&p.wall[1]===D.cad.fieldSize);
  assert.ok(!back.facesOpening&&back.distance>far.distance);
  const m=E.create(H,back.release,P);
  assert.ok(m.envelope().error);assert.ok(m.bestEntry().margin<0);
  // Independently scan well beyond the speed range that crosses this opening.
  for(let rpm=900;rpm<=1800;rpm+=2)assert.ok(m.inspect(rpm,40).margin<0);
  const sideways=E.create(H,[10,positions.center[1]],P).bestEntry();
  assert.ok(Number.isFinite(sideways.margin));
});
test('cached CAD checks match both facing corners and confirm pre-entry solid clearance',()=>{
  assert.equal(G.source.sha256,H.source.sha256);
  for(const key of ['corner-closest','corner-farthest']){
    const cached=G.sections[key],p=positions[key];
    cached.release.forEach((v,i)=>close(v,p.release[i]));
    cached.direction.forEach((v,i)=>close(v,p.direction[i]));
    assert.ok(cached.parts.length>0);
    const e=E.create(H,p.release,P).envelope();
    for(const [name,shot] of [['lower',e.lower],['upper',e.upper]]){
      const check=cached.checks[name];
      close(check.rpm,shot.rpm,.001);assert.equal(check.firstContactBeforeEntry,null);
      assert.ok(check.minimumBeforeEntry.distance>=1.8-1e-5);
    }
  }
});
