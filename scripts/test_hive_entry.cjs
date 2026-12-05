const test=require('node:test'),assert=require('node:assert/strict');
const fs=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const E=require('../visualizations/shooting/hive-entry-model.js');
const B=require('../visualizations/shooting/trajectory-model.js');
const scope={window:{}},folder=path.resolve(__dirname,'../visualizations/shooting');
for(const file of ['data.js','desmos-parameters.js','hive-side-geometry.js'])vm.runInNewContext(fs.readFileSync(path.join(folder,file),'utf8'),scope);
const {SHOOTING_DATA:D,DESMOS_SHOT:P,HIVE_SIDE:H}=scope.window;
const model=E.create(H,D.path.startPoint.y,P),result=model.envelope();
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),close=(a,b,t=1e-7)=>assert.ok(Math.abs(a-b)<t,`${a} != ${b}`);

test('rim extraction agrees with the cached CAD source and both planar rim faces',()=>{
  assert.equal(H.source.sha256,D.cad.source.sha256);
  close(dot(H.normal,H.normal),1,2e-6);close(dot(H.normal,H.up),0);
  for(const wire of [H.rimFront,H.rimBack]){
    assert.ok(wire.length>5);
    for(const point of wire)close(dot(point,H.normal),dot(wire[0],H.normal),2e-5);
  }
  close(model.front-model.back,H.rimThickness,2e-6);
  assert.equal(H.ballDiameter,3.6);
});
test('uses fixed Desmos geometry and aligns the robot directly in front of the raised red cell',()=>{
  assert.equal(result.error,null);
  close(result.release[0],H.centerX);close(result.release[1],D.path.startPoint.y);
  close(result.release[2],P.heightMeters/B.INCH);
  assert.equal(result.parameters.angleDegrees,72);assert.equal(result.parameters.radiusMeters,.05);
  assert.ok(result.lower.rpm>1000&&result.upper.rpm<1150);
  assert.ok(result.lower.rpm<result.upper.rpm);
  assert.equal(P.rpm,1890); // Finding limits does not mutate the captured Desmos inputs.
});
test('both speed boundaries have zero clearance, with clear interior speeds and misses outside',()=>{
  for(const shot of [result.lower,result.upper])close(shot.margin,0,1e-6);
  assert.ok(model.inspect(result.lower.rpm-1).margin<0);
  assert.ok(model.inspect(result.upper.rpm+1).margin<0);
  for(let i=1;i<12;i++)assert.ok(model.inspect(result.lower.rpm+(result.upper.rpm-result.lower.rpm)*i/12).margin>0);
});
test('full spherical balls clear the rim walls in an independent dense 3D distance check',()=>{
  // Distance to each finite rim-wall rectangle, using 3D vectors rather than
  // the model's opening-plane circular cross sections and 1D minimizer.
  function wallDistance(point,a,b){
    const edge=b.map((v,i)=>v-a[i]),delta=point.map((v,i)=>v-a[i]);
    const t=Math.max(0,Math.min(1,dot(delta,edge)/dot(edge,edge)));
    const q=dot(point,H.normal),plane=dot(a,H.normal);
    const normal=Math.max(model.back,Math.min(model.front,q))-plane;
    return Math.hypot(...point.map((v,i)=>v-a[i]-t*edge[i]-normal*H.normal[i]));
  }
  const walls=[H.rimFront,H.rimBack].flatMap(w=>w.map((a,i)=>[a,w[(i+1)%w.length]]));
  for(const shot of [result.lower,result.upper]){
    let minimum=Infinity;
    for(let i=0;i<=1800;i++){
      const point=shot.at(shot.start+(shot.end-shot.start)*i/1800);
      for(const [a,b] of walls)minimum=Math.min(minimum,wallDistance(point,a,b));
    }
    assert.ok(minimum>=result.radius-2e-5,`Ball intersects rim: ${minimum}`);
    assert.ok(minimum<result.radius+.003,`Boundary does not approach rim: ${minimum}`);
  }
});
test('entry proceeds inward and ends only after the entire ball clears the rim slab',()=>{
  for(const shot of [result.lower,result.upper]){
    close(dot(shot.at(shot.start),H.normal),model.front+result.radius,2e-5);
    close(dot(shot.at(shot.end),H.normal),model.back-result.radius,2e-5);
    const x=shot.crossing((model.front+model.back)/2);
    const inward=H.normal[1]+H.normal[2]*(Math.tan(P.angleDegrees*Math.PI/180)-2*shot.k*x);
    assert.ok(inward<0);
    for(const point of shot.samples)close(point[2]*B.INCH,B.heightAt((point[1]-result.release[1])*B.INCH,{...P,rpm:shot.rpm}));
  }
});
test('using the larger ball narrows the speed window',()=>{
  const smaller=E.create({...H,ballDiameter:2.8},D.path.startPoint.y,P).envelope();
  assert.ok(smaller.lower.rpm<result.lower.rpm);assert.ok(smaller.upper.rpm>result.upper.rpm);
  assert.ok(E.create({...H,ballDiameter:30},D.path.startPoint.y,P).envelope().error);
});
test('rejects invalid placement and ball geometry, and handles nonpositive speeds',()=>{
  assert.throws(()=>E.create({...H,ballDiameter:0},D.path.startPoint.y,P));
  assert.throws(()=>E.create(H,100,P));
  assert.equal(model.inspect(0).margin,-Infinity);assert.equal(model.inspect(-1).margin,-Infinity);
});
