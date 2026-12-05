const test=require('node:test'),assert=require('node:assert/strict');
const fs=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const B=require('../visualizations/shooting/trajectory-model.js');
const root=path.resolve(__dirname,'..'),scope={window:{}};
for(const file of ['data.js','desmos-parameters.js'])vm.runInNewContext(fs.readFileSync(path.join(root,'visualizations/shooting',file),'utf8'),scope);
const D=scope.window.SHOOTING_DATA,P=scope.window.DESMOS_SHOT;
const goal=D.cad.targets.find(t=>t.key==='red-audience').goal;
const release=[D.path.startPoint.x,D.path.startPoint.y];
const close=(a,b,t=1e-8)=>assert.ok(Math.abs(a-b)<t,`${a} != ${b}`);

test('matches the evaluated Desmos rim speed: 1890 RPM, 50 mm radius',()=>{
  close(B.speed(P),9.89601685880785);close(P.rpm/60,31.5);
  close(P.angleDegrees,72);close(P.heightMeters,.2);
});
test('trajectory equals the Desmos height equation and conserves ideal mechanical energy',()=>{
  const shot=B.solve(release,goal,D.cad.fieldSize,P);
  for(const p of shot.samples){
    const d=Math.hypot(p[0]-release[0],p[1]-release[1])*B.INCH;
    close(p[2]*B.INCH,B.heightAt(d,P),1e-7);
    const vx=shot.speed*Math.cos(P.angleDegrees*Math.PI/180),time=d/vx;
    const vz=shot.speed*Math.sin(P.angleDegrees*Math.PI/180)-P.gravity*time;
    close((vx*vx+vz*vz)/2+P.gravity*p[2]*B.INCH,shot.speed**2/2+P.gravity*P.heightMeters,1e-7);
  }
});
test('geometric speed fit crosses the CAD opening center without changing angle or height',()=>{
  const current=B.solve(release,goal,D.cad.fieldSize,P);
  const fit=B.solve(release,goal,D.cad.fieldSize,{...P,rpm:current.requiredRpm});
  close(fit.verticalError,0);assert.ok(fit.requiredRpm>0);assert.equal(fit.landedBeforeGoal,false);
  assert.ok(fit.samples.some(p=>Math.hypot(p[0]-goal[0],p[1]-goal[1],p[2]-goal[2])<1e-6));
  assert.ok(current.verticalError>1); // Actual Desmos defaults fly above this goal.
});
test('literal Java RPM and a rev/s interpretation differ by sixty, not by a hidden conversion',()=>{
  const literal=B.solve(release,goal,D.cad.fieldSize,{...P,rpm:31.5});
  const revs=B.solve(release,goal,D.cad.fieldSize,{...P,rpm:31.5*60});
  close(revs.speed/literal.speed,60);assert.equal(literal.landedBeforeGoal,true);
  assert.equal(literal.goalHeight,null);assert.ok(revs.goalHeight>0);
});
test('stops at the floor or the field edge and retains finite samples',()=>{
  for(const rpm of [31.5,500,1890,6000]){
    const s=B.solve(release,goal,D.cad.fieldSize,{...P,rpm});
    for(const p of s.samples){assert.ok(p.every(Number.isFinite));assert.ok(p[0]>=-1e-8&&p[0]<=D.cad.fieldSize+1e-8);assert.ok(p[1]>=-1e-8&&p[1]<=D.cad.fieldSize+1e-8);assert.ok(p[2]>=0);}
    if(!s.endsAtBoundary)close(s.samples.at(-1)[2],0,1e-6);
  }
});
test('declines invalid or geometrically impossible speed fits',()=>{
  for(const p of [{...P,rpm:0},{...P,radiusMeters:NaN},{...P,angleDegrees:90},{...P,heightMeters:-1}])assert.ok(B.solve(release,goal,D.cad.fieldSize,p).error);
  assert.ok(B.solve(goal.slice(0,2),goal,D.cad.fieldSize,P).error);
  assert.equal(B.requiredRpm(1,2,{...P,angleDegrees:10}),null);
});
test('transfer factor changes exit speed and required RPM consistently',()=>{
  close(B.speed({...P,transfer:.5}),B.speed(P)/2);
  const d=Math.hypot(goal[0]-release[0],goal[1]-release[1])*B.INCH;
  close(B.requiredRpm(d,goal[2]*B.INCH,{...P,transfer:.5}),2*B.requiredRpm(d,goal[2]*B.INCH,P));
});
