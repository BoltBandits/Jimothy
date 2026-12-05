const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm'),path=require('node:path'),crypto=require('node:crypto');
const folder=path.resolve(__dirname,'../visualizations/shooting'),scope={window:{}};
for(const name of ['data','desmos-parameters','hive-side-geometry','top-view-data'])vm.runInNewContext(fs.readFileSync(path.join(folder,name+'.js'),'utf8'),scope);
const {SHOOTING_DATA:D,DESMOS_SHOT:P,HIVE_SIDE:H,TOP_SHOTS:Q}=scope.window;
const E=require('../visualizations/shooting/hive-entry-model'),A=require('../visualizations/shooting/aim-window-model');
const T=require('../visualizations/shooting/tag-pose-model'),M=require('../visualizations/shooting/model');
const close=(a,b,t=1e-6)=>assert.ok(Math.abs(a-b)<t,`${a} != ${b}`),dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);

test('cached aiming windows match the current physical inputs and solver source',()=>{
  const names=['data','desmos-parameters','hive-side-geometry','trajectory-model','hive-entry-model','shooting-position-model','corner-position-model','aim-window-model','tag-pose-model'];
  const hash=crypto.createHash('sha256').update(Buffer.concat(names.map(n=>fs.readFileSync(path.join(folder,n+'.js'))))).digest('hex');
  assert.equal(Q.source.signature,hash);assert.equal(Q.source.sha256,H.source.sha256);
});
test('near head-on top view moves the whole robot one inch away from the closest side-view position',()=>{
  const positions=require('../visualizations/shooting/shooting-position-model').calculate(H,P);
  const q=Q.scenarios.closest;
  assert.equal(q.setbackInches,1);
  close(q.nominalShot.release[0],H.centerX);
  close(q.nominalShot.release[1],positions.closest.releaseY-1);
  close(q.robotCenter[1],positions.closest.releaseY-1-positions.robotDepth/2);
  close(Math.hypot(...q.center.slice(0,2).map((v,i)=>v-q.nominalShot.release[i])),positions.closest.distance+1);
  assert.ok(q.left.turn>8&&q.right.turn< -8);
});
test('arbitrary horizontal aim preserves the ballistics and solves the correct mouth-plane intersection',()=>{
  for(const q of Object.values(Q.scenarios))for(const name of ['hiveLeft','hiveRight']){
    const s=q[name],model=E.create(H,s.release,P,s.direction),shot=model.inspect(s.shot.rpm,800);
    close(shot.margin,0,2e-5);
    const entry=shot.at(shot.crossing((model.front+model.back)/2));
    close(dot(entry,H.normal),(model.front+model.back)/2);
    close(entry[0],s.shot.entry[0]);close(entry[1],s.shot.entry[1]);
    const best=model.bestEntry();assert.ok(best.margin>=-1e-7);
    const outside=s.bearing+(name==='hiveLeft'?.01:-.01),a=outside*Math.PI/180,direction=[Math.cos(a),Math.sin(a)];
    const release=q.robotCenter.map((v,i)=>v+9*direction[i]);
    assert.ok(E.create(H,release,P,direction).bestEntry().margin<0);
  }
  assert.throws(()=>E.create(H,[50,20],P,[0,0]));
});
test('wall intervals keep every corner of the rotated robot inside the field and exclude the gap',()=>{
  for(const q of Object.values(Q.scenarios))for(const [a,b] of q.segments)for(const heading of [a,(a+b)/2,b]){
    for(const p of A.footprint(q.robotCenter,heading))for(const v of p)assert.ok(v>=-1e-7&&v<=D.cad.fieldSize+1e-7);
  }
  const far=Q.scenarios.farthest;assert.equal(far.segments.length,1);close(far.left.bearing,90);close(far.right.bearing,90);
  const near=Q.scenarios['corner-closest'];assert.equal(near.segments.length,2);
  const mid=(near.segments[0][1]+near.segments[1][0])/2;
  assert.ok(A.footprint(near.robotCenter,mid).some(p=>p.some(v=>v<-.001)));
});
test('camera rotation matches the existing roll/bearing model and moves with the front shooter',()=>{
  const target=D.cad.targets.find(t=>t.key===H.target);
  for(const q of Object.values(Q.scenarios))for(const name of ['left','right','nominalShot']){
    const s=q[name],predicted=T.predict(s.release,s.bearing,target),existing=M.observe(...s.release,s.bearing,target,{height:12,pitch:45,forward:0,left:0},D.calibration);
    close(predicted.roll,existing.roll,.001);close(predicted.bearing,existing.bearing);
    close(predicted.range,existing.range);assert.ok(predicted.frontOfSticker&&predicted.aheadOfCamera);
    close(Math.hypot(...s.release.map((v,i)=>v-q.robotCenter[i])),9);
    close(s.pose.camera[0],s.release[0]);close(s.pose.camera[1],s.release[1]);assert.equal(s.pose.camera[2],12);
    const r=predicted.matrix,a=-predicted.yaw*Math.PI/180,b=predicted.pitch*Math.PI/180,c=predicted.roll*Math.PI/180;
    // Independent recomposition of R_y(a) R_x(b) R_z(c), matching SDK intrinsic YXZ.
    const ca=Math.cos(a),sa=Math.sin(a),cb=Math.cos(b),sb=Math.sin(b),cc=Math.cos(c),sc=Math.sin(c);
    const recomposed=[[ca*cc+sa*sb*sc,-ca*sc+sa*sb*cc,sa*cb],[cb*sc,cb*cc,-sb],[-sa*cc+ca*sb*sc,sa*sc+ca*sb*cc,ca*cb]];
    r.forEach((row,i)=>row.forEach((v,j)=>close(v,recomposed[i][j])));
  }
});
test('predicted yaw follows the SDK sign for a level camera independently of target bearing',()=>{
  const a=Math.PI/6,target={goal:[20,0,0],decal:[20,0,0],axes:[[Math.sin(a),-Math.cos(a),0],[0,0,-1],[Math.cos(a),Math.sin(a),0]],front:[-1,0,0]};
  const p=T.predict([0,0],0,target,{height:0,pitch:0});close(p.yaw,30);close(p.roll,0);close(p.pitch,0);close(p.bearing,0);
});
test('all displayed limit shots have independent sampled pre-entry CAD solid clearance',()=>{
  for(const q of Object.values(Q.scenarios)){
    assert.equal(q.cadCheck.sha256,H.source.sha256);
    for(const name of ['left','right','nominalShot']){
      const c=q.cadCheck.checks[name];assert.equal(c.samples,801);assert.ok(c.clear);assert.equal(c.firstContact,null);
      if(c.minimum)assert.ok(c.minimum.distance>=1.8-2e-5);
    }
  }
});
