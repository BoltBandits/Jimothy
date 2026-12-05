const test=require('node:test'),assert=require('node:assert/strict');
const fs=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const E=require('../visualizations/shooting/hive-entry-model.js');
const M=require('../visualizations/shooting/shooting-position-model.js');
const B=require('../visualizations/shooting/trajectory-model.js');
const scope={window:{}},folder=path.resolve(__dirname,'../visualizations/shooting');
for(const file of ['desmos-parameters.js','hive-side-geometry.js'])vm.runInNewContext(fs.readFileSync(path.join(folder,file),'utf8'),scope);
const {DESMOS_SHOT:P,HIVE_SIDE:H}=scope.window,positions=M.calculate(H,P);

test('farthest centered placement has the whole assumed 18-inch robot inside the field',()=>{
  assert.equal(positions.robotDepth,18);
  assert.equal(positions.farthest.releaseY-positions.robotDepth,positions.wallY);
  assert.ok(Math.abs(positions.farthest.distance-37.330465)<1e-5);
  assert.equal(E.create(H,positions.farthest.releaseY,P).envelope().error,null);
  // Any farther along the same approach puts the robot rear through the wall.
  assert.ok(positions.farthest.releaseY-.01-positions.robotDepth<positions.wallY);
});
test('closest limit separates feasible shots from rim collisions',()=>{
  const y=positions.center[1]-positions.minimumDistance;
  assert.ok(E.create(H,y-.01,P).bestEntry().margin>0);
  assert.ok(E.create(H,y+.01,P).bestEntry().margin<0);
  assert.ok(positions.closest.distance>=positions.minimumDistance);
  assert.ok(positions.closest.distance-positions.minimumDistance<.1);
  assert.equal(positions.closest.distance,26.7);
  assert.ok(positions.closest.releaseY-positions.robotDepth>=positions.wallY);
});
test('near the closest limit, finds the valid off-center entry that center aiming misses',()=>{
  const m=E.create(H,positions.closest.releaseY,P),e=m.envelope();
  const seed=B.requiredRpm(m.distance*B.INCH,m.center[2]*B.INCH,P);
  assert.ok(m.inspect(seed).margin<0);
  assert.equal(e.error,null);assert.ok(e.upper.rpm>e.lower.rpm);
  assert.ok(m.inspect((e.lower.rpm+e.upper.rpm)/2).margin>0);
  assert.ok(m.inspect(e.lower.rpm-.1).margin<0);
  assert.ok(m.inspect(e.upper.rpm+.1).margin<0);
});
test('both position limits clear the finite rim walls along the entire flight',()=>{
  // Independent distance to each finite wall rectangle, including the early
  // ascent before the inward crossing inspected by the entry solver.
  const dot=(a,b)=>a.reduce((sum,v,i)=>sum+v*b[i],0);
  const walls=[H.rimFront,H.rimBack].flatMap(w=>w.map((a,i)=>{
    const b=w[(i+1)%w.length],edge=b.map((v,j)=>v-a[j]);
    return {a,edge,length2:dot(edge,edge)};
  }));
  for(const position of [positions.closest,positions.farthest]){
    const m=E.create(H,position.releaseY,P),e=m.envelope();
    for(const shot of [e.lower,e.upper]){
      let minimum=Infinity;
      for(let i=0;i<=4000;i++){
        const point=shot.at(shot.end*i/4000),q=dot(point,H.normal);
        for(const {a,edge,length2} of walls){
          const delta=point.map((v,j)=>v-a[j]);
          const t=Math.max(0,Math.min(1,dot(delta,edge)/length2));
          const normal=Math.max(m.back,Math.min(m.front,q))-dot(a,H.normal);
          const distance=Math.hypot(...delta.map((v,j)=>v-t*edge[j]-normal*H.normal[j]));
          minimum=Math.min(minimum,distance);
        }
      }
      assert.ok(minimum>=e.radius-2e-5,`Rim collision at ${position.key}: ${minimum}`);
      assert.ok(minimum<e.radius+.003);
    }
  }
});
test('robot length changes the wall-limited endpoint without changing the ballistic closest limit',()=>{
  const shorter=M.calculate(H,P,17);
  assert.ok(Math.abs(shorter.farthest.distance-positions.farthest.distance-1)<1e-8);
  assert.ok(Math.abs(shorter.minimumDistance-positions.minimumDistance)<1e-7);
  assert.throws(()=>M.calculate(H,P,0));
  assert.throws(()=>M.calculate(H,P,30));
});
