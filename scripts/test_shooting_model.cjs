// Run with: node --test scripts/test_shooting_model.cjs
const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const root=path.resolve(__dirname,'..');
const scope={window:{}};
vm.runInNewContext(fs.readFileSync(path.join(root,'visualizations/shooting/data.js'),'utf8'),scope);
const D=scope.window.SHOOTING_DATA;
const M=require('../visualizations/shooting/model.js');
const mounting={height:12,pitch:45,forward:0,left:0};
const close=(a,b,tol=1e-6)=>assert.ok(Math.abs(a-b)<tol,`${a} differs from ${b}`);

test('speed interpolation clamps to Java endpoints and interpolates each segment',()=>{
  for(const [r,expected] of [[10,29],[30,29],[32,30.25],[34,31.5],[37,32.25],
    [40,33],[80,33.6],[120,34.2],[150,34.2]])close(M.rpm(r,D.calibration.anchors),expected);
});

test('mirrored bearing windows swap the asymmetric left and right tolerances',()=>{
  const normal=M.limits(45,false,D.calibration),mirror=M.limits(-45,true,D.calibration);
  close(normal.desired,2.8);close(normal.low,-1.2);close(normal.high,7.8);close(normal.min,27);
  close(mirror.desired,-2.8);close(mirror.low,-7.8);close(mirror.high,1.2);close(mirror.min,27);
  const front=M.limits(0,true,D.calibration);close(front.low,-26);close(front.high,18);close(front.min,24);
  close(M.limits(100,false,D.calibration).min,27);
});

test('45 degree pitch projects goal height into SDK camera-plane range',()=>{
  const t=M.target(D.cad,'red-audience');
  const o=M.observe(t.goal[0],t.goal[1]-30,90,t,mounting,D.calibration);
  close(o.range,(30+t.goal[2]-12)/Math.sqrt(2));
  close(o.ground,30);close(o.bearing,0);close(o.roll,0);
  assert.ok(Math.abs(o.range-Math.hypot(o.ground,t.goal[2]-12))>1);
});

test('a level camera excludes target height from range; mounting offset rotates with robot',()=>{
  const t=M.target(D.cad,'red-audience');
  const o=M.observe(t.goal[0],t.goal[1]-30,90,t,{...mounting,pitch:0,forward:5,left:3},D.calibration);
  close(o.camera[0],t.goal[0]-3);close(o.camera[1],t.goal[1]-25);
  close(o.range,Math.hypot(3,25));close(o.bearing,Math.atan2(-3,25)*180/Math.PI);
});

test('reported mounting conflicts with the shortest logged straight-on ranges',()=>{
  const t=M.target(D.cad,'red-audience');
  const limiting=M.observe(t.goal[0],t.goal[1],90,t,mounting,D.calibration);
  close(limiting.range,(t.goal[2]-mounting.height)/Math.sqrt(2));
  const logged=D.groups.find(g=>g[4]==='4/4 front');
  assert.ok(logged&&logged[0]<limiting.range);
});

test('YXZ roll extraction recovers a known compound camera/tag rotation',()=>{
  // R = Ry(20deg) Rx(-15deg) Rz(35deg), independent golden rotation matrix.
  const R=[[0.71897738,-0.61149797,0.33036609],
    [0.55403229,0.79124012,0.25881905],[-0.41966622,-0.00305156,0.90767337]];
  // At field heading +90 and zero pitch, camera basis is +X,-Z,+Y.
  const t={goal:[0,30,12],decal:[0,30,12],axes:[0,1,2].map(j=>[R[0][j],R[2][j],-R[1][j]]),
    front:[0,-1,0],side:-1,mirrored:false,raised:true};
  const o=M.observe(0,0,90,t,{...mounting,pitch:0},D.calibration);
  close(o.roll,35,1e-5);
});

test('preferred heading solver converges on all four scoring cells with a camera offset',()=>{
  for(const key of D.cad.targets.map(t=>t.key)) {
    const t=M.target(D.cad,key,true);
    for(const dx of [-45,-20,0,20,45])for(const dist of [15,30,50]) {
      const o=M.aim(t.goal[0]+dx,t.goal[1]+t.side*dist,t,{...mounting,forward:4,left:2},D.calibration);
      close(o.bearing,o.window.desired,.02);
      assert.equal(o.geometry,true);assert.equal(o.calibrationReady,true);
    }
  }
});

test('CAD snapshot suppresses lowered cells and rejects a target behind the robot',()=>{
  const lower=M.target(D.cad,'red-scoring',false);
  assert.equal(lower.raised,false);
  assert.equal(M.aim(50,130,lower,mounting,D.calibration).geometry,false);
  const t=M.target(D.cad,'red-audience');
  assert.equal(M.aim(t.goal[0],t.goal[1]-50,t,{...mounting,pitch:0},D.calibration,270).geometry,false);
});

test('raised pose alternative preserves the mirrored cell height and symmetry',()=>{
  const a=M.target(D.cad,'red-audience'),b=M.target(D.cad,'red-scoring');
  close(a.goal[0],b.goal[0]);close(a.goal[1]+b.goal[1],D.cad.fieldSize);close(a.goal[2],b.goal[2]);
  assert.equal(b.modeled,true);assert.equal(b.raised,true);
  close(a.goal[2],58.1286,1e-4);
  assert.equal(a.axes.length,3);
  for(const t of D.cad.targets.filter(t=>t.raised))for(const axis of t.axes)close(Math.hypot(...axis),1,1e-5);
});
