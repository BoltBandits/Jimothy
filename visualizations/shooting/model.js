/* Camera / cluster geometry in inches. Field +X right, +Y toward scoring table,
 * +Z up. Heading CCW from +X. Camera has zero mounting yaw and roll.
 * FTC SDK 12: range=hypot(raw.x,raw.z), bearing=atan2(-raw.x,raw.z).
 * Its INTRINSIC YXZ roll is atan2(R[1][0], R[1][1]).
 */
(function (root) {
  'use strict';
  const rad = Math.PI / 180, deg = 180 / Math.PI;
  const dot = (a,b) => a.reduce((s,v,i) => s+v*b[i],0);
  const clamp = (v,a,b) => Math.max(a,Math.min(b,v));
  const wrap = a => ((a+180)%360+360)%360-180;
  const interpolate = (a,v) => a < 0
    ? v[0]+clamp((a+45)/45,0,1)*(v[1]-v[0])
    : v[1]+clamp(a/45,0,1)*(v[2]-v[1]);
  function rpm(range, anchors) {
    for(let i=1;i<anchors.length;i++) if(range<=anchors[i][0]) {
      const [x,y]=anchors[i-1], [xx,yy]=anchors[i];
      return y+clamp((range-x)/(xx-x),0,1)*(yy-y);
    }
    return anchors.at(-1)[1];
  }
  function limits(roll, mirrored, calibration) {
    const a=mirrored ? -roll : roll;
    const base=interpolate(a,calibration.TARGET_BEARING_DEGREES);
    const l=interpolate(a,calibration.LEFT_TOLERANCE_DEGREES);
    const r=interpolate(a,calibration.RIGHT_TOLERANCE_DEGREES);
    const desired=mirrored ? -base : base;
    return {desired, low:desired-(mirrored?r:l), high:desired+(mirrored?l:r),
      min:interpolate(a,calibration.MIN_DISTANCE_INCHES)};
  }
  function observe(x,y,heading,target,mount,calibration) {
    const h=heading*rad,p=mount.pitch*rad,c=Math.cos(h),s=Math.sin(h);
    const camera=[x+mount.forward*c-mount.left*s,
      y+mount.forward*s+mount.left*c,mount.height];
    const right=[s,-c,0],down=[c*Math.sin(p),s*Math.sin(p),-Math.cos(p)];
    const forward=[c*Math.cos(p),s*Math.cos(p),Math.sin(p)];
    const d=target.goal.map((v,i)=>v-camera[i]);
    const rawX=dot(d,right),rawZ=dot(d,forward);
    const range=Math.hypot(rawX,rawZ), bearing=Math.atan2(-rawX,rawZ)*deg;
    const roll=Math.atan2(dot(down,target.axes[0]),dot(down,target.axes[1]))*deg;
    const window=limits(roll,target.mirrored,calibration);
    const front=dot(camera.map((v,i)=>v-target.decal[i]),target.front)>0;
    const outside=(camera[1]-target.goal[1])*target.side>0;
    const bearingReady=bearing>=window.low-1e-7&&bearing<=window.high+1e-7;
    return {x,y,heading:wrap(heading),camera,range,bearing,roll,window,front,outside,
      elevation:Math.atan2(-dot(d,down),rawZ)*deg,
      ground:Math.hypot(d[0],d[1]),rpm:rpm(range,calibration.anchors),
      geometry:rawZ>0&&front&&outside&&Math.abs(roll)<90&&target.raised,
      calibrationReady:bearingReady&&range>=window.min,
      // This is a range coverage label, not a probability or a success claim.
      coverage:range<Math.min(...calibration.MIN_DISTANCE_INCHES)?'below'
        :range<Math.max(...calibration.MIN_DISTANCE_INCHES)?'close'
        :range<=calibration.anchors[1][0]?'logged'
        :range<=calibration.anchors[2][0]?'sparse':'unverified'};
  }
  function aim(x,y,target,mount,calibration,lockedHeading=null) {
    let heading=lockedHeading??Math.atan2(target.goal[1]-y,target.goal[0]-x)*deg;
    let o;
    if(lockedHeading===null) for(let i=0;i<16;i++) {
      o=observe(x,y,heading,target,mount,calibration);
      const error=wrap(o.bearing-o.window.desired);
      if(Math.abs(error)<0.002) break;
      // Numerical derivative also accounts for the rotating mounting offset.
      const n=observe(x,y,heading+0.05,target,mount,calibration);
      const derivative=wrap((n.bearing-n.window.desired)-error)/0.05;
      if(Math.abs(derivative)<1e-5) break;
      heading-=clamp(error/derivative,-25,25);
    }
    return observe(x,y,heading,target,mount,calibration);
  }
  function target(cad,key,scoringPose=true) {
    const t=JSON.parse(JSON.stringify(cad.targets.find(t=>t.key===key)));
    if(scoringPose&&!t.raised) {
      const source=cad.targets.find(s=>s.alliance===t.alliance&&s.raised);
      t.goal=[source.goal[0],cad.fieldSize-source.goal[1],source.goal[2]];
      t.decal=[source.decal[0],cad.fieldSize-source.decal[1],source.decal[2]];
      t.axes=source.axes.map(a=>[-a[0],-a[1],a[2]]);
      t.front=[-source.front[0],-source.front[1],source.front[2]];
      t.raised=true;t.modeled=true;
    }
    return t;
  }
  const api={interpolate,rpm,limits,observe,aim,target};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;
  else root.ShootingModel=api;
})(typeof window==='undefined'?globalThis:window);
