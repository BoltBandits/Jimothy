/* Ideal projectile flight matching the user's Desmos equations.
 * Physics uses SI units; CAD positions are converted at the boundary.
 * Ball speed = transfer * wheel RPM / 60 * 2*pi*R_wheel.
 */
(function(root){
  'use strict';
  const INCH=0.0254,rad=Math.PI/180;
  function validate(p){
    const values=[p.rpm,p.radiusMeters,p.angleDegrees,p.heightMeters,p.gravity,p.transfer];
    if(values.some(v=>!Number.isFinite(v)))return 'Enter finite launcher parameters.';
    if(p.rpm<=0||p.radiusMeters<=0||p.gravity<=0||p.transfer<=0)return 'Speed, wheel radius, gravity and transfer must be positive.';
    if(p.heightMeters<0||p.angleDegrees<0||p.angleDegrees>=90)return 'Use a nonnegative release height and an angle from 0° to below 90°.';
    return null;
  }
  function speed(p){return p.rpm/60*2*Math.PI*p.radiusMeters*p.transfer;}
  function heightAt(distance,p){
    const vx=speed(p)*Math.cos(p.angleDegrees*rad);
    return p.heightMeters+distance*Math.tan(p.angleDegrees*rad)-p.gravity*distance*distance/(2*vx*vx);
  }
  function requiredRpm(distance,goalHeight,p){
    if(!(distance>0)||validate(p))return null;
    const angle=p.angleDegrees*rad;
    const denominator=2*Math.cos(angle)**2*(distance*Math.tan(angle)-(goalHeight-p.heightMeters));
    if(denominator<=0)return null;
    const exitSpeed=Math.sqrt(p.gravity*distance*distance/denominator);
    return exitSpeed*60/(2*Math.PI*p.radiusMeters*p.transfer);
  }
  function solve(release,goal,fieldSize,p){
    const error=validate(p);
    if(error)return {error};
    const dx=(goal[0]-release[0])*INCH,dy=(goal[1]-release[1])*INCH;
    const distance=Math.hypot(dx,dy);
    if(distance<1e-6)return {error:'Move the launcher away from the opening’s ground position.'};
    const unit=[dx/distance,dy/distance],angle=p.angleDegrees*rad;
    const v=speed(p),vx=v*Math.cos(angle),vz=v*Math.sin(angle),g=p.gravity;
    const landingTime=(vz+Math.sqrt(vz*vz+2*g*p.heightMeters))/g;
    const goalTime=distance/vx,goalHeight=goal[2]*INCH;
    const rawHeight=heightAt(distance,p);
    let exitDistance=Infinity;
    for(let i=0;i<2;i++)if(Math.abs(unit[i])>1e-10){
      const boundary=unit[i]>0?fieldSize:0;
      exitDistance=Math.min(exitDistance,Math.max(0,(boundary-release[i])*INCH/unit[i]));
    }
    const endTime=Math.min(landingTime,exitDistance/vx);
    const at=t=>[release[0]+unit[0]*vx*t/INCH,release[1]+unit[1]*vx*t/INCH,
      Math.max(0,(p.heightMeters+vz*t-g*t*t/2)/INCH)];
    const times=Array.from({length:161},(_,i)=>endTime*i/160);
    for(const t of [goalTime,vz/g])if(t>0&&t<endTime)times.push(t);
    const samples=[...new Set(times)].sort((a,b)=>a-b).map(at);
    const landedBeforeGoal=goalTime>landingTime+1e-10;
    return {error:null,release:[...release,p.heightMeters/INCH],goal:[...goal],distance,
      speed:v,rps:p.rpm/60,goalTime,landingTime,endTime,
      goalHeight:landedBeforeGoal?null:rawHeight,
      verticalError:landedBeforeGoal?null:rawHeight-goalHeight,
      entryAngle:Math.atan2(vz-g*goalTime,vx)/rad,
      requiredRpm:requiredRpm(distance,goalHeight,p),
      apex:at(Math.min(endTime,Math.max(0,vz/g))),
      fullApexHeight:p.heightMeters+vz*vz/(2*g),
      endsAtBoundary:endTime<landingTime-1e-8,landedBeforeGoal,
      samples,groundEnd:[samples.at(-1)[0],samples.at(-1)[1],0],
      targetPoint:landedBeforeGoal?null:[goal[0],goal[1],rawHeight/INCH]};
  }
  const api={INCH,speed,heightAt,requiredRpm,solve};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;
  else root.TrajectoryModel=api;
})(typeof window==='undefined'?globalThis:window);
