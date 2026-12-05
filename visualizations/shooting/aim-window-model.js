/* Horizontal scoring limits, using the full 3D spherical-ball rim model.
 * Robot center stays at the corresponding side-view position. Rotating the
 * 18-inch square moves its front shooter and the camera above it together.
 */
(function(root){
  'use strict';
  const node=typeof module!=='undefined'&&module.exports;
  const E=node?require('./hive-entry-model.js'):root.HiveEntryModel;
  const T=node?require('./tag-pose-model.js'):root.TagPoseModel;
  const rad=Math.PI/180,deg=180/Math.PI;
  const wrap=a=>((a+180)%360+360)%360-180;
  const heading=d=>(Math.atan2(d[1],d[0])*deg+360)%360;
  function footprint(center,bearing,size=18){
    const c=Math.cos(bearing*rad),s=Math.sin(bearing*rad);
    return [[-1,-1],[-1,1],[1,1],[1,-1]].map(([a,b])=>[center[0]+size/2*(a*c-b*s),center[1]+size/2*(a*s+b*c)]);
  }
  function wallIntervals(low,high,center,fieldSize,size){
    const clearance=Math.min(...center,...center.map(v=>fieldSize-v)),half=size/2;
    const cuts=[low,high];
    if(clearance<half*Math.SQRT2){
      const delta=Math.acos(Math.max(-1,Math.min(1,clearance/(half*Math.SQRT2))))*deg;
      for(let k=-5;k<=8;k++)cuts.push(45+90*k-delta,45+90*k+delta);
    }
    const legal=h=>half*(Math.abs(Math.cos(h*rad))+Math.abs(Math.sin(h*rad)))<=clearance+1e-8;
    const sorted=cuts.filter(h=>h>=low-1e-8&&h<=high+1e-8).sort((a,b)=>a-b).filter((h,i,a)=>!i||h-a[i-1]>1e-7);
    const segments=[];
    for(let i=0;i<sorted.length;i++){
      const a=sorted[i],b=sorted[i+1];
      if(legal(a)&&!segments.some(s=>a>=s[0]-1e-7&&a<=s[1]+1e-7))segments.push([a,a]);
      if(b!==undefined&&legal((a+b)/2)){
        if(segments.length&&Math.abs(segments.at(-1)[1]-a)<1e-7)segments.at(-1)[1]=b;
        else segments.push([a,b]);
      }
    }
    return segments;
  }
  function calculate(geometry,parameters,cad,position,{mode='fixed-center',robotSize=18}={}){
    const baseline=E.create(geometry,position.release,parameters),center=baseline.center;
    const nominal=heading(baseline.direction);
    const robotCenter=position.robotCenter||position.release.map((v,i)=>v-robotSize/2*baseline.direction[i]);
    const origin=mode==='fixed-center'?robotCenter:position.release;
    const target=cad.targets.find(t=>t.key===geometry.target),cache=new Map();
    function evaluate(bearing){
      if(cache.has(bearing))return cache.get(bearing);
      const a=bearing*rad,direction=[Math.cos(a),Math.sin(a)];
      const release=mode==='fixed-center'?robotCenter.map((v,i)=>v+robotSize/2*direction[i]):[...position.release];
      const model=E.create(geometry,release,parameters,direction),shot=model.bestEntry();
      const actualCenter=mode==='fixed-center'?robotCenter:release.map((v,i)=>v-robotSize/2*direction[i]);
      const pose=T.predict(release,bearing,target);
      const result={bearing,turn:wrap(bearing-nominal),release,robotCenter:actualCenter,direction,shot,pose,
        entryTravel:shot.crossing?shot.crossing(model.front):null,
        footprint:footprint(actualCenter,bearing,robotSize)};
      cache.set(bearing,result);return result;
    }
    // A successful ball center must cross inside the finite mouth. Its CAD
    // vertices bound the entire candidate heading cone, without guessed limits.
    const angles=[geometry.rimFront,geometry.rimBack].flat().map(p=>nominal+wrap(Math.atan2(p[1]-origin[1],p[0]-origin[0])*deg-nominal));
    const lo=Math.min(...angles),hi=Math.max(...angles);
    const headings=Array.from({length:65},(_,i)=>lo+(hi-lo)*i/64).concat(nominal).sort((a,b)=>a-b);
    const valid=headings.filter(h=>evaluate(h).shot.margin>=0);
    if(!valid.length)throw Error('No horizontal scoring window at this position.');
    function boundary(outside,inside){
      for(let i=0;i<32;i++){
        const mid=(outside+inside)/2;
        if(evaluate(mid).shot.margin>=0)inside=mid;else outside=mid;
      }
      return evaluate(inside);
    }
    const right=boundary(lo-1,valid[0]),left=boundary(hi+1,valid.at(-1));
    const segments=mode==='fixed-center'?wallIntervals(right.bearing,left.bearing,robotCenter,cad.fieldSize,robotSize):[[right.bearing,left.bearing]];
    if(!segments.length)throw Error('No orientation keeps the robot inside the field.');
    const legalRight=evaluate(segments[0][0]),legalLeft=evaluate(segments.at(-1)[1]);
    legalRight.constraint=Math.abs(legalRight.bearing-right.bearing)<1e-6?'hive rim':'field wall';
    legalLeft.constraint=Math.abs(legalLeft.bearing-left.bearing)<1e-6?'hive rim':'field wall';
    return {key:position.key,title:position.title,mode,robotSize,robotCenter,center,nominal,
      nominalShot:evaluate(nominal),hiveRight:right,hiveLeft:left,right:legalRight,left:legalLeft,segments,
      angularWidth:segments.reduce((sum,[a,b])=>sum+b-a,0),candidateCone:[lo,hi]};
  }
  const api={calculate,footprint,wallIntervals};
  if(node)module.exports=api;else root.AimWindowModel=api;
})(typeof window==='undefined'?globalThis:window);
