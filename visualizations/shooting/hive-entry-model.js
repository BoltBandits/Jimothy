/* Ideal entry through the CAD front rim with a finite spherical ball.
 * Field geometry is inches. TrajectoryModel handles SI launcher parameters.
 * The measured inner opening is extruded through the measured rim thickness.
 * No drag, spin, rebound, or retention dynamics are modeled.
 */
(function(root){
  'use strict';
  const B=typeof module!=='undefined'&&module.exports?require('./trajectory-model.js'):root.TrajectoryModel;
  const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
  function create(geometry,releasePosition,parameters,aimDirection=null){
    const [releaseX,releaseY]=Array.isArray(releasePosition)?releasePosition:[geometry.centerX,releasePosition];
    const p={...parameters},n=geometry.normal,up=geometry.up,r=geometry.ballDiameter/2;
    const polygons=[geometry.rimFront,geometry.rimBack].map(wire=>wire.map(v=>[v[0]-geometry.centerX,dot(v,up)]));
    const polygon=polygons[0],edges=[];
    let bottom=-Infinity,top=Infinity;
    for(const wire of polygons){
      const crossings=[];
      wire.forEach((a,i)=>{
        const b=wire[(i+1)%wire.length],dx=b[0]-a[0],dy=b[1]-a[1],length2=dx*dx+dy*dy;
        if(length2>1e-15)edges.push({x:a[0],y:a[1],dx,dy,length2});
        if(Math.abs(dx)>1e-9){const t=-a[0]/dx;if(t>=0&&t<=1)crossings.push(a[1]+t*dy);}
      });
      bottom=Math.max(bottom,Math.min(...crossings));top=Math.min(top,Math.max(...crossings));
    }
    function rimDistance(u,v){
      let squared=Infinity;
      for(const e of edges){
        const t=Math.max(0,Math.min(1,((u-e.x)*e.dx+(v-e.y)*e.dy)/e.length2));
        squared=Math.min(squared,(e.x+t*e.dx-u)**2+(e.y+t*e.dy-v)**2);
      }
      let inside;
      if(Math.abs(u)<1e-10)inside=v>=bottom&&v<=top;
      else inside=polygons.every(wire=>{
        let result=false;
        wire.forEach((a,i)=>{const b=wire[(i+1)%wire.length];
          if((a[1]>v)!==(b[1]>v)&&u<(b[0]-a[0])*(v-a[1])/(b[1]-a[1])+a[0])result=!result;
        });return result;
      });
      return Math.sqrt(squared)*(inside?1:-1);
    }
    const front=dot(geometry.rimFront[0],n),back=dot(geometry.rimBack[0],n);
    const height=p.heightMeters/B.INCH,tan=Math.tan(p.angleDegrees*Math.PI/180);
    if(!(front>back&&top>bottom&&r>0&&n[2]>0))throw Error('Invalid CAD opening geometry.');
    const apertureMid=(bottom+top)/2,planeMid=(front+back)/2;
    const center=[geometry.centerX,n[1]*planeMid+up[1]*apertureMid,n[2]*planeMid+up[2]*apertureMid];
    const centered=!Array.isArray(releasePosition)&&!aimDirection;
    const distance=centered?center[1]-releaseY:Math.hypot(center[0]-releaseX,center[1]-releaseY);
    if(!(distance>0))throw Error('The release must be separated from the opening.');
    const direction=aimDirection?[...aimDirection]:[(center[0]-releaseX)/distance,(center[1]-releaseY)/distance];
    const directionLength=Math.hypot(...direction);
    if(direction.length!==2||!direction.every(Number.isFinite)||!(directionLength>0))throw Error('Invalid horizontal aiming direction.');
    direction[0]/=directionLength;direction[1]/=directionLength;
    const normalForward=n[0]*direction[0]+n[1]*direction[1];

    function flight(rpm){
      const v=B.speed({...p,rpm}),k=p.gravity*B.INCH/(2*v*v*Math.cos(p.angleDegrees*Math.PI/180)**2);
      const at=x=>[releaseX+direction[0]*x,releaseY+direction[1]*x,height+x*tan-k*x*x];
      // Positive, inward-going intersection with an offset mouth plane.
      const crossing=q=>{
        const c=n[0]*releaseX+n[1]*releaseY+n[2]*height-q,b=normalForward+n[2]*tan,a=n[2]*k;
        const discriminant=b*b+4*a*c;
        return discriminant<0?NaN:(b+Math.sqrt(discriminant))/(2*a);
      };
      return {rpm,v,k,at,crossing};
    }
    function inspect(rpm,sampleCount=aimDirection?240:100){
      if(!(rpm>0))return {margin:-Infinity};
      const shot=flight(rpm),start=shot.crossing(front+r),end=shot.crossing(back-r);
      if(!(Number.isFinite(start)&&Number.isFinite(end)&&end>start&&start>=0))return {margin:-Infinity};
      const marginAt=x=>{
        const point=shot.at(x),q=dot(point,n),v=dot(point,up);
        const separation=Math.max(back-q,0,q-front);
        const crossRadius=Math.sqrt(Math.max(0,r*r-separation*separation));
        return rimDistance(point[0]-geometry.centerX,v)-crossRadius;
      };
      const values=Array.from({length:sampleCount+1},(_,i)=>{
        const x=start+(end-start)*i/sampleCount;return {x,margin:marginAt(x)};
      });
      let best=values.reduce((a,b)=>a.margin<b.margin?a:b);
      // Refine every sampled local minimum, including both ends of the slab.
      for(let i=1;i<sampleCount;i++)if(values[i].margin<=values[i-1].margin&&values[i].margin<=values[i+1].margin){
        let lo=values[i-1].x,hi=values[i+1].x;
        for(let j=0;j<45;j++){
          const a=lo+(hi-lo)*.38196601125,b=lo+(hi-lo)*.61803398875;
          if(marginAt(a)<marginAt(b))hi=b;else lo=a;
        }
        const x=(lo+hi)/2,margin=marginAt(x);
        if(margin<best.margin)best={x,margin};
      }
      const floorMargin=Math.min(height,shot.at(end)[2])-r;
      return {...shot,start,end,margin:Math.min(best.margin,floorMargin),contact:shot.at(best.x),
        entry:shot.at(shot.crossing(planeMid)),samples:Array.from({length:201},(_,i)=>shot.at(end*i/200))};
    }
    function bestEntry(){
      // Every successful shot crosses the middle of the mouth within
      // this finite interval. Search entry height, rather than an arbitrary
      // RPM range: near the closest position the center-aimed shot can miss
      // even when a shot through another part of the opening still fits.
      const vForward=up[0]*direction[0]+up[1]*direction[1]-up[2]*normalForward/n[2];
      const vAtZero=up[0]*releaseX+up[1]*releaseY+up[2]*(planeMid-n[0]*releaseX-n[1]*releaseY)/n[2];
      const useV=Math.abs(vForward)>1e-8;
      const minimum=centered?bottom:Math.min(...polygons.flat().map(p=>p[useV?1:0]));
      const maximum=centered?top:Math.max(...polygons.flat().map(p=>p[useV?1:0]));
      const atHeight=v=>{
        const s=useV?(v-vAtZero)/vForward:(v-(releaseX-geometry.centerX))/direction[0];
        const z=(planeMid-n[0]*releaseX-n[1]*releaseY-normalForward*s)/n[2];
        const rpm=B.requiredRpm(s*B.INCH,z*B.INCH,p);
        return rpm?inspect(rpm):{margin:-Infinity};
      };
      const count=40,values=Array.from({length:count+1},(_,i)=>{
        const v=minimum+(maximum-minimum)*i/count;return {v,shot:atHeight(v)};
      });
      let best=values.reduce((a,b)=>a.shot.margin>b.shot.margin?a:b).shot;
      for(let i=1;i<count;i++)if(Number.isFinite(values[i].shot.margin)&&values[i].shot.margin>=values[i-1].shot.margin&&values[i].shot.margin>=values[i+1].shot.margin){
        let lo=values[i-1].v,hi=values[i+1].v;
        for(let j=0;j<40;j++){
          const a=lo+(hi-lo)*.38196601125,b=lo+(hi-lo)*.61803398875;
          if(atHeight(a).margin>atHeight(b).margin)hi=b;else lo=a;
        }
        const shot=atHeight((lo+hi)/2);if(shot.margin>best.margin)best=shot;
      }
      return best;
    }
    function envelope(){
      let seed=B.requiredRpm(distance*B.INCH,center[2]*B.INCH,p);
      if(!seed||!(inspect(seed).margin>0))seed=bestEntry().rpm;
      if(!seed||!(inspect(seed).margin>0))return {error:'No clear entry window for these fixed launcher parameters.'};
      let low=seed*.8,high=seed*1.2;
      for(let i=0;i<40&&inspect(low).margin>=0;i++)low*=.8;
      for(let i=0;i<40&&inspect(high).margin>=0;i++)high*=1.2;
      if(inspect(low).margin>=0||inspect(high).margin>=0)return {error:'Could not bracket the entry limits.'};
      function boundary(outside,inside){
        for(let i=0;i<48;i++){
          const mid=(outside+inside)/2;
          if(inspect(mid).margin>=0)inside=mid;else outside=mid;
        }
        return inspect(inside);
      }
      return {error:null,lower:boundary(low,seed),upper:boundary(high,seed),center,distance,
        release:[releaseX,releaseY,height],direction,radius:r,parameters:p};
    }
    return {inspect,flight,envelope,bestEntry,center,distance,direction,polygon,edges,front,back,bottom,top};
  }
  const api={create};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;else root.HiveEntryModel=api;
})(typeof window==='undefined'?globalThis:window);
