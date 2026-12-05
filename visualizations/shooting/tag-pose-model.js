/* Predicted FTC SDK 12 ftcPose from the CAD tag frame and a pitched camera.
 * OpenCV camera basis: right, down, forward. SDK: intrinsic YXZ,
 * yaw = -firstAngle, pitch = secondAngle, roll = thirdAngle.
 */
(function(root){
  'use strict';
  const rad=Math.PI/180,deg=180/Math.PI;
  const dot=(a,b)=>a.reduce((sum,v,i)=>sum+v*b[i],0);
  const unit=v=>{const length=Math.hypot(...v);return v.map(x=>x/length)};
  function predict(position,heading,target,{height=12,pitch=45}={}){
    const h=heading*rad,p=pitch*rad,c=Math.cos(h),s=Math.sin(h);
    const camera=[...position,height],right=[s,-c,0];
    const down=[c*Math.sin(p),s*Math.sin(p),-Math.cos(p)];
    const forward=[c*Math.cos(p),s*Math.cos(p),Math.sin(p)];
    const axes=target.axes.map(unit),matrix=[right,down,forward].map(row=>axes.map(axis=>dot(row,axis)));
    const d=target.goal.map((v,i)=>v-camera[i]);
    const raw=[dot(d,right),dot(d,down),dot(d,forward)];
    return {camera,heading,pitchMount:pitch,matrix,
      yaw:-Math.atan2(matrix[0][2],matrix[2][2])*deg,
      pitch:Math.asin(Math.max(-1,Math.min(1,-matrix[1][2])))*deg,
      roll:Math.atan2(matrix[1][0],matrix[1][1])*deg,
      bearing:Math.atan2(-raw[0],raw[2])*deg,range:Math.hypot(raw[0],raw[2]),
      elevation:Math.atan2(-raw[1],raw[2])*deg,raw,
      frontOfSticker:dot(camera.map((v,i)=>v-target.decal[i]),target.front)>0,
      aheadOfCamera:raw[2]>0};
  }
  const api={predict};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;else root.TagPoseModel=api;
})(typeof window==='undefined'?globalThis:window);
