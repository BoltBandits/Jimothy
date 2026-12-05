/* Square robot, turned toward the same raised cell and touching both corner
 * walls. Positions are field inches. The shooter is at the front midpoint.
 */
(function(root){
  'use strict';
  const E=typeof module!=='undefined'&&module.exports?require('./hive-entry-model.js'):root.HiveEntryModel;
  function calculate(geometry,parameters,fieldSize,robotSize=18){
    if(!(fieldSize>2*robotSize&&robotSize>0))throw Error('Invalid field or robot size.');
    const target=E.create(geometry,0,parameters).center;
    const corners=[[0,0],[fieldSize,0],[0,fieldSize],[fieldSize,fieldSize]].map(wall=>{
      let center=wall.map(v=>v===0?robotSize/2:fieldSize-robotSize/2),direction;
      for(let i=0;i<50;i++){
        const d=Math.hypot(target[0]-center[0],target[1]-center[1]);
        direction=[(target[0]-center[0])/d,(target[1]-center[1])/d];
        const extent=robotSize/2*(Math.abs(direction[0])+Math.abs(direction[1]));
        center=wall.map(v=>v===0?extent:fieldSize-extent);
      }
      const release=center.map((v,i)=>v+robotSize/2*direction[i]);
      const footprint=[[-1,-1],[-1,1],[1,1],[1,-1]].map(([a,b])=>[
        center[0]+robotSize/2*(a*direction[0]-b*direction[1]),
        center[1]+robotSize/2*(a*direction[1]+b*direction[0])]);
      const distance=Math.hypot(target[0]-release[0],target[1]-release[1]);
      const facesOpening=geometry.normal[0]*(release[0]-target[0])+geometry.normal[1]*(release[1]-target[1])>0;
      return {wall,robotCenter:center,release,direction,footprint,distance,facesOpening};
    }).sort((a,b)=>a.distance-b.distance);
    // Compare the two corners on the outward, opening-facing side of the hive.
    // Turning a robot at an opposite corner does not move it in front of the
    // opening; those placements approach the closed back of the raised cell.
    const facingCorners=corners.filter(p=>p.facesOpening);
    if(!facingCorners.length)throw Error('No field corners face this opening.');
    return {robotSize,fieldSize,center:target,corners,facingCorners,
      'corner-closest':{...facingCorners[0],key:'corner-closest',title:'Closest corner shot'},
      'corner-farthest':{...facingCorners.at(-1),key:'corner-farthest',title:'Farthest corner shot'}};
  }
  const api={calculate};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;else root.CornerPositionModel=api;
})(typeof window==='undefined'?globalThis:window);
