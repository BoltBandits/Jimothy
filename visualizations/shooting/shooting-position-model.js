/* Limits along the centerline directly in front of the raised red cell.
 * Robot depth is rear-to-release distance; CAD field coordinates are inches.
 */
(function(root){
  'use strict';
  const E=typeof module!=='undefined'&&module.exports?require('./hive-entry-model.js'):root.HiveEntryModel;
  function calculate(geometry,parameters,robotDepth=18){
    if(!(Number.isFinite(robotDepth)&&robotDepth>0))throw Error('Robot depth must be positive.');
    const farthest=E.create(geometry,robotDepth,parameters);
    if(!(farthest.bestEntry().margin>0))throw Error('No shooting interval fits this robot depth.');
    // Rear at the inside audience wall is the farthest allowed placement.
    // Move toward the hive until even the best full-ball entry clips its rim.
    let clear=robotDepth,blocked=farthest.center[1]-.001;
    for(let i=0;i<40;i++){
      const mid=(clear+blocked)/2;
      if(E.create(geometry,mid,parameters).bestEntry().margin>0)clear=mid;else blocked=mid;
    }
    const minimumDistance=farthest.center[1]-(clear+blocked)/2;
    // At the exact limit the two speed boundaries coalesce. Show the nearest
    // tenth-inch distance on the clear side so both curves remain meaningful.
    const closestDistance=Math.ceil((minimumDistance+1e-8)*10)/10;
    return {
      robotDepth,assumedRobotDepth:true,wallY:0,center:[...farthest.center],
      minimumDistance,
      closest:{key:'closest',title:'Closest head-on shot',distance:closestDistance,releaseY:farthest.center[1]-closestDistance},
      farthest:{key:'farthest',title:'Farthest head-on shot',distance:farthest.distance,releaseY:robotDepth}
    };
  }
  const api={calculate};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;else root.ShootingPositionModel=api;
})(typeof window==='undefined'?globalThis:window);
