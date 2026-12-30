'use strict';
const {lidar}=require('./geometry.json');
// Synthetic 1-degree background with independent returns from two shins.
// Occlude the background behind each cluster, including across zero.
module.exports=function standingScan(center,depth) {
  const background=Array.from({length:360},(_,i)=>[i,4,47]);
  if (center==null) return background;
  const a=(602-center*1280)/685, legs=[];
  for(const side of [-1,1]) for(const d of [-.03,-.015,0,.015,.03]) {
    const y=side*.11+d;
    const dx=depth*Math.cos(a)-y*Math.sin(a)-lidar.x;
    const dy=depth*Math.sin(a)+y*Math.cos(a)-lidar.y;
    legs.push([(360-Math.atan2(dy,dx)*180/Math.PI)%360,Math.hypot(dx,dy),47]);
  }
  return background.filter(([i])=>!legs.some(([j])=>Math.abs((i-j+540)%360-180)<1.1)).concat(legs);
};
