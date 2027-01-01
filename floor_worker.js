'use strict';

// One writer per Pi. Only scan-time poses and LiDAR enter this process.
// Odometry coordinates let SLAM corrections move all live cells together.
const {createMapDisplay,projectScan}=require('./web/map.js');
const {createMotionTracker}=require('./motion_tracker.js');
function makeFloor(layout) {
  const tracker=createMotionTracker();
  const view=createMapDisplay({trackCells:true,scanWorker:true});
  let lastId=null, ticket=null;
  return packet=>{
    const {mapping, lidar, clock_ms}=packet;
    const stampMs=lidar.stamp*1000;
    if (mapping.reset.ticket !== ticket) {
      ticket=mapping.reset.ticket;
      lastId=null;
      view.reset();
    }
    if (!(lidar.id>0 && lidar.id>lastId && clock_ms-stampMs>=0 && clock_ms-stampMs<=250 &&
          mapping.pose_stamp_ms===Math.round(stampMs) && mapping.odom_stamp_ms===mapping.pose_stamp_ms &&
          mapping.wheels_online && !mapping.reset.pending && mapping.odom_pose?.every(Number.isFinite))) return null;
    lastId=lidar.id;
    const {scan,polar}=projectScan(packet, layout, null);
    // Filter unreliable samples only for classification. Keep the complete
    // projected scan for marking, occlusion and the independent live guards.
    const good=new Set();
    for(const [a,r,q] of lidar.points)if(Number.isFinite(q) && q>0 &&
        Number.isFinite(a) && Number.isFinite(r) && r>=.12 && r<=12) good.add(a);
    const motion=tracker.update({ticket,id:lidar.id,stamp:lidar.stamp,
      pose:mapping.odom_pose,points:scan.filter((_,i)=>good.has(polar[i][0]))});
    // The bridge interpolates at the exact revolution midpoint, then rounds
    // its metadata to milliseconds. Restore the fraction for scanPose.
    view.update({...packet,mapping:{...mapping,pose:mapping.odom_pose,
      pose_stamp_ms:stampMs,odom_stamp_ms:stampMs}}, scan, layout.lidar, clock_ms, 0, motion.tracks);
    const points=[];
    view.draw(clock_ms,()=>{},(x,y)=>points.push([Math.round(x*1000)/1000,Math.round(y*1000)/1000]));
    return {ticket,scanId:lidar.id,stampMs:Math.round(stampMs),points,motion};
  };
}
module.exports={makeFloor};
if (require.main===module) {
  const observe=makeFloor(require('./geometry.json'));
  const input=require('node:readline').createInterface({input:process.stdin,terminal:false});
  input.on('line',line=>process.stdout.write(JSON.stringify(observe(JSON.parse(line)))+'\n'));
}
