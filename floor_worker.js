'use strict';

// One writer per Pi. Only scan-time poses and LiDAR enter this process.
// Odometry coordinates let SLAM corrections move all live cells together.
const {createMapDisplay,projectScan}=require('./web/map.js');
function makeFloor(layout) {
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
    const scan=projectScan(packet, layout, null).scan;
    // The bridge interpolates at the exact revolution midpoint, then rounds
    // its metadata to milliseconds. Restore the fraction for scanPose.
    view.update({...packet,mapping:{...mapping,pose:mapping.odom_pose,
      pose_stamp_ms:stampMs,odom_stamp_ms:stampMs}}, scan, layout.lidar, clock_ms);
    const points=[];
    view.draw(clock_ms,()=>{},(x,y)=>points.push([Math.round(x*1000)/1000,Math.round(y*1000)/1000]));
    return {ticket,scanId:lidar.id,stampMs:Math.round(stampMs),points};
  };
}
module.exports={makeFloor};
if (require.main===module) {
  const observe=makeFloor(require('./geometry.json'));
  const input=require('node:readline').createInterface({input:process.stdin,terminal:false});
  input.on('line',line=>process.stdout.write(JSON.stringify(observe(JSON.parse(line)))+'\n'));
}
