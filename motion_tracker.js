'use strict';

// Runs once per scan in the independent floor process. Only measured points
// contribute to background or track updates. A prediction is never a ray.
const range=3.5, pitch=.08, gap=.32, maxObjects=32;
const distance=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
const round=x=>Math.round(x*1000)/1000;

function clusters(scan) {
  // Spatial buckets bound neighbour searches for close, densely sampled feet.
  const buckets=new Map(), code=(i,j)=>i*1024+j;
  for (const p of scan) {
    const k=code(Math.floor(p.bx/pitch),Math.floor(p.by/pitch));
    if (!buckets.has(k)) buckets.set(k,[]);
    buckets.get(k).push(p);
  }
  const groups=[];
  for (const seed of scan) {
    if (seed.used) continue;
    seed.used=true;
    const group=[seed];
    for (const p of group) {
      const i=Math.floor(p.bx/pitch),j=Math.floor(p.by/pitch);
      for(let a=i-1;a<=i+1;a++) for(let b=j-1;b<=j+1;b++) {
        const bucket=buckets.get(code(a,b));
        if (!bucket) continue;
        for (const q of bucket) {
          if (q.used || (q.x-p.x)**2+(q.y-p.y)**2>pitch*pitch) continue;
          q.used=true;group.push(q);
        }
      }
    }
    if (group.length<3) continue;
    let x=0,y=0;
    for (const q of group) {x+=q.x;y+=q.y;}
    const g={x:x/group.length,y:y/group.length};
    let radius=0;
    for (const q of group) radius=Math.max(radius,distance(q,g));
    if (radius<.006 || radius>.33) continue;
    groups.push({...g,radius,count:group.length,near:Math.hypot(seed.bx,seed.by)});
  }
  return groups.sort((a,b)=>a.near-b.near).slice(0,maxObjects);
}

function observe(t,g,stamp) {
  const line=t.line;
  line.push({x:g.x,y:g.y,stamp});
  while (line.length>7 || stamp-line[0].stamp>.68) line.shift();
  const n=line.length, dt=stamp-line[0].stamp;
  let mx=0,my=0,mt=0,total=0;
  for(let i=0;i<n;i++){
    const p=line[i];
    mx+=p.x/n; my+=p.y/n; mt+=(p.stamp-stamp)/n;
    if(i) total+=distance(p,line[i-1]);
  }
  let xx=0,xy=0,tt=0;
  for(const p of line){
    const u=p.stamp-stamp-mt;
    xx+=u*(p.x-mx);xy+=u*(p.y-my);tt+=u*u;
  }
  const vx=tt>1e-6?xx/tt:0,vy=tt>1e-6?xy/tt:0;
  const speed=Math.hypot(vx,vy),travel=distance(g,line[0]);
  let err=0;
  for(const p of line){
    const u=p.stamp-stamp-mt;
    err+=(p.x-mx-u*vx)**2+(p.y-my-u*vy)**2;
  }
  const spread=Math.sqrt(err/n);
  // Require coherent displacement, not just a shifting wall edge or a
  // single noisy cluster. Drop the moving label promptly on a stop.
  const stopped=n>=3 && distance(g,line[n-3])<.035;
  const moving=n>=4 && dt>=.20 && !stopped && speed<=2.8 &&
    speed>=(t.moving ? .21 : .29) && travel>=(t.moving ? .09 : .17) &&
    travel>=total*.7 && spread<=.065;
  Object.assign(t,{x:g.x,y:g.y,vx,vy,speed,stamp,moving,radius:g.radius,
    count:g.count,spread,hits:t.hits+1});
}

function createMotionTracker() {
  let previous=null, bank=[], nextId=1;
  const background=new Map(), history=[];
  function reset() {previous=null;bank=[];background.clear();history.length=0;}
  function update({id,stamp,ticket,pose,points}) {
    const empty={tracks:[],ready:false};
    if (!Number.isSafeInteger(id) || id<=0 || !Number.isSafeInteger(ticket) ||
        !Number.isFinite(stamp) || !Array.isArray(pose) || pose.length!==3 ||
        !pose.every(Number.isFinite) || !Array.isArray(points) || points.length>4096) {
      reset(); return empty;
    }
    if(previous && previous.ticket===ticket){
      const dt=stamp-previous.stamp;
      if(id<=previous.id || dt<=0) return empty;
      const [x,y,h]=previous.pose,dh=pose[2]-h;
      if(dt>gap || Math.hypot(pose[0]-x,pose[1]-y)>.02+dt ||
         Math.abs(Math.atan2(Math.sin(dh),Math.cos(dh)))>.04+4*dt) reset();
    } else if(previous) reset();
    const lastSweep=previous?.stamp;
    previous={id,stamp,ticket,pose:pose.slice()};
    const [x,y,h]=pose,c=Math.cos(h),s=Math.sin(h);
    const scan=[],cells=new Set();
    // Count independent sweeps near each location. Exclude the newest
    // interval so slow pedestrians do not become their own background.
    const key=(i,j)=>i*1048576+j;
    while(history.length && (stamp-history[0].stamp>3 || history.length>=64)){
      const frame=history.shift();
      if(frame.included)for(const k of frame.cells){
        const v=background.get(k)-1;
        if(v)background.set(k,v);else background.delete(k);
      }
    }
    let frames=0;
    for(const frame of history){
      if(stamp-frame.stamp<.7) break;
      if(!frame.included){
        for(const k of frame.cells)background.set(k,(background.get(k)||0)+1);
        frame.included=true;
      }
      frames++;
    }
    const ready=frames>=4;
    for(const xy of points){
      if(!Array.isArray(xy))continue;
      const [bx,by]=xy;
      if(!Number.isFinite(bx)||!Number.isFinite(by)||bx*bx+by*by>range*range)continue;
      const px=x+bx*c-by*s,py=y+bx*s+by*c;
      const i=Math.round(px/pitch),j=Math.round(py/pitch),k=key(i,j);
      if(ready && (background.get(k)||0)<.35*frames)scan.push({x:px,y:py,bx,by});
      // Dilate each per-scan footprint by a cell to tolerate registration noise.
      for(let a=i-1;a<=i+1;a++)for(let b=j-1;b<=j+1;b++)cells.add(key(a,b));
    }
    history.push({stamp,cells});
    if(!ready)return empty;
    const groups=clusters(scan);
    // A single stray return cannot seed a track across a missed sweep.
    bank=bank.filter(t=>stamp-t.stamp<=gap && (t.hits>1 || t.stamp===lastSweep));
    const pairs=[];
    for(const t of bank){
      const dt=stamp-t.stamp;
      for(const g of groups){
        if(distance(t,g)>.065+2.8*dt)continue;
        const error=Math.hypot(g.x-t.x-t.vx*dt,g.y-t.y-t.vy*dt);
        if(t.hits>=3 && error>.10+dt*.9)continue;
        pairs.push({t,g,score:error+.15*Math.abs(t.radius-g.radius)});
      }
    }
    // One-to-one assignment with a short, bounded coast through occlusion.
    const used=new Set();
    for(const {g,t} of pairs.sort((a,b)=>a.score-b.score)){
      if(used.has(g)||t.stamp===stamp)continue;
      observe(t,g,stamp);used.add(g);
    }
    for(const g of groups)if(!used.has(g)){
      const t={id:nextId++,hits:0,line:[]};observe(t,g,stamp);bank.push(t);
    }
    bank.sort((a,b)=>b.stamp-a.stamp || b.hits-a.hits);
    bank.length=Math.min(maxObjects,bank.length);
    const tracks=[];
    for(const t of bank){
      const age=stamp-t.stamp;
      if(!t.moving || age>.23)continue;
      tracks.push({id:t.id,x:round(t.x+age*t.vx),y:round(t.y+age*t.vy),
        vx:round(t.vx),vy:round(t.vy),speed:round(t.speed),radius:round(t.radius),
        hits:t.hits,age:round(age),predicted:age>0,spread:round(t.spread)});
    }
    tracks.sort((a,b)=>a.age-b.age||Math.hypot(a.x-x,a.y-y)-Math.hypot(b.x-x,b.y-y));
    return {ready,tracks:tracks.slice(0,8)};
  }
  return {update,reset};
}
module.exports={createMotionTracker};
