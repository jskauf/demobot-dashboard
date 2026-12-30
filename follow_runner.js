'use strict';
// This worker is a pure decision function over private, timestamped snapshots.
// The supervisor owns drive authorization and independently expires all outputs.
const {inflateSync,deflateSync}=require('node:zlib');
const {createPersonFollower,createWaypointPlanner,getPeopleMap,gridFromPixels,ankleClusters,projectScan}=require('./web/map.js');
const {trackingRange,createRangeSmoother}=require('./web/uwb.js');
const reds=Uint8Array.from({length:256},(_,a)=>a>100?18:Math.round(177-1.37*a));
const torsoHint=Symbol('same-frame torso');

// One runner process per Follow session. Only this closure retains appearance
// samples. Neither the public camera packet nor the planner needs descriptors.
function createAppearanceLock(enrollmentScan) {
  const seeds=[];
  // Pin a corroborated candidate independently of the current streak.
  // A different person who steps into the same box must not overwrite it.
  let anchor=null, acquisition=null;
  // Initial OSNet cosine thresholds. Keep full precision for comparisons
  // and report only rounded scores for later calibration on this camera.
  const strong=.70, contradiction=.50, margin=.12;
  let owner=null, previous=null, challenge=false, lastGood=0, status='geometry';
  let identityScore=null, identityMargin=null, identityIssue=null;
  // Mirror the detector's minimum crop dimensions on the 640 x 360 input.
  const cropWidth=p=>Math.round(640*p.b[2])-Math.round(640*p.b[0]);
  const smallCrop=p=>cropWidth(p)<12 || Math.round(360*p.b[3])-Math.round(360*p.b[1])<24;
  function decode(s) {
    if(typeof s!=='string' || s.length!==684) return null;
    const bytes=Buffer.from(s,'base64');
    if(bytes.length!==512 || bytes.toString('base64')!==s) return null;
    const values=new Int8Array(bytes.buffer,bytes.byteOffset,bytes.length);
    let sum=0;
    for(const x of values) sum+=x*x;
    if(!sum) return null;
    const norm=Math.sqrt(sum);
    return Float32Array.from(values,x=>x/norm);
  }
  function cosine(a,b) {
    let s=0;
    for(let i=0;i<a.length;i++) s+=a[i]*b[i];
    return s;
  }
  function interrupt(reason='waiting') {
    status=reason;
    identityScore=identityMargin=identityIssue=null;
    previous=null;
    if(owner===null) { seeds.length=0; acquisition=null; }
    else if(reason!=='empty') challenge=true;
  }
  function reject(reason) {
    previous=null;
    challenge=true;
    status=reason;
    return {chosen:null};
  }
  function decide({seen,chosen,prior,continuation,reid,stamp,range,projectable,consistent}) {
    identityScore=identityMargin=identityIssue=null;
    // The 640-wide detector can return a sliver of background at the
    // border which is too narrow for a 12 px appearance crop. Only exclude
    // a detached, weak, short fragment beside a real full candidate. Keep
    // indices aligned and keep all overlapping, tall or credible rivals.
    if(chosen && seen.length>1 && Array.isArray(reid) && reid.length===seen.length) {
      const keep=seen.map((p,i)=>({p,v:reid[i]})).filter(({p,v})=>{
        if(p===chosen || v!==null || p.b[4]>=.60 || cropWidth(p)>=12 ||
           p.h>=.35*chosen.h || (p.b[0]!==0 && p.b[2]!==1)) return true;
        const gap=Math.max(p.b[0],chosen.b[0])-Math.min(p.b[2],chosen.b[2]);
        return gap<=.10;
      });
      seen=keep.map(row=>row.p);
      reid=keep.map(row=>row.v);
    }
    const multi=seen.length>1;
    const vectors=Array.isArray(reid) && reid.length===seen.length ? reid.map(decode) : [];
    if(owner===null) {
      // Geometric association can warm up in parallel. It never reaches
      // the motion controller until three exposures confirm one wearer.
      const v=vectors[0];
      if(!continuation || stamp<=lastGood || stamp-lastGood>380 ||
         acquisition?.epoch!==range.epoch || acquisition?.link!==range.link)
        seeds.length=0;
      const issue=multi ? 'ambiguous' : !v ? 'no descriptor' :
        !chosen || !projectable(chosen) || chosen.h<.22 || chosen.w<.05 ||
        chosen.b[4]<.65 || chosen.b[0]<=.01 || chosen.b[2]>=.99 ? 'geometry' :
        [seeds,anchor].some(group=>group?.some(a=>cosine(a,v)<strong)) ? 'mismatch' : null;
      if(issue) {
        interrupt(issue);
        return {chosen:null};
      }
      // The tag supplies no bearing. Check independent physical evidence
      // before storing an appearance sample for the wearer.
      const scan=enrollmentScan?.(chosen.b,stamp,range);
      if (enrollmentScan && !scan) {
        interrupt('range mismatch');
        return {chosen:null};
      }
      const first=seeds.length ? acquisition.first : scan;
      if (seeds.length<3) seeds.push(v);
      acquisition={epoch:range.epoch,link:range.link,first};
      lastGood=stamp;
      if(seeds.length===2 && !anchor) anchor=seeds.slice();
      if(seeds.length===3 && (!first || (scan.id!==first.id && scan.stamp>first.stamp))) {
        owner=prior.id;
        anchor=acquisition=null;
      }
      status=owner===null?'enrolling':'enrolled';
      return {chosen};
    }
    // Freeze the original samples for the entire session. A likely match
    // in a crowd must never become a new template for future comparisons.
    if(prior?.id!==owner) return reject('ambiguous');
    const needsProof=challenge || multi || !chosen || stamp-prior.stamp>=380 || stamp-lastGood>=380;
    if(!vectors.length || vectors.some(v=>!v)) {
      previous=null;
      // A partial reply does not reveal why inference was incomplete.
      // Keep counts distinct from detections below the crop threshold.
      const scored=vectors.filter(Boolean).length;
      identityIssue=seen.some((p,i)=>!vectors[i] && smallCrop(p)) ? 'small crop' :
        scored ? scored+' of '+seen.length+' people scored' : 'appearance unavailable';
      if(needsProof || status==='empty') return reject('no descriptor');
      status='no descriptor';
      return {chosen};
    }
    const ranked=seen.map((p,i)=>{
      const v=vectors[i];
      // Median requires corroboration by two enrollment views.
      return {p,v,score:seeds.map(a=>cosine(a,v)).sort((a,b)=>a-b)[1]};
    }).sort((a,b)=>b.score-a.score);
    const {p,v,score}=ranked[0];
    identityScore=+score.toFixed(3);
    if(multi) identityMargin=+(score-ranked[1].score).toFixed(3);
    if(score<contradiction) return reject('mismatch');
    if(!needsProof && score<strong && status!=='empty') {
      previous=null;
      status='geometry';
      return {chosen};
    }
    if(!projectable(p) || score<strong || (multi && score-ranked[1].score<margin))
      return reject('ambiguous');
    // Mixed crops are poor identity evidence even with a high similarity.
    if(seen.some(q=>q!==p && Math.min(q.b[2],p.b[2])-Math.max(q.b[0],p.b[0])>
        .15*Math.min(q.w,p.w))) return reject('ambiguous');
    // The winning person must stay consistent across consecutive frames.
    // A separate bystander can enter or leave without changing that proof.
    const count=previous && stamp>previous.p.stamp &&
      stamp-previous.p.stamp<=380 && previous.epoch===range.epoch && previous.link===range.link &&
      consistent(previous.p,p) && cosine(previous.v,v)>=strong ? previous.count+1 : 1;
    previous={p,v,count,epoch:range.epoch,link:range.link};
    if(needsProof && count<3) {
      challenge=true;
      status='checking';
      return {chosen:null};
    }
    challenge=false;
    lastGood=stamp;
    status='matched';
    // Keep all enrollment, crop scoring, association and rival checks on
    // the original box. Only a verified wearer gets a steering refinement.
    if(count>=3 && !multi && Number.isFinite(p.b[torsoHint])) p.b.torsoX=p.b[torsoHint];
    return {chosen:p,verified:count>=3};
  }
  // A provisional match can ONLY accumulate stationary, geometric evidence.
  // Never return a vector or a pending match from an earlier exposure.
  function checking(stamp) {
    if (status!=='checking' || !challenge || previous?.p.stamp!==stamp) return null;
    return {box:previous.p.b, number:previous.count};
  }
  const acquisitionReason=()=>({
    'range mismatch':'Stand alone with the tag and both legs in view',
    'no descriptor':'Waiting for appearance data',
    mismatch:'Appearance changed · show original wearer or restart Follow',
    ambiguous:'Show only the tag wearer',
    enrolling:'Confirming tag wearer',
    geometry:'Waiting for a clear view of the wearer'
  })[status];
  return {decide,interrupt,checking,ready:()=>owner!==null,acquisitionReason,
    diagnostics:()=>({identity:status,identityScore,identityMargin,identityIssue})};
}

function unpackGrid(grid) {
  const {width:w,height:h,resolution:r,origin,cells}=grid;
  if(![w,h].every(n=>Number.isInteger(n)&&n>0&&n<=4096) || w*h>12_582_912 ||
      !Number.isFinite(r)||r<.01||r>.20||
      !Array.isArray(origin)||origin.length!==3||!origin.every(Number.isFinite)) throw Error('Bad grid');
  if(grid.stride!==undefined && (!Number.isInteger(grid.stride)||grid.stride<1||grid.stride>7||
     !Array.isArray(grid.source_size)||grid.source_size.length!==2||
     !grid.source_size.every(n=>Number.isInteger(n)&&n>0&&n<=4096)||
     grid.source_size[0]*grid.source_size[1]>12_582_912||
     grid.stride!==Math.ceil(Math.max(...grid.source_size)/640))) throw Error('Invalid map stride');
  if (grid.prepared!==undefined) {
    // The independent cache worker runs the same native-pixel checks.
    // Only unpack its small typed arrays here. Rebuild nothing on this tick.
    const stride=grid.stride,width=Math.floor(w/stride),height=Math.floor(h/stride);
    const n=width*height,hasSingle=r===.01 && stride>1, size=n*(hasSingle?4:3);
    if (!Number.isSafeInteger(n) || n<=0 || n>640*640 || cells!==undefined ||
        grid.prepared.id!==grid.id || grid.prepared.offset?.[0]!==grid.crop_offset[0] ||
        grid.prepared.offset?.[1]!==grid.crop_offset[1]) throw Error('Invalid prepared grid');
    const packed=inflateSync(Buffer.from(grid.prepared.bytes,'base64'),{maxOutputLength:size});
    if (packed.length!==size) throw Error('Incomplete prepared grid');
    const view=new Uint8Array(packed);
    return {id:grid.id,width,height,step:r*stride,origin,detail:r===.01 && stride<=4?stride:1,
      unknown:new Uint16Array(view.buffer,0,n),free:view.subarray(2*n,3*n),
      single:hasSingle?view.subarray(3*n):null};
  }
  const raw=inflateSync(Buffer.from(cells,'base64'),{maxOutputLength:w*h});
  if(raw.length!==w*h) throw Error('Incomplete grid');
  // Match dashboard.map_image red channel, including unknown cells and row order.
  const pixels=new Uint8Array(raw.length);
  for(let y=0;y<h;y++)for(let x=0;x<w;x++) {
    pixels[(h-1-y)*w+x]=reds[raw[y*w+x]];
  }
  return gridFromPixels(pixels,w,h,grid,1,grid.stride);
}

function prepareWindow(grid) {
  if (!grid.stride || grid.prepared || !grid.crop_offset) throw Error('Expected native window');
  const g=unpackGrid(grid);
  const bytes=Buffer.concat([Buffer.from(g.unknown.buffer),g.free,...(g.single?[g.single]:[])]);
  return {id:grid.id,offset:grid.crop_offset,bytes:deflateSync(bytes,{level:1}).toString('base64')};
}

// Enrollment only. The standing wearer's legs must form one plausible
// pair at the camera bearing. Find the pair before consulting the tag so
// that two competing depths cannot be resolved just by picking the tag.
function corroborateWearer(data,layout,box,stamp,range) {
  const scan=data?.lidar, at=scan?.stamp*1000;
  if (!scan?.id || !(Math.abs(at-stamp)<=160 && data.clock_ms-at>=0 &&
      data.clock_ms-at<200 && range.age<250) || !layout?.lidar ||
      data.drive?.rpm?.length!==2 || !data.drive.rpm.every(n=>n===0)) return null;
  const [left,,right]=box, center=(left+right)/2;
  const points=scan.points.filter(([a,r,q])=>Number.isFinite(a) && Number.isFinite(r) &&
    Number.isFinite(q) && q>0);
  const legs=ankleClusters(projectScan({...data,lidar:{...scan,points}},layout,data.mapping.pose).scan)
    .filter(c=>c.u/1280>=left-.015 && c.u/1280<=right+.015);
  if (legs.length!==2) return null;
  const [a,b]=legs, width=Math.hypot(a.x-b.x,a.y-b.y);
  if (width<.10 || width>.65 || Math.abs(a.range-b.range)>.28 ||
      Math.abs((a.u+b.u)/2560-center)>.30*(right-left)) return null;
  const depth=Math.hypot((a.x+b.x)/2,(a.y+b.y)/2);
  // Allow for the front surface of a shin, a waist-mounted tag and
  // ordinary standing offsets. A stale average cannot override a mismatch.
  if (![range.latest,range.meters].every(n=>Number.isFinite(n) && Math.abs(n-depth)<=.28)) return null;
  return {id:scan.id,stamp:at};
}

function makeRunner({supervised=false}={}) {
  let pendingDispatch=null;
  let occupancyKey;
  let lastPlan=null, proof=null, region=null;
  const smoothRange=createRangeSmoother();
  let gridId=null, started=false, current=null, fastUntil=0, epoch=null, pause=null, gate=0;
  let wall=0, tick=0, lastVision='Waiting for camera', lastT=-Infinity, ticket=null;
  let enrollmentLayout;
  const enrollmentScan=(box,stamp,range)=>corroborateWearer(feed.history.at(-1),enrollmentLayout,box,stamp,range);
  const feed={history:[],authoritative:true,camera:null,last:null,lastFrame:null,
    appearance:createAppearanceLock(supervised ? enrollmentScan : null)};
  const planner=createWaypointPlanner(), readRange=()=>current;
  const follower=createPersonFollower({allowSearch:supervised,requireCoverage:supervised,now:()=>tick,wallClock:()=>wall,readRange,requestPlan:q=>{
    if(q.mapId!==gridId)throw Error('Map changed');
    const reply=planner.plan(q);
    lastPlan={query:q,grant:reply.followStep};
    follower.acceptPlan({...reply,generation:q.generation,mapId:q.mapId});
  }});
  // Bind the existing projection to Pi time. There is no HTTP sensor fallback.
  global.routePacketAge=stamp=>wall-stamp;
  global.window={savedMaps:{navigationBlocked:false},botboxUwb:{read:readRange},
    personFollow:{active:()=>true,fastTurn:()=>tick<fastUntil}};
  const wait=reason=>({active:true,reason,v:0,w:0,remaining:0,vision:lastVision,gridId});
  return async function step(p) {
    if (p.recheck) {
      // Pure geometry check. Never consume a second image, issue another
      // command, advance the stall clock, or extend the original deadline.
      const existing=proof;
      proof=null;
      if(!existing || existing.seq!==p.seq || existing.ticket!==p.ticket ||
         p.previous!==gridId || !(p.grid?.id>gridId)) return {active:true,approved:false};
      const {query,grant}=existing;
      const checker=createWaypointPlanner();
      checker.prepare(unpackGrid(p.grid),true);
      const next=checker.plan({...query,mapId:p.grid.id}).followStep;
      const a=grant.detour,b=next?.detour;
      const sameLane=(!a && !b) || (a && b && a.side===b.side && a.aim===b.aim &&
        Math.hypot(a.point[0]-b.point[0],a.point[1]-b.point[1])<.001);
      const sameTrail=(!grant.trailGoal && !next?.trailGoal) ||
        (grant.trailGoal && next?.trailGoal && grant.trailGoal.every((x,i)=>x===next.trailGoal[i]));
      const approved=!!next && !!sameLane && !!sameTrail && next.kind===grant.kind && next.aim===grant.aim &&
        next.limited===grant.limited && next.d===grant.d && next.shortCurve===grant.shortCurve;
      return {active:true,approved,gridId:p.grid.id};
    }
    proof=null;
    const d=p.sensors, m=d.mapping;
    tick=p.mono; wall=d.clock_ms;
    if(!Number.isFinite(tick)||tick<=lastT||!Number.isFinite(wall))throw Error('Invalid clock');
    lastT=tick;
    if(pendingDispatch) {
      const prev=pendingDispatch, a=p.dispatch;
      pendingDispatch=null;
      if(p.generation!==prev.generation) follower.dispatch(0,0,tick,tick);
      else {
        if(!a || a.seq!==prev.seq || !(a.seq<p.seq) ||
           !Number.isSafeInteger(a.at) || a.at<prev.start || a.at>tick ||
           !Number.isSafeInteger(a.until) ||
           !((a.v===0 && a.w===0) || (a.v===prev.v && a.w===prev.w && a.until<=prev.until)))
          throw Error('Invalid Follow dispatch receipt');
        const brakeReason=a.hold==='grid' ? 'Search stopped · map changed' :
          a.hold==='expired' ? 'Search stopped · command expired' : null;
        follower.dispatch(a.v,a.w,a.at,a.until,brakeReason);
        if(Math.abs(a.w)>.5 && a.until>tick) fastUntil=a.at+850;
      }
    }
    if(!m?.pose||!m.reset||m.reset.pending||!m.wheels_online||!m.id||
       (started&&ticket!==m.reset.ticket))throw Error('Position lost');
    if(p.grid) {
      if(p.grid.id!==m.id)throw Error('Map mismatch');
      planner.prepare(unpackGrid(p.grid),true);
      region=p.grid.crop_center ? {center:p.grid.crop_center,radius:p.grid.crop_radius,
        offset:p.grid.crop_offset.map(x=>x/p.grid.stride)} : null;
      gridId=m.id;
    }
    if(gridId===null)return wait('Waiting for occupancy map');
    if(region && !(Math.hypot(m.pose[0]-region.center[0],m.pose[1]-region.center[1])<=region.radius))
      throw Error('Local map needs refresh');
    if(!started) {
      ticket=m.reset.ticket;
      follower.start(d,p.layout,gridId);
      started=true;
    } else follower.update(d,p.layout,gridId);
    if(!follower.status().active) return {active:false,reason:follower.status().reason};
    const radio=p.radio;
    current=smoothRange(trackingRange(radio.rows,radio,Math.min(tick,radio.now),tick,p.spacing,p.height),tick);
    if(epoch!==null && epoch!==radio.epoch) {
      feed.appearance.interrupt();
      follower.miss();
    }
    epoch=radio.epoch;
    if(p.generation!==pause) {
      pause=p.generation; gate=p.after;
      feed.camera=feed.pending=feed.last=feed.lastFrame=null; feed.history.length=0;
      feed.appearance.interrupt();
      follower.miss();
    }
    enrollmentLayout=p.layout;
    feed.history.push(d);
    // Keep the original 700 ms of pose history when decisions outpace the camera.
    while(feed.history.length>28 || wall-feed.history[0].clock_ms>=700)feed.history.shift();
    if(!p.enabled) {
      occupancyKey=null;
      follower.miss();
      if(!follower.command())return {active:false,reason:follower.status().reason};
      return wait(p.reason || 'Waiting for supervision');
    }
    const c=p.camera;
    if(c && Array.isArray(c.boxes) && c.stamp>gate && c.stamp<=wall+10 && c.frame>(feed.lastFrame||0)) {
      const boxes=c.boxes.map(box=>box.slice());
      if(boxes.length===1 && Number.isFinite(c.torsoX)) {
        const box=boxes[0], [left,top,right,bottom]=box;
        const center=(left+right)/2;
        // Ignore implausible associations. Bound the refinement below the
        // steering onset deadband so a lost hint alone can't start a pivot
        // on a centered box. No joint or offset survives onto a new frame.
        if(Math.min(left,top,1-right,1-bottom)<=.02 && c.torsoX>left && c.torsoX<right &&
            Math.abs(c.torsoX-center)<=.30*(right-left)) {
          box[torsoHint]=center+Math.max(-.025,Math.min(.025,c.torsoX-center));
        }
      }
      boxes.poseMs=c.stamp;boxes.legs=[];
      feed.camera={frame:c.frame,boxes,reid:c.reid,periodMs:c.periodMs};
    }
    const result=await getPeopleMap({aborted:false},feed,p.layout,true);
    const {state,points,stamp,oldest,raw,boxCount,detail}=result;
    if(state!=='unchanged') {
      lastVision=detail || state;
      if(state==='unlocalized') throw Error('Localization unavailable');
      // Keep provisional geometry out of both the planner and its ramp.
      // Still run command() every tick to service sensing and stop checks.
      if(!feed.appearance.ready()) follower.miss();
      else if(state==='ambiguous' && result.checking) {
        const {point,number}=result.checking;
        follower.observe([],stamp,oldest,[point],1,number);
      } else if(state==='camera-gap')follower.coast();
      else if(state==='ok'||raw?.length||(state==='missed'&&boxCount===0))
        follower.observe(points,stamp,oldest,raw,boxCount);
      else follower.miss(state==='ambiguous'?'ambiguous':false);
    }
    const output=follower.command(), s=follower.status();
    if(!output||!s.active)return {active:false,reason:s.reason};
    if(!feed.appearance.ready() && s.reason.startsWith('Looking for a person'))
      s.reason=feed.appearance.acquisitionReason() || s.reason;
    let [v,w]=output;
    // Keep measured actuator demand inside both the forward and mixer limits.
    v=Math.min(v,.52-.6*Math.abs(w));
    if(!supervised && Math.abs(w)>.5)fastUntil=tick+850;
    const age=wall-s.stamp;
    // A search needs a healthy empty frame. Only a freshly checked trail
    // grant can translate. The original wearer stamp never gets renewed.
    const searchMotion=s.tracing ? v>=0 && v<=.30 && lastPlan?.grant?.trailGoal : !v;
    // Hold quick looks and trail motion to the original speed. The full
    // turn must have its own matching unrestricted center grant.
    const fastSearch=!v && s.searchLeg===4 && lastPlan?.query.fullSearch &&
      lastPlan.query.mapId===gridId && lastPlan.grant?.kind==='center' &&
      !lastPlan.grant.limited && !lastPlan.grant.shortCurve && lastPlan.grant.aim*w<0;
    const visionLease=s.searching ?
      (supervised && searchMotion && Math.abs(w)<=(fastSearch ? .625 : .24) &&
        c?.boxes?.length===0 && c.frame===feed.lastFrame
        ? s.searchLease : 0) : Math.min(s.deadline-tick,408-age);
    const remaining=Math.floor(Math.min(150,visionLease,380-(current?.age??Infinity),
      430-(wall-m.pose_stamp_ms),(supervised?200:430)-(wall-1000*d.lidar.stamp),430-(wall-m.pose_received_ms)));
    const t=s.target;
    const target=t && age>=0 && age<460 && current && current.age<380 && s.targetValid!==false ?
      {x:t.x,y:t.y,radius:t.radius,age,uncertainty:t.uncertaintyM,estimated:!!s.paused||age>180,
       meters:current.positionMeters??current.estimateMeters??current.meters} : null;
    const expired=!(remaining>12);
    if(v||w) {
      if(expired) follower.dispatch(0,0,tick,tick);
      else if(supervised)
        pendingDispatch={seq:p.seq,generation:p.generation,start:tick,until:tick+remaining,v,w};
    }
    if(!expired && (v||w) && lastPlan?.grant && lastPlan.grant.kind===s.maneuver &&
       lastPlan.query.mapId===gridId && lastPlan.query.directOnly &&
       Math.hypot(lastPlan.query.pose[0]-m.pose[0],lastPlan.query.pose[1]-m.pose[1])<=.35)
      proof={...lastPlan,seq:p.seq,ticket};
    const blocker=region && s.blocker?.cell ? {...s.blocker,
      cell:s.blocker.cell.map((v,i)=>v+region.offset[i])} : s.blocker;
    // The supervisor keeps the last snapshot across faster control ticks.
    // Rechecks never create a second observation or renew its timestamp.
    const key=[p.generation,ticket,m.id,gridId,d.lidar?.id].join('/');
    const occupancy=key===occupancyKey ? undefined : follower.occupancy?.() ?? null;
    occupancyKey=key;
    return {active:true,v:expired?0:v,w:expired?0:w,remaining:expired?0:remaining,gridId,occupancy,
      reason:expired&&(v||w)?'Waiting for a fresh position':s.reason,target,stamp:s.stamp,
      vision:lastVision,...feed.appearance.diagnostics(),frame:feed.lastFrame,ageMs:s.stamp?age:null,radioAge:current?.age,
      maneuver:s.maneuver,bearingError:s.bearingError,steerError:s.steerError,preferStraight:s.preferStraight,
      wearerMps:s.wearerMps,wearerYawRate:s.wearerYawRate,steeringLead:s.steeringLead,
      recoveryCause:s.recoveryCause,refreshing:s.refreshing,searchLeaseMs:s.searchLease,
      cameraAgeMs:c ? wall-c.stamp : null, scanAgeMs:wall-d.lidar.stamp*1000,
      searching:s.searching,tracing:s.tracing,trailProgress:s.trailProgress,
      trailLength:s.trailLength,trailRemaining:s.trailRemaining,trailBudgetMs:s.trailBudgetMs,
      searchLeg:s.searchLeg,searchDegrees:s.searchDegrees,
      trailSize:s.trailSize,detour:s.detour,
      blocker,stepMeters:s.stepMeters,shortCurve:s.shortCurve,
      positionMeters:current?.positionMeters,positionMps:current?.positionMps,
      rangeUncertainty:current?.uncertaintyM,rangeJump:current?.jumpM,approachScale:current?.approachScale,
      near:current?.near,range:current?.estimateMeters??current?.meters,rate:current?.radialMps,
      cameraPeriodMs:feed.camera?.periodMs,rangeRecovered:!!current?.recovered,
      paused:s.paused,blocked:s.motionBlocked||/blocked|waiting for turning|checking path/i.test(s.reason)};
  };
}
module.exports={makeRunner,unpackGrid,prepareWindow};
if(require.main===module) {
  console.info=console.error;
  (async()=>{
    // The Pi supervisor requests the ready handshake and sends receipts.
    // Standalone deterministic replays may supply observations only.
    const step=process.argv.includes('--prepare-grid') ? null : makeRunner({supervised:process.argv.includes('--ready')});
    if (process.argv.includes('--ready')) process.stdout.write('{"ready":true}\n');
    for await(const line of require('node:readline').createInterface({input:process.stdin,terminal:false})) {
      const p=JSON.parse(line);
      if (!step) {
        process.stdout.write(JSON.stringify(prepareWindow(p))+'\n');
        continue;
      }
      const out=await step(p);
      process.stdout.write(JSON.stringify({...out,seq:p.seq})+'\n');
      if(!out.active)break;
    }
  })().catch(e=>{console.error('Follow decision worker',e.message);process.exitCode=1;process.stdin.destroy();});
}
