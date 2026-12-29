(() => {
  'use strict';
  // Distances are measured from two antenna centers. The midpoint follows
  // from the parallelogram identity, without needing a left/right assignment.
  function midpoint(a,b,spacing) {
    if (![a,b,spacing].every(Number.isFinite) || Math.min(a,b)<0 || spacing<0) return null;
    const squared=(a*a+b*b)/2-(spacing/2)**2;
    return squared>=0 ? Math.sqrt(squared) : null;
  }

  // Shared speed envelope for the radio fit and the displayed position.
  const radialLimit=2; // meters per second
  const predictionLimit=.15; // seconds
  const followRows=2*40*1.2; // both receivers, 40 Hz, one second plus delivery margin
  const bound=(n,limit)=>Math.max(-limit,Math.min(limit,n));

  // Average the last second of actual readings. No agreement threshold,
  // matched block requirement, or warm-up. Never consume chart replay data.
  function trackingRange(samples, packet, sent, now, spacing, height=80) {
    const elapsed=now-sent;
    if (!Array.isArray(packet?.online) || !Number.isFinite(elapsed) || elapsed<0 ||
        !Number.isFinite(height) || height<0 || !Number.isFinite(packet.now)) return null;
    // Arrival order of the two USB ports is arbitrary. Both the dot and the
    // control estimate see one deterministic set of samples per radio round.
    const ordered=samples.filter(([t,id,b])=>Number.isFinite(t) && t<=packet.now &&
      packet.now-t<1850 && Number.isInteger(b) && Number.isInteger(id))
      .sort((a,b)=>b[0]-a[0] || b[2]-a[2] || a[1]-b[1]);
    if (!ordered.length) return null;
    const valid=cm=>Number.isFinite(cm) && cm>=0 && cm<65535;
    const rounds=new Map();
    let sum=0, count=0;
    for (const [t,id,block,cm] of ordered) {
      if (block>ordered[0][2] || ordered[0][0]-t>=1000) break;
      if (!valid(cm) || !packet.online.includes(id) || t<(packet.link_since?.[id]??-Infinity)) continue;
      const round=rounds.get(block) || {t,block,values:new Map()};
      if (round.values.has(id)) continue;
      round.values.set(id,cm);
      rounds.set(block,round);
      sum+=cm; count++;
    }
    const data=[...rounds.values()], last=data[0];
    if (!last) return null;
    const age=elapsed+packet.now-last.t;
    if (!Number.isFinite(age) || age<0 || age>=850) return null;
    const floor=cm=>Math.sqrt(Math.max(0,cm*cm-height*height))/100;
    const avg=sum/count;
    // Preserve recent proximity evidence even if its USB port goes away,
    // a block counter resets, or the other antenna reports first.
    let near=Infinity, lowCount=0, lowAt=null;
    for (const [t,,,cm] of ordered) {
      if (last.t-t>=380) break;
      if (valid(cm)) near=Math.min(near,cm);
      if (valid(cm) && floor(cm)<.95) { lowAt=t; lowCount++; }
    }
    for (const round of data) {
      const values=[...round.values.values()];
      round.r=floor(values.reduce((a,b)=>a+b,0)/values.length);
      round.spread=(Math.max(...values)-Math.min(...values))/200;
      round.dt=(last.t-round.t)/1000;
    }
    // Fit a robust line to only past round averages. A single new report
    // is enough to start. The chart retains the plain one-second mean.
    const median=a=>{
      a.sort((x,y)=>x-y);
      return (a[(a.length-1)>>1]+a[a.length>>1])/2;
    };
    const slopes=[];
    for (const a of data) for (const b of data) {
      if (b.dt-a.dt>=.12) slopes.push((a.r-b.r)/(b.dt-a.dt));
    }
    const radialMps=slopes.length>=3 ? bound(median(slopes),radialLimit) : 0;
    const origin=median(data.map(q=>q.r+q.dt*radialMps));
    const estimateMeters=Math.max(0,origin+radialMps*Math.min(age/1000,predictionLimit));
    const uncertaintyM=median(data.map(q=>Math.abs(q.r+q.dt*radialMps-origin)+q.spread));
    const link=packet.link_generation??packet.online.slice().sort().join(',');
    const transition=Math.max(-Infinity,...Object.values(packet.link_since || {}));
    // Keep the raw minimum intact. A separate recovery signal requires a
    // single marginal low, followed by independent, tightly paired rounds
    // from both live receivers. A repeated low or reconnect cancels it.
    let recovered=false;
    if (lowCount===1 && age<=55 && lowAt>=transition && last.t-lowAt>=100 &&
        floor(near)>=.95-spacing/100 && packet.online.length===2) {
      const roundsAfter=new Map();
      let clear=true;
      for (const [t,id,b,cm] of ordered) {
        if (t<=lowAt) break;
        if (!packet.online.includes(id) || !valid(cm) || floor(cm)<.95+spacing/200) {
          clear=false; break;
        }
        const pair=roundsAfter.get(b) || new Map();
        if (!pair.has(id)) pair.set(id,[t,cm]);
        roundsAfter.set(b,pair);
      }
      let count=0, newest, prev;
      for (const [b,pair] of roundsAfter) {
        if (pair.size===1 && b===last.block) continue;
        if (pair.size!==2) break;
        const [[a,x],[c,y]]=[...pair.values()];
        const time=Math.max(a,c);
        if (Math.abs(a-c)>20 || Math.abs(x-y)>spacing+2 ||
            (prev && (prev.block!==b+1 || prev.time<=time || prev.time-time>55))) break;
        newest??=time;
        prev={time,block:b};
        if (++count>=4 && newest-time>=70) {
          recovered=clear && last.t-newest<=35;
          break;
        }
      }
    }
    return {meters:floor(avg), slant:avg/100, height, latest:last.r, near:floor(near), age,
            lowAt, recovered,
            estimateMeters, radialMps, uncertaintyM, spreadM:last.spread, source:last.values.size,
            link, awaitingSample:last.t<transition, at:now-age, sampleAt:last.t,
            block:last.block, epoch:packet.epoch, spacing};
  }

  // Filter the aiming point independently of the raw brake inputs and
  // approach-speed limit. The filtered position never grants more travel.
  function createRangeSmoother() {
    let previous=null, stress=0, jumpM=0, lastTick=0;
    let priorRound=null, round=null, positionMeters=null;
    return (r,now)=>{
      if(!r || r.awaitingSample || r.age>=380) {
        previous=null; stress=0; jumpM=0;
        priorRound=round=positionMeters=null;
        return r;
      }
      // The supervisor's tick starts before sensor reads. Only the receiver
      // timestamp is invariant when a snapshot takes a few ms longer.
      const at=r.sampleAt??r.at, lastAt=previous?.sampleAt??previous?.at;
      const same=previous && previous.epoch===r.epoch && previous.link===r.link &&
        previous.height===r.height && previous.spacing===r.spacing && now>=lastTick && now-lastTick<380 &&
        at>=lastAt && at-lastAt<380 && r.block>=previous.block;
      const elapsed=(now-lastTick)/1000;
      // Smooth recovery over two 5 Hz radio rounds, independent of control rate.
      stress=same ? stress*Math.exp(-(now-lastTick)/400) : 0;
      lastTick=now;
      if (!same) jumpM=0;
      else if (r.block!==previous.block) {
        const dt=(at-lastAt)/1000;
        jumpM=Math.max(0, Math.abs(r.latest-previous.latest)-radialLimit*dt);
        stress=Math.max(stress,jumpM);
      }
      stress=Math.max(stress,r.uncertaintyM||0,r.spreadM||0);
      // Allow antenna separation and normal noise before easing forward
      // acceleration. A single receiver is sufficient and never has spread.
      const tolerance=Math.max(.15,(r.spacing||0)/100);
      const approachScale=Math.max(.20,1/(1+Math.max(0,stress-tolerance)/.30));

      // Work at the radio timestamp. A second receiver for this block
      // replaces its provisional fit. A faster camera or another control
      // tick cannot count that same measurement as new evidence.
      // A slant shorter than the height difference has no projectable
      // horizontal position. Never seed the next track from an invented
      // point at the axle. The raw close reading still stops motion.
      if(r.meters===0) {
        priorRound=round=positionMeters=null;
        previous=r;
        return {...r,jumpM,approachScale};
      }
      const continuing=same && round;
      if(!continuing || previous.block!==r.block) priorRound=continuing ? round : null;
      const horizon=Math.min(r.age/1000,predictionLimit);
      const origin=Math.max(0,r.estimateMeters-r.radialMps*horizon);
      if(!priorRound) round={at,meters:origin,rate:r.radialMps};
      else {
        const dt=(at-priorRound.at)/1000;
        // A steady walking trajectory follows the measured slope. Let
        // disagreement between receivers or residual fit error slow the
        // correction without rejecting or changing the reported ranges.
        const noise=Math.max(r.uncertaintyM||0,r.spreadM||0);
        const tau=.08*(1+Math.min(4,noise/tolerance));
        const gain=-Math.expm1(-dt/tau);
        const rate=priorRound.rate+gain*(r.radialMps-priorRound.rate);
        const delta=rate*dt+gain*(origin-priorRound.meters-rate*dt);
        const meters=Math.max(0,priorRound.meters+bound(delta,radialLimit*dt));
        round={at,meters,rate};
      }
      const aim=Math.max(0,round.meters+round.rate*horizon);
      // USB bursts can deliver a full round after a short control interval.
      // Bound the visible step at the control cadence too.
      positionMeters=continuing ? positionMeters+bound(aim-positionMeters,radialLimit*elapsed) : aim;
      previous=r;
      return {...r,jumpM,approachScale,positionMeters,positionMps:round.rate};
    };
  }

  if (typeof module !== 'undefined' && module.exports) {
    module.exports={midpoint,trackingRange,series,createRangeSmoother};
    return;
  }
  const $ = id => document.getElementById('uwb' + id);
  const section = document.getElementById('uwb');
  if (!section) return;
  const canvas = $('Canvas'), ctx = canvas.getContext('2d');
  const names = ['Anchor 1', 'Anchor 2', 'Tag distance'];
  const colors = ['#78ebca', '#89b6ff', '#ffc275'];
  const show = [true,true,true];
  let mode = 'both', live, test, rows = [], offline = false, pointer = null, plot, visible = true;
  let busy = false, lastPoll = 0, received = 0;
  const ageLabel = ms => ms<1000 ? 'just now' : ms<60000 ? Math.floor(ms/1000)+'s ago' : Math.floor(ms/60000)+'m '+Math.floor(ms/1000)%60+'s ago';
  let fast=false, sentAt=-Infinity, resetAfter=-Infinity;
  const geometry={Spacing:13,TagHeight:100,BoardHeight:20};
  for(const key of Object.keys(geometry)) {
    const el=$(key), storage='botbox.uwb.'+key;
    const valid=n=>Number.isFinite(n) && n>=Number(el.min) && n<=Number(el.max);
    try {
      const n=Number(localStorage.getItem(storage));
      if(valid(n)) geometry[key]=n;
    } catch {}
    el.value=geometry[key];
    el.onchange=()=>{
      if(!window.personFollow?.active() && valid(el.valueAsNumber)) {
        geometry[key]=el.valueAsNumber;
        try { localStorage.setItem(storage,String(geometry[key])); } catch {}
      }
      el.value=geometry[key];render();
    };
  }
  const heightDiff=()=>Math.abs(geometry.TagHeight-geometry.BoardHeight);
  window.botboxUwb=Object.freeze({
    watch(enabled) {
      fast=Boolean(enabled);
      if (fast) refresh();
    },
    read() {
      if (document.hidden || offline || !live) return null;
      return trackingRange(rows.slice(-followRows).filter(r=>r[0]>resetAfter),live,sentAt,performance.now(),geometry.Spacing,heightDiff());
    }
  });
  const recorded = () => $('Source').value === 'test';
  const fmt = (v, digits) => Number.isFinite(v) ? v.toFixed(digits) : '—';
  const set = (el, v) => { if (el.textContent !== v) el.textContent = v; };
  const metrics = names.map((name,i) => {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'uwb-stat';
    b.setAttribute('aria-pressed','true');
    b.title = 'Click to show or hide this trace.';
    b.innerHTML = '<strong>'+name+'</strong><span class="quality"></span>' +
      '<span class="instant"><small>Live</small><b>—</b><em></em></span>' +
      '<span class="smooth"><small>Average</small><b>—</b><em></em></span>';
    b.onclick = () => {
      if (show[i] && show.filter(Boolean).length===1) show.fill(true);
      else show[i] = !show[i];
      metrics.forEach((el,k) => el.setAttribute('aria-pressed', String(show[k])));
      render();
    };
    $('Metrics').appendChild(b);
    return b;
  });

  // Each receiver counts its own messages. Only the radio block is shared.
  function series(input, start, roll, baseline=null, liveMean=false) {
    const out = [[],[],[]], pending = new Map();
    for (const [t,id,block,v] of input) {
      if (t < start-roll-400) continue;
      out[id-1].push({t,v,block});
      if (liveMean) {
        const prev=out[2].at(-1);
        const point=prev && prev.block===block && prev.id!==id && t-prev.t<=350
          ? prev : {id,block,t,sum:0,n:0};
        if (point!==prev) out[2].push(point);
        point.t=t;
        if (Number.isFinite(v)) { point.sum+=v; point.n++; }
        point.v=point.n ? point.sum/point.n : null;
        continue;
      }
      const other = pending.get(block);
      if (other && other.id !== id && t-other.t <= 350) {
        const mean = v===null || other.v===null ? null : baseline===null ? (v+other.v)/2 : midpoint(v,other.v,baseline);
        out[2].push({t,v:mean,block});
        pending.delete(block);
      } else pending.set(block,{id,t,v});
    }
    return out.map(line => {
      let sum=0, count=0, left=0, prev=-Infinity;
      for (let i=0;i<line.length;i++) {
        const p=line[i];
        if (p.t-prev>850 || (i && p.block<line[i-1].block)) {
          left=i; sum=0; count=0;
        }
        prev=p.t;
        while (left<i && line[left].t<=p.t-roll) {
          const old=line[left++], v=old.v;
          if (v!==null) { sum-=(old.sum??v); count-=(old.n??1); }
        }
        if (p.v!==null) { sum+=(p.sum??p.v); count+=(p.n??1); }
        p.avg=p.v===null ? null : sum/count;
      }
      return line.filter(p => p.t>=start);
    });
  }

  function render() {
    const replay=recorded(), src=replay?test:live;
    const end=replay ? 14000 : (src?.now || 0) + (received ? Math.max(0,performance.now()-received) : 0);
    const span=replay?14000:Number($('Span').value)*1000, start=end-span;
    const roll=Number($('Avg').value)*1000, unit=$('Unit').value;
    const factor={cm:1,m:.01,ft:1/30.48}[unit];
    const digits=unit==='cm'?1:2;
    const corrected=$('Combined').value==='midpoint';
    names[2]=corrected?'Midpoint':'Tag distance';
    set(metrics[2].querySelector('strong'),names[2]);
    metrics[2].title=(corrected?'Estimated straight-line distance to the midpoint between the antennas. ':'Average of available receiver readings. ')+'Click to toggle.';
    const spacing=geometry.Spacing;
    for (const key of Object.keys(geometry)) $(key).disabled=!!window.personFollow?.active();
    const tracked=window.botboxUwb.read();
    $('Projected').hidden=replay;
    set($('Projected'),tracked?'On map ≈ '+fmt(tracked.meters*100*factor,unit==='cm'?0:2)+' '+unit+' · 1 s avg':'No live tag reading');
    const history=series(replay?test?.rows||[]:rows,replay?start:end-300000,roll,corrected?spacing:null,!corrected);
    const data=history.map(line=>line.filter(p=>p.t>=start));
    const fresh=[1,2].map(id => {
      const r=src?.latest?.[id];
      return replay ? !!test : !offline && src?.online.includes(id) && r && end-r[0]<850 && r[3]!==null;
    });
    const linked=fresh.filter(Boolean).length;
    const count=src?.online?.length||0;
    const state=$('State');
    let status;
    if (replay) status=test?'Recorded · 70 rounds':'Loading test…';
    else if (offline) status='Dashboard offline';
    else if (!live) status='Connecting…';
    else if (!count) status='Receivers offline';
    else if (!linked) status='Waiting for tag';
    else status=linked===2?'Live · 2 anchors':'Live · 1 anchor';
    set(state,status);
    state.dataset.state=replay?'recorded':offline?'fault':linked===2?'live':'waiting';
    const valid=data.map(line => line.reduce((n,p)=>n+Number(p.v!==null),0));
    metrics.forEach((el,i)=>{
      const line=data[i];
      let p=line[line.length-1];
      const ok=(i===2 ? linked>=(corrected?2:1) : fresh[i]) && p && end-p.t<850 && p.v!==null;
      let last=false;
      if (!ok && !replay && !offline && live) {
        const prev=history[i].findLast(item=>item.v!==null);
        if (prev) { last=true; p=prev; }
      }
      const q=el.querySelector('.quality');
      let quality=line.length ? valid[i]+'/'+line.length+(i===2 && corrected?' paired':' valid') : '—';
      if (!replay && !offline && live && i<2) {
        if (!live.online.includes(i+1)) quality='USB offline';
        else if (!fresh[i]) quality=end-(live.latest[i+1]?.[0]||0)>850?'No reports':'No range';
      }
      if(last) quality=ageLabel(end-p.t);
      set(q,quality);
      el.classList.toggle('last-seen',last);
      set(el.querySelector('.instant small'),replay?'Last sample':last?'Last valid':'Live');
      set(el.querySelector('.smooth small'),$('Avg').value+(last?' s avg then':' s avg'));
      set(el.querySelector('.instant b'),ok||last?fmt(p.v*factor,unit==='cm'&&i!==2?0:digits):'—');
      set(el.querySelector('.smooth b'),ok||last?fmt(p.avg*factor,digits):'—');
      for (const e of el.querySelectorAll('em')) set(e,unit);
    });
    const total=data[0].length+data[1].length, good=valid[0]+valid[1];
    const pct=total?100*good/total:0;
    set($('Quality'),total ? good+'/'+total+' valid · '+fmt(pct,pct===100||!pct?0:1)+'%' : 'No reports yet');
    $('Export').disabled=!total;
    $('AvgKey').hidden=mode==='raw';
    $('RawKey').hidden=mode==='avg';
    $('Span').parentElement.hidden=replay;
    const current=data.some((line,i)=>show[i]&&valid[i]);
    $('Empty').hidden=current;
    set($('Empty'), current?'':replay?'Loading recorded data…':offline?'Reconnecting to dashboard…':!count?'Waiting for receivers…':linked?'Waiting for selected readings…':'Waiting for tag · Try a longer history or Recorded test');
    plot={data,start,end,span,factor,digits,unit,replay,current};
    draw();
  }

  function draw() {
    if (!plot || !visible) return;
    const {data,start,end,span,factor,digits,unit,replay,current}=plot;
    const w=canvas.clientWidth,h=canvas.clientHeight;
    if (!w||!h) return;
    const dpr=Math.min(2,devicePixelRatio||1);
    if (canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)) {
      canvas.width=Math.round(w*dpr); canvas.height=Math.round(h*dpr);
    }
    ctx.setTransform(dpr,0,0,dpr,0,0);
    ctx.clearRect(0,0,w,h);
    const left=57, right=w-19, top=28, base=h-32;
    let min=Infinity,max=-Infinity;
    const keys=mode==='both'?['v','avg']:mode==='raw'?['v']:['avg'];
    data.forEach((line,i)=>{
      if (!show[i]) return;
      for (const p of line) for (const k of keys) if (p[k]!==null) {
        min=Math.min(min,p[k]*factor);max=Math.max(max,p[k]*factor);
      }
    });
    if (!current) { min=0;max=100*factor; }
    const pad=Math.max(4*factor,(max-min)*.1);
    const range=Math.max(max-min+pad*2,20*factor);
    const scale=10**Math.floor(Math.log10(range/5));
    const step=[1,2,2.5,5,10].find(n=>n*scale>=range/5)*scale;
    const lo=Math.max(0,Math.floor((min-pad)/step)*step),hi=Math.max(lo+2*step,Math.ceil((max+pad)/step)*step);
    const x=t=>left+(right-left)*(t-start)/span;
    const y=v=>base-(base-top)*(v*factor-lo)/(hi-lo);
    const stroke=(ax,ay,bx,by,color)=>{
      ctx.beginPath();ctx.strokeStyle=color;ctx.lineWidth=1;
      ctx.moveTo(ax,ay);ctx.lineTo(bx,by);ctx.stroke();
    };
    const dot=(a,b,r,c)=>{ctx.beginPath();ctx.fillStyle=c;ctx.arc(a,b,r,0,2*Math.PI);ctx.fill();};
    ctx.font='12px system-ui';ctx.fillStyle='#a9b6bd';ctx.textAlign='right';ctx.textBaseline='middle';
    for (let n=0;n<=Math.round((hi-lo)/step);n++) {
      const v=lo+n*step, py=y(v/factor);
      stroke(left,py,right,py,'#293741');
      ctx.fillText(Number(v.toFixed(3)).toString(),left-10,py);
    }
    ctx.textAlign='right';ctx.fillStyle='#91a9b9';ctx.fillText(unit,left-10,11);
    const ticks=replay?(w<500?2:7):w<500?3:5;
    for (let i=0;i<=ticks;i++) {
      const px=x(start+span*i/ticks);
      stroke(px,top,px,base,'#202d37');
      ctx.textAlign=i===ticks?'right':i===0?'left':'center';
      const s=(replay?i:ticks-i)*span/ticks/1000;
      const label=s>=60&&s%60===0?s/60+'m':Number(s.toFixed(1))+'s';
      ctx.fillStyle='#a9b6bd';
      ctx.fillText(replay?label:i===ticks?'Now':'−'+label,px,base+17);
    }
    if (!current) return;
    ctx.save();
    ctx.beginPath();ctx.rect(left-3,top-4,right-left+7,base-top+8);ctx.clip();
    for (const key of keys) data.forEach((line,i)=>{
      if(!show[i]) return;
      const raw=key==='v';
      ctx.globalAlpha=raw && mode==='both' ? .57 : 1;
      ctx.lineJoin='round';ctx.lineCap='round';
      ctx.lineWidth=raw?1.4:2.65;ctx.strokeStyle=colors[i];ctx.setLineDash(raw?[4,3]:[]);
      let prev,segment=0;
      ctx.beginPath();
      const singletons=[];
      for(const p of line) {
        const gap=!prev||p.t-prev.t>420||p.block!==prev.block+1||p[key]===null;
        if(gap&&segment===1) singletons.push(prev);
        if (p[key]===null) {prev=null;segment=0;continue;}
        if(gap) {ctx.moveTo(x(p.t),y(p[key]));segment=1;}
        else {ctx.lineTo(x(p.t),y(p[key]));segment++;}
        prev=p;
      }
      ctx.stroke();ctx.setLineDash([]);
      for(const p of singletons) dot(x(p.t),y(p[key]),1.8,colors[i]);
      if(prev) dot(x(prev.t),y(prev[key]),raw?2.4:3.6,colors[i]);
    });
    ctx.restore();
    if(pointer===null||pointer<left||pointer>right) return;
    const at=start+span*(pointer-left)/(right-left);
    stroke(pointer,top,pointer,base,'#85949f');
    const width=Math.min(238,w-12), box=Math.max(5,Math.min(w-width-5,pointer> w/2?pointer-width-10:pointer+10));
    const active=show.filter(Boolean).length;
    ctx.fillStyle='#202c36';ctx.fillRect(box,8,width,35+active*23);
    ctx.fillStyle='#eee';ctx.textAlign='left';
    ctx.fillText((replay?fmt((at-start)/1000,1)+'s':fmt((end-at)/1000,1)+'s ago')+'   ·   Raw / '+$('Avg').value+' s avg ('+unit+')',box+10,25);
    let lineY=48;
    data.forEach((line,i)=>{
      if(!show[i]) return;
      const p=line.reduce((best,v)=>Math.abs(v.t-at)<Math.abs((best?.t??Infinity)-at)?v:best,null);
      const ok=p&&Math.abs(p.t-at)<Math.max(150,span/(right-left))&&p.v!==null;
      ctx.fillStyle=colors[i];ctx.textAlign='left';ctx.fillText(names[i],box+10,lineY);
      ctx.textAlign='right';
      ctx.fillText(ok ? fmt(p.v*factor,digits)+' / '+fmt(p.avg*factor,digits):'—',box+width-10,lineY);
      lineY+=23;
    });
  }

  async function refresh() {
    if (busy || document.hidden || (recorded() && !fast)) return;
    const started=performance.now();
    busy=true;
    const ctrl=new AbortController(), timer=setTimeout(()=>ctrl.abort(),fast&&live?320:1800);
    try {
      const suffix=live?'?epoch='+live.epoch+'&after='+live.cursor:'';
      const res=await fetch('/api/uwb'+suffix,{signal:ctrl.signal,cache:'no-store',priority:fast?'high':'auto'});
      if (!res.ok) throw Error('No UWB response');
      const next=await res.json();
      if(next.reset) { rows=[]; resetAfter=-Infinity; }
      if(!next.online.length) resetAfter=next.now;
      rows.push(...next.rows);
      while(rows.length && rows[0][0]<next.now-320000)rows.shift();
      sentAt=started;received=performance.now();
      live=next; offline=false;
    } catch { offline=true; resetAfter=live?.now??-Infinity; }
    finally { clearTimeout(timer); busy=false; }
    if (!recorded() && visible) render();
  }

  $('Source').onchange=async()=>{
    pointer=null;
    if(!recorded()) { render(); refresh(); return; }
    render();
    if(!test) {
      try {
        const response=await fetch('/uwb-test.json');
        if(!response.ok) throw Error();
        const data=await response.json();
        test={rows:data.rounds.flatMap(([b,a,c],i)=>[[i*data.interval,1,b,a,null],[i*data.interval,2,b,c,null]])};
      } catch {
        if (recorded()) { set($('State'),'Test unavailable'); set($('Empty'),'Recorded data unavailable'); }
        return;
      }
    }
    render();
  };
  for(const el of section.querySelectorAll('[data-line]')) el.onclick=()=>{
    mode=el.dataset.line;
    for(const btn of section.querySelectorAll('[data-line]')) btn.setAttribute('aria-pressed',String(btn===el));
    render();
  };
  for(const id of ['Span','Avg','Unit','Combined']) $(id).onchange=render;
  $('Export').onclick=()=>{
    const {data,replay,start}=plot;
    const csv=['source,seconds_from_window_start,block_index,series,raw_cm,rolling_average_cm,average_window_s'];
    data.forEach((line,i)=>line.forEach(p=>csv.push([replay?'recorded':'live',((p.t-start)/1000).toFixed(3),p.block,names[i],p.v??'',p.avg?.toFixed(3)??'',$('Avg').value].join(','))));
    const url=URL.createObjectURL(new Blob([csv.join('\r\n')+'\r\n'],{type:'text/csv'}));
    const a=document.createElement('a'); a.href=url;
    a.download='botbox-uwb-'+(replay?'recorded':'live')+'-'+new Date().toISOString().replace(/[:.]/g,'-')+'.csv';
    a.click();setTimeout(()=>URL.revokeObjectURL(url),5000);
  };
  canvas.addEventListener('pointermove',e=>{pointer=e.clientX-canvas.getBoundingClientRect().left;draw();});
  canvas.addEventListener('pointerleave',()=>{pointer=null;draw();});
  canvas.addEventListener('pointerdown',e=>{pointer=e.clientX-canvas.getBoundingClientRect().left;draw();});
  new ResizeObserver(draw).observe(canvas);
  new IntersectionObserver(entries=>{
    visible=entries[0].isIntersecting;
    if(visible) {render();refresh();}
  },{rootMargin:'150px'}).observe(section);
  document.addEventListener('visibilitychange',()=>{if(!document.hidden)refresh();});
  setInterval(()=>{
    const now=performance.now();
    const following=fast && window.personFollow?.active?.();
    if(!busy && now-lastPoll>=(following?45:fast?95:visible?190:2500)) {
      lastPoll=now;
      if(!recorded() || fast) refresh();
      if(visible && live && !recorded() && now-received>850) render();
    }
  },50);
  render();refresh();
})();
