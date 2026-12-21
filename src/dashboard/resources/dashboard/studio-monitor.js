'use strict';

// All geometry here is for display. Only the controller's own packet can supply a route.
const monitorColors={route:'#87e0ce',align:'#b6b5ff',hold:'#d5ae73',blocked:'#ff947a'};
const stopStates=new Set(['BLOCKED','OCCUPIED','UNKNOWN_DEPTH','BRAKE_CLEARANCE','STOP_CLEARANCE',
  'ROUTE_BLOCKED','STEREO_LOST','PLANNER_FAULT','INVALID_POSE','LOOP_GAP','START_CHANGED']);
const monitorMessages={
  DISARMED:'Drive requests are held.',WAIT_ORIGIN:'Waiting for a measured field origin.',
  NO_VERIFIED_FRAME:'Waiting for fresh, calibrated stereo data.',NO_CAPTURE_POSE:'No pose at the camera timestamp.',
  BLOCKED:'Depth stop. The forward corridor is occupied.',UNKNOWN_DEPTH:'The camera cannot verify a clear corridor.',
  WAIT_CLEAR:'Waiting for consecutive clear frames.',NO_PATH:'No checked route is available.',
  ARRIVED_NO_INTAKE:'Reached the stand-off point. No intake is fitted.',NO_TARGET:'No eligible targets.',
  NO_FRAME:'No recent camera frame.',REPLAN:'The previous route is no longer valid.',
  COMMAND_EXPIRED:'The drive request expired before use.',
  TIMEOUT:'The planner missed its deadline.',PLANNING:'Waiting for a checked route.',
  USE_STUDIO_V2:'This frame needs the Studio V2 bridge.'
};
let inspection=null,liveTrace=[],events=[],historySource=null,stripRange=null,observedPlans=0;
const monitorState=r=>stopStates.has(r?.status)?'blocked':r?.expired?'hold':
  r?.status==='ALIGN'?'align':r?.path?.length&&['APPROACH','BRAKING'].includes(r.status)?'route':'hold';
const displayStatus=r=>r?.expired?'Route expired':pretty(r?.status);
function resetMonitor(){
  inspection=null;liveTrace=[];historySource=null;events=[];stripRange=null;observedPlans=0;
  $('ranking').replaceChildren();$('readout').scrollTop=0;
}
function expireMonitor(elapsed){
  if(!robot)return false;
  if(elapsed+robot.ageMs>=250){robot=null;return true}
  let changed=false;
  if(robot.odom&&elapsed+robot.odomAgeMs>=250){delete robot.odom;changed=true}
  if(robot.path.length&&elapsed>=robot.ttlMs){
    robot.path=[];robot.id=-1;robot.eta=robot.value=robot.count=0;
    delete robot.comparison;delete robot.preferred;delete robot.sequence;
    robot.expired=true;changed=true;
  }
  return changed;
}
async function decisionReplay(token){
  const response=await fetch('/decision-demo.txt');
  check(response.ok,'Target choice recording unavailable.');
  const data=(await response.text()).trim().split(/\r?\n/),frames=[];
  for(let i=0;i<data.length;i+=16){
    const result=await api('decode',{packets:data.slice(i,i+16)});
    check(token===modeToken,'Recording changed.');
    frames.push(...result.frames);
  }
  for(const r of frames)r.time=(r.stamp-frames[0].stamp)/1e6;
  return frames;
}
function values(id,data){
  const parent=$(id),keys=Object.keys(data);
  if(parent.childElementCount!==2*keys.length){
    parent.replaceChildren();
    for(const key of keys)parent.append(document.createElement('dt'),document.createElement('dd'));
  }
  keys.forEach((key,i)=>{
    const name=parent.children[2*i],val=parent.children[2*i+1];
    if(name.textContent!==key)name.textContent=key;
    if(val.textContent!==data[key])val.textContent=data[key];
  });
}
function formatState(r,live){
  const pose=r?.start||r?.odom;
  const measured=r?.vx!=null;
  const mode=r?.mode||(!live&&r?'Desktop test':'—');
  const data={'Mode':mode,'Pose source':r?.start?'Field origin':r?.odom?'Local odometry':'Unavailable',
    'Position':pose?fmt(pose.x)+', '+fmt(pose.y)+' m':'—','Heading':pose?fmt(pose.a*degree,1)+'°':'—'};
  if(r?.odom&&r.odomAgeMs!=null)data['Odometry age']=fmt(r.odomAgeMs,0)+' ms';
  if(measured){data['Speed']=fmt(Math.hypot(r.vx,r.vy))+' m/s';data['Yaw rate']=fmt(r.omega*degree,1)+'°/s'}
  if(r?.version){
    data['Drive health']=mode==='TRACK'?'No drive':r.healthy?'OK':'Unavailable';
    data['Auto armed']=r.armed?'Yes':'No';
    data['Drive request']=r.applied?'Accepted':'Held';
    data['Vision']=r.pixels+' detected · '+r.metric+' ranged';
    if(r.guard)data['Depth']=pretty(r.guard);
    if(r.cameraMs!=null)data['Camera age at send']=fmt(r.cameraMs,0)+' ms';
    if(live)data['Packet at receipt']=fmt(r.ageMs,0)+' ms old';
  }
  values('robotState',data);
}
function compareRows(r,f){
  const available=!!r?.comparison?.length&&r?.id>0&&r?.path.length;
  $('rankPanel').hidden=!available;
  if(!available){inspection=null;$('ranking').replaceChildren();return}
  const rows=[...r.comparison];
  const offered=new Set(rows.map(c=>c.id));
  for(const ball of f.balls)if(!offered.has(ball.id))rows.push({id:ball.id,status:'UNRANKED'});
  const priority=c=>c.id===r.id?0:c.status==='CHECKED'?1:c.rank?2:3;
  rows.sort((a,b)=>priority(a)-priority(b)||(b.rank||0)-(a.rank||0)||a.id-b.id);
  if(inspection!=null&&!rows.some(c=>c.id===inspection))inspection=null;
  const inspected=inspection??r.id;
  setText('rankMeta',rows.filter(c=>c.status==='CHECKED').length+' checked');
  const table=$('ranking');
  while(table.children.length>rows.length)table.lastChild.remove();
  let highlight;
  rows.forEach((c,i)=>{
    let button=table.children[i];
    if(!button){
      button=document.createElement('button');
      button.innerHTML='<span></span><span></span><span></span><span></span>';
      button.onclick=()=>{
        const id=Number(button.dataset.id);
        inspection=inspection===id?null:id;
        render();
      };
      table.append(button);
    }
    const chosen=c.id===r.id,checked=c.status==='CHECKED',bounded=['BOUND','LIMIT','BUDGET'].includes(c.status)&&c.rank>0;
    const reason={BOUND:'Bound',LIMIT:'Limit',BUDGET:'Budget',NO_PATH:'No path',NO_TRAJECTORY:'No curve',
      TOO_CLOSE:'Too close',OBSTRUCTED:'Blocked',OUT_OF_BOUNDS:'Outside',OCCLUDED:'Occluded',
      UNRANKED:'Unranked',TIMEOUT:'Late',OTHER:'Skipped'}[c.status];
    const text=['#'+c.id+(chosen?'  ✓':''),c.count||'—',checked?fmt(c.eta,2)+' s':reason||'—',
      checked?fmt(c.rank,3):bounded?'≤'+fmt(c.rank,3):'—'];
    const label='Inspect FUEL '+c.id+(chosen?', chosen':'')+', '+text.slice(1).join(', ')+
      (c.members?.length>1?', group '+c.members.join(', '):'');
    button.className='rankGrid'+(chosen?' won':!checked?' skipped':'');
    button.dataset.id=c.id;
    button.setAttribute('aria-pressed',String(inspection===c.id));
    button.setAttribute('aria-label',label);
    button.title=label;
    text.forEach((v,j)=>{if(button.children[j].textContent!==String(v))button.children[j].textContent=v});
    if(inspected===c.id)highlight=c;
  });
  const ball=f.balls.find(b=>b.id===inspected);
  const explain={BOUND:'Best case ≤'+fmt(highlight.rank,3)+' vs '+fmt(rows[0].rank,3)+' chosen.',LIMIT:'Search limit reached. No timed route.',
    TOO_CLOSE:'Inside the stand-off distance.',OBSTRUCTED:'An obstacle blocks the stand-off pose.',
    OUT_OF_BOUNDS:'The chassis would leave the measured area.',OCCLUDED:'An obstacle separates the stand-off pose from this ball.',
    NO_PATH:'No route around the obstacles.',NO_TRAJECTORY:'No feasible timed curve.',BUDGET:'Search stopped at its time budget.',
    TIMEOUT:'Solve ran out of time.',UNRANKED:'Visible now, absent from this plan’s proposals.'};
  const a=highlight.status==='CHECKED'?fmt(highlight.length)+' m path'+
      (inspected===r.preferred?' · 12% preference':''):explain[highlight.status]||'No checked route.';
  const b=ball?Math.round(ball.confidence*100)+'% confidence · σ '+fmt(ball.sigma*100,1)+' cm':'No longer in view';
  const margin=rows.find(c=>c.id!==r.id&&c.status==='CHECKED');
  const companions=highlight.members?.slice(1);
  const why=companions?.length?'\nAlso counts '+companions.map(id=>'#'+id).join(', ')+'.':
    inspected===r.id&&margin?'\nNext checked score '+fmt(margin.rank,3)+' (#'+margin.id+').':'';
  setText('selectionNote','#'+inspected+'  ·  '+a+'\n'+b+why);
}
function legend(f,r){
  const key=$('monitorKey');
  key.hidden=!f||!r;
  if(key.hidden)return;
  const labels=[];
  if(r.path.length)labels.push(['route','Route']);
  if($('trail').checked&&r.start)labels.push(['actual','Odometry']);
  if(f.balls.length)labels.push(['target','FUEL']);
  if(f.blocks.some(b=>!b.dynamic))labels.push(['fixed','Fixed']);
  if(f.blocks.some(b=>b.dynamic))labels.push(['dynamic','Depth']);
  if($('sigma').checked&&f.balls.some(b=>b.sigma!=null))labels.push(['uncertainty','1σ']);
  const signature=labels.map(a=>a[0]).join(',');
  if(signature===key.dataset.items)return;
  key.dataset.items=signature;
  key.replaceChildren(...labels.map(([name,text])=>{
    const e=document.createElement('span');e.className=name;e.textContent=text;return e;
  }));
}
function renderMonitor(r,f,live,msg){
  document.title=(live?'Robot':'Replay')+' · A* Studio';
  const synthetic=!live&&!r?.recent&&(!r?.imported||replayTiming?.source==='DESKTOP_SYNTHETIC');
  const state=monitorState(r),source=live?'Robot telemetry':r?.recent?'Robot capture':synthetic?'Desktop test':'WPILOG';
  setText('source',source);
  setText('record',live?r?'NT4  /  V'+r.version:'NT4':replay.length?(cursor+1)+' / '+replay.length:'');
  setText('connection',live?r?'LIVE':'OFFLINE':synthetic?'SYNTHETIC':'REPLAY');
  $('connection').dataset.state=live?r?'on':'off':'recorded';
  setText('sceneTitle',live?'1086  /  '+(r?.mode||'Read only'):r?.imported||r?.recent?replayName:'Kitbot'+(r?.mode?'  /  '+r.mode:''));
  $('sceneTitle').title=live?'Team 1086 · read only':replayName;
  badge(live?!r?'Offline':r.mode:error?'Invalid log':!r?'Loading':playing?'Playing':'Paused',state==='blocked'||!!error);
  setText('telemetry',r?displayStatus(r):live?'Waiting for robot':error?'Cannot open recording':'Reading frames');
  $('decisionHeading').dataset.state=state;
  const active=r?.id>0&&r.path.length;
  const decision=monitorMessages[r?.status];
  const blocked=r?.comparison?.filter(c=>c.status==='OBSTRUCTED').length;
  setText('description',!r?live?'Listening for the local bridge.':error?'Choose another WPILOG or example.':'Loading the recording…':
    r.omitted?'Scene too large to transmit. Geometry withheld.':r.expired?'The route is no longer valid.':
    decision|| (active?'#'+r.id+' selected · '+r.count+' in reach'+(blocked?' · '+blocked+' blocked':''):
    r.pixels? r.pixels+' detected · '+r.metric+' ranged':'No active route.'));
  const facts={};
  if(f){
    facts['Field targets']=r.omitted?'Withheld':String(f.balls.length);
    const dynamic=f.blocks.filter(b=>b.dynamic).length;
    facts['Mapped obstacles']=r.omitted?'Withheld':(f.blocks.length-dynamic)+' fixed · '+dynamic+' depth';
    if(active&&r.eta)facts['Estimated arrival']=fmt(r.eta)+' s';
    if(active&&r.value)facts['Value / second']=fmt(r.value,3);
  }else if(r){
    facts['Field origin']=r.origin?'Set':'Unset';facts['Path']='Unavailable';
  }
  $('facts').hidden=Object.keys(facts).length===0;
  values('facts',facts);formatState(r,live);compareRows(r,f);legend(f,r);
  const note=live?(!r?'Open Watch Kitbot.command with the laptop connected to the robot network.':
    !f?'Local readings only. A measured field and a pose are required for a field route.':
    'Read only. Routes expire independently of telemetry.'):
    r?.recent?'Recent robot snapshots, paused on entry. Choose Robot to return to live data.':
    r?.imported?synthetic?'Synthetic WPILOG from a desktop test.':'Recorded observations. No commands are sent.':
    r?.version?'Desktop test with synthetic targets. The corridor blocks at 1.40 s. Inspect the change after it clears.':
    'Desktop test with synthetic observations. Choose Target choice to compare alternative routes.';
  setText('context',note);
  setText('curveName',r?displayStatus(r):'');
  setText('nodes',r?.sequence!=null?'Plan from frame '+r.sequence:'');
  if(r?.expired)setText('meters','');
  hint(r?.comparison?'Click FUEL or a row to inspect. Score includes preference. ≤ marks an upper bound.':
    live?'Read only · stale data clears automatically.':
    'Click the decision strip or use the arrows to step between changes.');
  updateHistory(r,live);
  if(!msg&&r?.expired)return 'Route expired · waiting for a new plan';
  if(!msg&&state==='blocked')return decision||displayStatus(r);
  return msg;
}

// Only an explicit switch to Replay may display historical geometry.
function groupEvents(data){
  const items=[];
  let lastPlan=null;
  observedPlans=0;
  data.forEach((r,i)=>{
    if(r.sequence!=null&&(!lastPlan||lastPlan.sequence!==r.sequence||lastPlan.epoch!==r.epoch)){
      observedPlans++;lastPlan=r;
    }
    const key=(r.expired?'EXPIRED':r.status)+':'+r.id;
    if(!items.length||items.at(-1).key!==key||r.time-data[i-1].time>.25)
      items.push({key,time:r.time,label:displayStatus(r)+(r.id>0?'  #'+r.id:''),state:monitorState(r),i});
    items.at(-1).end=r.time;
  });
  return items;
}
function updateHistory(r,live){
  if(live){
    const last=liveTrace.at(-1);
    if(!r||last&&(r.stamp<last.stamp||r.stamp-last.stamp>=250000||r.epoch!==last.epoch||r.mode!==last.mode
        ||r.origin!==last.origin))liveTrace=[];
    if(r){
      const time=r.stamp/1e6;
      // Retain the first rendering of each packet. Never mutate its geometry on expiry.
      if(liveTrace.at(-1)?.stamp!==r.stamp)liveTrace.push({...r,time});
      while(liveTrace.length>600||time-liveTrace[0].time>10)liveTrace.shift();
    }
    events=groupEvents(liveTrace);
  }else if(replay!==historySource){
    historySource=replay;events=groupEvents(replay);
  }
  $('reviewRecent').disabled=!live||liveTrace.length<2;
  $('historyStrip').hidden=!r;
  $('previousEvent').disabled=!events.length||cursor<=events[0].i;
  $('nextEvent').disabled=!events.length||cursor>=events.at(-1).i;
  const changes=Math.max(0,events.length-1);
  const span=liveTrace.length?liveTrace.at(-1).time-liveTrace[0].time:0;
  const plans=observedPlans?' · '+observedPlans+(observedPlans===1?' plan':' plans'):'';
  setText('period',(live?fmt(span,1)+' s captured':changes+(changes===1?' change':' changes'))+plans);
}
$('reviewRecent').onclick=()=>{
  if(tab!=='robot'||liveTrace.length<2)return;
  const frames=liveTrace.map(r=>({...r,time:r.time-liveTrace[0].time,recent:true}));
  switchTab('replay','recent',frames);
};
function monitorTrail(){
  const data=tab==='robot'?liveTrace:replay;
  const index=tab==='robot'?data.length-1:cursor;
  const last=data[index];
  if(!last||!$('trail').checked)return [];
  const points=[];
  for(let i=index;i>=Math.max(0,index-1600);i--){
    const r=data[i],p=r.start||r.odom;
    if(!p||r.epoch!==last.epoch||!!r.start!==!!last.start||r.mode!==last.mode||
      i<index&&data[i+1].time-r.time>.25)break;
    points.push([p.x,p.y]);
  }
  return points.reverse();
}
function plotMonitor(){
  if(isPlan()||$('historyStrip').hidden)return;
  const {w,h,g}=surface($('strip'));
  if(!w||!h)return;
  const live=tab==='robot',top=3,bar=h-24;
  const end=live?liveTrace.at(-1)?.time:replay.at(-1)?.time;
  if(end==null)return;
  const start=live?end-10:0,duration=Math.max(.001,end-start);
  stripRange={start,duration};
  const x=t=>w*(t-start)/duration;
  g.fillStyle='#282a32';g.fillRect(0,top,w,bar);
  g.font='11px -apple-system,BlinkMacSystemFont,sans-serif';g.textBaseline='middle';g.textAlign='left';
  events.forEach((e,i)=>{
    const left=Math.min(w-2,x(e.time)),next=events[i+1]?.time??end;
    const width=x(Math.min(next,e.end+.25))-left;
    const color=monitorColors[e.state];
    g.fillStyle=color+'29';g.fillRect(left,top,Math.max(1,width-1),bar);
    g.fillStyle=color;g.fillRect(left,top,Math.max(1,width-1),3);
    if(bar>=19&&g.measureText(e.label).width+14<width)g.fillText(e.label,left+7,top+bar/2+2);
  });
  const count=clamp(Math.floor(w/100),2,12),seconds=duration/count;
  const unit=10**Math.floor(Math.log10(seconds));
  const step=[1,2,5,10].map(n=>n*unit).find(n=>n>=seconds);
  g.font='10px ui-monospace,Menlo,monospace';g.fillStyle='#b0b3c2';
  for(let i=0;i<duration-.01;i+=step){
    const left=w*i/duration;
    g.fillRect(left,top+bar,1,4);
    if(w-left>44)g.fillText(fmt(live?i-duration:i,step<1?2:0)+'s',left+2,h-8);
  }
  const at=live?end:replay[cursor].time;
  g.textAlign='right';g.fillText(live?'now':fmt(duration,1)+'s',w-1,h-8);
  const pos=clamp(x(at),1,w-1);
  g.fillStyle='#fafaff';g.fillRect(pos-1,0,2,top+bar+4);
  g.beginPath();g.moveTo(pos-5,0);g.lineTo(pos+5,0);g.lineTo(pos,7);g.fill();
}
function eventStep(next){
  if(tab!=='replay')return;
  const event=next?events.find(e=>e.i>cursor):events.findLast(e=>e.i<cursor);
  if(event){stop();seek(event.i)}
}
$('previousEvent').onclick=()=>eventStep(false);
$('nextEvent').onclick=()=>eventStep(true);
$('strip').onpointerdown=e=>{
  if(tab!=='replay'||!stripRange||!replay.length)return;
  e.currentTarget.setPointerCapture(e.pointerId);stop();scrubStrip(e);
};
function scrubStrip(e){
  if(tab!=='replay'||!stripRange||!replay.length)return;
  const rect=$('strip').getBoundingClientRect();
  const t=clamp((e.clientX-rect.left)/rect.width,0,1)*stripRange.duration;
  let lo=0,hi=replay.length;
  while(hi-lo>1){const m=(hi+lo)>>1;if(replay[m].time<=t)lo=m;else hi=m}
  seek(lo);
}
$('strip').onpointermove=e=>{
  if(e.currentTarget.hasPointerCapture(e.pointerId)){scrubStrip(e);return}
  if(tab!=='replay'||!stripRange)return;
  const rect=e.currentTarget.getBoundingClientRect();
  const t=clamp((e.clientX-rect.left)/rect.width,0,1)*stripRange.duration;
  const current=events.findLast(item=>item.time<=t);
  e.currentTarget.title=current&&current.end+.25>=t?fmt(current.time)+' s · '+current.label:'No samples';
};
