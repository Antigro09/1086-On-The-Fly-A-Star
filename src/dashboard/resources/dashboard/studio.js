'use strict';

const $ = id => document.getElementById(id);
const icons = {
  menu:'M3 6h18M3 12h18M3 18h18',plus:'M5 12h14M12 5v14',minus:'M5 12h14',
  redo:'M15 4l6 6-6 6m6-6H9a6 6 0 0 0 0 12',
  gauge:'M4 19a10 10 0 1 1 16 0ZM12 15l5-7M14 15a2 2 0 1 1-4 0 2 2 0 1 1 4 0',
  base:'M4 5h16v14H4Zm3 2v3m10-3v3M7 14v3m10-3v3m-7-5h4m-2-2 2 2-2 2',
  chart:'M3 3v18h18M6 15l4-6 4 4 7-9',
  wheel:'M3 5h4v6H3zm14 0h4v6h-4zM3 14h4v6H3zm14 0h4v6h-4zM7 8h10M7 17h10M12 8v9',
  path:'M5 20h12a4 4 0 0 0 0-8H8a4 4 0 0 1 0-8h9 M8 20a3 3 0 1 0-6 0 3 3 0 0 0 6 0 M21 4a3 3 0 1 0-6 0 3 3 0 0 0 6 0',
  film:'M3 4h18v16H3z M7 4v16m10-16v16M3 9h4m-4 6h4m10-6h4m-4 6h4M7 12h10',
  signal:'M12 20v-1m-4-3a6 6 0 0 1 0-8m8 0a6 6 0 0 1 0 8M5 19A10 10 0 0 1 5 5m14 0a10 10 0 0 1 0 14M14 12a2 2 0 1 1-4 0 2 2 0 1 1 4 0',
  help:'M12 22a10 10 0 1 0 0-20 10 10 0 1 0 0 20m-3-13a3 3 0 1 1 4 2.8c-1 .5-1 1.2-1 2.2m0 3v.1',
  info:'M12 22a10 10 0 1 0 0-20 10 10 0 1 0 0 20m0-5v-6m0-4v.2',
  map:'m3 5 6-2 6 2 6-2v16l-6 2-6-2-6 2ZM9 3v16m6-14v16',
  down:'m6 9 6 6 6-6', cursor:'m4 3 6 17 3-7 7-3Z', block:'M4 4h16v16H4zm0 7 7-7m-7 14L18 4m-5 16 7-7',
  ball:'M12 21a9 9 0 1 0 0-18 9 9 0 0 0 0 18M7 11a5 5 0 0 1 4-4',
  erase:'m5 18-2-2a2 2 0 0 1 0-3L13 3a2 2 0 0 1 3 0l5 5a2 2 0 0 1 0 3l-9 9H7ZM8 8l8 8m-4 4h10',
  reset:'M3 10a9 9 0 1 1 1 7M3 4v6h6',undo:'M9 4 3 10l6 6m-6-6h12a6 6 0 0 1 0 12',
  expand:'M3 9V3h6m6 0h6v6m0 6v6h-6m-6 0H3v-6',axis:'M4 3v17h17M1 6l3-3 3 3m11 11 3 3-3 3M9 15l9-9',
  play:'M6 4v16l14-8Z', pause:'M7 4v16m10-16v16',back:'M5 5v14m14 0L8 12l11-7Z',forward:'M19 5v14M5 5l11 7-11 7Z',
  target:'M20 12a8 8 0 1 1-16 0 8 8 0 0 1 16 0M12 2v5m0 10v5M2 12h5m10 0h5m-9 0a1 1 0 1 0-2 0 1 1 0 1 0 2 0',
  pin:'M12 22c-3-4-8-8-8-13a8 8 0 1 1 16 0c0 5-5 9-8 13ZM15 9a3 3 0 1 1-6 0 3 3 0 1 1 6 0',
  layers:'m2 7 10-5 10 5-10 5Zm0 5 10 5 10-5M2 17l10 5 10-5',
  tune:'M3 6h3m5 0h10M3 12h11m5 0h2M3 18h6m5 0h7M11 6a2.5 2.5 0 1 1-5 0 2.5 2.5 0 1 1 5 0m8 6a2.5 2.5 0 1 1-5 0 2.5 2.5 0 1 1 5 0m-5 6a2.5 2.5 0 1 1-5 0 2.5 2.5 0 1 1 5 0',
  load:'M3 14V5h7l2 3h9v3H7l-4 9h16l3-9',save:'M12 2v14m-6-6 6 6 6-6M3 16v5h18v-5',
  link:'M6 18 18 6M6 6h12v12',close:'M5 5l14 14M5 19 19 5'
};
function paintIcon(element,key){
  element.innerHTML=`<svg aria-hidden="true" viewBox="0 0 24 24" fill="${key==='play'?'currentColor':'none'}" stroke="currentColor" stroke-width="1.75" stroke-linecap="round" stroke-linejoin="round"><path d="${icons[key]}"/></svg>`;
}
document.querySelectorAll('i[data-icon]').forEach(i=>paintIcon(i,i.dataset.icon));

const patch = {"w":9,"h":5,"length":0.811,"width":0.811,"pad":0.1,"capacity":6,"offset":0.91,"auto":true,"start":{"x":1.18,"y":1.55,"a":0.18},"goal":{"x":7.67,"y":3.45},"blocks":[{"x":3.46,"y":2.07,"r":0.38},{"x":5.46,"y":3.42,"r":0.34},{"x":6.15,"y":0.68,"r":0.26}],"balls":[{"x":2.15,"y":3.83},{"x":7.75,"y":3.39},{"x":7.94,"y":3.46},{"x":7.83,"y":3.62},{"x":7.99,"y":3.24},{"x":7.79,"y":3.19},{"x":4.32,"y":0.64}]};
const layouts = {
  season:{"w":16.541,"h":8.0692,"length":0.811,"width":0.811,"pad":0.1,"capacity":6,"offset":0.91,"auto":true,"start":{"x":1.44,"y":3.56,"a":-0.49},"goal":{"x":14.46,"y":4.81,"a":1.45},"blocks":[{"x":4.62,"y":4.035,"r":0.63},{"x":11.92,"y":4.035,"r":0.63},{"x":6.84,"y":5.57,"r":0.4},{"x":9.69,"y":2.48,"r":0.4}],"balls":[{"x":4.5,"y":1.24},{"x":14.91,"y":4.74},{"x":15.12,"y":4.78},{"x":15.02,"y":4.56},{"x":15.15,"y":4.98},{"x":14.95,"y":4.96},{"x":14.82,"y":4.56}]},patch,
  home:{...patch,w:5.5,h:3.6,start:{x:1,y:1.8,a:0},goal:{x:4.2,y:2.15},blocks:[],
    balls:[{x:2.65,y:1.36},{x:3.96,y:2.2},{x:4.14,y:2.2},{x:4.07,y:2.38},{x:4.03,y:2.02}]},
  slalom:{...patch,auto:false,start:{x:1,y:2.5,a:0},goal:{x:8,y:2.5},
    blocks:[{x:3,y:1.75,r:.55},{x:6,y:3.25,r:.55}],balls:[]},
  lane:{...patch,w:7,h:4,start:{x:1,y:2,a:0},goal:{x:5.7,y:2},blocks:[],
    balls:[{x:4.95,y:2},{x:4.95,y:1.8},{x:4.95,y:2.2}]},
  wall:{...patch,auto:false,blocks:[{x:4.5,y:1.1,r:1.06},{x:4.5,y:3.85,r:1.06}],balls:[]}
};
const practice = {...layouts.lane,blocks:[{x:2.35,y:2,r:.15}]};
const canvas=$('field'), ctx=canvas.getContext('2d');
const clamp=(v,lo,hi)=>Math.max(lo,Math.min(hi,v));
const fmt=(v,digits=2)=>Number.isFinite(v)?v.toFixed(digits).replace(/^-0(\.0+)?$/,'0$1'):'—';
const pretty=s=>s? s[0]+s.slice(1).toLowerCase().replaceAll('_',' '):'—';
const check=(ok,message)=>{if(!ok)throw new Error(message)};
const isPlan=()=>tab==='plan';
let scene=structuredClone(patch), tab='plan', tool='move', selected='start';
let plan=null, replay=[], cursor=0, playing=false, motion=0, modeToken=0, robot=null;
let view=null, drag=null, pendingCurve=null, queued=false, pending=false, serial=0, lastMessage='', error='', hasSelector=false;
let replayTiming=null;
let dirty=false, traceCursor=0, lastPoll=0, received=0, waiting=false, replayName='Kitbot desktop test';
const undo=[], TAU=Math.PI*2;
const modeDetails={
  NO_PATH:'No route fits. Move the obstacles or goal.',
  NO_TARGET:'Add fuel or set a goal to plan a route.',
  UNSAFE_START:'Move the robot away from the wall or obstacle.',
  UNSAFE_GOAL:'Move the goal away from the wall or obstacle.',
  NO_TRAJECTORY:'No feasible smooth trajectory. Increase clearance around that turn.',
  TIMEOUT:'Search budget reached. Try a simpler layout.',
  BLOCKED:'Depth stop · path suspended',
  WAIT_CLEAR:'Waiting for consecutive clear frames',
  ARRIVED_NO_INTAKE:'At standoff · chassis has no intake'
};
function current(){
  if(isPlan()) return {field:scene,result:plan};
  if(tab==='robot') return {field:robot?.w&&robot.origin&&robot.start?robot:null,result:robot};
  const r=replay[cursor];
  if(!r) return {};
  return r.version?{field:r.w&&r.origin&&r.start?r:null,result:r}:{field:{...practice,start:r.start},result:r};
}
function updateButtons(group,name,key){
  document.querySelectorAll(group).forEach(el=>el.setAttribute('aria-pressed',String(el.dataset[name]===key)));
}
const names={season:'REBUILT sweep',patch:'Practice floor',slalom:'Offset gates',lane:'Open lane',home:'Home lane',wall:'Blocked lane'};
const projects=new Map(), redo=[];
let project='season',config,clock=0,profile=null,latest=null,zoom=1,panX=0,panY=0;
const degree=180/Math.PI;
const searchMode=()=>isPlan()&&$('track').value==='search';
const aimTime=()=>isPlan()?clock:(replay[cursor]?.time||0);
const setText=(id,x)=>{if($(id).textContent!==x)$(id).textContent=x};
function notice(x){setText('notice',x);$('notice').hidden=!x}
function hint(x){setText('hint',x)}
function show(x){
  lastMessage=x;notice(x);
  setTimeout(()=>{if(lastMessage===x){lastMessage='';render()}},3800);
}
function badge(x,bad=false){setText('badge',x);$('badge').classList.toggle('alert',bad)}
function render(){
  const {field:f,result:r}=current(),live=tab==='robot';
  const t=r?.motion;
  let msg=error||lastMessage;
  $('auto').disabled=!hasSelector;
  $('auto').setAttribute('aria-pressed',scene.auto);
  $('manual').setAttribute('aria-pressed',!scene.auto);
  $('why').hidden=!isPlan()||!scene.auto;
  $('credit').hidden=f?.map?.type!=='season'||!$('art').checked;
  setText('dims',f?fmt(f.w)+' × '+fmt(f.h)+' m':'');
  setText('mapName',scene.map?.name||'Practice floor');
  const timings=tab==='replay'&&replayTiming;
  $('millis').hidden=r?.ms==null&&!timings;
  $('millis').disabled=!isPlan()&&!timings;
  $('millis').title=isPlan()?'Benchmark this path on this computer':timings?'View recorded timing':'Latest robot solve';
  setText('millis',timings?'Log timing':r?.ms!=null?fmt(r.ms,2)+(isPlan()?' ms solve':' ms last solve'):'');
  setText('nodes',r?.trace?.length?r.trace.length+' expanded':'');
  setText('curveName',t?t.continuity==='TURN'?'In-place turn':t.continuity+' cubic Bézier':'');
  setText('meters',t?fmt(r.length)+' m':r?.eta?fmt(r.eta)+' s ETA':'');
  if(isPlan()){
    document.title=names[project]+' · A* Studio';
    const found=r?.status==='SUCCESS'&&!!profile;
    const best=found&&scene.auto;
    badge(found?fmt(t.duration_s)+' s':r?pretty(r.status):error?'Error':'Solving…',!!error||!!r&&!found);
    $('why').disabled=!r;
    setText('target',scene.auto?'Auto fuel':'Set goal');
    setText('reason',!scene.auto?'Fixed end pose':best?'#'+r.id+' · '+r.count+' ball'+(r.count===1?'':'s')+' · '+fmt(r.eta,1)+' s ETA':r?'No reachable fuel':'Selecting…');
    if(!found&&r)msg=msg||modeDetails[r.status]||pretty(r.status);
    const tools={move:'Drag the start, goal, obstacles or fuel to replan. Scroll to zoom. Drag the background to pan.',
      goal:'Click the field to place a fixed destination.',block:'Click to add an obstacle. Edit its radius in Position.',
      ball:'Click to place an observed FUEL ball.',erase:'Click an obstacle or fuel marker to erase it.'};
    hint(searchMode()?'A* expansion order · playback time is stretched for inspection.':tools[tool]);
    const feedback=t?.feedback;
    setText('feedbackError',feedback?'RMS error '+fmt(feedback.rms_m*100,1)+' cm / '+fmt(feedback.rms_rad*degree,1)+'°. Peak '+fmt(feedback.max_m*100,1)+' cm. Finish '+fmt(feedback.final_m*100,1)+' cm. '+(feedback.clears?'Clears the marked obstacles.':'Response crosses the clearance boundary.'):found?'Tracking preview is limited to 60 s.':'');
    if(feedback&&!feedback.clears&&$('feedback').checked)msg=msg||'Controller preview crosses the clearance boundary.';
    $('csv').disabled=!found;
    const item=$('paths').querySelector('button.active small');
    if(item)item.textContent=found?fmt(t.duration_s)+' s':r?'—':'…';
    $('track').options[1].disabled=!r?.trace.length;
    if(searchMode()&&!r?.trace.length&&!pending)$('track').value='motion';
    if(searchMode()&&r)setText('nodes',traceCursor+' / '+r.trace.length+' expanded');
  }else{
    msg=renderMonitor(r,f,live,msg);
  }
  notice(msg);timeline();drawSoon();
}
function stop(){
  playing=false;cancelAnimationFrame(motion);
}
function timeline(){
  let max=0,at=0,step=1;
  if(searchMode()){
    max=plan?.trace.length||0;at=traceCursor;
    setText('progress',at+' / '+max);
  }else if(isPlan()){
    max=profile?.duration||0;at=clock;step=.001;
    setText('progress',fmt(at)+' / '+fmt(max)+' s');
  }else{
    max=Math.max(0,replay.length-1);at=cursor;
    setText('progress',fmt(aimTime())+' / '+fmt(replay.at(-1)?.time||0)+' s');
  }
  const seek=$('seek');
  seek.step=step;seek.max=max||1;seek.value=at;seek.disabled=!max;
  $('play').disabled=!max;$('back').disabled=at<=0;$('forward').disabled=at>=max;
  const label=playing?'Pause':'Play';
  if($('play').dataset.action!==label){
    $('play').dataset.action=label;$('play').setAttribute('aria-label',label);
    paintIcon($('play').firstElementChild,playing?'pause':'play');
  }
}
function seek(value){
  if(searchMode())traceCursor=clamp(Math.round(value),0,plan?.trace.length||0);
  else if(isPlan())clock=clamp(value,0,profile?.duration||0);
  else cursor=clamp(Math.round(value),0,Math.max(0,replay.length-1));
  if(isPlan()){timeline();drawSoon()}else render();
}
function togglePlay(){
  if($('play').disabled||tab==='robot')return;
  if(playing){stop();render();return}
  const search=searchMode(),start=performance.now();
  if(+$('seek').value>=+$('seek').max-.0002)seek(0);
  const base=search?traceCursor:aimTime();
  playing=true;timeline();
  let prev=start,elapsed=0;
  function frame(now){
    if(!playing)return;
    elapsed+=Math.max(0,now-prev)/1000*Number($('speed').value);prev=now;
    let end;
    if(isPlan()){
      const max=search?plan?.trace.length:profile?.duration;
      const at=base+elapsed*(search?max/3.2:1);
      end=at>=max;seek(at);
    }else{
      while(cursor+1<replay.length&&replay[cursor+1].time<=base+elapsed)cursor++;
      end=cursor>=replay.length-1;render();
    }
    if(end){stop();render()}else motion=requestAnimationFrame(frame);
  }
  motion=requestAnimationFrame(frame);
}
$('play').onclick=togglePlay;
function step(dir){stop();seek(+$('seek').value+dir*(isPlan()&&!searchMode()?.02:1))}
$('back').onclick=()=>step(-1);
$('forward').onclick=()=>step(1);
$('seek').oninput=()=>{stop();seek(Number($('seek').value))};
$('track').onchange=()=>{stop();traceCursor=searchMode()?0:plan?.trace.length||0;clock=0;render()};
for(const id of ['art','grid','points','margin','cells','steps','seed','feedback','color','markers','sigma','trail'])$(id).onchange=render;
$('sidebar').onclick=()=>{
  document.body.classList.toggle(matchMedia('(max-width:840px)').matches?'drawer':'collapsed');
  drawSoon();
};
async function api(route,data,timeout=1800){
  const ctrl=new AbortController(), timer=setTimeout(()=>ctrl.abort(),timeout);
  try{
    const options={cache:'no-store', signal:ctrl.signal};
    if(data)Object.assign(options,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});
    const response=await fetch('/api/studio/'+route,options);
    const result=await response.json();
    if(!response.ok)throw new Error(result.detail||result.message||result.error?.detail||'Planner rejected this input.');
    return result;
  }catch(e){
    if(e.name==='AbortError'||e instanceof TypeError)throw new Error('Local server unavailable. Restart A* Studio.');
    throw e;
  }finally{clearTimeout(timer)}
}
function replan(){
  if(!isPlan())return;
  pendingCurve=drag?.started?(profile||pendingCurve):null;
  stop();serial++;plan=null;profile=null;latest=null;clock=0;error='';traceCursor=0;lastMessage='';
  $('csv').disabled=true;$('play').disabled=true;
  if(drag?.started)badge('Updating…');
  if(!queued){
    queued=true;
    queueMicrotask(solve);
  }
  drawSoon();
}
async function solve(){
  if(pending||!queued)return;
  queued=false;
  if(!isPlan())return;
  const ticket=serial,sourceDrag=drag;
  pending=true;
  try{
    const {map,...input}=scene;
    const result=await api('solve',input);
    if(!isPlan())return;
    if(ticket!==serial){
      // While dragging, the latest completed curve can be shown faintly as a
      // guide. Never publish old metrics, selection, playback or exported data.
      if(drag?.started&&drag===sourceDrag){
        pendingCurve=result.motion?MotionPreview.create(result.motion):null;
        drawSoon();
      }
      return;
    }
    pendingCurve=null;
    if(result.motion)profile=MotionPreview.create(result.motion);
    plan=result;traceCursor=result.trace.length;
    if(drag?.started)plotData=[];else preparePlot();
  }catch(e){
    if(ticket===serial&&isPlan())error=e.message;
  }finally{
    pending=false;
    if(queued)queueMicrotask(solve);
    else if(isPlan()){if(!profile)preparePlot();render();}
  }
}
function objects(){
  const choices=[['start','Start pose',scene.start]];
  if(!scene.auto)choices.push(['goal','Goal pose',scene.goal]);
  scene.blocks.forEach((o,i)=>choices.push(['block'+i,'Obstacle '+(i+1),o]));
  scene.balls.forEach((b,i)=>choices.push(['ball'+i,'Fuel '+(i+1),b]));
  return choices;
}
function editor(){
  const opts=objects();
  if(!opts.some(([id])=>id===selected))selected='start';
  $('selected').replaceChildren(...opts.map(([key,text])=>new Option(text,key)));
  $('selected').value=selected;
  updateCoords();drawSoon();
}
function chosen(){return objects().find(([id])=>id===selected)?.[2]}
function updateCoords(){
  const p=chosen();if(!p)return;
  setText('selectedName',$('selected').selectedOptions[0]?.textContent||'');
  $('x').value=fmt(p.x);$('y').value=fmt(p.y);
  $('x').max=scene.w;$('y').max=scene.h;
  $('property').hidden=p.a===undefined&&p.r===undefined;
  const angle='a' in p;
  $('unit').textContent=angle?'Heading':'Radius';
  const control=$('angle');
  control.min=angle?-180:.04;control.max=angle?180:3;control.step=angle?1:.01;
  control.value=angle?Math.round(p.a*180/Math.PI):p.r??.25;
  $('angleText').textContent=angle?control.value+'°':fmt(p.r)+' m';
}
function historyState(){return {project,scene:structuredClone(scene),selected}}
function remember(){
  undo.push(historyState());if(undo.length>45)undo.shift();
  redo.length=0;$('undo').disabled=false;$('redo').disabled=true;
}
function changed(){
  projects.set(project,scene);replan();
}
function refreshPaths(){
  $('paths').replaceChildren();
  for(const [id] of projects){
    const b=document.createElement('button');
    b.innerHTML='<i></i><span></span><small></small>';
    paintIcon(b.firstElementChild,'path');
    b.querySelector('span').textContent=names[id];
    b.title=names[id];b.onclick=()=>openProject(id);
    if(id===project){b.className='active';b.setAttribute('aria-current','page')}
    $('paths').append(b);
  }
}
function activate(){
  if(!hasSelector)scene.auto=false;
  projects.set(project,scene);refreshPaths();editor();fillModel();resetZoom();
  setTool('move');changed();
}
function openProject(id){
  project=id;scene=projects.get(id);selected='start';
  undo.length=0;redo.length=0;$('undo').disabled=$('redo').disabled=true;
  document.body.classList.remove('drawer');activate();
}
function addProject(data,title){
  if(projects.size>=40){show('Save your layouts before opening more paths. Up to 40 fit in a session.');return}
  const id='file'+projects.size;names[id]=title.slice(0,60);projects.set(id,data);openProject(id);
  $('paths').scrollTop=$('paths').scrollHeight;
}
function restore(from,to){
  if(!from.length)return;
  to.push(historyState());
  ({scene,project,selected}=from.pop());activate();
  $('undo').disabled=!undo.length;$('redo').disabled=!redo.length;
}
$('undo').onclick=()=>restore(undo,redo);
$('redo').onclick=()=>restore(redo,undo);
$('reset').onclick=()=>{
  remember();scene=layouts[project]?preset(project):structuredClone(scene);
  if(!layouts[project]){scene.blocks=[];scene.balls=[];scene.auto=false}
  selected='start';activate();
};
$('new').onclick=()=>{
  const data=structuredClone(scene);
  data.auto=false;data.blocks=[];data.balls=[];
  data.start={x:data.w*.2,y:data.h*.5,a:0};data.goal={x:data.w*.8,y:data.h*.5,a:0};
  addProject(data,'New path '+(projects.size+1));
};
function setTool(name){
  tool=name;updateButtons('[data-tool]','tool',tool);canvas.style.cursor=name==='move'?'default':'crosshair';
  if(isPlan())render();
}
function setAuto(on){
  if(scene.auto===on||on&&!hasSelector)return;
  remember();scene.auto=on;selected=on?'start':'goal';editor();setTool('move');changed();
}
$('auto').onclick=()=>setAuto(true);$('manual').onclick=()=>setAuto(false);
$('selected').onchange=e=>{selected=e.target.value;updateCoords();drawSoon()};
for(const key of ['x','y']){
  $(key).onchange=e=>{
    if(!Number.isFinite(e.target.valueAsNumber)){updateCoords();return}
    remember();chosen()[key]=clamp(e.target.valueAsNumber,0,key==='x'?scene.w:scene.h);
    updateCoords();changed();
  };
}
$('angle').onpointerdown=remember;
$('angle').onkeydown=e=>{if(!e.repeat)remember()};
$('angle').oninput=e=>{
  const p=chosen();
  if('a' in p)p.a=e.target.valueAsNumber*Math.PI/180;
  else if('r' in p)p.r=e.target.valueAsNumber;
  updateCoords();changed();
};
document.querySelectorAll('[data-tool]').forEach(b=>b.onclick=()=>setTool(b.dataset.tool));
function hit(p){
  let nearest,dist=Infinity;
  for(const [key,,o] of objects()){
    const d=Math.hypot(p.x-o.x,p.y-o.y);
    const zone=key==='start'?Math.max(scene.length,scene.width)*.65:o.r?o.r*1.3:key==='goal'?.22:.118;
    if(d<Math.max(8/view.s,zone)&&d<dist){nearest=key;dist=d}
  }
  return nearest;
}
function erase(key){
  if(!key||!/^block|^ball/.test(key))return;
  remember();
  if(key.startsWith('block'))scene.blocks.splice(Number(key.slice(5)),1);
  else scene.balls.splice(Number(key.slice(4)),1);
  selected='start';editor();changed();
}
function move(mx,my){
  const p=chosen();p.x=clamp(Math.round(mx*100)/100,0,scene.w);p.y=clamp(Math.round(my*100)/100,0,scene.h);
  updateCoords();changed();
}
function expand(){
  const active=document.body.classList.toggle('max');
  $('expand').setAttribute('aria-pressed',active);
  $('expand').title=active?'Restore inspector':'Maximize field';
  $('expand').setAttribute('aria-label',$('expand').title);
  drawSoon();
}
$('expand').onclick=expand;
document.addEventListener('keydown',e=>{
  if(document.querySelector('dialog[open]'))return;
  if(e.key==='Escape')document.body.classList.remove('drawer');
  if(e.target.matches('input,select,textarea'))return;
  if(e.key==='Escape'&&document.body.classList.contains('max')){expand();return}
  if(e.key===' '&&!e.target.matches('button')){e.preventDefault();togglePlay();return}
  if(tab==='replay'&&['ArrowLeft','ArrowRight'].includes(e.key)){
    e.preventDefault();
    const forward=e.key==='ArrowRight';
    if(e.shiftKey)eventStep(forward);else step(forward?1:-1);
    return;
  }
  if(!isPlan())return;
  const key=e.key.toLowerCase();
  if(e.metaKey||e.ctrlKey){const op={z:e.shiftKey?'redo':'undo',y:'redo',s:'save',o:'open'}[key];if(op){e.preventDefault();$(op).click()}return}
  const t={v:'move',g:'goal',o:'block',f:'ball',e:'erase',escape:'move'}[key];
  if(t){setTool(t);return}
  if(key==='delete'||key==='backspace'){e.preventDefault();erase(selected);return}
  const delta={arrowup:[0,1],arrowdown:[0,-1],arrowleft:[-1,0],arrowright:[1,0]}[key];
  if(delta){
    e.preventDefault();
    const p=chosen(), step=e.shiftKey?.25:.05;
    if(!e.repeat)remember();
    move(p.x+delta[0]*step,p.y+delta[1]*step);
  }
});


async function desktopReplay(){
  const res=await fetch('/practice.csv');
  check(res.ok,'Practice recording unavailable.');
  return (await res.text()).trim().split(/\r?\n/).slice(1).map(row=>{
    const [t,x,y,a,status,route]=row.split(',');
    const numbers=route.trim()?route.trim().split(/ +/).map(Number):[];
    const path=[];
    for(let i=0;i<numbers.length;i+=2)path.push(numbers.slice(i,i+2));
    return {time:+t,start:{x:+x,y:+y,a:+a},status,path,id:path.length?1:-1,count:path.length?3:0};
  });
}
// WPILOG 1.0 little-endian headers. Display packets and optional timing arrays only.
// Decoder and bounds for the packet itself are shared with live telemetry.
async function readLog(file,token){
  check(file.size>=12&&file.size<=256*1024*1024,'Choose a WPILOG up to 256 MiB.');
  const bytes=new Uint8Array(await file.arrayBuffer()), decode=new TextDecoder();
  check(decode.decode(bytes.subarray(0,6))==='WPILOG'&&bytes[7]===1,'Expected WPILOG version 1.');
  let at=8, active=new Map(), batch=[], frames=[], bytesInBatch=0;
  const records=new Map(),local=[];
  const view=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength);
  const timings=new TimingLog(bytes);
  function uint(n){
    check(at+n<=bytes.length,'Truncated WPILOG header.');
    let num=0;
    for(let i=0;i<n;i++)num+=bytes[at++]*2**(8*i);
    return num;
  }
  const extra=uint(4);at+=extra;check(at<=bytes.length,'Truncated WPILOG header.');
  async function flush(){
    if(!batch.length)return;
    const r=await api('decode',{packets:batch});
    check(token===modeToken,'Recording changed.');
    frames.push(...r.frames);batch=[];bytesInBatch=0;
    $('record').textContent=`Reading · ${frames.length} samples`;
  }
  while(at<bytes.length){
    const flag=uint(1), entry=uint(1+(flag&3)), size=uint(1+((flag>>2)&3));
    const stamp=uint(1+((flag>>4)&7));
    const end=at+size;
    check(end<=bytes.length,'Truncated WPILOG record.');
    if(entry===0&&size>=5){
      const control=uint(1), id=uint(4);
      if(control===0){
        active.delete(id);timings.remove(id);
        const len=uint(4);
        check(at+len<=end,'Invalid WPILOG name.');
        const name=len<80?decode.decode(bytes.subarray(at,at+len)):'';
        const version=name==='/Kitbot/StudioV2'?2:name==='/Kitbot/StudioV1'?1:
          name==='/SmartDashboard/Home/PracticeField/Robot'?3:0;
        if(version){
          at+=len;
          const typeLength=uint(4);
          check(typeLength<=8&&at+typeLength<=end&&decode.decode(bytes.subarray(at,at+typeLength))===(version===3?'double[]':'raw'),'Invalid Studio channel type.');
          active.set(id,version);
        }else if(timings.wants(name)){
          at+=len;
          const typeLength=uint(4);
          check(typeLength<=8&&at+typeLength<=end&&decode.decode(bytes.subarray(at,at+typeLength))===timings.type(name),'Invalid timing channel type.');
          timings.add(id,name);
        }
      }else if(control===1){active.delete(id);timings.remove(id)}
    }else if(active.has(entry)){
      const version=active.get(entry);
      check(Number.isSafeInteger(stamp)&&stamp>0,'Invalid Studio timestamp.');
      if(version===3){
        check(size===24 && local.length<120000,'Invalid Field2d sample.');
        const [x,y,a]=[0,8,16].map(i=>view.getFloat64(at+i,true));
        if([x,y,a].every(Number.isFinite)&&Math.max(Math.abs(x),Math.abs(y))<=10000&&Math.abs(a)<=36000000)
          local.push({stamp,x,y,a:a/degree});
      }else{
        check(size>=34&&size<=(version===1?2048:32768)&&view.getUint32(at)===0x41313030+version
          &&view.getBigUint64(at+4)===BigInt(stamp),'Studio packet does not match its log record.');
        const old=records.get(stamp);
        check(!old||version!==old.version,'Duplicate Studio timestamp.');
        if(!old||old.version<version)records.set(stamp,{version,at,end,size});
        check(records.size<=24000,'Studio log exceeds the 24,000-sample limit.');
      }
    }else timings.accept(entry,at,size);
    at=end;
  }
  // A new robot logs both channels for compatibility. Decode only one frame per tick.
  for(const item of records.values()){
    if(bytesInBatch+item.size>44000||batch.length>=16)await flush();
    batch.push(btoa(String.fromCharCode(...bytes.subarray(item.at,item.end))));
    bytesInBatch+=item.size;
  }
  await flush();
  check(frames.length,'This log has no /Kitbot/StudioV1 or StudioV2 data.');
  frames.sort((a,b)=>a.stamp-b.stamp);
  local.sort((a,b)=>a.stamp-b.stamp);
  let k=-1;
  for(const frame of frames){
    frame.imported=true;frame.time=(frame.stamp-frames[0].stamp)/1e6;
    while(k+1<local.length&&local[k+1].stamp<=frame.stamp)k++;
    if(frame.version===1&&frame.mode==='MANUAL'&&frame.healthy&&k>=0&&frame.stamp-local[k].stamp<250000){
      frame.odom=local[k];
      frame.odomAgeMs=(frame.stamp-local[k].stamp)/1000;
    }
  }
  return {frames,metrics:timings.finish()};
}
$('import').onclick=()=>$('recording').click();
$('recording').onchange=async e=>{
  const file=e.target.files[0];if(!file)return;e.target.value='';
  const token=++modeToken;stop();resetMonitor();resetZoom();replay=[];replayTiming=null;cursor=0;error='';
  history.replaceState(null,'','#replay');
  replayName=file.name;$('example').value='file';render();
  try{
    const loaded=await readLog(file,token);
    if(token===modeToken){replay=loaded.frames;replayTiming=loaded.metrics;replayName=file.name}
  }catch(e){if(token===modeToken)error=e.message}
  render();
};
async function robotPoll(){
  if(tab!=='robot'||document.hidden||waiting)return;
  const token=modeToken,t0=performance.now();
  waiting=true;
  try{
    const r=await api('robot',null,300);
    if(token!==modeToken)return;
    error='';
    const lag=performance.now()-t0;
    robot=r.connected&&r.ageMs+lag<250?r:null;
    received=t0;
    expireMonitor(lag);
    render();
  }catch(e){
    if(token===modeToken){robot=null;error=e.message;render()}
  }finally{waiting=false}
}
setInterval(()=>{
  if(tab!=='robot')return;
  const now=performance.now(),elapsed=now-received;
  if(expireMonitor(elapsed))render();
  if(now-lastPoll>=(robot?42:250)){lastPoll=now;robotPoll()}
},20);
document.addEventListener('visibilitychange',()=>{
  if(document.hidden){
    stop();if(tab==='robot'){robot=null;modeToken++}render();
  }else if(tab==='robot')robotPoll();
});
let planGrid=false,monitorGrid=true;
async function switchTab(name,example='route',recent=null){
  if(isPlan())planGrid=$('grid').checked;else monitorGrid=$('grid').checked;
  $('grid').checked=name==='plan'?planGrid:monitorGrid;
  const key=name==='replay'&&example==='choice'?'choice':name;
  history.replaceState(null,'',key==='plan'?location.pathname+location.search:'#'+key);
  resetMonitor();
  stop();serial++;queued=false;drag=null;pendingCurve=null;error='';robot=null;lastMessage='';
  tab=name;replayTiming=null;document.body.dataset.tab=name;
  const token=++modeToken;
  updateButtons('[data-tab]:is(button)','tab',name);
  resetZoom();document.body.classList.remove('drawer');
  $('import').hidden=tab!=='replay';
  $('example').value=example;
  canvas.setAttribute('aria-label',isPlan()?'Path editor. Drag the robot or obstacles.':'Read-only robot view');

  $('xy').textContent='X —  Y —';
  canvas.style.cursor='default';
  if(isPlan()){
    setTool('move');editor();replan();
  }else if(tab==='robot')robotPoll();
  else{
    cursor=0;replay=[];replayName=recent?'1086  /  Recorded':example==='choice'?'Target choice':'Practice route';render();
    try{
      const frames=recent||(example==='choice'?await decisionReplay(token):await desktopReplay());
      if(token===modeToken){replay=frames;cursor=recent?frames.length-1:Math.min(20,frames.length-1)}
    }catch(e){if(token===modeToken)error=e.message}
  }
  render();
}
$('example').onchange=()=>switchTab('replay',$('example').value);
document.querySelectorAll('nav button').forEach(b=>b.onclick=()=>switchTab(b.dataset.tab));
function modal(title,content){
  stop();timeline();$('dialogTitle').textContent=title;
  $('setup').hidden=!!content;$('info').hidden=!content;
  $('info').innerHTML=content||'';
  $('dialog').showModal();
}
$('close').onclick=()=>$('dialog').close();
$('help').onclick=()=>modal('Using A* Studio',`
  <p><b>Editor</b> runs the Java planner on this computer. Drag the robot or an obstacle. Choose Set goal for a specific destination. Auto fuel uses the kitbot selector when available. The editor never drives the robot.</p>
  <p><b>V</b> moves items, <b>O</b> places obstacles, <b>F</b> places fuel and <b>E</b> erases. Arrow keys move the selected item by 5 cm. Hold Shift for 25 cm. Space plays or pauses.</p>
  <p>The field image is a calibrated reference. Only obstacles and fuel you place are active. The example uses two approximate hub envelopes and two practice obstacles. Bumps and other field rules are not modeled.</p>
  <p><b>Trajectory</b> plays the timed Bézier profile. Click or drag the graph to inspect a time. The speed color uses brighter tones at higher speeds. Use the layers menu to inspect the original seed, control handles and clearance.</p>
  <p>Click <b>ms solve</b> for 100 local planning trials. Choose Target choice under Replay for a synthetic crossing, or open a kitbot WPILOG and select <b>Log timing</b> to compare planning, loop time and camera age.</p>
  <p><b>A* search</b> reveals actual expanded cells over 3.2 display seconds. A clear line skips the grid. The inspector shows elapsed solver time.</p>
  <p><b>Replay</b> plays a recorded desktop trial or opens a kitbot WPILOG from your disk. Re-select Replay for the example.</p>
  <p><b>Robot</b> passively shows telemetry. Use <b>Watch Kitbot.command</b> or, from the planner folder on the laptop, run <code>./tools/robot_bridge.py --server 10.10.86.2</code> when connected. The feed expires after 250 ms, and routes expire sooner. <b>Review last 10 s</b> opens a paused copy in Replay. Choose Robot to return to live data.</p>
  <p><b>Field Lab</b> offers additional map and scenario tools. Open the field menu here to load PNG, JPEG or WebP with measured corners or Choreo metadata. Import PathPlanner settings with the folder next to your robot profile.</p>`);
$('why').onclick=()=>{
  const rows=plan?.comparison||[];
  modal('Compare fuel targets',`
    <div id="comparison"></div>
    <p>Each row starts at a different ball. Nearby balls can count toward more than one alternative. Choose a number to highlight its location.</p>
    <p><b>Value per second</b> divides a patch’s weighted count by estimated travel time, including acceleration, turning and detours. Extra balls count at 90%, up to capacity. ETA includes a 0.45 s approach allowance. The current motion profile determines travel time.</p>
    <p><b>Best case</b> uses straight-line travel. Even that optimistic estimate can’t beat the chosen route, so A* skipped it. A search limit means the budget ran out. An unavailable approach is too close, obstructed or outside the floor.</p>
    <p>The editor assigns 95% confidence and 2.5 cm uncertainty to every marker. These are hypothetical positions. The kitbot uses measured observations and gives its current target a 12% preference.</p>`);
  if(!rows.length){
    $('comparison').textContent='Place fuel on the floor and let the planner finish to compare targets.';
    return;
  }
  const results=document.createElement('table');
  results.innerHTML='<thead><tr><th>Fuel</th><th>Balls</th><th>Travel</th><th>ETA</th><th>Value/s</th><th>Result</th></tr></thead>';
  const body=results.createTBody();
  const order=[...rows].sort((a,b)=>Number(b.id===plan.id)-Number(a.id===plan.id)||b.rate-a.rate);
  for(const data of order){
    const row=body.insertRow(), chosen=data.id===plan.id, bound=['BOUND','LIMIT'].includes(data.status);
    const select=document.createElement('button');
    select.textContent='#'+data.id;
    select.setAttribute('aria-label','Highlight fuel '+data.id);
    select.onclick=()=>{
      $('dialog').close();selected='ball'+(data.id-1);editor();setTool('move');canvas.focus();
    };
    row.insertCell().append(select);
    if(chosen)row.className='winner';
    const show=data.eta>0;
    const code={CHECKED:'Checked',LIMIT:'Limit',BOUND:'Best case',UNAVAILABLE:'Unavailable',NO_PATH:'No route'};
    for(const field of [data.count||'—',show?(bound?'≥':'')+fmt(data.length)+' m':'—',
        show?(bound?'≥':'')+fmt(data.eta,1)+' s':'—',show?(bound?'≤':'')+fmt(data.rate,3):'—',
        chosen?'Chosen':code[data.status]||pretty(data.status)])row.insertCell().textContent=field;
  }
  $('comparison').append(results);
};
