'use strict';
// A local solve includes target choice, path search and motion timing. It is
// intentionally distinct from the browser's round trip and the WPILOG clocks.
class TimingLog {
  #channels=new Map(); #source='';
  #values={planner:[],cycle:[],decision:[],period:[],frame:[],age:[],command:[]};
  #accepted=0; #late=0; #dropped=0; #prev=null; #cycles=0; #view;
  constructor(bytes){this.#view=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength)}
  wants(name){return name==='/Kitbot/PlannerTimingV1'||name==='/Kitbot/CycleTimingV1'||name==='/Kitbot/TimingSource'}
  type(name){return name.endsWith('/TimingSource')?'string':'double[]'}
  add(id,name){this.#channels.set(id,this.type(name)==='string'?'source':name.endsWith('/PlannerTimingV1')?'planner':'cycle')}
  remove(id){this.#channels.delete(id)}
  accept(id,at,length){
    const channel=this.#channels.get(id);
    if(!channel)return;
    if(channel==='source'){
      check(length<=32,'Invalid timing source.');
      const source=new TextDecoder().decode(new DataView(this.#view.buffer,this.#view.byteOffset+at,length));
      check(!this.#source||this.#source===source,'Timing sources changed. Use one session at a time.');
      this.#source=source;
      return;
    }
    const v=this.#values,planner=channel==='planner',n=planner?5:10;
    check(length===8*n,'Incorrect timing sample length.');
    const a=[];
    for(let i=0;i<n;i++){
      const x=this.#view.getFloat64(at+i*8,true);
      check(Number.isSafeInteger(x)&&x>=-1,'Invalid timing value.');
      a.push(x);
    }
    check(a[0]===1,'Unknown timing version.');
    if(planner){
      check(v.planner.length<120000&&a[1]>0&&a[2]>=0&&a[3]>=0&&a[3]<=a[1]&&[0,1].includes(a[4]),
        'Invalid or oversized planner timing record.');
      const prior=this.#prev;
      if(prior){
        check(a[1]>prior[1]&&a[3]>=prior[3]&&a[3]-prior[3]<=a[1]-prior[1],
          'Planner counts moved backwards. Use one boot per log.');
        this.#dropped+=a[1]-prior[1]-1;
        this.#late+=a[3]-prior[3];
      }else this.#late+=a[1]===1?a[3]:Number(a[2]>=16000);
      this.#prev=a;this.#accepted+=a[4];
      v.planner.push(a[2]/1000);
    }else{
      check(++this.#cycles<=120000&&a[1]>=0&&a[2]>=0&&a[3]>=a[2]&&[0,1].includes(a[7])&&
        a[8]<=2&&[0,1].includes(a[9])&&a[9]<=a[7],'Invalid or oversized cycle timing record.');
      if(a[1]>0)v.period.push(a[1]/1000);
      v.decision.push(a[2]/1000);v.cycle.push(a[3]/1000);
      if(a[4]>=0)v.frame.push(a[4]/1000);
      if(a[5]>=0)v.age.push(a[5]/1000);
      if(a[9]&&a[6]>=0)v.command.push(a[6]/1000);
    }
  }
  finish(){
    const v=this.#values;
    return v.planner.length||v.cycle.length
      ?{v,source:this.#source,accepted:this.#accepted,late:this.#late,dropped:this.#dropped}:null;
  }
}
function timingTable(rows){
  const root=$('timingRows');root.replaceChildren();
  for(const [key,values] of rows){
    if(!values.length)continue;
    const sorted=values.slice().sort((a,b)=>a-b);
    const percentile=x=>fmt(sorted[Math.ceil(x*sorted.length)-1],2);
    const tr=root.insertRow();
    for(const val of [key,sorted.length,...[.5,.95,.99,1].map(percentile)])tr.insertCell().textContent=val;
  }
}
function timingChart(a,b=[],width=a.length){
  const box=$('timingGraph'),W=528,H=148,L=32,R=460,top=14,bottom=127;
  // Peak per pixel keeps an isolated slow solve visible even on long recordings.
  const max=values=>values.reduce((x,y)=>Math.max(x,y),0);
  const ceiling=Math.ceil(Math.max(max(a),max(b),21)/5)*5;
  const y=x=>bottom-(bottom-top)*x/ceiling;
  const canvas=box.getContext('2d');
  canvas.setTransform(2,0,0,2,0,0);canvas.clearRect(0,0,W,H);
  canvas.font='11px -apple-system,BlinkMacSystemFont,Segoe UI,sans-serif';
  canvas.textBaseline='middle';
  function rule(level,label,color,limit=false){
    const Y=y(level);
    canvas.strokeStyle=color;canvas.fillStyle=limit?color:'#babbca';
    canvas.setLineDash(limit?[4,4]:[]);
    canvas.beginPath();canvas.moveTo(L,Y);canvas.lineTo(R,Y);canvas.stroke();
    canvas.textAlign=limit?'left':'right';canvas.fillText(label,limit?R+7:L-6,Y);
  }
  rule(0,'0','#393b45');rule(ceiling,ceiling>=1000?'ms':String(ceiling),'#393b45');
  rule(20,'20 ms','#f0aa6c',true);
  if(y(16)-y(20)>12)rule(16,'16 ms','#b9abc7',true);
  canvas.setLineDash([]);canvas.lineWidth=1.7;
  function series(values,color){
    if(!values.length)return;
    const bins=Math.min(width,R-L),peaks=[];
    for(let i=0;i<values.length;i++){
      const k=Math.floor(i*bins/width);
      peaks[k]=Math.max(peaks[k]||0,values[i]);
    }
    canvas.strokeStyle=color;canvas.fillStyle=color;canvas.beginPath();
    for(let i=0;i<peaks.length;i++){
      const x=L+i*(R-L)/Math.max(1,bins-1);
      if(i===0)canvas.moveTo(x,y(peaks[i]));else canvas.lineTo(x,y(peaks[i]));
      if(peaks.length===1)canvas.fillRect(x-2,y(peaks[i])-2,4,4);
    }
    canvas.stroke();
  }
  series(b,'#a8a6ff');series(a,'#62d5b8');
  canvas.fillStyle='#babbca';canvas.textAlign='left';canvas.fillText('1',L,139);
  canvas.textAlign='right';canvas.fillText(String(width),R,139);
}
function timingModal(title,desktop){
  modal(title,'<section id="timing">'+
    '<div class="row"><b id="timingName"></b><span id="timingCount"></span></div>'+
    '<canvas id="timingGraph" width="1056" height="296" role="img" aria-label="Milliseconds by request, summarized in the table"></canvas>'+
    '<div class="row timingKey"><span>Planner</span>'+(desktop?'<span>Browser round trip</span>':'')+'</div>'+
    '<div class="timingScroll"><table><thead><tr><th>Time (ms)</th><th>Count</th><th>p50</th><th>p95</th><th>p99</th><th>Max</th></tr></thead><tbody id="timingRows"></tbody></table></div>'+
    '<p id="timingResult" role="status"></p><p id="timingNote"></p>'+
    (desktop?'<button id="rerun" class="primary">Run again</button>':'')+'</section>');
  $('timingName').textContent=desktop?names[project]:replayName;
}
function recordedTiming(){
  const {v,source,accepted,late,dropped}=replayTiming;
  const simulated=source==='DESKTOP_SYNTHETIC';
  timingModal(simulated?'Desktop test timing':source==='ROBORIO'?'roboRIO log timing':'Imported log timing',false);
  setText('timingCount',v.cycle.length+' cycles');
  if(v.planner.length)timingChart(v.planner);
  else{
    $('timingGraph').hidden=true;
    document.querySelector('.timingKey').hidden=true;
  }
  timingTable([['Planner',v.planner],['Robot code',v.cycle],['To decision',v.decision],
    ['Loop interval',v.period],['Latest image age',v.frame],['Plan age',v.age],['Image to command',v.command]]);
  setText('timingResult',v.planner.length?
    accepted+' plans selected · '+late+' deadline misses · '+v.planner.filter(t=>t>=20).length+' solves ≥20 ms'+
    (dropped?' · '+dropped+' missing results':''):'No planner completions recorded.');
  setText('timingNote',simulated?
    'Synthetic desktop drive and camera clocks. Only planner time was measured. The 40 ms camera age and 20 ms loop interval are test inputs. No hardware was connected.':
    'Robot code covers periodic work through telemetry. Image to command uses the source exposure of each applied approach command. It excludes motor response. Empty channels are omitted.');
}
$('millis').onclick=()=>{
  if(tab==='replay'&&replayTiming)return recordedTiming();
  if(!isPlan()||!plan||pending||queued)return;
  const {map,...input}=scene;
  const snapshot=structuredClone(input),trials=100;
  timingModal('Planner benchmark',true);
  const rerun=$('rerun');
  setText('timingNote','One hundred consecutive requests for this layout on this computer. Planner includes route selection and trajectory generation. Round trip includes local HTTP, diagnostics and curve decoding. Drawing, camera capture and robot I/O are excluded.');
  const active=()=>$('dialog').open&&rerun.isConnected;
  rerun.onclick=async()=>{
    const solver=[],roundTrip=[];
    let successes=0,timeout=0;
    rerun.disabled=true;
    $('timingResult').className='';
    setText('timingCount','0 / '+trials);
    setText('timingResult','Running on this computer…');
    timingTable([]);timingChart([],[],trials);
    try{
      for(let i=1;i<=trials&&active();i++){
        const start=performance.now();
        const r=await api('solve',snapshot);
        if(!active())return;
        if(r.motion)MotionPreview.create(r.motion);
        roundTrip.push(performance.now()-start);
        solver.push(r.ms);
        successes+=Number(r.status==='SUCCESS');
        timeout+=Number(r.status==='TIMEOUT');
        if(i===1||i%5===0){
          setText('timingCount',i+' / '+trials);
          timingChart(solver,roundTrip,trials);
          timingTable([['Planner',solver],['Round trip',roundTrip]]);
        }
      }
      if(!active())return;
      const fast=solver.filter(t=>t<20).length;
      setText('timingResult',fast+' of '+trials+' solves under 20 ms · '+successes+' valid routes · '+timeout+' timeouts');
      $('timingResult').className=fast===trials&&!timeout?'':'error';
    }catch(e){
      if(active())setText('timingResult','Test stopped. '+e.message);
    }finally{
      if(active())rerun.disabled=false;
    }
  };
  rerun.onclick();
};
