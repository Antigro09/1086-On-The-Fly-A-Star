'use strict';

// Sample the same constant-acceleration intervals as the Java follower. All
// internal angles stay in radians. Only the plot/labels convert to degrees.
const series=[
  ['Velocity','m/s','#b7b6ff',p=>p.speed_mps],
  ['Acceleration','m/s²','#61d4bb',p=>p.total_acceleration_mps2],
  ['Angular vel.','°/s','#f4b060',p=>p.omega_radps*degree],
  ['Angular accel.','°/s²','#ee91c4',p=>p.alpha_radps2*degree]
];
const axes=[true,true,false,false];
const plot=$('chart'),pen=plot.getContext('2d');
let plotData=[],bounds,plotDrag;
const labels=series.map(([text,unit],i)=>{
  const button=document.createElement('button');
  button.setAttribute('aria-label','Plot '+text.toLowerCase());
  button.title=text+' ('+unit+')';
  button.setAttribute('aria-pressed',axes[i]);
  button.innerHTML='<b></b><span></span><output></output>';
  button.querySelector('span').textContent=text;
  button.onclick=()=>{
    if(axes.filter(Boolean).length===1&&axes[i])return;
    axes[i]=!axes[i];
    button.setAttribute('aria-pressed',axes[i]);drawSoon();
  };
  $('legend').append(button);
  return button.lastElementChild;
});
const modules=['FL','FR','BL','BR'];
const forceRows=modules.map(name=>{
  const row=$('forceTable').tBodies[0].insertRow();
  row.insertCell().textContent=name;
  return modules.map(()=>row.insertCell());
});
function surface(node){
  const w=node.clientWidth,h=node.clientHeight,dpr=Math.min(3,devicePixelRatio||1);
  if(node.width!==Math.round(w*dpr)||node.height!==Math.round(h*dpr)){
    node.width=Math.round(w*dpr);node.height=Math.round(h*dpr);
  }
  const g=node.getContext('2d');
  g.setTransform(dpr,0,0,dpr,0,0);g.clearRect(0,0,w,h);
  return {w,h,g};
}
function dynamics(p){
  const m=scene.model,t=plan.motion;
  const k=profile.curves.length?MotionPreview.curvature(profile.curves[p.segment],p.u):0;
  const c=Math.cos(p.tangent_rad),s=Math.sin(p.tangent_rad);
  const an=p.speed_mps*p.speed_mps*k,at=p.acceleration_mps2;
  const ax=at*c-an*s,ay=at*s+an*c;
  const yaw=p.heading_rad,omega=p.omega_radps,alpha=p.alpha_radps2;
  const turn=m.inertia*alpha/(m.wheelbase**2+m.track**2);
  const wheels=modules.map((_,i)=>{
    const x=(i<2?1:-1)*m.wheelbase/2,y=(i%2===0?1:-1)*m.track/2;
    const rx=Math.cos(yaw)*x-Math.sin(yaw)*y,ry=Math.sin(yaw)*x+Math.cos(yaw)*y;
    const speed=Math.hypot(p.vx_mps-omega*ry,p.vy_mps+omega*rx);
    const fx=m.mass*ax/4-turn*ry,fy=m.mass*ay/4+turn*rx;
    const force=Math.hypot(fx,fy),amps=t.idle_amps+force*t.amps_per_n;
    return [speed,force,amps,amps*t.resistance+speed*t.volts_per_mps,fx,fy];
  });
  return {k,ax,ay,wheels};
}
function preparePlot(){
  plotData=[];
  if(!profile)return;
  const T=profile.duration;
  // Include both one-sided acceleration values at switches, even for
  // maneuvers shorter than a 20 ms robot cycle.
  const times=new Set(profile.samples.map(s=>s.time_s));
  for(let i=0;i<=240;i++)times.add(i*T/240);
  for(let i=1;i<profile.samples.length;i++){
    const a=profile.samples[i-1],b=profile.samples[i];
    if(Math.abs(a.acceleration_mps2-b.acceleration_mps2)>1e-4||
        Math.abs(a.omega_radps-b.omega_radps)>1e-4)
      times.add(b.time_s-Math.min(1e-7,(b.time_s-a.time_s)/3));
  }
  for(const time of Array.from(times).sort((a,b)=>a-b)){
    const p=MotionPreview.sampleAt(profile,time);
    plotData.push([time,...series.map(s=>s[3](p))]);
  }
  labels.forEach((x,i)=>{
    const value=Math.max(...plotData.map(row=>Math.abs(row[i+1])));
    x.parentElement.title=series[i][0]+' · peak '+fmt(value,i<2?2:1)+' '+series[i][1]+' · click to toggle';
  });
}
function displaySample(){
  latest=profile&&isPlan()&&!searchMode()?MotionPreview.sampleAt(profile,clock):null;
  labels.forEach((label,i)=>{
    const s=series[i];
    label.textContent=(latest?fmt(s[3](latest),i<2?2:1):'—')+' '+s[1];
  });
  if($('modules').open){
    const data=latest?dynamics(latest):null;
    forceRows.forEach((row,i)=>row.forEach((cell,j)=>cell.textContent=data?fmt(data.wheels[i][j],j===0?2:1):'—'));
    setText('moduleNote',data?'Drive ceiling '+fmt(plan.motion.speed_cap)+' m/s. Force ceiling '+fmt(plan.motion.force_n,1)+' N per wheel before voltage derating.':'No active motion sample.');
  }
}
$('modules').ontoggle=()=>drawSoon();
function scaleFor(max){
  if(max<1e-6)return 1;
  const step=10**Math.floor(Math.log10(max));
  return Math.ceil(max/step*2-1e-6)*step/2;
}
function plotChart(){
  if(!isPlan()||$('plotArea').hidden||drag?.started)return;
  const {w,h}=surface(plot);
  if(w<100||h<30)return;
  const visible=axes.map((on,i)=>on?i:-1).filter(i=>i>=0);
  const left=visible.some(i=>i<2),right=visible.some(i=>i>=2);
  const x0=left?32:10,W=w-x0-(right?52:20),y0=10,H=h-y0-21;
  bounds={x0,W};
  const caps=[0,0];let signed=false;
  if(profile)for(const row of plotData)for(const i of visible){
    const v=row[1+i],a=i<2?0:1;
    caps[a]=Math.max(caps[a],Math.abs(v));if(v<-1e-7)signed=true;
  }
  const limits=caps.map(scaleFor);
  const px=t=>x0+W*t/Math.max(.000001,profile?.duration||0);
  const py=(v,index)=>y0+H*(1-v/limits[index<2?0:1])/(signed?2:1);
  pen.font='11px -apple-system, BlinkMacSystemFont, sans-serif';
  pen.textBaseline='middle';pen.lineWidth=1;
  function line(x,y,xx,yy,color){
    pen.beginPath();pen.moveTo(x,y);pen.lineTo(xx,yy);pen.strokeStyle=color;pen.stroke();
  }
  const rows=H<65?2:4;
  for(let j=0;j<=rows;j++){
    const y=Math.round(y0+H*j/rows)+.5;
    const n=1-j/rows*(signed?2:1);
    line(x0,y,x0+W,y,n===0?'#50515c':'#313239');
    pen.fillStyle='#a4a6b4';
    pen.textAlign='right';
    if(left)pen.fillText(+(n*limits[0]).toFixed(2),x0-7,y);
    pen.textAlign='left';
    if(right)pen.fillText(+(n*limits[1]).toFixed(1)+'°',x0+W+7,y);
  }
  if(!profile||!profile.duration||searchMode()){
    pen.textAlign='center';pen.fillStyle='#abaebe';
    pen.fillText(searchMode()?'A* search · switch to Trajectory for motion data':profile?'Stationary pose':'No trajectory',w/2,h/2);return;
  }
  const T=profile.duration,intervals=Math.max(3,Math.min(14,Math.floor(W/88)));
  pen.textAlign='center';
  for(let j=0;j<=intervals;j++){
    const t=j*T/intervals,x=px(t);
    line(Math.round(x)+.5,y0,Math.round(x)+.5,y0+H,'#2a2b32');
    pen.fillStyle='#a4a6b4';pen.fillText(fmt(t,2)+' s',x,h-8);
  }
  for(const i of visible.toReversed()){
    pen.beginPath();
    for(const row of plotData)pen.lineTo(px(row[0]),py(row[i+1],i));
    pen.lineJoin='round';pen.strokeStyle=series[i][2];pen.lineWidth=i===0?2:1.45;pen.stroke();
    if(i===0){
      pen.lineTo(x0+W,py(0,i));pen.lineTo(x0,py(0,i));pen.closePath();
      const gradient=pen.createLinearGradient(0,y0,0,y0+H);
      gradient.addColorStop(0,'#aaaaff22');gradient.addColorStop(1,'#aaaaff03');
      pen.fillStyle=gradient;pen.fill();
    }
  }
  if(!latest)return;
  const at=px(clock);
  pen.lineWidth=1;line(at,y0-4,at,y0+H+3,'#e5e4fa');
  for(const i of visible){
    const y=py(series[i][3](latest),i);
    pen.beginPath();pen.arc(at,y,3.4,0,TAU);pen.fillStyle=series[i][2];pen.fill();
    pen.strokeStyle='#18191f';pen.stroke();
  }
}
function plotSeek(e){
  if(!profile||!bounds||searchMode())return;
  const x=e.clientX-plot.getBoundingClientRect().left;
  stop();seek((x-bounds.x0)/bounds.W*profile.duration);
}
plot.onpointerdown=e=>{plotDrag=e.pointerId;plot.setPointerCapture(e.pointerId);plotSeek(e)};
plot.onpointermove=e=>{if(e.pointerId===plotDrag)plotSeek(e)};
plot.onlostpointercapture=()=>{plotDrag=null};
$('graphToggle').onclick=()=>{
  const on=$('plotArea').hidden;
  $('plotArea').hidden=!on;$('graphToggle').setAttribute('aria-pressed',on);
  drawSoon();
};
$('csv').onclick=()=>{
  if(!profile||!isPlan())return;
  const tail=['speed_mps','force_n','current_a','voltage_v','fx_n','fy_n'];
  const keys=['time_s','distance_m','x_m','y_m','heading_rad','speed_mps','vx_mps','vy_mps','acceleration_mps2','total_acceleration_mps2','omega_radps','alpha_radps2'];
  const lines=[[...keys,'curvature_per_m','ax_mps2','ay_mps2',...modules.flatMap(id=>tail.map(k=>id+'_'+k))].join(',')];
  const count=Math.ceil(profile.duration/.02);
  if(count>30000){show('Export is limited to ten minutes.');return}
  for(let i=0;i<=count;i++){
    const p=MotionPreview.sampleAt(profile,Math.min(i*.02,profile.duration)),d=dynamics(p);
    lines.push([...keys.map(k=>p[k]),d.k,d.ax,d.ay,...d.wheels.flat()].map(n=>n.toFixed(8)).join(','));
  }
  download(lines.join('\n')+'\n','text/csv',names[project]+'.csv');
};
