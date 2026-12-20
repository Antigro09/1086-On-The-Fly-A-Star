'use strict';

function drawSoon(){
  if(dirty)return;dirty=true;
  requestAnimationFrame(()=>{dirty=false;displaySample();draw();plotChart()});
}
function local(p){return {x:view.ox+p.x*view.s,y:view.oy-p.y*view.s}}
function eventPoint(e){
  const rect=canvas.getBoundingClientRect();
  return {x:(e.clientX-rect.left-view.ox)/view.s,y:(view.oy-e.clientY+rect.top)/view.s};
}
function dot(p,r,fill,stroke,width=1){
  ctx.beginPath();ctx.arc(p.x,p.y,r,0,TAU);
  if(fill){ctx.fillStyle=fill;ctx.fill()}
  if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=width;ctx.stroke()}
}
function line(a,b,color,width=1){
  ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();
}
function label(text,x,y,color,size=11){
  ctx.fillStyle=color;ctx.textBaseline='middle';ctx.textAlign='center';
  ctx.font=size+'px -apple-system,BlinkMacSystemFont,sans-serif';ctx.fillText(text,x,y);
}
function fieldMap(f,w,h){
  // Apply the image's pixel-to-playable-field transform only here.
  // Every overlay, hit test and drag uses exactly the same metric transform.
  const map=f.map,img=map&&$('art').checked?images.get(map.key)?.img:null;
  const compact=w<610;
  const sx=img?f.w/(map.x2-map.x1):0,sy=img?f.h/(map.y2-map.y1):0;
  const left=img?sx*map.x1:0,top=img?sy*map.y1:0;
  const mw=img?img.naturalWidth*sx:f.w,mh=img?img.naturalHeight*sy:f.h;
  const s=Math.min((w-(compact?12:40))/mw,(h-(compact?32:42))/mh)*zoom;
  if(s<=0){view=null;return}
  const x=(w-mw*s)/2+panX,y=(h-mh*s)/2+panY;
  view={s,ox:x+s*left,oy:y+s*(top+f.h),width:f.w*s,height:f.h*s};
  const {ox,oy,width,height}=view;
  if(img){
    ctx.save();
    ctx.imageSmoothingEnabled=true;ctx.imageSmoothingQuality='high';
    ctx.drawImage(img,x,y,mw*s,mh*s);
    ctx.fillStyle=map.type==='season'?'#10111c50':'#10111c27';
    ctx.fillRect(x,y,mw*s,mh*s);ctx.restore();
  }else{
    ctx.fillStyle='#1d1f26';ctx.fillRect(ox,oy-height,width,height);
    ctx.lineWidth=1.4;ctx.strokeStyle='#999ba6';ctx.strokeRect(ox,oy-height,width,height);
  }
  for(let axis=0;axis<2;axis++){
    const limit=axis?f.h:f.w;
    for(let i=0;i<=limit;i++){
      const a=local(axis?{x:0,y:i}:{x:i,y:0}),b=local(axis?{x:f.w,y:i}:{x:i,y:f.h});
      if($('grid').checked)line(a,b,img?'#fff3':'#434652');
      if(!img||$('grid').checked){
        const dx=axis?-1:0,dy=axis?0:1;
        line(a,{x:a.x+4*dx,y:a.y+4*dy},'#9296a6');
        if(s>=28&&(!axis||i))label(i,a.x+dx*12,a.y+dy*13,'#b1b4bf',10);
      }
    }
  }
}
function obstacle(o,index,radius,f){
  const p=local(o),r=o.r*view.s,selectedBlock=isPlan()&&selected==='block'+index;
  const onHub=f.map?.type==='season'&&Math.abs(Math.min(Math.abs(o.x-4.62),Math.abs(o.x-11.92)))<.06&&Math.abs(o.y-4.035)<.06;
  ctx.save();ctx.translate(p.x,p.y);
  if($('margin').checked){
    const outer=(o.r+radius)*view.s;
    ctx.beginPath();ctx.roundRect(-outer,-outer,2*outer,2*outer,radius*view.s);
    ctx.fillStyle='#ff8d731e';ctx.fill();ctx.setLineDash([5,4]);
    ctx.strokeStyle='#ffab91cd';ctx.lineWidth=1;ctx.stroke();ctx.setLineDash([]);
  }
  const color=selectedBlock?'#fff':o.dynamic?'#ffd697':'#ff9b80';
  // The planner surrounds each observed disk with its conservative square envelope.
  ctx.beginPath();ctx.rect(-r,-r,r*2,r*2);
  ctx.fillStyle=onHub?'#fa79542a':'#572926bd';ctx.fill();
  ctx.strokeStyle=onHub&&!selectedBlock?'#ffb19399':color;ctx.lineWidth=selectedBlock?2:1.35;
  ctx.stroke();ctx.clip();
  if(!onHub||selectedBlock)for(let x=-r*3;x<r;x+=8)
    line({x,y:r},{x:x+2*r,y:-r},'#ff9a785e',1.1);
  if(selectedBlock)dot({x:0,y:0},3,'white','#16171c');
  ctx.restore();
}
function fuel(o,i,active){
  const p=local(o),r=Math.max(4,view.s*.075);
  dot(p,r,'#ffd545','#362d17',1.3);
  if(active||isPlan()&&selected==='ball'+i)dot(p,r+3,null,active?'#fff4a9':'white',1.8);
}
function chassis(f,pose,color,kind){
  const p=local(pose),w=f.length*view.s/2,h=f.width*view.s/2;
  const live=kind==='current',ghost=kind==='ghost';
  ctx.save();ctx.translate(p.x,p.y);ctx.rotate(-pose.a);
  if(!ghost&&$('margin').checked)dot({x:0,y:0},(Math.hypot(f.length,f.width)/2+f.pad+.04)*view.s,'#e4ebff0f','#e4ebff88');
  ctx.lineJoin='round';
  ctx.beginPath();ctx.roundRect(-w,-h,2*w,2*h,Math.min(3,w/3));
  ctx.fillStyle=live?'#22212ae0':'#1a1a2766';ctx.fill();
  ctx.strokeStyle='#14141ee0';ctx.lineWidth=ghost?2:4;ctx.stroke();
  ctx.strokeStyle=color;ctx.lineWidth=ghost?1:2;ctx.stroke();
  if(!ghost){
    for(const a of [-1,1])for(const b of [-1,1])
      dot({x:a*w*.74,y:b*h*.74},clamp(w*.09,1.4,4),color);
    dot({x:0,y:0},clamp(w*.22,4.6,9),live?'white':color,'#111522',1.6);
    ctx.fillStyle=color;ctx.strokeStyle='#111522';ctx.lineWidth=1.5;
    ctx.beginPath();ctx.moveTo(w+8,0);ctx.lineTo(w-3,-6);ctx.lineTo(w-3,6);ctx.closePath();
    ctx.fill();ctx.stroke();
  }
  ctx.restore();
}
function trace(r){
  if(!isPlan()||!r?.trace?.length||!($('cells').checked||searchMode()))return;
  const c=r.cell*view.s;
  ctx.fillStyle='#e2d1ff4a';
  for(let i=0;i<traceCursor;i++){
    const id=r.trace[i],x=view.ox+(id%r.cols)*c,y=view.oy-(1+Math.floor(id/r.cols))*c;
    ctx.fillRect(x,y,c-.3,c-.3);
  }
}
function polyline(points,color,width,dashed=false){
  if(points.length<2)return;
  ctx.save();ctx.beginPath();
  for(const [x,y] of points){const p=local({x,y});ctx.lineTo(p.x,p.y)}
  if(dashed)ctx.setLineDash([4,5]);
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.lineJoin='round';ctx.lineCap='round';ctx.stroke();ctx.restore();
}
function colorFor(p){
  const m=scene.model;
  const a={speed:p.speed_mps/m.maxSpeed,accel:p.total_acceleration_mps2/m.maxAcceleration,
    omega:Math.abs(p.omega_radps)/m.maxOmega,progress:p.distance_m/Math.max(.01,profile.length)}[$('color').value];
  if(a==null)return '#d0ceff';
  const n=clamp(a,0,1);
  return 'hsl('+(257-104*n)+' 96% '+(80-15*n)+'%)';
}
function curvePath(c){
  const vertices=[c.p0,c.p1,c.p2,c.p3].map(p=>local({x:p.x_m,y:p.y_m}));
  const [a,b,d,e]=vertices;
  ctx.moveTo(a.x,a.y);ctx.bezierCurveTo(b.x,b.y,d.x,d.y,e.x,e.y);
  return vertices;
}
function bezier(){
  if(!profile?.curves.length)return;
  ctx.save();ctx.lineJoin='round';ctx.lineCap='round';ctx.beginPath();
  profile.curves.forEach(curvePath);
  ctx.strokeStyle='#11111bda';ctx.lineWidth=6.4;ctx.stroke();
  const groups=profile.curves.map(()=>[]);
  for(const p of profile.samples)groups[p.segment].push(p);
  ctx.lineWidth=3.6;
  for(const [i,c] of profile.curves.entries()){
    ctx.beginPath();
    const [a,,,d]=curvePath(c);
    const gradient=ctx.createLinearGradient(a.x,a.y,d.x,d.y);
    const sample=groups[i],previous=groups[i-1]?.at(-1);
    const dx=d.x-a.x,dy=d.y-a.y;
    if(previous)gradient.addColorStop(0,colorFor(previous));
    for(const p of sample){
      const q=local({x:p.x_m,y:p.y_m});
      const u=((q.x-a.x)*dx+(q.y-a.y)*dy)/Math.max(1e-8,dx*dx+dy*dy);
      gradient.addColorStop(clamp(u,0,1),colorFor(p));
    }
    ctx.strokeStyle=gradient;ctx.stroke();
  }
  if($('points').checked){
    for(const c of profile.curves){
      const [a,b,d,e]=curvePath(c);
      for(const [p,q] of [[a,b],[e,d]]){
        line(p,q,'#ecebff',1.3);
        dot(p,5,'#c3bbff','#171629',1.5);
        dot(q,3,'#ffce7e','#171629',1.3);
      }
    }
  }
  if($('steps').checked){
    for(let t=.5;t<profile.duration;t+=.5){
      const p=MotionPreview.sampleAt(profile,t);
      chassis(scene,{x:p.x_m,y:p.y_m,a:p.heading_rad},'#e2ddffb0','ghost');
    }
  }
  ctx.restore();
}
function draw(){
  const {w,h}=surface(canvas);
  if(!w||!h)return;
  const {field:f,result:r}=current();
  if(!f){
    view=null;const center={x:w/2,y:h/2};
    if(r?.pixels){
      const target={x:center.x*(1+.9*r.dx),y:center.y*(1+.85*r.dy)};
      dot(center,24,null,'#878da6');line(center,target,'#adaeca');
      dot(target,11,'#f3cc47','#ffe69c',2);
    }else label(tab==='robot'?robot?'Waiting for detections':'Waiting for robot data':'Loading recording',w/2,h/2,'#bbbcc7',14);
    return;
  }
  fieldMap(f,w,h);if(!view)return;
  const {ox,oy,width,height,s}=view;
  const radius=Math.hypot(f.length,f.width)/2+f.pad+.04;
  const partial=searchMode()&&traceCursor<(r?.trace.length||0);
  ctx.save();ctx.beginPath();ctx.rect(ox,oy-height,width,height);ctx.clip();
  trace(r);
  if(tab==='replay'&&cursor>0){
    const path=[];
    for(let k=Math.max(0,cursor-1600);k<=cursor;k++){
      const p=replay[k].start;
      if(!p){path.length=0;continue}
      path.push([p.x,p.y]);
    }
    polyline(path,'#ffbb70',2);
  }
  f.blocks.forEach((o,i)=>obstacle(o,i,radius,f));
  const target=f.balls.find((b,i)=>(b.id??i+1)===r?.id);
  const chosen=!partial&&target&&r?.path.length;
  if(chosen){
    const p=local(target),q=local({x:r.path.at(-1)[0],y:r.path.at(-1)[1]});
    ctx.setLineDash([3,4]);line(p,q,'#fff4bf',1.6);ctx.setLineDash([]);
    dot(p,s*.42,'#fbdf5418','#ffec8a',1.2);
  }
  if(isPlan()){
    if(!partial){
      if($('seed').checked&&r?.path)polyline(r.path,'#f6f2fc',1.35,true);
      if(!profile&&pendingCurve&&drag?.started){
        ctx.save();ctx.beginPath();pendingCurve.curves.forEach(curvePath);
        ctx.strokeStyle='#babafa98';ctx.lineWidth=3;ctx.stroke();ctx.restore();
      }
      bezier();
      if($('feedback').checked&&r?.motion?.feedback)
        polyline(r.motion.feedback.poses.map(p=>[p[1],p[2]]),'#ffb869',2,true);
    }
    const end=profile?.samples.at(-1);
    const goal=f.auto?end&&!partial?{x:end.x_m,y:end.y_m,a:end.heading_rad}:null:f.goal;
    if(goal)chassis(f,goal,'#ff767e','goal');
  }else if(r?.path)polyline(r.path,'#9eecdc',3);
  f.balls.forEach((o,i)=>fuel(o,i,chosen&&o===target));
  if(f.start)chassis(f,f.start,'#73e898','start');
  if(latest&&clock>0)
    chassis(f,{x:latest.x_m,y:latest.y_m,a:latest.heading_rad},'#f8f8ff','current');
  if(isPlan()&&['start','goal'].includes(selected)&&f[selected]&&(!f.auto||selected==='start')){
    const pose=f[selected],p=local(pose);
    const n=f.length*s/2+19;
    const handle={x:p.x+Math.cos(pose.a)*n,y:p.y-Math.sin(pose.a)*n};
    line(p,handle,'#ffffffaa');dot(handle,4,'#fafaff','#181922',1.2);
  }
  ctx.restore();
}
function resetZoom(){zoom=1;panX=panY=0;setText('fit','100%');drawSoon()}
function zoomTo(amount,x=canvas.clientWidth/2,y=canvas.clientHeight/2){
  const next=clamp(amount,1,6),ratio=next/zoom;
  panX=next===1?0:panX*ratio+(x-canvas.clientWidth/2)*(1-ratio);
  panY=next===1?0:panY*ratio+(y-canvas.clientHeight/2)*(1-ratio);
  zoom=next;setText('fit',Math.round(zoom*100)+'%');drawSoon();
}
$('fit').onclick=resetZoom;$('out').onclick=()=>zoomTo(zoom/1.25);$('in').onclick=()=>zoomTo(zoom*1.25);
canvas.onwheel=e=>{
  e.preventDefault();const b=canvas.getBoundingClientRect();
  zoomTo(zoom*Math.exp(-e.deltaY*.002),e.clientX-b.left,e.clientY-b.top);
};
function headingHandle(p){
  if(!isPlan()||!['start','goal'].includes(selected))return false;
  const o=chosen(),n=scene.length/2+19/view.s;
  return o&&Math.hypot(p.x-o.x-Math.cos(o.a)*n,p.y-o.y-Math.sin(o.a)*n)<10/view.s;
}
canvas.onpointerdown=e=>{
  if(!view||drag||![0,1].includes(e.button))return;
  document.body.classList.remove('drawer');
  const p=eventPoint(e),key=isPlan()&&hit(p),twist=headingHandle(p);
  if(e.button===1||!isPlan()||tool==='move'&&!key&&!twist){
    drag={id:e.pointerId,pan:true,x:e.clientX-panX,y:e.clientY-panY};
    canvas.setPointerCapture(e.pointerId);canvas.style.cursor='grabbing';return;
  }
  if(p.x<0||p.y<0||p.x>scene.w||p.y>scene.h)return;
  if(tool==='erase'){erase(key);return}
  if(tool==='move'){
    if(!twist)selected=key;
    editor();const obj=chosen();
    drag={id:e.pointerId,dx:p.x-obj.x,dy:p.y-obj.y,twist,started:false};
    canvas.setPointerCapture(e.pointerId);canvas.style.cursor='grabbing';return;
  }
  if(tool==='goal'){
    remember();scene.auto=false;selected='goal';move(p.x,p.y);editor();setTool('move');return;
  }
  const ball=tool==='ball',items=ball?scene.balls:scene.blocks;
  if(items.length>=(ball?12:32)){show(ball?'Limit of 12 fuel markers':'Limit of 32 obstacles');return}
  if(ball&&items.some(o=>Math.hypot(p.x-o.x,p.y-o.y)<.12)){show('Place fuel farther apart.');return}
  remember();selected=tool+items.length;items.push(ball?{}:{r:.28});move(p.x,p.y);editor();
};
canvas.onpointermove=e=>{
  if(!view||!current().field)return;
  const p=eventPoint(e),f=current().field;
  setText('xy','X '+fmt(clamp(p.x,0,f.w))+'   Y '+fmt(clamp(p.y,0,f.h)));
  if(drag&&e.pointerId===drag.id){
    if(drag.pan){
      panX=clamp(e.clientX-drag.x,-view.width*.8,view.width*.8);
      panY=clamp(e.clientY-drag.y,-view.height*.8,view.height*.8);drawSoon();return;
    }
    if(!drag.started){drag.started=true;remember()}
    if(drag.twist){
      const pose=chosen();pose.a=Math.atan2(p.y-pose.y,p.x-pose.x);
      updateCoords();changed();
    }else move(p.x-drag.dx,p.y-drag.dy);
  }else if(isPlan())canvas.style.cursor=tool!=='move'?'crosshair':headingHandle(p)?'alias':hit(p)?'grab':'default';
};
canvas.onpointerleave=()=>setText('xy','');
canvas.onlostpointercapture=()=>{
  const moved=drag?.started;
  drag=null;pendingCurve=null;canvas.style.cursor=tool==='move'?'default':'crosshair';
  if(moved&&isPlan()&&profile){preparePlot();render()}
};
new ResizeObserver(drawSoon).observe($('stage'));
