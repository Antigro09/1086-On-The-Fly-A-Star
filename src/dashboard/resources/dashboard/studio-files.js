'use strict';

const images=new Map();
let seasonImage,draft,cropBox,corner=0,uploadToken=0;
const limits=[
 ['maxSpeed','Velocity',.1,10,'m/s'],
 ['maxAcceleration','Acceleration',.1,30,'m/s²'],
 ['maxOmega','Angular velocity',3,1718,'°/s'],
 ['maxAlpha','Angular accel.',3,4583,'°/s²'],
 ['maxCentripetal','Centripetal',.1,30,'m/s²']
];
const robotFields=[
 ['mass','Mass',8,100,'kg'],['inertia','Yaw inertia',.15,30,'kg m²'],
 ['wheelbase','Wheelbase',.15,1.4,'m'],['track','Track width',.15,1.4,'m'],
 ['wheelRadius','Wheel radius',.02,.13,'m'],['driveRatio','Gear ratio',1,20,':1'],
 ['wheelSpeed','Wheel speed',.2,12,'m/s'],['friction','Tire friction',.1,3,'μ'],
 ['statorAmps','Stator limit',5,200,'A'],['voltage','Bus voltage',6,14,'V']
];
const gains=['translation','rotation'].flatMap(axis=>['p','i','d'].map(k=>[axis+'.'+k,k.toUpperCase(),0,100,'']));
const descriptors=[...limits,...robotFields,...gains];
function factor(k){return k==='maxOmega'||k==='maxAlpha'?degree:1}
function read(m,k){return k.split('.').reduce((value,key)=>value?.[key],m)}
function write(m,k,value){
  const [a,b]=k.split('.');
  if(b)m[a][b]=value;else m[a]=value;
}
function numberField(k,name,min,max,step='any'){
  const label=document.createElement('label'),input=document.createElement('input');
  input.type='number';input.min=min;input.max=max;input.step=step;input.name=k;input.required=true;
  label.textContent=name;label.append(input);
  return {label,input};
}
function motionFields(){
  for(const [key,name,min,max,unit] of descriptors){
    const group=limits.some(r=>r[0]===key)?'limits':key.includes('.')?'gains':'robotFields';
    const {label,input}=numberField(key,name,min,max);
    const span=document.createElement('span'),suffix=document.createElement('small');
    suffix.textContent=unit;span.append(input,suffix);label.append(span);
    input.id='m-'+key.replace('.','-');
    input.title=key+' · '+min+' to '+max+' '+unit;
    if(key.endsWith('.p')){
      const text=document.createElement('strong');
      text.textContent=key.startsWith('t')?'Translation (X, Y)':'Rotation (heading)';
      $('gains').append(text);
    }
    input.onchange=()=>{
      if(!input.checkValidity()){show(input.title);fillModel();return}
      remember();write(scene.model,key,input.valueAsNumber/factor(key));
      scene.profile='custom';$('profile').value='custom';changed();
    };
    input.onkeydown=e=>{if(e.key==='Enter')input.blur()};
    $(group).append(label);
  }
  $('robotFields').insertAdjacentHTML('beforeend','<p>One Kraken X60 FOC per module. Use measured mass and inertia for a stripped drive. Edit bumper dimensions in Field setup.</p>');
}
function fillModel(){
  $('profile').value=scene.profile;
  for(const [k] of descriptors){
    const n=read(scene.model,k)*factor(k);
    $('m-'+k.replace('.','-')).value=+n.toFixed(factor(k)>1?3:7);
  }
}
function cleanModel(m){
  const out={translation:{},rotation:{}};
  for(const [k,label,min,max] of descriptors){
    const value=read(m,k);
    check(Number.isFinite(value)&&value*factor(k)>=min-1e-8&&value*factor(k)<=max+1e-8,'Check '+label+' in the robot profile.');
    write(out,k,value);
  }
  return out;
}
$('profile').onchange=e=>{
  const key=e.target.value;
  if(!['rebuilt','practice'].includes(key))return;
  remember();scene.profile=key;scene.model=structuredClone(config[key]);fillModel();changed();
};
$('importProfile').onclick=()=>$('configJSON').click();
$('configJSON').onchange=async e=>{
  const f=e.target.files[0];e.target.value='';if(!f)return;
  const original=scene;
  try{
    check(f.size<65536,'Choose a PathPlanner settings.json under 64 KiB.');
    const c=JSON.parse(await f.text());
    check(c.holonomicMode===true&&c.driveMotorType==='krakenX60FOC','Choose a holonomic Kraken X60 FOC configuration.');
    for(const k of ['fl','fr','bl','br']){
      const x=c[k+'ModuleX'],y=c[k+'ModuleY'];
      check(Number.isFinite(x)&&Number.isFinite(y)&&Math.abs(x-(k[0]==='f'?c.flModuleX:-c.flModuleX))<1e-6
        &&Math.abs(y-(k[1]==='l'?c.flModuleY:-c.flModuleY))<1e-6,'Expected four symmetric module locations.');
    }
    check(!c.bumperOffsetX&&!c.bumperOffsetY,'A centred bumper footprint is required.');
    const model=cleanModel({...scene.model,maxSpeed:c.defaultMaxVel,maxAcceleration:c.defaultMaxAccel,
      maxCentripetal:c.defaultMaxAccel,maxOmega:c.defaultMaxAngVel/degree,maxAlpha:c.defaultMaxAngAccel/degree,
      mass:c.robotMass,inertia:c.robotMOI,wheelbase:c.flModuleX*2,track:c.flModuleY*2,wheelRadius:c.driveWheelRadius,
      driveRatio:c.driveGearing,wheelSpeed:c.maxDriveSpeed,statorAmps:c.driveCurrentLimit,voltage:c.defaultNominalVoltage,friction:c.wheelCOF});
    if(!isPlan()||scene!==original)return;
    const next=cleanLayout({...scene,model,profile:'custom',length:c.robotLength,width:c.robotWidth});
    remember();scene=next;activate();show('Imported PathPlanner drive settings. Existing PID values retained.');
  }catch(e){show(e.message)}
};
function download(data,type,name){
  const url=URL.createObjectURL(new Blob([data],{type}));
  const link=document.createElement('a');link.href=url;link.download=name.replace(/[^\w .()-]/g,'_');link.click();
  setTimeout(()=>URL.revokeObjectURL(url),5000);
}
$('exportPID').onclick=()=>{
  let lines=['# Practice PID only. Review and append to a measured practice.properties.'];
  for(const [key] of gains)lines.push(key+'='+read(scene.model,key));
  download(lines.join('\n')+'\n','text/plain','practice-gains.properties');
};
function preset(key){
  const scene=structuredClone(layouts[key]);
  scene.profile=key==='season'?'rebuilt':'practice';
  scene.model=structuredClone(config[scene.profile]);
  scene.map=key==='season'?seasonImage:null;
  scene.goal.a??=key==='slalom'?Math.PI/2:0;
  scene.auto=scene.auto&&hasSelector;
  return scene;
}
const options=[
  ['w','Floor length',2,20],['h','Floor width',2,12],['length','Robot length',.6,1.4],
  ['width','Robot width',.6,1.4],['pad','Extra clearance',.08,.6],['offset','Standoff',.1,2.5],['capacity','Capacity',1,12]
];
$('settings').onclick=()=>{
  $('fields').replaceChildren();$('error').textContent='';
  for(const [key,text,min,max] of options){
    const label=document.createElement('label'),input=document.createElement('input');
    Object.assign(input,{type:'number',min,max,step:key==='capacity'?1:'any',name:key,required:true,value:scene[key]});
    label.textContent=text;label.append(input);$('fields').append(label);
  }
  modal('Field setup');
};
function cleanLayout(data){
  const out={auto:data.auto===true};
  const valid=(v,min,max)=>Number.isFinite(v)&&v>=min&&v<=max;
  for(const [k,title,lo,hi] of options){
    check(valid(data[k],lo,hi),title+' is out of bounds.');out[k]=data[k];
  }
  check(Number.isInteger(out.capacity),'Capacity must be a whole number.');
  const min=Math.hypot(out.length,out.width)/2+out.pad+.1;
  check(out.offset>=min,`Standoff must be at least ${Math.ceil(min*100)/100} m.`);
  function point(p){
    check(p&&valid(p.x,0,out.w)&&valid(p.y,0,out.h),'At least one object is outside the floor.');
    return {x:p.x,y:p.y};
  }
  check(valid(data.start?.a,-Math.PI,Math.PI),'Invalid heading.');
  out.start={...point(data.start),a:data.start.a};out.goal=point(data.goal);
  check(Array.isArray(data.blocks)&&data.blocks.length<=32&&Array.isArray(data.balls)&&data.balls.length<=12,'Invalid object counts.');
  out.balls=data.balls.map(point);
  out.blocks=data.blocks.map(p=>{
    check(valid(p.r,.04,3),'Obstacle radius is out of bounds.');
    return {...point(p),r:p.r};
  });
  out.goal.a=data.goal?.a??0;
  check(valid(out.goal.a,-Math.PI,Math.PI),'Invalid goal heading.');
  out.model=cleanModel(data.model||config.practice);
  const presetKey=['rebuilt','practice'].find(key=>descriptors.every(([k])=>read(config[key],k)===read(out.model,k)));
  out.profile=presetKey||'custom';
  out.map=data.map||null;
  return out;
}
$('setup').onsubmit=e=>{
  e.preventDefault();
  try{
    const data={...scene};
    for(const [key,val] of new FormData(e.target))data[key]=Number(val);
    const next=cleanLayout(data);
    if(scene.map&&(next.w!==scene.w||next.h!==scene.h))throw Error('Edit image dimensions in the field menu.');
    remember();scene=next;activate();$('dialog').close();
  }catch(e){$('error').textContent=e.message}
};

async function readImage(url){
  const img=new Image();img.decoding='async';img.src=url;
  await img.decode();
  check(img.naturalWidth*img.naturalHeight<=24000000&&img.naturalWidth>8&&img.naturalHeight>8,'Choose a field image up to 24 megapixels.');
  return img;
}
async function registerImage(src){
  check(typeof src==='string'&&src.length<12*1024*1024&&/^data:image\/(png|jpeg|webp);base64,/.test(src),'Choose PNG, JPEG or WebP up to 8 MiB.');
  const img=await readImage(src);
  const key=crypto.randomUUID();
  images.set(key,{img,src});
  return key;
}
function validatedMap(data,key,w,h){
  const img=images.get(key)?.img;
  const {x1,y1,x2,y2}=data;
  check(img&&[x1,y1,x2,y2,w,h].every(Number.isFinite),'Check the field corners.');
  check(x1>=0&&y1>=0&&x2<=img.naturalWidth&&y2<=img.naturalHeight&&x2-x1>=8&&y2-y1>=8,
    'Place both corners inside the image, top left first.');
  check(w>=2&&w<=20&&h>=2&&h<=12,'Field size must be 2–20 m long and 2–12 m wide.');
  const aspect=(x2-x1)/(y2-y1)/(w/h);
  check(aspect>.5&&aspect<2,'Field size and selected image corners disagree. Use a top-down view.');
  return {type:key==='season'?'season':'image',key,name:String(data.name||'Custom field').slice(0,60),x1,y1,x2,y2,w,h};
}
function choreo(meta,key){
  const img=images.get(key).img;
  const [pw,ph]=meta['size-pixels']||[img.naturalWidth,img.naturalHeight];
  check(pw===img.naturalWidth&&ph===img.naturalHeight,'Calibration does not match the image resolution.');
  const origin=meta['origin-fraction']||[0,0];
  check(origin[0]===0&&origin[1]===0,'Use bottom-left field origin (0, 0).');
  const scale={meter:1,meters:1,m:1,inch:.0254,inches:.0254,foot:.3048,feet:.3048}[meta['field-unit']];
  const [w,h]=meta['field-size'],[x1,y1]=meta['field-corners']['top-left'],[x2,y2]=meta['field-corners']['bottom-right'];
  return validatedMap({x1,y1,x2,y2,name:key==='season'?'REBUILT 2026':meta.game},key,w*scale,h*scale);
}
$('save').onclick=()=>{
  const data={studio:2,name:names[project],field:scene};
  if(scene.map?.type==='image')data.image=images.get(scene.map.key).src;
  download(JSON.stringify(data,null,2),'application/json',names[project]+'.json');
};
$('open').onclick=()=>$('layout').click();
$('layout').onchange=async e=>{
  const file=e.target.files[0];if(!file)return;e.target.value='';
  try{
    check(file.size<=12*1024*1024,'Layout exceeds 12 MiB.');
    const parsed=JSON.parse(await file.text());
    check([1,2].includes(parsed.studio),'Choose an A* Studio layout.');
    const next=cleanLayout(parsed.field);
    if(next.map){
      const key=next.map.type==='season'?'season':await registerImage(parsed.image);
      next.map=validatedMap(next.map,key,next.w,next.h);
    }
    if(isPlan())addProject(next,String(parsed.name||file.name.replace(/\.json$/i,'')));
  }catch(e){show(e.message)}
};
const cropFields=[['w','Length (m)'],['h','Width (m)'],['x1','Left (px)'],['y1','Top (px)'],['x2','Right (px)'],['y2','Bottom (px)']];
for(const [id,name] of cropFields){
  const {label,input}=numberField(id,name,id==='w'||id==='h'?2:0,id==='w'?20:id==='h'?12:100000);
  input.id='crop-'+id;input.oninput=()=>{draft[id]=input.valueAsNumber;paintCalibration()};
  $('calibrationInputs').append(label);
}
function paintCalibration(){
  const {w,h,g}=surface($('calibrationView'));
  const img=images.get(draft.key)?.img;
  if(!img){
    g.fillStyle='#b6b7c9';g.textAlign='center';g.font='13px -apple-system, sans-serif';
    g.fillText('Blank practice floor',w/2,h/2);cropBox=null;return;
  }
  const s=Math.min((w-18)/img.naturalWidth,(h-18)/img.naturalHeight);
  const x=(w-s*img.naturalWidth)/2,y=(h-s*img.naturalHeight)/2;
  cropBox={s,x,y};
  g.drawImage(img,x,y,img.naturalWidth*s,img.naturalHeight*s);
  const {x1,y1,x2,y2}=draft;
  g.strokeStyle='#ecf6ff';g.lineWidth=1.6;g.setLineDash([6,4]);
  g.strokeRect(x+x1*s,y+y1*s,(x2-x1)*s,(y2-y1)*s);
  for(const [a,b] of [[x1,y1],[x2,y2]]){
    g.fillStyle='#bcafff';g.fillRect(x+a*s-4,y+b*s-4,8,8);
  }
}
function displayDraft(data){
  draft=structuredClone(data||{key:null,w:scene.w,h:scene.h});
  $('calibrate').disabled=!draft.key;
  for(const [k] of cropFields){
    const input=$('crop-'+k);
    input.value=draft[k]??'';
    input.disabled=!draft.key&&k!=='w'&&k!=='h';
  }
  setText('fileError','');corner=0;paintCalibration();
}
$('calibrationView').onclick=e=>{
  if(!cropBox||!draft.key)return;
  const {s,x,y}=cropBox,img=images.get(draft.key).img;
  const a=corner?'x2':'x1',b=corner?'y2':'y1';
  draft[a]=Math.round(clamp((e.offsetX-x)/s,0,img.naturalWidth));
  draft[b]=Math.round(clamp((e.offsetY-y)/s,0,img.naturalHeight));
  $('crop-'+a).value=draft[a];$('crop-'+b).value=draft[b];
  corner=1-corner;
  setText('fileError',corner?'Now click the lower-right corner.':'');paintCalibration();
};
$('map').onclick=()=>{
  stop();timeline();$('mapDialog').showModal();displayDraft(scene.map);
};
$('mapClose').onclick=()=>$('mapDialog').close();
$('mapDialog').onclose=()=>{uploadToken++};
$('seasonMap').onclick=()=>{uploadToken++;displayDraft(seasonImage)};
$('blankMap').onclick=()=>{uploadToken++;displayDraft(null)};
$('upload').onclick=()=>$('uploadFile').click();
$('calibrate').onclick=()=>$('calibration').click();
$('uploadFile').onchange=async e=>{
  const file=e.target.files[0];if(!file)return;e.target.value='';
  const token=++uploadToken;
  try{
    check(file.size<=8*1024*1024,'Choose an image up to 8 MiB.');
    const src=await new Promise((resolve,reject)=>{
      const reader=new FileReader();reader.onload=()=>resolve(reader.result);
      reader.onerror=()=>reject(Error('Could not read the image.'));reader.readAsDataURL(file);
    });
    const key=await registerImage(src);
    if(token!==uploadToken){images.delete(key);return}
    const {img}=images.get(key);
    displayDraft({key,name:file.name,x1:0,y1:0,x2:img.naturalWidth,y2:img.naturalHeight,w:scene.w,h:scene.h});
  }catch(e){if(token===uploadToken)setText('fileError',e.message)}
};
$('calibration').onchange=async e=>{
  const file=e.target.files[0];if(!file)return;e.target.value='';
  const token=++uploadToken;
  try{
    check(file.size<=65536,'Choose a Choreo field JSON file.');
    const meta=JSON.parse(await file.text());
    if(token===uploadToken)displayDraft(choreo(meta,draft.key));
  }catch(e){if(token===uploadToken)setText('fileError',e.message)}
};
$('crop').onsubmit=e=>{
  e.preventDefault();
  try{
    const {w,h,key}=draft;
    const map=key?validatedMap(draft,key,w,h):null;
    const next=structuredClone(scene);
    if(w!==scene.w||h!==scene.h){
      for(const p of [next.start,next.goal,...next.blocks,...next.balls]){
        p.x=p.x*w/scene.w;p.y=p.y*h/scene.h;
      }
    }
    next.w=w;next.h=h;next.map=map;
    const validated=cleanLayout(next);
    remember();scene=validated;$('art').checked=true;activate();$('mapDialog').close();
  }catch(e){setText('fileError',e.message)}
};
new ResizeObserver(()=>{if($('mapDialog').open&&draft)paintCalibration()}).observe($('calibrationView'));
async function boot(){
  try{
    const [info,meta,img]=await Promise.all([api('info'),fetch('/2026-field.json').then(r=>r.json()),readImage('/2026-field.png')]);
    config=info;hasSelector=info.kitbot;
    images.set('season',{img});
    seasonImage=choreo(meta,'season');
    if(!hasSelector)$('auto').title='Build with the kitbot project to enable automatic selection.';
    motionFields();
    for(const key of ['season','patch','slalom','home','lane','wall'])projects.set(key,preset(key));
    const navigate=()=>{
      const page=location.hash.slice(1);
      return switchTab(page==='robot'?'robot':['choice','replay'].includes(page)?'replay':'plan',page==='choice'?'choice':'route');
    };
    addEventListener('hashchange',navigate);
    if(['choice','robot','replay'].includes(location.hash.slice(1))){
      scene=projects.get('season');refreshPaths();fillModel();
      await navigate();
    }else openProject('season');
  }catch(e){error=e.message;notice(error);console.error(e)}
}
boot();
