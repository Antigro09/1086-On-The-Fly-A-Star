// Optional loopback test. The real robot stays disconnected throughout.
const {chromium}=require('playwright-core');
const {readFileSync}=require('node:fs');
const {resolve}=require('node:path');
const assert=require('node:assert/strict');
(async()=>{
  const browser=await chromium.launch({headless:true,executablePath:process.env.CHROME});
  try{
    const port=process.env.STUDIO_PORT||8086, base='http://127.0.0.1:'+port;
    const page=await browser.newPage({viewport:{width:1512,height:960}});
    page.setDefaultTimeout(5000);
    const faults=[],transfers=[];
    page.on('pageerror',e=>faults.push(String(e)));
    page.on('request',request=>{
      if(!request.url().startsWith(base))faults.push(request.url().slice(0,50));
      if(request.url().endsWith('/solve'))transfers.push(request.postData().length);
    });
    page.on('console',m=>{if(m.type()==='error')faults.push(m.text().slice(0,100))});
    const wait=()=>page.waitForFunction(()=>isPlan()&&!pending&&!queued&&plan!==null&&!dirty);
    const value=id=>page.locator('#'+id).inputValue();
    const text=id=>page.locator('#'+id).innerText();
    const click=id=>page.locator('#'+id).click();
    const tool=name=>page.locator('[data-tool='+name+']').click();
    const path=async id=>{await page.locator('#paths button').nth(id).click();await wait()};
    const setNum=async(id,n)=>{
      const loc=page.locator('#'+id);
      await loc.fill(String(n));await loc.press('Enter');await loc.blur();await wait();
    };
    const seek=async n=>page.locator('#seek').evaluate((el,v)=>{
      el.value=v==='end'?el.max:String(v);el.dispatchEvent(new Event('input'));
    },n);
    const download=async id=>{
      const next=page.waitForEvent('download');
      await click(id);
      return (await next).path();
    };
    const capture=async name=>{
      if(!process.env.SCREENSHOTS)return;
      await page.waitForTimeout(90);
      await page.screenshot({path:process.env.SCREENSHOTS+'/'+name+'.png',fullPage:true});
    };
    const pt=(x,y)=>page.evaluate(([x,y])=>{
      const p=local({x,y}),r=document.getElementById('field').getBoundingClientRect();
      return [r.left+p.x,r.top+p.y];
    },[x,y]);
    const drag=async(a,b)=>{
      await page.mouse.move(...await pt(...a));await page.mouse.down();
      await page.mouse.move(...await pt(...b),{steps:15});await page.mouse.up();await wait();
    };
    await page.goto(base+'/studio');
    await wait();
    assert.equal(await page.evaluate(()=>project),'season');
    const check=await page.evaluate(()=>{
      const result={status:plan.status,pieces:profile.curves.length,n:profile.samples.length,continuity:plan.motion.continuity};
      let pose=0,velocity=0,angle=0;
      for(const p of profile.samples){
        const x=MotionPreview.sampleAt(profile,p.time_s);
        pose=Math.max(pose,Math.hypot(x.x_m-p.x_m,x.y_m-p.y_m));
        velocity=Math.max(velocity,Math.hypot(x.vx_mps-p.vx_mps,x.vy_mps-p.vy_mps));
        angle=Math.max(angle,Math.abs(x.omega_radps-p.omega_radps));
      }
      return {...result,pose,velocity,angle,clear:profile.motion.feedback.clears,final:profile.motion.feedback.final_m};
    });
    console.log('Java / browser reference parity',check);
    assert.equal(check.status,'SUCCESS');assert.equal(check.continuity,'G2');
    assert(check.pieces>1&&check.n>20&&check.pose<1e-7&&check.velocity<1e-6&&check.angle<1e-6);
    assert(check.clear&&check.final<.09);
    assert((await text('reason')).includes('6 balls'));
    assert(Number.parseFloat(await text('nodes'))>0);
    await seek(1.74);await page.waitForFunction(()=>Math.abs(latest?.time_s-1.74)<1e-6);
    await capture('A-Star-Studio');
    await click('millis');
    await page.waitForFunction(()=>document.querySelector('#rerun')?.disabled===false,{},{timeout:22000});
    assert.equal(await text('timingCount'),'100 / 100');
    assert((await text('timingResult')).includes('of 100 solves under 20 ms'));
    assert.equal(await page.locator('#timingRows tr').count(),2);
    await capture('A-Star-Timing');
    await click('rerun');await click('close');
    await page.waitForTimeout(130);
    assert(!await page.locator('#dialog').isVisible());
    assert(Math.abs(await page.evaluate(()=>clock)-1.74)<.001);
    await click('why');
    assert.equal(await page.locator('#comparison tbody tr').count(),7);
    assert.equal(await page.locator('#comparison tr.winner').count(),1);
    assert((await text('comparison')).includes('Best case'));
    await capture('A-Star-Compare');
    await page.locator('#comparison .winner button').click();
    assert((await value('selected')).startsWith('ball'));
    await click('view');await click('points');await page.keyboard.press('Escape');
    await page.locator('#legend button').nth(2).click();
    await page.locator('#legend button').nth(3).click();
    await page.locator('#legend button').nth(1).click();
    await page.locator('#modules summary').click();
    await page.locator('#modules').scrollIntoViewIfNeeded();
    await page.waitForFunction(()=>document.querySelector('#forceTable tbody td:nth-child(2)')?.textContent!=='—');
    await capture('A-Star-Physics');
    await click('view');await click('points');await page.keyboard.press('Escape');
    await page.locator('#chart').click({position:{x:300,y:20}});
    const changedTime=+await value('seek');
    assert(changedTime>0&&changedTime<1.74);
    await click('forward');assert(Math.abs(+await value('seek')-changedTime-.02)<.001);
    await click('back');assert(Math.abs(+await value('seek')-changedTime)<.001);
    await click('play');await page.waitForFunction(t=>clock>t+.05,changedTime);await click('play');
    const csv=readFileSync(await download('csv'),'utf8').trim().split('\n');
    const sample=csv[1].split(',').map(Number),end=csv.at(-1).split(',').map(Number);
    assert.equal(sample[0],0);assert(csv.length>200&&csv[0].includes('BR_fy_n'));
    assert(Math.abs(end[0]-await page.evaluate(()=>profile.duration))<1e-7);
    assert(end[5]===0&&end[10]===0&&end[11]===0);
    for(const row of csv.slice(1)){
      const v=row.split(',').map(Number);
      assert(v.every(Number.isFinite)&&v.length===39);
      assert(v[5]<=4.75001&&v[9]<=4.2001&&Math.abs(v[10])<=9.425&&Math.abs(v[11])<=12.567);
      for(const i of [15,21,27,33])assert(v[i]<=5.79001&&v[i+2]<=75.001&&v[i+3]<=12.0001);
    }
    const duration=await page.evaluate(()=>profile.duration);
    await setNum('m-maxSpeed',2.2);
    assert(await page.evaluate(()=>profile.motion.peak_speed_mps<=2.2));
    assert(await page.evaluate(()=>profile.duration)>duration);
    await click('undo');await wait();
    assert.equal(await page.evaluate(()=>profile.duration),duration);
    await page.locator('#tracking summary').click();await click('feedback');
    const rms=await page.evaluate(()=>profile.motion.feedback.rms_m);
    await setNum('m-translation-p',0);
    assert.equal(await page.evaluate(()=>profile.duration),duration);
    assert.notEqual(await page.evaluate(()=>profile.motion.feedback.rms_m),rms);
    assert(readFileSync(await download('exportPID'),'utf8').includes('translation.p=0'));
    await click('feedback');await click('undo');await wait();
    const pp=process.env.STUDIO_SETTINGS;
    if(pp){
      await page.locator('#configJSON').setInputFiles(pp);
      await page.waitForFunction(()=>document.querySelector('#notice').textContent.includes('Imported'));
      await wait();assert.equal(await value('m-maxOmega'),'540');
    }
    const trace=await page.evaluate(()=>plan.trace.length);
    await page.locator('#track').selectOption('search');
    await click('play');await page.waitForFunction(()=>traceCursor>3);await click('play');
    const index=+await value('seek');assert(index>0&&index<trace);
    await click('forward');assert.equal(+await value('seek'),index+1);
    await page.locator('#track').selectOption('motion');
    await click('in');assert.equal(await text('fit'),'125%');await click('fit');
    await path(1);assert((await text('reason')).includes('5 balls'));
    const length=await text('meters');
    await drag([3.46,2.07],[3.2,4.3]);
    assert.equal(await value('selected'),'block0');
    assert.notEqual(await text('meters'),length);
    await click('undo');await wait();assert.equal(await text('meters'),length);
    await click('redo');await wait();assert.notEqual(await text('meters'),length);
    await click('manual');await wait();assert.equal(await text('reason'),'Fixed end pose');
    await path(2);assert.equal(await page.evaluate(()=>plan.status),'SUCCESS');
    await path(5);assert.equal(await page.evaluate(()=>plan.status),'NO_PATH');
    assert.equal(await text('meters'),'');assert(await page.locator('#play').isDisabled());
    await path(4);assert.equal(await page.evaluate(()=>plan.trace.length),0);
    await tool('block');await page.mouse.click(...await pt(2.5,2));await wait();
    assert(await page.evaluate(()=>plan.trace.length>0));
    await page.keyboard.press('Delete');await wait();
    assert.equal(await page.evaluate(()=>plan.trace.length),0);
    await tool('ball');await page.mouse.click(...await pt(2.1,2.3));await wait();
    assert((await text('reason')).includes('1 ball'));
    await click('settings');await page.locator('[name=capacity]').fill('1');
    await page.locator('#setup button').click();await wait();assert.equal(await page.evaluate(()=>scene.capacity),1);
    await click('reset');await wait();
    await path(0);await click('map');
    await page.locator('#uploadFile').setInputFiles(resolve('src/dashboard/resources/dashboard/2026-field.png'));
    await page.waitForFunction(()=>draft?.name==='2026-field.png');
    await page.locator('#calibration').setInputFiles(resolve('src/dashboard/resources/dashboard/2026-field.json'));
    await page.waitForFunction(()=>document.getElementById('crop-x1').value==='256');
    await capture('A-Star-Field');
    await page.locator('#crop button').click();await wait();
    assert.equal(await page.evaluate(()=>scene.map.type),'image');
    assert.equal(await page.evaluate(()=>scene.w),16.541);
    const filename=await download('save');
    assert(JSON.parse(readFileSync(filename,'utf8')).image.startsWith('data:image/png;'));
    await path(3);assert((await text('reason')).includes('4 balls'));
    await click('why');assert.equal(await page.locator('#comparison tbody tr').count(),5);
    await page.setViewportSize({width:360,height:780});
    assert(await page.locator('#comparison').evaluate(el=>el.scrollWidth<=el.clientWidth+1));
    await click('close');await page.setViewportSize({width:1440,height:900});
    await page.locator('#layout').setInputFiles(filename);
    await page.waitForFunction(()=>project.startsWith('file'));await wait();
    assert.equal(await page.evaluate(()=>scene.map.type),'image');
    assert(Math.max(...transfers)<8192,'Images must stay in browser memory');
    await click('expand');assert(!await page.locator('aside').isVisible());await page.keyboard.press('Escape');
    await page.locator('nav [data-tab=replay]').click();await page.waitForFunction(()=>replay.length>100);
    await seek(48);assert.equal(await text('telemetry'),'Approach');
    await seek(75);assert.equal(await text('telemetry'),'Blocked');
    await capture('A-Star-Replay');
    await seek('end');assert.equal(await text('telemetry'),'Arrived no intake');
    if(process.env.STUDIO_LOG){
      await page.locator('#recording').setInputFiles(process.env.STUDIO_LOG);
      await page.waitForFunction(()=>replay.some(r=>r.imported&&r.path.length));
      const index=await page.evaluate(()=>replay.findIndex(r=>r.status==='APPROACH'&&r.path.length));
      await seek(index);
      assert.equal(await text('telemetry'),'Approach');
      assert((await text('meters')).includes('ETA'));
      if(process.env.STUDIO_TIMING){
        await click('millis');
        assert.equal(await text('dialogTitle'),'Desktop test timing');
        assert((await text('timingNote')).includes('Synthetic'));
        const data=await page.evaluate(()=>({
          n:replayTiming.v.planner.length, cycles:replayTiming.v.cycle.length,
          age:replayTiming.v.age.every(x=>x===20),
          newest:replayTiming.v.frame.every(x=>x===40),
          source:replayTiming.v.command.every(x=>x===60)
        }));
        assert(data.n>300&&data.cycles>400&&data.age&&data.newest&&data.source);
        await capture('A-Star-Log-Timing');
        await click('close');
      }
    }
    await page.locator('nav [data-tab=robot]').click();
    await page.waitForFunction(()=>document.querySelector('#badge').textContent==='Offline');
    assert(!await page.locator('#editor').isVisible());assert(!await page.locator('#play').isVisible());
    await page.locator('nav [data-tab=plan]').click();await wait();
    for(const [width,height] of [[1512,960],[1280,720],[950,720],[768,1024],[390,844],[360,780]]){
      await page.setViewportSize({width,height});
      await page.waitForTimeout(70);
      const overflow=await page.evaluate(()=>['body','#workspace','.toolbar','.timeline','#chartBar','header','aside'].filter(sel=>{
        const el=document.querySelector(sel);return el.scrollWidth>el.clientWidth+2;
      }));
      assert.deepEqual(overflow,[],'Overflow at '+width+': '+overflow.join(','));
    }
    assert.deepEqual(faults,[]);
    console.log('PASS timed Bézier, module physics, plot, limits and PID, timing, search, replay, drag, undo, field calibration, image round-trip, blocked routes, WPILOG, expiry and six viewport sizes.');
  }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exit(1)});
