// Headless, local-only decision monitor regression. Set STUDIO_PORT to an isolated Studio.
// This test injects simulated snapshots into that loopback viewer, never NetworkTables.
const {chromium}=require('playwright-core');
const {readFileSync}=require('node:fs');
const {request}=require('node:http');
const assert=require('node:assert/strict');
const port=Number(process.env.STUDIO_PORT);
assert(Number.isInteger(port)&&port>1024&&port<=65535&&![8086,8087].includes(port),
  'Use a dedicated test server, e.g. STUDIO_PORT=18088');
const origin='http://127.0.0.1:'+port;
function send(frame){
  return new Promise((resolve,reject)=>{
    const req=request(origin+'/api/studio/ingest',{method:'POST',headers:{'Content-Type':'application/json'}},res=>{
      res.resume();
      res.on('end',()=>res.statusCode===200?resolve():reject(Error('HTTP '+res.statusCode)));
    });
    req.on('error',reject);req.end(JSON.stringify(frame));
  });
}
async function main(){
  assert.equal((await (await fetch(origin+'/api/studio/robot')).json()).connected,false,'Disconnect the test port from NT');
  const browser=await chromium.launch({headless:true,executablePath:process.env.CHROME});
  const errors=[];
  let producer;
  try{
    const p=await browser.newPage({viewport:{width:1380,height:860}});
    p.setDefaultTimeout(4500);
    p.on('pageerror',e=>errors.push(e.message));
    p.on('request',r=>{
      const url=new URL(r.url());
      if(url.origin!==origin||r.method()==='POST'&&url.pathname!=='/api/studio/decode')errors.push(r.url());
    });
    const click=s=>p.locator(s).click();
    const wait=fn=>p.waitForFunction(fn);
    const get=fn=>p.evaluate(fn);
    const label=s=>p.locator(s).innerText();
    await p.goto(origin+'/studio#choice');
    await wait(()=>replay.length>100&&!dirty);
    assert.equal(await label('#connection'),'SYNTHETIC');
    const idx=await get(()=>cursor);
    const rows=await get(()=>replay[cursor].comparison);
    assert.deepEqual(rows.find(c=>c.id===2).members.slice().sort(),[2,3,4,5]);
    assert.equal(rows.find(c=>c.id===1).status,'BOUND');
    assert.match(await label('#ranking button[data-id="1"]'),/≤/);
    assert.match(await label('#selectionNote'),/#3, #4, #5/);
    const point=await get(()=>{
      const pos=local(replay[cursor].balls.find(b=>b.id===1)),rect=canvas.getBoundingClientRect();
      return [pos.x+rect.left,pos.y+rect.top];
    });
    await p.mouse.click(...point);
    assert.equal(await get(()=>inspection),1);
    assert.match(await label('#selectionNote'),/Best case/);
    await click('#ranking button[data-id="1"]');
    assert.equal(await get(()=>inspection),null);
    await click('#nextEvent');
    assert.equal(await label('#telemetry'),'Blocked');
    assert(await get(()=>!current().result.path.length&&current().field.blocks.some(b=>b.dynamic)&&$('rankPanel').hidden));
    const area=await p.locator('#strip').boundingBox();
    await p.mouse.click(area.x+area.width*2.62/await get(()=>replay.at(-1).time),area.y+9);
    assert.equal(await get(()=>replay[cursor].id),1);
    await click('#ranking button[data-id="2"]');
    assert.match(await label('#selectionNote'),/obstacle blocks/);
    await click('#previousEvent');
    await click('#nextEvent');
    await click('#nextEvent');
    assert.equal(await get(()=>replay[cursor].id),2);
    assert(await get(()=>replay[cursor].time>3.5));
    await click('#play');await wait(()=>playing&&$('badge').textContent==='Playing');await click('#play');
    assert.equal(await label('#badge'),'Paused');
    for(const [width,height] of [[360,780],[390,820],[768,720],[850,640],[1024,768],[1280,720],[1512,959]]){
      await p.setViewportSize({width,height});
      await p.waitForTimeout(65);
      const overflow=await get(()=>['body','main','#workspace','.toolbar','#historyStrip','#stripTitle','#stats','.timeline']
        .filter(s=>{const el=document.querySelector(s);return el.offsetWidth&&el.scrollWidth>el.clientWidth+2}));
      assert.deepEqual(overflow,[],'Overflow at '+width+'px, '+overflow.join(', '));
      if(width===360){
        await click('#sidebar');assert(await p.locator('#readout').isVisible());await click('#sidebar');
      }
    }
    if(process.env.STUDIO_LOG){
      await p.locator('#recording').setInputFiles(process.env.STUDIO_LOG);
      await wait(()=>replay.some(r=>r.imported&&r.comparison));
      assert(await get(()=>replay.every((r,i)=>r.version===2&&(!i||r.stamp>replay[i-1].stamp))));
      assert.equal(await label('#connection'),'SYNTHETIC');
      assert(await get(()=>replayTiming?.source==='DESKTOP_SYNTHETIC'));
      const bytes=readFileSync(process.env.STUDIO_LOG);
      await p.locator('#recording').setInputFiles({name:'bad.wpilog',mimeType:'application/octet-stream',
        buffer:bytes.subarray(0,bytes.length-5)});
      await wait(()=>!!error);
      assert(await get(()=>!replay.length&&$('rankPanel').hidden&&$('historyStrip').hidden));
    }
    if(process.env.STUDIO_CAPTURE){
      await p.locator('#recording').setInputFiles(process.env.STUDIO_CAPTURE);
      await wait(()=>replay.some(r=>r.odom)&&!dirty);
      assert(await get(()=>replay.every(r=>r.imported&&!r.start&&!r.path.length&&!r.armed)));
      assert.equal(await label('#connection'),'REPLAY');
      assert(await get(()=>view.local));
    }
    await click('nav [data-tab=robot]');
    await wait(()=>$('connection').textContent==='OFFLINE');
    const packet=Buffer.from(readFileSync('src/dashboard/resources/dashboard/decision-demo.txt','utf8').split(/\r?\n/)[idx],'base64');
    const publish=()=>{
      const ts=process.hrtime.bigint()/1000n;
      packet.writeBigUInt64BE(ts,4);packet.writeBigUInt64BE(ts+100000n,12);
      return send({packet:packet.toString('base64'),ageUs:0});
    };
    producer=setInterval(()=>publish().catch(e=>errors.push(e.message)),40);
    await wait(()=>robot?.comparison&&liveTrace.length>=4);
    assert.equal(await label('#connection'),'LIVE');
    await click('#reviewRecent');
    await wait(()=>replay[cursor]?.recent&&tab==='replay');
    assert.equal(await label('#connection'),'REPLAY');
    assert(await get(()=>!playing&&replay[0].time===0&&replay.at(-1).time<=10));
    await click('nav [data-tab=robot]');
    await wait(()=>robot?.comparison);
    clearInterval(producer);
    await wait(()=>robot?.expired&&!robot.path.length&&$('rankPanel').hidden);
    await wait(()=>robot===null&&$('historyStrip').hidden);
    assert(await get(()=>!liveTrace.length&&$('reviewRecent').disabled&&$('ranking').childElementCount===0));
    assert.deepEqual(errors,[]);
    console.log('PASS target membership, bound, depth stop and alternate, pause, scrub, seven widths, live review and expiry.');
  }finally{
    clearInterval(producer);
    await browser.close();
  }
}
main().catch(e=>{console.error(e);process.exitCode=1});
