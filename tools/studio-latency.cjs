// Optional desktop diagnostic. Uses the displayed scene, read-only local endpoint,
// analytic browser decoder, and plot builder. No NT or robot connection.
const {chromium}=require('playwright-core');
const assert=require('node:assert/strict');
const trials=Number(process.env.TRIALS||150);
function stats(v){
  v=[...v].sort((a,b)=>a-b);
  function p(q){return v[Math.ceil(q*v.length)-1].toFixed(2)}
  return {n:v.length,p50:p(.5),p95:p(.95),p99:p(.99),max:p(1),over20:v.filter(x=>x>=20).length};
}
(async()=>{
  const browser=await chromium.launch({headless:true,executablePath:process.env.CHROME});
  try {
    const page=await browser.newPage({viewport:{width:1440,height:900}});
    await page.goto('http://127.0.0.1:'+(process.env.STUDIO_PORT||8086)+'/studio');
    const wait=()=>page.waitForFunction(()=>isPlan()&&!pending&&!queued&&plan!==null&&!dirty);
    await wait();
    console.log('Initial Java time on current server',await page.evaluate(()=>plan.ms),'ms');
    for (const index of [0,1,2]) {
      await page.locator('#paths button').nth(index).click();await wait();
      const results=await page.evaluate(async n=>{
        const {map,...input}=structuredClone(scene),x=input.start.x,y=input.start.y;
        const rows=[];
        for(let i=-25;i<n;i++) {
          input.start.x=x+.035*Math.sin(.123*i);
          input.start.y=y+.055*Math.cos(.091*i);
          const t=performance.now();
          const reply=await api('solve',input);
          const http=performance.now()-t;
          profile=reply.motion?MotionPreview.create(reply.motion):null;
          const decoded=performance.now()-t;
          preparePlot();
          const total=performance.now()-t;
          if(i>=0)rows.push({solve:reply.ms,http,decoded,total,status:reply.status});
        }
        return {name:names[project],rows};
      },trials);
      const rows=results.rows;
      console.log(results.name,'ms, cumulative, excludes paint and refresh interval');
      console.table(Object.fromEntries(['solve','http','decoded','total'].map(k=>[k,stats(rows.map(x=>x[k]))])));
      assert(rows.every(x=>x.status==='SUCCESS'),JSON.stringify([...new Set(rows.map(x=>x.status))]));
    }
  }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
