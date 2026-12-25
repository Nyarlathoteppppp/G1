// node shot.js url out waitSeconds [WxH] [js to eval]
const {chromium}=require('playwright');
(async()=>{const [,,url,out,wait,size='1440x900',js]=process.argv;const [w,h]=size.split('x').map(Number);
const b=await chromium.launch({args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']});
const p=await b.newPage({viewport:{width:w,height:h}});p.on('console',m=>{if(m.type()=='error')console.log('console',m.text())});p.on('pageerror',e=>console.log('ERR',e.message));
await p.goto(url);await p.waitForTimeout(wait*1000);if(js){await p.evaluate(js);await p.waitForTimeout(2500);}
await p.screenshot({path:out});console.log(JSON.stringify(await p.evaluate(()=>view.state)));await b.close();})();
