const {chromium}=require('playwright');(async()=>{const b=await chromium.launch({args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']});
const p=await b.newPage({viewport:{width:1440,height:900}});p.on('pageerror',e=>console.log('ERR',e.message));const t=Date.now();await p.goto('http://127.0.0.1:8840/');
let s;do{await p.waitForTimeout(500);s=await p.evaluate(()=>view.state)}while((s.dirty||s.points<4e6)&&Date.now()-t<60000);console.log('loaded s',(Date.now()-t)/1000,JSON.stringify(s));
for(const d of [10,40,120]){const r=await p.evaluate(async d=>{cam.d=d;setMode('free');cut.value=5;showCut();const f=()=>new Promise(requestAnimationFrame);await f();await f();const t=performance.now();frame(performance.now());const cpu=performance.now()-t;return [d,view.state.drawn,+cpu.toFixed(1)]},d);console.log('dist,drawn,js ms',r)}
await p.waitForTimeout(1500);await p.screenshot({path:'big.png'});await b.close()})();
