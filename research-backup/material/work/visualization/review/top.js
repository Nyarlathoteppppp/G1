// The same drag in the top view, on the page given by the port.
const {chromium}=require('playwright');(async()=>{const b=await chromium.launch({args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']});
for(const u of process.argv.slice(2)){const p=await b.newPage({viewport:{width:1000,height:700}});await p.goto(u);await p.waitForTimeout(5000);
await p.click('[data-cam=top]');await p.mouse.move(300,300);await p.mouse.down();await p.mouse.move(360,420,{steps:10});await p.mouse.up();
console.log(u,await p.evaluate(()=>[view.cam.mode,view.cam.el]));await p.waitForTimeout(3000);console.log(await p.evaluate(()=>[document.getElementById('banner').textContent,document.getElementById('banner').hidden,document.getElementById('age').textContent]));await p.close();}await b.close();})();
