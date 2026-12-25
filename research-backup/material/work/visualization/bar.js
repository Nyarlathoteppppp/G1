const {chromium}=require('playwright');(async()=>{const b=await chromium.launch({args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']});
const p=await b.newPage({viewport:{width:1000,height:500}});await p.goto('http://127.0.0.1:8821/');await p.waitForTimeout(6000);
const px=()=>p.evaluate(()=>{const o=[];view.redraw();return new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(()=>{view.redraw();requestAnimationFrame(()=>{const c=document.getElementById('gl'),x=document.createElement('canvas');x.width=c.width;x.height=c.height;const k=x.getContext('2d');k.drawImage(c,0,0);r([c.width,c.height,c.clientHeight,[...k.getImageData(300,c.height-10,1,1).data],document.getElementById('banner').hidden])})})))});
console.log(await px());await p.screenshot({path:'bar1.png'});
await p.addStyleTag({content:'.banner{will-change:transform}'}).catch(e=>console.log('csp'));
await p.evaluate(()=>{document.getElementById('banner').style.right='1px'});await p.waitForTimeout(800);await p.screenshot({path:'bar2.png'});
await p.evaluate(()=>{document.getElementById('banner').style.right='0';document.getElementById('banner').style.opacity='.97'});await p.waitForTimeout(800);await p.screenshot({path:'bar3.png'});await b.close()})();
