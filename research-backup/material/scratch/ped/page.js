// page.js URL OUT.png [ACTION...]: opens the live page, checks the layer of closed areas and the click for coordinates
const { chromium } = require('playwright');
(async () => {
  const [url, out, wait] = process.argv.slice(2);
  const b = await chromium.launch({args: ['--use-gl=swiftshader', '--enable-webgl', '--ignore-gpu-blocklist']});
  const p = await b.newPage({viewport: {width: 1280, height: 800}, deviceScaleFactor: 1});
  p.on('console', m => m.type() === 'error' && console.log('console:', m.text()));
  p.on('pageerror', e => console.log('page error:', e.message));
  for (let i = 0; i < 80; i++) { try { await p.goto(url); break; } catch { await p.waitForTimeout(500); } }
  await p.waitForFunction(() => window.view && view.state.points > 1000, null, {timeout: 60000});
  await p.waitForTimeout(1000 * (+wait || 5));
  const text = id => p.evaluate(i => document.getElementById(i).textContent, id);
  console.log('closed:', await text('closed'), '| layer hidden:', await p.evaluate(() => document.getElementById('layer_no_go').hidden), '| why:', await text('why'));
  // a click on the ground, a drag, and a click above the horizon
  await p.click('[data-cam=top]'); await p.waitForTimeout(500);
  await p.screenshot({path: out.replace('.png', '_top.png')});
  const box = await p.locator('#gl').boundingBox(), cx = box.x + box.width / 2, cy = box.y + box.height / 2;
  await p.mouse.click(cx, cy); 
  console.log('middle of the top view:', await text('pickedText'), 'target', await p.evaluate(() => view.cam.target.map(v => +v.toFixed(2)).join(' ')));
  await p.mouse.move(cx, cy); await p.mouse.down(); await p.mouse.move(cx + 60, cy + 30, {steps: 5}); await p.mouse.up();
  console.log('after a drag:', await p.evaluate(() => view.picked.length), 'points');
  await p.mouse.click(cx + 100, cy + 40); await p.mouse.click(cx - 80, cy + 90);
  console.log('three clicks:', await text('pickedName'), await text('pickedText'));
  await p.screenshot({path: out});
  await p.click('#unpick'); console.log('cleared:', await p.evaluate(() => view.picked.length + ' ' + document.getElementById('picked').hidden));
  await p.click('[data-cam=follow]'); await p.waitForTimeout(800);
  await p.evaluate(() => { view.cam.az = -2.2; view.cam.el = 0.6; view.cam.d = 8; view.redraw(); }); await p.waitForTimeout(400);
  await p.screenshot({path: out.replace('.png', '_side.png')});
  await b.close();
})();
