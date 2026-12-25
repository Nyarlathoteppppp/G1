const { chromium } = require('playwright');
(async () => {
  const [port, seconds, out] = process.argv.slice(2);
  const b = await chromium.launch({args: ['--use-gl=swiftshader', '--enable-webgl', '--ignore-gpu-blocklist']});
  const p = await b.newPage({viewport: {width: 1280, height: 800}});
  p.on('console', m => m.type() === 'error' && console.log('console:', m.text()));
  p.on('pageerror', e => console.log('page error:', e.message));
  for (let i = 0; i < 40; i++) { try { await p.goto(`http://127.0.0.1:${port}/`); break; } catch { await p.waitForTimeout(500); } }
  await p.waitForTimeout(1000 * seconds);
  console.log(await p.evaluate(() => JSON.stringify({model: document.getElementById('model').textContent, mode: document.getElementById('mode').textContent,
    layer: !document.getElementById('layer_model_path').hidden, n: scene && scene.model_path.length / 3})));
  await p.screenshot({path: out});
  await b.close();
})();
