// pick.js URL: projects known points of the ground onto the screen and picks them again, from many views
const { chromium } = require('playwright');
(async () => {
  const b = await chromium.launch({args: ['--use-gl=swiftshader', '--enable-webgl', '--ignore-gpu-blocklist']});
  for (const viewport of [{width: 1280, height: 800}, {width: 390, height: 844}]) {
    const p = await b.newPage({viewport});
    p.on('pageerror', e => console.log('page error:', e.message));
    await p.goto(process.argv[2]);
    await p.waitForFunction(() => window.view && view.state.points > 1000, null, {timeout: 60000});
    console.log(JSON.stringify(viewport), await p.evaluate(() => {
      setMode('free'); let worst = 0, n = 0, sky = 0, r = 1; const rnd = () => (r = (r * 16807) % 2147483647) / 2147483647;
      for (let k = 0; k < 4000; k++) {
        cam.target = [rnd() * 20 - 10, rnd() * 20 - 10, foot + rnd()]; cam.az = rnd() * 6.28; cam.el = 0.15 + rnd() * 1.41; cam.d = 2 + rnd() * 40;
        const w = canvas.clientWidth, h = canvas.clientHeight, {m} = viewProjection(w / h), q = [cam.target[0] + (rnd() - .5) * cam.d, cam.target[1] + (rnd() - .5) * cam.d, foot];
        const c = [0, 1, 3].map(i => m[i] * q[0] + m[4 + i] * q[1] + m[8 + i] * q[2] + m[12 + i]);
        if (c[2] < 0.1 || Math.abs(c[0]) > c[2] || Math.abs(c[1]) > c[2]) continue;
        picked.length = 0; pick((c[0] / c[2] + 1) / 2 * w, (1 - c[1] / c[2]) / 2 * h);
        if (!picked.length) { sky++; continue; }
        n++; worst = Math.max(worst, Math.hypot(picked[0][0] - q[0], picked[0][1] - q[1]) / Math.max(1, cam.d));
      }
      cam.el = 0.05; cam.d = 5; picked.length = 0; pick(canvas.clientWidth / 2, 2);
      return JSON.stringify({checked: n, no_answer: sky, worst_error_per_metre_of_distance: worst, above_the_horizon: picked.length});
    }));
    if (viewport.width < 500) {
      await p.evaluate(() => { setMode('top'); picked.length = 0; for (const q of [[4.07, 2.41], [4.89, 2.25], [2.77, 1.66], [2.77, -1.66]]) picked.push(q); showPicked(); });
      await p.waitForTimeout(800); await p.screenshot({path: process.argv[3]});
    }
    await p.close();
  }
  await b.close();
})();
