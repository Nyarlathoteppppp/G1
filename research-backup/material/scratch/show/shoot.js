const { chromium } = require('playwright'); const fs = require('fs');
(async () => {
  const [out, theme, lang] = process.argv.slice(2); const b = await chromium.launch(); const p = await b.newPage({ viewport: { width: 900, height: 1500 }, deviceScaleFactor: 1.5 });
  const bg = theme === 'dark' ? '#0d1117' : '#ffffff'; const d = '/home/user/G1/docs/images/realtime/';
  let h = `<body style="margin:30px;background:${bg}">`; for (const n of ['overview', 'latency', 'model-delay', 'dropout']) h += `<img src="data:image/svg+xml;base64,${fs.readFileSync(d + n + '.' + lang + '.' + theme + '.svg').toString('base64')}" style="display:block;margin-bottom:34px;width:840px">`;
  await p.setContent(h); await p.waitForTimeout(300); await p.screenshot({ path: out, fullPage: true }); await b.close();
})();
