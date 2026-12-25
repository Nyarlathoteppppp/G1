const fs = require('fs'); const { chromium } = require('playwright');
(async () => {
  const b = await chromium.launch(); const p = await b.newPage({ viewport: { width: 900, height: 700 } });
  for (const font of ['Inter', 'Liberation Sans', 'DejaVu Sans']) for (const n of ['overview', 'latency', 'model-delay', 'dropout']) for (const l of ['en', 'zh']) {
    let s = fs.readFileSync(`/home/user/wt/main/docs/images/realtime/${n}.${l}.light.svg`, 'utf8').replace(/font-family="[^"]*"/, `font-family="'${font}','Noto Sans CJK SC'"`);
    await p.setContent(`<body style="margin:0">${s}</body>`); await p.waitForTimeout(80);
    const r = await p.evaluate(() => {
      const svg = document.querySelector('svg'), vb = svg.viewBox.baseVal, out = []; const T = [...svg.querySelectorAll(':scope > text')].map(e => [e.textContent, e.getBBox()]); const R = [...svg.querySelectorAll(':scope > rect')].map(e => e.getBBox());
      for (const [t, x] of T) {
        const cx = x.x + x.width / 2, cy = x.y + x.height / 2; const box = R.filter(q => cx > q.x && cx < q.x + q.width && cy > q.y && cy < q.y + q.height).sort((a, c) => a.width * a.height - c.width * c.height)[0] || { x: vb.x, width: vb.width, y: vb.y, height: vb.height, whole: true };
        const m = Math.min(x.x - box.x, box.x + box.width - x.x - x.width); if (m < 4) out.push(`${t} | margin ${m.toFixed(1)}${box.whole ? ' (edge of the picture)' : ''}`);
      }
      for (let i = 0; i < T.length; i++) for (let j = i + 1; j < T.length; j++) { const a = T[i][1], c = T[j][1]; const w = Math.min(a.x + a.width, c.x + c.width) - Math.max(a.x, c.x), h = Math.min(a.y + a.height, c.y + c.height) - Math.max(a.y, c.y); if (w > 0 && h > 3.5) out.push(`overlap: "${T[i][0]}" and "${T[j][0]}" by ${w.toFixed(1)} x ${h.toFixed(1)}`); }
      return out;
    });
    if (r.length) console.log(font, n, l, '\n   ' + r.join('\n   '));
  }
  await b.close();
})();
