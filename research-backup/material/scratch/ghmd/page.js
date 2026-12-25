// node page.js REPO FILE OUT.png WIDTH light|dark [scale]
const fs = require('fs'), path = require('path'); const { chromium } = require('playwright');
const md = require('/tmp/claude-0/s/952302915169/scratchpad/ghmd/node_modules/markdown-it')({ html: true, linkify: true });
const slug = s => s.trim().toLowerCase().replace(/[^\p{L}\p{N}\p{M}\s_-]/gu, '').replace(/ /g, '-');
(async () => {
  const [repo, file, out, width, theme, scale] = process.argv.slice(2); const css = fs.readFileSync(__dirname + `/node_modules/github-markdown-css/github-markdown-${theme}.css`, 'utf8');
  let html = md.render(fs.readFileSync(path.join(repo, file), 'utf8'));
  html = html.replace(/<blockquote>/g, '<blockquote class="q">');
  const page = `<!doctype html><meta charset=utf8><style>${css} body{margin:0;background:${theme === 'dark' ? '#0d1117' : '#fff'}} .markdown-body{box-sizing:border-box;max-width:1012px;margin:0 auto;padding:${width < 600 ? 16 : 32}px;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","Noto Sans",Helvetica,Arial,"Noto Sans CJK SC",sans-serif}</style><article class="markdown-body">${html}</article>`;
  const tmp = path.join(repo, path.dirname(file), '.preview.' + process.pid + '.tmp.html'); fs.writeFileSync(tmp, page);
  const b = await chromium.launch(); const p = await b.newPage({ viewport: { width: +width, height: 900 }, deviceScaleFactor: +(scale || 1), colorScheme: theme });
  await p.goto('file://' + tmp); await p.waitForTimeout(800);
  const bad = await p.evaluate(() => [...document.images].filter(i => !i.complete || !i.naturalWidth).map(i => i.currentSrc || i.src));
  const wide = await p.evaluate(() => document.documentElement.scrollWidth);
  console.log(file, 'broken images:', bad, 'page width', wide, 'height', await p.evaluate(() => document.documentElement.scrollHeight));
  await p.screenshot({ path: out, fullPage: true }); await b.close(); fs.unlinkSync(tmp);
})();
