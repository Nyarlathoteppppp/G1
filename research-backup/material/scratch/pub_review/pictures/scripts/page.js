// node page.js FILE OUT.png WIDTH light|dark scale [reduce]
const fs = require('fs'), path = require('path'); const { chromium } = require('playwright');
const G = '/tmp/claude-0/s/952302915169/scratchpad/ghmd/node_modules/';
const md = require(G + 'markdown-it')({ html: true, linkify: true });
const site = '/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/site';
(async () => {
  const [file, out, width, theme, scale, reduce] = process.argv.slice(2); const css = fs.readFileSync(G + `github-markdown-css/github-markdown-${theme}.css`, 'utf8');
  const html = md.render(fs.readFileSync(path.join(site, file), 'utf8'));
  const page = `<!doctype html><meta charset=utf8><meta name=viewport content="width=device-width"><style>${css} body{margin:0;background:${theme === 'dark' ? '#0d1117' : '#fff'}} .markdown-body{box-sizing:border-box;max-width:1012px;margin:0 auto;padding:${width < 600 ? 16 : 32}px;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","Noto Sans",Helvetica,Arial,"Noto Sans CJK SC",sans-serif}</style><article class="markdown-body">${html}</article>`;
  const tmp = path.join(site, `.p${process.pid}.html`); fs.writeFileSync(tmp, page);
  const b = await chromium.launch(); const p = await b.newPage({ viewport: { width: +width, height: 900 }, deviceScaleFactor: +(scale || 1), colorScheme: theme, reducedMotion: reduce ? 'reduce' : 'no-preference' });
  await p.goto('file://' + tmp); await p.waitForTimeout(500);
  const info = await p.evaluate(() => [...document.images].map(i => [i.currentSrc.split('/').pop(), i.naturalWidth, i.naturalHeight, Math.round(i.getBoundingClientRect().width), Math.round(i.getBoundingClientRect().height), Math.round(i.getBoundingClientRect().top + scrollY)]));
  console.log(file, width, theme, JSON.stringify(info), 'scrollWidth', await p.evaluate(() => document.documentElement.scrollWidth));
  await p.screenshot({ path: out, fullPage: true }); await b.close(); fs.unlinkSync(tmp);
})();
