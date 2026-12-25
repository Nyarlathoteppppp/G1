"""Render Markdown the way GitHub does (cmark-gfm) and compute GitHub heading slugs."""
import re, sys, unicodedata, subprocess, os
from urllib.parse import unquote, urlsplit
sys.path.insert(0, '/tmp/claude-0/s/952302915169/scratchpad/pub_review/links/site')
import cmarkgfm
from cmarkgfm.cmark import Options
from bs4 import BeautifulSoup

OPTS = Options.CMARK_OPT_UNSAFE | Options.CMARK_OPT_FOOTNOTES | Options.CMARK_OPT_SOURCEPOS

def render(text):
    return cmarkgfm.github_flavored_markdown_to_html(text, OPTS)

def word(c):
    k = unicodedata.category(c)
    return k[0] in 'LMN' or k == 'Pc'

def slug(text):
    # html-pipeline: ascii downcase, drop [^\p{Word}\- ], spaces -> hyphen
    t = ''.join(ch.lower() for ch in text)
    t = ''.join(ch for ch in t if word(ch) or ch in '- ')
    return t.replace(' ', '-')

def headings(soup):
    seen = {}
    out = []
    for h in soup.find_all(re.compile('^h[1-6]$')):
        text = h.get_text().strip().replace('\n', ' ')
        s = slug(text)
        n = seen.get(s, 0)
        seen[s] = n + 1
        out.append((h.get('data-sourcepos', ''), h.name, text, s if n == 0 else f'{s}-{n}'))
    return out

class Doc:
    def __init__(self, path, text):
        self.path = path
        self.text = text
        self.html = render(text)
        self.soup = BeautifulSoup(self.html, 'lxml')
        self.heads = headings(self.soup)
        self.anchors = {h[3] for h in self.heads}
        for t in self.soup.find_all(True):
            for a in ('id', 'name'):
                v = t.get(a)
                if v and t.name != 'input':
                    self.anchors.add(v)
        self.lines = text.split('\n')

    def line_of(self, needle, start=0):
        return [i + 1 for i, l in enumerate(self.lines) if needle in l]

def git_files(root, rev=None):
    if rev:
        out = subprocess.run(['git', '-C', root, 'ls-tree', '-r', '-z', '--name-only', rev], capture_output=True, check=True).stdout
    else:
        out = subprocess.run(['git', '-C', root, 'ls-files', '-z'], capture_output=True, check=True).stdout
    return [p.decode() for p in out.split(b'\0') if p]
