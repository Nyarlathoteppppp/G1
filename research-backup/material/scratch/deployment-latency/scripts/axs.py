import sys, urllib.request, urllib.parse, re, ssl, time
import xml.etree.ElementTree as E
ctx = ssl.create_default_context(cafile='/root/.ccr/ca-bundle.crt')
def q(s, n=5):
    u = 'https://export.arxiv.org/api/query?' + urllib.parse.urlencode(dict(search_query=s, max_results=n, sortBy='relevance'))
    for k in range(4):
        try:
            d = urllib.request.urlopen(urllib.request.Request(u, headers={'User-Agent': 'research-script/1.0'}), context=ctx, timeout=40).read(); break
        except Exception as e: time.sleep(4 * (k + 1)); err = e
    else: print('ERR', s, err); return
    r = E.fromstring(d); ns = {'a': 'http://www.w3.org/2005/Atom'}
    print('##', s)
    for e in r.findall('a:entry', ns):
        print(' ', e.find('a:id', ns).text.split('/')[-1], e.find('a:published', ns).text[:10], re.sub(r'\s+', ' ', e.find('a:title', ns).text))
for a in sys.argv[1:]: q(a); time.sleep(3)
