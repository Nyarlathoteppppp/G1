import re
src=open('/home/user/wt/main/docs/figures/charts.py').read()
i=src.index('THEMES'); j=src.index('}\n}',i) if '}\n}' in src[i:] else src.index('\n\n',i)
ns={}; exec(src[i:j+3].split('\n\n')[0],ns); T=ns['THEMES']
def lum(h):
    c=[int(h.lstrip('#')[k:k+2],16)/255 for k in (0,2,4)]; c=[x/12.92 if x<=0.04045 else ((x+0.055)/1.055)**2.4 for x in c]
    return 0.2126*c[0]+0.7152*c[1]+0.0722*c[2]
def cr(a,b): a,b=sorted((lum(a),lum(b)),reverse=True); return (a+0.05)/(b+0.05)
for n,c in T.items():
    print(n,c)
    for bg in ('page','wash','panel','warm'):
        if bg in c: print('  ',bg,{k:round(cr(c[k],c[bg]),2) for k in ('ink','soft','rest','accent','axis','camera') if k in c})
