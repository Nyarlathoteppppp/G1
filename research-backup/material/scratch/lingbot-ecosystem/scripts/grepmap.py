import os,re,sys,html
root=sys.argv[1]
pat=re.compile(r'.{0,110}(mapless|map-free|map free|without (?:a |any )?(?:prior|pre-?built|global|complete|full)[^.]{0,20} map|prior map|无需[^。]{0,16}地图|无图|先验地图|不依赖[^。]{0,16}地图|不需要[^。]{0,16}地图|未建图|陌生环境|纯 ?RGB|RGB-only|RGB only|monocular|单目|普通摄像头|single camera).{0,150}',re.I)
for d,_,fs in os.walk(root):
    for f in sorted(fs):
        p=os.path.join(d,f)
        if os.path.getsize(p)>8e6: continue
        try: t=open(p,encoding='utf-8',errors='ignore').read()
        except Exception: continue
        if '\x00' in t[:2000]: continue
        t=re.sub(r'<script.*?</script>|<style.*?</style>',' ',t,flags=re.S); t=html.unescape(re.sub(r'<[^>]+>',' ',t)); t=re.sub(r'\s+',' ',t)
        seen=[]
        for m in pat.finditer(t):
            s=m.group(0).strip()
            if not any(s[:60]==x[:60] for x in seen): seen.append(s)
        if seen:
            print('##',p)
            for s in seen[:5]: print('   -',s[:300])
