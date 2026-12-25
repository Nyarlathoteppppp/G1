import json,sys
f=sys.argv[1];out=[]
for line in open(f):
    try:o=json.loads(line)
    except: continue
    m=o.get('message',{});c=m.get('content')
    if isinstance(c,str): out.append((o.get('type'),'text',c));continue
    for b in c or []:
        if b.get('type')=='text': out.append((o['type'],'text',b['text']))
        elif b.get('type')=='tool_use': out.append((o['type'],'USE '+b['name'],json.dumps(b['input'],ensure_ascii=False)))
        elif b.get('type')=='tool_result':
            x=b.get('content'); x=x if isinstance(x,str) else ' '.join(y.get('text','') for y in x or [])
            out.append((o['type'],'RES',x))
json.dump(out,open(sys.argv[2],'w'),ensure_ascii=False)
print(len(out))
