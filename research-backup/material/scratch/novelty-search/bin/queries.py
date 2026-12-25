import json,re,sys
p='/root/.claude/projects/-home-user-G1/261c2a95-a4fa-54f8-a44b-cd31593c2854/subagents/workflows/wf_b175453d-7aa/agent-a6635d60c63dd308e.jsonl'
seen=set(); n=0
for line in open(p,errors='replace'):
    try: d=json.loads(line)
    except Exception: continue
    m=d.get('message') or {}
    c=m.get('content')
    if not isinstance(c,list): continue
    for b in c:
        if b.get('type')!='tool_use' or b.get('id') in seen: continue
        seen.add(b.get('id')); i=b.get('input') or {}
        if b['name']=='WebSearch': n+=1; print(f"W{n:03d}|{i.get('query','')[:230]}")
        elif b['name']=='Bash':
            cmd=i.get('command','')
            for q in re.findall(r"(?:search_query=|query=)([^\"'&\s]{8,200})",cmd): print('A|'+q[:200])
            if re.search(r'(arxiv_search|s2\.py|asearch|search\.py)',cmd):
                for q in re.findall(r"[\"']([^\"']{12,200})[\"']",cmd)[:30]: print('Q|'+q)
