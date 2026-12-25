import re
t=open('final.md',encoding='utf-8').read(); L=t.split('\n')
# table column consistency
i=0; bad=0; ntab=0
def cols(s): 
    s=re.sub(r'\\\|','',s); s=re.sub(r'`[^`]*`','c',s); return s.strip().strip('|').count('|')+1
while i<len(L):
    if L[i].startswith('|') and i+1<len(L) and re.match(r'^\|[ :\-|]+\|$',L[i+1]):
        ntab+=1; n=cols(L[i]); j=i
        while j<len(L) and L[j].startswith('|'):
            if cols(L[j])!=n: bad+=1; print('BAD',j+1,cols(L[j]),'!=',n,L[j][:90])
            j+=1
        i=j
    else: i+=1
print('tables',ntab,'bad rows',bad)
print('emoji',re.findall(r'[\U0001F300-\U0001FAFF\u2600-\u27BF]',t)[:5])
for w in ('编写中','定稿时','核实中','更正 R','单位待核','TODO：','待核实仓库'):
    if w in t: print('leftover',w,[k+1 for k,l in enumerate(L) if w in l][:5])
urls=sorted(set(re.findall(r'https?://[^\s)）、|，]+',t))); print(len(urls)); print('\n'.join(urls))
