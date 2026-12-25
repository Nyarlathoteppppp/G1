import sys,re,html
s=open(sys.argv[1],encoding='utf8',errors='ignore').read()
s=re.sub(r'(?s)<(script|style).*?</\1>','',s)
s=re.sub(r'(?s)<math[^>]*alttext="([^"]*)".*?</math>',lambda m:' $'+m.group(1)+'$ ',s)
s=re.sub(r'<(p|div|h\d|li|tr|section)[^>]*>','\n',s)
s=re.sub(r'<[^>]+>','',s);s=html.unescape(s)
print(re.sub(r'\n\s*\n+','\n',s))
