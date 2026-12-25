import re, sys, html
t = open(sys.argv[1], encoding="utf8", errors="replace").read()
t = re.sub(r"(?s)<(script|style|svg|nav|footer)[^>]*>.*?</\1>", " ", t); t = re.sub(r"(?i)</(p|div|tr|li|h\d|pre|table|br)>|<br\s*/?>", "\n", t); t = re.sub(r"(?i)</t[dh]>", " | ", t)
t = html.unescape(re.sub(r"<[^>]+>", " ", t)); print("\n".join(x for x in (re.sub(r"\s+", " ", l).strip() for l in t.split("\n")) if x))
