#!/bin/bash
# usage: getpdf.sh name url
P=/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/papers
mkdir -p $P/$1
[ -s $P/$1/$1.txt ] && { echo "have $1 $(wc -c < $P/$1/$1.txt)"; exit 0; }
curl -sSL --max-time 120 -A "Mozilla/5.0" -o $P/$1/$1.pdf "$2"
file $P/$1/$1.pdf | cut -c1-140
cat > /tmp/claude-0/s/952302915169/scratchpad/fusion-survey/scripts/p2t.py <<'PY'
import sys, fitz
d = fitz.open(sys.argv[1])
out = open(sys.argv[2], 'w')
for i, p in enumerate(d):
    out.write(f"\n=== PAGE {i+1} ===\n" + p.get_text())
print(len(d), 'pages')
PY
uv run -q --python 3.12 --with pymupdf python -I /tmp/claude-0/s/952302915169/scratchpad/fusion-survey/scripts/p2t.py $P/$1/$1.pdf $P/$1/$1.txt
wc -c $P/$1/$1.txt
