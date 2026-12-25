#!/bin/bash
# get.sh NAME URL : downloads a PDF into pdf/NAME.pdf and converts it to pdf/NAME.txt
D=/tmp/claude-0/s/952302915169/scratchpad/design/literature/pdf
mkdir -p "$D/$1"; cd "$D/$1" || exit 1
curl -sS -L -m 90 -A "Mozilla/5.0" -o p.pdf "$2" -w "%{http_code} %{size_download} %{content_type}\n"
file p.pdf | cut -c1-120
pdftotext -layout p.pdf p.txt 2>/dev/null && wc -l p.txt
