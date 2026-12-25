#!/bin/bash
# flow.sh NAME : text of pdf/NAME/p.pdf in reading order, folded at 220 columns, in pdf/NAME/f.txt
P=/tmp/claude-0/s/952302915169/scratchpad/design/literature/pdf/$1
pdftotext $P/p.pdf $P/flow.txt 2>/dev/null; tr '\n' ' ' < $P/flow.txt | fold -s -w 220 > $P/f.txt; wc -l $P/f.txt
