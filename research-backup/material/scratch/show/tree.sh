#!/bin/bash
# tree.sh COMMIT: puts the presentable part of COMMIT into the working copy of main (/home/user/wt/main), staged but not committed
set -e
c=$(git -C /home/user/G1 rev-parse "$1"); w=/home/user/wt/main; cd /home/user/G1
[ -d "$w" ] || git worktree add --detach "$w" origin/main
cd "$w"; git reset -q --hard origin/main
git checkout -q "$c" -- realtime docs ARCHITECTURE.md BENCHMARKS.md SYSTEM_AUDIT.md .gitignore NOTICE README.md README.en.md
git rm -rq --cached docs/realtime/notes; rm -r docs/realtime/notes
git status --short | awk '{print $1}' | sort | uniq -c; git diff --cached --stat | tail -1
