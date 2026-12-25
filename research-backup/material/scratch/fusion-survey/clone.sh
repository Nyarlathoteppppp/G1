#!/bin/bash
# usage: clone.sh owner/repo [branch]
set -u
ow=$(echo "${1%%/*}" | tr 'A-Z' 'a-z'); rp="${1##*/}"
dst=/home/user/ref/$ow/$rp
mkdir -p /home/user/ref/$ow
cd /
if find . -maxdepth 1 -name '*:*' | grep -q .; then echo "colon entries in /"; exit 1; fi
if [ -d "$dst/.git" ] && git -C "$dst" rev-parse HEAD >/dev/null 2>&1; then echo "EXISTS $dst $(git -C $dst rev-parse --short HEAD)"; exit 0; fi
br=""; [ $# -ge 2 ] && br="--branch $2"
GIT_LFS_SKIP_SMUDGE=1 timeout 540 git clone -q --depth 1 $br https://github.com/$1 "$dst" 2>&1 | tail -3
if git -C "$dst" rev-parse HEAD >/dev/null 2>&1; then echo "OK $dst $(git -C $dst rev-parse --short HEAD) $(git -C $dst log -1 --format=%cd --date=short) $(du -sh $dst | cut -f1)"; else echo "FAIL $1"; fi
