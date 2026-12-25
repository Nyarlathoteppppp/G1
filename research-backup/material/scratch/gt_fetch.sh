#!/bin/bash
# usage: gt_fetch.sh <mission> <file...>   downloads in parallel with resume
m=$1; shift
base=https://huggingface.co/datasets/leggedrobotics/grand_tour_dataset/resolve/main
for f in "$@"; do
  o=/home/user/data/grandtour/$m/$f; mkdir -p "$(dirname "$o")"
  ( for k in 1 2 3 4 5; do curl -sS -L -C - --retry 5 --retry-delay 3 -m 3000 -o "$o" "$base/$m/$f" && break; sleep 3; done; echo "$(stat -c %s "$o") $m/$f" ) &
done; wait
