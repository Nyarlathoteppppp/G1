#!/bin/bash
# snap.sh NAME: frozen copy of the working tree, for long runs while the code goes on changing
D=/tmp/claude-0/s/952302915169/scratchpad/snap/${1:?}; mkdir -p "$D"; cd /home/user/G1 || exit 1
tar cf - --exclude=realtime/.venv --exclude=realtime/third_party --exclude=realtime/build --exclude=__pycache__ --exclude='*.pkl' realtime fusion/results 2>/dev/null | tar xf - -C "$D"
[ -e "$D/realtime/third_party" ] || ln -s /home/user/G1/realtime/third_party "$D/realtime/third_party"
git rev-parse HEAD > "$D/COMMIT"; git diff > "$D/DIFF"; du -shL --exclude=third_party "$D" | cut -f1
