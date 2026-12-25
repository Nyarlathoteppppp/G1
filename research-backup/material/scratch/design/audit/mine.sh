#!/bin/bash
# Runs one command of mine while my own background series is paused, so that never more than one process of mine computes.
P=$(pgrep -f "python .*scratchpad/design/audit/(rec|many|series|ideal).py")
[ -n "$P" ] && kill -STOP $P
"$@"; R=$?
[ -n "$P" ] && kill -CONT $P 2>/dev/null
exit $R
