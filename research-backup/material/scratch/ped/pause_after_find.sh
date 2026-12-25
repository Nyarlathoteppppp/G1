#!/bin/bash
# Lets the queue finish the search blocks, then stops it from taking new ones: the planner is about to change.
R=/tmp/claude-0/s/952302915169/scratchpad/final/r2
until [ -e $R/find_11.txt ]; do sleep 5; done
touch $R/pause; date -u > $O/ped/paused.txt
