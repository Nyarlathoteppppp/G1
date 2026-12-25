#!/bin/bash
# run python with the pinned lidar env
cd /tmp/claude-0/s/952302915169/scratchpad/audit-lidar/src/lidar && exec uv run --offline --python 3.12 --with-requirements requirements.txt python -B "$@"
