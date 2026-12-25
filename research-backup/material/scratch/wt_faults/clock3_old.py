import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_faults/oldclock")
import clock_old, realtime.g1_adapter.dds_source as d
d.ClockEstimator = clock_old.ClockEstimator
exec(open("/tmp/claude-0/s/952302915169/scratchpad/wt_faults/clock3.py").read())
