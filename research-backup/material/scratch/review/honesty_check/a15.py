"""model_delay.summary on made-up rows: does it show falls, time-outs, or the limit?"""
from realtime.benchmarks.model_delay import summary
base=dict(scene="crossing",usage="reference",model="oracle",delay=0.7,lookahead=None,min_clearance_m=0.5,min_pedestrian_gap_m=0.1,off_route_mean_m=0.0,turn_rms=0.0,gate_cut=0.0,usable=0.0)
rows=[base|dict(seed=0,success=True,mode="arrived",time_s=30.0,collisions=[],fallen=False),
      base|dict(seed=1,success=False,mode="goto",time_s=13.7,collisions=[{"t":13.3}],fallen=True),
      base|dict(seed=2,success=False,mode="goto",time_s=120.0,collisions=[],fallen=False)]
print(summary(rows))
