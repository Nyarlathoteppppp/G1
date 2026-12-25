# the maps and scans made earlier by hand scripts, under the names of the benchmark
import shutil, numpy as np
from pathlib import Path
O=Path('/tmp/claude-0/s/952302915169/scratchpad')
for m in range(4):
    d=O/'relo2'/f'map{m}'; d.mkdir(exist_ok=True)
    for f in ('color.npz','graph.json','grid.npz','keyframes.npz'): shutil.copy(O/'reloc'/f'map{m}'/f, d/f)
    np.savez(O/'relo2'/f'map{m}_truth.npz', T_world_map=np.load(O/'reloc'/f'map{m}_truth.npz')['T_true_map'])
for a,b in (('queries','places'),('queries_changed','places_changed')): shutil.copy(O/'reloc'/f'{a}.npz', O/'relo2'/f'{b}.npz')
