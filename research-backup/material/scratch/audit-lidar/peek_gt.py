import sys, zarr, numpy as np
root=sys.argv[1]
for name in ['livox_points','livox_imu','prism_position','dlio_map_odometry','anymal_state_odometry','tf']:
    try:
        g=zarr.open(f'{root}/x/{name}/{name}',mode='r')
    except Exception as e:
        print(name,'ERR',e); continue
    print('==',name,dict(g.attrs) if len(str(dict(g.attrs)))<1500 else str(dict(g.attrs))[:1500])
    for k in sorted(g.array_keys()):
        a=g[k]; print('  ',k,a.shape,a.dtype,a.chunks)
