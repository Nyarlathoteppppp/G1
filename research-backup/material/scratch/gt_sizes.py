import json,sys,urllib.request,collections,concurrent.futures as cf
d=json.load(open('/home/user/data/grandtour/index.json'))
missions=sorted({s['rfilename'].split('/')[0] for s in d['siblings'] if '/' in s['rfilename']})
def tree(m):
    u=f'https://huggingface.co/api/datasets/leggedrobotics/grand_tour_dataset/tree/main/{m}?recursive=true'
    out=[]
    while u:
        r=urllib.request.urlopen(u,timeout=60); out+=json.load(r)
        link=r.headers.get('Link'); u=None
        if link and 'rel="next"' in link: u=link.split('<')[1].split('>')[0]
    return m,{f['path'].split('/',1)[1]:f.get('size',0) for f in out if f['type']=='file'}
res={}
with cf.ThreadPoolExecutor(6) as ex:
    for m,t in ex.map(tree,missions): res[m]=t
json.dump(res,open('/home/user/data/grandtour/sizes.json','w'))
keys=['data/livox_points.tar','data/livox_imu.tar','data/prism_position.tar','data/cpt7_ie_tc_odometry.tar','data/dlio_map_odometry.tar','images/hdr_front.tar','data/hdr_front.tar','images/zed2i_left_images.tar','images/alphasense_front_center.tar','data/hesai_points.tar']
print(len(missions)); print('mission'.ljust(20),*[k.split('/')[-1][:12]+('I' if k.startswith('images') else '') for k in keys])
for m in missions:
    t=res[m]; print(m,*[f"{t.get(k,0)/1e6:12.1f}" for k in keys])
