"""Lower bounds, bandwidth and budget arithmetic for the note (all figures are derived, not measured)."""
def vit_gmac(n_tok):                      # n_tok = merged tokens; formula checked in flops.py
    return (310.4e6*4*n_tok/4 + 0)/1e9    # placeholder, replaced below
# Per-image ViT GMAC taken from flops.py (patches N = 4 * merged tokens)
def vit(w, h):
    n = (w//16)*(h//16)
    return n, (310.4e6*n + 49152*n*n)/1e9
res = [(512,288),(640,352),(640,480),(1280,704)]
plat = {  # peak dense operations per second (ops = 2 x MAC)
 'Orin NX 918MHz FP16': 15e12, 'Orin NX 918MHz INT8': 30e12,
 'Orin NX Super FP16': 19e12, 'Orin NX Super INT8': 38e12,
 'AGX Orin FP16': 2048*0 + 64*4*0 + 42.5e12,   # see note: derived 64 TC * 256 FLOP/clk * 1.3 GHz * 2
 'Thor FP16': 258.5e12, 'RTX4060 FP16': 60.5e12, 'RTX4060 INT8': 121e12,
 'RTX4090 FP16': 330.3e12, 'RTX4090 INT8': 660.6e12,
}
print('ViT per image')
for w,h in res:
    n,g = vit(w,h); print(f'{w}x{h}: patches {n}, merged {n//4}, {g:.1f} GMAC, {2*g:.1f} GFLOP')
print('\nLower bound ms per image (100% utilisation)')
for w,h in res:
    n,g = vit(w,h)
    print(f'{w}x{h}: ' + ', '.join(f'{k} {2*g*1e9/v*1e3:.1f}' for k,v in plat.items()))
# Edge-LLM measurement: 265 merged tokens -> 1060 patches
n=1060; g=(310.4e6*n+49152*n*n)/1e9
print(f'\n265 merged tokens = {2*g:.0f} GFLOP; effective: ' + ', '.join(f'{k} {2*g/ms:.1f} TFLOPS' for k,ms in (('Orin Nano 8GB',133.4),('Orin NX',73.3),('AGX Orin',34.3),('Thor',10.9),('Spark',13.3))))
eff={'Orin NX':2*g/73.3,'AGX Orin':2*g/34.3,'Thor':2*g/10.9}
print('scaled estimate ms (measured efficiency):')
for w,h in res:
    n2,g2=vit(w,h); print(f'{w}x{h}: ' + ', '.join(f'{k} {2*g2/e:.1f}' for k,e in eff.items()))
# CPU
print('\nCPU per core lower bound, clock 2.3 / 3.0 GHz')
for name,opc in (('AMX BF16',1024),('AMX INT8',2048),('AVX512 VNNI INT8',256),('AVX512 FP32',64)):
    for f in (2.3e9,3.0e9):
        print(name, f'{f/1e9} GHz', ', '.join(f'{w}x{h} {2*vit(w,h)[1]*1e9/(opc*f)*1e3:.0f} ms' for w,h in res))
# head
print('\nhead GFLOP: 6x300 tok', 2*25.2, ' FP32 dense Orin NX')
print('\nMemory encoder 18846 pts 126.9 TFLOP at measured-efficiency: ', {k: round(126.9e3/e/1e3,1) for k,e in eff.items()})
# Bandwidth
print('\nBandwidth Mbps')
def mb(x): return x*8/1e6
print('MID-360 raw 2083 pkt/s x 1380 B', mb(2083*1380), ' + 42 B eth/IP/UDP hdr', mb(2083*(1380+42)))
print('PointCloud2 200k pts x 22 B', mb(200012*22))
for w,h,f in ((640,480,10),(640,480,30),(1280,720,10),(1280,720,30)): print(f'RGB8 raw {w}x{h}@{f}', round(mb(w*h*3*f),1))
for w,h,f in ((640,480,30),): print(f'Depth16 raw {w}x{h}@{f}', round(mb(w*h*2*f),1))
for bpp in (1.0,2.0,3.0):
    print(f'JPEG {bpp} bpp: 640x480@5 {640*480*bpp*5/1e6:.1f}, @10 {640*480*bpp*10/1e6:.1f}, 1280x720@10 {1280*720*bpp*10/1e6:.1f}')
for bpp in (0.05,0.1,0.2):
    print(f'H.265 {bpp} bpp: 640x480@30 {640*480*bpp*30/1e6:.2f}, 1280x720@30 {1280*720*bpp*30/1e6:.2f}')
for tok,dim,b,f,name in ((300,2560,2,5,'ViT feature FP16 640x480@5'),(300,2560,2,10,'ViT feature FP16 640x480@10'),(300,384,2,5,'projected FP16@5'),(300,384,2,10,'projected FP16@10')):
    print(name, round(tok*dim*b/1e6,3),'MB/img', round(mb(tok*dim*b*f),1))
print('memory KV 18846 tok', 18846*32/1024, 'MiB', 18846*32*1024*8/1e9, 'Gbit; at 300 Mbps', 18846*32*1024*8/300e6, 's; at 940 Mbps', 18846*32*1024*8/940e6,'s')
print('trajectory 10x7 float32 + 200 B header @10Hz', mb((280+200)*10), ' route 78x3 float32 @1Hz', mb((78*3*4+200)))
print('transmission time of one 640x480 frame: raw @300Mbps', 640*480*3*8/300e6*1e3,'ms, JPEG 2bpp', 640*480*2/300e6*1e3, 'ms; 1 GbE raw', 640*480*3*8/940e6*1e3)
# robot displacement during latency
print('\ndisplacement m:', {(v,ms): round(v*ms/1e3,2) for v in (0.5,0.8,1.0,1.5) for ms in (100,200,300,600)})
