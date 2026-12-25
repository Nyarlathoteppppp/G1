"""KV-cache size implied by the released allocation code (no GPU needed)."""
import math
GiB = 1024**3
def v2(w, h, window=64, scale=8, capacity=1024, layers=24, heads=16, dim=64, special=5):
    patches = (w//16)*(h//16)
    patch_pages = min(scale+window, capacity)+1
    special_pages = math.ceil((capacity+1)*special/patches)
    per_layer = (patch_pages+special_pages)*2*patches*heads*dim*2
    return patches, patch_pages, special_pages, per_layer*layers/GiB
def v1(w, h, window=64, scale=8, total=2048, layers=24, heads=16, dim=64, special=6):
    patches = (w//14)*(h//14)
    patch_pages = scale+window+16
    special_pages = math.ceil(total*special/patches)+16
    per_layer = (patch_pages+special_pages)*2*patches*heads*dim*2
    return patches, patch_pages, special_pages, per_layer*layers/GiB
for a in [(512,288),(512,384),(288,512)]:
    print('V2',a,v2(*a), 'cap320', v2(*a,capacity=320)[-1], 'win16', v2(*a,window=16)[-1])
for a in [(518,378),(518,294),(518,154)]:
    print('V1',a,v1(*a),'win16',v1(*a,window=16)[-1])
