import asyncio,sys,struct,collections
from websockets.asyncio.client import connect
from realtime.visualization import protocol as pr
async def main(url,dur):
    st=collections.Counter();b={}
    async with connect(url,max_size=None) as ws:
        try:
            async with asyncio.timeout(dur):
                async for m in ws:
                    k,s,t=pr.parse_header(m);st[k.name]+=len(m);await ws.send(struct.pack('<I',s))
                    if k==pr.Type.BLOCKS:b.update(pr.decode_blocks(m))
                    if k==pr.Type.DELETE:[b.pop(x,None) for x in pr.decode_delete(m)]
                    if k==pr.Type.STATUS:last=pr.decode_json(m)
        except TimeoutError:pass
    print(st,len(b),sum(len(v[0]) for v in b.values()));print(last)
asyncio.run(main(sys.argv[1],float(sys.argv[2])))
