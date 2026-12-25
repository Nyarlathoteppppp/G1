import sys,json
for l in open(sys.argv[1]):
    r=json.loads(l); t=r['timing']; print(r['query'][:45],'|',r['centers'],'|',r['text'][:100] if not r['centers'] else '',r['finish'],'passes',t['passes'],'prefill',t['prefill_s'],'pass',t['per_pass_s'],'total',t['decode_s'],'load',r['load'])
