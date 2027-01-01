# table.py rows.jsonl [label]: exclusive thread time per stage and operation, summed over the models
import json,sys,collections
want=sys.argv[2] if len(sys.argv)>2 else None
T=collections.Counter(); tot=0; ms=0; n=0
for l in open(sys.argv[1]):
    r=json.loads(l)
    if want and r['label']!=want: continue
    if r['m'] in('cube','plate'): continue
    n+=1; ms+=r['ms']
    for k,v in r['t'].items():
        if k.startswith('wall|'): continue
        s,stage,op=k.split('|'); T[stage,op]+=v; tot+=v
print('models',n,'wall sum',round(ms),'staged',round(tot))
for (stage,op),v in sorted(T.items(),key=lambda x:-x[1]):
    if v/tot>.004: print(f'{stage:9}{op:16}{v:9.0f}{100*v/tot:6.1f}%')
