import json,sys,collections
d=json.load(open(sys.argv[1])); fr=[f['name'] for f in d['shared']['frames']]
def short(n):
    n=n.split('(')[0]; return '.'.join(n.split('!')[-1].split('.')[-2:])[-70:]
S=[short(x) for x in fr]
best=None
for p in d['profiles']:
    st=[];last=0;I=collections.Counter();Self=collections.Counter();tot=0
    for e in p['events']:
        dt=e['at']-last; last=e['at']
        if st and dt>0:
            ns=[S[i] for i in st]; tot+=dt
            if not any('RepairSession.Run' in n for n in ns): pass
            for n in set(ns): I[n]+=dt
            k=[n for n in ns if n not in('CPU_TIME','UNMANAGED_CODE_TIME')]; Self[k[-1] if k else '?']+=dt
        if e['type']=='O': st.append(e['frame'])
        else: st.pop()
    if any('RepairSession.RunCore' in S[i] for i in range(len(S)) if I[S[i]]>0) and (best is None or tot>best[0]): best=(tot,I,Self)
tot,I,Se=best
print('INCL'); 
for n,t in I.most_common(130):
    print(f"{t/1000:6.1f} {n}",end=' ; ')
print('\nSELF')
for n,t in Se.most_common(45): print(f"{t/1000:6.1f} {n}")
