import json,sys,collections
d=json.load(open(sys.argv[1])); fr=[f['name'] for f in d['shared']['frames']]
mn=float(sys.argv[2]) if len(sys.argv)>2 else 0.4; root=sys.argv[3] if len(sys.argv)>3 else 'Main'
def short(n):
    n=n.split('(')[0]; return '.'.join(n.split('!')[-1].split('.')[-2:])[-70:]
best=None
for p in d['profiles']:
    st=[];last=0;T=collections.defaultdict(float);C=collections.defaultdict(set);tot=0
    for e in p['events']:
        t=e['at']; dt=t-last; last=t
        if st and dt>0:
            names=[short(fr[i]) for i in st]
            idx=[k for k,n in enumerate(names) if root in n]
            if idx:
                path=tuple(names[idx[0]:]); 
                for k in range(1,len(path)+1): T[path[:k]]+=dt; C[path[:k-1]].add(path[:k])
                tot+=dt
        if e['type']=='O': st.append(e['frame'])
        else: st.pop()
    if tot and (best is None or tot>best[0]): best=(tot,T,C)
tot,T,C=best
def show(p,d):
    for c in sorted(C[p],key=lambda c:-T[c]):
        if T[c]/1000<mn: continue
        print(f"{'  '*d}{T[c]/1000:6.1f} {c[-1]}")
        if d<int(sys.argv[4]) if len(sys.argv)>4 else 14: show(c,d+1)
show((),0)
