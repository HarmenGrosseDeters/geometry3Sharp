import re,sys,statistics as st
R={}; notes=[]
for f in sys.argv[1:]:
    for l in open(f,errors='replace'):
        l=re.sub(r'^\S+Z ','',l.rstrip())
        m=re.match(r'(\d+) (old|new) cores (\d) total ([\d.]+) simplify ([\d.]+) insert ([\d.]+) repair ([\d.]+) improve ([\d.]+) check ([\d.]+) \| (.*)',l)
        if m: R.setdefault((m[1],f if m[1]=='74500' else ''),{})[(m[2],int(m[3]))]=([float(x) for x in m.groups()[3:9]],m[10])
        elif re.match(r'\d+ (MISSING|old|new|over)',l) or re.match(r'shard \d+ done',l): notes.append(l)
print(*notes,sep='\n'); canary=[k for k in R if k[0]=='74500']; print('canary',[set(h for _,h in R[k].values()) for k in canary])
M={k[0]:v for k,v in R.items() if k[0]!='74500'}; closed={i:v for i,v in M.items() if not any('InputNotSupported' in h for _,h in v.values())}
print('models',len(M),'closed',len(closed)); diff=[i for i,v in closed.items() if len({h for _,h in v.values()})!=1]; print('NOT the same:',diff)
from collections import Counter; print(Counter(next(iter(v.values()))[1].split()[0] for v in closed.values()))
S={}
for c in (4,2,1):
    P=[(v[('old',c)][0],v[('new',c)][0]) for v in closed.values() if ('old',c) in v and ('new',c) in v]; 
    if not P: continue
    o,n=sum(a[0] for a,_ in P),sum(b[0] for _,b in P); r=sorted(b[0]/a[0] for a,b in P); q=lambda p:r[min(len(r)-1,int(p*len(r)))]
    print(f'{c} cores: {len(P)} models, sum {o:.1f} -> {n:.1f} s, {100*(1-n/o):.1f} % less; ratio median {st.median(r):.2f}, 10 to 90 % {q(.1):.2f} to {q(.9):.2f}, worst {r[-1]:.2f}; stages old',[round(sum(a[k] for a,_ in P),1) for k in range(1,6)],'new',[round(sum(b[k] for _,b in P),1) for k in range(1,6)])
F=[v for v in closed.values() if all(('new',c) in v and ('old',c) in v for c in (1,2,4))]
for w in ('old','new') if F else ():
    t={c:sum(v[(w,c)][0][0] for v in F) for c in (1,2,4)}; s=(4*t[4]/t[1]-1)/3; print(w,'the same',len(F),'models',{c:round(x,1) for c,x in t.items()},f'serial share by 1 and 4 cores {100*s:.0f} %; by it 8 cores {t[1]*(s+(1-s)/8):.1f} s, 16 cores {t[1]*(s+(1-s)/16):.1f} s')
