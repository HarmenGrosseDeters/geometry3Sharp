# wide.py stage shard shards out.jsonl : the drawn sample (wide_sample.csv) through master, the pull request and xatlas (#4727, measurement only)
import sys,os,json,csv,time,collections; H=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,H)
import get,ev,numpy as np
stage,k,n,out=sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),sys.argv[4]; ARMS=['master','pr','xatlass']; CAP={'1':20000,'2':100000,'3':100000,'pilot':100000}[stage]
os.environ['UVB_DEFAULT']='1'   # plain defaults (gap 0.005) for all three; the runs before 2027-01-01 22:00 used 1/256
os.makedirs(ev.O,exist_ok=True); IN='/tmp/m/in/'; os.makedirs(IN,exist_ok=True)
get.CAPB=40e6   # web files carry their pictures: a limit of 8 MB would drop many small meshes
def topo(F):   # of the joined triangles, before the library splits anything
    ed=collections.defaultdict(list); at=collections.defaultdict(list)
    for t,f in enumerate(F):
        for a,b in((f[0],f[1]),(f[1],f[2]),(f[2],f[0])): ed[min(a,b),max(a,b)].append((t,a<b))
        for a in f: at[a].append(t)
    dup=len(F)-len({tuple(sorted(f)) for f in F}); nm=sum(len(q)>2 for q in ed.values()); bor=sum(len(q)==1 for q in ed.values()); ori=sum(len(q)==2 and q[0][1]==q[1][1] for q in ed.values()); bow=0
    for a,T in at.items():
        if len(T)<2: continue
        p={t:t for t in T}
        def fd(x):
            while p[x]!=x: x=p[x]
            return x
        by={}
        for t in T:
            for b in F[t]:
                if b!=a: 
                    if b in by: p[fd(t)]=fd(by[b])
                    else: by[b]=t
        bow+=len({fd(t) for t in T})>1
    return dict(doubled=dup,nonmanifold=nm,border=bor,turned=ori,bowtie=bow)
def prep(r,name):
    raw=f"/tmp/m/raw/{name}{os.path.splitext(r['path'])[1]}"; m=get.one((r['kind'],dict(r),name))[1]
    if not isinstance(m,int): return m,None
    if m<20 or m>CAP: return f'{m} triangles',None
    c=topo(get.LAST); q=ev.lj(ev.sh(['dotnet','/tmp/b/new/UVAtlasBenchmark.dll','crossings',f'{IN}{name}.obj'],t=100)) or {'crossings':'unknown','parts':None}; c.update(crossings=q['crossings'],parts=q['parts'],tris=m)
    return m,c
def cls(c):
    if c['doubled'] or c['nonmanifold'] or c['turned'] or c['bowtie'] or c['crossings'] in('self','unknown','load_failed'): return 'damaged'
    return 'crossing parts' if c['crossings']=='parts' else ('intact closed' if not c['border'] else 'intact open')
def runv(m,t):
    os.environ.pop('UVB_WARM',None)
    if stage=='1' and t!='xatlass': os.environ['UVB_WARM']='3'
    t0=time.time(); r=ev.run(m,t); r['wall']=time.time()-t0; r['arm']='xatlas' if t=='xatlass' else t; r.pop('ct',None); r.pop('out',None); return r
def write(m,V,F): open(f'{IN}{m}.obj','w').write(''.join('v %g %g %g\n'%tuple(p) for p in V)+''.join('f %d %d %d\n'%tuple(a+1 for a in t) for t in F))
# canary: known answers for the maps and for the sorting into groups
v=[(x,y,z) for x in(0,1) for y in(0,1) for z in(0,1)]; F=[t for a,b,c,d in[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)] for t in((a,b,c),(a,c,d))]
w=[(x+.5,y+.4,z+.3) for x,y,z in v]; write('cube',v,F); write('two',v+w,F+[tuple(a+8 for a in t) for t in F]); write('open',v,F[2:]); write('twice',v,F+F[:1])
def c0(m,G): c=topo(G); c['crossings']=ev.lj(ev.sh(['dotnet','/tmp/b/new/UVAtlasBenchmark.dll','crossings',f'{IN}{m}.obj']))['crossings']; return cls(c)
got=[c0('cube',F),c0('two',F+[tuple(a+8 for a in t) for t in F]),c0('open',F[2:]),c0('twice',F+F[:1])]; print('groups',got)
C={t:runv('cube',t) for t in ARMS}; [ev.show(r) for r in C.values()]
assert got==['intact closed','crossing parts','intact open','damaged'] and C['master']['charts']==3 and C['pr']['charts']==6 and C['xatlass']['charts']==6 and all(r['split']+r['slit']+r['overlap_pairs']==0 for r in C.values()); print('CANARY PASS',flush=True)
rows=[r for r in csv.DictReader(open(H+'/wide_sample.csv')) if r['stage']==('2' if stage=='pilot' else stage)]
if stage=='pilot': rows=[r for r in rows if r['kind']=='t'][-3:]+[r for r in rows if r['kind']=='w'][-3:]   # the pilot takes the last ones drawn, they stay in the sample
rows=rows[k::n]; t0=time.time()
with open(out,'w') as f:
    for i,r in enumerate(rows):
        name=f"{r['kind']}{r['row']}_{r['file_id'][:8]}"
        if time.time()-t0>1380: print('LEFT '+json.dumps(name),flush=True); continue
        m,c=prep(r,name)
        if c is None: print('SKIP '+json.dumps([name,str(m)]),flush=True)
        elif stage=='3' and not cls(c).startswith('intact'): print('SKIP '+json.dumps([name,'not intact']),flush=True)
        else:
            z=i%3
            for t in ARMS[z:]+ARMS[:z]:
                R=runv(name,t); R.update(group=cls(c),topo=c,kind=r['kind']); ev.show(R); s=json.dumps(R); f.write(s+'\n'); f.flush(); print('ROW '+s,flush=True)
        for d in('/tmp/m/raw/',IN,ev.O): [os.remove(d+x) for x in os.listdir(d) if x.startswith(name)] if not os.environ.get('KEEP') else 0
