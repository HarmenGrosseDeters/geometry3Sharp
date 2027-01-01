import csv,sys,os,urllib.request,subprocess,numpy as np,concurrent.futures as cf
G=os.environ.get('G3','.')+'/'
TB="https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/2d5d3b2f3cd3711028ad75b12788c13b25559ec6/"
WB="https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
T=list(csv.DictReader(open(G+'demos/PrintPrep/data/random_order.csv')));W=list(csv.DictReader(open(G+'demos/PrintPrep/data/web_random_order.csv')))
ex={l.strip() for f in('thingi','web') for l in open(G+f'benchmarks/UVAtlasBenchmark/exclude_{f}.txt')}
os.makedirs('/tmp/m/raw',exist_ok=True);os.makedirs('/tmp/m/in',exist_ok=True)
CAPB=8e6   # largest file
LAST=None   # the joined triangles of the last model
def weld(raw,out):
    global LAST
    o=out+'.r.obj'; subprocess.run(['dotnet','/tmp/b/new/UVAtlasBenchmark.dll','to-obj',raw,o],capture_output=True,timeout=100)
    v=[];f=[]
    for l in open(o):
        p=l.split()
        if p and p[0]=='v': v.append(tuple(p[1:4]))
        elif p and p[0]=='f': f.append([int(x.split('/')[0])-1 for x in p[1:4]])
    m={};ix=[m.setdefault(x,len(m)) for x in v]
    f=[[ix[a] for a in t] for t in f]; f=[t for t in f if len(set(t))==3]
    LAST=f
    with open(o,'w') as h:
        for x in m: h.write('v '+' '.join(x)+'\n')
        for t in f: h.write('f %d %d %d\n'%tuple(a+1 for a in t))
    subprocess.run(['dotnet','/tmp/b/new/UVAtlasBenchmark.dll','to-obj',o,out],capture_output=True,timeout=100); os.remove(o); return len(f)
def one(a):
    import time
    for w in (15,30,60,0):   # the host asks for fewer requests: wait and ask again
        r=one0(a); time.sleep(.5)
        if '429' not in str(r[1]) or not w: return r
        time.sleep(w)
def one0(a):
    k,r,name=a
    try:
        p=f"/tmp/m/raw/{name}{os.path.splitext(r['path'])[1]}"
        if not os.path.exists(p):
            B=TB if k=='t' else WB
            s=int(urllib.request.urlopen(urllib.request.Request(B+r['path'],method='HEAD'),timeout=20).headers['Content-Length'])
            if s>CAPB: return name,'big'
            urllib.request.urlretrieve(B+r['path'],p)
        return name,weld(p,f'/tmp/m/in/{name}.obj')
    except Exception as e: return name,repr(e)[:80]
if __name__=='__main__':
    J=[]
    for a in sys.argv[1:]:
        k,x=a[0],a[1:]
        if '-' in x:
            lo,hi=map(int,x.split('-'))
            for i in range(lo,hi):
                r=(T if k=='t' else W)[i]
                J.append((k,r,f'{k}{i}_{r["file_id"][:8]}') if r['file_id'] not in ex else None)
        elif k=='t': r=[r for r in T if r['file_id']==x][0]; J.append((k,r,x))
        else: r=W[int(x)]; J.append((k,r,f'w{x}'))
    with cf.ThreadPoolExecutor(4) as e:
        for o in e.map(one,[j for j in J if j]): print(*o,flush=True)
