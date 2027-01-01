# usage: ev.py out.jsonl variant[,variant] model...   ; variants: master,new,xatlas or a concept mode string with + for ,
import sys,json,subprocess,os,collections,numpy as np,concurrent.futures as cf
O='/tmp/m/out/'
def lj(t):
    for l in reversed(t.splitlines()):
        if l.startswith('{'): return json.loads(l)
def sh(c,env=None,t=170):
    try: return subprocess.run(c,capture_output=True,text=True,timeout=t,env=dict(os.environ,**(env or {}))).stdout
    except subprocess.TimeoutExpired: return ''
def load(f):
    v=[];vt=[];F=[];FT=[]
    for l in open(f):
        p=l.split()
        if not p: continue
        if p[0]=='v': v.append([float(x) for x in p[1:4]])
        elif p[0]=='vt': vt.append([float(x) for x in p[1:3]])
        elif p[0]=='f':
            q=[t.split('/') for t in p[1:4]]; F.append([int(t[0])-1 for t in q]); FT.append([int(t[1])-1 if len(t)>1 and t[1] else 0 for t in q])
    return np.array(v),np.array(vt),np.array(F),np.array(FT)
def uf(n):
    p=list(range(n))
    def fd(a):
        while p[a]!=a: p[a]=p[p[a]]; a=p[a]
        return a
    return p,fd
def geom(inp):
    v,_,F,_=load(inp); T=v[F]; cr=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); L=np.linalg.norm(cr,axis=1);A=L/2;n=cr/np.where(L>0,L,1)[:,None]
    ed=collections.defaultdict(list)
    for t,f in enumerate(F):
        for k in range(3): ed[tuple(sorted((f[k],f[(k+1)%3])))].append(t)
    E=[(k,q) for k,q in ed.items() if len(q)==2]; p,fd=uf(len(F)); c01=np.cos(np.radians(.1))
    flat=lambda q:A[q[0]]>0 and A[q[1]]>0 and n[q[0]]@n[q[1]]>=c01
    for k,q in E:
        if flat(q): p[fd(q[0])]=fd(q[1])
    reg=np.array([fd(t) for t in range(len(F))]); ra=np.bincount(reg,A,len(F)); big=ra>.001*A.sum()
    c30=np.cos(np.radians(30)); al=np.zeros(len(F));shp=np.zeros(len(F));nt=np.bincount(reg,minlength=len(F))
    for k,q in ed.items():
        if len(q)==2 and reg[q[0]]==reg[q[1]]: continue
        l=np.linalg.norm(v[k[0]]-v[k[1]])
        for t in q:
            al[reg[t]]+=l
            if len(q)==1 or n[q[0]]@n[q[1]]<c30: shp[reg[t]]+=l
    global RIG
    RIG=(ra>.01*A.sum())|(big&(nt>1)&(shp>=.5*al))
    return v,F,A,n,E,reg,ra,(big,RIG)
def seams(g,cutfn,lab):
    v,F,A,n,E,reg,ra,(big,rig)=g; c30=np.cos(np.radians(30)); vis=hid=0; inn=set()
    for (a,b),q in E:
        if not cutfn(q[0],q[1],a,b): continue
        l=np.linalg.norm(v[a]-v[b])
        if A[q[0]]>0 and A[q[1]]>0 and n[q[0]]@n[q[1]]<c30: hid+=l
        else: vis+=l
        if reg[q[0]]==reg[q[1]] and big[reg[q[0]]]: inn.add(reg[q[0]])
    ch=collections.defaultdict(set)
    for t in range(len(F)):
        if big[reg[t]] and A[t]>0: ch[reg[t]].add(lab[t])
    split=[r for r in ch if len(ch[r])>1]; slit=[r for r in inn if len(ch[r])==1]; s=np.sqrt(A.sum())
    return dict(vis=vis/s,hid=hid/s,split=len(split),slit=len(slit),flatN=len(ch),splitA=float(ra[split].sum()/A.sum()) if split else 0.,slitA=float(ra[slit].sum()/A.sum()) if slit else 0.)
def atlas(g,f):
    v,F,A,n,E,reg,ra,(big,rig)=g; v2,vt,F2,FT=load(f); p,fd=uf(len(vt))
    for a,b,c in FT: p[fd(b)]=fd(a);p[fd(c)]=fd(a)
    lab=[fd(a) for a in FT[:,0]]
    def cut(s,t,a,b): return len(set(FT[s])&set(FT[t]))<2
    r=seams(g,cut,lab); r['charts']=len(set(lab))
    # stretched flat faces
    a=v2[F2];u=vt[FT];e1=a[:,1]-a[:,0];e2=a[:,2]-a[:,0];l=np.linalg.norm(e1,axis=1);l[l==0]=1;x=e1/l[:,None];N=np.cross(e1,e2);h=np.linalg.norm(N,axis=1);h[h==0]=1;y=np.cross(N/h[:,None],x)
    M=np.stack([np.stack([l,(e2*x).sum(1)],1),np.stack([0*l,(e2*y).sum(1)],1)],1);U=np.stack([u[:,1]-u[:,0],u[:,2]-u[:,0]],2)
    k=rig[reg]&(A>1e-7*A.sum())
    k&=np.abs(np.linalg.det(M))>1e-300
    if k.any(): s=np.linalg.svd(U[k]@np.linalg.inv(M[k]),compute_uv=False); w=A[k]; r['bent']=float(100*w[s[:,0]>1.02*s[:,1]].sum()/A.sum())
    else: r['bent']=0.
    return r
def run(m,t):
    i=f'/tmp/m/in/{m}.obj'; o=f"{O}{m}_{t.replace('+','_').replace('@','_').replace(':','_').replace('.','p').replace('=','')}.obj"
    if t=='xbest': pr=lj(sh(['/tmp/b/xatlas_best',i,o,'--res','1024','--pad','4']))
    elif t=='xatlass':   # scaled by a power of two to an area of about 1000, then scaled back
        import math
        v,_,F,_=load(i); T=v[F]; ar=np.linalg.norm(np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]),axis=1).sum()/2; k=2.0**round(math.log2(1000/ar)/2); si=o+'.in'
        with open(si,'w') as h:
            for l in open(i): q=l.split(); h.write('v '+' '.join(repr(float(x)*k) for x in q[1:4])+'\n' if q and q[0]=='v' else l)
        pr=lj(sh(['/tmp/b/xatlas_driver',si,o,*(('--res','1000','--pad','5') if os.environ.get('UVB_DEFAULT') else ('--res','1024','--pad','4'))])); L=open(o).read().splitlines()
        with open(o,'w') as h:
            for l in L: q=l.split(); h.write(('v '+' '.join(repr(float(x)/k) for x in q[1:4]) if q and q[0]=='v' else l)+'\n')
        os.remove(si)
    elif t=='xatlas': pr=lj(sh(['/tmp/b/xatlas_driver',i,o,'--res','1024','--pad','4']))
    else:
        env={}; b=t
        if t not in('master','new','pr'):
            b=os.environ.get('EXP','exp'); u=t.split('@'); b=u[0] if len(u)>1 else b; q=u[-1].split(':'); env['UVC']=q[0].replace('+',',')
            for z in q[1:]:
                if '=' in z: env['UVC_'+z.split('=')[0]]=z.split('=')[1]
                else: env['UVC_SIDE']=z
            if 'xl' in q[0].split('+'): env['UVC_ARG']=f'/tmp/m/lab/{m}_xatlas.txt'
            if 'uv' in q[0].split('+'): env['UVC_ARG']=f'{O}{m}_xatlas.obj'
        pr=lj(sh(['dotnet',f'/tmp/b/{b}/UVAtlasBenchmark.dll','atlas',i,o,*([] if os.environ.get('UVB_DEFAULT') else ['--padding','0.00390625'])],env))
    pr=pr or {'status':'timeout'}; r={'m':m,'t':t,'st':pr.get('status'),'ms':pr.get('ms'),'ct':pr.get('ct'),'err':pr.get('error'),'frd':pr.get('float_defects')}
    r.update(gap=pr.get('padding'),rule=pr.get('rule'),ms_warm=pr.get('ms_warm'),cpu_warm=pr.get('cpu_warm'),out=o)
    if not os.path.exists(o): return r
    e=lj(sh(['dotnet','/tmp/b/new/UVAtlasBenchmark.dll','measures',i,o,'--samples','50000'])) or {}
    r.update({k:e.get(k) for k in('coverage','tex_rms','seam_visible','overlap_pairs','inverted','degenerate_uv','dist_conf_p95','dist_area_p95','geom_class','faces')}); r.update(atlas(geom(i),o)); return r
def show(r): 
    f=lambda k,p=3: '-' if r.get(k) is None else f'{r[k]:.{p}f}'
    print(f"{r['m'][:14]:14} {r['t'][:26]:26} {str(r['st'])[:8]:8} ch {r.get('charts')} cov {f('coverage')} tex {f('tex_rms',4)} vis {f('vis',2)} hid {f('hid',2)} flat {r.get('flatN')}: split {r.get('split')} slit {r.get('slit')} bent {f('bent',1)} ov {r.get('overlap_pairs')}/{r.get('inverted')}/{r.get('degenerate_uv')} {f('ms',0)}ms",(r.get('err') or '')[:90],flush=True)
if __name__=='__main__':
    J=[(m,t) for m in sys.argv[3:] for t in sys.argv[2].split(',')]
    with cf.ThreadPoolExecutor(3) as ex, open(sys.argv[1],'a') as h:
        for r in ex.map(lambda a:run(*a),J): show(r); (h.write(json.dumps(r)+'\n'),h.flush())
