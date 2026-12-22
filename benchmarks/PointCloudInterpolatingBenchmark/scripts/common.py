import os, numpy as np, open3d as o3d
from scipy.spatial import cKDTree

WORK=os.environ.get('CO3NE_WORK','/tmp/co3ne')

def read_obj(p):
    V=[];F=[]
    for l in open(p):
        a=l.split()
        if not a: continue
        if a[0]=='v': V.append([float(x) for x in a[1:4]])
        elif a[0]=='f':
            idx=[int(x.split('/')[0])-1 for x in a[1:]]
            for k in range(1,len(idx)-1): F.append([idx[0],idx[k],idx[k+1]])
    return np.array(V,float).reshape(-1,3), np.array(F,int).reshape(-1,3)

def write_obj(p,V,F):
    with open(p,'w') as f:
        for v in V: f.write('v %.17g %.17g %.17g\n'%tuple(v))
        for t in F: f.write('f %d %d %d\n'%tuple(t+1))

def write_xyz(p,P):
    with open(p,'w') as f:
        f.write('%d\n'%len(P))
        for v in P: f.write('%.17g %.17g %.17g\n'%tuple(v))

def sample(V,F,n,rng,weight=None):
    a,b,c=V[F[:,0]],V[F[:,1]],V[F[:,2]]
    A=np.linalg.norm(np.cross(b-a,c-a),axis=1)
    if weight is not None: A=A*weight((a+b+c)/3)
    t=rng.choice(len(F),n,p=A/A.sum())
    r1=np.sqrt(rng.random(n));r2=rng.random(n)
    return (1-r1)[:,None]*a[t]+(r1*(1-r2))[:,None]*b[t]+(r1*r2)[:,None]*c[t]

def spacing(P):
    d,_=cKDTree(P).query(P,2); return float(np.median(d[:,1]))

def scene(V,F):
    s=o3d.t.geometry.RaycastingScene()
    s.add_triangles(np.asarray(V,np.float32),np.asarray(F,np.uint32)); return s

def closest(sc,Q):
    r=sc.compute_closest_points(o3d.core.Tensor(np.asarray(Q,np.float32)))
    pts=r['points'].numpy().astype(float)
    return np.linalg.norm(pts-Q,axis=1), r['primitive_ids'].numpy()

def components(F,nv):
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    e=np.vstack([F[:,[0,1]],F[:,[1,2]]])
    g=coo_matrix((np.ones(len(e)),(e[:,0],e[:,1])),shape=(nv,nv))
    _,lab=connected_components(g,directed=False); return lab[F[:,0]]

def weld(V,F):
    U,inv=np.unique(V,axis=0,return_inverse=True)
    G=inv.ravel()[F]
    G=G[(G[:,0]!=G[:,1])&(G[:,1]!=G[:,2])&(G[:,0]!=G[:,2])]
    return U,G

def topology(F):
    if len(F)==0: return dict(boundary=0,nm_edges=0,nm_verts=0,orient=0)
    de=np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]])
    und=np.sort(de,axis=1)
    u,inv,cnt=np.unique(und,axis=0,return_inverse=True,return_counts=True)
    inv=inv.ravel()
    _,dcnt=np.unique(de,axis=0,return_counts=True)
    # non-manifold vertex: the faces around it form more than one edge-connected fan
    from collections import defaultdict
    vf=defaultdict(list)
    for fi,t in enumerate(F):
        for v in t: vf[v].append(fi)
    nmv=0
    for v,fs in vf.items():
        parent={f:f for f in fs}
        def find(x):
            while parent[x]!=x: parent[x]=parent[parent[x]];x=parent[x]
            return x
        by=defaultdict(list)
        for f in fs:
            for w in F[f]:
                if w!=v: by[w].append(f)
        for l in by.values():
            for f in l[1:]: parent[find(f)]=find(l[0])
        if len({find(f) for f in fs})>1: nmv+=1
    return dict(boundary=int((cnt==1).sum()),nm_edges=int((cnt>2).sum()),nm_verts=nmv,orient=int((dcnt>1).sum()))

def judge(out_obj,P,truth=None,held=None,seed=7):
    """truth: (V,F,label per truth triangle). distances in units of the input spacing s"""
    s=spacing(P); V,F=read_obj(out_obj) if isinstance(out_obj,str) else out_obj
    if len(F)==0: return dict(tris=0,s=s)
    rng=np.random.default_rng(seed)
    r=dict(tris=len(F),s=s); r.update(topology(F))
    Q=sample(V,F,100000,rng); osc=scene(V,F)
    T3=V[F]; area=np.linalg.norm(np.cross(T3[:,1]-T3[:,0],T3[:,2]-T3[:,0]),axis=1)
    longest=np.linalg.norm(T3-np.roll(T3,1,axis=1),axis=2).max(1)
    r['long_area']=float(area[longest>10*s].sum()/area.sum())      # area of triangles with an edge above 10 spacings
    if truth is not None:
        TV,TF,lab=truth
        d,_=closest(scene(TV,TF),Q); r.update(acc_mean=d.mean()/s,acc_p99=np.percentile(d,99)/s,acc_max=d.max()/s)
        T=sample(TV,TF,100000,rng); e,_=closest(osc,T)
        r.update(comp_mean=e.mean()/s,comp_p99=np.percentile(e,99)/s,comp_max=e.max()/s,holes=float((e>2*s).mean()))
        r['dist']=(r['acc_mean']+r['comp_mean'])/2
        r['off']=float((d>2*s).mean())
        if lab.max()>0:
            _,pid=closest(scene(TV,TF),V[F].reshape(-1,3)); l=lab[pid].reshape(-1,3)
            r['bridges']=int(((l[:,0]!=l[:,1])|(l[:,1]!=l[:,2])).sum())
        else: r['bridges']=0
    if held is not None:
        e,_=closest(osc,held); r.update(held_mean=e.mean()/s,held_p99=np.percentile(e,99)/s,holes=float((e>2*s).mean()))
        d,_=cKDTree(np.vstack([P,held])).query(Q); r['far_area']=float((d>4*s).mean())
    return r
