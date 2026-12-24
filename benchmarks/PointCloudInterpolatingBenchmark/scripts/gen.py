from common import *
import os
N=20000
def tm(m): return weld(np.asarray(m.vertices),np.asarray(m.triangles))
def torus():
    nu,nv=400,160
    u,v=np.meshgrid(np.arange(nu)*2*np.pi/nu,np.arange(nv)*2*np.pi/nv,indexing='ij')
    V=np.stack([(3+np.cos(v))*np.cos(u),(3+np.cos(v))*np.sin(u),np.sin(v)],-1).reshape(-1,3)
    F=[]
    for i in range(nu):
        for j in range(nv):
            a=i*nv+j;b=(i+1)%nu*nv+j;c=(i+1)%nu*nv+(j+1)%nv;d=i*nv+(j+1)%nv
            F+=[[a,b,c],[a,c,d]]
    return V,np.array(F)
def box(ext,off=(0,0,0)):
    m=o3d.geometry.TriangleMesh.create_box(*ext); V,F=tm(m); return V+off,F
def join(a,b):
    return np.vstack([a[0],b[0]]),np.vstack([a[1],b[1]+len(a[0])])
def emit(name,V,F,P,lab=None):
    d=WORK+'/data/'+name; os.makedirs(d,exist_ok=True)
    write_xyz(d+'/in.xyz',P); np.savez(d+'/truth.npz',V=V,F=F,lab=np.zeros(len(F),int) if lab is None else lab)
rng=np.random.default_rng(2026)
S=tm(o3d.geometry.TriangleMesh.create_sphere(1.0,100)); emit('sphere',*S,sample(*S,N,rng))
T=torus(); diag=np.linalg.norm(T[0].max(0)-T[0].min(0))
emit('torus_canary6k',*T,sample(*T,6000,rng))
emit('torus_clean',*T,sample(*T,N,rng))
emit('torus_noise',*T,sample(*T,N,rng)+rng.normal(0,0.01*diag,(N,3)))
P=sample(*T,int(N*1.05),rng); P=P[np.linalg.norm(P-[4,0,0],axis=1)>0.6]; emit('torus_hole',*T,P)
emit('torus_uneven',*T,sample(*T,N,rng,weight=lambda c:10**(0.5+0.5*np.cos(np.arctan2(c[:,1],c[:,0])))))
C=box((1,1,1)); emit('cube',*C,sample(*C,N,rng))
# two slabs with a gap of g spacings; thin plate of thickness 2 spacings
for g in (2,6):
    s=0.0075
    for _ in range(3):   # gap depends on the spacing, which depends on the geometry
        A=join(box((1,1,0.2)),box((1,1,0.2),(0,0,0.2+g*s))); P=sample(*A,N,np.random.default_rng(g)); s=spacing(P)
    emit('gap%d'%g,*A,P,lab=np.r_[np.zeros(len(A[1])//2,int),np.ones(len(A[1])//2,int)])
s=0.0055
for _ in range(3):
    B=box((1,1,2*s)); P=sample(*B,N,np.random.default_rng(5)); s=spacing(P)
emit('plate2',*B,P)
for d in sorted(os.listdir(WORK+'/data')):
    l=open(WORK+'/data/%s/in.xyz'%d).read().split('\n'); P=np.loadtxt(l[1:])
    print(d,len(P),round(spacing(P),5))
