"""Measures on a skeleton of any shape against the artist's weights; the 17-bone measures of judge.py for human figures."""
import numpy as np, judge

def steps(par):
    n=len(par); D=np.full((n,n),999,np.int32)
    nb=[[] for _ in par]
    for k,p in enumerate(par):
        if p>=0: nb[k].append(p); nb[p].append(k)
    for s in range(n):
        D[s,s]=0; q=[s]
        for u in q:
            for v in nb[u]:
                if D[s,v]==999: D[s,v]=D[s,u]+1; q.append(v)
    return D

class Any:
    def __init__(self,P,F,T,S,par,poses=6,most=25.0,seed=7):
        self.size=float(np.linalg.norm(np.ptp(P,0))); _,self.first=np.unique(np.round(P/self.size,6),axis=0,return_index=True)
        self.P,self.T=P,T; self.near=steps(par)<=2
        rng=np.random.default_rng(seed); self.M=[]; done=[]
        order=sorted(range(len(par)),key=lambda k:self.depth(par,k))
        for _ in range(poses):
            M=np.zeros((len(par),4,4))
            for k in order:
                a=rng.normal(size=3); a/=np.linalg.norm(a); t=np.radians(rng.uniform(-most,most)); K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
                m=np.eye(4); m[:3,:3]=np.eye(3)+np.sin(t)*K+(1-np.cos(t))*K@K; m[:3,3]=S[k,0]-m[:3,:3]@S[k,0]
                M[k]=m if par[k]<0 else M[par[k]]@m
            self.M.append(M)
        E=np.unique(np.sort(np.concatenate([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]),1),axis=0); self.E=E[E[:,0]!=E[:,1]]
        self.true=[judge.skin(P,T,M) for M in self.M]
    @staticmethod
    def depth(par,k):
        d=0
        while par[k]>=0 and d<100000: k=par[k]; d+=1
        return d
    def measure(self,W):
        f=self.first; w,t=W[f],self.T[f]
        ok=((t>=.01).astype(np.float32)@self.near.astype(np.float32))>0
        far=(w*~ok).sum(1)>.2
        d=[];torn=[]
        for M,x in zip(self.M,self.true):
            y=judge.skin(self.P,W,M); d.append(np.linalg.norm(y-x,axis=1)[f]/self.size)
            a=np.linalg.norm(y[self.E[:,0]]-y[self.E[:,1]],axis=1); b=np.linalg.norm(x[self.E[:,0]]-x[self.E[:,1]],axis=1); torn.append((a-b>.02*self.size).mean())
        d=np.array(d)
        return dict(far_bone=round(float(far.mean()),5),any_dist=round(float(d.mean()),5),any_max=round(float(d.max(1).mean()),4),torn=round(float(np.mean(torn)),6))
