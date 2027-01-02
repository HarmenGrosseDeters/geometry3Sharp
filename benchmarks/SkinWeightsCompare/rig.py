"""Full skeleton of a glTF figure: one segment per joint (to the child with the longest chain below it; a leaf goes on in its parent's direction), and per joint the nearest of the 17 named bones."""
import numpy as np, figures

def local(x):
    if 'matrix' in x: return np.array(x['matrix'], float).reshape(4,4).T
    qx,qy,qz,w = x.get('rotation',[0,0,0,1]); M=np.eye(4)
    M[:3,:3]=np.array([[1-2*(qy*qy+qz*qz),2*(qx*qy-qz*w),2*(qx*qz+qy*w)],[2*(qx*qy+qz*w),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*w)],[2*(qx*qz-qy*w),2*(qy*qz+qx*w),1-2*(qx*qx+qy*qy)]])*np.array(x.get('scale',[1,1,1]))
    M[:3,3]=x.get('translation',[0,0,0]); return M

def skeleton(g, use=None):
    """(joint ids, segments n x 2 x 3, parent index or -1, names). use: only these joints (with weights)."""
    names,joints,parent=figures.header(g)
    nodes=g['nodes']; memo={}
    def glob(i):
        if i not in memo: memo[i]=(glob(parent[i]) if i in parent else np.eye(4))@local(nodes[i])
        return memo[i]
    J=[j for j in joints if use is None or j in use]; at={j:k for k,j in enumerate(J)}
    P=np.array([glob(j)[:3,3] for j in J])
    def up(j):
        j=parent.get(j)
        while j is not None and j not in at: j=parent.get(j)
        return -1 if j is None else at[j]
    par=[up(j) for j in J]
    kids=[[] for _ in J]
    for k,p in enumerate(par):
        if p>=0: kids[p].append(k)
    size=float(np.linalg.norm(np.ptp(P,0))) or 1.0
    deep={}
    def reach(k):
        if k not in deep: deep[k]=max([np.linalg.norm(P[c]-P[k])+reach(c) for c in kids[k]],default=0.0)
        return deep[k]
    try: lab={k:figures.label(names[J[k]]) for k in range(len(J))}
    except Exception: lab={}
    want={'Hips':('Spine',),'Spine':('Spine','Neck','Head'),'Neck':('Neck','Head')}
    S=np.zeros((len(J),2,3))
    order=sorted(range(len(J)),key=lambda k:len(chain(par,k)))
    for k in order:
        far=[c for c in kids[k] if np.linalg.norm(P[c]-P[k])>1e-4*size]
        pick=None
        if far and lab.get(k) and lab[k][0] in want:
            named=[c for c in far if lab.get(c) and lab[c][0] in want[lab[k][0]]]
            if named: pick=named[0]
        if pick is None and far: pick=max(far,key=lambda c:(np.linalg.norm(P[c]-P[k])+reach(c),-c))
        if pick is not None: S[k]=P[k],P[pick]
        else:
            p=par[k]; d=(S[p,1]-S[p,0]) if p>=0 else np.array([0,.05*size,0])
            if p>=0 and np.linalg.norm(P[k]-P[p])>1e-4*size: d=P[k]-P[p]
            n=np.linalg.norm(d); L=min(.5*n,.05*size)
            S[k]=P[k],P[k]+(d/n*L if n>0 else np.array([0,.02*size,0]))
    return J,S,par,names

def chain(par,k):
    out=[]
    while k>=0 and len(out)<10000: out.append(k); k=par[k]
    return out

def to17(g,J):
    """index in B17 per joint (the nearest named one above it), -1 above the hips; and which joints are collars"""
    names,joints,parent=figures.header(g)
    nm,at=figures.match(names,joints,parent)
    b=[]; collar=[]
    for j in J:
        i=j
        while i is not None and i not in nm: i=parent.get(i)
        b.append(-1 if i is None else nm[i])
        x=figures.label(names[j]); collar.append(bool(x and x[0]=='Shoulder' and j not in nm))
    return np.array(b),np.array(collar),nm
