import sys,time,numpy as np,pytetwild
src,dst,eps=sys.argv[1],sys.argv[2],float(sys.argv[3])
L=open(src).read().split('\n');nv,nt=map(int,L[0].split())
V=np.array([l.split() for l in L[1:nv+1]],float);F=np.array([l.split() for l in L[nv+1:nv+nt+1]],np.int32)
t=time.time();v,T=pytetwild.tetrahedralize(V,F,epsilon=eps,num_threads=2);s=time.time()-t
with open(dst,'w') as o:
    o.write(f'{len(v)} {len(T)}\n');o.writelines(' '.join(repr(float(c)) for c in p)+'\n' for p in v);o.writelines(' '.join(str(int(c)) for c in p)+'\n' for p in T)
print(f'time,{s:.1f}',flush=True)
