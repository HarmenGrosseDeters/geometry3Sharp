# planted wrong results the judge must flag
from common import *
rng=np.random.default_rng(1)
m=o3d.geometry.TriangleMesh.create_sphere(1.0,60); V,F=weld(np.asarray(m.vertices),np.asarray(m.triangles))
P=sample(V,F,5000,rng); T=(V,F,np.zeros(len(F),int)); s=spacing(P)
def j(v,f,T=T): return judge((v,f),P,T)
good=j(V,F); print('good',{k:round(float(good[k]),3) for k in ('dist','holes','boundary','nm_edges','orient','bridges')})
c=V[F].mean(1); h=j(V,F[c[:,2]<0.9]); print('hole',h['holes']>0.01, h['boundary']>0)
fin=np.vstack([F,[F[0,0],F[0,1],F[100,2]]]); print('fin',j(V,fin)['nm_edges']>0)
fl=F.copy(); fl[0]=fl[0,::-1]; print('flip',j(V,fl)['orient']>0)
sh=j(V*(1+s),F); print('shift',round(float(sh['dist']),2), sh['dist']>good['dist']+0.8)
two=np.vstack([V,V+[2.05,0,0]]); F2=np.vstack([F,F+len(V)]); T2=(two,F2,np.r_[np.zeros(len(F),int),np.ones(len(F),int)])
a=np.argmax(V[:,0]); b=np.argmin(V[:,0])+len(V)
br=np.vstack([F2,[a,b,F[0,0]]]); print('bridge',judge((two,br),P,T2)['bridges']>0, judge((two,F2),P,T2)['bridges']==0)
