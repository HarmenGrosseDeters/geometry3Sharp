# NRW airborne LiDAR (dl-de/zero-2-0). First download into $CO3NE_WORK/dl as <tile>.laz:
# https://www.opengeodata.nrw.de/produkte/geobasis/hm/3dm_l_las/3dm_l_las/3dm_<tile>_1_nw.laz (tiles 32_294_5628, 32_330_5645)
import laspy,os
from common import *
os.makedirs(WORK+'/dl',exist_ok=True)
rng=np.random.default_rng(887)
def emit(name,P):
    d=WORK+'/data/'+name; os.makedirs(d,exist_ok=True)
    P=P-np.floor(P.min(0)); i=rng.permutation(len(P)); h=len(P)//10
    write_xyz(d+'/in.xyz',P[i[h:]]); np.save(d+'/held.npy',P[i[:h]]); print(name,len(P),round(spacing(P[i[h:]]),3))
for t in ('32_294_5628','32_330_5645'):
    l=laspy.read(WORK+'/dl/%s.laz'%t); X=np.stack([l.x,l.y,l.z],1); c=np.asarray(l.classification)
    ok=(c!=7)&(c!=18); X=X[ok]; c=c[ok]
    print(t,len(X),dict(zip(*np.unique(c,return_counts=True))))
    mid=(X[:,:2].min(0)+X[:,:2].max(0))/2
    def win(cx,size,mask): 
        m=mask&(np.abs(X[:,0]-cx[0])<size/2)&(np.abs(X[:,1]-cx[1])<size/2); return X[m]
    emit('lidar_%s_all'%t[3:6],win(mid,50,c>=0))
    emit('lidar_%s_ground'%t[3:6],win(mid+100,80,c==2))
