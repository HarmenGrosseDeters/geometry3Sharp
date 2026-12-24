# usage: run.py <method,...> <case> ...   methods: c1 wrap poisson bpa geogram<k> geogram<k>+fill geogram<k>+repair proto proto-serial proto+fill
# <k> is the Co3Ne radius in median point spacings. VORPALITE points to geogram's vorpalite; build the C# project in Release first.
import os,subprocess,json,time,sys
from common import *
HERE=os.path.dirname(os.path.abspath(__file__))
DLL=os.path.join(HERE,'..','bin','Release','net10.0','PointCloudInterpolatingBenchmark.dll')
def sh(cmd,t=300):
    t0=time.time()
    try: p=subprocess.run(cmd,capture_output=True,text=True,timeout=t,cwd=HERE)
    except subprocess.TimeoutExpired: return 'timeout',t,''
    return ('ok' if p.returncode==0 else 'exit %d'%p.returncode),time.time()-t0,p.stdout
def lib(mode,i,o):
    st,_,out=sh(['dotnet',DLL,mode,i,o])
    if st!='ok': return st,None
    s,ms=out.strip().split('\n')[-1].rsplit(';',1); return s,int(ms)/1000
def o3d_run(kind,d,out):
    code=f'''
from common import *
import time
P=np.loadtxt("{d}/in.xyz",skiprows=1); s=spacing(P); t=time.time()
pc=o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
pc.estimate_normals(o3d.geometry.KDTreeSearchParamKNN(16)); pc.orient_normals_consistent_tangent_plane(16)
if "{kind}"=="poisson": m,_=o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc,depth=8)
else: m=o3d.geometry.TriangleMesh.create_from_point_cloud_ball_pivoting(pc,o3d.utility.DoubleVector([s,2*s,4*s]))
print(time.time()-t); write_obj("{out}",np.asarray(m.vertices),np.asarray(m.triangles))
'''
    st,_,o=sh([sys.executable,'-c',code])
    return st,(float(o.strip().split()[-1]) if st=='ok' else None)
methods=sys.argv[1].split(','); names=sys.argv[2:] or sorted(os.listdir(WORK+'/data'))
for n in names:
    d=os.path.abspath(WORK+'/data/'+n); P=np.loadtxt(d+'/in.xyz',skiprows=1); s=spacing(P)
    diag=np.linalg.norm(P.max(0)-P.min(0))
    truth=held=None
    if os.path.exists(d+'/truth.npz'): z=np.load(d+'/truth.npz'); truth=(z['V'],z['F'],z['lab'])
    else: held=np.load(d+'/held.npy')
    out=os.path.abspath(WORK+'/out/'+n); os.makedirs(out,exist_ok=True)
    for m in methods:
        o='%s/%s.obj'%(out,m)
        if os.path.exists(o): os.remove(o)
        base,_,post=m.partition('+')
        if post: st,t=lib(post,'%s/%s.obj'%(out,base),o)
        elif m in ('c1','wrap'): st,t=lib(m,d+'/in.xyz',o)
        elif m in ('proto','proto-serial'): st,t=lib(m.replace('proto','co3ne'),d+'/in.xyz',o)
        elif m.startswith('geogram'):
            st,t,_=sh([os.environ['VORPALITE'],d+'/in.xyz',o,'profile=reconstruct','co3ne:radius=%.6g%%'%(100*float(m[7:])*s/diag)])
        else: st,t=o3d_run(m,d,o)
        r=dict(name=n,method=m,status=st,time=t,n=len(P))
        if os.path.exists(o): r.update(judge(o,P,truth,held))
        r={k:(float(v) if isinstance(v,np.floating) else v) for k,v in r.items()}
        print(json.dumps(r),flush=True)
        open(WORK+'/out/rows.jsonl','a').write(json.dumps(r)+'\n')
