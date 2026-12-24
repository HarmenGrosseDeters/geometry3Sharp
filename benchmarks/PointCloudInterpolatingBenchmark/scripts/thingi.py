import json,urllib.request,time,re,random,os,sys
from common import *
os.makedirs(WORK+'/dl',exist_ok=True)
# 10 random Thingi10K models that are closed and manifold after welding, 1k..200k triangles
url='https://huggingface.co/api/datasets/Thingi10K/Thingi10K/tree/main/raw_meshes?recursive=false&limit=1000'
ids=[]
with urllib.request.urlopen(url) as r: ids=[x['path'] for x in json.load(r) if x['path'].endswith('.stl') and 80_000<x['size']<8_000_000]
random.Random(887).shuffle(ids)
rng=np.random.default_rng(887); got=0; tried=0
for p in ids:
    if got==10: break
    time.sleep(2)
    try: urllib.request.urlretrieve('https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/'+p,WORK+'/dl/m.stl')
    except Exception as e: print('fetch',e); time.sleep(20); continue
    tried+=1
    m=o3d.io.read_triangle_mesh(WORK+'/dl/m.stl')
    V,F=weld(np.asarray(m.vertices),np.asarray(m.triangles))
    if len(F)<1000: continue
    t=topology(F)
    if t['boundary'] or t['nm_edges'] or t['nm_verts'] or t['orient']: continue
    name='th_'+re.sub(r'\D','',p.split('/')[-1]); d=WORK+'/data/'+name; os.makedirs(d,exist_ok=True)
    P=sample(V,F,20000,rng); write_xyz(d+'/in.xyz',P)
    np.savez(d+'/truth.npz',V=V,F=F,lab=np.zeros(len(F),int)); got+=1; print(name,len(F))
os.remove(WORK+'/dl/m.stl'); print('tried',tried,'kept',got,'listed',len(ids))
