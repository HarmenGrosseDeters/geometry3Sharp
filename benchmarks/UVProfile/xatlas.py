# xatlas.py cores out.jsonl model.obj... : median of 3 in-process times of xatlas_driver (no process start counted)
import sys,os,json,math,subprocess,numpy as np
cores=int(sys.argv[1]); cpus=','.join(map(str,range(cores)))
seen=set()
for i in sys.argv[3:]:
    m=os.path.basename(i)[:-4]
    if m in seen: continue
    seen.add(m)
    v=[];F=[]
    for l in open(i):
        p=l.split()
        if p and p[0]=='v': v.append([float(x) for x in p[1:4]])
        elif p and p[0]=='f': F.append([int(x.split('/')[0])-1 for x in p[1:4]])
    v=np.array(v);T=v[np.array(F)];ar=np.linalg.norm(np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]),axis=1).sum()/2
    k=2.0**round(math.log2(1000/ar)/2); si='/tmp/x.obj'
    with open(si,'w') as h:
        for x in v*k: h.write('v %r %r %r\n'%tuple(float(c) for c in x))
        for f in F: h.write('f %d %d %d\n'%tuple(a+1 for a in f))
    ms=[]
    for _ in range(3):
        o=subprocess.run(['taskset','-c',cpus,'/tmp/b/xatlas_driver',si,'/tmp/x.out.obj','--res','1024','--pad','4'],capture_output=True,text=True,timeout=120).stdout
        r=json.loads([l for l in o.splitlines() if l.startswith('{')][-1]); ms.append(r['ms'])
    line=json.dumps({'m':m,'label':'xatlas','st':r['status'],'ms':sorted(ms)[1],'charts':r['charts'],'cores':cores})
    open(sys.argv[2],'a').write(line+'\n'); print('ROW '+line,flush=True)
