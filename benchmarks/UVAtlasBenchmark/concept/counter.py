# counter.py known i n out | fresh thingi|web lo hi count out : independent check of the concept (#4727, measurement only)
import sys,os,json; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import get,ev
os.makedirs(ev.O,exist_ok=True); os.makedirs('/tmp/m/in',exist_ok=True)
open('/tmp/m/in/cube.obj','w').write(''.join('v %d %d %d\n'%(x,y,z) for x in(0,1) for y in(0,1) for z in(0,1))+''.join('f %d %d %d\nf %d %d %d\n'%(a+1,b+1,c+1,a+1,c+1,d+1) for a,b,c,d in [(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)]))
c={t:ev.run('cube',t) for t in('master','xatlas','xfit','build','build+longsplit+repair')}; [ev.show(r) for r in c.values()]
assert c['master']['charts']==3 and c['build']['charts']==6 and c['build+longsplit+repair']['charts']==6 and c['xfit']['st']=='ok'; print('CANARY PASS',flush=True)
def jobs():
    if sys.argv[1]=='known':
        i,n=int(sys.argv[2]),int(sys.argv[3])
        for name in open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'known60.txt')).read().split()[i::n]:
            k=name[0]; r=(get.T if k=='t' else get.W)[int(name[1:].split('_')[0])]; assert name.endswith(r['file_id'][:8])
            yield k,r,name,('xatlas','xfit','build','build+longsplit','build+repair','build+longsplit+repair')
    else:
        k,lo,hi,n=sys.argv[2][0],int(sys.argv[3]),int(sys.argv[4]),int(sys.argv[5]); done=0; rows=get.T if k=='t' else get.W
        for i in range(lo,hi):
            r=rows[i]
            if done>=n: break
            if r['file_id'] in get.ex: continue
            done+=1
            yield k,r,f"{k}{i}_{r['file_id'][:8]}",('master','xatlas','xfit','build','build+longsplit+repair','build+repair','build+longsplit')
with open(sys.argv[-1],'w') as f:
    for k,r,name,T in jobs():
        m=get.one((k,r,name))[1]
        if not isinstance(m,int) or m>20000 or m<20: print('skip',name,m,flush=True); continue
        for t in T:
            R=ev.run(name,t); ev.show(R); ct=R.pop('ct',None)
            if t=='xfit': R['size']=ct
            f.write(json.dumps(R)+'\n'); f.flush(); print('ROW '+json.dumps(R),flush=True)
        for d in('/tmp/m/raw/','/tmp/m/in/',ev.O): [os.remove(d+x) for x in os.listdir(d) if x.startswith(name)]
