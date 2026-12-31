# shard.py thingi|web lo hi count out.jsonl : unused models in row order, joined vertices, at most 20,000 triangles (#4727, measurement only)
import sys,os,json; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import get,ev,numpy as np
A='join+cut2+build+repair+peel:FREE=1:GRIDN=500'; B='build+repair+peel+longsplit:FREE=1'
k,lo,hi,n,out=sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),int(sys.argv[4]),sys.argv[5]
os.makedirs(ev.O,exist_ok=True); os.makedirs('/tmp/m/in',exist_ok=True)
v=[(x,y,z) for x in(0,1) for y in(0,1) for z in(0,1)]; q=[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)]
open('/tmp/m/in/cube.obj','w').write(''.join('v %g %g %g\n'%p for p in v)+''.join('f %d %d %d\nf %d %d %d\n'%(a+1,b+1,c+1,a+1,c+1,d+1) for a,b,c,d in q))
o=[(0,0),(4,0),(4,4),(0,4)];h=[(1,1),(3,1),(3,3),(1,3)];V=[(x,y,z) for z in(0,1) for x,y in o+h];F=[]
for i in range(4):
    j=(i+1)%4; F+=[(8+i,8+j,12+j),(8+i,12+j,12+i),(j,i,4+j),(4+j,i,4+i),(i,j,8+j),(i,8+j,8+i),(4+j,4+i,12+j),(4+i,12+i,12+j)]
open('/tmp/m/in/plate.obj','w').write(''.join('v %g %g %g\n'%p for p in V)+''.join('f %d %d %d\n'%tuple(a+1 for a in t) for t in F))
c={(m,t):ev.run(m,t) for m in('cube','plate') for t in('master','xatlas','build',A,B)}; [ev.show(r) for r in c.values()]
assert c['cube','master']['charts']==3 and c['cube','build']['charts']==6 and all(c['cube',t]['split']+c['cube',t]['slit']==0 for t in('master','xatlas','build',A,B))
assert c['plate','master']['slit']==2 and c['plate','xatlas']['slit']==0 and c['plate','build']['slit']==0; print('CANARY PASS',flush=True)
rows=get.T if k=='thingi' else get.W; done=0; L=k[0]
with open(out,'w') as f:
    for i in range(lo,min(hi,len(rows))):
        if done>=n: break
        r=rows[i]
        if r['file_id'] in get.ex: continue
        name=f"{L}{i}_{r['file_id'][:8]}"; m=get.one((L,r,name))[1]
        if not isinstance(m,int) or m>20000 or m<20: print('skip',name,m,flush=True); continue
        done+=1
        for t in(A,B,'xatlas') if done%2 else ('xatlas',B,A):
            R=ev.run(name,t); ev.show(R); R.pop('ct',None); f.write(json.dumps(R)+'\n'); f.flush(); print('ROW '+json.dumps(R),flush=True)
        for d in('/tmp/m/raw/','/tmp/m/in/',ev.O): [os.remove(d+x) for x in os.listdir(d) if x.startswith(name)]
