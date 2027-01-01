# shard.py thingi|web lo hi count out.jsonl : unused models in row order, joined vertices, at most 20,000 triangles (#4727, measurement only)
import sys,os,json; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import get,ev,numpy as np
import filecmp,os.path
A='join+cut2+build+repair+peel:FREE=1:GRIDN=500'; OLD='old@'+A; FAST=A+':FASTPACK=1:AHEAD=1'
R2=':VH=75:VR=1:BXH=.05'; S2=':BEST2=.03:STARTS=20'; PQ=':PQ=.99'; H=FAST.replace('peel:','peel+hidden:')
N=H+R2+S2+PQ; N_R2=FAST+S2+PQ; N_S2=H+R2+PQ; N_PQ=H+R2+S2   # the whole, and without each part
Q=H+R2+PQ+':EM=1.5:ATT=.25:BEST2=.03:STARTS=k20'; Q1=H+R2+PQ+':EM=1.5:ATT=.25:C1=20'   # round 2: quicker second start; only that start
QN=Q.replace(':ATT=.25','')   # diagnosis on the models of the second check: without attaching
USED=set(open(os.path.dirname(os.path.abspath(__file__))+'/used.txt').read().split())
NAME={OLD:'old',FAST:'fast',N:'new',N_R2:'new-round2',N_S2:'new-start2',N_PQ:'new-sliver','xatlass':'xatlas','master':'master',Q:'quick',Q1:'single',QN:'noattach'}; WARM={OLD,FAST,Q,Q1,QN}
def organic(m):
    v,F,A0,n,E,reg,ra,(big,rig)=ev.geom(f'/tmp/m/in/{m}.obj'); s=t=0
    for (a,b),q in E: l=np.linalg.norm(v[a]-v[b]); t+=l; d=n[q[0]]@n[q[1]]; s+=l*(np.cos(np.radians(30))<d<np.cos(np.radians(.1)))
    return s>=.5*t and ra[big].sum()<=.5*A0.sum()
def runv(m,t):
    if t in WARM: os.environ['UVB_WARM']='3'
    else: os.environ.pop('UVB_WARM',None)
    r=ev.run(m,t); r['arm']=NAME.get(t,t); return r
k,lo,hi,n,out=sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),int(sys.argv[4]),sys.argv[5]
os.makedirs(ev.O,exist_ok=True); os.makedirs('/tmp/m/in',exist_ok=True)
v=[(x,y,z) for x in(0,1) for y in(0,1) for z in(0,1)]; q=[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)]
open('/tmp/m/in/cube.obj','w').write(''.join('v %g %g %g\n'%p for p in v)+''.join('f %d %d %d\nf %d %d %d\n'%(a+1,b+1,c+1,a+1,c+1,d+1) for a,b,c,d in q))
o=[(0,0),(4,0),(4,4),(0,4)];h=[(1,1),(3,1),(3,3),(1,3)];V=[(x,y,z) for z in(0,1) for x,y in o+h];F=[]
for i in range(4):
    j=(i+1)%4; F+=[(8+i,8+j,12+j),(8+i,12+j,12+i),(j,i,4+j),(4+j,i,4+i),(i,j,8+j),(i,8+j,8+i),(4+j,4+i,12+j),(4+i,12+i,12+j)]
open('/tmp/m/in/plate.obj','w').write(''.join('v %g %g %g\n'%p for p in V)+''.join('f %d %d %d\n'%tuple(a+1 for a in t) for t in F))
c={(m,t):runv(m,t) for m in('cube','plate') for t in('master','xatlass','build',OLD,FAST,Q)}; [ev.show(r) for r in c.values()]
assert c['cube','master']['charts']==3 and c['cube','build']['charts']==6 and all(c['cube',t]['split']+c['cube',t]['slit']==0 for t in('master','xatlass','build',OLD,FAST,Q)) and c['cube',Q]['charts']==6
assert c['plate','master']['slit']==2 and c['plate','xatlass']['slit']==0 and c['plate','build']['slit']==0 and c['plate',Q]['slit']==0 and all(c[m,OLD]['charts']==c[m,FAST]['charts'] for m in('cube','plate')); print('CANARY PASS',flush=True)
org=k[0]=='o'; k=k[1:] if org else k; rows=get.T if k=='thingi' else get.W; done=0; L=k[0]; ARMS=[OLD,Q,QN]; import time; t0=time.time()
with open(out,'w') as f:
    for i in range(lo,min(hi,len(rows))):
        if done>=n or time.time()-t0>1260: break
        r=rows[i]
        if r['file_id'] in get.ex or f'{L}{i}' in USED: continue
        name=f"{L}{i}_{r['file_id'][:8]}"; m=get.one((L,r,name))[1]
        if not isinstance(m,int) or m>20000 or m<20: print('skip',name,m,flush=True); continue
        if org and not organic(name): print('not organic',name,flush=True); continue
        done+=1; z=done%len(ARMS); outs={}
        for t in ARMS[z:]+ARMS[:z]:
            R=runv(name,t); outs[t]=R.pop('out',None); ev.show(R); R.pop('ct',None); R['org']=org; f.write(json.dumps(R)+'\n'); f.flush(); print('ROW '+json.dumps(R),flush=True)
        a,b=outs[Q],outs[QN]; print('SAME '+json.dumps([name,bool(a and b and os.path.exists(a) and os.path.exists(b) and filecmp.cmp(a,b,False))]),flush=True)
        for d in('/tmp/m/raw/','/tmp/m/in/',ev.O): [os.remove(d+x) for x in os.listdir(d) if x.startswith(name)]
