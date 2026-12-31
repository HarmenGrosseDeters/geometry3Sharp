import sys,os,glob,json,concurrent.futures as cf; sys.path.insert(0,'/tmp/s'); from ev import *
os.makedirs('/tmp/m/lab',exist_ok=True)
def one(m):
    i=f'/tmp/m/in/{m}.obj'; pre=f'/tmp/m/lab/{m}'
    for f in glob.glob(pre+'_*'): os.remove(f)
    pr=lj(sh(['dotnet','/tmp/b/dump/UVAtlasBenchmark.dll','atlas',i,f'{O}{m}_dump.obj','--padding','0.00390625'],{'UVD':pre})); g=geom(i); R={}
    for s in('raw','split'):
        L={}
        for l in open(f'{pre}_{s}.txt'): a,b=map(int,l.split()); L[a]=b   # a later pass overwrites
        lab=[L.get(t,-1) for t in range(len(g[1]))]; R[s]=seams(g,lambda a,b,x,y:lab[a]!=lab[b],lab); R[s]['charts']=len(set(lab))
    R['master']=atlas(g,f'{O}{m}_dump.obj')
    # xatlas labels
    v2,vt,F2,FT=load(f'{O}{m}_xatlas.obj'); p,fd=uf(len(vt))
    for a,b,c in FT: p[fd(b)]=fd(a);p[fd(c)]=fd(a)
    open(pre+'_xatlas.txt','w').write('\n'.join(str(fd(a)) for a in FT[:,0]))
    R['xatlas']=atlas(g,f'{O}{m}_xatlas.obj')
    for t in('master','xatlas','build'):   # repack with xatlas
        o=f'{O}{m}_{t}_xp.obj'; q=lj(sh(['/tmp/b/repack',f'{O}{m}_{t}.obj',o])); e=lj(sh(['dotnet','/tmp/b/new/UVAtlasBenchmark.dll','measures',i,o,'--samples','50000'])) or {}
        R[t+'_xp']={'cov':e.get('coverage'),'tex':e.get('tex_rms'),'st':(q or {}).get('status')}
    return m,R,pr['ct'],pr['ms']
S={};T={};tm=0
with cf.ThreadPoolExecutor(3) as ex:
    for m,R,ct,ms in ex.map(one,sys.argv[1:]):
        print(m,' | '.join(f"{k} vis {R[k]['vis']:.2f} sp {R[k]['split']} sl {R[k]['slit']} ch {R[k]['charts']}" for k in('raw','split','master','xatlas')),'| repack',{k:(R[k]['cov'] and round(R[k]['cov'],3)) for k in R if k.endswith('_xp')},{k:round(x) for k,x in ct.items()},round(ms),flush=True)
        for k in('raw','split','master','xatlas'):
            for q in('vis','hid','split','slit','charts'): S[k,q]=S.get((k,q),0)+R[k][q]
        for k,x in ct.items(): T[k]=T.get(k,0)+x
        tm+=ms; json.dump(R,open(f'/tmp/s/steps_{m}.json','w'))
for k in('raw','split','master','xatlas'): print(k,{q:round(S[k,q],2) for q in('vis','hid','split','slit','charts')})
print({k:round(x) for k,x in T.items()},'total',round(tm))
