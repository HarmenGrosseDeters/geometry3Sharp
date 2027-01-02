"""One "ROW {json}" line per figure and variant. run2.py --old dll --new dll [--shard i/n] [--limit k] [--kind human|other] [--data dir] [--keep] [--uids a,b] [--only names]"""
import argparse,csv,hashlib,json,os,struct,subprocess,sys,tempfile,time
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import canary,figures,judge,judge2
from run import download,row
a=argparse.ArgumentParser()
for n,d in (('--old',None),('--new',None),('--shard','0/1'),('--kind','human'),('--data',None),('--uids',''),('--only','')): a.add_argument(n,default=d)
a.add_argument('--limit',type=int,default=0); a.add_argument('--keep',action='store_true'); a.add_argument('--second',action='store_true'); a.add_argument('--budget',type=float,default=1500); a=a.parse_args()
work=a.data or tempfile.mkdtemp(); os.makedirs(work,exist_ok=True); T0=time.time()

def given(full):
    """groups by the joint names, trunk width between the shoulders and hips"""
    b=full['b17']; G=figures.GROUP; S=full['S']; g=np.where(b>=0,G[np.maximum(b,0)],0); quads=[None]*len(b)
    def first(k):
        i=[j for j in range(len(b)) if b[j]==k and (full['par'][j]<0 or b[full['par'][j]]!=k)]
        return S[i[0],0] if i else None
    ls,rs,lh,rh=[first(figures.B17.index(x)) for x in ('LeftUpperArm','RightUpperArm','LeftThigh','RightThigh')]
    if any(x is None for x in (ls,rs,lh,rh)): return g,quads
    m0,m1=(lh+rh)/2,(ls+rs)/2; ax=m1-m0; L=ax@ax
    for k in range(len(b)):
        if b[k] in (0,1,2) and not full['collar'][k]:
            t=sorted(np.clip([(S[k,e]-m0)@ax/L for e in (0,1)],0,1))
            if t[1]-t[0]>.05 and figures.label(full['names'][k]): quads[k]=[lh+(ls-lh)*t[0],rh+(rs-rh)*t[0],lh+(ls-lh)*t[1],rh+(rs-rh)*t[1]]
    return g,quads

def one(uid,rigname,P,F,S,groups,quads,to,judge17,jany,names):
    binary,npz=[os.path.join(work,f'{uid}.{rigname}.{x}') for x in ('bin','npz')]
    with open(binary,'wb') as f:
        f.write(struct.pack('<iii',len(P),len(F),len(S))+P.astype('<f8').tobytes()+F.astype('<i4').tobytes()+S.astype('<f8').tobytes())
        for g,q in zip(groups,quads): f.write(struct.pack('<ii',int(g),q is not None)+(np.array(q,'<f8').tobytes() if q is not None else b''))
    np.savez(npz,P=P,F=F,B=S); hashes={}
    for name in names:
        if a.only and name not in a.only.split(','): continue
        out=os.path.join(work,f'{uid}.{rigname}.{name}'+('.npz' if name=='blender' else '.w'))
        cmd=[sys.executable,os.path.join(HERE,'blender_weights.py'),npz,out,'best'] if name=='blender' else ['dotnet',a.old if name.startswith('old') else a.new,binary,out,'given' if name.endswith('given') else 'groups' if name.endswith('groups') else 'plain']
        t=time.time()
        try: r=subprocess.run(cmd,capture_output=True,timeout=240,text=True)
        except subprocess.TimeoutExpired: row(uid=uid,rig=rigname,v=name,status='timeout'); continue
        if r.returncode or not os.path.exists(out): row(uid=uid,rig=rigname,v=name,status=f'crash {r.returncode} '+r.stderr[-120:]); continue
        x={}
        if name=='blender': z=np.load(out); status,sec,w=('Success',float(z['seconds']),z['W']); x['used']=str(z['used'])
        else:
            data=open(out,'rb').read(); n=data[0]; status=data[1:1+n].decode(); sec=struct.unpack_from('<d',data,1+n)[0]
            w=np.frombuffer(data,'<f4',offset=9+n).reshape(-1,len(S)).astype(float) if status=='Success' else None
            hashes[name]=hashlib.md5(data[9+n:]).hexdigest()
            info=dict(l.split(' ',1) if ' ' in l else (l,'') for l in r.stdout.splitlines())
            x['lib']=info.get('lib','')[:8]
            if name in('new','newgroups'):
                x['why']=info.get('why',''); g=[int(q) for q in info.get('groups','').split(',') if q]; ar=[int(q) for q in info.get('areas','').split(',') if q]
                x['found']=bool(g) or bool(ar); x['same_as_old']=hashes.get(name.replace('new','old'))==hashes[name]; x['areas']=len(ar)
                if to is not None and ar: x['area_on_limb']=bool(any(figures.GROUP[max(to[i],0)]>0 for i in ar))
                if g and groups is not None and to is not None:
                    tr=np.array([figures.GROUP[q] if q>=0 else 0 for q in to]); g=np.array(g); main=np.array(mainb(uid,rigname,to))
                    seen=[]; ok=True
                    for L in range(5):
                        k=set(g[(tr==L)&main].tolist())
                        if L==0: ok&=k<={0}
                        else: ok&=len(k)==1 and 0 not in k and not (k&set(seen)); seen+=list(k)
                    x['right']=bool(ok); x['area_on_limb']=bool(any(tr[i]>0 for i in ar))
            if name=='newgiven': x['same_as_old']=hashes.get('oldgiven')==hashes['newgiven']
        if w is None: row(uid=uid,rig=rigname,v=name,status=status,seconds=round(sec,2),**x); continue
        if judge17 is not None:
            w17=np.zeros((len(w),17)); b=np.maximum(to,0)
            for k in range(len(b)): w17[:,b[k]]+=w[:,k]
            E=np.eye(5)[figures.GROUP]; gp,gt=(w17@E)[judge17.first],(judge17.T@E)[judge17.first]
            lost=(gt[:,1:]>.5)&(gp[:,1:]<.2); x['lost']=round(float(lost.any(1).mean()),5)  # the artist has it on a limb, here it hardly follows that limb
            x['lost_limb']=round(max(float(lost[gt[:,k+1]>.5,k].mean()) if (gt[:,k+1]>.5).any() else 0 for k in range(4)),4)
            m=judge17.measure(w17); x.update({k:m[k] for k in ('unweighted','wrong','across','dist','dist_max','l1')})
        if jany is not None:
            tot=w.sum(1,keepdims=True); x.update(jany.measure(np.where(tot>1e-6,w/np.maximum(tot,1e-12),0))); x['unweighted']=round(float((tot<.5).mean()),5)
        if x.get('unweighted',0)>.01: status='unweighted'
        row(uid=uid,rig=rigname,v=name,status=status,seconds=round(sec,2),wall=round(time.time()-t,1),bones=len(S),**x)
        if a.keep: np.save(os.path.join(work,f'{uid}.{rigname}.{name}.npy'),w.astype(np.float32))
MAIN={}
def mainb(uid,rigname,to): return MAIN[uid,rigname]

def figure(uid,P,F,W,B,full):
    H=judge.Figure(P,W,B) if W is not None else None
    if W is not None:
        MAIN[uid,'17']=[True]*17
        g17=figures.GROUP; areas=[None]*17
        one(uid,'17',P,F,B,g17,areas,np.arange(17),H,None,['old','new','blender'])
    if full is None: return
    n=len(full['S'])
    if W is not None:
        names=[figures.label(x) for x in full['names']]
        MAIN[uid,'full']=[x is not None and x[0]!='Shoulder' for x in names]
        g,q=given(full); J=judge2.Any(P,F,full['W'],full['S'],full['par'])
        one(uid,'full',P,F,full['S'],g,q,full['b17'],H,J,['old','new','oldgiven','newgiven','blender'] if uid!='canary' else ['old','new'])
    else: one(uid,'full',P,F,full['S'],[0]*n,[None]*n,None,None,judge2.Any(P,F,full['W'],full['S'],full['par']),['old','new','blender'])
P,F,W,B=canary.figure(); figure('canary',P,F,W,B,None)
rows=[r for r in csv.DictReader(open(os.path.join(HERE,'fresh.csv'))) if r['kind']==a.kind]
if a.uids: rows=[r for r in rows if any(r['uid'].startswith(u) for u in a.uids.split(','))]
if a.limit: rows=rows[:a.limit]
i,n=map(int,a.shard.split('/'))
for r in rows[i::n]:
    uid=r['uid']
    if time.time()-T0>a.budget: row(uid=uid,v='file',status='out of time'); continue
    try:
        cache=os.path.join(work,uid+'.glb')
        if os.path.exists(cache): data=open(cache,'rb').read()
        else:
            data=download(r['path'])
            if a.keep: open(cache,'wb').write(data)
        P,F,W,B,full=figures.load(data,a.kind=='human')
        if len(full['S'])<5: raise figures.Reject('fewer than 5 bones with weight')
    except figures.Reject as e: row(uid=uid,v='file',status='left out: '+str(e)); continue
    except Exception as e: row(uid=uid,v='file',status='unread: '+type(e).__name__+' '+str(e)[:60]); continue
    if a.second:
        row(uid=uid,v='file',status='measured',bones=len(full['S']))
        try:
            for every in (False,True):
                figures.ALL=every
                if every: P,F,W,B,full=figures.load(data,True)
                r='all' if every else 'full'; MAIN[uid,r]=[x is not None and x[0]!='Shoulder' for x in map(figures.label,full['names'])]; g,q=given(full)
                one(uid,r,P,F,full['S'],g,q,full['b17'],judge.Figure(P,W,B),None,['old','new'] if every else ['old','new','oldgiven','oldgroups','newgroups'])
        except Exception as e: row(uid=uid,v='harness',status=f'error {type(e).__name__}: {e}'[:200])
        figures.ALL=False
        for f in os.listdir(work):
            if f.startswith(uid) and not a.keep: os.remove(os.path.join(work,f))
        continue
    row(uid=uid,v='file',status='measured',vertices=len(P),triangles=len(F),bones=len(full['S']))
    try: figure(uid,P,F,W,B,full)
    except Exception as e: row(uid=uid,v='harness',status=f'error {type(e).__name__}: {e}'[:200])
    if not a.keep:
        for f in os.listdir(work):
            if f.startswith(uid): os.remove(os.path.join(work,f))
