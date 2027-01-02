"""Fresh sample: shards not used before, no figure and no uploader of sample.csv. Writes fresh.csv (kind human / other) and the joint segments (headers only)."""
import csv, gzip, json, random, struct, time, urllib.request, sys, pickle
from concurrent.futures import ThreadPoolExecutor
import figures
BASE='https://huggingface.co/datasets/allenai/objaverse/resolve/556637099bf4fa79ea7b239d0d9c328b8a2e9ac8'
def get(url, rng=None):
    for wait in (3,10,30,60,None):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, headers={'Range': rng} if rng else {}), timeout=60) as r: return r.read()
        except OSError:
            if wait is None: raise
            time.sleep(wait)
paths=json.loads(gzip.decompress(get(BASE+'/object-paths.json.gz')))
every=[f'000-{b:03d}' for b in range(160)]
old=random.Random(20270102).sample(every,16)
rng=random.Random(20270103)
new=rng.sample([s for s in every if s not in old],20)
used={r['uid'] for r in csv.DictReader(open('sample.csv'))}
def meta(s): return json.loads(gzip.decompress(get(f'{BASE}/metadata/{s}.json.gz')))
with ThreadPoolExecutor(6) as p: M=dict(zip(old+new,p.map(meta,old+new)))
seen=set()
for s in old:
    for u,v in M[s].items():
        if u in used: seen.add(v['user']['uid'])
print('old uploaders',len(seen))
cand={}
for s in new:
    for u,v in M[s].items():
        if v.get('license') in('by','cc0') and v.get('animationCount',0)>0 and not v.get('isAgeRestricted') and 500<=v.get('faceCount',0)<=100000 and u in paths and u not in used: cand[u]=(v['license'],v['user']['uid'],v.get('name',''))
order=sorted(cand); rng.shuffle(order); print('candidates',len(order),flush=True)
def check(u):
    try:
        h=get(f'{BASE}/{paths[u]}','bytes=0-19'); n=struct.unpack_from('<I',h,12)[0]
        if n>30_000_000: return 'header too large',None
        g=json.loads(get(f'{BASE}/{paths[u]}',f'bytes=20-{20+n-1}'))
        names,joints,parent=figures.header(g)
        if not joints: return 'no skin',None
        keep={'nodes':g['nodes'],'skins':g['skins']}
        try: figures.match(names,joints,parent); return 'human',keep
        except figures.Reject as e: return 'other: '+str(e),keep
    except Exception as e: return 'unreadable '+type(e).__name__,None
H,O,why=[],[],{}; heads={}; t0=time.time()
with ThreadPoolExecutor(12) as pool:
    for at in range(0,len(order),60):
        if len(H)>=230 or time.time()-t0>float(sys.argv[1]): break
        ch=order[at:at+60]
        for u,(r,k) in zip(ch,pool.map(check,ch)):
            why[r]=why.get(r,0)+1
            if k is None: continue
            up=cand[u][1]
            if up in seen: why['uploader seen']=why.get('uploader seen',0)+1; continue
            if r=='human' and len(H)<230: seen.add(up); H.append(u); heads[u]=k
            elif r!='human' and len(k['skins'][0]['joints'])>=8 and len(O)<120: seen.add(up); O.append(u); heads[u]=k
        print(at,len(H),len(O),int(time.time()-t0),flush=True)
with open('fresh.csv','w',newline='') as f:
    w=csv.writer(f,lineterminator='\n'); w.writerow(['uid','path','license','kind'])
    for u in H: w.writerow([u,paths[u],cand[u][0],'human'])
    for u in O: w.writerow([u,paths[u],cand[u][0],'other'])
pickle.dump({u:(heads[u],cand[u][2]) for u in heads},open('/home/user/models/heads.pkl','wb'))
print(why)
