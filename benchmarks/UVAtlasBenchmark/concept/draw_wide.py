# draws the sample of the wide test once, before any run (#4727, measurement only): python3 draw_wide.py > wide_sample.csv
import csv,os,random
G=os.environ.get('G3','.')+'/'
T=list(csv.DictReader(open(G+'demos/PrintPrep/data/random_order.csv'))); W0={r['file_id'] for r in csv.DictReader(open(G+'demos/PrintPrep/data/web_random_order.csv'))}
A=list(csv.DictReader(open(G+'benchmarks/RealDataModulesThingi/objaverse_all_shards.csv')))
ex={l.strip() for f in('thingi','web') for l in open(G+f'benchmarks/UVAtlasBenchmark/exclude_{f}.txt')}
rnd=random.Random(4727)
t1=[(i,T[i]) for i in range(8250,8500) if T[i]['file_id'] not in ex]; t2=[(i,T[i]) for i in range(300,5000) if T[i]['file_id'] not in ex]   # rows 0 to 299 were used in older UV runs
w=[(i,r) for i,r in enumerate(A) if r['uid'] not in W0|ex and 20<=int(r['faces'])<=100000]; rnd.shuffle(t2); rnd.shuffle(w)
# stage 3: reserve, intact models only, used if stage 2 has fewer than 150 intact ones
print('stage,kind,row,file_id,path')
for s,q in(('1',t1[:90]),('2',t2[:270]),('3',t2[270:540])):
    for i,r in q: print(s,'t',i,r['file_id'],r['path'],sep=',')
for s,q in(('1',w[:36]),('2',w[36:286]),('3',w[286:536])):
    for i,r in q: print(s,'w',i,r['uid'],f"glbs/{r['shard']}/{r['uid']}.glb",sep=',')
