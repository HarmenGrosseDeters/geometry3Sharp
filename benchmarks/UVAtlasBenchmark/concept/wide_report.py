# wide_report.py stage log-or-jsonl... : tables by group, and every model that is worse than master or xatlas (#4727, measurement only)
import sys,json,csv,os,statistics as S,collections
stage=sys.argv[1]; R={}; skip=[]; left=[]; can=0
for f in sys.argv[2:]:
    for l in open(f):
        i=l.find('ROW {'); j=l[i+4:] if i>=0 else l if l[0]=='{' else None
        if j: r=json.loads(j); R[r['m'],r['arm']]=r
        elif 'SKIP [' in l: skip.append(json.loads(l.split('SKIP ',1)[1]))
        elif 'LEFT "' in l: left.append(json.loads(l.split('LEFT ',1)[1]))
        elif l.rstrip().endswith('CANARY PASS'): can+=1
H=os.path.dirname(os.path.abspath(__file__)); order=[f"{r['kind']}{r['row']}_{r['file_id'][:8]}" for r in csv.DictReader(open(H+'/wide_sample.csv')) if stage=='pilot' or r['stage'] in stage.split('+')]
M=[m for m in order if (m,'pr') in R]
if stage=='1': M=[m for m in M if m[0]=='t'][:60]+[m for m in M if m[0]=='w'][:30]
A=['master','pr','xatlas']; al=lambda r:r['vis']+r['hid']; has=lambda r:r is not None and r.get('coverage') is not None; ok=lambda r:has(r) and r['st'] in('Success','ok')
ov=lambda r:(r.get('overlap_pairs') or 0)+(r.get('inverted') or 0)
print('canaries',can,'| models',len(M),'| skipped',len(skip),dict(collections.Counter('too large' if 'triangles' in s or s=='big' else s[:40] for _,s in skip)),'| not reached',len(left),left[:5])
def table(name,Q):
    if not Q: return
    print(f'\n### {name}: {len(Q)} models\n| | not a success | no map | with overlaps | pieces | visible seams | all seams | area mean / median | texture error median | time total s | time median s | over 20 s |\n|---|---|---|---|---|---|---|---|---|---|---|---|')
    C=[m for m in Q if all(has(R.get((m,a))) for a in A)]
    for a in A:
        q=[R.get((m,a)) for m in Q]; c=[R[m,a] for m in C]; t=[x['ms']/1e3 for x in q if x and x.get('ms')]
        if not c: continue
        print(f"| {a} | {sum(not ok(x) for x in q)} | {sum(not has(x) for x in q)} | {sum(has(x) and ov(x)>0 for x in q)} | {sum(x['charts'] for x in c)} | {sum(x['vis'] for x in c):.0f} | {sum(map(al,c)):.0f} | {100*S.mean(x['coverage'] for x in c):.1f} / {100*S.median(x['coverage'] for x in c):.1f} % | {S.median(x['tex_rms'] for x in c):.4f} | {sum(t):.0f} | {S.median(t):.2f} | {sum(x>20 for x in t)} |")
    print(f'sums over the {len(C)} models with a map from all three')
    for b in('master','xatlas'):
        n=lambda f,lo,hi:f"{sum(f(R[m,'pr'])<lo*f(R[m,b]) for m in C)} / {sum(f(R[m,'pr'])>hi*f(R[m,b]) for m in C)}"
        print(f"against {b}: visible seams shorter / longer {n(lambda r:r['vis'],.98,1.02)}, all seams {n(al,.98,1.02)}, loses over a tenth of the area {sum(R[m,'pr']['coverage']<.9*R[m,b]['coverage'] for m in C)}")
    w=[(R[m,'pr'],R[m,'master']) for m in C if R[m,'pr'].get('ms_warm') and R[m,'master'].get('ms_warm')]
    if w: print(f"warm: {sum(p['ms_warm'] for p,_ in w)/1e3:.1f} against {sum(q['ms_warm'] for _,q in w)/1e3:.1f} s (master), median factor {S.median(p['ms_warm']/q['ms_warm'] for p,q in w):.2f}, processor time {sum(p['cpu_warm'] for p,_ in w)/1e3:.1f} against {sum(q['cpu_warm'] for _,q in w)/1e3:.1f} s")
g=lambda m:R[m,'pr']['group']; I=[m for m in M if g(m).startswith('intact')]; X=[m for m in M if g(m)=='crossing parts']; D=[m for m in M if g(m)=='damaged']
table('All',M); table('Intact (closed or open)',I); table('Only closed ones of them',[m for m in I if g(m)=='intact closed'])
for k,n in(('t','Thingi10K'),('w','web')): table('Intact, '+n,[m for m in I if m[0]==k])
table('Sound parts that cross each other',X); table('Damaged',D); table('Over 20,000 triangles',[m for m in M if R[m,'pr']['topo']['tris']>20000])
use=lambda r:has(r) and r['coverage']>=.1 and (r.get('ms') or 1e9)<=60000
if D: print('\ndamaged, usable map (returned, at least 10 % of the area, at most 60 s):',*[f'{a} {sum(use(R.get((m,a))) for m in D)}' for a in A],'of',len(D))
def worse(p,b,t):
    if not has(p): return ['no map'] if has(b) else []
    if not has(b): return []
    o=[]
    if not ok(p) and ok(b): o.append(str(p['st']))
    if ov(p)>ov(b): o.append(f'overlaps {ov(p)} ({ov(b)})')
    for n,f,d in(('visible seams',lambda r:r['vis'],.5),('all seams',al,.5)):
        if f(p)>1.1*f(b) and f(p)>f(b)+d: o.append(f'{n} {f(p):.1f} ({f(b):.1f})')
    if p['coverage']<.9*b['coverage']: o.append(f"area {p['coverage']:.2f} ({b['coverage']:.2f})")
    if p['tex_rms']>1.1*b['tex_rms']: o.append(f"texture error {p['tex_rms']:.4f} ({b['tex_rms']:.4f})")
    if p['split']+p['slit']>b['split']+b['slit']+2: o.append(f"flat faces cut {p['split']+p['slit']} ({b['split']+b['slit']})")
    if t and p['ms']>3*b['ms'] and p['ms']>b['ms']+5000: o.append(f"time {p['ms']/1e3:.0f} s ({b['ms']/1e3:.0f})")
    return o
for b in('master','xatlas'):
    L=[(m,worse(R[m,'pr'],R.get((m,b)),b=='master')) for m in M]; L=[x for x in L if x[1]]; print(f'\n### Worse than {b} in at least one measure: {len(L)} of {len(M)} ({b} in brackets)')
    for m,o in sorted(L,key=lambda x:(g(x[0]),x[0])): print(f'- {m} ({g(m)}): '+', '.join(o))
