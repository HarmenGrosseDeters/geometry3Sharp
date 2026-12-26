# extract.py <rows-*.jsonl ...>: prints the HOLE lines of the models for judge.py; the four known cases go to stderr
import json,sys,collections
c=collections.Counter()
for f in sys.argv[1:]:
  for l in open(f):
    h=json.loads(l).get('hole')
    if not h: continue
    if h.split()[1] in ('box','cyl','sph','fru'): c[h.split()[1]+' '+' '.join(q.split()[0]+' '+q.split()[2] for q in h.split(' | ')[1:])]+=1
    else: print(h)
for k in c.items(): print(*k,file=sys.stderr)
