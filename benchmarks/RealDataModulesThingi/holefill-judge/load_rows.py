def load(fn):
  R=[]
  for l in open(fn):
    p=l.strip().rstrip('"}').split(' | ');h=p[0].split();a={}
    for q in p[1:]:
      t=q.split()
      if t[0]=='f': a['f']=list(map(float,t[2:]));continue
      a[t[0]]=(max(float(t[2]),float(t[6])) if h[2]!='N' else float(t[2]),t[3],t[4],t[5]) if t[1]=='ok' else None
    R.append((h[1],h[2],int(h[3]),h[6]=='1',a))
  return R
