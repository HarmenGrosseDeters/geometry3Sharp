# the stop rule of the pre-registration (issue #887) over $CO3NE_WORK/out/rows.jsonl
import json,numpy as np
from common import WORK
R={}
for l in open(WORK+'/out/rows.jsonl'):
    r=json.loads(l); R[r['name'],r['method']]=r
names=sorted({k[0] for k in R})
clean=['sphere','torus_clean','torus_uneven','cube']+[n for n in names if n.startswith('th_')]
for m in ('geogram10+fill','proto+fill','geogram10+repair'):
    have=[n for n in clean if (n,m) in R]
    ratios=[R[n,m]['dist']/R[n,'c1']['dist'] for n in have if 'dist' in R.get((n,'c1'),{})]
    bad=[(n,round(R[n,m]['holes'],3)) for n in have if R[n,m]['boundary'] or R[n,m]['nm_edges'] or R[n,m]['nm_verts'] or R[n,m]['holes']>0.01]
    invented=[(n,round(R[n,m]['off'],3)) for n in have if R[n,m].get('off',0)>0.01]
    print(m,'more than 1%% of the area farther than 2 spacings from the truth: %d of %d'%(len(invented),len(have)),invented)
    print(m,'mean distance / C1: n=%d median %.2f'%(len(ratios),np.median(ratios) if ratios else np.nan),'| open, non-manifold or >1%% holes: %d of %d'%(len(bad),len(have)),bad)
