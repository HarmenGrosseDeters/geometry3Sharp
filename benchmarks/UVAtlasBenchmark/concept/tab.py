import json,sys,collections
R={}
for f in sys.argv[1].split(','):
    for l in open(f): r=json.loads(l); R[r['t'],r['m']]=r
T=sys.argv[2].split(','); M=[m for m in dict.fromkeys(m for t,m in R) if all((t,m) in R for t in T)]
if len(sys.argv)>3: M=[m for m in M if any(m.startswith(x) for x in sys.argv[3].split(','))]
import statistics as st
print(len(M),'models')
for t in T:
    g=lambda k:[R[t,m].get(k) for m in M if R[t,m].get(k) is not None]
    w=lambda k,s:sum((R[t,m][k])*s<(R['xatlas',m][k])*s-1e-9 for m in M) if ('xatlas',M[0]) in R else 0
    print(f"{t[:34]:34} vis sum {sum(g('vis')):6.2f} win {w('vis',1)} | split+slit {sum(g('split'))}+{sum(g('slit'))} | bent {sum(g('bent'))/len(M):.2f} | tex med {st.median(g('tex_rms')):.4f} win {w('tex_rms',1)} | cov med {st.median(g('coverage')):.3f} win {w('coverage',-1)} min ratio {min((R[t,m].get('coverage') or 0)/R['xatlas',m]['coverage'] for m in M):.2f} | hid {sum(g('hid')):.0f} ch {sum(g('charts'))} ms {sum(g('ms')):.0f}")
