import json, sys
from exact_check import *
N = 16
for line in open(sys.argv[1]):
    if not line.startswith('{'): continue
    r = json.loads(line)
    if r['result'] != 'sat': print(r['k'], r['opts'], r['result'], r.get('seconds')); continue
    S = lambda p: tuple(c * N for c in p)
    P = tuple(r['P_over_N']); A = tuple(S(a) for a in r['A']); W = tuple(tuple(S(c) for c in w) for w in r['W'])
    Te = (P, A[0], A[1])
    print(r['k'], r['opts'], 'exact valid:', not collinear(Te), [tri_intersect_closed(Te, w) for w in W], [tri_intersect_closed(W[0], W[1])])
    print('  ', analyse(P, A, W, N, ks=(1, 2, 4)))
    print('  ', steiner_fix(P, A, W, N, k=1))
