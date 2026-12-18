import sys
from exact_check import *
N = 16
for s in (1, 2, 4, 8):
    S = lambda p: tuple(c * N for c in p)
    W1 = (S((-3*s, -3*s, 0)), S((3*s, 0, 0)), S((-3*s, 3*s, 0)))
    W2 = (S((3*s, -3*s, 1)), S((-3*s, 0, 1)), S((3*s, 3*s, 1)))
    A = (S((3*s, 3*s, 0)), S((-3*s, -3*s, 1)))
    P = (4, 4, 4)
    Te = (P, A[0], A[1])
    print(s, 'valid', not collinear(Te), [tri_intersect_closed(Te, w) for w in (W1, W2)], tri_intersect_closed(W1, W2), analyse(P, A, (W1, W2), N, ks=(1, 2, 4)))
