from exact_check import *
N=16
S=lambda p: tuple(c*N for c in p)
W1=(S((-3,-3,0)),S((3,0,0)),S((-3,3,0)))
W2=(S((3,-3,1)),S((-3,0,1)),S((3,3,1)))
A=(S((3,3,0)),S((-3,-3,1)))
P=(4,4,4)
Te=(P,A[0],A[1])
print('exact valid:', not collinear(Te), [tri_intersect_closed(Te,w) for w in (W1,W2)])
print(analyse(P,A,(W1,W2),N,ks=(1,2)))
print(steiner_fix(P,A,(W1,W2),N,k=1))
