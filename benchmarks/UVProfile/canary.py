# cube.obj and plate.obj (plate with a square hole) into /tmp/m/in, as benchmarks/UVAtlasBenchmark/concept/shard.py builds them
import os
os.makedirs('/tmp/m/in', exist_ok=True)
v=[(x,y,z) for x in(0,1) for y in(0,1) for z in(0,1)]; q=[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)]
open('/tmp/m/in/cube.obj','w').write(''.join('v %g %g %g\n'%p for p in v)+''.join('f %d %d %d\nf %d %d %d\n'%(a+1,b+1,c+1,a+1,c+1,d+1) for a,b,c,d in q))
o=[(0,0),(4,0),(4,4),(0,4)];h=[(1,1),(3,1),(3,3),(1,3)];V=[(x,y,z) for z in(0,1) for x,y in o+h];F=[]
for i in range(4):
    j=(i+1)%4; F+=[(8+i,8+j,12+j),(8+i,12+j,12+i),(j,i,4+j),(4+j,i,4+i),(i,j,8+j),(i,8+j,8+i),(4+j,4+i,12+j),(4+i,12+i,12+j)]
open('/tmp/m/in/plate.obj','w').write(''.join('v %g %g %g\n'%p for p in V)+''.join('f %d %d %d\n'%tuple(a+1 for a in t) for t in F))
