o=[(0,0),(1,0),(1,1),(.53,1),(.53,.2),(.47,.2),(.47,1),(0,1)]
caps=[(0,1,4),(1,2,3),(1,3,4),(0,4,5),(0,5,6),(0,6,7)]
T=[]
for a,b,c in caps:
    T.append([(*o[a],0),(*o[c],0),(*o[b],0)]); T.append([(*o[a],1),(*o[b],1),(*o[c],1)])
for i in range(8):
    a,b=o[i],o[(i+1)%8]
    T.append([(*a,0),(*b,0),(*b,1)]); T.append([(*a,0),(*b,1),(*a,1)])
with open(__import__('sys').argv[1],'w') as f:
    f.write('solid s\n')
    for t in T:
        f.write('facet normal 0 0 0\nouter loop\n'+''.join('vertex %r %r %r\n'%p for p in t)+'endloop\nendfacet\n')
    f.write('endsolid s\n')
