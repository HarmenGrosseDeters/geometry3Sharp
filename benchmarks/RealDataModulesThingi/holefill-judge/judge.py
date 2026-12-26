# judge.py <rows> [arm]: compares an arm (default E) with the library default L. Rows: the lines that start with HOLE in rows-*.jsonl (see README.md)
import os,sys; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from load_rows import load
X=sys.argv[2] if len(sys.argv)>2 else 'E'
A=load(sys.argv[1]); Y=[r for r in A if all(r[4].get(k) for k in ('L',X))]
E=lambda r:r[4][X][0]; L=lambda r:r[4]['L'][0]; act=lambda r:r[4][X][3]!=r[4]['L'][3]
K=lambda ks:[r for r in Y if r[1] in ks]
b=lambda G,v:sum(v(r)>.05 for r in G); w=lambda G,x=.02:sum(E(r)>L(r)+x for r in G); g=lambda G:sum(E(r)<L(r)-.02 for r in G)
print('models',len({r[0] for r in A}),'holes',len(A),'filled by all',len(Y))
for ks in('F','W','FW'): G=K(ks); print('bulge',ks,'default',b(G,L),X,b(G,E),'of',len(G))
G=K('FWC'); print('other holes worse',w(G),'of',len(G))
for ks in('T','U','TU'): G=K(ks); print('caps',ks,'worse',w(G),'of',len(G),'big',w(G,.2),'better',g(G),'other mesh than L',sum(map(act,G)))
for ks in('S','B','SB'): G=[r for r in K(ks) if act(r)]; print('against',ks,'all',len(K(ks)),'other mesh than L',len(G),'worse',w(G),'big',w(G,.2),'better',g(G),'models',len({r[0] for r in G}))
for k in ('L',X): print(k,'refused',sum(not r[4].get(k) for r in A),'open',sum(r[4][k][1]!='1' for r in Y),'cross',sum(r[4][k][2]=='1' for r in Y))
for r in sorted(K('TUSBFWC'),key=lambda r:L(r)-E(r))[:10]: print(r[:3],'L %.3f %s %.3f'%(L(r),X,E(r)),r[4]['f'][:7],r[4]['f'][-1])
