// checks that share no code with the library's certificates
using System; using System.Collections.Generic; using System.IO; using System.Linq; using System.Threading.Tasks;
public struct V { public double x,y,z; public V(double a,double b,double c){x=a;y=b;z=c;}
 public static V operator+(V a,V b)=>new V(a.x+b.x,a.y+b.y,a.z+b.z); public static V operator-(V a,V b)=>new V(a.x-b.x,a.y-b.y,a.z-b.z);
 public static V operator*(double s,V a)=>new V(s*a.x,s*a.y,s*a.z); public double Dot(V b)=>x*b.x+y*b.y+z*b.z;
 public V Cross(V b)=>new V(y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x); public double L=>Math.Sqrt(Dot(this)); public V U{get{double l=L;return l>0?(1/l)*this:new V(0,0,0);}} 
 public double this[int i]=>i==0?x:i==1?y:z;}
public class M { public V[] v; public int[] t; public int NT=>t.Length/3; public V P(int k,int i)=>v[t[3*k+i]];
 public V N(int k)=>(P(k,1)-P(k,0)).Cross(P(k,2)-P(k,0));
 public void Write(BinaryWriter w){w.Write(v.Length);w.Write(t.Length);foreach(var p in v){w.Write(p.x);w.Write(p.y);w.Write(p.z);}foreach(int i in t)w.Write(i);}
 public static M Read(BinaryReader r){var m=new M{v=new V[r.ReadInt32()]};m.t=new int[r.ReadInt32()];for(int i=0;i<m.v.Length;i++)m.v[i]=new V(r.ReadDouble(),r.ReadDouble(),r.ReadDouble());for(int i=0;i<m.t.Length;i++)m.t[i]=r.ReadInt32();return m;}
 public double Area(){double a=0;for(int k=0;k<NT;k++)a+=0.5*N(k).L;return a;}
 public double Vol(){double a=0;V o=v[0];for(int k=0;k<NT;k++)a+=(P(k,0)-o).Dot((P(k,1)-o).Cross(P(k,2)-o))/6;return a;}
 public double Diag(){var a=new V(1e300,1e300,1e300);var b=-1.0*a;foreach(var p in v){a=new V(Math.Min(a.x,p.x),Math.Min(a.y,p.y),Math.Min(a.z,p.z));b=new V(Math.Max(b.x,p.x),Math.Max(b.y,p.y),Math.Max(b.z,p.z));}return (b-a).L;}
 // winding number by solid angles (Van Oosterom, Strackee)
 public double Wind(V p){double s=0;for(int k=0;k<NT;k++){V a=P(k,0)-p,b=P(k,1)-p,c=P(k,2)-p;double A=a.L,B=b.L,C=c.L;
  s+=2*Math.Atan2(a.Dot(b.Cross(c)),A*B*C+a.Dot(b)*C+b.Dot(c)*A+c.Dot(a)*B);}return s/(4*Math.PI);} }
public class Tree { // nearest triangle, plain box tree (median split)
 M m;int[] ix;List<double[]> bx=new();List<(int l,int r,int a,int n)> nd=new();
 public Tree(M m){this.m=m;ix=Enumerable.Range(0,m.NT).ToArray();var c=new V[m.NT];for(int i=0;i<m.NT;i++)c[i]=(1/3.0)*(m.P(i,0)+m.P(i,1)+m.P(i,2));if(m.NT>0)B(0,m.NT,c);}
 int B(int a,int n,V[] c){int id=nd.Count;nd.Add((0,0,a,n));var b=new double[]{1e300,1e300,1e300,-1e300,-1e300,-1e300};
  for(int i=a;i<a+n;i++)for(int k=0;k<3;k++){V p=m.P(ix[i],k);for(int d=0;d<3;d++){b[d]=Math.Min(b[d],p[d]);b[d+3]=Math.Max(b[d+3],p[d]);}}
  bx.Add(b);if(n<=4)return id;int ax=0;for(int d=1;d<3;d++)if(b[d+3]-b[d]>b[ax+3]-b[ax])ax=d;
  var keys=new double[n];for(int i=0;i<n;i++)keys[i]=c[ix[a+i]][ax];Array.Sort(keys,ix,a==0&&false?0:0,0);var sub=new int[n];Array.Copy(ix,a,sub,0,n);Array.Sort(keys,sub);Array.Copy(sub,0,ix,a,n);
  int h=n/2;int l=B(a,h,c),r=B(a+h,n-h,c);nd[id]=(l,r,a,0);return id;}
 static double BD(double[] b,V p){double s=0;for(int d=0;d<3;d++){double q=p[d]<b[d]?b[d]-p[d]:p[d]>b[d+3]?p[d]-b[d+3]:0;s+=q*q;}return s;}
 public double D(V p)=>D(p,out _,out _,out _);
 public double D(V p,out int tri,out int kind,out V at){double best=1e300;tri=-1;kind=0;at=p;if(nd.Count==0)return 1e300;var st=new Stack<(int,double)>(64);st.Push((0,BD(bx[0],p)));
  while(st.Count>0){var (i,bd)=st.Pop();if(bd>=best)continue;var o=nd[i];if(o.n>0){for(int j=o.a;j<o.a+o.n;j++){V q=Near(p,m.P(ix[j],0),m.P(ix[j],1),m.P(ix[j],2),out int k);V e=p-q;double s=e.Dot(e);if(s<best){best=s;tri=ix[j];kind=k;at=q;}}}
   else{double a=BD(bx[o.l],p),b=BD(bx[o.r],p);if(a<b){st.Push((o.r,b));st.Push((o.l,a));}else{st.Push((o.l,a));st.Push((o.r,b));}}}
  return Math.Sqrt(best);}
 static V Seg(V p,V a,V b){V e=b-a;double l=e.Dot(e);double t=l>0?Math.Clamp((p-a).Dot(e)/l,0,1):0;return a+t*e;}
 // plane foot if inside all three edges, else nearest of the three segments. kind 0 face, 1 border
 public static V Near(V p,V a,V b,V c,out int kind){V n=(b-a).Cross(c-a);double nn=n.Dot(n);if(nn>0){V q=p-((p-a).Dot(n)/nn)*n;
   if(n.Dot((b-a).Cross(q-a))>=0&&n.Dot((c-b).Cross(q-b))>=0&&n.Dot((a-c).Cross(q-c))>=0){kind=0;return q;}}
  kind=1;V r=Seg(p,a,b);double d=(p-r).Dot(p-r);V s=Seg(p,b,c);double e=(p-s).Dot(p-s);if(e<d){d=e;r=s;}s=Seg(p,c,a);e=(p-s).Dot(p-s);if(e<d)r=s;return r;}
}
public static class Smp {
 public static V Bary(M m,int k,double a,double b){if(a+b>1){a=1-a;b=1-b;}return m.P(k,0)+a*(m.P(k,1)-m.P(k,0))+b*(m.P(k,2)-m.P(k,0));}
 public static List<(int k,V p)> ByArea(M m,int n,Random r){var cum=new double[m.NT];double s=0;for(int k=0;k<m.NT;k++){s+=0.5*m.N(k).L;cum[k]=s;}var o=new List<(int,V)>();for(int i=0;i<n;i++){int k=Array.BinarySearch(cum,r.NextDouble()*s);if(k<0)k=~k;k=Math.Min(k,m.NT-1);o.Add((k,Bary(m,k,r.NextDouble(),r.NextDouble())));}return o;}
 public static V Dir(Random r){while(true){var u=new V(2*r.NextDouble()-1,2*r.NextDouble()-1,2*r.NextDouble()-1);double l=u.L;if(l>1e-3&&l<1)return (1/l)*u;}}
 // points of the true offset surface: feature + |d| u, kept if nothing of the input is nearer and the side is right
 // kind: 0 over a face, 1 over an edge or vertex
 public static List<(V p,int kind)> Offset(M m,Tree tr,double d,int nf,int ne,int nv,Random r,bool wind){
  double ad=Math.Abs(d),sg=Math.Sign(d);var c=new List<(V,V,int)>();
  foreach(var (k,p) in ByArea(m,nf,r))c.Add((p,sg*m.N(k).U,0));
  int per=Math.Max(1,nf/2/m.NT);for(int k=0;k<m.NT;k++)for(int j=0;j<Math.Min(per,40);j++)c.Add((Bary(m,k,r.NextDouble(),r.NextDouble()),sg*m.N(k).U,0));
  var ed=new Dictionary<(int,int),int>();var es=new List<(int a,int b,V n,V o)>();
  for(int k=0;k<m.NT;k++)for(int i=0;i<3;i++){int a=m.t[3*k+i],b=m.t[3*k+(i+1)%3];if(ed.TryGetValue((b,a),out int f)){V n=m.N(k).U,o=m.N(f).U;double cv=sg*n.Cross(o).Dot(m.v[a]-m.v[b]);if(n.Dot(o)<1-1e-9)es.Add((a,b,n,o));}else ed[(a,b)]=k;}
  if(es.Count>0){double tl=es.Sum(e=>(m.v[e.a]-m.v[e.b]).L);foreach(var e in es){int q=(int)Math.Ceiling(ne*0.5*((m.v[e.a]-m.v[e.b]).L/tl+1.0/es.Count));for(int j=0;j<q;j++){double t=r.NextDouble();double s=r.NextDouble();V u=((1-s)*e.n+s*e.o).U;c.Add((m.v[e.a]+t*(m.v[e.b]-m.v[e.a]),sg*u,1));}}
   var vs=new HashSet<int>(es.SelectMany(e=>new[]{e.a,e.b})).OrderBy(i=>i).ToArray();int pv=Math.Clamp(nv/vs.Length,4,400);foreach(int i in vs)for(int j=0;j<pv;j++)c.Add((m.v[i],Dir(r),1));}
  var ok=new bool[c.Count];var pt=new V[c.Count];
  Parallel.For(0,c.Count,i=>{V p=c[i].Item1+ad*c[i].Item2;pt[i]=p;double q=tr.D(p,out int tri,out int kd,out V at);if(q<ad*(1-1e-9)-1e-12*(Math.Abs(p.x)+Math.Abs(p.y)+Math.Abs(p.z)))return;
   if(wind){double w=m.Wind(p);ok[i]=d>0?Math.Abs(w)<0.5:w>0.5;}
   else if(c[i].Item3==0)ok[i]=true; else {/* side by a point near the foot over a face of the vertex star is not decided here */ ok[i]=Side(m,p,at,tri,sg);}});
  var o2=new List<(V,int)>();for(int i=0;i<c.Count;i++)if(ok[i])o2.Add((pt[i],c[i].Item3));return o2;}
 // clean, closed, not self-crossing input: at the nearest point the face seen at the steepest angle has the right side
 static Dictionary<M,List<int>[]> star=new();
 public static List<int>[] Star(M m){lock(star){if(!star.TryGetValue(m,out var s)){s=new List<int>[m.v.Length];for(int i=0;i<s.Length;i++)s[i]=new();for(int k=0;k<m.NT;k++)for(int i=0;i<3;i++)s[m.t[3*k+i]].Add(k);star[m]=s;}return s;}}
 static bool Side(M m,V p,V at,int tri,double sg){var st=Star(m);var cand=new HashSet<int>{tri};for(int i=0;i<3;i++)foreach(int k in st[m.t[3*tri+i]])cand.Add(k);
  V u=(p-at).U;V N=new V(0,0,0);double eps=1e-9*((p-at).L+m.v[0].L);foreach(int k in cand){V q=Tree.Near(p,m.P(k,0),m.P(k,1),m.P(k,2),out _);if((q-at).L>eps)continue;
   // angle-weighted normal (Baerentzen, Aanaes)
   double ang=Math.PI;for(int i=0;i<3;i++)if((m.P(k,i)-at).L<=eps){V a=(m.P(k,(i+1)%3)-m.P(k,i)).U,b=(m.P(k,(i+2)%3)-m.P(k,i)).U;ang=Math.Acos(Math.Clamp(a.Dot(b),-1,1));}
   N=N+ang*m.N(k).U;}
  return sg*N.Dot(u)>0;}
}
