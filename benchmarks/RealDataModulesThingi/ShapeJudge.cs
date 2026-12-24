using System;using System.IO;using System.Linq;using System.Threading.Tasks;using g3;using gs;
// one file: today's repair, then the test measure of the shape check (limits of 7983202245): visible surface lost beyond 0.1 % (1 %), added surface beyond 0.5 % (3 %), solid missing (5 %), empty space filled beyond 0.5 % (5 %)
static class ShapeJudge{
 static Vector3d[] dirs=Enumerable.Range(0,64).Select(k=>{double z=1-2*(k+.5)/64,f=k*2.39996323,r=Math.Sqrt(1-z*z);return new Vector3d(r*Math.Cos(f),r*Math.Sin(f),z);}).ToArray();
 static double Dist(DMeshAABBTree3 t,Vector3d p){t.FindNearestTriangle(p,out double d);return Math.Sqrt(d);}
 static Vector3d[] Sample(DMesh3 g,int N,int seed){ var rnd=new Random(seed); var tids=g.TriangleIndices().ToArray(); var cum=new double[tids.Length]; double s=0; for(int i=0;i<tids.Length;i++){double x=g.GetTriArea(tids[i]); s+=x>0?x:0;cum[i]=s;} var p=new Vector3d[N]; for(int i=0;i<N;i++){int k=Array.BinarySearch(cum,rnd.NextDouble()*s); if(k<0)k=~k;k=Math.Min(k,tids.Length-1); Vector3d A=default,B=default,C=default;g.GetTriVertices(tids[k],ref A,ref B,ref C); double u=rnd.NextDouble(),v=rnd.NextDouble(); if(u+v>1){u=1-u;v=1-v;} p[i]=A+u*(B-A)+v*(C-A);} return p; }
 static bool[] Visible(DMeshAABBTree3 T,Vector3d[] p,double e){ var v=new bool[p.Length]; Parallel.For(0,p.Length,i=>{ foreach(var d in dirs) if(T.FindNearestHitTriangle(new Ray3d(p[i]+e*d,d))==DMesh3.InvalidID){v[i]=true;break;} }); return v; }
 public static void Run(DMesh3 g,DMesh3 R0,System.Collections.Generic.Dictionary<string, object> row){ var b=g.CachedBounds; double D=b.DiagonalLength; bool ok=true; double t=0; var r=(Mesh:new DMesh3(R0,true),0);
  if(r.Mesh.TriangleCount==0){row["judge"]="EMPTY";return;}
  var G=new DMeshAABBTree3(g,true); G.FastWindingNumber(b.Center); var T=new DMeshAABBTree3(r.Mesh,true); T.FastWindingNumber(b.Center);
  int N=20000; var p=Sample(g,N,7); var vis=Visible(G,p,1e-6*D); int V=vis.Count(x=>x); var dl=new double[N]; Parallel.For(0,N,i=>dl[i]=Dist(T,p[i]));
  var outs=new bool[N]; Parallel.For(0,N,i=>outs[i]=vis[i]&&dl[i]>1e-3*D&&!(T.FastWindingNumber(p[i])>0.5)); double lo=outs.Count(x=>x)/(double)Math.Max(1,V), lof=Enumerable.Range(0,N).Count(i=>outs[i]&&dl[i]>5e-3*D)/(double)Math.Max(1,V); double lostV=Enumerable.Range(0,N).Count(i=>vis[i]&&dl[i]>1e-3*D)/(double)Math.Max(1,V), lostA=dl.Count(x=>x>1e-3*D)/(double)N, lost5=Enumerable.Range(0,N).Count(i=>vis[i]&&dl[i]>5e-3*D)/(double)Math.Max(1,V);
  var q=Sample(r.Mesh,N,8); var vr=Visible(T,q,1e-6*D); int VR=vr.Count(x=>x); var da=new double[N]; Parallel.For(0,N,i=>da[i]=Dist(G,q[i])); double add=Enumerable.Range(0,N).Count(i=>vr[i]&&da[i]>5e-3*D)/(double)Math.Max(1,VR);
  int Q=30000; var rnd=new Random(9); var c=new Vector3d[Q]; for(int i=0;i<Q;i++)c[i]=b.Min+new Vector3d(rnd.NextDouble()*b.Width,rnd.NextDouble()*b.Height,rnd.NextDouble()*b.Depth); int S=0,M=0,F=0;
  Parallel.For(0,Q,i=>{ double wn=Math.Abs(G.FastWindingNumber(c[i])); bool sol=false; if(wn>=0.75){int h=dirs.Count(d=>G.FindNearestHitTriangle(new Ray3d(c[i],d))!=DMesh3.InvalidID); sol=h>=58;} bool res=T.FastWindingNumber(c[i])>0.5; if(sol){System.Threading.Interlocked.Increment(ref S); if(!res)System.Threading.Interlocked.Increment(ref M);} else if(res&&wn<0.5&&Dist(G,c[i])>5e-3*D)System.Threading.Interlocked.Increment(ref F); });
  double miss=S<200?double.NaN:M/(double)S, fill=S<200?double.NaN:F/(double)S; string kind=lof>.01||miss>.05||fill>.05?"WRONG":lo>.01?"COARSE":add>.03?"CLOSED":"RIGHT";
  row["judge"]=kind;row["far_lost"]=lof;row["lost"]=lo;row["added"]=add;row["solid_pts"]=S;row["missing"]=miss;row["filled"]=fill; }

}
