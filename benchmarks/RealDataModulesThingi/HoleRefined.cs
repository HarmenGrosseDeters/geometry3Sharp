using System;using System.Linq;using System.IO;using System.Collections.Generic;using System.Diagnostics;using System.Reflection;using g3;using gs;
// measure only (#4081, KeepSurroundings = false with large triangles around the hole), never merge. One row per hole, length and setting: old and new code
static class P{
 static readonly Stopwatch Clock=Stopwatch.StartNew();
 // A sphere with a wide opening: the fine fill is right with the surroundings and only the new code gives it (old: the fill stays inside the opening)
 public static void Canary(){int n=24,k=12,cap=3;var m=new DMesh3();var id=new int[k+1,n];for(int r=cap;r<k;r++)for(int i=0;i<n;i++){double t=Math.PI*r/k,a=2*Math.PI*(i+.5*(r&1))/n;id[r,i]=m.AppendVertex(new Vector3d(Math.Sin(t)*Math.Cos(a),Math.Sin(t)*Math.Sin(a),Math.Cos(t)));}int b=m.AppendVertex(new Vector3d(0,0,-1));for(int r=cap;r+1<k;r++)for(int i=0;i<n;i++){int j=(i+1)%n;if((r&1)==0){m.AppendTriangle(id[r,i],id[r+1,i],id[r,j]);m.AppendTriangle(id[r,j],id[r+1,i],id[r+1,j]);}else{m.AppendTriangle(id[r,i],id[r+1,i],id[r+1,j]);m.AppendTriangle(id[r,i],id[r+1,j],id[r,j]);}}for(int i=0;i<n;i++)m.AppendTriangle(id[k-1,i],b,id[k-1,(i+1)%n]);
  var l=new MeshBoundaryLoops(m)[0];Hole("canary ball",m,l.Vertices,.03/l.Edges.Average(x=>m.GetEdgePoint(x,0).Distance(m.GetEdgePoint(x,1))),true,null,p=>Math.Abs(p.Length-1),new Vector3d[0]);}
 public static double[] Fines={.5,1}; public static int[] Which=null;
 static ulong S(DMesh3 m){ulong h=0;foreach(int t in m.TriangleIndices()){var v=m.GetTriangle(t);var w=new[]{v.a,v.b,v.c}.Select(i=>{ulong g=17;var p=m.GetVertex(i);for(int k=0;k<3;k++)g=(g^(ulong)BitConverter.DoubleToInt64Bits(p[k]))*1099511628211UL;return g;}).ToArray();int s=w[0]<w[1]?(w[0]<w[2]?0:2):(w[1]<w[2]?1:2);ulong a=17;for(int j=0;j<3;j++)a=(a^w[(s+j)%3])*1099511628211UL;h+=a^(a>>29);}return h;}
 static string Key(DMesh3 m,int t)=>string.Join(";",new[]{0,1,2}.Select(j=>m.GetTriVertex(t,j)).Select(p=>$"{p.x:R},{p.y:R},{p.z:R}").OrderBy(x=>x,StringComparer.Ordinal));
 static double[] Q(List<double> d,double D){if(d.Count==0)return new[]{-1.0,-1,-1};d.Sort();return new[]{d[d.Count/2]/D,d[d.Count*95/100]/D,d[^1]/D};}
 static IEnumerable<Vector3d> Samples(DMesh3 a,int[] ids,int n){var R=new Random(1);double A=0;var cum=new double[ids.Length];for(int i=0;i<ids.Length;i++){A+=a.GetTriArea(ids[i]);cum[i]=A;}if(!(A>0)||A>1e300)yield break;for(int i=0;i<n;i++){int k=Array.BinarySearch(cum,R.NextDouble()*A);if(k<0)k=~k;if(k>=ids.Length)k=ids.Length-1;double u=R.NextDouble(),v=R.NextDouble();if(u+v>1){u=1-u;v=1-v;}var p=a.GetTriVertex(ids[k],0);yield return p+u*(a.GetTriVertex(ids[k],1)-p)+v*(a.GetTriVertex(ids[k],2)-p);}}
 static double Near(DMeshAABBTree3 t,Vector3d p){int id=t.FindNearestTriangle(p);return Math.Sqrt(MeshQueries.TriangleDistance(t.Mesh,id,p).DistanceSquared);}
 static string F(double[] x)=>string.Join("/",x.Select(v=>v.ToString("G3",System.Globalization.CultureInfo.InvariantCulture)));
 public static void Hole(string name,DMesh3 holed,int[] lv,double fine,bool st,int[] w,Func<Vector3d,double> dist,Vector3d[] gone){
  if(Clock.Elapsed.TotalSeconds>600){Console.WriteLine($"FSKIP {name}");return;}
  double e=0;var box=AxisAlignedBox3d.Empty;for(int i=0;i<lv.Length;i++){e+=holed.GetVertex(lv[i]).Distance(holed.GetVertex(lv[(i+1)%lv.Length]));box.Contain(holed.GetVertex(lv[i]));}e/=lv.Length;double D=box.DiagonalLength;if(!(e>0))return;
  var was=MeshRepairMetrics.SelfIntersectionPairs(holed);var old=new HashSet<string>(was.Select(x=>string.Join("|",new[]{Key(holed,x.a),Key(holed,x.b)}.OrderBy(y=>y,StringComparer.Ordinal))));
  foreach(bool keep in new[]{false,true}){string o=$"FHOLE {name} k{(keep?1:0)} rim {lv.Length}";
   foreach(int arm in new[]{0,1,2}){bool isOld=arm==0;if(arm==2&&(keep||!SmoothedHoleFill.ZzScope))break;SmoothedHoleFill.ZzInside=arm==2;var m=new DMesh3(holed);var f=new SmoothedHoleFill(m,EdgeLoop.FromVertices(m,lv)){TargetEdgeLength=fine*e,KeepSurroundings=keep};
    SmoothedHoleFill.ZzOld=isOld;SmoothedHoleFill.ZzOver=SmoothedHoleFill.ZzScope=false;SmoothedHoleFill.ZzLimit=isOld?60:120;SmoothedHoleFill.ZzClock.Restart();var c=Stopwatch.StartNew();bool ok;string bad="";try{ok=f.Apply();}catch(Exception x){ok=false;bad=" THROWS "+x.GetType().Name;}double s=c.Elapsed.TotalSeconds;bool over=SmoothedHoleFill.ZzOver;SmoothedHoleFill.ZzLimit=1e9;
    o+=$" | {new[]{"old","new","inside"}[arm]} {(over?"OVER":ok?"ok":"refused")} {s:F2}s n {f.FillTriangles.Length} {(f.SurroundingsRemeshed?"surr":"in")} g{(f.VolumeGuardRetried?1:0)} b{(f.ConstrainedFallbackUsed?1:0)} scope {(SmoothedHoleFill.ZzScope?1:0)} hash {S(m):X}{bad}";
    if(!ok&&S(m)!=S(holed))o+=" NOTBACK";
    if(ok&&!over&&f.SurroundingsRemeshed){int flat=0;foreach(int t in f.FillTriangles){var A=m.GetTriVertex(t,0);var B=m.GetTriVertex(t,1);var C=m.GetTriVertex(t,2);double sq=A.DistanceSquared(B)+B.DistanceSquared(C)+C.DistanceSquared(A);if(!(2*Math.Sqrt(3)*(B-A).Cross(C-A).Length/sq>=1e-3))flat++;}
     int nx=MeshRepairMetrics.SelfIntersectionPairs(m).Count(x=>!old.Contains(string.Join("|",new[]{Key(m,x.a),Key(m,x.b)}.OrderBy(y=>y,StringComparer.Ordinal))));
     var tree=new DMeshAABBTree3(m,true);var lost=holed.TriangleIndices().Where(t=>{if(!m.IsTriangle(t))return true;for(int j=0;j<3;j++)if(m.GetTriVertex(t,j)!=holed.GetTriVertex(t,j))return true;return false;}).ToArray();
     o+=$" flat {flat} newX {nx} open {m.BoundaryEdgeIndices().Count()} edge {f.FillEdgeLength/(fine*e):F2} dV {f.VolumeChange:G2} fill {F(Q(Samples(m,f.FillTriangles,4000).Select(dist).ToList(),D))} around {F(Q(Samples(holed,lost,4000).Select(p=>Near(tree,p)).ToList(),D))} gone {F(Q(gone.Select(p=>Near(tree,p)).ToList(),D))}";}
    else if(ok&&!over&&!keep){int[] q=f.FillTriangles;var tree=new DMeshAABBTree3(m,true);o+=$" fill {F(Q(Samples(m,q,4000).Select(dist).ToList(),D))} gone {F(Q(gone.Select(p=>Near(tree,p)).ToList(),D))} edge {f.FillEdgeLength/(fine*e):F2}";}
   }Console.WriteLine(o);}}
}
