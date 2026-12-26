using System;using System.Linq;using System.IO;using System.Collections.Generic;using g3;using gs;
static class P{
 public static double[] Fines={1}; public static int[] Which=null;
 static double D(DMeshAABBTree3 t,Vector3d p){int id=t.FindNearestTriangle(p);return Math.Sqrt(MeshQueries.TriangleDistance(t.Mesh,id,p).DistanceSquared);}
 static ulong H(DMesh3 m){ulong h=17;foreach(int t in m.TriangleIndices()){var v=m.GetTriangle(t);foreach(int i in new[]{v.a,v.b,v.c}){var p=m.GetVertex(i);h=(h^(ulong)i)*1099511628211UL;for(int k=0;k<3;k++)h=(h^(ulong)BitConverter.DoubleToInt64Bits(p[k]))*1099511628211UL;}}return h;}
 public static void Hole(string name,DMesh3 holed,int[] lv,double fine,bool st,int[] w,Func<Vector3d,double> dist,Vector3d[] gone){
  string o=$"LHOLE {name} rim {lv.Length}";
  foreach(bool plain in new[]{true,false}) foreach(bool old in new[]{true,false}) { double best=1e9; string r=""; int reps=lv.Length<60?5:2;
   for(int q=0;q<reps;q++){ var m=new DMesh3(holed); var L=EdgeLoop.FromVertices(m,lv); bool ok,stop; int[] ft; long wk; var sw=new System.Diagnostics.Stopwatch();
    if(old){ var f=new LiepaHoleFillOld(m,L){MaxLoopVertices=500,CheckFill=plain,AvoidDegenerate=true}; sw.Start(); ok=f.Apply(); sw.Stop(); stop=f.AvoidanceStopped; ft=f.FillTriangles; wk=f.AvoidanceWork; }
    else { var f=new LiepaHoleFill(m,L){MaxLoopVertices=500,CheckFill=plain,AvoidDegenerate=true}; sw.Start(); ok=f.Apply(); sw.Stop(); stop=f.AvoidanceStopped; ft=f.FillTriangles; wk=f.AvoidanceWork; }
    best=Math.Min(best,sw.Elapsed.TotalMilliseconds); r=$"{(ok?"ok":"refused")} {(stop?"stop":"-")} {(ok&&SmoothedHoleFill.FillIsSound(m,ft)?"sound":"unsound")} {H(m):x} {wk}"; }
   o+=$" | {best:F3} {r}"; }
  Console.WriteLine("{\"verdict\":\"ok\",\"hole\":\""+o+"\"}"); }
}
