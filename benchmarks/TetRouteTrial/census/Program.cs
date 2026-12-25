using System;using System.Collections.Generic;using System.Linq;using System.IO;using System.Globalization;using g3;using gs;
// RUN BRANCH ONLY (#2964): census of the tets below 5 degrees that FinishSurfaceTolerance leaves; args: file|wedge|plate|cyl id [ftetwild .tet]
static class P{ static void Main(string[] a){ var inv=CultureInfo.InvariantCulture; CultureInfo.CurrentCulture=inv; string id=a[1];
 DMesh3 m;
 if(a[0]=="cyl"||a[0]=="cyl0") m=new CappedCylinderGenerator{Slices=64}.Generate().MakeDMesh();
 else if(a[0]=="plate") m=new GridBox3Generator{Box=new Box3d(Vector3d.Zero,new Vector3d(1,1,0.004)),EdgeVertices=12,NoSharedVertices=false}.Generate().MakeDMesh();
 else if(a[0]=="wedge"){ m=new DMesh3(); double h=Math.Tan(2*Math.PI/180); var p=new[]{new Vector3d(0,0,0),new Vector3d(1,0,0),new Vector3d(1,h,0),new Vector3d(0,0,1),new Vector3d(1,0,1),new Vector3d(1,h,1)}; foreach(var v in p) m.AppendVertex(v);
   foreach(var t in new[]{new Index3i(0,2,1),new Index3i(3,4,5),new Index3i(0,1,4),new Index3i(0,4,3),new Index3i(1,2,5),new Index3i(1,5,4),new Index3i(2,0,3),new Index3i(2,3,5)}) m.AppendTriangle(t.a,t.b,t.c); }
 else if(a[0]=="fin"){ var w=new DMesh3(); double h=0.3*Math.Tan(3*Math.PI/180); var p=new[]{new Vector3d(0.9,0.4,0.4),new Vector3d(1.3,0.4,0.4),new Vector3d(0.9,0.4+h,0.4),new Vector3d(0.9,0.4,0.6),new Vector3d(1.3,0.4,0.6),new Vector3d(0.9,0.4+h,0.6)}; foreach(var v in p) w.AppendVertex(v);
   foreach(var t in new[]{new Index3i(0,2,1),new Index3i(3,4,5),new Index3i(0,1,4),new Index3i(0,4,3),new Index3i(1,2,5),new Index3i(1,5,4),new Index3i(2,0,3),new Index3i(2,3,5)}) w.AppendTriangle(t.a,t.b,t.c);
   var box=new GridBox3Generator{Box=new Box3d(new Vector3d(0.5,0.5,0.5),new Vector3d(0.5,0.5,0.5)),EdgeVertices=12,NoSharedVertices=false}.Generate().MakeDMesh(); var op=new ExactMeshBoolean(box,w,ExactMeshBoolean.Operations.Union); op.Compute(); m=op.Result; }
 else m=StandardMeshReader.ReadMesh(a[0]);
 new MergeCoincidentEdges(m).Apply();
 var lines=new List<string>(); MeshTetrahedralization.FlatSink=lines.Add;
 var tm=new MeshTetrahedralization(m){SurfaceTolerance=a[0].StartsWith("cyl")?0.002:0.001,FinishSurfaceTolerance=a[0]!="cyl0"}; tm.Compute();
 bool route=tm.Counts!=null&&tm.Counts.ContainsKey("surface_tolerance");
 Console.WriteLine($"HEAD;{id};{tm.Status};{(route?"ROUTE":"WRAP")};{tm.SurfaceToleranceRefusal?.Replace(';',':')};tets {tm.Result?.Tets.Count};below5 {(tm.Result==null?-1:TetMeshQuality.Measure(tm.Result).MinDihedralBelow5)}");
 MeshTetrahedralization.FlatSink=null;
 foreach(var (red,rem) in new[]{(0.8,1.0),(0.65,0.85),(0.5,0.7),(0.25,0.4)}){ MeshTetrahedralization.ReducerShare=red; MeshTetrahedralization.RemeshShare=rem; var w=System.Diagnostics.Stopwatch.StartNew();
  var u=new MeshTetrahedralization(new DMesh3(m,true)){SurfaceTolerance=a[0].StartsWith("cyl")?0.002:0.001,FinishSurfaceTolerance=true}; u.Compute(); bool ro=u.Counts!=null&&u.Counts.ContainsKey("surface_tolerance");
  var q=u.Result==null?null:TetMeshQuality.Measure(u.Result);
  Console.WriteLine($"ROOM;{red};{rem};{u.Status};{(ro?"ROUTE":"WRAP")};below5 {(q==null?-1:q.MinDihedralBelow5)};min {(q==null?0:q.MinDihedral.Worst):F2};tets {u.Result?.Tets.Count};verts {(ro?u.Counts["surface_tolerance_vertices"]:0)};{w.Elapsed.TotalSeconds:F1}s;{u.SurfaceToleranceRefusal?.Replace(';',':')}"); }
 var ours=Boundary(tm.Result?.Vertices, tm.Result?.Tets);
 List<Vector3d> fv=null; List<Index4i> ft=null; List<Vector3d> fb=null; double[] fq=null;
 if(a.Length>2&&File.Exists(a[2])){ using var r=new StreamReader(a[2]); var h=r.ReadLine().Split(' '); int nv=int.Parse(h[0]),nt=int.Parse(h[1]); fv=new List<Vector3d>(); ft=new List<Index4i>();
   for(int i=0;i<nv;++i){var x=r.ReadLine().Split(' ').Select(s=>double.Parse(s,inv)).ToArray(); fv.Add(new Vector3d(x[0],x[1],x[2]));}
   for(int i=0;i<nt;++i){var x=r.ReadLine().Split(' ').Select(int.Parse).ToArray(); if((fv[x[1]]-fv[x[0]]).Dot((fv[x[2]]-fv[x[0]]).Cross(fv[x[3]]-fv[x[0]]))<0)(x[1],x[2])=(x[2],x[1]); ft.Add(new Index4i(x[0],x[1],x[2],x[3]));}
   fb=Boundary(fv,ft); fq=ft.Select(t=>{var one=new TetMesh3(); one.Vertices.AddRange(new[]{fv[t.a],fv[t.b],fv[t.c],fv[t.d]}); one.Tets.Add(new Index4i(0,1,2,3)); return TetMeshQuality.Measure(one).MinDihedral.Worst;}).ToArray(); }
 foreach(var l in lines){ var f=l.Split(';'); if(f[0]!="FLAT"){ Console.WriteLine(l); continue; }
   var c=new Vector3d(double.Parse(f[15],inv),double.Parse(f[16],inv),double.Parse(f[17],inv)); double R=double.Parse(f[18],inv);
   string near="-;-;-";
   if(fv!=null){ double min=180; for(int i=0;i<ft.Count;++i){ var t=ft[i]; if(((fv[t.a]+fv[t.b]+fv[t.c]+fv[t.d])/4).Distance(c)<=R) min=Math.Min(min,fq[i]); }
     near=$"{ours.Count(v=>v.Distance(c)<=R)};{fb.Count(v=>v.Distance(c)<=R)};{min.ToString("F2",inv)}"; }
   Console.WriteLine(string.Join(";",f.Take(15))+";"+f[19]+";"+near); }
}
 static List<Vector3d> Boundary(List<Vector3d> v, List<Index4i> tets){ if(v==null) return new List<Vector3d>(); var n=new Dictionary<(int,int,int),int>();
  foreach(var t in tets) foreach(var f in new[]{new[]{t.b,t.c,t.d},new[]{t.a,t.d,t.c},new[]{t.a,t.b,t.d},new[]{t.a,t.c,t.b}}){ Array.Sort(f); var k=(f[0],f[1],f[2]); n[k]=n.TryGetValue(k,out int c)?c+1:1; }
  var s=new HashSet<int>(); foreach(var kv in n) if(kv.Value==1){ s.Add(kv.Key.Item1); s.Add(kv.Key.Item2); s.Add(kv.Key.Item3);} return s.Select(i=>v[i]).ToList(); }
}
