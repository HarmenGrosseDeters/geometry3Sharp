using System;using System.Linq;using System.IO;using System.Globalization;using System.Diagnostics;using g3;using gs;
// RUN BRANCH ONLY: MeshTetrahedralization with SurfaceTolerance = 0.001 ("option") or defaults ("today") on one model; args: file|canary|slab id out mode
static class P{ static void Main(string[] a){ var inv=CultureInfo.InvariantCulture; CultureInfo.CurrentCulture=inv; string id=a[1];
 if(a[0]=="canary"){ var c=new GridBox3Generator{Box=new Box3d(Vector3d.Zero,new Vector3d(1,1,1)),EdgeVertices=12,NoSharedVertices=false}.Generate().MakeDMesh(); double d0=c.CachedBounds.DiagonalLength; int k=0; foreach(int t in c.TriangleIndices().ToArray()){ if(k++%7!=0) continue; Vector3d A=Vector3d.Zero,B=A,C=A; c.GetTriVertices(t,ref A,ref B,ref C); var M=(A+B)*0.5; var n=c.GetTriNormal(t); var P=M+(C-M).Normalized*(0.0005*d0)+n*(0.0002*d0); c.PokeTriangle(t,out var pi); c.SetVertex(pi.new_vid,P); }
  a[0]="canary.stl"; new StandardMeshWriter().Write(a[0],new System.Collections.Generic.List<WriteMesh>{new WriteMesh(c)},new WriteOptions{bWriteBinary=true}); }
 DMesh3 m; if(a[0]=="slab") m=new TrivialBox3Generator{Box=new Box3d(Vector3d.Zero,new Vector3d(3000,3000,35))}.Generate().MakeDMesh(); else if(a[0]=="box") m=new GridBox3Generator{Box=new Box3d(Vector3d.Zero,new Vector3d(1,1,1)),EdgeVertices=42}.Generate().MakeDMesh(); else m=StandardMeshReader.ReadMesh(a[0]);
 if(m.TriangleCount>0) new MergeCoincidentEdges(m).Apply(); var sw=Stopwatch.StartNew(); var tm=new MeshTetrahedralization(m){SurfaceTolerance=a[3]=="option"?0.001:0}; tm.Compute();
 bool route=tm.Counts!=null&&tm.Counts.ContainsKey("surface_tolerance");
 Console.WriteLine($"{id},{tm.Status},{(route?"ROUTE":"WRAP")},{tm.Error?.Replace(';',':')},refusal {tm.SurfaceToleranceRefusal?.Replace(';',':')},tets {tm.Result?.Tets.Count} total {sw.Elapsed.TotalSeconds:F1}");
 if(tm.Status==MeshTetrahedralization.TetStatus.Success) Save(tm.Result,a[2]);
}
 static void Save(TetMesh3 R,string f){ var inv=CultureInfo.InvariantCulture; using var w=new StreamWriter(f); w.WriteLine(R.Vertices.Count+" "+R.Tets.Count); foreach(var p in R.Vertices) w.WriteLine(p.x.ToString("R",inv)+" "+p.y.ToString("R",inv)+" "+p.z.ToString("R",inv)); foreach(var t in R.Tets) w.WriteLine(t.a+" "+t.b+" "+t.c+" "+t.d);
} }
