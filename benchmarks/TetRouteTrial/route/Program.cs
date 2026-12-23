using System;using System.Linq;using System.IO;using System.Globalization;using System.Diagnostics;using g3;using gs;
// RUN BRANCH ONLY: the default MeshTetrahedralization on one model; "today": two finer tries, 10 degrees; "thin": three finer tries; "deg15": three and SliverDihedralDegrees = 15; args: file|slab|thinslab id out mode
static class P{ static void Main(string[] a){ var inv=CultureInfo.InvariantCulture; CultureInfo.CurrentCulture=inv; string id=a[1];
 DMesh3 m; if(a[0]=="slab") m=new TrivialBox3Generator{Box=new Box3d(Vector3d.Zero,new Vector3d(3000,3000,35))}.Generate().MakeDMesh(); else if(a[0]=="thinslab") m=new TrivialBox3Generator{Box=new Box3d(Vector3d.Zero,new Vector3d(.5,.5,.0015))}.Generate().MakeDMesh(); else m=StandardMeshReader.ReadMesh(a[0]);
 if(m.TriangleCount>0) new MergeCoincidentEdges(m).Apply(); var sw=Stopwatch.StartNew(); var tm=new MeshTetrahedralization(m){FidelityRetries=a[3]=="today"?2:3,SliverDihedralDegrees=a[3]=="deg15"?15:10}; var c0=Process.GetCurrentProcess().TotalProcessorTime; tm.Compute(); double cpu=(Process.GetCurrentProcess().TotalProcessorTime-c0).TotalSeconds;
 long tries=0; tm.Counts?.TryGetValue("fidelity_retries",out tries); double d=m.CachedBounds.DiagonalLength;
 Console.WriteLine($"{id},{tm.Status},{tm.Error?.Replace(';',':').Replace(',','.')},tries,{tries},alpha,{d/tm.UsedAlpha:F0},offset,{d/tm.UsedOffset:F0},tets,{tm.Result?.Tets.Count},hash,{(tm.Result==null?0:Hash(tm.Result)):x},cpu,{cpu:F1},wall,{sw.Elapsed.TotalSeconds:F1}");
 if(tm.Status==MeshTetrahedralization.TetStatus.Success) Save(tm.Result,a[2]);
}
 static ulong Hash(TetMesh3 R){ ulong h=14695981039346656037; void add(long x){ h=(h^(ulong)x)*1099511628211; h^=h>>29; } foreach(var p in R.Vertices){ add(BitConverter.DoubleToInt64Bits(p.x)); add(BitConverter.DoubleToInt64Bits(p.y)); add(BitConverter.DoubleToInt64Bits(p.z)); } foreach(var t in R.Tets){ add(t.a); add(t.b); add(t.c); add(t.d); } return h; }
 static void Save(TetMesh3 R,string f){ var inv=CultureInfo.InvariantCulture; using var w=new StreamWriter(f); w.WriteLine(R.Vertices.Count+" "+R.Tets.Count); foreach(var p in R.Vertices) w.WriteLine(p.x.ToString("R",inv)+" "+p.y.ToString("R",inv)+" "+p.z.ToString("R",inv)); foreach(var t in R.Tets) w.WriteLine(t.a+" "+t.b+" "+t.c+" "+t.d);
} }
