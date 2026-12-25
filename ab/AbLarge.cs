// Measurement only (not for merging): one whole repair of one model, the settings of the repair demo; prints time, peak memory, phases and a hash of the result, no geometry
using System;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
var reader = new StandardMeshReader() { MeshBuilder = new DMesh3Builder() };
reader.Read(args[0], new ReadOptions());
DMesh3 m = ((DMesh3Builder)reader.MeshBuilder).Meshes[0];
if (m.IsClosed() == false) { new MergeCoincidentEdges(m).Apply(); m = new DMesh3(m, true); }
reader = null;
GC.Collect();
int n = m.TriangleCount;
var r = new MeshRobustRepair(new DMesh3(m)) { MarkLostSurface = true, MeasureAddedSurface = true, MeasureFilledSpace = true, MeasureResultVolumeIoU = true, MeasureLostArea = true };
var pr = Process.GetCurrentProcess();
double cpu = pr.TotalProcessorTime.TotalSeconds;
var w = Stopwatch.StartNew();
if (Environment.GetEnvironmentVariable("G3SORT") == "1") r.Mesh = Sorted(m);
bool ok = r.Apply();
double s = w.Elapsed.TotalSeconds;
pr.Refresh();
ulong h = 14695981039346656037;
foreach (Vector3d p in r.Mesh.Vertices()) for (int q = 0; q < 3; q++) h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p[q])) * 1099511628211;
foreach (Index3i t in r.Mesh.Triangles()) for (int q = 0; q < 3; q++) h = (h ^ (ulong)t[q]) * 1099511628211;
Console.WriteLine($"tris {n} ok {ok} path {r.ResultPath} result {r.Mesh.TriangleCount} hash {h:x16} losses {r.ResultLosses} seconds {s:f1} cpu {pr.TotalProcessorTime.TotalSeconds - cpu:f1} peakGB {pr.PeakWorkingSet64 / 1e9:f2}");
Console.WriteLine("  phases " + string.Join(" ", r.PhaseMilliseconds.OrderByDescending(x => x.Value).Where(x => x.Value > 500).Select(x => $"{x.Key}={x.Value / 1000.0:f1}")));

// the triangles along a Morton curve, the vertices by first use
static DMesh3 Sorted(DMesh3 m)
{
     var b=m.GetBounds(); double s=2097151/b.MaxDim; ulong sp(ulong x){ x&=0x1fffff; x=(x|x<<32)&0x1f00000000ffff; x=(x|x<<16)&0x1f0000ff0000ff; x=(x|x<<8)&0x100f00f00f00f00f; x=(x|x<<4)&0x10c30c30c30c30c3; x=(x|x<<2)&0x1249249249249249; return x; }
 var ids=m.TriangleIndices().ToArray(); var k=ids.Select(t=>{ var c=(m.GetTriCentroid(t)-b.Min)*s; return sp((ulong)c.x)|sp((ulong)c.y)<<1|sp((ulong)c.z)<<2;}).ToArray(); Array.Sort(k,ids); var n=new DMesh3(); var map=new int[m.MaxVertexID]; Array.Fill(map,-1); int mv(int v){ if(map[v]<0) map[v]=n.AppendVertex(m.GetVertex(v)); return map[v]; } foreach(int t in ids){ var q=m.GetTriangle(t); n.AppendTriangle(mv(q.a),mv(q.b),mv(q.c)); } 
    return n;
}
