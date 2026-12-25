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
bool ok = r.Apply();
double s = w.Elapsed.TotalSeconds;
pr.Refresh();
ulong h = 14695981039346656037;
foreach (Vector3d p in r.Mesh.Vertices()) for (int q = 0; q < 3; q++) h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p[q])) * 1099511628211;
foreach (Index3i t in r.Mesh.Triangles()) for (int q = 0; q < 3; q++) h = (h ^ (ulong)t[q]) * 1099511628211;
Console.WriteLine($"tris {n} ok {ok} path {r.ResultPath} result {r.Mesh.TriangleCount} hash {h:x16} losses {r.ResultLosses} seconds {s:f1} cpu {pr.TotalProcessorTime.TotalSeconds - cpu:f1} peakGB {pr.PeakWorkingSet64 / 1e9:f2}");
Console.WriteLine("  phases " + string.Join(" ", r.PhaseMilliseconds.OrderByDescending(x => x.Value).Where(x => x.Value > 500).Select(x => $"{x.Key}={x.Value / 1000.0:f1}")));
