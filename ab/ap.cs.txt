// the path of the repair demo app without its window: reading, checks, repair, comparison; prints times and memory, no geometry
using System.Diagnostics;
using g3;
using gs;
using RepairDesktop.Core;
using PrintPrep.Core.Pipeline;
var pr = Process.GetCurrentProcess();
var all = Stopwatch.StartNew();
double Cpu() { pr.Refresh(); return pr.TotalProcessorTime.TotalSeconds; }
T Step<T>(string name, Func<T> f) { double c = Cpu(); var w = Stopwatch.StartNew(); T r = f(); Console.WriteLine($"  {name,-34} {w.Elapsed.TotalSeconds,8:f2} s  cpu {Cpu() - c,8:f2}"); return r; }
LoadResult load = Step("read", () => RepairSession.LoadFile(args[0]));
DMesh3 m = load.Mesh!;
Console.WriteLine($"triangles {m.TriangleCount} vertices {m.VertexCount} open edges {m.BoundaryEdgeIndices().Count()}");
DefectReport before = Step("inspect input", () => MeshInspector.Inspect(m, true));
double last = 0; string stage = "start"; var sw = Stopwatch.StartNew(); double lc = Cpu();
var p = new Now(u => { double t = sw.Elapsed.TotalSeconds, c = Cpu(); Console.WriteLine($"  > {stage,-55} {t - last,8:f2} s  cpu {c - lc,8:f2}"); stage = u.Stage; last = t; lc = c; });
RepairOutcome o = RepairSession.Run(m, new RepairOptions(), p, default, "m", before);
double run = sw.Elapsed.TotalSeconds;
int shown = Step("display buffers (both)", () => Buffers(m) + Buffers(o.ResultMesh!));
ulong h = 14695981039346656037;
foreach (Vector3d q in o.ResultMesh!.Vertices()) for (int k = 0; k < 3; k++) h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(q[k])) * 1099511628211;
foreach (Index3i q in o.ResultMesh.Triangles()) for (int k = 0; k < 3; k++) h = (h ^ (ulong)q[k]) * 1099511628211;
pr.Refresh();
Console.WriteLine($"{o.Verdict} path {o.ResultPath} result {o.ResultMesh.TriangleCount} hash {h:x16} run {run:f1} s, all {all.Elapsed.TotalSeconds:f1} s, peak {pr.PeakWorkingSet64 / 1e9:f2} GB");
Console.WriteLine("  phases " + string.Join(" ", o.PhaseMilliseconds.OrderByDescending(x => x.Value).Where(x => x.Value > 100).Select(x => $"{x.Key}={x.Value / 1000.0:f1}")));

// three corners and a normal of each triangle, as the viewport's buffers
static int Buffers(DMesh3 m) {
    var pos = new double[9 * m.TriangleCount]; var nor = new double[9 * m.TriangleCount]; int i = 0; Vector3d a = default, b = default, c = default;
    foreach (int t in m.TriangleIndices()) { m.GetTriVertices(t, ref a, ref b, ref c); Vector3d n = m.GetTriNormal(t);
        foreach (Vector3d v in new[] { a, b, c }) { pos[i] = v.x; pos[i + 1] = v.y; pos[i + 2] = v.z; nor[i] = n.x; nor[i + 1] = n.y; nor[i + 2] = n.z; i += 3; } }
    return i;
}
sealed class Now(Action<ProgressUpdate> f) : IProgress<ProgressUpdate> { public void Report(ProgressUpdate v) => f(v); }
