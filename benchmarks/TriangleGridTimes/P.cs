// Time and memory of the users of TriangleHashGrid on one model in one process (#4171, PR 4823). Prints one line per repetition.
using System; using System.Collections.Generic; using System.Diagnostics; using System.Globalization; using System.IO; using System.Linq; using g3; using gs;
static class P {
    static ulong h = 14695981039346656037UL;
    static void X(long x) { unchecked { h = (h ^ (ulong)x) * 1099511628211UL; h ^= h >> 29; } }
    static void M(DMesh3 m) {
        if (m == null) { X(-1); return; }
        X(m.MaxVertexID); X(m.MaxTriangleID); X(m.MaxEdgeID);
        foreach (int v in m.VertexIndices()) { X(v); var p = m.GetVertex(v); X(BitConverter.DoubleToInt64Bits(p.x)); X(BitConverter.DoubleToInt64Bits(p.y)); X(BitConverter.DoubleToInt64Bits(p.z)); }
        foreach (int t in m.TriangleIndices()) { X(t); var q = m.GetTriangle(t); X(q.a); X(q.b); X(q.c); }
    }
    static DMesh3 Load(string f) {
        if (f == "canary") { var g = new Sphere3Generator_NormalizedCube { EdgeVertices = 30, Radius = 1 }; return g.Generate().MakeDMesh(); }
        var b = new DMesh3Builder(); var r = StandardMeshReader.ReadFile(f, new ReadOptions(), b);
        if (r.code != IOCode.Ok || b.Meshes.Count == 0) throw new Exception("not read: " + r.code);
        var all = new DMesh3(); foreach (var m in b.Meshes) MeshEditor.Append(all, m);
        new MergeCoincidentEdges(all).Apply(); return new DMesh3(all, true);
    }
    // grid alone: a bumpy sheet of boxes, inserted, moved, removed and queried (known large gain: shows that the probe sees the new code)
    static int Grid() {
        const int n = 200; var rnd = new Random(1); var g = new TriangleHashGrid(Vector3d.Zero, 1.5);
        AxisAlignedBox3d B(int i) { var c = new Vector3d(i % n + rnd.NextDouble(), i / n + rnd.NextDouble(), 3 * Math.Sin(0.05 * (i % n)) + rnd.NextDouble()); return new AxisAlignedBox3d(c, c + new Vector3d(1, 1, .5)); }
        for (int i = 0; i < n * n; ++i) g.Insert(i, B(i));
        long s = 0; int c2 = 0; Action<int> f = t => { s = unchecked(s * 31 + t); c2++; };
        for (int k = 0; k < 400000; ++k) { int i = rnd.Next(n * n); if (k % 4 == 0) g.Update(i, B(i)); g.Query(B(i), f); }
        X(s); return c2;
    }
    static void Main(string[] a) {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        string op = a[1]; int reps = int.Parse(a[2]); DMesh3 src = op == "grid" ? null : Load(a[0]);
        string lib = Convert.ToHexString(System.Security.Cryptography.MD5.HashData(File.ReadAllBytes(typeof(TriangleHashGrid).Assembly.Location))).Substring(0, 8).ToLowerInvariant();
        for (int rep = 0; rep < reps; ++rep) {
            h = 14695981039346656037UL; var m = src == null ? null : new DMesh3(src); int outT = 0;
            GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
            long al = GC.GetTotalAllocatedBytes(true); var sw = Stopwatch.StartNew(); string st = "";
            switch (op) {
                case "red": case "reddev": {
                    var r = new Reducer(m) { PreventSelfIntersections = true }; if (op == "reddev") r.MaxDeviation = 0.003 * m.CachedBounds.DiagonalLength;
                    r.ReduceToTriangleCount(m.TriangleCount / 10); sw.Stop(); st = r.ShapeStatus.ToString(); M(r.Mesh); outT = r.Mesh.TriangleCount; break; }
                case "remesh": case "remesh3": {
                    double sum = 0; int n = 0; foreach (int e in m.EdgeIndices()) { var v = m.GetEdgeV(e); sum += m.GetVertex(v.a).Distance(m.GetVertex(v.b)); n++; }
                    var r = new Remesher(m) { PreventSelfIntersections = true }; r.SetTargetEdgeLength(sum / n); r.SetProjectionTarget(MeshProjectionTarget.Auto(m));
                    for (int k = 0; k < (op == "remesh3" ? 2 : 5); ++k) r.BasicRemeshPass(); sw.Stop(); M(m); outT = m.TriangleCount; break; }
                case "wrap": case "wrapfit": {
                    var w = new MeshAlphaWrap(m) { FitToInput = op == "wrapfit" }; w.Compute(); sw.Stop(); st = w.Status.ToString(); M(w.Result); outT = w.Result?.TriangleCount ?? 0; break; }
                case "grid": outT = Grid(); sw.Stop(); break;
                default: throw new Exception("op");
            }
            al = GC.GetTotalAllocatedBytes(true) - al;
            Console.WriteLine($"R lib={lib} op={op} rep={rep} ms={sw.Elapsed.TotalMilliseconds:F1} alloc={al / 1048576.0:F1} in={src?.TriangleCount ?? 0} out={outT} {st} cores={Environment.ProcessorCount} hash={h:x16} peak={Process.GetCurrentProcess().PeakWorkingSet64 >> 20}");
        }
    }
}
