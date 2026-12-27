using System; using System.Collections.Generic; using System.Linq; using System.Threading.Tasks; using g3; using gs;
static class Synth
{
    static DMesh3 Box(Vector3d c, Vector3d h, int n)
    {
        var g = new GridBox3Generator { Box = new Box3d(c, h), EdgeVertices = n, NoSharedVertices = false }; g.Generate(); var m = g.MakeDMesh();
        return m;
    }
    static DMesh3 Cyl(Vector3d c, double r, double h, int k)
    {
        var g = new CappedCylinderGenerator { BaseRadius = (float)r, TopRadius = (float)r, Height = (float)h, Slices = k, NoSharedVertices = false }; g.Generate(); var m = g.MakeDMesh();
        foreach (int v in m.VertexIndices()) m.SetVertex(v, m.GetVertex(v) + c - new Vector3d(0, h / 2, 0));
        return m;
    }
    // a thin-walled part: plates that meet, sometimes with round holes; or (kind 1) a hollow box without a lid; (kind 2) blocks that are not thin
    public static DMesh3 Part(int seed)
    {
        var r = new Random(seed); double U(double a, double b) => a + (b - a) * r.NextDouble();
        int kind = seed % 4; double t = kind == 3 ? 0 : U(0.02, 0.08);
        DMesh3 m = null;
        DMesh3 Do(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op) {
            var B = new SolidBooleanPipeline(a, b, op); if (!B.Compute()) return null; return new DMesh3(B.Result, true); }
        if (kind == 1) {
            var h = new Vector3d(U(.5, 1.5), U(.3, 1), U(.5, 1.5));
            m = Do(Box(Vector3d.Zero, h, 2), Box(new Vector3d(0, t * 2, 0), new Vector3d(h.x - t, h.y, h.z - t), 2), ExactMeshBoolean.Operations.Difference);
        } else {
            int n = r.Next(2, 6); int at = r.Next(3); Vector3d corner = Vector3d.Zero;
            for (int i = 0; i < n; ++i) {
                Vector3d h = new Vector3d(U(.4, 1.3), U(.4, 1.3), U(.4, 1.3)); if (kind != 3) h[(at + i) % 3] = t;
                Vector3d c = new Vector3d(U(-.5, .5), U(-.5, .5), U(-.5, .5));
                var b = Box(c, h, r.Next(2, 4));
                m = m == null ? b : Do(m, b, ExactMeshBoolean.Operations.Union); if (m == null) return null;
            }
        }
        int holes = m == null ? 0 : r.Next(0, 3);
        for (int i = 0; i < holes && m != null; ++i) m = Do(m, Cyl(new Vector3d(U(-.6, .6), 0, U(-.6, .6)), U(.08, .25), 5, r.Next(6, 14)), ExactMeshBoolean.Operations.Difference);
        if (m == null) return null;
        // the coplanar rest of the boolean goes, so that the part is coarse like a CAD export
        var red = new Reducer(m); red.ReduceToMaxQuadricError(1e-16); m = new DMesh3(m, true);
        return m.TriangleCount < 28 || MeshRobustRepair.NotCleanReason(m) != "" ? null : m;
    }
    public static int Run(int n, string[] arms, Action<string> set)
    {
        var parts = Enumerable.Range(1, n).Select(i => (i, m: Part(i))).Where(x => x.m != null).ToList();
        Console.WriteLine($"{parts.Count} parts, median {parts.Select(p => p.m.TriangleCount).OrderBy(x => x).ElementAt(parts.Count / 2)} triangles");
        foreach (double ratio in new[] { .5, .25, .1 }) {
            var D = new Dictionary<string, double[]>(); var M = new Dictionary<string, double[]>(); var T = new Dictionary<string, int[]>();
            foreach (var arm in arms) {
                set(arm); double[] d = new double[parts.Count], ms = new double[parts.Count]; int[] tc = new int[parts.Count];
                Parallel.For(0, parts.Count, i => {
                    var input = parts[i].m; var m = new DMesh3(input);
                    new Reducer(m) { PreventSelfIntersections = true, AreaWeightedQuadrics = !arm.StartsWith("D") && !arm.EndsWith("u") }.ReduceToTriangleCount(Math.Max(4, (int)(input.TriangleCount * ratio)));
                    var c = new DMesh3(m, true); double diag = input.GetBounds().DiagonalLength;
                    var hd = new MeshHausdorffDistance(input, c) { Tolerance = 0.001 * diag }; hd.Compute();
                    d[i] = Math.Max(hd.UpperBound / diag, 5e-4); ms[i] = Math.Max(1e-5, Math.Max(Program.MeanDistance(input, c, 3000), Program.MeanDistance(c, input, 3000)) / diag); tc[i] = m.TriangleCount;
                });
                D[arm] = d; M[arm] = ms; T[arm] = tc;
            }
            if (Environment.GetEnvironmentVariable("WORST") == "1") foreach (var arm in arms.Skip(1)) foreach (int i in Enumerable.Range(0, parts.Count).OrderByDescending(i => D[arm][i] / D[arms[0]][i]).Take(12))
                Console.WriteLine($"   {ratio} {arm} part {parts[i].i} kind {parts[i].i % 4} tris {parts[i].m.TriangleCount} to {T[arm][i]}: max {D[arms[0]][i]:0.0000} -> {D[arm][i]:0.0000} rms {M[arms[0]][i]:0.0000} -> {M[arm][i]:0.0000}");
            foreach (var arm in arms) {
                var a = D[arms[0]]; var b = D[arm]; var o = b.OrderBy(x => x).ToArray();
                double gm(double[] x, double[] y, Func<int, bool> f) { var l = Enumerable.Range(0, x.Length).Where(f).Select(i => Math.Log(y[i] / x[i])).ToArray(); return Math.Exp(l.Sum() / Math.Max(1, l.Length)); }
                Console.WriteLine($"{ratio:0.00} {arm,-6} median {o[o.Length / 2]:0.0000} p90 {o[o.Length * 9 / 10]:0.000} max {o[^1]:0.000} >5% {o.Count(x => x > .05),3}  ratio thin {gm(a, b, i => parts[i].i % 4 != 3):0.00} solid {gm(a, b, i => parts[i].i % 4 == 3):0.00}  better {Enumerable.Range(0, a.Length).Count(i => b[i] < .8 * a[i]),3} worse {Enumerable.Range(0, a.Length).Count(i => b[i] > 1.25 * a[i]),3}  rms thin {gm(M[arms[0]], M[arm], i => parts[i].i % 4 != 3):0.00} solid {gm(M[arms[0]], M[arm], i => parts[i].i % 4 == 3):0.00} tris {T[arm].Sum()}");
            }
        }
        return 0;
    }
}
