// MeshTetrahedralization on real terrain (#3204), judged without a library query: the tet mesh is valid (exact integers), its boundary is
// closed, and it is where the ground is.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using gs;

static partial class Program
{
    sealed class Tets
    {
        public Vector3d[] V; public List<Index4i> T; public List<Index3i> B;
        public Tets(TetMesh3 m) { V = m.Vertices.ToArray(); T = m.Tets.ToList(); B = m.BoundaryTriangles.ToList(); }
        public Tets() { }
        public Tets Copy() => new Tets { V = V.ToArray(), T = T.ToList(), B = B.ToList() };
    }

    static BigInteger Fix(double x) => (BigInteger)Math.ScaleB(x, 80);

    /// <summary> "" or what is wrong: a tet inverted or flat, a face used more than twice or twice from one side, outer faces that are not the reported boundary, a boundary that is not closed, volumes that do not add up </summary>
    static string TetInvalid(Tets m)
    {
        if (m.T.Count == 0) return "empty";
        var big = m.V.Select(p => (x: Fix(p.x), y: Fix(p.y), z: Fix(p.z))).ToArray();
        int flat = 0, neg = 0, pos = 0;
        foreach (var t in m.T) {
            var a = big[t.a]; var b = big[t.b]; var c = big[t.c]; var d = big[t.d];
            BigInteger ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z, vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z, wx = d.x - a.x, wy = d.y - a.y, wz = d.z - a.z;
            int s = (ux * (vy * wz - vz * wy) - uy * (vx * wz - vz * wx) + uz * (vx * wy - vy * wx)).Sign;
            if (s == 0) ++flat; else if (s > 0) ++pos; else ++neg;
        }
        if (flat > 0 || (pos > 0 && neg > 0)) return $"tets: {flat} flat, {Math.Min(pos, neg)} inverted";
        // faces with the parity of their order relative to the sorted one
        var faces = new Dictionary<(int, int, int), (int count, int sum)>();
        static ((int, int, int), int) Key(int a, int b, int c) { int s = 1; if (a > b) { (a, b) = (b, a); s = -s; } if (b > c) { (b, c) = (c, b); s = -s; } if (a > b) { (a, b) = (b, a); s = -s; } return ((a, b, c), s); }
        foreach (var t in m.T) foreach (var (a, b, c) in new[] { (t.b, t.c, t.d), (t.a, t.d, t.c), (t.a, t.b, t.d), (t.a, t.c, t.b) }) { var (k, s) = Key(a, b, c); faces.TryGetValue(k, out var v); faces[k] = (v.count + 1, v.sum + s); }
        if (faces.Values.Any(v => v.count > 2 || (v.count == 2 && v.sum != 0))) return "faces not conforming";
        var outer = faces.Where(f => f.Value.count == 1).ToDictionary(f => f.Key, f => f.Value.sum);
        if (outer.Count != m.B.Count) return $"boundary: {outer.Count} outer faces, {m.B.Count} reported";
        var seen = new HashSet<(int, int, int)>(); var edges = new Dictionary<(int, int), int>(); int same = 0, opposite = 0;
        foreach (var f in m.B) {
            var (k, s) = Key(f.a, f.b, f.c); if (!outer.TryGetValue(k, out int o) || !seen.Add(k)) return "boundary is not the outer faces";
            if (s == o) ++same; else ++opposite;
            foreach (var (p, q) in new[] { (f.a, f.b), (f.b, f.c), (f.c, f.a) }) { var e = p < q ? (p, q) : (q, p); edges.TryGetValue(e, out int n); edges[e] = n + (p < q ? 1 : -1); }
        }
        if (same > 0 && opposite > 0) return "boundary orientation mixed";
        if (edges.Values.Any(n => n != 0)) return "boundary not closed";
        double tv = 0, bv = 0; var o0 = m.V[0];
        foreach (var t in m.T) tv += Math.Abs((m.V[t.b] - m.V[t.a]).Dot((m.V[t.c] - m.V[t.a]).Cross(m.V[t.d] - m.V[t.a]))) / 6;
        foreach (var f in m.B) bv += (m.V[f.a] - o0).Dot((m.V[f.b] - o0).Cross(m.V[f.c] - o0)) / 6;
        return Math.Abs(tv - Math.Abs(bv)) <= 1e-9 * tv ? "" : $"volumes: tets {tv}, boundary {bv}";
    }

    static double TetVolume(Tets m) => m.T.Sum(t => Math.Abs((m.V[t.b] - m.V[t.a]).Dot((m.V[t.c] - m.V[t.a]).Cross(m.V[t.d] - m.V[t.a]))) / 6);

    static DMesh3 BoundaryMesh(Tets m) => new TetMesh3 { Vertices = m.V.ToList(), Tets = m.T, BoundaryTriangles = m.B }.ToSurfaceMesh();

    /// <summary> winding number by the sum of solid angles (Van Oosterom and Strackee 1983) </summary>
    static double Winding(Vector3d[] tri, Vector3d q)
    {
        double w = 0;
        for (int i = 0; i < tri.Length; i += 3) {
            Vector3d a = tri[i] - q, b = tri[i + 1] - q, c = tri[i + 2] - q; double la = a.Length, lb = b.Length, lc = c.Length;
            w += Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
        }
        return w / (2 * Math.PI);
    }
    static Vector3d[] Soup(DMesh3 m) => m.TriangleIndices().SelectMany(t => { var v = m.GetTriangle(t); return new[] { m.GetVertex(v.a), m.GetVertex(v.b), m.GetVertex(v.c) }; }).ToArray();

    /// <summary> points where the ground answers: half anywhere in the box, half 1 mm beside its surface; those nearer than 1e-6 of the diagonal are left out </summary>
    static List<(Vector3d p, bool inside)> TetPoints(DMesh3 ground)
    {
        var rng = new SplitMix(11); var box = ground.GetBounds(); var soup = Soup(ground); var d = new DistanceOracle(ground, 2); var pts = new List<Vector3d>();
        for (int i = 0; i < 1500; ++i) pts.Add(new Vector3d(box.Min.x + rng.Next() * box.Width, box.Min.y + rng.Next() * box.Height, box.Min.z + rng.Next() * box.Depth));
        for (int i = 0; i < 1500; ++i) {
            int t = (int)(rng.Next() * (soup.Length / 3)) * 3; double a = rng.Next(), b = rng.Next(); if (a + b > 1) { a = 1 - a; b = 1 - b; }
            var n = (soup[t + 1] - soup[t]).Cross(soup[t + 2] - soup[t]).Normalized;
            pts.Add(soup[t] * (1 - a - b) + soup[t + 1] * a + soup[t + 2] * b + n * (rng.Next() < 0.5 ? 0.001 : -0.001));
        }
        var res = new (Vector3d, bool, bool)[pts.Count]; double near = 1e-6 * box.DiagonalLength;
        Parallel.For(0, pts.Count, i => res[i] = (pts[i], Math.Abs(Winding(soup, pts[i])) > 0.5, d.Distance(pts[i]) > near));
        return res.Where(r => r.Item3).Select(r => (r.Item1, r.Item2)).ToList();
    }
    static int Disagree(DMesh3 m, List<(Vector3d p, bool inside)> pts)
    {
        var soup = Soup(m); int bad = 0;
        Parallel.ForEach(pts, q => { if ((Math.Abs(Winding(soup, q.p)) > 0.5) != q.inside) System.Threading.Interlocked.Increment(ref bad); });
        return bad;
    }

    static (int shells, int hollows, int euler) TetTopology(DMesh3 m) { var s = Shells(m); return (s.shells, s.hollows, m.VertexCount - m.EdgeCount + m.TriangleCount); }

    static void TetCase(Ground g, bool keep)
    {
        var input = g.Mesh; double inVol = Vol(input); var topo = TetTopology(input);
        var op = new MeshTetrahedralization(new DMesh3(input)) { KeepInputSurface = keep, KeepSurfaceMaxVertices = 5000 };
        var sw = Stopwatch.StartNew(); double limit = keep ? 120 : 400; op.CancelF = () => sw.Elapsed.TotalSeconds > limit;
        bool ok; string thrown = "";
        try { ok = op.Compute(); } catch (Exception e) { ok = false; thrown = e.GetType().Name + ": " + e.Message; }
        double ms = sw.Elapsed.TotalMilliseconds;
        var pts = keep && ok ? TetPoints(input) : null;
        // where the default result has to be: TetLocation.cs
        var place = !keep && ok ? new TetPlace(input, op.UsedOffset, op.UsedAlpha) : null; var measure = new TetMeasure();
        string Why(Tets m, TetMeasure into = null)
        {
            string bad = TetInvalid(m); if (bad != "") return bad;
            var b = BoundaryMesh(m); double rel = TetVolume(m) / inVol - 1;
            if (keep) {
                if (Math.Abs(rel) > 1e-5) return "volume";
                if (Shells(b) != Shells(input)) return "shells";
                int n = Disagree(b, pts); return n == 0 ? "" : $"{n} of {pts.Count} points";
            }
            if (Math.Abs(rel) > 0.05) return "volume";
            if (TetTopology(b) != topo) return "topology";
            return TetLocationOff(place, op.Wrap.Result, b, into ?? new TetMeasure(), into == null);
        }
        Tets result = ok ? new Tets(op.Result) : null; var plants = new List<string>(); string why = ok ? Why(result, measure) : "";
        if (ok && why == "") {
            var centre = input.GetBounds().Center;
            var onBoundary = result.B.SelectMany(f => new[] { f.a, f.b, f.c }).ToHashSet();
            int inner = Enumerable.Range(0, result.V.Length).Where(v => !onBoundary.Contains(v)).DefaultIfEmpty(result.T[0].a).First();
            var cases = new (string name, Action<Tets> change)[] {
                ("removed", m => m.T.RemoveAt(m.T.Count / 2)), ("doubled", m => m.T.Add(m.T[m.T.Count / 2])), ("pushed", m => m.V[inner] += new Vector3d(0, 0, 30)),
                ("shifted far", m => { for (int i = 0; i < m.V.Length; ++i) m.V[i] += new Vector3d(100, 50, 20); }),
                ("shifted 1 m", m => { for (int i = 0; i < m.V.Length; ++i) m.V[i] += new Vector3d(1, 1, 1); }),
                ("sheared", m => { for (int i = 0; i < m.V.Length; ++i) m.V[i] += new Vector3d(0, 0, 0.5 * (m.V[i].x - centre.x)); }),
                ("dropped 1 m", m => { for (int i = 0; i < m.V.Length; ++i) m.V[i] -= Vector3d.AxisZ; }), ("shifted 2 m sideways", m => { for (int i = 0; i < m.V.Length; ++i) m.V[i] += 2 * Vector3d.AxisX; }),
                ("dented 3 m", m => { var dent = Dent(TopVertex(g, m.B.Select(f => m.V[f.a]).ToArray()), 3, -3); for (int i = 0; i < m.V.Length; ++i) m.V[i] = dent(m.V[i]); }),
                ("larger", m => { for (int i = 0; i < m.V.Length; ++i) m.V[i] = centre + (m.V[i] - centre) * 1.03; }), ("empty", m => { m.T.Clear(); m.B.Clear(); }) };
            if (!keep) { var m = result.Copy(); if (CutIntoGround(m, place.Soup, place.ToInput) && Why(m) == "") plants.Add("cut into the ground"); }
            foreach (var c in keep ? cases.Where(c => c.name is not ("dropped 1 m" or "shifted 2 m sideways" or "dented 3 m")) : cases) { var m = result.Copy(); c.change(m); if (Why(m) == "") plants.Add(c.name); }
        }
        // a hollow ground: the default refuses it by design
        bool expectCavity = !keep && topo.hollows > 0;
        bool right = expectCavity ? !ok && op.Status == MeshTetrahedralization.TetStatus.CavityInput : why == "";
        // (a crash is a wrong row, not a refusal; the box in a message is geometry and stays out of the row)
        string verdict = Verdict(keep ? "tet-keep" : "tet", ok || thrown != "" || (expectCavity && right), right && thrown == "", plants.Count == 0);
        string error = System.Text.RegularExpressions.Regex.Replace(op.Error ?? thrown, @"box \[[^\]]*\] to \[[^\]]*\]", "box left out");
        Row(new { kind = "tet", verdict, keep, g.Id, g.Class, ground = g.Kind, inTris = input.TriangleCount, inVerts = input.VertexCount, status = op.Status.ToString(), error, measure.WrapOff, measure.ToWrap, measure.FromWrap, measure.Far, measure.Outside, measure.Within, o = op.UsedOffset, alpha = op.UsedAlpha, ms = Math.Round(ms),
            tets = op.Result?.Tets.Count ?? 0, tris = op.Result?.BoundaryTriangles.Count ?? 0, why, plantsPassed = string.Join(", ", plants), volRel = ok ? TetVolume(result) / inVol - 1 : double.NaN,
            dihedralWorst1 = op.Targets == null ? double.NaN : TetMeshQuality.Measure(op.Result).MinDihedral.Worst1Percent, retries = op.Counts.TryGetValue("fidelity_retries", out long r) ? r : 0 });
    }

    static void TetCanaries()
    {
        var m = new Tets { V = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1) }, T = new List<Index4i> { new Index4i(0, 1, 2, 3) },
            B = new List<Index3i> { new Index3i(1, 2, 3), new Index3i(0, 3, 2), new Index3i(0, 1, 3), new Index3i(0, 2, 1) } };
        var flip = m.Copy(); flip.B[0] = new Index3i(2, 1, 3);
        var flat = m.Copy(); flat.V[3] = new Vector3d(0.3, 0.3, 0);
        double w = Winding(Soup(BoundaryMesh(m)), new Vector3d(0.1, 0.1, 0.1)), o = Winding(Soup(BoundaryMesh(m)), new Vector3d(1, 1, 1));
        Expect("tet-judge", TetInvalid(m) == "" && TetInvalid(flip) != "" && TetInvalid(flat) != "" && Math.Abs(Math.Abs(w) - 1) < 1e-9 && Math.Abs(o) < 1e-9, new { m = TetInvalid(m), flip = TetInvalid(flip), flat = TetInvalid(flat), w, o });
    }
}
