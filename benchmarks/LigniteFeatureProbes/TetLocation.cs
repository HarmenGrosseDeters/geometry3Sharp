// Is the default tet boundary where MeshTetrahedralization says it is? The limits are the library's statements, written down on #3204 before the
// check was run: the wrap's vertices lie on the offset surface (o = UsedOffset), the input is strictly inside, the wrap stays within about
// o + alpha of the input, and the tet stage moves a boundary vertex by at most BoundarySlideFactor (0.5) offsets.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

static partial class Program
{
    const double Slide = 0.5;

    sealed class TetPlace
    {
        public DMesh3 Input; public double O, Alpha, E; public DistanceOracle ToInput; public Vector3d[] Soup; public List<Vector3d> Points;
        public TetPlace(DMesh3 input, double offset, double alpha)
        {
            Input = input; O = offset; Alpha = alpha; E = 1e-6 * offset; ToInput = new DistanceOracle(input, 2); Soup = Program.Soup(input);
            var rng = new SplitMix(23); Points = input.VertexIndices().Select(v => input.GetVertex(v)).ToList();
            for (int i = 0; i < 2000; ++i) { int t = (int)(rng.Next() * (Soup.Length / 3)) * 3; double a = rng.Next(), b = rng.Next(); if (a + b > 1) { a = 1 - a; b = 1 - b; } Points.Add(Soup[t] * (1 - a - b) + Soup[t + 1] * a + Soup[t + 2] * b); }
        }
    }

    /// <summary> what was measured: WrapOff = largest |distance - o| of a wrap vertex, ToWrap = farthest boundary vertex from the wrap, FromWrap = farthest wrap vertex
    /// from a boundary vertex (only up to the limit; infinity beyond it), Far = largest distance between boundary and input, Outside = input points not inside, Within = vertices inside the input </summary>
    sealed class TetMeasure { public double WrapOff = double.NaN, ToWrap = double.NaN, FromWrap = double.NaN, Far = double.NaN; public int Outside = -1, Within = -1, Crossings = -1; }

    static double[] Distances(DistanceOracle d, Vector3d[] p) { var w = new double[p.Length]; Parallel.For(0, w.Length, i => w[i] = d.Distance(p[i])); return w; }
    static int CountInside(Vector3d[] soup, IList<Vector3d> pts, bool inside)
    {
        int n = 0; Parallel.For(0, pts.Count, i => { if ((Math.Abs(Winding(soup, pts[i])) > 0.5) == inside) System.Threading.Interlocked.Increment(ref n); });
        return n;
    }

    /// <summary> "" or the rules of #3204 that are broken. stop: end at the first (plants); else measure all </summary>
    static string TetLocationOff(TetPlace s, DMesh3 wrap, DMesh3 boundary, TetMeasure m, bool stop)
    {
        var broken = new List<string>(); string First() => string.Join("; ", broken);
        var w = wrap.VertexIndices().Select(v => wrap.GetVertex(v)).ToArray(); var b = boundary.VertexIndices().Select(v => boundary.GetVertex(v)).ToArray();
        if (w.Length == 0 || b.Length == 0) return "empty";
        m.WrapOff = Distances(s.ToInput, w).Max(d => Math.Abs(d - s.O));
        if (!(m.WrapOff <= s.E)) broken.Add("rule 1: wrap off the offset surface"); if (stop && broken.Count > 0) return First();
        double reach = Slide * s.O + s.E;
        m.ToWrap = Distances(new DistanceOracle(wrap, 2), b).Max();
        var bins = new Dictionary<(long, long, long), List<Vector3d>>(); (long, long, long) Key(Vector3d p) => ((long)Math.Floor(p.x / reach), (long)Math.Floor(p.y / reach), (long)Math.Floor(p.z / reach));
        foreach (var p in b) { if (!bins.TryGetValue(Key(p), out var l)) bins[Key(p)] = l = new List<Vector3d>(); l.Add(p); }
        m.FromWrap = 0;
        foreach (var p in w) {
            var (i, j, k) = Key(p); double best = double.PositiveInfinity;
            for (long x = i - 1; x <= i + 1; ++x) for (long y = j - 1; y <= j + 1; ++y) for (long z = k - 1; z <= k + 1; ++z) if (bins.TryGetValue((x, y, z), out var l)) foreach (var q in l) best = Math.Min(best, p.Distance(q));
            m.FromWrap = Math.Max(m.FromWrap, best <= reach ? best : double.PositiveInfinity);
        }
        if (!(m.ToWrap <= reach)) broken.Add("rule 3: boundary off the wrap"); if (!(m.FromWrap <= reach)) broken.Add("rule 3: no boundary vertex at a wrap vertex"); if (stop && broken.Count > 0) return First();
        m.Far = Math.Max(s.ToInput.Largest(boundary, 0.5).max, new DistanceOracle(boundary, 2).Largest(s.Input, 0.5).max);
        if (!(m.Far <= s.O + s.Alpha + Slide * s.O)) broken.Add("rule 4: too far"); if (stop && broken.Count > 0) return First();
        // the ground is inside only if no surface goes through it: points alone miss a cut at a side or at the bottom (third review of #3570)
        m.Crossings = Crossings(s.Input, boundary) + Crossings(boundary, s.Input); if (m.Crossings == 0) m.Crossings = Crossings(s.Input, wrap) + Crossings(wrap, s.Input);
        if (m.Crossings > 0) { broken.Add("rule 2: the surface crosses the ground"); if (stop) return First(); }
        Vector3d[] bs = Soup(boundary), ws = Soup(wrap);
        m.Within = CountInside(s.Soup, b, true); if (m.Within == 0) m.Within = CountInside(s.Soup, w, true);
        if (m.Within > 0) { broken.Add("rule 2: a vertex inside the input"); if (stop) return First(); }
        m.Outside = CountInside(bs, s.Points, false); if (m.Outside == 0) m.Outside = CountInside(ws, s.Points, false);
        if (m.Outside > 0) broken.Add("rule 2: input not inside");
        return First();
    }

    static Vector3d Lo(Vector3d a, Vector3d b) => new Vector3d(Math.Min(a.x, b.x), Math.Min(a.y, b.y), Math.Min(a.z, b.z));
    static Vector3d Hi(Vector3d a, Vector3d b) => new Vector3d(Math.Max(a.x, b.x), Math.Max(a.y, b.y), Math.Max(a.z, b.z));

    /// <summary> edges of a that pass through a triangle of b, in plain doubles (ground and boundary keep their distance, so nothing only touches) </summary>
    static int Crossings(DMesh3 a, DMesh3 b)
    {
        const double cell = 2;
        (long, long, long) Key(Vector3d p) => ((long)Math.Floor(p.x / cell), (long)Math.Floor(p.y / cell), (long)Math.Floor(p.z / cell));
        var bins = new Dictionary<(long, long, long), List<int>>(); var soup = Soup(b);
        IEnumerable<(long, long, long)> Cells(Vector3d lo, Vector3d hi) { var (i0, j0, k0) = Key(lo); var (i1, j1, k1) = Key(hi); for (long i = i0; i <= i1; ++i) for (long j = j0; j <= j1; ++j) for (long k = k0; k <= k1; ++k) yield return (i, j, k); }
        for (int t = 0; t < soup.Length; t += 3)
            foreach (var c in Cells(Lo(soup[t], Lo(soup[t + 1], soup[t + 2])), Hi(soup[t], Hi(soup[t + 1], soup[t + 2])))) { if (!bins.TryGetValue(c, out var l)) bins[c] = l = new List<int>(); l.Add(t); }
        var edges = a.EdgeIndices().Select(e => a.GetEdgeV(e)).ToArray(); int n = 0;
        Parallel.For(0, edges.Length, i => {
            Vector3d p = a.GetVertex(edges[i].a), q = a.GetVertex(edges[i].b), d = q - p;
            foreach (var c in Cells(Lo(p, q), Hi(p, q))) {
                if (!bins.TryGetValue(c, out var l)) continue;
                foreach (int t in l) {
                    Vector3d e1 = soup[t + 1] - soup[t], e2 = soup[t + 2] - soup[t], h = d.Cross(e2); double det = e1.Dot(h); if (det == 0) continue;
                    Vector3d w = p - soup[t]; double u = w.Dot(h) / det; if (u < 0 || u > 1) continue;
                    Vector3d g = w.Cross(e1); double v = d.Dot(g) / det, at = e2.Dot(g) / det;
                    if (v >= 0 && u + v <= 1 && at >= 0 && at <= 1) { System.Threading.Interlocked.Increment(ref n); return; }
                }
            }
        });
        return n;
    }

    /// <summary> the plant of the third review: one boundary tet with two outer faces removed, the one whose new edge lies deepest in the ground; false if no new edge would </summary>
    static bool CutIntoGround(Tets m, Vector3d[] ground, DistanceOracle toGround)
    {
        static (int, int, int) Set(Index3i f) { int a = f.a, b = f.b, c = f.c; if (a > b) (a, b) = (b, a); if (b > c) (b, c) = (c, b); if (a > b) (a, b) = (b, a); return (a, b, c); }
        static bool Same(Index3i f, Index3i g) => (f.a == g.a && f.b == g.b) || (f.a == g.b && f.b == g.c) || (f.a == g.c && f.b == g.a);
        static Index3i[] Faces(Index4i t) => new[] { new Index3i(t.b, t.c, t.d), new Index3i(t.a, t.d, t.c), new Index3i(t.a, t.b, t.d), new Index3i(t.a, t.c, t.b) };
        var outer = new Dictionary<(int, int, int), int>(); for (int i = 0; i < m.B.Count; ++i) outer[Set(m.B[i])] = i;
        int best = -1; double depth = 0;
        for (int i = 0; i < m.T.Count; ++i) {
            var f = Faces(m.T[i]); var on = f.Where(x => outer.ContainsKey(Set(x))).ToArray(); if (on.Length != 2) continue;
            var off = f.Where(x => !outer.ContainsKey(Set(x))).ToArray();
            var edge = new[] { off[0].a, off[0].b, off[0].c }.Intersect(new[] { off[1].a, off[1].b, off[1].c }).ToArray();
            var mid = 0.5 * (m.V[edge[0]] + m.V[edge[1]]); double d = toGround.Distance(mid);
            if (d > depth && Math.Abs(Winding(ground, mid)) > 0.5) { best = i; depth = d; }
        }
        if (best < 0) return false;
        var faces = Faces(m.T[best]); var was = faces.First(x => outer.ContainsKey(Set(x))); bool asTet = Same(m.B[outer[Set(was)]], was);
        var add = faces.Where(x => !outer.ContainsKey(Set(x))).Select(x => asTet ? new Index3i(x.c, x.b, x.a) : x).ToArray();
        var drop = faces.Where(x => outer.ContainsKey(Set(x))).Select(x => outer[Set(x)]).ToHashSet();
        m.B = m.B.Where((_, i) => !drop.Contains(i)).Concat(add).ToList(); m.T.RemoveAt(best);
        return true;
    }

    static DMesh3 Moved(DMesh3 m, Func<Vector3d, Vector3d> map) { var r = new DMesh3(m); foreach (int v in r.VertexIndices()) r.SetVertex(v, map(r.GetVertex(v))); return r; }

    /// <summary> a smooth dent (depth below 0) or bump of the given radius around c, moving z </summary>
    static Func<Vector3d, Vector3d> Dent(Vector3d c, double radius, double depth)
        => p => { double u = 1 - p.DistanceSquared(c) / (radius * radius); return u > 0 ? p + new Vector3d(0, 0, depth * u * u) : p; };

    static Vector3d TopVertex(Ground g, Vector3d[] boundary) { var c = g.Mesh.GetBounds().Center; var p = new Vector3d(c.x, c.y, g.Height(c.x, c.y)); return boundary.OrderBy(v => v.DistanceSquared(p)).First(); }

    /// <summary> mode tet-limits: the smallest defect of each kind the location check catches, on 64 m procedural blocks (the size of the real default blocks) </summary>
    static void TetLimits(Ground g)
    {
        var op = new MeshTetrahedralization(new DMesh3(g.Mesh)) { Method = MeshTetrahedralization.TetMethod.AlphaWrap }; var sw = System.Diagnostics.Stopwatch.StartNew(); op.CancelF = () => sw.Elapsed.TotalSeconds > 400;
        if (!op.Compute()) { Row(new { kind = "tet-limits", ground = g.Kind, status = op.Status.ToString() }); return; }
        var s = new TetPlace(g.Mesh, op.UsedOffset, op.UsedAlpha); var wrap = op.Wrap.Result; var tets = BoundaryMesh(new Tets(op.Result));
        var m = new TetMeasure(); string clean = TetLocationOff(s, wrap, tets, m, false);
        Row(new { kind = "tet-limits", ground = g.Kind, clean, o = s.O, alpha = s.Alpha, m.WrapOff, m.ToWrap, m.FromWrap, m.Far, m.Outside, m.Within, allowed = Slide * s.O, wrapVerts = wrap.VertexCount, boundaryVerts = tets.VertexCount });
        if (clean != "") return;
        var top = TopVertex(g, tets.VertexIndices().Select(v => tets.GetVertex(v)).ToArray());
        var kinds = new List<(string name, double[] sizes, Func<double, Func<Vector3d, Vector3d>> map)>();
        double[] shift = { 0.05, 0.1, 0.2, 0.3, 0.5, 1, 2 }, deep = { 0.05, 0.1, 0.2, 0.3, 0.5, 1, 2, 3 };
        kinds.Add(("drop", shift, d => p => p - d * Vector3d.AxisZ)); kinds.Add(("lift", shift, d => p => p + d * Vector3d.AxisZ)); kinds.Add(("sideways", shift, d => p => p + d * Vector3d.AxisX));
        foreach (double r in new[] { 0.5, 3.0 }) { kinds.Add(($"dent r{r}", deep, d => Dent(top, r, -d))); kinds.Add(($"bump r{r}", deep, d => Dent(top, r, d))); }
        foreach (var k in kinds) foreach (bool both in new[] { false, true }) {
            var rows = k.sizes.Select(d => (d, rule: TetLocationOff(s, both ? Moved(wrap, k.map(d)) : wrap, Moved(tets, k.map(d)), new TetMeasure(), true))).ToArray();
            var missed = rows.Where(x => x.rule == "").Select(x => x.d).ToArray();
            double from = rows.Reverse().TakeWhile(x => x.rule != "").Select(x => x.d).DefaultIfEmpty(double.NaN).Last();
            Row(new { kind = "tet-limit", ground = g.Kind, plant = k.name, moved = both ? "wrap and tets" : "tets", caughtFrom = from, missed, rules = string.Join("; ", rows.Where(x => x.rule != "").Select(x => $"{x.d}: {x.rule}")) });
        }
    }

    static void TetLocationCanary()
    {
        DMesh3 Sphere(double r, int n = 8) => Moved(new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = n }.Generate().MakeDMesh(), p => p * r);
        DMesh3 Both(DMesh3 a, DMesh3 b) { var m = new DMesh3(a); MeshEditor.Append(m, b); return m; }
        // the ground is a sphere of radius 3 and the wrap the same one of radius 4: every wrap vertex is 1 from it
        var input = Sphere(3); var wrap = Sphere(4); var s = new TetPlace(input, 1, 1); s.E = 1e-5;
        string Off(DMesh3 w, DMesh3 b, TetPlace place = null) => TetLocationOff(place ?? s, w, b, new TetMeasure(), false);
        var got = new[] {
            ("", Off(wrap, wrap)),
            ("rule 1", Off(Sphere(4.04), Sphere(4.04))),
            ("boundary off the wrap", Off(wrap, Both(wrap, Sphere(4.8)))),
            ("no boundary vertex at a wrap vertex", Off(wrap, Sphere(4, 2))),
            ("too far", Off(wrap, wrap, new TetPlace(input, 1, -0.6) { E = 1e-5 })),
            ("crosses the ground", Off(wrap, Moved(wrap, p => p + new Vector3d(1.5, 0, 0)))),
            ("a vertex inside", Off(wrap, Both(wrap, Sphere(1)))),
            ("input not inside", Off(wrap, Moved(wrap, p => p + new Vector3d(9, 0, 0)))) };
        Expect("tet-location", got.All(x => x.Item1 == "" ? x.Item2 == "" : x.Item2.Contains(x.Item1)), got.Select(x => new { want = x.Item1, got = x.Item2 }).ToArray());
    }
}
