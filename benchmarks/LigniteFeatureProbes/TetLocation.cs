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
    sealed class TetMeasure { public double WrapOff = double.NaN, ToWrap = double.NaN, FromWrap = double.NaN, Far = double.NaN; public int Outside = -1, Within = -1; }

    static double[] Distances(DistanceOracle d, Vector3d[] p) { var w = new double[p.Length]; Parallel.For(0, w.Length, i => w[i] = d.Distance(p[i])); return w; }
    static int CountInside(Vector3d[] soup, IList<Vector3d> pts, bool inside)
    {
        int n = 0; Parallel.For(0, pts.Count, i => { if ((Math.Abs(Winding(soup, pts[i])) > 0.5) == inside) System.Threading.Interlocked.Increment(ref n); });
        return n;
    }

    /// <summary> "" or the first rule of #3204 that is broken. stop: end at that rule (plants); else measure all </summary>
    static string TetLocationOff(TetPlace s, DMesh3 wrap, DMesh3 boundary, TetMeasure m, bool stop)
    {
        var broken = new List<string>(); string First() => broken.Count == 0 ? "" : broken[0];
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
        if (!(m.ToWrap <= reach && m.FromWrap <= reach)) broken.Add("rule 3: boundary off the wrap"); if (stop && broken.Count > 0) return First();
        m.Far = Math.Max(s.ToInput.Largest(boundary, 0.5).max, new DistanceOracle(boundary, 2).Largest(s.Input, 0.5).max);
        if (!(m.Far <= s.O + s.Alpha + Slide * s.O)) broken.Add("rule 4: too far"); if (stop && broken.Count > 0) return First();
        Vector3d[] bs = Soup(boundary), ws = Soup(wrap);
        m.Within = CountInside(s.Soup, b, true); if (m.Within == 0) m.Within = CountInside(s.Soup, w, true);
        if (m.Within > 0) { broken.Add("rule 2: a vertex inside the input"); if (stop) return First(); }
        m.Outside = CountInside(bs, s.Points, false); if (m.Outside == 0) m.Outside = CountInside(ws, s.Points, false);
        if (m.Outside > 0) broken.Add("rule 2: input not inside");
        return First();
    }

    static DMesh3 Moved(DMesh3 m, Func<Vector3d, Vector3d> map) { var r = new DMesh3(m); foreach (int v in r.VertexIndices()) r.SetVertex(v, map(r.GetVertex(v))); return r; }

    /// <summary> a smooth dent (depth below 0) or bump of the given radius around c, moving z </summary>
    static Func<Vector3d, Vector3d> Dent(Vector3d c, double radius, double depth)
        => p => { double u = 1 - p.DistanceSquared(c) / (radius * radius); return u > 0 ? p + new Vector3d(0, 0, depth * u * u) : p; };

    static Vector3d TopVertex(Ground g, Vector3d[] boundary) { var c = g.Mesh.GetBounds().Center; var p = new Vector3d(c.x, c.y, g.Height(c.x, c.y)); return boundary.OrderBy(v => v.DistanceSquared(p)).First(); }

    /// <summary> mode tet-limits: the smallest defect of each kind the location check catches, on 64 m procedural blocks (the size of the real default blocks) </summary>
    static void TetLimits(Ground g)
    {
        var op = new MeshTetrahedralization(new DMesh3(g.Mesh)); var sw = System.Diagnostics.Stopwatch.StartNew(); op.CancelF = () => sw.Elapsed.TotalSeconds > 400;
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
        // input: a box of 1 um at the origin, so the offset surface is a sphere, and a sphere mesh of radius 1 is a right wrap
        var input = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 1e-6 * Vector3d.One) }.Generate().MakeDMesh();
        var gen = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8 }; var sphere = gen.Generate().MakeDMesh(); var s = new TetPlace(input, 1, 1); s.E = 1e-5;
        string right = TetLocationOff(s, sphere, sphere, new TetMeasure(), true), tets = TetLocationOff(s, sphere, Moved(sphere, p => p + new Vector3d(0.6, 0, 0)), new TetMeasure(), true),
            both = TetLocationOff(s, Moved(sphere, p => p * 1.01), Moved(sphere, p => p * 1.01), new TetMeasure(), true);
        Expect("tet-location", right == "" && tets != "" && both != "", new { right, tets, both });
    }
}
