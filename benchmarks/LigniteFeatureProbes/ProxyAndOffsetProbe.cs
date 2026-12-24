// Probes 4 and 5 of #3204: convex proxies that must cover the solid, and mitered offsets of terrain that must keep their distance.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;
using LigniteDesktop;

static partial class Program
{
    static readonly DMesh3[] NoMesh = new DMesh3[0];
    static readonly Vector3d[][] NoHull = new Vector3d[0][];

    static void ProxyCase(int id, string cls, string name, DMesh3 solid)
    {
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(60));
        var op = new MeshConvexDecomposition(solid) { Cancellation = cts.Token };
        var sw = Stopwatch.StartNew(); bool ok = op.Compute(); double ms = sw.Elapsed.TotalMilliseconds;
        bool any = op.Hulls.Count > 0;
        var gap = any ? ColumnOracle.Outside(new[] { solid }, NoHull, op.Hulls, NoHull, solid.GetBounds(), 700, 11, 1e-6) : (double.NaN, -1, 0);
        // a hull must not be too large either: its corners are points of the solid. Planted: without the largest hull, and all hulls 1 % larger
        double Beyond(IEnumerable<DMesh3> hulls) { double w = 0; var inside = new ColumnOracle.Inside(solid); var t = solid.TriangleIndices().Select(i => { var v = solid.GetTriangle(i); return (solid.GetVertex(v.a), solid.GetVertex(v.b), solid.GetVertex(v.c)); }).ToArray(); foreach (var h in hulls) foreach (int v in h.VertexIndices()) { var p = h.GetVertex(v); if (!inside.At(p, out _)) w = Math.Max(w, t.Min(x => OffsetJudge.PointTriangle(p, x.Item1, x.Item2, x.Item3))); } return w; }
        double beyond = any ? Beyond(op.Hulls) : double.NaN; bool seen = any && Beyond(op.Hulls.Select(h => { var c = h.GetBounds().Center; return Moved(Scaled(Moved(h, -c), 1.01), c); })) > 1e-3
            && ColumnOracle.Outside(new[] { solid }, NoHull, op.Hulls.OrderBy(Vol).SkipLast(1).ToArray(), NoHull, solid.GetBounds(), 700, 11, 1e-6).bad > 0;
        Row(new { kind = "proxy", verdict = Verdict("proxy", ok, gap.Item2 == 0 && gap.Item3 == 0 && beyond <= 1e-6, seen), hullsNotClean = string.Join(", ", op.Hulls.Select(Clean).Where(c => c != "").Distinct()), smallestArea = any ? op.Hulls.Min(h => h.TriangleIndices().Min(h.GetTriArea)) : double.NaN, beyond, unbalanced = gap.Item3, id, cls, name, tris = solid.TriangleCount, clean = Clean(solid), status = op.Status.ToString(), error = op.Error, ms = Math.Round(ms), hulls = op.Hulls.Count, uncoveredLines = gap.Item2, worstGap = gap.Item1, volumeRatio = any ? op.Hulls.Sum(Vol) / Vol(solid) : double.NaN, maxConcavity = op.MaxConcavity });
    }

    /// <summary> the parts of the machine as one solid (boom, body and wheel overlap; the decomposition refuses that input, as documented) </summary>
    static DMesh3 Joined(DMesh3 parts) { var u = new ExactMeshBoolean(new[] { parts }, w => w[0] > 0) { SafeRounding = true }; if (!u.Compute()) throw new InvalidOperationException("machine union: " + u.Status); return u.Result; }

    static void ProxyBlock(DgmTileStore s, int id, Block b)
    {
        if (id == 0) { ProxyCase(-1, "tool", "ublade", UBlade(0).Mesh); ProxyCase(-1, "tool", "machine", Joined(Machine(0))); ProxyCase(-1, "tool", "machine-turned", Joined(Machine(36.86989764584402))); }
        ProxyCase(id, b.Class, "terrain", Terrain(s, b, 100, 10));
        ProxyCase(id, b.Class, "terrain1m", Terrain(s, b, 16, 1));
    }

    static void OffsetBlock(DgmTileStore s, int id, Block b)
    {
        foreach (var (half, cell, d) in new[] { (600.0, 40.0, 2.0), (20.0, 2.0, 1.0) }) {
            if (b.X < half || b.Y < half || b.X > s.WidthMetres - half - 1 || b.Y > s.HeightMetres - half - 1) { Row(new { kind = "offset-skipped", id, half }); continue; }
            var ground = Terrain(s, b, half, cell);
            foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward }) OffsetCase(id, b.Class, ground, cell, mode, d);
        }
    }

    static double largestUndecided = double.NegativeInfinity;       // of the offset rows, for the totals
    static void OffsetCase(int id, string cls, DMesh3 ground, double cell, MeshMiteredOffset.OffsetModes mode, double d)
    {
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(120));
        var op = new MeshMiteredOffset { Mesh = ground, Mode = mode, Distance = d, Cancellation = cts.Token };
        var sw = Stopwatch.StartNew(); bool ok = op.Compute(); double ms = sw.Elapsed.TotalMilliseconds;
        bool outward = mode == MeshMiteredOffset.OffsetModes.Outward; OffsetJudge.Outcome J(DMesh3 m, double at) => OffsetJudge.Judge(ground, m, outward, at, 20000, 12);
        var o = ok ? J(op.Result, d) : null; if (o != null) largestUndecided = Math.Max(largestUndecided, o.UndecidedShare);
        // planted, by the same function on the same input: a result made for 1.2 d and one for 0.9 d (the next distance if the library refuses that one), nothing at all, and the untouched ground
        var plants = new[] { ("1.2 d", J2(1.2) ?? J2(1.15) ?? J2(1.3)), ("0.9 d", J2(0.9) ?? J2(0.85) ?? J2(0.8)), ("empty", J(new DMesh3(), d)), ("ground", J(ground, d)) };
        OffsetJudge.Outcome J2(double f) { var q = new MeshMiteredOffset { Mesh = ground, Mode = mode, Distance = f * d, Cancellation = cts.Token }; return q.Compute() ? J(q.Result, d) : null; }
        bool seen = o != null && o.Decides && plants.All(p => p.Item2 != null && !p.Item2.Right);
        Row(new { kind = "offset", verdict = Verdict("offset", ok, ok && o.Right && Clean(op.Result) == "", seen), judge = o?.ToString() ?? "", undecidedShare = o?.UndecidedShare,  planted = string.Join("; ", plants.Select(p => p.Item1 + ": " + (p.Item2?.ToString() ?? "refused"))), id, cls, cell, d, mode = mode.ToString(), inTris = ground.TriangleCount, status = op.Status.ToString(), error = op.Error, ms = Math.Round(ms), tris = op.Result?.TriangleCount ?? 0, clean = ok ? Clean(op.Result) : "", op.RoundingClean });
    }

    static void CoverCanaries()
    {
        var u = UBlade(0); var hulls = u.Parts.Select(p => { var h = new ConvexHull3(p); h.Compute(); return h.Result; }).ToList();
        var all = ColumnOracle.Outside(new[] { u.Mesh }, NoHull, hulls, NoHull, u.Mesh.GetBounds(), 400, 1, 1e-6); var less = ColumnOracle.Outside(new[] { u.Mesh }, NoHull, hulls.Skip(1).ToList(), NoHull, u.Mesh.GetBounds(), 400, 1, 1e-6);
        Expect("cover", all.bad == 0 && less.bad > 0, new { all.worst, missingPartSeen = less.bad });
        // the offset judge, by the function that judges the real rows: a box (its offsets are known boxes), a flat and a wavy slab, each with the right result and with wrong ones in both directions
        double Wave(double x, double y) => Math.Sin(0.4 * x) + 0.5 * Math.Cos(0.7 * y);
        foreach (var (name, solid) in new[] { ("box", BoxMesh(BoxPts(0, 0, 0, 10, 6, 5))), ("flat", PitSolids.TerrainBlock((x, y) => 0, -8, -8, 8, 8, 2, -12)), ("wavy", PitSolids.TerrainBlock(Wave, -8, -8, 8, 8, 2, -12)), ("spike", PitSolids.TerrainBlock((x, y) => Wave(x, y) + (x == 0 && y == 0 ? 6 : 0), -8, -8, 8, 8, 2, -12)) })
            foreach (bool outward in new[] { true, false }) {
                DMesh3 Off(double r) { var op = new MeshMiteredOffset { Mesh = solid, Mode = outward ? MeshMiteredOffset.OffsetModes.Outward : MeshMiteredOffset.OffsetModes.Inward, Distance = r }; return op.Compute() ? op.Result : null; }
                OffsetJudge.Outcome J(DMesh3 m) => OffsetJudge.Judge(solid, m, outward, 1, 8000, 2);
                var right = name == "box" ? (outward ? BoxMesh(BoxPts(-1, -1, -1, 11, 7, 6)) : BoxMesh(BoxPts(1, 1, 1, 9, 5, 4))) : Off(1); var good = J(right);
                var wrong = new List<(string, DMesh3)> { ("empty", new DMesh3()), ("input", solid), ("other place", Moved(right, new Vector3d(0.2, 0, 0))) }; foreach (double r in new[] { 0.5, 0.82, 0.9, 1.05, 1.1, 1.5, 2, 2.4 }) { var m = Off(r); if (m != null) wrong.Add(($"{r} d", m)); }
                if (!outward) wrong.Add(("small box", BoxMesh(BoxPts(-1, -1, -7, 1, 1, -5)))); if (outward) { var extra = new DMesh3(right); MeshEditor.Append(extra, Moved(BoxMesh(BoxPts(0, 0, 0, 2, 2, 2)), new Vector3d(-14, 0, -4))); wrong.Add(("extra piece", extra)); }
                var passed = wrong.Where(w => J(w.Item2).Right).Select(w => w.Item1).ToArray();
                Expect($"offset-judge-{name}-{(outward ? "out" : "in")}", good.Right && good.Decides && passed.Length == 0 && wrong.Count >= 9, new { good = good.ToString(), planted = wrong.Count, passed });
            }
    }
}
