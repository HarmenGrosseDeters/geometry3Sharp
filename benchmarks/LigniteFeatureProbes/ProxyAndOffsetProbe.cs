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
        Row(new { kind = "proxy", id, cls, name, tris = solid.TriangleCount, clean = Clean(solid), status = op.Status.ToString(), error = op.Error, ms = Math.Round(ms), hulls = op.Hulls.Count, uncoveredLines = gap.Item2, worstGap = gap.Item1, volumeRatio = any ? op.Hulls.Sum(Vol) / Vol(solid) : double.NaN, maxConcavity = op.MaxConcavity });
    }

    /// <summary> the parts of the machine as one solid (boom, body and wheel overlap; the decomposition refuses that input, as documented) </summary>
    static DMesh3 Joined(DMesh3 parts) { var u = new ExactMeshBoolean(new[] { parts }, w => w[0] > 0) { SafeRounding = true }; if (!u.Compute()) throw new InvalidOperationException("machine union: " + u.Status); return u.Result; }

    static void ProxyBlock(DgmTileStore s, int id, Block b)
    {
        if (id == 0) { ProxyCase(-1, "tool", "ublade", UBlade(0).Mesh); ProxyCase(-1, "tool", "machine", Joined(Machine(0))); ProxyCase(-1, "tool", "machine-turned", Joined(Machine(36.86989764584402))); }
        ProxyCase(id, b.Class, "terrain", Terrain(s, b, 100, 10));
    }

    static void OffsetBlock(DgmTileStore s, int id, Block b)
    {
        foreach (var (half, cell, d) in new[] { (600.0, 40.0, 2.0), (20.0, 2.0, 1.0) }) {
            if (b.X < half || b.Y < half || b.X > s.WidthMetres - half - 1 || b.Y > s.HeightMetres - half - 1) { Row(new { kind = "offset-skipped", id, half }); continue; }
            var ground = Terrain(s, b, half, cell);
            foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward }) OffsetCase(id, b.Class, ground, cell, mode, d);
        }
    }

    static void OffsetCase(int id, string cls, DMesh3 ground, double cell, MeshMiteredOffset.OffsetModes mode, double d)
    {
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(120));
        var op = new MeshMiteredOffset { Mesh = ground, Mode = mode, Distance = d, Cancellation = cts.Token };
        var sw = Stopwatch.StartNew(); bool ok = op.Compute(); double ms = sw.Elapsed.TotalMilliseconds;
        (double w, int bad, int n) near = (double.NaN, -1, 0), far = near;
        if (ok) {
            var ball = SumHulls(ground, Clearance("ball", 0.95 * d).pts); var r = new[] { op.Result }; var g = new[] { ground }; var box = op.Result.GetBounds(); box.Contain(ground.GetBounds());
            if (mode == MeshMiteredOffset.OffsetModes.Outward) {
                near = ColumnOracle.Outside(g, ball, r, NoHull, box, 150, 12, 1e-6);
                far = ColumnOracle.Outside(r, NoHull, g, SumHulls(ground, Clearance("box", 4 * 1.05 * Math.Sqrt(3) * d).pts), box, 150, 13, 1e-6);
            } else {
                near = ColumnOracle.Outside(r, NoHull, NoMesh, ball, box, 150, 12, 1e-6, common: true);       // the result inside the zone of a surface triangle
                far = ColumnOracle.Outside(r, NoHull, g, NoHull, box, 150, 13, 1e-6);                         // the result outside the ground
            }
        }
        Row(new { kind = "offset", id, cls, cell, d, mode = mode.ToString(), inTris = ground.TriangleCount, status = op.Status.ToString(), error = op.Error, ms = Math.Round(ms), tris = op.Result?.TriangleCount ?? 0, clean = ok ? Clean(op.Result) : "", op.RoundingClean, tooNear = near.bad, tooNearM = near.w, tooFar = far.bad, tooFarM = far.w });
    }

    static void CoverCanaries()
    {
        var u = UBlade(0); var hulls = u.Parts.Select(p => { var h = new ConvexHull3(p); h.Compute(); return h.Result; }).ToList();
        var all = ColumnOracle.Outside(new[] { u.Mesh }, NoHull, hulls, NoHull, u.Mesh.GetBounds(), 400, 1, 1e-6); var less = ColumnOracle.Outside(new[] { u.Mesh }, NoHull, hulls.Skip(1).ToList(), NoHull, u.Mesh.GetBounds(), 400, 1, 1e-6);
        Expect("cover", all.bad == 0 && less.bad > 0, new { all.worst, missingPartSeen = less.bad });
        // a box of 10 x 6 x 4: offsets by 1, and the same results held against 1.1 (must be seen as too near)
        var box = BoxMesh(BoxPts(0, 0, 0, 10, 6, 4));
        foreach (var (mode, vol) in new[] { (MeshMiteredOffset.OffsetModes.Outward, 12.0 * 8 * 6), (MeshMiteredOffset.OffsetModes.Inward, 8.0 * 4 * 2) }) {
            var op = new MeshMiteredOffset { Mesh = box, Mode = mode, Distance = 1 }; bool ok = op.Compute(); int Near(double r) => !ok ? -1 : mode == MeshMiteredOffset.OffsetModes.Outward ? ColumnOracle.Outside(new[] { box }, SumHulls(box, Clearance("box", r).pts), new[] { op.Result }, NoHull, op.Result.GetBounds(), 300, 2, 1e-6).bad
                : ColumnOracle.Outside(new[] { op.Result }, NoHull, NoMesh, SumHulls(box, Clearance("box", r).pts), box.GetBounds(), 300, 2, 1e-6, common: true).bad;
            Expect("offset-box-" + mode, ok && Math.Abs(Vol(op.Result) / vol - 1) < 1e-9 && Near(1 - 1e-9) == 0 && Near(1.1) > 0, new { status = op.Status.ToString(), vol = ok ? Vol(op.Result) : 0, near = Near(1 - 1e-9), planted = Near(1.1) });
        }
    }
}
