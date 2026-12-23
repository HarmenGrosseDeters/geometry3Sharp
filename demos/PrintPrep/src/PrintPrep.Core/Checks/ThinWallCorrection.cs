using System.Diagnostics;
using g3;
using gs;

namespace PrintPrep.Core.Checks;

/// <summary>
/// The second automatic correction (number C2 on #3248): thin walls are made MinWallMm thick by moving only the faces that have too little
/// material behind them, each side by half of what is missing. So no face moves by more than half a nozzle width, and flat faces stay flat.
/// The displacement by local thickness follows Cabiddu and Attene, "Epsilon-shapes" (Computers and Graphics 2017, arXiv 1704.08049, section 6);
/// here it is given per face and a vertex takes the point that fits its faces best, which keeps edges sharp.
/// </summary>
public static class ThinWallCorrection
{
    private const int Rounds = 4;
    public const double BudgetSeconds = 60.0, OffsetBudgetSeconds = 120.0;
    private const int MaxPairs = 100000;
    /// <summary>The walls are aimed a little above the limit: a face takes the mean of its samples.</summary>
    private const double Aim = 1.05;

    /// <summary>Part: null unless it is printable. Reason: what the last attempt failed on, or "" . By: "faces" (only the thin walls grew) or "offset" (the whole part did).</summary>
    public sealed record Result(DMesh3? Part, string Reason, string By)
    {
        /// <summary>Hollow spaces that were filled where the grown walls met, in the units of the part.</summary>
        public IReadOnlyList<FilledHollows.Space> Filled { get; init; } = [];
    }

    /// <summary>
    /// The part with walls that are thick enough, at the size it is given in, judged against the input as it is with the unchanged limits. Null unless
    /// the walls are the only thing that is wrong. Where the grown faces fold into each other (a mesh finer than the way they go), the whole part is
    /// offset instead, by what the 5 % thinnest walls miss.
    /// </summary>
    public static Result? Try(DMesh3 input, DMesh3 part, PrintableCheck.Result asIs, string[]? ways = null, double mmPerUnit = 0)
    {
        if (asIs.Reason != "too_thin") return null;
        double unit = part.GetBounds().MaxDim / asIs.SizeMm, wall = PrintableCheck.MinWallMm * unit;
        string reason = "not_resolved";
        foreach (string by in ways ?? ["faces", "offset"])
        {
            var sw = Stopwatch.StartNew();
            bool Late() => sw.Elapsed.TotalSeconds > (by == "faces" ? BudgetSeconds : OffsetBudgetSeconds);
            string why = "";
            List<FilledHollows.Space> filled = [];
            DMesh3? thick = by == "faces" ? Thicken(part, wall, Late, grown => ShapeIsGone(input, part, grown, mmPerUnit), filled) : Offset(part, 0.5 * (Aim * wall - asIs.ThinWallMm * unit), 0.5 * Aim * wall, Late, out why);
            if (thick == null)
            {
                if (why != "") reason = why;
                continue;
            }
            reason = PrintableCheck.Judge(input, thick, mmPerUnit: mmPerUnit).Reason;
            if (reason != "") continue;
            // what was closed on the way, by the union of the grown walls and by the offset too (part is clean, so each of its spaces is closed all around)
            // (what the union left of one of them is the same space; spaces of the part that lie close together are not)
            List<FilledHollows.Space> closed = FilledHollows.Find(part, thick);
            filled.RemoveAll(f => closed.Exists(s => s.Center.Distance(f.Center) < wall));
            filled.InsertRange(0, closed);
            return new Result(thick, "", by) { Filled = filled };
        }
        return new Result(null, reason, "");
    }

    // the cell is half the distance, so a small distance on a large part can need too large a grid: then the most that any wall can miss is taken
    private static DMesh3? Offset(DMesh3 part, double distance, double most, Func<bool> cancel, out string why)
    {
        var offset = new MeshOffset(part, distance) { RelativeCellSize = 0.5, CancelF = cancel };
        offset.Compute();
        if (offset.ResultStatus == MeshOffset.Status.GridTooLarge)
        {
            offset.Distance = most;
            offset.Compute();
        }
        why = offset.ResultStatus != MeshOffset.Status.Success ? "offset:" + offset.ResultStatus : Oracles.MeshCleanlinessOracle.Check(offset.Result).Clean ? "" : "offset:not_clean";
        return why == "" ? offset.Result : null;
    }

    /// <summary>
    /// Is less than 95 % of the input's surface kept, where 99.9 % is needed? The walls of a part of a few mm can miss more than the shape may change
    /// by (1 % of the diagonal). More rounds do not bring the surface back, and the surfaces that grew through each other get more each time.
    /// The check itself decides, but it takes seconds, so it is only asked where the centres of the part's faces say the same.
    /// </summary>
    internal static bool ShapeIsGone(DMesh3 input, DMesh3 part, DMesh3 grown, double mmPerUnit)
    {
        double far = PrintableCheck.ShapeTolerance * input.GetBounds().DiagonalLength, area = 0, kept = 0;
        var tree = new DMeshAABBTree3(grown, true);
        foreach (int t in part.TriangleIndices())
        {
            double a = part.GetTriArea(t);
            area += a;
            if (tree.FindNearestTriangle(part.GetTriCentroid(t), far) != DMesh3.InvalidID) kept += a;
        }
        return kept < 0.95 * area && PrintableCheck.Judge(input, grown, mmPerUnit: mmPerUnit).InputKept < 0.95;
    }

    /// <summary>
    /// A thickened copy of a clean solid, clean again, or null if nothing was thin or the grown walls could not be resolved. gone: asked before every
    /// further round; the thickening stops with null where it says that the shape is gone. filled: takes the hollow spaces that were filled.
    /// </summary>
    public static DMesh3? Thicken(DMesh3 solid, double wall, Func<bool> cancel, Func<DMesh3, bool>? gone = null, List<FilledHollows.Space>? filled = null)
    {
        DMesh3 mesh = new(solid);
        bool moved = false;
        for (int round = 0; round < Rounds && !cancel(); round++)
        {
            if (PrintableCheck.Thickness(mesh, [wall]).Shares[0] <= PrintableCheck.MaxThinArea) break;
            if (moved && gone != null && gone(mesh)) return null;
            DMesh3 grown = Grow(mesh, wall * Aim);
            if (!Oracles.MeshCleanlinessOracle.Check(grown).Clean)
            {
                if (United(grown, cancel, filled ?? []) is not { } united) return null;
                grown = united;
            }
            mesh = grown;
            moved = true;
        }
        return moved ? mesh : null;
    }

    // Walls that grew into each other: the surface of what they fill together (winding number above 0). The repair alone reads a grown hollow
    // part as nested solids; after the union it only clears what rounding left. Its fallbacks replace the surface, so their result is not taken.
    private static DMesh3? United(DMesh3 mesh, Func<bool> cancel, List<FilledHollows.Space> filled)
    {
        if (MeshRepairMetrics.SelfIntersectionsAtMost(mesh, MaxPairs) > MaxPairs) return null;
        using var stop = new CancellationTokenSource();
        using var watch = new Timer(_ => { if (cancel()) stop.Cancel(); }, null, 500, 500);
        var union = new ExactMeshBoolean(mesh, new DMesh3(), ExactMeshBoolean.Operations.Union) { Cancellation = stop.Token };
        if (!union.Compute() || union.Result.TriangleCount == 0) return null;
        if (Oracles.MeshCleanlinessOracle.Check(union.Result).Clean) return union.Result;
        return Cleaned(union.Result, cancel, filled);
    }

    internal static DMesh3? Cleaned(DMesh3 union, Func<bool> cancel, List<FilledHollows.Space> filled)
    {
        var repair = new MeshRobustRepair(new DMesh3(union))   // (it changes the mesh it gets)
        {
            AlphaWrapFallback = false, CancelF = cancel,
            RefuseFilledHollows = false   // walls that grew into each other leave small pockets
        };
        bool exact = repair.Apply() && repair.ResultPath is not (MeshRobustRepair.ResultPaths.Solidify or MeshRobustRepair.ResultPaths.AlphaWrap);
        if (!exact || !Oracles.MeshCleanlinessOracle.Check(repair.Mesh).Clean) return null;
        if (!FilledHollows.MayStay(union, repair, out List<FilledHollows.Space> found)) return null;
        filled.AddRange(found);
        return repair.Mesh;
    }

    private static DMesh3 Grow(DMesh3 mesh, double wall)
    {
        var tree = new DMeshAABBTree3(mesh, true);
        var missing = new double[mesh.MaxTriangleID];   // half of it is the way of the face
        gParallel.ForEach(mesh.TriangleIndices(), t => missing[t] = Missing(mesh, tree, t, wall));
        var grown = new DMesh3(mesh);
        foreach (int v in mesh.VertexIndices())
        {
            // least squares of n . x = missing / 2 over the faces, weighted by angle; the small diagonal keeps x short where the faces leave it free
            double xx = 1e-4, xy = 0, xz = 0, yy = 1e-4, yz = 0, zz = 1e-4, most = 0;
            Vector3d rhs = Vector3d.Zero;
            foreach (int t in mesh.VtxTrianglesItr(v))
            {
                Vector3d n = mesh.GetTriNormal(t);
                double way = 0.5 * missing[t], w = Angle(mesh, t, v);
                most = Math.Max(most, way);
                xx += w * n.x * n.x; xy += w * n.x * n.y; xz += w * n.x * n.z; yy += w * n.y * n.y; yz += w * n.y * n.z; zz += w * n.z * n.z;
                rhs += w * way * n;
            }
            if (most == 0) continue;
            Vector3d x = new Matrix3d(xx, xy, xz, xy, yy, yz, xz, yz, zz).Inverse() * rhs;
            if (x.Length > 2 * most) x *= 2 * most / x.Length;   // the tip of a needle
            grown.SetVertex(v, mesh.GetVertex(v) + x);
        }
        return grown;
    }

    private static double Angle(DMesh3 mesh, int t, int v)
    {
        Index3i tv = mesh.GetTriangle(t);
        int i = tv.a == v ? 0 : tv.b == v ? 1 : 2;
        Vector3d p = mesh.GetVertex(v);
        return Vector3d.AngleR((mesh.GetVertex(tv[(i + 1) % 3]) - p).Normalized, (mesh.GetVertex(tv[(i + 2) % 3]) - p).Normalized);
    }

    // the mean over four samples of the material that is missing behind the face
    private static double Missing(DMesh3 mesh, DMeshAABBTree3 tree, int t, double wall)
    {
        Vector3d n = mesh.GetTriNormal(t);
        if (!(n.LengthSquared > 0.5)) return 0;
        Vector3d a = mesh.GetTriVertex(t, 0), b = mesh.GetTriVertex(t, 1), c = mesh.GetTriVertex(t, 2), m = (a + b + c) / 3;
        double sum = 0;
        foreach (Vector3d p in new[] { m, 0.7 * a + 0.3 * m, 0.7 * b + 0.3 * m, 0.7 * c + 0.3 * m })
            sum += Math.Max(0, wall - PrintableCheck.MaterialBehind(mesh, tree, p, n, wall, wall));
        return sum / 4;
    }
}
