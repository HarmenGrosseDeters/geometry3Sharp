using System.Diagnostics;
using g3;
using gs;
using PrintPrep.Core.Oracles;

namespace PrintPrep.Core.Checks;

/// <summary>
/// Is the repaired model printable as a solid part? The definition registered on #3248 before the first run: clean, shape kept,
/// thick enough. The limits are not loosened to raise the rate.
/// </summary>
public static class PrintableCheck
{
    /// <summary>Input points within this fraction of the input's diagonal count as kept.</summary>
    public const double ShapeTolerance = 0.01;
    public const double MinInputKept = 0.999;
    /// <summary>Share of the input that has to be within one nozzle width (at most ShapeTolerance) of the result.</summary>
    public const double MinInputKeptFine = 0.99;
    public const double MinResultNearInput = 0.95;
    /// <summary>One nozzle width, in mm.</summary>
    public const double MinWallMm = 0.4;
    public const double MaxThinArea = 0.05;
    /// <summary>A thin place that lies farther than this from thick material, in mm, is a feature that gets lost, not a sharp edge.</summary>
    public const double MaxThinReachMm = 2.0;
    /// <summary>File units are read as mm if the largest extent lies in this range; otherwise the part is taken as scaled to FallbackSizeMm.</summary>
    public const double MinSizeMm = 5.0, MaxSizeMm = 300.0, FallbackSizeMm = 100.0;
    /// <summary>A file whose smallest extent is at most this fraction of its diagonal is flat: no solid, left out.</summary>
    public const double FlatExtent = 1e-6;
    /// <summary>Budget of the shape measurement; it is no part of the pipeline's own time.</summary>
    public const double MeasureBudgetSeconds = 120.0;

    private const int ThicknessSamples = 20000;

    public sealed record Result(
        bool Printable, string Reason, double InputKept, double InputKeptFine, double InputMaxDistance, double ResultNearInput, bool OpenInput,
        double ThinArea, double ThinArea100, double ThinArea200, double SizeMm, bool Rescaled, int Parts, int PartsOffBed, int Voids, double Seconds, double ThinReachMm, bool ThinFeature,
        double InputDiagonal, double ResultDiagonal, bool ShapeKeptAtResultSize, double VisibleKept, double VisibleKeptFine, double ThinWallMm);

    /// <summary>Why a file does not count ("empty", "flat"), or "" if it does.</summary>
    public static string LeftOut(DMesh3 input)
    {
        if (input.TriangleCount == 0) return "empty";
        AxisAlignedBox3d b = input.GetBounds();
        return Math.Min(b.Width, Math.Min(b.Height, b.Depth)) <= FlatExtent * b.DiagonalLength ? "flat" : "";
    }

    /// <summary>The printed size of a file of this extent: its own number in mm if that is likely, else FallbackSizeMm.</summary>
    public static double ReadSizeMm(double extent) => extent >= MinSizeMm && extent <= MaxSizeMm ? extent : FallbackSizeMm;

    /// <summary>mmPerUnit: the unit of both meshes where it is known; 0 reads it from the extent (ReadSizeMm).</summary>
    public static Result Judge(DMesh3 input, DMesh3 repaired, double budgetSeconds = MeasureBudgetSeconds, double mmPerUnit = 0)
    {
        var sw = Stopwatch.StartNew();
        bool open = !input.IsClosed();
        AxisAlignedBox3d b = repaired.GetBounds();
        double extent = Math.Max(b.Width, Math.Max(b.Height, b.Depth));
        bool rescaled = !(mmPerUnit > 0) && !(extent >= MinSizeMm && extent <= MaxSizeMm);
        double sizeMm = mmPerUnit > 0 ? extent * mmPerUnit : ReadSizeMm(extent);
        var shells = Pipeline.FixturePlacement.SignedComponents(repaired, b.DiagonalLength);
        // the bed is the lowest point of the file; a part that starts higher than a layer needs supports
        int offBed = shells.Count(c => c.volume > 0 && c.tris.Min(t => repaired.GetTriBounds(t).Min.z) > b.Min.z + 0.2 * extent / sizeMm);
        double kept = double.NaN, keptFine = double.NaN, maxDistance = double.NaN, near = double.NaN, thin = double.NaN, thin100 = double.NaN, thin200 = double.NaN, reachMm = double.NaN;
        double visibleKept = double.NaN, visibleKeptFine = double.NaN, thinWallMm = double.NaN;
        bool thinFeature = false, atResultSize = false;
        double inputDiagonal = input.GetBounds().DiagonalLength;
        Result Done(string reason) =>
            new(reason == "", reason, kept, keptFine, maxDistance, near, open, thin, thin100, thin200, sizeMm, rescaled,
                shells.Count(c => c.volume > 0), offBed, shells.Count(c => c.volume < 0), sw.Elapsed.TotalSeconds, reachMm, thinFeature,
                inputDiagonal, b.DiagonalLength, atResultSize, visibleKept, visibleKeptFine, thinWallMm);

        CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(repaired);
        if (!clean.Clean) return Done("not_clean");

        double nozzle = MinWallMm * extent / sizeMm;
        (double[] shares, double reach, double spacing, double thinWall) = Thickness(repaired, [nozzle, MinWallMm * extent / 100.0, MinWallMm * extent / 200.0]);
        (thin, thin100, thin200) = (shares[0], shares[1], shares[2]);
        reachMm = reach * sizeMm / extent;
        thinWallMm = thinWall * sizeMm / extent;
        thinFeature = reachMm > Math.Max(MaxThinReachMm, 3 * spacing * sizeMm / extent);

        // the outer surface needs a reference whose parts are oriented outward (as in benchmarks/RepairFidelityThingi)
        var reference = new DMesh3(input);
        new MeshRepairOrientation(reference).OrientComponents();
        double size = MeshFidelityMetrics.SizeOf(reference, out _), diag = inputDiagonal;
        // the second reading: debris far from the part, which the repair drops, makes the input's diagonal and with it the tolerance large
        double smaller = Math.Min(diag, b.DiagonalLength);
        var f = new MeshFidelityMetrics(reference, repaired)
        {
            RelativeThresholds = [ShapeTolerance * diag / size, Math.Min(ShapeTolerance * diag, nozzle) / size,
                ShapeTolerance * smaller / size, Math.Min(ShapeTolerance * smaller, nozzle) / size],
            SurfaceSamples = 20000, EdgeSamples = 1, VolumeSamples = 0, Curvature = false,
            CancelF = () => sw.Elapsed.TotalSeconds > budgetSeconds
        };
        if (!f.Compute()) return Done("shape_not_measured");
        (kept, keptFine, near) = (f.OuterRecall[0], f.OuterRecall[1], f.Precision[0]);
        atResultSize = f.OuterRecall[2] >= MinInputKept && f.OuterRecall[3] >= MinInputKeptFine && f.Precision[2] >= MinResultNearInput;
        maxDistance = f.OuterMaxDistanceReferenceToMesh * size / diag;

        // a cross-check in the row, no part of the verdict: where it fails, the two numbers are missing
        try
        {
            double[] seen = VisibleSurface.Kept(input, repaired, [ShapeTolerance * diag, Math.Min(ShapeTolerance * diag, nozzle)]);
            (visibleKept, visibleKeptFine) = (seen[0], seen[1]);
        }
        catch (Exception) { }

        // an input without any outer surface (every sheet doubled) has nothing that could be compared: not proven, so not printable
        return Done(!(kept >= MinInputKept) ? "shape_lost"
            : !(keptFine >= MinInputKeptFine) ? "detail_lost"
            : !(near >= MinResultNearInput) ? (open ? "large_cap" : "shape_added")
            : thin > MaxThinArea ? "too_thin" : "");
    }

    /// <summary>
    /// Shares: per limit, the share of the area with less than that much material straight behind it (area-stratified samples, one ray each).
    /// Reach: how far a sample that is thin for the first limit lies from the nearest thick one; a sharp edge gives about the length of its
    /// tip, a wire or a thin leg gives its length. Spacing: the mean distance of the samples, below which the reach says nothing.
    /// ThinWall: MaxThinArea of the area has less material than that behind it (nothing measured beyond the largest limit).
    /// </summary>
    public static (double[] Shares, double Reach, double Spacing, double ThinWall) Thickness(DMesh3 solid, double[] limits)
    {
        double limit = limits.Max(), least = limits.Min();
        var tree = new DMeshAABBTree3(solid, true);
        int[] tids = solid.TriangleIndices().ToArray();
        double total = tids.Sum(t => solid.GetTriArea(t));
        if (!(total > 0)) return (limits.Select(_ => 1.0).ToArray(), 0, 0, 0);
        var rnd = new Random(1);
        int used = 0, at = 0;
        var thin = new int[limits.Length];
        List<Vector3d> thinPoints = [], thickPoints = [];
        var measured = new List<double>();
        double sum = solid.GetTriArea(tids[0]);
        for (int i = 0; i < ThicknessSamples; i++)
        {
            double target = (i + rnd.NextDouble()) / ThicknessSamples * total;
            while (sum < target && at + 1 < tids.Length) sum += solid.GetTriArea(tids[++at]);
            double u = Math.Sqrt(rnd.NextDouble()), v = rnd.NextDouble();
            Vector3d n = solid.GetTriNormal(tids[at]);
            if (!(n.LengthSquared > 0.5)) continue;
            Vector3d p = (1 - u) * solid.GetTriVertex(tids[at], 0) + u * (1 - v) * solid.GetTriVertex(tids[at], 1) + u * v * solid.GetTriVertex(tids[at], 2);
            used++;
            double t = MaterialBehind(solid, tree, p, n, limit, least);
            measured.Add(t);
            for (int k = 0; k < limits.Length; k++)
                if (t < limits[k]) thin[k]++;
            (t < limits[0] ? thinPoints : thickPoints).Add(p);
        }
        measured.Sort();
        double reach = 0;
        foreach (Vector3d a in thinPoints)
        {
            double near = double.MaxValue;
            foreach (Vector3d b in thickPoints)
            {
                near = Math.Min(near, a.DistanceSquared(b));
                if (near <= reach) break;
            }
            if (near > reach) reach = near;
        }
        // (without any thick sample the whole part is thin)
        reach = thickPoints.Count == 0 ? solid.CachedBounds.DiagonalLength : Math.Sqrt(reach);
        return (thin.Select(c => used > 0 ? (double)c / used : 1.0).ToArray(), reach, Math.Sqrt(total / Math.Max(1, used)),
            used > 0 ? measured[(int)(MaxThinArea * used)] : 0);
    }

    /// <summary>The way from the surface point p with normal n to the other side of the solid, MaxValue if it is longer than limit; least is the smallest thickness of interest.</summary>
    public static double MaterialBehind(DMesh3 solid, DMeshAABBTree3 tree, Vector3d p, Vector3d n, double limit, double least)
    {
        // start inside by a small part of the smallest limit, so the ray does not meet its own triangle
        double inset = least * (1.0 / 1024);
        var ray = new Ray3d(p - inset * n, -n);
        int hit = tree.FindNearestHitTriangle(ray, limit);
        double t = hit == DMesh3.InvalidID ? double.MaxValue : MeshQueries.TriangleIntersection(solid, hit, ray).RayParameter + inset;
        // a wall thinner than the inset: the start is outside again, so the ray enters material next or meets nothing at all
        int next = hit != DMesh3.InvalidID ? hit : tree.FindNearestHitTriangle(ray);
        return next == DMesh3.InvalidID || solid.GetTriNormal(next).Dot(ray.Direction) < 0 ? 0 : t;
    }
}
