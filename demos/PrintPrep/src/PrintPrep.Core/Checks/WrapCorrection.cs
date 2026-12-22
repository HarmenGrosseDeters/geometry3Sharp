using System.Diagnostics;
using g3;
using gs;

namespace PrintPrep.Core.Checks;

/// <summary>
/// The third automatic correction (number C3 on #3248): a closed skin around the input as it was read, half a wall outside it (MeshAlphaWrap).
/// A sheet becomes a wall that can be printed, and what the repair lost is there again. It needs no closed or oriented input.
/// </summary>
public static class WrapCorrection
{
    /// <summary>For each size that is tried.</summary>
    public const double BudgetSeconds = 60.0;
    /// <summary>Half a wall and a little more: a sheet becomes 0.42 mm thick.</summary>
    public const double DistanceMm = 0.525 * PrintableCheck.MinWallMm;
    /// <summary>The size of the triangles, coarse first; the finer one follows narrow grooves.</summary>
    private static readonly double[] DetailMm = [0.25, 0.12];
    /// <summary>The distance is too much for the shape of a smaller part, which is tried at this size too.</summary>
    public const double SmallMm = 100.0;
    private const int MaxPoints = 3000000;

    /// <summary>Part: null unless it is printable. Reason: what the last attempt failed on, or "". VisibleKept: whether what is visible of the input is all
    /// there within the shape limits and every other limit holds (NaN counts as no), Strict: also in the strict reading of VisibleSurface, which is known also where the verdict's own measure takes inner surfaces of the input for outer ones.</summary>
    public sealed record Result(DMesh3? Part, string Reason, bool VisibleKept, bool VisibleKeptStrict);

    /// <summary>
    /// The wrapped input, judged against the input with the unchanged limits. thinWallMm: the thickness of the repaired part's thin walls, where known:
    /// a wrap closer to the input then does as well and rounds less.
    /// </summary>
    public static Result Try(DMesh3 input, double thinWallMm = double.NaN, double budgetSeconds = BudgetSeconds)
    {
        var sw = Stopwatch.StartNew();
        double extent = input.GetBounds().MaxDim, unit = extent / PrintableCheck.ReadSizeMm(extent);
        List<(double Distance, double Detail)> ways = [.. DetailMm.Select(d => (DistanceMm, d))];
        if (thinWallMm > 0 && thinWallMm < PrintableCheck.MinWallMm) ways.Add((DistanceMm - 0.5 * thinWallMm, DetailMm[^1]));
        string reason = "";
        bool visible = false, strict = false, detail = false;
        foreach ((double distance, double size) in ways)
        {
            if (reason != "" && reason != "detail_lost" && !detail) break;   // a finer wrap only follows more detail
            var wrap = new MeshAlphaWrap(input)
            {
                Alpha = size * unit, Offset = distance * unit, MaxSteinerPoints = MaxPoints, CancelF = () => sw.Elapsed.TotalSeconds > budgetSeconds
            };
            if (!wrap.Compute() || wrap.Status != MeshAlphaWrap.WrapStatus.Success)
                return new Result(null, reason == "" ? "wrap:" + wrap.Status : reason, visible, strict);
            PrintableCheck.Result r = PrintableCheck.Judge(input, wrap.Result);
            reason = r.Reason;
            visible = r.VisibleKept >= PrintableCheck.MinInputKept && r.VisibleKeptFine >= PrintableCheck.MinInputKeptFine
                && r.ResultNearInput >= PrintableCheck.MinResultNearInput && r.ThinArea <= PrintableCheck.MaxThinArea;
            strict = visible && Strict(input, wrap.Result, r.InputDiagonal, unit);
            detail = !visible && r.VisibleKept >= PrintableCheck.MinInputKept && r.VisibleKeptFine < PrintableCheck.MinInputKeptFine;
            if (reason == "") return new Result(wrap.Result, "", visible, strict);
        }
        return new Result(null, reason, visible, strict);
    }

    private static bool Strict(DMesh3 input, DMesh3 skin, double diagonal, double unit)
    {
        double tolerance = PrintableCheck.ShapeTolerance * diagonal;
        double[] kept = VisibleSurface.Kept(input, skin, [tolerance, Math.Min(tolerance, PrintableCheck.MinWallMm * unit)], strict: true);
        return kept[0] >= PrintableCheck.MinInputKept && kept[1] >= PrintableCheck.MinInputKeptFine;
    }
}
