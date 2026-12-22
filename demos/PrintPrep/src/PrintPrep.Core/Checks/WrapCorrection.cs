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
    /// there within the shape limits (NaN counts as no), which is known also where the verdict's own measure takes inner surfaces of the input for outer ones.</summary>
    public sealed record Result(DMesh3? Part, string Reason, bool VisibleKept);

    /// <summary>
    /// The wrapped input, judged against the input with the unchanged limits. thinWallMm: the thickness of the repaired part's thin walls, where known:
    /// a wrap closer to the input then does as well and rounds less.
    /// </summary>
    public static Result Try(DMesh3 input, double thinWallMm = double.NaN, double budgetSeconds = BudgetSeconds, double mmPerUnit = 0)
    {
        var sw = Stopwatch.StartNew();
        double extent = input.GetBounds().MaxDim, unit = mmPerUnit > 0 ? 1 / mmPerUnit : extent / PrintableCheck.ReadSizeMm(extent);
        List<(double Distance, double Detail)> ways = [.. DetailMm.Select(d => (DistanceMm, d))];
        if (thinWallMm > 0 && thinWallMm < PrintableCheck.MinWallMm) ways.Add((DistanceMm - 0.5 * thinWallMm, DetailMm[^1]));
        string reason = "";
        bool visible = false;
        foreach ((double distance, double detail) in ways)
        {
            if (reason != "" && reason != "detail_lost") break;   // a finer wrap only follows more detail
            var wrap = new MeshAlphaWrap(input)
            {
                Alpha = detail * unit, Offset = distance * unit, MaxSteinerPoints = MaxPoints, CancelF = () => sw.Elapsed.TotalSeconds > budgetSeconds
            };
            if (!wrap.Compute() || wrap.Status != MeshAlphaWrap.WrapStatus.Success)
                return new Result(null, reason == "" ? "wrap:" + wrap.Status : reason, visible);
            PrintableCheck.Result r = PrintableCheck.Judge(input, wrap.Result, mmPerUnit: mmPerUnit);
            reason = r.Reason;
            visible = r.VisibleKept >= PrintableCheck.MinInputKept && r.VisibleKeptFine >= PrintableCheck.MinInputKeptFine;
            if (reason == "") return new Result(wrap.Result, "", visible);
        }
        return new Result(null, reason, visible);
    }
}
