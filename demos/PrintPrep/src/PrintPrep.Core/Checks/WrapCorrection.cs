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
    /// <summary>Detail of the first, coarser skin.</summary>
    public const double CoarseDetailMm = 0.25;
    /// <summary>The size of the triangles, coarse first; the finer one follows narrow grooves.</summary>
    private static readonly double[] DetailMm = [CoarseDetailMm, 0.12];
    /// <summary>The distance is too much for the shape of a smaller part, which is tried at this size too.</summary>
    public const double SmallMm = 100.0;
    private const int MaxPoints = 3000000;

    /// <summary>
    /// Part: a skin that passes the verdict or, where none does, one that lacks only surface hidden inside (VisibleKeptStrict); else null.
    /// Reason: what the last skin failed on in the verdict, or "". VisibleKept: a skin kept all that is visible of the input and passed every other limit.
    /// VisibleKeptStrict: also in the strict reading of VisibleSurface (where the verdict passes: true, not looked at).
    /// Hidden surface does not count for a print (decision on #3248). It is a rule of this check only: a repair or a boolean has to keep it.
    /// </summary>
    public sealed record Result(DMesh3? Part, string Reason, bool VisibleKept, bool VisibleKeptStrict);

    /// <summary>
    /// The wrapped input, judged against the input with the unchanged limits. thinWallMm: the thickness of the repaired part's thin walls, where known:
    /// a wrap closer to the input then does as well and rounds less.
    /// </summary>
    public static Result Try(DMesh3 input, double thinWallMm = double.NaN, double budgetSeconds = BudgetSeconds, double mmPerUnit = 0) =>
        Try(input, thinWallMm, budgetSeconds, mmPerUnit, skin => PrintableCheck.Judge(input, skin, mmPerUnit: Unit(input, mmPerUnit)), (skin, tolerances) => VisibleSurface.Kept(input, skin, tolerances, strict: true));

    // the unit is the file's: near 5 and 300 mm the skin alone, which is larger, could be read as another size
    internal static double Unit(DMesh3 input, double mmPerUnit)
    {
        double extent = input.GetBounds().MaxDim;
        return mmPerUnit > 0 ? mmPerUnit : PrintableCheck.ReadSizeMm(extent) / extent;
    }

    /// <summary>With the two measures given: judge(skin), and seen(skin, tolerances) for the strict reading.</summary>
    internal static Result Try(DMesh3 input, double thinWallMm, double budgetSeconds, double mmPerUnit, Func<DMesh3, PrintableCheck.Result> judge, Func<DMesh3, double[], double[]> seen)
    {
        var sw = Stopwatch.StartNew();
        double extent = input.GetBounds().MaxDim, unit = mmPerUnit > 0 ? 1 / mmPerUnit : extent / PrintableCheck.ReadSizeMm(extent);
        List<(double Distance, double Detail)> ways = [.. DetailMm.Select(d => (DistanceMm, d))];
        if (thinWallMm > 0 && thinWallMm < PrintableCheck.MinWallMm) ways.Add((DistanceMm - 0.5 * thinWallMm, DetailMm[^1]));
        string reason = "";
        DMesh3? skin = null, whole = null;   // the last one, and the last one with all that is visible
        double diagonal = 0;
        foreach ((double distance, double size) in ways)
        {
            var wrap = new MeshAlphaWrap(input)
            {
                Alpha = size * unit, Offset = distance * unit, MaxSteinerPoints = MaxPoints, CancelF = () => sw.Elapsed.TotalSeconds > budgetSeconds
            };
            if (!wrap.Compute() || wrap.Status != MeshAlphaWrap.WrapStatus.Success)
            {
                if (reason == "") reason = "wrap:" + wrap.Status;
                break;
            }
            PrintableCheck.Result r = judge(wrap.Result);
            (reason, skin, diagonal) = (r.Reason, wrap.Result, r.InputDiagonal);
            if (KeepsTheVisible(r)) whole = skin;
            if (reason == "" || !FinerMayHelp(r)) break;
        }
        // (after the last skin: the strict reading takes up to a minute, which is not the skins' time)
        if (reason == "") return new Result(skin, "", whole != null, true);
        bool strict = false;
        try { strict = whole != null && Strict(whole, diagonal, unit, seen); }
        catch (Exception) { }
        return new Result(strict ? whole : null, reason, whole != null, strict);
    }

    /// <summary>A result that is refused for lost surface, but lost only what is hidden inside (strict reading), and keeps every other limit.</summary>
    public static bool OnlyHiddenIsLost(DMesh3 input, DMesh3 result, PrintableCheck.Result r, double mmPerUnit) =>
        KeepsTheVisible(r) && Strict(result, r.InputDiagonal, 1 / mmPerUnit, (skin, tolerances) => VisibleSurface.Kept(input, skin, tolerances, strict: true));

    /// <summary>The same for a repaired part, which also has to be as solid as the file, and no more than that (the inside of a chamber behind a bent opening cannot be seen, but it is open): such a part prints as it is (decision on #3248: hidden surface does not count for a print).</summary>
    public static bool OnlyHiddenIsGone(DMesh3 input, DMesh3 repaired, PrintableCheck.Result r, double mmPerUnit) =>
        r.Reason is "shape_lost" or "detail_lost" && OnlyHiddenIsLost(input, repaired, r, mmPerUnit) && LostVolume.Measure(input, repaired, verdictOnly: true).Verdict == "kept"
        && !FilledHollows.TooMuch(input, repaired, outward: true);

    /// <summary>What is visible of the input is there within the shape limits, and every limit but the shape limits themselves holds.</summary>
    public static bool KeepsTheVisible(PrintableCheck.Result r) =>
        Enough(r.VisibleKept, r.VisibleKeptFine) && r.ResultNearInput >= PrintableCheck.MinResultNearInput && r.ThinArea <= PrintableCheck.MaxThinArea;

    private static bool Enough(double kept, double keptFine) => kept >= PrintableCheck.MinInputKept && keptFine >= PrintableCheck.MinInputKeptFine;

    /// <summary>Only fine detail is missing, by the verdict's measure or of what is visible. A coarse loss stays with a finer skin.</summary>
    public static bool FinerMayHelp(PrintableCheck.Result r) =>
        r.Reason == "detail_lost" || (r.VisibleKept >= PrintableCheck.MinInputKept && r.VisibleKeptFine < PrintableCheck.MinInputKeptFine);

    private static bool Strict(DMesh3 skin, double diagonal, double unit, Func<DMesh3, double[], double[]> seen)
    {
        double tolerance = PrintableCheck.ShapeTolerance * diagonal;
        double[] kept = seen(skin, [tolerance, Math.Min(tolerance, PrintableCheck.MinWallMm * unit)]);
        return Enough(kept[0], kept[1]);
    }
}
