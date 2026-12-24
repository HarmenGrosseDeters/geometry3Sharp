using g3;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Pipeline;

namespace PrintPrep.Core.Checks;

/// <summary>
/// The first automatic correction (number C on #3248): a part whose walls are too thin is scaled up to the smallest size, in whole mm, at which
/// it is printable. Never down, and never beyond <see cref="MaxSizeMm"/>. The scaled part is judged anew with the unchanged limits, so the
/// shape has to be kept within 0.4 mm of the scaled input as well.
/// </summary>
public static class SizeCorrection
{
    /// <summary>Largest extent a part is scaled to: it fits the usual 220 mm bed.</summary>
    public const double MaxSizeMm = 200.0;

    /// <summary>NeededSizeMm: the largest extent at which the walls are thick enough, infinite if they have no thickness. Reason: "" if the scaled part is printable. Part: that part, in mm.</summary>
    public sealed record Result(bool Printable, string Reason, double NeededSizeMm, DMesh3? Part = null);

    /// <summary>Null unless the walls are the only thing that is wrong.</summary>
    public static Result? Try(DMesh3 input, DMesh3 repaired, PrintableCheck.Result asIs)
    {
        if (asIs.Reason != "too_thin") return null;
        // (a little more than needed: the scaled coordinates are rounded)
        double needed = asIs.ThinWallMm > 0 ? Math.Ceiling(asIs.SizeMm * PrintableCheck.MinWallMm / asIs.ThinWallMm * (1 + 1e-6)) : double.PositiveInfinity;
        if (needed > MaxSizeMm) return new Result(false, "too_thin", needed);
        double scale = needed / repaired.GetBounds().MaxDim;
        DMesh3 part = Clean(Scaled(repaired, scale));
        PrintableCheck.Result r = PrintableCheck.Judge(Scaled(input, scale), part, mmPerUnit: 1);
        return new Result(r.Printable, r.Reason, needed, r.Printable ? part : null);
    }

    /// <summary>
    /// The part after it was scaled or moved: its coordinates are rounded then, so surfaces that nearly touch can cross (8 of 281 models that were
    /// scaled, #3248). Such a part is repaired once more. The caller judges the result; the part itself if it is clean or the repair does not help.
    /// </summary>
    internal static DMesh3 Clean(DMesh3 part) =>
        !MeshCleanlinessOracle.Check(part).Clean && RepairPipeline.Repair(part) is { Applied: true, Mesh: { } again } ? again : part;

    internal static DMesh3 Scaled(DMesh3 mesh, double scale)
    {
        var scaled = new DMesh3(mesh);
        MeshTransforms.Scale(scaled, scale);
        return scaled;
    }
}
