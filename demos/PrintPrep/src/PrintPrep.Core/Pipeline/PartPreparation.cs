using System.Globalization;
using g3;
using PrintPrep.Core.Checks;

namespace PrintPrep.Core.Pipeline;

/// <summary>
/// One file in, one printable part out: repaired, at a size in mm, standing on the bed. If the walls are too thin they are thickened at that size;
/// only without a requested size, and only if thickening is not enough, the part is scaled up. Every result passed <see cref="PrintableCheck"/>.
/// </summary>
public static class PartPreparation
{
    /// <summary>Part: null unless Printable. Message: one sentence for the user, what was done or what is wrong.</summary>
    public sealed record Result(bool Printable, DMesh3? Part, double SizeMm, string Message);

    /// <summary>sizeMm: the largest extent of the part, 5 to 300; 0 takes the size of the file (read as mm, or 100 mm if that is an unlikely size).</summary>
    public static Result Prepare(DMesh3 input, double sizeMm = 0)
    {
        if (sizeMm != 0 && !(sizeMm >= PrintableCheck.MinSizeMm && sizeMm <= PrintableCheck.MaxSizeMm))
            throw new ArgumentOutOfRangeException(nameof(sizeMm), $"The size has to be {PrintableCheck.MinSizeMm} to {PrintableCheck.MaxSizeMm} mm.");
        if (PrintableCheck.LeftOut(input) is { Length: > 0 } none)
            return new Result(false, null, 0, $"The file is {none}, so there is no solid to print.");
        RepairResult repair = RepairPipeline.Repair(input);
        if (!repair.Applied || repair.Mesh == null || repair.NotCleanReason != "")
            return new Result(false, null, 0, "The model could not be repaired: " + (repair.ResultReason != "" ? repair.ResultReason : repair.NotCleanReason));

        double extent = repair.Mesh.GetBounds().MaxDim;
        double size = sizeMm != 0 ? sizeMm : extent >= PrintableCheck.MinSizeMm && extent <= PrintableCheck.MaxSizeMm ? extent : PrintableCheck.FallbackSizeMm;
        DMesh3 file = SizeCorrection.Scaled(input, size / extent), part = SizeCorrection.Scaled(repair.Mesh, size / extent);
        PrintableCheck.Result asIs = PrintableCheck.Judge(file, part);
        if (asIs.Printable) return Done(part, size, "Printable without a correction.");
        if (asIs.Reason != "too_thin") return new Result(false, null, size, Explain(asIs.Reason));

        if (Thickened(file, part) is { } thick)
            return Done(thick, size, $"Walls thinner than {Text(PrintableCheck.MinWallMm)} mm were thickened.");
        SizeCorrection.Result? larger = SizeCorrection.Try(file, part, asIs);
        if (sizeMm == 0 && larger is { Printable: true })
            return Done(SizeCorrection.Scaled(part, larger.NeededSizeMm / size), larger.NeededSizeMm,
                $"Scaled up from {Text(size)} mm, because the walls are too thin at that size.");
        if (sizeMm == 0 && size < SizeCorrection.MaxSizeMm)
        {
            double scale = SizeCorrection.MaxSizeMm / size;
            if (Thickened(SizeCorrection.Scaled(file, scale), SizeCorrection.Scaled(part, scale)) is { } both)
                return Done(both, SizeCorrection.MaxSizeMm, $"Scaled up from {Text(size)} mm, and walls thinner than {Text(PrintableCheck.MinWallMm)} mm were thickened.");
        }
        return new Result(false, null, size, Explain("too_thin") + (larger is { Printable: true } ? $" It is printable at {Text(larger.NeededSizeMm)} mm." : ""));
    }

    private static DMesh3? Thickened(DMesh3 file, DMesh3 part)
    {
        DMesh3? thick = ThinWallCorrection.Thicken(part, PrintableCheck.MinWallMm, () => false);
        return thick != null && PrintableCheck.Judge(file, thick).Printable ? thick : null;
    }

    // centred over the origin, lowest point at z = 0
    private static Result Done(DMesh3 part, double size, string message)
    {
        AxisAlignedBox3d b = part.GetBounds();
        var placed = new DMesh3(part);
        MeshTransforms.Translate(placed, new Vector3d(-b.Center.x, -b.Center.y, -b.Min.z));
        return new Result(true, placed, size, message);
    }

    private static string Explain(string reason) => reason switch
    {
        "too_thin" => $"The walls are too thin: more than {Text(100 * PrintableCheck.MaxThinArea)} % of the surface has less than {Text(PrintableCheck.MinWallMm)} mm behind it.",
        "shape_lost" or "detail_lost" => "The repair lost a part of the surface.",
        "large_cap" or "shape_added" => "The repair had to add a large surface that is not in the file.",
        _ => $"The part did not pass the check ({reason})."
    };

    private static string Text(double v) => v.ToString("0.##", CultureInfo.InvariantCulture);
}
