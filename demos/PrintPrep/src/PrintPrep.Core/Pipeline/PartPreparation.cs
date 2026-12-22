using System.Globalization;
using g3;
using PrintPrep.Core.Checks;

namespace PrintPrep.Core.Pipeline;

/// <summary>
/// One file in, one printable part out: repaired, at a size in mm, standing on the bed. If the walls are too thin they are thickened at that size;
/// what the repair cannot keep, such as open surfaces, gets a closed skin. Only without a requested size, and only if that is not enough, the part is scaled up. Every result passed <see cref="PrintableCheck"/>.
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
        DMesh3? repaired = repair.Applied && repair.NotCleanReason == "" ? repair.Mesh : null;

        double extent = (repaired ?? input).GetBounds().MaxDim, size = sizeMm != 0 ? sizeMm : PrintableCheck.ReadSizeMm(extent);
        DMesh3 file = SizeCorrection.Scaled(input, size / extent);
        string problem = "The model could not be repaired: " + (repair.ResultReason != "" ? repair.ResultReason : repair.NotCleanReason);
        DMesh3? part = null;
        PrintableCheck.Result? asIs = null;
        if (repaired != null)
        {
            part = SizeCorrection.Scaled(repaired, size / extent);
            asIs = PrintableCheck.Judge(file, part);
            if (asIs.Printable) return Done(part, size, "Printable without a correction.");
            problem = Explain(asIs.Reason);
            if (ThinWallCorrection.Try(file, part, asIs) is { Part: { } thick } t) return Done(thick, size, Thickened(t.By));
        }
        if (asIs is not { Reason: "too_thin" })
        {
            // the repair lost something, so its extent is not the model's
            part = null;
            extent = input.GetBounds().MaxDim;
            size = sizeMm != 0 ? sizeMm : PrintableCheck.ReadSizeMm(extent);
            file = SizeCorrection.Scaled(input, size / extent);
        }
        if (WrapCorrection.Try(file, asIs?.ThinWallMm ?? double.NaN).Part is { } skin) return Done(skin, size, Wrapped);

        // at a larger size
        SizeCorrection.Result? larger = part == null ? null : SizeCorrection.Try(file, part, asIs!);
        if (sizeMm != 0)
            return new Result(false, null, size, problem + (larger is { Printable: true } ? $" It is printable at {Text(larger.NeededSizeMm)} mm." : ""));
        string scaledUp = $"Scaled up from {Text(size)} mm";
        if (larger is { Printable: true })
            return Done(SizeCorrection.Scaled(part!, larger.NeededSizeMm / size), larger.NeededSizeMm, $"{scaledUp}, because the walls are too thin at that size.");
        if (part != null && size < SizeCorrection.MaxSizeMm)
        {
            double scale = SizeCorrection.MaxSizeMm / size;
            DMesh3 file200 = SizeCorrection.Scaled(file, scale), part200 = SizeCorrection.Scaled(part, scale);
            if (ThinWallCorrection.Try(file200, part200, PrintableCheck.Judge(file200, part200)) is { Part: { } both } b)
                return Done(both, SizeCorrection.MaxSizeMm, $"{scaledUp}. {Thickened(b.By)}");
        }
        if (size < WrapCorrection.SmallMm && WrapCorrection.Try(SizeCorrection.Scaled(file, WrapCorrection.SmallMm / size)).Part is { } large)
            return Done(large, WrapCorrection.SmallMm, $"{scaledUp}. {Wrapped}");
        return new Result(false, null, size, problem);
    }

    private static string Wrapped => $"The model got a closed skin {Text(WrapCorrection.DistanceMm)} mm outside its surface, because it has open surfaces, thin walls or parts that the repair cannot keep.";

    // centred over the origin, lowest point at z = 0
    private static Result Done(DMesh3 part, double size, string message)
    {
        AxisAlignedBox3d b = part.GetBounds();
        var placed = new DMesh3(part);
        MeshTransforms.Translate(placed, new Vector3d(-b.Center.x, -b.Center.y, -b.Min.z));
        return new Result(true, placed, size, message);
    }

    private static string Thickened(string by) => by == "faces"
        ? $"Walls thinner than {Text(PrintableCheck.MinWallMm)} mm were thickened."
        : $"The whole part was grown by up to {Text(0.5 * PrintableCheck.MinWallMm)} mm, because its walls are thinner than {Text(PrintableCheck.MinWallMm)} mm.";

    private static string Explain(string reason) => reason switch
    {
        "too_thin" => $"The walls are too thin: more than {Text(100 * PrintableCheck.MaxThinArea)} % of the surface has less than {Text(PrintableCheck.MinWallMm)} mm behind it.",
        "shape_lost" or "detail_lost" => "The repair lost a part of the surface.",
        "large_cap" or "shape_added" => "The repair had to add a large surface that is not in the file.",
        _ => $"The part did not pass the check ({reason})."
    };

    private static string Text(double v) => v.ToString("0.##", CultureInfo.InvariantCulture);
}
