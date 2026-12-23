using System.Globalization;
using g3;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;

namespace PrintPrep.Core.Pipeline;

/// <summary>
/// One file in, one printable part out: repaired, at a size in mm, standing on the bed. If the walls are too thin they are thickened at that size;
/// what the repair cannot keep, such as open surfaces, gets a closed skin. Only without a requested size, and only if that is not enough, the part is scaled up. Every result passed <see cref="PrintableCheck"/>.
/// </summary>
public static class PartPreparation
{
    /// <summary>Part: null unless Printable. SizeMm: its largest extent, or the size it was tried at. Message: one sentence for the user, what was done or what is wrong.</summary>
    public sealed record Result(bool Printable, DMesh3? Part, double SizeMm, string Message)
    {
        /// <summary>Where the model of the file is in the part: at Scale * p + Moved. Only with a Part.</summary>
        public double Scale { get; init; } = 1;
        public Vector3d Moved { get; init; }
    }

    /// <summary>sizeMm: the largest extent of the written part, 5 to 300; 0 takes the size of the file (read as mm, or 100 mm if that is an unlikely size).</summary>
    public static Result Prepare(DMesh3 input, double sizeMm = 0)
    {
        if (sizeMm != 0 && !(sizeMm >= PrintableCheck.MinSizeMm && sizeMm <= PrintableCheck.MaxSizeMm))
            throw new ArgumentOutOfRangeException(nameof(sizeMm), $"The size has to be {PrintableCheck.MinSizeMm} to {PrintableCheck.MaxSizeMm} mm.");
        if (PrintableCheck.LeftOut(input) is { Length: > 0 } none)
            return new Result(false, null, 0, $"The file is {none}, so there is no solid to print.");
        RepairResult repair = RepairPipeline.Repair(input);
        DMesh3? repaired = repair.Applied ? repair.Mesh : null;   // (Judge checks that it is clean)

        // from here on every mesh is in mm, and every check is told so: near 5 and 300 mm the size could otherwise be read as another one
        double extent = (repaired ?? input).GetBounds().MaxDim, size = sizeMm != 0 ? sizeMm : PrintableCheck.ReadSizeMm(extent);
        DMesh3 file = SizeCorrection.Scaled(input, size / extent);
        string problem = "The model could not be repaired: " + repair.ResultReason;
        DMesh3? part = null;
        PrintableCheck.Result? asIs = null;
        double inputExtent = input.GetBounds().MaxDim;
        Result At(DMesh3 model, DMesh3 made, string message) => Done(made, message) with { Scale = Extent(model) / inputExtent };
        if (repaired != null)
        {
            part = SizeCorrection.Clean(SizeCorrection.Scaled(repaired, size / extent));
            asIs = Judge(file, part);
            if (asIs.Printable) return At(file, part, "Printable without a correction.");
            problem = Explain(asIs.Reason);
            if (Thicken(file, part, asIs) is { Part: { } thick } t)
            {
                if (sizeMm == 0 || Extent(thick) <= sizeMm + SizeSlackMm) return At(file, thick, Thickened(t.By));
                // the part grew beyond the size: once more from a part that is smaller by as much
                double less = (2 * sizeMm - Extent(thick)) / sizeMm;
                DMesh3 smallerFile = SizeCorrection.Scaled(file, less), smaller = SizeCorrection.Clean(SizeCorrection.Scaled(part, less));
                if (Thicken(smallerFile, smaller, Judge(smallerFile, smaller)) is { Part: { } fits } f && Extent(fits) <= sizeMm + SizeSlackMm)
                    return At(smallerFile, fits, Thickened(f.By));
            }
        }
        if (asIs is not { Reason: "too_thin" })
        {
            // the repair lost something, so its extent is not the model's
            part = null;
            extent = input.GetBounds().MaxDim;
            size = sizeMm != 0 ? sizeMm : PrintableCheck.ReadSizeMm(extent);
            file = SizeCorrection.Scaled(input, size / extent);
        }
        // the skin counts as part of a size that was asked for
        DMesh3 inside = sizeMm == 0 ? file : SizeCorrection.Scaled(file, (sizeMm - 2 * WrapCorrection.DistanceMm) / Extent(file));
        // (a closer skin, for walls that need less, would miss the size)
        if (Wrap(inside, sizeMm == 0 ? asIs?.ThinWallMm ?? double.NaN : double.NaN) is { Part: { } skin } w && (sizeMm == 0 || Extent(skin) <= sizeMm + SizeSlackMm)) return At(inside, skin, Wrapped(w));

        // at a larger size
        SizeCorrection.Result? larger = part == null ? null : SizeCorrection.Try(file, part, asIs!);
        if (sizeMm != 0)
            return new Result(false, null, size, problem + (larger is { Printable: true } ? $" It is printable at {Text(larger.NeededSizeMm)} mm." : ""));
        string ScaledUp(double to) => $"Scaled up {Text(to / size)} times, from {Text(size)} to {Text(to)} mm";
        if (larger is { Part: { } big })
            return At(SizeCorrection.Scaled(file, Extent(big) / Extent(part!)), big, $"{ScaledUp(larger.NeededSizeMm)}, because the walls are too thin at that size.");
        // the smallest one first: the grown part has triangles in proportion to its area
        foreach (double tried in part == null ? [] : ThickenedSizesMm(size))
        {
            double scale = tried / size;
            DMesh3 largerFile = SizeCorrection.Scaled(file, scale), largerPart = SizeCorrection.Clean(SizeCorrection.Scaled(part, scale));
            // (the last size is taken as it is: nothing larger is left)
            if (Thicken(largerFile, largerPart, Judge(largerFile, largerPart)) is { Part: { } both } b && (tried >= SizeCorrection.MaxSizeMm || SameTopology(largerPart, both)))
                return At(largerFile, both, $"{ScaledUp(tried)}. {Thickened(b.By)}");
        }
        if (size < WrapCorrection.SmallMm && Wrap(SizeCorrection.Scaled(file, WrapCorrection.SmallMm / size)) is { Part: { } large } l)
            return At(SizeCorrection.Scaled(file, WrapCorrection.SmallMm / size), large, $"{ScaledUp(WrapCorrection.SmallMm)}. {Wrapped(l)}");
        return new Result(false, null, size, problem);
    }

    /// <summary>A corrected part may be larger than the size that was asked for by this much.</summary>
    public const double SizeSlackMm = 0.02;

    /// <summary>The larger sizes at which a part is thickened, one after the other, if that fails at its own size.</summary>
    internal static IEnumerable<double> ThickenedSizesMm(double size) => new[] { 50, 100, SizeCorrection.MaxSizeMm }.Where(mm => mm > size);

    // The same number of parts and of openings. Thickening closes gaps below about 0.4 mm, and the check does not see that; at a larger size they stay open.
    private static bool SameTopology(DMesh3 a, DMesh3 b)
    {
        static (int, int) Of(DMesh3 m)
        {
            var parts = new MeshConnectedComponents(m);
            parts.FindConnectedT();
            return (parts.Count, m.VertexCount - m.EdgeCount + m.TriangleCount);
        }
        return Of(a) == Of(b);
    }

    private static double Extent(DMesh3 mesh) => mesh.GetBounds().MaxDim;
    private static PrintableCheck.Result Judge(DMesh3 file, DMesh3 part) => PrintableCheck.Judge(file, part, mmPerUnit: 1);
    private static ThinWallCorrection.Result? Thicken(DMesh3 file, DMesh3 part, PrintableCheck.Result asIs) => ThinWallCorrection.Try(file, part, asIs, mmPerUnit: 1);
    private static WrapCorrection.Result Wrap(DMesh3 file, double thinWallMm = double.NaN) => WrapCorrection.Try(file, thinWallMm, mmPerUnit: 1);

    private static string Wrapped(WrapCorrection.Result w) => $"The model got a closed skin {Text(WrapCorrection.DistanceMm)} mm outside its surface, because it has open surfaces, thin walls or parts that the repair cannot keep."
        + (w.Reason == "" ? "" : " What was hidden inside is gone: hollow spaces and inner surfaces are filled.");

    // centred over the origin, lowest point at z = 0. repair: SizeCorrection.Clean, or a stand-in for the tests
    internal static Result Done(DMesh3 part, string message, Func<DMesh3, DMesh3>? repair = null)
    {
        AxisAlignedBox3d b = part.GetBounds();
        var placed = new DMesh3(part);
        MeshTransforms.Translate(placed, new Vector3d(-b.Center.x, -b.Center.y, -b.Min.z));
        DMesh3 clean = (repair ?? SizeCorrection.Clean)(placed);
        if (!MeshCleanlinessOracle.Check(clean).Clean || clean != placed && !Judge(placed, clean).Printable)   // (against what was judged before it was moved)
            return new Result(false, null, b.MaxDim, "The part is printable, but not any more after it was moved onto the bed.");
        return new Result(true, clean, b.MaxDim, message) { Moved = new Vector3d(-b.Center.x, -b.Center.y, -b.Min.z) };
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
