using System.Globalization;
using g3;
using gs;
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
    public static Result Prepare(DMesh3 input, double sizeMm = 0) => Prepare(input, sizeMm, mesh => RepairPipeline.Repair(mesh));

    // repairWith: a stand-in for the tests
    internal static Result Prepare(DMesh3 input, double sizeMm, Func<DMesh3, RepairResult> repairWith)
    {
        if (sizeMm != 0 && !(sizeMm >= PrintableCheck.MinSizeMm && sizeMm <= PrintableCheck.MaxSizeMm))
            throw new ArgumentOutOfRangeException(nameof(sizeMm), $"The size has to be {PrintableCheck.MinSizeMm} to {PrintableCheck.MaxSizeMm} mm.");
        if (PrintableCheck.LeftOut(input) is { Length: > 0 } none)
            return new Result(false, null, 0, $"The file is {none}, so there is no solid to print.");
        // a file that is mostly sheets: the repair hardly ever gives a printable part (it did for 0 of 88 such web models, #3248) and takes the most time, so the skin comes first.
        // Not at a larger size: the repair may keep the size
        bool sheets = !input.IsClosed() && !ClosedPiecesSpan(input) && SolidShare(input) < VisibleSurface.MinSolid;
        string? hollow = null;   // why a skin does not count that passed every other check
        if (sheets)
        {
            double ofFile = Extent(input);
            if (SkinAtSize(input, SizeCorrection.Scaled(input, (sizeMm != 0 ? sizeMm : PrintableCheck.ReadSizeMm(ofFile)) / ofFile), sizeMm, double.NaN, out hollow) is { Printable: true } first) return first;
        }
        RepairResult repair = repairWith(input);
        DMesh3? repaired = repair.Applied ? repair.Mesh : null;   // (Judge checks that it is clean)

        // from here on every mesh is in mm, and every check is told so: near 5 and 300 mm the size could otherwise be read as another one
        double extent = (repaired ?? input).GetBounds().MaxDim, size = sizeMm != 0 ? sizeMm : PrintableCheck.ReadSizeMm(extent);
        DMesh3 file = SizeCorrection.Scaled(input, size / extent);
        string problem = "The model could not be repaired: " + repair.ResultReason;
        DMesh3? part = null;
        PrintableCheck.Result? asIs = null;
        Result At(DMesh3 model, DMesh3 made, string message) => PartPreparation.At(input, model, made, message);
        if (repaired != null)
        {
            part = SizeCorrection.Clean(SizeCorrection.Scaled(repaired, size / extent));
            asIs = Judge(file, part);
            if (asIs.Printable) return At(file, part, "Printable without a correction.");
            if (FlatCap.IsAllThatIsWrong(file, part, asIs)) return At(file, part, "One flat side, the bottom, was missing in the file. It was closed, so the part is solid.");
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
        // (a closer skin, for walls that need less, would miss the size)
        double thinWall = sizeMm == 0 ? asIs?.ThinWallMm ?? double.NaN : double.NaN;
        bool closer = thinWall > 0 && thinWall < PrintableCheck.MinWallMm;
        // (sheets: the usual ones were tried before the repair)
        if (hollow == null && (!sheets || closer) && SkinAtSize(input, file, sizeMm, thinWall, out hollow, onlyCloser: sheets) is { } wrapped) return wrapped;

        // at a larger size
        SizeCorrection.Result? larger = part == null ? null : SizeCorrection.Try(file, part, asIs!);
        if (sizeMm != 0)
            return new Result(false, null, size, (hollow ?? problem) + (larger is { Printable: true } ? $" It is printable at {Text(larger.NeededSizeMm)} mm." : ""));
        if (larger is { Part: { } big })
            return At(SizeCorrection.Scaled(file, Extent(big) / Extent(part!)), big, $"{ScaledUp(size, larger.NeededSizeMm)}, because the walls are too thin at that size.");
        if (part != null && size < SizeCorrection.MaxSizeMm)
        {
            double scale = SizeCorrection.MaxSizeMm / size;
            DMesh3 file200 = SizeCorrection.Scaled(file, scale), part200 = SizeCorrection.Clean(SizeCorrection.Scaled(part, scale));
            if (Thicken(file200, part200, Judge(file200, part200)) is { Part: { } both } b)
                return At(file200, both, $"{ScaledUp(size, SizeCorrection.MaxSizeMm)}. {Thickened(b.By)}");
        }
        // (where a skin went inside, the opening is wider still at a larger size)
        if (hollow == null && LargerSkin(input, file, size, out hollow) is { } large) return large;
        return new Result(false, null, size, hollow ?? problem);
    }

    /// <summary>A corrected part may be larger than the size that was asked for by this much.</summary>
    public const double SizeSlackMm = 0.02;

    // model: the input at the size at which the part was made
    private static Result At(DMesh3 input, DMesh3 model, DMesh3 made, string message) => Done(made, message) with { Scale = Extent(model) / Extent(input) };

    // null: no skin, or one that left the solid empty (then hollow says so)
    private static Result? SkinAtSize(DMesh3 input, DMesh3 file, double sizeMm, double thinWallMm, out string? hollow, bool onlyCloser = false)
    {
        hollow = null;
        // the skin counts as part of a size that was asked for
        DMesh3 inside = sizeMm == 0 ? file : SizeCorrection.Scaled(file, (sizeMm - 2 * WrapCorrection.DistanceMm) / Extent(file));
        if (Wrap(inside, thinWallMm, onlyCloser) is not { Part: { } skin } w || sizeMm != 0 && Extent(skin) > sizeMm + SizeSlackMm) return null;
        hollow = Hollow(inside, skin);
        return hollow == null ? At(input, inside, skin, Wrapped(w)) : null;
    }

    private static Result? LargerSkin(DMesh3 input, DMesh3 file, double size, out string? hollow)
    {
        hollow = null;
        if (size >= WrapCorrection.SmallMm) return null;
        DMesh3 larger = SizeCorrection.Scaled(file, WrapCorrection.SmallMm / size);
        if (Wrap(larger) is not { Part: { } skin } w) return null;
        hollow = Hollow(larger, skin);
        return hollow == null ? At(input, larger, skin, $"{ScaledUp(size, WrapCorrection.SmallMm)}. {Wrapped(w)}") : null;
    }

    // Closed pieces that reach over the whole file are a solid, and loose surface around it (labels, panes) can hide it from SolidShare. The repair can keep it exactly.
    private static bool ClosedPiecesSpan(DMesh3 input)
    {
        var pieces = new MeshConnectedComponents(input);
        pieces.FindConnectedT();
        AxisAlignedBox3d closed = AxisAlignedBox3d.Empty, all = input.GetBounds();
        foreach (MeshConnectedComponents.Component piece in pieces)
        {
            if (piece.Indices.Any(t => input.GetTriNeighbourTris(t) is var n && (n.a < 0 || n.b < 0 || n.c < 0))) continue;
            foreach (int t in piece.Indices) closed.Contain(input.GetTriBounds(t));
        }
        return closed.Width >= SpanShare * all.Width && closed.Height >= SpanShare * all.Height && closed.Depth >= SpanShare * all.Depth;
    }
    private const double SpanShare = 0.9;

    // it only decides what is tried first, so a file it cannot be computed for goes the usual way
    private static double SolidShare(DMesh3 input)
    {
        try { return VisibleSurface.SolidShare(input, samples: 1000); }
        catch (Exception) { return 1; }
    }

    private static string ScaledUp(double size, double to) => $"Scaled up {Text(to / size)} times, from {Text(size)} to {Text(to)} mm";
    private static double Extent(DMesh3 mesh) => mesh.GetBounds().MaxDim;
    private static PrintableCheck.Result Judge(DMesh3 file, DMesh3 part) => PrintableCheck.Judge(file, part, mmPerUnit: 1);
    private static ThinWallCorrection.Result? Thicken(DMesh3 file, DMesh3 part, PrintableCheck.Result asIs) => ThinWallCorrection.Try(file, part, asIs, mmPerUnit: 1);
    private static WrapCorrection.Result Wrap(DMesh3 file, double thinWallMm = double.NaN, bool onlyCloser = false) => WrapCorrection.Try(file, thinWallMm, mmPerUnit: 1, onlyCloser: onlyCloser);

    // The skin goes in through a missing side and lines the inside, which no check of the surface sees. null: the solid is in it
    private static string? Hollow(DMesh3 file, DMesh3 skin)
    {
        LostVolume.Result lost = LostVolume.Measure(file, skin, verdictOnly: true);
        return lost.TooMuch ? $"The part would be hollow instead of solid: {Text(Math.Round(100 * lost.OfSolid))} % of the volume inside the surface would be empty, because a part of the surface is missing in the file. Close it and try again."
            : lost.Unclear ? "It is not clear whether the model is meant as solid: its surface has a large opening, and the part would be a thin shell. Close the opening, or give the walls a thickness, and try again."
            : null;
    }

    private static string Wrapped(WrapCorrection.Result w) => $"The model got a closed skin {Text(WrapCorrection.DistanceMm)} mm outside its surface, because it has open surfaces, thin walls or parts that the repair cannot keep. An open surface becomes a wall {Text(2 * WrapCorrection.DistanceMm)} mm thick."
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
