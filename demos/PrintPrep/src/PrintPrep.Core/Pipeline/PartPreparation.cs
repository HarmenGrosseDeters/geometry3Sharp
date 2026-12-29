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

    /// <summary>sizeMm: the largest extent of the written part, 5 to 300; 0 takes the size of the file (read as mm, or 100 mm if that is an unlikely size).
    /// openShells: a file whose surface is open, such as a scan without a bottom, may become a thin-walled shell; one that is closed but for a hole may not (<see cref="OpenShell"/>).</summary>
    public static Result Prepare(DMesh3 input, double sizeMm = 0, bool openShells = true)
    {
        if (sizeMm != 0 && !(sizeMm >= PrintableCheck.MinSizeMm && sizeMm <= PrintableCheck.MaxSizeMm))
            throw new ArgumentOutOfRangeException(nameof(sizeMm), $"The size has to be {PrintableCheck.MinSizeMm} to {PrintableCheck.MaxSizeMm} mm.");
        if (PrintableCheck.LeftOut(input) is { Length: > 0 } none)
            return new Result(false, null, 0, $"The file is {none}, so there is no solid to print.");
        RepairResult repair = RepairPipeline.RepairForPrint(input);
        DMesh3? repaired = repair.Applied ? repair.Mesh : null;   // (Judge checks that it is clean)

        // from here on every mesh is in mm, and every check is told so: near 5 and 300 mm the size could otherwise be read as another one
        double extent = (repaired ?? input).GetBounds().MaxDim, size = sizeMm != 0 ? sizeMm : PrintableCheck.ReadSizeMm(extent);
        DMesh3 file = SizeCorrection.Scaled(input, size / extent);
        string problem = "The model could not be repaired: " + repair.ResultReason;
        DMesh3? part = null;
        PrintableCheck.Result? asIs = null;
        double inputExtent = input.GetBounds().MaxDim;
        Result At(DMesh3 model, DMesh3 made, string message) => Done(made, message) with { Scale = Extent(model) / inputExtent };
// what the repair filled is in the file's units, what the thickening filled in those of the model
        Result Repaired(DMesh3 model, DMesh3 made, string message, IReadOnlyList<FilledHollows.Space>? thickened = null)
        {
            double mm = Extent(model) / inputExtent;
            var spaces = repair.Filled.Select(s => (s.Volume * mm * mm * mm, s.Center)).Concat((thickened ?? []).Select(s => (s.Volume, s.Center / mm))).ToList();
            return At(model, made, message + Filled(spaces, repair.HollowSpacesFilled - repair.Filled.Count) + (repair.NarrowSpaceFilled ? NarrowSpace : ""));
        }
        if (repaired != null)
        {
            part = SizeCorrection.Clean(SizeCorrection.Scaled(repaired, size / extent));
            asIs = Judge(file, part);
            if (asIs.Printable) return Repaired(file, part, "Printable without a correction.");
            if (FlatCap.IsAllThatIsWrong(file, part, asIs)) return Repaired(file, part, "One flat side, the bottom, was missing in the file. It was closed, so the part is solid.");
            if (WrapCorrection.OnlyHiddenIsGone(file, part, asIs, mmPerUnit: 1))
                return Repaired(file, part, "Printable without a correction. Surface that was hidden inside the model is gone, and small spaces behind it may be filled. Nothing that can be seen from outside is missing.");
            problem = Explain(asIs.Reason);
            if (Thicken(file, part, asIs) is { Part: { } thick } t)
            {
                if (sizeMm == 0 || Extent(thick) <= sizeMm + SizeSlackMm) return Repaired(file, thick, Thickened(t.By), t.Filled);
                // the part grew beyond the size: once more from a part that is smaller by as much
                double less = (2 * sizeMm - Extent(thick)) / sizeMm;
                DMesh3 smallerFile = SizeCorrection.Scaled(file, less), smaller = SizeCorrection.Clean(SizeCorrection.Scaled(part, less));
                if (Thicken(smallerFile, smaller, Judge(smallerFile, smaller)) is { Part: { } fits } f && Extent(fits) <= sizeMm + SizeSlackMm)
                    return Repaired(smallerFile, fits, Thickened(f.By), f.Filled);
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
        bool wentInside = false;
        // the skin counts as part of a size that was asked for
        DMesh3 inside = sizeMm == 0 ? file : SizeCorrection.Scaled(file, (sizeMm - 2 * WrapCorrection.DistanceMm) / Extent(file));
        // (a closer skin, for walls that need less, would miss the size)
        if (Wrap(inside, sizeMm == 0 ? asIs?.ThinWallMm ?? double.NaN : double.NaN) is { Part: { } skin } w && (sizeMm == 0 || Extent(skin) <= sizeMm + SizeSlackMm))
        {
            if (Hollow(inside, skin, openShells, out bool shell) is not { } hollow) return At(inside, skin, Wrapped(w) + (shell ? Shell : ""));
            problem = hollow;
            wentInside = true;   // (at a larger size the opening is wider still)
        }

        // at a larger size
        SizeCorrection.Result? larger = part == null ? null : SizeCorrection.Try(file, part, asIs!);
        if (sizeMm != 0)
            return new Result(false, null, size, problem + (larger is { Printable: true } ? $" It is printable at {Text(larger.NeededSizeMm)} mm." : ""));
        if (larger is { Part: { } big })
            return Repaired(SizeCorrection.Scaled(file, Extent(big) / Extent(part!)), big, $"{ScaledUp(size, larger.NeededSizeMm)}, because the walls are too thin at that size.");
        if (part != null && size < SizeCorrection.MaxSizeMm)
        {
            double scale = SizeCorrection.MaxSizeMm / size;
            DMesh3 file200 = SizeCorrection.Scaled(file, scale), part200 = SizeCorrection.Clean(SizeCorrection.Scaled(part, scale));
            if (Thicken(file200, part200, Judge(file200, part200)) is { Part: { } both } b)
                return Repaired(file200, both, $"{ScaledUp(size, SizeCorrection.MaxSizeMm)}. {Thickened(b.By)}", b.Filled);
        }
        if (size < WrapCorrection.SmallMm && !wentInside)
        {
            DMesh3 at100 = SizeCorrection.Scaled(file, WrapCorrection.SmallMm / size);
            if (Wrap(at100) is { Part: { } large } l)
            {
                if (Hollow(at100, large, openShells, out bool shell) is not { } hollow) return At(at100, large, $"{ScaledUp(size, WrapCorrection.SmallMm)}. {Wrapped(l)}{(shell ? Shell : "")}");
                problem = hollow;
            }
        }
        return new Result(false, null, size, problem);
    }

    /// <summary>A corrected part may be larger than the size that was asked for by this much.</summary>
    public const double SizeSlackMm = 0.02;

    /// <summary>Every hollow space that is solid in the part, the largest first: volumes in mm3, places in the file's own coordinates.</summary>
    internal static string Filled(List<(double Mm3, Vector3d At)> spaces, int gaps = 0)
    {
        string thin = gaps <= 0 ? "" : $" {gaps} gap{(gaps == 1 ? "" : "s")} inside, at most 1 / 100,000 of the part thick, {(gaps == 1 ? "is" : "are")} closed.";
        if (spaces.Count == 0) return thin;
        string each = string.Join(", ", spaces.OrderByDescending(s => s.Mm3).Take(MaxNamed).Select(s => string.Create(CultureInfo.InvariantCulture, $"{Small(s.Mm3)} mm3 at ({s.At.x:G5}, {s.At.y:G5}, {s.At.z:G5})")));
        string more = spaces.Count > MaxNamed ? $" and {spaces.Count - MaxNamed} smaller" : "";
        return string.Create(CultureInfo.InvariantCulture, $" {spaces.Count} hollow space{(spaces.Count == 1 ? " inside is" : "s inside are")} filled, {Small(spaces.Sum(s => s.Mm3))} mm3 in all: {each}{more} (places in the file).") + thin;
    }

    internal const string NarrowSpace = " A narrow gap or space of the file is closed, at least in part.";
    private const int MaxNamed = 10;
    private static string Small(double mm3) => mm3.ToString(mm3 >= 0.01 ? "0.##" : "G2", CultureInfo.InvariantCulture);
    private static string ScaledUp(double size, double to) => $"Scaled up {Text(to / size)} times, from {Text(size)} to {Text(to)} mm";
    private static double Extent(DMesh3 mesh) => mesh.GetBounds().MaxDim;
    private static PrintableCheck.Result Judge(DMesh3 file, DMesh3 part) => PrintableCheck.Judge(file, part, mmPerUnit: 1);
    private static ThinWallCorrection.Result? Thicken(DMesh3 file, DMesh3 part, PrintableCheck.Result asIs) => ThinWallCorrection.Try(file, part, asIs, mmPerUnit: 1);
    private static WrapCorrection.Result Wrap(DMesh3 file, double thinWallMm = double.NaN) => WrapCorrection.Try(file, thinWallMm, mmPerUnit: 1);

    // The skin goes in through a missing side and lines the inside, which no check of the surface sees. null: the solid is in it, or (shell) the file is open there
    private static string? Hollow(DMesh3 file, DMesh3 skin, bool openShells, out bool shell)
    {
        LostVolume.Result lost = LostVolume.Measure(file, skin, verdictOnly: true);
        shell = openShells && lost.Verdict != "kept" && OpenShell.Measure(file, skin).Verdict == "kept";
        return shell ? null
            : lost.TooMuch ? $"The part would be hollow instead of solid: {Text(Math.Round(100 * lost.OfSolid))} % of the volume inside the surface would be empty, because a part of the surface is missing in the file. Close it and try again."
            : lost.Unclear ? "It is not clear whether the model is meant as solid: its surface has a large opening, and the part would be a thin shell. Close the opening, or give the walls a thickness, and try again."
            : null;
    }

    internal const string Shell = " The surface of the file is open, so its open parts are thin-walled shells and not solid. Bodies that are closed but for a hole are solid.";

    internal static string Wrapped(WrapCorrection.Result w) => $"The model got a closed skin {Text(WrapCorrection.DistanceMm)} mm outside its surface, because it has open surfaces, thin walls or parts that the repair cannot keep. An open surface becomes a wall {Text(2 * WrapCorrection.DistanceMm)} mm thick."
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
