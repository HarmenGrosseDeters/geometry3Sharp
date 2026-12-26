using System.Diagnostics;
using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using g3;
using PrintPrep.Core.Oracles;

namespace PrintSplit.Core;

public sealed record PackAndExportResult(
    bool Ok,
    string Message,
    string? FailingLibraryCall,
    IReadOnlyList<SplitPiece> Pieces,
    IReadOnlyList<PlateSummary> Plates,
    IReadOnlyList<string> Warnings,
    double ElapsedMs);

/// <summary>
/// Step 6: lay pieces flat (avoiding pins facing down), pack onto build plates with MaxRects 2D bin packing,
/// export 3MF or STL files via StandardMeshWriter, and write a JSON + Markdown report.
/// </summary>
public static class PlatePacker
{
    private readonly record struct Rect2(double X, double Y, double W, double H);

    private sealed class PlateBin
    {
        public int Index { get; }
        public double UsableW { get; }
        public double UsableH { get; }
        public double Margin { get; }
        public List<Rect2> FreeRects { get; } = new();
        public List<int> PieceIds { get; } = new();
        public double UsedArea { get; set; }

        public PlateBin(int index, double usableW, double usableH, double margin)
        {
            Index = index;
            UsableW = usableW;
            UsableH = usableH;
            Margin = margin;
            FreeRects.Add(new Rect2(margin, margin, usableW, usableH));
        }

        public bool TryPlace(double w, double h, out double x, out double y, out bool rotated90)
        {
            // Reserve half-margin on all sides via padded dimensions (or spacing right/top).
            double padW = w + Margin;
            double padH = h + Margin;

            double bestShort = double.PositiveInfinity;
            double bestLong = double.PositiveInfinity;
            Rect2 bestRect = default;
            bool bestRot = false;
            bool found = false;

            foreach (Rect2 free in FreeRects)
            {
                if (w <= free.W + 1e-7 && h <= free.H + 1e-7)
                {
                    double remW = free.W - w;
                    double remH = free.H - h;
                    double s = Math.Min(remW, remH);
                    double l = Math.Max(remW, remH);
                    if (s < bestShort - 1e-9 || (Math.Abs(s - bestShort) <= 1e-9 && l < bestLong))
                    {
                        bestShort = s;
                        bestLong = l;
                        bestRect = new Rect2(free.X, free.Y, Math.Min(padW, free.W), Math.Min(padH, free.H));
                        bestRot = false;
                        found = true;
                    }
                }

                if (h <= free.W + 1e-7 && w <= free.H + 1e-7)
                {
                    double remW = free.W - h;
                    double remH = free.H - w;
                    double s = Math.Min(remW, remH);
                    double l = Math.Max(remW, remH);
                    if (s < bestShort - 1e-9 || (Math.Abs(s - bestShort) <= 1e-9 && l < bestLong))
                    {
                        bestShort = s;
                        bestLong = l;
                        bestRect = new Rect2(free.X, free.Y, Math.Min(padH, free.W), Math.Min(padW, free.H));
                        bestRot = true;
                        found = true;
                    }
                }
            }

            if (!found)
            {
                x = y = 0;
                rotated90 = false;
                return false;
            }

            x = bestRect.X;
            y = bestRect.Y;
            rotated90 = bestRot;
            double placedW = bestRot ? h : w;
            double placedH = bestRot ? w : h;

            // Block out placed footprint plus right/top Margin clearance against subsequent placements.
            var blocked = new Rect2(x, y, placedW + Margin, placedH + Margin);
            SplitFreeRects(blocked);
            PruneFreeRects();

            UsedArea += placedW * placedH;
            return true;
        }

        private void SplitFreeRects(Rect2 used)
        {
            var next = new List<Rect2>(FreeRects.Count + 4);
            foreach (Rect2 f in FreeRects)
            {
                if (!Overlaps(f, used))
                {
                    next.Add(f);
                    continue;
                }

                // Left slice
                if (used.X > f.X + 1e-7)
                    next.Add(new Rect2(f.X, f.Y, used.X - f.X, f.H));
                // Right slice
                double usedRight = used.X + used.W;
                double fRight = f.X + f.W;
                if (usedRight < fRight - 1e-7)
                    next.Add(new Rect2(usedRight, f.Y, fRight - usedRight, f.H));
                // Bottom slice
                if (used.Y > f.Y + 1e-7)
                    next.Add(new Rect2(f.X, f.Y, f.W, used.Y - f.Y));
                // Top slice
                double usedTop = used.Y + used.H;
                double fTop = f.Y + f.H;
                if (usedTop < fTop - 1e-7)
                    next.Add(new Rect2(f.X, usedTop, f.W, fTop - usedTop));
            }
            FreeRects.Clear();
            FreeRects.AddRange(next);
        }

        private void PruneFreeRects()
        {
            for (int i = 0; i < FreeRects.Count; i++)
            {
                for (int j = i + 1; j < FreeRects.Count; j++)
                {
                    if (Contains(FreeRects[i], FreeRects[j]))
                    {
                        FreeRects.RemoveAt(j);
                        j--;
                    }
                    else if (Contains(FreeRects[j], FreeRects[i]))
                    {
                        FreeRects.RemoveAt(i);
                        i--;
                        break;
                    }
                }
            }
        }

        private static bool Overlaps(Rect2 a, Rect2 b) =>
            a.X < b.X + b.W - 1e-7 && a.X + a.W > b.X + 1e-7 &&
            a.Y < b.Y + b.H - 1e-7 && a.Y + a.H > b.Y + 1e-7;

        private static bool Contains(Rect2 outer, Rect2 inner) =>
            inner.X >= outer.X - 1e-7 && inner.Y >= outer.Y - 1e-7 &&
            inner.X + inner.W <= outer.X + outer.W + 1e-7 &&
            inner.Y + inner.H <= outer.Y + outer.H + 1e-7;
    }

    private sealed class OrientedPieceTemp
    {
        public int PieceId;
        public DMesh3 PinlessWorld = null!;
        public DMesh3 FinalWorld = null!;
        public DMesh3 RotatedMesh = null!;
        public FlatOrientation Orientation = null!;
        public double FootprintW;
        public double FootprintD;
        public double Height;
    }

    public static PackAndExportResult PackAndExport(
        IReadOnlyList<DMesh3> pinlessPieces,
        IReadOnlyList<DMesh3> finalPieces,
        IReadOnlyList<IReadOnlyList<Vector3d>> pieceCutNormals,
        IReadOnlyList<PinPlacement> pins,
        SplitOptions options,
        string? outputDirectory = null)
    {
        var sw = Stopwatch.StartNew();
        var warnings = new List<string>();
        Vector3d usableBuild = CutPlanner.UsableBuildVolume(options);

        // 1. Lay every piece flat onto a stable face (avoiding protruding pins pointing down).
        var oriented = new List<OrientedPieceTemp>(finalPieces.Count);
        for (int i = 0; i < finalPieces.Count; i++)
        {
            var pinOutNormals = pins
                .Where(p => p.PinPieceId == i)
                .Select(p => p.Axis)
                .ToList();

            var cutNormals = pieceCutNormals[i];
            var preferredDown = cutNormals
                .Where(cn => !pinOutNormals.Any(pn => cn.Normalized.Dot(pn.Normalized) > 0.9))
                .ToList();

            FlatOrientation flat = PieceOrientation.ChooseFlatOrientation(
                finalPieces[i], usableBuild, preferredDown, pinOutNormals);

            if (!flat.FitsBuildVolume)
            {
                sw.Stop();
                return new PackAndExportResult(false,
                    $"Piece {i} (laid-flat size {flat.Size.x:F2} x {flat.Size.y:F2} x {flat.Size.z:F2} mm) exceeds usable build volume ({usableBuild.x:F2} x {usableBuild.y:F2} x {usableBuild.z:F2} mm).",
                    "PlatePacker", [], [], warnings, sw.Elapsed.TotalMilliseconds);
            }

            if (flat.HasPinFacingDown)
                warnings.Add($"Piece {i} had to be oriented with a pin facing down to fit the build volume.");

            var rotMesh = new DMesh3(finalPieces[i], bCompact: true);
            MeshTransforms.Rotate(rotMesh, Vector3d.Zero, flat.Rotation);
            AxisAlignedBox3d rb = rotMesh.GetBounds();

            double surface = MeshMeasurements.VolumeArea(rotMesh, rotMesh.TriangleIndices(), rotMesh.GetVertex).y;
            if (flat.BedContactArea < 0.01 * surface)
                warnings.Add(string.Create(CultureInfo.InvariantCulture,
                    $"Piece {i} rests on only {flat.BedContactArea:F0} mm^2; print it with supports or turn it by hand."));

            oriented.Add(new OrientedPieceTemp
            {
                PieceId = i,
                PinlessWorld = pinlessPieces[i],
                FinalWorld = finalPieces[i],
                RotatedMesh = rotMesh,
                Orientation = flat,
                FootprintW = rb.Width,
                FootprintD = rb.Height,
                Height = rb.Depth
            });
        }

        // 2. Pack pieces onto build plates (largest footprint first, deterministic tie-break by PieceId).
        var packOrder = oriented
            .OrderByDescending(o => o.FootprintW * o.FootprintD)
            .ThenBy(o => o.PieceId)
            .ToList();

        var bins = new List<PlateBin>();
        var splitPiecesById = new SplitPiece[finalPieces.Count];

        foreach (OrientedPieceTemp item in packOrder)
        {
            PlateBin? targetBin = null;
            double slotX = 0, slotY = 0;
            bool rot90 = false;

            foreach (PlateBin bin in bins)
            {
                if (bin.TryPlace(item.FootprintW, item.FootprintD, out slotX, out slotY, out rot90))
                {
                    targetBin = bin;
                    break;
                }
            }

            if (targetBin == null)
            {
                targetBin = new PlateBin(bins.Count, usableBuild.x, usableBuild.y, options.PlateMargin);
                bins.Add(targetBin);
                if (!targetBin.TryPlace(item.FootprintW, item.FootprintD, out slotX, out slotY, out rot90))
                {
                    sw.Stop();
                    return new PackAndExportResult(false,
                        $"Piece {item.PieceId} ({item.FootprintW:F2} x {item.FootprintD:F2} mm) failed to fit an empty build plate ({usableBuild.x:F2} x {usableBuild.y:F2} mm).",
                        "PlatePacker", [], [], warnings, sw.Elapsed.TotalMilliseconds);
                }
            }

            targetBin.PieceIds.Add(item.PieceId);

            Quaterniond finalRot = item.Orientation.Rotation;
            DMesh3 plateMesh = new DMesh3(item.FinalWorld, bCompact: true);
            if (rot90)
                finalRot = new Quaterniond(Vector3d.AxisZ, 90.0) * finalRot;

            MeshTransforms.Rotate(plateMesh, Vector3d.Zero, finalRot);
            AxisAlignedBox3d rb = plateMesh.GetBounds();
            Vector3d translation = new(slotX - rb.Min.x, slotY - rb.Min.y, -rb.Min.z);
            MeshTransforms.Translate(plateMesh, translation);

            AxisAlignedBox3d pb = plateMesh.GetBounds();

            // Verify cleanliness after rotation + translation (coordinate rounding check).
            CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(plateMesh, checkSelfIntersections: true);
            if (!clean.Clean)
            {
                warnings.Add($"Piece {item.PieceId} developed a rounding defect after plate transform ({clean.Reason}); repairing cleanly.");
                var rep = new gs.MeshRobustRepair(new DMesh3(plateMesh, bCompact: true))
                {
                    CheckSelfIntersections = true,
                    WrapInput = gs.MeshRobustRepair.InputWraps.None
                };
                if (!rep.Apply() || rep.Mesh == null || !MeshCleanlinessOracle.Check(rep.Mesh).Clean)
                {
                    sw.Stop();
                    return new PackAndExportResult(false,
                        $"Piece {item.PieceId} failed cleanliness check after laying flat on plate: {clean.Reason}.",
                        "MeshTransforms.Rotate", [], [], warnings, sw.Elapsed.TotalMilliseconds);
                }
                plateMesh = new DMesh3(rep.Mesh, bCompact: true);
                pb = plateMesh.GetBounds();
            }

            WallSummary walls = ModelLoader.MeasureWalls(plateMesh, options.MinWall);
            double vol = ExactVolumeOracle.ComputeSignedVolume(plateMesh).ToDouble();

            var placement = new PlatePiecePlacement(
                PieceId: item.PieceId,
                PlateIndex: targetBin.Index,
                RotationToFlat: finalRot,
                TranslationToPlate: translation,
                LaidFlatSize: new Vector3d(pb.Width, pb.Height, pb.Depth),
                PlateBounds: pb,
                BedContactArea: item.Orientation.BedContactArea,
                OverhangFraction: item.Orientation.OverhangFraction,
                ThinAreaFraction: walls.ThinAreaFraction,
                MinWallMm: walls.ThinWallMm,
                Triangles: plateMesh.TriangleCount,
                Volume: vol);

            splitPiecesById[item.PieceId] = new SplitPiece(
                item.PieceId, item.PinlessWorld, item.FinalWorld, plateMesh, placement);
        }

        // 3. Export plates if outputDirectory is specified.
        var plateSummaries = new List<PlateSummary>(bins.Count);
        double totalPlateArea = options.BuildVolume.x * options.BuildVolume.y;

        if (!string.IsNullOrWhiteSpace(outputDirectory))
        {
            Directory.CreateDirectory(outputDirectory);
            // Only now, with new plates ready to write: a run that fails leaves the earlier files alone.
            RemoveEarlierPlates(outputDirectory);
        }

        foreach (PlateBin bin in bins)
        {
            bin.PieceIds.Sort();
            string? outFile = null;

            if (!string.IsNullOrWhiteSpace(outputDirectory))
            {
                if (options.Format == OutputFormat.ThreeMF)
                {
                    outFile = Path.Combine(outputDirectory, $"plate_{bin.Index + 1:D2}.3mf");
                    var writeMeshes = new List<WriteMesh>(bin.PieceIds.Count);
                    foreach (int pid in bin.PieceIds)
                    {
                        var wm = new WriteMesh(splitPiecesById[pid].PlateMesh) { Name = $"piece_{pid:D2}" };
                        writeMeshes.Add(wm);
                    }
                    WriteOptions wopts = WriteOptions.Defaults;
                    wopts.bCombineMeshes = false;
                    IOWriteResult wr = StandardMeshWriter.WriteFile(outFile, writeMeshes, wopts);
                    if (wr.code != IOCode.Ok)
                    {
                        sw.Stop();
                        return new PackAndExportResult(false,
                            $"Failed to write 3MF plate {bin.Index + 1}: {wr.code} {wr.message}",
                            "StandardMeshWriter.WriteFile", splitPiecesById, plateSummaries, warnings, sw.Elapsed.TotalMilliseconds);
                    }
                }
                else
                {
                    // STL: write one file per piece on the plate (plate_01_piece_00.stl, ...)
                    WriteOptions wopts = WriteOptions.Defaults;
                    wopts.bWriteBinary = options.BinaryStl;
                    var files = new List<string>(bin.PieceIds.Count);
                    foreach (int pid in bin.PieceIds)
                    {
                        string stlPath = Path.Combine(outputDirectory, $"plate_{bin.Index + 1:D2}_piece_{pid:D2}.stl");
                        IOWriteResult wr = StandardMeshWriter.WriteMesh(stlPath, splitPiecesById[pid].PlateMesh, wopts);
                        if (wr.code != IOCode.Ok)
                        {
                            sw.Stop();
                            return new PackAndExportResult(false,
                                $"Failed to write STL piece {pid}: {wr.code} {wr.message}",
                                "StandardMeshWriter.WriteMesh", splitPiecesById, plateSummaries, warnings, sw.Elapsed.TotalMilliseconds);
                        }
                        files.Add(Path.GetFileName(stlPath));
                    }
                    outFile = string.Join(", ", files);
                }
            }

            double util = totalPlateArea > 0 ? bin.UsedArea / totalPlateArea : 0;
            plateSummaries.Add(new PlateSummary(bin.Index, bin.PieceIds.ToArray(), util, outFile));
        }

        sw.Stop();
        return new PackAndExportResult(true,
            $"Packed {finalPieces.Count} piece(s) onto {plateSummaries.Count} plate(s).",
            null, splitPiecesById, plateSummaries, warnings, sw.Elapsed.TotalMilliseconds);
    }

    /// <summary>
    /// Removes the plate files of an earlier run from a folder that holds a PrintSplit report, so that the folder never
    /// holds parts of two runs. Other files stay.
    /// </summary>
    public static bool IsPlateFileName(string name) =>
        System.Text.RegularExpressions.Regex.IsMatch(name, @"^plate_\d{2,}(\.3mf|_piece_\d{2,}\.stl)$",
            System.Text.RegularExpressions.RegexOptions.IgnoreCase);

    public static bool HasPlates(string outputDirectory) =>
        Directory.Exists(outputDirectory) && Directory.GetFiles(outputDirectory, "plate_*").Any(p => IsPlateFileName(Path.GetFileName(p)));

    /// <summary>
    /// Whether the input is a plate file of the output folder, by name and content, so that a linked folder or another
    /// spelling of the path does not hide it.
    /// </summary>
    public static bool IsAmongPlates(string inputPath, string outputDirectory)
    {
        if (!File.Exists(inputPath))
            return false;
        string target = File.ResolveLinkTarget(inputPath, returnFinalTarget: true)?.FullName ?? inputPath;
        // Under the name given or the name a link leads to.
        return new[] { Path.GetFileName(inputPath), Path.GetFileName(target) }.Any(name =>
        {
            string other = Path.Combine(outputDirectory, name);
            if (!IsPlateFileName(name) || !File.Exists(other))
                return false;
            other = File.ResolveLinkTarget(other, returnFinalTarget: true)?.FullName ?? other;
            // (a link that leads nowhere holds nothing to lose)
            return File.Exists(other) && new FileInfo(other).Length == new FileInfo(target).Length
                && File.ReadAllBytes(other).AsSpan().SequenceEqual(File.ReadAllBytes(target));
        });
    }

    public static void RemoveEarlierPlates(string outputDirectory)
    {
        string report = Path.Combine(outputDirectory, "report.json");
        if (!File.Exists(report) || !File.ReadAllText(report).Contains("\"PlateCount\""))
            return;
        foreach (string path in Directory.GetFiles(outputDirectory, "plate_*"))
        {
            if (IsPlateFileName(Path.GetFileName(path)))
                File.Delete(path);
        }
    }

    public static void WriteReports(SplitResult result, SplitOptions options, string outputDirectory, string? inputLabel = null)
    {
        Directory.CreateDirectory(outputDirectory);
        string jsonPath = Path.Combine(outputDirectory, "report.json");
        string mdPath = Path.Combine(outputDirectory, "report.md");

        var dto = new
        {
            Input = inputLabel ?? "(in-memory)",
            Status = result.Status.ToString(),
            result.Message,
            result.FailingLibraryCall,
            BuildVolumeMm = new[] { options.BuildVolume.x, options.BuildVolume.y, options.BuildVolume.z },
            options.Clearance,
            options.PinRadius,
            options.PinLength,
            options.MinWall,
            options.PinWallMargin,
            options.AddPins,
            Format = options.Format.ToString(),
            result.AppliedScale,
            result.InputSizeMm,
            result.SizeWasAssumed,
            RepairedTriangles = result.RepairedMesh?.TriangleCount ?? 0,
            RepairedVolumeMm3 = result.RepairedMesh != null ? ExactVolumeOracle.ComputeSignedVolume(result.RepairedMesh).ToDouble() : 0.0,
            RepairedWalls = result.RepairedWallSummary,
            CutFrame = new[] { result.Frame.X, result.Frame.Y, result.Frame.Z }.Select(a => new[] { a.x, a.y, a.z }),
            LeftOutSpecks = result.LeftOutSpecks.Count,
            CutCount = result.Cuts.Count,
            PieceCount = result.Pieces.Count,
            PinCount = result.Pins.Count,
            PlateCount = result.Plates.Count,
            Warnings = result.Warnings,
            Cuts = result.Cuts.Select(c => new
            {
                c.CutId,
                Origin = new[] { c.PlaneOrigin.x, c.PlaneOrigin.y, c.PlaneOrigin.z },
                Normal = new[] { c.PlaneNormal.x, c.PlaneNormal.y, c.PlaneNormal.z },
                c.UsedExactBoolean,
                c.CutFacesMatch,
                c.CutAreaEstimate,
                c.ElapsedMs,
                c.KeptPieceIds,
                c.RemovedPieceIds
            }),
            Pins = result.Pins.Select(p => new
            {
                p.PinId,
                p.CutId,
                p.PinPieceId,
                p.HolePieceId,
                Center = new[] { p.Center.x, p.Center.y, p.Center.z },
                Axis = new[] { p.Axis.x, p.Axis.y, p.Axis.z },
                p.PinApothem,
                p.PinLength,
                p.HoleApothem,
                p.HoleDepth,
                p.Clearance,
                p.MinWallAroundHole,
                p.MinWallAroundPinEmbed
            }),
            Sweeps = result.Sweeps.Select(s => new
            {
                s.Label,
                s.CutId,
                Status = s.Status.ToString(),
                s.EarliestTimeOfImpact,
                s.CandidatePairs,
                s.ElapsedMs
            }),
            Pieces = result.Pieces.Select(p => new
            {
                p.PieceId,
                p.Placement.PlateIndex,
                SizeMm = new[] { p.Placement.LaidFlatSize.x, p.Placement.LaidFlatSize.y, p.Placement.LaidFlatSize.z },
                p.Placement.BedContactArea,
                p.Placement.OverhangFraction,
                p.Placement.ThinAreaFraction,
                p.Placement.MinWallMm,
                p.Placement.Triangles,
                p.Placement.Volume
            }),
            Plates = result.Plates.Select(pl => new
            {
                pl.PlateIndex,
                pl.PieceIds,
                pl.AreaUtilization,
                OutputFile = pl.OutputFile != null ? Path.GetFileName(pl.OutputFile) : null
            }),
            result.StageMs,
            result.TotalMs
        };

        var jsonOpts = new JsonSerializerOptions
        {
            WriteIndented = true,
            NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals
        };
        File.WriteAllText(jsonPath, JsonSerializer.Serialize(dto, jsonOpts));

        var sb = new StringBuilder();
        var ci = CultureInfo.InvariantCulture;
        sb.AppendLine("# PrintSplit Report");
        sb.AppendLine();
        sb.AppendLine($"- **Input:** `{inputLabel ?? "(in-memory)"}`");
        sb.AppendLine($"- **Status:** `{result.Status}` — {result.Message}");
        if (!string.IsNullOrEmpty(result.FailingLibraryCall))
            sb.AppendLine($"- **Failing library call:** `{result.FailingLibraryCall}`");
        sb.AppendLine(string.Create(ci, $"- **Build volume:** {options.BuildVolume.x:F1} × {options.BuildVolume.y:F1} × {options.BuildVolume.z:F1} mm (margin {options.PlateMargin:F1} mm)"));
        sb.AppendLine(string.Create(ci, $"- **Pins:** {(options.AddPins ? $"enabled (clearance {options.Clearance:F2} mm, target r={options.PinRadius:F2} mm, L={options.PinLength:F2} mm)" : "disabled")}"));
        sb.AppendLine(string.Create(ci, $"- **Summary:** {result.Cuts.Count} cut(s), {result.Pieces.Count} piece(s), {result.Pins.Count} pin(s), {result.Plates.Count} plate(s), {result.TotalMs:F1} ms total"));
        sb.AppendLine();

        if (result.Pieces.Count > 0)
        {
            sb.AppendLine("## Pieces");
            sb.AppendLine();
            sb.AppendLine("| Piece | Plate | Size (mm) | Triangles | Volume (mm³) | Bed contact (mm²) | Overhang | Thin area (< min wall) |");
            sb.AppendLine("|---:|---:|---|---:|---:|---:|---:|---:|");
            foreach (SplitPiece sp in result.Pieces)
            {
                PlatePiecePlacement pl = sp.Placement;
                sb.AppendLine(string.Create(ci,
                    $"| {sp.PieceId} | {pl.PlateIndex + 1} | {pl.LaidFlatSize.x:F1} × {pl.LaidFlatSize.y:F1} × {pl.LaidFlatSize.z:F1} | {pl.Triangles} | {pl.Volume:F1} | {pl.BedContactArea:F1} | {pl.OverhangFraction:P1} | {pl.ThinAreaFraction:P1} |"));
            }
            sb.AppendLine();
        }

        if (result.Pins.Count > 0)
        {
            sb.AppendLine("## Pins & Holes");
            sb.AppendLine();
            sb.AppendLine("| Pin | Cut | Pin piece -> Hole piece | Pin r / L (mm) | Hole r / depth (mm) | Min wall hole / embed (mm) |");
            sb.AppendLine("|---:|---:|---|---|---|---|");
            foreach (PinPlacement pin in result.Pins)
            {
                sb.AppendLine(string.Create(ci,
                    $"| {pin.PinId} | {pin.CutId} | {pin.PinPieceId} -> {pin.HolePieceId} | {pin.PinApothem:F2} / {pin.PinLength:F2} | {pin.HoleApothem:F2} / {pin.HoleDepth:F2} | {pin.MinWallAroundHole:F2} / {pin.MinWallAroundPinEmbed:F2} |"));
            }
            sb.AppendLine();
        }

        if (result.Sweeps.Count > 0)
        {
            sb.AppendLine("## Assembly Sweeps (`MeshSweepCollision`)");
            sb.AppendLine();
            sb.AppendLine("| Sweep | Status | Earliest TOI | Candidates | Time (ms) |");
            sb.AppendLine("|---|---|---:|---:|---:|");
            foreach (AssemblySweepRecord s in result.Sweeps)
            {
                sb.AppendLine(string.Create(ci, $"| `{s.Label}` | `{s.Status}` | {s.EarliestTimeOfImpact:G5} | {s.CandidatePairs} | {s.ElapsedMs:F1} |"));
            }
            sb.AppendLine();
        }

        if (result.Warnings.Count > 0)
        {
            sb.AppendLine("## Warnings");
            sb.AppendLine();
            foreach (string w in result.Warnings)
                sb.AppendLine($"- {w}");
            sb.AppendLine();
        }

        File.WriteAllText(mdPath, sb.ToString());
    }
}
