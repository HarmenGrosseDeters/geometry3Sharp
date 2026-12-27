using System.Diagnostics;
using g3;
using gs;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Pipeline;

namespace PrintSplit.Core;

public sealed record LoadAndRepairResult(
    bool Ok,
    SplitStatus Status,
    string Message,
    string? FailingLibraryCall,
    DMesh3? InputMesh,
    DMesh3? RepairedMesh,
    double AppliedScale,
    double InputSizeMm,
    bool SizeWasAssumed,
    WallSummary? WallSummary,
    IReadOnlyList<string> Warnings,
    double LoadMs,
    double RepairMs);

/// <summary>
/// Step 1: read a mesh file (or accept a DMesh3), apply requested scaling, check size/walls via PrintPrep.Core,
/// repair with MeshRobustRepair, and refuse clearly if the input is not a valid solid.
/// </summary>
public static class ModelLoader
{
    /// <summary>
    /// If an open input required more than this fraction of new surface area to close, treat it as an open surface
    /// rather than a slightly damaged solid.
    /// </summary>
    public const double MaxOpenCapAreaShare = 0.20;

    public static LoadAndRepairResult LoadAndRepairFile(string path, SplitOptions options)
    {
        var swLoad = Stopwatch.StartNew();
        var warnings = new List<string>();
        if (string.IsNullOrWhiteSpace(path) || !File.Exists(path))
            return Fail(SplitStatus.LoadFailed, $"Input file not found: {Path.GetFileName(path)}", "StandardMeshReader.ReadFile", warnings, swLoad.Elapsed.TotalMilliseconds, 0);

        DMesh3? loaded = null;
        try
        {
            var reader = new StandardMeshReader();
            reader.warningEvent += (msg, _) =>
            {
                if (!string.IsNullOrWhiteSpace(msg))
                    warnings.Add(msg);
            };
            var builder = new DMesh3Builder();
            reader.MeshBuilder = builder;
            IOReadResult read = reader.Read(path, ReadOptions.Defaults);
            if (read.code != IOCode.Ok && read.code != IOCode.GarbageDataError)
                return Fail(SplitStatus.LoadFailed, $"Failed to read mesh ({read.code}): {read.message}", "StandardMeshReader.Read", warnings, swLoad.Elapsed.TotalMilliseconds, 0);

            if (builder.Meshes.Count == 0)
                return Fail(SplitStatus.NotASolid, "Input file contains no mesh geometry.", "StandardMeshReader.Read", warnings, swLoad.Elapsed.TotalMilliseconds, 0);

            loaded = new DMesh3(builder.Meshes[0], bCompact: true);
            for (int i = 1; i < builder.Meshes.Count; i++)
            {
                if (builder.Meshes[i].TriangleCount > 0)
                    MeshEditor.Append(loaded, builder.Meshes[i]);
            }

            // glTF/GLB is Y-up and in metres, 3D printers use Z-up and mm.
            string ext = Path.GetExtension(path).ToLowerInvariant();
            if (ext is ".glb" or ".gltf")
            {
                foreach (int vid in loaded.VertexIndices())
                {
                    Vector3d p = loaded.GetVertex(vid);
                    loaded.SetVertex(vid, new Vector3d(1000 * p.x, -1000 * p.z, 1000 * p.y));
                }
                warnings.Add("glTF is in metres: converted to mm.");
            }
        }
        catch (Exception ex)
        {
            return Fail(SplitStatus.LoadFailed, $"Exception while reading mesh: {ex.GetType().Name}: {ex.Message}", "StandardMeshReader.Read", warnings, swLoad.Elapsed.TotalMilliseconds, 0);
        }

        swLoad.Stop();
        return PrepareAndRepairMesh(loaded, options, warnings, swLoad.Elapsed.TotalMilliseconds);
    }

    /// <summary>
    /// Joins vertices with exactly the same position. The input comes back when it is closed already, or when joining
    /// does not give a closed mesh (then repair decides).
    /// </summary>
    static DMesh3 WeldEqualPoints(DMesh3 mesh)
    {
        if (mesh.IsClosed())
            return mesh;
        var welded = new DMesh3(false, false, false, false);
        var ids = new Dictionary<Vector3d, int>(mesh.VertexCount);
        foreach (int tid in mesh.TriangleIndices())
        {
            Index3i t = mesh.GetTriangle(tid);
            var tri = new Index3i(Id(t.a), Id(t.b), Id(t.c));
            if (welded.AppendTriangle(tri) < 0)
                return mesh;
        }
        return welded.IsClosed() ? welded : mesh;

        int Id(int vid)
        {
            Vector3d p = mesh.GetVertex(vid);
            if (!ids.TryGetValue(p, out int id))
                ids[p] = id = welded.AppendVertex(p);
            return id;
        }
    }

    public static LoadAndRepairResult PrepareAndRepairMesh(
        DMesh3 rawInput,
        SplitOptions options,
        List<string>? existingWarnings = null,
        double loadMs = 0)
    {
        var warnings = existingWarnings ?? new List<string>();
        var swRepair = Stopwatch.StartNew();

        if (rawInput == null || rawInput.TriangleCount == 0)
            return Fail(SplitStatus.NotASolid, "Input mesh has no triangles (not a solid).", null, warnings, loadMs, swRepair.Elapsed.TotalMilliseconds);

        foreach (int vid in rawInput.VertexIndices())
        {
            Vector3d v = rawInput.GetVertex(vid);
            if (!double.IsFinite(v.x) || !double.IsFinite(v.y) || !double.IsFinite(v.z))
                return Fail(SplitStatus.NotASolid, $"Input mesh contains non-finite vertex coordinate at vid {vid}.", null, warnings, loadMs, swRepair.Elapsed.TotalMilliseconds);
        }

        // Reuse PrintPrep's LeftOut check (empty or flat).
        string leftOut = PrintableCheck.LeftOut(rawInput);
        if (!string.IsNullOrEmpty(leftOut))
            return Fail(SplitStatus.NotASolid, $"Input mesh is {leftOut} (not a 3D solid).", null, warnings, loadMs, swRepair.Elapsed.TotalMilliseconds);

        // Files with their own corners per face (flat shading) are the same solid once equal points are one vertex.
        var working = WeldEqualPoints(new DMesh3(rawInput, bCompact: true));
        AxisAlignedBox3d rawBounds = working.GetBounds();
        double rawExtent = rawBounds.MaxDim;

        // A file has no unit. It is read as mm; a model below PrintPrep's smallest size is likely in another unit.
        bool sizeAssumed = rawExtent < PrintableCheck.MinSizeMm;

        double scale = 1.0;
        if (options.TargetMaxExtentMm > 0)
        {
            scale = options.TargetMaxExtentMm / rawExtent;
            sizeAssumed = false;
        }
        else if (options.Scale > 0)
        {
            scale = options.Scale;
            sizeAssumed = false;
        }

        if (scale != 1.0)
            MeshTransforms.Scale(working, scale);

        double currentExtent = working.GetBounds().MaxDim;
        if (sizeAssumed)
            warnings.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The model is only {rawExtent:G3} units across and was read as mm. If the file is in another unit, use --scale or --target-size."));

        // Repair the mesh (or accept as-is if already closed, clean, and positive volume).
        DMesh3? repaired = null;
        bool wasClosed = working.IsClosed();
        CleanlinessCheckResult initialClean = MeshCleanlinessOracle.Check(working, checkSelfIntersections: true);
        if (initialClean.Clean)
        {
            Vector2d va = MeshMeasurements.VolumeArea(working, working.TriangleIndices(), working.GetVertex);
            if (va.x > 0)
            {
                repaired = new DMesh3(working, bCompact: true);
            }
        }

        if (repaired == null)
        {
            var repairInput = new DMesh3(working, bCompact: true);
            var repair = new MeshRobustRepair(repairInput)
            {
                CheckSelfIntersections = true,
                CheckInsideOut = true,
                RefuseFilledHollows = false, // print workflow: record any filled hollows rather than silently hiding
                WrapInput = MeshRobustRepair.InputWraps.None,
                MeasureAddedSurface = true,
                MarkLostSurface = true,
                CancelF = options.TimeoutSeconds > 0
                    ? () => swRepair.Elapsed.TotalSeconds > options.TimeoutSeconds
                    : null
            };

            bool applied;
            try
            {
                applied = repair.Apply();
            }
            catch (Exception ex)
            {
                return Fail(SplitStatus.RepairFailed, $"MeshRobustRepair threw {ex.GetType().Name}: {ex.Message}", "MeshRobustRepair.Apply", warnings, loadMs, swRepair.Elapsed.TotalMilliseconds, working);
            }

            if (!applied || repair.Mesh == null || repair.Mesh.TriangleCount == 0)
            {
                string reason = string.IsNullOrEmpty(repair.ResultReason) ? "repair could not produce a closed solid" : repair.ResultReason;
                // (an open input that lost much open surface is a sheet, as below)
                bool sheet = !wasClosed && reason == MeshRobustRepair.SurfaceLost && repair.ResultLosses.HasFlag(MeshRobustRepair.Losses.OpenSurface);
                SplitStatus st = sheet || IsNonSolidReason(reason, wasClosed) ? SplitStatus.NotASolid : SplitStatus.RepairFailed;
                return Fail(st, $"Input is not a valid solid ({reason}).", "MeshRobustRepair.Apply", warnings, loadMs, swRepair.Elapsed.TotalMilliseconds, working);
            }

            if (repair.LostPieceLength >= MeshRobustRepair.LostPieceMarkLength || repair.FilledPieceLength >= MeshRobustRepair.LostPieceMarkLength)
                warnings.Add($"MeshRobustRepair lost or filled a piece of the surface ({100 * Math.Max(repair.LostPieceLength, repair.FilledPieceLength):0.#} % of the model's diagonal long).");
            if (repair.HollowSpacesFilled > 0)
                warnings.Add($"MeshRobustRepair filled {repair.HollowSpacesFilled} hollow space(s).");

            // Check whether an open input was actually just an open surface / shell rather than a solid with small holes.
            if (!wasClosed)
            {
                // (a single small sheet that is gone sets the flag too, but does not make the input a surface)
                if (repair.ResultLosses.HasFlag(MeshRobustRepair.Losses.OpenSurface) && repair.LostSurfaceShare > MeshRobustRepair.LostSurfaceMarkShare ||
                    repair.ResultLosses.HasFlag(MeshRobustRepair.Losses.ThickenedSurface))
                {
                    return Fail(SplitStatus.NotASolid,
                        $"Input appears to be an open surface, not a solid (ResultLosses={repair.ResultLosses}, LostOpenSurfaceShare={repair.LostOpenSurfaceShare:P1}).",
                        "MeshRobustRepair.Apply", warnings, loadMs, swRepair.Elapsed.TotalMilliseconds, working);
                }

                if (double.IsFinite(repair.AddedSurfaceShare) && repair.AddedSurfaceShare > MaxOpenCapAreaShare)
                {
                    return Fail(SplitStatus.NotASolid,
                        $"Input is an open surface, not a solid (closing it invented {repair.AddedSurfaceShare:P1} new surface area, above {MaxOpenCapAreaShare:P0}).",
                        "MeshRobustRepair.Apply", warnings, loadMs, swRepair.Elapsed.TotalMilliseconds, working);
                }

                // Also verify with PrintPrep's VisibleSurface solid_share check when the input had open boundary edges.
                try
                {
                    double solidShare = VisibleSurface.SolidShare(working);
                    if (double.IsFinite(solidShare) && solidShare < 0.5)
                    {
                        return Fail(SplitStatus.NotASolid,
                            $"Input surface encloses no solid (PrintPrep VisibleSurface.SolidShare = {solidShare:P1} < 50%).",
                            "PrintPrep.VisibleSurface.SolidShare", warnings, loadMs, swRepair.Elapsed.TotalMilliseconds, working);
                    }
                }
                catch (Exception)
                {
                    // VisibleSurface is an advisory non-solid check; fall back to MeshRobustRepair checks.
                }
            }

            CleanlinessCheckResult postClean = MeshCleanlinessOracle.Check(repair.Mesh, checkSelfIntersections: true);
            if (!postClean.Clean)
            {
                return Fail(SplitStatus.RepairFailed,
                    $"MeshRobustRepair returned Apply()==true but MeshCleanlinessOracle failed: {postClean.Reason}.",
                    "MeshRobustRepair.Apply", warnings, loadMs, swRepair.Elapsed.TotalMilliseconds, working);
            }

            // Say what repair did: the pieces have the repaired shape, not the file's.
            double added = double.IsFinite(repair.AddedSurfaceShare) ? repair.AddedSurfaceShare : 0;
            string losses = repair.ResultLosses == MeshRobustRepair.Losses.None ? "" : $", lost: {repair.ResultLosses}";
            warnings.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The model was {(wasClosed ? "defective" : "open")}{(wasClosed && !initialClean.Clean ? $" ({initialClean.Reason})" : "")} and was repaired (added surface {added:P1}{losses}). Check that the result is the shape you mean."));

            repaired = new DMesh3(repair.Mesh, bCompact: true);
        }

        // Verify positive enclosed solid volume.
        BigRational exactVol = ExactVolumeOracle.ComputeSignedVolume(repaired);
        if (exactVol.ToDouble() <= 0)
        {
            return Fail(SplitStatus.NotASolid,
                $"Repaired mesh encloses non-positive volume ({exactVol.ToDouble():G6}); not a solid.",
                "ExactVolumeOracle.ComputeSignedVolume", warnings, loadMs, swRepair.Elapsed.TotalMilliseconds, working);
        }

        // Reuse PrintPrep's wall thickness measurement on the repaired solid (in mm).
        WallSummary wallSummary = MeasureWalls(repaired, options.MinWall);

        swRepair.Stop();
        return new LoadAndRepairResult(
            Ok: true,
            Status: SplitStatus.Success,
            Message: "Loaded and repaired solid.",
            FailingLibraryCall: null,
            InputMesh: working,
            RepairedMesh: repaired,
            AppliedScale: scale,
            InputSizeMm: currentExtent,
            SizeWasAssumed: sizeAssumed,
            WallSummary: wallSummary,
            Warnings: warnings,
            LoadMs: loadMs,
            RepairMs: swRepair.Elapsed.TotalMilliseconds);
    }

    /// <summary>Reuses PrintPrep.Core.Checks.PrintableCheck.Thickness without copying its implementation.</summary>
    public static WallSummary MeasureWalls(DMesh3 solid, double minWallMm)
    {
        (double[] shares, double reach, double spacing, double thinWall) =
            PrintableCheck.Thickness(solid, [minWallMm]);
        bool thinFeature = reach > Math.Max(PrintableCheck.MaxThinReachMm, 3.0 * spacing);
        return new WallSummary(shares[0], reach, thinWall, thinFeature);
    }

    private static bool IsNonSolidReason(string reason, bool wasClosed)
    {
        if (!wasClosed && (reason.Contains("ThinShell", StringComparison.OrdinalIgnoreCase) ||
                           reason.Contains("Empty", StringComparison.OrdinalIgnoreCase) ||
                           reason.Contains("Open", StringComparison.OrdinalIgnoreCase) ||
                           reason.Contains("MissingVolume", StringComparison.OrdinalIgnoreCase)))
            return true;
        return false;
    }

    private static LoadAndRepairResult Fail(
        SplitStatus status,
        string message,
        string? libraryCall,
        List<string> warnings,
        double loadMs,
        double repairMs,
        DMesh3? inputMesh = null) =>
        new(false, status, message, libraryCall, inputMesh, null, 1.0, 0, false, null, warnings, loadMs, repairMs);
}
