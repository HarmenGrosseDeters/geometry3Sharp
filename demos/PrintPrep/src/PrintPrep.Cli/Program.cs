using g3;
using g3.Clipper2;
using PrintPrep.Core;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Pipeline;
using PrintPrep.Core.Reporting;
using PrintPrep.Core.Slicing;

string command = args.Length > 0 ? args[0].ToLowerInvariant() : "canary";
if (command == "prepare") return Prepare(args);   // the tool itself: needs no registered run
string? manifestPath = GetArg(args, "--manifest") ?? PreregistrationConfig.FindDefaultPath();
if (manifestPath == null)
{
    Console.Error.WriteLine("Could not locate preregistration.json.");
    return 1;
}

PreregistrationConfig cfg = PreregistrationConfig.Load(manifestPath);

return command switch
{
    "canary" => RunCanaries(cfg),
    "smoke" => RunProceduralSmoke(cfg, GetArg(args, "--out")),
    "run-stage1" => RunStage1(cfg, args),
    "run-stage2" => RunStage2(cfg, args),
    "read-check" => RunReadCheck(args),
    "inscribed-canary" => RunInscribedCanary(cfg, args),
    _ => UnknownCommand(command)
};

static int UnknownCommand(string command)
{
    Console.Error.WriteLine($"Unknown command '{command}'. Supported: prepare, canary, smoke, run-stage1, run-stage2, read-check, inscribed-canary");
    return 2;
}

static int Prepare(string[] args)
{
    const string usage = "Usage: prepare <model file> --out <part.3mf or part.stl> [--size <largest extent in mm, 5 to 300>]";
    string? outPath = GetArg(args, "--out"), sizeText = GetArg(args, "--size");
    double size = 0;
    if (args.Length < 2 || args[1].StartsWith("--") || outPath == null || !(Path.GetExtension(outPath).ToLowerInvariant() is ".3mf" or ".stl")
        || (sizeText != null && !(double.TryParse(sizeText, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out size)
            && size >= PrintableCheck.MinSizeMm && size <= PrintableCheck.MaxSizeMm)))
    {
        Console.Error.WriteLine(usage);
        return 2;
    }
    LoadResult load = RepairPipeline.LoadMesh(args[1]);
    if (!load.Ok || load.Mesh == null)
    {
        Console.Error.WriteLine($"The file could not be read: {load.Error}");
        return 1;
    }
    PartPreparation.Result r = PartPreparation.Prepare(load.Mesh, size);
    if (!r.Printable)
    {
        Console.Error.WriteLine($"Not printable, nothing written. {r.Message}");
        return 1;
    }
    WriteOptions options = WriteOptions.Defaults;
    options.bWriteBinary = true;
    IOWriteResult written = StandardMeshWriter.WriteFile(outPath, [new WriteMesh(r.Part!)], options);
    if (written.code != IOCode.Ok)
    {
        Console.Error.WriteLine($"The part could not be written: {written.message}");
        return 1;
    }
    AxisAlignedBox3d b = r.Part!.GetBounds();
    Console.WriteLine(FormattableString.Invariant($"Printable: {b.Width:0.##} x {b.Height:0.##} x {b.Depth:0.##} mm, {r.Part.TriangleCount} triangles, written to {outPath}. {r.Message}"));
    return 0;
}

static string? GetArg(string[] args, string name)
{
    for (int i = 0; i < args.Length - 1; i++)
    {
        if (string.Equals(args[i], name, StringComparison.OrdinalIgnoreCase))
            return args[i + 1];
    }
    return null;
}

static bool HasFlag(string[] args, string name) =>
    args.Any(a => string.Equals(a, name, StringComparison.OrdinalIgnoreCase));

static int RunCanaries(PreregistrationConfig cfg)
{
    Console.WriteLine("PrintPrep Stage 0 Canary Check");
    Console.WriteLine($"Run ID: {cfg.RunId} | Manifest SHA-256: {cfg.Sha256Hex}");
    Console.WriteLine();

    bool allOk = true;
    allOk &= RunCubeCanary(cfg);
    allOk &= RunHollowSphereCanary(cfg);
    allOk &= RunPrintableCanary(cfg);

    Console.WriteLine(allOk ? "OVERALL: PASS" : "OVERALL: FAIL");
    return allOk ? 0 : 1;
}

static int RunProceduralSmoke(PreregistrationConfig cfg, string? outPath)
{
    Console.WriteLine("PrintPrep Stage 1 Procedural Smoke");
    Console.WriteLine($"Run ID: {cfg.RunId} | Manifest SHA-256: {cfg.Sha256Hex}");

    var cases = new List<(string id, string stratum, Func<DMesh3> build)>
    {
        ("proc_clean_cube", "clean", () => CanaryGenerators.CreateCube(100.0)),
        ("proc_flipped_cube", "broken:flipped", () =>
        {
            DMesh3 m = CanaryGenerators.CreateCube(100.0);
            Index3i t = m.GetTriangle(2);
            m.SetTriangle(2, new Index3i(t.a, t.c, t.b));
            return m;
        }),
        ("proc_thin_plate", "slender", () =>
        {
            DMesh3 m = CanaryGenerators.CreateCube(100.0);
            foreach (int vid in m.VertexIndices())
            {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(v.x, v.y, v.z * 0.02));
            }
            return m;
        }),
        ("proc_sphere", "clean:curved", () => CanaryGenerators.CreateIcosphere(50.0, 2, Vector3d.Zero))
    };

    if (!string.IsNullOrEmpty(outPath) && File.Exists(outPath))
        File.Delete(outPath);

    foreach (var (id, stratum, build) in cases)
    {
        Stage1Record rec = Stage1Runner.RunMesh(id, stratum, build(), cfg, runScaleSweep: true);
        if (!string.IsNullOrEmpty(outPath))
            JsonlStore.AppendRecord(outPath, rec);

        Console.WriteLine($"[{id}] overall={rec.Overall} | repair={rec.RepairStatus} ({rec.RepairPath}) | hollow={rec.HollowStatus} ({rec.HollowOffsetStatus}) | slice={rec.SliceStatus} (ng={rec.SliceNonGrazingCount}, g={rec.SliceGrazingCount}) | C6={rec.C6ScaleInvariance} | {rec.TotalSeconds:F2}s");
    }

    return 0;
}

static int RunStage1(PreregistrationConfig cfg, string[] args)
{
    string? sampleCsv = GetArg(args, "--sample");
    string? meshesDir = GetArg(args, "--meshes");
    string? outPath = GetArg(args, "--out");
    if (string.IsNullOrEmpty(sampleCsv) || string.IsNullOrEmpty(meshesDir) || string.IsNullOrEmpty(outPath))
    {
        Console.Error.WriteLine("Usage: run-stage1 --sample <sample.csv> --meshes <dir> --out <results.jsonl> [--resume] [--limit N] [--scale-count N]");
        return 2;
    }

    bool resume = HasFlag(args, "--resume");
    int limit = int.TryParse(GetArg(args, "--limit"), out int lim) ? lim : int.MaxValue;
    int scaleCount = int.TryParse(GetArg(args, "--scale-count"), out int sc) ? sc : cfg.Samples.Stage1ScaleSweepCount;

    var rows = new List<(string id, string path, string stratum)>();
    bool header = true;
    foreach (string line in File.ReadLines(sampleCsv))
    {
        if (string.IsNullOrWhiteSpace(line))
            continue;
        if (header)
        {
            header = false;
            continue;
        }
        string[] parts = line.Split(',');
        if (parts.Length < 3)
            continue;
        rows.Add((parts[0].Trim(), parts[1].Trim(), parts[2].Trim()));
    }

    HashSet<string> completed = resume ? JsonlStore.LoadCompletedIds(outPath) : [];
    Console.WriteLine($"PrintPrep Stage 1 | Run ID: {cfg.RunId} | Manifest SHA-256: {cfg.Sha256Hex}");
    Console.WriteLine($"Sample rows: {rows.Count} | Already done: {completed.Count} | Limit: {limit} | Scale sweep first: {scaleCount}");

    int processed = 0;
    for (int i = 0; i < rows.Count && processed < limit; i++)
    {
        var (id, relPath, stratum) = rows[i];
        if (completed.Contains(id))
            continue;

        string fileName = Path.GetFileName(relPath);
        string meshPath = Path.Combine(meshesDir, fileName);
        if (!File.Exists(meshPath))
            meshPath = Path.Combine(meshesDir, relPath);

        bool doScale = i < scaleCount;
        Stage1Record rec = Stage1Runner.RunFile(id, stratum, meshPath, cfg, doScale);
        JsonlStore.AppendRecord(outPath, rec);
        processed++;

        string sig = string.IsNullOrEmpty(rec.FailureSignature) ? "" : $" | sig={rec.FailureSignature}";
        Console.WriteLine($"[{i + 1}/{rows.Count}] {id} ({stratum}) -> {rec.Overall} | r={rec.RepairStatus} h={rec.HollowStatus} s={rec.SliceStatus} c6={rec.C6ScaleInvariance} | {rec.TotalSeconds:F2}s{sig}");
    }

    Console.WriteLine($"Done. Processed {processed} new models into {outPath}.");
    return 0;
}

static int RunStage2(PreregistrationConfig cfg, string[] args)
{
    string? sampleCsv = GetArg(args, "--sample");
    string? meshesDir = GetArg(args, "--meshes");
    string? outPath = GetArg(args, "--out");
    if (string.IsNullOrEmpty(sampleCsv) || string.IsNullOrEmpty(meshesDir) || string.IsNullOrEmpty(outPath))
    {
        Console.Error.WriteLine("Usage: run-stage2 --sample <sample.csv> --meshes <dir> --out <results.jsonl> [--resume] [--limit N] [--max-layers N] [--placement on-material|bounding-box-centre] [--solid-only]");
        return 2;
    }

    bool resume = HasFlag(args, "--resume");
    int limit = int.TryParse(GetArg(args, "--limit"), out int lim) ? lim : int.MaxValue;
    int maxLayers = int.TryParse(GetArg(args, "--max-layers"), out int ml) ? ml : 24;
    bool solidOnly = HasFlag(args, "--solid-only");   // repair and the "printable" verdict, without the chain
    string placementName = GetArg(args, "--placement") ?? "on-material";
    if (placementName is not ("on-material" or "bounding-box-centre"))
    {
        Console.Error.WriteLine($"Unknown placement '{placementName}'.");
        return 2;
    }
    FixturePlacementMode placement = placementName == "on-material" ? FixturePlacementMode.OnMaterial : FixturePlacementMode.BoundingBoxCentre;

    var rows = new List<(string id, string path, string stratum)>();
    bool header = true;
    foreach (string line in File.ReadLines(sampleCsv))
    {
        if (string.IsNullOrWhiteSpace(line))
            continue;
        if (header)
        {
            header = false;
            continue;
        }
        string[] parts = line.Split(',');
        if (parts.Length < 3)
            continue;
        rows.Add((parts[0].Trim(), parts[1].Trim(), parts[2].Trim()));
    }

    HashSet<string> completed = resume ? JsonlStore.LoadCompletedIds(outPath) : [];
    Console.WriteLine($"PrintPrep Stage 2 | Run ID: {cfg.RunId} | Manifest SHA-256: {cfg.Sha256Hex}");
    Console.WriteLine($"Sample rows: {rows.Count} | Already done: {completed.Count} | Limit: {limit} | Toolpath max layers: {maxLayers} | Placement: {placementName} | Solid only: {solidOnly}");

    int processed = 0;
    for (int i = 0; i < rows.Count && processed < limit; i++)
    {
        var (id, relPath, stratum) = rows[i];
        if (completed.Contains(id))
            continue;

        string fileName = Path.GetFileName(relPath);
        string meshPath = Path.Combine(meshesDir, fileName);
        if (!File.Exists(meshPath))
            meshPath = Path.Combine(meshesDir, relPath);

        bool perModel = PeakMemory.Reset();
        Stage2Record rec = Stage2Runner.RunFile(id, stratum, meshPath, cfg, maxLayers, placement, solidOnly,
            judged => Stage2JsonlStore.AppendRecord(outPath, judged));   // (a second row follows with the corrections; the report takes the last one)
        rec.PeakMemoryMb = perModel ? PeakMemory.Megabytes() : null;
        Stage2JsonlStore.AppendRecord(outPath, rec);
        processed++;

        string sig = string.IsNullOrEmpty(rec.FailureSignature) ? "" : $" | sig={rec.FailureSignature}";
        Console.WriteLine($"[{i + 1}/{rows.Count}] {id} ({stratum}) -> {rec.Overall} printable={rec.Printable} {rec.NotPrintableReason} {rec.LeftOut} | d={rec.DrainStatus} rd={rec.ReduceStatus} tp={rec.ToolpathStatus} w={rec.WallCheckStatus} | {rec.TotalSeconds:F2}s{sig}");
    }

    Console.WriteLine($"Done. Processed {processed} new models into {outPath}.");
    return 0;
}

// one row per file: what the reader returned beside the faces written in the file (#3248)
static int RunReadCheck(string[] args)
{
    string? sampleCsv = GetArg(args, "--sample"), meshesDir = GetArg(args, "--meshes"), outPath = GetArg(args, "--out");
    if (string.IsNullOrEmpty(sampleCsv) || string.IsNullOrEmpty(meshesDir) || string.IsNullOrEmpty(outPath))
    {
        Console.Error.WriteLine("Usage: read-check --sample <sample.csv> --meshes <dir> --out <results.jsonl>");
        return 2;
    }
    string[][] rows = File.ReadLines(sampleCsv).Skip(1).Select(l => l.Split(',')).Where(p => p.Length >= 3).ToArray();
    var json = new System.Text.Json.JsonSerializerOptions { NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals };
    File.WriteAllLines(outPath, rows.AsParallel().AsOrdered()
        .Select(p => System.Text.Json.JsonSerializer.Serialize(ReadCheck.Run(p[0].Trim(), Path.Combine(meshesDir, Path.GetFileName(p[1].Trim()))), json)));
    Console.WriteLine($"Checked {rows.Length} files.");
    return 0;
}

static int RunInscribedCanary(PreregistrationConfig cfg, string[] args)
{
    // Canary of the independent maximum inscribed radius probe (#3126); the per-model values come with the TooThin rows of run-stage2.
    if (HasFlag(args, "--canary"))
    {
        // known results: cube 100 has r = 50; plate 100 x 100 x 2 has r = 1 and t = 0.02 * 141.5 = 2.83 (thin); sphere radius 40 has r = 40
        foreach (var (name, m, rTrue) in new (string, DMesh3, double)[]
        {
            ("cube100", CanaryGenerators.CreateCube(100.0), 50.0),
            ("plate", MakePlate(), 1.0),
            ("sphere40", CanaryGenerators.CreateIcosphere(40.0, 3, Vector3d.Zero), 40.0)
        })
        {
            double d = m.CachedBounds.DiagonalLength;
            var ir = PrintPrep.Core.Probes.InscribedRadiusProbe.Measure(m, Math.Max(cfg.Parameters.WallThicknessRatio * d / 4, d / 250));
            Console.WriteLine($"canary {name}: true r={rTrue} measured [{ir.LowerBound:F3}, {ir.UpperBound:F3}] ref={Environment.GetEnvironmentVariable("GITHUB_SHA")}");
            if (ir.LowerBound > rTrue + 1e-9 || ir.UpperBound < rTrue || ir.LowerBound < 0.9 * rTrue) { Console.WriteLine("CANARY WRONG"); return 1; }
        }
        return 0;
    }
    return 2;
}

static DMesh3 MakePlate()
{
    DMesh3 m = CanaryGenerators.CreateCube(100.0);
    foreach (int vid in m.VertexIndices())
    {
        Vector3d v = m.GetVertex(vid);
        m.SetVertex(vid, new Vector3d(v.x, v.y, v.z * 0.02));
    }
    return m;
}

static bool RunCubeCanary(PreregistrationConfig cfg)
{
    const double L = 100.0;
    const double t = 4.0;
    DMesh3 cube = CanaryGenerators.CreateCube(L);
    HollowResult hollow = HollowPipeline.ComputeInwardHollow(cube, t, cfg.Parameters);

    bool ok = hollow.Status == gs.MeshOffset.Status.Success && hollow.InnerShell != null && hollow.HollowSolid != null;
    if (!ok)
    {
        Console.WriteLine($"[Cube] FAIL: MeshOffset status={hollow.Status}");
        return false;
    }

    CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(hollow.HollowSolid!);
    BigRational vOuter = ExactVolumeOracle.ComputeSignedVolume(cube);
    BigRational vInner = ExactVolumeOracle.ComputeSignedVolume(hollow.InnerShell!);
    BigRational vHollow = ExactVolumeOracle.ComputeSignedVolume(hollow.HollowSolid!);
    double volRelErr = ExactVolumeOracle.RelativeError(vHollow, vOuter - vInner);

    double minWall = MeshCleanlinessOracle.ComputeMinDistanceToOuter(hollow.InnerShell!, cube);
    bool wallCertifiedOk = minWall >= t - hollow.BandDeviation;

    SliceResult capSlice = PlaneSlicePipeline.SliceAtZ(hollow.HollowSolid!, 1.0);
    SliceResult midSlice = PlaneSlicePipeline.SliceAtZ(hollow.HollowSolid!, 50.0);
    ExactSliceAreaResult capOracle = ExactSliceAreaOracle.ComputeHorizontalSliceArea(hollow.HollowSolid!, 1.0);
    ExactSliceAreaResult midOracle = ExactSliceAreaOracle.ComputeHorizontalSliceArea(hollow.HollowSolid!, 50.0);

    double capArea = Math.Abs(ExactSliceAreaOracle.ComputePolygonListSignedArea(capSlice.Rings));
    double midArea = Math.Abs(ExactSliceAreaOracle.ComputePolygonListSignedArea(midSlice.Rings));
    double capErr = Math.Abs(capArea - capOracle.ExactArea.ToDouble()) / capOracle.ExactArea.ToDouble();
    double midErr = Math.Abs(midArea - midOracle.ExactArea.ToDouble()) / midOracle.ExactArea.ToDouble();

    bool scaleOk = true;
    foreach (int k in cfg.Parameters.ScaleExponents)
    {
        DMesh3 scaled = ScaleInvarianceOracle.ScaleByPowerOfTwo(hollow.HollowSolid!, k);
        SliceResult scaledMid = PlaneSlicePipeline.SliceAtZ(scaled, Math.ScaleB(50.0, k));
        BitIdentityResult cmp = ScaleInvarianceOracle.CompareUnscaledRings(midSlice.Rings, scaledMid.Rings, k);
        if (!cmp.Identical)
        {
            Console.WriteLine($"[Cube] C6 scale mismatch: {cmp.Reason}");
            scaleOk = false;
        }
    }

    double overhang = MeshCleanlinessOracle.ComputeOverhangArea(cube, cfg.Parameters.OverhangMaxDeg);

    bool pass = clean.Clean
        && volRelErr <= cfg.Tolerances.HollowVolumeRelTol
        && wallCertifiedOk
        && capErr <= cfg.Tolerances.SliceAreaRelTol
        && midErr <= cfg.Tolerances.SliceAreaRelTol
        && scaleOk;

    Console.WriteLine($"[Cube] {(pass ? "PASS" : "FAIL")} | C1={clean.Clean} ({clean.Reason}) | C2 minWall={minWall:F6} (band={hollow.BandDeviation:F6}) | C3 volRelErr={volRelErr:E2} | C4 capErr={capErr:E2} midErr={midErr:E2} | C6={scaleOk} | overhang={overhang:F1} | t={hollow.ElapsedSeconds:F3}s");
    return pass;
}

// known answers of the two numbers of #3248: a table is printable and passes, its cavity stays sealed with the old placement, a 0.2 mm plate is too thin
static bool RunPrintableCanary(PreregistrationConfig cfg)
{
    DMesh3 plate = CanaryGenerators.CreateBox(0, 0, 0, 80, 60, 0.2);
    PrintableCheck.Result thin = PrintableCheck.Judge(plate, plate);
    DMesh3 table = CanaryGenerators.CreateTable();
    Stage2Record good = Stage2Runner.RunMesh("table", "canary", table, cfg, 8);
    Stage2Record old = Stage2Runner.RunMesh("table", "canary", table, cfg, 8, FixturePlacementMode.BoundingBoxCentre);
    bool pass = thin.Reason == "too_thin" && good.Printable && good.Overall == CheckStatus.Pass && old.Overall == CheckStatus.Unusable;
    Console.WriteLine($"[Printable] {(pass ? "PASS" : "FAIL")} | plate 0.2 mm: {thin.Reason} | table: printable={good.Printable} overall={good.Overall} {good.FailureSignature} | old placement: {old.Overall} {old.FailureSignature}");
    return pass;
}

static bool RunHollowSphereCanary(PreregistrationConfig cfg)
{
    const double R = 50.0;
    const double rIn = 46.0;
    const double t = R - rIn;
    DMesh3 outer = CanaryGenerators.CreateIcosphere(R, 3, Vector3d.Zero);
    DMesh3 inner = CanaryGenerators.CreateIcosphere(rIn, 3, Vector3d.Zero);
    DMesh3 hollow = CanaryGenerators.CombineHollowShell(outer, inner);

    CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(hollow);
    BigRational vOuter = ExactVolumeOracle.ComputeSignedVolume(outer);
    BigRational vInner = ExactVolumeOracle.ComputeSignedVolume(inner);
    BigRational vHollow = ExactVolumeOracle.ComputeSignedVolume(hollow);
    double volRelErr = ExactVolumeOracle.RelativeError(vHollow, vOuter - vInner);
    double minWall = MeshCleanlinessOracle.ComputeMinDistanceToOuter(inner, outer);

    double zPlane = 20.12345;
    SliceResult slice = PlaneSlicePipeline.SliceAtZ(hollow, zPlane);
    ExactSliceAreaResult oracle = ExactSliceAreaOracle.ComputeHorizontalSliceArea(hollow, zPlane);
    double sliceArea = Math.Abs(ExactSliceAreaOracle.ComputePolygonListSignedArea(slice.Rings));
    double areaErr = Math.Abs(sliceArea - oracle.ExactArea.ToDouble()) / oracle.ExactArea.ToDouble();

    bool scaleOk = true;
    foreach (int k in cfg.Parameters.ScaleExponents)
    {
        DMesh3 scaled = ScaleInvarianceOracle.ScaleByPowerOfTwo(hollow, k);
        SliceResult scaledSlice = PlaneSlicePipeline.SliceAtZ(scaled, Math.ScaleB(zPlane, k));
        BitIdentityResult cmp = ScaleInvarianceOracle.CompareUnscaledRings(slice.Rings, scaledSlice.Rings, k);
        if (!cmp.Identical)
        {
            Console.WriteLine($"[Sphere] C6 scale mismatch: {cmp.Reason}");
            scaleOk = false;
        }
    }

    GeneralPolygon2d? gp = BuildGeneralPolygon(slice.Rings);
    bool perimOk = false;
    if (gp != null)
    {
        var opts = new Clipper2Options { PrecisionBits = 24 };
        Clipper2Result p1 = Clipper2Polygons.Offset([gp], -0.4, opts);
        Clipper2Result p2 = Clipper2Polygons.Offset([gp], -0.8, opts);
        PerimeterCheckResult nest = PerimeterTopologyOracle.ValidateNestedLevels([ [gp], p1.Polygons, p2.Polygons ]);
        perimOk = p1.Ok && p2.Ok && nest.Ok;
        if (!perimOk)
            Console.WriteLine($"[Sphere] C5 perimeter check failed: {nest.Reason}");
    }

    bool pass = clean.Clean
        && volRelErr <= cfg.Tolerances.HollowVolumeRelTol
        && minWall >= t * (1.0 - cfg.Tolerances.WallThicknessGridMarginRatio)
        && areaErr <= cfg.Tolerances.SliceAreaRelTol
        && scaleOk
        && perimOk;

    Console.WriteLine($"[Sphere] {(pass ? "PASS" : "FAIL")} | C1={clean.Clean} ({clean.Reason}) | C2 minWall={minWall:F6} | C3 volRelErr={volRelErr:E2} | C4 areaErr={areaErr:E2} (grazing={oracle.IsGrazing}) | C5={perimOk} | C6={scaleOk}");
    return pass;
}

static GeneralPolygon2d? BuildGeneralPolygon(List<Polygon2d> rings)
{
    var sorted = rings
        .Select(r => new Polygon2d(r))
        .OrderByDescending(r => Math.Abs(r.SignedArea))
        .ToList();
    if (sorted.Count == 0)
        return null;

    Polygon2d outer = sorted[0];
    if (outer.SignedArea < 0)
        outer.Reverse();
    var gp = new GeneralPolygon2d(outer);
    for (int i = 1; i < sorted.Count; i++)
    {
        Polygon2d hole = sorted[i];
        if (hole.SignedArea > 0)
            hole.Reverse();
        gp.AddHole(hole);
    }
    return gp;
}
