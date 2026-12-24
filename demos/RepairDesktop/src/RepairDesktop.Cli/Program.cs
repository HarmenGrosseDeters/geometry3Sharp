using System.Globalization;
using System.Text.Json;
using g3;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Pipeline;
using RepairDesktop.Core;

// Headless runner sharing RepairDesktop.Core for batch checks (no meshes committed).
if (args.Length < 1)
{
    Console.Error.WriteLine("Usage: RepairDesktop.Cli <mesh-file> [--mode robust|printprep] [--save-3mf <out.3mf>] [--allow-marked] [--out-obj-dir <dir>] [--json] [--timeout <sec>]");
    return 2;
}

string file = args[0];
RepairMode mode = RepairMode.MeshRobustRepair;
string? save3mf = null;
bool allowMarked = false;
string? outObjDir = null;
bool asJson = false;
double timeoutSec = 0;

for (int i = 1; i < args.Length; i++)
{
    switch (args[i])
    {
        case "--mode" when i + 1 < args.Length:
            string m = args[++i];
            if (m.Equals("printprep", StringComparison.OrdinalIgnoreCase))
                mode = RepairMode.PrintPrep;
            else if (m.Equals("robust", StringComparison.OrdinalIgnoreCase))
                mode = RepairMode.MeshRobustRepair;
            else
            {
                Console.Error.WriteLine($"Unknown mode '{m}'. Expected 'robust' or 'printprep'.");
                return 2;
            }
            break;
        case "--save-3mf" when i + 1 < args.Length:
            save3mf = args[++i];
            break;
        case "--allow-marked":
            allowMarked = true;
            break;
        case "--out-obj-dir" when i + 1 < args.Length:
            outObjDir = args[++i];
            break;
        case "--json":
            asJson = true;
            break;
        case "--timeout" when i + 1 < args.Length:
            string ts = args[++i];
            if (!double.TryParse(ts, NumberStyles.Float, CultureInfo.InvariantCulture, out double t) || !double.IsFinite(t) || t <= 0)
            {
                Console.Error.WriteLine($"Invalid timeout '{ts}'. Expected a positive finite number of seconds.");
                return 2;
            }
            timeoutSec = t;
            break;
        default:
            Console.Error.WriteLine($"Unknown argument: {args[i]}");
            return 2;
    }
}

using var cts = timeoutSec > 0 ? new CancellationTokenSource(TimeSpan.FromSeconds(timeoutSec)) : new CancellationTokenSource();
var options = new RepairOptions { Mode = mode, CheckSelfIntersections = true, MeasureVolumeIoU = true, MeasureLostArea = true };
RepairOutcome outcome = RepairSession.RunFile(file, options, progress: null, cts.Token);

string saveStatus = "";
if (save3mf != null)
    saveStatus = ThreeMfSaver.Save(outcome, save3mf, allowMarked);

if (outObjDir != null && outcome.InputMesh != null)
{
    Directory.CreateDirectory(outObjDir);
    string stem = Path.GetFileNameWithoutExtension(file);
    IOWriteResult wb = StandardMeshWriter.WriteFile(Path.Combine(outObjDir, $"{stem}_before.obj"), [new WriteMesh(outcome.InputMesh)], WriteOptions.Defaults);
    if (wb.code != IOCode.Ok)
        Console.Error.WriteLine($"Warning: failed to write before OBJ: {wb.message}");
    if (outcome.ResultMesh != null && outcome.ResultMesh.TriangleCount > 0)
    {
        IOWriteResult wa = StandardMeshWriter.WriteFile(Path.Combine(outObjDir, $"{stem}_after.obj"), [new WriteMesh(outcome.ResultMesh)], WriteOptions.Defaults);
        if (wa.code != IOCode.Ok)
            Console.Error.WriteLine($"Warning: failed to write after OBJ: {wa.message}");
    }
}

// Independent PrintPrep cross-check numbers for spotting doubtful "clean" results.
double? visibleKept = null;
double? visibleKeptFine = null;
double? solidShare = null;
double? lostVolOfSolid = null;
string? lostVolVerdict = null;
double? inputAbsVol = null;
double? resultAbsVol = null;
int? inputComponents = null;
int? resultComponents = null;
string? crossCheckError = null;

if (outcome.InputMesh != null && outcome.ResultMesh != null && outcome.ResultMesh.TriangleCount > 0)
{
    try
    {
        double diag = outcome.InputMesh.GetBounds().DiagonalLength;
        double[] vis = VisibleSurface.Kept(outcome.InputMesh, outcome.ResultMesh, [0.01 * diag, 0.004 * diag]);
        visibleKept = FiniteOrNull(vis[0]);
        visibleKeptFine = FiniteOrNull(vis[1]);
        solidShare = FiniteOrNull(VisibleSurface.SolidShare(outcome.InputMesh));
        inputAbsVol = FiniteOrNull(Math.Abs(MeshMeasurements.VolumeArea(outcome.InputMesh, outcome.InputMesh.TriangleIndices(), outcome.InputMesh.GetVertex).x));
        resultAbsVol = FiniteOrNull(Math.Abs(MeshMeasurements.VolumeArea(outcome.ResultMesh, outcome.ResultMesh.TriangleIndices(), outcome.ResultMesh.GetVertex).x));
        var ci = new MeshConnectedComponents(outcome.InputMesh); ci.FindConnectedT(); inputComponents = ci.Count;
        var cr = new MeshConnectedComponents(outcome.ResultMesh); cr.FindConnectedT(); resultComponents = cr.Count;
        if (outcome.OutputIsCleanByOracle)
        {
            LostVolume.Result lv = LostVolume.Measure(outcome.InputMesh, outcome.ResultMesh, verdictOnly: true);
            lostVolOfSolid = FiniteOrNull(lv.OfSolid);
            lostVolVerdict = lv.Verdict;
        }
    }
    catch (Exception ex)
    {
        crossCheckError = $"{ex.GetType().Name}: {ex.Message}";
    }
}

if (asJson)
{
    var payload = new
    {
        source = outcome.SourceName,
        mode = outcome.Mode.ToString(),
        verdict = outcome.Verdict.ToString(),
        headline = outcome.VerdictHeadline,
        marks = outcome.VerdictMarks,
        applyReturnedTrue = outcome.ApplyReturnedTrue,
        resultPath = outcome.ResultPath.ToString(),
        resultLosses = outcome.ResultLosses.ToString(),
        resultReason = outcome.Refusal.ResultReason,
        notCleanReason = outcome.Refusal.NotCleanReason,
        solidifyReason = outcome.Refusal.SolidifyReason,
        wrapReason = outcome.Refusal.WrapReason,
        exactResolveReason = outcome.Refusal.ExactResolveReason,
        fallbackReason = outcome.Refusal.FallbackReason,
        lostPartsCount = outcome.Refusal.LostParts.Count,
        componentsFlippedByNesting = outcome.ComponentsFlippedByNesting,
        hollowSpacesFilled = outcome.HollowSpacesFilled,
        thinHollowSpacesFilled = outcome.ThinHollowSpacesFilled,
        before = outcome.Before == null ? null : new
        {
            verts = outcome.Before.VertexCount,
            tris = outcome.Before.TriangleCount,
            defects = outcome.Before.DefectSummary,
            openEdges = outcome.Before.OpenEdgeCount,
            bowties = outcome.Before.BowtieVertexCount,
            inconsistentEdges = outcome.Before.InconsistentEdgeCount,
            crossings = outcome.Before.SelfIntersectionPairCount,
            insideOutComps = outcome.Before.InsideOutComponentCount,
            parityDiffers = outcome.Before.InsideOutParityDiffersFromNonZero
        },
        after = outcome.After == null ? null : new
        {
            verts = outcome.After.VertexCount,
            tris = outcome.After.TriangleCount,
            defects = outcome.After.DefectSummary,
            openEdges = outcome.After.OpenEdgeCount,
            bowties = outcome.After.BowtieVertexCount,
            inconsistentEdges = outcome.After.InconsistentEdgeCount,
            crossings = outcome.After.SelfIntersectionPairCount,
            insideOutComps = outcome.After.InsideOutComponentCount,
            parityDiffers = outcome.After.InsideOutParityDiffersFromNonZero
        },
        volume = new
        {
            resultVolumeIoU = FiniteOrNull(outcome.Volume.ResultVolumeIoU),
            volumeIoU = FiniteOrNull(outcome.Volume.VolumeIoU),
            missing = FiniteOrNull(outcome.Volume.MissingVolumeShare),
            extra = FiniteOrNull(outcome.Volume.ExtraVolumeShare),
            lostSurface = FiniteOrNull(outcome.Volume.LostSurfaceShare),
            lostOpenSurface = FiniteOrNull(outcome.Volume.LostOpenSurfaceShare),
            addedSurface = FiniteOrNull(outcome.Volume.AddedSurfaceShare),
            filledSpace = FiniteOrNull(outcome.Volume.FilledSpaceShare),
            lostArea = FiniteOrNull(outcome.Volume.LostAreaShare)
        },
        crossCheck = new
        {
            visibleKept,
            visibleKeptFine,
            solidShare,
            lostVolOfSolid,
            lostVolVerdict,
            inputAbsVol,
            resultAbsVol,
            inputComponents,
            resultComponents,
            printable = outcome.PrintableCheckResult?.Printable,
            printableReason = outcome.PrintableCheckResult?.Reason,
            crossCheckError
        },
        oracleClean = outcome.OutputIsCleanByOracle,
        elapsedSec = Math.Round(outcome.TotalElapsedSeconds, 3),
        saveStatus
    };
    Console.WriteLine(JsonSerializer.Serialize(payload));
}
else
{
    Console.WriteLine($"{outcome.SourceName} [{outcome.Mode}] -> {outcome.Verdict}: {outcome.VerdictHeadline} ({outcome.TotalElapsedSeconds:F2}s)");
    foreach (string m in outcome.VerdictMarks)
        Console.WriteLine($"  - {m}");
    if (crossCheckError != null)
        Console.WriteLine($"  Cross-check error: {crossCheckError}");
    if (save3mf != null)
        Console.WriteLine(saveStatus == "" ? $"  Saved 3MF: {save3mf}" : $"  Save failed: {saveStatus}");
}

if (save3mf != null && saveStatus != "")
    return 1;
return outcome.Verdict is VerdictKind.Clean or VerdictKind.Marked ? 0 : 1;

static double? FiniteOrNull(double v) => double.IsFinite(v) ? Math.Round(v, 6) : null;
