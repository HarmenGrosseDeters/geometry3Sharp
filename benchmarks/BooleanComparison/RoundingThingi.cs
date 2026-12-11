// The comparison with Valque and Lazard 2025 (CGF 44(5), "Resolving self-intersections in 3D meshes while preserving floating-point
// coordinates"; docs/sources/exact-arithmetic-and-booleans.md): MeshRobustRepair on one self-intersecting Thingi10K model
// (thingi-pairs/selfint_models.csv, the metadata's 4524), with SafeRounding off or on. One case per process (the driver
// data/certify_thingi.py runs each with a timeout); the output is one JSON row on stdout. No mesh and no derived mesh is written.
//
//   rounding-thingi <mesh> off|on [localized-replay|refine-proto|keep-local|keep-local-k1|k1|keep-local-after-grow|keep-local-after-grow-proto]
//
// The row: the input's triangles and diagonal; Apply()'s value, the stage that made the result (ResultPath) and its reason;
// MeshRobustRepair.NotCleanReason of the result with the self-intersection check, computed here apart from the repair (the verdict:
// "clean" when it is empty); the exact resolve's reason and rounds; the rounding repairs of the last resolve round (the resolve's
// and the one after SeparateTouchingVertices): clean, the defects left, the largest drift (absolute and over the input's
// diagonal, both from the repair's working frame back to the input's units), the triangles removed; the milliseconds of the whole Apply() and of all its phases and sub-phases. The rounding has no clock of its own
// here: the exact resolve's time with SafeRounding on less the time with it off bounds its cost (the summary of the driver).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using BoolCmp;
using g3;
using gs;

static class RoundingThingi
{
    static readonly CultureInfo ci = CultureInfo.InvariantCulture;

    public static int Run(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = ci;
        CultureInfo.CurrentCulture = ci;
        string extra = args.Length == 3 ? args[2] : "";
        bool validExtra = extra == "" || extra == "localized-replay"
            || extra == "refine-proto" || extra == "keep-local" || extra == "keep-local-k1" || extra == "k1"
            || extra == "keep-local-after-grow" || extra == "keep-local-after-grow-proto";
        if (args.Length < 2 || args.Length > 3 || (args[1] != "off" && args[1] != "on") || !validExtra) {
            Console.Error.WriteLine("usage: rounding-thingi <mesh> off|on [localized-replay|refine-proto|keep-local|keep-local-k1|k1|keep-local-after-grow|keep-local-after-grow-proto]");
            return 1;
        }
        bool on = args[1] == "on";
        bool localizedReplay = extra == "localized-replay";
        if (localizedReplay) {
            WindingContouring.UseLocalizedReplay = true;
            MeshRobustRepair.UseLocalizedReplay = true;
        }
        DMesh3 mesh = Program.Load(args[0]);
        if (mesh == null) {
            var err = new Dictionary<string, object> { ["kind"] = "rounding", ["id"] = Path.GetFileNameWithoutExtension(args[0]), ["mode"] = args[1], ["verdict"] = "error", ["message"] = "load failed" };
            if (localizedReplay) err["localized_replay"] = true;
            Emit(err);
            return 0;
        }
        double diag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
        if (extra == "refine-proto") {
            WarmupJit();
            DMesh3 baselineResult = RunOne(args[0], args[1], on, localizedReplay, mesh, diag, "default", keepLocal: false, stepOne: false, keepLocalAfterGrow: null, baselineMesh: null);
            GC.Collect(); GC.WaitForPendingFinalizers();
            RunOne(args[0], args[1], on, localizedReplay, mesh, diag, "keep-local", keepLocal: true, stepOne: false, keepLocalAfterGrow: null, baselineMesh: baselineResult);
            GC.Collect(); GC.WaitForPendingFinalizers();
            RunOne(args[0], args[1], on, localizedReplay, mesh, diag, "keep-local-k1", keepLocal: true, stepOne: true, keepLocalAfterGrow: null, baselineMesh: baselineResult);
            return 0;
        }
        if (extra == "keep-local-after-grow-proto") {
            WarmupJit();
            DMesh3 baselineResult = RunOne(args[0], args[1], on, localizedReplay, mesh, diag, "default", keepLocal: false, stepOne: false, keepLocalAfterGrow: false, baselineMesh: null);
            GC.Collect(); GC.WaitForPendingFinalizers();
            RunOne(args[0], args[1], on, localizedReplay, mesh, diag, "keep-local-after-grow", keepLocal: false, stepOne: false, keepLocalAfterGrow: true, baselineMesh: baselineResult);
            return 0;
        }
        bool keepLocal = extra == "keep-local" || extra == "keep-local-k1";
        bool stepOne = extra == "keep-local-k1" || extra == "k1";
        bool? keepLocalAfterGrow = extra == "keep-local-after-grow" ? true : (bool?)null;
        string protoLabel = (keepLocal || stepOne || extra == "keep-local-after-grow") ? extra : null;
        RunOne(args[0], args[1], on, localizedReplay, mesh, diag, protoLabel, keepLocal, stepOne, keepLocalAfterGrow, baselineMesh: null);
        return 0;
    }

    static void WarmupJit()
    {
        // Warm up the full solidify / dual-contouring / cleanup / reduce / Hausdorff paths (a clean box exits via PassThrough)
        var g1 = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false };
        g1.Generate();
        var g2 = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), Vector3d.One), NoSharedVertices = false };
        g2.Generate();
        DMesh3 m = g1.MakeDMesh();
        MeshEditor.Append(m, g2.MakeDMesh());
        var r = new MeshRobustRepair(m) { ExactResolve = false, SolidifyResolution = 12 };
        r.Apply();
        if (r.Mesh != null && r.Mesh.TriangleCount > 0)
            MeshRobustRepair.NotCleanReason(r.Mesh, true);
    }

    static bool MeshesBitIdentical(DMesh3 a, DMesh3 b)
    {
        if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount)
            return false;
        if (a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID)
            return false;
        for (int vid = 0; vid < a.MaxVertexID; ++vid) {
            if (a.IsVertex(vid) != b.IsVertex(vid)) return false;
            if (!a.IsVertex(vid)) continue;
            Vector3d pa = a.GetVertex(vid), pb = b.GetVertex(vid);
            if (BitConverter.DoubleToInt64Bits(pa.x) != BitConverter.DoubleToInt64Bits(pb.x)
                || BitConverter.DoubleToInt64Bits(pa.y) != BitConverter.DoubleToInt64Bits(pb.y)
                || BitConverter.DoubleToInt64Bits(pa.z) != BitConverter.DoubleToInt64Bits(pb.z))
                return false;
        }
        for (int tid = 0; tid < a.MaxTriangleID; ++tid) {
            if (a.IsTriangle(tid) != b.IsTriangle(tid)) return false;
            if (!a.IsTriangle(tid)) continue;
            Index3i ta = a.GetTriangle(tid), tb = b.GetTriangle(tid);
            if (ta.a != tb.a || ta.b != tb.b || ta.c != tb.c) return false;
        }
        return true;
    }

    static DMesh3 RunOne(string meshPath, string mode, bool on, bool localizedReplay, DMesh3 mesh, double diag,
        string protoLabel, bool keepLocal, bool stepOne, bool? keepLocalAfterGrow, DMesh3 baselineMesh)
    {
        var row = new Dictionary<string, object> { ["kind"] = "rounding", ["id"] = Path.GetFileNameWithoutExtension(meshPath), ["mode"] = mode };
        if (localizedReplay) row["localized_replay"] = true;
        if (protoLabel != null) row["proto"] = protoLabel;
        row["tris_in"] = mesh.TriangleCount;
        row["diag"] = diag;
        bool prevKeep = WindingContouring.DefaultKeepLocalAboveMaxFraction;
        bool prevStep = WindingContouring.DefaultStepOneLevelAtATime;
        bool prevKeepGrow = WindingContouring.DefaultKeepLocalAfterGrow;
        WindingContouring.DefaultKeepLocalAboveMaxFraction = keepLocal;
        WindingContouring.DefaultStepOneLevelAtATime = stepOne;
        if (keepLocalAfterGrow.HasValue)
            WindingContouring.DefaultKeepLocalAfterGrow = keepLocalAfterGrow.Value;
        WindingContouring.LastRefinementStats = null;
        DMesh3 result = null;
        try {
            var repair = new MeshRobustRepair(new DMesh3(mesh)) { SafeRounding = on };
            var sw = Stopwatch.StartNew();
            bool ok;
            try {
                ok = repair.Apply();
            } catch (Exception e) {
                row["verdict"] = "exception";
                row["message"] = e.GetType().Name + ": " + e.Message;
                row["total_ms"] = sw.ElapsedMilliseconds;
                Emit(row);
                return null;
            }
            row["total_ms"] = sw.ElapsedMilliseconds;
            row["apply"] = ok;
            row["path"] = repair.ResultPath.ToString();
            row["reason"] = repair.ResultReason;
            row["exact_reason"] = repair.ExactResolveReason;
            row["exact_rounds"] = repair.ExactResolveRoundsUsed;
            foreach (var kv in repair.PhaseMilliseconds)
                row["ms_" + kv.Key.Replace('.', '_')] = kv.Value;
            double frame = repair.LastFrameScale;
            row["frame_scale"] = frame;
            Rounding(row, "resolve", repair.ExactResolveRounding, diag, frame);
            Rounding(row, "separated", repair.SeparatedRounding, diag, frame);
            if (protoLabel != null) {
                if (!double.IsNaN(repair.RepairVolumeIoU))
                    row["repair_iou"] = repair.RepairVolumeIoU;
                var stats = WindingContouring.LastRefinementStats;
                if (stats != null) {
                    row["used_global"] = stats.UsedGlobalFallback;
                    row["kept_local_after_grow"] = stats.KeptLocalAfterGrow;
                    row["coarse_cells"] = stats.CoarseSurfaceCells;
                    row["init_local_frac"] = stats.InitialLocalFraction;
                    row["final_local_frac"] = stats.FinalLocalFraction;
                    row["refine_factor"] = stats.RefineFactor;
                    row["coarse_depth"] = stats.CoarseDepth;
                    row["final_depth"] = stats.FinalDepth;
                    row["refine_steps"] = stats.RefineSteps;
                    row["grow_rounds"] = stats.GrowRounds;
                    row["raw_tris"] = stats.RawContourTriangles;
                    row["transition_errors"] = stats.TransitionErrors;
                    row["dc_non_manifold"] = stats.NonManifoldTriangles;
                    foreach (var kv in stats.PhaseMilliseconds)
                        row["dc_" + kv.Key.Replace('.', '_') + "_ms"] = kv.Value;
                }
            }
            result = repair.Mesh;
            row["tris_out"] = result?.TriangleCount ?? 0;
            string notClean = result == null || result.TriangleCount == 0 ? "empty" : MeshRobustRepair.NotCleanReason(result, true);
            row["not_clean"] = notClean;
            row["verdict"] = !ok ? "failed" : notClean == "" ? "clean" : "not clean";
            if (baselineMesh != null && baselineMesh.TriangleCount > 0 && result != null && result.TriangleCount > 0) {
                if (MeshesBitIdentical(baselineMesh, result)) {
                    row["hausdorff_ms"] = 0L;
                    row["hausdorff_ok"] = true;
                    row["hausdorff_converged"] = true;
                    row["hausdorff_lo"] = 0.0;
                    row["hausdorff_hi"] = 0.0;
                    row["hausdorff_rel"] = 0.0;
                } else {
                    var hd = new MeshHausdorffDistance(baselineMesh, result) {
                        Symmetric = true,
                        RelativeTolerance = 1e-4,
                        PatchBound = true,
                        MaxSubdivisions = 5000000
                    };
                    var swH = Stopwatch.StartNew();
                    bool hdOk = hd.Compute();
                    row["hausdorff_ms"] = swH.ElapsedMilliseconds;
                    row["hausdorff_ok"] = hdOk;
                    row["hausdorff_converged"] = hd.Converged;
                    row["hausdorff_lo"] = hd.LowerBound;
                    row["hausdorff_hi"] = hd.UpperBound;
                    row["hausdorff_rel"] = (diag > 0 && !double.IsInfinity(diag)) ? hd.UpperBound / diag : double.NaN;
                }
            }
            Emit(row);
            return result;
        } finally {
            WindingContouring.DefaultKeepLocalAboveMaxFraction = prevKeep;
            WindingContouring.DefaultStepOneLevelAtATime = prevStep;
            WindingContouring.DefaultKeepLocalAfterGrow = prevKeepGrow;
        }
    }

    static void Rounding(Dictionary<string, object> row, string name, MeshRoundingRepair r, double diag, double frame)
    {
        if (r == null)
            return;
        row[name + "_clean"] = r.IsClean;
        row[name + "_intersections"] = r.RemainingIntersections;
        row[name + "_degenerate"] = r.RemainingDegenerate;
        row[name + "_contacts"] = r.RemainingFalseContacts;
        double drift = r.MaxDrift / frame;            // (in the caller's units)
        row[name + "_drift"] = drift;
        row[name + "_drift_rel"] = diag > 0 ? drift / diag : double.NaN;
        row[name + "_removed_tris"] = r.RemovedTriangles;
        row[name + "_limit"] = r.EvaluationLimitReached;
    }

    static void Emit(Dictionary<string, object> row)
    {
        // (NaN and infinities as strings: JSON has no literal for them)
        var o = row.ToDictionary(kv => kv.Key, kv => kv.Value is double d && (double.IsNaN(d) || double.IsInfinity(d)) ? (object)d.ToString(ci) : kv.Value);
        Console.WriteLine(JsonSerializer.Serialize(o));
    }
}
