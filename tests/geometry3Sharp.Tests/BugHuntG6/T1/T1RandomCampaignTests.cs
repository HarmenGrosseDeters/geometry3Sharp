using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T1
{
    /// <summary>
    /// Step 2 seeded random campaign for Bug Hunt Wave T1 (issue #3930 comment 8068949601).
    /// Runs ~1,260 deterministic seeded calls across all T1 algorithms and option combinations
    /// using the upgraded T1IndependentOracle (two-sided 10-pt/tri surface distance, per-part
    /// and total volumes, exact BigInteger intersection scan with no 4,000-triangle skip, and
    /// exact solid-angle winding multiplicity).
    /// Every anomaly logs its exact seed, option set, status/flags, and oracle measurement.
    /// Known T1 findings (F01..F09, C1) are tagged separately so genuinely new causes stand out.
    /// </summary>
    public class T1RandomCampaignTests
    {
        readonly ITestOutputHelper output;
        public T1RandomCampaignTests(ITestOutputHelper output) { this.output = output; }

        static void LogSummary(ITestOutputHelper output, string group, int calls, int optionCombos, int succeeded, int refused, int knownHits, List<string> anomalies, TimeSpan elapsed)
        {
            output.WriteLine($"=== {group}: calls={calls}, optionCombos={optionCombos}, ok={succeeded}, refused={refused}, knownTagged={knownHits}, NEW_ANOMALIES={anomalies.Count}, elapsed={elapsed.TotalSeconds:F1}s ===");
            foreach (string a in anomalies.Take(60))
                output.WriteLine("  " + a);
            if (anomalies.Count > 60)
                output.WriteLine($"  ... ({anomalies.Count - 60} more anomalies truncated)");
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void Campaign_01_MeshRobustRepair_260Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optionTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, knownHits = 0;

            for (int seed = 1000; seed < 1260; ++seed) {
                calls++;
                var sc = T1RandomGenerator.BuildSolidRepairCase(seed);
                var work = new DMesh3(sc.DamagedInput);
                var r = new MeshRobustRepair(work) { SolidifyResolution = 48, WrapRelativeAlpha = 40, WrapRelativeOffset = 400 };
                int optIdx = seed % 22;
                string optTag;
                switch (optIdx) {
                    case 0: optTag = "default"; break;
                    case 1: r.CheckLostComponents = true; r.RepairLostSurface = true; optTag = "CheckLost+RepairLostSurf"; break;
                    case 2: r.KeepExactOnLoss = true; r.AcceptInputAsGiven = true; optTag = "KeepExact+AcceptGiven"; break;
                    case 3: r.KeepExactOnLoss = true; r.AcceptInputAsGiven = false; optTag = "KeepExact+NoAcceptGiven"; break;
                    case 4: r.ResolveOpenInputs = true; r.ResolveLostParts = true; optTag = "ResolveOpen+ResolveLost"; break;
                    case 5: r.ResolveOpenInputs = true; r.ResolveLostParts = false; optTag = "ResolveOpen+NoResolveLost"; break;
                    case 6: r.RawInputReference = true; r.CheckInsideOut = true; optTag = "RawRef+CheckInsideOut"; break;
                    case 7: r.RawInputReference = true; r.RefuseFilledHollows = false; optTag = "RawRef+NoRefuseHollow"; break;
                    case 8: r.RefuseFilledHollows = true; r.CheckInsideOut = true; optTag = "RefuseHollow+CheckInsideOut"; break;
                    case 9: r.PassThroughCleanParts = false; r.ExactResolve = true; optTag = "NoPassThrough+ExactRes"; break;
                    case 10: r.PassThroughCleanParts = false; r.ExactResolve = false; optTag = "NoPassThrough+NoExactRes"; break;
                    case 11: r.ExactResolve = false; r.AlphaWrapFallback = false; optTag = "NoExactRes+NoWrap"; break;
                    case 12: r.ExactResolve = true; r.AlphaWrapFallback = false; optTag = "ExactRes+NoWrap"; break;
                    case 13: r.RefuseWrapMissingVolume = true; r.WrapLostPartRetry = true; optTag = "RefuseWrapMiss+WrapRetry"; break;
                    case 14: r.WrapInput = MeshRobustRepair.InputWraps.None; optTag = "WrapInput=None"; break;
                    case 15: r.WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles; optTag = "WrapInput=SurfaceFiles"; break;
                    case 16: r.WrapInput = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures; optTag = "WrapInput=SurfAndFail"; break;
                    case 17: r.AlphaWrapSharpFeatures = true; r.AlphaWrapSharpFeaturesOnSoups = true; optTag = "SharpFeat+Soups"; break;
                    case 18: r.CheckSelfIntersections = true; r.MeasureLostArea = true; r.MeasureAddedSurface = true; optTag = "MeasureLost+Added"; break;
                    case 19: r.MarkLostSurface = false; r.CheckInsideOut = true; optTag = "NoMarkLost+CheckInsideOut"; break;
                    case 20: r.ResolveLostParts = false; r.AcceptInputAsGiven = false; optTag = "NoResolveLost+NoAcceptGiven"; break;
                    default: r.SolidifyResolution = 64; r.RepairLostSurface = true; r.CheckInsideOut = true; optTag = "Res64+RepairLost+CheckIO"; break;
                }
                optionTags.Add(optTag);

                bool ok;
                try {
                    ok = r.Apply();
                } catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    continue;
                }

                if (!ok) {
                    refused++;
                    continue;
                }
                succeeded++;

                // Check invariants that MUST ALWAYS hold when MeshRobustRepair.Apply() returns true:
                // 1. ResultReason == ""
                if (!string.IsNullOrEmpty(r.ResultReason)) {
                    anomalies.Add($"[REASON] seed={seed} opt={optTag} path={r.ResultPath} Apply=true but ResultReason='{r.ResultReason}' desc={sc.Description}");
                    continue;
                }
                // 2. ClosedManifold
                string cm = T1IndependentOracle.ClosedManifold(r.Mesh);
                if (cm != "") {
                    anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} path={r.ResultPath} losses={r.ResultLosses} cm='{cm}' desc={sc.Description}");
                    continue;
                }
                // 3. Exact intersections (NO 4,000-triangle skip!)
                var si = T1IndependentOracle.CheckExactIntersections(r.Mesh);
                if (si.ZeroAreaTriangles > 0 || si.TotalIntersections > 0) {
                    anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} path={r.ResultPath} losses={r.ResultLosses} tris={r.Mesh.TriangleCount} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={sc.Description}");
                    continue;
                }

                // Skip surface/volume comparison ONLY when WrapInput explicitly thickened a file (documented ThickenedSurface)
                if ((r.ResultLosses & MeshRobustRepair.Losses.ThickenedSurface) != 0 && r.ResultPath == MeshRobustRepair.ResultPaths.AlphaWrap)
                    continue;

                // Choose stage-specific MethodLimit
                double diag = T1IndependentOracle.Bounds(sc.CleanReference).diag;
                T1IndependentOracle.MethodLimit lim;
                if (r.ResultPath == MeshRobustRepair.ResultPaths.PassThrough) {
                    lim = T1IndependentOracle.MethodLimits.ExactInputOrCut("Robust.PassThrough", diag);
                } else if (r.ResultPath == MeshRobustRepair.ResultPaths.Repair) {
                    lim = T1IndependentOracle.MethodLimits.AutoRepair(diag, postRepairCleanup: true, holeSagittaBound: sc.CurvedHoleSagitta);
                } else if (r.ResultPath == MeshRobustRepair.ResultPaths.ExactResolve) {
                    lim = T1IndependentOracle.MethodLimits.ExactResolve(diag, diag, holeSagittaBound: sc.CurvedHoleSagitta);
                } else if (r.ResultPath == MeshRobustRepair.ResultPaths.Solidify) {
                    double cell = (r.Solidify != null && r.Solidify.UsedCellSize > 0) ? r.Solidify.UsedCellSize : diag / r.SolidifyResolution;
                    lim = T1IndependentOracle.MethodLimits.GridSolidify("Robust.Solidify", cell, diag, isMarchingCubes: false, requireExactComponents: !sc.HasNarrowGap);
                } else {
                    double off = (r.AlphaWrap != null && r.AlphaWrap.UsedOffset > 0) ? r.AlphaWrap.UsedOffset : diag / r.WrapRelativeOffset;
                    double alp = (r.AlphaWrap != null && r.AlphaWrap.UsedAlpha > 0) ? r.AlphaWrap.UsedAlpha : diag / r.WrapRelativeAlpha;
                    lim = T1IndependentOracle.MethodLimits.AlphaWrap(off, alp, diag, r.AlphaWrapSimplified);
                }
                // Loose triangles or opposite duplicates shouldn't change expected clean solid;
                // doubled part (same orientation) creates winding=2 in raw input (RawInputReference accepts doubled/raw winding)
                if (sc.HasDoubledPart) continue;

                var sd = T1IndependentOracle.SurfaceDistanceBothWays(sc.CleanReference, r.Mesh);
                string pv = T1IndependentOracle.ComparePartVolumes(sc.CleanReference, r.Mesh, lim);
                string wd = T1IndependentOracle.CompareWindingProbes(sc.CleanReference, r.Mesh, 100, seed + 50000, lim.WindingMargin, true);
                bool distBad = sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit;

                if (distBad || pv != "" || wd != "") {
                    // Tag known C1 (2+ open parts with mixed orientation losing a part)
                    if (sc.HasMixedOpenOrientation && (r.ResultPath == MeshRobustRepair.ResultPaths.Solidify || (r.ResultLosses & MeshRobustRepair.Losses.OuterSurface) != 0)) {
                        knownHits++;
                        continue;
                    }
                    // Tag known hollow filled when RefuseFilledHollows=false (documented opt-out)
                    if (sc.HasHollow && !r.RefuseFilledHollows && sd.LostMax > lim.LostDistLimit && sd.AddedMax <= lim.AddedDistLimit) {
                        knownHits++;
                        continue;
                    }
                    anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                        "[GEOM] seed={0} opt={1} path={2} losses={3} lost={4:G4}/{5:G4} added={6:G4}/{7:G4} pv='{8}' wd='{9}' desc={10}",
                        seed, optTag, r.ResultPath, r.ResultLosses, sd.LostMax, lim.LostDistLimit, sd.AddedMax, lim.AddedDistLimit, pv, wd, sc.Description));
                }
            }

            sw.Stop();
            LogSummary(output, "MeshRobustRepair", calls, optionTags.Count, succeeded, refused, knownHits, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void Campaign_02_MeshAutoRepair_160Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optionTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, knownHits = 0;

            for (int seed = 2000; seed < 2160; ++seed) {
                calls++;
                var sc = T1RandomGenerator.BuildSolidRepairCase(seed);
                // Ensure valid mesh without default +Y vertex normals (avoid re-triggering known F03!)
                var work = new DMesh3(sc.DamagedInput, false, false, false, false);
                var ar = new MeshAutoRepair(work);
                int optIdx = seed % 16;
                string optTag;
                switch (optIdx) {
                    case 0: ar.PostRepairCleanup = true; optTag = "default+cleanup"; break;
                    case 1: ar.PostRepairCleanup = false; optTag = "default+noCleanup"; break;
                    case 2: ar.HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa; ar.PostRepairCleanup = true; optTag = "Liepa+cleanup"; break;
                    case 3: ar.HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa; ar.PostRepairCleanup = false; optTag = "Liepa+noCleanup"; break;
                    case 4: ar.RemoveMode = MeshAutoRepair.RemoveModes.Interior; ar.PostRepairCleanup = true; optTag = "Interior+cleanup"; break;
                    case 5: ar.RemoveMode = MeshAutoRepair.RemoveModes.Interior; ar.HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa; ar.PostRepairCleanup = true; optTag = "Interior+Liepa"; break;
                    case 6: ar.RemoveMode = MeshAutoRepair.RemoveModes.Occluded; ar.PostRepairCleanup = true; optTag = "Occluded+cleanup"; break;
                    case 7: ar.RemoveMode = MeshAutoRepair.RemoveModes.Occluded; ar.HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa; ar.PostRepairCleanup = true; optTag = "Occluded+Liepa"; break;
                    case 8: ar.ToleranceMode = MeshAutoRepair.ToleranceModes.Absolute; ar.PostRepairCleanup = true; optTag = "Absolute+cleanup"; break;
                    case 9: ar.ToleranceMode = MeshAutoRepair.ToleranceModes.Absolute; ar.HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa; optTag = "Absolute+Liepa"; break;
                    case 10: ar.ErosionIterations = 0; ar.PostRepairCleanup = true; optTag = "Erosion0+cleanup"; break;
                    case 11: ar.ErosionIterations = 0; ar.HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa; optTag = "Erosion0+Liepa"; break;
                    case 12: ar.RemoveMode = MeshAutoRepair.RemoveModes.Interior; ar.ToleranceMode = MeshAutoRepair.ToleranceModes.Absolute; ar.PostRepairCleanup = true; optTag = "Interior+Abs"; break;
                    case 13: ar.RemoveMode = MeshAutoRepair.RemoveModes.Occluded; ar.ErosionIterations = 0; ar.PostRepairCleanup = true; optTag = "Occluded+Erosion0"; break;
                    case 14: ar.RemoveMode = MeshAutoRepair.RemoveModes.None; ar.ErosionIterations = 3; ar.PostRepairCleanup = true; optTag = "Erosion3+cleanup"; break;
                    default: ar.RemoveMode = MeshAutoRepair.RemoveModes.Interior; ar.PostRepairCleanup = false; optTag = "Interior+noCleanup"; break;
                }
                optionTags.Add(optTag);

                bool ok;
                try {
                    ok = ar.Apply();
                } catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    continue;
                }
                if (!ok || ar.Mesh == null || ar.Mesh.TriangleCount == 0) {
                    // Tag known F08 (inverted + Occluded deletes cube)
                    if (ar.RemoveMode == MeshAutoRepair.RemoveModes.Occluded && sc.HasAnyInvertedPart) {
                        knownHits++;
                        continue;
                    }
                    refused++;
                    continue;
                }
                if (!ar.Mesh.IsClosed()) {
                    refused++;
                    continue;
                }
                succeeded++;

                // MeshAutoRepair documents orienting every component outward (so hollows become outward solid),
                // and not removing self-intersections or loose triangles; still check manifoldness, exact SI, and geometry!
                string cm = T1IndependentOracle.ClosedManifold(ar.Mesh);
                if (cm != "") {
                    anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} cm='{cm}' desc={sc.Description}");
                    continue;
                }

                // Check exact intersections (note: MeshAutoRepair docs say it does not remove pre-existing SI,
                // so flag crossings specifically on inputs without doubled parts/loose tris/opposite dups)
                if (!sc.HasDoubledPart && !sc.HasLooseTriangles && !sc.HasDuplicateTriangles) {
                    var si = T1IndependentOracle.CheckExactIntersections(ar.Mesh);
                    if (si.TotalIntersections > 0 || (ar.PostRepairCleanup && si.ZeroAreaTriangles > 0)) {
                        anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} tris={ar.Mesh.TriangleCount} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={sc.Description}");
                    }
                }

                // Check geometry when no hollow (since MeshAutoRepair docs explicitly say it flips hollows outward)
                // and no loose triangles/doubled parts
                if (!sc.HasHollow && !sc.HasLooseTriangles && !sc.HasDoubledPart && !sc.HasDuplicateTriangles) {
                    double diag = T1IndependentOracle.Bounds(sc.CleanReference).diag;
                    var lim = T1IndependentOracle.MethodLimits.AutoRepair(diag, ar.EffectiveRepairTolerance, ar.EffectiveMinEdgeLength, ar.PostRepairCleanup, sc.CurvedHoleSagitta);
                    var sd = T1IndependentOracle.SurfaceDistanceBothWays(sc.CleanReference, ar.Mesh);
                    string pv = T1IndependentOracle.ComparePartVolumes(sc.CleanReference, ar.Mesh, lim);
                    string wd = T1IndependentOracle.CompareWindingProbes(sc.CleanReference, ar.Mesh, 80, seed + 50000, lim.WindingMargin, true);
                    if (sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit || pv != "" || wd != "") {
                        // Tag known F08 (Occluded/Interior + inverted part)
                        if (ar.RemoveMode != MeshAutoRepair.RemoveModes.None && sc.HasAnyInvertedPart) {
                            knownHits++;
                            continue;
                        }
                        anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                            "[GEOM] seed={0} opt={1} lost={2:G4}/{3:G4} added={4:G4}/{5:G4} pv='{6}' wd='{7}' desc={8}",
                            seed, optTag, sd.LostMax, lim.LostDistLimit, sd.AddedMax, lim.AddedDistLimit, pv, wd, sc.Description));
                    }
                }
            }

            sw.Stop();
            LogSummary(output, "MeshAutoRepair", calls, optionTags.Count, succeeded, refused, knownHits, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void Campaign_03_MeshWindingNumberSolidify_160Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optionTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, knownHits = 0;

            for (int seed = 3000; seed < 3160; ++seed) {
                calls++;
                var sc = T1RandomGenerator.BuildSolidRepairCase(seed);
                var s = new MeshWindingNumberSolidify(new DMesh3(sc.DamagedInput));
                int optIdx = seed % 16;
                bool isMC = false;
                string optTag;
                switch (optIdx) {
                    case 0: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = true; s.GridResolution = 48; optTag = "DC+Adapt+48"; break;
                    case 1: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = false; s.GridResolution = 40; optTag = "DC+Full+40"; break;
                    case 2: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = true; s.UseExactWinding = true; s.GridResolution = 48; optTag = "DC+Adapt+ExactW+48"; break;
                    case 3: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = false; s.UseExactWinding = true; s.GridResolution = 40; optTag = "DC+Full+ExactW+40"; break;
                    case 4: s.Method = MeshWindingNumberSolidify.Methods.MarchingCubes; s.GridResolution = 40; isMC = true; optTag = "MC+40"; break;
                    case 5: s.Method = MeshWindingNumberSolidify.Methods.MarchingCubes; s.UseExactWinding = true; s.GridResolution = 40; isMC = true; optTag = "MC+ExactW+40"; break;
                    case 6: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = true; s.MaxRefineLevels = 0; s.GridResolution = 48; optTag = "DC+Adapt+Ref0"; break;
                    case 7: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = true; s.MaxRefineLevels = 2; s.GridResolution = 32; optTag = "DC+Adapt+Ref2+32"; break;
                    case 8: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = true; s.RetryOnSelfIntersections = false; s.GridResolution = 48; optTag = "DC+Adapt+NoRetrySI"; break;
                    case 9: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = true; s.MinVolumeIoU = 0; s.GridResolution = 48; optTag = "DC+Adapt+IoU0"; break;
                    case 10: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = false; s.UseExactWinding = true; s.MaxRefineLevels = 1; s.GridResolution = 32; optTag = "DC+Full+ExactW+Ref1"; break;
                    case 11: s.Method = MeshWindingNumberSolidify.Methods.MarchingCubes; s.RetryOnSelfIntersections = false; s.GridResolution = 40; isMC = true; optTag = "MC+NoRetrySI"; break;
                    case 12: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = true; s.FastWindingBeta = 2.0; s.GridResolution = 48; optTag = "DC+Adapt+Beta2"; break;
                    case 13: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = true; s.UseExactWinding = true; s.MinVolumeIoU = 0; s.GridResolution = 48; optTag = "DC+ExactW+IoU0"; break;
                    case 14: s.Method = MeshWindingNumberSolidify.Methods.MarchingCubes; s.UseExactWinding = true; s.MinVolumeIoU = 0; s.GridResolution = 40; isMC = true; optTag = "MC+ExactW+IoU0"; break;
                    default: s.Method = MeshWindingNumberSolidify.Methods.DualContouring; s.Adaptive = true; s.GridResolution = 64; optTag = "DC+Adapt+64"; break;
                }
                optionTags.Add(optTag);

                bool ok;
                try {
                    ok = s.Compute();
                } catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    continue;
                }
                if (!ok) {
                    refused++;
                    continue;
                }
                succeeded++;

                if (s.Result == null || s.Result.TriangleCount == 0) {
                    anomalies.Add($"[EMPTY] seed={seed} opt={optTag} Compute=true with 0 tris reason='{s.ResultReason}' desc={sc.Description}");
                    continue;
                }
                string cm = T1IndependentOracle.ClosedManifold(s.Result);
                if (cm != "") {
                    anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} cm='{cm}' desc={sc.Description}");
                    continue;
                }
                if (s.RetryOnSelfIntersections) {
                    var si = T1IndependentOracle.CheckExactIntersections(s.Result);
                    if (si.ZeroAreaTriangles > 0 || si.TotalIntersections > 0) {
                        anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} tris={s.Result.TriangleCount} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={sc.Description}");
                        continue;
                    }
                }

                // Features below cell size (thin parts, narrow gaps) are documented as lost in Solidify
                if (sc.HasThinPart || sc.HasNarrowGap || sc.HasDoubledPart)
                    continue;

                double diag = T1IndependentOracle.Bounds(sc.CleanReference).diag;
                var lim = T1IndependentOracle.MethodLimits.GridSolidify("Solidify", s.UsedCellSize, diag, isMarchingCubes: isMC, requireExactComponents: true);
                if (sc.CurvedHoleSagitta > lim.LostDistLimit) {
                    lim.LostDistLimit = sc.CurvedHoleSagitta;
                    lim.AddedDistLimit = sc.CurvedHoleSagitta;
                }
                var sd = T1IndependentOracle.SurfaceDistanceBothWays(sc.CleanReference, s.Result);
                string pv = T1IndependentOracle.ComparePartVolumes(sc.CleanReference, s.Result, lim);
                string wd = T1IndependentOracle.CompareWindingProbes(sc.CleanReference, s.Result, 80, seed + 50000, lim.WindingMargin, true);
                if (sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit || pv != "" || wd != "") {
                    // Tag known C1 (mixed open orientation) or small sphere below 2*cell
                    if (sc.HasMixedOpenOrientation) {
                        knownHits++;
                        continue;
                    }
                    anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                        "[GEOM] seed={0} opt={1} cell={2:G4} lost={3:G4}/{4:G4} added={5:G4}/{6:G4} pv='{7}' wd='{8}' desc={9}",
                        seed, optTag, s.UsedCellSize, sd.LostMax, lim.LostDistLimit, sd.AddedMax, lim.AddedDistLimit, pv, wd, sc.Description));
                }
            }

            sw.Stop();
            LogSummary(output, "MeshWindingNumberSolidify", calls, optionTags.Count, succeeded, refused, knownHits, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void Campaign_04_MeshPostRepairCleanup_100Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optionTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, knownHits = 0;

            for (int seed = 4000; seed < 4100; ++seed) {
                calls++;
                var sc = T1RandomGenerator.BuildSolidRepairCase(seed);
                // Focus on closed scenes (with optional inverted parts, opposite duplicates, thin plates, hollows, rotated, UTM)
                DMesh3 work = new DMesh3(sc.CleanReference);
                var rng = new Random(seed + 777);
                var tags = new List<string>();
                if (rng.NextDouble() < 0.4) { work.ReverseOrientation(); tags.Add("invAll"); }
                if (rng.NextDouble() < 0.35) {
                    // Inject two-sided duplicate pair on an existing triangle (shared vertices: Wait, DMesh3 rejects duplicate edge, use fresh verts or flip)
                    // Instead inject a needle edge by splitting an edge near a vertex
                    var eids = work.EdgeIndices().ToList();
                    int eid = eids[rng.Next(eids.Count)];
                    Index2i ev = work.GetEdgeV(eid);
                    Vector3d a = work.GetVertex(ev.a), b = work.GetVertex(ev.b);
                    if (work.SplitEdge(eid, out DMesh3.EdgeSplitInfo sp) == MeshResult.Ok) {
                        double frac = rng.NextDouble() < 0.5 ? 1e-5 : 1e-4;
                        work.SetVertex(sp.vNew, a + frac * (b - a));
                        tags.Add($"needle({frac:E0})");
                    }
                }

                var cl = new MeshPostRepairCleanup(work);
                int optIdx = seed % 10;
                string optTag;
                switch (optIdx) {
                    case 0: optTag = "default"; break;
                    case 1: cl.MaxAspectRatio = 100; cl.MaxCollapseDisplacement = 1e-3; optTag = "AR100+Disp1e-3"; break;
                    case 2: cl.MaxAspectRatio = 500; cl.MaxCollapseDisplacement = 1e-4; optTag = "AR500+Disp1e-4"; break;
                    case 3: cl.MaxAspectRatio = 2000; cl.CreaseAngleDeg = 5; optTag = "AR2000+Crease5"; break;
                    case 4: cl.MaxAspectRatio = 2000; cl.CreaseAngleDeg = 60; optTag = "AR2000+Crease60"; break;
                    case 5: cl.FoldAngleDeg = 160; cl.MaxPasses = 5; optTag = "Fold160+Pass5"; break;
                    case 6: cl.FoldAngleDeg = 179; cl.MaxPasses = 20; optTag = "Fold179+Pass20"; break;
                    case 7: cl.MaxCollapseDisplacement = 1e-5; optTag = "Disp1e-5"; break;
                    case 8: cl.MaxCollapseDisplacement = 0; optTag = "DispUnbounded"; break;
                    default: cl.ReferenceDiagonal = T1IndependentOracle.Bounds(work).diag; optTag = "ExplicitRefDiag"; break;
                }
                optionTags.Add(optTag);

                try {
                    cl.Apply();
                } catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    continue;
                }
                succeeded++;

                string cm = T1IndependentOracle.ClosedManifold(cl.Mesh);
                if (cm != "") {
                    anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} cm='{cm}' tags={string.Join(",", tags)} desc={sc.Description}");
                    continue;
                }
                var si = T1IndependentOracle.CheckExactIntersections(cl.Mesh);
                if (si.TotalIntersections > 0) {
                    anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) tags={string.Join(",", tags)} desc={sc.Description}");
                    continue;
                }

                // Skip surface/volume check if MaxCollapseDisplacement==0 (explicitly unbounded)
                if (cl.MaxCollapseDisplacement <= 0) continue;

                double diag = T1IndependentOracle.Bounds(sc.CleanReference).diag;
                var lim = T1IndependentOracle.MethodLimits.PostRepairCleanup(diag, cl.MaxCollapseDisplacement);
                var sd = T1IndependentOracle.SurfaceDistanceBothWays(sc.CleanReference, cl.Mesh);
                string pv = T1IndependentOracle.ComparePartVolumes(sc.CleanReference, cl.Mesh, lim);
                string wd = T1IndependentOracle.CompareWindingProbes(sc.CleanReference, cl.Mesh, 80, seed + 50000, lim.WindingMargin, true);
                if (sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit || pv != "" || wd != "") {
                    anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                        "[GEOM] seed={0} opt={1} lost={2:G4}/{3:G4} added={4:G4}/{5:G4} pv='{6}' wd='{7}' flips={8} deg={9} tags={10} desc={11}",
                        seed, optTag, sd.LostMax, lim.LostDistLimit, sd.AddedMax, lim.AddedDistLimit, pv, wd, cl.FlippedComponents, cl.FixedDegenerate, string.Join(",", tags), sc.Description));
                }
            }

            sw.Stop();
            LogSummary(output, "MeshPostRepairCleanup", calls, optionTags.Count, succeeded, refused, knownHits, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void Campaign_05_PlanarHoleFiller_150Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var refusals = new List<string>();
            var optionTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, knownHits = 0;

            for (int seed = 5000; seed < 5150; ++seed) {
                calls++;
                var hc = T1RandomGenerator.BuildHoleCase(seed, planarOnly: true);
                DMesh3 work = new DMesh3(hc.HoledMesh);
                var loops = new MeshBoundaryLoops(work);
                if (loops.Count == 0) continue;

                var captured = new List<(int a, int b, Vector3d pa, Vector3d pb)>();
                foreach (var lp in loops.Loops)
                    captured.AddRange(T1IndependentOracle.CaptureLoopBoundaryEdges(work, lp));

                var filler = new PlanarHoleFiller(work);
                filler.SetPlane(hc.PlaneOrigin, hc.PlaneNormal);
                filler.AddFillLoops(loops.Loops);

                int optIdx = seed % 9;
                string optTag;
                switch (optIdx) {
                    case 0: optTag = "default(MaxValue)"; break;
                    case 1: filler.FillTargetEdgeLen = 0.5 * hc.PlaneBoundsSide / 4.0; optTag = "edgeLen=side/8"; break;
                    case 2: filler.FillTargetEdgeLen = 0.25 * hc.PlaneBoundsSide; optTag = "edgeLen=side/4"; break;
                    case 3: filler.FillTargetEdgeLen = 0.1 * hc.PlaneBoundsSide; optTag = "edgeLen=side/10"; break;
                    case 4: filler.FillTargetEdgeLen = 2.0 * hc.PlaneBoundsSide; optTag = "edgeLen=2*side"; break;
                    case 5: filler.MergeFillBoundary = false; optTag = "NoMerge"; break;
                    case 6: filler.FillTargetEdgeLen = 0.5 * hc.PlaneBoundsSide; filler.MergeFillBoundary = false; optTag = "edgeLen=side/2+NoMerge"; break;
                    case 7:
                        // Explicit planeX, planeY rotated in-plane
                        Vector3d px = Vector3d.Zero, py = Vector3d.Zero;
                        Vector3d.ComputeOrthogonalComplement(1, hc.PlaneNormal, ref px, ref py);
                        double a = 0.7;
                        filler.SetPlane(hc.PlaneOrigin, hc.PlaneNormal, Math.Cos(a) * px + Math.Sin(a) * py, -Math.Sin(a) * px + Math.Cos(a) * py);
                        optTag = "customXY";
                        break;
                    default: filler.FillTargetEdgeLen = 0.15 * hc.PlaneBoundsSide; optTag = "edgeLen=0.15*side"; break;
                }
                optionTags.Add(optTag);

                bool ok;
                try {
                    ok = filler.Fill();
                } catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={hc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    continue;
                }

                if (!ok) {
                    refused++;
                    refusals.Add($"[REFUSED] seed={seed} opt={optTag} loops={loops.Count} cracks={filler.OutputHasCracks} failIns={filler.FailedInsertions} failMrg={filler.FailedMerges} dropped={filler.DroppedHoleLoops} desc={hc.Description}");
                    continue;
                }
                succeeded++;

                if (!filler.MergeFillBoundary) continue;

                // When MergeFillBoundary=true and Fill() returns true:
                if (filler.OutputHasCracks || filler.FailedInsertions > 0 || filler.FailedMerges > 0 || filler.DroppedHoleLoops > 0) {
                    anomalies.Add($"[FLAGS] seed={seed} opt={optTag} Fill=true but cracks={filler.OutputHasCracks} failIns={filler.FailedInsertions} failMrg={filler.FailedMerges} dropped={filler.DroppedHoleLoops} desc={hc.Description}");
                }
                string cm = T1IndependentOracle.ClosedManifold(work);
                if (cm != "") {
                    anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} cm='{cm}' desc={hc.Description}");
                    continue;
                }
                var si = T1IndependentOracle.CheckExactIntersections(work);
                if (si.ZeroAreaTriangles > 0 || si.TotalIntersections > 0) {
                    anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={hc.Description}");
                    continue;
                }
                double diag = T1IndependentOracle.Bounds(hc.CleanReference).diag;
                var lim = T1IndependentOracle.MethodLimits.PlanarHoleFiller(diag, hc.PlaneBoundsSide);
                var sd = T1IndependentOracle.SurfaceDistanceBothWays(hc.CleanReference, work);
                string pv = T1IndependentOracle.ComparePartVolumes(hc.CleanReference, work, lim);
                string wd = T1IndependentOracle.CompareWindingProbes(hc.CleanReference, work, 80, seed + 50000, lim.WindingMargin, true);
                if (sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit || pv != "" || wd != "") {
                    anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                        "[GEOM] seed={0} opt={1} lost={2:G4}/{3:G4} added={4:G4}/{5:G4} pv='{6}' wd='{7}' desc={8}",
                        seed, optTag, sd.LostMax, lim.LostDistLimit, sd.AddedMax, lim.AddedDistLimit, pv, wd, hc.Description));
                }
            }

            sw.Stop();
            LogSummary(output, "PlanarHoleFiller", calls, optionTags.Count, succeeded, refused, knownHits, anomalies, sw.Elapsed);
            output.WriteLine($"  PlanarHoleFiller clean-planar refusals: {refusals.Count}/{calls}");
            foreach (string rf in refusals.Take(30))
                output.WriteLine("  " + rf);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void Campaign_06_MinimalAndLiepaHoleFill_200Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optionTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, knownHits = 0;

            // MinimalHoleFill: seeds 6000..6099
            for (int seed = 6000; seed < 6100; ++seed) {
                calls++;
                var hc = T1RandomGenerator.BuildHoleCase(seed, planarOnly: false);
                if (hc.IsMultiLoop) continue;
                DMesh3 work = new DMesh3(hc.HoledMesh);
                var loops = new MeshBoundaryLoops(work);
                if (loops.Count != 1) continue;
                var fill = new MinimalHoleFill(work, loops[0]);
                int optIdx = seed % 8;
                string optTag;
                switch (optIdx) {
                    case 0: optTag = "Min:default"; break;
                    case 1: fill.OptimizeDevelopability = true; optTag = "Min:OptDev"; break;
                    case 2: fill.OptimizeTriangles = true; optTag = "Min:OptTri"; break;
                    case 3: fill.OptimizeDevelopability = true; fill.OptimizeTriangles = true; optTag = "Min:OptDev+Tri"; break;
                    case 4: fill.IgnoreBoundaryTriangles = true; optTag = "Min:IgnBdry"; break;
                    case 5: fill.IgnoreBoundaryTriangles = true; fill.OptimizeDevelopability = true; optTag = "Min:IgnBdry+OptDev"; break;
                    case 6: fill.CheckFill = true; fill.DevelopabilityTolerance = 0.01; fill.OptimizeDevelopability = true; optTag = "Min:DevTol0.01"; break;
                    default: fill.CheckFill = false; optTag = "Min:NoCheckFill"; break;
                }
                optionTags.Add(optTag);

                bool ok;
                try { ok = fill.Apply(); }
                catch (Exception ex) { anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={hc.Description} -> {ex.GetType().Name}: {ex.Message}"); continue; }
                if (!ok) { refused++; continue; }
                succeeded++;

                string cm = T1IndependentOracle.ClosedManifold(work);
                if (cm != "") { anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} cm='{cm}' desc={hc.Description}"); continue; }
                if (fill.CheckFill) {
                    var fillSet = new HashSet<int>(fill.FillTriangles ?? new int[0]);
                    var si = T1IndependentOracle.CheckExactIntersections(work, fillSet.Count > 0 ? fillSet : null);
                    if (si.TotalIntersections > 0 || si.ZeroAreaTriangles > 0) {
                        anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} obstacle={hc.HasObstacle} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={hc.Description}");
                        continue;
                    }
                }
                if (!hc.HasObstacle) {
                    double diag = T1IndependentOracle.Bounds(hc.CleanReference).diag;
                    var lim = T1IndependentOracle.MethodLimits.HoleFiller("MinimalHoleFill", diag, hc.HoleSagittaBound);
                    var sd = T1IndependentOracle.SurfaceDistanceBothWays(hc.CleanReference, work);
                    if (sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit) {
                        anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                            "[GEOM] seed={0} opt={1} lost={2:G4}/{3:G4} added={4:G4}/{5:G4} desc={6}",
                            seed, optTag, sd.LostMax, lim.LostDistLimit, sd.AddedMax, lim.AddedDistLimit, hc.Description));
                    }
                }
            }

            // LiepaHoleFill: seeds 7000..7099
            for (int seed = 7000; seed < 7100; ++seed) {
                calls++;
                var hc = T1RandomGenerator.BuildHoleCase(seed, planarOnly: false);
                if (hc.IsMultiLoop) continue;
                DMesh3 work = new DMesh3(hc.HoledMesh);
                var loops = new MeshBoundaryLoops(work);
                if (loops.Count != 1) continue;
                var fill = new LiepaHoleFill(work, loops[0]);
                int optIdx = seed % 6;
                string optTag;
                switch (optIdx) {
                    case 0: optTag = "Liepa:default"; break;
                    case 1: fill.AvoidMeshIntersections = false; optTag = "Liepa:NoAvoid"; break;
                    case 2: fill.AvoidMeshIntersections = true; fill.MaxAvoidanceWork = 1000; optTag = "Liepa:AvoidWork1000"; break;
                    case 3: fill.CheckFill = false; fill.AvoidMeshIntersections = true; optTag = "Liepa:NoCheck+Avoid"; break;
                    case 4: fill.MaxLoopVertices = 100; optTag = "Liepa:MaxV100"; break;
                    default: fill.AvoidMeshIntersections = true; fill.CheckFill = true; optTag = "Liepa:Avoid+Check"; break;
                }
                optionTags.Add(optTag);

                bool ok;
                try { ok = fill.Apply(); }
                catch (Exception ex) { anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={hc.Description} -> {ex.GetType().Name}: {ex.Message}"); continue; }
                if (!ok) { refused++; continue; }
                succeeded++;

                string cm = T1IndependentOracle.ClosedManifold(work);
                if (cm != "") { anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} cm='{cm}' desc={hc.Description}"); continue; }
                if (fill.CheckFill) {
                    var fillSet = new HashSet<int>(fill.FillTriangles ?? new int[0]);
                    var si = T1IndependentOracle.CheckExactIntersections(work, fillSet.Count > 0 ? fillSet : null);
                    if (si.TotalIntersections > 0 || si.ZeroAreaTriangles > 0) {
                        anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} obstacle={hc.HasObstacle} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={hc.Description}");
                        continue;
                    }
                }
                if (!hc.HasObstacle) {
                    double diag = T1IndependentOracle.Bounds(hc.CleanReference).diag;
                    var lim = T1IndependentOracle.MethodLimits.HoleFiller("LiepaHoleFill", diag, hc.HoleSagittaBound);
                    var sd = T1IndependentOracle.SurfaceDistanceBothWays(hc.CleanReference, work);
                    if (sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit) {
                        anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                            "[GEOM] seed={0} opt={1} lost={2:G4}/{3:G4} added={4:G4}/{5:G4} desc={6}",
                            seed, optTag, sd.LostMax, lim.LostDistLimit, sd.AddedMax, lim.AddedDistLimit, hc.Description));
                    }
                }
            }

            sw.Stop();
            LogSummary(output, "Minimal+LiepaHoleFill", calls, optionTags.Count, succeeded, refused, knownHits, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void Campaign_07_SmoothedBiharmonicAutoHoleFill_250Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optionTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, knownHits = 0;

            // SmoothedHoleFill: seeds 8000..8099
            for (int seed = 8000; seed < 8100; ++seed) {
                calls++;
                var hc = T1RandomGenerator.BuildHoleCase(seed, planarOnly: false);
                if (hc.IsMultiLoop) continue;
                DMesh3 work = new DMesh3(hc.HoledMesh);
                var loops = new MeshBoundaryLoops(work);
                if (loops.Count != 1) continue;
                int loopV = loops[0].VertexCount;
                double diag = T1IndependentOracle.Bounds(work).diag;
                var fill = new SmoothedHoleFill(work, loops[0]);
                int optIdx = seed % 10;
                string optTag;
                switch (optIdx) {
                    case 0: fill.TargetEdgeLength = 0.08 * diag; optTag = "Smooth:default"; break;
                    case 1: fill.ConstrainToHoleInterior = true; fill.TargetEdgeLength = 0.08 * diag; optTag = "Smooth:Constrain"; break;
                    case 2: fill.ConstrainToHoleInterior = true; fill.RefineAndFair = true; fill.TargetEdgeLength = 0.08 * diag; optTag = "Smooth:Constrain+Fair"; break;
                    case 3: fill.KeepSurroundings = true; fill.RefineAndFair = true; fill.TargetEdgeLength = 0.08 * diag; optTag = "Smooth:Keep+Fair"; break;
                    case 4: fill.KeepSurroundings = false; fill.TargetEdgeLength = 0.1 * diag; optTag = "Smooth:NoKeep"; break;
                    case 5: fill.ConstrainToHoleInterior = true; fill.SmoothAlpha = 0.25; fill.TargetEdgeLength = 0.08 * diag; optTag = "Smooth:Constrain+A0.25"; break;
                    case 6: fill.ConstrainToHoleInterior = true; fill.SmoothAlpha = 1.0; fill.TargetEdgeLength = 0.05 * diag; optTag = "Smooth:Constrain+Fine"; break;
                    case 7: fill.KeepSurroundings = true; fill.OffsetDirection = hc.PlaneNormal; fill.OffsetDistance = 0.05 * diag; fill.TargetEdgeLength = 0.1 * diag; optTag = "Smooth:Offset"; break;
                    case 8: fill.KeepSurroundings = false; fill.RefineAndFair = true; fill.TargetEdgeLength = 0.08 * diag; optTag = "Smooth:NoKeep+Fair"; break;
                    default: fill.ConstrainToHoleInterior = true; fill.TargetEdgeLength = 0.2 * diag; optTag = "Smooth:Constrain+Coarse"; break;
                }
                optionTags.Add(optTag);

                bool ok;
                try { ok = fill.Apply(); }
                catch (Exception ex) { anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={hc.Description} -> {ex.GetType().Name}: {ex.Message}"); continue; }
                if (!ok) { refused++; continue; }
                succeeded++;

                string cm = T1IndependentOracle.ClosedManifold(work);
                if (cm != "") { anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} cm='{cm}' desc={hc.Description}"); continue; }

                // Inside-the-hole modes with OffsetDistance==0 promise no crossing/fold (SmoothedHoleFill.cs:22-24)
                bool insideChecked = (fill.KeepSurroundings || fill.ConstrainToHoleInterior) && fill.OffsetDistance == 0 && !fill.SurroundingsRemeshed;
                if (insideChecked) {
                    var fillSet = new HashSet<int>(fill.FillTriangles ?? new int[0]);
                    var si = T1IndependentOracle.CheckExactIntersections(work, fillSet.Count > 0 ? fillSet : null);
                    if (si.TotalIntersections > 0 || si.ZeroAreaTriangles > 0) {
                        // Tag known F04 (3-vertex hole in default KeepSurroundings mode)
                        if (loopV == 3 && !fill.ConstrainToHoleInterior) {
                            knownHits++;
                            continue;
                        }
                        anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} loopV={loopV} remeshed={fill.SurroundingsRemeshed} fair={fill.RefinedAndFaired} obstacle={hc.HasObstacle} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={hc.Description}");
                        continue;
                    }
                    if (fillSet.Count > 0) {
                        T1IndependentOracle.MaxFoldAngles(work, fillSet, out double maxSeam, out double maxInt, out int degE);
                        if (maxSeam > 170.5 || degE > 0) {
                            anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                                "[FOLD] seed={0} opt={1} loopV={2} maxSeam={3:F1}deg maxInt={4:F1}deg degE={5} desc={6}",
                                seed, optTag, loopV, maxSeam, maxInt, degE, hc.Description));
                        }
                    }
                }
            }

            // BiharmonicHoleFill + AutoHoleFill + SimpleHoleFiller: seeds 9000..9149
            for (int seed = 9000; seed < 9150; ++seed) {
                calls++;
                var hc = T1RandomGenerator.BuildHoleCase(seed, planarOnly: false);
                if (hc.IsMultiLoop) continue;
                DMesh3 work = new DMesh3(hc.HoledMesh);
                var loops = new MeshBoundaryLoops(work);
                if (loops.Count != 1) continue;
                double diag = T1IndependentOracle.Bounds(work).diag;
                int mod = seed % 10;
                string optTag;

                if (mod < 5) {
                    var fill = new BiharmonicHoleFill(work, loops[0]);
                    if (mod == 0) optTag = "Biharm:default";
                    else if (mod == 1) { fill.RemeshRounds = 0; optTag = "Biharm:Remesh0"; }
                    else if (mod == 2) { fill.TargetEdgeLength = 0.08 * diag; optTag = "Biharm:Edge0.08"; }
                    else if (mod == 3) { fill.RemeshRounds = 5; fill.TargetEdgeLength = 0.12 * diag; optTag = "Biharm:Remesh5"; }
                    else { fill.CheckFill = false; optTag = "Biharm:NoCheckFill"; }
                    optionTags.Add(optTag);

                    bool ok;
                    try { ok = fill.Apply(); }
                    catch (Exception ex) { anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={hc.Description} -> {ex.GetType().Name}: {ex.Message}"); continue; }
                    if (!ok) { refused++; continue; }
                    succeeded++;

                    string cm = T1IndependentOracle.ClosedManifold(work);
                    if (cm != "") { anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} cm='{cm}' desc={hc.Description}"); continue; }
                    if (fill.CheckFill) {
                        var fillSet = new HashSet<int>(fill.FillTriangles ?? new int[0]);
                        var si = T1IndependentOracle.CheckExactIntersections(work, fillSet.Count > 0 ? fillSet : null);
                        if (si.TotalIntersections > 0 || si.ZeroAreaTriangles > 0) {
                            anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} obstacle={hc.HasObstacle} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={hc.Description}");
                        }
                    }
                } else if (mod < 8) {
                    var fill = new AutoHoleFill(work, loops[0]) { TargetEdgeLength = 0.08 * diag };
                    optTag = mod == 5 ? "Auto:Edge0.08" : (mod == 6 ? "Auto:default" : "Auto:Edge0.2");
                    if (mod == 6) fill.TargetEdgeLength = 2.5;
                    else if (mod == 7) fill.TargetEdgeLength = 0.2 * diag;
                    optionTags.Add(optTag);

                    bool ok;
                    try { ok = fill.Apply(); }
                    catch (Exception ex) { anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={hc.Description} -> {ex.GetType().Name}: {ex.Message}"); continue; }
                    if (!ok) { refused++; continue; }
                    succeeded++;

                    string cm = T1IndependentOracle.ClosedManifold(work);
                    if (cm != "") { anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} used={fill.UsedFill} cm='{cm}' desc={hc.Description}"); continue; }
                    var si = T1IndependentOracle.CheckExactIntersections(work);
                    if (si.TotalIntersections > 0 || si.ZeroAreaTriangles > 0) {
                        anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} used={fill.UsedFill} obstacle={hc.HasObstacle} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={hc.Description}");
                    }
                } else {
                    // SimpleHoleFiller (topological fill, documented non-validating on non-convex/obstacles)
                    var fill = new SimpleHoleFiller(work, loops[0]);
                    optTag = "Simple:default";
                    optionTags.Add(optTag);
                    bool ok;
                    try { ok = fill.Fill(); }
                    catch (Exception ex) { anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={hc.Description} -> {ex.GetType().Name}: {ex.Message}"); continue; }
                    if (!ok) { refused++; continue; }
                    succeeded++;
                    string cm = T1IndependentOracle.ClosedManifold(work);
                    if (cm != "") { anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} cm='{cm}' desc={hc.Description}"); }
                }
            }

            sw.Stop();
            LogSummary(output, "Smoothed+Biharmonic+Auto+Simple", calls, optionTags.Count, succeeded, refused, knownHits, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void Campaign_08_OverlappingAndMixedDamage_200Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optionTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, knownHits = 0;

            // 100 MeshRobustRepair + 50 MeshWindingNumberSolidify + 50 MeshAutoRepair on overlapping/touching damaged scenes
            for (int seed = 10000; seed < 10200; ++seed) {
                calls++;
                var caseSw = Stopwatch.StartNew();
                var (damaged, cleanSolids, isCav, desc) = T1RandomGenerator.BuildOverlappingDamagedScene(seed);
                bool hasCavity = isCav.Any(c => c);
                int bucket = seed % 4;
                string optTag;
                DMesh3 result = null;
                bool checkExactSI = true;
                string stageInfo = "";

                if (bucket < 2) {
                    var r = new MeshRobustRepair(new DMesh3(damaged)) { SolidifyResolution = 48, WrapRelativeAlpha = 40, WrapRelativeOffset = 400, CancelF = () => caseSw.Elapsed.TotalSeconds > 15.0 };
                    int m = (seed / 4) % 8;
                    if (m == 0) optTag = "Robust:default";
                    else if (m == 1) { r.KeepExactOnLoss = true; optTag = "Robust:KeepExact"; }
                    else if (m == 2) { r.ResolveOpenInputs = true; optTag = "Robust:ResolveOpen"; }
                    else if (m == 3) { r.RepairLostSurface = true; r.CheckLostComponents = true; optTag = "Robust:RepairLost"; }
                    else if (m == 4) { r.CheckInsideOut = true; r.RawInputReference = true; optTag = "Robust:CheckIO+Raw"; }
                    else if (m == 5) { r.ExactResolve = false; optTag = "Robust:NoExactRes"; }
                    else if (m == 6) { r.WrapInput = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures; optTag = "Robust:WrapSurfFail"; }
                    else { r.RefuseWrapMissingVolume = true; r.WrapLostPartRetry = true; optTag = "Robust:RefuseWrapMiss"; }
                    optionTags.Add(optTag);
                    bool ok;
                    try { ok = r.Apply(); }
                    catch (Exception ex) { anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={desc} -> {ex.GetType().Name}: {ex.Message}"); continue; }
                    if (caseSw.Elapsed.TotalSeconds > 10.0)
                        anomalies.Add($"[SLOW] seed={seed} opt={optTag} ok={ok} path={r.ResultPath} reason='{r.ResultReason}' sec={caseSw.Elapsed.TotalSeconds:F1} tris={r.Mesh?.TriangleCount ?? -1} desc={desc}");
                    if (!ok) { refused++; continue; }
                    succeeded++;
                    result = r.Mesh;
                    stageInfo = $"path={r.ResultPath} losses={r.ResultLosses}";
                    if (!string.IsNullOrEmpty(r.ResultReason)) {
                        anomalies.Add($"[REASON] seed={seed} opt={optTag} {stageInfo} reason='{r.ResultReason}' desc={desc}");
                        continue;
                    }
                } else if (bucket == 2) {
                    var s = new MeshWindingNumberSolidify(new DMesh3(damaged)) { GridResolution = 48, Adaptive = (seed % 8 == 2), UseExactWinding = ((seed / 4) % 2 == 0), CancelF = () => caseSw.Elapsed.TotalSeconds > 15.0 };
                    optTag = $"Solidify:Adapt={s.Adaptive}+ExactW={s.UseExactWinding}";
                    optionTags.Add(optTag);
                    bool ok;
                    try { ok = s.Compute(); }
                    catch (Exception ex) { anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={desc} -> {ex.GetType().Name}: {ex.Message}"); continue; }
                    if (caseSw.Elapsed.TotalSeconds > 10.0)
                        anomalies.Add($"[SLOW] seed={seed} opt={optTag} ok={ok} reason='{s.ResultReason}' sec={caseSw.Elapsed.TotalSeconds:F1} desc={desc}");
                    if (!ok) { refused++; continue; }
                    succeeded++;
                    result = s.Result;
                    stageInfo = $"cell={s.UsedCellSize:G4}";
                } else {
                    var ar = new MeshAutoRepair(new DMesh3(damaged, false, false, false, false)) {
                        PostRepairCleanup = true,
                        HoleFillMode = ((seed / 4) % 2 == 0) ? MeshAutoRepair.HoleFillModes.Minimal : MeshAutoRepair.HoleFillModes.Liepa,
                        RemoveMode = ((seed / 8) % 3 == 1) ? MeshAutoRepair.RemoveModes.Interior : (((seed / 8) % 3 == 2) ? MeshAutoRepair.RemoveModes.Occluded : MeshAutoRepair.RemoveModes.None),
                        Progress = new ProgressCancel(() => caseSw.Elapsed.TotalSeconds > 15.0)
                    };
                    optTag = $"AutoRepair:{ar.HoleFillMode}+{ar.RemoveMode}";
                    optionTags.Add(optTag);
                    bool ok;
                    try { ok = ar.Apply(); }
                    catch (Exception ex) { anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={desc} -> {ex.GetType().Name}: {ex.Message}"); continue; }
                    if (!ok || ar.Mesh == null || !ar.Mesh.IsClosed()) { refused++; continue; }
                    succeeded++;
                    result = ar.Mesh;
                    checkExactSI = false; // MeshAutoRepair does not resolve pre-existing overlapping solids
                    stageInfo = "AutoRepair";
                }

                // Independent validity checks on EVERY accepted result:
                if (result == null || result.TriangleCount == 0) {
                    anomalies.Add($"[EMPTY] seed={seed} opt={optTag} {stageInfo} desc={desc}");
                    continue;
                }
                string cm = T1IndependentOracle.ClosedManifold(result);
                if (cm != "") {
                    anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} {stageInfo} cm='{cm}' desc={desc}");
                    continue;
                }
                if (checkExactSI) {
                    var si = T1IndependentOracle.CheckExactIntersections(result);
                    if (si.ZeroAreaTriangles > 0 || si.TotalIntersections > 0) {
                        anomalies.Add($"[EXACT-SI] seed={seed} opt={optTag} {stageInfo} tris={result.TriangleCount} zeroArea={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={desc}");
                        continue;
                    }
                }

                // Check for NON-BINARY or FRACTIONAL winding numbers (like w=1.75, w=2.0, w=-1.0) on result itself!
                var (lo, hi, diag) = T1IndependentOracle.Bounds(result);
                var rng = new Random(seed + 99999);
                var resComps = T1IndependentOracle.Components(result);
                var probes = new List<Vector3d>();
                foreach (var c in resComps) {
                    probes.Add(c.Center);
                    for (int k = 0; k < 10; ++k)
                        probes.Add(new Vector3d(
                            c.Min.x + rng.NextDouble() * (c.Max.x - c.Min.x),
                            c.Min.y + rng.NextDouble() * (c.Max.y - c.Min.y),
                            c.Min.z + rng.NextDouble() * (c.Max.z - c.Min.z)));
                }
                foreach (var cs in cleanSolids) {
                    var (slo, shi, _) = T1IndependentOracle.Bounds(cs);
                    probes.Add(0.5 * (slo + shi));
                }
                double margin = 0.01 * diag;
                foreach (var p in probes) {
                    if (T1IndependentOracle.BruteForceDistance(result, p) < margin) continue;
                    double w = T1IndependentOracle.Winding(result, p);
                    if (!T1IndependentOracle.IsFinite(w)) continue;
                    bool nonIntegral = Math.Abs(w - Math.Round(w)) > 0.02;
                    bool badValue = w < -0.25 || w > 1.25;
                    if (nonIntegral || badValue) {
                        // Ignore MeshAutoRepair on overlapping/hollow inputs (documented not to resolve overlaps)
                        if (bucket == 3) { knownHits++; break; }
                        anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                            "[WINDING] seed={0} opt={1} {2} w={3:F4} at ({4:G5},{5:G5},{6:G5}) comps={7} desc={8}",
                            seed, optTag, stageInfo, w, p.x, p.y, p.z, resComps.Count, desc));
                        break;
                    }
                }
            }

            sw.Stop();
            LogSummary(output, "Overlapping+MixedDamage", calls, optionTags.Count, succeeded, refused, knownHits, anomalies, sw.Elapsed);
        }
    }
}
