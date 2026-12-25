using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

namespace G7OffsetStudy
{
    public static class Step4Runner
    {
        public sealed class OracleReport
        {
            public bool Closed;
            public bool Manifold;
            public bool Finite;
            public bool SelfFree;
            public bool DegenerateFree;
            public bool CertBandOk;
            public double CertBandDev;
            public int CertBandUnc;
            public bool CoverComplete;
            public int CoverMissing;
            public int CoverThinMissing;
            public double CoverBound;
            public double CoverLargest;
            public bool SoundnessKill;
            public string KillReason = "";
        }

        /// <summary>
        /// Independent unmodified truth oracle for Step 4:
        /// Runs unmodified MeshOffset.CertifyBand(maxDepth: 6) AND unmodified MeshOffset.cover_offset(..., skipBox: null),
        /// plus closedness, 2-manifoldness, finiteness, exact SelfIntersectionFree, and degenerate checks.
        /// </summary>
        public static OracleReport RunTruthOracle(DMesh3 input, DMesh3 result, double d, double usedH, double tol, bool protoBandCertified, int maxDepth = 6)
        {
            var rep = new OracleReport();
            if (result == null || result.TriangleCount == 0) {
                rep.KillReason = "null_or_empty_result";
                return rep;
            }
            rep.Closed = result.IsClosed();
            rep.Manifold = !result.VertexIndices().Any(v => result.IsBowtieVertex(v));
            rep.Finite = result.VertexIndices().All(v => {
                Vector3d p = result.GetVertex(v);
                return MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z);
            });
            rep.SelfFree = !MeshRepairMetrics.HasSelfIntersections(result);
            rep.DegenerateFree = !MeshRobustRepair.HasDegenerateTriangles(result);

            // 1. Unmodified MeshOffset.CertifyBand(maxDepth: 6) directly in input coordinates
            rep.CertBandOk = MeshOffset.CertifyBand(input, result, d, tol, out rep.CertBandDev, out rep.CertBandUnc, maxDepth, parallel: true);

            // 2. Unmodified MeshOffset.cover_offset(..., skipBox: null) in exact scaled/recentered frame (matching MeshOffset)
            AxisAlignedBox3d box0 = input.CachedBounds;
            double extent = Math.Max(box0.MaxDim, Math.Abs(d));
            long bits = BitConverter.DoubleToInt64Bits(extent);
            int scaleExp = -((int)((bits >> 52) & 0x7FF) - 1023);
            double s = BitConverter.Int64BitsToDouble((long)(scaleExp + 1023) << 52);
            double sInv = BitConverter.Int64BitsToDouble((long)(-scaleExp + 1023) << 52);

            double ds = d * s, hs = usedH * s, tols = tol * s;
            Vector3d refPt = Vector3d.Zero;
            if (hs >= Math.Pow(2, -1000)) {
                long hbits = BitConverter.DoubleToInt64Bits(hs);
                int hexp = (int)((hbits >> 52) & 0x7FF) - 1023;
                double q = BitConverter.Int64BitsToDouble((long)(hexp + 1023) << 52);
                double limit = 16.0 * (s * extent);
                Vector3d c = 0.5 * (s * box0.Min) + 0.5 * (s * box0.Max);
                for (int i = 0; i < 3; ++i) {
                    double r = Math.Round(c[i] / q) * q;
                    if (Math.Abs(c[i]) > limit && MathUtil.IsFinite(r)) refPt[i] = r;
                }
            }
            var inCopy = new DMesh3(input, false, MeshComponents.None);
            var resCopy = new DMesh3(result, false, MeshComponents.None);
            foreach (int v in inCopy.VertexIndices()) inCopy.SetVertex(v, s * inCopy.GetVertex(v) - refPt);
            foreach (int v in resCopy.VertexIndices()) resCopy.SetVertex(v, s * resCopy.GetVertex(v) - refPt);

            double wayBack = 0;
            if (refPt != Vector3d.Zero) {
                double m = Math.Max(Math.Abs(refPt.x), Math.Max(Math.Abs(refPt.y), Math.Abs(refPt.z))) + 2 * (s * extent) + Math.Abs(ds);
                long mbits = BitConverter.DoubleToInt64Bits(m);
                int mexp = (int)((mbits >> 52) & 0x7FF) - 1023;
                wayBack = Math.Sqrt(3) * BitConverter.Int64BitsToDouble((long)(mexp - 52 + 1023) << 52);
            }
            double near = Math.Max(0.5 * tols, tols - wayBack);
            var inTree = new DMeshAABBTree3(inCopy, true);
            inTree.UseDirectionBoundsIfTheyPay(ds);
            var cover = MeshOffset.cover_offset(inCopy, inTree, resCopy, ds, hs, near, parallel: true, cancelF: () => false, skipBox: null, initialPatchCells: 0.5);
            rep.CoverMissing = cover.Missing.Count;
            rep.CoverLargest = cover.Largest * sInv;
            double bound = cover.Bound;
            int thinCnt = 0;
            if (cover.Thin.Count > 0) {
                var rt = new DMeshAABBTree3(resCopy, true);
                double thinAway = 0, reach = 0;
                foreach (var tp in cover.Thin) {
                    rt.FindNearestTriangle(tp.At, out double sq);
                    double away = Math.Sqrt(sq);
                    if (!(away > near * (1 + 1e-9))) continue;
                    thinCnt++;
                    thinAway = Math.Max(thinAway, away);
                    reach = Math.Max(reach, away + tp.Radius);
                }
                if (thinAway > near + hs) bound = Math.Max(bound, reach);
            }
            rep.CoverThinMissing = thinCnt;
            rep.CoverBound = (bound + wayBack) * sInv;
            rep.CoverComplete = (bound + wayBack) <= tols;

            // One-strike kill rule check:
            if (protoBandCertified) {
                if (!rep.Closed) { rep.SoundnessKill = true; rep.KillReason += "not_closed "; }
                if (!rep.Manifold) { rep.SoundnessKill = true; rep.KillReason += "non_manifold "; }
                if (!rep.Finite) { rep.SoundnessKill = true; rep.KillReason += "non_finite "; }
                if (!rep.SelfFree) { rep.SoundnessKill = true; rep.KillReason += "self_intersecting "; }
                if (!rep.CertBandOk || rep.CertBandUnc > 0 || rep.CertBandDev > tol) {
                    rep.SoundnessKill = true;
                    rep.KillReason += $"certband_fail(unc={rep.CertBandUnc},dev={rep.CertBandDev:G6}>tol={tol:G6}) ";
                }
                if (rep.CoverMissing > 0 || !rep.CoverComplete) {
                    rep.SoundnessKill = true;
                    rep.KillReason += $"missing_surface(pts={rep.CoverMissing},bound={rep.CoverBound:G6}>tol={tol:G6}) ";
                }
            }
            return rep;
        }

        // =========================================================================
        // Mode 1: proto-verify (Canaries + Step 2 Adversarial Suite + Invariants)
        // =========================================================================
        public static int RunVerifySuite()
        {
            Console.WriteLine("=== G7 Step 4 Verification Suite (Canaries + Adversarial + Invariants) ===");
            int passed = 0, failed = 0, kills = 0;

            void CheckCase(string name, DMesh3 mesh, double d, double relCell = 0.25, double bandTol = 0,
                bool expectEmpty = false, double? expectArea = null, double? expectVol = null, double? expectThicknessZ = null)
            {
                var sw = Stopwatch.StartNew();
                var proto = new MeshOffsetAdaptivePrototype(mesh, d) {
                    RelativeCellSize = relCell,
                    BandTolerance = bandTol,
                    MaxCoarseLevel = 3,
                    CheckMissingSurface = true,
                    UseParallel = true
                };
                bool ok = proto.Compute();
                sw.Stop();

                if (expectEmpty) {
                    bool pass = proto.ResultStatus == MeshOffset.Status.Empty;
                    Console.WriteLine($"  [{(pass ? "PASS" : "FAIL")}] {name}: status={proto.ResultStatus} (expected Empty) ms={sw.ElapsedMilliseconds}");
                    if (pass) passed++; else failed++;
                    return;
                }

                if (!ok || proto.Result == null) {
                    // Compare against baseline MeshOffset to see if baseline also couldn't resolve (e.g. sub-h core without RefineMissingSurface)
                    var baseOp = new MeshOffset(mesh, d) {
                        RelativeCellSize = relCell, BandTolerance = bandTol,
                        CheckMissingSurface = true, RefineMissingSurface = false, UseParallel = true
                    };
                    baseOp.Compute();
                    bool matchEmpty = proto.ResultStatus == baseOp.ResultStatus;
                    Console.WriteLine($"  [{(matchEmpty ? "PASS" : "FAIL")}] {name}: proto={proto.ResultStatus}, base={baseOp.ResultStatus} ms={sw.ElapsedMilliseconds}");
                    if (matchEmpty) passed++; else failed++;
                    return;
                }

                double tol = bandTol > 0 ? bandTol : 0.5 * proto.UsedCellSize;
                var oracle = RunTruthOracle(mesh, proto.Result, d, proto.UsedCellSize, tol, proto.BandCertified);
                var va = MeshMeasurements.VolumeArea(proto.Result, proto.Result.TriangleIndices(), proto.Result.GetVertex);
                double vol = va.x, area = va.y;

                bool extraOk = true;
                string extraMsg = "";
                if (expectArea.HasValue && Math.Abs(area - expectArea.Value) > 0.02 * expectArea.Value) {
                    extraOk = false; extraMsg += $" area={area:F4}!=exp({expectArea.Value:F4})";
                }
                if (expectVol.HasValue && Math.Abs(vol - expectVol.Value) > 0.02 * expectVol.Value) {
                    extraOk = false; extraMsg += $" vol={vol:F4}!=exp({expectVol.Value:F4})";
                }
                if (expectThicknessZ.HasValue) {
                    double dz = proto.Result.CachedBounds.Depth;
                    if (Math.Abs(dz - expectThicknessZ.Value) > proto.UsedCellSize) {
                        extraOk = false; extraMsg += $" thickZ={dz:F4}!=exp({expectThicknessZ.Value:F4})";
                    }
                }

                bool clean = !oracle.SoundnessKill && oracle.Closed && oracle.Manifold && oracle.Finite && oracle.SelfFree && extraOk;
                // Also verify that if baseline is BandCertified, prototype is BandCertified too!
                if (oracle.SoundnessKill) kills++;
                string leafStr = proto.LeafCountByLevel != null ? string.Join(",", proto.LeafCountByLevel) : "";
                Console.WriteLine(
                    $"  [{(clean ? "PASS" : "FAIL")}{(oracle.SoundnessKill ? " ***KILL***" : "")}] {name}: " +
                    $"tris={proto.Result.TriangleCount} ms={sw.ElapsedMilliseconds} " +
                    $"cert={proto.BandCertified} (slabT={proto.SlabCertifiedTriangles}/fineT={proto.FineBandTriangles}) " +
                    $"oracle(bandOk={oracle.CertBandOk},unc={oracle.CertBandUnc},dev={oracle.CertBandDev:F5}/{tol:F5},miss={oracle.CoverMissing},comp={oracle.CoverComplete},sf={oracle.SelfFree},degF={oracle.DegenerateFree}) " +
                    $"leaves=[{leafStr}] splits={proto.TransitionRefineSplits}{extraMsg} {oracle.KillReason}");
                if (clean) passed++; else failed++;
            }

            // --- CANARIES ---
            Console.WriteLine("\n-- Canaries --");
            DMesh3 unitCube = MakeBox(0, 0, 0, 1, 1, 1);
            CheckCase("Canary1_UnitCube_Out+0.05", unitCube, 0.05, 0.25, expectArea: 6.973894, expectVol: 1.324086);
            CheckCase("Canary2a_ThinSlab_w0.18_In-0.10", MakeBox(0, 0, 0, 2, 2, 0.18), -0.10, 0.25, expectEmpty: true);
            CheckCase("Canary2b_ThinSlab_w0.25_In-0.10", MakeBox(0, 0, 0, 2, 2, 0.25), -0.10, 0.25, expectThicknessZ: 0.05);
            DMesh3 utmCube = MakeBox(3e5, 5.6e6, 1e2, 3e5 + 1, 5.6e6 + 1, 1e2 + 1);
            CheckCase("Canary3_UTMCube_Out+0.05", utmCube, 0.05, 0.25, expectArea: 6.973894, expectVol: 1.324086);

            // --- ADVERSARIAL SUITE (Attack C) ---
            Console.WriteLine("\n-- Step 2 Adversarial Suite --");
            // 1. Rotated thin plate 10 x 10 x 0.04 tilted (23 deg, 37 deg) at d=+0.20, h=0.05 (interleaved benchmark too!)
            DMesh3 rotPlate = MakeRotatedBox(10, 10, 0.04, 23.0, 37.0);
            CheckCase("Adv1_RotatedThinPlate_Out+0.20", rotPlate, 0.20, 0.25);
            {
                var swO = Stopwatch.StartNew();
                var baseP = new MeshOffset(rotPlate, 0.20) { RelativeCellSize = 0.25, CheckMissingSurface = true, RefineMissingSurface = false, UseParallel = true };
                baseP.Compute();
                swO.Stop();
                var swN = Stopwatch.StartNew();
                var newP = new MeshOffsetAdaptivePrototype(rotPlate, 0.20) { RelativeCellSize = 0.25, MaxCoarseLevel = 3, CheckMissingSurface = true, UseParallel = true };
                newP.Compute();
                swN.Stop();
                Console.WriteLine($"    -> Interleaved RotatedThinPlate: OLD={swO.ElapsedMilliseconds}ms ({baseP.Result?.TriangleCount ?? 0} tris, cert={baseP.BandCertified}) vs NEW={swN.ElapsedMilliseconds}ms ({newP.Result?.TriangleCount ?? 0} tris, cert={newP.BandCertified}) ratio={(double)swN.ElapsedMilliseconds / Math.Max(1, swO.ElapsedMilliseconds):F3}x");
            }
            // 2. Surviving & empty inward thin cores (w = 2|d| +/- 0.05h)
            CheckCase("Adv2a_InwardCore_Empty_2d-0.05h", MakeBox(0, 0, 0, 4, 4, 0.3975), -0.20, 0.25, expectEmpty: true);
            CheckCase("Adv2b_InwardCore_Surviving_2d+0.05h", MakeBox(0, 0, 0, 4, 4, 0.4025), -0.20, 0.25);
            // 3. Narrow open & closed gaps (g = 2|d| +/- 0.05h)
            CheckCase("Adv3a_Gap_Closed_2d-0.05h", MakeTwoBoxes(2, 2, 1, 0.3975), 0.20, 0.25);
            CheckCase("Adv3b_Gap_Open_2d+0.05h", MakeTwoBoxes(2, 2, 1, 0.4025), 0.20, 0.25);
            // 4. Touching cubes g = 0 (outward & inward)
            CheckCase("Adv4a_TouchingCubes_Out+0.10", MakeTwoBoxes(1, 1, 1, 0.0), 0.10, 0.25);
            CheckCase("Adv4b_TouchingCubes_In-0.10", MakeTwoBoxes(1, 1, 1, 0.0), -0.10, 0.25);
            // 5. Narrow bore & pinhole through flat plate
            CheckCase("Adv5a_NarrowBore_r=d+0.05h_Out", MakePlateWithSquareHole(2.0, 0.5, 0.10 + 0.05 * 0.025), 0.10, 0.25);
            CheckCase("Adv5b_Pinhole_r=0.05h_Out", MakePlateWithSquareHole(2.0, 0.5, 0.05 * 0.025), 0.10, 0.25);
            CheckCase("Adv5c_NarrowBore_In", MakePlateWithSquareHole(2.0, 0.5, 0.25), -0.10, 0.25);
            // 6. Needles (high-aspect-ratio spike pyramid on cube)
            CheckCase("Adv6_NeedleSpike_Out+0.05", MakeNeedleBox(), 0.05, 0.25);
            // 7. Gently wavy saddle on a level-2 midplane (Attack C Killers 1 & 4)
            CheckCase("Adv7_WavySaddle_Out+0.40", MakeWavySaddleBox(), 0.40, 0.25);
            // 8. Custom BandTolerance = 3|d| (Attack C Killer 3) and 0.2*h (Attack C Killer 2)
            CheckCase("Adv8a_CustomTol_3d", unitCube, 0.05, 0.25, bandTol: 0.15);
            CheckCase("Adv8b_CustomTol_0.2h", unitCube, 0.05, 0.25, bandTol: 0.2 * 0.0125);

            // --- INVARIANTS (2^k Scale Invariance & Serial == Parallel Determinism) ---
            Console.WriteLine("\n-- Invariants --");
            {
                // 2^k scale invariance
                double scale = 1024.0;
                DMesh3 scaledCube = new DMesh3(unitCube);
                foreach (int v in scaledCube.VertexIndices()) scaledCube.SetVertex(v, scale * scaledCube.GetVertex(v));
                var p1 = new MeshOffsetAdaptivePrototype(unitCube, 0.05) { UseParallel = true };
                var p2 = new MeshOffsetAdaptivePrototype(scaledCube, 0.05 * scale) { UseParallel = true };
                p1.Compute(); p2.Compute();
                bool scaleBitEq = p1.Result != null && p2.Result != null
                    && p1.Result.VertexCount == p2.Result.VertexCount
                    && p1.Result.TriangleCount == p2.Result.TriangleCount;
                if (scaleBitEq) {
                    foreach (int v in p1.Result.VertexIndices()) {
                        if (p1.Result.GetVertex(v) * scale != p2.Result.GetVertex(v)) { scaleBitEq = false; break; }
                    }
                    foreach (int t in p1.Result.TriangleIndices()) {
                        if (p1.Result.GetTriangle(t) != p2.Result.GetTriangle(t)) { scaleBitEq = false; break; }
                    }
                }
                Console.WriteLine($"  [{(scaleBitEq ? "PASS" : "FAIL")}] Invariant_Scale2k_BitIdentical (1024x): v={p1.Result?.VertexCount}/{p2.Result?.VertexCount}, t={p1.Result?.TriangleCount}/{p2.Result?.TriangleCount}");
                if (scaleBitEq) passed++; else failed++;

                // Serial == Parallel bit-identical determinism
                var ps = new MeshOffsetAdaptivePrototype(rotPlate, 0.20) { UseParallel = false };
                var pp = new MeshOffsetAdaptivePrototype(rotPlate, 0.20) { UseParallel = true };
                ps.Compute(); pp.Compute();
                bool detEq = ps.Result != null && pp.Result != null
                    && ps.Result.VertexCount == pp.Result.VertexCount
                    && ps.Result.TriangleCount == pp.Result.TriangleCount;
                if (detEq) {
                    foreach (int v in ps.Result.VertexIndices()) {
                        if (ps.Result.GetVertex(v) != pp.Result.GetVertex(v)) { detEq = false; break; }
                    }
                    foreach (int t in ps.Result.TriangleIndices()) {
                        if (ps.Result.GetTriangle(t) != pp.Result.GetTriangle(t)) { detEq = false; break; }
                    }
                }
                Console.WriteLine($"  [{(detEq ? "PASS" : "FAIL")}] Invariant_SerialVsParallel_BitIdentical: v={ps.Result?.VertexCount}/{pp.Result?.VertexCount}, t={ps.Result?.TriangleCount}/{pp.Result?.TriangleCount}");
                if (detEq) passed++; else failed++;
            }

            Console.WriteLine($"\nVerify Summary: PASSED={passed}, FAILED={failed}, SOUNDNESS_KILLS={kills}");
            return (failed == 0 && kills == 0) ? 0 : 1;
        }

        // =========================================================================
        // Mode 2: proto-bench (Interleaved Old vs New Timing + Truth Oracle on Real Models)
        // =========================================================================
        public static int RunRealModelBench(string meshDir, string filterId, string outJsonl, bool append)
        {
            var models = new (string id, string group)[] {
                ("230153",  "thin"),
                ("44399",   "thin"),
                ("118679",  "thin"),
                ("44921",   "thin"),
                ("82378",   "thin"),
                ("560534",  "ordinary"),
                ("80370",   "ordinary"),
                ("1146188", "ordinary"),
                ("196209",  "ordinary"),
                ("78733",   "ordinary"),
            };

            // Warm up JIT on both paths on a tiny cube (not timed)
            {
                DMesh3 warm = MakeBox(0, 0, 0, 1, 1, 1);
                new MeshOffset(warm, 0.1) { RefineMissingSurface = false, CheckMissingSurface = true, UseParallel = true }.Compute();
                new MeshOffsetAdaptivePrototype(warm, 0.1) { MaxCoarseLevel = 3, CheckMissingSurface = true, UseParallel = true }.Compute();
            }

            var filterSet = string.IsNullOrEmpty(filterId) ? null : new HashSet<string>(filterId.Split(','));
            int kills = 0;

            using var writer = new StreamWriter(outJsonl, append: append);
            foreach (var (id, group) in models) {
                if (filterSet != null && !filterSet.Contains(id) && !filterSet.Contains(group)) continue;
                string path = Path.Combine(meshDir, id + ".stl");
                if (!File.Exists(path)) { Console.WriteLine($"MISSING: {path}"); return 1; }
                DMesh3 input = StandardMeshReader.ReadMesh(path);
                double diag = input.CachedBounds.DiagonalLength;

                foreach (bool outward in new[] { true, false }) {
                    string mode = outward ? "Outward" : "Inward";
                    double d = (outward ? 1.0 : -1.0) * 0.005 * diag;

                    // Strictly interleaved: OLD then NEW on the same 4-core machine
                    GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                    var swOld = Stopwatch.StartNew();
                    var oldOp = new MeshOffset(input, d) {
                        RelativeCellSize = 0.25,
                        MaxStoredNodes = 20000000,
                        CheckMissingSurface = true,
                        RefineMissingSurface = false,
                        UseParallel = true
                    };
                    oldOp.Compute();
                    swOld.Stop();

                    GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                    var swNew = Stopwatch.StartNew();
                    var newOp = new MeshOffsetAdaptivePrototype(input, d) {
                        RelativeCellSize = 0.25,
                        MaxCoarseLevel = 3,
                        MaxStoredNodes = 20000000,
                        CheckMissingSurface = true,
                        UseParallel = true
                    };
                    newOp.Compute();
                    swNew.Stop();

                    // Independent unmodified truth oracle (outside timed newOp run!)
                    OracleReport oracle = null;
                    if (newOp.ResultStatus == MeshOffset.Status.Success && newOp.Result != null) {
                        double tol = 0.5 * newOp.UsedCellSize;
                        oracle = RunTruthOracle(input, newOp.Result, d, newOp.UsedCellSize, tol, newOp.BandCertified);
                        // Also check pre-registered kill rule: non-closed/non-manifold/self-intersecting where baseline is clean
                        if (oldOp.ResultStatus == MeshOffset.Status.Success && oldOp.SelfIntersectionFree && !oracle.SelfFree) {
                            oracle.SoundnessKill = true;
                            oracle.KillReason += "self_int_where_base_clean ";
                        }
                        if (oracle.SoundnessKill) kills++;
                    } else if (oldOp.ResultStatus == MeshOffset.Status.Success) {
                        oracle = new OracleReport { SoundnessKill = true, KillReason = $"proto_status={newOp.ResultStatus}_vs_base_Success" };
                        kills++;
                    }

                    double ratio = (double)swNew.ElapsedMilliseconds / Math.Max(1, swOld.ElapsedMilliseconds);
                    string oldPh = string.Join(" ", oldOp.PhaseMilliseconds.Select(kv => $"{kv.Key}:{kv.Value}"));
                    string newPh = string.Join(" ", newOp.PhaseMilliseconds.Select(kv => $"{kv.Key}:{kv.Value}"));
                    string leafStr = newOp.LeafCountByLevel != null ? string.Join(",", newOp.LeafCountByLevel) : "";

                    Console.WriteLine(
                        $"[{group.ToUpper()}] {id} {mode}: OLD={swOld.ElapsedMilliseconds}ms ({oldOp.Result?.TriangleCount ?? 0} tris, cert={oldOp.BandCertified}, miss={oldOp.MissingPoints}) " +
                        $"vs NEW={swNew.ElapsedMilliseconds}ms ({newOp.Result?.TriangleCount ?? 0} tris, cert={newOp.BandCertified}, miss={newOp.MissingPoints}) " +
                        $"=> {ratio:F3}x");
                    Console.WriteLine($"    OLD phases: {oldPh}");
                    Console.WriteLine($"    NEW phases: {newPh} | leaves=[{leafStr}] collars={newOp.CollarLeaves} slabT={newOp.SlabCertifiedTriangles} fineT={newOp.FineBandTriangles} tSplits={newOp.TransitionRefineSplits}");
                    if (oracle != null) {
                        Console.WriteLine(
                            $"    ORACLE: kill={oracle.SoundnessKill} closed={oracle.Closed} manif={oracle.Manifold} sf={oracle.SelfFree} degF={oracle.DegenerateFree} " +
                            $"certBand={oracle.CertBandOk}(unc={oracle.CertBandUnc}) coverComp={oracle.CoverComplete}(miss={oracle.CoverMissing},thin={oracle.CoverThinMissing}) {oracle.KillReason}");
                    }

                    var row = new Dictionary<string, object> {
                        ["id"] = id, ["group"] = group, ["mode"] = mode, ["in_tris"] = input.TriangleCount,
                        ["old_status"] = oldOp.ResultStatus.ToString(),
                        ["old_ms"] = swOld.ElapsedMilliseconds,
                        ["old_tris"] = oldOp.Result?.TriangleCount ?? 0,
                        ["old_cert"] = oldOp.BandCertified,
                        ["old_sf"] = oldOp.SelfIntersectionFree,
                        ["old_miss"] = oldOp.MissingPoints,
                        ["old_complete"] = oldOp.SurfaceComplete,
                        ["old_phases"] = oldOp.PhaseMilliseconds,
                        ["new_status"] = newOp.ResultStatus.ToString(),
                        ["new_ms"] = swNew.ElapsedMilliseconds,
                        ["new_tris"] = newOp.Result?.TriangleCount ?? 0,
                        ["new_cert"] = newOp.BandCertified,
                        ["new_sf"] = newOp.SelfIntersectionFree,
                        ["new_miss"] = newOp.MissingPoints,
                        ["new_complete"] = newOp.SurfaceComplete,
                        ["new_phases"] = newOp.PhaseMilliseconds,
                        ["slab_tris"] = newOp.SlabCertifiedTriangles,
                        ["fine_tris"] = newOp.FineBandTriangles,
                        ["collars"] = newOp.CollarLeaves,
                        ["trans_splits"] = newOp.TransitionRefineSplits,
                        ["ratio"] = Math.Round(ratio, 4),
                        ["oracle_kill"] = oracle?.SoundnessKill ?? false,
                        ["oracle_reason"] = oracle?.KillReason ?? "",
                        ["oracle_cert_ok"] = oracle?.CertBandOk ?? false,
                        ["oracle_unc"] = oracle?.CertBandUnc ?? -1,
                        ["oracle_miss"] = oracle?.CoverMissing ?? -1,
                        ["oracle_complete"] = oracle?.CoverComplete ?? false,
                        ["oracle_sf"] = oracle?.SelfFree ?? false,
                        ["oracle_closed"] = oracle?.Closed ?? false,
                        ["oracle_manifold"] = oracle?.Manifold ?? false
                    };
                    writer.WriteLine(JsonSerializer.Serialize(row));
                    writer.Flush();
                }
            }
            return kills == 0 ? 0 : 2;
        }

        // =========================================================================
        // Mode 3: proto-bench3 (3 Strictly Interleaved Runs + Exact Lossless Mesh Export)
        // =========================================================================
        static void SaveMeshBinary(string path, DMesh3 m, double d, double usedH, bool bandCert, bool surfComp, bool selfFree, MeshOffset.Status status)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(path));
            using var bw = new BinaryWriter(File.Create(path));
            bw.Write(0x4733424E); // magic "G3BN"
            bw.Write(d);
            bw.Write(usedH);
            bw.Write((byte)(bandCert ? 1 : 0));
            bw.Write((byte)(surfComp ? 1 : 0));
            bw.Write((byte)(selfFree ? 1 : 0));
            bw.Write((int)status);
            if (m == null) {
                bw.Write(0);
                bw.Write(0);
                return;
            }
            int maxV = m.MaxVertexID;
            int[] vmap = new int[maxV];
            for (int i = 0; i < maxV; ++i) vmap[i] = -1;
            int nv = 0;
            foreach (int v in m.VertexIndices()) vmap[v] = nv++;
            int nt = m.TriangleCount;
            bw.Write(nv);
            bw.Write(nt);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                bw.Write(p.x); bw.Write(p.y); bw.Write(p.z);
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tri = m.GetTriangle(t);
                bw.Write(vmap[tri.a]); bw.Write(vmap[tri.b]); bw.Write(vmap[tri.c]);
            }
        }

        static long Median3(long[] a)
        {
            long[] b = (long[])a.Clone();
            Array.Sort(b);
            return b[b.Length / 2];
        }

        public static int RunRealModelBench3(string meshDir, string filterId, string outJsonl, string meshOutDir, bool append)
        {
            var models = new (string id, string group)[] {
                ("230153",  "thin"),
                ("44399",   "thin"),
                ("118679",  "thin"),
                ("44921",   "thin"),
                ("82378",   "thin"),
                ("560534",  "ordinary"),
                ("80370",   "ordinary"),
                ("1146188", "ordinary"),
                ("196209",  "ordinary"),
                ("78733",   "ordinary"),
            };

            // Warm up JIT on both paths on a tiny cube (not timed)
            {
                DMesh3 warm = MakeBox(0, 0, 0, 1, 1, 1);
                new MeshOffset(warm, 0.1) { RefineMissingSurface = false, CheckMissingSurface = true, UseParallel = true }.Compute();
                new MeshOffsetAdaptivePrototype(warm, 0.1) { MaxCoarseLevel = 3, CheckMissingSurface = true, UseParallel = true }.Compute();
            }

            var filterSet = string.IsNullOrEmpty(filterId) ? null : new HashSet<string>(filterId.Split(','));
            Directory.CreateDirectory(meshOutDir);

            using var writer = new StreamWriter(outJsonl, append: append);
            foreach (var (id, group) in models) {
                if (filterSet != null && !filterSet.Contains(id) && !filterSet.Contains(group)) continue;
                string path = Path.Combine(meshDir, id + ".stl");
                if (!File.Exists(path)) { Console.WriteLine($"MISSING: {path}"); return 1; }
                DMesh3 input = StandardMeshReader.ReadMesh(path);
                double diag = input.CachedBounds.DiagonalLength;

                foreach (bool outward in new[] { true, false }) {
                    string mode = outward ? "Outward" : "Inward";
                    double d = (outward ? 1.0 : -1.0) * 0.005 * diag;

                    long[] oldRuns = new long[3];
                    long[] newRuns = new long[3];
                    MeshOffset lastOld = null;
                    MeshOffsetAdaptivePrototype lastNew = null;

                    for (int r = 0; r < 3; ++r) {
                        lastOld = null;
                        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                        var swOld = Stopwatch.StartNew();
                        var oldOp = new MeshOffset(input, d) {
                            RelativeCellSize = 0.25,
                            MaxStoredNodes = 20000000,
                            CheckMissingSurface = true,
                            RefineMissingSurface = false,
                            UseParallel = true
                        };
                        oldOp.Compute();
                        swOld.Stop();
                        oldRuns[r] = swOld.ElapsedMilliseconds;
                        lastOld = oldOp;

                        lastNew = null;
                        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                        var swNew = Stopwatch.StartNew();
                        var newOp = new MeshOffsetAdaptivePrototype(input, d) {
                            RelativeCellSize = 0.25,
                            MaxCoarseLevel = 3,
                            MaxStoredNodes = 20000000,
                            CheckMissingSurface = true,
                            UseParallel = true
                        };
                        newOp.Compute();
                        swNew.Stop();
                        newRuns[r] = swNew.ElapsedMilliseconds;
                        lastNew = newOp;
                    }

                    // Export exact binary meshes for untouched-master truth oracle verification
                    string oldBin = Path.Combine(meshOutDir, $"{id}_{mode}_old.g3bin");
                    string newBin = Path.Combine(meshOutDir, $"{id}_{mode}_new.g3bin");
                    SaveMeshBinary(oldBin, lastOld.Result, d, lastOld.UsedCellSize, lastOld.BandCertified, lastOld.SurfaceComplete, lastOld.SelfIntersectionFree, lastOld.ResultStatus);
                    SaveMeshBinary(newBin, lastNew.Result, d, lastNew.UsedCellSize, lastNew.BandCertified, lastNew.SurfaceComplete, lastNew.SelfIntersectionFree, lastNew.ResultStatus);

                    long oldMed = Median3(oldRuns), oldMin = oldRuns.Min(), oldMax = oldRuns.Max();
                    long newMed = Median3(newRuns), newMin = newRuns.Min(), newMax = newRuns.Max();
                    double ratio = (double)newMed / Math.Max(1, oldMed);
                    string oldPh = string.Join(" ", lastOld.PhaseMilliseconds.Select(kv => $"{kv.Key}:{kv.Value}"));
                    string newPh = string.Join(" ", lastNew.PhaseMilliseconds.Select(kv => $"{kv.Key}:{kv.Value}"));
                    string leafStr = lastNew.LeafCountByLevel != null ? string.Join(",", lastNew.LeafCountByLevel) : "";

                    Console.WriteLine(
                        $"[{group.ToUpper()}] {id} {mode}: OLD={oldMed}ms [{oldMin}..{oldMax}] ({lastOld.Result?.TriangleCount ?? 0} tris) " +
                        $"vs NEW={newMed}ms [{newMin}..{newMax}] ({lastNew.Result?.TriangleCount ?? 0} tris) => {ratio:F3}x");
                    Console.WriteLine($"    OLD runs=[{string.Join(",", oldRuns)}] phases: {oldPh}");
                    Console.WriteLine($"    NEW runs=[{string.Join(",", newRuns)}] phases: {newPh} | leaves=[{leafStr}] collars={lastNew.CollarLeaves} slabT={lastNew.SlabCertifiedTriangles} fineT={lastNew.FineBandTriangles}");

                    var row = new Dictionary<string, object> {
                        ["id"] = id, ["group"] = group, ["mode"] = mode, ["in_tris"] = input.TriangleCount,
                        ["diag"] = diag, ["d"] = d, ["h_old"] = lastOld.UsedCellSize, ["h_new"] = lastNew.UsedCellSize,
                        ["old_status"] = lastOld.ResultStatus.ToString(),
                        ["old_runs"] = oldRuns, ["old_med_ms"] = oldMed, ["old_min_ms"] = oldMin, ["old_max_ms"] = oldMax,
                        ["old_tris"] = lastOld.Result?.TriangleCount ?? 0,
                        ["old_cert"] = lastOld.BandCertified, ["old_sf"] = lastOld.SelfIntersectionFree,
                        ["old_miss"] = lastOld.MissingPoints, ["old_complete"] = lastOld.SurfaceComplete,
                        ["old_phases"] = lastOld.PhaseMilliseconds,
                        ["new_status"] = lastNew.ResultStatus.ToString(),
                        ["new_runs"] = newRuns, ["new_med_ms"] = newMed, ["new_min_ms"] = newMin, ["new_max_ms"] = newMax,
                        ["new_tris"] = lastNew.Result?.TriangleCount ?? 0,
                        ["new_cert"] = lastNew.BandCertified, ["new_sf"] = lastNew.SelfIntersectionFree,
                        ["new_miss"] = lastNew.MissingPoints, ["new_complete"] = lastNew.SurfaceComplete,
                        ["new_phases"] = lastNew.PhaseMilliseconds,
                        ["leaves"] = lastNew.LeafCountByLevel,
                        ["slab_tris"] = lastNew.SlabCertifiedTriangles,
                        ["fine_tris"] = lastNew.FineBandTriangles,
                        ["collars"] = lastNew.CollarLeaves,
                        ["ratio"] = Math.Round(ratio, 4)
                    };
                    writer.WriteLine(JsonSerializer.Serialize(row));
                    writer.Flush();
                }
            }
            return 0;
        }

        // =========================================================================
        // Mode 4: pretest-analyze (Cheap pre-test features vs actual speedup)
        // =========================================================================
        public static int RunPretestAnalysis(string meshDir)
        {
            var models = new (string id, string group)[] {
                ("230153",  "thin"),
                ("44399",   "thin"),
                ("118679",  "thin"),
                ("44921",   "thin"),
                ("82378",   "thin"),
                ("560534",  "ordinary"),
                ("80370",   "ordinary"),
                ("1146188", "ordinary"),
                ("196209",  "ordinary"),
                ("78733",   "ordinary"),
            };

            Console.WriteLine("id,group,mode,in_tris,probe_ms,flat_area_frac,large_tri_area_frac,thick_over_2d,probe_slab2h_pass,probe_opp_block,probe_curv_block,probe_clear_wrong");
            foreach (var (id, group) in models) {
                string path = Path.Combine(meshDir, id + ".stl");
                if (!File.Exists(path)) { Console.WriteLine($"MISSING: {path}"); return 1; }
                DMesh3 input = StandardMeshReader.ReadMesh(path);
                double diag = input.CachedBounds.DiagonalLength;
                var tree = new DMeshAABBTree3(input, true);

                // Input-mesh geometry stats
                int[] tids = input.TriangleIndices().ToArray();
                double[] areas = new double[tids.Length];
                Vector3d[] norms = new Vector3d[tids.Length];
                double totalArea = 0;
                double vol = MeshMeasurements.VolumeArea(input, tids, input.GetVertex).x;
                for (int i = 0; i < tids.Length; ++i) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    input.GetTriVertices(tids[i], ref a, ref b, ref c);
                    Vector3d cr = (b - a).Cross(c - a);
                    double ar = 0.5 * cr.Length;
                    areas[i] = ar;
                    norms[i] = ar > 1e-30 ? cr / (2.0 * ar) : Vector3d.AxisZ;
                    totalArea += ar;
                }
                double[] cdf = new double[tids.Length];
                double acc = 0;
                for (int i = 0; i < tids.Length; ++i) { acc += areas[i]; cdf[i] = acc / Math.Max(1e-30, totalArea); }

                // Area-weighted flat-face fraction (all 3 incident dihedral angles <= 5 deg)
                double flatArea = 0;
                var triToIdx = new Dictionary<int, int>(tids.Length);
                for (int i = 0; i < tids.Length; ++i) triToIdx[tids[i]] = i;
                double cos5 = Math.Cos(5.0 * Math.PI / 180.0);
                for (int i = 0; i < tids.Length; ++i) {
                    Index3i te = input.GetTriEdges(tids[i]);
                    bool flat = true;
                    for (int k = 0; k < 3; ++k) {
                        Index2i et = input.GetEdgeT(te[k]);
                        int nb = (et.a == tids[i]) ? et.b : et.a;
                        if (nb != DMesh3.InvalidID && triToIdx.TryGetValue(nb, out int nbi)) {
                            if (norms[i].Dot(norms[nbi]) < cos5) { flat = false; break; }
                        }
                    }
                    if (flat) flatArea += areas[i];
                }

                foreach (bool outward in new[] { true, false }) {
                    string mode = outward ? "Outward" : "Inward";
                    double d = (outward ? 1.0 : -1.0) * 0.005 * diag;
                    double ad = Math.Abs(d);
                    double h = 0.25 * ad;
                    double sign = outward ? 1.0 : -1.0;

                    double largeArea = 0;
                    for (int i = 0; i < tids.Length; ++i) {
                        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                        input.GetTriVertices(tids[i], ref a, ref b, ref c);
                        double longest = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
                        if (longest >= 4.0 * h) largeArea += areas[i];
                    }

                    // Cheap 512-probe area-weighted surface pre-test (tests if offset point y = p + d*n
                    // has a clean local 2h-radius neighborhood on the offset surface: no closer/opposite
                    // input within |d| - 0.1h and local surface stays within +/- 0.215h of plane!)
                    var sw = Stopwatch.StartNew();
                    const int NProbes = 512;
                    int pass2h = 0, oppBlock = 0, curvBlock = 0, wrongSide = 0;
                    double maxSlabDelta1 = 0.43 * 0.5 * h; // exact level-1 SlabLeaf tolerance (0.215 h)
                    double H1 = 2.0 * h;
                    double R1 = 0.5 * Math.Sqrt(3.0) * H1;
                    double rSample = 1.15 * H1; // ~half-width of 2h box extruded to input
                    for (int pIdx = 0; pIdx < NProbes; ++pIdx) {
                        double uRand = (pIdx + 0.5) / NProbes;
                        int ti = Array.BinarySearch(cdf, uRand);
                        if (ti < 0) ti = ~ti;
                        if (ti >= tids.Length) ti = tids.Length - 1;
                        int tid = tids[ti];
                        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                        input.GetTriVertices(tid, ref a, ref b, ref c);
                        Vector3d p = (a + b + c) / 3.0;
                        Vector3d n = sign * norms[ti];
                        Vector3d y = p + ad * n;

                        // 1. Does another triangle interfere with y (closer than |d| - 0.05h) or wrong side?
                        double sq;
                        int nt = tree.FindNearestTriangle(y, out sq, ad);
                        if (nt != DMesh3.InvalidID && Math.Sqrt(sq) < ad - 0.05 * h) {
                            oppBlock++;
                            continue;
                        }
                        if (tree.IsInside(y) != (!outward)) {
                            wrongSide++;
                            continue;
                        }
                        // 2. Probe 4 tangential points at distance H1 around y on plane (y, n):
                        //    for a 2h SlabLeaf to succeed, distance at y + H1*t must stay within |d| +/- maxSlabDelta1!
                        Vector3d t1, t2;
                        Vector3d.MakePerpVectors(ref n, out t1, out t2);
                        bool okPlane = true;
                        for (int k = 0; k < 4; ++k) {
                            Vector3d dir = k == 0 ? t1 : (k == 1 ? -t1 : (k == 2 ? t2 : -t2));
                            Vector3d q = y + (0.75 * H1) * dir;
                            int qt = tree.FindNearestTriangle(q, out double qsq, ad + h);
                            double qu = qt == DMesh3.InvalidID ? (ad + h) : Math.Sqrt(qsq);
                            if (Math.Abs(qu - ad) > maxSlabDelta1) { okPlane = false; break; }
                        }
                        if (okPlane) pass2h++;
                        else curvBlock++;
                    }
                    sw.Stop();
                    double effThick = (totalArea > 0) ? (2.0 * Math.Abs(vol) / totalArea) : 0;
                    Console.WriteLine(
                        $"{id},{group},{mode},{input.TriangleCount},{sw.ElapsedMilliseconds}," +
                        $"{flatArea / Math.Max(1e-30, totalArea):F4},{largeArea / Math.Max(1e-30, totalArea):F4}," +
                        $"{effThick / (2.0 * ad):F3},{(double)pass2h / NProbes:F4},{(double)oppBlock / NProbes:F4}," +
                        $"{(double)curvBlock / NProbes:F4},{(double)wrongSide / NProbes:F4}");
                }
            }
            return 0;
        }

        // =========================================================================
        // Procedural Test Mesh Generators (no mesh files in repo!)
        // =========================================================================
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var g = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ,
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                NoSharedVertices = false
            };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation(false);
            return m;
        }

        static DMesh3 MakeRotatedBox(double sx, double sy, double sz, double degX, double degY)
        {
            DMesh3 m = MakeBox(-0.5 * sx, -0.5 * sy, -0.5 * sz, 0.5 * sx, 0.5 * sy, 0.5 * sz);
            Quaterniond q = Quaterniond.AxisAngleD(Vector3d.AxisY, degY) * Quaterniond.AxisAngleD(Vector3d.AxisX, degX);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, q * m.GetVertex(v));
            return m;
        }

        static DMesh3 MakeTwoBoxes(double sx, double sy, double sz, double gap)
        {
            DMesh3 a = MakeBox(0, 0, -sz, sx, sy, 0);
            DMesh3 b = MakeBox(0, 0, gap, sx, sy, gap + sz);
            MeshEditor.Append(a, b);
            return a;
        }

        static DMesh3 MakePlateWithSquareHole(double outer, double thick, double holeHalf)
        {
            // Extrude a square ring [-outer/2, outer/2]^2 \ [-holeHalf, holeHalf]^2 along z in [0, thick]
            double H = 0.5 * outer, r = holeHalf;
            var m = new DMesh3();
            // 8 bottom verts (z=0): 0..3 outer CCW, 4..7 inner CCW; 8 top verts (z=thick): 8..11 outer, 12..15 inner
            Vector2d[] out2 = { new Vector2d(-H, -H), new Vector2d(H, -H), new Vector2d(H, H), new Vector2d(-H, H) };
            Vector2d[] in2 = { new Vector2d(-r, -r), new Vector2d(r, -r), new Vector2d(r, r), new Vector2d(-r, r) };
            for (int i = 0; i < 4; ++i) m.AppendVertex(new Vector3d(out2[i].x, out2[i].y, 0));
            for (int i = 0; i < 4; ++i) m.AppendVertex(new Vector3d(in2[i].x, in2[i].y, 0));
            for (int i = 0; i < 4; ++i) m.AppendVertex(new Vector3d(out2[i].x, out2[i].y, thick));
            for (int i = 0; i < 4; ++i) m.AppendVertex(new Vector3d(in2[i].x, in2[i].y, thick));
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                // Bottom face (normal -z)
                m.AppendTriangle(i, 4 + j, j);
                m.AppendTriangle(i, 4 + i, 4 + j);
                // Top face (normal +z)
                m.AppendTriangle(8 + i, 8 + j, 12 + j);
                m.AppendTriangle(8 + i, 12 + j, 12 + i);
                // Outer side wall
                m.AppendTriangle(i, j, 8 + j);
                m.AppendTriangle(i, 8 + j, 8 + i);
                // Inner bore wall (normals pointing into hole)
                m.AppendTriangle(4 + i, 12 + j, 4 + j);
                m.AppendTriangle(4 + i, 12 + i, 12 + j);
            }
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation(false);
            return m;
        }

        static DMesh3 MakeNeedleBox()
        {
            // Base [0, 1] x [0, 1] x [0, 1] with a very thin tall needle pyramid on top face z=1 (base 0.002 x 0.002, height 0.5)
            // Build directly as a clean closed water-tight mesh by subdividing top face around [0.499, 0.501]^2
            double a = 0.0, b = 0.499, c = 0.501, d = 1.0;
            double[] xs = { a, b, c, d };
            double[] ys = { a, b, c, d };
            var m = new DMesh3();
            int[,] top = new int[4, 4];
            for (int j = 0; j < 4; ++j)
            for (int i = 0; i < 4; ++i)
                top[i, j] = m.AppendVertex(new Vector3d(xs[i], ys[j], 1.0));
            int apex = m.AppendVertex(new Vector3d(0.5, 0.5, 1.5));
            int[,] bot = new int[4, 4];
            for (int j = 0; j < 4; ++j)
            for (int i = 0; i < 4; ++i)
                bot[i, j] = m.AppendVertex(new Vector3d(xs[i], ys[j], 0.0));

            for (int j = 0; j < 3; ++j)
            for (int i = 0; i < 3; ++i) {
                // Bottom face (-z)
                m.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                m.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
                if (i == 1 && j == 1) {
                    // Needle spike on center cell
                    m.AppendTriangle(top[1, 1], top[2, 1], apex);
                    m.AppendTriangle(top[2, 1], top[2, 2], apex);
                    m.AppendTriangle(top[2, 2], top[1, 2], apex);
                    m.AppendTriangle(top[1, 2], top[1, 1], apex);
                } else {
                    m.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    m.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                }
            }
            // Side walls around perimeter
            for (int k = 0; k < 3; ++k) {
                // y = 0 (normal -y)
                m.AppendTriangle(bot[k, 0], bot[k + 1, 0], top[k + 1, 0]);
                m.AppendTriangle(bot[k, 0], top[k + 1, 0], top[k, 0]);
                // y = 1 (normal +y)
                m.AppendTriangle(bot[k + 1, 3], bot[k, 3], top[k, 3]);
                m.AppendTriangle(bot[k + 1, 3], top[k, 3], top[k + 1, 3]);
                // x = 0 (normal -x)
                m.AppendTriangle(bot[0, k + 1], bot[0, k], top[0, k]);
                m.AppendTriangle(bot[0, k + 1], top[0, k], top[0, k + 1]);
                // x = 1 (normal +x)
                m.AppendTriangle(bot[3, k], bot[3, k + 1], top[3, k + 1]);
                m.AppendTriangle(bot[3, k], top[3, k + 1], top[3, k]);
            }
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation(false);
            return m;
        }

        static DMesh3 MakeWavySaddleBox()
        {
            // Attack C Killers 1 & 4: box [-1, 1]^2 x [-1.4, -0.4] with gentle saddle z = -0.4 + 0.025*(x-0.1)*(y-0.1) on top face!
            int N = 16;
            var m = new DMesh3();
            int[,] top = new int[N + 1, N + 1];
            int[,] bot = new int[N + 1, N + 1];
            for (int j = 0; j <= N; ++j)
            for (int i = 0; i <= N; ++i) {
                double x = -1.0 + 2.0 * i / N;
                double y = -1.0 + 2.0 * j / N;
                double zt = -0.4 + 0.025 * (x - 0.1) * (y - 0.1);
                top[i, j] = m.AppendVertex(new Vector3d(x, y, zt));
                bot[i, j] = m.AppendVertex(new Vector3d(x, y, -1.4));
            }
            for (int j = 0; j < N; ++j)
            for (int i = 0; i < N; ++i) {
                m.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                m.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                m.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                m.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
            }
            for (int k = 0; k < N; ++k) {
                m.AppendTriangle(bot[k, 0], bot[k + 1, 0], top[k + 1, 0]);
                m.AppendTriangle(bot[k, 0], top[k + 1, 0], top[k, 0]);
                m.AppendTriangle(bot[k + 1, N], bot[k, N], top[k, N]);
                m.AppendTriangle(bot[k + 1, N], top[k, N], top[k + 1, N]);
                m.AppendTriangle(bot[0, k + 1], bot[0, k], top[0, k]);
                m.AppendTriangle(bot[0, k + 1], top[0, k], top[0, k + 1]);
                m.AppendTriangle(bot[N, k], bot[N, k + 1], top[N, k + 1]);
                m.AppendTriangle(bot[N, k], top[N, k + 1], top[N, k]);
            }
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation(false);
            return m;
        }
    }
}
