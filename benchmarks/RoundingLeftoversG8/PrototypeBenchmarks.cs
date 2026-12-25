using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Text.Json;
using System.Threading;
using g3;
using gs;
using geometry3Sharp.Tests;
using Ops = g3.ExactMeshBoolean.Operations;

namespace RoundingLeftoversG8
{
    public static class PrototypeBenchmarks
    {
        static readonly CultureInfo CI = CultureInfo.InvariantCulture;
        const BindingFlags AnyInstance = BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Instance;

        public static List<(string Split, CaseSpec Spec)> LoadSpecs(string specFile, string splitFilter = null, string onlyId = null)
        {
            var list = new List<(string, CaseSpec)>();
            using var doc = JsonDocument.Parse(File.ReadAllText(specFile));
            foreach (var el in doc.RootElement.EnumerateArray()) {
                string split = el.TryGetProperty("split", out var sp) ? sp.GetString() : "";
                if (splitFilter != null && split != splitFilter) continue;
                var spec = new CaseSpec {
                    Id = el.GetProperty("id").GetString(),
                    Source = el.GetProperty("source").GetString(),
                    Family = el.GetProperty("family").GetString(),
                    Params = el.GetProperty("params").GetString(),
                    IsCanary = el.TryGetProperty("is_canary", out var ic) && ic.GetBoolean(),
                    CanaryRole = el.TryGetProperty("canary_role", out var cr) ? cr.GetString() : ""
                };
                if (onlyId != null && spec.Id != onlyId) continue;
                list.Add((split, spec));
            }
            return list;
        }

        // =========================================================================
        // 1. CURE CLI: runs HybridCurePrototype on a split (study, canary, holdout)
        // =========================================================================
        public static int RunCure(string[] args)
        {
            string specFile = null, splitFilter = null, thingiDir = null, saveDir = null, onlyId = null;
            bool noContactSep = false;
            bool skipReal = false;
            bool measureRepair = true;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specFile = args[++i];
                else if (args[i] == "--split") splitFilter = args[++i];
                else if (args[i] == "--thingi-dir") thingiDir = args[++i];
                else if (args[i] == "--save-dir") saveDir = args[++i];
                else if (args[i] == "--only") onlyId = args[++i];
                else if (args[i] == "--no-contact-sep") noContactSep = true;
                else if (args[i] == "--skip-real") skipReal = true;
                else if (args[i] == "--no-raw-timing") measureRepair = false;
            }
            if (specFile == null) { Console.WriteLine("--specs required"); return 2; }
            if (saveDir != null) Directory.CreateDirectory(saveDir);

            var limits = new PrototypeLimits { AllowContactSeparation = !noContactSep };
            var cases = LoadSpecs(specFile, splitFilter, onlyId);
            if (skipReal) cases = cases.Where(c => c.Spec.Source != "real").ToList();

            Console.WriteLine($"=== HybridCurePrototype (split={splitFilter ?? "ALL"}, N={cases.Count}, allowContactSep={!noContactSep}) ===");
            Console.WriteLine($"Limits: {limits.Describe()}");
            Console.WriteLine();
            Console.WriteLine($"{"ID",-20} {"Fam",-14} {"Orig(I/D/FC/CC)",-16} {"RepMs",8} {"CureMs",8} {"VerMs",7} {"Stage",-13} {"S1st",4} {"S2ev",6} {"D1Rat",7} {"Sep",3} {"SU",-4} {"CLEAN",-5} Details");
            Console.WriteLine(new string('-', 135));
            Console.Out.Flush();

            int total = 0, cured = 0, curedNoSep = 0, curedS1 = 0, curedS12 = 0, curedS2 = 0, genTotal = 0, genCured = 0, realTotal = 0, realCured = 0;
            var swAll = Stopwatch.StartNew();

            foreach (var (split, spec) in cases) {
                bool noJs = spec.CanaryRole == "section95";
                var outcome = Generators.Execute(spec, thingiDir: thingiDir, computeRaw: measureRepair, disableJointSample: noJs);
                if (outcome.Repair == null) {
                    Console.WriteLine($"{spec.Id,-20} {spec.Family,-14} {"NO_REPAIR",-16} {outcome.Note}");
                    continue;
                }
                total++;
                if (spec.Source == "real") realTotal++; else genTotal++;

                var res = HybridCurePrototype.Cure(outcome, limits, runSelfUnion: true);
                if (res.Cured) {
                    cured++;
                    if (spec.Source == "real") realCured++; else genCured++;
                    if (res.Verify != null && res.Verify.SeparatedContactPairs == 0) curedNoSep++;
                    if (res.WinningStage == "stage1_topo") curedS1++;
                    else if (res.WinningStage == "stage1+stage2") curedS12++;
                    else if (res.WinningStage == "stage2_moves") curedS2++;
                    if (saveDir != null) SaveEditJson(Path.Combine(saveDir, spec.Id + ".json"), res);
                }

                string origStr = $"{res.OrigI}/{res.OrigD}/{res.OrigFC}/{res.OrigCC}";
                double repMs = outcome.EstimatedRepairMs >= 0 ? outcome.EstimatedRepairMs : outcome.BooleanWithRepairMs;
                string repTag = outcome.EstimatedRepairMs >= 0 ? $"{repMs,8:F1}" : $"~{repMs,7:F1}";
                string d1s = res.Verify != null ? $"{res.Verify.MaxD1Ratio,7:F4}" : "    N/A";
                int sep = res.Verify?.SeparatedContactPairs ?? 0;
                string su = res.Verify != null ? (res.Verify.SelfUnionStatus == "PASS" ? "PASS" : (res.Verify.SelfUnionStatus == "N/A" ? "N/A" : "FAIL")) : "N/A";
                string det = res.Cured
                    ? $"+V={res.Edit.AddedVertices.Count} -T={res.Edit.RemovedTids.Count} +T={res.Edit.AddedTriangles.Count} mvV={res.Edit.MovedVertices.Count} hom={res.Stage2UsedHomotopy}"
                    : (res.Verify?.FailureReason ?? "uncured");

                Console.WriteLine($"{spec.Id,-20} {spec.Family,-14} {origStr,-16} {repTag} {res.CureMs,8:F1} {res.VerifyMs,7:F1} {res.WinningStage,-13} {res.Stage1Steps,4} {res.Stage2TotalEvals,6} {d1s} {sep,3} {su,-4} {(res.Cured ? "YES" : "NO"),-5} {det}");
                Console.Out.Flush();
            }

            Console.WriteLine(new string('-', 135));
            Console.WriteLine($"SUMMARY ({splitFilter ?? "ALL"}, {swAll.Elapsed.TotalSeconds:F1}s total): CURED = {cured} / {total} ({(total > 0 ? 100.0 * cured / total : 0):F1}%) | no-contact-sep = {curedNoSep} / {total} | gen = {genCured}/{genTotal}, real = {realCured}/{realTotal}");
            Console.WriteLine($"  By winning stage: stage1_topo={curedS1}, stage1+stage2={curedS12}, stage2_moves={curedS2}, uncured={total - cured}");
            return 0;
        }

        static void SaveEditJson(string path, PrototypeRunResult res)
        {
            var e = res.Edit;
            var obj = new Dictionary<string, object> {
                ["case_id"] = res.CaseId,
                ["winning_stage"] = res.WinningStage,
                ["cured"] = res.Cured,
                ["cure_ms"] = res.CureMs,
                ["verify_ms"] = res.VerifyMs,
                ["stage1_steps"] = res.Stage1Steps,
                ["stage2_evals"] = res.Stage2TotalEvals,
                ["max_d1_ratio"] = res.Verify?.MaxD1Ratio ?? 0,
                ["separated_contact_pairs"] = res.Verify?.SeparatedContactPairs ?? 0,
                ["self_union_status"] = res.Verify?.SelfUnionStatus ?? "N/A",
                ["removed_tids"] = e.RemovedTids,
                ["added_vertices"] = e.AddedVertices.Select(av => new Dictionary<string, object> {
                    ["local_id"] = av.LocalId,
                    ["p_hex"] = new[] { PatchExtractor.Hex(av.Pos.x), PatchExtractor.Hex(av.Pos.y), PatchExtractor.Hex(av.Pos.z) }
                }).ToList(),
                ["moved_vertices"] = e.MovedVertices.OrderBy(kv => kv.Key).Select(kv => new Dictionary<string, object> {
                    ["oid"] = kv.Key,
                    ["p_hex"] = new[] { PatchExtractor.Hex(kv.Value.x), PatchExtractor.Hex(kv.Value.y), PatchExtractor.Hex(kv.Value.z) }
                }).ToList(),
                ["added_triangles"] = e.AddedTriangles.Select(t => new[] { t.a, t.b, t.c }).ToList()
            };
            File.WriteAllText(path, JsonSerializer.Serialize(obj, new JsonSerializerOptions { WriteIndented = true }));
        }

        // =========================================================================
        // 2. CHECK ALREADY-CLEAN BIT-FOR-BIT NO-OP INVARIANCE
        // =========================================================================
        public static int RunCheckCleanNoop(string[] args)
        {
            Console.WriteLine("=== Bit-for-Bit Identity Check on Already-Clean MeshRoundingRepair Results ===");
            var specs = new List<CaseSpec> {
                // canary_s95_2453 WITH section 9.5 enabled -> already clean!
                new CaseSpec { Id = "clean_tb_2453", Source = "generator", Family = "terrain_block", Params = "2453" },
                new CaseSpec { Id = "clean_tb_1",    Source = "generator", Family = "terrain_block", Params = "1" },
                new CaseSpec { Id = "clean_tb_2",    Source = "generator", Family = "terrain_block", Params = "2" },
                new CaseSpec { Id = "clean_tb_3",    Source = "generator", Family = "terrain_block", Params = "3" },
                new CaseSpec { Id = "clean_tb_4",    Source = "generator", Family = "terrain_block", Params = "4" },
                new CaseSpec { Id = "clean_tb_9907", Source = "generator", Family = "terrain_block", Params = "9907" },
                new CaseSpec { Id = "clean_cl_0",    Source = "generator", Family = "dense_cluster", Params = "Cluster:30:4:0" },
                new CaseSpec { Id = "clean_cl_1",    Source = "generator", Family = "dense_cluster", Params = "Cluster:30:4:1" },
                new CaseSpec { Id = "clean_fcl_0",   Source = "generator", Family = "dense_cluster", Params = "FoldedCluster:30:4:0" },
                new CaseSpec { Id = "clean_fcl_1",   Source = "generator", Family = "dense_cluster", Params = "FoldedCluster:36:4:0" },
                new CaseSpec { Id = "clean_cc_step1",Source = "generator", Family = "crossed_contact", Params = "1003:1" },
                new CaseSpec { Id = "clean_plate_0", Source = "generator", Family = "wave_plate", Params = "wave,2,2,0.2,1E-7,0.3,0,D" },
            };

            var limits = new PrototypeLimits();
            int tested = 0, bitExact = 0;
            foreach (var sp in specs) {
                var o = Generators.Execute(sp, computeRaw: false, disableJointSample: false);
                if (o.Repair == null || !o.IsClean) continue;
                tested++;
                DMesh3 before = new DMesh3(o.Repair.Mesh, false);
                var res = HybridCurePrototype.Cure(o, limits, runSelfUnion: false);
                DMesh3 after = o.Repair.Mesh;
                bool exact = res.AlreadyClean && res.Edit.IsEmpty && res.Cured && AreMeshesBitIdentical(before, after);
                if (exact) bitExact++;
                Console.WriteLine($"  {sp.Id,-18} T={before.TriangleCount,5} | alreadyClean={res.AlreadyClean,-5} editEmpty={res.Edit.IsEmpty,-5} bitIdentical={exact,-5} | cureMs={res.CureMs:F2}ms");
            }
            Console.WriteLine($"CLEAN NO-OP RESULT: {bitExact} / {tested} bit-for-bit identical (100% required).");
            return bitExact == tested && tested >= 8 ? 0 : 1;
        }

        static bool AreMeshesBitIdentical(DMesh3 a, DMesh3 b)
        {
            if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount) return false;
            if (a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID) return false;
            for (int v = 0; v < a.MaxVertexID; ++v) {
                if (a.IsVertex(v) != b.IsVertex(v)) return false;
                if (!a.IsVertex(v)) continue;
                Vector3d pa = a.GetVertex(v), pb = b.GetVertex(v);
                if (BitConverter.DoubleToInt64Bits(pa.x) != BitConverter.DoubleToInt64Bits(pb.x)) return false;
                if (BitConverter.DoubleToInt64Bits(pa.y) != BitConverter.DoubleToInt64Bits(pb.y)) return false;
                if (BitConverter.DoubleToInt64Bits(pa.z) != BitConverter.DoubleToInt64Bits(pb.z)) return false;
            }
            for (int t = 0; t < a.MaxTriangleID; ++t) {
                if (a.IsTriangle(t) != b.IsTriangle(t)) return false;
                if (!a.IsTriangle(t)) continue;
                if (a.GetTriangle(t) != b.GetTriangle(t)) return false;
            }
            return true;
        }

        // =========================================================================
        // 3. POWER-OF-TWO SCALING & 3D ROTATION INVARIANCE CHECK
        // =========================================================================
        public static int RunCheckInvariance(string[] args)
        {
            string specFile = null, splitFilter = "study", thingiDir = null, onlyId = null;
            bool skipReal = true;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specFile = args[++i];
                else if (args[i] == "--split") splitFilter = args[++i];
                else if (args[i] == "--thingi-dir") thingiDir = args[++i];
                else if (args[i] == "--only") onlyId = args[++i];
                else if (args[i] == "--include-real") skipReal = false;
            }
            if (specFile == null) { Console.WriteLine("--specs required"); return 2; }

            var limits = new PrototypeLimits();
            var cases = LoadSpecs(specFile, splitFilter, onlyId);
            if (skipReal) cases = cases.Where(c => c.Spec.Source != "real").ToList();

            var transforms = new (string Name, double Scale, Func<Vector3d, Vector3d> Rot)[] {
                ("base(1x)",     1.0,                 p => p),
                ("scale(2^-10)", Math.ScaleB(1, -10), p => p),
                ("scale(2^+10)", Math.ScaleB(1, +10), p => p),
                ("turn_cyc",     1.0,                 p => new Vector3d(p.y, p.z, p.x)),       // det = +1
                ("turn_90",      1.0,                 p => new Vector3d(-p.z, p.x, -p.y)),     // det = +1
                ("2^-10+turn",   Math.ScaleB(1, -10), p => new Vector3d(-p.z, p.x, -p.y)),     // combined!
            };

            Console.WriteLine($"=== Power-of-Two Scaling & Orthogonal Turn Invariance (split={splitFilter}, N={cases.Count}) ===");
            Console.WriteLine($"{"ID",-18} | {"base(1x)",-14} | {"scale(2^-10)",-14} | {"scale(2^+10)",-14} | {"turn_cyc",-14} | {"turn_90",-14} | {"2^-10+turn",-14}");
            Console.WriteLine(new string('-', 118));
            Console.Out.Flush();

            var passCounts = new int[transforms.Length];
            int totalCases = 0;

            foreach (var (split, spec) in cases) {
                bool noJs = spec.CanaryRole == "section95";
                var baseOut = Generators.Execute(spec, thingiDir: thingiDir, computeRaw: false, disableJointSample: noJs);
                if (baseOut.Repair == null) continue;
                totalCases++;

                var cells = new string[transforms.Length];
                for (int ti = 0; ti < transforms.Length; ++ti) {
                    var tr = transforms[ti];
                    var o = (ti == 0) ? baseOut : Generators.Execute(spec, thingiDir: thingiDir, computeRaw: false, disableJointSample: noJs);
                    if (ti > 0) ApplyExactTransformToRepair(o.Repair, tr.Scale, tr.Rot);
                    var res = HybridCurePrototype.Cure(o, limits, runSelfUnion: true);
                    if (res.Cured) passCounts[ti]++;
                    string st = res.WinningStage == "stage1_topo" ? "S1" : (res.WinningStage == "stage1+stage2" ? "S12" : (res.WinningStage == "stage2_moves" ? "S2" : "NO"));
                    cells[ti] = res.Cured ? $"YES({st},{res.Verify.MaxD1Ratio:F2})" : $"NO({res.Verify?.Intersections ?? -1}/{res.Verify?.Degenerate ?? -1})";
                }
                Console.WriteLine($"{spec.Id,-18} | {cells[0],-14} | {cells[1],-14} | {cells[2],-14} | {cells[3],-14} | {cells[4],-14} | {cells[5],-14}");
                Console.Out.Flush();
            }

            Console.WriteLine(new string('-', 118));
            Console.Write("TOTAL CURED        | ");
            for (int ti = 0; ti < transforms.Length; ++ti)
                Console.Write($"{passCounts[ti],2}/{totalCases,-11} | ");
            Console.WriteLine();

            // Also test non-axis-aligned general 3D rotation (Euler 23 deg, 37 deg, 51 deg) + exact 2^-10 / 2^+10 input-level boolean scaling
            Console.WriteLine("\n--- General 3D Rotation (23, 37, 51 deg) & Input-Level Power-of-2 Scaling on Generator Inputs ---");
            Matrix3d rotMat = Matrix3d.AxisAngleD(Vector3d.AxisZ, 51.0) * Matrix3d.AxisAngleD(Vector3d.AxisY, 37.0) * Matrix3d.AxisAngleD(Vector3d.AxisX, 23.0);
            int genRotTested = 0, genRotUncleanAfterRepair = 0, genRotCured = 0;
            int inpScaleTested = 0, inpScaleUncleanAfterRepair = 0, inpScaleCured = 0;

            foreach (var (split, spec) in cases) {
                if (spec.Family != "terrain_block" && spec.Family != "dense_cluster" && spec.Family != "handle_neck" && spec.Family != "wave_plate")
                    continue;
                if (!TryBuildGeneratorInputPair(spec, out var meshes, out var boolOp, out double maxDisp, out bool strict))
                    continue;

                // 1. General 3D rotation on inputs
                genRotTested++;
                var rotMeshes = meshes.Select(m => TransformCopy(m, p => rotMat * p)).ToArray();
                var rOut = RunRawBoolean(spec.Id + "_rot3d", rotMeshes, boolOp, maxDisp, strict, spec.CanaryRole == "section95");
                if (rOut.Repair != null && rOut.HasGeometricDefect) {
                    genRotUncleanAfterRepair++;
                    var cres = HybridCurePrototype.Cure(rOut, limits, runSelfUnion: true);
                    if (cres.Cured) genRotCured++;
                    Console.WriteLine($"  [ROT-3D] {spec.Id,-16}: repair left I={rOut.Intersections} D={rOut.Degenerate} FC={rOut.FalseContacts} CC={rOut.CrossedContacts} -> CURED={cres.Cured} ({cres.WinningStage}, {cres.CureMs:F1}ms)");
                }

                // 2. Exact power-of-2 input scaling (2^-10)
                inpScaleTested++;
                double sc2 = Math.ScaleB(1.0, -10);
                var scMeshes = meshes.Select(m => TransformCopy(m, p => sc2 * p)).ToArray();
                var sOut = RunRawBoolean(spec.Id + "_inp2m10", scMeshes, boolOp, maxDisp, strict, spec.CanaryRole == "section95");
                if (sOut.Repair != null && sOut.HasGeometricDefect) {
                    inpScaleUncleanAfterRepair++;
                    var cres = HybridCurePrototype.Cure(sOut, limits, runSelfUnion: true);
                    if (cres.Cured) inpScaleCured++;
                }
            }
            Console.WriteLine($"  INPUT-LEVEL 2^-10 SUMMARY: {inpScaleCured} / {inpScaleUncleanAfterRepair} remaining leftovers cured (out of {inpScaleTested} tested)");
            Console.WriteLine($"  GENERAL 3D ROTATION (23,37,51 deg) SUMMARY: {genRotCured} / {genRotUncleanAfterRepair} remaining leftovers cured (out of {genRotTested} tested; {genRotTested - genRotUncleanAfterRepair} already clean after MeshRoundingRepair)");
            return 0;
        }

        static void ApplyExactTransformToRepair(MeshRoundingRepair r, double scale, Func<Vector3d, Vector3d> rot)
        {
            Type T = typeof(MeshRoundingRepair);
            Vector3d Map(Vector3d p) => scale * rot(p);

            DMesh3 m = r.Mesh;
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, Map(m.GetVertex(v)));

            var refAnchor = (Vector3d[])T.GetField("refAnchor", AnyInstance).GetValue(r);
            for (int i = 0; i < refAnchor.Length; ++i) refAnchor[i] = Map(refAnchor[i]);

            var refCarry = (double[])T.GetField("refCarry", AnyInstance).GetValue(r);
            for (int i = 0; i < refCarry.Length; ++i) refCarry[i] *= scale;

            var maxLengthC = (double[])T.GetField("maxLengthC", AnyInstance).GetValue(r);
            for (int i = 0; i < maxLengthC.Length; ++i) maxLengthC[i] *= scale;

            var areaEpsC = (double[])T.GetField("areaEpsC", AnyInstance).GetValue(r);
            for (int i = 0; i < areaEpsC.Length; ++i) areaEpsC[i] *= scale * scale;

            var sizeAreaC = (double[])T.GetField("sizeAreaC", AnyInstance).GetValue(r);
            if (sizeAreaC != null)
                for (int i = 0; i < sizeAreaC.Length; ++i) sizeAreaC[i] *= scale * scale;

            var mlField = T.GetField("maxLength", AnyInstance);
            mlField.SetValue(r, (double)mlField.GetValue(r) * scale);

            var ghostsAt = (IDictionary)T.GetField("ghostsAt", AnyInstance).GetValue(r);
            var seen = new HashSet<object>(ReferenceEqualityComparer.Instance);
            if (ghostsAt != null) {
                foreach (DictionaryEntry de in ghostsAt) {
                    if (de.Value is not IEnumerable list) continue;
                    foreach (object g in list) {
                        if (!seen.Add(g)) continue;
                        Type gt = g.GetType();
                        gt.GetField("a0").SetValue(g, Map((Vector3d)gt.GetField("a0").GetValue(g)));
                        gt.GetField("a1").SetValue(g, Map((Vector3d)gt.GetField("a1").GetValue(g)));
                        gt.GetField("a2").SetValue(g, Map((Vector3d)gt.GetField("a2").GetValue(g)));
                        gt.GetField("carry").SetValue(g, (double)gt.GetField("carry").GetValue(g) * scale);
                    }
                }
            }

            var inputBnd = (Dictionary<int, Vector3d>)T.GetField("inputBoundary", AnyInstance).GetValue(r);
            if (inputBnd != null) {
                foreach (int k in inputBnd.Keys.ToList()) inputBnd[k] = Map(inputBnd[k]);
            }
        }

        static DMesh3 TransformCopy(DMesh3 src, Func<Vector3d, Vector3d> fn)
        {
            var m = new DMesh3(src, false);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, fn(m.GetVertex(v)));
            return m;
        }

        static bool TryBuildGeneratorInputPair(CaseSpec spec, out DMesh3[] meshes, out Ops boolOp, out double maxDisp, out bool strict)
        {
            meshes = null; boolOp = Ops.Union; maxDisp = 1e-5; strict = false;
            try {
                if (spec.Family == "terrain_block") {
                    meshes = Generators.BuildTerrainBlock(int.Parse(spec.Params, CI));
                    boolOp = Ops.Difference; maxDisp = 1e-6; strict = true; return true;
                }
                if (spec.Family == "dense_cluster") {
                    string[] p = spec.Params.Split(':');
                    var fam = (DegenerateFamilies.Family)Enum.Parse(typeof(DegenerateFamilies.Family), p[0]);
                    int k = int.Parse(p[1], CI), count = int.Parse(p[2], CI), seed = int.Parse(p[3], CI);
                    DMesh3 m = DegenerateFamilies.Make(fam, k, seed, count);
                    meshes = new[] { m, new DMesh3() }; boolOp = Ops.Union; strict = true; return true;
                }
                if (spec.Family == "handle_neck" || spec.Family == "wave_plate") {
                    meshes = Generators.BuildWavePlate(spec.Params);
                    boolOp = Ops.Difference; strict = true; return true;
                }
            } catch { return false; }
            return false;
        }

        static RunOutcome RunRawBoolean(string id, DMesh3[] meshes, Ops boolOp, double maxDisp, bool strict, bool disableJs)
        {
            FieldInfo noJsF = typeof(MeshRoundingRepair).GetField("NoJointSampleOnThisThread", BindingFlags.NonPublic | BindingFlags.Static);
            if (disableJs) noJsF.SetValue(null, true);
            try {
                var op = new ExactMeshBoolean(new DMesh3(meshes[0]), new DMesh3(meshes[1]), boolOp) {
                    RoundingConflictSearch = true, StrictRounding = strict, RoundingMaxDisplacement = maxDisp
                };
                op.Compute();
                MeshRoundingRepair r = op.Rounding;
                if (r == null) return new RunOutcome { Spec = new CaseSpec { Id = id }, Note = "no rounding" };
                int crossed = r.RemainingCrossedContacts - (int)typeof(MeshRoundingRepair).GetField("CrossedAtOpenParts", AnyInstance).GetValue(r);
                bool hasGeom = r.RemainingIntersections > 0 || r.RemainingDegenerate > 0 || r.RemainingFalseContacts > 0 || crossed > 0;
                return new RunOutcome {
                    Spec = new CaseSpec { Id = id }, BoolOp = op, Repair = r, IsClean = r.IsClean, HasGeometricDefect = hasGeom,
                    Intersections = r.RemainingIntersections, Degenerate = r.RemainingDegenerate, FalseContacts = r.RemainingFalseContacts, CrossedContacts = crossed,
                    MaxLength = r.MaxLength, MaxDrift = r.MaxDrift, FullTriangles = r.Mesh.TriangleCount, FullVertices = r.Mesh.VertexCount
                };
            } finally {
                if (disableJs) noJsF.SetValue(null, false);
            }
        }

        // =========================================================================
        // 4. ORDINARY BOOLEANS LEFTOVER INCIDENCE BENCHMARK
        // =========================================================================
        public static int RunOrdinaryRate(string[] args)
        {
            string thingiDir = null;
            for (int i = 0; i < args.Length; ++i)
                if (args[i] == "--thingi-dir") thingiDir = args[++i];

            var limits = new PrototypeLimits();
            var swTotal = Stopwatch.StartNew();
            Console.WriteLine("=== Ordinary Booleans Leftover Incidence Benchmark ===");

            // Helper to run a list of ordinary pairs under default (ConflictSearch=false) and ConflictSearch=true
            void RunCategory(string name, List<(string Tag, DMesh3 A, DMesh3 B, Ops Op, bool AllowOpen)> pairs)
            {
                int total = 0, failDef = 0, failCS = 0, geomDef = 0, geomCS = 0, curedCS = 0;
                int defI = 0, defD = 0, defFC = 0, defCC = 0;
                var sw = Stopwatch.StartNew();
                foreach (var (tag, ma, mb, bOp, allowOpen) in pairs) {
                    using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(25));
                    var opDef = new ExactMeshBoolean(new DMesh3(ma), new DMesh3(mb), bOp) {
                        SafeRounding = true, RoundingConflictSearch = false, AllowOpenMeshes = allowOpen,
                        Cancellation = cts.Token
                    };
                    if (allowOpen) opDef.Orientation = ExactMeshBoolean.OrientationModes.AreaMajority;
                    if (!opDef.Compute() || opDef.Rounding == null) continue;
                    total++;
                    var rd = opDef.Rounding;
                    int crd = rd.RemainingCrossedContacts - (int)typeof(MeshRoundingRepair).GetField("CrossedAtOpenParts", AnyInstance).GetValue(rd);
                    bool hgd = rd.RemainingIntersections > 0 || rd.RemainingDegenerate > 0 || rd.RemainingFalseContacts > 0 || crd > 0;
                    if (!rd.IsClean) failDef++;
                    if (hgd) geomDef++;

                    // Only need to re-run with ConflictSearch=true if default was not clean (otherwise identical!)
                    if (!rd.IsClean) {
                        using var cts2 = new CancellationTokenSource(TimeSpan.FromSeconds(30));
                        var opCS = new ExactMeshBoolean(new DMesh3(ma), new DMesh3(mb), bOp) {
                            SafeRounding = true, RoundingConflictSearch = true, AllowOpenMeshes = allowOpen,
                            Cancellation = cts2.Token
                        };
                        if (allowOpen) opCS.Orientation = ExactMeshBoolean.OrientationModes.AreaMajority;
                        if (opCS.Compute() && opCS.Rounding != null) {
                            var rc = opCS.Rounding;
                            int crc = rc.RemainingCrossedContacts - (int)typeof(MeshRoundingRepair).GetField("CrossedAtOpenParts", AnyInstance).GetValue(rc);
                            bool hgc = rc.RemainingIntersections > 0 || rc.RemainingDegenerate > 0 || rc.RemainingFalseContacts > 0 || crc > 0;
                            if (!rc.IsClean) failCS++;
                            if (hgc) {
                                geomCS++;
                                if (rc.RemainingIntersections > 0) defI++;
                                if (rc.RemainingDegenerate > 0) defD++;
                                if (rc.RemainingFalseContacts > 0) defFC++;
                                if (crc > 0) defCC++;
                                var o = new RunOutcome {
                                    Spec = new CaseSpec { Id = tag }, BoolOp = opCS, Repair = rc, IsClean = rc.IsClean, HasGeometricDefect = true,
                                    Intersections = rc.RemainingIntersections, Degenerate = rc.RemainingDegenerate, FalseContacts = rc.RemainingFalseContacts, CrossedContacts = crc,
                                    MaxLength = rc.MaxLength, MaxDrift = rc.MaxDrift, FullTriangles = rc.Mesh.TriangleCount, FullVertices = rc.Mesh.VertexCount
                                };
                                var cres = HybridCurePrototype.Cure(o, limits, runSelfUnion: true);
                                if (cres.Cured) curedCS++;
                                Console.WriteLine($"    LEFTOVER [{name}] {tag}: I={rc.RemainingIntersections} D={rc.RemainingDegenerate} FC={rc.RemainingFalseContacts} CC={crc} -> prototype CURED={cres.Cured} ({cres.WinningStage}, {cres.CureMs:F1}ms)");
                            }
                        }
                    }
                }
                Console.WriteLine($"  {name,-32}: N={total,4} | default unclean={failDef,3} (geom={geomDef,3}) | CS=true unclean={failCS,3} (geom={geomCS,3}: I={defI},D={defD},FC={defFC},CC={defCC}) | prototype cured={curedCS}/{geomCS} ({sw.Elapsed.TotalSeconds:F1}s)");
                Console.Out.Flush();
            }

            // Category 1: 300 ordinary random primitive solids (boxes, spheres, cylinders, cones) at varied scales & offsets
            var rng1 = new Random(1001);
            var primPairs = new List<(string, DMesh3, DMesh3, Ops, bool)>();
            Ops[] allOps = { Ops.Union, Ops.Difference, Ops.Intersection };
            for (int i = 0; i < 300; ++i) {
                double sc = Math.Pow(10, -1.0 + 3.0 * rng1.NextDouble()); // 0.1 .. 100
                Vector3d baseShift = (i % 3 == 0) ? new Vector3d(rng1.NextDouble() * 5000, rng1.NextDouble() * 5000, rng1.NextDouble() * 5000) : Vector3d.Zero;
                DMesh3 a = MakeRandomPrimitive(rng1, sc, baseShift);
                DMesh3 b = MakeRandomPrimitive(rng1, sc * (0.4 + 0.9 * rng1.NextDouble()), baseShift + sc * new Vector3d(rng1.NextDouble() - 0.5, rng1.NextDouble() - 0.5, rng1.NextDouble() - 0.5));
                primPairs.Add(($"prim_{i}", a, b, allOps[i % 3], false));
            }
            RunCategory("Ordinary random primitives", primPairs);

            // Category 2: 250 ordinary CAD coplanar / flush-face box & cylinder assemblies
            var rng2 = new Random(2002);
            var cadPairs = new List<(string, DMesh3, DMesh3, Ops, bool)>();
            for (int i = 0; i < 250; ++i) {
                // Integer / half-integer architectural grid coordinates with flush coplanar faces + occasional 45-deg bevels
                double w1 = 1 + rng2.Next(5), d1 = 1 + rng2.Next(5), h1 = 1 + rng2.Next(4);
                double w2 = 1 + rng2.Next(5), d2 = 1 + rng2.Next(5), h2 = 1 + rng2.Next(4);
                double ox = rng2.Next(-2, 4) * 0.5, oy = rng2.Next(-2, 4) * 0.5, oz = rng2.Next(-1, 3) * 0.5;
                DMesh3 a = MakeBox(Vector3d.Zero, new Vector3d(w1, d1, h1));
                DMesh3 b = (i % 4 == 0)
                    ? MakeCylinder(new Vector3d(ox + 0.5 * w2, oy + 0.5 * d2, oz), 0.4 * w2, h2, 24)
                    : MakeBox(new Vector3d(ox, oy, oz), new Vector3d(ox + w2, oy + d2, oz + h2));
                if (i % 5 == 0) {
                    var r45 = Matrix3d.AxisAngleD(Vector3d.AxisZ, 45.0);
                    b = TransformCopy(b, p => r45 * p);
                }
                cadPairs.Add(($"cad_{i}", a, b, allOps[i % 3], false));
            }
            RunCategory("Ordinary CAD coplanar/flush", cadPairs);

            // Category 3: 200 sequential CSG chain steps (50 4-step chains of boxes, cylinders, spheres)
            var rng3 = new Random(3003);
            int csgTotal = 0, csgFailDef = 0, csgGeomDef = 0, csgFailCS = 0, csgGeomCS = 0, csgCured = 0;
            var swCsg = Stopwatch.StartNew();
            for (int ch = 0; ch < 50; ++ch) {
                DMesh3 acc = MakeRandomPrimitive(rng3, 2.0, Vector3d.Zero);
                for (int st = 0; st < 4; ++st) {
                    DMesh3 tool = MakeRandomPrimitive(rng3, 1.0 + rng3.NextDouble(), new Vector3d(rng3.NextDouble() * 1.4 - 0.7, rng3.NextDouble() * 1.4 - 0.7, rng3.NextDouble() * 1.4 - 0.7));
                    Ops op = (st % 2 == 0) ? Ops.Union : Ops.Difference;
                    var bDef = new ExactMeshBoolean(new DMesh3(acc), new DMesh3(tool), op) { SafeRounding = true, RoundingConflictSearch = false };
                    if (!bDef.Compute() || bDef.Rounding == null || bDef.Result == null || bDef.Result.TriangleCount == 0) break;
                    csgTotal++;
                    var rd = bDef.Rounding;
                    int crd = rd.RemainingCrossedContacts - (int)typeof(MeshRoundingRepair).GetField("CrossedAtOpenParts", AnyInstance).GetValue(rd);
                    bool hgd = rd.RemainingIntersections > 0 || rd.RemainingDegenerate > 0 || rd.RemainingFalseContacts > 0 || crd > 0;
                    if (!rd.IsClean) csgFailDef++;
                    if (hgd) csgGeomDef++;
                    DMesh3 nextAcc = bDef.Result;
                    if (!rd.IsClean) {
                        var bCS = new ExactMeshBoolean(new DMesh3(acc), new DMesh3(tool), op) { SafeRounding = true, RoundingConflictSearch = true };
                        if (bCS.Compute() && bCS.Rounding != null) {
                            var rc = bCS.Rounding;
                            int crc = rc.RemainingCrossedContacts - (int)typeof(MeshRoundingRepair).GetField("CrossedAtOpenParts", AnyInstance).GetValue(rc);
                            bool hgc = rc.RemainingIntersections > 0 || rc.RemainingDegenerate > 0 || rc.RemainingFalseContacts > 0 || crc > 0;
                            if (!rc.IsClean) csgFailCS++;
                            if (hgc) {
                                csgGeomCS++;
                                var o = new RunOutcome {
                                    Spec = new CaseSpec { Id = $"csg_{ch}_{st}" }, BoolOp = bCS, Repair = rc, IsClean = rc.IsClean, HasGeometricDefect = true,
                                    Intersections = rc.RemainingIntersections, Degenerate = rc.RemainingDegenerate, FalseContacts = rc.RemainingFalseContacts, CrossedContacts = crc,
                                    MaxLength = rc.MaxLength, MaxDrift = rc.MaxDrift, FullTriangles = rc.Mesh.TriangleCount, FullVertices = rc.Mesh.VertexCount
                                };
                                var cres = HybridCurePrototype.Cure(o, limits, runSelfUnion: true);
                                if (cres.Cured) csgCured++;
                                Console.WriteLine($"    LEFTOVER [CSG] csg_{ch}_{st}: I={rc.RemainingIntersections} D={rc.RemainingDegenerate} FC={rc.RemainingFalseContacts} CC={crc} -> prototype CURED={cres.Cured} ({cres.WinningStage})");
                            }
                            if (bCS.Result != null && bCS.Result.TriangleCount > 0) nextAcc = bCS.Result;
                        }
                    }
                    acc = nextAcc;
                }
            }
            Console.WriteLine($"  {"Ordinary CSG 4-step chains",-32}: N={csgTotal,4} | default unclean={csgFailDef,3} (geom={csgGeomDef,3}) | CS=true unclean={csgFailCS,3} (geom={csgGeomCS,3}) | prototype cured={csgCured}/{csgGeomCS} ({swCsg.Elapsed.TotalSeconds:F1}s)");

            // Category 4: Real Thingi10K models (ordinary rotated pairs + self-unions across all 10 downloaded models)
            if (Directory.Exists(thingiDir)) {
                var realPairs = new List<(string, DMesh3, DMesh3, Ops, bool)>();
                foreach (string file in Directory.GetFiles(thingiDir).OrderBy(f => new FileInfo(f).Length)) {
                    string id = Path.GetFileNameWithoutExtension(file);
                    DMesh3 m = Generators.LoadMesh(file);
                    if (m == null) continue;
                    realPairs.Add(($"thingi_{id}_self", new DMesh3(m), new DMesh3(), Ops.Union, true));
                    var pairM = typeof(Generators).GetMethod("MakeRotatedPair", BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Static);
                    var tup = ((DMesh3 A, DMesh3 B))pairM.Invoke(null, new object[] { m });
                    realPairs.Add(($"thingi_{id}_rotD", new DMesh3(tup.A), new DMesh3(tup.B), Ops.Difference, true));
                    realPairs.Add(($"thingi_{id}_rotI", new DMesh3(tup.A), new DMesh3(tup.B), Ops.Intersection, true));
                    if (id != "1368057") // known >45s classification hang
                        realPairs.Add(($"thingi_{id}_rotU", new DMesh3(tup.A), new DMesh3(tup.B), Ops.Union, true));
                }
                RunCategory("Real Thingi10K (10 models)", realPairs);
            }

            Console.WriteLine($"Ordinary booleans benchmark done in {swTotal.Elapsed.TotalSeconds:F1}s.");
            return 0;
        }

        static DMesh3 MakeBox(Vector3d lo, Vector3d hi)
        {
            var m = new DMesh3();
            Vector3d[] v = {
                new Vector3d(lo.x, lo.y, lo.z), new Vector3d(hi.x, lo.y, lo.z), new Vector3d(hi.x, hi.y, lo.z), new Vector3d(lo.x, hi.y, lo.z),
                new Vector3d(lo.x, lo.y, hi.z), new Vector3d(hi.x, lo.y, hi.z), new Vector3d(hi.x, hi.y, hi.z), new Vector3d(lo.x, hi.y, hi.z)
            };
            for (int i = 0; i < 8; ++i) m.AppendVertex(v[i]);
            int[,] f = {
                {0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,1,5},{0,5,4},
                {1,2,6},{1,6,5},{2,3,7},{2,7,6},{3,0,4},{3,4,7}
            };
            for (int i = 0; i < 12; ++i) m.AppendTriangle(f[i, 0], f[i, 1], f[i, 2]);
            return m;
        }

        static DMesh3 MakeCylinder(Vector3d baseCenter, double rad, double h, int n)
        {
            var m = new DMesh3();
            int bCtr = m.AppendVertex(baseCenter);
            int tCtr = m.AppendVertex(baseCenter + new Vector3d(0, 0, h));
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2.0 * Math.PI * i / n;
                double dx = rad * Math.Cos(a), dy = rad * Math.Sin(a);
                bot[i] = m.AppendVertex(baseCenter + new Vector3d(dx, dy, 0));
                top[i] = m.AppendVertex(baseCenter + new Vector3d(dx, dy, h));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bCtr, bot[j], bot[i]);
                m.AppendTriangle(tCtr, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        static DMesh3 MakeSphere(Vector3d ctr, double rad, int stacks, int slices)
        {
            var m = new DMesh3();
            int south = m.AppendVertex(ctr + new Vector3d(0, 0, -rad));
            int north = m.AppendVertex(ctr + new Vector3d(0, 0, +rad));
            int[,] ring = new int[stacks - 1, slices];
            for (int s = 1; s < stacks; ++s) {
                double phi = -0.5 * Math.PI + Math.PI * s / stacks;
                double z = rad * Math.Sin(phi), r = rad * Math.Cos(phi);
                for (int i = 0; i < slices; ++i) {
                    double th = 2.0 * Math.PI * i / slices;
                    ring[s - 1, i] = m.AppendVertex(ctr + new Vector3d(r * Math.Cos(th), r * Math.Sin(th), z));
                }
            }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(south, ring[0, j], ring[0, i]);
                m.AppendTriangle(north, ring[stacks - 2, i], ring[stacks - 2, j]);
            }
            for (int s = 0; s < stacks - 2; ++s)
                for (int i = 0; i < slices; ++i) {
                    int j = (i + 1) % slices;
                    m.AppendTriangle(ring[s, i], ring[s, j], ring[s + 1, j]);
                    m.AppendTriangle(ring[s, i], ring[s + 1, j], ring[s + 1, i]);
                }
            return m;
        }

        static DMesh3 MakeRandomPrimitive(Random rng, double sc, Vector3d center)
        {
            int kind = rng.Next(3);
            DMesh3 m;
            if (kind == 0) {
                Vector3d ext = new Vector3d(0.4 + rng.NextDouble(), 0.4 + rng.NextDouble(), 0.4 + rng.NextDouble()) * sc;
                m = MakeBox(-0.5 * ext, 0.5 * ext);
            } else if (kind == 1) {
                m = MakeCylinder(new Vector3d(0, 0, -0.5 * sc), (0.3 + 0.4 * rng.NextDouble()) * sc, sc, 12 + rng.Next(13));
            } else {
                m = MakeSphere(Vector3d.Zero, (0.4 + 0.4 * rng.NextDouble()) * sc, 8, 14);
            }
            var rot = Matrix3d.AxisAngleD(Vector3d.AxisZ, rng.NextDouble() * 360.0)
                    * Matrix3d.AxisAngleD(Vector3d.AxisY, rng.NextDouble() * 360.0)
                    * Matrix3d.AxisAngleD(Vector3d.AxisX, rng.NextDouble() * 360.0);
            return TransformCopy(m, p => rot * p + center);
        }
    }
}
