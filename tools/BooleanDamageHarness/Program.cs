using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using g3;
using gs;

namespace DamageStudy
{
    public static class Program
    {
        // Exact same damage kinds and steps as the MeshRobustRepair damage study (bughunt-g5-damage)
        static readonly (string Type, double[] Levels)[] DamageGrid = new (string, double[])[]
        {
            ("patch_hole", new[] { 0.001, 0.01, 0.05, 0.15, 0.35 }),
            ("scattered_holes", new[] { 0.001, 0.01, 0.05, 0.15, 0.35 }),
            ("flipped_tris", new[] { 0.001, 0.01, 0.05, 0.15, 0.35 }),
            ("moved_verts", new[] { 0.001, 0.01, 0.05, 0.15, 0.35 }),
            ("overlapping_body", new[] { 0.01, 0.05, 0.15, 0.35 }),
            ("doubled_tris", new[] { 0.001, 0.01, 0.05, 0.15, 0.50 }),
            ("cutout_wall", new[] { 0.01, 0.05, 0.15, 0.35 }),
            ("t_junctions", new[] { 0.001, 0.01, 0.05, 0.15, 0.35 }),
            ("mix_patch_flip", new[] { 0.05, 0.15 }),
            ("mix_scat_tjunc", new[] { 0.05, 0.15 }),
            ("mix_move_double", new[] { 0.05, 0.15 }),
            ("mix_overlap_flip", new[] { 0.05, 0.15 })
        };

        sealed class PairSpec
        {
            public int PairIndex { get; set; }
            public int ModelA { get; set; }
            public int ModelB { get; set; }
            public int TrisA { get; set; }
            public int TrisB { get; set; }
            public string Op { get; set; }
            public int DamagedSide { get; set; } // 0 = A, 1 = B
            public double ScaleB { get; set; }
            public double RotAxisX { get; set; }
            public double RotAxisY { get; set; }
            public double RotAxisZ { get; set; }
            public double RotAngleDeg { get; set; }
            public double ShiftX { get; set; }
            public double ShiftY { get; set; }
            public double ShiftZ { get; set; }
            public double CachedABVol { get; set; }
            public double BaseRefVol { get; set; }
            public int BaseBodies { get; set; }
            public int BaseHollows { get; set; }
            public int BaseTris { get; set; }
            public long BaseMs { get; set; }
        }

        public static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
            CultureInfo.DefaultThreadCurrentUICulture = CultureInfo.InvariantCulture;

            if (args.Length == 0)
            {
                Console.WriteLine("Usage: BooleanDamageHarness --gate | --build-pairs <modelIdsJson> <stlDir> <pairsJson> [count] | --pilot5 <pairsJson> <stlDir> | --run <pairsJson> <stlDir> <outCsv> [maxPairs] [offset] [timeoutSec]");
                return 1;
            }

            if (args[0] == "--gate")
                return RunSyntheticGate();
            if (args[0] == "--build-pairs")
            {
                int count = args.Length > 4 ? int.Parse(args[4]) : 40;
                return BuildPairs(args[1], args[2], args[3], count);
            }
            if (args[0] == "--pilot5")
                return RunPilot5(args[1], args[2]);
            if (args[0] == "--run")
            {
                int maxPairs = args.Length > 4 ? int.Parse(args[4]) : 40;
                int offset = args.Length > 5 ? int.Parse(args[5]) : 0;
                int timeoutSec = args.Length > 6 ? int.Parse(args[6]) : 30;
                return RunSweep(args[1], args[2], args[3], maxPairs, offset, timeoutSec);
            }
            return 1;
        }

        static ExactMeshBoolean.Operations ToG3Op(BooleanJudge.BoolOp op)
        {
            switch (op)
            {
                case BooleanJudge.BoolOp.Union: return ExactMeshBoolean.Operations.Union;
                case BooleanJudge.BoolOp.Difference: return ExactMeshBoolean.Operations.Difference;
                case BooleanJudge.BoolOp.Intersection: return ExactMeshBoolean.Operations.Intersection;
                default: throw new ArgumentOutOfRangeException(nameof(op));
            }
        }

        static BooleanJudge.BoolOp ParseOp(string s)
        {
            return (BooleanJudge.BoolOp)Enum.Parse(typeof(BooleanJudge.BoolOp), s);
        }

        static DMesh3 ReadMesh(string stlDir, int id)
        {
            string[] exts = { ".stl", ".obj", ".off", ".ply" };
            foreach (var ext in exts)
            {
                string path = Path.Combine(stlDir, id + ext);
                if (!File.Exists(path)) continue;
                var builder = new DMesh3Builder();
                var reader = new StandardMeshReader { MeshBuilder = builder };
                var res = reader.Read(path, ReadOptions.Defaults);
                if (res.code == IOCode.Ok && builder.Meshes.Count > 0)
                    return builder.Meshes[0];
            }
            return null;
        }

        static DMesh3 TransformB(DMesh3 rawB, PairSpec spec)
        {
            DMesh3 b = new DMesh3(rawB);
            AxisAlignedBox3d bb = b.CachedBounds;
            Vector3d c = bb.Center;
            MeshTransforms.Translate(b, -c);
            MeshTransforms.Scale(b, spec.ScaleB);
            Vector3d axis = new Vector3d(spec.RotAxisX, spec.RotAxisY, spec.RotAxisZ).Normalized;
            MeshTransforms.Rotate(b, Vector3d.Zero, Quaterniond.AxisAngleD(axis, spec.RotAngleDeg));
            MeshTransforms.Translate(b, new Vector3d(spec.ShiftX, spec.ShiftY, spec.ShiftZ));
            return b;
        }

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int edgeVerts = 5)
        {
            return new GridBox3Generator
            {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))),
                EdgeVertices = edgeVerts,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        static int RunSyntheticGate()
        {
            Console.WriteLine("=== BOOLEAN JUDGE SYNTHETIC GATE ===");
            int fails = 0;
            DMesh3 boxA = MakeBox(0, 0, 0, 10, 10, 10, 6);
            DMesh3 boxB = MakeBox(5, 2, 2, 13, 8, 8, 6);
            var rA = DamageGenerator.ToRawMesh(boxA);
            var rB = DamageGenerator.ToRawMesh(boxB);
            var bA = new RawBvh(rA);
            var bB = new RawBvh(rB);

            foreach (var op in new[] { BooleanJudge.BoolOp.Union, BooleanJudge.BoolOp.Difference, BooleanJudge.BoolOp.Intersection })
            {
                var p = new SolidBooleanPipeline(new DMesh3(boxA), new DMesh3(boxB), ToG3Op(op));
                bool ok = p.Compute();
                if (!ok) { Console.WriteLine($"FAIL baseline {op}: {p.Status} {p.Error}"); fails++; continue; }
                var rRes = DamageGenerator.ToRawMesh(p.Result);
                var jr = BooleanJudge.Judge(rA, bA, rB, bB, op, rRes, null, null, 0, null, false, 0.0, 101u);
                Console.WriteLine($"[GOOD] {op,-12} -> {jr.Verdict} (refVol={jr.RefVolume:F2}, repVol={jr.RepVolume:F2}, volErr={jr.RelVolError:F5}, iou={jr.InOutIoU:F4}, reasons={jr.Reasons})");
                if (jr.Verdict != JudgeVerdict.Right) fails++;
            }

            // Planted fault 1: returning A unchanged for Difference
            var j1 = BooleanJudge.Judge(rA, bA, rB, bB, BooleanJudge.BoolOp.Difference, rA, null, null, 0, null, false, 0.0, 201u);
            Console.WriteLine($"[FAULT_A_UNCHANGED_DIFF] -> {j1.Verdict} (volErr={j1.RelVolError:F4}, repFar={j1.RepToRefFarShare:F4}, iou={j1.InOutIoU:F4}, reasons={j1.Reasons})");
            if (j1.Verdict != JudgeVerdict.Wrong) fails++;

            // Planted fault 2: filled cut (boxA with interior pocket removed -> returning solid boxA for Difference)
            var pU = new SolidBooleanPipeline(new DMesh3(boxA), new DMesh3(boxB), ExactMeshBoolean.Operations.Union);
            pU.Compute();
            var rU = DamageGenerator.ToRawMesh(pU.Result);
            var j2 = BooleanJudge.Judge(rA, bA, rB, bB, BooleanJudge.BoolOp.Intersection, rU, null, null, 0, null, false, 0.0, 202u);
            Console.WriteLine($"[FAULT_UNION_AS_INTER]   -> {j2.Verdict} (volErr={j2.RelVolError:F4}, reasons={j2.Reasons})");
            if (j2.Verdict != JudgeVerdict.Wrong) fails++;

            // Planted fault 3: flipped orientation
            DMesh3 flipRes = new DMesh3(pU.Result);
            flipRes.ReverseOrientation(false);
            var j3 = BooleanJudge.Judge(rA, bA, rB, bB, BooleanJudge.BoolOp.Union, DamageGenerator.ToRawMesh(flipRes), null, null, 0, null, false, 0.0, 203u);
            Console.WriteLine($"[FAULT_FLIPPED_UNION]    -> {j3.Verdict} (reasons={j3.Reasons})");
            if (j3.Verdict != JudgeVerdict.Wrong) fails++;

            // Planted fault 4: missing 1 triangle
            DMesh3 openRes = new DMesh3(pU.Result);
            openRes.RemoveTriangle(0);
            var j4 = BooleanJudge.Judge(rA, bA, rB, bB, BooleanJudge.BoolOp.Union, DamageGenerator.ToRawMesh(openRes), null, null, 0, null, false, 0.0, 204u);
            Console.WriteLine($"[FAULT_OPEN_UNION]       -> {j4.Verdict} (reasons={j4.Reasons})");
            if (j4.Verdict != JudgeVerdict.Wrong) fails++;

            Console.WriteLine($"SYNTHETIC GATE: failures={fails}");
            return fails == 0 ? 0 : 2;
        }

        static int BuildPairs(string modelIdsJson, string stlDir, string pairsJson, int targetCount)
        {
            var ids = JsonSerializer.Deserialize<List<int>>(File.ReadAllText(modelIdsJson));
            var meshes = new Dictionary<int, DMesh3>();
            var raws = new Dictionary<int, RawMesh>();
            var bvhs = new Dictionary<int, RawBvh>();
            var validIds = new List<int>();
            foreach (int id in ids)
            {
                DMesh3 m = ReadMesh(stlDir, id);
                if (m == null || MeshRobustRepair.NotCleanReason(m, true) != "")
                {
                    Console.WriteLine($"SKIP clean check: {id}");
                    continue;
                }
                RawMesh r = DamageGenerator.ToRawMesh(m);
                var b = new RawBvh(r);
                meshes[id] = m;
                raws[id] = r;
                bvhs[id] = b;
                validIds.Add(id);
            }
            Console.WriteLine($"Loaded {validIds.Count}/{ids.Count} clean Thingi10K meshes.");

            var pairs = new List<PairSpec>();
            int diffCount = 0;
            for (int p = 0; p < validIds.Count && pairs.Count < targetCount; ++p)
            {
                int idA = validIds[p];
                DMesh3 mA = meshes[idA];
                RawMesh rA = raws[idA];
                RawBvh bvhA = bvhs[idA];
                AxisAlignedBox3d bbA = mA.CachedBounds;
                double diagA = rA.Diag;
                if (diagA <= 0 || rA.SignedVolume <= 0) continue;

                BooleanJudge.BoolOp op = (p % 3 == 0) ? BooleanJudge.BoolOp.Union
                    : (p % 3 == 1) ? BooleanJudge.BoolOp.Difference
                    : BooleanJudge.BoolOp.Intersection;
                int damagedSide;
                if (op == BooleanJudge.BoolOp.Difference)
                    damagedSide = (diffCount++ % 2 == 0) ? 1 : 0; // alternate B (tool/sheet) and A (workpiece)
                else
                    damagedSide = p % 2;

                PairSpec chosen = null;
                var rng = new Random((int)DamageGenerator.HashSeed(20261227, idA, p, 99));

                // Try partner candidates starting at (p+1)
                for (int off = 1; off <= 6 && chosen == null; ++off)
                {
                    int idB = validIds[(p + off) % validIds.Count];
                    DMesh3 mBorig = meshes[idB];
                    RawMesh rBorig = raws[idB];
                    if (rBorig.Diag <= 0 || rBorig.SignedVolume <= 0) continue;

                    for (int attempt = 0; attempt < 8 && chosen == null; ++attempt)
                    {
                        double relSize = 0.55 + 0.30 * rng.NextDouble();
                        double scaleB = (relSize * diagA) / rBorig.Diag;
                        Vector3d axis = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1);
                        if (axis.LengthSquared < 1e-6) axis = new Vector3d(0.37, 0.71, 0.59);
                        axis.Normalize();
                        double angle = 19.0 + 54.0 * rng.NextDouble();

                        // Pick a surface triangle of A so B reliably overlaps A's boundary
                        int seedTri = rng.Next(rA.TriCount);
                        double sx = (rA.Vx[rA.Ta[seedTri]] + rA.Vx[rA.Tb[seedTri]] + rA.Vx[rA.Tc[seedTri]]) / 3.0;
                        double sy = (rA.Vy[rA.Ta[seedTri]] + rA.Vy[rA.Tb[seedTri]] + rA.Vy[rA.Tc[seedTri]]) / 3.0;
                        double sz = (rA.Vz[rA.Ta[seedTri]] + rA.Vz[rA.Tb[seedTri]] + rA.Vz[rA.Tc[seedTri]]) / 3.0;
                        Vector3d cA = bbA.Center;
                        double tMix = 0.05 + 0.35 * rng.NextDouble();
                        Vector3d shift = new Vector3d(sx + tMix * (cA.x - sx), sy + tMix * (cA.y - sy), sz + tMix * (cA.z - sz));

                        var cand = new PairSpec
                        {
                            PairIndex = p,
                            ModelA = idA,
                            ModelB = idB,
                            TrisA = rA.TriCount,
                            TrisB = rBorig.TriCount,
                            Op = op.ToString(),
                            DamagedSide = damagedSide,
                            ScaleB = scaleB,
                            RotAxisX = axis.x,
                            RotAxisY = axis.y,
                            RotAxisZ = axis.z,
                            RotAngleDeg = angle,
                            ShiftX = shift.x,
                            ShiftY = shift.y,
                            ShiftZ = shift.z
                        };

                        DMesh3 mB = TransformB(mBorig, cand);
                        RawMesh rB = DamageGenerator.ToRawMesh(mB);
                        RawBvh bvhB = new RawBvh(rB);
                        double vAB = BooleanJudge.EstimateIntersectionVolume(rA, bvhA, rB, bvhB, 8192);
                        double minV = Math.Min(rA.SignedVolume, rB.SignedVolume);
                        if (vAB < 0.08 * minV || vAB > 0.80 * minV) continue;

                        double vExp = op == BooleanJudge.BoolOp.Union ? rA.SignedVolume + rB.SignedVolume - vAB
                            : op == BooleanJudge.BoolOp.Difference ? rA.SignedVolume - vAB
                            : vAB;
                        if (vExp < 0.08 * rA.SignedVolume && op != BooleanJudge.BoolOp.Intersection) continue;
                        if (vExp < 0.05 * minV) continue;

                        // Verify clean baseline SolidBooleanPipeline succeeds cleanly and judge calls it Right
                        using (var cts = new CancellationTokenSource(TimeSpan.FromSeconds(25)))
                        {
                            var sw = Stopwatch.StartNew();
                            var pipe = new SolidBooleanPipeline(new DMesh3(mA), mB, ToG3Op(op))
                            {
                                RepairOnRefusalRemember = false,
                                Cancellation = cts.Token
                            };
                            bool ok = false;
                            try { ok = pipe.Compute(); } catch { ok = false; }
                            sw.Stop();
                            if (!ok || pipe.Result == null || pipe.Result.TriangleCount == 0) continue;
                            if (pipe.Report.ResultKind != SolidBooleanResultKind.Solid &&
                                pipe.Report.ResultKind != SolidBooleanResultKind.SolidWithContacts) continue;
                            if (sw.ElapsedMilliseconds > 8000) continue;

                            double vABHi = BooleanJudge.EstimateIntersectionVolume(rA, bvhA, rB, bvhB, 32768);
                            RawMesh baseOut = DamageGenerator.ToRawMesh(pipe.Result);
                            var jr = BooleanJudge.Judge(rA, bvhA, rB, bvhB, op, baseOut, null, null, damagedSide, null, false, 0.0,
                                DamageGenerator.HashSeed(999, idA, idB, p), vABHi);
                            if (jr.Verdict != JudgeVerdict.Right)
                            {
                                Console.WriteLine($"  baseline reject p={p} {idA}/{idB} {op}: {jr.Reasons}");
                                continue;
                            }

                            cand.CachedABVol = vABHi;
                            cand.BaseRefVol = jr.RefVolume;
                            cand.BaseBodies = jr.RepTopo.Bodies;
                            cand.BaseHollows = jr.RepTopo.Hollows;
                            cand.BaseTris = pipe.Result.TriangleCount;
                            cand.BaseMs = sw.ElapsedMilliseconds;
                            chosen = cand;
                        }
                    }
                }

                if (chosen != null)
                {
                    pairs.Add(chosen);
                    Console.WriteLine($"  PAIR [{pairs.Count:D2}/{targetCount}] A={chosen.ModelA}({chosen.TrisA}) {chosen.Op,-12} B={chosen.ModelB}({chosen.TrisB}) dmg={(chosen.DamagedSide == 0 ? "A" : "B")} baseBodies={chosen.BaseBodies} baseHollows={chosen.BaseHollows} baseMs={chosen.BaseMs}");
                }
                else
                {
                    Console.WriteLine($"  MISS pair for p={p} A={idA}");
                }
            }

            File.WriteAllText(pairsJson, JsonSerializer.Serialize(pairs, new JsonSerializerOptions { WriteIndented = true }));
            Console.WriteLine($"Built {pairs.Count}/{targetCount} verified pairs -> {pairsJson}");
            return pairs.Count >= Math.Min(targetCount, 5) ? 0 : 3;
        }

        static int RunPilot5(string pairsJson, string stlDir)
        {
            var pairs = JsonSerializer.Deserialize<List<PairSpec>>(File.ReadAllText(pairsJson)).Take(5).ToList();
            Console.WriteLine($"=== 5-PAIR JUDGE CHECK (clean + planted faults) ===");
            int fails = 0;
            for (int i = 0; i < pairs.Count; ++i)
            {
                var spec = pairs[i];
                DMesh3 mA = ReadMesh(stlDir, spec.ModelA);
                DMesh3 mB = TransformB(ReadMesh(stlDir, spec.ModelB), spec);
                RawMesh rA = DamageGenerator.ToRawMesh(mA);
                RawMesh rB = DamageGenerator.ToRawMesh(mB);
                RawBvh bvhA = new RawBvh(rA);
                RawBvh bvhB = new RawBvh(rB);
                var op = ParseOp(spec.Op);

                var pipe = new SolidBooleanPipeline(new DMesh3(mA), new DMesh3(mB), ToG3Op(op)) { RepairOnRefusalRemember = false };
                bool ok = pipe.Compute();
                if (!ok) { Console.WriteLine($"FAIL pilot pair {i}: {pipe.Status} {pipe.Error}"); fails++; continue; }

                RawMesh baseRaw = DamageGenerator.ToRawMesh(pipe.Result);
                var jrClean = BooleanJudge.Judge(rA, bvhA, rB, bvhB, op, baseRaw, null, null, spec.DamagedSide, null, false, 0.0,
                    DamageGenerator.HashSeed(111, spec.ModelA, spec.ModelB, i), spec.CachedABVol, spec.BaseBodies, spec.BaseHollows);
                Console.WriteLine($"[PAIR {i} CLEAN] A={spec.ModelA} {spec.Op,-12} B={spec.ModelB} -> {jrClean.Verdict} (volErr={jrClean.RelVolError:F5}, iou={jrClean.InOutIoU:F4}, repFar={jrClean.RepToRefFarShare:F4}, undamLost={jrClean.UndamagedRefToRepFarShare:F4}, reasons={jrClean.Reasons})");
                if (jrClean.Verdict != JudgeVerdict.Right) fails++;

                // Plant a wrong result on each pair (different fault types across the 5 pairs, guaranteeing >1 planted wrong!)
                DMesh3 faulty = new DMesh3(pipe.Result);
                string faultLabel;
                if (i == 0)
                {
                    // Return A unchanged (classic ignored tool / lost operation fault)
                    faulty = new DMesh3(mA);
                    faultLabel = "planted_return_A_unchanged";
                }
                else if (i == 1)
                {
                    // Uniform volume scale error (+1.5% volume)
                    MeshTransforms.Scale(faulty, 1.005);
                    faultLabel = "planted_1.5pct_vol_scale";
                }
                else if (i == 2)
                {
                    // Flip orientation inside out
                    faulty.ReverseOrientation(false);
                    faultLabel = "planted_inside_out";
                }
                else if (i == 3)
                {
                    // Delete one triangle (open boundary)
                    faulty.RemoveTriangle(faulty.TriangleIndices().First());
                    faultLabel = "planted_open_hole";
                }
                else
                {
                    // Add a detached floating speck box far outside
                    double d = rA.Diag;
                    DMesh3 speck = MakeBox(rA.MaxX + 0.5 * d, rA.MaxY + 0.5 * d, rA.MaxZ + 0.5 * d,
                        rA.MaxX + 0.55 * d, rA.MaxY + 0.55 * d, rA.MaxZ + 0.55 * d, 3);
                    MeshEditor.Append(faulty, speck);
                    faultLabel = "planted_floating_speck";
                }

                var jrFault = BooleanJudge.Judge(rA, bvhA, rB, bvhB, op, DamageGenerator.ToRawMesh(faulty), null, null, spec.DamagedSide, null, false, 0.0,
                    DamageGenerator.HashSeed(222, spec.ModelA, spec.ModelB, i), spec.CachedABVol, spec.BaseBodies, spec.BaseHollows);
                Console.WriteLine($"[PAIR {i} FAULT] {faultLabel,-26} -> {jrFault.Verdict} (volErr={jrFault.RelVolError:F4}, iou={jrFault.InOutIoU:F4}, reasons={jrFault.Reasons})");
                if (jrFault.Verdict != JudgeVerdict.Wrong) fails++;
            }

            Console.WriteLine($"5-PAIR JUDGE CHECK SUMMARY: failures={fails}");
            return fails == 0 ? 0 : 2;
        }

        static bool HasDefectOrUncertaintyMark(SolidBooleanPipeline pipe)
        {
            var r = pipe.Report;
            if (r == null) return false;
            if (r.RepairVolumeNotConfirmed) return true;
            if (r.ClosedOpeningNotConfirmed) return true;
            if (r.ResultKind == SolidBooleanResultKind.SolidNotClean) return true;
            if (r.InputsWithFilledHollows != null && r.InputsWithFilledHollows.Count > 0) return true;
            if (r.DoubledInputs != null && r.DoubledInputs.Exists(d => d.UnclearSides)) return true;
            if (r.TurnedInputs != null && r.TurnedInputs.Exists(u => u.UnclearParts > 0)) return true;
            if (r.LeftOutVolumeShare > pipe.RepairOnRefusalMaxResultError) return true;
            if (r.DividedSpaceVolumeShare > pipe.RepairOnRefusalMaxResultError) return true;
            if (r.RepairLostParts > 0) return true;
            if (r.RoundingRemoved != null && r.RoundingRemoved.Count > 0) return true;
            if (r.InputDegenerateKept > 0) return true;
            return false;
        }

        static string BuildMarksSummary(SolidBooleanPipeline pipe)
        {
            var r = pipe.Report;
            if (r == null) return "None";
            var m = new List<string>();
            if (r.RepairVolumeNotConfirmed) m.Add("RepairVolumeNotConfirmed");
            if (r.ClosedOpeningNotConfirmed) m.Add("ClosedOpeningNotConfirmed");
            if (r.ResultKind == SolidBooleanResultKind.SolidNotClean) m.Add("SolidNotClean");
            if (r.InputsWithFilledHollows != null && r.InputsWithFilledHollows.Count > 0) m.Add("FilledHollows");
            if (r.DoubledInputs != null && r.DoubledInputs.Exists(d => d.UnclearSides)) m.Add("UnclearSides");
            if (r.TurnedInputs != null && r.TurnedInputs.Exists(u => u.UnclearParts > 0)) m.Add("UnclearTurned");
            if (r.LeftOutVolumeShare > pipe.RepairOnRefusalMaxResultError) m.Add("LeftOut>" + pipe.RepairOnRefusalMaxResultError.ToString("G2", CultureInfo.InvariantCulture));
            if (r.DividedSpaceVolumeShare > pipe.RepairOnRefusalMaxResultError) m.Add("DividedSpace");
            if (r.RepairLostParts > 0) m.Add("LostParts=" + r.RepairLostParts);
            if (r.RoundingRemoved != null && r.RoundingRemoved.Count > 0) m.Add("RoundingRemoved=" + r.RoundingRemoved.Count);
            if (r.InputDegenerateKept > 0) m.Add("InputDegenerateKept=" + r.InputDegenerateKept);
            return m.Count == 0 ? "None" : string.Join("|", m);
        }

        static string CsvSafe(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            return s.Replace(",", ";").Replace("\n", " ").Replace("\r", "").Replace("\"", "'");
        }

        static int RunSweep(string pairsJson, string stlDir, string outCsv, int maxPairs, int offset, int timeoutSec)
        {
            var allPairs = JsonSerializer.Deserialize<List<PairSpec>>(File.ReadAllText(pairsJson));
            var slice = allPairs.Skip(offset).Take(maxPairs).ToList();

            bool writeHeader = !File.Exists(outCsv);
            if (writeHeader)
            {
                File.WriteAllText(outCsv,
                    "pair_idx,model_a,model_b,op,damaged_side,tris_dmg,damage_type,target_share,actual_share,compute_ok,timed_out,elapsed_ms,status,result_kind,route,repair_path,repair_refused,marked,marks,dropped_io,turned_count,doubled_count,leftout_count,leftout_share,closed_open_share,judge_verdict,outcome,judge_reasons,vol_err,iou,undam_lost,rep_far,near_disagree,base_bodies,rep_bodies,base_hollows,rep_hollows,error\n");
            }

            var doneKeys = new HashSet<string>();
            if (!writeHeader)
            {
                foreach (var line in File.ReadAllLines(outCsv).Skip(1))
                {
                    var p = line.Split(',');
                    if (p.Length >= 8) doneKeys.Add($"{p[0]}|{p[6]}|{p[7]}");
                }
            }

            var globalSw = Stopwatch.StartNew();
            int completed = 0;

            for (int localIdx = 0; localIdx < slice.Count; ++localIdx)
            {
                var spec = slice[localIdx];
                DMesh3 cleanA = ReadMesh(stlDir, spec.ModelA);
                DMesh3 cleanB = TransformB(ReadMesh(stlDir, spec.ModelB), spec);
                RawMesh rA = DamageGenerator.ToRawMesh(cleanA);
                RawMesh rB = DamageGenerator.ToRawMesh(cleanB);
                RawBvh bvhA = new RawBvh(rA);
                RawBvh bvhB = new RawBvh(rB);
                var op = ParseOp(spec.Op);

                RawMesh dmgRefRaw = spec.DamagedSide == 0 ? rA : rB;
                int dmgModelId = spec.DamagedSide == 0 ? spec.ModelA : spec.ModelB;
                int cleanDmgComps = IndependentJudge.CountConnectedComponents(dmgRefRaw);

                var pairRows = new List<string>(50);
                for (int ti = 0; ti < DamageGrid.Length; ++ti)
                {
                    string dtype = DamageGrid[ti].Type;
                    double[] levels = DamageGrid[ti].Levels;
                    for (int li = 0; li < levels.Length; ++li)
                    {
                        double targetShare = levels[li];
                        string key = $"{spec.PairIndex}|{dtype}|{targetShare.ToString("G", CultureInfo.InvariantCulture)}";
                        if (doneKeys.Contains(key)) continue;

                        uint seed = DamageGenerator.HashSeed(20261227, dmgModelId, ti, li);
                        DamagedCase dc = DamageGenerator.ApplyDamage(dmgRefRaw, dtype, targetShare, seed, spec.PairIndex);
                        int damagedComps = dc.HasHoleDamage
                            ? IndependentJudge.CountConnectedComponents(DamageGenerator.ToRawMesh(dc.DamagedMesh))
                            : cleanDmgComps;

                        DMesh3 inA = spec.DamagedSide == 0 ? dc.DamagedMesh : new DMesh3(cleanA);
                        DMesh3 inB = spec.DamagedSide == 1 ? dc.DamagedMesh : new DMesh3(cleanB);

                        var caseSw = Stopwatch.StartNew();
                        bool timedOut = false;
                        bool ok = false;
                        string status = "None";
                        string resultKind = "None";
                        string route = "";
                        string repairPath = "None";
                        bool repairRefused = false;
                        bool marked = false;
                        string marks = "None";
                        int droppedIo = 0, turnedCnt = 0, doubledCnt = 0, leftOutCnt = 0;
                        double leftOutShare = 0, closedOpenShare = 0;
                        string error = "";
                        DMesh3 resultMesh = null;

                        using (var cts = new CancellationTokenSource(TimeSpan.FromSeconds(timeoutSec)))
                        {
                            try
                            {
                                var pipe = new SolidBooleanPipeline(inA, inB, ToG3Op(op))
                                {
                                    RepairOnRefusalRemember = false,
                                    Cancellation = cts.Token
                                };
                                ok = pipe.Compute();
                                status = pipe.Status.ToString();
                                if (pipe.Status == SolidBooleanPipeline.PipelineStatus.Cancelled || cts.IsCancellationRequested)
                                    timedOut = true;
                                var rep = pipe.Report;
                                resultKind = rep.ResultKind.ToString();
                                route = string.Join(">", rep.Route.Select(s => s.Name));
                                if (rep.RepairedInputs.Count > 0)
                                    repairPath = string.Join("|", rep.RepairedInputs.Select(ri => ri.Index + ":" + ri.RepairPath));
                                repairRefused = rep.RepairResultRefused;
                                marked = ok && HasDefectOrUncertaintyMark(pipe);
                                marks = ok ? BuildMarksSummary(pipe) : "None";
                                droppedIo = rep.DroppedInsideOutComponents.Count;
                                turnedCnt = rep.TurnedInputs.Count;
                                doubledCnt = rep.DoubledInputs.Count;
                                leftOutCnt = rep.LeftOutParts.Count;
                                leftOutShare = rep.LeftOutVolumeShare;
                                closedOpenShare = rep.ClosedOpeningVolumeShare;
                                error = CsvSafe(pipe.Error);
                                resultMesh = pipe.Result;
                            }
                            catch (OperationCanceledException)
                            {
                                timedOut = true;
                                status = "Cancelled";
                            }
                            catch (Exception ex)
                            {
                                ok = false;
                                status = "Exception";
                                error = CsvSafe(ex.GetType().Name + ":" + ex.Message);
                            }
                        }
                        caseSw.Stop();

                        string verdict = "NA";
                        string outcome;
                        string jReasons = "";
                        double volErr = 0, iou = 0, undamLost = 0, repFar = 0, nearDis = 0;
                        int bRep = 0, hRep = 0;

                        if (timedOut)
                        {
                            outcome = "timeout";
                        }
                        else if (!ok)
                        {
                            outcome = "refused";
                        }
                        else
                        {
                            RawMesh repRaw = DamageGenerator.ToRawMesh(resultMesh);
                            RawBvh addedBvh = dc.AddedBody != null ? new RawBvh(dc.AddedBody) : null;
                            BooleanJudgeResult jr = BooleanJudge.Judge(
                                rA, bvhA, rB, bvhB, op, repRaw,
                                dc.AddedBody, addedBvh, spec.DamagedSide,
                                dc.DeletedRefTriMask, dc.HasHoleDamage, dc.MaxVertexJitter,
                                seed ^ 0xA5A5A5A5u, spec.CachedABVol,
                                spec.BaseBodies, spec.BaseHollows,
                                damagedComps, cleanDmgComps);
                            verdict = jr.Verdict.ToString();
                            jReasons = CsvSafe(jr.Reasons);
                            volErr = jr.RelVolError;
                            iou = jr.InOutIoU;
                            undamLost = jr.UndamagedRefToRepFarShare;
                            repFar = jr.RepToRefFarShare;
                            nearDis = jr.NearSurfaceDisagree;
                            bRep = jr.RepTopo.Bodies;
                            hRep = jr.RepTopo.Hollows;

                            if (jr.Verdict == JudgeVerdict.Right)
                                outcome = marked ? "right_marked" : "right";
                            else if (jr.Verdict == JudgeVerdict.Unclear)
                                outcome = marked ? "unclear_marked" : "unclear";
                            else if (marked)
                                outcome = "wrong_marked";
                            else
                                outcome = "wrong_unmarked";
                        }

                        string line = string.Join(",",
                            spec.PairIndex, spec.ModelA, spec.ModelB, spec.Op,
                            spec.DamagedSide == 0 ? "A" : "B",
                            dmgRefRaw.TriCount, dtype,
                            targetShare.ToString("G", CultureInfo.InvariantCulture),
                            dc.ActualDamageShare.ToString("F5", CultureInfo.InvariantCulture),
                            ok ? "1" : "0",
                            timedOut ? "1" : "0",
                            caseSw.ElapsedMilliseconds,
                            status, resultKind, CsvSafe(route), CsvSafe(repairPath),
                            repairRefused ? "1" : "0",
                            marked ? "1" : "0",
                            CsvSafe(marks),
                            droppedIo, turnedCnt, doubledCnt, leftOutCnt,
                            double.IsInfinity(leftOutShare) ? "Inf" : leftOutShare.ToString("F5", CultureInfo.InvariantCulture),
                            double.IsInfinity(closedOpenShare) ? "Inf" : closedOpenShare.ToString("F5", CultureInfo.InvariantCulture),
                            verdict, outcome, jReasons,
                            volErr.ToString("F5", CultureInfo.InvariantCulture),
                            iou.ToString("F4", CultureInfo.InvariantCulture),
                            undamLost.ToString("F4", CultureInfo.InvariantCulture),
                            repFar.ToString("F4", CultureInfo.InvariantCulture),
                            nearDis.ToString("F4", CultureInfo.InvariantCulture),
                            spec.BaseBodies, bRep, spec.BaseHollows, hRep,
                            error);
                        pairRows.Add(line);
                        File.AppendAllText(outCsv, line + "\n");
                    }
                }

                completed++;
                int wu = pairRows.Count(r => r.Contains(",wrong_unmarked,"));
                int wm = pairRows.Count(r => r.Contains(",wrong_marked,"));
                int rf = pairRows.Count(r => r.Contains(",refused,"));
                int to = pairRows.Count(r => r.Contains(",timeout,"));
                int rt = pairRows.Count(r => r.Contains(",right,"));
                int rm = pairRows.Count(r => r.Contains(",right_marked,"));
                Console.WriteLine($"[{completed:D2}/{slice.Count}] pair={spec.PairIndex} {spec.ModelA} {spec.Op,-12} {spec.ModelB} dmg={(spec.DamagedSide == 0 ? "A" : "B")} ({pairRows.Count} new) | right={rt} r_mk={rm} ref={rf} w_mk={wm} w_unmk={wu} to={to} | elapsed={globalSw.Elapsed.TotalSeconds:F1}s");
            }

            Console.WriteLine($"SWEEP COMPLETE in {globalSw.Elapsed.TotalSeconds:F1}s");
            return 0;
        }
    }
}
