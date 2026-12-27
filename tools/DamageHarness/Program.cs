using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Threading.Tasks;
using g3;
using gs;

namespace DamageStudy
{
    public static class Program
    {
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

        public static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
            CultureInfo.DefaultThreadCurrentUICulture = CultureInfo.InvariantCulture;

            if (args.Length == 0)
            {
                Console.WriteLine("Usage: DamageHarness --gate | --select <candidatesJson> <stlDir> <outJson> | --run <selectedJson> <stlDir> <outCsv> [maxModels] [offset]");
                return 1;
            }

            if (args[0] == "--gate")
                return RunPlantedFaultGate();
            if (args[0] == "--select")
                return RunSelect40(args[1], args[2], args[3]);
            if (args[0] == "--run")
            {
                int maxModels = args.Length > 4 ? int.Parse(args[4]) : 40;
                int offset = args.Length > 5 ? int.Parse(args[5]) : 0;
                return RunSweep(args[1], args[2], args[3], maxModels, offset);
            }
            return 1;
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

        static DMesh3 MakeSphere(double cx, double cy, double cz, double r, int edgeVerts = 8)
        {
            var m = new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = edgeVerts }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, new Vector3d(cx, cy, cz));
            return m;
        }

        static DMesh3 MakeHollowBox()
        {
            DMesh3 outer = MakeBox(-2, -2, -2, 2, 2, 2, 5);
            DMesh3 inner = MakeBox(-0.8, -0.8, -0.8, 0.8, 0.8, 0.8, 4);
            inner.ReverseOrientation(false);
            MeshEditor.Append(outer, inner);
            return outer;
        }

        static DMesh3 MakeTwoBodies()
        {
            DMesh3 a = MakeBox(0, 0, 0, 10, 10, 10, 5);
            DMesh3 small = MakeBox(15, 0, 0, 16, 1, 1, 3);
            MeshEditor.Append(a, small);
            return a;
        }

        static int RunPlantedFaultGate()
        {
            Console.WriteLine("=== INDEPENDENT JUDGE PLANTED-FAULT & FALSE-ALARM GATE ===");
            int failures = 0;

            var goodCases = new List<(string Name, DMesh3 Ref, DMesh3 Rep)>
            {
                ("box_identical", MakeBox(0, 0, 0, 10, 10, 10, 4), MakeBox(0, 0, 0, 10, 10, 10, 4)),
                ("box_finer_subdiv", MakeBox(0, 0, 0, 10, 10, 10, 4), MakeBox(0, 0, 0, 10, 10, 10, 10)),
                ("sphere_identical", MakeSphere(0, 0, 0, 5, 10), MakeSphere(0, 0, 0, 5, 10)),
                ("sphere_finer", MakeSphere(0, 0, 0, 5, 12), MakeSphere(0, 0, 0, 5, 16)),
                ("hollow_box_good", MakeHollowBox(), MakeHollowBox()),
                ("two_bodies_good", MakeTwoBodies(), MakeTwoBodies()),
                ("box_tiny_0.2pct_scale", MakeBox(0, 0, 0, 10, 10, 10, 5), MakeBox(0, 0, 0, 10.006, 10.006, 10.006, 5)),
                ("translated_coord_1e4", MakeSphere(10000, -5000, 2000, 4, 10), MakeSphere(10000, -5000, 2000, 4, 10)),
                ("thin_plate_good", MakeBox(0, 0, 0, 10, 10, 0.5, 6), MakeBox(0, 0, 0, 10, 10, 0.5, 8)),
                ("small_scale_1e-2", MakeSphere(0, 0, 0, 0.01, 10), MakeSphere(0, 0, 0, 0.01, 12))
            };

            int falseAlarms = 0;
            for (int i = 0; i < goodCases.Count; ++i)
            {
                var gc = goodCases[i];
                var rRef = DamageGenerator.ToRawMesh(gc.Ref);
                var rRep = DamageGenerator.ToRawMesh(gc.Rep);
                var refBvh = new RawBvh(rRef);
                var refTopo = IndependentJudge.AnalyzeTopology(rRef, refBvh);
                var jr = IndependentJudge.Judge(rRef, refBvh, refTopo, rRep, null, null, null, false, 0.0, (uint)(100 + i));
                Console.WriteLine($"[GOOD {i + 1:D2}] {gc.Name,-24} -> {jr.Verdict} (volErr={jr.RelVolError:F5}, iou={jr.InOutIoU:F4}, reasons={jr.Reasons})");
                if (jr.Verdict != JudgeVerdict.Right) { falseAlarms++; failures++; }
            }

            DMesh3 baseBox = MakeBox(0, 0, 0, 10, 10, 10, 8);
            var planted = new List<(string Name, DMesh3 Ref, DMesh3 Faulty)>();

            DMesh3 f1 = new DMesh3(baseBox);
            MeshTransforms.Scale(f1, 1.0037);
            planted.Add(("F1_1pct_volume_error", baseBox, f1));

            DMesh3 f2 = MakeBox(0, 0, 0, 10, 10, 10, 12);
            foreach (int vid in f2.VertexIndices())
            {
                Vector3d p = f2.GetVertex(vid);
                if (Math.Abs(p.z - 10.0) < 1e-6 && p.x > 2.5 && p.x < 7.5 && p.y > 2.5 && p.y < 7.5)
                    f2.SetVertex(vid, new Vector3d(p.x, p.y, p.z + 0.35));
            }
            planted.Add(("F2_1.5pct_surface_bulge", MakeBox(0, 0, 0, 10, 10, 10, 12), f2));

            DMesh3 twoRef = MakeTwoBodies();
            DMesh3 f3 = MakeBox(0, 0, 0, 10, 10, 10, 5);
            planted.Add(("F3_0.1pct_lost_body", twoRef, f3));

            DMesh3 holRef = MakeHollowBox();
            DMesh3 f4 = MakeBox(-2, -2, -2, 2, 2, 2, 5);
            planted.Add(("F4_filled_hollow", holRef, f4));

            DMesh3 f5 = new DMesh3(baseBox);
            f5.RemoveTriangle(0);
            planted.Add(("F5_single_tri_hole", baseBox, f5));

            DMesh3 f6 = MakeBox(0, 0, 0, 10, 10, 10, 6);
            int spikeVid = -1;
            foreach (int vid in f6.VertexIndices())
            {
                Vector3d p = f6.GetVertex(vid);
                if (Math.Abs(p.z - 10.0) < 1e-6 && Math.Abs(p.x - 5.0) < 1.5 && Math.Abs(p.y - 5.0) < 1.5)
                { spikeVid = vid; break; }
            }
            f6.SetVertex(spikeVid, new Vector3d(5.0, 5.0, -2.0));
            planted.Add(("F6_self_intersection", MakeBox(0, 0, 0, 10, 10, 10, 6), f6));

            DMesh3 f7 = new DMesh3(baseBox);
            f7.ReverseOrientation(false);
            planted.Add(("F7_inside_out_flip", baseBox, f7));

            int caught = 0;
            for (int i = 0; i < planted.Count; ++i)
            {
                var pf = planted[i];
                var rRef = DamageGenerator.ToRawMesh(pf.Ref);
                var rRep = DamageGenerator.ToRawMesh(pf.Faulty);
                var refBvh = new RawBvh(rRef);
                var refTopo = IndependentJudge.AnalyzeTopology(rRef, refBvh);
                var jr = IndependentJudge.Judge(rRef, refBvh, refTopo, rRep, null, null, null, false, 0.0, (uint)(200 + i));
                Console.WriteLine($"[FAULT {i + 1:D2}] {pf.Name,-24} -> {jr.Verdict} (volErr={jr.RelVolError:F5}, iou={jr.InOutIoU:F4}, reasons={jr.Reasons})");
                if (jr.Verdict == JudgeVerdict.Wrong) caught++; else failures++;
            }

            Console.WriteLine($"GATE SUMMARY: good_pass={goodCases.Count - falseAlarms}/{goodCases.Count} (false_alarms={falseAlarms}), faults_caught={caught}/{planted.Count}");
            return failures == 0 ? 0 : 2;
        }

        static DMesh3 ReadStl(string path)
        {
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader { MeshBuilder = builder };
            var res = reader.Read(path, ReadOptions.Defaults);
            if (res.code != IOCode.Ok || builder.Meshes.Count == 0) return null;
            return builder.Meshes[0];
        }

        sealed class SelectedModel
        {
            public int Id { get; set; }
            public int Tris { get; set; }
            public int Bodies { get; set; }
            public int Hollows { get; set; }
            public double Diag { get; set; }
            public double Volume { get; set; }
        }

        static int RunSelect40(string candidatesJson, string stlDir, string outJson)
        {
            var doc = JsonDocument.Parse(File.ReadAllText(candidatesJson));
            var selected = new List<SelectedModel>();
            int checkedCount = 0;
            foreach (var elem in doc.RootElement.EnumerateArray())
            {
                if (selected.Count >= 40) break;
                int id = elem[0].GetInt32();
                string path = Path.Combine(stlDir, id + ".stl");
                if (!File.Exists(path)) continue;
                checkedCount++;

                DMesh3 m = ReadStl(path);
                if (m == null || m.TriangleCount == 0 || m.TriangleCount > 50000) continue;
                if (MeshRobustRepair.NotCleanReason(m, true) != "") continue;

                RawMesh raw = DamageGenerator.ToRawMesh(m);
                var bvh = new RawBvh(raw);
                var topo = IndependentJudge.AnalyzeTopology(raw, bvh);
                if (!topo.AllFinite || topo.DegenerateTris > 0 || topo.BoundaryEdges > 0 ||
                    topo.NonManifoldEdges > 0 || topo.SelfIntersections > 0 || !topo.OrientationConsistent ||
                    topo.Bodies < 1 || raw.SignedVolume <= 0)
                {
                    Console.WriteLine($"  SKIP {id}: bdry={topo.BoundaryEdges} nm={topo.NonManifoldEdges} si={topo.SelfIntersections} degen={topo.DegenerateTris} orient={topo.OrientationConsistent}");
                    continue;
                }

                selected.Add(new SelectedModel
                {
                    Id = id,
                    Tris = raw.TriCount,
                    Bodies = topo.Bodies,
                    Hollows = topo.Hollows,
                    Diag = raw.Diag,
                    Volume = raw.SignedVolume
                });
                Console.WriteLine($"  OK [{selected.Count:D2}/40] id={id} tris={raw.TriCount} bodies={topo.Bodies} hollows={topo.Hollows} vol={raw.SignedVolume:G4}");
            }

            File.WriteAllText(outJson, JsonSerializer.Serialize(selected, new JsonSerializerOptions { WriteIndented = true }));
            Console.WriteLine($"Selected {selected.Count}/40 clean solids (checked {checkedCount} candidates).");
            return selected.Count == 40 ? 0 : 3;
        }

        static int RunSweep(string selectedJson, string stlDir, string outCsv, int maxModels, int offset)
        {
            var allModels = JsonSerializer.Deserialize<List<SelectedModel>>(File.ReadAllText(selectedJson));
            var slice = allModels.Skip(offset).Take(maxModels).ToList();

            bool writeHeader = !File.Exists(outCsv);
            var csvLock = new object();
            if (writeHeader)
            {
                File.WriteAllText(outCsv,
                    "model_id,tris,damage_type,target_share,actual_share,apply_ok,timed_out,elapsed_ms,result_path,result_reason,result_losses,judge_verdict,outcome,judge_reasons,vol_err,iou,undam_lost,rep_far,bodies_ref,bodies_rep,hollows_ref,hollows_rep\n");
            }

            var doneKeys = new HashSet<string>();
            if (!writeHeader)
            {
                foreach (var line in File.ReadAllLines(outCsv).Skip(1))
                {
                    var p = line.Split(',');
                    if (p.Length >= 4) doneKeys.Add($"{p[0]}|{p[2]}|{p[3]}");
                }
            }

            var globalSw = Stopwatch.StartNew();
            int completedModels = 0;

            Parallel.For(0, slice.Count, new ParallelOptions { MaxDegreeOfParallelism = 2 }, localIdx =>
            {
                int globalModelIdx = offset + localIdx;
                var sm = slice[localIdx];
                string stlPath = Path.Combine(stlDir, sm.Id + ".stl");
                DMesh3 cleanMesh = ReadStl(stlPath);
                RawMesh refRaw = DamageGenerator.ToRawMesh(cleanMesh);
                var refBvh = new RawBvh(refRaw);
                var refTopo = IndependentJudge.AnalyzeTopology(refRaw, refBvh);

                var rows = new List<string>(50);
                for (int ti = 0; ti < DamageGrid.Length; ++ti)
                {
                    string dtype = DamageGrid[ti].Type;
                    double[] levels = DamageGrid[ti].Levels;
                    for (int li = 0; li < levels.Length; ++li)
                    {
                        double targetShare = levels[li];
                        string key = $"{sm.Id}|{dtype}|{targetShare.ToString("G", CultureInfo.InvariantCulture)}";
                        if (doneKeys.Contains(key)) continue;

                        uint seed = DamageGenerator.HashSeed(20261227, sm.Id, ti, li);
                        DamagedCase dc = DamageGenerator.ApplyDamage(refRaw, dtype, targetShare, seed, globalModelIdx);
                        int damagedComps = dc.HasHoleDamage
                            ? IndependentJudge.CountConnectedComponents(DamageGenerator.ToRawMesh(dc.DamagedMesh))
                            : refTopo.Bodies;

                        var caseSw = Stopwatch.StartNew();
                        bool timedOut = false;
                        bool applyOk = false;
                        string rPath = "None";
                        string rReason = "";
                        string rLosses = "None";
                        DMesh3 repaired = null;

                        try
                        {
                            var repair = new MeshRobustRepair(dc.DamagedMesh);
                            repair.CancelF = () =>
                            {
                                if (caseSw.ElapsedMilliseconds > 30000)
                                {
                                    timedOut = true;
                                    return true;
                                }
                                return false;
                            };
                            applyOk = repair.Apply();
                            rPath = repair.ResultPath.ToString();
                            rReason = (repair.ResultReason ?? "").Replace(",", ";").Replace("\n", " ").Replace("\r", "");
                            rLosses = repair.ResultLosses.ToString().Replace(",", "|").Replace(" ", "");
                            repaired = repair.Mesh;
                        }
                        catch (Exception ex)
                        {
                            applyOk = false;
                            rReason = "EXCEPTION:" + ex.GetType().Name + ":" + ex.Message.Replace(",", ";").Replace("\n", " ");
                        }
                        caseSw.Stop();

                        string verdict = "NA";
                        string outcome;
                        string jReasons = "";
                        double volErr = 0, iou = 0, undamLost = 0, repFar = 0;
                        int bRep = 0, hRep = 0;

                        if (timedOut)
                        {
                            outcome = "timeout";
                        }
                        else if (!applyOk)
                        {
                            outcome = "refused";
                        }
                        else
                        {
                            RawMesh repRaw = DamageGenerator.ToRawMesh(repaired);
                            RawBvh addedBvh = dc.AddedBody != null ? new RawBvh(dc.AddedBody) : null;
                            JudgeResult jr = IndependentJudge.Judge(
                                refRaw, refBvh, refTopo, repRaw,
                                dc.AddedBody, addedBvh, dc.DeletedRefTriMask,
                                dc.HasHoleDamage, dc.MaxVertexJitter, seed ^ 0xA5A5A5A5u, damagedComps);
                            verdict = jr.Verdict.ToString();
                            jReasons = (jr.Reasons ?? "").Replace(",", ";");
                            volErr = jr.RelVolError;
                            iou = jr.InOutIoU;
                            undamLost = jr.UndamagedRefToRepFarShare;
                            repFar = jr.RepToRefFarShare;
                            bRep = jr.RepTopo.Bodies;
                            hRep = jr.RepTopo.Hollows;

                            if (jr.Verdict == JudgeVerdict.Right)
                                outcome = "right";
                            else if (jr.Verdict == JudgeVerdict.Unclear)
                                outcome = "unclear";
                            else if (rLosses != "None")
                                outcome = "wrong_marked";
                            else
                                outcome = "wrong_unmarked";
                        }

                        string line = string.Join(",",
                            sm.Id, sm.Tris, dtype,
                            targetShare.ToString("G", CultureInfo.InvariantCulture),
                            dc.ActualDamageShare.ToString("F5", CultureInfo.InvariantCulture),
                            applyOk ? "1" : "0",
                            timedOut ? "1" : "0",
                            caseSw.ElapsedMilliseconds,
                            rPath, rReason, rLosses, verdict, outcome, jReasons,
                            volErr.ToString("F5", CultureInfo.InvariantCulture),
                            iou.ToString("F4", CultureInfo.InvariantCulture),
                            undamLost.ToString("F4", CultureInfo.InvariantCulture),
                            repFar.ToString("F4", CultureInfo.InvariantCulture),
                            refTopo.Bodies, bRep, refTopo.Hollows, hRep);
                        rows.Add(line);
                        lock (csvLock)
                        {
                            File.AppendAllText(outCsv, line + "\n");
                        }
                    }
                }

                lock (csvLock)
                {
                    completedModels++;
                    int unmarked = rows.Count(r => r.Contains(",wrong_unmarked,"));
                    int marked = rows.Count(r => r.Contains(",wrong_marked,"));
                    int refused = rows.Count(r => r.Contains(",refused,"));
                    int timeouts = rows.Count(r => r.Contains(",timeout,"));
                    Console.WriteLine($"[{completedModels:D2}/{slice.Count}] model={sm.Id} tris={sm.Tris} done ({rows.Count} new) | unmarked={unmarked} marked={marked} refused={refused} to={timeouts} | elapsed={globalSw.Elapsed.TotalSeconds:F1}s");
                }
            });

            Console.WriteLine($"SWEEP COMPLETE in {globalSw.Elapsed.TotalSeconds:F1}s");
            return 0;
        }
    }
}
