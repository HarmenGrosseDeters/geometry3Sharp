using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace TetNoWrapPrototype
{
    static class Program
    {
        static readonly int[] FailIds = { 288355, 99468, 442391, 113906, 45122 };
        static readonly int[] PassIds = { 238638, 242559, 289655, 56523, 1472695 };

        static int Main(string[] args)
        {
            CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
            if (args.Length == 0) {
                Console.WriteLine("Usage: TetNoWrapPrototype <selftest|baseline|step3> [meshDir] [singleId]");
                return 1;
            }
            string cmd = args[0];
            if (cmd == "selftest") return RunSelfTest();
            if (cmd == "selftest4") return RunSelfTest4();
            if (cmd == "baseline") return RunBaseline(args.Length > 1 ? args[1] : "/tmp/g6_thingi10k", args.Length > 2 ? args[2] : null);
            if (cmd == "step3") return RunStep3(args.Length > 1 ? args[1] : "/tmp/g6_thingi10k", args.Length > 2 ? args[2] : null);
            if (cmd == "step4") return RunStep4(args.Length > 1 ? args[1] : "/tmp/g6_thingi10k", args.Length > 2 ? args[2] : null);
            if (cmd == "diag") return RunDiag(args.Length > 1 ? args[1] : "/tmp/g6_thingi10k", args.Length > 2 ? int.Parse(args[2]) : 99468);
            if (cmd == "diag4") return RunDiag4(args.Length > 1 ? args[1] : "/tmp/g6_thingi10k", args.Length > 2 ? args[2] : "cube");
            Console.WriteLine("Unknown command: " + cmd);
            return 1;
        }

        // ---------------- Procedural meshes ----------------

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, bool invert = false)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
            var tris = new[] {
                (v0, v2, v1), (v0, v3, v2), // z0 (-z)
                (v4, v5, v6), (v4, v6, v7), // z1 (+z)
                (v0, v1, v5), (v0, v5, v4), // y0 (-y)
                (v2, v3, v7), (v2, v7, v6), // y1 (+y)
                (v0, v4, v7), (v0, v7, v3), // x0 (-x)
                (v1, v2, v6), (v1, v6, v5)  // x1 (+x)
            };
            foreach (var (a, b, c) in tris)
                m.AppendTriangle(invert ? a : a, invert ? c : b, invert ? b : c);
            return m;
        }

        static DMesh3 MakeHollowBox()
        {
            var m = MakeBox(0, 0, 0, 1, 1, 1, false);
            var cav = MakeBox(0.25, 0.25, 0.25, 0.75, 0.75, 0.75, true);
            MeshEditor.Append(m, cav);
            return m;
        }

        static DMesh3 MakeOpenBox()
        {
            var m = MakeBox(0, 0, 0, 1, 1, 1, false);
            // Remove top face (+z, triangles 2 and 3)
            m.RemoveTriangle(2, true, false);
            m.RemoveTriangle(3, true, false);
            return new DMesh3(m, true);
        }

        static DMesh3 MakeTwoGapBoxes(double gap)
        {
            var m = MakeBox(0, 0, 0, 1, 1, 1, false);
            var b2 = MakeBox(1 + gap, 0, 0, 2 + gap, 1, 1, false);
            MeshEditor.Append(m, b2);
            return m;
        }

        // ---------------- Step 3 minimal Route A-Clean runner (Stages 0-4 + Stage 6) ----------------

        static (TetMesh3 result, EnvelopeSizing.PrepResult prep, FloatTriangleInserter inserter, WindingManifoldExtractor.ExtractionStats ext, double sec)
            RunRouteAStep3Core(DMesh3 input, bool fillCavities, double timeoutSec, int gridDiv = 8, bool simplify = true)
        {
            var sw = Stopwatch.StartNew();
            Func<bool> cancel = () => sw.Elapsed.TotalSeconds > timeoutSec;

            EnvelopeSizing.PrepResult prep = EnvelopeSizing.Prepare(input, fillCavities, 0.001, simplify, cancel);
            double tPrep = sw.Elapsed.TotalSeconds;
            if (cancel()) return (null, prep, null, null, sw.Elapsed.TotalSeconds);

            AmbientTetMesh ambient = EnvelopeSizing.BuildBackgroundMesh(prep, gridDiv, cancel);
            double tBg = sw.Elapsed.TotalSeconds;
            if (ambient == null || cancel()) return (null, prep, null, null, sw.Elapsed.TotalSeconds);

            // Sort simplified triangles deterministically by area descending (large triangles cut cleanly first)
            var triOrder = new List<(double area, int tid)>(prep.MSimplified.TriangleCount);
            foreach (int tid in prep.MSimplified.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                prep.MSimplified.GetTriVertices(tid, ref a, ref b, ref c);
                triOrder.Add((0.5 * (b - a).Cross(c - a).Length, tid));
            }
            triOrder.Sort((x, y) => {
                int cmp = y.area.CompareTo(x.area);
                return cmp != 0 ? cmp : x.tid.CompareTo(y.tid);
            });
            var orderedIds = triOrder.Select(x => x.tid).ToList();

            var inserter = new FloatTriangleInserter(ambient);
            double epsZero = 1e-8 * prep.DiagonalUnit;
            List<int> postponed = inserter.InsertTriangles(prep.MSimplified, orderedIds, prep.TriEps, epsZero, false, cancel, 1_500_000);
            if (postponed.Count > 0 && !cancel()) {
                postponed = inserter.InsertTriangles(prep.MSimplified, postponed, prep.TriEps, epsZero, true, cancel, 1_500_000);
            }
            double tIns = sw.Elapsed.TotalSeconds;

            if (cancel()) return (null, prep, inserter, null, sw.Elapsed.TotalSeconds);

            TetMesh3 extracted = WindingManifoldExtractor.Extract(
                ambient, prep.MWork, prep.ScaleExponent, !prep.IsClosedInput, out var extStats, cancel);
            sw.Stop();
            Console.Error.WriteLine($"  [stages] prep={tPrep:F2}s bg={tBg - tPrep:F2}s ins={tIns - tBg:F2}s(ambTets={ambient.AliveTetCount},already={inserter.AlreadyPresent}) ext={sw.Elapsed.TotalSeconds - tIns:F2}s");
            return (extracted, prep, inserter, extStats, sw.Elapsed.TotalSeconds);
        }

        // ---------------- Commands ----------------

        static int RunSelfTest()
        {
            Console.WriteLine("=== 1. TetSubdivisionTable Exhaustive Self-Test ===");
            var (total, free, center) = TetSubdivisionTable.SelfTest();
            Console.WriteLine($"OK: {total}/1008 maskxdiag entries verified (steinerFree={free}, centerFallback={center}), shared-face symmetry OK.");

            Console.WriteLine("\n=== 2. Procedural Canaries & Known-Gain Case (Step 3 Core) ===");
            var cases = new List<(string name, DMesh3 mesh, bool fillCav)> {
                ("unit_cube", MakeBox(0, 0, 0, 1, 1, 1), false),
                ("inverted_cube", MakeBox(0, 0, 0, 1, 1, 1, true), false),
                ("hollow_box_keep", MakeHollowBox(), false),
                ("hollow_box_fill", MakeHollowBox(), true),
                ("thin_slab_0.003", MakeBox(0, 0, 0, 1, 1, 0.003), false),
                ("gap_boxes_0.002", MakeTwoGapBoxes(0.002), false),
                ("open_box", MakeOpenBox(), false),
            };

            bool allOk = true;
            foreach (var (name, mesh, fillCav) in cases) {
                var (res, prep, ins, ext, sec) = RunRouteAStep3Core(mesh, fillCav, 30.0, gridDiv: 6, simplify: false);
                var rep = LibraryJudge.EvaluateMesh(name, res, mesh, fillCav, sec);
                Console.WriteLine($"{name,-18} | {rep.Status,-4} | tets={rep.Tets,6} | volErr={(double.IsNaN(rep.VolumeError) ? "NaN" : (rep.VolumeError * 100).ToString("F3") + "%"),8}({(rep.VolumeExact ? "ex" : "sa")}) | topo={rep.Topology,-13} | minDih={rep.MinDihedral,5:F2} p1={rep.P1Dihedral,5:F2} | ins={ins?.InsertedCount}/{prep.MSimplified.TriangleCount} post={ins?.PostponedCount} | mf=+{ext?.ManifoldFlipsGrow}/-{ext?.ManifoldFlipsPeel} | {sec:F3}s | {rep.FailReason}");
                if (!rep.PassedAllChecks && name != "open_box") allOk = false;
            }

            Console.WriteLine("\n=== 3. Master Default Canary on thin_slab_0.003 ===");
            var slab = MakeBox(0, 0, 0, 1, 1, 0.003);
            var defRep = LibraryJudge.RunLibraryBaseline("master_default", slab, 0, 60.0);
            Console.WriteLine($"master_default(slab) | {defRep.Status} | tets={defRep.Tets} | volErr={defRep.VolumeError * 100:F2}% | topo={defRep.Topology} | minDih={defRep.MinDihedral:F2} p1={defRep.P1Dihedral:F2} | {defRep.TimeSeconds:F2}s | {defRep.FailReason}");
            var tolRep = LibraryJudge.RunLibraryBaseline("master_surftol", slab, 0.001, 60.0);
            Console.WriteLine($"master_surftol(slab) | {tolRep.Status} | tets={tolRep.Tets} | volErr={tolRep.VolumeError * 100:F2}% | topo={tolRep.Topology} | minDih={tolRep.MinDihedral:F2} p1={tolRep.P1Dihedral:F2} | {tolRep.TimeSeconds:F2}s | {tolRep.FailReason}");

            return allOk ? 0 : 2;
        }

        static int RunBaseline(string dir, string singleId)
        {
            var ids = singleId != null ? new[] { int.Parse(singleId) } : FailIds.Concat(PassIds).ToArray();
            Console.WriteLine("id,group,in_verts,in_tris,open_edges,self_int,cavities,h_p10,eps_red,simp_tris,def_status,def_tets,def_vol%,def_minDih,def_p1,def_s,tol_status,tol_tets,tol_vol%,tol_minDih,tol_p1,tol_s");
            foreach (int id in ids) {
                string group = FailIds.Contains(id) ? "FAIL" : "PASS";
                DMesh3 m = StandardMeshReader.ReadMesh(Path.Combine(dir, $"{id}.stl"));
                var prep = EnvelopeSizing.Prepare(m, false, 0.001, simplify: true);
                var def = LibraryJudge.RunLibraryBaseline("default", m, 0, 90.0);
                var tol = LibraryJudge.RunLibraryBaseline("surftol", m, 0.001, 90.0);
                Console.WriteLine($"{id},{group},{m.VertexCount},{m.TriangleCount},{prep.OpenEdgeCount},{prep.HasSelfIntersections},{prep.EnclosedCavityCount},{prep.WallThicknessP10:E2},{prep.EpsReduce:E2},{prep.MSimplified.TriangleCount},{def.Status},{def.Tets},{def.VolumeError * 100:F2},{def.MinDihedral:F2},{def.P1Dihedral:F2},{def.TimeSeconds:F2},{tol.Label}:{tol.Status},{tol.Tets},{tol.VolumeError * 100:F2},{tol.MinDihedral:F2},{tol.P1Dihedral:F2},{tol.TimeSeconds:F2}");
                Console.Out.Flush();
            }
            return 0;
        }

        static int RunStep3(string dir, string singleId)
        {
            TetSubdivisionTable.EnsureInitialized();
            var ids = singleId != null ? new[] { int.Parse(singleId) } : FailIds.Concat(PassIds).ToArray();
            Console.WriteLine("id,group,in_tris,simp_tris,ins_ok,postponed,roll_orient,mf_grow,mf_peel,status,tets,vol_err%,vol_exact,topo,min_dih,p1_dih,time_s,reason");
            int failSolved = 0, passKept = 0;
            foreach (int id in ids) {
                string group = FailIds.Contains(id) ? "FAIL" : "PASS";
                DMesh3 m = StandardMeshReader.ReadMesh(Path.Combine(dir, $"{id}.stl"));
                var (res, prep, ins, ext, sec) = RunRouteAStep3Core(m, false, 60.0, gridDiv: 8, simplify: true);
                var judgeSw = Stopwatch.StartNew();
                var rep = LibraryJudge.EvaluateMesh(id.ToString(), res, m, false, sec, 0.05, false, 5.0, () => judgeSw.Elapsed.TotalSeconds > 60.0);
                if (rep.PassedAllChecks) {
                    if (group == "FAIL") failSolved++; else passKept++;
                }
                Console.WriteLine($"{id},{group},{m.TriangleCount},{prep.MSimplified.TriangleCount},{ins?.InsertedCount ?? 0},{ins?.PostponedCount ?? -1},{ins?.RollbacksOrient ?? 0},{ext?.ManifoldFlipsGrow ?? 0},{ext?.ManifoldFlipsPeel ?? 0},{rep.Status},{rep.Tets},{(double.IsNaN(rep.VolumeError) ? "NaN" : (rep.VolumeError * 100).ToString("F2"))},{rep.VolumeExact},{rep.Topology},{rep.MinDihedral:F2},{rep.P1Dihedral:F2},{sec:F2},\"{rep.FailReason}\"");
                Console.Out.Flush();
            }
            if (singleId == null)
                Console.WriteLine($"\nSTEP 3 SUMMARY: failures_solved={failSolved}/5 (need >=3), successes_kept={passKept}/5 (need >=4)");
            return 0;
        }

        static int RunDiag(string dir, int id)
        {
            DMesh3 m = StandardMeshReader.ReadMesh(Path.Combine(dir, $"{id}.stl"));
            var prep = EnvelopeSizing.Prepare(m, false, 0.001, simplify: true);
            Console.WriteLine($"Model {id}: tris={m.TriangleCount} simp={prep.MSimplified.TriangleCount} open={prep.OpenEdgeCount} si={prep.HasSelfIntersections} h_p10={prep.WallThicknessP10:E2} h_min={prep.WallThicknessMin:E2} epsRed={prep.EpsReduce:E2}");

            foreach (var (orderName, gridDiv, asc) in new[] { ("desc_g8", 8, false), ("asc_g8", 8, true), ("asc_g16", 16, true), ("desc_g16", 16, false) }) {
                var sw = Stopwatch.StartNew();
                var amb = EnvelopeSizing.BuildBackgroundMesh(prep, gridDiv);
                int startTets = amb.AliveTetCount;
                var triOrder = new List<(double area, int tid)>(prep.MSimplified.TriangleCount);
                foreach (int tid in prep.MSimplified.TriangleIndices()) {
                    Vector3d a = Vector3d.Zero, b = a, c = a;
                    prep.MSimplified.GetTriVertices(tid, ref a, ref b, ref c);
                    triOrder.Add((0.5 * (b - a).Cross(c - a).Length, tid));
                }
                triOrder.Sort((x, y) => {
                    int cmp = asc ? x.area.CompareTo(y.area) : y.area.CompareTo(x.area);
                    return cmp != 0 ? cmp : x.tid.CompareTo(y.tid);
                });
                var ins = new FloatTriangleInserter(amb);
                var post = ins.InsertTriangles(prep.MSimplified, triOrder.Select(x => x.tid).ToList(), prep.TriEps, 1e-8 * prep.DiagonalUnit, false, () => sw.Elapsed.TotalSeconds > 20, 600_000);
                Console.WriteLine($"  {orderName,-10}: startTets={startTets,6} endTets={amb.AliveTetCount,7} ins={ins.InsertedCount}/{prep.MSimplified.TriangleCount} already={ins.AlreadyPresent} post={post.Count} roll={ins.RollbacksOrient} {sw.Elapsed.TotalSeconds:F2}s");
            }
            return 0;
        }

        static int RunSelfTest4()
        {
            Console.WriteLine("=== Step 4 Procedural Canaries & Known-Gain Case ===");
            var (total, free, center) = TetSubdivisionTable.SelfTest();
            Console.WriteLine($"Table OK: {total}/1008 (steinerFree={free}, centerFallback={center})");

            var cases = new List<(string name, DMesh3 mesh, bool fillCav, double maxVol, double minP1, double minWorst, int maxTets)> {
                ("unit_cube", MakeBox(0, 0, 0, 1, 1, 1), false, 1e-4, 10.0, 10.0, 5000),
                ("inverted_cube", MakeBox(0, 0, 0, 1, 1, 1, true), false, 1e-4, 10.0, 10.0, 5000),
                ("hollow_box_keep", MakeHollowBox(), false, 1e-3, 5.0, 0.0, 20000),
                ("hollow_box_fill", MakeHollowBox(), true, 1e-3, 10.0, 10.0, 5000),
                ("thin_slab_0.003", MakeBox(0, 0, 0, 1, 1, 0.003), false, 0.05, 5.0, 0.0, 50000),
                ("gap_boxes_0.002", MakeTwoGapBoxes(0.002), false, 0.05, 5.0, 0.0, 50000),
                ("open_box", MakeOpenBox(), false, 0.05, 5.0, 0.0, 20000),
            };

            bool allOk = true;
            foreach (var (name, mesh, fillCav, maxVol, minP1, minWorst, maxTets) in cases) {
                TetMesh3 res = RouteAPrototype.Compute(mesh, fillCav, 60.0, out var st, simplify: false);
                var judgeSw = Stopwatch.StartNew();
                var rep = LibraryJudge.EvaluateMesh(name, res, mesh, fillCav, st.TimeTotal, maxVol, requireAngles: true, minP1Degrees: minP1, cancelF: () => judgeSw.Elapsed.TotalSeconds > 60);
                bool tetsOk = rep.Tets > 0 && rep.Tets <= maxTets;
                bool worstOk = rep.MinDihedral >= minWorst;
                Console.WriteLine($"{name,-18} | {(rep.PassedAllChecks && tetsOk && worstOk ? "PASS" : "FAIL"),-4} | tets={rep.Tets,6} (<= {maxTets}) | vol={(double.IsNaN(rep.VolumeError) ? "NaN" : (rep.VolumeError * 100).ToString("F4") + "%"),9} | topo={rep.Topology,-13} | minDih={rep.MinDihedral,5:F2} p1={rep.P1Dihedral,5:F2} | col={st.CollapsesInt}+{st.CollapsesCoplanar}+{st.CollapsesSurf} sw={st.Swaps} sp={st.Splits} sm={st.Smooths} s7={st.Stage7Accepted} | {st.TimeTotal:F2}s | {rep.FailReason}");
                if ((!rep.PassedAllChecks || !tetsOk || !worstOk) && name != "open_box") allOk = false;
            }

            // Determinism & 2^k ScaleB invariance (both 2^5 and 2^-5)
            var cube1 = RouteAPrototype.Compute(MakeBox(0, 0, 0, 1, 1, 1), false, 30.0, out _, simplify: false);
            var cube2 = RouteAPrototype.Compute(MakeBox(0, 0, 0, 1, 1, 1), false, 30.0, out _, simplify: false);
            var cubeUp = RouteAPrototype.Compute(MakeBox(0, 0, 0, 32, 32, 32), false, 30.0, out _, simplify: false);
            var cubeDown = RouteAPrototype.Compute(MakeBox(0, 0, 0, 1.0 / 32.0, 1.0 / 32.0, 1.0 / 32.0), false, 30.0, out _, simplify: false);
            bool detOk = cube1.Tets.Count == cube2.Tets.Count && cube1.Vertices.Count == cube2.Vertices.Count;
            bool scaleUpOk = cube1.Tets.Count == cubeUp.Tets.Count && cube1.Vertices.Count == cubeUp.Vertices.Count;
            bool scaleDownOk = cube1.Tets.Count == cubeDown.Tets.Count && cube1.Vertices.Count == cubeDown.Vertices.Count;
            Console.WriteLine($"determinism        | {(detOk ? "PASS" : "FAIL")} | tets={cube1.Tets.Count} vs {cube2.Tets.Count}");
            Console.WriteLine($"scale_2^5_invar    | {(scaleUpOk ? "PASS" : "FAIL")} | tets={cube1.Tets.Count} vs {cubeUp.Tets.Count}");
            Console.WriteLine($"scale_2^-5_invar   | {(scaleDownOk ? "PASS" : "FAIL")} | tets={cube1.Tets.Count} vs {cubeDown.Tets.Count}");
            if (!detOk || !scaleUpOk || !scaleDownOk) allOk = false;

            return allOk ? 0 : 2;
        }

        static int RunStep4(string dir, string singleId)
        {
            TetSubdivisionTable.EnsureInitialized();
            var ids = singleId != null ? new[] { int.Parse(singleId) } : FailIds.Concat(PassIds).ToArray();
            Console.WriteLine("id,group,in_tris,simp_tris,ins_ok,post,amb_ins,amb_opt,col_int,col_cop,col_surf,swaps,splits,s7,status,tets,vol_err%,vol_exact,topo,min_dih,p1_dih,med_dih,time_s,reason");
            int failSolved = 0, passKept = 0;
            foreach (int id in ids) {
                string group = FailIds.Contains(id) ? "FAIL" : "PASS";
                DMesh3 m = StandardMeshReader.ReadMesh(Path.Combine(dir, $"{id}.stl"));
                TetMesh3 res = RouteAPrototype.Compute(m, false, 90.0, out var st, simplify: true);
                var judgeSw = Stopwatch.StartNew();
                var rep = LibraryJudge.EvaluateMesh(id.ToString(), res, m, false, st.TimeTotal, 0.05, requireAngles: true, minP1Degrees: 5.0, cancelF: () => judgeSw.Elapsed.TotalSeconds > 60.0);
                if (rep.PassedAllChecks) {
                    if (group == "FAIL") failSolved++; else passKept++;
                }
                Console.Error.WriteLine($"  [{id}] prep={st.TimePrep:F2}s bg={st.TimeBg:F2}s ins={st.TimeIns:F2}s ext={st.TimeExt:F2}s opt={st.TimeOpt:F2}s s7={st.TimeStage7:F2}s judge={judgeSw.Elapsed.TotalSeconds:F2}s");
                Console.WriteLine($"{id},{group},{m.TriangleCount},{st.SimpTris},{st.Inserted},{st.Postponed},{st.AmbientAfterIns},{st.AmbientAfterOpt},{st.CollapsesInt},{st.CollapsesCoplanar},{st.CollapsesSurf},{st.Swaps},{st.Splits},{st.Stage7Accepted},{rep.Status},{rep.Tets},{(double.IsNaN(rep.VolumeError) ? "NaN" : (rep.VolumeError * 100).ToString("F2"))},{rep.VolumeExact},{rep.Topology},{rep.MinDihedral:F2},{rep.P1Dihedral:F2},{rep.MedianDihedral:F2},{st.TimeTotal:F2},\"{rep.FailReason}\"");
                Console.Out.Flush();
            }
            if (singleId == null)
                Console.WriteLine($"\nSTEP 4 SUMMARY: failures_solved={failSolved}/5 (need >=3), successes_kept={passKept}/5 (need >=4)");
            return 0;
        }

        static int RunDiag4(string dir, string target)
        {
            TetSubdivisionTable.EnsureInitialized();
            DMesh3 m = target == "cube" ? MakeBox(0, 0, 0, 1, 1, 1)
                : target == "slab" ? MakeBox(0, 0, 0, 1, 1, 0.003)
                : StandardMeshReader.ReadMesh(Path.Combine(dir, $"{target}.stl"));
            bool simp = target != "cube" && target != "slab";
            var prep = EnvelopeSizing.Prepare(m, false, 0.001, simp);
            Console.WriteLine($"Target={target} tris={m.TriangleCount} simp={prep.MSimplified.TriangleCount} h_p10={prep.WallThicknessP10:E2} epsRed={prep.EpsReduce:E2}");
            int gridDiv = prep.MSimplified.TriangleCount < 1000 ? 8 : 10;
            var amb = EnvelopeSizing.BuildBackgroundMesh(prep, gridDiv);
            var opt = new AmipsOptimizer(amb, prep.MWork, prep.EpsReduce);
            var ins = new FloatTriangleInserter(amb);
            var triOrder = new List<(double area, int tid)>();
            foreach (int tid in prep.MSimplified.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                prep.MSimplified.GetTriVertices(tid, ref a, ref b, ref c);
                triOrder.Add((0.5 * (b - a).Cross(c - a).Length, tid));
            }
            triOrder.Sort((x, y) => { int c = x.area.CompareTo(y.area); return c != 0 ? c : x.tid.CompareTo(y.tid); });
            var orderedIds = triOrder.Select(x => x.tid).ToList();
            double epsZero = 1e-8 * prep.DiagonalUnit;
            var post = ins.InsertTriangles(prep.MSimplified, orderedIds, prep.TriEps, epsZero, false);
            Console.WriteLine($"After ins pass 1: amb={amb.AliveTetCount} ins={ins.InsertedCount} post={post.Count}");

            void ProbeMesh(string lbl, TetMesh3 ex)
            {
                var rep = LibraryJudge.EvaluateMesh(lbl, ex, m, false, 0);
                Console.WriteLine($"{lbl,-18} | amb={amb.AliveTetCount,7} | tets={rep.Tets,6} | vol={(double.IsNaN(rep.VolumeError) ? "NaN" : (rep.VolumeError * 100).ToString("F3") + "%"),8} | topo={rep.Topology,-12} | min={rep.MinDihedral,5:F2} p1={rep.P1Dihedral,5:F2} <5={rep.TetsBelow5,5} | {rep.FailReason}");
            }
            void ProbeInside(string lbl) => ProbeMesh(lbl, WindingManifoldExtractor.BuildTetMeshFromInside(amb, prep.ScaleExponent));

            // Probe direct 6A before any retry or 5B
            var ex0 = WindingManifoldExtractor.Extract(amb, prep.MWork, prep.ScaleExponent, !prep.IsClosedInput, out _);
            ProbeMesh("0_direct_6A", ex0);

            // Now run retry + 5B exactly like RouteAPrototype
            for (int retry = 0; retry < 2 && post.Count > 0; ++retry) {
                opt.CollapseInteriorPass(prep.DiagonalUnit / 25.0, 5.0, 15000);
                opt.CollapseCoplanarTrackedPass(prep.DiagonalUnit / 25.0, 5.0, 15000);
                opt.SwapBadPass(5.0, 15000);
                post = ins.InsertTriangles(prep.MSimplified, post, prep.TriEps, epsZero, true);
                Console.WriteLine($"After retry {retry}: amb={amb.AliveTetCount} post={post.Count}");
            }
            double lPre = prep.DiagonalUnit / 20.0;
            opt.CollapseInteriorPass(lPre, 8.0, 40000);
            opt.CollapseCoplanarTrackedPass(lPre * 0.5, 8.0, 40000);
            WindingManifoldExtractor.ClassifyAndMakeManifold(amb, prep.MWork, !prep.IsClosedInput, out _);
            ProbeInside("1_after_5B_6A");

            opt.InsideOnly = true;
            double lMax = prep.DiagonalUnit / 18.0;
            double lWall = Math.Max(0.005 * prep.DiagonalUnit, Math.Min(lMax, 5.0 * prep.WallThicknessP10));
            for (int p = 0; p < 6; ++p) {
                int ops = 0;
                ops += opt.CollapseInteriorPass(lMax * 0.6, 10.0, 40000);
                ops += opt.CollapseCoplanarTrackedPass(lWall * 0.6, 10.0, 40000);
                if (prep.IsClosedInput) ops += opt.CollapseSurfaceEnvelopePass(lWall * 0.35, 10.0, 25000);
                ops += opt.SwapBadPass(10.0, 35000);
                ops += opt.SmoothVerticesPass(10.0, 35000);
                if (ops == 0) break;
            }
            ProbeInside("2_after_6B_loop");

            double targetEdge = Math.Max(0.006 * prep.DiagonalUnit, 5.5 * prep.WallThicknessP10);
            for (int r = 0; r < 14 && amb.AliveTetCount < 55_000; ++r) {
                int sp = opt.SplitBadLongEdgesPass(targetEdge, 9.0, 2000, 55_000);
                if (sp == 0) break;
                opt.SwapBadPass(10.0, 25000);
                opt.SmoothVerticesPass(10.0, 25000);
                opt.CollapseInteriorPass(targetEdge * 0.25, 10.0, 10000);
                opt.CollapseCoplanarTrackedPass(targetEdge * 0.25, 10.0, 10000);
            }
            ProbeInside("3_after_splits");

            for (int r = 0; r < 2; ++r) {
                opt.CollapseInteriorPass(lMax * 0.25, 6.0, 20000);
                opt.CollapseCoplanarTrackedPass(lWall * 0.25, 6.0, 20000);
                if (prep.IsClosedInput) opt.CollapseSurfaceEnvelopePass(lWall * 0.20, 6.0, 15000);
                opt.SwapBadPass(6.0, 25000);
                opt.SmoothVerticesPass(6.0, 25000);
            }
            ProbeInside("4_after_polish");
            var exFinal = WindingManifoldExtractor.BuildTetMeshFromInside(amb, prep.ScaleExponent);
            InspectBadTets(exFinal, "pre_s7");

            // Also run Stage 7 and report exact reason if rejected
            var imp = new TetMeshImprover(exFinal) {
                TargetDegrees = 10.0,
                MaxPasses = 12,
                RescuePasses = 10,
                RescueCompoundPasses = 2,
                RescueCompoundMaxBadTets = 4,
                Contraction = true,
                Insertion = true,
                InPlaneInsertion = true,
                BoundarySlideLimit = 0,
                StopAtFirstPercentile = exFinal.Tets.Count < 4000 ? 10.5 : 5.5,
                StallStopAtTarget = 3,
                MaxAddedPoints = Math.Max(4000, Math.Min(60000, 2L * exFinal.Tets.Count)),
                MaxVisits = Math.Min(200_000, Math.Max(60_000, 12L * exFinal.Tets.Count))
            };
            imp.Run();
            TetMesh3 pol = imp.Result();
            string nv = pol != null ? TetMeshQuality.NotValidReason(pol) : "null";
            bool si = pol != null && nv == null && MeshRepairMetrics.HasSelfIntersections(pol.ToSurfaceMesh());
            Console.WriteLine($"Stage7: tets={pol?.Tets.Count} notValid={nv ?? "ok"} selfInt={si}");
            if (pol != null && nv == null) InspectBadTets(pol, "post_s7");
            return 0;
        }

        static void InspectBadTets(TetMesh3 m, string tag)
        {
            var bVerts = new HashSet<int>();
            var bFaces = new HashSet<(int, int, int)>();
            foreach (Index3i f in m.BoundaryTriangles) {
                bVerts.Add(f.a); bVerts.Add(f.b); bVerts.Add(f.c);
                int a = f.a, b = f.b, c = f.c;
                if (a > b) { int t = a; a = b; b = t; }
                if (b > c) { int t = b; b = c; c = t; }
                if (a > b) { int t = a; a = b; b = t; }
                bFaces.Add((a, b, c));
            }
            var qs = TetMeshQuality.Measure(m);
            int[] byBVerts = new int[5];
            int[] byBFaces = new int[5];
            int tinyEdge = 0, highAspect = 0, flatSliver = 0;
            double diag = m.ToSurfaceMesh().GetBounds().DiagonalLength;
            for (int tid = 0; tid < m.Tets.Count; ++tid) {
                Index4i t = m.Tets[tid];
                double d = AmipsOptimizer.TetMinDihedral(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c], m.Vertices[t.d]);
                if (d >= 5.0) continue;
                int bv = (bVerts.Contains(t.a) ? 1 : 0) + (bVerts.Contains(t.b) ? 1 : 0) + (bVerts.Contains(t.c) ? 1 : 0) + (bVerts.Contains(t.d) ? 1 : 0);
                byBVerts[bv]++;
                int bf = 0;
                for (int f = 0; f < 4; ++f) {
                    int a = t[Delaunay3.FacetIndices[f, 0]], b = t[Delaunay3.FacetIndices[f, 1]], c = t[Delaunay3.FacetIndices[f, 2]];
                    if (a > b) { int tmp = a; a = b; b = tmp; }
                    if (b > c) { int tmp = b; b = c; c = tmp; }
                    if (a > b) { int tmp = a; a = b; b = tmp; }
                    if (bFaces.Contains((a, b, c))) bf++;
                }
                byBFaces[bf]++;
                double minE = double.PositiveInfinity, maxE = 0;
                for (int e = 0; e < 6; ++e) {
                    double l = (m.Vertices[t[TetSubdivisionTable.EdgeVerts[e, 1]]] - m.Vertices[t[TetSubdivisionTable.EdgeVerts[e, 0]]]).Length;
                    if (l < minE) minE = l;
                    if (l > maxE) maxE = l;
                }
                if (minE < 1e-3 * diag) tinyEdge++;
                if (maxE > 8 * minE) highAspect++; else flatSliver++;
            }
            Console.WriteLine($"  [{tag}] tets={m.Tets.Count} min={qs.MinDihedral.Worst:F2} p1={qs.MinDihedral.Worst1Percent:F2} <5={qs.MinDihedralBelow5} | byBVerts=[{string.Join(",", byBVerts)}] byBFaces=[{string.Join(",", byBFaces)}] tinyE={tinyEdge} hiAsp={highAspect} flatSliv={flatSliver}");
        }
    }
}
