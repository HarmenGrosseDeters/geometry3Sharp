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
            if (cmd == "baseline") return RunBaseline(args.Length > 1 ? args[1] : "/tmp/g6_thingi10k", args.Length > 2 ? args[2] : null);
            if (cmd == "step3") return RunStep3(args.Length > 1 ? args[1] : "/tmp/g6_thingi10k", args.Length > 2 ? args[2] : null);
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
    }
}
