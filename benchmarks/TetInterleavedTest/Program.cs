using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace TetInterleavedTest
{
    /// <summary>
    /// #2964 G2 smallest test. Commands:
    ///   selftest                 table self-test, orientation convention, table plane-respect count, checker proofs (3 planted wrongs + control)
    ///   procedural               method and library default on cube, thin plate 1 x 1 x 0.003, hollow box
    ///   model   &lt;file.stl&gt;     method on a model, judged by the independent checker
    ///   default &lt;file.stl&gt;     MeshTetrahedralization with default settings on a model, judged by the same checker
    /// </summary>
    public static class Program
    {
        public static int Main(string[] args)
        {
            if (args.Length == 0) { Console.WriteLine("usage: selftest | procedural | model <stl> | default <stl>"); return 2; }
            switch (args[0]) {
                case "selftest": return SelfTest();
                case "procedural": return Procedural(args.Length > 1 ? args[1] : "all");
                case "model": return RunModel(args[1], false);
                case "default": return RunModel(args[1], true);
                case "pertet": {
                    bool proc = args.Length < 2;
                    var list = proc ? new List<(string, Surf)> { ("cube", Cube()), ("thin_plate_0.003", Plate()), ("hollow_box", HollowBox()) } : null;
                    if (proc) { foreach (var (n, sf) in list) run_pertet(n, sf, to_dmesh(sf)); return 0; }
                    run_pertet(Path.GetFileNameWithoutExtension(args[1]), IndependentChecker.ReadStl(args[1]), StandardMeshReader.ReadMesh(args[1]));
                    return 0;
                }
                case "keep": case "tol": return RunOption(args[0], args[1]);
                case "tets": return CheckTets(args[1], args[2]);
                case "census": return Census(args[1], double.Parse(args[2], System.Globalization.CultureInfo.InvariantCulture));
                case "census-canary": return CensusCanary();
                case "export": {   // the checker's welded surface, so that the other program gets exactly what is judged
                    Surf sf = args[1] == "hollow_box" ? HollowBox() : IndependentChecker.ReadStl(args[1]);
                    write_surf(sf, args[2]); return 0;
                }
                case "diag": {
                    var m = new InterleavedMesher { Diagnose = true };
                    TetMesh3 res = m.Compute(StandardMeshReader.ReadMesh(args[1]));
                    Console.WriteLine($"{Path.GetFileNameWithoutExtension(args[1])} | G2 diag | {m.Stats.TTotal:F2}s | tets {res.Tets.Count}");
                    print_stats(m.Stats);
                    foreach (string l in m.DiagLines) Console.WriteLine(l);
                    return 0;
                }
            }
            Console.WriteLine("unknown command"); return 2;
        }

        // ------------------------------------------------------------ procedural shapes (inputs only)
        static void add_box(List<double> soup, double x0, double y0, double z0, double x1, double y1, double z1, bool inward)
        {
            double[][] c = new double[8][];
            for (int i = 0; i < 8; ++i) c[i] = new[] { (i & 1) != 0 ? x1 : x0, (i & 2) != 0 ? y1 : y0, (i & 4) != 0 ? z1 : z0 };
            int[] f = { 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6 };
            for (int t = 0; t < 12; ++t) {
                int a = f[3 * t], b = f[3 * t + 1], cc = f[3 * t + 2];
                if (inward) (b, cc) = (cc, b);
                foreach (int v in new[] { a, b, cc }) soup.AddRange(c[v]);
            }
        }
        public static Surf Cube() { var s = new List<double>(); add_box(s, 0, 0, 0, 1, 1, 1, false); return IndependentChecker.Weld(s.ToArray()); }
        public static Surf Plate() { var s = new List<double>(); add_box(s, 0, 0, 0, 1, 1, 0.003, false); return IndependentChecker.Weld(s.ToArray()); }
        public static Surf HollowBox()
        {
            var s = new List<double>();
            add_box(s, 0, 0, 0, 1, 1, 1, false);
            add_box(s, 0.25, 0.25, 0.25, 0.75, 0.75, 0.75, true);
            return IndependentChecker.Weld(s.ToArray());
        }
        /// <summary> one closed shell: voxel union of the unit cube and an antenna [0.45,0.55]^2 x [1,1.5], voxel 0.05 </summary>
        public static Surf CubeWithAntenna()
        {
            double h = 0.05;
            bool occ(int i, int j, int k) =>
                (i >= 0 && i < 20 && j >= 0 && j < 20 && k >= 0 && k < 20) || (i >= 9 && i <= 10 && j >= 9 && j <= 10 && k >= 20 && k < 30);
            var soup = new List<double>();
            int[][] dirs = { new[] { -1, 0, 0 }, new[] { 1, 0, 0 }, new[] { 0, -1, 0 }, new[] { 0, 1, 0 }, new[] { 0, 0, -1 }, new[] { 0, 0, 1 } };
            int[][] faceCorners = {   // corner bits (x,y,z) of each face, counter-clockwise seen from outside (same as add_box)
                new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 } };
            for (int i = -1; i <= 20; ++i) for (int j = -1; j <= 20; ++j) for (int k = -1; k <= 30; ++k) {
                if (!occ(i, j, k)) continue;
                for (int f = 0; f < 6; ++f) {
                    if (occ(i + dirs[f][0], j + dirs[f][1], k + dirs[f][2])) continue;
                    double[] P(int bits) => new[] { (i + (bits & 1)) * h, (j + ((bits >> 1) & 1)) * h, (k + ((bits >> 2) & 1)) * h };
                    int[] q = faceCorners[f];
                    foreach (int v in new[] { q[0], q[1], q[2], q[0], q[2], q[3] }) soup.AddRange(P(v));
                }
            }
            return IndependentChecker.Weld(soup.ToArray());
        }
        /// <summary> the unit cube as 6 tets around the diagonal (0,0,0)-(1,1,1), all positive (checker's own orientation) </summary>
        public static Tets KuhnCube()
        {
            var V = new List<double>();
            for (int i = 0; i < 8; ++i) V.AddRange(new double[] { i & 1, (i >> 1) & 1, (i >> 2) & 1 });
            var T = new List<int>();
            int[][] perms = { new[] { 0, 1, 2 }, new[] { 0, 2, 1 }, new[] { 1, 0, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 }, new[] { 2, 1, 0 } };
            foreach (var p in perms) {
                int c1 = 1 << p[0], c2 = c1 | (1 << p[1]);
                int[] t = { 0, c1, c2, 7 };
                double[] X(int v) => new[] { V[3 * v], V[3 * v + 1], V[3 * v + 2] };
                if (IndependentChecker.OrientExact(X(t[0]), X(t[1]), X(t[2]), X(t[3])) < 0) (t[0], t[1]) = (t[1], t[0]);
                T.AddRange(t);
            }
            return new Tets { V = V.ToArray(), T = T.ToArray() };
        }

        static DMesh3 to_dmesh(Surf s)
        {
            var m = new DMesh3();
            for (int i = 0; i < s.NV; ++i) m.AppendVertex(new Vector3d(s.V[3 * i], s.V[3 * i + 1], s.V[3 * i + 2]));
            for (int t = 0; t < s.NF; ++t) m.AppendTriangle(s.F[3 * t], s.F[3 * t + 1], s.F[3 * t + 2]);
            return m;
        }
        static Tets to_tets(TetMesh3 tm)
        {
            var V = new double[3 * tm.Vertices.Count];
            for (int i = 0; i < tm.Vertices.Count; ++i) { V[3 * i] = tm.Vertices[i].x; V[3 * i + 1] = tm.Vertices[i].y; V[3 * i + 2] = tm.Vertices[i].z; }
            var T = new int[4 * tm.Tets.Count];
            for (int i = 0; i < tm.Tets.Count; ++i) { T[4 * i] = tm.Tets[i].a; T[4 * i + 1] = tm.Tets[i].b; T[4 * i + 2] = tm.Tets[i].c; T[4 * i + 3] = tm.Tets[i].d; }
            return new Tets { V = V, T = T };
        }

        // ------------------------------------------------------------ selftest
        static int SelfTest()
        {
            int bad = 0;
            void expect(bool ok, string what) { Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {what}"); if (!ok) bad++; }

            var o = new Vector3d(0, 0, 0); var x = new Vector3d(1, 0, 0); var y = new Vector3d(0, 1, 0); var z = new Vector3d(0, 0, 1);
            expect(ExactPredicates.Orient3d(o, x, y, z) > 0, "library Orient3d > 0 on the right-handed unit tet (the table and the method assume this)");
            expect(IndependentChecker.OrientExact(new double[] { 0, 0, 0 }, new double[] { 1, 0, 0 }, new double[] { 0, 1, 0 }, new double[] { 0, 0, 1 }) > 0, "checker orientation > 0 on the same tet");
            expect(IndependentChecker.OrientExact(new double[] { 0, 0, 0 }, new double[] { 1, 0, 0 }, new double[] { 0, 1, 0 }, new double[] { 1, 1, 0 }) == 0, "checker orientation = 0 on a flat tet");
            expect(IndependentChecker.OrientExact(new double[] { 0, 0, 0 }, new double[] { 1, 0, 0 }, new double[] { 0, 1, 0 }, new double[] { 0.3, 0.3, 1e-300 }) > 0, "checker orientation exact at 1e-300");

            var (total, free, center) = TetSubdivisionTable.SelfTest();
            Console.WriteLine($"table self-test: {total} entries, {free} without Steiner point, {center} with the centre");

            // measurement: does the reused table keep the cut plane for the plane-cut masks? (it was built as a general edge-split table)
            int crossing = 0, entries = 0;
            var splits = new List<int[]> { new[] { 1, -1, -1, -1 }, new[] { -1, 1, -1, -1 }, new[] { -1, -1, 1, -1 }, new[] { -1, -1, -1, 1 },
                                           new[] { 1, 1, -1, -1 }, new[] { 1, -1, 1, -1 }, new[] { 1, -1, -1, 1 } };
            foreach (int[] s in splits) {
                int mask = 0;
                for (int e = 0; e < 6; ++e) if (s[TetSubdivisionTable.EdgeVerts[e, 0]] * s[TetSubdivisionTable.EdgeVerts[e, 1]] < 0) mask |= 1 << e;
                int lone = s.Count(v => v > 0) == 1 ? Array.IndexOf(s, 1) : -1;
                for (int db = 0; db < 16; ++db) {
                    var entry = TetSubdivisionTable.Lookup(mask, db);
                    entries++;
                    int sideOf(int li) => li < 4 ? s[li] : li < 10 ? 0 : (lone >= 0 ? -1 : 0);
                    bool cross = entry.SubTets.Any(st => { int mx = Math.Max(Math.Max(sideOf(st.a), sideOf(st.b)), Math.Max(sideOf(st.c), sideOf(st.d))); int mn = Math.Min(Math.Min(sideOf(st.a), sideOf(st.b)), Math.Min(sideOf(st.c), sideOf(st.d))); return mx > 0 && mn < 0; });
                    if (cross) crossing++;
                }
            }
            Console.WriteLine($"table plane-respect: {crossing} of {entries} plane-cut entries (7 cut patterns x 16 diagonal choices) have a sub-tet on both sides of the cut plane");

            // checker proofs
            var cube = Cube(); var kuhn = KuhnCube();
            var rc = IndependentChecker.Check(cube, kuhn);
            Console.WriteLine("control  cube vs 6-tet cube: " + rc.Line());
            expect(rc.Pass, "control: a correct cube passes");

            var ant = CubeWithAntenna();
            var r1 = IndependentChecker.Check(ant, kuhn);
            Console.WriteLine("planted1 antenna dropped:    " + r1.Line());
            expect(!r1.Pass && r1.FarIn > 0 && r1.Parts == r1.InParts && r1.Euler == r1.InEuler, "planted 1: the missing antenna fails the input->boundary distance (parts and Euler alone would pass)");

            var hb = HollowBox();
            var r2 = IndependentChecker.Check(hb, kuhn);
            Console.WriteLine("planted2 hollow filled:      " + r2.Line());
            expect(!r2.Pass && r2.VolErr > IndependentChecker.VolumeTolerance && r2.Hollows != r2.InHollows, "planted 2: the filled hollow fails volume and hollows");

            var sw = new Tets { V = kuhn.V, T = (int[])kuhn.T.Clone() };
            (sw.T[0], sw.T[1]) = (sw.T[1], sw.T[0]);
            var r3 = IndependentChecker.Check(cube, sw);
            Console.WriteLine("planted3 two vertices swapped: " + r3.Line());
            expect(!r3.Pass && r3.Inverted == 1, "planted 3: one tet with two vertices swapped fails orientation");

            Console.WriteLine(bad == 0 ? "SELFTEST OK" : $"SELFTEST FAILED ({bad})");
            return bad == 0 ? 0 : 1;
        }

        // ------------------------------------------------------------ runs
        static void print_stats(MesherStats s)
        {
            Console.WriteLine($"  input tris {s.InputTris}, S tris {s.SimpTris} (simplify {s.SimplifyNote}); background verts {s.BackgroundVerts} (grid {s.GridPoints}), tets {s.BackgroundTets}");
            Console.WriteLine($"  inserted {s.Inserted} (on retry {s.InsertedOnRetry}), rollbacks {s.Rollbacks}, never inserted {s.NeverInserted}, degenerate {s.DegenerateTris}, cut tets {s.CutTets}, moved {s.Moved}, steiner {s.Steiner}");
            Console.WriteLine($"  improvement: attempts {s.Attempts}, collapses {s.Collapses}, 2-3 {s.Flips23}, 3-2 {s.Flips32}, smooth {s.Smooths}; final rounds {s.FinalRounds}, max AMIPS {s.MaxAmipsFinal:G4}");
            Console.WriteLine($"  regions {s.Regions} (inside {s.InsideRegions}), tracked faces {s.TrackedFaces}, tets before extraction {s.TetsBeforeExtract}");
            Console.WriteLine($"  time: simplify {s.TSimplify:F2}s, background {s.TBackground:F2}s, insertion {s.TInsert:F2}s, batch improvement {s.TImproveBatches:F2}s, final {s.TFinal:F2}s, regions {s.TRegions:F2}s, total {s.TTotal:F2}s");
        }

        static void run_method(string name, Surf input)
        {
            var m = new InterleavedMesher();
            TetMesh3 res;
            try { res = m.Compute(to_dmesh(input)); }
            catch (Exception ex) { Console.WriteLine($"{name} | G2 | EXCEPTION {ex.GetType().Name}: {ex.Message}"); print_stats(m.Stats); return; }
            var rep = IndependentChecker.Check(input, to_tets(res));
            Console.WriteLine($"{name} | G2 | {m.Stats.TTotal:F2}s | " + rep.Line());
            print_stats(m.Stats);
        }

        static void run_default(string name, Surf input)
        {
            var sw = Stopwatch.StartNew();
            var mt = new MeshTetrahedralization(to_dmesh(input));
            bool ok = mt.Compute();
            double sec = sw.Elapsed.TotalSeconds;
            if (mt.Result == null) { Console.WriteLine($"{name} | default | {sec:F2}s | status {mt.Status} | no result | {mt.Error}"); return; }
            var rep = IndependentChecker.Check(input, to_tets(mt.Result));
            Console.WriteLine($"{name} | default | {sec:F2}s | status {mt.Status} ok={ok} | " + rep.Line());
        }

        static int Procedural(string which)
        {
            var cases = new List<(string, Surf)> { ("cube", Cube()), ("thin_plate_0.003", Plate()), ("hollow_box", HollowBox()) };
            foreach (var (name, s) in cases) {
                if (which != "all" && which != name && which != "g2" && which != "default") continue;
                if (which != "default") run_method(name, s);
                if (which == "all" || which == "default") run_default(name, s);
            }
            return 0;
        }

        /// <summary> the registered bar: valid tets, closed manifold boundary, parts / hollows / Euler as the input, volume within 5 % </summary>
        static string solved(CheckReport r) => r.NumTets > 0 && r.Inverted == 0 && r.FaceErrors == 0 && r.NonManifoldBoundary == 0 &&
            r.Parts == r.InParts && r.Hollows == r.InHollows && r.Euler == r.InEuler && r.VolErr <= 0.05 ? "SOLVED" : "NOT-SOLVED";

        static void run_pertet(string name, Surf input, DMesh3 mesh)
        {
            var m = new InterleavedMesher { PerTetFilter = true };
            TetMesh3 res = m.Compute(mesh);
            var rep = IndependentChecker.Check(input, to_tets(res));
            Console.WriteLine($"{name} | G2-per-tet | {m.Stats.TTotal:F2}s | {solved(rep)} | " + rep.Line());
            print_stats(m.Stats);
        }

        static int RunOption(string option, string path)
        {
            bool hb = path == "hollow_box";
            Surf s = hb ? HollowBox() : IndependentChecker.ReadStl(path);
            string name = hb ? path : Path.GetFileNameWithoutExtension(path);
            var sw = Stopwatch.StartNew();
            var mt = new MeshTetrahedralization(hb ? to_dmesh(s) : StandardMeshReader.ReadMesh(path));
            if (option == "keep") { mt.KeepInputSurface = true; mt.KeepSurfaceMaxVertices = int.MaxValue; }
            else mt.SurfaceTolerance = double.Parse(Environment.GetEnvironmentVariable("G2_TOL") ?? "0.001", System.Globalization.CultureInfo.InvariantCulture);
            bool ok = mt.Compute();
            double sec = sw.Elapsed.TotalSeconds;
            string note = option == "tol" ? (mt.SurfaceToleranceRefusal == null ? "tolerance route used" : "fell back to wrap: " + mt.SurfaceToleranceRefusal) : "vertex limit lifted";
            if (mt.Result == null) { Console.WriteLine($"{name} | {option} | {sec:F2}s | NOT-SOLVED | status {mt.Status} | no result | {mt.Error} | {note}"); return 0; }
            var rep = IndependentChecker.Check(s, to_tets(mt.Result));
            Console.WriteLine($"{name} | {option} | {sec:F2}s | {solved(rep)} | status {mt.Status} | {note} | " + rep.Line());
            return 0;
        }

        static double min_dihedral(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            Vector3d[] p = { a, b, c, d };
            double mn = 180;
            for (int i = 0; i < 4; ++i)
                for (int j = i + 1; j < 4; ++j) {
                    int k = -1, l = -1;
                    for (int m = 0; m < 4; ++m) if (m != i && m != j) { if (k < 0) k = m; else l = m; }
                    Vector3d e = (p[j] - p[i]).Normalized, u = p[k] - p[i], v = p[l] - p[i];
                    u -= u.Dot(e) * e; v -= v.Dot(e) * e;
                    mn = Math.Min(mn, Math.Atan2(u.Cross(v).Length, u.Dot(v)) * 180 / Math.PI);
                }
            return mn;
        }

        /// <summary> upper bound, measuring only: for each bad tet, is there a collapse of one of its surface edges that keeps every changed tet
        /// positive, raises their smallest dihedral angle and keeps the moved surface triangles within the tolerance (crossings and link condition not tested) </summary>
        static int Census(string path, double tol)
        {
            DMesh3 input = StandardMeshReader.ReadMesh(path);
            new MergeCoincidentEdges(input) { MergeDistance = 0 }.Apply();
            var mt = new MeshTetrahedralization(new DMesh3(input, true)) { SurfaceTolerance = tol };
            mt.Compute();
            if (mt.Result == null || mt.SurfaceToleranceRefusal != null) { Console.WriteLine($"no tolerance result: {mt.SurfaceToleranceRefusal ?? mt.Error}"); return 1; }
            return CensusOn(Path.GetFileNameWithoutExtension(path), mt.Result, input, tol);
        }

        /// <summary> known gain: a unit cube whose top face has a vertex 0.0005 from a corner; keeping it forces flat tets, removing it stays within 0.001 </summary>
        static int CensusCanary()
        {
            DMesh3 m = to_dmesh(Cube());
            var top = m.TriangleIndices().Where(t => { Index3i f = m.GetTriangle(t); return m.GetVertex(f.a).z == 1 && m.GetVertex(f.b).z == 1 && m.GetVertex(f.c).z == 1; }).ToList();
            var r = m.PokeTriangle(top[0], out DMesh3.PokeTriangleInfo info);
            Index3i tri = m.GetTriangle(top[1]);
            Index3i nf = m.GetTriangle(info.new_t1);
            Vector3d corner = m.GetVertex(m.VertexIndices().First(v => v != info.new_vid && m.GetVertex(v).z == 1 && (nf.a == v || nf.b == v || nf.c == v)));
            m.SetVertex(info.new_vid, corner + (m.GetVertex(info.new_vid) - corner).Normalized * 0.0005);
            // tets: every boundary triangle coned to the cube's centre, so the needles at the near vertex are flat tets
            var tm = new TetMesh3();
            var map = new Dictionary<int, int>();
            foreach (int v in m.VertexIndices()) { map[v] = tm.Vertices.Count; tm.Vertices.Add(m.GetVertex(v)); }
            int c = tm.Vertices.Count; tm.Vertices.Add(new Vector3d(0.5, 0.5, 0.5));
            foreach (int t in m.TriangleIndices()) {
                Index3i f = m.GetTriangle(t);
                tm.BoundaryTriangles.Add(new Index3i(map[f.a], map[f.b], map[f.c]));
                tm.Tets.Add(new Index4i(map[f.a], map[f.b], map[f.c], c));
            }
            return CensusOn("canary", tm, m, 0.001);
        }

        static int CensusOn(string name, TetMesh3 m, DMesh3 input, double tol)
        {
            var V = m.Vertices;
            var tree = new DMeshAABBTree3(input, true);
            var bounds = new TriangleDeviationBounds(input);
            var pf = typeof(TriangleDeviationBounds).GetField("PatchBound", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
            if (pf != null) pf.SetValue(bounds, true); else typeof(TriangleDeviationBounds).GetProperty("PatchBound", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic).SetValue(bounds, true);
            double dist = tol * input.GetBounds().Diagonal.Length;
            var vt = new List<int>[V.Count];
            var vf = new List<int>[V.Count];
            for (int i = 0; i < V.Count; ++i) { vt[i] = new List<int>(); vf[i] = new List<int>(); }
            for (int t = 0; t < m.Tets.Count; ++t) for (int k = 0; k < 4; ++k) vt[m.Tets[t][k]].Add(t);
            for (int f = 0; f < m.BoundaryTriangles.Count; ++f) for (int k = 0; k < 3; ++k) vf[m.BoundaryTriangles[f][k]].Add(f);
            double orient(Vector3d a, Vector3d b, Vector3d c, Vector3d d) => ExactPredicates.Orient3d(a, b, c, d);
            bool has(Index4i t, int v) => t.a == v || t.b == v || t.c == v || t.d == v;
            bool loose = false;   // second count, not registered: positive and within tolerance, whatever the angles become (a later repair might fix them)
            int loose5 = 0, four5 = 0;
            int lastReason = 0;   // 1: a changed tet would be flat, inverted or no better; 2: the surface would leave the tolerance
            bool collapse_helps(int u, int w)
            {
                lastReason = 1;
                double old = 180;
                foreach (int id in vt[u]) { var t = m.Tets[id]; old = Math.Min(old, min_dihedral(V[t.a], V[t.b], V[t.c], V[t.d])); }
                foreach (int id in vt[u]) {
                    var t = m.Tets[id];
                    if (has(t, w)) continue;
                    double before = orient(V[t.a], V[t.b], V[t.c], V[t.d]);
                    var n = t; for (int i = 0; i < 4; ++i) if (n[i] == u) n[i] = w;
                    double after = orient(V[n.a], V[n.b], V[n.c], V[n.d]);
                    if (after == 0 || (after > 0) != (before > 0)) return false;
                    if (!loose && !(min_dihedral(V[n.a], V[n.b], V[n.c], V[n.d]) > old)) return false;
                }
                foreach (int f in vf[u]) {
                    var t = m.BoundaryTriangles[f];
                    if (t.a == w || t.b == w || t.c == w) continue;
                    var n = t; for (int i = 0; i < 3; ++i) if (n[i] == u) n[i] = w;
                    if (!bounds.IsWithin(tree, V[n.a], V[n.b], V[n.c], dist)) { lastReason = 2; return false; }
                }
                return true;
            }
            int bad5 = 0, bad10 = 0, fix5 = 0, fix10 = 0, noedge = 0;
            int env5 = 0, q5 = 0;
            double worst = 180;
            foreach (var t in m.Tets) {
                double a = min_dihedral(V[t.a], V[t.b], V[t.c], V[t.d]);
                worst = Math.Min(worst, a);
                if (a >= 10) continue;
                bad10++; if (a < 5) bad5++;
                bool fix = false, any = false, env = false;
                for (int i = 0; i < 4 && !fix; ++i)
                    for (int j = 0; j < 4 && !fix; ++j) {
                        int u = t[i], w = t[j];
                        if (i == j || !vf[u].Any(f => { var q = m.BoundaryTriangles[f]; return q.a == w || q.b == w || q.c == w; })) continue;
                        any = true;
                        fix = collapse_helps(u, w);
                        if (!fix && lastReason == 2) env = true;
                    }
                if (!any) noedge++;
                if (a < 5) {
                    if (vf[t.a].Count > 0 && vf[t.b].Count > 0 && vf[t.c].Count > 0 && vf[t.d].Count > 0) four5++;
                    loose = true;
                    bool l = false;
                    for (int i = 0; i < 4 && !l; ++i)
                        for (int j = 0; j < 4 && !l; ++j) {
                            int u = t[i], w = t[j];
                            if (i == j || !vf[u].Any(f => { var q = m.BoundaryTriangles[f]; return q.a == w || q.b == w || q.c == w; })) continue;
                            l = collapse_helps(u, w);
                        }
                    loose = false;
                    if (l) loose5++;
                }
                if (fix) { fix10++; if (a < 5) fix5++; }
                else if (any && a < 5) { if (env) env5++; else q5++; }
            }
            Console.WriteLine($"{name} | tol {tol} | tets {m.Tets.Count} | worst {worst:F2} | below 5: {bad5}, of them with a helping collapse {fix5} | below 10: {bad10}, helping {fix10} | bad tets without a surface edge {noedge} | below 5 refused only by the tolerance {env5}, by the tets themselves {q5} | below 5: all four vertices on the surface {four5}, with a valid in-tolerance collapse ignoring angles {loose5}");
            return 0;
        }

        static void write_surf(Surf s, string path)
        {
            var ci = System.Globalization.CultureInfo.InvariantCulture;
            using var w = new StreamWriter(path);
            w.WriteLine($"{s.NV} {s.NF}");
            for (int i = 0; i < s.NV; ++i) w.WriteLine(string.Join(" ", s.V[3 * i].ToString("R", ci), s.V[3 * i + 1].ToString("R", ci), s.V[3 * i + 2].ToString("R", ci)));
            for (int t = 0; t < s.NF; ++t) w.WriteLine($"{s.F[3 * t]} {s.F[3 * t + 1]} {s.F[3 * t + 2]}");
        }

        static int CheckTets(string input, string tetPath)
        {
            bool hb = input == "hollow_box";
            Surf s = hb ? HollowBox() : IndependentChecker.ReadStl(input);
            var ci = System.Globalization.CultureInfo.InvariantCulture;
            string[] tok = File.ReadAllText(tetPath).Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
            int nv = int.Parse(tok[0]), nt = int.Parse(tok[1]), k = 2;
            var t = new Tets { V = new double[3 * nv], T = new int[4 * nt] };
            for (int i = 0; i < 3 * nv; ++i) t.V[i] = double.Parse(tok[k++], ci);
            for (int i = 0; i < 4 * nt; ++i) t.T[i] = int.Parse(tok[k++]);
            // the other program's vertex order convention: swap all tets if most are negative (single inverted ones stay visible)
            double[] P(int i) => new[] { t.V[3 * i], t.V[3 * i + 1], t.V[3 * i + 2] };
            int neg = 0;
            for (int i = 0; i < nt; ++i) if (IndependentChecker.OrientExact(P(t.T[4 * i]), P(t.T[4 * i + 1]), P(t.T[4 * i + 2]), P(t.T[4 * i + 3])) < 0) neg++;
            if (2 * neg > nt) for (int i = 0; i < nt; ++i) (t.T[4 * i], t.T[4 * i + 1]) = (t.T[4 * i + 1], t.T[4 * i]);
            var rep = IndependentChecker.Check(s, t);
            Console.WriteLine($"{(hb ? input : Path.GetFileNameWithoutExtension(input))} | tets-from-file | {solved(rep)} | order swapped={2 * neg > nt} | " + rep.Line());
            return 0;
        }

        static int RunModel(string path, bool lib)
        {
            string name = Path.GetFileNameWithoutExtension(path);
            Surf s = IndependentChecker.ReadStl(path);
            Console.WriteLine($"{name}: {s.NV} vertices, {s.NF} triangles (checker's own reader and weld)");
            if (lib) {
                var sw = Stopwatch.StartNew();
                var mt = new MeshTetrahedralization(StandardMeshReader.ReadMesh(path));
                bool ok = mt.Compute();
                double sec = sw.Elapsed.TotalSeconds;
                if (mt.Result == null) { Console.WriteLine($"{name} | default | {sec:F2}s | status {mt.Status} | no result | {mt.Error}"); return 0; }
                var rep = IndependentChecker.Check(s, to_tets(mt.Result));
                Console.WriteLine($"{name} | default | {sec:F2}s | status {mt.Status} ok={ok} | " + rep.Line());
            } else {
                var m = new InterleavedMesher();
                TetMesh3 res;
                try { res = m.Compute(StandardMeshReader.ReadMesh(path)); }
                catch (Exception ex) { Console.WriteLine($"{name} | G2 | EXCEPTION {ex.GetType().Name}: {ex.Message}"); print_stats(m.Stats); return 1; }
                var rep = IndependentChecker.Check(s, to_tets(res));
                Console.WriteLine($"{name} | G2 | {m.Stats.TTotal:F2}s | " + rep.Line());
                print_stats(m.Stats);
            }
            return 0;
        }
    }
}
