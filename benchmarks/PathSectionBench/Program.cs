using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using g3;
using gs;

// Verification, scaling, and real-data runner for PathSection (Issue #3923).
// Modes:
//   judge-procedural <judge_py>   Run 12 rich procedural scenes and cross-check every result against tools/PathSectionJudge/judge.py.
//   scaling                       Measure cold/warm times on 37-deg tilted meshes across 3 sizes (~20k, ~80k, ~320k tris) vs expected time.
//   real <judge_py> <dir>         Run canary + every .tif (original & whole-metre rounded) and .glb in <dir>, verify 100% with judge.py,
//                                 and report measured time, expected time, and factor (docs/qa/benchmark-rules.md).
static class Program
{
    static int Main(string[] args)
    {
        if (args.Length == 0) {
            Console.WriteLine("Usage: judge-procedural <judge.py> | scaling | real <judge.py> <data_dir>");
            return 2;
        }

        string mode = args[0];
        if (mode == "judge-procedural") {
            string judgePy = args.Length > 1 ? args[1] : Path.Combine("tools", "PathSectionJudge", "judge.py");
            return RunJudgeProcedural(judgePy);
        }
        if (mode == "scaling") {
            return RunScaling();
        }
        if (mode == "real" && args.Length >= 3) {
            return RunRealData(args[1], args[2]);
        }

        Console.Error.WriteLine("Unknown arguments.");
        return 2;
    }

    // ---- JSON helpers (exact round-trip IEEE-754 binary64, strings for NaN/Infinity) ----

    static void WriteDoubleJson(Utf8JsonWriter w, double v)
    {
        if (double.IsNaN(v)) w.WriteStringValue("NaN");
        else if (double.IsPositiveInfinity(v)) w.WriteStringValue("Infinity");
        else if (double.IsNegativeInfinity(v)) w.WriteStringValue("-Infinity");
        else w.WriteNumberValue(v);
    }

    static string WriteSceneJson(IReadOnlyList<DMesh3> meshes, IReadOnlyList<Vector2d> path, TerrainUpAxis upAxis, string dir, string stem)
    {
        string scenePath = Path.Combine(dir, stem + "_scene.json");
        using var fs = File.Create(scenePath);
        using var w = new Utf8JsonWriter(fs);
        w.WriteStartObject();
        w.WriteString("up_axis", upAxis.ToString());
        w.WritePropertyName("path");
        w.WriteStartArray();
        if (path != null) {
            foreach (Vector2d p in path) {
                w.WriteStartArray();
                WriteDoubleJson(w, p.x);
                WriteDoubleJson(w, p.y);
                w.WriteEndArray();
            }
        }
        w.WriteEndArray();

        w.WritePropertyName("meshes");
        w.WriteStartArray();
        if (meshes != null) {
            foreach (DMesh3 m in meshes) {
                if (m == null) {
                    w.WriteNullValue();
                    continue;
                }
                w.WriteStartObject();
                // Compact vertex table while preserving exact DMesh3 triangle IDs.
                int maxV = m.MaxVertexID;
                var vidMap = new int[maxV];
                Array.Fill(vidMap, -1);
                var verts = new List<Vector3d>(m.VertexCount);
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    int[] arr = { t.a, t.b, t.c };
                    for (int c = 0; c < 3; ++c) {
                        int v = arr[c];
                        if (vidMap[v] < 0) {
                            vidMap[v] = verts.Count;
                            verts.Add(m.GetVertex(v));
                        }
                    }
                }
                w.WritePropertyName("vertices");
                w.WriteStartArray();
                foreach (Vector3d v in verts) {
                    w.WriteStartArray();
                    WriteDoubleJson(w, v.x);
                    WriteDoubleJson(w, v.y);
                    WriteDoubleJson(w, v.z);
                    w.WriteEndArray();
                }
                w.WriteEndArray();

                w.WritePropertyName("triangles");
                w.WriteStartArray();
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    w.WriteStartObject();
                    w.WriteNumber("id", tid);
                    w.WritePropertyName("verts");
                    w.WriteStartArray();
                    w.WriteNumberValue(vidMap[t.a]);
                    w.WriteNumberValue(vidMap[t.b]);
                    w.WriteNumberValue(vidMap[t.c]);
                    w.WriteEndArray();
                    w.WriteEndObject();
                }
                w.WriteEndArray();
                w.WriteEndObject();
            }
        }
        w.WriteEndArray();
        w.WriteEndObject();
        w.Flush();
        return scenePath;
    }

    static string WriteCandidateJson(PathSection sec, string dir, string stem)
    {
        string candPath = Path.Combine(dir, stem + "_cand.json");
        using var fs = File.Create(candPath);
        using var w = new Utf8JsonWriter(fs);
        w.WriteStartObject();
        w.WriteString("status", sec.Status.ToString());
        w.WritePropertyName("total_length");
        WriteDoubleJson(w, sec.TotalLength);
        w.WritePropertyName("results");
        w.WriteStartArray();
        foreach (MeshPathSectionResult r in sec.Results) {
            w.WriteStartObject();
            w.WriteNumber("mesh_index", r.MeshIndex);
            w.WriteString("status", r.Status.ToString());
            w.WritePropertyName("segments");
            w.WriteStartArray();
            foreach (PathSectionSegment s in r.Segments) {
                w.WriteStartObject();
                w.WriteNumber("path_segment_index", s.PathSegmentIndex);
                w.WriteNumber("triangle_id", s.TriangleId);
                w.WriteString("kind", s.Kind.ToString());
                w.WritePropertyName("start_station"); WriteDoubleJson(w, s.StartStation);
                w.WritePropertyName("start_height"); WriteDoubleJson(w, s.StartHeight);
                w.WritePropertyName("end_station"); WriteDoubleJson(w, s.EndStation);
                w.WritePropertyName("end_height"); WriteDoubleJson(w, s.EndHeight);
                w.WriteEndObject();
            }
            w.WriteEndArray();
            w.WritePropertyName("gaps");
            w.WriteStartArray();
            foreach (PathSectionGap g in r.Gaps) {
                w.WriteStartObject();
                w.WritePropertyName("start_station"); WriteDoubleJson(w, g.StartStation);
                w.WritePropertyName("end_station"); WriteDoubleJson(w, g.EndStation);
                w.WriteEndObject();
            }
            w.WriteEndArray();
            w.WriteEndObject();
        }
        w.WriteEndArray();
        w.WriteEndObject();
        w.Flush();
        return candPath;
    }

    static bool VerifyWithJudge(string judgePy, string sceneJson, string candJson, out string diag)
    {
        var psi = new ProcessStartInfo("python3") {
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            UseShellExecute = false
        };
        psi.ArgumentList.Add(judgePy);
        psi.ArgumentList.Add("--input");
        psi.ArgumentList.Add(sceneJson);
        psi.ArgumentList.Add("--candidate");
        psi.ArgumentList.Add(candJson);

        using var proc = Process.Start(psi);
        string stdout = proc.StandardOutput.ReadToEnd();
        string stderr = proc.StandardError.ReadToEnd();
        proc.WaitForExit();
        diag = (stdout + "\n" + stderr).Trim();
        return proc.ExitCode == 0;
    }

    // ---- Procedural mesh helpers ----

    static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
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
        m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
        m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
        m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
        m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
        m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3);
        m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
        return m;
    }

    static DMesh3 MakeTerrainGrid(int nx, int ny, double ox, double oy, double dx, Func<double, double, double> zFn, Func<int, int, bool> holeFn = null)
    {
        var m = new DMesh3();
        var vid = new int[nx, ny];
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                double x = ox + i * dx, y = oy + j * dx;
                vid[i, j] = m.AppendVertex(new Vector3d(x, y, zFn(x, y)));
            }
        for (int j = 0; j < ny - 1; ++j)
            for (int i = 0; i < nx - 1; ++i) {
                if (holeFn != null && holeFn(i, j)) continue;
                m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
            }
        return m;
    }

    static (string Name, DMesh3[] Meshes, Vector2d[] Path, TerrainUpAxis Up) BuildCanaryScene()
    {
        double Rmm(double v) => Math.Round(v, 3, MidpointRounding.AwayFromZero);
        double ux = 632117.0, uy = 5712043.0, uz = 113.0;

        // Terrain with vertices directly on the path & millimetre map coordinates
        var tin = MakeTerrainGrid(7, 5, ux, uy - 2.0, 1.0, (x, y) => Rmm(uz + 0.5 * (x - ux) - 0.25 * (y - uy)),
            (i, j) => i == 2 && j == 2);
        // Closed solid box intersecting the curtain
        var box = MakeBox(Rmm(ux + 1.25), Rmm(uy - 0.75), Rmm(uz - 1.0), Rmm(ux + 4.25), Rmm(uy + 0.75), Rmm(uz + 4.5));
        // Coplanar pentagon vertical wall on panel 1 (x = ux + 5, y in [uy, uy + 2])
        var wall = new DMesh3();
        int w0 = wall.AppendVertex(new Vector3d(ux + 5.0, uy - 2.0, uz));
        int w1 = wall.AppendVertex(new Vector3d(ux + 5.0, uy + 4.0, uz));
        int w2 = wall.AppendVertex(new Vector3d(ux + 5.0, uy + 1.0, uz + 6.0));
        wall.AppendTriangle(w0, w1, w2);

        var path = new[] {
            new Vector2d(ux, uy),
            new Vector2d(ux + 5.0, uy),
            new Vector2d(ux + 5.0, uy + 2.0)
        };
        return ("canary_utm_mm_mixed", new[] { tin, box, wall }, path, TerrainUpAxis.Z);
    }

    // ---- Mode 1: Procedural Judge Cross-Check ----

    static int RunJudgeProcedural(string judgePy)
    {
        var cases = new List<(string Name, DMesh3[] Meshes, Vector2d[] Path, TerrainUpAxis Up)>();
        cases.Add(BuildCanaryScene());

        // 2. Terrain with hole + vertical cliff
        var cliff = new DMesh3();
        int c0 = cliff.AppendVertex(new Vector3d(4, 0, 1)), c1 = cliff.AppendVertex(new Vector3d(4, 4, 1));
        int c2 = cliff.AppendVertex(new Vector3d(4, 4, 7)), c3 = cliff.AppendVertex(new Vector3d(4, 0, 7));
        cliff.AppendTriangle(c0, c1, c2); cliff.AppendTriangle(c0, c2, c3);
        cases.Add(("terrain_hole_and_cliff",
            new[] { MakeTerrainGrid(9, 5, 0, 0, 1, (x, y) => 2 * x + 0.5 * y, (i, j) => i >= 3 && i <= 4 && j >= 1 && j <= 2), cliff },
            new[] { new Vector2d(-1, 2), new Vector2d(9, 2) }, TerrainUpAxis.Z));

        // 3. Tilted 37/23/31 solid + nested solid
        var tilted = MakeBox(-1, -1, -1, 1, 1, 1);
        Matrix3d rot = Matrix3d.AxisAngleD(Vector3d.AxisZ, 31) * Matrix3d.AxisAngleD(Vector3d.AxisY, 23) * Matrix3d.AxisAngleD(Vector3d.AxisX, 37);
        foreach (int vid in tilted.VertexIndices()) tilted.SetVertex(vid, rot * tilted.GetVertex(vid));
        cases.Add(("tilted_solid_and_nested",
            new[] { tilted, MakeBox(-0.4, -0.4, -0.4, 0.4, 0.4, 0.4) },
            new[] { new Vector2d(-2.0, -0.3), new Vector2d(0.2, 0.1), new Vector2d(2.0, -0.4) }, TerrainUpAxis.Z));

        // 4. Coplanar side face of box
        cases.Add(("box_coplanar_side_face",
            new[] { MakeBox(1, -2, 0, 5, 2, 6) },
            new[] { new Vector2d(0, -2), new Vector2d(6, -2) }, TerrainUpAxis.Z));

        // 5. All degeneracies (3/4/5-gon coplanar, collinear, corner, vertex, edge, vertical edge)
        var deg = new DMesh3();
        void AddT(Vector3d a, Vector3d b, Vector3d c) { deg.AppendTriangle(deg.AppendVertex(a), deg.AppendVertex(b), deg.AppendVertex(c)); }
        AddT(new Vector3d(0.2, 0, 0), new Vector3d(0.8, 0, 0), new Vector3d(0.5, 0, 1));
        AddT(new Vector3d(-1, 0, 0), new Vector3d(0.5, 0, 0), new Vector3d(0.5, 0, 3));
        AddT(new Vector3d(-1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(0.5, 0, 2));
        AddT(new Vector3d(-1, 0, 0), new Vector3d(0, 0, 0), new Vector3d(0, 0, 3));
        AddT(new Vector3d(1, 0, 2), new Vector3d(2, 0, 0), new Vector3d(2, 0, 4));
        AddT(new Vector3d(-1, 0, 0), new Vector3d(0.5, 0, 1.5), new Vector3d(2, 0, 3));
        AddT(new Vector3d(0.4, 0, 7), new Vector3d(0.2, 1, 7), new Vector3d(0.6, 1, 7));
        AddT(new Vector3d(0.25, 0, 1), new Vector3d(0.75, 1, 3), new Vector3d(0.75, -1, 3));
        AddT(new Vector3d(-1, 0, 0), new Vector3d(2, 0, 6), new Vector3d(0.5, 1, 9));
        AddT(new Vector3d(-2, 0, 5), new Vector3d(0, 0, 9), new Vector3d(-1, 1, 7));
        AddT(new Vector3d(0.6, 0, 1), new Vector3d(0.6, 0, 4), new Vector3d(0.6, 1, 2));
        cases.Add(("all_curtain_degeneracies", new[] { deg }, new[] { new Vector2d(0, 0), new Vector2d(1, 0) }, TerrainUpAxis.Z));

        // 6. T-junctions (along edge, crossing through hanging vertex, and endpoint at hanging vertex; millimetre-rounded UTM!)
        double Rm(double v) => Math.Round(v, 3, MidpointRounding.AwayFromZero);
        var tj = new DMesh3();
        double ox = 512345.123, oy = 4812345.678, oz = 245.500;
        int ta = tj.AppendVertex(new Vector3d(ox, oy, oz + 1.0));
        int tb = tj.AppendVertex(new Vector3d(ox + 4.0, oy, oz + 5.0));
        int tm = tj.AppendVertex(new Vector3d(Rm(ox + 1.492), oy, Rm(oz + 2.492)));
        int tbot = tj.AppendVertex(new Vector3d(ox + 2.0, oy - 2.0, oz + 3.0));
        int ttopL = tj.AppendVertex(new Vector3d(ox, oy + 2.0, oz + 1.0));
        int ttopR = tj.AppendVertex(new Vector3d(ox + 4.0, oy + 2.0, oz + 5.0));
        tj.AppendTriangle(ta, tbot, tb);
        tj.AppendTriangle(ta, tm, ttopL);
        tj.AppendTriangle(tm, tb, ttopR);
        tj.AppendTriangle(tm, ttopR, ttopL);
        cases.Add(("tjunction_utm_along", new[] { tj }, new[] { new Vector2d(ox, oy), new Vector2d(ox + 4.0, oy) }, TerrainUpAxis.Z));
        cases.Add(("tjunction_utm_cross_hanging", new[] { tj }, new[] { new Vector2d(Rm(ox + 1.492), oy - 1.0), new Vector2d(Rm(ox + 1.492), oy + 1.0) }, TerrainUpAxis.Z));
        cases.Add(("tjunction_utm_start_on_hanging", new[] { tj }, new[] { new Vector2d(Rm(ox + 1.492), oy), new Vector2d(Rm(ox + 1.492), oy - 1.0) }, TerrainUpAxis.Z));

        // 7. Non-manifold 3-way fan + foldback path (twin vertices for 3rd leaf since DMesh3 is 2-manifold per vertex-pair edge)
        var fan = new DMesh3();
        int f0 = fan.AppendVertex(new Vector3d(0, 0, 1)), f1 = fan.AppendVertex(new Vector3d(2, 0, 3));
        int f0b = fan.AppendVertex(new Vector3d(0, 0, 1)), f1b = fan.AppendVertex(new Vector3d(2, 0, 3));
        fan.AppendTriangle(f0, f1, fan.AppendVertex(new Vector3d(1, 1, 5)));
        fan.AppendTriangle(f0, f1, fan.AppendVertex(new Vector3d(1, -1, 5)));
        fan.AppendTriangle(f0b, f1b, fan.AppendVertex(new Vector3d(1, 1, -2)));
        cases.Add(("non_manifold_fan_foldback", new[] { fan }, new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(0, 0) }, TerrainUpAxis.Z));

        // 8. Terrain with exact on-path vertices & bend on mesh vertex
        var onPath = MakeTerrainGrid(5, 5, 0, 0, 1, (x, y) => 10.0 + 1.25 * x + 0.5 * y);
        cases.Add(("terrain_exact_on_path_bend", new[] { onPath }, new[] { new Vector2d(0, 2), new Vector2d(2, 2), new Vector2d(4, 4) }, TerrainUpAxis.Z));

        // 9. Multi-mesh PartialFailure (hit, miss, empty, null, NaN) + sparse triangle IDs
        var sparse = MakeBox(1, -1, 0, 3, 1, 2);
        sparse.RemoveTriangle(0, false);
        var nanBox = MakeBox(1, -1, 0, 3, 1, 2);
        nanBox.SetVertex(0, new Vector3d(double.NaN, 0, 0));
        cases.Add(("partial_failure_sparse_mixed",
            new DMesh3[] { sparse, MakeBox(50, 50, 0, 52, 52, 2), new DMesh3(), null, nanBox },
            new[] { new Vector2d(0, 0), new Vector2d(4, 0) }, TerrainUpAxis.Z));

        // 10. UpAxis Y and X + zero-length path InvalidInput
        cases.Add(("up_axis_Y", new[] { tilted }, new[] { new Vector2d(-2, -0.3), new Vector2d(2, 0.4) }, TerrainUpAxis.Y));
        cases.Add(("up_axis_X", new[] { tilted }, new[] { new Vector2d(-2, -0.3), new Vector2d(2, 0.4) }, TerrainUpAxis.X));
        cases.Add(("zero_length_path_invalid", new[] { MakeBox(0, -1, 0, 2, 1, 2) }, new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 0) }, TerrainUpAxis.Z));

        string tmpDir = Path.Combine(Path.GetTempPath(), "path_section_judge_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(tmpDir);
        int failures = 0;
        try {
            foreach (var c in cases) {
                var sec = new PathSection(c.Meshes, c.Path) { UpAxis = c.Up };
                sec.Compute();
                string sJson = WriteSceneJson(c.Meshes, c.Path, c.Up, tmpDir, c.Name);
                string cJson = WriteCandidateJson(sec, tmpDir, c.Name);
                bool ok = VerifyWithJudge(judgePy, sJson, cJson, out string diag);
                int totalSegs = sec.Results.Sum(r => r.Segments.Count);
                Console.WriteLine($"[{(ok ? "PASS" : "FAIL")}] {c.Name,-34} status={sec.Status,-14} segs={totalSegs,4}  {diag.Split('\n')[0]}");
                if (!ok) {
                    Console.Error.WriteLine(diag);
                    failures++;
                }
            }
        } finally {
            Directory.Delete(tmpDir, true);
        }

        Console.WriteLine($"Procedural judge summary: {cases.Count - failures}/{cases.Count} passed, {failures} violations.");
        return failures == 0 ? 0 : 1;
    }

    // ---- Mode 2: 3-Size Scaling Benchmark (37 deg tilted) ----

    static int RunScaling()
    {
        // Warm Tier-1 JIT on a realistic tilted terrain + zigzag path before measuring.
        DMesh3 warmTin = MakeTerrainGrid(41, 41, -20, -20, 1.0, (x, y) => Math.Sin(x * 0.2) + Math.Cos(y * 0.2));
        Matrix3d warmRot = Matrix3d.AxisAngleD(Vector3d.AxisZ, 37.0);
        foreach (int vid in warmTin.VertexIndices()) warmTin.SetVertex(vid, warmRot * warmTin.GetVertex(vid));
        var warmPath = new[] { new Vector2d(-15, -5), new Vector2d(0, 5), new Vector2d(15, -5) };
        for (int w = 0; w < 10; ++w) {
            var ws = new PathSection(new[] { warmTin }, warmPath);
            ws.Compute();
            ws.Path = new[] { new Vector2d(-15, 5), new Vector2d(0, -5), new Vector2d(15, 5) };
            ws.Compute();
        }

        Console.WriteLine($"Machine: {Environment.ProcessorCount} logical cores, .NET {Environment.Version}");
        Console.WriteLine("Expected time model (Issue #3923, docs/qa/benchmark-rules.md):");
        Console.WriteLine("  cold_expected_ms = (0.5 * N + 2.0 * K + 0.5 * C) / 1000");
        Console.WriteLine("  warm_expected_ms = (2.0 * K + 0.5 * C) / 1000");
        Console.WriteLine();

        // Sizes: 101x101 (~20k tris), 201x201 (~80k tris), 401x401 (~320k tris), tilted 37 deg in plan!
        int[] grids = { 101, 201, 401 };
        Matrix3d rotZ = Matrix3d.AxisAngleD(Vector3d.AxisZ, 37.0);

        foreach (int g in grids) {
            DMesh3 tin = MakeTerrainGrid(g, g, -50.0, -50.0, 100.0 / (g - 1),
                (x, y) => 5.0 * Math.Sin(x * 0.1) + 3.0 * Math.Cos(y * 0.1));
            foreach (int vid in tin.VertexIndices())
                tin.SetVertex(vid, rotZ * tin.GetVertex(vid));

            // 20-segment zigzag path across tilted terrain
            int K = 20;
            var path1 = new Vector2d[K + 1];
            var path2 = new Vector2d[K + 1];
            for (int i = 0; i <= K; ++i) {
                double f = (double)i / K;
                double x = -45.0 + 90.0 * f;
                double y1 = (i % 2 == 0 ? -15.0 : 15.0);
                double y2 = (i % 2 == 0 ? 12.0 : -12.0);
                path1[i] = new Vector2d(x, y1);
                path2[i] = new Vector2d(x, y2);
            }

            // Measure pure DMeshAABBTree3 build separately for attribution.
            var buildTimes = new List<double>();
            for (int rep = 0; rep < 3; ++rep) {
                var swB = Stopwatch.StartNew();
                var tree = new DMeshAABBTree3(tin, autoBuild: true);
                swB.Stop();
                buildTimes.Add(swB.Elapsed.TotalMilliseconds);
            }
            buildTimes.Sort();
            double treeBuildMs = buildTimes[1];

            var coldTimes = new List<double>();
            var warmTimes = new List<double>();
            int segOut = 0;
            long warmAlloc = 0;
            for (int rep = 0; rep < 5; ++rep) {
                var sec = new PathSection(new[] { tin }, path1);
                var sw = Stopwatch.StartNew();
                sec.Compute();
                sw.Stop();
                coldTimes.Add(sw.Elapsed.TotalMilliseconds);
                segOut = sec.Results[0].Segments.Count;

                sec.Path = path2;
                long a0 = GC.GetTotalAllocatedBytes(true);
                sw.Restart();
                sec.Compute();
                sw.Stop();
                warmAlloc = GC.GetTotalAllocatedBytes(true) - a0;
                warmTimes.Add(sw.Elapsed.TotalMilliseconds);
            }
            coldTimes.Sort();
            warmTimes.Sort();
            double coldMs = coldTimes[2];
            double warmMs = warmTimes[2];
            int N = tin.TriangleCount;
            double estC = Math.Max(segOut * 2.0, K * 8.0);
            double coldExp = (0.5 * N + 2.0 * K + 0.5 * estC) / 1000.0;
            double warmExp = (2.0 * K + 0.5 * estC) / 1000.0;
            Console.WriteLine(
                $"N={N,7} K={K,2} segs={segOut,5} | tree={treeBuildMs,6:F2}ms | " +
                $"cold={coldMs,6:F2}ms (exp={coldExp,6:F2}ms, f={coldMs / coldExp,4:F2}) | " +
                $"warm={warmMs,5:F2}ms (exp={warmExp,5:F2}ms, f={warmMs / warmExp,4:F2}, alloc={warmAlloc / 1024,4}KB)");
        }
        return 0;
    }

    // ---- Mode 3: Real-Data Pilot / Full Run (USGS 3DEP .tif + Objaverse .glb) ----

    static int RunRealData(string judgePy, string dataDir)
    {
        // Warm Tier-1 JIT on a realistic grid and box before timing real-data cases (docs/qa/benchmark-rules.md).
        DMesh3 warmTin = MakeTerrainGrid(41, 41, -20, -20, 1.0, (x, y) => Math.Sin(x * 0.2) + Math.Cos(y * 0.2));
        DMesh3 warmBox = MakeBox(-5, -5, -2, 5, 5, 4);
        var warmPath = new[] { new Vector2d(-15, -5), new Vector2d(0, 5), new Vector2d(15, -5) };
        for (int w = 0; w < 10; ++w) {
            var ws = new PathSection(new[] { warmTin, warmBox }, warmPath);
            ws.Compute();
            ws.Path = new[] { new Vector2d(-15, 5), new Vector2d(0, -5), new Vector2d(15, 5) };
            ws.Compute();
        }

        string tmpJsonDir = Path.Combine(Path.GetTempPath(), "path_section_real_judge_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(tmpJsonDir);

        int totalCases = 0, passed = 0, judgeFails = 0, readFails = 0, over20s = 0;
        double sumActualMs = 0, sumExpMs = 0, sumWastedMs = 0, sumTotalMs = 0;
        double maxFactor = 0;
        var coldFactors = new List<double>();
        var warmFactors = new List<double>();

        try {
            // 1. Always run canary first!
            var canary = BuildCanaryScene();
            var cSec = new PathSection(canary.Meshes, canary.Path) { UpAxis = canary.Up };
            cSec.Compute();
            string csj = WriteSceneJson(canary.Meshes, canary.Path, canary.Up, tmpJsonDir, "canary");
            string ccj = WriteCandidateJson(cSec, tmpJsonDir, "canary");
            bool canaryOk = VerifyWithJudge(judgePy, csj, ccj, out string cDiag);
            File.Delete(csj); File.Delete(ccj);
            Console.WriteLine($"[{(canaryOk ? "CANARY PASS" : "CANARY FAIL")}] {canary.Name} segs={cSec.Results.Sum(r => r.Segments.Count)} {cDiag.Split('\n')[0]}");
            if (!canaryOk) {
                Console.Error.WriteLine("CANARY FAILED — aborting real-data run:\n" + cDiag);
                return 1;
            }

            // 2. USGS 3DEP GeoTIFF windows (*.tif)
            string[] tifs = Directory.GetFiles(dataDir, "*.tif").OrderBy(p => p, StringComparer.Ordinal).ToArray();
            foreach (string tifPath in tifs) {
                string name = Path.GetFileName(tifPath);
                var swCase = Stopwatch.StartNew();
                HeightGridReadResult gr = GeoTiffReader.ReadFile(tifPath);
                if (!gr.Ok || gr.Grid == null) {
                    swCase.Stop();
                    readFails++;
                    sumWastedMs += swCase.Elapsed.TotalMilliseconds;
                    sumTotalMs += swCase.Elapsed.TotalMilliseconds;
                    Console.WriteLine($"[READ-FAIL] {name}: {gr.Message}");
                    continue;
                }

                // Test BOTH original float32 elevations AND whole-metre rounded elevations (forces exact on-path vertex/edge/flat hits!).
                bool roundMetres = name.Contains("_roundm");
                HeightGrid grid = gr.Grid;
                if (roundMetres) {
                    for (int j = 0; j < grid.NY; ++j)
                        for (int i = 0; i < grid.NX; ++i) {
                            double z = grid[i, j];
                            if (!double.IsNaN(z) && !double.IsInfinity(z))
                                grid[i, j] = Math.Round(z);
                        }
                }

                DMesh3 tin = grid.BuildMesh();
                if (tin.TriangleCount == 0) {
                    swCase.Stop();
                    readFails++;
                    sumWastedMs += swCase.Elapsed.TotalMilliseconds;
                    sumTotalMs += swCase.Elapsed.TotalMilliseconds;
                    Console.WriteLine($"[EMPTY-TIN] {name}: 0 triangles (all NoData)");
                    continue;
                }

                AxisAlignedBox3d bb = tin.CachedBounds;
                // Deterministic 4-segment path hitting exact grid nodes AND diagonal crossings:
                // start on exact grid line y = grid.Y(NY/3), bend at exact grid vertex, then diagonal!
                double yLine = grid.Y(grid.NY / 3);
                double xMid = grid.X(grid.NX / 2);
                double cs = grid.CellSize;
                var path1 = new[] {
                    new Vector2d(bb.Min.x - 0.1 * cs, yLine),
                    new Vector2d(xMid, yLine),
                    new Vector2d(bb.Max.x + 0.1 * cs, grid.Y(2 * grid.NY / 3)),
                    new Vector2d(grid.X(grid.NX / 4), bb.Max.y + 0.1 * cs)
                };
                var path2 = new[] {
                    new Vector2d(bb.Min.x, bb.Min.y),
                    new Vector2d(bb.Max.x, bb.Max.y)
                };

                var sec = new PathSection(new[] { tin }, path1);
                var swCold = Stopwatch.StartNew();
                sec.Compute();
                swCold.Stop();

                // Verify path1 with exact standalone judge!
                string sj = WriteSceneJson(new[] { tin }, path1, TerrainUpAxis.Z, tmpJsonDir, "cur");
                string cj = WriteCandidateJson(sec, tmpJsonDir, "cur");
                bool ok1 = VerifyWithJudge(judgePy, sj, cj, out string diag1);
                File.Delete(sj); File.Delete(cj);

                // Warm query with diagonal path2 (also verified with judge!)
                sec.Path = path2;
                var swWarm = Stopwatch.StartNew();
                sec.Compute();
                swWarm.Stop();

                string sj2 = WriteSceneJson(new[] { tin }, path2, TerrainUpAxis.Z, tmpJsonDir, "cur2");
                string cj2 = WriteCandidateJson(sec, tmpJsonDir, "cur2");
                bool ok2 = VerifyWithJudge(judgePy, sj2, cj2, out string diag2);
                File.Delete(sj2); File.Delete(cj2);

                swCase.Stop();
                totalCases++;
                double coldMs = swCold.Elapsed.TotalMilliseconds;
                double warmMs = swWarm.Elapsed.TotalMilliseconds;
                int N = tin.TriangleCount;
                int segs = sec.Results[0].Segments.Count;
                double estC = Math.Max(segs * 2.0, 24.0);
                double coldExp = (0.5 * N + 2.0 * (path1.Length - 1) + 0.5 * estC) / 1000.0;
                double warmExp = (2.0 * (path2.Length - 1) + 0.5 * estC) / 1000.0;
                double cf = coldMs / Math.Max(0.01, coldExp);
                double wf = warmMs / Math.Max(0.01, warmExp);
                coldFactors.Add(cf);
                warmFactors.Add(wf);
                if (cf > maxFactor) maxFactor = cf;
                sumActualMs += coldMs;
                sumExpMs += coldExp;
                sumTotalMs += swCase.Elapsed.TotalMilliseconds;
                if (coldMs > 20000.0 || warmMs > 20000.0) over20s++;

                bool ok = ok1 && ok2;
                if (ok) passed++;
                else judgeFails++;

                Console.WriteLine(
                    $"[{(ok ? "PASS" : "FAIL")}] {name,-34} N={N,6} segs={segs,4} gaps={sec.Results[0].Gaps.Count,2} " +
                    $"cold={coldMs,6:F2}ms(exp={coldExp,5:F2}ms,f={cf,4:F2}) warm={warmMs,5:F2}ms(f={wf,4:F2})");
                if (!ok1) Console.Error.WriteLine("  path1 VIOLATION: " + diag1);
                if (!ok2) Console.Error.WriteLine("  path2 VIOLATION: " + diag2);
            }

            // 3. Web 3D models (*.glb) — multi-part solids and open sheets!
            string[] glbs = Directory.GetFiles(dataDir, "*.glb").OrderBy(p => p, StringComparer.Ordinal).ToArray();
            foreach (string glbPath in glbs) {
                string name = Path.GetFileName(glbPath);
                var swCase = Stopwatch.StartNew();
                List<DMesh3> parts;
                try {
                    parts = StandardMeshReader.ReadMeshes(glbPath);
                } catch (Exception ex) {
                    swCase.Stop();
                    readFails++;
                    sumWastedMs += swCase.Elapsed.TotalMilliseconds;
                    sumTotalMs += swCase.Elapsed.TotalMilliseconds;
                    Console.WriteLine($"[READ-FAIL] {name}: {ex.Message}");
                    continue;
                }
                if (parts == null || parts.Count == 0 || parts.All(p => p.TriangleCount == 0)) {
                    swCase.Stop();
                    readFails++;
                    sumWastedMs += swCase.Elapsed.TotalMilliseconds;
                    sumTotalMs += swCase.Elapsed.TotalMilliseconds;
                    Console.WriteLine($"[EMPTY-GLB] {name}");
                    continue;
                }

                // Compute combined bounds across all finite parts to place a cutting 3-segment polyline.
                AxisAlignedBox3d bb = AxisAlignedBox3d.Empty;
                int totalTris = 0;
                foreach (DMesh3 p in parts) {
                    totalTris += p.TriangleCount;
                    foreach (int vid in p.VertexIndices()) {
                        Vector3d v = p.GetVertex(vid);
                        if (!double.IsNaN(v.x) && !double.IsInfinity(v.x) &&
                            !double.IsNaN(v.y) && !double.IsInfinity(v.y) &&
                            !double.IsNaN(v.z) && !double.IsInfinity(v.z))
                            bb.Contain(v);
                    }
                }
                if (bb.Width == 0 && bb.Height == 0) {
                    bb = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
                }
                double dx = Math.Max(bb.Width, 1e-3);
                double dy = Math.Max(bb.Height, 1e-3);
                Vector3d ctr = bb.Center;
                var path = new[] {
                    new Vector2d(bb.Min.x - 0.1 * dx, ctr.y - 0.15 * dy),
                    new Vector2d(ctr.x, ctr.y + 0.15 * dy),
                    new Vector2d(bb.Max.x + 0.1 * dx, ctr.y - 0.05 * dy)
                };

                var sec = new PathSection(parts, path);
                var swCold = Stopwatch.StartNew();
                sec.Compute();
                swCold.Stop();

                // Verify ALL parts simultaneously against standalone exact judge!
                string sj = WriteSceneJson(parts, path, TerrainUpAxis.Z, tmpJsonDir, "glb");
                string cj = WriteCandidateJson(sec, tmpJsonDir, "glb");
                bool ok = VerifyWithJudge(judgePy, sj, cj, out string diag);
                File.Delete(sj); File.Delete(cj);

                // Warm query with orthogonal path (also verified with standalone exact judge!)
                var path2 = new[] {
                    new Vector2d(ctr.x, bb.Min.y - 0.1 * dy),
                    new Vector2d(ctr.x, bb.Max.y + 0.1 * dy)
                };
                sec.Path = path2;
                var swWarm = Stopwatch.StartNew();
                sec.Compute();
                swWarm.Stop();

                string sj2 = WriteSceneJson(parts, path2, TerrainUpAxis.Z, tmpJsonDir, "glb2");
                string cj2 = WriteCandidateJson(sec, tmpJsonDir, "glb2");
                bool ok2 = VerifyWithJudge(judgePy, sj2, cj2, out string diag2);
                File.Delete(sj2); File.Delete(cj2);
                ok = ok && ok2;
                if (!ok2) diag = (diag + "\npath2: " + diag2).Trim();

                swCase.Stop();
                totalCases++;
                double coldMs = swCold.Elapsed.TotalMilliseconds;
                double warmMs = swWarm.Elapsed.TotalMilliseconds;
                int segs = sec.Results.Sum(r => r.Segments.Count);
                double estC = Math.Max(segs * 2.0, 24.0);
                double coldExp = (0.5 * totalTris + 2.0 * (path.Length - 1) + 0.5 * estC) / 1000.0;
                double cf = coldMs / Math.Max(0.01, coldExp);
                coldFactors.Add(cf);
                if (cf > maxFactor) maxFactor = cf;
                sumActualMs += coldMs;
                sumExpMs += coldExp;
                sumTotalMs += swCase.Elapsed.TotalMilliseconds;
                if (coldMs > 20000.0 || warmMs > 20000.0) over20s++;

                if (ok) passed++;
                else judgeFails++;

                Console.WriteLine(
                    $"[{(ok ? "PASS" : "FAIL")}] {name,-34} parts={parts.Count,2} N={totalTris,6} status={sec.Status,-14} segs={segs,5} " +
                    $"cold={coldMs,6:F2}ms(exp={coldExp,5:F2}ms,f={cf,4:F2}) warm={warmMs,5:F2}ms");
                if (!ok) Console.Error.WriteLine("  GLB VIOLATION: " + diag);
            }
        } finally {
            if (Directory.Exists(tmpJsonDir)) Directory.Delete(tmpJsonDir, true);
        }

        coldFactors.Sort();
        double medFactor = coldFactors.Count > 0 ? coldFactors[coldFactors.Count / 2] : 0;
        double wastedPct = sumTotalMs > 0 ? 100.0 * sumWastedMs / sumTotalMs : 0.0;
        Console.WriteLine();
        Console.WriteLine($"REAL-DATA SUMMARY: cases={totalCases} passed={passed} judge_fails={judgeFails} read_fails={readFails} over20s={over20s}");
        Console.WriteLine($"  total cold time={sumActualMs:F1} ms, total expected={sumExpMs:F1} ms, aggregate factor={sumActualMs / Math.Max(0.01, sumExpMs):F2}, median factor={medFactor:F2}, max factor={maxFactor:F2}, wasted={wastedPct:F1}%");
        return (judgeFails == 0 && over20s == 0 && totalCases > 0) ? 0 : 1;
    }
}
