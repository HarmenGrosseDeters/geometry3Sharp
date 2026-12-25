// Module sheets (issue #3981): MeshSheetQuery2d on a real model. The result is written to a temporary file and judged in exact fractions by
// benchmarks/SheetQueryCheck/check.py, which uses no library code; the file is deleted right after. Queries: plan positions of vertices, midpoints
// of edges (many lie on edges or walls) and random points of the bounds. The row holds counts and times, never a coordinate.
// "sheets <data folder>" is the form for .github/workflows/real-data-run.yml (kind bench): one process per file of the folder.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text.Json;
using System.Threading.Tasks;
using g3;
using gs;

static partial class Program
{
    const int SheetVertexQueries = 500, SheetEdgeQueries = 500, SheetRandomQueries = 1000;

    const int SheetCaseTimeoutS = 900;

    // The judge must reject its planted errors and the canary strip must be right; then every file of the folder is a case. A case passes with the
    // verdict "ok" only: a file that can't be read, a timeout or a dead process is not a pass.
    static int SheetsFolder(string folder)
    {
        var selftest = new ProcessStartInfo("python3");
        foreach (string a in new[] { "-I", SheetJudge(), "--selftest" }) selftest.ArgumentList.Add(a);
        bool canary;
        using (Process process = Process.Start(selftest)) {
            process.WaitForExit();
            canary = process.ExitCode == 0;
        }
        canary = canary && SheetCase("canary-sheets");
        Console.WriteLine(canary ? "CANARY PASS" : "CANARY FAILED");
        if (!canary) return 1;
        string[] files = Directory.GetFiles(folder);
        Array.Sort(files, StringComparer.Ordinal);
        int passed = 0;
        foreach (string file in files)
            if (SheetCase(file)) ++passed;
        Console.WriteLine("REAL-DATA SUMMARY: cases=" + files.Length + " passed=" + passed);
        return files.Length > 0 && passed == files.Length ? 0 : 1;
    }

    // one case in its own process without tiered compilation; prints its row as "row| <json>" (thingi_modules.py summary reads these)
    static bool SheetCase(string file)
    {
        var start = new ProcessStartInfo(Environment.ProcessPath) { RedirectStandardOutput = true };
        if (Path.GetFileNameWithoutExtension(Environment.ProcessPath) == "dotnet") start.ArgumentList.Add(Assembly.GetEntryAssembly().Location);
        start.ArgumentList.Add(file);
        start.ArgumentList.Add("sheets");
        start.Environment["DOTNET_TieredCompilation"] = "0";
        string failure;
        using (Process process = Process.Start(start)) {
            Task<string> output = process.StandardOutput.ReadToEndAsync();
            if (!process.WaitForExit(SheetCaseTimeoutS * 1000)) {
                process.Kill(true);
                failure = "timeout";
            } else {
                string line = output.Result.Split('\n').LastOrDefault(l => l.StartsWith('{'));
                if (line != null && process.ExitCode == 0) {
                    Console.WriteLine("row| " + line);
                    using JsonDocument json = JsonDocument.Parse(line);
                    return json.RootElement.GetProperty("verdict").GetString() == "ok";
                }
                failure = "process failed";
            }
        }
        string name = Path.GetFileNameWithoutExtension(file);
        var lost = new Dictionary<string, object> { ["id"] = name, ["case"] = name, ["module"] = "sheets", ["verdict"] = failure };
        Console.WriteLine("row| " + JsonSerializer.Serialize(lost));
        return false;
    }

    // An elevation window as a triangle mesh (two triangles per cell, where their three nodes hold data); "_roundm" in the name: heights in whole metres.
    static DMesh3 LoadElevation(string file)
    {
        HeightGridReadResult read = GeoTiffReader.ReadFile(file);
        if (!read.Ok) return null;
        HeightGrid grid = read.Grid;
        bool whole = Path.GetFileNameWithoutExtension(file).EndsWith("_roundm", StringComparison.Ordinal);
        var mesh = new DMesh3();
        var vertex = new int[grid.NX, grid.NY];
        for (int j = 0; j < grid.NY; ++j)
            for (int i = 0; i < grid.NX; ++i) {
                double z = grid[i, j];
                vertex[i, j] = HeightGrid.IsData(z) ? mesh.AppendVertex(new Vector3d(grid.X(i), grid.Y(j), whole ? Math.Round(z) : z)) : -1;
            }
        for (int j = 0; j + 1 < grid.NY; ++j)
            for (int i = 0; i + 1 < grid.NX; ++i) {
                int a = vertex[i, j], b = vertex[i + 1, j], c = vertex[i + 1, j + 1], d = vertex[i, j + 1];
                if (a >= 0 && b >= 0 && c >= 0) mesh.AppendTriangle(a, b, c);
                if (a >= 0 && c >= 0 && d >= 0) mesh.AppendTriangle(a, c, d);
            }
        return mesh;
    }

    // A strip that runs forward, back and forward again: three sheets, and three known heights over x = 3.
    static DMesh3 MakeSheetCanary()
    {
        var mesh = new DMesh3();
        foreach (var p in new[] { new Vector2d(0, 0), new Vector2d(4, 1), new Vector2d(2, 2), new Vector2d(6, 3) }) {
            mesh.AppendVertex(new Vector3d(p.x, 0, p.y));
            mesh.AppendVertex(new Vector3d(p.x, 4, p.y));
        }
        for (int i = 0; i < 3; ++i) {
            mesh.AppendTriangle(2 * i, 2 * i + 2, 2 * i + 3);
            mesh.AppendTriangle(2 * i, 2 * i + 3, 2 * i + 1);
        }
        return mesh;
    }

    static void Sheets(DMesh3 mesh, ulong seed, string id)
    {
        row["case"] = id;   // (the summary of thingi_modules.py keeps one row per case)
        if (id == "canary-sheets") {
            var hits = new List<SheetHit>();
            new MeshSheetQuery2d(mesh).Query(new Vector2d(3, 1), hits);
            if (!hits.Select(h => h.Height).SequenceEqual(new[] { 0.75, 1.5, 2.25 })) Defect("canary", hits.Count);
        }
        var points = SheetPoints(mesh, seed);
        SheetRun(mesh, points, 0, "");
        SheetRun(mesh, points, 1e-6, "_walls1e6");
    }

    static List<Vector2d> SheetPoints(DMesh3 mesh, ulong seed)
    {
        var rng = new Rng(seed);
        var points = new List<Vector2d>();
        for (int i = 0; i < SheetVertexQueries; ++i) {
            Vector3d v = mesh.GetVertex(rng.Below(mesh.MaxVertexID));
            points.Add(new Vector2d(v.x, v.y));
        }
        for (int i = 0; i < SheetEdgeQueries; ++i) {
            Index2i e = mesh.GetEdgeV(rng.Below(mesh.MaxEdgeID));
            Vector3d m = 0.5 * (mesh.GetVertex(e.a) + mesh.GetVertex(e.b));
            points.Add(new Vector2d(m.x, m.y));
        }
        AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(mesh);
        for (int i = 0; i < SheetRandomQueries; ++i)
            points.Add(new Vector2d(box.Min.x + rng.Uniform() * box.Width, box.Min.y + rng.Uniform() * box.Height));
        return points;
    }

    static void SheetRun(DMesh3 mesh, List<Vector2d> points, double wallNormalZ, string tag)
    {
        var hits = new List<SheetHit>();
        var walls = new List<VerticalHit>();
        // (built and queried twice; the second time is the one reported, without the just-in-time compilation)
        MeshSheetQuery2d query = null;
        var sw = new Stopwatch();
        double buildMs = 0, queryUs = 0;
        for (int round = 0; round < 2; ++round) {
            sw.Restart();
            query = new MeshSheetQuery2d(mesh, false, wallNormalZ);
            buildMs = sw.Elapsed.TotalMilliseconds;
            sw.Restart();
            foreach (Vector2d p in points) query.Query(p, hits, walls);
            queryUs = sw.Elapsed.TotalMilliseconds * 1000 / points.Count;
        }

        // candidates per query: triangles whose plan box holds the point (the k of the expected time)
        var index = new TriangleQuadtree2d(mesh.TriangleIndices().Select(t => {
            var tri = new Triangle3d();
            mesh.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2);
            return tri;
        }).ToArray());
        var near = new List<int>();
        long candidates = 0;
        foreach (Vector2d p in points) {
            index.QueryRectangle(new AxisAlignedBox2d(p), near);
            candidates += near.Count;
        }
        double k = (double)candidates / points.Count;
        double expectedQueryUs = 1 + 0.2 * k, expectedBuildMs = mesh.TriangleCount * 1e-3;

        row["sheets" + tag] = query.SheetCount;
        row["build_ms" + tag] = buildMs;
        row["build_factor" + tag] = buildMs / Math.Max(1, expectedBuildMs);
        row["query_us" + tag] = queryUs;
        row["query_k" + tag] = k;
        row["query_factor" + tag] = queryUs / expectedQueryUs;

        // 2^k: the same sheets and weights, heights times 2^k, bit for bit
        foreach (double s in new[] { 1024.0, 1.0 / 1024 }) {
            var scaled = new DMesh3(mesh);
            foreach (int v in scaled.VertexIndices()) scaled.SetVertex(v, s * mesh.GetVertex(v));
            var other = new MeshSheetQuery2d(scaled, false, wallNormalZ);
            var hits2 = new List<SheetHit>();
            var walls2 = new List<VerticalHit>();
            int differ = other.SheetCount == query.SheetCount ? 0 : 1;
            foreach (Vector2d p in points) {
                var status = query.Query(p, hits, walls);
                bool same = other.Query(s * p, hits2, walls2) == status && hits2.Count == hits.Count && walls2.Count == walls.Count;
                for (int i = 0; same && i < hits.Count; ++i)
                    same = hits[i].SheetId == hits2[i].SheetId && hits[i].TriangleId == hits2[i].TriangleId &&
                        hits[i].Barycentric == hits2[i].Barycentric && hits[i].Height * s == hits2[i].Height;
                for (int i = 0; same && i < walls.Count; ++i)
                    same = walls[i].TriangleId == walls2[i].TriangleId && walls[i].MinHeight * s == walls2[i].MinHeight &&
                        walls[i].MaxHeight * s == walls2[i].MaxHeight;
                if (!same) ++differ;
            }
            if (differ > 0) Defect("scale_differs" + tag, differ);
        }

        // the dump for the judge
        var answers = new List<object>();
        int multi = 0, onWall = 0, most = 0;
        foreach (Vector2d p in points) {
            SheetQueryStatus status = query.Query(p, hits, walls);
            if (hits.Count > 1) ++multi;
            if (status == SheetQueryStatus.OnVertical) ++onWall;
            most = Math.Max(most, hits.Count);
            answers.Add(new {
                p = new[] { p.x, p.y },
                status = status.ToString(),
                hits = hits.Select(h => new object[] { h.SheetId, h.TriangleId, h.Barycentric.x, h.Barycentric.y, h.Barycentric.z, h.Height }).ToArray(),
                vertical = walls.Select(w => new object[] { w.TriangleId, w.MinHeight, w.MaxHeight }).ToArray()
            });
        }
        row["multi_share" + tag] = (double)multi / points.Count;
        row["wall_share" + tag] = (double)onWall / points.Count;
        row["max_hits" + tag] = most;
        var dump = new {
            name = row["id"] + tag,
            splitAtGroups = false,
            wallNormalZ,
            vertices = mesh.VertexIndices().Select(v => { Vector3d p = mesh.GetVertex(v); return new object[] { v, p.x, p.y, p.z }; }),
            triangles = mesh.TriangleIndices().Select(t => { Index3i c = mesh.GetTriangle(t); return new object[] { t, c.a, c.b, c.c, 0 }; }),
            sheetCount = query.SheetCount,
            sheetOf = mesh.TriangleIndices().Select(t => new[] { t, query.SheetOf(t) }),
            queries = answers
        };
        string file = Path.Combine(Path.GetTempPath(), "sheets-" + Guid.NewGuid().ToString("N") + ".json");
        try {
            File.WriteAllText(file, JsonSerializer.Serialize(dump));
            var start = new ProcessStartInfo("python3") { RedirectStandardOutput = true, RedirectStandardError = true };
            foreach (string a in new[] { "-I", SheetJudge(), file }) start.ArgumentList.Add(a);
            sw.Restart();
            using (Process process = Process.Start(start)) {
                var errors = process.StandardError.ReadToEndAsync();
                string output = process.StandardOutput.ReadToEnd();
                process.WaitForExit();
                row["judge_s" + tag] = sw.Elapsed.TotalSeconds;
                string verdict = output.Split('\n')[0];
                int at = verdict.LastIndexOf(", ", StringComparison.Ordinal);
                if (process.ExitCode != 0 || !verdict.EndsWith(" 0 disagreements", StringComparison.Ordinal)) {
                    Defect("judge" + tag, 1);
                    row["judge_says" + tag] = Head(at >= 0 ? verdict.Substring(at + 2) : errors.Result.Trim().Split('\n').Last());
                }
            }
        } finally {
            File.Delete(file);
        }
    }

    static string SheetJudge()
    {
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent) {
            string path = Path.Combine(dir.FullName, "SheetQueryCheck", "check.py");
            if (File.Exists(path)) return path;
        }
        throw new FileNotFoundException("check.py");
    }
}
