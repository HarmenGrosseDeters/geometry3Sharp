// gs.TerrainPolygonStatistics (issue #3989) against the exact checker tools/PolygonStatisticsJudge, and its times.
//
//   procedural <judge.py>          generated terrains and polygons, every number checked
//   real <judge.py> <dir>          the elevation windows (*.tif) of <dir>: eight polygons each, one surface and two (a reduced TIN and a
//                                  grid shifted by half a cell); windows of up to 1700 nodes are checked, larger ones for consistency
//   time                           about 1k, 12k and 500k triangles against the expected time written before the code
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;

static class Program
{
    static int Main(string[] args)
    {
        if (args.Length == 2 && args[0] == "procedural") return Procedural(args[1]);
        if (args.Length == 3 && args[0] == "real") return Real(args[1], args[2]);
        if (args.Length == 1 && args[0] == "time") return Time();
        Console.Error.WriteLine("usage: procedural <judge.py> | real <judge.py> <dir> | time");
        return 2;
    }

    // ---- inputs

    static DMesh3 Grid(int nx, int ny, double x0, double y0, double cell, Func<int, int, double> height, Func<int, int, bool> keep = null)
    {
        var mesh = new DMesh3();
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                mesh.AppendVertex(new Vector3d(x0 + i * cell, y0 + j * cell, height(i, j)));
        for (int j = 0; j + 1 < ny; ++j)
            for (int i = 0; i + 1 < nx; ++i) {
                if (keep != null && !keep(i, j)) continue;
                int a = j * nx + i, b = a + 1, c = a + nx, d = c + 1;
                if ((i + j) % 2 == 0) { mesh.AppendTriangle(a, b, d); mesh.AppendTriangle(a, d, c); }
                else { mesh.AppendTriangle(a, b, c); mesh.AppendTriangle(b, d, c); }
            }
        return mesh;
    }

    static Polygon2d Ring(params double[] xy)
    {
        var list = new List<Vector2d>();
        for (int i = 0; i < xy.Length; i += 2) list.Add(new Vector2d(xy[i], xy[i + 1]));
        return new Polygon2d(list);
    }

    static GeneralPolygon2d Polygon(Polygon2d outer, params Polygon2d[] holes)
    {
        var p = new GeneralPolygon2d(outer);
        foreach (var h in holes) p.AddHole(h, false, false);
        return p;
    }

    static Polygon2d Box(double x0, double y0, double x1, double y1) { return Ring(x0, y0, x1, y0, x1, y1, x0, y1); }

    // the eight polygons registered in the issue, placed in a window of w x h starting at (x, y) with grid spacing c
    static List<GeneralPolygon2d> Eight(double x, double y, double w, double h, double c)
    {
        Func<double, double> X = u => x + u * w, Y = v => y + v * h;
        var octagon = Ring(X(0.20), Y(0.10), X(0.40), Y(0.10), X(0.50), Y(0.20), X(0.50), Y(0.40), X(0.40), Y(0.50), X(0.20), Y(0.50), X(0.10), Y(0.40), X(0.10), Y(0.20));
        var star = Ring(X(0.75), Y(0.55), X(0.80), Y(0.70), X(0.95), Y(0.75), X(0.80), Y(0.80), X(0.75), Y(0.95), X(0.70), Y(0.80), X(0.55), Y(0.75), X(0.70), Y(0.70));
        var holed = Polygon(Box(X(0.15), Y(0.55), X(0.45), Y(0.85)), Box(X(0.19), Y(0.60), X(0.27), Y(0.70)), Box(X(0.31), Y(0.71), X(0.40), Y(0.80)));
        var outside = Ring(X(0.80), Y(-0.10), X(1.15), Y(0.15), X(0.90), Y(0.45), X(0.65), Y(0.20));
        Func<double, double> GX = u => x + Math.Round(u * w / c) * c, GY = v => y + Math.Round(v * h / c) * c;
        var onLines = Box(GX(0.25), GY(0.25), GX(0.75), GY(0.60));
        return new List<GeneralPolygon2d> {
            Polygon(octagon), Polygon(star), holed, Polygon(outside), Polygon(onLines),
            Polygon(Box(X(0.55), Y(0.05), X(0.65), Y(0.45))), Polygon(Ring(X(0.65), Y(0.05), X(0.90), Y(0.05), X(0.65), Y(0.45))),
            Polygon(Ring(X(0.90), Y(0.05), X(0.90), Y(0.45), X(0.65), Y(0.45))) };
    }

    // the grid reduced to about a quarter of its triangles; the reducer works in space and can fold the plan view, then every other
    // node of the grid is taken instead
    static DMesh3 Reduced(DMesh3 tin, HeightFn height, int nx, int ny, double x0, double y0, double cell)
    {
        var reduced = new DMesh3(tin, true);
        new Reducer(reduced).ReduceToTriangleCount(tin.TriangleCount / 4);
        if (TerrainVolumeDifference.XYOverlaps(reduced) == 0)
            return reduced;
        return Grid((nx + 1) / 2, (ny + 1) / 2, x0, y0, 2 * cell, (i, j) => height(2 * i, 2 * j));
    }

    delegate double HeightFn(int i, int j);

    // ---- the checker

    static string N(double v) { return double.IsNaN(v) ? "NaN" : double.IsPositiveInfinity(v) ? "Infinity" : double.IsNegativeInfinity(v) ? "-Infinity" : v.ToString("R", CultureInfo.InvariantCulture); }

    static void Mesh(StringBuilder s, DMesh3 mesh)
    {
        var ids = new Dictionary<int, int>();
        s.Append("{\"v\":[");
        foreach (int vid in mesh.VertexIndices()) {
            Vector3d v = mesh.GetVertex(vid);
            if (ids.Count > 0) s.Append(',');
            ids[vid] = ids.Count;
            s.Append('[').Append(N(v.x)).Append(',').Append(N(v.y)).Append(',').Append(N(v.z)).Append(']');
        }
        s.Append("],\"t\":[");
        bool first = true;
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            if (!first) s.Append(',');
            first = false;
            s.Append('[').Append(ids[t.a]).Append(',').Append(ids[t.b]).Append(',').Append(ids[t.c]).Append(']');
        }
        s.Append("]}");
    }

    static void Points(StringBuilder s, Polygon2d ring)
    {
        s.Append('[').Append(string.Join(",", Enumerable.Range(0, ring.VertexCount).Select(i => "[" + N(ring[i].x) + "," + N(ring[i].y) + "]"))).Append(']');
    }

    static string Json(TerrainPolygonStatistics op)
    {
        var s = new StringBuilder();
        s.Append("{\"up\":\"").Append(op.UpAxis).Append("\",\"datum\":").Append(N(op.Datum)).Append(",\"first\":");
        Mesh(s, op.First);
        s.Append(",\"second\":");
        if (op.Second == null) s.Append("null"); else Mesh(s, op.Second);
        s.Append(",\"polygons\":[");
        for (int i = 0; i < op.Polygons.Count; ++i) {
            if (i > 0) s.Append(',');
            s.Append("{\"outer\":");
            Points(s, op.Polygons[i].Outer);
            s.Append(",\"holes\":[");
            for (int h = 0; h < op.Polygons[i].Holes.Count; ++h) { if (h > 0) s.Append(','); Points(s, op.Polygons[i].Holes[h]); }
            s.Append("]}");
        }
        s.Append("],\"status\":\"").Append(op.Status).Append("\",\"results\":[");
        for (int i = 0; i < op.Results.Count; ++i) {
            var r = op.Results[i];
            if (i > 0) s.Append(',');
            s.Append("{\"status\":\"").Append(r.Status).Append('"');
            foreach (var (name, value) in new[] { ("polygonArea", r.PolygonArea), ("coveredArea", r.CoveredArea), ("uncoveredArea", r.UncoveredArea),
                ("firstOnlyArea", r.FirstOnlyArea), ("secondOnlyArea", r.SecondOnlyArea), ("neitherArea", r.NeitherArea), ("minimum", r.Minimum), ("maximum", r.Maximum),
                ("mean", r.Mean), ("integral", r.Integral), ("positivePart", r.PositivePart), ("negativePart", r.NegativePart),
                ("areaErrorBound", r.AreaErrorBound), ("valueErrorBound", r.ValueErrorBound), ("integralErrorBound", r.IntegralErrorBound) })
                s.Append(",\"").Append(name).Append("\":").Append(N(value));
            s.Append('}');
        }
        s.Append("]}");
        return s.ToString();
    }

    static bool Judge(string judgePy, TerrainPolygonStatistics op, out string output)
    {
        string path = Path.Combine(Path.GetTempPath(), "polygon_statistics_" + Guid.NewGuid().ToString("N") + ".json");
        File.WriteAllText(path, Json(op));
        try {
            var info = new ProcessStartInfo("python3") { RedirectStandardOutput = true, RedirectStandardError = true };
            info.ArgumentList.Add(judgePy);
            info.ArgumentList.Add(path);
            using var process = Process.Start(info);
            var error = process.StandardError.ReadToEndAsync();
            output = (process.StandardOutput.ReadToEnd() + error.Result).Replace(path, "case");
            process.WaitForExit();
            return process.ExitCode == 0;
        } finally {
            File.Delete(path);
        }
    }

    // ---- procedural

    static IEnumerable<(string, TerrainPolygonStatistics)> Cases()
    {
        var random = new Random(3989);
        var z = new double[13 * 13];
        for (int i = 0; i < z.Length; ++i) z[i] = random.Next(-8, 9);
        DMesh3 tin = Grid(13, 13, 0, 0, 1, (i, j) => z[j * 13 + i]);
        var eight = Eight(0, 0, 12, 12, 1);
        yield return ("grid", new TerrainPolygonStatistics(tin, eight) { Datum = 0.5 });

        DMesh3 far = Grid(13, 13, 632117.25, 5712043.5, 1.001, (i, j) => Math.Round(400 + 0.37 * z[j * 13 + i], 3));
        var farEight = Eight(632117.25, 5712043.5, 12.012, 12.012, 1.001);
        yield return ("far", new TerrainPolygonStatistics(far, farEight) { Datum = 400 });

        DMesh3 walls = Grid(7, 9, 0, 0, 1, (i, j) => 0);
        DMesh3 high = Grid(7, 9, 6, 0, 1, (i, j) => 5);
        MeshEditor.Append(walls, high);
        int a = walls.AppendVertex(new Vector3d(6, 0, 0)), b = walls.AppendVertex(new Vector3d(6, 8, 0)), c = walls.AppendVertex(new Vector3d(6, 8, 5));
        walls.AppendTriangle(a, b, c);
        yield return ("wall", new TerrainPolygonStatistics(walls, new[] {
            Polygon(Box(2, 2, 6, 5)), Polygon(Box(6, 2, 9, 5)), Polygon(Box(4, 1, 8, 7)), Polygon(Ring(6, 1, 10, 4, 6, 7, 2, 4)) }));

        DMesh3 coarse = Grid(4, 4, 0, 0, 3, (i, j) => i + j);
        MeshEditor.Append(coarse, Grid(10, 10, 9, 0, 1, (i, j) => 3 + j / 3.0));
        yield return ("tjunction", new TerrainPolygonStatistics(coarse, Eight(0, 0, 18, 9, 1)));

        DMesh3 shifted = Grid(13, 13, 0.5, 0.5, 1, (i, j) => z[i * 13 + j] * 0.5);
        yield return ("two-shifted", new TerrainPolygonStatistics(tin, shifted, eight));
        yield return ("two-same", new TerrainPolygonStatistics(tin, new DMesh3(tin), eight));
        DMesh3 reduced = Reduced(tin, (i, j) => z[j * 13 + i], 13, 13, 0, 0, 1);
        yield return ("two-reduced", new TerrainPolygonStatistics(tin, reduced, eight));

        DMesh3 holes = Grid(13, 13, 0, 0, 1, (i, j) => z[j * 13 + i], (i, j) => (i * 7 + j * 3) % 11 != 0 && !(i >= 3 && i < 6 && j >= 7 && j < 9));
        yield return ("gaps", new TerrainPolygonStatistics(holes, eight));
        yield return ("two-gaps", new TerrainPolygonStatistics(holes, shifted, eight));

        var up = new DMesh3(tin);
        foreach (int vid in up.VertexIndices()) { Vector3d v = up.GetVertex(vid); up.SetVertex(vid, new Vector3d(v.y, v.z, v.x)); }
        yield return ("y-up", new TerrainPolygonStatistics(up, eight) { UpAxis = TerrainUpAxis.Y, Datum = 0.5 });

        yield return ("small", new TerrainPolygonStatistics(tin, new[] {
            Polygon(Box(1, 1, 5, 5), Box(2.5, 2.1, 2.6, 2.2)),                                    // a hole inside one triangle
            Polygon(Ring(2.6, 2.1, 2.9, 2.2, 2.7, 2.4)),                                          // a polygon inside one triangle
            Polygon(Box(20, 20, 30, 30)),                                                          // no coverage
            Polygon(Box(3, 3, 3 + 1e-9, 4)),
            Polygon(Box(2, 2, 6, 6), Ring(2, 4, 3, 3, 4, 4, 3, 5), Box(4, 4, 5, 5)),               // holes touching at points
            Polygon(Ring(-1, -1, 13, -1, 13, 13, -1, 13)) }));
    }

    static int Procedural(string judgePy)
    {
        int failed = 0, total = 0;
        foreach (var (name, op) in Cases()) {
            var watch = Stopwatch.StartNew();
            op.Compute();
            double ms = watch.Elapsed.TotalMilliseconds;
            bool ok = op.Results.Count == op.Polygons.Count;
            string output = op.Status + " " + op.Message;
            if (ok) ok = Judge(judgePy, op, out output);
            ++total;
            if (!ok) ++failed;
            Console.WriteLine($"[{(ok ? "PASS" : "FAIL")}] {name,-12} status={op.Status} {ms,7:F1} ms{(ok ? "" : "\n" + output)}");
        }
        Console.WriteLine($"procedural: cases={total} failed={failed}");
        return failed == 0 ? 0 : 1;
    }

    // ---- real windows

    static int Real(string judgePy, string dir)
    {
        var canary = new TerrainPolygonStatistics(Grid(5, 5, 0, 0, 1, (i, j) => i), new[] { Polygon(Box(1, 1, 3, 3), Box(1.5, 1.5, 2, 2)) });
        canary.Compute();
        var known = canary.Results[0];
        if (!(known.PolygonArea == 3.75 && known.CoveredArea == 3.75 && known.Minimum == 1 && known.Maximum == 3 && known.Integral == 8 - 0.4375)
            || !Judge(judgePy, canary, out string canaryOutput)) {
            Console.WriteLine($"[CANARY FAIL] area={known.PolygonArea} integral={known.Integral}");
            return 1;
        }
        Console.WriteLine("[CANARY PASS] plane z = x, square with a square hole");

        int cases = 0, passed = 0;
        foreach (string path in Directory.GetFiles(dir, "*.tif").OrderBy(p => p, StringComparer.Ordinal)) {
            ++cases;
            string name = Path.GetFileName(path);
            HeightGridReadResult read = GeoTiffReader.ReadFile(path);
            if (!read.Ok || read.Grid == null) { Console.WriteLine($"[FAIL] {name}: not read"); continue; }
            HeightGrid grid = read.Grid;
            if (name.Contains("_roundm"))
                for (int j = 0; j < grid.NY; ++j)
                    for (int i = 0; i < grid.NX; ++i)
                        if (!double.IsNaN(grid[i, j])) grid[i, j] = Math.Round(grid[i, j]);
            DMesh3 tin = grid.BuildMesh();
            if (cases % 5 == 0) {                                   // every fifth window with punched gaps
                foreach (int tid in tin.TriangleIndices().ToList())
                    if (tid % 97 < 5) tin.RemoveTriangle(tid, true, false);
            }
            var box = tin.CachedBounds;
            double c = grid.CellSize;
            var polygons = Eight(box.Min.x, box.Min.y, box.Width, box.Height, c);
            DMesh3 reduced = Reduced(tin, (i, j) => double.IsNaN(grid[i, j]) ? box.Min.z : grid[i, j], grid.NX, grid.NY, box.Min.x, box.Min.y, c);
            DMesh3 shifted = Grid(grid.NX, grid.NY, box.Min.x + 0.5 * c, box.Min.y + 0.5 * c, c, (i, j) => {
                double a = grid[i, j], b = grid[Math.Min(i + 1, grid.NX - 1), Math.Min(j + 1, grid.NY - 1)];
                return double.IsNaN(a) || double.IsNaN(b) ? box.Min.z : 0.5 * (a + b);
            });

            bool ok = true, check = grid.NX * grid.NY <= 1700;
            var log = new StringBuilder();
            foreach (var (kind, second) in new[] { ("one", (DMesh3)null), ("reduced", reduced), ("shifted", shifted) }) {
                var op = second == null ? new TerrainPolygonStatistics(tin, polygons) : new TerrainPolygonStatistics(tin, second, polygons);
                if (second == null) op.Datum = box.Center.z;
                var watch = Stopwatch.StartNew();
                op.Compute();
                log.Append($" {kind}={watch.Elapsed.TotalMilliseconds:F0}ms");
                if (op.Results.Count != polygons.Count) { ok = false; log.Append(" " + op.Status + " " + op.Message); continue; }
                foreach (var r in op.Results)
                    if (r.Status != PolygonHeightStatisticsStatus.Ok) { ok = false; log.Append(" polygon " + r.Status); }
                if (check) {
                    if (!Judge(judgePy, op, out string output)) { ok = false; log.Append("\n" + output); }
                } else {
                    // the three polygons that tile a rectangle add up to it
                    var whole = second == null
                        ? new TerrainPolygonStatistics(tin, new[] { Polygon(Box(box.Min.x + 0.55 * box.Width, box.Min.y + 0.05 * box.Height, box.Min.x + 0.90 * box.Width, box.Min.y + 0.45 * box.Height)) }) { Datum = box.Center.z }
                        : null;
                    if (whole != null) {
                        whole.Compute();
                        double sum = op.Results[5].Integral + op.Results[6].Integral + op.Results[7].Integral;
                        if (!(Math.Abs(sum - whole.Results[0].Integral) <= 1e-9 * box.Width * box.Height * Math.Max(1, box.Depth))) { ok = false; log.Append(" tiling differs"); }
                    }
                }
            }
            if (ok) ++passed;
            Console.WriteLine($"[{(ok ? "PASS" : "FAIL")}] {name} N={tin.TriangleCount} {(check ? "checked" : "consistency")}{log}");
        }
        Console.WriteLine($"REAL-DATA SUMMARY: cases={cases} passed={passed}");
        return cases > 0 && passed == cases ? 0 : 1;
    }

    // ---- time

    // rings of about n points over the 200 x 200 m ground at (1000.5, 2000.25); inside: triangles in them, length: of the ring
    static List<Vector2d> LongRing(string shape, int n, out double inside, out double length)
    {
        var ring = new List<Vector2d>();
        const double x = 1013.5, y = 2013.25;
        if (shape == "circle") {
            for (int i = 0; i < n; ++i)
                ring.Add(new Vector2d(1100.5 + 87.4 * Math.Cos(i * 2 * Math.PI / n), 2100.25 + 87.4 * Math.Sin(i * 2 * Math.PI / n)));
            inside = Math.PI * 87.4 * 87.4 * 2;
            length = 2 * Math.PI * 87.4;
        } else if (shape == "rectangle") {
            var corners = new[] { new Vector2d(x, y), new Vector2d(x + 128, y), new Vector2d(x + 128, y + 128), new Vector2d(x, y + 128) };
            for (int c = 0; c < 4; ++c)
                for (int i = 0; i < n / 4; ++i)
                    ring.Add(corners[c] + ((double)i / (n / 4)) * (corners[(c + 1) % 4] - corners[c]));
            inside = 128.0 * 128 * 2;
            length = 4 * 128;
        } else {
            int teeth = n / 4;
            double width = 160.0 / teeth;
            for (int i = 0; i < teeth; ++i) {
                double u = x + width * i;
                ring.Add(new Vector2d(u, y + 2));
                ring.Add(new Vector2d(u, y + 100));
                ring.Add(new Vector2d(u + width / 2, y + 100));
                ring.Add(new Vector2d(u + width / 2, y + 2));
            }
            ring.Add(new Vector2d(x + 161, y + 2));
            ring.Add(new Vector2d(x + 161, y));
            ring.Add(new Vector2d(x, y));
            inside = 160.0 * 100;
            length = teeth * 2 * 98.0;
        }
        return ring;
    }

    static int Time()
    {
        foreach (int n in new[] { 23, 79, 501 }) {
            double size = n - 1;
            DMesh3 tin = Grid(n, n, 1000.5, 2000.25, 1, (i, j) => Math.Round(100 + 7 * Math.Sin(i * 0.11) * Math.Cos(j * 0.13), 3));
            DMesh3 other = Grid(n, n, 1001.0, 2000.75, 1, (i, j) => Math.Round(100 + 5 * Math.Cos(i * 0.09 + j * 0.05), 3));
            var circle = new List<Vector2d>();
            for (int i = 0; i < 64; ++i)
                circle.Add(new Vector2d(1000.5 + size / 2 + 0.437 * size * Math.Cos(i * Math.PI / 32), 2000.25 + size / 2 + 0.437 * size * Math.Sin(i * Math.PI / 32)));
            var polygons = new[] { new GeneralPolygon2d(new Polygon2d(circle)) };

            // triangles inside, met by the outline, and overlapping pairs: estimated from the areas and the length
            double inside = Math.PI * 0.437 * 0.437 * tin.TriangleCount, met = 2 * Math.PI * 0.437 * size * 2.5;
            foreach (bool two in new[] { false, true }) {
                double pairs = two ? 5 * inside : 0;
                double expected = (1.5 * (two ? 2 : 1) * tin.TriangleCount + 0.3 * inside + 5 * met + 64 + 3 * pairs) / 1000;
                var op = two ? new TerrainPolygonStatistics(tin, other, polygons) : new TerrainPolygonStatistics(tin, polygons);
                // warm: the JIT recompiles hot methods after 30 calls; large inputs stop after 3 s
                var warm = Stopwatch.StartNew();
                for (int k = 0; k < 100 && warm.Elapsed.TotalSeconds < 3; ++k)
                    op.Compute();
                var times = new List<double>();
                for (int k = 0; k < 3; ++k) {
                    var watch = Stopwatch.StartNew();
                    op.Compute();
                    times.Add(watch.Elapsed.TotalMilliseconds);
                }
                times.Sort();
                Console.WriteLine($"N={tin.TriangleCount * (two ? 2 : 1)} surfaces={(two ? 2 : 1)} status={op.Status} time={times[1]:F1} ms expected={expected:F1} ms factor={times[1] / expected:F1} I={inside:F0} B={met:F0} J={pairs:F0}");
            }
        }
        // one long ring on 80,000 triangles: the checks and the clipping must not compare every edge with every other
        DMesh3 ground = Grid(201, 201, 1000.5, 2000.25, 1, (i, j) => Math.Round(100 + 7 * Math.Sin(i * 0.11) * Math.Cos(j * 0.13), 3));
        // a circle, a finely split rectangle (all edges of a side at one height), and a comb whose teeth every ray crosses
        foreach (string shape in new[] { "circle", "rectangle", "comb" }) {
            foreach (int n in new[] { 1000, 10000, 100000 }) {
                if (shape == "comb" && n > 1000)
                    continue;
                List<Vector2d> ring = LongRing(shape, n, out double inside, out double length);
                var op = new TerrainPolygonStatistics(ground, new[] { new GeneralPolygon2d(new Polygon2d(ring)) });
                op.Compute();
                var watch = Stopwatch.StartNew();
                op.Compute();
                double ms = watch.Elapsed.TotalMilliseconds;
                double expected = (1.5 * ground.TriangleCount + 0.3 * inside + 5 * length * 2.5 + ring.Count) / 1000;
                Console.WriteLine($"N={ground.TriangleCount} {shape} ring={ring.Count} status={op.Status} time={ms:F1} ms expected={expected:F1} ms factor={ms / expected:F1}");
            }
        }
        // long thin slanted holes: the box of each edge covers most of the polygon, so no tree over boxes can sort them out
        foreach (int n in new[] { 100, 1000 }) {
            const double gx = 1000.5, gy = 2000.25;
            var polygon = new GeneralPolygon2d(Box(gx, gy, gx + 200, gy + 200));
            for (int i = 0; i < n; ++i) {
                double x = gx + 1 + i * 100.0 / n;
                polygon.AddHole(Ring(x, gy + 1, x + 0.05, gy + 1, x + 90.05, gy + 91, x + 90, gy + 91), false, false);
            }
            var op = new TerrainPolygonStatistics(ground, new[] { polygon });
            op.Compute();
            var watch = Stopwatch.StartNew();
            op.Compute();
            double ms = watch.Elapsed.TotalMilliseconds;
            // an edge of 90 x 90 m crosses some 270 triangles, each crossing a cut
            double expected = (1.5 * ground.TriangleCount + 5 * 2.0 * n * 270 + 4 * n) / 1000;
            Console.WriteLine($"N={ground.TriangleCount} slanted holes={n} status={op.Status} time={ms:F1} ms expected={expected:F1} ms factor={ms / expected:F1}");
        }
        return 0;
    }
}
