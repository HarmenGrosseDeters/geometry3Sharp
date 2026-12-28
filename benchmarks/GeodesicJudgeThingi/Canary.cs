using System;
using System.Collections.Generic;
using System.Linq;
using g3;

/// <summary>
/// Cases with a known result. A sheet folded along parallel lines has the distances of the flat rectangle, so library and judge are compared with a closed formula;
/// then faults are planted into the library's answers, and the checks must report each of them.
/// </summary>
static class Canary
{
    public static bool Run()
    {
        bool good = true; double worstJudge = 0, worstLibrary = 0;
        for (int seed = 0; seed < 40; ++seed) {
            (DMesh3 m, Vector2d[] flat, double[] xyz, int[] tri) = FoldedSheet(seed);
            int source = new Random(seed).Next(flat.Length);
            var g = new PolyhedralGeodesicDistance(m);
            if (g.Compute(new[] { source }) != PolyhedralGeodesicStatus.Ok) { Console.WriteLine($"canary: sheet {seed} is not answered: {g.Status}"); good = false; continue; }
            Checker.Truth all = Checker.Judge(xyz, tri, new[] { source }, new int[0], new double[0], long.MaxValue), part = Checker.Judge(xyz, tri, new[] { source }, new int[0], new double[0], all.Windows / 4);
            for (int v = 0; v < flat.Length; ++v) {
                double d = (flat[v] - flat[source]).Length;
                worstJudge = Math.Max(worstJudge, Math.Abs(all.Excess(d, v)) / all.Extent); worstLibrary = Math.Max(worstLibrary, (Math.Abs(g.Distance[v] - d) - g.MaxErrorBound) / all.Extent);
                if (all.State[v] != 0 || (part.State[v] == 0 && (part.Hi[v] != all.Hi[v] || part.Lo[v] != all.Lo[v]))) { Console.WriteLine($"canary: sheet {seed}, a stopped judge gives another distance"); good = false; }
            }
            if (part.State.All(s => s == 0)) { Console.WriteLine($"canary: sheet {seed}, the judge did not stop"); good = false; }
        }
        Console.WriteLine($"canary: 40 folded sheets against the closed formula: judge off by at most {worstJudge:E1} of the extent, library beyond its stated error by at most {Math.Max(0, worstLibrary):E1}");
        good &= worstJudge < 1e-14 && worstLibrary < 1e-14;       // (the corners are rounded: the folds keep the lengths to a few 1e-16)

        good &= Touching();
        good &= Planted("no fault", null, null);
        // (a path states the distance of its end too, and a source is judged by the distance)
        good &= Planted("a distance too long", new Checker.Spoil { Distances = g => { int v = Farthest(g); g.Distance[v] += 1.5 * g.MaxErrorBound + 1e-13; } }, "distance off", "path to a ");
        good &= Planted("a distance too short", new Checker.Spoil { Distances = g => { int v = Farthest(g); g.Distance[v] -= 1.5 * g.MaxErrorBound + 1e-13; } }, "distance off", "path to a ", "the named source");
        good &= Planted("a missing distance", new Checker.Spoil { Distances = g => g.Distance[Farthest(g)] = double.NaN }, "1 distances missing");
        good &= Planted("a wrong source", new Checker.Spoil { Distances = g => { int v = Farthest(g); g.NearestSource[v] = g.NearestSource.First(s => s != g.NearestSource[v]); } }, "the named source");
        good &= Planted("a wrong triangle", new Checker.Spoil { Path = p => { if (p.Faces.Count > 2) p.Faces[1] = p.Faces[^1]; } }, "path with a segment outside");
        good &= Planted("a detour", new Checker.Spoil { Path = Detour }, "path longer");
        good &= Planted("a distance of a point too long", new Checker.Spoil { Path = p => { if (p.Points[^1].Vertex < 0 && p.Status == PolyhedralGeodesicPathStatus.Ok) Set(p, nameof(p.Distance), p.Distance * 1.001); } }, "path to a point");
        good &= Planted("a path with a distance that is no number", new Checker.Spoil { Path = p => Set(p, nameof(p.Distance), double.NaN) }, "path to a ");
        good &= Planted("a path with a length that is no number", new Checker.Spoil { Path = p => Set(p, nameof(p.Length), double.NaN) }, "path with a wrong Length");
        good &= Planted("a path with a position that is no number", new Checker.Spoil { Path = p => { SurfacePathPoint q = p.Points[0]; q.Position.y = double.NaN; p.Points[0] = q; } }, "path with a position off");
        good &= Planted("triangles without area", null, null, true);
        good &= Planted("triangles without area, a distance too long", new Checker.Spoil { Distances = g => { int v = Farthest(g); g.Distance[v] += 1.5 * g.MaxErrorBound + 1e-13; } }, "distance off", true, "path to a ");
        good &= Planted("triangles without area, a distance of a point in one too long", new Checker.Spoil { Path = p => { if (p.Points[^1].Vertex < 0) Set(p, nameof(p.Distance), p.Distance * 1.001); } }, "point without area", true, "path to a point");
        good &= Planted("triangles without area, a wrong triangle", new Checker.Spoil { Path = p => { if (p.Faces.Count > 2) p.Faces[1] = p.Faces[^1]; } }, "path with a segment outside", true);
        good &= Planted("triangles without area, a detour", new Checker.Spoil { Path = Detour }, "path longer", true);
        return good;
    }

    // two folded sheets that share one vertex, a random one of each: the only way from one to the other leads through it. The source is on the first sheet, on the second or on that vertex
    static bool Touching()
    {
        bool good = true; double worstJudge = 0, worstLibrary = 0;
        for (int seed = 0; seed < 40; ++seed) {
            var r = new Random(seed); (DMesh3 m, Vector2d[] flat, _, _) = FoldedSheet(seed); (DMesh3 other, Vector2d[] flat2, _, _) = FoldedSheet(seed + 500);
            int n = flat.Length, on = r.Next(n), at = r.Next(n); var id = new int[n];
            Vector3d shift = m.GetVertex(on) - other.GetVertex(at);
            for (int v = 0; v < n; ++v) id[v] = v == at ? on : m.AppendVertex(other.GetVertex(v) + shift);
            foreach (int t in other.TriangleIndices()) { Index3i i = other.GetTriangle(t); m.AppendTriangle(id[i.a], id[i.b], id[i.c]); }
            int source = r.Next(n); bool second = seed % 3 == 0; if (seed % 5 == 0) source = second ? at : on;
            double[] right = new double[m.MaxVertexID]; Vector2d from = second ? flat2[source] : flat[source];
            for (int v = 0; v < n; ++v) {       // (the shared vertex gets the same value twice)
                right[v] = second ? (from - flat2[at]).Length + (flat[on] - flat[v]).Length : (from - flat[v]).Length;
                right[id[v]] = second ? (from - flat2[v]).Length : (from - flat[on]).Length + (flat2[at] - flat2[v]).Length;
            }
            int s = second ? id[source] : source; (double[] xyz, int[] tri) = Arrays(m);
            var g = new PolyhedralGeodesicDistance(m); g.Compute(new[] { s });
            Checker.Truth truth = Checker.Judge(xyz, tri, new[] { s }, new int[0], new double[0], long.MaxValue);
            if (g.Status != PolyhedralGeodesicStatus.Ok || truth.State.Any(x => x != 0)) { Console.WriteLine($"canary: touching sheets {seed}: {g.Status}, not judged {truth.State.Count(x => x != 0)}"); good = false; continue; }
            for (int v = 0; v < right.Length; ++v) {
                worstJudge = Math.Max(worstJudge, Math.Abs(truth.Excess(right[v], v)) / truth.Extent); worstLibrary = Math.Max(worstLibrary, (Math.Abs(g.Distance[v] - right[v]) - g.MaxErrorBound) / truth.Extent);
            }
        }
        Console.WriteLine($"canary: 40 pairs of sheets that touch at a vertex: judge off by at most {worstJudge:E1} of the extent, library beyond its stated error by at most {Math.Max(0, worstLibrary):E1}");
        return good && worstJudge < 1e-14 && worstLibrary < 1e-14;
    }

    // expected null: nothing may be reported; else at least one report that starts so, and no other kind than this and those that follow from it
    static bool Planted(string name, Checker.Spoil spoil, string expected, params string[] follows) => Planted(name, spoil, expected, false, follows);
    static bool Planted(string name, Checker.Spoil spoil, string expected, bool withoutArea, params string[] follows)
    {
        (DMesh3 m, Vector2d[] flat, _, _) = FoldedSheet(1000); DMesh3 file = null; int[] root = null; double off = 0;
        if (withoutArea) {
            (file, flat) = WithFlatTriangles(m, flat); FlatTriangles without = FlatTriangles.Of(file); m = without.Mesh; root = without.Root; detoured = file;
            if (m == null || without.Count < 5) { Console.WriteLine($"canary: {name}: the triangles without area were not found or not removed"); return false; }
            var g = new PolyhedralGeodesicDistance(file); g.Compute(new[] { 0 }); off = Enumerable.Range(0, flat.Length).Max(v => Math.Abs(g.Distance[v] - (flat[v] - flat[0]).Length) - g.MaxErrorBound);
        }
        var reports = new List<string>(); var run = new global::Run();
        PolyhedralGeodesicDistance Compute(DMesh3 mesh, int[] sources) { var g = new PolyhedralGeodesicDistance(mesh); g.Compute(sources); return g; }
        Checker.Check(m, m.VertexIndices().ToArray(), new[] { 0, flat.Length - 1 }, Compute, new Random(1), long.MaxValue, run, reports.Add, spoil, file, root);
        bool good = off <= 1e-13 && (expected == null ? reports.Count == 0 && run.PathsJudged > 40 && run.JudgedSources > 0 : reports.Any(s => Starts(s, expected)) && reports.All(s => Starts(s, expected) || follows.Any(f => Starts(s, f))));
        Console.WriteLine($"canary: {name}: {reports.Count} reports{(reports.Count > 0 ? $", first: {reports[0]}" : "")}{(good ? "" : " - NOT AS EXPECTED")}");
        return good;
    }

    // on some column edges a vertex that only the triangle on one side has; a triangle without area closes the gap
    static (DMesh3, Vector2d[]) WithFlatTriangles(DMesh3 sheet, Vector2d[] flat)
    {
        var r = new Random(7); var at = flat.ToList(); var m = new DMesh3(false); foreach (int v in sheet.VertexIndices()) m.AppendVertex(sheet.GetVertex(v));
        foreach (int t in sheet.TriangleIndices()) {
            Index3i i = sheet.GetTriangle(t); bool column = i.c == i.a + 1 && !sheet.IsBoundaryEdge(sheet.FindEdge(i.a, i.c));       // (a, b, a + 1): the edge from a + 1 to a is on a column
            if (!column || r.Next(3) > 0) { m.AppendTriangle(i); continue; }
            Vector3d p = sheet.GetVertex(i.a); p.y += (0.1 + 0.8 * r.NextDouble()) * (sheet.GetVertex(i.c).y - p.y);
            int middle = m.AppendVertex(p); at.Add(new Vector2d(flat[i.a].x, p.y));
            m.AppendTriangle(i.a, i.b, middle); m.AppendTriangle(middle, i.b, i.c); m.AppendTriangle(i.a, middle, i.c);
        }
        return (m, at.ToArray());
    }

    static bool Starts(string report, string with) => report.StartsWith(with, StringComparison.Ordinal);
    static void Set(PolyhedralGeodesicPath p, string property, double value) => typeof(PolyhedralGeodesicPath).GetProperty(property).SetValue(p, value);
    static int Farthest(PolyhedralGeodesicDistance g) => Array.IndexOf(g.Distance, g.Distance.Max());

    // moves a point of the path along its edge and gives the path the length it then has
    static void Detour(PolyhedralGeodesicPath p)
    {
        int i = p.Points.FindIndex(q => q.Edge >= 0);
        if (i < 0) return;
        SurfacePathPoint moved = p.Points[i]; DMesh3 m = detoured;
        Index2i e = m.GetEdgeV(moved.Edge);
        moved.T = moved.T < 0.5 ? moved.T + 0.4 : moved.T - 0.4;
        moved.Position = m.GetVertex(e.a) + moved.T * (m.GetVertex(e.b) - m.GetVertex(e.a));
        p.Points[i] = moved;
        double length = 0;
        for (int k = 1; k < p.Points.Count; ++k) length += (p.Points[k].Position - p.Points[k - 1].Position).Length;
        Set(p, nameof(p.Length), length);
    }
    static DMesh3 detoured;

    static (DMesh3 mesh, Vector2d[] flat, double[] xyz, int[] tri) FoldedSheet(int seed)
    {
        var r = new Random(seed); int nx = 8, ny = 7;
        double[] xs = Steps(r, nx), ys = Steps(r, ny);
        var m = new DMesh3(false); var flat = new Vector2d[(nx + 1) * (ny + 1)];
        Vector3d along = Vector3d.Zero;
        for (int i = 0; i <= nx; ++i) {
            if (i > 0) { double angle = 1.2 * (r.NextDouble() - 0.5); along += (xs[i] - xs[i - 1]) * new Vector3d(Math.Cos(angle), 0, Math.Sin(angle)); }
            for (int j = 0; j <= ny; ++j) { flat[m.AppendVertex(along + ys[j] * Vector3d.AxisY)] = new Vector2d(xs[i], ys[j]); }
        }
        for (int i = 0; i < nx; ++i)
            for (int j = 0; j < ny; ++j) {
                int a = i * (ny + 1) + j, b = a + ny + 1;
                if (r.Next(2) == 0) { m.AppendTriangle(a, b, b + 1); m.AppendTriangle(a, b + 1, a + 1); }
                else { m.AppendTriangle(a, b, a + 1); m.AppendTriangle(b, b + 1, a + 1); }
            }
        detoured = m;
        (double[] xyz, int[] tri) = Arrays(m);
        return (m, flat, xyz, tri);
    }

    static (double[] xyz, int[] tri) Arrays(DMesh3 m) =>
        (m.VertexIndices().SelectMany(v => { Vector3d p = m.GetVertex(v); return new[] { p.x, p.y, p.z }; }).ToArray(), m.TriangleIndices().SelectMany(t => { Index3i k = m.GetTriangle(t); return new[] { k.a, k.b, k.c }; }).ToArray());

    static double[] Steps(Random r, int count)
    {
        var x = new double[count + 1];
        for (int i = 1; i <= count; ++i) x[i] = x[i - 1] + 0.05 + r.NextDouble();
        return x;
    }
}
