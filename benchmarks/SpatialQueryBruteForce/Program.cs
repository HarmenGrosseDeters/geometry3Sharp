// The spatial query structures against brute force over all elements on one mesh, with the time of both (issue #3369).
// SpatialQueryBruteForce <mesh file | "canary"> [queries] [budget seconds] [--plant]
// Prints one JSON row: per query kind the number of queries, of disagreements and the microseconds per query of the
// structure and of the brute force. --plant damages every brute-force answer: then every kind must disagree (the check of the check).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;

class Kind { public int N, Bad; public double TreeMs, BruteMs; public string Example; public List<Func<object>> Calls = new List<Func<object>>(); }

static class Program
{
    static readonly Dictionary<string, Kind> kinds = new Dictionary<string, Kind>();
    static bool plant, cut;   // cut: the time budget dropped queries
    static double windingBuildMs, fastBuildMs;

    // done: work on an answer that is not part of the query (sorting, checking), applied to both outside the stopwatch
    // once: time this call itself (a long one, run once); otherwise TimeStructures() times the structure's calls afterwards
    static void Compare(string name, Func<object> tree, Func<object> brute, Func<object, object, bool> same, Func<object, object> damage, Func<object, object> done = null, bool once = false)
    {
        if (!kinds.TryGetValue(name, out Kind k)) kinds[name] = k = new Kind();
        var sw = Stopwatch.StartNew(); object a = tree();
        if (once) k.TreeMs += sw.Elapsed.TotalMilliseconds; else k.Calls.Add(tree);
        sw.Restart(); object b = brute(); k.BruteMs += sw.Elapsed.TotalMilliseconds;
        if (done != null) { a = done(a); b = done(b); }
        if (plant) b = damage(b);
        ++k.N;
        if (!same(a, b)) { ++k.Bad; k.Example = k.Example ?? $"tree {Show(a)} brute {Show(b)}"; }
    }
    // Warm times. A call that follows a brute force over all elements finds the structure evicted from the caches (3 to 5 times
    // slower), so the structure's calls of one kind run back to back: a first pass to load the caches, a second one timed.
    static void TimeStructures()
    {
        foreach (Kind k in kinds.Values) {
            if (k.Calls.Count == 0) continue;
            foreach (var call in k.Calls) call();
            var sw = Stopwatch.StartNew();
            foreach (var call in k.Calls) call();
            k.TreeMs += sw.Elapsed.TotalMilliseconds;
            k.Calls.Clear();
        }
    }
    static string Show(object o) => o is int[] a ? a.Length + " ids" : Convert.ToString(o, CultureInfo.InvariantCulture);
    static void Number(string name, Func<double> tree, Func<double> brute, double tol) =>
        Compare(name, () => tree(), () => brute(), (a, b) => (double)a == (double)b || Math.Abs((double)a - (double)b) <= tol, b => (double)b * 0.5 + 10 * tol + 1e-300);
    static void Flag(string name, Func<bool> tree, Func<bool> brute) =>
        Compare(name, () => tree(), () => brute(), (a, b) => (bool)a == (bool)b, b => !(bool)b);
    static void Ids(string name, Func<IEnumerable<int>> tree, Func<IEnumerable<int>> brute) =>
        Compare(name, () => tree().ToArray(), () => brute().ToArray(),
            (a, b) => ((int[])a).SequenceEqual((int[])b), b => ((int[])b).Concat(new[] { -7 }).ToArray(), a => { Array.Sort((int[])a); return a; });

    static int Main(string[] args)
    {
        plant = args.Contains("--plant");
        args = args.Where(a => a != "--plant").ToArray();
        int queries = args.Length > 1 ? int.Parse(args[1]) : 200;
        double budget = args.Length > 2 ? double.Parse(args[2], CultureInfo.InvariantCulture) : 120;
        DMesh3 mesh;
        if (args[0] == "canary") {
            mesh = new Sphere3Generator_NormalizedCube { EdgeVertices = 12 }.Generate().MakeDMesh();
        } else {
            mesh = StandardMeshReader.ReadMergedMesh(args[0]);
            if (mesh == null || mesh.TriangleCount == 0) { Console.WriteLine("{\"verdict\": \"unread\"}"); return 0; }
            new MergeCoincidentEdges(mesh).Apply();
        }
        // the queries are over triangles: vertices of no triangle are never found (FindNearestVertex), so they go
        foreach (int v in mesh.VertexIndices().ToArray())
            if (mesh.GetVtxEdgeCount(v) == 0) mesh.RemoveVertex(v);
        // one small run first, so that compiling the code is not timed with the first model queries
        Run(new Sphere3Generator_NormalizedCube { EdgeVertices = 6 }.Generate().MakeDMesh(), 20, 30, Stopwatch.StartNew());
        kinds.Clear();
        cut = false;
        var total = Stopwatch.StartNew();
        double buildMs = Run(mesh, queries, budget, total);
        var sb = new StringBuilder();
        sb.Append(FormattableString.Invariant($"{{\"verdict\": \"ok\", \"tris\": {mesh.TriangleCount}, \"closed\": {(mesh.IsClosed() ? "true" : "false")}, \"build_ms\": {buildMs:F2}, \"winding_build_ms\": {windingBuildMs:F2}, \"fast_winding_build_ms\": {fastBuildMs:F2}, \"truncated\": {(cut ? "true" : "false")}, \"kinds\": {{"));
        sb.Append(string.Join(", ", kinds.OrderBy(p => p.Key, StringComparer.Ordinal).Select(p => FormattableString.Invariant(
            $"\"{p.Key}\": {{\"n\": {p.Value.N}, \"bad\": {p.Value.Bad}, \"tree_us\": {1000 * p.Value.TreeMs / p.Value.N:F3}, \"brute_us\": {1000 * p.Value.BruteMs / p.Value.N:F3}, \"example\": \"{p.Value.Example}\"}}"))));
        sb.Append("}}");
        Console.WriteLine(sb.ToString());
        return 0;
    }

    static double Run(DMesh3 mesh, int queries, double budget, Stopwatch total)
    {
        var r = new Random(9);
        AxisAlignedBox3d box = mesh.CachedBounds;
        double D = Math.Max(box.DiagonalLength, 1e-300), tol = 1e-12 * D * D;
        int[] tids = mesh.TriangleIndices().ToArray(), vids = mesh.VertexIndices().ToArray(), eids = mesh.EdgeIndices().ToArray();
        var tris = tids.Select(t => { var T = new Triangle3d(); mesh.GetTriVertices(t, ref T.V0, ref T.V1, ref T.V2); return T; }).ToArray();
        var verts = vids.Select(mesh.GetVertex).ToArray();
        Vector3d Offset(double s) => new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5) * s;
        Vector3d Query(int i)
        {
            if (i % 2 == 0) return box.Center + Offset(D);
            var T = tris[r.Next(tris.Length)];
            switch (r.Next(4)) {
                case 0: return T.V0;
                case 1: return (T.V0 + T.V1) * 0.5;
                case 2: return (T.V0 + T.V1 + T.V2) * (1.0 / 3);
                default: return (T.V0 + T.V1 + T.V2) * (1.0 / 3) + Offset(1e-9 * D);
            }
        }
        bool InTime(double share) { if (total.Elapsed.TotalSeconds < share * budget) return true; cut = true; return false; }

        var sw = Stopwatch.StartNew();
        var tree = new DMeshAABBTree3(mesh, true);
        double buildMs = sw.Elapsed.TotalMilliseconds;
        var cloud = new PointAABBTree3(mesh, true);
        // the winding queries build a cache on their first call: timed apart from the queries
        sw.Restart(); tree.WindingNumber(box.Center); windingBuildMs = sw.Elapsed.TotalMilliseconds;
        sw.Restart(); tree.FastWindingNumber(box.Center); fastBuildMs = sw.Elapsed.TotalMilliseconds;

        for (int i = 0; i < queries && InTime(0.4); i++) {
            Vector3d p = Query(i);
            Number("tree.nearest_triangle", () => { tree.FindNearestTriangle(p, out double d); return d; },
                () => { double best = double.MaxValue; foreach (var T in tris) best = Math.Min(best, new DistPoint3Triangle3(p, T).GetSquared()); return best; }, tol);
            Number("tree.nearest_vertex", () => p.DistanceSquared(mesh.GetVertex(tree.FindNearestVertex(p))), () => verts.Min(v => p.DistanceSquared(v)), tol);
            Number("points.nearest", () => p.DistanceSquared(mesh.GetVertex(cloud.FindNearestPoint(p))), () => verts.Min(v => p.DistanceSquared(v)), tol);
            Vector3d dir = (Query(i + 1) - p).Normalized;
            if (dir != Vector3d.Zero) {
                var ray = new Ray3d(p, dir);
                List<(double t, int id)> hits = null;
                List<(double t, int id)> Brute() { var h = new List<(double, int)>(); for (int j = 0; j < tris.Length; j++) { var q = new IntrRay3Triangle3(ray, tris[j]); if (q.Find()) h.Add((q.RayParameter, tids[j])); } return h; }
                Ids("tree.all_hits", () => { var l = new List<int>(); tree.FindAllHitTriangles(ray, l); return l; }, () => (hits = Brute()).Select(h => h.id));
                Number("tree.first_hit", () => {
                        int t = tree.FindNearestHitTriangle(ray);
                        if (t < 0) return -1;
                        var T = new Triangle3d(); mesh.GetTriVertices(t, ref T.V0, ref T.V1, ref T.V2);
                        var q = new IntrRay3Triangle3(ray, T); q.Find(); return q.RayParameter;
                    }, () => hits.Count == 0 ? -1 : hits.Min(h => h.t), 1e-9 * D);
            }
            double s = D * Math.Pow(10, -r.Next(0, 4));
            var T0 = new Triangle3d(p, p + Offset(s), p + Offset(s));
            Flag("tree.intersects_triangle", () => tree.TestIntersection(T0), () => tris.Any(T => new IntrTriangle3Triangle3(T, T0).Test()));
        }

        for (int i = 0; i < 40 && InTime(0.5); i++) {
            Vector3d p = box.Center + Offset(D);
            double w = 0;
            Number("tree.winding", () => tree.WindingNumber(p), () => {
                foreach (var T in tris) {
                    Vector3d a = T.V0 - p, b = T.V1 - p, c = T.V2 - p;
                    double la = a.Length, lb = b.Length, lc = c.Length;
                    w += Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
                }
                return w /= 2 * Math.PI;
            }, 1e-6);
            Number("tree.fast_winding", () => tree.FastWindingNumber(p), () => w, 0.05);
            if (mesh.IsClosed() && Math.Abs(w - Math.Round(w)) < 1e-6)
                Flag("tree.is_inside", () => tree.IsInside(p), () => Math.Abs(Math.Round(w)) % 2 == 1);
        }

        Pairs(tree, D, r, tris, tids, () => InTime(0.6));
        TimeStructures();   // before the hull, which would pay for collecting the closures kept so far
        if (InTime(0.65)) {
            var hull = new ConvexHull3(mesh);
            var input = new HashSet<Vector3d>(verts);
            int Faults()   // input points outside, hull vertices that are no input point, an open hull
            {
                if (hull.Dimension >= 0 && hull.Dimension < 3) return 0;
                DMesh3 R = hull.Result;
                if (R == null) return -1;
                var faces = R.TriangleIndices().Select(t => { var T = new Triangle3d(); R.GetTriVertices(t, ref T.V0, ref T.V1, ref T.V2); return T; }).ToArray();
                int faults = R.VertexIndices().Count(v => !input.Contains(R.GetVertex(v))) + (R.IsClosed() ? 0 : 1);
                // exact side test: a rounded normal is meaningless on a nearly degenerate face (positive: beyond an outward face)
                // all points, or a sample that keeps the check to about 5e7 side tests
                int step = Math.Max(1, (int)(verts.Length / Math.Max(1.0, Math.Min(3000, 5e7 / Math.Max(1, faces.Length)))));
                for (int i = 0; i < verts.Length; i += step)
                    if (faces.Any(T => ExactPredicates.Orient3d(T.V0, T.V1, T.V2, verts[i]) > 0)) ++faults;
                return faults;
            }
            // the time is of Compute() alone; the check of its result runs outside the stopwatch
            GC.Collect();   // what the queries before left on the heap is not part of it
            Compare("hull.compute", () => hull.Compute(), () => null, (a, b) => (int)a == (int)b, b => (int)b + 1,
                a => a == null ? 0 : (bool)a || (hull.Dimension >= 0 && hull.Dimension < 3) ? Faults() : -1, once: true);
        }

        Flat(mesh, queries, D, box, r, verts, tris, eids, () => InTime(0.85));
        Curves(mesh, queries, D, r, verts, eids, () => InTime(1.0), Query);
        TimeStructures();
        return buildMs;
    }

    // tree against tree: the mesh against a small sphere on one of its triangles; the brute force skips only pairs whose boxes cannot matter
    static void Pairs(DMeshAABBTree3 tree, double D, Random r, Triangle3d[] tris, int[] tids, Func<bool> inTime)
    {
        AxisAlignedBox3d Bounds(Triangle3d T) { var b = new AxisAlignedBox3d(T.V0); b.Contain(T.V1); b.Contain(T.V2); return b; }
        var boxes = tris.Select(Bounds).ToArray();
        for (int i = 0; i < 20 && inTime(); i++) {
            var at = tris[r.Next(tris.Length)];
            DMesh3 probe = new Sphere3Generator_NormalizedCube { EdgeVertices = 3 }.Generate().MakeDMesh();
            Vector3d c = (at.V0 + at.V1 + at.V2) * (1.0 / 3) + new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5) * (D * (i % 2 == 0 ? 0.02 : 0.3));
            double radius = D * 0.02;
            foreach (int v in probe.VertexIndices().ToArray()) probe.SetVertex(v, c + probe.GetVertex(v) * radius);
            var other = new DMeshAABBTree3(probe, true);
            var pids = probe.TriangleIndices().ToArray();
            var ptris = pids.Select(t => { var T = new Triangle3d(); probe.GetTriVertices(t, ref T.V0, ref T.V1, ref T.V2); return T; }).ToArray();
            var pboxes = ptris.Select(Bounds).ToArray();
            List<(int, int)> meeting = new List<(int, int)>(), withPoints = new List<(int, int)>();
            for (int a = 0; a < tris.Length; a++)
                for (int b = 0; b < ptris.Length; b++)
                    if (boxes[a].Intersects(pboxes[b])) {
                        var x = new IntrTriangle3Triangle3(tris[a], ptris[b]);
                        if (!x.Test()) continue;
                        meeting.Add((tids[a], pids[b]));
                        if (x.Find() && x.Quantity > 0) withPoints.Add((tids[a], pids[b]));   // as FindAllIntersections reports them
                    }
            Flag("treepair.intersects", () => tree.TestIntersection(other), () => meeting.Count > 0);
            Ids("treepair.all_intersections", () => {
                    var all = tree.FindAllIntersections(other);
                    return all.Points.Select(x => x.t0 * pids.Length + x.t1).Concat(all.Segments.Select(x => x.t0 * pids.Length + x.t1)).Distinct();
                }, () => withPoints.Select(m => m.Item1 * pids.Length + m.Item2));
            Number("treepair.nearest", () => { tree.FindNearestTriangles(other, null, out double d); return d; }, () => {
                    double best = double.MaxValue;
                    for (int a = 0; a < tris.Length; a++)
                        for (int b = 0; b < ptris.Length; b++) {
                            if (BoxGap(boxes[a], pboxes[b]) >= best) continue;
                            var q = new DistTriangle3Triangle3(tris[a], ptris[b]); q.Compute();
                            best = Math.Min(best, q.DistanceSquared);
                        }
                    return Math.Sqrt(best);
                }, 1e-9 * D);
        }
    }
    static double BoxGap(AxisAlignedBox3d a, AxisAlignedBox3d b)
    {
        double sum = 0;
        for (int k = 0; k < 3; k++) { double g = Math.Max(0, Math.Max(a.Min[k] - b.Max[k], b.Min[k] - a.Max[k])); sum += g * g; }
        return sum;
    }
    static bool Meets(Vector2d a, Vector2d b, AxisAlignedBox2d box)
    {
        if (Overlap(new AxisAlignedBox2d(a), box) || Overlap(new AxisAlignedBox2d(b), box)) return true;
        var c0 = box.Min; var c2 = box.Max; var c1 = new Vector2d(c2.x, c0.y); var c3 = new Vector2d(c0.x, c2.y);
        return SegmentsMeet(a, b, c0, c1) || SegmentsMeet(a, b, c1, c2) || SegmentsMeet(a, b, c2, c3) || SegmentsMeet(a, b, c3, c0);
    }

    // QuerySegment tests boxes padded by 0.0002 (docs/guides/analysis-and-queries.md)
    static AxisAlignedBox2d Padded(AxisAlignedBox2d b) => new AxisAlignedBox2d(b.Min.x - 0.0002, b.Min.y - 0.0002, b.Max.x + 0.0002, b.Max.y + 0.0002);

    static Vector2d XY(Vector3d v) => new Vector2d(v.x, v.y);
    static double SegmentDistance(Vector2d p, Vector2d a, Vector2d b) => Math.Sqrt(new Segment2d(a, b).DistanceSquared(p));
    static bool Inside(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
    {
        int o = ExactPredicates.Orient2d(a, b, c);
        return o != 0 && ExactPredicates.Orient2d(a, b, p) != -o && ExactPredicates.Orient2d(b, c, p) != -o && ExactPredicates.Orient2d(c, a, p) != -o;
    }
    static bool Overlap(AxisAlignedBox2d a, AxisAlignedBox2d b) => a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y;
    static bool OnSegment(Vector2d p, Vector2d a, Vector2d b) =>
        p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) && p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
    static bool SegmentsMeet(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
    {
        int o1 = ExactPredicates.Orient2d(a, b, c), o2 = ExactPredicates.Orient2d(a, b, d), o3 = ExactPredicates.Orient2d(c, d, a), o4 = ExactPredicates.Orient2d(c, d, b);
        if (o1 * o2 < 0 && o3 * o4 < 0) return true;
        return (o1 == 0 && OnSegment(c, a, b)) || (o2 == 0 && OnSegment(d, a, b)) || (o3 == 0 && OnSegment(a, c, d)) || (o4 == 0 && OnSegment(b, c, d));
    }
    static IEnumerable<int> Where(int n, Func<int, bool> f) => Enumerable.Range(0, n).Where(f);
    static double Min(int n, Func<int, double> f) { double m = double.MaxValue; for (int i = 0; i < n; i++) m = Math.Min(m, f(i)); return m; }

    // the three quadtrees and the hash grids on the mesh projected to the xy plane
    static void Flat(DMesh3 mesh, int queries, double D, AxisAlignedBox3d box, Random r, Vector3d[] verts, Triangle3d[] tris, int[] eids, Func<bool> inTime)
    {
        var segments = eids.Select(e => { Index2i v = mesh.GetEdgeV(e); return new Segment3d(mesh.GetVertex(v.a), mesh.GetVertex(v.b)); }).ToArray();
        var ends = eids.Select(e => { Index2i v = mesh.GetEdgeV(e); return (a: XY(mesh.GetVertex(v.a)), b: XY(mesh.GetVertex(v.b))); }).ToArray();
        var vertexList = eids.Select(e => mesh.GetEdgeV(e)).ToArray();
        var allVertices = new List<Vector3d>(mesh.MaxVertexID);
        for (int i = 0; i < mesh.MaxVertexID; i++) allVertices.Add(mesh.IsVertex(i) ? mesh.GetVertex(i) : mesh.GetVertex(verts.Length > 0 ? mesh.VertexIndices().First() : 0));
        var points = new PointQuadtree2d(verts);
        var lines = new SegmentQuadtree2d(allVertices, vertexList);
        var faces = new TriangleQuadtree2d(tris);
        var p2 = verts.Select(XY).ToArray();
        var segBoxes = ends.Select(s => { var b = new AxisAlignedBox2d(s.a); b.Contain(s.b); return b; }).ToArray();
        var triBoxes = tris.Select(T => { var b = new AxisAlignedBox2d(XY(T.V0)); b.Contain(XY(T.V1)); b.Contain(XY(T.V2)); return b; }).ToArray();
        double cell = Math.Max(D / 30, 1e-12);
        var pointGrid = new PointHashGrid2d<int>(cell, -1);
        for (int i = 0; i < p2.Length; i++) pointGrid.InsertPoint(i, p2[i]);
        var grid3 = new PointHashGrid3d<int>(cell, -1);
        for (int i = 0; i < verts.Length; i++) grid3.InsertPoint(i, verts[i]);
        var segmentGrid = new SegmentHashGrid2d<int>(cell, -1);
        var seg2 = ends.Select(s => new Segment2d(s.a, s.b)).ToArray();
        for (int i = 0; i < seg2.Length; i++) segmentGrid.InsertSegment(i, seg2[i].Center, seg2[i].Extent);
        double tol = 1e-9 * D;
        var found = new List<int>();
        var heights = new List<QuadtreeHeightHit2d>();
        for (int i = 0; i < queries && inTime(); i++) {
            Vector2d p;
            if (i % 2 == 0) p = XY(box.Center) + new Vector2d(r.NextDouble() - .5, r.NextDouble() - .5) * D;
            else { var s = ends[r.Next(ends.Length)]; p = i % 4 == 1 ? s.a : (s.a + s.b) * 0.5; }
            Vector2d q = p + new Vector2d(r.NextDouble() - .5, r.NextDouble() - .5) * (D * Math.Pow(10, -r.Next(0, 3)));
            var rect = new AxisAlignedBox2d(p); rect.Contain(q);
            int k = 1 + r.Next(8);

            Number("quadtree.points.nearest", () => p.Distance(p2[points.FindNearest(p)]), () => Min(p2.Length, j => p.Distance(p2[j])), tol);
            Number("quadtree.points.kth", () => { points.FindNearestK(p, k, found); return p.Distance(p2[found[found.Count - 1]]); },
                () => p2.Select(v => p.Distance(v)).OrderBy(d => d).ElementAt(Math.Min(k, p2.Length) - 1), tol);
            Ids("quadtree.points.rectangle", () => { points.QueryRectangle(rect, found); return found; }, () => Where(p2.Length, j => Overlap(new AxisAlignedBox2d(p2[j]), rect)));
            Number("quadtree.segments.nearest", () => { int j = lines.FindNearest(p); return SegmentDistance(p, ends[j].a, ends[j].b); },
                () => Min(ends.Length, j => SegmentDistance(p, ends[j].a, ends[j].b)), tol);
            Ids("quadtree.segments.intersections", () => { lines.QueryIntersections(p, q, found); return found; }, () => Where(ends.Length, j => SegmentsMeet(p, q, ends[j].a, ends[j].b)));
            Ids("quadtree.segments.rectangle", () => { lines.QueryRectangle(rect, found); return found; }, () => Where(ends.Length, j => Overlap(segBoxes[j], rect)));
            Ids("quadtree.triangles.rectangle", () => { faces.QueryRectangle(rect, found); return found; }, () => Where(tris.Length, j => Overlap(triBoxes[j], rect)));
            Ids("quadtree.triangles.heights", () => { faces.QueryHeights(p, heights, 0); return heights.Select(h => h.Id); },
                () => Where(tris.Length, j => Inside(p, XY(tris[j].V0), XY(tris[j].V1), XY(tris[j].V2))));
            Ids("quadtree.triangles.segment", () => { faces.QuerySegment(p, q, found); return found; }, () => Where(tris.Length, j => Meets(p, q, Padded(triBoxes[j]))));
            Number("quadtree.triangles.nearest", () => TriangleDistance(p, tris[faces.FindNearest(p)]), () => Min(tris.Length, j => TriangleDistance(p, tris[j])), tol);

            double radius = D * r.NextDouble() * 0.1;
            double Near(int n, Func<int, double> f) { double m = -1; for (int j = 0; j < n; j++) { double d = f(j); if (d < radius && (m < 0 || d < m)) m = d; } return m; }
            Number("hashgrid2.nearest", () => { var h = pointGrid.FindNearestInRadius(p, radius, j => p.Distance(p2[j])); return h.Key < 0 ? -1 : h.Value; }, () => Near(p2.Length, j => p.Distance(p2[j])), tol);
            Number("hashgrid.segments.nearest", () => { var h = segmentGrid.FindNearestInRadius(p, radius, j => Math.Sqrt(seg2[j].DistanceSquared(p))); return h.Key < 0 ? -1 : h.Value; },
                () => Near(seg2.Length, j => Math.Sqrt(seg2[j].DistanceSquared(p))), tol);
            var p3 = verts[r.Next(verts.Length)] + new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5) * radius;
            Number("hashgrid3.nearest", () => { var h = grid3.FindNearestInRadius(p3, radius, j => p3.Distance(verts[j])); return h.Key < 0 ? -1 : h.Value; }, () => Near(verts.Length, j => p3.Distance(verts[j])), tol);
        }
    }

    static double TriangleDistance(Vector2d p, Triangle3d T)
    {
        Vector2d a = XY(T.V0), b = XY(T.V1), c = XY(T.V2);
        return Inside(p, a, b, c) ? 0 : Math.Min(SegmentDistance(p, a, b), Math.Min(SegmentDistance(p, b, c), SegmentDistance(p, c, a)));
    }

    // the curve and polygon box trees on a polyline through mesh vertices
    static void Curves(DMesh3 mesh, int queries, double D, Random r, Vector3d[] verts, int[] eids, Func<bool> inTime, Func<int, Vector3d> query)
    {
        int n = Math.Min(verts.Length, 4000);
        if (n < 3) return;
        var v = verts.Take(n).ToArray();
        var curve = new DCurve3(v, false);
        var tree = new DCurve3BoxTree(curve);
        var segs = Enumerable.Range(0, curve.SegmentCount).Select(curve.GetSegment).ToArray();
        var poly = new Polygon2d(v.Select(XY).ToArray());
        var polyTree = new Polygon2dBoxTree(poly);
        var general = new GeneralPolygon2d(poly);
        var generalTree = new GeneralPolygon2dBoxTree(general);
        double tol = 1e-12 * D * D;
        for (int i = 0; i < queries && inTime(); i++) {
            Vector3d p = query(i);
            Number("curvetree.nearest", () => tree.DistanceSquared(p), () => segs.Min(s => s.DistanceSquared(p, out _)), tol);
            Vector3d dir = (query(i + 1) - p).Normalized;
            if (dir != Vector3d.Zero) {
                var ray = new Ray3d(p, dir);
                Number("curvetree.ray_distance", () => Math.Sqrt(tree.SquaredDistance(ray, out _, out _, out _)),
                    () => Math.Sqrt(segs.Min(s => new DistRay3Segment3(ray, s).Compute().DistanceSquared)), 1e-9 * D);
                double radius = D * 0.01 * (i % 5);
                Number("curvetree.ray_hit", () => tree.FindClosestRayIntersction(ray, radius, out _, out double t) ? t : -1,
                    () => {
                        double first = double.MaxValue;
                        for (int j = 0; j < segs.Length; j++) {
                            Segment3d s = segs[j];
                            if (DistRay3Segment3.SquaredDistance(ref ray, ref s, out double t, out _) <= radius * radius) first = Math.Min(first, t);
                        }
                        return first == double.MaxValue ? -1 : first;
                    }, 1e-9 * D);
            }
            Number("generalpolygontree.nearest", () => generalTree.DistanceSquared(XY(p)), () => Min(poly.VertexCount, j => poly.Segment(j).DistanceSquared(XY(p))), tol);
            Number("polygontree.nearest", () => polyTree.DistanceSquared(XY(p)), () => Min(poly.VertexCount, j => poly.Segment(j).DistanceSquared(XY(p))), tol);
        }
    }
}
