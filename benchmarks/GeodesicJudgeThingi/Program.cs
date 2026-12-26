// The exact geodesics (PolyhedralGeodesicDistance) on real models against the independent judge of judge.cpp (113-bit numbers, no library code). See README.md.
//   GeodesicJudgeThingi [windows=N] [threads=N] <folder with meshes>      for .github/workflows/real-data-run.yml
//   GeodesicJudgeThingi canary                                            only the cases with a known result
// Prints names, counts and times only: no geometry.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Threading.Tasks;
using g3;

static class Program
{
    static int Main(string[] args)
    {
        long maxWindows = 20_000_000; int threads = Environment.ProcessorCount; string folder = null;
        foreach (string a in args) {
            if (a.StartsWith("windows=")) maxWindows = long.Parse(a.Substring(8));
            else if (a.StartsWith("threads=")) threads = int.Parse(a.Substring(8));
            else folder = a;
        }
        if (folder == null) { Console.Error.WriteLine("usage: GeodesicJudgeThingi [windows=N] [threads=N] <folder>, or GeodesicJudgeThingi canary"); return 2; }
        bool known;
        try { known = Canary.Run(); } catch (Exception e) { Console.WriteLine(e.GetType().Name + ": " + e.Message); known = false; }
        Console.WriteLine(known ? "CANARY PASS" : "CANARY FAIL");
        if (!known) return 1;
        if (folder == "canary") return 0;

        List<Model> models = Directory.GetFiles(folder).OrderBy(f => f, StringComparer.Ordinal).Select(f => new Model(f)).ToList();
        foreach (Model m in models) m.TimeAlone();      // (one after the other: the times are those of a free machine)
        Parallel.ForEach(models.OrderByDescending(m => m.TriangleCount), new ParallelOptions { MaxDegreeOfParallelism = threads }, m => {
            m.Check(maxWindows);
            lock (models) Console.WriteLine(m.Line());
        });
        Summary(models);
        int passed = models.Count(m => m.Passed);
        Console.WriteLine($"REAL-DATA SUMMARY: cases={models.Count} passed={passed}");
        return passed == models.Count ? 0 : 1;
    }

    static void Summary(List<Model> models)
    {
        List<Run> runs = models.SelectMany(m => m.Runs).ToList();
        void Groups(string what, IEnumerable<string> keys) => Console.WriteLine(what + ": " + string.Join(", ", keys.GroupBy(k => k).OrderByDescending(g => g.Count()).Select(g => $"{g.Key} {g.Count()}")));
        Console.WriteLine($"models {models.Count}: with a wrong result {models.Count(m => m.Wrong.Any())}, not loaded {models.Count(m => m.LoadError != null)}, with triangles left out {models.Count(m => m.LeftOut > 0)}; triangles without area in {models.Count(m => m.Flat > 0)}, kept in {models.Count(m => m.Split)}");
        Groups("status on the mesh as in the file (one run per model)", models.Where(m => m.LoadError == null).Select(m => m.StatusAsInFile));
        Groups("runs by status", runs.Select(r => r.Status));
        Groups("runs judged", runs.Where(r => r.Answered).Select(r => r.JudgedVertices == 0 ? "not at all" : r.JudgedVertices == r.Vertices ? "completely" : "in part"));
        Console.WriteLine($"distances: {runs.Sum(r => r.Vertices)} in answered runs, judged {runs.Sum(r => r.JudgedVertices)}, largest error over the stated one {runs.Select(r => r.WorstOfBound).DefaultIfEmpty(0).Max():F3}, largest error {runs.Select(r => r.WorstError).DefaultIfEmpty(0).Max():E1} of the extent, largest stated error {runs.Where(r => r.Answered).Select(r => r.Bound).DefaultIfEmpty(0).Max():E1}");
        Console.WriteLine($"named sources judged {runs.Sum(r => r.JudgedSources)}");
        Console.WriteLine($"paths: Ok {runs.Sum(r => r.PathsOk)} (judged {runs.Sum(r => r.PathsJudged)}, longer than the distance by more than the stated error and 1e-9 of the extent {runs.Sum(r => r.PathsLong)}, largest excess {runs.Select(r => r.WorstPath).DefaultIfEmpty(0).Max():E1}), distances of points beyond the stated error, within the limit of TracePath {runs.Sum(r => r.PointsBeyond)}, points in triangles without area {runs.Sum(r => r.PointsWithoutArea)}, TraceFailed {runs.Sum(r => r.PathsFailed)}, not computed (proven distances) {runs.Sum(r => r.PathsNotComputed)}");
        foreach (var g in models.SelectMany(m => m.Wrong.Select(w => (m.Name, w))).Take(60)) Console.WriteLine($"WRONG {g.Name}: {g.w}");
        double[] times = models.Where(m => m.LoadError == null).Select(m => m.Seconds).OrderBy(t => t).ToArray();
        if (times.Length > 0) Console.WriteLine($"library, one source, machine otherwise free: median {times[times.Length / 2]:F3} s, 90 % {times[times.Length * 9 / 10]:F3} s, largest {times[^1]:F2} s, sum {times.Sum():F1} s");
    }
}

/// <summary> one Compute with its checks </summary>
class Run
{
    public string Status; public bool Answered; public double Bound, WorstOfBound, WorstError, WorstPath;
    public int Vertices, JudgedVertices, JudgedSources, PathsOk, PathsJudged, PathsLong, PointsBeyond, PointsWithoutArea, PathsFailed, PathsNotComputed;
}

class Model
{
    const double LibrarySeconds = 60;
    static readonly int[] SourcesPerRun = { 1, 1, 3 };

    public readonly string Name, LoadError; public readonly int TriangleCount, LeftOut, Flat; public readonly bool Split; public readonly List<Run> Runs = new List<Run>(); public readonly List<string> Wrong = new List<string>();
    public string StatusAsInFile; public double Seconds; public long Windows; public int Reached;
    readonly DMesh3 mesh, asInFile; readonly int[] root; readonly int[] used; readonly int seed; bool completed;

    public bool Passed => completed && Wrong.Count == 0 && Runs.All(r => !r.Answered || r.JudgedVertices > 0);

    public Model(string file)
    {
        Name = Path.GetFileNameWithoutExtension(file);
        seed = Name.Aggregate(17, (h, c) => unchecked(h * 31 + c));       // (string.GetHashCode differs from run to run)
        try {
            var parts = StandardMeshReader.ReadMeshes(file);
            if (parts == null || parts.Count == 0) { LoadError = "not read"; return; }
            (asInFile, mesh, LeftOut) = Weld(parts);
            FlatTriangles f = FlatTriangles.Of(asInFile); Flat = f.Count;
            if (Split = Flat > 0 && f.Mesh != null) { mesh = f.Mesh; root = f.Root; LeftOut = parts.Sum(p => p.TriangleCount) - asInFile.TriangleCount; }
        } catch (Exception e) { LoadError = e.GetType().Name; return; }
        TriangleCount = mesh.TriangleCount;
        if (TriangleCount == 0) { LoadError = "no triangles"; return; }
        used = mesh.VertexIndices().Where(v => mesh.GetVtxTriangleCount(v) > 0).ToArray();
    }

    // corners at the same place become one vertex. asInFile has every triangle that DMesh3 takes; mesh leaves out those without area too, which the judge can't unfold
    static (DMesh3 asInFile, DMesh3 mesh, int leftOut) Weld(List<DMesh3> parts)
    {
        var at = new Dictionary<Vector3d, int>(); var all = new DMesh3(false); var clean = new DMesh3(false); int leftOut = 0;
        foreach (DMesh3 p in parts)
            foreach (int t in p.TriangleIndices()) {
                Index3i tri = p.GetTriangle(t); var id = new int[3];
                for (int k = 0; k < 3; ++k) {
                    Vector3d q = p.GetVertex(tri[k]);
                    if (!at.TryGetValue(q, out id[k])) { at[q] = id[k] = all.AppendVertex(q); clean.AppendVertex(q); }
                }
                if (id[0] == id[1] || id[1] == id[2] || id[2] == id[0]) { ++leftOut; continue; }
                all.AppendTriangle(id[0], id[1], id[2]);
                Vector3d a = all.GetVertex(id[0]);
                if (!((all.GetVertex(id[1]) - a).Cross(all.GetVertex(id[2]) - a).Length > 0) || clean.AppendTriangle(id[0], id[1], id[2]) < 0) ++leftOut;
            }
        return (all, clean, leftOut);
    }

    static PolyhedralGeodesicDistance Compute(DMesh3 m, int[] sources)
    {
        var clock = Stopwatch.StartNew();
        var g = new PolyhedralGeodesicDistance(m) { CancelRequested = () => clock.Elapsed.TotalSeconds > LibrarySeconds };
        g.Compute(sources);
        return g;
    }

    int[] Sources(Random r, int count) => Enumerable.Range(0, count).Select(_ => used[r.Next(used.Length)]).Distinct().ToArray();

    public void TimeAlone()
    {
        if (LoadError != null) return;
        try {
            int[] sources = Sources(new Random(seed), 1);
            var clock = Stopwatch.StartNew();
            PolyhedralGeodesicDistance g = Compute(Split ? asInFile : mesh, sources);
            Seconds = clock.Elapsed.TotalSeconds; Windows = g.Windows; Reached = used.Count(v => !double.IsNaN(g.Distance[v]));
            StatusAsInFile = Split || asInFile.TriangleCount == mesh.TriangleCount ? g.Status.ToString() : Compute(asInFile, sources).Status.ToString();
        } catch (Exception e) { StatusAsInFile = "exception"; Wrong.Add("exception " + e.GetType().Name); }
    }

    public void Check(long maxWindows)
    {
        if (LoadError != null) return;
        var r = new Random(seed);
        try {
            foreach (int count in SourcesPerRun) {
                var run = new Run(); Runs.Add(run);
                Checker.Check(mesh, used, Sources(r, count), Compute, r, maxWindows, run, w => Wrong.Add($"run {Runs.Count}: {w}"), null, Split ? asInFile : null, root);
            }
            completed = true;
        } catch (Exception e) { Wrong.Add("exception " + e.GetType().Name + " " + e.StackTrace?.Split('\n')[0].Trim().Split(" in ")[0]); }
    }

    public string Line() => LoadError != null ? $"{Name}: not loaded, {LoadError}"
        : $"{Name}: {TriangleCount} triangles, without area {Flat}{(Flat == 0 ? "" : Split ? " (kept)" : " (left out)")}, left out {LeftOut}, {Seconds:F4} s, {Reached} vertices reached, {Windows} windows, as in the file {StatusAsInFile}; " + string.Join(" | ", Runs.Select(r => !r.Answered ? r.Status
            : $"{r.Status} judged {100.0 * r.JudgedVertices / Math.Max(1, r.Vertices):F0} % error/stated {r.WorstOfBound:F2} stated {r.Bound:E0} paths {r.PathsJudged}/{r.PathsOk} failed {r.PathsFailed}")) + (Wrong.Count > 0 ? $"; WRONG {Wrong.Count}" : "");
}

/// <summary> what is checked in one run; the canary plants its faults through `spoil` </summary>
static class Checker
{
    const double PathLimit = 1e-6;               // of the extent: the documented limit of TracePath next to narrow triangles
    const int VertexPaths = 40, PointPaths = 20, PointPathsNearCorners = 10, PointPathsOnEdges = 10, PointPathsWithoutArea = 20;
    const string Library = "geodesicjudge";
    [DllImport(Library)] static extern long geodesic_judge(int nv, double[] xyz, int nt, int[] tri, int ns, int[] sources, int np, int[] pointTriangle, double[] bary, long maxWindows, double[] hi, double[] lo, int[] state, out double extent);
    [DllImport(Library)] static extern int geodesic_path(double[] xyz, int nt, int[] tri, int m, int[] kind, int[] a, int[] b, double[] t, double[] bary, double[] position, int[] faces, out double hi, out double lo, out double off);

    /// <summary> the judge's distances of the vertices and then of the points; State 0 final, 1 not judged, 2 on a part without a source </summary>
    public class Truth
    {
        public double[] Hi, Lo; public int[] State; public double Extent; public long Windows;
        public double Excess(double value, int v) => (value - Hi[v]) - Lo[v];
    }

    public static Truth Judge(double[] xyz, int[] tri, int[] sources, int[] pointTriangle, double[] bary, long maxWindows)
    {
        int n = xyz.Length / 3 + pointTriangle.Length; var t = new Truth { Hi = new double[n], Lo = new double[n], State = new int[n] };
        t.Windows = geodesic_judge(xyz.Length / 3, xyz, tri.Length / 3, tri, sources.Length, sources, pointTriangle.Length, pointTriangle, bary, maxWindows, t.Hi, t.Lo, t.State, out t.Extent);
        return t;
    }

    public class Spoil { public Action<PolyhedralGeodesicDistance> Distances = _ => { }; public Action<PolyhedralGeodesicPath> Path = _ => { }; }

    // file: the mesh of the library where it has triangles without area; the judge gets the same surface without them (FlatTriangles), root: the triangles of file that its triangles lie in
    public static void Check(DMesh3 mesh, int[] used, int[] sources, Func<DMesh3, int[], PolyhedralGeodesicDistance> compute, Random r, long maxWindows, Run run, Action<string> wrong, Spoil spoil = null, DMesh3 file = null, int[] root = null)
    {
        PolyhedralGeodesicDistance g = compute(file ?? mesh, sources);
        run.Status = g.Status + (g.Proven ? " (proven)" : "");
        run.Answered = g.Status == PolyhedralGeodesicStatus.Ok || g.Status == PolyhedralGeodesicStatus.PartiallyReached;
        if (!run.Answered) return;
        spoil?.Distances(g);

        double[] xyz = new double[3 * mesh.MaxVertexID]; double largest = 0;
        foreach (int v in mesh.VertexIndices()) { Vector3d p = mesh.GetVertex(v); for (int k = 0; k < 3; ++k) { xyz[3 * v + k] = p[k]; largest = Math.Max(largest, Math.Abs(p[k])); } }
        int[] Corners(DMesh3 m) => m.TriangleIndices().SelectMany(t => { Index3i i = m.GetTriangle(t); return new[] { i.a, i.b, i.c }; }).ToArray();
        int[] ids = mesh.TriangleIndices().ToArray(), tri = Corners(mesh), fileTri = file == null ? tri : Corners(file);      // (the meshes as read have no gaps in their ids)
        int nt = tri.Length / 3, nv = mesh.MaxVertexID;
        (int[] targets, double[] bary) = Points(mesh, ids, r);
        Truth truth = Judge(xyz, tri, sources, targets, bary, maxWindows);
        if (truth.Windows < 0) { run.Vertices = used.Length; return; }
        int[] reached = used.Where(v => truth.State[v] != 2).ToArray();       // (on the parts with a source)
        run.Vertices = reached.Length;
        double extent = truth.Extent, bound = g.MaxErrorBound, rounding = (file == null ? 1e-15 : 4e-14) * largest;      // (rounding: of the position of a point given by barycentric coordinates, and of taking them over to the triangle of the file, which can be a sliver)
        run.Bound = bound / extent;
        if (!(bound >= 0 && bound <= 1.0001e-4 * extent)) wrong($"MaxErrorBound {bound / extent:E1} of the extent");

        // The points split triangles for the judge, and next to a needle about 1e-20 high that costs it accuracy: what lies beyond the stated error is judged again, a vertex without the points, a point as the only one
        Truth plain = null;
        double Off(double d, int v)
        {
            double off = truth.Excess(d, v);
            if (Math.Abs(off) <= bound || targets.Length == 0) return off;
            if (v < nv) return (plain ??= Judge(xyz, tri, sources, new int[0], new double[0], maxWindows)).State[v] == 0 ? plain.Excess(d, v) : off;
            int q = v - nv; Truth one = Judge(xyz, tri, sources, new[] { targets[q] }, bary.Skip(3 * q).Take(3).ToArray(), maxWindows);
            return one.State[nv] == 0 && Math.Abs(one.Excess(d, nv)) < Math.Abs(off) ? one.Excess(d, nv) : off;
        }

        int missing = 0;
        foreach (int v in used) {
            double d = g.Distance[v];
            if (truth.State[v] == 2) { if (!double.IsNaN(d)) wrong("a distance on a part without a source"); continue; }
            if (truth.State[v] == 1) continue;
            ++run.JudgedVertices;
            if (double.IsNaN(d)) { ++missing; continue; }
            double error = Math.Abs(Off(d, v));
            run.WorstError = Math.Max(run.WorstError, error / extent);
            if (bound > 0) run.WorstOfBound = Math.Max(run.WorstOfBound, error / bound);
            if (!(error <= bound)) wrong($"distance off by {error / extent:E2} of the extent, stated {bound / extent:E2}");
            if (!sources.Contains(g.NearestSource[v])) wrong("no source named");
        }
        if (missing > 0 && g.Status == PolyhedralGeodesicStatus.Ok || missing != g.UnreachedVertices && truth.State.All(s => s != 1)) wrong($"{missing} distances missing");

        if (sources.Length > 1)
            foreach (int s in sources) {
                Truth alone = Judge(xyz, tri, new[] { s }, new int[0], new double[0], maxWindows);
                foreach (int v in used) {
                    if (double.IsNaN(g.Distance[v]) || g.NearestSource[v] != s || alone.State[v] == 1) continue;
                    ++run.JudgedSources;
                    if (alone.State[v] == 2 || !(alone.Excess(g.Distance[v], v) >= -bound)) wrong($"the named source is farther by {-alone.Excess(g.Distance[v], v) / extent:E2} of the extent, stated {bound / extent:E2}");
                }
            }

        for (int i = 0; i < VertexPaths + targets.Length; ++i) {
            bool vertex = i < VertexPaths; int q = i - VertexPaths, v = vertex ? reached[r.Next(reached.Length)] : nv + q;
            if (vertex && double.IsNaN(g.Distance[v])) continue;
            var at = vertex ? Vector3d.Zero : new Vector3d(bary[3 * q], bary[3 * q + 1], bary[3 * q + 2]);
            int target = vertex ? -1 : ids[targets[q]];
            if (file != null && !vertex) at = FlatTriangles.InRoot(mesh, file, ref target, root, at);       // (rounded, so it can also be a corner)
            PolyhedralGeodesicPath path = vertex ? g.TracePath(v) : g.TracePath(target, at);
            if (path.Status == PolyhedralGeodesicPathStatus.Unreached && truth.State[v] == 2) continue;
            if (path.Status == PolyhedralGeodesicPathStatus.NotComputed) { ++run.PathsNotComputed; continue; }
            if (path.Status == PolyhedralGeodesicPathStatus.TraceFailed) {
                ++run.PathsFailed;
                if (g.Proven && !vertex && truth.State[v] == 0 && Off(path.Distance, v) > bound + rounding) wrong("a point without a path, with a distance that is not a lower limit");
                continue;
            }
            if (path.Status != PolyhedralGeodesicPathStatus.Ok) { wrong("path " + path.Status); continue; }
            ++run.PathsOk;
            spoil?.Path(path);
            string fault = PathFault(file ?? mesh, xyz, fileTri, sources, path, vertex ? v : -1, target, at, extent, largest, out double hi, out double lo);
            if (fault != null) { wrong("path " + fault); continue; }
            if (truth.State[v] != 0) continue;
            ++run.PathsJudged;
            double longer = ((hi - truth.Hi[v]) + (lo - truth.Lo[v])) / extent, room = (bound + rounding) / extent;
            run.WorstPath = Math.Max(run.WorstPath, longer);
            if (longer < -rounding / extent - 1e-20) wrong($"JUDGE: a path on the surface is shorter than the judge's distance by {-longer:E2} of the extent");
            if (longer > room + 1e-9) ++run.PathsLong;
            if (!(longer <= room + PathLimit)) wrong($"path longer than the distance by {longer:E2} of the extent, stated {bound / extent:E2}");
            double beyond = Off(path.Distance, v);
            if (!vertex && Math.Abs(beyond) > bound + rounding + 1e-12 * extent) ++run.PointsBeyond;       // (allowed up to the limit of TracePath, but counted; never too short where the run is proven)
            if (!(beyond >= -bound - rounding - (vertex || g.Proven ? 0 : PathLimit * extent) && beyond <= bound + rounding + (vertex ? 0 : PathLimit * extent))) wrong($"path to a {(vertex ? "vertex" : "point")} with a distance off by {beyond / extent:E2} of the extent, stated {bound / extent:E2}");
        }
        if (file != null) CheckPointsWithoutArea(file, xyz, fileTri, sources, g, extent, largest, r, run, wrong, spoil);
    }

    // a point of a triangle without area is the point of the triangle with an area that it is glued to: the same distance as there, and a path that ends in its own triangle
    static void CheckPointsWithoutArea(DMesh3 file, double[] xyz, int[] fileTri, int[] sources, PolyhedralGeodesicDistance g, double extent, double largest, Random r, Run run, Action<string> wrong, Spoil spoil)
    {
        int[] flat = file.TriangleIndices().Where(t => FlatTriangles.OnOneLine(file, t)).ToArray();
        for (int i = 0; i < Math.Min(PointPathsWithoutArea, flat.Length); ++i) {
            int t = flat[r.Next(flat.Length)]; double u = r.NextDouble(), w = (1 - u) * r.NextDouble(); var at = new Vector3d(u, w, 1 - u - w);
            int glued = FlatTriangles.GluedTo(file, t, at, out Vector3d there); if (glued < 0) { wrong("no triangle with an area beside one without"); continue; }
            PolyhedralGeodesicPath path = g.TracePath(t, at), other = g.TracePath(glued, there); spoil?.Path(path);
            if (path.Status == PolyhedralGeodesicPathStatus.TraceFailed || other.Status == PolyhedralGeodesicPathStatus.TraceFailed) { ++run.PathsFailed; continue; }
            if (path.Status != other.Status) { wrong($"point without area: {path.Status}, beside it {other.Status}"); continue; }
            if (path.Status != PolyhedralGeodesicPathStatus.Ok) continue;
            ++run.PointsWithoutArea;
            string fault = PathFault(file, xyz, fileTri, sources, path, -1, t, at, extent, largest, out _, out _);
            if (fault != null) wrong("path " + fault + " (it ends in a triangle without area)");
            if (!(Math.Abs(path.Distance - other.Distance) <= g.MaxErrorBound + 1e-9 * extent + 1e-15 * largest)) wrong($"point without area: {Math.Abs(path.Distance - other.Distance) / extent:E2} of the extent from the same point beside it");
        }
    }

    // points well inside triangles, next to a corner or an edge (down to 1e-15 of the triangle), and on edges: at most one inside each triangle and one on each edge
    static (int[], double[]) Points(DMesh3 mesh, int[] ids, Random r)
    {
        int nt = ids.Length;
        var targets = new List<int>(); var bary = new List<double>(); var takenEdges = new HashSet<int>();
        foreach (int t in Enumerable.Range(0, PointPaths + PointPathsNearCorners).Select(_ => r.Next(nt)).Distinct()) {
            double u = 0.001 + 0.998 * r.NextDouble(), w = 0.001 + 0.998 * r.NextDouble();
            if (u + w > 0.999) { u = (1 - u) / 2; w = (1 - w) / 2; }
            if (targets.Count >= PointPaths) { u = Math.Pow(10, -1 - 14 * r.NextDouble()); if (r.Next(2) == 0) w = Math.Pow(10, -1 - 14 * r.NextDouble()); else w *= 1 - u; }
            Add(t, u, w);
        }
        for (int i = 0; i < PointPathsOnEdges; ++i) {
            int t = r.Next(nt), k = r.Next(3); double u = r.Next(3) == 0 ? Math.Pow(10, -1 - 14 * r.NextDouble()) : 0.001 + 0.998 * r.NextDouble();
            if (takenEdges.Add(mesh.GetTriEdges(ids[t])[(k + 1) % 3])) Add(t, 0, u, k);       // (the corner k has the weight 0: the edge between the two others)
        }
        void Add(int t, double u, double w, int turn = -1)
        {
            if (turn < 0) turn = r.Next(3);
            var p = new double[3]; p[turn] = u; p[(turn + 1) % 3] = w; p[(turn + 2) % 3] = 1 - u - w; targets.Add(t); bary.AddRange(p);
        }
        return (targets.ToArray(), bary.ToArray());
    }

    // what is wrong with the path itself: its ends, a segment outside the triangle named for it, or the stated positions and length
    static string PathFault(DMesh3 mesh, double[] xyz, int[] tri, int[] sources, PolyhedralGeodesicPath path, int vertex, int triangle, Vector3d at, double extent, double largest, out double hi, out double lo)
    {
        int m = path.Points.Count; hi = lo = 0;
        if (m < 1 || path.Faces.Count != m - 1) return "with a wrong number of triangles";
        var kind = new int[m]; var a = new int[m]; var b = new int[m]; var t = new double[m]; var position = new double[3 * m];
        for (int i = 0; i < m; ++i) {
            SurfacePathPoint p = path.Points[i];
            for (int k = 0; k < 3; ++k) position[3 * i + k] = p.Position[k];
            if (p.Vertex >= 0) a[i] = p.Vertex;
            else if (p.Edge >= 0) { Index2i e = mesh.GetEdgeV(p.Edge); kind[i] = 1; a[i] = e.a; b[i] = e.b; t[i] = p.T; }
            else { kind[i] = 2; a[i] = p.Face; if (i != m - 1 || p.Face != triangle) return "with a point inside a triangle on the way"; }
        }
        if (kind[0] != 0 || a[0] != path.Source || !sources.Contains(a[0])) return "that does not start at its source";
        int corner = vertex >= 0 ? -1 : at.x == 1 ? 0 : at.y == 1 ? 1 : at.z == 1 ? 2 : -1; if (corner >= 0) vertex = tri[3 * triangle + corner];
        if (vertex >= 0 ? kind[m - 1] != 0 || a[m - 1] != vertex : kind[m - 1] != 2) return "that does not end at its target";
        int rc = geodesic_path(xyz, tri.Length / 3, tri, m, kind, a, b, t, new[] { at.x, at.y, at.z }, position, path.Faces.ToArray(), out hi, out lo, out double off);
        if (rc != 0 && rc != 4) return "with a segment outside the triangle named for it";
        if (rc == 4 || !(off <= 1e-9 * extent + 2e-15 * largest)) return "with a position off its edge";
        return Math.Abs(path.Length - hi) <= 1e-9 * extent + m * 4e-16 * largest ? null : "with a wrong Length";
    }
}

/// <summary>
/// The same surface without its triangles whose corners are exactly on one line, for the judge, which can't unfold them. It shares only DMesh3 with the library: a flip of the longest edge splits the neighbour at the
/// middle corner; at a border the triangle is taken away. Mesh is null where that is not possible.
/// </summary>
class FlatTriangles
{
    public int Count; public DMesh3 Mesh; public int[] Root;

    public static FlatTriangles Of(DMesh3 file)
    {
        var res = new FlatTriangles(); int[] flat = file.TriangleIndices().Where(t => OnOneLine(file, t)).ToArray(); res.Count = flat.Length;
        if (flat.Length == 0) return res;
        var m = new DMesh3(file); int[] root = Enumerable.Range(0, file.MaxTriangleID).ToArray(); foreach (int t in flat) root[t] = -1;
        for (bool again = true; again;) {
            again = false;
            foreach (int t in flat) {
                if (!m.IsTriangle(t) || root[t] >= 0) continue;
                Index3i v = m.GetTriangle(t), e = m.GetTriEdges(t); if (m.GetVertex(v.a) == m.GetVertex(v.b) || m.GetVertex(v.b) == m.GetVertex(v.c) || m.GetVertex(v.c) == m.GetVertex(v.a)) return res;     // (two corners at one place: no longest edge, the flips need not end)
                int k = Longest(m, v), across = e[k]; Index2i sides = m.GetEdgeT(across); int o = sides.a == t ? sides.b : sides.a;
                if (o >= 0 && root[o] < 0 && m.GetTriEdges(o)[Longest(m, m.GetTriangle(o))] != across) continue;       // (its neighbour first)
                if (o < 0 ? m.RemoveTriangle(t, false) != MeshResult.Ok : m.FlipEdge(across, out _) != MeshResult.Ok) continue;
                if (o >= 0) root[t] = root[o];
                again = true;
            }
        }
        if (m.TriangleIndices().Any(t => root[t] < 0 || OnOneLine(m, t))) return res;
        res.Mesh = m; res.Root = root;
        return res;
    }

    // the coordinates in its triangle of the file, for a point of the triangle t of m
    public static Vector3d InRoot(DMesh3 m, DMesh3 file, ref int t, int[] root, Vector3d at)
    {
        Index3i v = m.GetTriangle(t); int r = root[t]; Index3i w = file.GetTriangle(r); t = r;
        if (v == w) return at;
        Vector3d a = file.GetVertex(w.a), p = at.x * (m.GetVertex(v.a) - a) + at.y * (m.GetVertex(v.b) - a) + at.z * (m.GetVertex(v.c) - a), b = file.GetVertex(w.b) - a, c = file.GetVertex(w.c) - a, n = b.Cross(c);
        double y = Math.Max(p.Cross(c).Dot(n) / n.LengthSquared, 0), z = Math.Max(b.Cross(p).Dot(n) / n.LengthSquared, 0), sum = Math.Max(y + z, 1);
        return new Vector3d(Math.Max(1 - (y + z) / sum, 0), y / sum, z / sum);
    }

    // across the edges that contain the point, from triangle to triangle up to one with an area. there: the point in it
    public static int GluedTo(DMesh3 file, int start, Vector3d at, out Vector3d there)
    {
        Index3i s = file.GetTriangle(start); Vector3d a = file.GetVertex(s.a), ab = file.GetVertex(s.b) - a, ac = file.GetVertex(s.c) - a, d = ab.Length > ac.Length ? ab : ac;
        double Along(int v) => (file.GetVertex(v) - a).Dot(d) / d.LengthSquared;
        double x = at.y * Along(s.b) + at.z * Along(s.c); there = Vector3d.Zero;
        foreach (int side in new[] { 0, 1 }) {
            int t = start, from = -1;
            for (int steps = 0; steps < file.TriangleCount && t >= 0; ++steps) {
                Index3i v = file.GetTriangle(t), e = file.GetTriEdges(t);
                if (!OnOneLine(file, t)) {
                    int k = Enumerable.Range(0, 3).First(j => e[j] == from); double p = Along(v[k]), q = Along(v[(k + 1) % 3]), f = Math.Clamp((x - p) / (q - p), 0, 1);
                    there[k] = 1 - f; there[(k + 1) % 3] = f; return t;
                }
                int[] on = Enumerable.Range(0, 3).Where(j => (Along(v[j]) - x) * (Along(v[(j + 1) % 3]) - x) <= 0 && e[j] != from).Select(j => e[j]).ToArray();
                if (on.Length == 0) break;
                from = from < 0 ? on[Math.Min(side, on.Length - 1)] : on[0]; Index2i sides = file.GetEdgeT(from); t = sides.a == t ? sides.b : sides.a;
            }
        }
        return -1;
    }

    static int Longest(DMesh3 m, Index3i v) => Enumerable.Range(0, 3).OrderByDescending(k => m.GetVertex(v[k]).DistanceSquared(m.GetVertex(v[(k + 1) % 3]))).First();

    public static bool OnOneLine(DMesh3 m, int t)
    {
        Index3i v = m.GetTriangle(t); Vector3d a = m.GetVertex(v.a), b = m.GetVertex(v.b), c = m.GetVertex(v.c); double size = (b - a).Length * (c - a).Length;
        if ((b - a).Cross(c - a).Length > 1e-12 * size) return false;
        BigInteger[] u = Whole(b), w = Whole(c), o = Whole(a);
        for (int k = 0; k < 3; ++k) { u[k] -= o[k]; w[k] -= o[k]; }
        return u[1] * w[2] == u[2] * w[1] && u[2] * w[0] == u[0] * w[2] && u[0] * w[1] == u[1] * w[0];
    }

    // times 2^1074
    static BigInteger[] Whole(Vector3d p) => Enumerable.Range(0, 3).Select(k => {
        long bits = BitConverter.DoubleToInt64Bits(p[k]); int exponent = (int)(bits >> 52) & 2047; BigInteger x = bits & 0xFFFFFFFFFFFFF;
        if (exponent > 0) x = (x + 0x10000000000000) << (exponent - 1);
        return bits < 0 ? -x : x;
    }).ToArray();
}
