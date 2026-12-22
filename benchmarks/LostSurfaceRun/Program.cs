// The lost-surface mark of MeshRobustRepair on real files (#3248). One model per process; README.md says how to run it.
//   LostSurfaceRun <mesh>       one JSON line: shares, counts and times only (no geometry)
//   LostSurfaceRun canary-wall  a unit box with a thin plate above it, grid resolution 48 (expected values: README.md)
//   LostSurfaceRun canary-soup  a sphere as loose triangles, a fifth of them missing, grid resolution 48
//   LostSurfaceRun canary-tube  two boxes, the upper one inside out, joined by a square tube (#3413): half of the surface is lost
//   LostSurfaceRun canary-part  the judge alone: a box with a triangle missing and a closed cube, the cube removed (def: planted result, no repair)
// Arms: "def" the default repair, "grid" the solidify alone at its default resolution. Both with MarkLostSurface.
// The judge does not use the mark or the rule: agree = agreement of result and file at 100000 random points where the file's winding number is within 0.15 of a
// whole number (decided = share of those points; the file is reversed as a whole if its volume is negative); parts_lost = closed parts of the file (also of a file with other, open parts) of which the result keeps less
// than half of the solid inside; vis_lost = share of the visible surface (20000 points, 200 directions) farther than 0.1 % of the diagonal from the result;
// vis_lost_out = the part of vis_lost that lies outside the result's solid (surface that is gone, not covered by a result that bulges over it);
// invented = share of the result's surface farther than 1 % of the diagonal from the file's
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

static class Program
{
    static bool coarse;

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        if (args.Length != 1) {
            Console.Error.WriteLine("usage: LostSurfaceRun <mesh>|canary-wall|canary-soup|canary-tube|canary-part");
            return 1;
        }
        var row = new Dictionary<string, object>();
        try {
            if (args[0] == "canary-part") {
                Console.WriteLine(JsonSerializer.Serialize(PlantedPart()));
                return 0;
            }
            DMesh3 mesh = args[0] == "canary-wall" ? Wall() : args[0] == "canary-soup" ? Soup() : args[0] == "canary-tube" ? Tube() : Load(args[0]);
            coarse = args[0].StartsWith("canary-");
            if (mesh == null || mesh.TriangleCount == 0) {
                row["verdict"] = "load-failed";
            } else {
                var judge = new Judge(mesh);
                row["tris_in"] = mesh.TriangleCount;
                row["closed"] = judge.Closed;
                row["decided"] = Math.Round(judge.Decided, 4);
                foreach (string arm in new string[] { "def", "grid" })
                    row[arm] = Arm(mesh, arm, judge);
                row["verdict"] = "done";
            }
        } catch (Exception e) {
            row["verdict"] = "exception";
            row["error"] = e.GetType().Name;
        }
        Console.WriteLine(JsonSerializer.Serialize(row));
        return 0;
    }

    static Dictionary<string, object> Arm(DMesh3 mesh, string arm, Judge judge)
    {
        var r = new Dictionary<string, object>();
        var repair = new MeshRobustRepair(new DMesh3(mesh)) { MarkLostSurface = true };
        if (arm == "grid") {
            repair.RepairF = m => new DMesh3();
            repair.ExactResolve = repair.AlphaWrapFallback = repair.CheckLostComponents = false;
            repair.MinVolumeIoU = 0;
        }
        if (coarse) {
            repair.SolidifyResolution = 48;
            repair.WrapRelativeAlpha = 20;
        }
        var sw = Stopwatch.StartNew();
        bool ok = repair.Apply();
        r["ms"] = sw.ElapsedMilliseconds;
        Console.Error.WriteLine("arm_done " + arm + " ms=" + sw.ElapsedMilliseconds);
        r["apply"] = ok;
        r["path"] = repair.ResultPath.ToString();
        r["marked"] = (repair.ResultLosses & MeshRobustRepair.Losses.OuterSurface) != 0;
        r["share"] = Number(repair.LostSurfaceShare);
        foreach (string phase in new string[] { "lost_surface" })
            if (repair.PhaseMilliseconds.TryGetValue(phase, out long ms))
                r["ms_" + phase] = ms;
        r["tris_out"] = repair.Mesh.TriangleCount;
        if (repair.Mesh.TriangleCount > 0 && repair.ResultPath != MeshRobustRepair.ResultPaths.None) {
            r["not_clean"] = MeshRobustRepair.NotCleanReason(repair.Mesh, true) != "";
            judge.Measure(repair.Mesh, r);
        } else if (ok) {
            judge.MeasureNothing(r);
        }
        return r;
    }

    internal static object Number(double x) { return double.IsNaN(x) || double.IsInfinity(x) ? null : (object)Math.Round(x, 5); }

    // a file with an open part, and a result without its closed part (0.6 % of the surface, so that only the count of the parts shows it)
    static Dictionary<string, object> PlantedPart()
    {
        DMesh3 open = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(.5, .5, .5)), EdgeVertices = 8, NoSharedVertices = false }.Generate().MakeDMesh();
        open.RemoveTriangle(0);
        var mesh = new DMesh3(open);
        MeshEditor.Append(mesh, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(1, 0, 0), new Vector3d(.04, .04, .04)), NoSharedVertices = false }.Generate().MakeDMesh());
        var judge = new Judge(mesh);
        var r = new Dictionary<string, object>() { ["ms"] = 0, ["apply"] = true, ["path"] = "Planted", ["marked"] = false, ["share"] = 0 };
        judge.Measure(open, r);
        return new Dictionary<string, object>() { ["tris_in"] = mesh.TriangleCount, ["closed"] = judge.Closed, ["decided"] = Math.Round(judge.Decided, 4), ["def"] = r, ["grid"] = r, ["verdict"] = "done" };
    }

    static DMesh3 Wall()
    {
        DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(.5, .5, .5), new Vector3d(.5, .5, .5)) }.Generate().MakeDMesh();
        MeshEditor.Append(m, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(.5, .5, 1.042), new Vector3d(.5, .5, .002)) }.Generate().MakeDMesh());
        return m;
    }

    static DMesh3 Soup()
    {
        DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 4 }.Generate().MakeDMesh();
        var rnd = new Random(1);
        var m = new DMesh3();
        foreach (int t in sphere.TriangleIndices()) {
            if (rnd.NextDouble() < 0.2)
                continue;
            rnd.NextDouble();
            Index3i tri = sphere.GetTriangle(t);
            m.AppendTriangle(m.AppendVertex(sphere.GetVertex(tri.a)), m.AppendVertex(sphere.GetVertex(tri.b)), m.AppendVertex(sphere.GetVertex(tri.c)));
        }
        return m;
    }

    // the reproducer of #3413 (388 triangles, closed, one component): flat boxes 0.05 apart, the upper one inside out, joined by a square tube through both
    static DMesh3 Tube()
    {
        const int n = 4;
        const double height = 0.25, top = 0.3;
        var m = new DMesh3();
        bool inward = false;
        var ids = new Dictionary<Vector3d, int>();
        int V(Vector3d p) { return ids.TryGetValue(p, out int i) ? i : ids[p] = m.AppendVertex(p); }
        void Quad(Vector3d a, Vector3d b, Vector3d c, Vector3d d) {
            int i = V(a), j = V(b), k = V(c), l = V(d);
            m.AppendTriangle(i, inward ? k : j, inward ? j : k);
            m.AppendTriangle(i, inward ? l : k, inward ? k : l);
        }
        // a grid over o, o + u, o + v (normal u x v), hole: without the cell (1, 1)
        void Face(Vector3d o, Vector3d u, Vector3d v, bool hole) {
            Vector3d P(int i, int j) { return o + u * ((double)i / n) + v * ((double)j / n); }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                    if ((hole && i == 1 && j == 1) == false)
                        Quad(P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1));
        }
        void Box(double z) {
            Vector3d x = Vector3d.AxisX, y = Vector3d.AxisY, h = height * Vector3d.AxisZ, o = z * Vector3d.AxisZ;
            Face(o, y, x, false);
            Face(o + h, x, y, true);
            Face(o, x, h, false);
            Face(o + y, h, x, false);
            Face(o, h, y, false);
            Face(o + x, y, h, false);
        }
        Box(0);
        inward = true;
        Box(top);
        inward = false;
        var c = new Vector3d[] { new Vector3d(0.25, 0.25, height), new Vector3d(0.5, 0.25, height), new Vector3d(0.5, 0.5, height), new Vector3d(0.25, 0.5, height) };
        for (int k = 0; k < 4; ++k) {
            Vector3d p = c[k], q = c[(k + 1) % 4];
            Quad(p, q, q + top * Vector3d.AxisZ, p + top * Vector3d.AxisZ);
        }
        return m;
    }

    // all meshes of the file as one, centred and with extent 1 (web files come in any unit)
    static DMesh3 Load(string path)
    {
        var builder = new DMesh3Builder();
        if (StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder).code != IOCode.Ok || builder.Meshes.Count == 0)
            return null;
        var all = new DMesh3();
        foreach (DMesh3 m in builder.Meshes)
            MeshEditor.Append(all, m);
        AxisAlignedBox3d box = all.GetBounds();
        double s = 1.0 / box.MaxDim;
        if (!(s > 0 && s < double.PositiveInfinity))
            return null;
        foreach (int v in all.VertexIndices())
            all.SetVertex(v, (all.GetVertex(v) - box.Center) * s);
        return all;
    }
}

sealed class Judge
{
    const int SurfacePoints = 20000, VolumePoints = 100000, Rays = 200;
    public bool Closed;             // every part of the file
    public double Decided;
    readonly double diagonal;
    readonly Vector3d[] surface, points;
    readonly bool[] visible, sure, solid;
    int smallParts;                 // closed parts with fewer than 10 of the points inside: not judged
    readonly List<int[]> parts = new List<int[]>();       // the points in the solid inside each closed part
    readonly DMeshAABBTree3 inputTree;

    public Judge(DMesh3 input)
    {
        DMesh3 mesh = new DMesh3(input);
        if (MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x < 0)
            mesh.ReverseOrientation();
        diagonal = mesh.CachedBounds.DiagonalLength;
        inputTree = new DMeshAABBTree3(mesh, true);
        inputTree.FastWindingNumber(Vector3d.Zero);
        var rnd = new Random(20261222);
        surface = Samples(mesh, rnd, out Vector3d[] normals);
        var rays = new Vector3d[Rays];
        for (int i = 0; i < Rays; ++i) {
            double z = 2 * rnd.NextDouble() - 1, a = MathUtil.TwoPI * rnd.NextDouble(), s = Math.Sqrt(1 - z * z);
            rays[i] = new Vector3d(s * Math.Cos(a), s * Math.Sin(a), z);
        }
        visible = new bool[surface.Length];
        gParallel.ForEach(Interval1i.Range(surface.Length), i => {
            foreach (Vector3d d in rays) {
                double side = d.Dot(normals[i]);
                if (Math.Abs(side) > 0.02 && inputTree.FindNearestHitTriangle(new Ray3d(surface[i] + (side > 0 ? 1e-6 : -1e-6) * diagonal * normals[i], d)) == DMesh3.InvalidID) {
                    visible[i] = true;
                    return;
                }
            }
        });
        AxisAlignedBox3d box = mesh.CachedBounds;
        box.Expand(0.01 * diagonal);
        points = new Vector3d[VolumePoints];
        for (int i = 0; i < VolumePoints; ++i)
            points[i] = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
        sure = new bool[VolumePoints];
        solid = new bool[VolumePoints];
        gParallel.ForEach(Interval1i.Range(VolumePoints), i => {
            double w = inputTree.FastWindingNumber(points[i]);
            sure[i] = Math.Abs(w - Math.Round(w)) <= 0.15;
            solid[i] = Math.Abs(w) >= 0.5;
        });
        Decided = sure.Count(b => b) / (double)VolumePoints;
        FindParts(mesh);
    }

    // closed: no edge of one triangle with vertices welded by position. The parts are connected through the welded vertices
    void FindParts(DMesh3 mesh)
    {
        var ids = new Dictionary<Vector3d, int>();
        var parent = new List<int>();
        int Id(int v) {
            Vector3d p = mesh.GetVertex(v);
            if (ids.TryGetValue(p, out int i) == false) {
                ids[p] = i = parent.Count;
                parent.Add(i);
            }
            return i;
        }
        int Root(int i) {
            while (parent[i] != i)
                i = parent[i] = parent[parent[i]];
            return i;
        }
        var edges = new Dictionary<Index2i, int>();
        var tris = new List<Index4i>();
        foreach (int t in mesh.TriangleIndices()) {
            Index3i tri = mesh.GetTriangle(t);
            var w = new Index3i(Id(tri.a), Id(tri.b), Id(tri.c));
            if (w.a == w.b || w.b == w.c || w.c == w.a)
                continue;
            tris.Add(new Index4i(w.a, w.b, w.c, t));
            for (int j = 0; j < 3; ++j) {
                int a = w[j], b = w[(j + 1) % 3];
                var e = new Index2i(Math.Min(a, b), Math.Max(a, b));
                edges[e] = edges.TryGetValue(e, out int n) ? n + 1 : 1;
                parent[Root(a)] = Root(b);
            }
        }
        Closed = tris.Count > 0 && edges.Values.All(n => n > 1);
        var open = new HashSet<int>();
        foreach (var e in edges)
            if (e.Value == 1)
                open.Add(Root(e.Key.a));
        foreach (var group in tris.GroupBy(t => Root(t.a))) {
            if (open.Contains(group.Key))
                continue;
            var part = new DMesh3();
            foreach (Index4i t in group) {
                Index3i tri = mesh.GetTriangle(t.d);
                part.AppendTriangle(part.AppendVertex(mesh.GetVertex(tri.a)), part.AppendVertex(mesh.GetVertex(tri.b)), part.AppendVertex(mesh.GetVertex(tri.c)));
            }
            var tree = new DMeshAABBTree3(part, true);
            AxisAlignedBox3d box = part.CachedBounds;
            int[] inside = Enumerable.Range(0, VolumePoints).Where(i => sure[i] && solid[i] && box.Contains(points[i]) && Math.Abs(tree.FastWindingNumber(points[i])) > 0.5).ToArray();
            if (inside.Length >= 10)
                parts.Add(inside);
            else
                smallParts++;
        }
    }

    static Vector3d[] Samples(DMesh3 mesh, Random rnd, out Vector3d[] normals)
    {
        int[] ids = mesh.TriangleIndices().ToArray();
        var sums = new double[ids.Length];
        double area = 0;
        for (int i = 0; i < ids.Length; ++i)
            sums[i] = area += mesh.GetTriArea(ids[i]);
        var points = new Vector3d[SurfacePoints];
        normals = new Vector3d[SurfacePoints];
        for (int i = 0; i < SurfacePoints; ++i) {
            int k = Array.BinarySearch(sums, rnd.NextDouble() * area);
            int t = ids[Math.Min(k < 0 ? ~k : k, ids.Length - 1)];
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(t, ref a, ref b, ref c);
            double x = Math.Sqrt(rnd.NextDouble()), y = rnd.NextDouble();
            points[i] = (1 - x) * a + x * (1 - y) * b + x * y * c;
            normals[i] = MathUtil.Normal(ref a, ref b, ref c);
        }
        return points;
    }

    static double ShareFarther(Vector3d[] from, bool[] of, DMeshAABBTree3 tree, double limit)
    {
        var far = new bool[from.Length];
        gParallel.ForEach(Interval1i.Range(from.Length), i => {
            tree.FindNearestTriangle(from[i], out double d2);
            far[i] = Math.Sqrt(d2) > limit;
        });
        int n = 0, k = 0;
        for (int i = 0; i < from.Length; ++i)
            if (of == null || of[i]) {
                n++;
                if (far[i]) k++;
            }
        return n == 0 ? double.NaN : (double)k / n;
    }

    // a successful repair without a triangle: everything is gone
    public void MeasureNothing(Dictionary<string, object> r)
    {
        r["vis_lost"] = r["vis_lost_out"] = r["all_lost"] = 1;
        r["agree"] = 0;
        r["parts"] = r["parts_lost"] = parts.Count;
        r["parts_small"] = smallParts;
    }

    public void Measure(DMesh3 result, Dictionary<string, object> r)
    {
        var tree = new DMeshAABBTree3(result, true);
        tree.FastWindingNumber(Vector3d.Zero);
        r["vis_lost"] = Program.Number(ShareFarther(surface, visible, tree, 1e-3 * diagonal));
        var gone = new bool[SurfacePoints];
        gParallel.ForEach(Interval1i.Range(SurfacePoints), i => {
            tree.FindNearestTriangle(surface[i], out double d2);
            gone[i] = visible[i] && Math.Sqrt(d2) > 1e-3 * diagonal && tree.WindingNumber(surface[i]) < 0.5;     // (exact: the fast one is off near the surface)
        });
        r["vis_lost_out"] = Program.Number(gone.Count(b => b) / (double)visible.Count(b => b));
        r["all_lost"] = Program.Number(ShareFarther(surface, null, tree, 1e-3 * diagonal));
        r["invented"] = Program.Number(ShareFarther(Samples(result, new Random(1), out _), null, inputTree, 1e-2 * diagonal));
        var inside = new bool[VolumePoints];
        gParallel.ForEach(Interval1i.Range(VolumePoints), i => { inside[i] = tree.FastWindingNumber(points[i]) > 0.5; });
        int both = 0, any = 0;
        for (int i = 0; i < VolumePoints; ++i)
            if (sure[i]) {
                if (solid[i] && inside[i]) both++;
                if (solid[i] || inside[i]) any++;
            }
        r["agree"] = any == 0 ? null : Program.Number((double)both / any);
        r["parts"] = parts.Count;
        r["parts_small"] = smallParts;
        r["parts_lost"] = parts.Count(p => 2 * p.Count(i => inside[i]) < p.Length);
    }
}
