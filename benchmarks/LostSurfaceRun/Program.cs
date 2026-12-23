// The lost-surface mark of MeshRobustRepair on real files (#3248). One model per process; README.md says how to run it.
//   LostSurfaceRun <mesh>       one JSON line: shares, counts and times only (no geometry)
//   LostSurfaceRun canary-wall  a unit box with a thin plate above it, grid resolution 48 (expected values: README.md)
//   LostSurfaceRun canary-soup  a sphere as loose triangles, a fifth of them missing, grid resolution 48
//   LostSurfaceRun canary-tube  two boxes, the upper one inside out, joined by a square tube (#3413): half of the surface is lost
//   LostSurfaceRun canary-part  the judge alone: a box with a triangle missing and a closed cube, the cube removed (def: planted result, no repair), and more planted cases
// Arms: "def" the default repair, "grid" the solidify alone at its default resolution. Both with MarkLostSurface.
// The judge does not use the mark or the rule: agree = agreement of result and file at 100000 random points where the file's winding number is within 0.15 of a
// whole number (decided = share of those points; the file is reversed as a whole if its volume is negative); parts_lost = closed parts of the file (also of a file with other, open parts) of which the result keeps less
// than half of the solid inside, by 200 points of its own; vis_lost = share of the visible surface (20000 points, 200 directions) farther from the result than 0.1 % of the diagonal of the
// file's largest part (parts whose boxes meet, the scale of the mark);
// vis_lost_out = the part of vis_lost that lies outside the result's solid (surface that is gone, not covered by a result that bulges over it);
// invented = share of the result's surface farther than ten times that distance from the file's; open_lost = open parts that lost more than half of their visible samples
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
        r["open"] = Number(repair.LostOpenSurfaceShare); r["flags"] = (int)repair.ResultLosses;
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

    // Planted results, the judge alone, a file with an open part and a closed cube: 1 a box with a triangle missing, the cube (0.6 % of the surface) removed, so that
    // only the count of the parts shows it; 2 one large triangle close to a cube, the cube removed; 3 the same with the cube kept; 4 a cube far smaller than the file
    // (a millionth of its volume and less) removed; 5 a box with a hollow, kept, beside the triangle, and one with a triangle missing: a hollow is no part;
    // 6 four and six tenths of the cube left; 7 two cubes far apart, a sheet close to one removed
    static Dictionary<string, object> PlantedPart()
    {
        DMesh3 cube(double x, double half) { return new TrivialBox3Generator() { Box = new Box3d(new Vector3d(x, 0, 0), new Vector3d(half, half, half)), NoSharedVertices = false }.Generate().MakeDMesh(); }
        DMesh3 open = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(.5, .5, .5)), EdgeVertices = 8, NoSharedVertices = false }.Generate().MakeDMesh();
        open.RemoveTriangle(0);
        var sheet = new DMesh3();
        sheet.AppendTriangle(sheet.AppendVertex(new Vector3d(.7, -15, -15)), sheet.AppendVertex(new Vector3d(.7, 0, 15)), sheet.AppendVertex(new Vector3d(.7, 15, -15)));
        DMesh3 hollow = cube(0, .5), inner = cube(0, .3);
        inner.ReverseOrientation();
        MeshEditor.Append(hollow, inner);
        var row = Planted(open, cube(1, .04), false);
        var r = (Dictionary<string, object>)row["def"];
        r["beside_sheet"] = Lost(Planted(sheet, cube(0, .5), false));
        r["beside_sheet_kept"] = Lost(Planted(sheet, cube(0, .5), true));
        r["tiny"] = Lost(Planted(sheet, cube(0, .05), false));
        r["hollow_kept"] = Lost(Planted(sheet, hollow, true));
        // a sheet 0.4 % of a cube's size above it, and a second cube a hundred sizes away: the empty space between the cubes is no measure of what is gone
        DMesh3 cubes = cube(0, .5), wall = new DMesh3();
        MeshEditor.Append(cubes, cube(100, .5));
        wall.AppendTriangle(wall.AppendVertex(new Vector3d(-.504, -.5, -.5)), wall.AppendVertex(new Vector3d(-.504, .5, -.5)), wall.AppendVertex(new Vector3d(-.504, 0, .5)));
        // the hollow in a box with a triangle missing, kept: neither a part nor lost
        r["hollow_open"] = Lost(Planted(open, inner, true));
        // left out, by reason: a cube with a wall of 0.002, and two cubes that share an edge
        DMesh3 thin = cube(0, .5), wall2 = cube(0, .498), pair = cube(0, .5), other = cube(0, .5);
        wall2.ReverseOrientation();
        MeshEditor.Append(thin, wall2);
        MeshTransforms.Translate(other, new Vector3d(1, 1, 0));
        MeshEditor.Append(pair, other);
        MeshTransforms.Translate(pair, new Vector3d(5, 0, 0));
        var left = (Dictionary<string, object>)Planted(thin, pair, true)["def"];
        r["left_out"] = $"{left["parts"]} judged, {left["parts_thin"]} thin, {left["parts_hollow"]} hollow, {left["parts_joined"]} joined";
        // four and six tenths of the cube are left
        DMesh3 slab(double part) { return new TrivialBox3Generator() { Box = new Box3d(new Vector3d((part - 1) / 2, 0, 0), new Vector3d(part / 2, .5, .5)), NoSharedVertices = false }.Generate().MakeDMesh(); }
        r["left_40"] = Lost(Planted(sheet, cube(0, .5), false, slab(.4)));
        r["left_60"] = Lost(Planted(sheet, cube(0, .5), false, slab(.6)));
        r["far_apart"] = ((Dictionary<string, object>)Planted(cubes, wall, false)["def"])["open_lost"] + " open";
        return row;
    }

    // "<lost> of <judged>, <hollows>"
    static string Lost(Dictionary<string, object> row)
    {
        var r = (Dictionary<string, object>)row["def"];
        return r["parts_lost"] + " of " + r["parts"] + ", " + r["parts_hollow"];
    }

    static Dictionary<string, object> Planted(DMesh3 open, DMesh3 part, bool kept, DMesh3 result = null)
    {
        DMesh3 mesh = new DMesh3(open);
        MeshEditor.Append(mesh, part);
        var judge = new Judge(mesh);
        var r = new Dictionary<string, object>() { ["ms"] = 0, ["apply"] = true, ["path"] = "Planted", ["marked"] = false, ["share"] = 0 };
        judge.Measure(result ?? (kept ? mesh : open), r);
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
    const int SurfacePoints = 20000, VolumePoints = 100000, Rays = 200, PartPoints = 200;
    const double WeldDistance = 1e-8;       // of the diagonal: the largest of MeshAutoRepair
    public bool Closed;             // every part of the file
    public double Decided;
    readonly double diagonal, distance;     // distance: farther from the result than this is gone
    readonly Vector3d[] surface, points;
    readonly bool[] visible, sure, solid;
    // closed parts that are not judged. flat: no solid (fills less than 0.05 % of its own box, or thinner than the weld distance); hollow: the solid is around
    // it, a hollow of another part; unclear: open surface around it takes its solid back (a hollow in a
    // shell with a hole, or a part between several open sheets)
    // thin: a part whose own wall fills less than 5 % of its inside (or overlap with parts of the other direction cancels it).
    // joined: bodies that touch another at a vertex or an edge, or are divided by an inner wall: judged together as one part, so one of them can be missed
    int flatParts, hollowParts, unclearParts, thinParts, joinedParts;
    readonly List<Vector3d[]> parts = new List<Vector3d[]>();       // points in the solid inside each closed part
    readonly int[] openPart;        // the open part of each surface sample, -1 in a closed one
    readonly DMeshAABBTree3 inputTree;

    public Judge(DMesh3 input)
    {
        DMesh3 mesh = new DMesh3(input);
        if (MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x < 0)
            mesh.ReverseOrientation();
        diagonal = mesh.CachedBounds.DiagonalLength;
        List<(DMesh3 mesh, bool open)> all = Components(mesh, out int[] partOf);
        Closed = all.Count > 0 && all.All(c => c.open == false);
        distance = 1e-3 * (all.Count > 0 ? LargestDiagonal(all) : diagonal);
        inputTree = new DMeshAABBTree3(mesh, true);
        inputTree.FastWindingNumber(Vector3d.Zero);
        var rnd = new Random(20261222);
        surface = Samples(mesh, rnd, out Vector3d[] normals, out int[] triangles);
        openPart = triangles.Select(t => partOf[t] >= 0 && all[partOf[t]].open ? partOf[t] : -1).ToArray();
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
        FindParts(all);
    }

    // closed: no edge of one triangle with vertices welded by position. The parts are connected through the welded vertices
    // the parts of a mesh: triangles connected by vertices at the same position. Open: with an edge of only one triangle
    static List<(DMesh3 mesh, bool open)> Components(DMesh3 mesh, out int[] partOf)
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
        var open = new HashSet<int>();
        foreach (var e in edges)
            if (e.Value == 1)
                open.Add(Root(e.Key.a));
        partOf = Enumerable.Repeat(-1, mesh.MaxTriangleID).ToArray();
        var found = new List<(DMesh3 mesh, bool open)>();
        foreach (var group in tris.GroupBy(t => Root(t.a))) {
            var part = new DMesh3();
            foreach (Index4i t in group) {
                Index3i tri = mesh.GetTriangle(t.d);
                part.AppendTriangle(part.AppendVertex(mesh.GetVertex(tri.a)), part.AppendVertex(mesh.GetVertex(tri.b)), part.AppendVertex(mesh.GetVertex(tri.c)));
                partOf[t.d] = found.Count;
            }
            found.Add((part, open.Contains(group.Key)));
        }
        return found;
    }

    // the solid lies outside the part (a hollow), not inside it: just outside most of its triangles. Does not depend on how the file is oriented
    static bool SolidAround(DMesh3 part, DMeshAABBTree3 own, DMeshAABBTree3 closedTree)
    {
        double step = 1e-6 * part.CachedBounds.DiagonalLength;
        int outside = 0, solid = 0;
        foreach (int t in part.TriangleIndices().Where(t => t % Math.Max(1, part.MaxTriangleID / 50) == 0)) {
            Vector3d c = part.GetTriCentroid(t), n = part.GetTriNormal(t);
            Vector3d p = Math.Abs(own.WindingNumber(c + step * n)) < 0.5 ? c + step * n : c - step * n;
            outside++;
            if (Math.Abs(closedTree.WindingNumber(p)) > 0.5)
                solid++;
        }
        return 2 * solid > outside;
    }

    // the pieces of a part that only vertices, or edges of more than two triangles, hold together
    static int Pieces(DMesh3 part)
    {
        var edges = new Dictionary<(Vector3d, Vector3d), List<int>>();
        foreach (int t in part.TriangleIndices())
            for (int j = 0; j < 3; ++j) {
                Vector3d a = part.GetTriVertex(t, j), b = part.GetTriVertex(t, (j + 1) % 3);
                var e = a.x < b.x || (a.x == b.x && (a.y < b.y || (a.y == b.y && a.z < b.z))) ? (a, b) : (b, a);
                if (edges.TryGetValue(e, out List<int> l) == false)
                    edges[e] = l = new List<int>();
                l.Add(t);
            }
        int[] group = Enumerable.Range(0, part.MaxTriangleID).ToArray();
        int Root(int i) {
            while (group[i] != i)
                i = group[i] = group[group[i]];
            return i;
        }
        int n = part.TriangleCount;
        foreach (List<int> l in edges.Values)
            if (l.Count == 2 && Root(l[0]) != Root(l[1])) {
                group[Root(l[0])] = Root(l[1]);
                n--;
            }
        return n;
    }

    static DMeshAABBTree3 TreeOfClosed(List<(DMesh3 mesh, bool open)> all)
    {
        var closed = new DMesh3();
        foreach (var c in all)
            if (c.open == false)
                MeshEditor.Append(closed, c.mesh);
        if (closed.TriangleCount == 0)
            return null;
        var tree = new DMeshAABBTree3(closed, true);
        tree.FastWindingNumber(Vector3d.Zero);
        return tree;
    }

    // the scale of the mark: the diagonal of the largest group of parts whose boxes (0.1 % larger) meet, so that empty space between parts does not count
    static double LargestDiagonal(List<(DMesh3 mesh, bool open)> all)
    {
        AxisAlignedBox3d[] boxes = all.Select(c => c.mesh.CachedBounds).ToArray();
        AxisAlignedBox3d[] wide = boxes.Select(b => { b.Expand(1e-3 * b.DiagonalLength); return b; }).ToArray();
        int[] group = Enumerable.Range(0, boxes.Length).ToArray(), order = group.OrderBy(i => wide[i].Min.x).ToArray();
        int Root(int i) {
            while (group[i] != i)
                i = group[i] = group[group[i]];
            return i;
        }
        for (int i = 0; i < order.Length; ++i)
            for (int j = i + 1; j < order.Length && wide[order[j]].Min.x <= wide[order[i]].Max.x; ++j)
                if (wide[order[i]].Intersects(wide[order[j]]))
                    group[Root(order[i])] = Root(order[j]);
        return Enumerable.Range(0, boxes.Length).GroupBy(Root).Max(g => {
            AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
            foreach (int i in g)
                b.Contain(boxes[i]);
            return b.DiagonalLength;
        });
    }

    // Each closed part by its own points: drawn in its own box and inside by its own winding number, so neither the size of the file nor an open sheet beside
    // the part decides whether it is judged
    void FindParts(List<(DMesh3 mesh, bool open)> all)
    {
        DMeshAABBTree3 closedTree = TreeOfClosed(all);
        var rnd = new Random(20261223);
        foreach (var c in all) {
            if (c.open)
                continue;
            joinedParts += Pieces(c.mesh) - 1;
            var tree = new DMeshAABBTree3(c.mesh, true);
            tree.FastWindingNumber(Vector3d.Zero);
            AxisAlignedBox3d box = c.mesh.CachedBounds;
            var inside = new List<Vector3d>();
            int drawn = 0;
            while (inside.Count < PartPoints && drawn < 100 * PartPoints) {
                var p = new Vector3d[PartPoints];
                for (int i = 0; i < p.Length; ++i)
                    p[i] = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                var isIn = new bool[p.Length];
                gParallel.ForEach(Interval1i.Range(p.Length), i => { isIn[i] = Math.Abs(tree.FastWindingNumber(p[i])) > 0.5; });
                inside.AddRange(p.Where((x, i) => isIn[i]));
                drawn += p.Length;
            }
            // a solid thinner than the distance within which the repair welds vertices is a sheet to it
            double thickness = 2 * box.Volume * inside.Count / drawn / c.mesh.TriangleIndices().Sum(t => c.mesh.GetTriArea(t));
            if (inside.Count < 10 || !(thickness > WeldDistance * diagonal)) {
                flatParts++;
                continue;
            }
            // solid in the file: by the closed parts together (a hollow is not), and not taken back by the open ones (a hollow in a shell with a hole).
            // A single open sheet changes the number by at most a half, so it takes nothing back
            Vector3d[] solidHere = inside.Where(p => Math.Abs(closedTree.FastWindingNumber(p)) > 0.5).ToArray();
            Vector3d[] kept = solidHere.Where(p => Math.Abs(inputTree.FastWindingNumber(p)) > 0.45).ToArray();
            if (20 * kept.Length >= inside.Count)
                parts.Add(kept);
            else if (20 * solidHere.Length >= inside.Count)
                unclearParts++;
            else if (SolidAround(c.mesh, tree, closedTree))
                hollowParts++;
            else
                thinParts++;
        }
    }

    static Vector3d[] Samples(DMesh3 mesh, Random rnd, out Vector3d[] normals, out int[] triangles)
    {
        int[] ids = mesh.TriangleIndices().ToArray();
        var sums = new double[ids.Length];
        double area = 0;
        for (int i = 0; i < ids.Length; ++i)
            sums[i] = area += mesh.GetTriArea(ids[i]);
        var points = new Vector3d[SurfacePoints];
        normals = new Vector3d[SurfacePoints];
        triangles = new int[SurfacePoints];
        for (int i = 0; i < SurfacePoints; ++i) {
            int k = Array.BinarySearch(sums, rnd.NextDouble() * area);
            int t = triangles[i] = ids[Math.Min(k < 0 ? ~k : k, ids.Length - 1)];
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
    void CountParts(Dictionary<string, object> r)
    {
        r["parts"] = parts.Count;
        r["parts_flat"] = flatParts;
        r["parts_hollow"] = hollowParts;
        r["parts_unclear"] = unclearParts;
        r["parts_thin"] = thinParts;
        r["parts_joined"] = joinedParts;
    }

    public void MeasureNothing(Dictionary<string, object> r)
    {
        r["vis_lost"] = r["vis_lost_out"] = r["all_lost"] = 1;
        r["agree"] = 0;
        CountParts(r);
        r["parts_lost"] = parts.Count;
    }

    public void Measure(DMesh3 result, Dictionary<string, object> r)
    {
        var tree = new DMeshAABBTree3(result, true);
        tree.FastWindingNumber(Vector3d.Zero);
        r["vis_lost"] = Program.Number(ShareFarther(surface, visible, tree, distance));
        var gone = new bool[SurfacePoints];
        gParallel.ForEach(Interval1i.Range(SurfacePoints), i => {
            tree.FindNearestTriangle(surface[i], out double d2);
            gone[i] = visible[i] && Math.Sqrt(d2) > distance && tree.WindingNumber(surface[i]) < 0.5;     // (exact: the fast one is off near the surface)
        });
        r["vis_lost_out"] = Program.Number(gone.Count(b => b) / (double)visible.Count(b => b));
        r["all_lost"] = Program.Number(ShareFarther(surface, null, tree, distance));
        r["invented"] = Program.Number(ShareFarther(Samples(result, new Random(1), out _, out _), null, inputTree, 10 * distance));
        var inside = new bool[VolumePoints];
        gParallel.ForEach(Interval1i.Range(VolumePoints), i => { inside[i] = tree.FastWindingNumber(points[i]) > 0.5; });
        int both = 0, any = 0;
        for (int i = 0; i < VolumePoints; ++i)
            if (sure[i]) {
                if (solid[i] && inside[i]) both++;
                if (solid[i] || inside[i]) any++;
            }
        r["agree"] = any == 0 ? null : Program.Number((double)both / any);
        CountParts(r);
        r["parts_lost"] = parts.Count(p => 2 * p.Count(x => tree.FastWindingNumber(x) > 0.5) < p.Length);
        // (open parts of at least 10 visible samples, for information: the mark promises nothing below 1 % of the surface)
        r["open_lost"] = Enumerable.Range(0, SurfacePoints).Where(i => visible[i] && openPart[i] >= 0).GroupBy(i => openPart[i]).Count(g => g.Count() >= 10 && 2 * g.Count(i => gone[i]) > g.Count());
    }
}
