using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;

// The procedural families of the stratified boolean benchmark, phase 2 (docs/internal/design/BOOLEAN_BENCHMARK_STRATIFICATION.md, section 10): the
// strata the real pools lack, each with a scaling knob. Every point is deterministic (the knob alone fixes the mesh) and carries its target
// strata; the pair features must put it there (test_strata_families.py), else the generator has failed.
//
//   synth-strata <root> [--smallest] [--families cluster,hub,dirty,coord,chain,nary]   one case directory per point (A.off, B.off, info.json with the
//                                                                     target strata and, where known, the analytic volumes) and
//                                                                     <root>/cases.jsonl, the compare.py manifest
static class StrataFamilies
{
    // the cluster's cell, relative to the diagonal of the unit box: from 2e-6 the refined patch is clean by NotCleanReason (at 1e-6 its
    // triangles are degenerate by the relative threshold); up to 4e-6 its densest cell of 1e-5 x the union's diagonal holds 25 or more
    // vertices (16 at 5e-6, the threshold)
    internal const double ClusterCell = 2e-6;
    internal static readonly double[] ClusterCells = { 3e-6, 4e-6 };
    internal sealed class Point
    {
        public string Family, Name;
        public DMesh3 A, B;
        public Dictionary<string, string> Target = new Dictionary<string, string>();
        public Dictionary<string, object> Extra = new Dictionary<string, object>();
    }

    // ---------------------------------------------------------------- cluster: a refined patch at the crossing

    // the unit box [0,1]^3 with its top face (z = 1) refined at its centre into a patch of k x k cells of side cell: the top face is a ring
    // of fans from the four outer corners to the patch's boundary, and the patch a grid; outward orientation
    internal static DMesh3 RefinedBox(int k, double cell)
    {
        var m = new DMesh3();
        int b0 = m.AppendVertex(new Vector3d(0, 0, 0)), b1 = m.AppendVertex(new Vector3d(1, 0, 0));
        int b2 = m.AppendVertex(new Vector3d(1, 1, 0)), b3 = m.AppendVertex(new Vector3d(0, 1, 0));
        int c0 = m.AppendVertex(new Vector3d(0, 0, 1)), c1 = m.AppendVertex(new Vector3d(1, 0, 1));
        int c2 = m.AppendVertex(new Vector3d(1, 1, 1)), c3 = m.AppendVertex(new Vector3d(0, 1, 1));
        m.AppendTriangle(b0, b2, b1); m.AppendTriangle(b0, b3, b2);                 // bottom, normal -z
        int[] bot = { b0, b1, b2, b3 }, top = { c0, c1, c2, c3 };
        for (int i = 0; i < 4; ++i) {                                                 // sides, outward
            int j = (i + 1) % 4;
            m.AppendTriangle(bot[i], bot[j], top[j]);
            m.AppendTriangle(bot[i], top[j], top[i]);
        }
        double w = k * cell, lo = 0.5 - w / 2;
        var g = new int[k + 1, k + 1];
        for (int i = 0; i <= k; ++i)
            for (int j = 0; j <= k; ++j)
                g[i, j] = m.AppendVertex(new Vector3d(lo + i * cell, lo + j * cell, 1));
        for (int i = 0; i < k; ++i)
            for (int j = 0; j < k; ++j) {                                             // the patch, normal +z
                m.AppendTriangle(g[i, j], g[i + 1, j], g[i + 1, j + 1]);
                m.AppendTriangle(g[i, j], g[i + 1, j + 1], g[i, j + 1]);
            }
        // the patch boundary, counter-clockwise from (lo, lo), side by side: side s runs from inner corner s to inner corner s + 1
        var sides = new List<int>[4];
        sides[0] = Enumerable.Range(0, k + 1).Select(i => g[i, 0]).ToList();
        sides[1] = Enumerable.Range(0, k + 1).Select(j => g[k, j]).ToList();
        sides[2] = Enumerable.Range(0, k + 1).Select(i => g[k - i, k]).ToList();
        sides[3] = Enumerable.Range(0, k + 1).Select(j => g[0, k - j]).ToList();
        for (int s = 0; s < 4; ++s) {
            List<int> q = sides[s];
            for (int t = 0; t < k; ++t)
                m.AppendTriangle(top[s], q[t + 1], q[t]);                            // the fan from outer corner s
            m.AppendTriangle(top[s], top[(s + 1) % 4], q[k]);                        // and the triangle to the next corner
        }
        return m;
    }

    static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
    {
        var m = new DMesh3();
        for (int i = 0; i < 8; ++i)
            m.AppendVertex(new Vector3d((i & 1) == 0 ? x0 : x1, (i & 2) == 0 ? y0 : y1, (i & 4) == 0 ? z0 : z1));
        int[][] quads = { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };
        foreach (int[] q in quads) {
            m.AppendTriangle(q[0], q[1], q[2]);
            m.AppendTriangle(q[0], q[2], q[3]);
        }
        return m;
    }

    // k cells of side s x diagonal of the unit box; B is a box whose faces x = x0 and y = x0 cross the top face through the patch
    static Point Cluster(int k, double s)
    {
        double cell = s * Math.Sqrt(3), x0 = 0.5 - k * cell / 4;
        var p = new Point { Family = "cluster", Name = $"cluster_k{k}_s{s.ToString("0.##e0", System.Globalization.CultureInfo.InvariantCulture)}", A = RefinedBox(k, cell), B = Box(x0, x0, 0.5, 2, 2, 1.5) };
        double va = 1, vb = (2 - x0) * (2 - x0), vi = (1 - x0) * (1 - x0) * 0.5;
        p.Extra["expected"] = new Dictionary<string, double> { ["union"] = va + vb - vi, ["intersection"] = vi, ["difference"] = va - vi };
        p.Extra["knob"] = new Dictionary<string, object> { ["k"] = k, ["s"] = s };
        p.Target["rounding"] = "micro-cluster-prone";
        p.Target["validity"] = "clean-manifold";        // (a refined patch of too small cells is degenerate by NotCleanReason: not this family)
        return p;
    }

    // ---------------------------------------------------------------- hub: an apex of valence v against a small mesh around it

    // a cone of height 1 over a regular v-gon of radius 1 (base centre fan): the apex and the base centre have valence v
    internal static DMesh3 Cone(int v)
    {
        var m = new DMesh3();
        int apex = m.AppendVertex(new Vector3d(0, 0, 1)), centre = m.AppendVertex(new Vector3d(0, 0, 0));
        var rim = Enumerable.Range(0, v).Select(i => m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / v), Math.Sin(2 * Math.PI * i / v), 0))).ToArray();
        for (int i = 0; i < v; ++i) {
            m.AppendTriangle(apex, rim[i], rim[(i + 1) % v]);
            m.AppendTriangle(centre, rim[(i + 1) % v], rim[i]);
        }
        return m;
    }

    static Point Hub(int v, string around)
    {
        DMesh3 b = around == "box" ? Box(-0.1, -0.1, 0.9, 0.1, 0.1, 1.1)
            : new Sphere3Generator_NormalizedCube() { Radius = 0.1, EdgeVertices = 4 }.Generate().MakeDMesh();
        if (around != "box")
            MeshTransforms.Translate(b, new Vector3d(0, 0, 1));
        var p = new Point { Family = "hub", Name = $"hub_v{v}_{around}", A = Cone(v), B = b };
        int ta = p.A.TriangleCount, tb = p.B.TriangleCount;
        p.Extra["knob"] = new Dictionary<string, object> { ["v"] = v, ["around"] = around };
        p.Target["combinatorial"] = v >= 256 ? "high-valence-hub" : "normal";       // (strata.py HUB; 64 is the control below it)
        if (Math.Max(ta, tb) >= 50.0 * Math.Min(ta, tb))
            p.Target["scale"] = "asymmetric";
        return p;
    }

    // ---------------------------------------------------------------- dirty: open inputs (far or crossed) and self-intersecting ones

    // the unit box meshed as a grid of n x n cells per face, with a hole on the face x = side: one triangle (3 boundary edges) or an m x m
    // block of cells at the face's centre (4m boundary edges)
    internal static DMesh3 HoledBox(int n, double side, int edges)
    {
        DMesh3 m = new GridBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)), EdgeVertices = n + 1 }.Generate().MakeDMesh();
        var onFace = m.TriangleIndices().Where(t => {
            Index3i tv = m.GetTriangle(t);
            return m.GetVertex(tv.a).x == side && m.GetVertex(tv.b).x == side && m.GetVertex(tv.c).x == side;
        }).OrderBy(t => t).ToList();
        List<int> remove;
        if (edges == 3) {
            int mid = n / 2;
            remove = onFace.Where(t => Cell(m, t, n) == (mid, mid)).Take(1).ToList();
        } else {
            int b = edges / 4, lo = n / 2 - b / 2;
            remove = onFace.Where(t => { var (i, j) = Cell(m, t, n); return i >= lo && i < lo + b && j >= lo && j < lo + b; }).ToList();
        }
        foreach (int t in remove)
            m.RemoveTriangle(t, bRemoveIsolatedVertices: true);
        return m;
    }

    static (int, int) Cell(DMesh3 m, int t, int n)
    {
        Vector3d c = m.GetTriCentroid(t);
        return ((int)Math.Floor(c.y * n), (int)Math.Floor(c.z * n));
    }

    static Point DirtyOpen(int edges, bool crossed)
    {
        // A: a sphere around (1, 0.5, 0.5): the overlap box is x in [0.55, 1]; the hole of B on the face x = 1 (crossed) or x = 0 (far)
        // (radius 0.45: the overlap box, y and z in [0.05, 0.95], holds the boundary of the largest hole, 12 of the 16 cells wide)
        DMesh3 a = new Sphere3Generator_NormalizedCube() { Radius = 0.45, EdgeVertices = 8 }.Generate().MakeDMesh();
        MeshTransforms.Translate(a, new Vector3d(1, 0.5, 0.5));
        var p = new Point { Family = "dirty", Name = $"dirty_open_h{edges}_{(crossed ? "crossed" : "far")}", A = a, B = HoledBox(16, crossed ? 1 : 0, edges) };
        p.Extra["knob"] = new Dictionary<string, object> { ["h"] = edges, ["placement"] = crossed ? "crossed" : "far" };
        p.Target["validity"] = crossed ? "open-crossed" : "open-far";
        return p;
    }

    static Point DirtySelf(bool near)
    {
        // B: two overlapping unit boxes in one mesh (self-intersecting, closed); A: a box against B's face x = 1.5, exactly (exact-coplanar)
        // or turned by 1e-6 rad about that face's centre (near-coincident: the faces cross at a tiny angle; a parallel gap of an ulp would
        // separate the closed triangle boxes, so the box candidates would not see it)
        DMesh3 b = Box(0, 0, 0, 1, 1, 1);
        MeshEditor.Append(b, Box(0.5, 0.25, 0.25, 1.5, 0.75, 0.75));
        // (A narrower than B's second box: no side face of A in a plane of B, so the only contact is at x = 1.5)
        DMesh3 a = Box(1.5, 0.3, 0.3, 2.5, 0.7, 0.7);
        if (near)
            MeshTransforms.Rotate(a, new Vector3d(1.5, 0.5, 0.5), Quaterniond.AxisAngleR(Vector3d.AxisY, 1e-6));
        var p = new Point { Family = "dirty", Name = $"dirty_self_{(near ? "near" : "exact")}", A = a, B = b };
        p.Extra["knob"] = new Dictionary<string, object> { ["contact"] = near ? "near" : "exact" };
        p.Target["validity"] = "self-intersecting";
        p.Target["contact"] = near ? "near-coincident" : "exact-coplanar";
        return p;
    }

    // ---------------------------------------------------------------- coord: far from the origin and a scale mismatch

    // the box [lo, hi] meshed as a grid of n x n cells per face (the corner coordinates are dyadic multiples of the cell, exact in a double)
    static DMesh3 GridBox(Vector3d lo, Vector3d hi, int n)
    {
        Vector3d c = (lo + hi) * 0.5, h = (hi - lo) * 0.5;
        return new GridBox3Generator() { Box = new Box3d(c, h), EdgeVertices = n + 1 }.Generate().MakeDMesh();
    }

    // far: two boxes of side 1 (a grid of 8 x 8 cells per face, 768 triangles each), the second shifted by (0.5, 0.25, 0.125), both moved by
    // `offset` along all three axes: the placed pair's centre is offset x sqrt(3) from the origin, in units of the diagonal about
    // offset / 1.5 (far from 1e3). The offsets are whole numbers up to 1e12, so every vertex is exact (the ulp of 1e12 is 1.2e-4, the cell 0.125).
    // mismatch: a box of side `ratio` (a grid of 8 x 8 cells) at the origin against a box of side 1 (12 triangles) that pokes 0.25 through its
    // face x = ratio / 2 (whole numbers again), so the diagonals differ by `ratio` (mismatch from 1e3).
    // farmismatch: the mismatch pair moved by `offset` along all axes (UTM-like): the stratum of coordinates is then far-from-origin
    // (the first rule of strata.py) when offset > 1e3 x ratio, and the pair stresses both at once.
    static Point Coord(string kind, double offset, double ratio)
    {
        DMesh3 a, b;
        double va, vb, vi;
        if (kind == "far") {
            a = GridBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 8);
            b = GridBox(new Vector3d(0.5, 0.25, 0.125), new Vector3d(1.5, 1.25, 1.125), 8);
            va = vb = 1; vi = 0.5 * 0.75 * 0.875;
        } else {
            double r2 = ratio / 2;
            a = GridBox(new Vector3d(-r2, -r2, -r2), new Vector3d(r2, r2, r2), 8);
            b = Box(r2 - 0.25, -0.5, -0.5, r2 + 0.75, 0.5, 0.5);
            va = ratio * ratio * ratio; vb = 1; vi = 0.25;
        }
        if (offset != 0) {
            MeshTransforms.Translate(a, new Vector3d(offset, offset, offset));
            MeshTransforms.Translate(b, new Vector3d(offset, offset, offset));
        }
        string tag = (kind == "far" ? $"o{offset:0e0}" : kind == "mismatch" ? $"r{ratio:0e0}" : $"o{offset:0e0}_r{ratio:0e0}").Replace("+", "");
        var p = new Point { Family = "coord", Name = $"coord_{kind}_{tag}", A = a, B = b };
        p.Extra["expected"] = new Dictionary<string, double> { ["union"] = va + vb - vi, ["intersection"] = vi, ["difference"] = va - vi };
        p.Extra["knob"] = new Dictionary<string, object> { ["kind"] = kind, ["offset"] = offset, ["ratio"] = ratio };
        p.Target["coordinates"] = kind == "mismatch" ? "scale-mismatch" : "far-from-origin";
        int ta = a.TriangleCount, tb = b.TriangleCount;
        if (Math.Max(ta, tb) >= 50.0 * Math.Min(ta, tb))
            p.Target["scale"] = "asymmetric";
        p.Target["contact"] = "generic-transverse";
        return p;
    }

    // ---------------------------------------------------------------- chain: depth 5 / 25 / 100

    // a row of boxes, 0.9 apart (the y and z faces of all boxes are exactly coplanar, the x faces overlap by 0.1), united one after the
    // other, then a cube void (edge 0.5) subtracted from the centre of each of the first boxes: `depth` booleans in all, the last
    // an operation on the result of all the earlier ones (an Open Boolean Benchmark request, evaluated at its last result)
    static string Chain(string root, int depth)
    {
        string name = $"chain_d{depth}", dir = Path.GetFullPath(Path.Combine(root, name));
        Directory.CreateDirectory(dir);
        int unions = (depth + 1) / 2, voids = depth - unions;
        var ops = new List<Dictionary<string, object>>();
        int Load(DMesh3 m, string file)
        {
            Program.WriteOFF(m, Path.Combine(dir, file));
            ops.Add(new Dictionary<string, object> { ["op"] = "load-mesh", ["path"] = file, ["name"] = file });
            return ops.Count - 1;
        }
        var boxes = Enumerable.Range(0, unions + 1).Select(i => Load(Box(0.9 * i, 0, 0, 0.9 * i + 1, 1, 1), $"box_{i}.off")).ToList();
        var holes = Enumerable.Range(0, voids).Select(i => Load(Box(0.9 * i + 0.25, 0.25, 0.25, 0.9 * i + 0.75, 0.75, 0.75), $"void_{i}.off")).ToList();
        int current = boxes[0];
        foreach (int bx in boxes.Skip(1)) {
            ops.Add(new Dictionary<string, object> { ["op"] = "boolean-union", ["args"] = new[] { current, bx } });
            current = ops.Count - 1;
        }
        foreach (int v in holes) {
            ops.Add(new Dictionary<string, object> { ["op"] = "boolean-difference", ["args"] = new[] { current, v } });
            current = ops.Count - 1;
        }
        ops[current]["name"] = "result";
        double length = 0.9 * unions + 1, volume = length - voids * 0.125;
        var request = new Dictionary<string, object> {
            ["kind"] = "boolean-benchmark", ["version"] = 1, ["id"] = name, ["system_snapshot"] = new Dictionary<string, object>(),
            ["runs"] = new[] { new Dictionary<string, object> {
                ["case_id"] = name, ["out_format"] = "obj",
                ["bounding_box"] = new Dictionary<string, object> { ["min"] = new[] { 0.0, 0, 0 }, ["max"] = new[] { length, 1, 1 } },
                ["operations"] = ops } } };
        File.WriteAllText(Path.Combine(dir, "request.json"), JsonSerializer.Serialize(request));
        var info = new Dictionary<string, object> {
            ["file"] = name, ["tris"] = 12 * (unions + 1 + voids), ["closed"] = true, ["wclosed"] = true, ["selfint"] = 0,
            ["vA"] = volume, ["vB"] = 0.0, ["booleans"] = depth, ["family"] = "chain", ["knob"] = new Dictionary<string, object> { ["depth"] = depth },
            ["ops"] = new[] { "final" }, ["expected"] = new Dictionary<string, double> { ["final"] = volume } };
        File.WriteAllText(Path.Combine(dir, "info.json"), JsonSerializer.Serialize(info));
        // (the class carries the depth: strata.py takes the operation stratum of a sequence from its class)
        return JsonSerializer.Serialize(new Dictionary<string, object> {
            ["class"] = "strata-proc-chain-" + depth, ["name"] = name, ["sequence"] = dir,
            ["target"] = new Dictionary<string, string> { ["operation"] = depth >= 20 ? "deep-chain" : "short-chain" } });
    }

    // ---------------------------------------------------------------- nary: the union of many operands

    // m x m x m unit cubes, 0.9 apart (every face plane is shared by a layer of cubes: exactly coplanar, and neighbours overlap by 0.1), as
    // m^3 operands united one after the other (m^3 - 1 booleans, an Open Boolean Benchmark request: the other tools can only chain, ours
    // too through this protocol); the union is the cube of side 0.9 (m - 1) + 1
    static string Nary(string root, int m)
    {
        int k = m * m * m;
        string name = $"nary_k{k}", dir = Path.GetFullPath(Path.Combine(root, name));
        Directory.CreateDirectory(dir);
        var ops = new List<Dictionary<string, object>>();
        var loads = new List<int>();
        for (int i = 0; i < m; ++i) for (int j = 0; j < m; ++j) for (int l = 0; l < m; ++l) {
            string file = $"cube_{i}_{j}_{l}.off";
            Program.WriteOFF(Box(0.9 * i, 0.9 * j, 0.9 * l, 0.9 * i + 1, 0.9 * j + 1, 0.9 * l + 1), Path.Combine(dir, file));
            ops.Add(new Dictionary<string, object> { ["op"] = "load-mesh", ["path"] = file, ["name"] = file });
            loads.Add(ops.Count - 1);
        }
        int current = loads[0];
        foreach (int c in loads.Skip(1)) {
            ops.Add(new Dictionary<string, object> { ["op"] = "boolean-union", ["args"] = new[] { current, c } });
            current = ops.Count - 1;
        }
        ops[current]["name"] = "result";
        double side = 0.9 * (m - 1) + 1, volume = side * side * side;
        var request = new Dictionary<string, object> {
            ["kind"] = "boolean-benchmark", ["version"] = 1, ["id"] = name, ["system_snapshot"] = new Dictionary<string, object>(),
            ["runs"] = new[] { new Dictionary<string, object> {
                ["case_id"] = name, ["out_format"] = "obj",
                ["bounding_box"] = new Dictionary<string, object> { ["min"] = new[] { 0.0, 0, 0 }, ["max"] = new[] { side, side, side } },
                ["operations"] = ops } } };
        File.WriteAllText(Path.Combine(dir, "request.json"), JsonSerializer.Serialize(request));
        var info = new Dictionary<string, object> {
            ["file"] = name, ["tris"] = 12 * k, ["closed"] = true, ["wclosed"] = true, ["selfint"] = 0,
            ["vA"] = volume, ["vB"] = 0.0, ["booleans"] = k - 1, ["family"] = "nary", ["knob"] = new Dictionary<string, object> { ["operands"] = k },
            ["ops"] = new[] { "final" }, ["expected"] = new Dictionary<string, double> { ["final"] = volume } };
        File.WriteAllText(Path.Combine(dir, "info.json"), JsonSerializer.Serialize(info));
        // (n-ary from 8 operands, strata.py: the class carries the operand count)
        return JsonSerializer.Serialize(new Dictionary<string, object> {
            ["class"] = "strata-proc-nary-" + k, ["name"] = name, ["sequence"] = dir,
            ["target"] = new Dictionary<string, string> { ["operation"] = "n-ary" } });
    }

    // ---------------------------------------------------------------- the points

    internal static IEnumerable<Point> Points(bool smallest, ISet<string> families)
    {
        if (families.Contains("cluster")) {
            var ks = smallest ? new[] { 8 } : new[] { 8, 16, 32, 64 };
            foreach (int k in ks) yield return Cluster(k, ClusterCell);
            if (!smallest) foreach (double s in ClusterCells) yield return Cluster(16, s);
        }
        if (families.Contains("hub")) {
            var vs = smallest ? new[] { 512 } : new[] { 64, 512, 4096, 16384 };
            foreach (int v in vs) {
                yield return Hub(v, "box");
                if (!smallest) yield return Hub(v, "sphere");
            }
        }
        if (families.Contains("dirty")) {
            var hs = smallest ? new[] { 3 } : new[] { 3, 12, 48 };
            foreach (int h in hs) { yield return DirtyOpen(h, false); yield return DirtyOpen(h, true); }
            yield return DirtySelf(false);
            yield return DirtySelf(true);   // (in the smallest set too: the check must see the tilt of the near contact)
        }
    }

    internal static IEnumerable<Point> CoordPoints(bool smallest)
    {
        foreach (double o in smallest ? new[] { 1e8 } : new[] { 1e4, 1e8, 1e12 }) yield return Coord("far", o, 1);
        foreach (double r in smallest ? new[] { 1e3 } : new[] { 1e3, 1e6, 1e9 }) yield return Coord("mismatch", 0, r);
        if (!smallest) {
            // (centre / diagonal is offset / ratio: the offset must pass 1e3 x ratio for the far stratum to hold; 5.6e6 is a UTM northing)
            yield return Coord("farmismatch", 5.6e6, 1e3);
            yield return Coord("farmismatch", 1e10, 1e6);
        }
    }

    internal static readonly int[] ChainDepths = { 5, 25, 100 };
    internal static readonly int[] NaryGrids = { 2, 3, 4, 5 };      // 8, 27, 64, 125 operands

    public static int Write(string[] args)
    {
        string root = Path.GetFullPath(args[0]);
        bool smallest = args.Contains("--smallest");
        int fi = Array.IndexOf(args, "--families");
        var families = new HashSet<string>(fi >= 0 ? args[fi + 1].Split(',') : new[] { "cluster", "hub", "dirty", "coord", "chain", "nary" });
        Directory.CreateDirectory(root);
        var lines = new List<string>();
        foreach (Point p in Points(smallest, families).Concat(families.Contains("coord") ? CoordPoints(smallest) : Enumerable.Empty<Point>())) {
            string dir = Path.Combine(root, p.Name);
            // (notclean: eval reports NotCleanReason of every result, the oracle of the thingi-pairs classes and of the strata)
            var extra = new Dictionary<string, object>(p.Extra) { ["family"] = p.Family, ["target"] = p.Target, ["notclean"] = true };
            Program.WriteCase(p.A, p.B, dir, p.Name, extra);
            lines.Add(JsonSerializer.Serialize(new Dictionary<string, object> {
                ["class"] = "strata-proc-" + p.Family, ["name"] = p.Name, ["case"] = dir, ["target"] = p.Target }));
        }
        if (families.Contains("chain"))
            foreach (int d in smallest ? new[] { 5 } : ChainDepths)
                lines.Add(Chain(root, d));
        if (families.Contains("nary"))
            foreach (int m in smallest ? new[] { 2 } : NaryGrids)
                lines.Add(Nary(root, m));
        File.WriteAllLines(Path.Combine(root, "cases.jsonl"), lines);
        return 0;
    }
}
