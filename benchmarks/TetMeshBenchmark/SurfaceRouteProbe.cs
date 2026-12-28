using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using g3;
using gs;

// #3297: tets with a given closed surface as the boundary (no alpha wrap around it): split in-plane to a target edge length, make it
// Delaunay conforming (TetFeatureSurface.Recover), refine (Stage-1 Refiner), improve (TetMeshImprover, boundary kept).
//   surface <mesh|cube|slot> <id> <h: diagonal / h> [wrapAlpha]
// Without wrapAlpha the surface is the input (experiment C); with it, the alpha wrap at offset diagonal / 10000 reduced within
// diagonal / 1000 (experiment A). One CSV row per process (surfaceheader).
static class SurfaceRouteProbe
{
    public const string Header = "id,arm,h,status,input_tris,surface_tris,recovery_steiner,recovery_flips,tets,time_s,drift,out_surf_rel,in_surf_rel,mindih_worst,mindih_p1,note";

    public static int Run(string[] args)
    {
        var inv = CultureInfo.InvariantCulture;
        string file = args[1], id = args[2];
        double hDiv = double.Parse(args[3], inv), wrapAlpha = args.Length > 4 ? double.Parse(args[4], inv) : 0;
        string F(double x) => x.ToString("G6", inv);
        DMesh3 input = file == "cube" || file == "slot" ? Procedural(file) : Weld(StandardMeshReader.ReadMergedMesh(file));
        double diag = input.CachedBounds.DiagonalLength;
        string arm = wrapAlpha > 0 ? "A" + F(wrapAlpha) : "C";
        var sw = Stopwatch.StartNew();
        int surfTris = 0, steiner = 0, flips = 0;
        void Row(string status, string rest, string note) =>
            Console.WriteLine(string.Join(",", id, arm, F(hDiv), status, input.TriangleCount, surfTris, steiner, flips, rest, note.Replace(',', ';')));

        DMesh3 surface;
        if (wrapAlpha > 0) {
            var wrap = new MeshAlphaWrap(input) { RelativeAlpha = wrapAlpha, RelativeOffset = 10000 };
            wrap.Compute();
            if (wrap.Result == null) { Row("WRAP_" + wrap.Status, ",,,,,", ""); return 0; }
            surface = new DMesh3(wrap.Result, true);
            new Reducer(surface) { MaxDeviation = diag / 1000, MaxDeviationTwoSided = true }.ReduceToTriangleCount(12);
        } else
            surface = new DMesh3(input, true);
        string bad = MeshRobustRepair.NotCleanReason(surface);
        if (bad != "") { surfTris = surface.TriangleCount; Row("SURFACE_NOT_CLEAN", ",,,,,", bad); return 0; }

        Split(surface, diag / hDiv);
        surfTris = surface.TriangleCount;
        double floor = diag / 20000;
        TetFeatureSurface r = TetFeatureSurface.Recover(surface, floor, 10 * surface.VertexCount + 10000, () => false);
        if (r == null) { Row("RECOVERY_FAILED", ",,,,,", TetFeatureSurface.LastFailure ?? ""); return 0; }
        steiner = r.Steiner; flips = r.Flips; surfTris = surface.TriangleCount;
        var refiner = new MeshTetrahedralization.Refiner(r.Dt, floor, 2, 0, 10, 2000000, () => false) { TrialLimit = 48.0 * r.Dt.VertexCount + 2000 };
        var st = refiner.Run();
        var imp = new TetMeshImprover(refiner.Extract()) { TargetDegrees = 10, Contraction = true, Insertion = true, MaxPasses = 50, RescuePasses = 150, RescueCompoundPasses = 4, RescueCompoundMaxBadTets = 4 };
        imp.Run();
        TetMesh3 tets = imp.Result();
        double secs = sw.Elapsed.TotalSeconds;

        var fid = TetMeshFidelity.Measure(tets, input);
        DMesh3 boundary = tets.ToSurfaceMesh();
        double Dist(DMesh3 a, DMesh3 b)
        {
            var d = new MeshDeviation(a, b) { Sign = MeshDeviation.Signs.Unsigned, ComputeCertifiedBound = true, CertifiedTolerance = 1e-4 * diag };
            return d.Compute() ? d.HausdorffUpperBound / diag : double.NaN;
        }
        var q = TetMeshQuality.Measure(tets);
        Row(st.ToString(), string.Join(",", tets.Tets.Count, F(secs), F(fid.VolumeDrift), F(Dist(boundary, input)), F(Dist(input, boundary)),
            F(q.MinDihedral.Worst), F(q.MinDihedral.Worst1Percent)), "");
        return 0;
    }

    // tetfile <tets> <mesh> <id>: the exact CDT's inside cells (TetCdtReference, G3_EXPORT) rounded to doubles, improved with the boundary faces
    // kept (TetMeshImprover: flips, smoothing, splits, contractions). The same columns as `surface`; steiner is 0 here.
    public static int RunTetFile(string[] args)
    {
        var inv = CultureInfo.InvariantCulture;
        string F(double x) => x.ToString("G6", inv);
        string id = args[3];
        DMesh3 input = Weld(StandardMeshReader.ReadMergedMesh(args[2]));
        double diag = input.CachedBounds.DiagonalLength;
        var m = new TetMesh3();
        foreach (string line in System.IO.File.ReadLines(args[1])) {
            string[] w = line.Split(' ');
            if (w[0] == "v") m.Vertices.Add(new Vector3d(double.Parse(w[1], inv), double.Parse(w[2], inv), double.Parse(w[3], inv)));
            else m.Tets.Add(new Index4i(int.Parse(w[1]), int.Parse(w[2]), int.Parse(w[3]), int.Parse(w[4])));
        }
        // the reference writes its scaled integer coordinates: one power of two back to the input's units
        var box = AxisAlignedBox3d.Empty;
        foreach (Vector3d v in m.Vertices) box.Contain(v);
        double unit = Math.Pow(2, Math.Round(Math.Log2(diag / box.DiagonalLength)));
        for (int i = 0; i < m.Vertices.Count; ++i) m.Vertices[i] *= unit;
        var faces = new Dictionary<(int, int, int), (int count, Index3i face)>();
        int flat = 0;
        foreach (Index4i t in m.Tets) {
            if (ExactPredicates.Orient3d(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c], m.Vertices[t.d]) <= 0) ++flat;
            var q = new[] { t.a, t.b, t.c, t.d };
            for (int i = 0; i < 4; ++i) {
                var f = new Index3i(q[Delaunay3.FacetIndices[i, 0]], q[Delaunay3.FacetIndices[i, 1]], q[Delaunay3.FacetIndices[i, 2]]);
                var s = new[] { f.a, f.b, f.c }; Array.Sort(s);
                var key = (s[0], s[1], s[2]);
                faces[key] = faces.TryGetValue(key, out var old) ? (old.count + 1, old.face) : (1, f);
            }
        }
        if (flat > 0) { Console.WriteLine(string.Join(",", id, "CDT", 0, "NOT_POSITIVE_AFTER_ROUNDING", input.TriangleCount, 0, 0, 0, m.Tets.Count, "", "", "", "", "", "", flat + " tets")); return 0; }
        foreach (var f in faces.Values) if (f.count == 1) m.BoundaryTriangles.Add(f.face);
        var sw = Stopwatch.StartNew();
        var before = TetMeshQuality.Measure(m);
        var imp = new TetMeshImprover(m) { TargetDegrees = 10, Contraction = true, Insertion = true, MaxPasses = 50, RescuePasses = 150, RescueCompoundPasses = 4, RescueCompoundMaxBadTets = 4, InPlaneInsertion = Environment.GetEnvironmentVariable("G3_INSERT") == "1",
            StopAtFirstPercentile = double.Parse(Environment.GetEnvironmentVariable("G3_STOP") ?? "0", inv) };
        imp.Run();
        TetMesh3 tets = imp.Result();
        double secs = sw.Elapsed.TotalSeconds;
        var fid = TetMeshFidelity.Measure(tets, input);
        DMesh3 boundary = tets.ToSurfaceMesh();
        double Dist(DMesh3 a, DMesh3 b)
        {
            var d = new MeshDeviation(a, b) { Sign = MeshDeviation.Signs.Unsigned, ComputeCertifiedBound = true, CertifiedTolerance = 1e-4 * diag };
            return d.Compute() ? d.HausdorffUpperBound / diag : double.NaN;
        }
        var after = TetMeshQuality.Measure(tets);
        Classify(tets, id);
        Console.Error.WriteLine("census," + id + "," + string.Join(",", imp.Census) + ",conforming," + Conforming(tets));
        Console.WriteLine(string.Join(",", id, "CDT", 0, "Done", input.TriangleCount, boundary.TriangleCount, 0, 0, tets.Tets.Count, F(secs), F(fid.VolumeDrift), F(Dist(boundary, input)), F(Dist(input, boundary)),
            F(after.MinDihedral.Worst), F(after.MinDihedral.Worst1Percent), "before: " + m.Tets.Count + " tets p1 " + F(before.MinDihedral.Worst1Percent)));
        return 0;
    }

    // every tet positive, no face in more than two tets, and the faces in exactly one tet are the listed boundary triangles
    static bool Conforming(TetMesh3 m)
    {
        var count = new Dictionary<(int, int, int), int>();
        (int, int, int) Key(int a, int b, int c) { var s = new[] { a, b, c }; Array.Sort(s); return (s[0], s[1], s[2]); }
        foreach (Index4i t in m.Tets) {
            if (ExactPredicates.Orient3d(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c], m.Vertices[t.d]) <= 0) return false;
            var q = new[] { t.a, t.b, t.c, t.d };
            for (int i = 0; i < 4; ++i) { var k = Key(q[(i + 1) % 4], q[(i + 2) % 4], q[(i + 3) % 4]); count[k] = count.TryGetValue(k, out int n) ? n + 1 : 1; }
        }
        int outer = 0;
        foreach (int n in count.Values) { if (n > 2) return false; if (n == 1) ++outer; }
        foreach (Index3i f in m.BoundaryTriangles) if (!count.TryGetValue(Key(f.a, f.b, f.c), out int n) || n != 1) return false;
        return outer == m.BoundaryTriangles.Count;
    }

    // the dihedral angles below 5 degrees of the result, by what the kept surface decides: between two boundary faces of one tet (the
    // surface's own angle there, no point inside can change it), else a tet with all four vertices on the boundary, else one with an inner vertex
    static void Classify(TetMesh3 m, string id)
    {
        var bf = new HashSet<(int, int, int)>();
        var bv = new HashSet<int>();
        (int, int, int) Key(int a, int b, int c) { var s = new[] { a, b, c }; Array.Sort(s); return (s[0], s[1], s[2]); }
        foreach (Index3i f in m.BoundaryTriangles) { bf.Add(Key(f.a, f.b, f.c)); bv.Add(f.a); bv.Add(f.b); bv.Add(f.c); }
        int bad = 0, surfaceAngle = 0, allBoundary = 0, inner = 0;
        foreach (Index4i t in m.Tets) {
            var q = new[] { t.a, t.b, t.c, t.d };
            var n = new Vector3d[4];
            var onSurface = new bool[4];
            for (int i = 0; i < 4; ++i) {
                int a = q[Delaunay3.FacetIndices[i, 0]], b = q[Delaunay3.FacetIndices[i, 1]], c = q[Delaunay3.FacetIndices[i, 2]];
                n[i] = (m.Vertices[b] - m.Vertices[a]).Cross(m.Vertices[c] - m.Vertices[a]);
                onSurface[i] = bf.Contains(Key(a, b, c));
            }
            bool below = false, fixedBySurface = false;
            for (int i = 0; i < 4; ++i)
                for (int j = i + 1; j < 4; ++j) {
                    double angle = 180 - n[i].Normalized.AngleD(n[j].Normalized);
                    if (angle < 5) { below = true; if (onSurface[i] && onSurface[j]) fixedBySurface = true; }
                }
            if (!below) continue;
            ++bad;
            if (Environment.GetEnvironmentVariable("G3_BAD") != null) {
                var all = new List<double>(); int nf = 0; double lo = double.MaxValue, hi = 0;
                for (int i = 0; i < 4; ++i) { if (onSurface[i]) ++nf; for (int j = i + 1; j < 4; ++j) { all.Add(180 - n[i].Normalized.AngleD(n[j].Normalized)); double l = m.Vertices[q[i]].Distance(m.Vertices[q[j]]); lo = Math.Min(lo, l); hi = Math.Max(hi, l); } }
                all.Sort();
                Console.Error.WriteLine("badtet," + id + ",faces " + nf + ",edge ratio " + (hi / lo).ToString("F1") + ",angles " + string.Join(" ", all.ConvertAll(x => x.ToString("F1"))));
            }
            if (fixedBySurface) ++surfaceAngle; else if (bv.Contains(t.a) && bv.Contains(t.b) && bv.Contains(t.c) && bv.Contains(t.d)) ++allBoundary; else ++inner;
        }
        Console.Error.WriteLine("bad," + id + "," + m.Tets.Count + "," + bad + "," + surfaceAngle + "," + allBoundary + "," + inner + "," + (m.Vertices.Count - bv.Count));
    }

    // split edges longer than h at their midpoint, longest first; the geometry is unchanged (up to the rounding of the midpoint)
    static void Split(DMesh3 m, double h)
    {
        var queue = new PriorityQueue<int, double>();
        void Push(int e) { Index2i v = m.GetEdgeV(e); double l = m.GetVertex(v.a).Distance(m.GetVertex(v.b)); if (l > h) queue.Enqueue(e, -l); }
        foreach (int e in m.EdgeIndices()) Push(e);
        while (queue.Count > 0 && m.TriangleCount < 500000) {
            int e = queue.Dequeue();
            Index2i v = m.GetEdgeV(e);
            if (m.GetVertex(v.a).Distance(m.GetVertex(v.b)) <= h) continue;
            if (m.SplitEdge(e, out DMesh3.EdgeSplitInfo info, 0.5) != MeshResult.Ok) continue;
            foreach (int ne in m.VtxEdgesItr(info.vNew)) Push(ne);
        }
    }

    // vertices equal bit for bit become one (the raw STL soup)
    internal static DMesh3 Weld(DMesh3 m)
    {
        var result = new DMesh3();
        var ids = new Dictionary<(double, double, double), int>();
        int Id(Vector3d p) { if (!ids.TryGetValue((p.x, p.y, p.z), out int i)) ids[(p.x, p.y, p.z)] = i = result.AppendVertex(p); return i; }
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t);
            int a = Id(m.GetVertex(tv.a)), b = Id(m.GetVertex(tv.b)), c = Id(m.GetVertex(tv.c));
            if (a != b && b != c && a != c) result.AppendTriangle(a, b, c);
        }
        return result;
    }

    // the unit cube and the unit cube with a slot of width 0.06 and depth 0.8, as extruded outlines
    static DMesh3 Procedural(string name)
    {
        var outline = name == "cube"
            ? new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) }
            : new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(.53, 1), new Vector2d(.53, .2), new Vector2d(.47, .2), new Vector2d(.47, 1), new Vector2d(0, 1) };
        var gen = new TriangulatedPolygonGenerator { Polygon = new GeneralPolygon2d(new Polygon2d(outline)) };
        gen.Generate();
        DMesh3 cap = gen.MakeDMesh();
        var m = new DMesh3();
        int n = cap.VertexCount;
        for (int k = 0; k < 2; ++k)
            foreach (int v in cap.VertexIndices()) { Vector3d q = cap.GetVertex(v); m.AppendVertex(new Vector3d(q.x, q.y, k)); }
        foreach (int t in cap.TriangleIndices()) {
            Index3i a = cap.GetTriangle(t);
            Vector3d x = cap.GetVertex(a.a), y = cap.GetVertex(a.b), z = cap.GetVertex(a.c);
            if ((y - x).Cross(z - x).z < 0) a = new Index3i(a.a, a.c, a.b);
            m.AppendTriangle(a.a, a.c, a.b);
            m.AppendTriangle(a.a + n, a.b + n, a.c + n);
        }
        foreach (int e in cap.BoundaryEdgeIndices()) {
            Index2i ev = cap.GetOrientedBoundaryEdgeV(e);
            m.AppendTriangle(ev.a, ev.b, ev.b + n);
            m.AppendTriangle(ev.a, ev.b + n, ev.a + n);
        }
        return m;
    }
}
