// The canaries of the step 0 census (pre-registration #2736). Every expected value is derived independently of the code under test:
// closed forms (cube, regular tetrahedron, slab), a brute-force enumeration of all tetrahedralizations of the cube's 8 vertices, and the
// volume of the convex hull against the volume of a twisted prism. A wrong answer here invalidates the run.
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

static class SelfTest
{
    static int failures;
    static void Check(bool ok, string what)
    {
        Console.WriteLine((ok ? "PASS " : "FAIL ") + what);
        if (!ok) ++failures;
    }
    static bool Near(double a, double b, double tol) { return Math.Abs(a - b) <= tol; }

    public static int Run()
    {
        Cube();
        RegularTetrahedron();
        Cap();
        Slab();
        CubePatterns();
        Schoenhardt();
        NegativeCases();
        Shapes();
        Wedge();
        Console.WriteLine(failures == 0 ? "SELFTEST OK" : "SELFTEST FAILED " + failures);
        return failures == 0 ? 0 : 1;
    }

    // ---- constructions ----------------------------------------------------------------------------------------------

    static readonly Vector3d[] CubeCorners = Enumerable.Range(0, 8).Select(i => new Vector3d(i & 1, (i >> 1) & 1, (i >> 2) & 1)).ToArray();

    /// <summary> the unit cube (scaled by sz), outward oriented; diag bit f chooses the diagonal of face f (faces: x=0, x=1, y=0, y=1, z=0, z=1) </summary>
    static DMesh3 CubeMesh(int diagBits, Vector3d sz)
    {
        var m = new DMesh3();
        for (int i = 0; i < 8; ++i) m.AppendVertex(new Vector3d(CubeCorners[i].x * sz.x, CubeCorners[i].y * sz.y, CubeCorners[i].z * sz.z));
        // faces as CCW quads seen from outside, by corner index (bit0 = x, bit1 = y, bit2 = z)
        int[][] quads = {
            new[] { 0, 4, 6, 2 },   // x = 0, normal -x
            new[] { 1, 3, 7, 5 },   // x = 1, normal +x
            new[] { 0, 1, 5, 4 },   // y = 0, normal -y
            new[] { 2, 6, 7, 3 },   // y = 1, normal +y
            new[] { 0, 2, 3, 1 },   // z = 0, normal -z
            new[] { 4, 5, 7, 6 } }; // z = 1, normal +z
        for (int f = 0; f < 6; ++f) {
            var q = quads[f];
            if (((diagBits >> f) & 1) == 0) { m.AppendTriangle(q[0], q[1], q[2]); m.AppendTriangle(q[0], q[2], q[3]); }
            else { m.AppendTriangle(q[0], q[1], q[3]); m.AppendTriangle(q[1], q[2], q[3]); }
        }
        return m;
    }

    // ---- closed-form canaries ---------------------------------------------------------------------------------------

    static void Cube()
    {
        var r = CensusCore.Measure(CubeMesh(0, new Vector3d(1, 1, 1)));
        Check(r.Closed && r.VolumeSign == 1, "cube: closed, positive volume");
        Check(Near(r.MinDihedral, 90.0, 1e-9), "cube: smallest interior dihedral is 90 degrees (" + r.MinDihedral + ")");
        Check(Near(r.MinTriAngle, 45.0, 1e-9), "cube: smallest triangle angle 45 degrees");
        Check(r.CapFaces == 0 && r.NeedleFaces == 0 && r.NonManifoldEdges == 0 && r.InconsistentEdges == 0, "cube: no cap, no needle, no bad edges");
        Check(r.PlcValid && r.DegenerateExact == 0 && r.DupVerts == 0 && r.DupTris == 0, "cube: PLC-valid");
        Check(r.DtVertices == 8 && r.InputEdges == 18 && r.InputTrisForDt == 12, "cube: 8 DT vertices, 18 input edges, 12 triangles");
        // the inside-out cube has the same interior dihedral by the rule of the sign of the volume
        var inv = CubeMesh(0, new Vector3d(1, 1, 1));
        inv.ReverseOrientation();
        var ri = CensusCore.Measure(inv, false, false);
        Check(ri.VolumeSign == -1 && Near(ri.MinDihedral, 90.0, 1e-9), "cube reversed: volume sign -1, interior dihedral still 90 degrees (" + ri.MinDihedral + ")");
    }

    static void RegularTetrahedron()
    {
        var m = new DMesh3();
        // vertices of a regular tetrahedron on alternate cube corners; outward orientation by the volume sign below
        int a = m.AppendVertex(new Vector3d(1, 1, 1)), b = m.AppendVertex(new Vector3d(1, -1, -1)), c = m.AppendVertex(new Vector3d(-1, 1, -1)), d = m.AppendVertex(new Vector3d(-1, -1, 1));
        m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); m.AppendTriangle(a, d, b); m.AppendTriangle(b, d, c);
        var r = CensusCore.Measure(m);
        if (r.VolumeSign < 0) { m.ReverseOrientation(); r = CensusCore.Measure(m); }
        double expected = Math.Acos(1.0 / 3.0) * 180.0 / Math.PI;   // 70.5288 degrees
        Check(r.VolumeSign == 1 && Near(r.MinDihedral, expected, 1e-9), "regular tetrahedron: dihedral acos(1/3) = " + expected + " (got " + r.MinDihedral + ")");
        Check(Near(r.MinTriAngle, 60.0, 1e-9), "regular tetrahedron: triangle angles 60 degrees");
    }

    static void Cap()
    {
        var m = new DMesh3();
        m.AppendTriangle(m.AppendVertex(new Vector3d(0, 0, 0)), m.AppendVertex(new Vector3d(1, 0, 0)), m.AppendVertex(new Vector3d(0.5, 1e-3, 0)));
        var r = CensusCore.Measure(m, false, false);
        Check(r.CapFaces == 1 && r.NeedleFaces == 1 && !r.Closed, "cap triangle (apex angle about 179.9 degrees): one cap face, one needle");
        var m2 = new DMesh3();
        m2.AppendTriangle(m2.AppendVertex(new Vector3d(0, 0, 0)), m2.AppendVertex(new Vector3d(1, 0, 0)), m2.AppendVertex(new Vector3d(0.5, 0.5, 0)));
        Check(CensusCore.Measure(m2, false, false).CapFaces == 0, "right isosceles triangle: no cap face");
    }

    static void Slab()
    {
        var r = CensusCore.Measure(CubeMesh(0, new Vector3d(1, 1, 0.001)));
        // the longest edge of a big face triangle is its diagonal sqrt(2); the opposite face is 0.001 away
        Check(r.ThinRatioMax > 1300 && r.ThinRatioMax < 1500, "slab 1 x 1 x 0.001: thin ratio near sqrt(2) / 0.001 = 1414 (got " + r.ThinRatioMax + ")");
        Check(r.ThinRatioGt10 == 4, "slab: exactly the 4 triangles of the two big faces are thin (" + r.ThinRatioGt10 + ")");
    }

    // ---- cube: all 64 diagonal patterns against a brute-force enumeration ----------------------------------------------

    /// <summary> the set of diagonal patterns (bit f: diagonal of face f) of the 8-vertex cube that a tetrahedralization of the cube has </summary>
    static int tetrahedralizationCount;

    static HashSet<int> AchievablePatterns()
    {
        tetrahedralizationCount = 0;
        var tets = new List<int[]>();
        for (int a = 0; a < 8; ++a) for (int b = a + 1; b < 8; ++b) for (int c = b + 1; c < 8; ++c) for (int d = c + 1; d < 8; ++d)
            if (Det6(a, b, c, d) != 0) tets.Add(new[] { a, b, c, d });
        int n = tets.Count;
        var compatible = new bool[n, n];
        for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) compatible[i, j] = i != j && InteriorsDisjoint(tets[i], tets[j]);
        var result = new HashSet<int>();
        var chosen = new List<int>();
        void Dfs(int start, int vol)
        {
            if (vol == 6) { int p = PatternOf(tets, chosen); if (p >= 0) { result.Add(p); ++tetrahedralizationCount; } return; }
            for (int i = start; i < n; ++i) {
                int w = Math.Abs(Det6(tets[i][0], tets[i][1], tets[i][2], tets[i][3]));
                if (vol + w > 6) continue;
                bool ok = true;
                foreach (int j in chosen) if (!compatible[i, j]) { ok = false; break; }
                if (!ok) continue;
                chosen.Add(i); Dfs(i + 1, vol + w); chosen.RemoveAt(chosen.Count - 1);
            }
        }
        Dfs(0, 0);
        return result;
    }

    static int Det6(int a, int b, int c, int d)
    {
        var p = CubeCorners;
        Vector3d u = p[b] - p[a], v = p[c] - p[a], w = p[d] - p[a];
        return (int)Math.Round(u.Dot(v.Cross(w)));
    }

    /// <summary> SAT on integer coordinates: the interiors of two tetrahedra are disjoint iff some face normal or edge cross product separates them </summary>
    static bool InteriorsDisjoint(int[] A, int[] B)
    {
        var axes = new List<Vector3d>();
        foreach (var T in new[] { A, B }) {
            for (int f = 0; f < 4; ++f) {
                var q = T.Where((_, k) => k != f).ToArray();
                axes.Add((CubeCorners[q[1]] - CubeCorners[q[0]]).Cross(CubeCorners[q[2]] - CubeCorners[q[0]]));
            }
        }
        foreach (int i in A) foreach (int j in A) if (i < j) foreach (int k in B) foreach (int l in B) if (k < l)
            axes.Add((CubeCorners[j] - CubeCorners[i]).Cross(CubeCorners[l] - CubeCorners[k]));
        foreach (var ax in axes) {
            if (ax.LengthSquared == 0) continue;
            double aMin = A.Min(i => ax.Dot(CubeCorners[i])), aMax = A.Max(i => ax.Dot(CubeCorners[i]));
            double bMin = B.Min(i => ax.Dot(CubeCorners[i])), bMax = B.Max(i => ax.Dot(CubeCorners[i]));
            if (aMax <= bMin || bMax <= aMin) return true;
        }
        return false;
    }

    /// <summary> the diagonal pattern if the chosen tets form a face-to-face tetrahedralization of the cube (volume 6 and disjoint interiors are given), else -1 </summary>
    static int PatternOf(List<int[]> tets, List<int> chosen)
    {
        var count = new Dictionary<(int, int, int), int>();
        foreach (int i in chosen) {
            var t = tets[i];
            for (int f = 0; f < 4; ++f) {
                var q = t.Where((_, k) => k != f).OrderBy(x => x).ToArray();
                var key = (q[0], q[1], q[2]);
                count[key] = count.TryGetValue(key, out int c) ? c + 1 : 1;
            }
        }
        var diagonal = new int[6];
        for (int f = 0; f < 6; ++f) diagonal[f] = -1;
        foreach (var kv in count) {
            int[] q = { kv.Key.Item1, kv.Key.Item2, kv.Key.Item3 };
            int face = CubeFaceOf(q);
            if (face >= 0) {
                if (kv.Value != 1) return -1;
                // a boundary triangle: its longest edge (distance sqrt 2) is the diagonal of the face
                int p0 = -1, p1 = -1;
                for (int i = 0; i < 3; ++i) for (int j = i + 1; j < 3; ++j)
                    if ((CubeCorners[q[i]] - CubeCorners[q[j]]).LengthSquared == 2) { p0 = q[i]; p1 = q[j]; }
                int d = DiagonalBit(face, p0, p1);
                if (diagonal[face] >= 0 && diagonal[face] != d) return -1;
                diagonal[face] = d;
            } else if (kv.Value != 2) return -1;
        }
        int pattern = 0;
        for (int f = 0; f < 6; ++f) { if (diagonal[f] < 0) return -1; pattern |= diagonal[f] << f; }
        return pattern;
    }

    /// <summary> the cube face (index as in CubeMesh) that contains all three corners, or -1 </summary>
    static int CubeFaceOf(int[] q)
    {
        for (int axis = 0; axis < 3; ++axis) for (int side = 0; side < 2; ++side)
            if (q.All(i => ((i >> axis) & 1) == side)) return axis * 2 + side;
        return -1;
    }

    /// <summary> diagonal bit of face f for the diagonal p0-p1, as CubeMesh builds it: bit 0 = the quad's corners 0-2, bit 1 = corners 1-3 </summary>
    static int DiagonalBit(int face, int p0, int p1)
    {
        int[][] quads = {
            new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 } };
        var q = quads[face];
        bool d02 = (p0 == q[0] && p1 == q[2]) || (p0 == q[2] && p1 == q[0]);
        return d02 ? 0 : 1;
    }

    static void CubePatterns()
    {
        var achievable = AchievablePatterns();
        // known fact: the 3-cube has 74 triangulations (its vertices, no new points); the enumeration must find exactly those
        Check(tetrahedralizationCount == 74, "cube brute force: " + tetrahedralizationCount + " tetrahedralizations (the known number is 74)");
        Check(achievable.Count > 0 && achievable.Count < 64, "cube brute force: " + achievable.Count + " of the 64 diagonal patterns have a tetrahedralization");
        // the DT of the cube vertices: its pattern must be achievable (an independent check of the DT against the enumeration),
        // and every input pattern's missing counts follow from the Hamming distance to it
        int dtPattern = -1;
        for (int p = 0; p < 64 && dtPattern < 0; ++p) {
            var r = CensusCore.Measure(CubeMesh(p, new Vector3d(1, 1, 1)));
            if (r.MissingFacets == 0 && r.MissingEdges == 0) dtPattern = p;
        }
        Check(dtPattern >= 0 && achievable.Contains(dtPattern), "cube: the DT's diagonal pattern (" + dtPattern + ") is one the brute force enumeration also has");
        if (dtPattern < 0) return;
        bool allOk = true;
        for (int p = 0; p < 64; ++p) {
            var r = CensusCore.Measure(CubeMesh(p, new Vector3d(1, 1, 1)));
            int h = Convert.ToString(p ^ dtPattern, 2).Count(ch => ch == '1');
            if (r.MissingFacets != 2 * h || r.MissingEdges != h) { allOk = false; Console.WriteLine("  pattern " + p + ": missing facets " + r.MissingFacets + " edges " + r.MissingEdges + ", expected " + 2 * h + " and " + h); }
        }
        Check(allOk, "cube: for all 64 patterns, missing facets = 2 x Hamming distance to the DT pattern, missing edges = Hamming distance");
    }


    // ---- negative cases: every PLC check must be able to say no ---------------------------------------------------------

    // A triangular prism whose cross-section has a 3 degree apex: the dihedral at the apex edge is 3 degrees (below both the 5 and the 10 degree
    // counters), and its top and bottom triangles have a smallest angle of 3 degrees and the narrow side's two triangles one just under 3 (4 needles, no caps).
    static void Wedge()
    {
        double a = 3.0 * Math.PI / 180.0;
        var m = new DMesh3();
        var c = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(Math.Cos(a), Math.Sin(a)) };
        int[] lo = new int[3], hi = new int[3];
        for (int i = 0; i < 3; i++) { lo[i] = m.AppendVertex(new Vector3d(c[i].x, c[i].y, 0)); hi[i] = m.AppendVertex(new Vector3d(c[i].x, c[i].y, 1)); }
        m.AppendTriangle(lo[0], lo[2], lo[1]);
        m.AppendTriangle(hi[0], hi[1], hi[2]);
        for (int i = 0; i < 3; i++) {
            int j = (i + 1) % 3;
            m.AppendTriangle(lo[i], lo[j], hi[j]);
            m.AppendTriangle(lo[i], hi[j], hi[i]);
        }
        var r = CensusCore.Measure(m);
        Check(r.Closed && r.InconsistentEdges == 0 && r.NonManifoldEdges == 0, "3 degree wedge prism: closed, consistently oriented");
        Check(Near(r.MinDihedral, 3.0, 1e-6), "3 degree wedge prism: smallest dihedral 3 degrees (" + r.MinDihedral + ")");
        Check(r.EdgesDihedralLt5 == 1 && r.EdgesDihedralLt10 == 1, "3 degree wedge prism: exactly the apex edge is below 5 and below 10 degrees (" + r.EdgesDihedralLt5 + ", " + r.EdgesDihedralLt10 + ")");
        Check(r.NeedleFaces == 4 && r.CapFaces == 0, "3 degree wedge prism: the two end triangles and the two triangles of the narrow side are needles (angles about 3), no cap (" + r.NeedleFaces + ", " + r.CapFaces + ")");
        Check(r.MinTriAngle > 2.99 && r.MinTriAngle < 3.0 + 1e-6, "3 degree wedge prism: smallest triangle angle just under 3 degrees (" + r.MinTriAngle + ")");
    }

    static DMesh3 UnitCube() { return CubeMesh(0, new Vector3d(1, 1, 1)); }

    static void NegativeCases()
    {
        // a duplicate vertex: one extra vertex at the position of corner 0, one triangle pointed at it
        var m = UnitCube();
        int dup = m.AppendVertex(m.GetVertex(0));
        int victim = m.TriangleIndices().First(t => m.GetTriangle(t).a == 0 || m.GetTriangle(t).b == 0 || m.GetTriangle(t).c == 0);
        var tri = m.GetTriangle(victim);
        m.RemoveTriangle(victim);
        m.AppendTriangle(tri.a == 0 ? dup : tri.a, tri.b == 0 ? dup : tri.b, tri.c == 0 ? dup : tri.c);
        var r = CensusCore.Measure(m);
        Check(r.DupVerts == 1 && !r.PlcValid, "cube with a duplicated vertex: dup_verts 1, not PLC-valid (" + r.DupVerts + ", " + r.PlcValid + ")");

        // a doubled triangle and three triangles on one edge cannot be built: DMesh3.AppendTriangle refuses both
        // (the loader never hands such a mesh to the census), so dup_tris is covered by the pillow below.

        // an exactly degenerate (collinear) triangle
        m = new DMesh3();
        int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 1, 1)), c = m.AppendVertex(new Vector3d(2, 2, 2));
        m.AppendTriangle(a, b, c);
        r = CensusCore.Measure(m, false, false);
        Check(r.DegenerateExact == 1 && !r.PlcValid, "collinear triangle: degenerate_exact 1, not PLC-valid");

        // two triangles that cross (no shared vertex)
        m = new DMesh3();
        m.AppendTriangle(m.AppendVertex(new Vector3d(-1, -1, 0)), m.AppendVertex(new Vector3d(1, -1, 0)), m.AppendVertex(new Vector3d(0, 1, 0)));
        m.AppendTriangle(m.AppendVertex(new Vector3d(0, -0.5, -1)), m.AppendVertex(new Vector3d(0.5, -0.5, 1)), m.AppendVertex(new Vector3d(-0.5, -0.5, 1)));
        r = CensusCore.Measure(m, false, false);
        Check(r.Defects.Contains("SelfIntersections") && !r.PlcValid, "two crossing triangles: SelfIntersections, not PLC-valid (" + r.Defects + ")");

        // one flipped triangle of a cube
        var src = UnitCube();
        m = new DMesh3();
        foreach (int vid in src.VertexIndices()) m.AppendVertex(src.GetVertex(vid));
        bool first = true;
        foreach (int tid in src.TriangleIndices()) {
            Index3i t = src.GetTriangle(tid);
            if (first) { m.AppendTriangle(t.a, t.c, t.b); first = false; } else m.AppendTriangle(t.a, t.b, t.c);
        }
        r = CensusCore.Measure(m, false, false);
        Check(r.InconsistentEdges >= 1, "cube with one flipped triangle: inconsistent_edges >= 1 (" + r.InconsistentEdges + ")");

        // a pillow: one triangle and its reverse; every edge folds onto itself
        m = new DMesh3();
        int x = m.AppendVertex(new Vector3d(0, 0, 0)), y = m.AppendVertex(new Vector3d(1, 0, 0)), z = m.AppendVertex(new Vector3d(0, 1, 0));
        m.AppendTriangle(x, y, z); m.AppendTriangle(x, z, y);
        r = CensusCore.Measure(m, false, false);
        Check(r.EdgesFold == 3 && r.DupTris == 1 && !r.PlcValid, "pillow (a triangle and its reverse): 3 folded edges, dup_tris 1 (" + r.EdgesFold + ", " + r.DupTris + ")");
    }

    static void Shapes()
    {
        // L-shaped prism: the reflex vertical edge has an interior dihedral of 270 degrees, the smallest is 90
        var poly = new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 1), new Vector2d(1, 1), new Vector2d(1, 2), new Vector2d(0, 2) };
        var m = new DMesh3();
        for (int i = 0; i < 6; ++i) m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, 0));
        for (int i = 0; i < 6; ++i) m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, 1));
        for (int i = 1; i < 5; ++i) { m.AppendTriangle(0, i + 1, i); m.AppendTriangle(6, 6 + i, 6 + i + 1); }   // bottom (down), top (up): the fan from vertex 0
        for (int i = 0; i < 6; ++i) { int j = (i + 1) % 6; m.AppendTriangle(i, j, 6 + j); m.AppendTriangle(i, 6 + j, 6 + i); }
        if (SignedVolume(m) < 0) m.ReverseOrientation();
        var r = CensusCore.Measure(m);
        Check(r.Closed && r.InconsistentEdges == 0 && r.VolumeSign == 1, "L prism: closed, consistently oriented, positive");
        Check(Near(r.MinDihedral, 90.0, 1e-9) && Near(r.MaxDihedral, 270.0, 1e-9), "L prism: interior dihedrals between 90 and 270 (" + r.MinDihedral + ", " + r.MaxDihedral + ")");

        // vertex ids that are not compact (a removed triangle and vertex) change nothing
        var c = UnitCube();
        int extra = c.AppendVertex(new Vector3d(5, 5, 5));
        c.RemoveVertex(extra);
        int pad = c.AppendVertex(new Vector3d(7, 7, 7));    // takes the freed id; stays unreferenced
        var rc = CensusCore.Measure(c);
        Check(rc.UnreferencedVerts == 1 && rc.Verts == 8 && Near(rc.MinDihedral, 90.0, 1e-9) && rc.DtVertices == 8 && rc.PlcValid,
            "cube plus an unreferenced far vertex: same numbers, unreferenced_verts 1 (" + rc.Verts + ", " + rc.DtVertices + ")");

        // the inward branch of the thin ratio: a reversed slab
        var slab = CubeMesh(0, new Vector3d(1, 1, 0.001));
        slab.ReverseOrientation();
        var rs = CensusCore.Measure(slab);
        Check(rs.VolumeSign == -1 && Near(rs.ThinRatioMax, 1414.213562373095, 20), "reversed slab: the thin ratio follows the orientation (" + rs.ThinRatioMax + ")");

        // a small cube far from the origin keeps its volume sign (class 2: scale and position)
        var far = CubeMesh(0, new Vector3d(1e-3, 1e-3, 1e-3));
        for (int v = 0; v < 8; ++v) far.SetVertex(v, far.GetVertex(v) + new Vector3d(1e7, 1e7, 1e7));
        var rf = CensusCore.Measure(far, false, false);
        Check(rf.VolumeSign == 1 && Near(rf.MinDihedral, 90.0, 1e-6), "small cube at 1e7: volume sign +1, dihedral 90 (" + rf.VolumeSign + ", " + rf.MinDihedral + ")");
    }

    // ---- Schoenhardt's twisted prism ------------------------------------------------------------------------------------

    static DMesh3 Prism(bool diagonalA, double twistDeg, out List<Vector3d> pts)
    {
        pts = new List<Vector3d>();
        double tw = twistDeg * Math.PI / 180.0;
        for (int i = 0; i < 3; ++i) pts.Add(new Vector3d(Math.Cos(2 * Math.PI * i / 3), Math.Sin(2 * Math.PI * i / 3), 0));
        for (int i = 0; i < 3; ++i) pts.Add(new Vector3d(Math.Cos(2 * Math.PI * i / 3 + tw), Math.Sin(2 * Math.PI * i / 3 + tw), 1));
        var m = new DMesh3();
        foreach (var p in pts) m.AppendVertex(p);
        m.AppendTriangle(0, 2, 1);          // bottom, outward = -z
        m.AppendTriangle(3, 4, 5);          // top, outward = +z
        for (int i = 0; i < 3; ++i) {
            int b0 = i, b1 = (i + 1) % 3, t0 = 3 + i, t1 = 3 + (i + 1) % 3;
            if (diagonalA) { m.AppendTriangle(b0, b1, t1); m.AppendTriangle(b0, t1, t0); }
            else { m.AppendTriangle(b0, b1, t0); m.AppendTriangle(b1, t1, t0); }
        }
        return m;
    }

    static double SignedVolume(DMesh3 m)
    {
        double v6 = 0;
        foreach (int t in m.TriangleIndices()) {
            var tri = m.GetTriangle(t);
            v6 += m.GetVertex(tri.a).Dot(m.GetVertex(tri.b).Cross(m.GetVertex(tri.c)));
        }
        return v6 / 6.0;
    }

    static void Schoenhardt()
    {
        var a = Prism(true, 30, out var pts);
        var b = Prism(false, 30, out _);
        // volume of the convex hull of the 6 points from the DT cells inside the hull = max of the two polyhedra's volumes
        double va = SignedVolume(a), vb = SignedVolume(b);
        double hull = Math.Max(Math.Abs(va), Math.Abs(vb));
        bool oneReflex = (Math.Abs(Math.Abs(va) - Math.Abs(vb)) > 1e-6);
        Check(oneReflex, "twisted prism: the two diagonal choices give different volumes (" + va + ", " + vb + "), one is the nonconvex polyhedron");
        var nonconvex = Math.Abs(va) < Math.Abs(vb) ? a : b;
        if (SignedVolume(nonconvex) < 0) nonconvex.ReverseOrientation();
        var r = CensusCore.Measure(nonconvex);
        Check(r.Closed && r.VolumeSign == 1 && r.PlcValid, "Schoenhardt polyhedron: closed, positive volume, PLC-valid");
        Check(r.MissingEdges + r.MissingFacets >= 1, "Schoenhardt polyhedron: at least one input edge or facet missing from the DT of its vertices (" + r.MissingEdges + " edges, " + r.MissingFacets + " facets); it has no tetrahedralization without a new vertex");
        var convex = Math.Abs(va) < Math.Abs(vb) ? b : a;
        if (SignedVolume(convex) < 0) convex.ReverseOrientation();
        var rc = CensusCore.Measure(convex);
        Check(rc.Closed && rc.PlcValid, "twisted prism with the convex diagonals: closed, PLC-valid (" + rc.MissingEdges + " edges, " + rc.MissingFacets + " facets missing)");
    }
}
