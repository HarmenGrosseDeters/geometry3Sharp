// Step 0 census of the P4(c) design study (docs/internal/design/TET_CDT_DESIGN.md section 9, pre-registration #2736): per input mesh, what an exact
// constrained Delaunay tetrahedralization would have to deal with. Measurement only; no library change. All angles in degrees.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;

/// <summary> the numbers of one mesh (CensusCore.Measure) </summary>
sealed class CensusRow
{
    public int Tris, Verts, DupVerts, DupTris, DegenerateExact, NonManifoldEdges, InconsistentEdges, CapFaces, NeedleFaces;
    public bool Closed, PlcValid;
    public int VolumeSign;
    public string Defects = "", NotCleanReason = "";
    public double MinTriAngle = double.NaN, MinDihedral = double.NaN, MaxDihedral = double.NaN, ThinRatioMax = double.NaN;
    public int EdgesDihedralLt5, EdgesDihedralLt10, EdgesFold, ThinRatioGt10, ThinRatioHits, UnreferencedVerts;
    public int DtVertices, InputEdges, MissingEdges, InputTrisForDt, MissingFacets, DtCells, DtNotInserted, DtTrisSkipped;
    public double MsChecks, MsDt, MsTotal;

    public const string Header = "id,status,tris,verts,closed,defects,not_clean_reason,dup_verts,dup_tris,degenerate_exact,plc_valid,volume_sign," +
        "nonmanifold_edges,inconsistent_edges,min_tri_angle,cap_faces,needle_faces,min_dihedral,max_dihedral,edges_dihedral_lt5,edges_dihedral_lt10,edges_fold," +
        "thin_ratio_max,thin_ratio_gt10,thin_ratio_hits,unreferenced_verts,dt_vertices,dt_not_inserted,dt_tris_skipped,input_edges,missing_edges,input_tris_for_dt,missing_facets,dt_cells," +
        "ms_checks,ms_dt,ms_total";

    static string F(double x) { return double.IsNaN(x) ? "" : x.ToString("R", CultureInfo.InvariantCulture); }

    public string ToCsv(string id, string status)
    {
        return string.Join(",", new[] {
            id, status, Tris.ToString(), Verts.ToString(), Closed ? "1" : "0", Q(Defects), Q(NotCleanReason), DupVerts.ToString(), DupTris.ToString(),
            DegenerateExact.ToString(), PlcValid ? "1" : "0", VolumeSign.ToString(), NonManifoldEdges.ToString(), InconsistentEdges.ToString(),
            F(MinTriAngle), CapFaces.ToString(), NeedleFaces.ToString(), F(MinDihedral), F(MaxDihedral), EdgesDihedralLt5.ToString(), EdgesDihedralLt10.ToString(),
            EdgesFold.ToString(), F(ThinRatioMax), ThinRatioGt10.ToString(), ThinRatioHits.ToString(), UnreferencedVerts.ToString(), DtVertices.ToString(),
            DtNotInserted.ToString(), DtTrisSkipped.ToString(), InputEdges.ToString(), MissingEdges.ToString(),
            InputTrisForDt.ToString(), MissingFacets.ToString(), DtCells.ToString(), F(MsChecks), F(MsDt), F(MsTotal) });
    }

    static string Q(string s) { return "\"" + (s ?? "").Replace("\"", "'") + "\""; }
}

static class CensusCore
{
    public const double CapAngle = 170.0;     // a triangle with an angle >= this is a cap face
    public const double NeedleAngle = 5.0;    // a triangle with a smallest angle < this is a needle face (reported only)

    /// <summary> all census numbers of the mesh; computeDt / computeThin switch the two costly parts </summary>
    public static CensusRow Measure(DMesh3 mesh, bool computeDt = true, bool computeThin = true)
    {
        var sw = Stopwatch.StartNew();
        var r = new CensusRow();
        var tris = new List<Index3i>();
        foreach (int t in mesh.TriangleIndices()) tris.Add(mesh.GetTriangle(t));
        r.Tris = tris.Count;
        // only the vertices that a triangle uses count: an unreferenced vertex would change the bounds, the DT and the duplicate counts
        var pos = new List<Vector3d>();
        var compact = new Dictionary<int, int>();
        foreach (var t in tris)
            for (int k = 0; k < 3; ++k)
                if (!compact.ContainsKey(t[k])) { compact[t[k]] = pos.Count; pos.Add(mesh.GetVertex(t[k])); }
        r.Verts = pos.Count;
        r.UnreferencedVerts = mesh.VertexCount - pos.Count;
        for (int i = 0; i < tris.Count; ++i) tris[i] = new Index3i(compact[tris[i].a], compact[tris[i].b], compact[tris[i].c]);

        // duplicate vertex positions (exact) and canonical ids
        var canon = new int[pos.Count];
        var byPos = new Dictionary<(double, double, double), int>();
        for (int i = 0; i < pos.Count; ++i) {
            var key = (pos[i].x, pos[i].y, pos[i].z);
            if (byPos.TryGetValue(key, out int first)) { canon[i] = first; r.DupVerts++; } else { byPos[key] = i; canon[i] = i; }
        }
        // duplicate triangles (same canonical vertex set) and exactly degenerate triangles
        var seenTri = new HashSet<(int, int, int)>();
        foreach (var t in tris) {
            int a = canon[t.a], b = canon[t.b], c = canon[t.c];
            var k = Sort3(a, b, c);
            if (!seenTri.Add(k)) r.DupTris++;
            if (IsExactlyDegenerate(pos[t.a], pos[t.b], pos[t.c])) r.DegenerateExact++;
        }

        // manifoldness, orientation and volume
        var edges = new Dictionary<long, List<(int tri, bool forward)>>();
        for (int ti = 0; ti < tris.Count; ++ti) {
            var t = tris[ti];
            for (int k = 0; k < 3; ++k) {
                int a = t[k], b = t[(k + 1) % 3];
                long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
                if (!edges.TryGetValue(key, out var l)) edges[key] = l = new List<(int, bool)>(2);
                l.Add((ti, a < b));
            }
        }
        r.Closed = true;
        foreach (var kv in edges) {
            int n = kv.Value.Count;
            if (n == 1) r.Closed = false;
            else if (n > 2) r.NonManifoldEdges++;
            else if (kv.Value[0].forward == kv.Value[1].forward) r.InconsistentEdges++;
        }
        double vol6 = 0;
        Vector3d o = pos.Count > 0 ? pos[0] : Vector3d.Zero;    // relative to a vertex: a small mesh far from the origin keeps its sign
        foreach (var t in tris) vol6 += (pos[t.a] - o).Dot((pos[t.b] - o).Cross(pos[t.c] - o));
        r.VolumeSign = vol6 > 0 ? 1 : vol6 < 0 ? -1 : 0;

        // library defect flags (exact self-intersection test among them) and the PLC criterion of the paper
        var defects = MeshRobustRepair.FindDefects(mesh);
        r.Defects = defects.ToString().Replace(", ", "|");
        r.NotCleanReason = MeshRobustRepair.DescribeDefects(defects);
        bool selfInt = (defects & MeshRobustRepair.Defects.SelfIntersections) != 0;
        r.PlcValid = !selfInt && r.DegenerateExact == 0 && r.DupVerts == 0 && r.DupTris == 0 && r.Tris > 0;

        // triangle angles
        double minAng = 180;
        foreach (var t in tris) {
            double m = 180, mx = 0;
            for (int k = 0; k < 3; ++k) {
                double a = Angle(pos[t[k]], pos[t[(k + 1) % 3]], pos[t[(k + 2) % 3]]);
                m = Math.Min(m, a); mx = Math.Max(mx, a);
            }
            if (mx >= CapAngle) r.CapFaces++;
            if (m < NeedleAngle) r.NeedleFaces++;
            minAng = Math.Min(minAng, m);
        }
        r.MinTriAngle = r.Tris > 0 ? minAng : double.NaN;

        // interior dihedral angles at the edges whose two triangles run opposite ways (outward normals if the volume is positive).
        // The sign comes from the whole mesh: a cavity shell oriented inward keeps its stored orientation (the solid is outside it).
        double minDih = double.MaxValue, maxDih = double.MinValue;
        foreach (var kv in edges) {
            if (kv.Value.Count != 2 || kv.Value[0].forward == kv.Value[1].forward) continue;
            var (t1, _) = kv.Value[0].forward ? kv.Value[0] : kv.Value[1];   // the triangle that runs a -> b with a < b
            var (t2, _2) = kv.Value[0].forward ? kv.Value[1] : kv.Value[0];
            int a = (int)(kv.Key >> 32), b = (int)(kv.Key & 0xFFFFFFFF);
            Vector3d n1 = Normal(pos[tris[t1].a], pos[tris[t1].b], pos[tris[t1].c]);
            Vector3d n2 = Normal(pos[tris[t2].a], pos[tris[t2].b], pos[tris[t2].c]);
            if (n1 == Vector3d.Zero || n2 == Vector3d.Zero) continue;     // a degenerate triangle has no normal (degenerate_exact counts them)
            Vector3d e = (pos[b] - pos[a]).Normalized;
            double phi = Math.Atan2(n1.Cross(n2).Dot(e), n1.Dot(n2)) * 180.0 / Math.PI;    // turn at the edge, > 0 at a convex edge of an outward mesh
            if (r.VolumeSign < 0) phi = -phi;
            if (Math.Abs(phi) >= 175) ++r.EdgesFold;      // the two triangles fold onto each other: an interior dihedral near 0 or near 360
            double dih = 180.0 - phi;
            if (double.IsNaN(dih)) continue;
            if (dih < 5) r.EdgesDihedralLt5++;
            if (dih < 10) r.EdgesDihedralLt10++;
            minDih = Math.Min(minDih, dih);
            maxDih = Math.Max(maxDih, dih);
        }
        r.MinDihedral = minDih == double.MaxValue ? double.NaN : minDih;
        r.MaxDihedral = maxDih == double.MinValue ? double.NaN : maxDih;
        r.MsChecks = sw.Elapsed.TotalMilliseconds;

        if (computeThin && r.Tris > 0) Thin(mesh, tris, pos, r);
        if (computeDt && r.Tris > 0) Dt(tris, pos, canon, r);
        r.MsTotal = sw.Elapsed.TotalMilliseconds;
        return r;
    }

    static (int, int, int) Sort3(int a, int b, int c)
    {
        if (a > b) { int t = a; a = b; b = t; }
        if (b > c) { int t = b; b = c; c = t; }
        if (a > b) { int t = a; a = b; b = t; }
        return (a, b, c);
    }

    public static bool IsExactlyDegenerate(Vector3d a, Vector3d b, Vector3d c)
    {
        return ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y)) == 0
            && ExactPredicates.Orient2d(new Vector2d(a.y, a.z), new Vector2d(b.y, b.z), new Vector2d(c.y, c.z)) == 0
            && ExactPredicates.Orient2d(new Vector2d(a.z, a.x), new Vector2d(b.z, b.x), new Vector2d(c.z, c.x)) == 0;
    }

    /// <summary> angle at p between the directions to q and r, degrees (atan2 form, stable for tiny and for near-180 angles) </summary>
    static double Angle(Vector3d p, Vector3d q, Vector3d r)
    {
        Vector3d u = q - p, v = r - p;
        return Math.Atan2(u.Cross(v).Length, u.Dot(v)) * 180.0 / Math.PI;
    }

    static Vector3d Normal(Vector3d a, Vector3d b, Vector3d c)
    {
        Vector3d n = (b - a).Cross(c - a);
        double l = n.Length;
        return l > 0 ? n / l : Vector3d.Zero;
    }

    /// <summary>
    /// Thin-feature ratio per triangle: its longest edge over the distance along the inward normal to the next triangle of the mesh
    /// (a ray from the centroid, first hit). Approximate: one ray per triangle, inward by the orientation of the mesh (the sign of its volume),
    /// meaningless on an open or inconsistently oriented mesh (the columns closed and inconsistent_edges say so).
    /// </summary>
    static void Thin(DMesh3 mesh, List<Index3i> tris, List<Vector3d> pos, CensusRow r)
    {
        var tree = new DMeshAABBTree3(mesh, true);
        var bounds = new AxisAlignedBox3d(pos[0]);
        foreach (var q in pos) bounds.Contain(q);
        double diag = bounds.Diagonal.Length, tiny = 1e-9 * diag;
        double sgn = r.VolumeSign >= 0 ? -1.0 : 1.0;   // inward = against the outward normal
        double max = 0; int gt10 = 0, hits = 0;
        int ti = 0;
        foreach (int tid in mesh.TriangleIndices()) {
            ++ti;
            mesh.GetTriVertices(tid, ref tmpA, ref tmpB, ref tmpC);
            Vector3d n = Normal(tmpA, tmpB, tmpC);
            if (n == Vector3d.Zero) continue;
            Vector3d c = (tmpA + tmpB + tmpC) / 3.0;
            var ray = new Ray3d(c + sgn * n * tiny, sgn * n);
            int hit = tree.FindNearestHitTriangle(ray);
            if (hit == DMesh3.InvalidID || hit == tid) continue;
            mesh.GetTriVertices(hit, ref tmpD, ref tmpE, ref tmpF);
            var q = new IntrRay3Triangle3(ray, new Triangle3d(tmpD, tmpE, tmpF));
            if (!q.Find()) continue;
            double dist = q.RayParameter + tiny;
            double longest = Math.Max((tmpA - tmpB).Length, Math.Max((tmpB - tmpC).Length, (tmpC - tmpA).Length));
            double ratio = longest / dist;
            ++hits;
            if (ratio > max) max = ratio;
            if (ratio > 10) ++gt10;
        }
        r.ThinRatioMax = hits > 0 ? max : double.NaN;
        r.ThinRatioGt10 = gt10;
        r.ThinRatioHits = hits;
    }
    [ThreadStatic] static Vector3d tmpA, tmpB, tmpC, tmpD, tmpE, tmpF;

    /// <summary> DT scale of the box around the input: far enough that the input's hull facets stay facets (section 9 of the design note) </summary>
    public const double BoxFactor = 1e6;

    /// <summary>
    /// The Delaunay tetrahedralization of the distinct input vertices (plus the 8 corners of a box BoxFactor diagonals around them, which
    /// stand in for infinity), and how many input segments and facets it lacks: the Steiner work of segment and face recovery is driven by them.
    /// With cospherical vertices the DT is one of several; the counts then depend on the tie-break (Delaunay3's default). Hull facets that are
    /// within about 1e-6 of coplanar with a neighbouring hull facet can be reported missing: the box is a finite stand-in for infinity.
    /// Vertices that Delaunay3 does not insert and the triangles at them are counted (dt_not_inserted, dt_tris_skipped), not hidden.
    /// </summary>
    static void Dt(List<Index3i> tris, List<Vector3d> pos, int[] canon, CensusRow r)
    {
        var sw = Stopwatch.StartNew();
        var bb = new AxisAlignedBox3d(pos[0]);
        foreach (var p in pos) bb.Contain(p);
        double diag = Math.Max(bb.Diagonal.Length, 1e-300);
        Vector3d ctr = bb.Center;
        double half = BoxFactor * diag;
        var dt = new Delaunay3(new AxisAlignedBox3d(ctr - new Vector3d(half, half, half), ctr + new Vector3d(half, half, half)));
        dt.RefinementSupport = true;
        var order = Enumerable.Range(0, pos.Count).Where(i => canon[i] == i)
            .OrderBy(i => (long)((pos[i].x - bb.Min.x) / diag * 64) * 4194304L + (long)((pos[i].y - bb.Min.y) / diag * 64) * 2048L + (long)((pos[i].z - bb.Min.z) / diag * 64))
            .ToList();
        var dtv = new int[pos.Count];
        for (int i = 0; i < dtv.Length; ++i) dtv[i] = -1;
        foreach (int i in order) {
            if (dt.Insert(pos[i], -1, 0, out int v) == Delaunay3.InsertResult.Inserted) dtv[i] = v;
        }
        r.DtVertices = dtv.Count(v => v >= 0);
        r.DtNotInserted = order.Count - r.DtVertices;      // Failed, Outside or TooClose: the triangles at these vertices are skipped below
        r.DtCells = dt.CellCount;
        var seenE = new HashSet<long>();
        var seenT = new HashSet<(int, int, int)>();
        foreach (var t in tris) {
            int a = dtv[canon[t.a]], b = dtv[canon[t.b]], c = dtv[canon[t.c]];
            if (a < 0 || b < 0 || c < 0 || a == b || b == c || a == c) { ++r.DtTrisSkipped; continue; }
            var abc = new[] { a, b, c };
            for (int k = 0; k < 3; ++k) {
                int u = abc[k], w = abc[(k + 1) % 3];
                long key = u < w ? ((long)u << 32) | (uint)w : ((long)w << 32) | (uint)u;
                if (seenE.Add(key)) {
                    r.InputEdges++;
                    if (!dt.IsEdge(u, w, out int _)) r.MissingEdges++;
                }
            }
            if (seenT.Add(Sort3(a, b, c))) {
                r.InputTrisForDt++;
                if (!dt.IsFacet(a, b, c, out int _, out int __)) r.MissingFacets++;
            }
        }
        r.MsDt = sw.Elapsed.TotalMilliseconds;
    }
}
