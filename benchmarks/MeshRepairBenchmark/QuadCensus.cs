// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Stage 0 census of the quad remesher (docs/internal/research/QUAD_CONES_INTEGER_SEAMS_2026-12.md, research track 5). A probe only: it reads the
// cross field and the position field that a QuadRemesher run has used (qr.Positions and its Field), so what it measures is the field
// of the library as it is on this ref. No library code is changed.
//
// What it counts per run (all keys start with c_):
//   topology      c_chi, c_comps, c_closed of the mesh the position field belongs to
//   cones         c_idx_sum (the field's index sum; equals c_chi for a consistent field), c_nsing (singular faces), c_min_sing = 4 |chi|,
//                 c_idx_hist, c_pairs (singular faces with an opposite sign partner within 3 triangle rings)
//                 c_wrap_ties (face edges whose wrapped field difference is an exact half turn, CrossField.HalfTurnTies)
//   dislocations  c_burg (non singular triangles whose three integer offsets, brought into one frame by the quarter turns of the
//                 transport, do not sum to zero: dislocations of the position field), c_burg_reliable (all three links agree to 0.25 s),
//                 c_k_mismatch (triangles where the sum of the quarter turns disagrees with the field's index: a check of the probe's sign
//                 convention, 0 on a correct probe), c_novote (triangle slots without a vote)
//   thin walls    c_thin_all (share of sampled faces whose inward ray hits the surface within half a target edge), c_thin_sing (the same
//                 for singular faces), c_thin_burg (the same for the dislocation triangles)
//   integer map   (BENCH_QUAD_CENSUS_FLOW=1) c_flow_status, c_flow_inverted, c_flow_area_ratio, c_flow_area_after_flow, c_flow_frozen
internal static class QuadCensus
{
    static (int, int) Rot((int, int) v, int k) { k = ((k % 4) + 4) % 4; for (int i = 0; i < k; ++i) v = (-v.Item2, v.Item1); return v; }

    public static void Run(PositionField pf, double target, Dictionary<string, object> r, bool flow, bool flipSign = false, DPolyMesh result = null, double resultScale = 1.0, bool patches = false)
    {
        if (pf == null || pf.L0 == null || pf.Field == null || pf.Origins == null) { r["c_status"] = "no_position_field"; return; }
        DMesh3 m = pf.Mesh; CrossField cf = pf.Field;
        PositionField.Level L = pf.L0;
        r["c_status"] = "ok";
        // ---- topology
        int V = m.VertexCount, E = m.EdgeCount, F = m.TriangleCount;
        r["c_V"] = V; r["c_E"] = E; r["c_F"] = F; r["c_chi"] = V - E + F; r["c_closed"] = m.IsClosed();
        {
            var uf = new int[m.MaxVertexID]; for (int i = 0; i < uf.Length; ++i) uf[i] = i;
            Func<int, int> find = null; find = x => { while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; } return x; };
            foreach (int t in m.TriangleIndices()) { Index3i tv = m.GetTriangle(t); int a = find(tv.a), b = find(tv.b), c = find(tv.c); if (a != b) uf[b] = a; a = find(tv.a); c = find(tv.c); if (a != c) uf[c] = a; }
            r["c_comps"] = m.VertexIndices().Select(v => find(v)).Distinct().Count();
        }
        // ---- cones
        r["c_idx_sum"] = cf.IndexSum; r["c_wrap_ties"] = cf.HalfTurnTies; r["c_nsing"] = cf.SingularFaces.Count; r["c_min_sing"] = 4 * Math.Abs(V - E + F);
        r["c_idx_hist"] = string.Join(",", cf.IndexHistogram.Select(kv => kv.Key + ":" + kv.Value));
        var sing = new Dictionary<int, int>();
        foreach (int t in cf.SingularFaces) sing[t] = cf.FaceIndex(t);
        int withPartner = 0; var dipoleFaces = new List<int>(); var lonelyFaces = new List<int>();
        foreach (var kv in sing) {
            int sgn = Math.Sign(kv.Value); var seen = new HashSet<int> { kv.Key }; var frontier = new List<int> { kv.Key }; bool found = false;
            for (int depth = 0; depth < 3 && !found; ++depth) {
                var next = new List<int>();
                foreach (int t in frontier) { Index3i nb = m.GetTriNeighbourTris(t); for (int e = 0; e < 3; ++e) { int u = nb[e]; if (u < 0 || !seen.Add(u)) continue; next.Add(u); if (sing.TryGetValue(u, out int iu) && Math.Sign(iu) == -sgn) found = true; } }
                frontier = next;
            }
            if (found) { withPartner++; dipoleFaces.Add(kv.Key); } else lonelyFaces.Add(kv.Key);
        }
        r["c_pairs"] = withPartner;
        // ---- dislocations of the position field
        int[] cidx = pf.ToCompact;
        int burg = 0, burgRel = 0, kMismatch = 0, noVote = 0; long burgL1 = 0;
        var burgFaces = new List<int>(); var kmmFaces = new List<int>();
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t);
            int[] cv = { cidx[tv.a], cidx[tv.b], cidx[tv.c] };
            if (cv[0] < 0 || cv[1] < 0 || cv[2] < 0) continue;
            var d = new (int, int)[3]; var kk = new int[3]; double worst = 0; bool ok = true;
            for (int e = 0; e < 3 && ok; ++e) {
                int i = cv[e], j = cv[(e + 1) % 3]; int slot = -1;
                for (int k = L.AS[i]; k < L.AS[i + 1]; ++k) if (L.AJ[k] == j) { slot = k; break; }
                if (slot < 0) { ok = false; break; }
                pf.SlotOffset(i, slot, out int dq, out int dt, out double mis);
                if (double.IsInfinity(mis)) { noVote++; ok = false; break; }
                worst = Math.Max(worst, mis);
                d[e] = (dq, dt);
                // the quarter turn of j's frame against the frame of i carried into j's tangent plane (Bq): Q_j = Rot^k b
                Vector3d b = L.Bq[slot], q = L.Q[j], n = L.Nrm[j];
                double ang = Math.Atan2(n.Dot(b.Cross(q)), b.Dot(q));
                kk[e] = ((int)Math.Round(ang / (Math.PI / 2)) % 4 + 4) % 4;
                if (flipSign) kk[e] = (4 - kk[e]) % 4;
            }
            if (!ok) continue;
            int ksum = (kk[0] + kk[1] + kk[2]) % 4;
            bool singular = sing.ContainsKey(t);
            if ((ksum != 0) != singular) { kMismatch++; kmmFaces.Add(t); }
            if (singular || ksum != 0) continue;
            // d0 in frame a; d1 (frame b) into a by Rot^k0; d2 (frame c) into a by Rot^(k0+k1)
            var s0 = d[0]; var s1 = Rot(d[1], kk[0]); var s2 = Rot(d[2], kk[0] + kk[1]);
            int bx = s0.Item1 + s1.Item1 + s2.Item1, by = s0.Item2 + s1.Item2 + s2.Item2;
            if (bx != 0 || by != 0) {
                burg++; burgL1 += Math.Abs(bx) + Math.Abs(by); burgFaces.Add(t);
                if (worst <= 0.25) burgRel++;
            }
        }
        r["c_burg"] = burg; r["c_burg_reliable"] = burgRel; r["c_burg_l1"] = burgL1; r["c_k_mismatch"] = kMismatch; r["c_novote"] = noVote;
        // ---- thin walls
        double diag = m.GetBounds().DiagonalLength; double eps = 1e-6 * diag;
        var tree = new DMeshAABBTree3(m, true);
        Func<int, bool> thin = t => {
            Vector3d c = m.GetTriCentroid(t), nn = m.GetTriNormal(t);
            if (!(nn.Length > 0.5)) return false;
            var ray = new Ray3d(c - eps * nn, -nn);
            int h = tree.FindNearestHitTriangle(ray);
            if (h < 0) return false;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, cc = Vector3d.Zero; m.GetTriVertices(h, ref a, ref b, ref cc);
            var it = new IntrRay3Triangle3(ray, new Triangle3d(a, b, cc));
            if (!it.Find()) return false;
            return it.RayParameter + eps < 0.5 * target;
        };
        int stride = Math.Max(1, F / 4000), nAll = 0, thinAll = 0;
        foreach (int t in m.TriangleIndices()) { if (t % stride != 0) continue; nAll++; if (thin(t)) thinAll++; }
        int thinS = sing.Keys.Count(thin), thinB = burgFaces.Count(thin);
        r["c_thin_all"] = nAll == 0 ? double.NaN : thinAll / (double)nAll;
        r["c_thin_sing"] = sing.Count == 0 ? double.NaN : thinS / (double)sing.Count;
        r["c_thin_burg"] = burgFaces.Count == 0 ? double.NaN : thinB / (double)burgFaces.Count;
        // ---- where the defects sit: the distance to the opposite wall (ray along the inward normal, in target edges), near a sharp crease (a dihedral angle above 45 degrees at an edge of the face)
        {
            Classify(m, tree, target, out double[] thick, out bool[] crease);
            var allF = m.TriangleIndices().ToList();
            r["c_loc_all"] = Hist(allF, thick, crease);
            r["c_loc_dipole"] = Hist(dipoleFaces, thick, crease);
            r["c_loc_lonely"] = Hist(lonelyFaces, thick, crease);
            r["c_loc_kmm"] = Hist(kmmFaces, thick, crease);
            r["c_loc_burg"] = Hist(burgFaces, thick, crease);
            // near thin: the face or a neighbour across an edge is thin (class 0 or 1: the opposite wall within half a target edge)
            Func<int, bool> isThin = t => thick[t] < 0.5;
            Func<int, bool> nearThin = t => { if (isThin(t)) return true; Index3i nb = m.GetTriNeighbourTris(t); for (int e = 0; e < 3; ++e) if (nb[e] >= 0 && isThin(nb[e])) return true; return false; };
            Func<List<int>, int> cntNear = L2 => L2.Count(nearThin);
            r["c_near_all"] = cntNear(allF) / (double)Math.Max(1, allF.Count);
            r["c_near_dipole"] = dipoleFaces.Count == 0 ? double.NaN : cntNear(dipoleFaces) / (double)dipoleFaces.Count;
            r["c_near_kmm"] = kmmFaces.Count == 0 ? double.NaN : cntNear(kmmFaces) / (double)kmmFaces.Count;
            if (result != null && result.FaceCount > 0) {
                var tearFaces = TearFaces(result, tree, resultScale);
                r["c_tear_n"] = tearFaces.Count; r["c_loc_tear"] = Hist(tearFaces, thick, crease);
                r["c_near_tear"] = tearFaces.Count == 0 ? double.NaN : cntNear(tearFaces) / (double)tearFaces.Count;
            }
            // the field at creases: the share of crease faces (an edge with a dihedral angle above 45 degrees) with a cross direction within 15 degrees of that edge
            {
                int nCr = 0, nAl = 0; double cos15 = Math.Cos(Math.PI / 12);
                foreach (int t in allF) {
                    if (!crease[t]) continue;
                    Vector3d nn = m.GetTriNormal(t); Index3i nb = m.GetTriNeighbourTris(t); Index3i tv = m.GetTriangle(t);
                    Vector3d d0 = cf.FaceDirection(t, 0); if (d0.LengthSquared == 0) continue;
                    bool aligned = false, any = false;
                    for (int e = 0; e < 3; ++e) {
                        if (nb[e] < 0 || !(m.GetTriNormal(nb[e]).Dot(nn) < 0.7071)) continue;
                        any = true;
                        Vector3d ev = m.GetVertex(tv[(e + 1) % 3]) - m.GetVertex(tv[e]); double el = ev.Length; if (!(el > 0)) continue; ev /= el;
                        if (Math.Abs(d0.Normalized.Dot(ev)) >= cos15 || Math.Abs(d0.Normalized.Dot(nn.Cross(ev))) >= cos15) aligned = true;
                    }
                    if (!any) continue;
                    nCr++; if (aligned) nAl++;
                }
                r["c_cr_n"] = nCr; r["c_cr_aligned"] = nAl;
            }
            if (patches) PatchTest(m, cf, dipoleFaces, sing, thick, crease, r);
        }
        // ---- the integer map of the pure quad repair (the lattice area over the surface area: a lost handle shows as a ratio below 1)
        if (flow) {
            var sw = Stopwatch.StartNew();
            var rep = new QuadFlowRepair(m, cf, pf, target);
            PureQuadStatus st = PureQuadStatus.NotRequested;
            try { st = rep.Run(); } catch (Exception ex) { r["c_flow_exception"] = ex.GetType().Name; }
            r["c_flow_status"] = st.ToString(); r["c_flow_inverted"] = rep.InvertedTriangles; r["c_flow_area_ratio"] = rep.AreaRatio;
            r["c_flow_area_after_flow"] = rep.AreaRatioAfterFlow; r["c_flow_frozen"] = rep.FrozenEdges; r["c_flow_ms"] = sw.ElapsedMilliseconds;
        }
    }

    // per face: the distance to the opposite wall in target edges (infinity: no hit) and whether the face has an edge with a dihedral angle above 45 degrees
    internal static void Classify(DMesh3 m, DMeshAABBTree3 tree, double target, out double[] thick, out bool[] crease)
    {
        double eps = 1e-6 * m.GetBounds().DiagonalLength;
        thick = new double[m.MaxTriangleID]; crease = new bool[m.MaxTriangleID];
        foreach (int t in m.TriangleIndices()) {
            thick[t] = double.PositiveInfinity;
            Vector3d c = m.GetTriCentroid(t), nn = m.GetTriNormal(t);
            if (nn.Length > 0.5) {
                var ray = new Ray3d(c - eps * nn, -nn);
                int h = tree.FindNearestHitTriangle(ray);
                if (h >= 0) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, cc = Vector3d.Zero; m.GetTriVertices(h, ref a, ref b, ref cc);
                    var it = new IntrRay3Triangle3(ray, new Triangle3d(a, b, cc));
                    if (it.Find()) thick[t] = (it.RayParameter + eps) / target;
                }
            }
            Index3i nb = m.GetTriNeighbourTris(t);
            for (int e = 0; e < 3; ++e) if (nb[e] >= 0 && m.GetTriNormal(nb[e]).Dot(nn) < 0.7071) { crease[t] = true; break; }
        }
    }

    // eight counts: thickness class (below 0.25, below 0.5, below 1, 1 or more or no hit) times near a crease (0 / 1): index = 2 * class + crease
    internal static string Hist(IEnumerable<int> faces, double[] thick, bool[] crease)
    {
        var h = new int[8];
        foreach (int t in faces) { double d = thick[t]; int k = d < 0.25 ? 0 : d < 0.5 ? 1 : d < 1 ? 2 : 3; h[2 * k + (crease[t] ? 1 : 0)]++; }
        return string.Join(",", h);
    }

    // the input faces nearest to the boundary vertices of the result (a directed edge without its reverse); the result may be in the units of the caller
    // while the position field's mesh is scaled by resultScale
    internal static List<int> TearFaces(DPolyMesh res, DMeshAABBTree3 tree, double resultScale)
    {
        var dir = new HashSet<long>(); long nv = res.VertexCount + 1;
        for (int f = 0; f < res.FaceCount; ++f) { int[] fv = res.GetFace(f); for (int k = 0; k < fv.Length; ++k) dir.Add(fv[k] * nv + fv[(k + 1) % fv.Length]); }
        var bv = new SortedSet<int>();
        foreach (long d in dir) { int u = (int)(d / nv), w = (int)(d % nv); if (!dir.Contains(w * nv + u)) { bv.Add(u); bv.Add(w); } }
        var faces = new List<int>();
        foreach (int v in bv) { Vector3d p = res.GetVertex(v) * resultScale; int t = tree.FindNearestTriangle(p); if (t >= 0) faces.Add(t); }
        return faces;
    }

    // does a dipole (or any singular face) persist when the field is computed on an isolated patch? A ball of 15 triangle rings around the face (at most 4000 faces) is cut out
    // as an open mesh, so the opposite wall is in it only if it is reachable over the rim within 15 rings; the field of the patch is computed with default settings.
    // Persisting: a singular face of the same sign within 2 rings of the centre. The controls are non singular faces: a persisting singular face there is spurious
    static void PatchTest(DMesh3 m, CrossField cf, List<int> dipoleFaces, Dictionary<int, int> sing, double[] thick, bool[] crease, Dictionary<string, object> r, int rings = 15, int cap = 4000)
    {
        var nDip = new int[8]; var kDip = new int[8]; var nCtl = new int[8]; var kCtl = new int[8];
        var centres = new List<(int, bool)>();
        int step = Math.Max(1, dipoleFaces.Count / 6);
        for (int i = 0; i < dipoleFaces.Count && centres.Count < 6; i += step) centres.Add((dipoleFaces[i], true));
        var all = m.TriangleIndices().ToList(); int cstep = Math.Max(1, all.Count / 6), nc = 0;
        for (int i = cstep / 2; i < all.Count && nc < 6; i += cstep) if (!sing.ContainsKey(all[i])) { centres.Add((all[i], false)); nc++; }
        int tested = 0, failed = 0, failedDip = 0, failedCtl = 0; var reasons = new SortedDictionary<string, int>();
        foreach (var (c, isDip) in centres) {
            int[] tris = Ball(m, c, rings, cap);
            if (tris.Length < 50) continue;
            var sub = new DSubmesh3(m) { ComputeTriMaps = true }; sub.Compute(tris);
            var cf2 = new CrossField(sub.SubMesh) { AlignCreases = cf.AlignCreases, CreaseAngleDegrees = cf.CreaseAngleDegrees };
            string why = null;
            try { cf2.Compute(); if (!cf2.Success) why = cf2.Status.ToString(); } catch (Exception ex) { why = "exception " + ex.GetType().Name; }
            if (why != null) { failed++; if (isDip) failedDip++; else failedCtl++; reasons[why] = reasons.TryGetValue(why, out int rc) ? rc + 1 : 1; continue; }
            tested++;
            int sc = sub.BaseToSubT[c]; if (sc < 0) continue;
            int sign = isDip ? Math.Sign(sing[c]) : 0; bool kept = false;
            var seen = new HashSet<int> { sc }; var fr = new List<int> { sc };
            for (int d = 0; d <= 2 && !kept; ++d) {
                var next = new List<int>();
                foreach (int t in fr) {
                    int idx = cf2.FaceIndex(t);
                    if (idx != 0 && (!isDip || Math.Sign(idx) == sign)) kept = true;
                    Index3i nb = sub.SubMesh.GetTriNeighbourTris(t);
                    for (int e = 0; e < 3; ++e) { int u = nb[e]; if (u >= 0 && seen.Add(u)) next.Add(u); }
                }
                fr = next;
            }
            double th = thick[c]; int k = th < 0.25 ? 0 : th < 0.5 ? 1 : th < 1 ? 2 : 3; int cls = 2 * k + (crease[c] ? 1 : 0);
            if (isDip) { nDip[cls]++; if (kept) kDip[cls]++; } else { nCtl[cls]++; if (kept) kCtl[cls]++; }
        }
        r["c_patch_tested"] = tested; r["c_patch_failed"] = failed; r["c_patch_failed_dip"] = failedDip; r["c_patch_failed_ctl"] = failedCtl; r["c_patch_reasons"] = string.Join(";", reasons.Select(kv => kv.Key + ":" + kv.Value));
        r["c_patch_dip_n"] = string.Join(",", nDip); r["c_patch_dip_keep"] = string.Join(",", kDip);
        r["c_patch_ctl_n"] = string.Join(",", nCtl); r["c_patch_ctl_spur"] = string.Join(",", kCtl);
    }

    static int[] Ball(DMesh3 m, int centre, int rings, int cap)
    {
        var seen = new HashSet<int> { centre }; var fr = new List<int> { centre };
        for (int d = 0; d < rings && seen.Count < cap; ++d) {
            var next = new List<int>();
            foreach (int t in fr) { Index3i nb = m.GetTriNeighbourTris(t); for (int e = 0; e < 3; ++e) { int u = nb[e]; if (u >= 0 && seen.Count < cap && seen.Add(u)) next.Add(u); } }
            fr = next;
        }
        return seen.ToArray();
    }

    // ------------------------------------------------------------------------------------------ the self test on procedural meshes

    static DMesh3 Torus(double R, double rr, int nu, int nv)
    {
        var m = new DMesh3();
        for (int i = 0; i < nu; ++i)
            for (int j = 0; j < nv; ++j) {
                double u = 2 * Math.PI * i / nu, v = 2 * Math.PI * j / nv;
                m.AppendVertex(new Vector3d((R + rr * Math.Cos(v)) * Math.Cos(u), (R + rr * Math.Cos(v)) * Math.Sin(u), rr * Math.Sin(v)));
            }
        Func<int, int, int> id = (i, j) => ((i % nu) * nv) + (j % nv);
        for (int i = 0; i < nu; ++i)
            for (int j = 0; j < nv; ++j) { m.AppendTriangle(id(i, j), id(i + 1, j), id(i + 1, j + 1)); m.AppendTriangle(id(i, j), id(i + 1, j + 1), id(i, j + 1)); }
        return m;
    }

    // a flat double sheet: two parallel discs of grid triangles joined at the rim by one ring, thickness t (a stand-in for a thin wall)
    static DMesh3 Slab(double w, double h, double t, int n)
    {
        var m = new DMesh3();
        int nx = n, ny = Math.Max(2, (int)(n * h / w));
        Func<int, int, int, int> vid = (i, j, z) => z * (nx + 1) * (ny + 1) + i * (ny + 1) + j;
        for (int z = 0; z < 2; ++z) for (int i = 0; i <= nx; ++i) for (int j = 0; j <= ny; ++j) m.AppendVertex(new Vector3d(w * i / nx, h * j / ny, z * t));
        for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) {
            m.AppendTriangle(vid(i, j, 0), vid(i, j + 1, 0), vid(i + 1, j, 0)); m.AppendTriangle(vid(i + 1, j, 0), vid(i, j + 1, 0), vid(i + 1, j + 1, 0));
            m.AppendTriangle(vid(i, j, 1), vid(i + 1, j, 1), vid(i, j + 1, 1)); m.AppendTriangle(vid(i + 1, j, 1), vid(i + 1, j + 1, 1), vid(i, j + 1, 1));
        }
        Action<int, int, int, int> side = (i0, j0, i1, j1) => { m.AppendTriangle(vid(i0, j0, 0), vid(i1, j1, 1), vid(i1, j1, 0)); m.AppendTriangle(vid(i0, j0, 0), vid(i0, j0, 1), vid(i1, j1, 1)); };
        for (int i = 0; i < nx; ++i) { side(i + 1, 0, i, 0); side(i, ny, i + 1, ny); }
        for (int j = 0; j < ny; ++j) { side(0, j, 0, j + 1); side(nx, j + 1, nx, j); }
        return m;
    }

    // BENCH_REPAIR=quadcensus_selftest: the probe on procedural inputs whose answers are known; prints one JSON row per case and exits 1 if a check fails
    public static int SelfTest()
    {
        int bad = 0;
        Action<string, bool, string> check = (name, ok, what) => { Console.WriteLine((ok ? "PASS " : "FAIL ") + name + ": " + what); if (!ok) bad++; };
        var cases = new List<(string name, DMesh3 mesh, double edge)> {
            ("sphere", new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 24 }.Generate().MakeDMesh(), 0.2),
            ("torus", Torus(1, 0.35, 60, 24), 0.2),
            ("slab", Slab(2, 1, 0.05, 20), 0.2),
        };
        foreach (var c in cases) {
            var qr = new QuadRemesher(c.mesh) { TargetEdgeLength = c.edge, RemeshRetry = false, ClosedOutputGuard = false };
            qr.Compute();
            var row = new Dictionary<string, object>();
            double te = qr.Positions.TargetEdgeLength; Run(qr.Positions, te, row, false);
            Console.WriteLine(c.name + " " + qr.Status + " " + string.Join(" ", row.Select(kv => kv.Key + "=" + kv.Value)));
            double chi = Convert.ToDouble(row["c_chi"]), idx = Convert.ToDouble(row["c_idx_sum"]);
            check(c.name + " index sum equals chi", Math.Abs(chi - idx) < 1e-6, "chi " + chi + " index sum " + idx);
            // (at the sharp rim of the slab the quarter turn of the transport can differ from the field's matching: reported there, asserted on the smooth shapes)
            if (c.name != "slab") check(c.name + " the quarter turns agree with the field's index (probe sign convention)", Convert.ToInt32(row["c_k_mismatch"]) == 0, "mismatch " + row["c_k_mismatch"]);
            else Console.WriteLine("INFO slab quarter turn mismatches at the rim: " + row["c_k_mismatch"]);
            if (c.name == "slab") check("slab is thin (the sheets, not the four rim walls)", Convert.ToDouble(row["c_thin_all"]) > 0.8, "share " + row["c_thin_all"]);
            else check(c.name + " is not thin", Convert.ToDouble(row["c_thin_all"]) < 0.05, "share " + row["c_thin_all"]);
            // the probe must see defects it claims to see: a shifted origin of a vertex in every 9th vertex raises the dislocation count; the flipped sign raises it too
            int base0 = Convert.ToInt32(row["c_burg"]);
            var pf = qr.Positions; var saved = (Vector3d[])pf.Origins.Clone();
            var savedQ = (Vector3d[])pf.L0.Q.Clone(); var savedT = (Vector3d[])pf.L0.T.Clone();
            // (every 9th vertex gets a lattice turned by 30 degrees and moved by a third of a cell in each direction: its offsets to the neighbours stop being a difference of labels)
            double ca = Math.Cos(Math.PI / 6), sa = Math.Sin(Math.PI / 6);
            for (int v = 0; v < pf.Origins.Length; v += 9) {
                Vector3d q = pf.L0.Q[v], t = pf.L0.T[v];
                pf.L0.Q[v] = ca * q + sa * t; pf.L0.T[v] = -sa * q + ca * t;
                pf.Origins[v] = pf.Origins[v] + te / 3 * (q + t);
            }
            var row2 = new Dictionary<string, object>(); Run(pf, te, row2, false);
            Array.Copy(saved, pf.Origins, saved.Length); Array.Copy(savedQ, pf.L0.Q, savedQ.Length); Array.Copy(savedT, pf.L0.T, savedT.Length);
            check(c.name + " detects shifted origins", Convert.ToInt32(row2["c_burg"]) > 3 * base0 + 10, "dislocations " + base0 + " -> " + row2["c_burg"]);
            var row3 = new Dictionary<string, object>(); Run(pf, te, row3, false, flipSign: true);
            check(c.name + " the wrong sign convention is caught", Convert.ToInt32(row3["c_k_mismatch"]) > 0 || Convert.ToInt32(row3["c_burg"]) > 3 * base0 + 10, "k mismatch " + row3["c_k_mismatch"] + ", dislocations " + row3["c_burg"]);
        }
        // ---- canaries of the location code (stage 0b)
        {
            DMesh3 slab = Slab(2, 1, 0.05, 20), tor = Torus(1, 0.35, 60, 24);
            double ds = slab.GetBounds().Max.z;
            var comb = new DMesh3(slab); var shift = new Vector3d(10, 0, 0);
            int nSlabTris = slab.TriangleCount;
            var vmap = new int[tor.MaxVertexID];
            foreach (int v in tor.VertexIndices()) vmap[v] = comb.AppendVertex(tor.GetVertex(v) + shift);
            foreach (int t in tor.TriangleIndices()) { Index3i tv = tor.GetTriangle(t); comb.AppendTriangle(vmap[tv.a], vmap[tv.b], vmap[tv.c]); }
            var tree = new DMeshAABBTree3(comb, true);
            Classify(comb, tree, 0.2, out double[] thick, out bool[] crease);
            var slabF = Enumerable.Range(0, nSlabTris).ToList(); var torF = Enumerable.Range(nSlabTris, comb.TriangleCount - nSlabTris).ToList();
            int[] hs = Hist(slabF, thick, crease).Split(',').Select(int.Parse).ToArray(), ht = Hist(torF, thick, crease).Split(',').Select(int.Parse).ToArray();
            check("canary: every torus face is in the thick class", ht.Take(6).Sum() == 0 && ht.Sum() == torF.Count, "histogram " + string.Join(",", ht));
            check("canary: most slab faces are in the thin classes (the four rim walls are not)", hs.Take(4).Sum() >= 0.8 * slabF.Count, "histogram " + string.Join(",", hs));
            check("canary: the slab's rim faces are marked as creases", hs.Where((x, i) => i % 2 == 1).Sum() > 0 && ht.Where((x, i) => i % 2 == 1).Sum() == 0, "slab crease faces " + hs.Where((x, i) => i % 2 == 1).Sum() + ", torus " + ht.Where((x, i) => i % 2 == 1).Sum());
            // synthetic tear points: a hole boundary on the slab (a lone quad on the sheet) and one on the torus (a lone quad on its outer equator)
            var res = new DPolyMesh();
            int a0 = res.AppendVertex(0.50, 0.40, 0.0), a1 = res.AppendVertex(0.60, 0.40, 0.0), a2 = res.AppendVertex(0.60, 0.50, 0.0), a3 = res.AppendVertex(0.50, 0.50, 0.0);
            res.AppendFace(new[] { a0, a1, a2, a3 });
            var tf = TearFaces(res, tree, 1.0);
            var thinTear = tf.Count(t => thick[t] < 0.5);
            check("canary: tear points on the slab map to thin faces", tf.Count == 4 && thinTear == 4, "faces " + tf.Count + ", thin " + thinTear);
            var res2 = new DPolyMesh();
            Vector3d q0 = new Vector3d(1.35, 0, 0) + shift, q1 = new Vector3d(1.35, 0.1, 0) + shift, q2 = new Vector3d(1.34, 0.1, 0.03) + shift, q3 = new Vector3d(1.34, 0, 0.03) + shift;
            res2.AppendFace(new[] { res2.AppendVertex(q0), res2.AppendVertex(q1), res2.AppendVertex(q2), res2.AppendVertex(q3) });
            var tf2 = TearFaces(res2, tree, 1.0);
            check("canary: tear points on the torus map to thick faces", tf2.Count == 4 && tf2.All(t => !(thick[t] < 0.5)), "faces " + tf2.Count);
            // the tear points of a result in the units of the caller: scaled by resultScale onto the position field's mesh (4 times the slab points lie off the slab at scale 1)
            var resBig = new DPolyMesh();
            resBig.AppendFace(new[] { resBig.AppendVertex(2.0, 0.8, 0), resBig.AppendVertex(2.4, 0.8, 0), resBig.AppendVertex(2.4, 1.2, 0), resBig.AppendVertex(2.0, 1.2, 0) });
            var tf3 = TearFaces(resBig, tree, 0.25); var tf4 = TearFaces(resBig, tree, 1.0);
            check("canary: the scale of the result moves the tear points onto the slab", tf3.Count == 4 && tf3.All(t => thick[t] < 0.5) && tf4.Count(t => thick[t] < 0.5) < 4, "scaled thin " + tf3.Count(t => thick[t] < 0.5) + " of " + tf3.Count + ", unscaled thin " + tf4.Count(t => thick[t] < 0.5));
            // the switch: AlignCreases acts (the share of crease faces whose cross direction is within 15 degrees of the crease edge rises)
            double[] alignShare = new double[2];
            for (int on = 0; on < 2; ++on) {
                var qa = new QuadRemesher(new CappedCylinderGenerator { BaseRadius = 1, TopRadius = 1, Height = 1.5f, Slices = 48 }.Generate().MakeDMesh()) { TargetEdgeLength = 0.14, RemeshRetry = false, ClosedOutputGuard = false, AlignCreases = on == 1, CreaseAngleDegrees = 30 }; qa.Compute();
                var ra = new Dictionary<string, object>(); Run(qa.Positions, qa.Positions.TargetEdgeLength, ra, false);
                alignShare[on] = Convert.ToDouble(ra["c_cr_aligned"]) / Math.Max(1, Convert.ToInt32(ra["c_cr_n"]));
                Console.WriteLine("INFO align creases " + (on == 1) + ": crease faces " + ra["c_cr_n"] + ", aligned " + ra["c_cr_aligned"] + ", singular faces " + ra["c_nsing"] + ", index sum " + ra["c_idx_sum"] + " chi " + ra["c_chi"]);
            }
            check("canary: AlignCreases raises the aligned share at creases to at least 0.9", alignShare[1] >= 0.9 && alignShare[1] > alignShare[0], "off " + alignShare[0].ToString("F2") + ", on " + alignShare[1].ToString("F2"));
            // the patch test on a sphere: a patch that is the whole mesh reproduces the field (identity: the cones persist), and no singular face appears at the controls; a small
            // patch of an intrinsic field does not keep a cone (a cone is global: the patch is a disc with an aligned boundary), so the test is meaningful for dipoles, not for cones
            DMesh3 sph = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 24 }.Generate().MakeDMesh();
            // (an ellipsoid with a bump: a sphere's cones sit at tied places, which another vertex order moves)
            foreach (int v in sph.VertexIndices()) { Vector3d p = sph.GetVertex(v); sph.SetVertex(v, new Vector3d(p.x * 1.0, p.y * 1.3, p.z * 1.7) * (1 + 0.15 * Math.Exp(-8 * (p - new Vector3d(0.6, 0.5, 0.6).Normalized).LengthSquared))); }
            var qrs = new QuadRemesher(sph) { TargetEdgeLength = 0.2, RemeshRetry = false, ClosedOutputGuard = false }; qrs.Compute();
            var pfs = qrs.Positions; var cfs = pfs.Field; var sing = new Dictionary<int, int>(); foreach (int t in cfs.SingularFaces) sing[t] = cfs.FaceIndex(t);
            var treeS = new DMeshAABBTree3(pfs.Mesh, true); Classify(pfs.Mesh, treeS, pfs.TargetEdgeLength, out double[] thS, out bool[] crS);
            var rr = new Dictionary<string, object>(); PatchTest(pfs.Mesh, cfs, sing.Keys.ToList(), sing, thS, crS, rr, 100000, 1000000);
            int nd = ((string)rr["c_patch_dip_n"]).Split(',').Select(int.Parse).Sum(), kd = ((string)rr["c_patch_dip_keep"]).Split(',').Select(int.Parse).Sum();
            int nc2 = ((string)rr["c_patch_ctl_n"]).Split(',').Select(int.Parse).Sum(), kc = ((string)rr["c_patch_ctl_spur"]).Split(',').Select(int.Parse).Sum();
            Console.WriteLine("INFO sphere patch test: cones kept " + kd + " of " + nd + ", spurious at controls " + kc + " of " + nc2 + ", failed " + rr["c_patch_failed"]);
            check("canary: the cones persist on a patch that is the whole mesh (identity)", nd >= 5 && kd >= nd - 1, "kept " + kd + " of " + nd);
            check("canary: no singular face appears at the controls of the sphere patch", nc2 >= 5 && kc <= 1, "spurious " + kc + " of " + nc2);
        }
        return bad == 0 ? 0 : 1;
    }
}
