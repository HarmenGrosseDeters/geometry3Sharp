// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Stage 0 census of the quad remesher (docs/research/QUAD_CONES_INTEGER_SEAMS_2026-12.md, research track 5). A probe only: it reads the
// cross field and the position field that a QuadRemesher run has used (qr.Positions and its Field), so what it measures is the field
// of the library as it is on this ref. No library code is changed.
//
// What it counts per run (all keys start with c_):
//   topology      c_chi, c_comps, c_closed of the mesh the position field belongs to
//   cones         c_idx_sum (the field's index sum; equals c_chi for a consistent field), c_nsing (singular faces), c_min_sing = 4 |chi|,
//                 c_idx_hist, c_pairs (singular faces with an opposite sign partner within 3 triangle rings)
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

    public static void Run(PositionField pf, double target, Dictionary<string, object> r, bool flow, bool flipSign = false)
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
        r["c_idx_sum"] = cf.IndexSum; r["c_nsing"] = cf.SingularFaces.Count; r["c_min_sing"] = 4 * Math.Abs(V - E + F);
        r["c_idx_hist"] = string.Join(",", cf.IndexHistogram.Select(kv => kv.Key + ":" + kv.Value));
        var sing = new Dictionary<int, int>();
        foreach (int t in cf.SingularFaces) sing[t] = cf.FaceIndex(t);
        int withPartner = 0;
        foreach (var kv in sing) {
            int sgn = Math.Sign(kv.Value); var seen = new HashSet<int> { kv.Key }; var frontier = new List<int> { kv.Key }; bool found = false;
            for (int depth = 0; depth < 3 && !found; ++depth) {
                var next = new List<int>();
                foreach (int t in frontier) { Index3i nb = m.GetTriNeighbourTris(t); for (int e = 0; e < 3; ++e) { int u = nb[e]; if (u < 0 || !seen.Add(u)) continue; next.Add(u); if (sing.TryGetValue(u, out int iu) && Math.Sign(iu) == -sgn) found = true; } }
                frontier = next;
            }
            if (found) withPartner++;
        }
        r["c_pairs"] = withPartner;
        // ---- dislocations of the position field
        int[] cidx = pf.ToCompact;
        int burg = 0, burgRel = 0, kMismatch = 0, noVote = 0; long burgL1 = 0;
        var burgFaces = new List<int>();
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
            if ((ksum != 0) != singular) kMismatch++;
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
        return bad == 0 ? 0 : 1;
    }
}
