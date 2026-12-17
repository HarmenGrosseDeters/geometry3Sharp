// Module alphawrap_frame (#2751 item 11): does MeshAlphaWrap give the same result for a model placed at UTM-sized coordinates and for the same placed vertices in a
// local frame? One case = one clean closed Thingi10K model. P = the model scaled by a power of two to a diagonal of about 100 and placed at a UTM-like offset
// (350000, 5650000, 350; the placement rounds, so P is the input); C = P minus an exact grid translation T (a multiple of 1024 near the offset: the subtraction is exact,
// C is the same geometry in a local frame). Wrap(P) and Wrap(C) with the library defaults; Wrap(C) is translated back by T. Row fields: status of each, whether each is clean
// (NotCleanReason), triangle counts, the vertex sampled symmetric distance (a lower bound of the Hausdorff distance) between Wrap(P) and Wrap(C) + T in units of the ulp at the offset magnitude ("hd_ulps"), times.
// Defects (class -> value): status_differs, clean_differs (value 1: P not clean while C is, 2: the other way), hausdorff_gt_8ulp (value: hd_ulps).
// The shipped path (library default CenterInput = true) is measured on the same P and C (fields lib_*, hd_lib_ulps; defects lib_status_differs, lib_frame_loss when the two results differ by more than 2 ulp at the offset magnitude; owner 2026-12-17: identical up to one ulp at a few vertices, not bit for bit); the baselines above use CenterInput = false.
// The environment variable ALPHAFRAME_OFFSET_SCALE (default 1) scales the offset; 0 is the canary (P == C: Hausdorff exactly 0, everything equal).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

static partial class Program
{
    static void AlphaFrame(DMesh3 mesh, double diag, ulong seed)
    {
        double offScale = 1;
        string env = Environment.GetEnvironmentVariable("ALPHAFRAME_OFFSET_SCALE");
        if (!string.IsNullOrEmpty(env)) offScale = double.Parse(env, ci);
        double s = Math.Pow(2, Math.Round(Math.Log(100 / diag, 2)));
        var bb = MeshRepairMetrics.TriangleBounds(mesh);
        Vector3d ctr = bb.Center * s;
        Vector3d u = new Vector3d(350000, 5650000, 350) * offScale;
        // (the placement: scale, move the centre to the offset; the rounding of this sum is the input's own)
        Vector3d T = new Vector3d(Math.Round(u.x / 1024) * 1024, Math.Round(u.y / 1024) * 1024, Math.Round(u.z / 1024) * 1024);
        var P = new DMesh3(mesh, true);
        var C = new DMesh3(mesh, true);
        var C2 = new DMesh3(mesh, true);   // (control: a second local frame, shifted by 1024 in x and y: exact too; the wrap's own dependence on the frame without any precision loss)
        Vector3d T2 = T + new Vector3d(1024, 1024, 0);
        foreach (int v in mesh.VertexIndices()) {
            Vector3d p = mesh.GetVertex(v) * s - ctr + u;
            P.SetVertex(v, p);
            C.SetVertex(v, p - T);
            C2.SetVertex(v, p - T2);
        }
        double ulpU = Math.Pow(2, Math.Floor(Math.Log(Math.Max(1.0, Math.Max(Math.Abs(u.x), Math.Max(Math.Abs(u.y), Math.Abs(u.z)))), 2)) - 52);
        row["scale"] = s; row["ulp_offset"] = ulpU; row["offset_scale"] = offScale;
        if (offScale != 0) {
            // (the local frame must be the same geometry: every vertex of C plus T is bit-identical to P's)
            int bad = 0;
            foreach (int v in P.VertexIndices()) { Vector3d a = P.GetVertex(v), b = C.GetVertex(v) + T, b2 = C2.GetVertex(v) + T2; if (a.x != b.x || a.y != b.y || a.z != b.z || a.x != b2.x || a.y != b2.y || a.z != b2.z) ++bad; }
            row["frame_not_exact"] = bad;
            if (bad > 0) { refused = "the local frame is not exact"; skipped = true; return; }
        }
        var swP = Stopwatch.StartNew();
        // (CenterInput = false on every wrap here: this module measures the frame dependence of the uncentred wrap, and the default would centre P, C and the sweeps itself)
        var wp = new MeshAlphaWrap(P) { CenterInput = false };
        bool okP = wp.Compute();
        row["wrap_p_ms"] = swP.ElapsedMilliseconds;
        var swC = Stopwatch.StartNew();
        var wc = new MeshAlphaWrap(C) { CenterInput = false };
        bool okC = wc.Compute();
        row["wrap_c_ms"] = swC.ElapsedMilliseconds;
        var wc2 = new MeshAlphaWrap(C2) { CenterInput = false };
        bool okC2 = wc2.Compute();
        row["status_c2"] = wc2.Status.ToString();
        // (canary on every case: the same input twice gives the same bits; if not, the distances below mean nothing)
        var wc3 = new MeshAlphaWrap(C) { CenterInput = false };
        bool okC3 = wc3.Compute();
        bool detSame = okC3 == okC && wc3.Status == wc.Status && (!okC || SamePositions(wc.Result, wc3.Result) && wc.Result.TriangleCount == wc3.Result.TriangleCount);
        row["canary_deterministic"] = detSame;
        if (!detSame) Defect("canary_not_deterministic", 1);
        row["status_p"] = wp.Status.ToString(); row["status_c"] = wc.Status.ToString();
        row["ok_p"] = okP; row["ok_c"] = okC;
        if (wp.Status != wc.Status || okP != okC) Defect("status_differs", 1);
        if (okP && wp.Result == null || okC && wc.Result == null) { Defect("result_null", 1); return; }   // (a wrap that reports success without a result is a defect, not a skip)
        if (!okP || !okC) { if (okP == okC) refused = "both refused: " + wp.Status; return; }
        DMesh3 rp = wp.Result, rc = wc.Result;
        foreach (int v in rc.VertexIndices()) rc.SetVertex(v, rc.GetVertex(v) + T);
        row["tris_p"] = rp.TriangleCount; row["tris_c"] = rc.TriangleCount;
        row["tris_ratio"] = (double)rc.TriangleCount / Math.Max(1, rp.TriangleCount);
        row["used_alpha_p"] = wp.UsedAlpha; row["used_alpha_c"] = wc.UsedAlpha;
        string ncP = MeshRobustRepair.NotCleanReason(rp, true), ncC = MeshRobustRepair.NotCleanReason(rc, true);
        row["clean_p"] = ncP == ""; row["clean_c"] = ncC == "";
        if (ncP != "") row["not_clean_p"] = Head(ncP);
        if (ncC != "") row["not_clean_c"] = Head(ncC);
        if ((ncP == "") != (ncC == "")) Defect("clean_differs", ncP != "" ? 1 : 2);
        // (the distance between two results: the largest distance of a vertex of one to the surface of the other, both ways; a sample of the Hausdorff distance, a lower bound of it)
        Func<DMesh3, DMesh3, double> dist = (A, B) => {
            double m = 0;
            var ta = new DMeshAABBTree3(A, true); var tb = new DMeshAABBTree3(B, true);
            foreach (int v in B.VertexIndices()) { ta.FindNearestTriangle(B.GetVertex(v), out double d2); m = Math.Max(m, Math.Sqrt(d2)); }
            foreach (int v in A.VertexIndices()) { tb.FindNearestTriangle(A.GetVertex(v), out double d2); m = Math.Max(m, Math.Sqrt(d2)); }
            return m;
        };
        double hdSample = dist(rp, rc);   // (a sample of the Hausdorff distance, so a lower bound of it)
        // (the shipped path, #2751: the same P and C with the library default CenterInput (true): the wrap centres its input itself. Expected: Wrap(P) and Wrap(C) + T are identical in the centred frame, and in the world frames up to one ulp of a coordinate at a few vertices (#2965: where C has a lattice shift of its own, the C side is moved back by two roundings, fl(fl(c + S_C) + T), P by one, fl(c + S_P); they differ at the ties of the second rounding),
        // (both are moved to the same lattice frame; the lattice shift is translation consistent), so hd_lib_ulps is 0 or about one ulp of a coordinate (at most 2 ulp at the offset magnitude); "lib_frame_loss" above that. hd_lib_vs_off_*: the
        // library result against the uncentred wrap in the same frame (information, no defect))
        var wpl = new MeshAlphaWrap(P);
        var wcl = new MeshAlphaWrap(C);
        bool okPl = wpl.Compute(), okCl = wcl.Compute();
        row["lib_status_p"] = wpl.Status.ToString(); row["lib_status_c"] = wcl.Status.ToString();
        if (okPl != okCl || wpl.Status != wcl.Status) Defect("lib_status_differs", 1);
        if (okPl && okCl && wpl.Result != null && wcl.Result != null) {
            DMesh3 rpl = wpl.Result, rcl = wcl.Result;
            foreach (int v in rcl.VertexIndices()) rcl.SetVertex(v, rcl.GetVertex(v) + T);
            row["tris_lib_p"] = rpl.TriangleCount; row["tris_lib_c"] = rcl.TriangleCount;
            bool same = rpl.TriangleCount == rcl.TriangleCount && SamePositions(rpl, rcl);
            double hl = same ? 0 : dist(rpl, rcl);
            row["lib_same_bits"] = same;
            if (!same) {
                row["lib_diff_kind"] = DiffKind(rpl, rcl, ulpU, out int nDiff, out double maxDiffUlps);
                row["lib_diff_vertices"] = nDiff; row["lib_diff_max_ulps"] = maxDiffUlps;
            }
            row["hd_lib_ulps"] = hl / ulpU;
            row["hd_lib_vs_off_p_ulps"] = dist(rpl, rp) / ulpU;
            row["hd_lib_vs_off_c_ulps"] = dist(rcl, rc) / ulpU;
            if (hl > 2 * ulpU) Defect("lib_frame_loss", hl / ulpU);   // (one ulp of a coordinate at a few vertices is the contract, #2965)
        }
        if (!okC2 || wc2.Result == null || wc2.Status != wc.Status) {
            // (without the control the main oracle cannot fire: say so, never skip silently)
            Defect("control_failed", 1);
            row["control_failed"] = true;
        } else {
            DMesh3 rc2 = wc2.Result;
            foreach (int v in rc2.VertexIndices()) rc2.SetVertex(v, rc2.GetVertex(v) + T2);
            double hcc = dist(rc, rc2);
            row["hd_control_ulps"] = hcc / ulpU; row["hd_control_over_alpha"] = hcc / Math.Max(1e-300, wp.UsedAlpha);
            row["tris_c2"] = rc2.TriangleCount;
            row["hd_loss_ratio"] = hdSample / Math.Max(hcc, ulpU);
        }
        row["hd_ulps"] = hdSample / ulpU;
        row["hd_over_alpha"] = hdSample / Math.Max(1e-300, wp.UsedAlpha);
        // (a frame loss shows as a distance P to C above the control distance C to C2 (both exact frames): "frame_loss" with the ratio as value; "hausdorff_gt_8ulp" is kept as the first, cruder criterion)
        row["hd_gt_8ulp"] = hdSample > 8 * ulpU;   // (a number only; the criterion is the ratio to the control, see README)
        if (row.ContainsKey("hd_loss_ratio") && (double)row["hd_loss_ratio"] > 2) Defect("frame_loss", (double)row["hd_loss_ratio"]);
        // (the separating probes, #2751: how the wrap's result moves with the size of an exact translation of the local frame (2^e, e = -12 .. 6 step 2), and with a 1 ulp perturbation of one input vertex
        // (no translation): the second is the wrap's own sensitivity to input noise; distances in units of alpha, in the global frame)
        double alphaU = Math.Max(1e-300, wp.UsedAlpha);
        for (int e = -12; e <= 6; e += 2) {
            var Ce = new DMesh3(C, true);
            Vector3d sh = new Vector3d(Math.Pow(2, e), Math.Pow(2, e), Math.Pow(2, e));
            foreach (int v in Ce.VertexIndices()) Ce.SetVertex(v, Ce.GetVertex(v) + sh);
            var we = new MeshAlphaWrap(Ce) { CenterInput = false };
            bool oke = we.Compute();
            string key = "sweep_e" + (e < 0 ? "m" : "p") + Math.Abs(e);
            if (!oke || we.Result == null || we.Status != wc.Status) { row[key + "_failed"] = true; continue; }
            DMesh3 re = we.Result;
            foreach (int v in re.VertexIndices()) re.SetVertex(v, re.GetVertex(v) - sh + T);
            row[key + "_hd_over_alpha"] = dist(rc, re) / alphaU;
            row[key + "_tris"] = re.TriangleCount;
        }
        // (the exact-shift sweep, #2751: the sweep above adds 2^e in doubles, which rounds every coordinate that has finer bits, so it mixes the size of the translation with input rounding.
        // Here the model is snapped to a grid of 2^-28 first (coordinates below 2^8, so every sum with a shift up to 2^6, and with the multiples of 1024 of T below 2^23, is exact): the
        // shifts are exact translations and the only thing that changes is the position. Keys "ex_..." in units of alpha, the result compared in the global frame.)
        {
            const double grid = 1.0 / (1 << 28);
            var G = new DMesh3(C, true);
            foreach (int v in G.VertexIndices()) { Vector3d q = G.GetVertex(v); G.SetVertex(v, new Vector3d(Math.Round(q.x / grid) * grid, Math.Round(q.y / grid) * grid, Math.Round(q.z / grid) * grid)); }
            var wg = new MeshAlphaWrap(G) { CenterInput = false };
            bool okg = wg.Compute();
            row["ex_ok"] = okg;
            if (okg && wg.Result != null) {
                DMesh3 rg = wg.Result;
                row["ex_tris"] = rg.TriangleCount;
                var shifts = new List<(string key, Vector3d sh)>();
                for (int e = -12; e <= 6; e += 2) { double m = Math.Pow(2, e); shifts.Add(("ex_e" + (e < 0 ? "m" : "p") + Math.Abs(e), new Vector3d(m, m, m))); }
                shifts.Add(("ex_utm", T));
                int nf = 0;
                foreach (var (key, sh) in shifts) {
                    var Ge = new DMesh3(G, true);
                    foreach (int v in Ge.VertexIndices()) Ge.SetVertex(v, Ge.GetVertex(v) + sh);
                    // (the exactness is checked, not assumed)
                    foreach (int v in Ge.VertexIndices()) { Vector3d a = Ge.GetVertex(v) - sh, b = G.GetVertex(v); if (a.x != b.x || a.y != b.y || a.z != b.z) { ++nf; break; } }
                    var we = new MeshAlphaWrap(Ge) { CenterInput = false };
                    bool oke = we.Compute();
                    if (!oke || we.Result == null || we.Status != wg.Status) { row[key + "_failed"] = true; continue; }
                    DMesh3 re = we.Result;
                    foreach (int v in re.VertexIndices()) re.SetVertex(v, re.GetVertex(v) - sh);
                    row[key + "_hd_over_alpha"] = dist(rg, re) / alphaU;
                    row[key + "_tris"] = re.TriangleCount;
                }
                // (the prototype of an internal centering, #2751: the same two inputs, G and G + T, each moved by the multiple of a power-of-two lattice (>= the diagonal) nearest to its bounding box centre before
                // the wrap and moved back after; where T is a multiple of the lattice both wraps then see the same bits and must give the same result: "ctr_hd_over_alpha" 0 predicted for every model)
                {
                    double diagG = G.GetBounds().DiagonalLength;
                    double lat = Math.Pow(2, Math.Ceiling(Math.Log(Math.Max(diagG, 1e-300), 2)));
                    Func<DMesh3, Vector3d, DMesh3> wrapCentered = (src, shift) => {
                        var Q = new DMesh3(src, true);
                        Vector3d c = Q.GetBounds().Center;
                        Vector3d L = new Vector3d(Math.Round(c.x / lat) * lat, Math.Round(c.y / lat) * lat, Math.Round(c.z / lat) * lat);
                        foreach (int v in Q.VertexIndices()) Q.SetVertex(v, Q.GetVertex(v) - L);
                        var wq = new MeshAlphaWrap(Q) { CenterInput = false };
                        if (!wq.Compute() || wq.Result == null) return null;
                        DMesh3 rq = wq.Result;
                        foreach (int v in rq.VertexIndices()) rq.SetVertex(v, rq.GetVertex(v) + (L - shift));
                        return rq;
                    };
                    var Gt = new DMesh3(G, true);
                    foreach (int v in Gt.VertexIndices()) Gt.SetVertex(v, Gt.GetVertex(v) + T);
                    DMesh3 r0 = wrapCentered(G, Vector3d.Zero), r1 = wrapCentered(Gt, T);
                    row["ctr_lattice"] = lat;
                    if (r0 == null || r1 == null) row["ctr_failed"] = true;
                    else { row["ctr_hd_over_alpha"] = dist(r0, r1) / alphaU; row["ctr_tris_equal"] = r0.TriangleCount == r1.TriangleCount; }
                }
                row["ex_shift_not_exact"] = nf;
                if (nf > 0) Defect("ex_shift_not_exact", nf);
            }
        }
        {
            var Cp = new DMesh3(C, true);
            var rngP = new Rng(seed);
            int pv = rngP.Below(Cp.MaxVertexID); while (!Cp.IsVertex(pv)) pv = rngP.Below(Cp.MaxVertexID);
            Vector3d q = Cp.GetVertex(pv);
            Cp.SetVertex(pv, new Vector3d(Math.BitIncrement(q.x), q.y, q.z));
            var wpp = new MeshAlphaWrap(Cp) { CenterInput = false };
            bool okp = wpp.Compute();
            if (!okp || wpp.Result == null || wpp.Status != wc.Status) row["perturb_failed"] = true;
            else {
                DMesh3 rpp = wpp.Result;
                foreach (int v in rpp.VertexIndices()) rpp.SetVertex(v, rpp.GetVertex(v) + T);
                row["perturb_hd_over_alpha"] = dist(rc, rpp) / alphaU;
                row["perturb_tris"] = rpp.TriangleCount;
            }
        }
    }

    // Why two results are not bit-identical (#2751, the shipped-path run): "zero_sign" (same vertex by index, differing only in the sign of a zero), "order" (the same multiset of
    // positions in another vertex order, zero sign ignored), "positions" (the multiset differs: nDiff counts the vertices by index that differ, maxDiffUlps their largest coordinate
    // difference in ulps of the input scale), "count" (another vertex count).
    static string DiffKind(DMesh3 a, DMesh3 b, double ulpU, out int nDiff, out double maxDiffUlps)
    {
        nDiff = 0; maxDiffUlps = 0;
        if (a.VertexCount != b.VertexCount || a.MaxVertexID != b.MaxVertexID) return "count";
        Func<double, long> key = x => x == 0 ? 0L : BitConverter.DoubleToInt64Bits(x);
        bool byIndexModuloZero = true;
        var ka = new System.Collections.Generic.List<(long, long, long)>(); var kb = new System.Collections.Generic.List<(long, long, long)>();
        for (int v = 0; v < a.MaxVertexID; ++v) {
            if (a.IsVertex(v) != b.IsVertex(v)) return "count";
            if (!a.IsVertex(v)) continue;
            Vector3d p = a.GetVertex(v), q = b.GetVertex(v);
            var kp = (key(p.x), key(p.y), key(p.z)); var kq = (key(q.x), key(q.y), key(q.z));
            ka.Add(kp); kb.Add(kq);
            if (!kp.Equals(kq)) {
                byIndexModuloZero = false; nDiff++;
                maxDiffUlps = Math.Max(maxDiffUlps, Math.Max(Math.Abs(p.x - q.x), Math.Max(Math.Abs(p.y - q.y), Math.Abs(p.z - q.z))) / ulpU);
            }
        }
        if (byIndexModuloZero) return "zero_sign";
        ka.Sort(); kb.Sort();
        for (int i = 0; i < ka.Count; ++i) if (!ka[i].Equals(kb[i])) return "positions";
        return "order";
    }
}
