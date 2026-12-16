// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

// Probe of the global rounding spike (#2535, pre-registered in the issue's comment of 2026-12-15 09:39 Berlin onward), stage S1 to S4 on the field of
// a QuadRemesher run: matching and cones, pairing at 1 h, disc cut, real valued seamless map, flipped faces. SPIKE, env BENCH_QUAD_INTMAP=1, row keys im_*.
internal static class QuadIntMap
{
    public static void Run(PositionField pf, Dictionary<string, object> r)
    {
        if (pf == null || pf.Field == null || pf.Mesh == null) { r["im_status"] = "no_position_field"; return; }
        DMesh3 m = pf.Mesh; CrossField cf = pf.Field; double h = pf.TargetEdgeLength;
        r["im_tris"] = m.TriangleCount;
        if (!m.IsClosed() || m.TriangleCount > 400000 || !(h > 0)) { r["im_status"] = !m.IsClosed() ? "not_closed" : (h > 0 ? "too_large" : "no_edge"); return; }
        var sw = Stopwatch.StartNew();
        try {
            var im = new IntegerFieldMatching(m);
            if (!im.Compute(cf)) { r["im_status"] = "matching_failed"; return; }
            r["im_s1_ms"] = sw.ElapsedMilliseconds; r["im_cones0"] = im.Cones; r["im_over_res"] = im.OverResidual; r["im_max_res"] = im.MaxIndexResidual; r["im_sing_faces"] = cf.SingularFaces.Count;
            int plus = 0, minus = 0; foreach (int v in m.VertexIndices()) { if (im.Index[v] == 1) ++plus; else if (im.Index[v] == -1) ++minus; }
            r["im_plus"] = plus; r["im_minus"] = minus;
            sw.Restart();
            r["im_pairs"] = im.PairCones(1.0 * h); r["im_cones1"] = im.Cones; r["im_s2_ms"] = sw.ElapsedMilliseconds;
            sw.Restart();
            var sm = new SeamlessMapSolve(im, h);
            bool ok = sm.Compute();
            r["im_s34_ms"] = sw.ElapsedMilliseconds;
            if (!ok) { r["im_status"] = "solve_failed"; r["im_fail"] = sm.Failure ?? ""; return; }
            r["im_status"] = "ok"; r["im_seam_edges"] = sm.SeamEdgeCount; r["im_classes"] = sm.Classes;
            r["im_flip_faces"] = sm.FlippedFaces; r["im_flip_area"] = sm.FlippedAreaShare; r["im_seam_res"] = sm.MaxSeamResidual;
            sw.Restart();
            bool rok = sm.Round();
            r["im_s5_ms"] = sw.ElapsedMilliseconds; r["im_round_ok"] = rok;
            if (rok && sm.RoundedFlippedAreaShare > 0.001) {
                sw.Restart();
                var st = SeamlessMapSolve.RoundWithStiffening(im, h);
                r["im_stiff_ms"] = sw.ElapsedMilliseconds;
                if (st != null && st.Rounded) {
                    // where the rounded flips sit: near a cone (within 2 h of a cone vertex) or not
                    var coneV = new List<Vector3d>(); foreach (int v in m.VertexIndices()) if (im.Index[v] != 0) coneV.Add(m.GetVertex(v));
                    int near = 0; foreach (int t in st.LastRoundedFlipped) { Vector3d c = m.GetTriCentroid(t); foreach (var cv in coneV) if (c.Distance(cv) < 2 * h) { ++near; break; } }
                    r["im_sflip_near_cone"] = near; r["im_ncones"] = coneV.Count;
                    int allNear = 0; foreach (int t in m.TriangleIndices()) { Vector3d c = m.GetTriCentroid(t); foreach (var cv in coneV) if (c.Distance(cv) < 2 * h) { ++allNear; break; } }
                    r["im_all_near_cone"] = allNear; r["im_stiff_rounds"] = st.StiffeningRounds; r["im_sflip_faces"] = st.RoundedFlippedFaces; r["im_sflip_area"] = st.RoundedFlippedAreaShare; }
            }
            if (rok) { r["im_rflip_faces"] = sm.RoundedFlippedFaces; r["im_rflip_area"] = sm.RoundedFlippedAreaShare; r["im_round_shift"] = sm.MaxRoundShift; }
        } catch (Exception ex) { r["im_status"] = "exception"; r["im_fail"] = ex.GetType().Name + ": " + ex.Message; }
    }
}

// pairing radius sweep (BENCH_QUAD_INTMAP_SWEEP=1): the same chain for several radii, keys imR<r>_*
internal static class QuadIntMapSweep
{
    public static void Run(PositionField pf, Dictionary<string, object> r)
    {
        if (pf == null || pf.Field == null || pf.Mesh == null) return;
        DMesh3 m = pf.Mesh; CrossField cf = pf.Field; double h = pf.TargetEdgeLength;
        if (!m.IsClosed() || m.TriangleCount > 400000 || !(h > 0)) return;
        foreach (double f in new[] { 4.0, 2.0, 1.0, 0.5, 0.25 }) {
            string ks = "imS" + f.ToString("0.##", System.Globalization.CultureInfo.InvariantCulture) + "_";
            IntegerFieldMatching.ConeFromH = false;
            try {
                var ims = new IntegerFieldMatching(m); ims.Compute(cf);
                var sws = Stopwatch.StartNew();
                var ss = SeamlessMapSolve.StiffenThenRound(ims, h * f, 3, 0.001, 32);
                r[ks + "ms"] = sws.ElapsedMilliseconds;
                if (ss != null && ss.Rounded) { r[ks + "flip_area"] = ss.RoundedFlippedAreaShare; r[ks + "real_area"] = ss.FlippedAreaShare; r[ks + "flips"] = ss.LastRoundedFlipped.Count; }
            } catch (Exception ex) { r[ks + "fail"] = ex.GetType().Name; }
        }
        foreach (int hm in new[] { 0, 1 }) {
            string kb = hm == 0 ? "imB32_" : "imH32_";
            IntegerFieldMatching.ConeFromH = hm == 1;
            try {
                var imb = new IntegerFieldMatching(m); imb.Compute(cf);
                int tr = 0, ph = 0, hid = 0;
                foreach (int v in m.VertexIndices()) { bool a = imb.Index[v] != 0, b = imb.HMod[v] != 0; if (a && b) tr++; else if (a) ph++; else if (b) hid++; }
                r[kb + "true"] = tr; r[kb + "phantom"] = ph; r[kb + "hidden"] = hid;
                var swb = Stopwatch.StartNew();
                var sb = SeamlessMapSolve.StiffenThenRound(imb, h, 3, 0.001, 32);
                r[kb + "ms"] = swb.ElapsedMilliseconds;
                if (sb != null && sb.Rounded) { r[kb + "cone_classes"] = sb.ConePosReal.Count; r[kb + "cones_identical_rounded"] = sb.ConeIdenticalRounded(); r[kb + "flip_area"] = sb.RoundedFlippedAreaShare; r[kb + "real_area"] = sb.FlippedAreaShare; r[kb + "seam_res_rounded"] = sb.RoundedSeamResidual; r[kb + "seam_bad"] = sb.RoundedSeamBad; r[kb + "flips_on_bad"] = sb.RoundedFlipOnBadSeam; r[kb + "flips"] = sb.LastRoundedFlipped.Count; r[kb + "seams"] = sb.SeamEdgeCount; }
            } catch (Exception ex) { r[kb + "fail"] = ex.GetType().Name; }
            IntegerFieldMatching.ConeFromH = false;
        }
        foreach (int nb in new int[0]) {
            string kb = "imB" + nb + "_";
            try {
                var imb = new IntegerFieldMatching(m); imb.Compute(cf);
                var swb = Stopwatch.StartNew();
                var sb = SeamlessMapSolve.StiffenThenRound(imb, h, 3, 0.001, nb);
                r[kb + "ms"] = swb.ElapsedMilliseconds;
                if (sb != null && sb.Rounded) { r[kb + "cone_classes"] = sb.ConePosReal.Count; r[kb + "cones_identical_rounded"] = sb.ConeIdenticalRounded(); r[kb + "pairs_closer_real"] = sb.ConePairsCloserReal; r[kb + "pairs_closer_rounded"] = sb.ConePairsCloserRounded; r[kb + "flip_area"] = sb.RoundedFlippedAreaShare; r[kb + "real_area"] = sb.FlippedAreaShare; r[kb + "batches"] = sb.RoundBatches; }
            } catch (Exception ex) { r[kb + "fail"] = ex.GetType().Name; }
        }
        foreach (double rad in new double[0]) {
            string k = "imR" + rad.ToString("0.#") + "_";
            try {
                var im = new IntegerFieldMatching(m); if (!im.Compute(cf)) continue;
                var sw = Stopwatch.StartNew();
                im.PairCones(rad * h); r[k + "cones"] = im.Cones;
                var st = SeamlessMapSolve.RoundWithStiffening(im, h);
                r[k + "ms"] = sw.ElapsedMilliseconds;
                if (st != null && st.Rounded) { r[k + "flip_area"] = st.RoundedFlippedAreaShare; r[k + "rounds"] = st.StiffeningRounds; }
                // stiffening on the real map first, then rounding
                sw.Restart();
                var im2 = new IntegerFieldMatching(m); im2.Compute(cf); im2.PairCones(rad * h);
                var s2 = SeamlessMapSolve.StiffenThenRound(im2, h);
                r[k + "pre_ms"] = sw.ElapsedMilliseconds;
                if (s2 != null && s2.Rounded) { r[k + "pre_flip_area"] = s2.RoundedFlippedAreaShare; r[k + "pre_real_area"] = s2.FlippedAreaShare; r[k + "pre_rounds"] = s2.StiffeningRounds; }
            } catch (Exception ex) { r[k + "fail"] = ex.GetType().Name; }
        }
    }
}
