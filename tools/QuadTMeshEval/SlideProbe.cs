// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Probe driver for issue #2535: T-mesh run, capture of the rejected candidate, surface untangle + slide post-pass, strict re-evaluation.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

static class SlideProbe
{
    static DPolyMesh Copy(DPolyMesh s)
    {
        var d = new DPolyMesh();
        for (int v = 0; v < s.VertexCount; ++v) d.AppendVertex(s.GetVertex(v));
        for (int f = 0; f < s.FaceCount; ++f) d.AppendFace(s.GetFace(f), s.GetFaceGroup(f));
        return d;
    }

    static DPolyMesh Sub(DPolyMesh m, int f)
    {
        var d = new DPolyMesh();
        var fv = m.GetFace(f);
        var map = new int[4];
        for (int k = 0; k < 4; ++k) map[k] = d.AppendVertex(m.GetVertex(fv[k]));
        d.AppendFace(map);
        return d;
    }

    /// <summary> splits the evaluator's input-normal flips: A = all four quad vertices (which lie on the input) see an input normal that agrees with the quad
    /// (the center-nearest test hit another place: other sheet or curvature), B = all four disagree (a real reversal), C = mixed. Numbers only. </summary>
    static Dictionary<string, object> NormalFlipKinds(DMesh3 src, DMeshAABBTree3 tree, DPolyMesh res, double edge, string pre)
    {
        int tot = 0, a = 0, b = 0, c = 0, farCenter = 0;
        for (int f = 0; f < res.FaceCount; ++f) {
            int[] fv = res.GetFace(f);
            if (fv.Length != 4) continue;
            Vector3d p0 = res.GetVertex(fv[0]), p1 = res.GetVertex(fv[1]), p2 = res.GetVertex(fv[2]), p3 = res.GetVertex(fv[3]);
            Vector3d qn = (p1 - p0).Cross(p2 - p0) + (p2 - p0).Cross(p3 - p0);
            double ql = qn.Length;
            if (!(ql > 0)) continue;
            qn /= ql;
            Vector3d ctr = 0.25 * (p0 + p1 + p2 + p3);
            int tid = tree.FindNearestTriangle(ctr, out _, 2.0 * edge);
            if (tid < 0) tid = tree.FindNearestTriangle(ctr, out _);
            if (tid < 0 || !(qn.Dot(src.GetTriNormal(tid)) < 0.0)) continue;
            tot++;
            int agree = 0, dis = 0;
            foreach (int v in fv) {
                int tv = tree.FindNearestTriangle(res.GetVertex(v));
                double d = qn.Dot(src.GetTriNormal(tv));
                if (d > 0) agree++; else dis++;
            }
            if (agree == 4) a++; else if (dis == 4) b++; else c++;
            tree.FindNearestTriangle(ctr, out double d2c);
            if (Math.Sqrt(d2c) > 0.25 * edge) farCenter++;
        }
        return new Dictionary<string, object> { [pre + "nf_total"] = tot, [pre + "nf_A_all_agree"] = a, [pre + "nf_B_all_disagree"] = b, [pre + "nf_C_mixed"] = c, [pre + "nf_center_far"] = farCenter };
    }

    static void Merge(Dictionary<string, object> row, string prefix, Dictionary<string, object> src)
    {
        foreach (var kv in src) row[prefix + kv.Key] = kv.Value;
    }

    public static int RunMesh(string path, double edgeRel)
    {
        var row = BuildRow(path, edgeRel);
        Program.Emit(row);
        return 0;
    }

    /// <summary> the probe row of one mesh (T-mesh run, capture of the rejected candidate, post-pass, strict re-evaluation) </summary>
    public static Dictionary<string, object> BuildRow(string path, double edgeRel)
    {
        var row = new Dictionary<string, object> { ["id"] = Path.GetFileNameWithoutExtension(path), ["tool"] = "slide", ["edge_rel"] = Program.Sanitize(edgeRel) };
        var sw = Stopwatch.StartNew();
        try {
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            if (mesh == null || mesh.TriangleCount == 0) { row["status"] = "ReadFailed"; return row; }
            double diag = Program.ComputeReferencedBounds(mesh).DiagonalLength;
            double edge = edgeRel * diag;
            Program.ComputeMeshTopo(mesh, out int inComps, out int inEuler, out int[] inCompEulers, out _);
            row["in_tris"] = mesh.TriangleCount;

            var qr = new QuadRemesher(mesh) { TargetEdgeLength = edge, TMeshBiMdf = TMeshBiMdfMode.Only };
            DPolyMesh cand = null;
            var hook = typeof(QuadRemesher).GetField("TMeshFailedCandidate", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
            if (hook == null) { row["status"] = "NoHook"; return row; }
            hook.SetValue(qr, (Action<DPolyMesh>)(c => cand = Copy(c)));
            var swb = Stopwatch.StartNew();
            QuadRemeshStatus st = qr.Compute();
            row["base_status"] = st.ToString();
            row["base_reason"] = qr.TMeshFailureReason ?? "";
            row["base_ms"] = swb.ElapsedMilliseconds;
            var tree = new DMeshAABBTree3(mesh, true);

            if (st == QuadRemeshStatus.Success && qr.Result != null) {
                var tmp = new Dictionary<string, object>();
                var ev = Program.EvaluateOutput(mesh, qr.Result, st, edge, inComps, inEuler, inCompEulers, tmp);
                row["group"] = "valid";
                row["base_oracle_ok"] = ev.OracleOk;
                row["faces"] = qr.Result.FaceCount;
                // no-op check: the pass on an already valid output must leave it bit-identical
                var copy = Copy(qr.Result);
                var r = SurfaceQuadUntangler.Run(copy, mesh, tree, edge, 60);
                bool same = true;
                for (int v = 0; v < copy.VertexCount && same; ++v) { var a = copy.GetVertex(v); var b = qr.Result.GetVertex(v); same = a.x == b.x && a.y == b.y && a.z == b.z; }
                row["noop_folds"] = r.FoldsBefore;
                row["noop_identical"] = same;
            } else if ((qr.TMeshFailureReason ?? "").StartsWith("flipped_quads") && cand != null) {
                row["group"] = "failing_flipped";
                row["faces"] = cand.FaceCount;
                var tmp0 = new Dictionary<string, object>();
                Program.EvaluateOutput(mesh, cand, QuadRemeshStatus.Success, edge, inComps, inEuler, inCompEulers, tmp0);
                Merge(row, "pre_", tmp0.Where(k => k.Key.StartsWith("eval_") || k.Key == "topo_ok" || k.Key == "tri_closed").ToDictionary(k => k.Key, k => k.Value));
                Merge(row, "pre_", NormalFlipKinds(mesh, tree, cand, edge, ""));
                row["pre_normal4"] = Program.CountNormalFlips4(mesh, tree, cand);
                var r = SurfaceQuadUntangler.Run(cand, mesh, tree, edge, 120);
                Merge(row, "post_", NormalFlipKinds(mesh, tree, cand, edge, ""));
                row["post_normal4"] = Program.CountNormalFlips4(mesh, tree, cand);
                row["fold_metric"] = "diag+degen"; row["folds_before"] = r.FoldsBefore; row["folds_after"] = r.FoldsAfter; row["stop"] = r.Stop; row["sweeps"] = r.Sweeps; row["pinned"] = r.Pinned;
                row["slide_s"] = Program.Sanitize(Math.Round(r.Seconds, 2));
                row["min_area_before"] = Program.Sanitize(Math.Round(r.MinAreaBefore, 4)); row["min_area_after"] = Program.Sanitize(Math.Round(r.MinAreaAfter, 4));
                var tmp = new Dictionary<string, object>();
                var ev = Program.EvaluateOutput(mesh, cand, QuadRemeshStatus.Success, edge, inComps, inEuler, inCompEulers, tmp);
                Merge(row, "post_", tmp.Where(k => k.Key.StartsWith("eval_") || k.Key.StartsWith("hausdorff") || k.Key == "topo_ok" || k.Key == "tri_closed" || k.Key == "manifold" || k.Key == "faces").ToDictionary(k => k.Key, k => k.Value));
                row["post_oracle_ok"] = ev.OracleOk;
                row["post_hausdorff_max_s"] = Program.Sanitize(ev.HausdorffMaxS);
            } else {
                row["group"] = "failing_other";
            }
        } catch (Exception ex) {
            row["status"] = "Exception"; row["error"] = ex.GetType().Name + ": " + ex.Message;
        }
        row["wall_ms"] = sw.ElapsedMilliseconds;
        return row;
    }

    // Canaries: (1) known gain: valid genus-2 T-mesh output with injected folds must be repaired to strict validity;
    // (2) negative control: a mesh with a degenerate quad must NOT come out valid; (3) the untangler must leave a valid mesh untouched.
    public static int RunCanaries(double edgeRel)
    {
        int rc = 0;
        Console.WriteLine("== canary genus2 (voxel block, creases)");
        rc |= RunCanary(Program.MakeGenus2Block(), 0.08);
        var sg = new Sphere3Generator_NormalizedCube() { EdgeVertices = 40, Radius = 1.0 };
        sg.Generate();
        Console.WriteLine("== canary sphere (smooth)");
        rc |= RunCanary(sg.MakeDMesh(), 0.08);
        return rc;
    }

    static int RunCanary(DMesh3 g2, double edgeRelC)
    {
        bool ok = true;
        Program.ComputeMeshTopo(g2, out int inC, out int inChi, out int[] inEul, out _);
        double edge = edgeRelC * Program.ComputeReferencedBounds(g2).DiagonalLength;
        var qr = new QuadRemesher(g2) { TargetEdgeLength = edge, TMeshBiMdf = TMeshBiMdfMode.Only };
        QuadRemeshStatus st = qr.Compute();
        var ev0 = Program.EvaluateOutput(g2, qr.Result, st, edge, inC, inChi, inEul, null);
        Console.WriteLine($"canary base: status={st} oracle_ok={ev0.OracleOk} faces={qr.Result?.FaceCount} hausdorff={ev0.HausdorffMaxS:F4}");
        if (!ev0.OracleOk) { Console.WriteLine("CANARY FAIL: base output not valid"); return 1; }
        var tree = new DMeshAABBTree3(g2, true);

        if (Environment.GetEnvironmentVariable("SLIDE_DEBUG") == "4") {
            var vq0 = new List<(int f, int k)>[qr.Result.VertexCount];
            for (int v = 0; v < vq0.Length; ++v) vq0[v] = new List<(int, int)>();
            for (int f = 0; f < qr.Result.FaceCount; ++f) { var fv = qr.Result.GetFace(f); for (int k = 0; k < 4; ++k) vq0[fv[k]].Add((f, k)); }
            for (int v = 0; v < vq0.Length; ++v) if (vq0[v].Count <= 2) {
                Console.WriteLine($"  base vertex {v} valence {vq0[v].Count}: " + string.Join("; ", vq0[v].Select(t => {
                    var fv = qr.Result.GetFace(t.f); Vector3d n = (qr.Result.GetVertex(fv[1]) - qr.Result.GetVertex(fv[0])).Cross(qr.Result.GetVertex(fv[2]) - qr.Result.GetVertex(fv[0])) + (qr.Result.GetVertex(fv[2]) - qr.Result.GetVertex(fv[0])).Cross(qr.Result.GetVertex(fv[3]) - qr.Result.GetVertex(fv[0]));
                    n.Normalize();
                    var p = Enumerable.Range(0, 4).Select(i => qr.Result.GetVertex(fv[i])).ToArray();
                    double a1 = 0.5 * n.Dot((p[1] - p[0]).Cross(p[2] - p[0])), a2 = 0.5 * n.Dot((p[2] - p[0]).Cross(p[3] - p[0]));
                    return $"quad {t.f} corner {t.k} triAreas {a1:E2} {a2:E2} edge {edge:F3}"; })));
            }
        }
        // (3) valid mesh untouched
        var same = Copy(qr.Result);
        var rs = SurfaceQuadUntangler.Run(same, g2, tree, edge, 60);
        bool identical = true;
        for (int v = 0; v < same.VertexCount; ++v) { var a = same.GetVertex(v); var b = qr.Result.GetVertex(v); if (a.x != b.x || a.y != b.y || a.z != b.z) identical = false; }
        Console.WriteLine($"canary noop: folds={rs.FoldsBefore} identical={identical}");
        ok &= identical && rs.FoldsBefore == 0;

        // (1) known gain: inject folds by pushing 12 interior vertices across the far corner of one incident quad
        var inj = Copy(qr.Result);
        var rng = new Random(2535);
        var vq = new List<(int f, int k)>[inj.VertexCount];
        for (int v = 0; v < vq.Length; ++v) vq[v] = new List<(int, int)>();
        for (int f = 0; f < inj.FaceCount; ++f) { var fv = inj.GetFace(f); for (int k = 0; k < 4; ++k) vq[fv[k]].Add((f, k)); }
        var cdirs = new Vector3d[inj.VertexCount];
        var creaseV = SurfaceQuadUntangler.ClassifyVertices(Enumerable.Range(0, inj.VertexCount).Select(v => inj.GetVertex(v) / edge).ToArray(), g2, tree, edge, cdirs);
        // keep the injection away from valence-2 vertices (two quads sharing both edges: a structural hazard counted separately in the real rows)
        var nearLow = new HashSet<int>();
        for (int v = 0; v < vq.Length; ++v) if (vq[v].Count <= 2) {
            var ring1 = new HashSet<int> { v };
            for (int r = 0; r < 3; ++r) foreach (int w in ring1.ToList()) foreach (var t in vq[w]) foreach (int u in inj.GetFace(t.f)) ring1.Add(u);
            foreach (int w in ring1) nearLow.Add(w);
        }
        var cands = Enumerable.Range(0, inj.VertexCount).Where(v => vq[v].Count == 4 && creaseV[v] == 0 && !nearLow.Contains(v) && vq[v].All(t => inj.GetFace(t.f).All(w => creaseV[w] == 0))).OrderBy(v => rng.Next()).ToList();
        var moved = new HashSet<int>();
        int injected = 0;
        foreach (int v in cands) {
            if (injected >= 12) break;
            var (f, k) = vq[v][0];
            var fv = inj.GetFace(f);
            // skip if a neighbour was already moved (keeps the injected folds independent)
            if (fv.Any(w => moved.Contains(w))) continue;
            Vector3d far = inj.GetVertex(fv[(k + 2) & 3]);
            Vector3d p = inj.GetVertex(v);
            Vector3d np = p + 1.6 * (far - p);
            int tid = tree.FindNearestTriangle(np);
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            g2.GetTriVertices(tid, ref a, ref b, ref c);
            var d = new DistPoint3Triangle3(np, new Triangle3d(a, b, c)); d.Compute();
            // the injected position must stay on the same smooth patch (not across a crease), otherwise the canary measures a stranded vertex
            if (g2.GetTriNormal(tid).Dot(g2.GetTriNormal(tree.FindNearestTriangle(p))) < 0.9) continue;
            inj.SetVertex(v, d.TriangleClosest);
            foreach (int w in fv) moved.Add(w);
            injected++;
        }
        int foldsInj = Program.CountStrictFolds(g2, inj, edge);
        { var evI = Program.EvaluateOutput(g2, inj, QuadRemeshStatus.Success, edge, inC, inChi, inEul, null); Console.WriteLine($"canary injected hausdorff={evI.HausdorffMaxS:F4} (base {ev0.HausdorffMaxS:F4})"); }
        var r1 = SurfaceQuadUntangler.Run(inj, g2, tree, edge, 60);
        var ev1 = Program.EvaluateOutput(g2, inj, QuadRemeshStatus.Success, edge, inC, inChi, inEul, null);
        if (Environment.GetEnvironmentVariable("SLIDE_DEBUG") == "1") {
            var cv = SurfaceQuadUntangler.ClassifyVertices(Enumerable.Range(0, inj.VertexCount).Select(v => inj.GetVertex(v) / edge).ToArray(), g2, tree, edge, new Vector3d[inj.VertexCount]);
            Console.WriteLine($"debug: crease vertices {cv.Count(b => b > 0)} of {cv.Length}, minArea {r1.MinAreaBefore:F4}->{r1.MinAreaAfter:F4}");
            for (int f = 0; f < inj.FaceCount; ++f) {
                var q = inj.GetFace(f);
                Program.EvaluateQuadsIndependently(g2, Sub(inj, f), edge, out int dd, out int nn, out _, out int gg);
                if (dd + nn + gg > 0) Console.WriteLine($"  fold quad {f}: diag={dd} normal={nn} deg={gg} creaseVerts={q.Count(w => cv[w] > 0)} movedVerts={q.Count(w => moved.Contains(w))}");
            }
        }
        double dH = Math.Abs(ev1.HausdorffMaxS - ev0.HausdorffMaxS);
        Console.WriteLine($"canary inject: moved={injected} folds_injected={foldsInj} after={r1.FoldsAfter} stop={r1.Stop} sweeps={r1.Sweeps} oracle_ok={ev1.OracleOk} dHausdorff={dH:F4}");
        ok &= foldsInj >= 5 && r1.FoldsAfter == 0 && ev1.OracleOk && dH <= 0.05;

        // (2) negative control: degenerate quad (repeated vertex index) must not be reported valid
        var neg = new DPolyMesh();
        for (int v = 0; v < qr.Result.VertexCount; ++v) neg.AppendVertex(qr.Result.GetVertex(v));
        for (int f = 0; f < qr.Result.FaceCount; ++f) {
            var fv = qr.Result.GetFace(f);
            if (f == 0) fv = new[] { fv[0], fv[1], fv[0], fv[3] };
            neg.AppendFace(fv, qr.Result.GetFaceGroup(f));
        }
        SurfaceQuadUntangler.Run(neg, g2, tree, edge, 30);
        var evN = Program.EvaluateOutput(g2, neg, QuadRemeshStatus.Success, edge, inC, inChi, inEul, null);
        Console.WriteLine($"canary negative: oracle_ok={evN.OracleOk} (must be False)");
        ok &= !evN.OracleOk;

        Console.WriteLine(ok ? "CANARY OK" : "CANARY FAIL");
        return ok ? 0 : 1;
    }
}
