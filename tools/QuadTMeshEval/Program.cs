// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

class Program
{
    static int Main(string[] args)
    {
        if (args.Length < 2) {
            Console.Error.WriteLine("usage: quad_tmesh_eval <baseline|tmesh|canary> <mesh_path_or_79241> [edge_rel=0.04] [check_scale=1]");
            return 2;
        }
        string mode = args[0];
        if (mode != "baseline" && mode != "tmesh" && mode != "canary" && mode != "slide" && mode != "slidecanary") {
            Console.Error.WriteLine("error: mode must be baseline, tmesh, canary, slide, or slidecanary");
            return 2;
        }
        string path = args[1];
        double edgeRel = 0.04;
        if (args.Length >= 3) {
            if (!double.TryParse(args[2], NumberStyles.Float, CultureInfo.InvariantCulture, out edgeRel)
                || !double.IsFinite(edgeRel) || edgeRel <= 0.0 || edgeRel >= 1.0) {
                Console.Error.WriteLine("error: edge_rel must be a finite number in (0, 1)");
                return 2;
            }
        }
        bool checkScale = true;
        if (args.Length >= 4) {
            if (args[3] == "1" || string.Equals(args[3], "true", StringComparison.OrdinalIgnoreCase))
                checkScale = true;
            else if (args[3] == "0" || string.Equals(args[3], "false", StringComparison.OrdinalIgnoreCase))
                checkScale = false;
            else {
                Console.Error.WriteLine("error: check_scale must be 0, 1, true, or false");
                return 2;
            }
        }

        if (mode == "canary") {
            int rc0 = RunCanaries(path, edgeRel);
            int rc1 = SlideProbe.RunCanaries(edgeRel); // probe #2535: the known-gain canaries of the post-pass; a failure fails the canary job
            return rc0 | rc1;
        }
        if (mode == "slide")
            return SlideProbe.RunMesh(path, edgeRel);
        if (mode == "slidecanary")
            return SlideProbe.RunCanaries(edgeRel);

        var row = new Dictionary<string, object> {
            ["file"] = Path.GetFileName(path),
            ["id"] = Path.GetFileNameWithoutExtension(path),
            ["tool"] = mode == "tmesh" ? "tmesh" : "ours",
            ["edge_rel"] = Sanitize(edgeRel)
        };

        HashSet<string> sampleIds = mode == "tmesh" ? LoadSampleIds() : null;
        bool inSample = sampleIds != null && sampleIds.Contains((string)row["id"]);
        if (sampleIds != null && !inSample) {
            row["q_status"] = "Skipped";
            row["oracle_ok"] = false;
            row["skipped"] = true;
            Emit(row);
            return 0;
        }

        var swTotal = Stopwatch.StartNew();
        try {
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            if (mesh == null || mesh.TriangleCount == 0) {
                row["q_status"] = "ReadFailed";
                row["oracle_ok"] = false;
                Emit(row);
                return 0;
            }
            AxisAlignedBox3d bounds = ComputeReferencedBounds(mesh);
            double diag = bounds.DiagonalLength;
            double edge = edgeRel * diag;
            double area = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).y;
            double targetFaces = (edge > 0 && double.IsFinite(edge * edge) && edge * edge > 0) ? area / (edge * edge) : double.NaN;

            row["in_tris"] = mesh.TriangleCount;
            row["in_verts"] = mesh.VertexCount;
            row["in_closed"] = mesh.IsClosed();
            row["target_faces"] = Sanitize(Math.Round(targetFaces, 1));

            ComputeMeshTopo(mesh, out int inComps, out int inEuler, out int[] inCompEulers, out bool inVertexManifold);
            row["in_comps"] = inComps;
            row["in_euler"] = inEuler;
            row["in_euler_global"] = mesh.VertexCount - mesh.EdgeCount + mesh.TriangleCount;
            row["in_vtx_manifold"] = inVertexManifold;

            var qr = new QuadRemesher(mesh) { TargetEdgeLength = edge };
            if (mode == "tmesh") qr.TMeshBiMdf = TMeshBiMdfMode.Only;

            var sw = Stopwatch.StartNew();
            QuadRemeshStatus st = qr.Compute();
            sw.Stop();

            row["q_status"] = st.ToString();
            row["t_total_ms"] = (long)Math.Round(sw.Elapsed.TotalMilliseconds);
            row["tmesh_used"] = qr.TMeshUsed;
            row["tmesh_path"] = qr.TMeshLayoutPath ?? "";
            row["tmesh_reason"] = qr.TMeshFailureReason ?? "";
            row["tmesh_patches"] = qr.TMeshPatchCount;
            row["tmesh_arcs"] = qr.TMeshArcCount;
            row["uv_folded_pre_round"] = qr.TMeshUvFoldedBeforeRounding;
            row["field_idx_eq_chi"] = qr.TMeshFieldIndexMatchesChi;
            row["t_trace_ms"] = Sanitize(Math.Round(qr.TMeshTraceSeconds * 1000.0, 2));
            row["t_quant_ms"] = Sanitize(Math.Round(qr.TMeshQuantizeSeconds * 1000.0, 2));
            row["t_quad_ms"] = Sanitize(Math.Round(qr.TMeshQuadSeconds * 1000.0, 2));
            row["tmesh_flipped"] = qr.TMeshFlippedQuads;
            if (inSample) {
                foreach (var v in Variants)
                    row["var_" + v.Name] = RunVariant(mesh, edge, targetFaces, inComps, inEuler, inCompEulers, v.Reflex, v.Mode);
            }
            // intervention (#2535): rerun a row that failed on folds with the exact diagonal sign and "straight corner = degenerate"
            if (st != QuadRemeshStatus.Success && (qr.TMeshFailureReason ?? "").StartsWith("flipped_quads") && sw.Elapsed.TotalSeconds < 60) {
                try {
                    var ft = typeof(QuadRemesher).GetField("TMeshFoldTestMode", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
                    if (ft != null) {
                        var q2 = new QuadRemesher(mesh) { TargetEdgeLength = edge, TMeshBiMdf = TMeshBiMdfMode.Only };
                        ft.SetValue(q2, 1);
                        var sw2 = System.Diagnostics.Stopwatch.StartNew();
                        QuadRemeshStatus st2 = q2.Compute();
                        row["q2_status"] = st2.ToString();
                        row["q2_reason"] = q2.TMeshFailureReason ?? "";
                        row["q2_flipped"] = q2.TMeshFlippedQuads;
                        row["q2_degen"] = q2.TMeshDegenerateQuads;
                        row["q2_ms"] = (long)Math.Round(sw2.Elapsed.TotalMilliseconds);
                    }
                } catch (Exception e2) { row["q2_error"] = e2.GetType().Name; }
            }
            // numbers-only fold census of rejected passes (library diagnostics; absent on libraries without it, read by reflection)
            try {
                var cf = typeof(QuadRemesher).GetField("TMeshFoldCensusJson", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
                if (cf != null && cf.GetValue(qr) is System.Collections.Generic.List<string> cl && cl.Count > 0)
                    row["fold_census"] = string.Join("|", cl);
            } catch (Exception) { }
            row["tmesh_degen"] = qr.TMeshDegenerateQuads;
            row["q_error"] = qr.Error == null ? "" : (qr.Error.Length > 180 ? qr.Error.Substring(0, 180) : qr.Error);

            EvalResult ev = EvaluateOutput(mesh, qr.Result, st, edge, inComps, inEuler, inCompEulers, row);
            bool oracleOk = ev.OracleOk;
            row["oracle_ok"] = oracleOk;

            if (checkScale && oracleOk && qr.Result != null && st == QuadRemeshStatus.Success) {
                bool canScale = double.IsFinite(edge * 8.0) && double.IsFinite(diag * 8.0);
                if (canScale) {
                    var scaled = new DMesh3(mesh);
                    bool vertsFinite = true;
                    foreach (int vid in mesh.VertexIndices()) {
                        Vector3d sp = mesh.GetVertex(vid) * 8.0;
                        if (!sp.IsFinite) { vertsFinite = false; break; }
                        scaled.SetVertex(vid, sp);
                    }
                    if (vertsFinite) {
                        var qr2 = new QuadRemesher(scaled) {
                            TargetEdgeLength = edge * 8.0,
                            TMeshBiMdf = qr.TMeshBiMdf
                        };
                        QuadRemeshStatus st2 = qr2.Compute();
                        bool match = st2 == st &&
                                     qr2.TMeshUsed == qr.TMeshUsed &&
                                     (qr2.TMeshLayoutPath ?? "") == (qr.TMeshLayoutPath ?? "") &&
                                     qr2.Result != null &&
                                     qr2.Result.FaceCount == qr.Result.FaceCount &&
                                     qr2.Result.VertexCount == qr.Result.VertexCount;
                        if (match) {
                            for (int f = 0; f < qr.Result.FaceCount; ++f) {
                                if (!qr.Result.GetFace(f).SequenceEqual(qr2.Result.GetFace(f))) { match = false; break; }
                            }
                        }
                        if (match) {
                            for (int v = 0; v < qr.Result.VertexCount; ++v) {
                                Vector3d p1 = qr.Result.GetVertex(v) * 8.0;
                                Vector3d p2 = qr2.Result.GetVertex(v);
                                if (p1.x != p2.x || p1.y != p2.y || p1.z != p2.z) { match = false; break; }
                            }
                        }
                        row["scale_2k_exact"] = match;
                    }
                }
            }
        } catch (Exception ex) {
            row["q_status"] = "Exception";
            row["q_error"] = ex.GetType().Name + ": " + ex.Message;
            row["oracle_ok"] = false;
        }
        row["wall_ms"] = Sanitize(Math.Round(swTotal.Elapsed.TotalMilliseconds, 2));
        // probe #2535: surface untangle + slide post-pass on the rejected candidate of the sample ids (second T-mesh run, deterministic), keys prefixed s_
        if (inSample) {
            try { foreach (var kv in SlideProbe.BuildRow(path, edgeRel)) row["s_" + kv.Key] = kv.Value; }
            catch (Exception ex) { row["s_error"] = ex.GetType().Name + ": " + ex.Message; }
        }
        Emit(row);
        return 0;
    }

    internal struct EvalResult
    {
        public bool OracleOk;
        public bool TriClosed;
        public bool FiniteOk;
        public bool TopoOk;
        public int Flipped;
        public int DiagFlipped;
        public int NormalFlipped;
        public int NonConvex;
        public int Degen;
        public double HausdorffMaxS;
        public double HausdorffVertMaxS;
    }

    internal static EvalResult EvaluateOutput(DMesh3 mesh, DPolyMesh result, QuadRemeshStatus st, double edge, int inComps, int inEuler, int[] inCompEulers, Dictionary<string, object> row)
    {
        var ev = new EvalResult { HausdorffMaxS = double.NaN, HausdorffVertMaxS = double.NaN };
        if (result == null || result.FaceCount == 0)
            return ev;

        PolyMeshMetrics pm = PolyMeshMetrics.Compute(result);
        if (row != null) {
            row["faces"] = pm.Faces;
            row["verts"] = pm.Vertices;
            row["quads"] = pm.Quads;
            row["quad_frac"] = Sanitize(Math.Round(pm.QuadFraction, 6));
            row["manifold"] = pm.IsManifold;
            row["boundary_v"] = pm.BoundaryVertices;
            row["irregular"] = pm.IrregularVertices;
            row["corner_p95"] = pm.CornerDeviations.Length > 0 ? Sanitize(Math.Round(PolyMeshMetrics.Percentile(pm.CornerDeviations, 0.95), 2)) : null;
            row["aspect_p95"] = pm.Aspects.Length > 0 ? Sanitize(Math.Round(PolyMeshMetrics.Percentile(pm.Aspects, 0.95), 3)) : null;
            row["euler"] = pm.EulerCharacteristic;
        }

        var skipped = new List<int>();
        DMesh3 rm = result.ToDMesh3(out int[] _, skipped);
        bool triClosed = skipped.Count == 0 && rm.IsClosed();
        ev.TriClosed = triClosed;
        if (row != null) {
            row["tri_closed"] = triClosed;
            row["skipped_faces"] = skipped.Count;
        }

        int outComps = 0;
        int[] outCompEulers = Array.Empty<int>();
        if (rm.TriangleCount > 0) ComputeMeshTopo(rm, out outComps, out _, out outCompEulers, out _);
        bool multisetMatch = inCompEulers.Length == outCompEulers.Length && inCompEulers.SequenceEqual(outCompEulers);
        bool topoOk = (pm.EulerCharacteristic == inEuler && outComps == inComps && multisetMatch);
        ev.TopoOk = topoOk;
        if (row != null) {
            row["comps"] = outComps;
            row["topo_ok"] = topoOk;
        }

        bool finiteOk = true;
        for (int v = 0; v < result.VertexCount; ++v)
            if (!result.GetVertex(v).IsFinite) { finiteOk = false; break; }
        ev.FiniteOk = finiteOk;
        if (row != null) row["finite_ok"] = finiteOk;

        EvaluateQuadsIndependently(mesh, result, edge, out int diagFlipped, out int normalFlipped, out int nonConvex, out int evalDegen);
        int evalFlipped = diagFlipped + normalFlipped;
        ev.DiagFlipped = diagFlipped;
        ev.NormalFlipped = normalFlipped;
        ev.NonConvex = nonConvex;
        ev.Flipped = evalFlipped;
        ev.Degen = evalDegen;
        if (row != null) {
            row["eval_flipped"] = evalFlipped;
            row["eval_diag_flipped"] = diagFlipped;
            row["eval_normal_flipped"] = normalFlipped;
            row["eval_nonconvex"] = nonConvex;
            row["eval_degen"] = evalDegen;
        }

        double hVertMax = double.NaN, hCertMax = double.NaN, hRms = double.NaN;
        if (st == QuadRemeshStatus.Success && rm.TriangleCount > 0 && finiteOk && edge > 0 && double.IsFinite(edge)) {
            double tol = Math.Max(edge * 1e-2, 0.0);
            var d1 = new MeshDeviation(rm, mesh) { Sign = MeshDeviation.Signs.Unsigned, ComputeCertifiedBound = true, CertifiedTolerance = tol };
            var d2 = new MeshDeviation(mesh, rm) { Sign = MeshDeviation.Signs.Unsigned, ComputeCertifiedBound = true, CertifiedTolerance = tol };
            if (d1.Compute() && d2.Compute() && d1.VertexStatistics != null && d2.VertexStatistics != null) {
                hVertMax = Math.Max(d1.VertexStatistics.MaxAbsolute, d2.VertexStatistics.MaxAbsolute) / edge;
                hRms = Math.Max(d1.VertexStatistics.RMS, d2.VertexStatistics.RMS) / edge;
                if (double.IsFinite(d1.HausdorffUpperBound) && double.IsFinite(d2.HausdorffUpperBound))
                    hCertMax = Math.Max(d1.HausdorffUpperBound, d2.HausdorffUpperBound) / edge;
            }
        }
        ev.HausdorffVertMaxS = hVertMax;
        ev.HausdorffMaxS = hCertMax;
        if (row != null) {
            row["hausdorff_max_s"] = Sanitize(Math.Round(hCertMax, 4));
            row["hausdorff_vert_max_s"] = Sanitize(Math.Round(hVertMax, 4));
            row["hausdorff_rms_s"] = Sanitize(Math.Round(hRms, 4));
        }

        ev.OracleOk = (
            st == QuadRemeshStatus.Success &&
            pm.QuadFraction == 1.0 &&
            pm.IsManifold &&
            pm.BoundaryVertices == 0 &&
            triClosed &&
            finiteOk &&
            topoOk &&
            evalFlipped == 0 &&
            evalDegen == 0 &&
            double.IsFinite(hCertMax) && hCertMax >= 0.0 && hCertMax <= 1.0
        );
        return ev;
    }

    internal static void EvaluateQuadsIndependently(DMesh3 src, DPolyMesh res, double edge, out int diagFlipped, out int normalFlipped, out int nonConvex, out int degen)
    {
        diagFlipped = 0;
        normalFlipped = 0;
        nonConvex = 0;
        degen = 0;
        if (src == null || src.TriangleCount == 0 || res == null || res.FaceCount == 0 || !(edge > 0) || !double.IsFinite(edge))
            return;

        var tree = new DMeshAABBTree3(src, true);
        double maxDist = double.IsFinite(2.0 * edge) ? 2.0 * edge : double.MaxValue;
        for (int f = 0; f < res.FaceCount; ++f) {
            int[] fv = res.GetFace(f);
            if (fv.Length != 4) { degen++; continue; }
            bool idxOk = true;
            for (int k = 0; k < 4; ++k) {
                if (fv[k] < 0 || fv[k] >= res.VertexCount) { idxOk = false; break; }
            }
            if (!idxOk) { degen++; continue; }
            Vector3d p0 = res.GetVertex(fv[0]);
            Vector3d p1 = res.GetVertex(fv[1]);
            Vector3d p2 = res.GetVertex(fv[2]);
            Vector3d p3 = res.GetVertex(fv[3]);
            if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite || !p3.IsFinite) { degen++; continue; }

            // Scale deltas by max edge length from p0 so cross products stay dimensionless across extreme scales.
            Vector3d d10 = p1 - p0, d20 = p2 - p0, d30 = p3 - p0;
            double s = Math.Max(Math.Max(d10.Length, d20.Length), d30.Length);
            if (!(s > 0.0) || !double.IsFinite(s)) { degen++; continue; }
            double invS = 1.0 / s;
            Vector3d u0 = Vector3d.Zero, u1 = d10 * invS, u2 = d20 * invS, u3 = d30 * invS;

            Vector3d n0 = (u1 - u0).Cross(u2 - u0);
            Vector3d n1 = (u2 - u0).Cross(u3 - u0);
            Vector3d qn = n0 + n1;
            double ql = qn.Length;
            if (!(ql > 1e-12)) { degen++; continue; }
            Vector3d qnUnit = qn / ql;

            if (n0.Dot(qnUnit) < 0.0 || n1.Dot(qnUnit) < 0.0)
                diagFlipped++;

            Vector3d c0 = (u1 - u0).Cross(u3 - u0);
            Vector3d c1 = (u2 - u1).Cross(u0 - u1);
            Vector3d c2 = (u3 - u2).Cross(u1 - u2);
            Vector3d c3 = (u0 - u3).Cross(u2 - u3);
            if (c0.Dot(qnUnit) <= 0.0 || c1.Dot(qnUnit) <= 0.0 || c2.Dot(qnUnit) <= 0.0 || c3.Dot(qnUnit) <= 0.0)
                nonConvex++;

            Vector3d center = 0.25 * p0 + 0.25 * p1 + 0.25 * p2 + 0.25 * p3;
            int tid = tree.FindNearestTriangle(center, out _, maxDist);
            if (tid < 0) tid = tree.FindNearestTriangle(center, out _);
            if (tid >= 0) {
                Vector3d sn = src.GetTriNormal(tid);
                if (sn.LengthSquared > 0.0 && qnUnit.Dot(sn) < 0.0)
                    normalFlipped++;
            }
        }
    }

    /// <summary> the library's own fold criterion: diagonal flips plus degenerate quads (no input-normal test) </summary>
    internal static int CountDiagFolds(DMesh3 src, DPolyMesh res, double edge)
    {
        EvaluateQuadsIndependently(src, res, edge, out int d, out _, out _, out int dg);
        return d + dg;
    }

    /// <summary> input-normal flips counted only where all four quad vertices see a negative input normal (a thin wall's other sheet rarely fools all four) </summary>
    internal static int CountNormalFlips4(DMesh3 src, DMeshAABBTree3 tree, DPolyMesh res)
    {
        int n = 0;
        for (int f = 0; f < res.FaceCount; ++f) {
            int[] fv = res.GetFace(f);
            if (fv.Length != 4) continue;
            Vector3d p0 = res.GetVertex(fv[0]), p1 = res.GetVertex(fv[1]), p2 = res.GetVertex(fv[2]), p3 = res.GetVertex(fv[3]);
            Vector3d qn = (p1 - p0).Cross(p2 - p0) + (p2 - p0).Cross(p3 - p0);
            if (!(qn.Length > 0)) continue;
            int neg = 0;
            foreach (int v in fv) {
                int tid = tree.FindNearestTriangle(res.GetVertex(v));
                if (tid >= 0 && qn.Dot(src.GetTriNormal(tid)) < 0) neg++;
            }
            if (neg == 4) n++;
        }
        return n;
    }

    internal static int CountStrictFolds(DMesh3 src, DPolyMesh res, double edge)
    {
        EvaluateQuadsIndependently(src, res, edge, out int d, out int n, out _, out int dg);
        return d + n + dg;
    }

    static readonly (string Name, bool Reflex, int Mode)[] Variants = { ("fix1", false, 1), ("fix2", true, 0), ("both", true, 1) };

    /// <summary> One T-mesh run with the #2535 diagnostic switches (reflection: absent on libraries without them), judged by the strict evaluator. Numbers only. </summary>
    static Dictionary<string, object> RunVariant(DMesh3 mesh, double edge, double targetFaces, int inComps, int inEuler, int[] inCompEulers, bool reflex, int mode)
    {
        var d = new Dictionary<string, object>();
        try {
            const System.Reflection.BindingFlags bf = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
            var fr = typeof(QuadRemesher).GetField("TMeshReflexSplit", bf);
            var fm = typeof(QuadRemesher).GetField("TMeshFoldTestMode", bf);
            if (fr == null || fm == null) { d["error"] = "no_switches"; return d; }
            var q = new QuadRemesher(mesh) { TargetEdgeLength = edge, TMeshBiMdf = TMeshBiMdfMode.Only };
            fr.SetValue(q, reflex); fm.SetValue(q, mode);
            var sw = Stopwatch.StartNew();
            QuadRemeshStatus st = q.Compute();
            var tmp = new Dictionary<string, object>();
            EvalResult ev = EvaluateOutput(mesh, q.Result, st, edge, inComps, inEuler, inCompEulers, tmp);
            d["status"] = st.ToString();
            d["reason"] = q.TMeshFailureReason ?? "";
            d["lib_flipped"] = q.TMeshFlippedQuads;
            d["lib_degen"] = q.TMeshDegenerateQuads;
            d["patches"] = q.TMeshPatchCount;
            d["faces"] = q.Result?.FaceCount ?? 0;
            d["f_over_t"] = Sanitize(q.Result != null && targetFaces > 0 ? Math.Round(q.Result.FaceCount / targetFaces, 3) : double.NaN);
            d["eval_diag_flipped"] = ev.DiagFlipped;
            d["eval_normal_flipped"] = ev.NormalFlipped;
            d["eval_degen"] = ev.Degen;
            d["oracle_ok"] = ev.OracleOk;
            d["ms"] = (long)Math.Round(sw.Elapsed.TotalMilliseconds);
        } catch (Exception e) { d["error"] = e.GetType().Name; }
        return d;
    }

    /// <summary> optional sample list tools/QuadTMeshEval/sample_ids.txt (ids only, one per line); when present only those models are run </summary>
    static HashSet<string> LoadSampleIds()
    {
        string f = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "sample_ids.txt"));
        if (!File.Exists(f)) return null;
        var set = new HashSet<string>();
        foreach (string line in File.ReadAllLines(f)) { string t = line.Trim(); if (t.Length > 0 && !t.StartsWith("#")) set.Add(t); }
        return set.Count > 0 ? set : null;
    }

    static int RunCanaries(string path79241, double edgeRel)
    {
        bool ok = true;

        // 1. Procedural genus-2 body must succeed pure-quad with strict oracle (chi=-2, C=1, flips=0, degen=0, certified H<=1.0).
        DMesh3 g2 = MakeGenus2Block();
        ComputeMeshTopo(g2, out int g2InC, out int g2InChi, out int[] g2InEulers, out _);
        double g2Edge = 0.08 * ComputeReferencedBounds(g2).DiagonalLength;
        var qrG2 = new QuadRemesher(g2) { TargetEdgeLength = g2Edge, TMeshBiMdf = TMeshBiMdfMode.Only };
        QuadRemeshStatus stG2 = qrG2.Compute();
        EvalResult evG2 = EvaluateOutput(g2, qrG2.Result, stG2, g2Edge, g2InC, g2InChi, g2InEulers, null);
        PolyMeshMetrics pmG2 = qrG2.Result != null ? PolyMeshMetrics.Compute(qrG2.Result) : null;
        bool g2Ok = qrG2.TMeshUsed && evG2.OracleOk;
        Console.WriteLine($"CANARY genus-2 (tmesh): status={stG2} used={qrG2.TMeshUsed} F={pmG2?.Faces} Q={pmG2?.QuadFraction} man={pmG2?.IsManifold} b={pmG2?.BoundaryVertices} triClosed={evG2.TriClosed} finite={evG2.FiniteOk} chi={pmG2?.EulerCharacteristic} topoOk={evG2.TopoOk} diagFlips={evG2.DiagFlipped} normFlips={evG2.NormalFlipped} nonConvex={evG2.NonConvex} evalDegen={evG2.Degen} H={evG2.HausdorffMaxS:F4} ok={g2Ok}");
        if (!g2Ok) ok = false;

        // 2. Real-data 79241: pre-registered contract is baseline refuses wrong genus; tmesh never emits wrong-genus Success.
        if (File.Exists(path79241)) {
            DMesh3 m79 = StandardMeshReader.ReadMesh(path79241);
            ComputeMeshTopo(m79, out int inC, out int inChi, out int[] inEulers, out _);
            double e79 = edgeRel * ComputeReferencedBounds(m79).DiagonalLength;

            var qrB = new QuadRemesher(m79) { TargetEdgeLength = e79 };
            var stB = qrB.Compute();
            bool bOk = stB != QuadRemeshStatus.Success;
            Console.WriteLine($"CANARY 79241 (baseline): in=(C={inC}, chi={inChi}) status={stB} err={qrB.Error} ok={bOk}");
            if (!bOk) ok = false;

            var qrT = new QuadRemesher(m79) { TargetEdgeLength = e79, TMeshBiMdf = TMeshBiMdfMode.Only };
            var stT = qrT.Compute();
            EvalResult evT = EvaluateOutput(m79, qrT.Result, stT, e79, inC, inChi, inEulers, null);
            PolyMeshMetrics pmT = qrT.Result != null ? PolyMeshMetrics.Compute(qrT.Result) : null;
            bool tOk = stT != QuadRemeshStatus.Success || (qrT.TMeshUsed && evT.OracleOk);
            Console.WriteLine($"CANARY 79241 (tmesh): status={stT} used={qrT.TMeshUsed} F={pmT?.Faces} Q={pmT?.QuadFraction} man={pmT?.IsManifold} b={pmT?.BoundaryVertices} triClosed={evT.TriClosed} finite={evT.FiniteOk} chi={pmT?.EulerCharacteristic} topoOk={evT.TopoOk} diagFlips={evT.DiagFlipped} normFlips={evT.NormalFlipped} nonConvex={evT.NonConvex} evalDegen={evT.Degen} H={evT.HausdorffMaxS:F4} ok={tOk}");
            if (!tOk) ok = false;
        } else {
            Console.WriteLine($"CANARY 79241: file not found at {path79241}");
            ok = false;
        }

        // information only (does not change the canary verdict): the #2535 diagnostic switches on the same inputs
        foreach (var v in Variants) {
            var r = RunVariant(g2, g2Edge, double.NaN, g2InC, g2InChi, g2InEulers, v.Reflex, v.Mode);
            Console.WriteLine("CANARYVAR genus-2 " + v.Name + " " + JsonSerializer.Serialize(r));
        }
        if (File.Exists(path79241)) {
            DMesh3 m79 = StandardMeshReader.ReadMesh(path79241);
            ComputeMeshTopo(m79, out int inC, out int inChi, out int[] inEulers, out _);
            double e79 = edgeRel * ComputeReferencedBounds(m79).DiagonalLength;
            foreach (var v in Variants) {
                var r = RunVariant(m79, e79, double.NaN, inC, inChi, inEulers, v.Reflex, v.Mode);
                Console.WriteLine("CANARYVAR 79241 " + v.Name + " " + JsonSerializer.Serialize(r));
            }
        }
        return ok ? 0 : 1;
    }

    internal static AxisAlignedBox3d ComputeReferencedBounds(DMesh3 mesh)
    {
        AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i tv = mesh.GetTriangle(tid);
            box.Contain(mesh.GetVertex(tv.a));
            box.Contain(mesh.GetVertex(tv.b));
            box.Contain(mesh.GetVertex(tv.c));
        }
        return box;
    }

    internal static DMesh3 MakeGenus2Block()
    {
        const int nx = 5, ny = 3, nz = 2;
        var solid = new bool[nx, ny, nz];
        for (int x = 0; x < nx; ++x)
            for (int y = 0; y < ny; ++y)
                for (int z = 0; z < nz; ++z)
                    solid[x, y, z] = true;
        for (int z = 0; z < nz; ++z) { solid[1, 1, z] = false; solid[3, 1, z] = false; }

        var m = new DMesh3();
        var vid = new Dictionary<(int, int, int), int>();
        int V(int x, int y, int z)
        {
            if (!vid.TryGetValue((x, y, z), out int id)) { id = m.AppendVertex(new Vector3d(x, y, z)); vid[(x, y, z)] = id; }
            return id;
        }
        void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
        bool S(int x, int y, int z) => x >= 0 && x < nx && y >= 0 && y < ny && z >= 0 && z < nz && solid[x, y, z];

        for (int x = 0; x < nx; ++x)
            for (int y = 0; y < ny; ++y)
                for (int z = 0; z < nz; ++z) {
                    if (!solid[x, y, z]) continue;
                    if (!S(x - 1, y, z)) Quad(V(x, y, z), V(x, y, z + 1), V(x, y + 1, z + 1), V(x, y + 1, z));
                    if (!S(x + 1, y, z)) Quad(V(x + 1, y, z), V(x + 1, y + 1, z), V(x + 1, y + 1, z + 1), V(x + 1, y, z + 1));
                    if (!S(x, y - 1, z)) Quad(V(x, y, z), V(x + 1, y, z), V(x + 1, y, z + 1), V(x, y, z + 1));
                    if (!S(x, y + 1, z)) Quad(V(x, y + 1, z), V(x, y + 1, z + 1), V(x + 1, y + 1, z + 1), V(x + 1, y + 1, z));
                    if (!S(x, y, z - 1)) Quad(V(x, y, z), V(x, y + 1, z), V(x + 1, y + 1, z), V(x + 1, y, z));
                    if (!S(x, y, z + 1)) Quad(V(x, y, z + 1), V(x + 1, y, z + 1), V(x + 1, y + 1, z + 1), V(x, y + 1, z + 1));
                }
        return m;
    }

    internal static void ComputeMeshTopo(DMesh3 m, out int components, out int totalEuler, out int[] compEulers, out bool vertexManifold)
    {
        var visited = new bool[m.MaxTriangleID];
        var seenV = new int[m.MaxVertexID];
        var seenE = new int[m.MaxEdgeID];
        var vtxComp = new int[m.MaxVertexID];
        int stamp = 0;
        var q = new List<int>();
        var eulers = new List<int>();
        totalEuler = 0;
        vertexManifold = true;
        for (int tid = 0; tid < m.MaxTriangleID; ++tid) {
            if (!m.IsTriangle(tid) || visited[tid]) continue;
            stamp++; q.Clear(); visited[tid] = true; q.Add(tid);
            int vc = 0, ec = 0, tc = 0;
            for (int h = 0; h < q.Count; ++h) {
                int t = q[h]; tc++;
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    int v = tv[k];
                    if (seenV[v] != stamp) {
                        if (vtxComp[v] != 0) vertexManifold = false;
                        vtxComp[v] = stamp;
                        seenV[v] = stamp;
                        vc++;
                    }
                }
                Index3i te = m.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    int e = te[k];
                    if (seenE[e] != stamp) { seenE[e] = stamp; ec++; }
                    Index2i et = m.GetEdgeT(e);
                    int o = et.a == t ? et.b : et.a;
                    if (o >= 0 && !visited[o]) { visited[o] = true; q.Add(o); }
                }
            }
            int chi = vc - ec + tc;
            eulers.Add(chi); totalEuler += chi;
        }
        eulers.Sort();
        components = eulers.Count;
        compEulers = eulers.ToArray();
    }

    internal static double? Sanitize(double x) => double.IsFinite(x) ? x : (double?)null;
    internal static void Emit(Dictionary<string, object> row) => Console.WriteLine(JsonSerializer.Serialize(row));
}
