// Remesh 2.0 step 0 (#2229): the judge of the comparison with meshoptimizer and the PMP library. The reference tools are black
// boxes (their drivers are meshopt/meshopt_driver.cpp and pmp/pmp_driver.cpp, built on the runner by the workflow
// remesh2-reference); this program runs our Reducer / Remesher and evaluates the output of every tool with the same oracle.
//
//   dotnet Remesh2Reference.dll to-obj in.mesh out.obj
//       the input as OBJ (vertices in id order, faces in triangle id order): the input of the drivers and the reference of evaluate
//   dotnet Remesh2Reference.dll info in.obj
//       one JSON line: triangles, vertices, mean edge length, box diagonal, surface area
//   dotnet Remesh2Reference.dll ours in.obj out.obj <reduce|remesh> <variant> <target>
//       reduce: target = the fraction of the input's triangles (0.1); remesh: target = the factor of the mean edge length (1, 2);
//       variant: default | si (PreventSelfIntersections) | safe (Remesher.ApplySafePreset, remesh only). One JSON line with the time
//       (ms, median of 2 runs after a warm-up run; one run for si and safe, which take 6 to 12 times longer)
//   dotnet Remesh2Reference.dll attribute in.obj <variant> <factor>
//       Remesh 2.0 step 1a (#2229): where do the triangles with small angles appear? The Remesher of `ours remesh` with the option switches of the
//       variant (default, safe, flips_off, collapses_off, splits_off, smooth_off, project_off, cotan, meanvalue, q0.2, q0.3, q0.4, safe_cotan, ...),
//       20 passes, one JSON line: per pass the triangles below 5 degrees after the edge operations, after the smoothing and after the
//       projection, the operations (splits, collapses, flips) of the pass, and the result's p01, below 0.5 / 5 degrees, not clean, time. Measurement
//       only: a subclass counts through the profiling hooks, the Remesher itself is not changed
//   dotnet Remesh2Reference.dll timeit in.obj <variant> <factor> <reps>
//       the time of the 20 passes of a variant without the counters (min and median of reps runs after a warm-up run)
//   dotnet Remesh2Reference.dll evaluate in.obj out.obj <tool> <op> <variant> <target> <ms> [hd_tol=0.001]
//       one JSON line with the metrics of out.obj against in.obj: triangles, not_clean, self pairs (input / output), angles, certified Hausdorff
//       bounds both ways (relative to the box diagonal), F-scores
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;

static class Program
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    static int Main(string[] args)
    {
        try {
            if (args.Length >= 3 && args[0] == "to-obj") return ToObj(args);
            if (args.Length >= 2 && args[0] == "info") return Info(args);
            if (args.Length >= 6 && args[0] == "ours") return Ours(args);
            if (args.Length >= 8 && args[0] == "evaluate") return Evaluate(args);
            if (args.Length >= 4 && args[0] == "attribute") return Attribute(args);
            if (args.Length >= 5 && args[0] == "timeit") return TimeIt(args);
        } catch (Exception e) {
            Console.Error.WriteLine(e);
            return 2;
        }
        Console.Error.WriteLine("usage: to-obj in out.obj | info in.obj | ours in.obj out.obj op variant target | evaluate in.obj out.obj tool op variant target ms [hd_tol=f]");
        return 1;
    }

    static DMesh3 Load(string path)
    {
        var builder = new DMesh3Builder();
        IOReadResult rr = StandardMeshReader.ReadFile(path, new ReadOptions(), builder);
        if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) throw new Exception("load failed: " + path + ": " + rr.message);
        DMesh3 m = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(m, builder.Meshes[i]);
        return m;
    }

    static void WriteObj(string path, DMesh3 m)
    {
        var map = new Dictionary<int, int>();
        var sb = new StringBuilder();
        int k = 0;
        foreach (int v in m.VertexIndices()) {
            Vector3d p = m.GetVertex(v);
            map[v] = ++k;
            sb.Append("v ").Append(p.x.ToString("R", Inv)).Append(' ').Append(p.y.ToString("R", Inv)).Append(' ').Append(p.z.ToString("R", Inv)).Append('\n');
        }
        foreach (int t in m.TriangleIndices()) {
            Index3i tr = m.GetTriangle(t);
            sb.Append("f ").Append(map[tr.a]).Append(' ').Append(map[tr.b]).Append(' ').Append(map[tr.c]).Append('\n');
        }
        File.WriteAllText(path, sb.ToString());
    }

    static double MeanEdge(DMesh3 m)
    {
        double s = 0; int n = 0;
        foreach (int e in m.EdgeIndices()) { Index2i ev = m.GetEdgeV(e); s += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); ++n; }
        return n > 0 ? s / n : 0;
    }

    static string D(double x) => double.IsNaN(x) || double.IsInfinity(x) ? "null" : x.ToString("R", Inv);

    static int ToObj(string[] a) { WriteObj(a[2], Load(a[1])); return 0; }

    static int Info(string[] a)
    {
        DMesh3 m = Load(a[1]);
        double area = 0;
        foreach (int t in m.TriangleIndices()) area += m.GetTriArea(t);
        Console.WriteLine("{\"triangles\":" + m.TriangleCount + ",\"vertices\":" + m.VertexCount + ",\"mean_edge\":" + D(MeanEdge(m)) + ",\"diagonal\":" + D(m.GetBounds().Diagonal.Length) + ",\"area\":" + D(area) + "}");
        return 0;
    }

    static DMesh3 RunOurs(DMesh3 input, string op, string variant, double target)
    {
        var m = new DMesh3(input);
        bool si = variant == "si";
        if (op == "reduce") {
            var r = new Reducer(m) { PreventSelfIntersections = si };
            r.ReduceToTriangleCount(Math.Max(4, (int)Math.Round(input.TriangleCount * target)));
        } else {
            // the settings of `g3cli remesh` (as benchmarks/ReducerRemesherBaseline): 20 passes, smoothing 0.5, projection onto the input,
            // boundary loops and 30 degree creases kept (corner angle at its default, the crease angle)
            var r = new Remesher(m) { SmoothSpeedT = 0.5, PreventSelfIntersections = si };
            if (variant.Split('+').Contains("safe")) r.ApplySafePreset();
            if (variant.Split('+').Contains("scale_off")) r.ScaleAwareCorners = false;      // the preset of master (step 1b: before / after of ScaleAwareCorners)
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);      // (corner angle: the default, the crease angle, as the baseline benchmark)
            r.SetTargetEdgeLength(MeanEdge(input) * target);
            for (int k = 0; k < 20; ++k) r.BasicRemeshPass();
            PostPass(m, input, r.Constraints, variant);
        }
        return m;
    }

    // Step 1b (#2229): the variants qp and qp_free run RemeshQualityPass after the passes (null for the others). Band: 0.5 % of the input's box diagonal (the
    // band of benchmarks/RemeshQualityBenchmark; the safe preset has none: the Remesher's MaxDeviation is off), the Remesher's MeshConstraints are passed.
    // qp: the pass's defaults (PinCreaseCorners true, MergeCreases false); qp_free: PinCreaseCorners false and MergeCreases true (the Hu-style corners that move
    // within the band)
    const double PostBandFraction = 0.005;
    static RemeshQualityResult PostPass(DMesh3 m, DMesh3 input, MeshConstraints cons, string variant)
    {
        var parts = variant.Split('+');
        bool free = parts.Contains("qp_free");
        if (!free && !parts.Contains("qp")) return null;
        var pass = new RemeshQualityPass(m, input) {
            MaxDeviation = PostBandFraction * input.GetBounds().Diagonal.Length, Constraints = cons, PinCreaseCorners = !free, MergeCreases = free };
        return pass.Compute();
    }

    // the triangles below 5 degrees (smallest angle) of a mesh
    static int Below(DMesh3 m, double deg)
    {
        int n = 0;
        foreach (int t in m.TriangleIndices()) {
            Vector3d p = Vector3d.Zero, q = Vector3d.Zero, r = Vector3d.Zero;
            m.GetTriVertices(t, ref p, ref q, ref r);
            TriangleQualityStatistics.Measure(p, q, r, out double minA, out double maxA, out double _, out double _, out double _);
            if (minA < deg) ++n;
        }
        return n;
    }

    // Remesher with counters through its hooks (the operations are interleaved per edge, so the attribution is per phase of a pass:
    // edge operations, smoothing, projection)
    sealed class CountingRemesher : Remesher
    {
        public List<int> AfterOps = new List<int>(), AfterSmooth = new List<int>(), AfterProject = new List<int>(), Splits = new List<int>(), Collapses = new List<int>(), Flips = new List<int>();
        int splits, collapses, flips;
        public CountingRemesher(DMesh3 m) : base(m) { }
        int passNo = -1;
        protected override void begin_pass() { base.begin_pass(); splits = collapses = flips = 0; ++passNo; }

        // Step 1b trace (variant part "trace"): the first triangles with an area below the "degenerate" threshold of MeshRobustRepair.NotCleanReason
        // (1e-12 x diagonal^2): which operation made them, in which pass, with the constraint state of their vertices and of the edge before the operation
        public bool Trace; public double TraceArea; public List<string> TraceLog = new List<string>();
        string vinfo(int v)
        {
            if (!Mesh.IsVertex(v)) return v + ":gone";
            VertexConstraint vc = Constraints.GetVertexConstraint(v);
            return v + ":" + (vc.Fixed ? "pinned" : vc.Target != null ? "slide" : "free") + "/val" + Mesh.GetVtxEdgeCount(v);
        }
        void trace_ring(string what, int[] verts, string before)
        {
            foreach (int v in verts) {
                if (!Mesh.IsVertex(v)) continue;
                foreach (int t in Mesh.VtxTrianglesItr(v)) {
                    if (TraceLog.Count >= 12) return;
                    if (Mesh.GetTriArea(t) >= TraceArea) continue;
                    Index3i tv = Mesh.GetTriangle(t);
                    string ev = "";
                    foreach (int e in Mesh.GetTriEdges(t).array) { Index2i x = Mesh.GetEdgeV(e); ev += Mesh.GetVertex(x.a).Distance(Mesh.GetVertex(x.b)).ToString("R", Inv) + (Constraints.HasEdgeConstraint(e) ? "c" : "") + ","; }
                    TraceLog.Add("pass " + passNo + " " + what + " tri " + t + " area " + Mesh.GetTriArea(t).ToString("R", Inv) + " verts " + vinfo(tv.a) + " " + vinfo(tv.b) + " " + vinfo(tv.c) + " edges " + ev + " before " + before);
                    return;
                }
            }
        }
        protected override ProcessResult ProcessEdge(int edgeID)
        {
            int[] ring = null; string before = "";
            if (Trace && Mesh.IsEdge(edgeID)) {
                Index2i ev0 = Mesh.GetEdgeV(edgeID), ov0 = Mesh.GetEdgeOpposingV(edgeID);
                ring = new[] { ev0.a, ev0.b, ov0.a, ov0.b };
                before = "edge " + edgeID + " [" + vinfo(ev0.a) + " " + vinfo(ev0.b) + " opp " + vinfo(ov0.a) + " " + (ov0.b >= 0 ? vinfo(ov0.b) : "-") + "] len " + Mesh.GetVertex(ev0.a).Distance(Mesh.GetVertex(ev0.b)).ToString("R", Inv)
                    + " cons " + (Constraints.HasEdgeConstraint(edgeID) ? "yes" : "no");
            }
            ProcessResult r = base.ProcessEdge(edgeID);
            if (r == ProcessResult.Ok_Split) ++splits; else if (r == ProcessResult.Ok_Collapsed) ++collapses; else if (r == ProcessResult.Ok_Flipped) ++flips;
            if (ring != null && (r == ProcessResult.Ok_Split || r == ProcessResult.Ok_Collapsed || r == ProcessResult.Ok_Flipped)) trace_ring(r.ToString(), ring, before);
            return r;
        }

        // the kind of a pinned vertex (step 1b): bowtie, curve_end (one curve edge), junction (three or more), no_curve (pinned for another reason: a caller's pin,
        // PinSharpVertices), or a vertex of exactly two curve edges: corner_real (the curve turns by more than 30 degrees between the points one target length
        // away on both sides, as ScaleAwareCorners judges it) or corner_noise (30 degrees or less there, it would be released by ScaleAwareCorners)
        public string PinKind(int v)
        {
            if (Mesh.IsBowtieVertex(v)) return "bowtie";
            var nb = new List<int>();
            foreach (int e in Mesh.VtxEdgesItr(v))
                if (Constraints.GetEdgeConstraint(e).Target != null) { Index2i ev = Mesh.GetEdgeV(e); nb.Add(ev.a == v ? ev.b : ev.a); }
            if (nb.Count == 0) return "no_curve";
            if (nb.Count == 1) return "curve_end";
            if (nb.Count > 2) return "junction";
            double len = 0.5 * (MinEdgeLength + MaxEdgeLength);
            Vector3d p = Mesh.GetVertex(v);
            Vector3d d0 = along(v, nb[0], len) - p, d1 = along(v, nb[1], len) - p;
            if (d0.LengthSquared == 0 || d1.LengthSquared == 0) return "corner_noise";
            return 180 - Vector3d.AngleD(d0.Normalized, d1.Normalized) > 30 ? "corner_real" : "corner_noise";
        }
        Vector3d along(int v, int u, double len)
        {
            int prev = v, cur = u; double acc = 0;
            for (int g = 0; g < 1000000; ++g) {
                Vector3d p0 = Mesh.GetVertex(prev), p1 = Mesh.GetVertex(cur);
                double seg = p0.Distance(p1);
                if (acc + seg >= len) return seg > 0 ? Vector3d.Lerp(p0, p1, (len - acc) / seg) : p1;
                acc += seg;
                var nx = new List<int>();
                foreach (int e in Mesh.VtxEdgesItr(cur))
                    if (Constraints.GetEdgeConstraint(e).Target != null) { Index2i ev = Mesh.GetEdgeV(e); nx.Add(ev.a == cur ? ev.b : ev.a); }
                if (nx.Count != 2) return p1;
                int next = nx[0] == prev ? nx[1] : nx[0];
                if (next == v) return p1;
                prev = cur; cur = next;
            }
            return Mesh.GetVertex(cur);
        }
        // the label of the two ends of an edge for the table of blocking pins: "kind|kind" of the pinned ends, "slide" (sliding curve vertex, "+same" if its curve
        // is the edge's curve) or "free" for the others, sorted
        public string EndsOf(int eid)
        {
            Index2i ev = Mesh.GetEdgeV(eid);
            IProjectionTarget et = Constraints.GetEdgeConstraint(eid).Target;
            string lab(int v)
            {
                VertexConstraint vc = Constraints.GetVertexConstraint(v);
                if (vc.Fixed) return PinKind(v);
                if (vc.Target != null) return et != null && ReferenceEquals(vc.Target, et) ? "slide+same" : "slide";
                return "free";
            }
            string x = lab(ev.a), y = lab(ev.b);
            return string.CompareOrdinal(x, y) <= 0 ? x + "|" + y : y + "|" + x;
        }
        // why is the collapse of this short edge refused? The decision of ProcessEdge replayed up to the first refusal (the intersection test of
        // PreventSelfIntersections is not replayed: "other" includes it, the link condition of the mesh, and a collapse that would succeed)
        public string BlockerOf(int eid)
        {
            if (!Mesh.IsEdge(eid)) return "not_an_edge";
            EdgeConstraint con = Constraints == null ? EdgeConstraint.Unconstrained : Constraints.GetEdgeConstraint(eid);
            if (con.NoModifications) return "edge_fully_constrained";
            if (!con.CanCollapse) return "edge_cannot_collapse";
            int a = 0, b = 0, t0 = 0, t1 = 0;
            Mesh.GetEdge(eid, ref a, ref b, ref t0, ref t1);
            Index2i ov = Mesh.GetEdgeOpposingV(eid);
            int collapse_to;
            // can_collapse_constraints split into its two parts (step 1b): the vertex part (can_collapse_vtx: a pinned or fixed vertex at one or both ends) and
            // the lost side edge part (the collapse would lose a constrained edge of the two side triangles). Same order and conditions as the function
            if (Constraints != null) {
                if (!can_collapse_vtx(eid, a, b, out collapse_to) && !(ScaleAwareCorners && can_collapse_corner_pair(eid, a, b, ov.a, ov.b, t0, t1, out collapse_to))) {
                    VertexConstraint ca = Constraints.GetVertexConstraint(a), cb = Constraints.GetVertexConstraint(b);
                    if (ca.Fixed && cb.Fixed) return "vertex_both_pinned";      // two pinned vertices (the curve corners of PreserveBoundaryAndFeatures)
                    if (ca.Fixed || cb.Fixed) return "vertex_pinned_target";       // one pinned, the other on a different curve
                    return "vertex_curves_differ";                                // both on curves, not the same curve with the edge on it
                }
                int lose = collapse_to == a ? b : a;
                if (ov.a != DMesh3.InvalidID && !Constraints.GetEdgeConstraint(Mesh.FindEdgeFromTri(lose, ov.a, t0)).IsUnconstrained) return "lost_side_edge";
                if (ov.b != DMesh3.InvalidID && !Constraints.GetEdgeConstraint(Mesh.FindEdgeFromTri(lose, ov.b, t1)).IsUnconstrained) return "lost_side_edge";
            } else if (!can_collapse_constraints(eid, a, b, ov.a, ov.b, t0, t1, out collapse_to)) return "vertex_curves_differ";
            Vector3d vA = Mesh.GetVertex(a), vB = Mesh.GetVertex(b), pos = (vA + vB) * 0.5;
            int keep = b;
            if (collapse_to == b) pos = vB; else if (collapse_to == a) { keep = a; pos = vA; } else pos = get_projected_collapse_position(keep, pos);
            var flags = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public;
            object[] argsFlat = { a, b, pos, t0, t1 };
            // (as in ProcessEdge: flat, flip or invalid and turn from the ring run only with PreventNormalFlips or MinTriangleQuality, the feature fold with MinTriangleQuality)
            bool normalGuards = PreventNormalFlips || MinTriangleQuality > 0;
            if (normalGuards && (bool)typeof(Remesher).GetMethod("collapse_creates_flat", flags).Invoke(this, argsFlat)) return "flat";
            if (normalGuards && (collapse_creates_flip_or_invalid(a, b, ref pos, t0, t1) || collapse_creates_flip_or_invalid(b, a, ref pos, t0, t1))) return "flip_or_invalid";
            // the guards that are not visible to this assembly, by reflection (measurement only)
            object[] args = { a, b, pos, t0, t1 };
            if (normalGuards && (bool)typeof(Remesher).GetMethod("collapse_turns_from_ring", flags).Invoke(this, args)) return "turns_from_ring";
            object[] args2 = { a, b, keep, pos, t0, t1 };
            if (MinTriangleQuality > 0 && (bool)typeof(Remesher).GetMethod("collapse_creates_feature_fold", flags).Invoke(this, args2)) return "feature_fold";
            return "other";
        }
        protected override void end_ops() { base.end_ops(); AfterOps.Add(Below(Mesh, 5)); Splits.Add(splits); Collapses.Add(collapses); Flips.Add(flips); trace_phase("edge operations"); }
        // Probe (variant part "probe", branch claude/probe-projection-1053376, never merged): in the projection phase of every pass, the mesh before it is copied; the
        // triangles that are below the degenerate area after it and were not before are described: for each vertex whether it moved and how far, whether its move
        // alone (the others at their old positions, as move_degrades checks it) would have been refused, the quality of the triangle with that move alone, and with all
        // moves together
        public bool Probe; public List<string> ProbeLog = new List<string>(); DMesh3 probeSnap;
        protected override void begin_project() { base.begin_project(); if (Probe) probeSnap = new DMesh3(Mesh); }
        void probe_project()
        {
            if (!Probe || probeSnap == null || ProbeLog.Count >= 6) return;
            foreach (int t in Mesh.TriangleIndices()) {
                if (Mesh.GetTriArea(t) >= TraceArea || !probeSnap.IsTriangle(t) || probeSnap.GetTriArea(t) < TraceArea) continue;
                Index3i tv = Mesh.GetTriangle(t);
                Vector3d a0 = probeSnap.GetVertex(tv.a), b0 = probeSnap.GetVertex(tv.b), c0 = probeSnap.GetVertex(tv.c);
                Vector3d a1 = Mesh.GetVertex(tv.a), b1 = Mesh.GetVertex(tv.b), c1 = Mesh.GetVertex(tv.c);
                var sb = new StringBuilder("pass " + passNo + " projection: tri " + t + " area " + probeSnap.GetTriArea(t).ToString("R", Inv) + " -> " + Mesh.GetTriArea(t).ToString("R", Inv)
                    + " quality " + TriangleQuality(ref a0, ref b0, ref c0).ToString("R", Inv) + " -> all moves " + TriangleQuality(ref a1, ref b1, ref c1).ToString("R", Inv) + " (MinTriangleQuality " + MinTriangleQuality + ")");
                int[] vs = { tv.a, tv.b, tv.c }; Vector3d[] o = { a0, b0, c0 }, n = { a1, b1, c1 };
                for (int k = 0; k < 3; ++k) {
                    int v = vs[k];
                    Vector3d[] alone = { o[0], o[1], o[2] }; alone[k] = n[k];
                    double qT = TriangleQuality(ref alone[0], ref alone[1], ref alone[2]);
                    // the checks of move_degrades for this vertex alone, on the mesh before the phase
                    double qOld = double.MaxValue, qNew = double.MaxValue; bool flips = false;
                    foreach (int tid in probeSnap.VtxTrianglesItr(v)) {
                        Index3i x = probeSnap.GetTriangle(tid);
                        Vector3d p = probeSnap.GetVertex(x.a), q = probeSnap.GetVertex(x.b), r = probeSnap.GetVertex(x.c);
                        Vector3d n0 = (q - p).Cross(r - p); double q0 = TriangleQuality(ref p, ref q, ref r); qOld = Math.Min(qOld, q0);
                        if (x.a == v) p = n[k]; else if (x.b == v) q = n[k]; else r = n[k];
                        Vector3d n1 = (q - p).Cross(r - p);
                        if (q0 >= 1e-6 && !(n0.Dot(n1) > 0)) flips = true;
                        qNew = Math.Min(qNew, TriangleQuality(ref p, ref q, ref r));
                    }
                    bool refused = flips || (qNew < MinTriangleQuality && qNew < qOld);
                    sb.Append(" | v" + v + " " + vinfo(v) + " moved " + (n[k] - o[k]).Length.ToString("R", Inv) + " (" + (n[k] == o[k] ? "no" : "yes") + ") alone_tri_quality " + qT.ToString("R", Inv)
                        + " ring_q_old " + qOld.ToString("R", Inv) + " ring_q_alone " + qNew.ToString("R", Inv) + " alone_refused " + (n[k] == o[k] ? "-" : refused.ToString()));
                }
                ProbeLog.Add(sb.ToString());
                if (ProbeLog.Count >= 6) return;
            }
        }
        int lastDegenerate;
        void trace_phase(string phase)
        {
            if (!Trace || TraceLog.Count >= 12) return;
            int n = 0; foreach (int t in Mesh.TriangleIndices()) if (Mesh.GetTriArea(t) < TraceArea) ++n;
            if (n != lastDegenerate) TraceLog.Add("pass " + passNo + " after " + phase + ": " + n + " triangles below the degenerate area (was " + lastDegenerate + ")");
            lastDegenerate = n;
        }
        protected override void end_smooth() { base.end_smooth(); AfterSmooth.Add(Below(Mesh, 5)); trace_phase("smoothing"); }
        protected override void end_project() { base.end_project(); AfterProject.Add(Below(Mesh, 5)); trace_phase("projection"); probe_project(); }
    }

    // the option switches of a variant (parts joined by '+'); see attribute
    static void ApplyVariant(Remesher r, string variant)
    {
        foreach (string part in variant.Split('+')) {
            switch (part) {
                case "default": break;
                case "safe": r.ApplySafePreset(); break;
                case "scale_off": r.ScaleAwareCorners = false; break;      // (after safe: the safe preset without the scale-aware corners, as on master)
                case "trace": case "probe": break;      // (the degenerate-triangle trace of attribute)
                case "qp": case "qp_free": break;      // (the post-pass of step 1b, run by PostPass after the passes)
                case "si": r.PreventSelfIntersections = true; break;
                case "flips_off": r.EnableFlips = false; break;
                case "collapses_off": r.EnableCollapses = false; break;
                case "splits_off": r.EnableSplits = false; break;
                case "smooth_off": r.EnableSmoothing = false; break;
                case "project_off": break;      // (no projection target: see the callers)
                case "cotan": r.SmoothType = Remesher.SmoothTypes.Cotan; break;
                case "meanvalue": r.SmoothType = Remesher.SmoothTypes.MeanValue; break;
                case "q0.2": r.MinTriangleQuality = 0.2; break;
                case "q0.3": r.MinTriangleQuality = 0.3; break;
                case "q0.4": r.MinTriangleQuality = 0.4; break;
                case "inv_off": r.RejectInvertingPasses = false; break;      // (the snapshot and the sign counts of RejectInvertingPasses, docs/design/INVERSION_GUARD_SNAPSHOT.md)
                case "smooth0.25": r.SmoothSpeedT = 0.25; break;
                case "smooth1": r.SmoothSpeedT = 1.0; break;
                default: throw new ArgumentException("unknown variant part " + part);
            }
        }
    }

    // timeit in.obj variant factor reps: the time of the 20 passes of a variant without the counters, the minimum and the median of reps runs
    static int TimeIt(string[] a)
    {
        DMesh3 input = Load(a[1]);
        string variant = a[2];
        double factor = double.Parse(a[3], Inv);
        int reps = int.Parse(a[4], Inv);
        var times = new List<double>();
        for (int i = 0; i < reps + 1; ++i) {
            var m = new DMesh3(input);
            var r = new Remesher(m) { SmoothSpeedT = 0.5 };
            ApplyVariant(r, variant);
            if (!variant.Contains("project_off")) r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(MeanEdge(input) * factor);
            GC.Collect();
            var sw = Stopwatch.StartNew();
            for (int k = 0; k < 20; ++k) r.BasicRemeshPass();
            if (i > 0) times.Add(sw.Elapsed.TotalMilliseconds);       // (the first run warms up)
        }
        times.Sort();
        Console.WriteLine("{\"variant\":\"" + variant + "\",\"factor\":" + D(factor) + ",\"min_ms\":" + D(times[0]) + ",\"median_ms\":" + D(times[times.Count / 2]) + ",\"reps\":" + reps + "}");
        return 0;
    }

    static double MinAngle(Vector3d a, Vector3d b, Vector3d c)
    {
        TriangleQualityStatistics.Measure(a, b, c, out double minA, out double maxA, out double _, out double _, out double _);
        return minA;
    }

    static bool SameVertex(DMesh3 input, DMesh3 m, int v) => input.IsVertex(v) && input.GetVertex(v) == m.GetVertex(v);

    static int Attribute(string[] a)
    {
        DMesh3 input = Load(a[1]);
        string variant = a[2];
        double factor = double.Parse(a[3], Inv);
        var m = new DMesh3(input);
        var r = new CountingRemesher(m) { SmoothSpeedT = 0.5 };
        r.Probe = variant.Split('+').Contains("probe");
        r.Trace = variant.Split('+').Contains("trace"); r.TraceArea = 1e-12 * input.GetBounds().Diagonal.LengthSquared;
        ApplyVariant(r, variant);
        if (!variant.Contains("project_off")) r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
        MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
        r.SetTargetEdgeLength(MeanEdge(input) * factor);
        var sw = Stopwatch.StartNew();
        for (int k = 0; k < 20; ++k) r.BasicRemeshPass();
        double ms = sw.Elapsed.TotalMilliseconds;
        // step 1b: the post-pass (qp, qp_free). The constraints' edge ids refer to the mesh before it, so the analysis of the survivors below is skipped for these
        // variants (their p01, below 0.5 / 5 degrees, clean and times are the point)
        sw.Restart();
        RemeshQualityResult post = PostPass(m, input, r.Constraints, variant);
        double postMs = sw.Elapsed.TotalMilliseconds;
        var mins = new List<double>(); int b05 = 0, b5 = 0;
        foreach (int t in m.TriangleIndices()) {
            Vector3d p = Vector3d.Zero, q = Vector3d.Zero, w = Vector3d.Zero;
            m.GetTriVertices(t, ref p, ref q, ref w);
            TriangleQualityStatistics.Measure(p, q, w, out double minA, out double maxA, out double _, out double _, out double _);
            mins.Add(minA); if (minA < 0.5) ++b05; if (minA < 5) ++b5;
        }
        mins.Sort();
        // the triangles below 5 degrees that are left: how many touch a constrained edge or vertex (the boundary loops and the crease curves of
        // PreserveBoundaryAndFeatures: no flip, collapse or move of those), how many are triangles of the input itself
        int sEdge = 0, sVertex = 0, sNone = 0, sOriginal = 0, cCap = 0, cCapLong = 0, cNeedle = 0, cNeedleLong = 0, cNeedleShort = 0, hFix = 0, hImprove = 0, hNone = 0, hSplitDue = 0, hCollapseDue = 0;
        double target = MeanEdge(input) * factor;
        var blockers = new SortedDictionary<string, int>();
        var pinEnds = new SortedDictionary<string, int>();      // step 1b: the ends of the blocked short edges (vertex refusals): kind of the pinned end(s)
        MeshConstraints cons = r.Constraints;
        int sAcute = 0, sAcuteDue = 0;
        foreach (int t in post != null ? Enumerable.Empty<int>() : m.TriangleIndices()) {
            Vector3d p = Vector3d.Zero, q = Vector3d.Zero, w = Vector3d.Zero;
            m.GetTriVertices(t, ref p, ref q, ref w);
            TriangleQualityStatistics.Measure(p, q, w, out double minA, out double maxA, out double _, out double _, out double _);
            if (!(minA < 5)) continue;
            bool acute = InAcuteConstrainedSector(m, cons, t);
            if (acute) ++sAcute;
            Index3i tv = m.GetTriangle(t), te = m.GetTriEdges(t);
            bool e = cons != null && (cons.HasEdgeConstraint(te.a) || cons.HasEdgeConstraint(te.b) || cons.HasEdgeConstraint(te.c));
            bool v = cons != null && (cons.HasVertexConstraint(tv.a) || cons.HasVertexConstraint(tv.b) || cons.HasVertexConstraint(tv.c));
            if (e) ++sEdge; if (v) ++sVertex; if (!e && !v) ++sNone;
            // caps (an angle above 170 degrees) and needles (the rest), and whether the longest (the shortest) edge is the constrained one
            int longE = te.a, shortE = te.a; double longL = -1, shortL = double.MaxValue;
            foreach (int ed in new[] { te.a, te.b, te.c }) {
                Index2i ev = m.GetEdgeV(ed);
                double len = m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
                if (len > longL) { longL = len; longE = ed; }
                if (len < shortL) { shortL = len; shortE = ed; }
            }
            // headroom: would a flip of one of its unconstrained interior edges raise the smaller minimum angle of the pair (hImprove) or lift it to 5 degrees (hFix)?
            // and is an edge of it longer than the split length (1.33 x target) or shorter than the collapse length (0.66 x target): an operation that is due
            {
                bool fix = false, improve = false;
                foreach (int ed in new[] { te.a, te.b, te.c }) {
                    if (cons != null && cons.HasEdgeConstraint(ed)) continue;
                    Index2i et = m.GetEdgeT(ed);
                    if (et.b == DMesh3.InvalidID) continue;
                    Index2i ev = m.GetEdgeV(ed);
                    int c1 = IndexUtil.find_tri_other_vtx(ev.a, ev.b, m.GetTriangle(et.a)), c2 = IndexUtil.find_tri_other_vtx(ev.a, ev.b, m.GetTriangle(et.b));
                    Vector3d A = m.GetVertex(ev.a), B = m.GetVertex(ev.b), C1 = m.GetVertex(c1), C2 = m.GetVertex(c2);
                    double before = Math.Min(MinAngle(A, B, C1), MinAngle(A, B, C2));
                    Vector3d n1 = (B - A).Cross(C1 - A), n2 = (B - A).Cross(C2 - A);
                    // the flipped pair (C1, C2, A) and (C1, C2, B): both must keep the side of the old normals (no inversion)
                    Vector3d f1 = (C2 - C1).Cross(A - C1), f2 = (C2 - C1).Cross(B - C1);
                    bool valid = (f1.Dot(n1) > 0 && f2.Dot(n1) < 0) || (f1.Dot(n1) < 0 && f2.Dot(n1) > 0);
                    if (!valid || m.FindEdge(c1, c2) != DMesh3.InvalidID) continue;
                    double after = Math.Min(MinAngle(C1, C2, A), MinAngle(C1, C2, B));
                    if (after > before) improve = true;
                    if (after >= 5 && before < 5) fix = true;
                }
                if (fix) ++hFix; else if (improve) ++hImprove; else ++hNone;
                if (shortL < 0.66 * target) {
                    string bl = r.BlockerOf(shortE);
                    if (bl.StartsWith("vertex_") && cons != null) {
                        string ends = r.EndsOf(shortE);
                        pinEnds[ends] = pinEnds.TryGetValue(ends, out int pe) ? pe + 1 : 1;
                    }
                    if (acute) ++sAcuteDue;
                    blockers[bl] = blockers.TryGetValue(bl, out int bc) ? bc + 1 : 1;
                }
                if (longL > 1.33 * target) ++hSplitDue;
                if (shortL < 0.66 * target) ++hCollapseDue;
            }
            if (maxA > 170) { ++cCap; if (cons != null && cons.HasEdgeConstraint(longE)) ++cCapLong; }
            else { ++cNeedle; if (cons != null && cons.HasEdgeConstraint(longE)) ++cNeedleLong; if (cons != null && cons.HasEdgeConstraint(shortE)) ++cNeedleShort; }
            // inherited: the triangle is a triangle of the input (DMesh3 reuses freed ids, so an id below the input's range proves nothing: the vertices must
            // be bit-equal to the input's at that id, and the input must have a triangle on exactly these three ids)
            if (SameVertex(input, m, tv.a) && SameVertex(input, m, tv.b) && SameVertex(input, m, tv.c) && input.FindTriangle(tv.a, tv.b, tv.c) != DMesh3.InvalidID) ++sOriginal;
        }
        string L(List<int> x) => "[" + string.Join(",", x) + "]";
        Console.WriteLine("{\"variant\":\"" + variant + "\",\"factor\":" + D(factor) + ",\"in_triangles\":" + input.TriangleCount + ",\"triangles\":" + m.TriangleCount
            + ",\"in_below5\":" + Below(input, 5) + ",\"ops\":" + L(r.AfterOps) + ",\"smooth\":" + L(r.AfterSmooth) + ",\"project\":" + L(r.AfterProject)
            + ",\"splits\":" + L(r.Splits) + ",\"collapses\":" + L(r.Collapses) + ",\"flips\":" + L(r.Flips)
            + ",\"p01\":" + D(mins.Count > 0 ? mins[Math.Min(mins.Count - 1, (int)(0.01 * mins.Count))] : double.NaN) + ",\"below05\":" + b05 + ",\"below5\":" + b5 + ",\"s_edge\":" + sEdge + ",\"s_vertex\":" + sVertex + ",\"s_none\":" + sNone + ",\"s_original\":" + sOriginal + ",\"c_cap\":" + cCap + ",\"c_cap_long\":" + cCapLong + ",\"c_needle\":" + cNeedle + ",\"c_needle_long\":" + cNeedleLong + ",\"c_needle_short\":" + cNeedleShort + ",\"h_fix\":" + hFix + ",\"h_improve\":" + hImprove + ",\"h_none\":" + hNone + ",\"h_split_due\":" + hSplitDue + ",\"h_collapse_due\":" + hCollapseDue + ",\"s_acute\":" + sAcute + ",\"s_acute_due\":" + sAcuteDue + ",\"blockers\":{" + string.Join(",", blockers.Select(kv => "\"" + kv.Key + "\":" + kv.Value)) + "},\"pin_ends\":{" + string.Join(",", pinEnds.Select(kv => "\"" + kv.Key + "\":" + kv.Value)) + "}"
            + ",\"trace\":[" + string.Join(",", r.TraceLog.Select(x => "\"" + x.Replace("\"", "'") + "\"")) + "],\"probe\":[" + string.Join(",", r.ProbeLog.Select(x => "\"" + x.Replace("\"", "'") + "\"")) + "]"
            + ",\"not_clean\":\"" + MeshRobustRepair.NotCleanReasons(m, false).Replace("\"", "'") + "\",\"ms\":" + D(ms) + ",\"post_ms\":" + D(postMs) + ",\"corners_released\":" + r.CornersReleased
            + (post != null ? ",\"post\":\"" + post.Status + "\",\"post_flips\":" + post.Flips + ",\"post_collapses\":" + post.Collapses + ",\"post_splits\":" + post.Splits + ",\"post_relocations\":" + post.Relocations : "") + "}");
        return 0;
    }

    // Step 1b: does a corner of the survivor t below 5 degrees lie in a sector of less than 5 degrees between two constrained (or boundary) edges at its vertex,
    // a sector no edge operation can widen without relaxing the constraints? The sector is the fan of triangles around the vertex between the nearest constrained
    // edges on both sides of the corner; its angle is the sum of the corners of the fan. A vertex with no constrained edge on a side has no sector
    static bool InAcuteConstrainedSector(DMesh3 m, MeshConstraints cons, int t)
    {
        if (cons == null) return false;
        bool constrained(int e) => m.IsBoundaryEdge(e) || (cons.HasEdgeConstraint(e) && !cons.GetEdgeConstraint(e).IsUnconstrained);
        // walks from t across the edge [v, other] (and the next ones) until a constrained edge; adds the corners at v of the triangles entered
        bool walk(int v, int start, ref double sum)
        {
            int cur = t, other = start;
            Vector3d pv = m.GetVertex(v);
            for (int guard = 0; guard < 100000; ++guard) {
                int e = m.FindEdge(v, other);
                if (constrained(e)) return true;
                Index2i et = m.GetEdgeT(e);
                int next = et.a == cur ? et.b : et.a;
                if (next == t || next == DMesh3.InvalidID) return false;
                int third = IndexUtil.find_tri_other_vtx(v, other, m.GetTriangle(next));
                sum += Vector3d.AngleD((m.GetVertex(other) - pv).Normalized, (m.GetVertex(third) - pv).Normalized);
                cur = next; other = third;
            }
            return false;
        }
        Index3i tv = m.GetTriangle(t);
        for (int c = 0; c < 3; ++c) {
            int v = tv[c], o1 = tv[(c + 1) % 3], o2 = tv[(c + 2) % 3];
            Vector3d pv = m.GetVertex(v);
            double sum = Vector3d.AngleD((m.GetVertex(o1) - pv).Normalized, (m.GetVertex(o2) - pv).Normalized);
            if (sum >= 5) continue;
            if (walk(v, o1, ref sum) && walk(v, o2, ref sum) && sum < 5) return true;
        }
        return false;
    }

    static int Ours(string[] a)
    {
        DMesh3 input = Load(a[1]);
        string op = a[3], variant = a[4];
        double target = double.Parse(a[5], Inv);
        bool slow = variant != "default";
        var times = new List<double>();
        DMesh3 result = null;
        if (!slow) RunOurs(input, op, variant, target);      // warm-up (JIT)
        for (int i = 0; i < (slow ? 1 : 2); ++i) {
            GC.Collect();
            var sw = Stopwatch.StartNew();
            result = RunOurs(input, op, variant, target);
            times.Add(sw.Elapsed.TotalMilliseconds);
        }
        times.Sort();
        double ms = times[times.Count / 2];
        WriteObj(a[2], result);
        // (the cleanliness of the result in memory, to tell a difference of the OBJ round trip from one of the operation: the baseline benchmark judges in memory)
        string mem = MeshRobustRepair.NotCleanReasons(result, false).Replace("\"", "'");
        Console.WriteLine("{\"tool\":\"ours\",\"op\":\"" + op + "\",\"variant\":\"" + variant + "\",\"target\":" + D(target) + ",\"ms\":" + D(ms) + ",\"runs\":" + times.Count + ",\"not_clean_mem\":\"" + mem + "\",\"triangles_mem\":" + result.TriangleCount + "}");
        return 0;
    }

    static int Evaluate(string[] a)
    {
        DMesh3 input = Load(a[1]);
        string tool = a[3], op = a[4], variant = a[5];
        double target = double.Parse(a[6], Inv), ms = double.Parse(a[7], Inv), hdTol = 0.001;
        foreach (string s in a.Skip(8)) if (s.StartsWith("hd_tol=")) hdTol = double.Parse(s.Substring(7), Inv);
        var F = new SortedDictionary<string, string>();
        F["file"] = "\"" + Path.GetFileName(a[1]) + "\"";
        F["tool"] = "\"" + tool + "\""; F["op"] = "\"" + op + "\""; F["variant"] = "\"" + variant + "\"";
        F["target"] = D(target); F["ms"] = D(ms);
        double diag = input.GetBounds().Diagonal.Length;
        F["in_triangles"] = input.TriangleCount.ToString();
        if (!File.Exists(a[2]) || new FileInfo(a[2]).Length == 0) {
            F["status"] = "\"no_output\"";
            Console.WriteLine(Json(F));
            return 0;
        }
        DMesh3 result = Load(a[2]);
        if (result.TriangleCount == 0) { F["status"] = "\"empty\""; Console.WriteLine(Json(F)); return 0; }
        F["status"] = "\"ok\"";
        F["triangles"] = result.TriangleCount.ToString();
        F["triangle_ratio"] = D((double)result.TriangleCount / (op == "reduce" ? Math.Max(1, input.TriangleCount * target) : input.TriangleCount));
        F["closed_out"] = result.IsClosed() ? "true" : "false";
        F["not_clean"] = "\"" + MeshRobustRepair.NotCleanReasons(result, false).Replace("\"", "'") + "\"";
        F["self_pairs_in"] = MeshRepairMetrics.SelfIntersections(input).ToString();
        F["self_pairs_out"] = MeshRepairMetrics.SelfIntersections(result).ToString();
        var mins = new List<double>(); int below = 0, above = 0;
        foreach (int t in result.TriangleIndices()) {
            Vector3d p = Vector3d.Zero, q = Vector3d.Zero, r = Vector3d.Zero;
            result.GetTriVertices(t, ref p, ref q, ref r);
            TriangleQualityStatistics.Measure(p, q, r, out double minA, out double maxA, out double _, out double _, out double _);
            mins.Add(minA); if (minA < 0.5) ++below; if (maxA > 170) ++above;
        }
        mins.Sort();
        F["min_angle"] = D(mins[0]);
        F["p01"] = D(mins[Math.Min(mins.Count - 1, (int)(0.01 * mins.Count))]);
        F["below05"] = below.ToString(); F["above170"] = above.ToString();
        foreach (bool forward in new[] { true, false }) {
            var hd = new MeshHausdorffDistance(forward ? input : result, forward ? result : input) { Symmetric = false, Tolerance = hdTol * diag, MaxSubdivisions = 2000000 };
            hd.Compute();
            F[forward ? "hd_in_to_out" : "hd_out_to_in"] = D(hd.UpperBound / diag);
            F[forward ? "hd_in_to_out_conv" : "hd_out_to_in_conv"] = hd.Converged ? "true" : "false";
        }
        var fm = new MeshFidelityMetrics(input, result) { SurfaceSamples = 20000, VolumeSamples = 0, Curvature = false, OuterSurface = false, RelativeThresholds = new[] { 0.001, 0.005 } };
        if (fm.Compute()) { F["f_0001"] = D(fm.FScore[0]); F["f_0005"] = D(fm.FScore[1]); F["genus_in"] = fm.ReferenceTopology.Genus.ToString(); F["genus_out"] = fm.MeshTopology.Genus.ToString(); }
        Console.WriteLine(Json(F));
        return 0;
    }

    static string Json(SortedDictionary<string, string> f) => "{" + string.Join(",", f.Select(kv => "\"" + kv.Key + "\":" + kv.Value)) + "}";
}
