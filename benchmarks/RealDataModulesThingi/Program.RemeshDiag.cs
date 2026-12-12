// Diagnosis of the remesher's unclean results (issue #2664): the CLI recipe of Program.Extra.cs Remesh under several settings, with the stage (edge operations, smoothing, projection) that
// first creates a degenerate triangle, what the degenerate triangles look like at the end, the time per stage, and ablations of one operation at a time. No defect classes: the rows only
// carry numbers (counts, ratios, milliseconds), never a coordinate.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    sealed class DiagRemesher : Remesher
    {
        public DiagRemesher(DMesh3 m, double diag) : base(m) { areaEps = 1e-12 * diag * diag; }
        readonly double areaEps;
        public int Prev, FirstPass = -1; public string FirstStage = "";
        public int[] NewByStage = new int[3];       // degenerate triangles that a stage added (sum over the passes; one it removed does not count)
        public long[] TicksByStage = new long[3];   // ops, smooth, project
        public int Pass; public int PeakDegenerate;
        public bool TrackSi; public int FirstSiPass = -1; public string FirstSiStage = "";
        Stopwatch w = new Stopwatch();
        // the operations that left more degenerate triangles around the edge than were there before: op | context | kind of the new triangle -> (operations, triangles)
        public bool TrackOps; public Dictionary<string, int> Events = new Dictionary<string, int>();
        public Dictionary<string, int> OpCounts = new Dictionary<string, int>();
        bool Deg(int t) { return mesh.GetTriArea(t) < areaEps; }
        int DegAround(int v) { int n = 0; foreach (int t in mesh.VtxTrianglesItr(v)) if (Deg(t)) n++; return n; }
        string Ctx(int edgeID, int a, int b)
        {
            if (constraints == null) return "free";
            var ec = constraints.GetEdgeConstraint(edgeID); var va = constraints.GetVertexConstraint(a); var vb = constraints.GetVertexConstraint(b);
            string e = (ec.CanFlip && ec.CanCollapse && ec.CanSplit) ? "e0" : "e1";
            string Vk(VertexConstraint v) => v.Fixed ? "F" : (v.Target != null ? "T" : "-");
            return e + Vk(va) + Vk(vb);
        }
        int lastNew; string lastCtxKey;
        void Note(string op, string ctx, int added, int tri) { if (added > 0) { string k = op + "|" + ctx; Events[k] = (Events.TryGetValue(k, out int x) ? x : 0) + 1; Events[k + "|tris"] = (Events.TryGetValue(k + "|tris", out int y) ? y : 0) + added; } OpCounts[op] = (OpCounts.TryGetValue(op, out int z) ? z : 0) + 1; }
        int opBefore; string opCtx; int opA, opB, opEdge;
        protected override ProcessResult ProcessEdge(int edgeID)
        {
            if (!TrackOps || !mesh.IsEdge(edgeID)) return base.ProcessEdge(edgeID);
            Index2i ev = mesh.GetEdgeV(edgeID); opA = ev.a; opB = ev.b; opEdge = edgeID;
            opCtx = Ctx(edgeID, opA, opB);
            Index2i et = mesh.GetEdgeT(edgeID);
            int before = DegAround(opA) + DegAround(opB);   // (the triangles on the edge twice: both sides count the same way after)
            opBefore = before;
            ProcessResult res = base.ProcessEdge(edgeID);
            if (res == ProcessResult.Ok_Flipped) {
                int after = DegAround(opA) + DegAround(opB); Note("flip", opCtx, Math.Max(0, after - before), 0);
            }
            return res;
        }
        protected override void OnEdgeSplit(int edgeID, int va, int vb, DMesh3.EdgeSplitInfo splitInfo)
        {
            base.OnEdgeSplit(edgeID, va, vb, splitInfo);
            if (!TrackOps) return;
            int after = DegAround(splitInfo.vNew); Note("split", opCtx, Math.Max(0, after - opBefore), 0);
        }
        protected override void OnEdgeCollapse(int edgeID, int va, int vb, DMesh3.EdgeCollapseInfo collapseInfo)
        {
            base.OnEdgeCollapse(edgeID, va, vb, collapseInfo);
            if (!TrackOps) return;
            int after = DegAround(va); Note("collapse", opCtx, Math.Max(0, after - opBefore), 0);
        }
        public int CountDegenerate() { int n = 0; foreach (int t in mesh.TriangleIndices()) if (mesh.GetTriArea(t) < areaEps) n++; return n; }
        void Begin() { w.Restart(); }
        void End(int stage, string name)
        {
            TicksByStage[stage] += w.ElapsedTicks;
            int c = CountDegenerate();
            if (c > Prev) { NewByStage[stage] += c - Prev; if (FirstPass < 0) { FirstPass = Pass; FirstStage = name; } }
            Prev = c; if (c > PeakDegenerate) PeakDegenerate = c;
            if (TrackSi && FirstSiPass < 0 && MeshRepairMetrics.HasSelfIntersections(mesh)) { FirstSiPass = Pass; FirstSiStage = name; }
        }
        protected override void begin_ops() { base.begin_ops(); Begin(); }
        protected override void end_ops() { base.end_ops(); End(0, "ops"); }
        protected override void begin_smooth() { base.begin_smooth(); Begin(); }
        protected override void end_smooth() { base.end_smooth(); End(1, "smooth"); }
        protected override void begin_project() { base.begin_project(); Begin(); }
        protected override void end_project() { base.end_project(); End(2, "project"); Pass++; }
    }

    // area / diag^2 of the worst triangle, how many triangles are below the NotCleanReason limit, how they are made: two corners at one position, or collinear corners; ratio of their shortest edge to the target
    static void DegenerateShape(DMesh3 m, double diag, double target, string name)
    {
        double eps = 1e-12 * diag * diag;
        int n = 0, coincident = 0, collinear = 0, nearLimit = 0; double minArea = double.MaxValue, maxMinEdge = 0, maxLongEdge = 0;
        foreach (int t in m.TriangleIndices()) {
            double a = m.GetTriArea(t);
            if (a >= eps) continue;
            n++; if (a > 0.01 * eps) nearLimit++;
            Index3i tri = m.GetTriangle(t); Vector3d p0 = m.GetVertex(tri.a), p1 = m.GetVertex(tri.b), p2 = m.GetVertex(tri.c);
            double e0 = p0.Distance(p1), e1 = p1.Distance(p2), e2 = p2.Distance(p0);
            double mn = Math.Min(e0, Math.Min(e1, e2)), mx = Math.Max(e0, Math.Max(e1, e2));
            if (mn <= 1e-9 * target) coincident++; else collinear++;
            minArea = Math.Min(minArea, a); maxMinEdge = Math.Max(maxMinEdge, mn); maxLongEdge = Math.Max(maxLongEdge, mx);
        }
        row[name + "_degen"] = n;
        if (n == 0) return;
        row[name + "_degen_coincident"] = coincident; row[name + "_degen_collinear"] = collinear; row[name + "_degen_near_limit"] = nearLimit;
        row[name + "_degen_min_area_over_eps"] = minArea / eps; row[name + "_degen_max_shortedge_over_target"] = maxMinEdge / target; row[name + "_degen_max_longedge_over_target"] = maxLongEdge / target;
    }

    static void RemeshDiag(DMesh3 input, double diag, double target)
    {
        // input: share of triangles with a corner angle below 1 degree (needles) and the shortest edge over the target
        int needles = 0; double minEdge = double.MaxValue;
        foreach (int t in input.TriangleIndices()) {
            Index3i tri = input.GetTriangle(t); Vector3d p0 = input.GetVertex(tri.a), p1 = input.GetVertex(tri.b), p2 = input.GetVertex(tri.c);
            double e0 = p0.Distance(p1), e1 = p1.Distance(p2), e2 = p2.Distance(p0);
            double mn = Math.Min(e0, Math.Min(e1, e2)); minEdge = Math.Min(minEdge, mn);
            double a = input.GetTriArea(t); double mx = Math.Max(e0, Math.Max(e1, e2));
            if (mx > 0 && 2 * a / mx < 0.017 * mx) needles++;      // height over the longest edge below 1/60: an angle of about 1 degree
        }
        row["in_needle_share"] = (double)needles / Math.Max(1, input.TriangleCount); row["in_min_edge_over_target"] = minEdge / target;
        row["in_tris"] = input.TriangleCount;
        // name, quality, self-intersection guard, switches
        var configs = new (string name, double q, bool si, string off)[] {
            ("d", 0, false, ""), ("q", 0.2, false, ""), ("nf", 0, false, "normalflips"), ("qnofeat", 0.2, false, "feat"), ("si", 0, true, ""), ("sf", 0.2, true, ""),
            ("noflip", 0, false, "flip"), ("nocollapse", 0, false, "collapse"), ("nosplit", 0, false, "split"), ("nosmooth", 0, false, "smooth"), ("noproject", 0, false, "project"), ("nofeat", 0, false, "feat"),
        };
        foreach (var c in configs) {
            DMesh3 m = new DMesh3(input);
            var r = new DiagRemesher(m, diag) { SmoothSpeedT = 0.5 };
            if (c.off != "project") r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            if (c.off != "feat") MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.TrackOps = c.name == "d" || c.name == "q";
            r.TrackSi = c.name == "d" || c.name == "q" || c.name == "nf";
            if (c.off == "normalflips") r.PreventNormalFlips = true;
            r.MinTriangleQuality = c.q; r.PreventSelfIntersections = c.si;
            if (c.off == "flip") r.EnableFlips = false; if (c.off == "collapse") r.EnableCollapses = false; if (c.off == "split") r.EnableSplits = false; if (c.off == "smooth") r.EnableSmoothing = false;
            r.SetTargetEdgeLength(target);
            var sw = Stopwatch.StartNew(); bool timedOut = false;
            for (int k = 0; k < 10; ++k) { r.BasicRemeshPass(); if (sw.Elapsed.TotalSeconds > budgetS) { timedOut = true; break; } }
            sw.Stop();
            string n = "x_" + c.name;
            if (timedOut) { row[n + "_timeout"] = true; continue; }
            // the per-stage checks add their own time: the total below is the remesher's stages only
            double stageMs = r.TicksByStage.Sum() * 1000.0 / Stopwatch.Frequency;
            row[n + "_ms"] = sw.ElapsedMilliseconds; row[n + "_tris"] = m.TriangleCount;
            row[n + "_stage_ops_ms"] = r.TicksByStage[0] * 1000.0 / Stopwatch.Frequency; row[n + "_stage_smooth_ms"] = r.TicksByStage[1] * 1000.0 / Stopwatch.Frequency; row[n + "_stage_project_ms"] = r.TicksByStage[2] * 1000.0 / Stopwatch.Frequency;
            row[n + "_new_ops"] = r.NewByStage[0]; row[n + "_new_smooth"] = r.NewByStage[1]; row[n + "_new_project"] = r.NewByStage[2];
            row[n + "_first_pass"] = r.FirstPass; row[n + "_first_stage"] = r.FirstStage; row[n + "_peak_degen"] = r.PeakDegenerate;
            row[n + "_si_rejected"] = r.SelfIntersectionsRejected; row[n + "_inv_rejected"] = r.InvertingPassesRejected;
            DegenerateShape(m, diag, target, n);
            // the checks of NotCleanReason one at a time (the degenerate ones above are the limit 1e-12 diag^2)
            if (r.TrackOps) { foreach (var kv in r.Events) row[n + "_ev_" + kv.Key] = kv.Value; foreach (var kv in r.OpCounts) row[n + "_ops_" + kv.Key] = kv.Value; }
            row[n + "_si_pairs"] = MeshRepairMetrics.SelfIntersectionsAtMost(m, 100000);
            if (r.TrackSi) { row[n + "_first_si_pass"] = r.FirstSiPass; row[n + "_first_si_stage"] = r.FirstSiStage; }
            var d = MeshRobustRepair.FindDefects(m, true);
            row[n + "_defects"] = d.ToString();
        }
    }
}
