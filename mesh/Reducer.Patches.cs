// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading.Tasks;

namespace g3
{
    // PROTOTYPE: reduction to a triangle count on patches, in parallel, with one error limit for all patches that is raised in steps; then the rest on one thread
    public partial class Reducer
    {
        int seamVertices = 0;
        bool collapse_joins_seam(int keep, int gone)
        {
            if (keep >= seamVertices) return false;
            foreach (int v in mesh.VtxVerticesFast(gone))
                if (v < seamVertices && v != keep && mesh.FindEdge(v, keep) == DMesh3.InvalidID) return true;
            return false;
        }

        sealed class PatchReducer : Reducer
        {
            public QuadricError[] Seed; public Vector3d Origin; public double Scale;
            public PatchReducer(DMesh3 m) : base(m) { }
            protected override void InitializeVertexQuadrics()
            {
                if (Seed == null) { base.InitializeVertexQuadrics(); return; }
                quadricOrigin = Origin; quadricScale = Scale; vertQuadrics = Seed;
            }
            public void Global() { base.InitializeVertexQuadrics(); }
            public void Begin(double priorityScale)
            {
                ReduceMode = TargetModes.MaxQuadricError; TargetCount = 1; MinEdgeLength = double.MaxValue;
                begin_pass(); start_collapse_log(); init_localized_masks(); ensure_triangle_grid(); ensure_parts();
                Precompute(); ensure_reference_normals(); InitializeVertexQuadrics(); InitializeQueue();
                bowtieState = new sbyte[mesh.MaxVertexID]; bowtieStamp = mesh.ShapeTimestamp;
            }
            // the errors of the queue at the shares q (for the first limit)
            public double FirstError => EdgeQueue.Count > 0 ? EdgeQueue.FirstPriority / PriorityScale : double.PositiveInfinity;
            readonly List<int> later = new List<int>();
            public void Continue(double limit, int floor)
            {
                MaxQuadricError = limit;
                foreach (int e in later) if (mesh.IsEdge(e) && EdgeQueue.Contains(e) == false) { var q = EdgeQuadrics[e]; EdgeQueue.Insert(e, priority(evaluate(ref q.q, q.collapse_pt))); }
                later.Clear();
                while (EdgeQueue.Count > 0 && mesh.TriangleCount > floor) {
                    if (EdgeQueue.FirstPriority > priority(frame_error_limit(limit))) break;
                    int eid = EdgeQueue.Dequeue();
                    if (!mesh.IsEdge(eid)) continue;
                    enforceQuadricBudget = true;
                    var r = CollapseEdge(eid, EdgeQuadrics[eid].collapse_pt, out int kept);
                    enforceQuadricBudget = false;
                    if (r == ProcessResult.Ok_Collapsed) { vertQuadrics[kept] = EdgeQuadrics[eid].q; UpdateNeighbours(kept); }
                    else if (r == ProcessResult.Ignored_ExceedsQuadricError) later.Add(eid);
                }
            }
            public QuadricError[] Q => vertQuadrics;
        }

        // share of the way (in the logarithm of the count) each round goes of what is left
        internal static double[,] Share = { { 1, 1, 1 }, { 1, 1, 1 }, { .75, 1, 1 }, { .6, .6, 1 } };
        internal static bool FinishInPatches = false;
        internal static double SetupS, CutS, PatchS, StitchS, LastS; internal static int Stages, LastPatches, BeforeLast;

        /// <summary> PROTOTYPE m is replaced by its reduction to count triangles </summary>
        internal static void ReduceInPatches(DMesh3 m, int count, Action<Reducer> configure, int size, int rounds, int threads)
        {
            long t = Stopwatch.GetTimestamp();
            var opt = new ParallelOptions(); if (threads > 0) opt.MaxDegreeOfParallelism = threads;
            void each(int n, Action<int> f) { if (threads == 1) for (int i = 0; i < n; ++i) f(i); else Parallel.For(0, n, opt, f); }
            var g = new PatchReducer(m); configure?.Invoke(g); g.Global();
            Vector3d origin = g.quadricOrigin; double scale = g.quadricScale; QuadricError[] q = g.vertQuadrics;
            ComputeReferenceNormals(m, out Vector3d[] rn, out double[] rl);
            SetupS += Remesher.sec(ref t);
            double error = 0; double[] shares = { 0.5, 0.37, 0.62 }; Stages = 0;
            for (int round = 0; round < rounds; ++round) {
                var owner = new int[m.MaxTriangleID]; int K = Remesher.cut(m, size, shares[round % 3], owner, threads); LastPatches = K;
                if (K < 2) break;
                var tris = new List<int>[K]; for (int k = 0; k < K; ++k) tris[k] = new List<int>(size);
                foreach (int x in m.TriangleIndices()) tris[owner[x]].Add(x);
                var seam = new bool[m.MaxVertexID];
                each(64, p => { for (int v = (int)((long)m.MaxVertexID * p / 64), e = (int)((long)m.MaxVertexID * (p + 1) / 64); v < e; ++v) { if (!m.IsVertex(v)) continue; int o = -1; foreach (int x in m.VtxTrianglesFast(v)) { if (o < 0) o = owner[x]; else if (owner[x] != o) { seam[v] = true; break; } } } });
                CutS += Remesher.sec(ref t);
                var red = new PatchReducer[K]; var back = new List<int>[K];
                each(K, k => {
                    var s = DMesh3.WithoutNormals(); var map = new Dictionary<int, int>(); var b = new List<int>();
                    int get(int gv) { if (!map.TryGetValue(gv, out int sv)) { sv = map[gv] = s.AppendVertex(m.GetVertex(gv)); b.Add(gv); } return sv; }
                    foreach (int x in tris[k]) { Index3i c = m.GetTriangle(x); for (int j = 0; j < 3; ++j) if (seam[c[j]]) get(c[j]); }
                    int ns = b.Count;
                    foreach (int x in tris[k]) { Index3i c = m.GetTriangle(x); if (s.AppendTriangle(get(c.a), get(c.b), get(c.c)) < 0) throw new Exception("patch triangle refused"); }
                    var r = new PatchReducer(s); configure?.Invoke(r);
                    var con = new MeshConstraints();
                    for (int v = 0; v < ns; ++v) con.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
                    foreach (int e in s.EdgeIndices()) { Index2i ev = s.GetEdgeV(e); if (ev.a < ns && ev.b < ns && s.IsBoundaryEdge(e)) con.SetOrUpdateEdgeConstraint(e, EdgeConstraint.FullyConstrained); }
                    r.SetExternalConstraints(con); r.seamVertices = ns;
                    r.Seed = new QuadricError[b.Count]; r.SeedReferenceNormals = new Vector3d[b.Count]; r.SeedReferenceLengths = new double[b.Count]; r.Origin = origin; r.Scale = scale;
                    for (int v = 0; v < b.Count; ++v) { r.Seed[v] = q[b[v]]; r.SeedReferenceNormals[v] = rn[b[v]]; r.SeedReferenceLengths[v] = rl[b[v]]; }
                    r.Begin(0); red[k] = r; back[k] = b;
                });
                // one limit for all, raised until the count is near. No patch goes below its even share of what is still to remove in this step: the sum never passes the target
                if (round == 0) { var firsts = new List<double>(); foreach (var r in red) { var list = new List<double>(); foreach (var e in r.EdgeQuadrics) if (r.mesh.IsEdge(e.eid) && r.EdgeQueue.Contains(e.eid)) { var qe = e; double x = r.evaluate(ref qe.q, qe.collapse_pt) * 1; list.Add(x); } list.Sort(); for (int i = 0; i < 64 && list.Count > 0; ++i) firsts.Add(list[(int)((long)(list.Count - 1) * i / 63)]); } firsts.Sort(); error = 0; for (int i = 0; i < firsts.Count; ++i) if (firsts[i] > 0) { error = Math.Max(firsts[firsts.Count / 8], firsts[i]); break; } }
                int lastGoal = count + (int)(0.02 * count); int goal = round == rounds - 1 ? lastGoal : (int)Math.Max(lastGoal, m.TriangleCount * Math.Pow(lastGoal / (double)m.TriangleCount, Share[rounds, round])), total = m.TriangleCount, before;
                double factor = 4;
                for (int stage = 0; stage < 60 && total > goal; ++stage) {
                    before = total; double keep = goal / (double)total; int now = total;
                    var floors = new int[K]; for (int k = 0; k < K; ++k) floors[k] = (int)Math.Ceiling(red[k].mesh.TriangleCount * Math.Min(1, Math.Max(keep, 0)) * (keep > 0.8 ? 1 : 1));
                    double limit = error;
                    each(K, k => red[k].Continue(limit, floors[k]));
                    total = 0; for (int k = 0; k < K; ++k) total += red[k].mesh.TriangleCount;
                    Stages++;
                    double rate = before / (double)total;       // how far the last step came
                    double need = total / (double)goal;
                    if (need <= 1.03) break;
                    factor = rate > 1.0001 ? Math.Min(8, Math.Max(1.05, Math.Pow(factor, 0.7 * Math.Log(need) / Math.Log(rate)))) : 8;
                    error *= factor;
                }
                if (FinishInPatches && round == rounds - 1 && total > count && total <= 1.1 * count) {
                    // the rest to the exact count inside the patches, each its share (largest remainders first, ties by patch index)
                    int rest = total - count; var floors = new int[K]; var share = new double[K]; int given = 0; var byRest = new int[K];
                    for (int k = 0; k < K; ++k) { share[k] = (double)rest * red[k].mesh.TriangleCount / total; floors[k] = (int)share[k]; given += floors[k]; byRest[k] = k; }
                    Array.Sort(byRest, (a, b) => { int c = (share[b] - floors[b]).CompareTo(share[a] - floors[a]); return c != 0 ? c : a.CompareTo(b); });
                    for (int i = 0; i < rest - given; ++i) floors[byRest[i]]++;
                    double limit = 16 * error;
                    each(K, k => { int to = red[k].mesh.TriangleCount - floors[k]; red[k].Continue(limit, to + 1); });   // (a collapse takes 2: never below the share)
                    total = 0; for (int k = 0; k < K; ++k) total += red[k].mesh.TriangleCount;
                    for (int k = 0; k < K && total > count; ++k) { int was = red[k].mesh.TriangleCount; red[k].Continue(limit, was - 1); total += red[k].mesh.TriangleCount - was; }
                }
                PatchS += Remesher.sec(ref t);
                var res = DMesh3.WithoutNormals(); var of = new int[m.MaxVertexID]; for (int i = 0; i < of.Length; ++i) of[i] = -1;
                var nq = new List<QuadricError>(); var nn = new List<Vector3d>(); var nl = new List<double>();
                for (int k = 0; k < K; ++k) {
                    var r = red[k]; DMesh3 s = r.mesh; int ns = r.seamVertices; var map = new int[s.MaxVertexID];
                    foreach (int v in s.VertexIndices()) {
                        if (v < ns) {
                            int gv = back[k][v];
                            if (of[gv] < 0) { of[gv] = res.AppendVertex(m.GetVertex(gv)); nq.Add(q[gv]); nn.Add(rn[gv]); nl.Add(rl[gv]); }
                            int w = map[v] = of[gv]; nq[w] = plus_change(nq[w], r.Q[v], q[gv]);
                            if (r.refNormals != null) { nn[w] += r.refNormals[v] - rn[gv]; nl[w] += r.refLengths[v] - rl[gv]; }
                        } else { map[v] = res.AppendVertex(s.GetVertex(v)); nq.Add(r.Q[v]); nn.Add(r.refNormals != null ? r.refNormals[v] : Vector3d.Zero); nl.Add(r.refLengths != null ? r.refLengths[v] : 0); }
                    }
                    foreach (int x in s.TriangleIndices()) { Index3i c = s.GetTriangle(x); if (res.AppendTriangle(map[c.a], map[c.b], map[c.c]) < 0) throw new Exception("stitch triangle refused"); }
                }
                m.Copy(res); q = nq.ToArray(); rn = nn.ToArray(); rl = nl.ToArray();
                StitchS += Remesher.sec(ref t);
            }
            BeforeLast = m.TriangleCount;
            if (FinishInPatches && m.TriangleCount <= count) return;
            var last = new PatchReducer(m) { Seed = q, Origin = origin, Scale = scale }; configure?.Invoke(last); last.SeedReferenceNormals = rn; last.SeedReferenceLengths = rl;
            last.ReduceToTriangleCount(count);
            LastS += Remesher.sec(ref t);
        }

        static QuadricError plus_change(QuadricError sum, QuadricError after, QuadricError before)
        {
            sum.Axx += after.Axx - before.Axx; sum.Axy += after.Axy - before.Axy; sum.Axz += after.Axz - before.Axz; sum.Ayy += after.Ayy - before.Ayy; sum.Ayz += after.Ayz - before.Ayz; sum.Azz += after.Azz - before.Azz;
            sum.bx += after.bx - before.bx; sum.by += after.by - before.by; sum.bz += after.bz - before.bz; sum.c += after.c - before.c;
            return sum;
        }
    }
}
