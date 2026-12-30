// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using g3;

namespace gs
{
    /// <summary>
    /// The alpha wrap simplification's Reducer on a fixed spatial partition, the regions in parallel (Alpha Wrap 2.0,
    /// option A), then once more serially on the whole mesh.
    ///
    /// The bounding box is cut into Slabs slabs along its longest axis, at the quantiles of the vertex coordinates (about
    /// the same work per slab), each shrunk by half a gap on both sides, so the shrunk slabs B_i are disjoint. A triangle
    /// with all three corners in B_i belongs to region i; every other triangle is frozen. Each region is reduced in its
    /// own copy: its triangles plus the frozen triangles whose (closed) box meets B_i, whose edges and corners are fully
    /// constrained. A collapse of two free vertices is allowed only if the new position lies in B_i (a collapse onto a
    /// pinned vertex keeps that vertex, which lies in B_i). So every triangle of region i stays inside B_i, those of
    /// other regions inside their disjoint slabs, and the frozen ones do not change: the exact self-intersection check
    /// of each copy sees every triangle that a new triangle could meet. Rounds parallel rounds are run, every second one
    /// with the cuts shifted by half a slab (its slabs cover the gaps of the round before), then a serial pass on the
    /// whole mesh. The vertex quadrics and the fold-over references (Reducer.PreventFoldOver) are those of the whole mesh
    /// at the start, carried through every round: a pinned vertex in region i's slab takes what region i's collapses
    /// added to it.
    ///
    /// Deterministic: the partition depends only on the mesh and Slabs, never on the number of cores or threads (Slabs
    /// is a fixed setting); each region is reduced on its own (no shared state, no reduction across threads); the results
    /// are put together in region order. So the result is the same for every MaxThreads (1 is the serial reference) and
    /// every run. It is not the result of one serial Reducer run: the collapses happen in another order, and every round
    /// evaluates the edges again that a guard refused before (T1, 100 meshes: 3 % fewer triangles at the median).
    ///
    /// Differences to one Reducer run, for a caller that has used that: CancelF is called from the regions' threads at
    /// the same time (it must be thread-safe); an exception in a region surfaces as AggregateException; the regions run
    /// with PreserveBoundaryShape = false (an open mesh loses boundary vertices; the wrap is closed); the result has no
    /// vertex normals, colours, UVs or triangle groups. If the slabs cannot be kept apart (the gap is lost in the rounding
    /// of the coordinates, or GapEdgeLengths is 0), the partition is not used: one serial Reducer run (SerialFallbacks).
    /// </summary>
    internal class PartitionedReduction
    {
        /// <summary> number of slabs (fixed: not derived from the core count, which would change the result) </summary>
        public int Slabs = 8;
        /// <summary> parallel rounds before the serial one (every second with the cuts shifted by half a slab) </summary>
        public int Rounds = 2;
        /// <summary> gap between the slabs, in mean edge lengths </summary>
        public double GapEdgeLengths = 1.0;
        /// <summary> threads for the regions (0: the default of the platform) </summary>
        public int MaxThreads = 0;
        /// <summary> sets the reducer options (the same for the regions and the last pass) </summary>
        public Action<Reducer> Configure;
        // Configure plus the shared MaxDeviation reference (Reduce)
        Action<Reducer> configure;
        /// <summary> (tests) false: a pinned vertex keeps its quadric and fold-over reference from before the round (the
        /// earlier error: what the region's collapses added to it is lost, and later collapses are costed too low) </summary>
        internal bool CarryPinnedVertexData = true;
        /// <summary>
        /// When true, Reduce() retains the Round-0 partition and per-slab reduced submeshes in Round0 so a caller
        /// whose global certification fails on a subset of slabs can re-reduce only those slabs via RetrySlabs() (#2226 B2).
        /// Does not change Reduce()'s output.
        /// </summary>
        internal bool CaptureRound0 = false;
        /// <summary> Round-0 and Round-1 snapshots captured when CaptureRound0 is true and Reduce() did not fall back to serial </summary>
        internal Round0Snapshot Round0;
        internal Round0Snapshot Round1;
        /// <summary>
        /// (opt-in prototype, #2226 / #2429) When true, each slab and the serial final pass use
        /// Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay (KeepClearOf active on Pass 1 with no si_grid,
        /// localized SI replay only on slabs with Pass-1 self-intersections). Default false (unchanged).
        /// </summary>
        internal bool UseLocalizedReplay = false;
        /// <summary> Aggregated localized-replay stats across slabs and last pass when UseLocalizedReplay is true. </summary>
        internal Reducer.LocalizedReplayStats LastReplayStats;
        /// <summary> Replay rounds executed inside parallel slab regions (excluding the serial last pass). </summary>
        internal int SlabReplayRounds;
        /// <summary> cancel: checked after every round; the mesh so far is returned </summary>
        public Func<bool> CancelF = () => false;

        internal sealed class Round0Snapshot
        {
            public DMesh3 Input;
            public QuadricError[] InputQ;
            public Vector3d[] InputN;
            public double[] InputL;
            public Vector3d Origin;
            public double Scale;
            public double MaxError;
            public int Axis;
            public double Gap;
            public double[] Cut;
            public AxisAlignedBox3d[] Boxes;
            public int[] Owner;
            public AxisAlignedBox3d[] TriBox;
            public DMesh3[] Results;
            public int[][] SubToGlobal;
            public QuadricError[][] SubQuadrics;
            public Vector3d[][] SubNormals;
            public double[][] SubLengths;
            public HashSet<int>[] SubFrozenTris;
            // Stitch layout of this round's output mesh (frozen vertex count + start vertex ID per region k)
            public int FrozenVertCount;
            public int[] StitchVertStart;
            // Owned triangle count per region k (belt-and-suspenders check for Round-1 clean slab reuse)
            public int[] OwnedTriCount;
            // Input.MaxVertexID captured so Round1 can release its Input mesh immediately (O1)
            public int InputMaxVertexID;
        }

        // counts of the last run
        public int RegionTriangles, FrozenTriangles;
        public long RegionCollapses, LastCollapses, SetupMs, RegionMs, StitchMs, LastMs;
        /// <summary> runs that fell back to one serial Reducer run (the slabs could not be kept apart) </summary>
        public int SerialFallbacks;
        // diagnostics of the last RetrySlabs run (tests)
        internal bool ReusedRound1;
        internal bool LocalizedLast;
        internal int DirtyRound1Slabs;

        /// <summary> a Reducer with given vertex quadrics (relative to origin) and a box for the new positions </summary>
        class SeededReducer : Reducer
        {
            readonly QuadricError[] seed;
            readonly Vector3d origin;
            readonly double scale;
            public AxisAlignedBox3d Box = AxisAlignedBox3d.Infinite;
            public bool LimitToBox;
            // (the vertices held here are the cuts, not the caller's, and every collapse checks the error of its real point: ranking by that point
            // brings nothing, on 42 reductions of 5 real models neither fewer triangles nor a smaller distance, and would change every result, #4663)
            public SeededReducer(DMesh3 m, QuadricError[] seed, Vector3d origin, double scale) : base(m)
            { this.seed = seed; this.origin = origin; this.scale = scale; CostConstrainedPoint = false; ErrorSamples = 0; }

            protected override void InitializeVertexQuadrics()
            {
                quadricOrigin = origin;
                quadricScale = scale;
                set_reach_box();
                vertQuadrics = new QuadricError[mesh.MaxVertexID];
                Array.Copy(seed, vertQuadrics, Math.Min(seed.Length, vertQuadrics.Length));
            }

            // (a run cancelled before its setup has no quadrics yet: the seeded ones)
            public QuadricError[] VertexQuadrics { get { return vertQuadrics ?? seed; } }

            protected override ProcessResult CollapseEdge(int edgeID, Vector3d vNewPos, out int collapseToV)
            {
                if (LimitToBox && mesh.IsEdge(edgeID)) {
                    Index2i ev = mesh.GetEdgeV(edgeID);
                    bool fa = constraints != null && constraints.GetVertexConstraint(ev.a).Fixed;
                    bool fb = constraints != null && constraints.GetVertexConstraint(ev.b).Fixed;
                    // (with a fixed corner the collapse goes to it, which lies in the box)
                    if (!fa && !fb && !inside(ref Box, ref vNewPos)) {
                        collapseToV = DMesh3.InvalidID;
                        return ProcessResult.Ignored_Constrained;
                    }
                }
                ProcessResult res = base.CollapseEdge(edgeID, vNewPos, out collapseToV);
                if (res == ProcessResult.Ok_Collapsed) Collapses++;
                return res;
            }
            public long Collapses;

            // the quadrics of a mesh, computed as the base Reducer does (exported for the regions)
            public static QuadricError[] Compute(DMesh3 m, Action<Reducer> configure, out Vector3d origin, out double scale)
            {
                var r = new SeededReducer(m, null, Vector3d.Zero, 1);
                configure?.Invoke(r);
                r.compute_base_quadrics();
                origin = r.quadricOrigin;
                scale = r.quadricScale;
                return r.vertQuadrics;
            }

            void compute_base_quadrics() { base.InitializeVertexQuadrics(); }
        }

        static bool inside(ref AxisAlignedBox3d b, ref Vector3d p)
        {
            return p.x >= b.Min.x && p.x <= b.Max.x && p.y >= b.Min.y && p.y <= b.Max.y && p.z >= b.Min.z && p.z <= b.Max.z;
        }

        static bool overlaps(ref AxisAlignedBox3d a, ref AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y
                && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }

        static void accumulate_replay_stats(Reducer.LocalizedReplayStats dst, Reducer.LocalizedReplayStats src)
        {
            if (dst == null || src == null) return;
            dst.InitialSelfIntersections += src.InitialSelfIntersections;
            dst.FinalSelfIntersections += src.FinalSelfIntersections;
            dst.Rounds += src.Rounds;
            dst.MarkedVertices += src.MarkedVertices;
            dst.UsedFullFallback |= src.UsedFullFallback;
            dst.Pass1Ms += src.Pass1Ms;
            dst.DetectMs += src.DetectMs;
            dst.ReplayMs += src.ReplayMs;
        }

        static bool config_prevents_si(Action<Reducer> cfg)
        {
            if (cfg == null) return false;
            var p = new Reducer(DMesh3.WithoutNormals());
            cfg(p);
            return p.PreventSelfIntersections;
        }

        // Reducer.MinComponentVolumeRelative of the parts: the flat closed components belong to no region (a region sees only an open
        // part of one that spans regions, and would reduce it). A field, not read from Configure: probing Configure would call it more often
        public double MinComponentVolumeRelative = 1e-9;

        // run one region k of a round into results[k] (pure wrt other slabs, thread-safe)
        static void run_region(int k, DMesh3 m, QuadricError[] q, Vector3d[] rn, double[] rl, Vector3d origin, double scale, double maxError,
            AxisAlignedBox3d box, int[] owner, AxisAlignedBox3d[] triBox, Action<Reducer> regionConfigure,
            DMesh3[] results, int[][] subToGlobal, QuadricError[][] subQuadrics, Vector3d[][] subNormals, double[][] subLengths,
            HashSet<int>[] subFrozenTris, long[] collapses,
            bool localizedReplay = false, Func<bool> cancelF = null, Reducer.LocalizedReplayStats[] slabStats = null)
        {
            int NT = m.MaxTriangleID;
            var sub = DMesh3.WithoutNormals();
            var g2s = new Dictionary<int, int>();
            var s2g = new List<int>();
            var frozenSub = new HashSet<int>();
            Func<int, int> vid = (gv) => {
                int sv;
                if (g2s.TryGetValue(gv, out sv)) return sv;
                sv = sub.AppendVertex(m.GetVertex(gv));
                g2s[gv] = sv; s2g.Add(gv);
                return sv;
            };
            for (int t = 0; t < NT; ++t) {
                if (!m.IsTriangle(t)) continue;
                bool own = owner[t] == k;
                if (!own && !(owner[t] < 0 && overlaps(ref triBox[t], ref box))) continue;
                Index3i tv = m.GetTriangle(t);
                int st = sub.AppendTriangle(vid(tv.a), vid(tv.b), vid(tv.c));
                // (a subset of the triangles of a valid DMesh3 is always appended; a refused one would be lost, or leave
                // the corners of a frozen triangle free)
                if (st < 0) throw new InvalidOperationException("PartitionedReduction: region triangle refused");
                if (!own) frozenSub.Add(st);
            }
            var cons = new MeshConstraints();
            foreach (int st in frozenSub) {
                Index3i tv = sub.GetTriangle(st), te = sub.GetTriEdges(st);
                for (int j = 0; j < 3; ++j) {
                    cons.SetOrUpdateVertexConstraint(tv[j], VertexConstraint.Pinned);
                    cons.SetOrUpdateEdgeConstraint(te[j], EdgeConstraint.FullyConstrained);
                }
            }
            var sq = new QuadricError[sub.MaxVertexID];
            var sn = new Vector3d[sub.MaxVertexID];
            var sl = new double[sub.MaxVertexID];
            for (int sv = 0; sv < s2g.Count; ++sv) { sq[sv] = q[s2g[sv]]; sn[sv] = rn[s2g[sv]]; sl[sv] = rl[s2g[sv]]; }
            SeededReducer r;
            if (localizedReplay && config_prevents_si(regionConfigure)) {
                var st = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    sub, maxError,
                    (red) => {
                        regionConfigure?.Invoke(red);
                        red.PreserveBoundaryShape = false;
                        red.SetExternalConstraints(cons);
                    },
                    MeshRepairMetrics.SelfIntersectionPairs,
                    baselineSelfIntersections: -1,
                    marginRings: 3,
                    maxReplayRounds: 2,
                    cancelF: cancelF,
                    createReducer: (dm) => new SeededReducer(dm, sq, origin, scale) { Box = box, LimitToBox = true, SeedReferenceNormals = sn, SeedReferenceLengths = sl });
                if (slabStats != null) slabStats[k] = st;
                r = st.FinalReducer as SeededReducer;
            } else {
                r = new SeededReducer(sub, sq, origin, scale) { Box = box, LimitToBox = true, SeedReferenceNormals = sn, SeedReferenceLengths = sl };
                regionConfigure?.Invoke(r);
                r.PreserveBoundaryShape = false;
                r.SetExternalConstraints(cons);
                r.ReduceToMaxQuadricError(maxError);
            }
            results[k] = sub;
            subToGlobal[k] = s2g.ToArray();
            subQuadrics[k] = r != null ? r.VertexQuadrics : sq;
            subNormals[k] = r != null ? r.ReferenceNormals : sn; subLengths[k] = r != null ? r.ReferenceLengths : sl;
            subFrozenTris[k] = frozenSub;
            collapses[k] = r != null ? r.Collapses : 0;
        }

        // stitch frozen triangles of m with reduced regions results[0..K-1] in exact region order
        DMesh3 stitch_round(DMesh3 m, QuadricError[] q, Vector3d[] rn, double[] rl, int[] owner, AxisAlignedBox3d[] boxes,
            DMesh3[] results, int[][] subToGlobal, QuadricError[][] subQuadrics, Vector3d[][] subNormals, double[][] subLengths,
            HashSet<int>[] subFrozenTris, out QuadricError[] resQuadrics, out Vector3d[] resNormals, out double[] resLengths,
            out int frozenVertCount, out int[] stitchVertStart,
            HashSet<int> carryFrozenTris = null, int[] carryS2G = null,
            HashSet<int> nextFrozenTris = null, List<int> nextS2G = null)
        {
            int NT = m.MaxTriangleID, K = boxes.Length;
            var res = DMesh3.WithoutNormals();
            var gmap = new Dictionary<int, int>();
            var resQ = new List<QuadricError>();
            var resN = new List<Vector3d>();
            var resL = new List<double>();
            Func<int, int> gvid = (gv) => {
                int rv;
                if (gmap.TryGetValue(gv, out rv)) return rv;
                rv = res.AppendVertex(m.GetVertex(gv));
                gmap[gv] = rv; resQ.Add(q[gv]); resN.Add(rn[gv]); resL.Add(rl[gv]);
                if (nextS2G != null) nextS2G.Add((carryS2G != null && gv < carryS2G.Length) ? carryS2G[gv] : -1);
                return rv;
            };
            for (int t = 0; t < NT; ++t) {
                if (!m.IsTriangle(t) || owner[t] >= 0) continue;
                Index3i tv = m.GetTriangle(t);
                int nt = res.AppendTriangle(gvid(tv.a), gvid(tv.b), gvid(tv.c));
                if (nt < 0)
                    throw new InvalidOperationException("PartitionedReduction: frozen triangle refused");
                if (nextFrozenTris != null && carryFrozenTris != null && carryFrozenTris.Contains(t))
                    nextFrozenTris.Add(nt);
            }
            frozenVertCount = res.MaxVertexID;
            stitchVertStart = new int[K];
            for (int k = 0; k < K; ++k) {
                stitchVertStart[k] = res.MaxVertexID;
                DMesh3 sub = results[k];
                int[] s2g = subToGlobal[k];
                var smap = new Dictionary<int, int>();
                Func<int, int> svid = (sv) => {
                    int rv;
                    if (smap.TryGetValue(sv, out rv)) return rv;
                    // (a vertex of the frozen part keeps its global vertex; a free one is new)
                    if (sv < s2g.Length && s2g[sv] >= 0 && gmap.ContainsKey(s2g[sv])) {
                        rv = gmap[s2g[sv]];
                        // (a pinned vertex in this region's slab has absorbed the free vertices collapsed onto it: its quadric
                        // and fold-over reference come from this region; a pinned vertex of another slab is unchanged here)
                        Vector3d pv = sub.GetVertex(sv);
                        if (CarryPinnedVertexData && inside(ref boxes[k], ref pv)) {
                            resQ[rv] = subQuadrics[k][sv];
                            if (subNormals[k] != null) { resN[rv] = subNormals[k][sv]; resL[rv] = subLengths[k][sv]; }
                        }
                    } else {
                        rv = res.AppendVertex(sub.GetVertex(sv)); resQ.Add(subQuadrics[k][sv]);
                        resN.Add(subNormals[k] != null ? subNormals[k][sv] : Vector3d.Zero); resL.Add(subLengths[k] != null ? subLengths[k][sv] : 0);
                        if (nextS2G != null) nextS2G.Add(-1);
                    }
                    smap[sv] = rv;
                    return rv;
                };
                foreach (int st in sub.TriangleIndices()) {
                    if (subFrozenTris[k].Contains(st)) continue;
                    Index3i tv = sub.GetTriangle(st);
                    if (res.AppendTriangle(svid(tv.a), svid(tv.b), svid(tv.c)) < 0)
                        throw new InvalidOperationException("PartitionedReduction: region triangle refused in the stitch");
                }
            }
            resQuadrics = resQ.ToArray(); resNormals = resN.ToArray(); resLengths = resL.ToArray();
            return res;
        }

        // one round: the regions of a partition in parallel, put together; returns the mesh and its vertex quadrics
        DMesh3 round(DMesh3 m, QuadricError[] q, Vector3d[] rn, double[] rl, Vector3d origin, double scale, double maxError, bool shifted,
            out QuadricError[] resQuadrics, out Vector3d[] resNormals, out double[] resLengths,
            out Round0Snapshot snapshot, Func<int, double, double, Action<Reducer>> configureForSlab = null,
            AxisAlignedBox3d? clipBox = null, HashSet<int> extraFrozenTris = null, int[] carryS2G = null,
            HashSet<int> nextFrozenTris = null, List<int> nextS2G = null)
        {
            snapshot = null;
            // the partition
            AxisAlignedBox3d bounds = m.CachedBounds;
            int axis = 0;
            for (int d = 1; d < 3; ++d)
                if (bounds.Max[d] - bounds.Min[d] > bounds.Max[axis] - bounds.Min[axis]) axis = d;
            double sum = 0; int ne = 0;
            foreach (int eid in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(eid);
                sum += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); ne++;
            }
            double gap = GapEdgeLengths * sum / Math.Max(1, ne);
            int K = Math.Max(1, Slabs);
            // slab boundaries at the quantiles of the vertex coordinates along the axis (about equal work per slab)
            var coords = new List<double>(m.VertexCount);
            foreach (int v in m.VertexIndices()) coords.Add(m.GetVertex(v)[axis]);
            coords.Sort();
            // (a shifted round: the cuts halfway between those of the first, so its slabs cover the first round's gaps)
            if (shifted) K = K + 1;
            var cut = new double[K + 1];
            cut[0] = bounds.Min[axis]; cut[K] = bounds.Max[axis];
            for (int k = 1; k < K; ++k) {
                double f = shifted ? (k - 0.5) / (K - 1) : (double)k / K;
                cut[k] = coords[MathUtil.ToIntSaturating(f * (coords.Count - 1))];
            }
            // (the shrunk slabs must be disjoint: a vertex free in two regions would be put in twice, a crack. With the
            // gap lost in the rounding of the coordinates, or no gap, the caller runs serially)
            for (int k = 1; k < K; ++k)
                if (!(cut[k] - 0.5 * gap < cut[k] && cut[k] < cut[k] + 0.5 * gap)) {
                    resQuadrics = null; resNormals = null; resLengths = null;
                    return null;
                }
            var boxes = new AxisAlignedBox3d[K];
            for (int k = 0; k < K; ++k) {
                AxisAlignedBox3d b = bounds;
                double a0 = cut[k], a1 = cut[k + 1];
                // (the outer faces of the end slabs are the bounds: nothing lies beyond them)
                Vector3d mn = b.Min, mx = b.Max;
                mn[axis] = (k == 0) ? double.NegativeInfinity : a0 + 0.5 * gap;
                mx[axis] = (k == K - 1) ? double.PositiveInfinity : a1 - 0.5 * gap;
                for (int d = 0; d < 3; ++d) if (d != axis) { mn[d] = double.NegativeInfinity; mx[d] = double.PositiveInfinity; }
                if (clipBox.HasValue) {
                    AxisAlignedBox3d cb = clipBox.Value;
                    for (int d = 0; d < 3; ++d) {
                        mn[d] = Math.Max(mn[d], cb.Min[d]);
                        mx[d] = Math.Min(mx[d], cb.Max[d]);
                    }
                }
                // (set field by field: the constructor orders the corners, which turns a slab thinner than the gap, mn > mx on the axis
                // and so empty, into a box between the two cuts that overlaps its neighbours: a vertex free in two regions, a crack)
                boxes[k] = new AxisAlignedBox3d { Min = mn, Max = mx };
            }
            // owner of each triangle (-1: frozen)
            int NT = m.MaxTriangleID;
            int[] owner = new int[NT];
            var triBox = new AxisAlignedBox3d[NT];
            int[] ownedTriCount = new int[K];
            HashSet<int> flat = Reducer.FlatComponentTriangles(m, MinComponentVolumeRelative);
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                AxisAlignedBox3d tb = new AxisAlignedBox3d(a); tb.Contain(b); tb.Contain(c);
                triBox[t] = tb;
                owner[t] = -1;
                if ((extraFrozenTris == null || !extraFrozenTris.Contains(t)) && (flat == null || !flat.Contains(t))) {
                    for (int k = 0; k < K; ++k)
                        if (inside(ref boxes[k], ref a) && inside(ref boxes[k], ref b) && inside(ref boxes[k], ref c)) { owner[t] = k; break; }
                }
                if (owner[t] < 0) FrozenTriangles++; else { RegionTriangles++; ownedTriCount[owner[t]]++; }
            }

            // the regions, each in its own copy
            var results = new DMesh3[K];
            var subToGlobal = new int[K][];
            var subQuadrics = new QuadricError[K][];
            var subNormals = new Vector3d[K][];
            var subLengths = new double[K][];
            var subFrozenTris = new HashSet<int>[K];
            long[] collapses = new long[K];
            var slabStats = UseLocalizedReplay ? new Reducer.LocalizedReplayStats[K] : null;
            Action<int> region = (k) => {
                double slabLo = (k == 0) ? double.NegativeInfinity : cut[k];
                double slabHi = (k == K - 1) ? double.PositiveInfinity : cut[k + 1];
                Action<Reducer> cfg = configureForSlab != null ? configureForSlab(axis, slabLo, slabHi) : configure;
                run_region(k, m, q, rn, rl, origin, scale, maxError, boxes[k], owner, triBox, cfg,
                    results, subToGlobal, subQuadrics, subNormals, subLengths, subFrozenTris, collapses,
                    UseLocalizedReplay, CancelF, slabStats);
            };
            if (MaxThreads == 1) {
                for (int k = 0; k < K; ++k) region(k);
            } else {
                var opt = new ParallelOptions();
                if (MaxThreads > 0) opt.MaxDegreeOfParallelism = MaxThreads;
                Parallel.For(0, K, opt, region);
            }
            foreach (long c in collapses) RegionCollapses += c;
            if (slabStats != null) {
                for (int k = 0; k < K; ++k) {
                    accumulate_replay_stats(LastReplayStats, slabStats[k]);
                    if (slabStats[k] != null) SlabReplayRounds += slabStats[k].Rounds;
                }
            }

            int frozenVertCount;
            int[] stitchVertStart;
            DMesh3 stitched = stitch_round(m, q, rn, rl, owner, boxes, results, subToGlobal, subQuadrics, subNormals, subLengths, subFrozenTris,
                out resQuadrics, out resNormals, out resLengths, out frozenVertCount, out stitchVertStart,
                extraFrozenTris, carryS2G, nextFrozenTris, nextS2G);

            if (CaptureRound0) {
                snapshot = new Round0Snapshot {
                    Input = m, InputQ = q, InputN = rn, InputL = rl,
                    Origin = origin, Scale = scale, MaxError = maxError,
                    Axis = axis, Gap = gap, Cut = cut, Boxes = boxes,
                    Owner = owner, TriBox = triBox,
                    Results = results, SubToGlobal = subToGlobal, SubQuadrics = subQuadrics,
                    SubNormals = subNormals, SubLengths = subLengths, SubFrozenTris = subFrozenTris,
                    FrozenVertCount = frozenVertCount, StitchVertStart = stitchVertStart,
                    OwnedTriCount = ownedTriCount,
                    InputMaxVertexID = m.MaxVertexID
                };
            }

            return stitched;
        }

        /// <summary>
        /// reduces m to the quadric error maxError (as Reducer.ReduceToMaxQuadricError); returns the reduced mesh (compact)
        /// </summary>
        public DMesh3 Reduce(DMesh3 m, double maxError)
        {
            DMesh3 reduced = reduce_once(m, maxError);
            if (UseLocalizedReplay == false || CancelF() || parts_moved(m, reduced, Configure) == false)
                return reduced;
            // (issue 3698: with the replay the slabs are only tested for crossings at their end. A small part that the surface jumped over, or crossed and
            // left again, is then on its other side: once more with every collapse checked)
            UseLocalizedReplay = false;
            try {
                PartRedos++;
                return reduce_once(m, maxError);
            } finally {
                UseLocalizedReplay = true;
            }
        }

        /// <summary> (tests) reductions done again (Reduce) or given up (RetrySlabs) because the localized replay left a part on another side of the surface </summary>
        internal int PartRedos;

        bool parts_moved(DMesh3 before, DMesh3 after, Action<Reducer> config)
        {
            return config_prevents_si(config) && ShellNesting.Of(after).SameCountsAs(ShellNesting.Of(before)) == false;
        }

        DMesh3 reduce_once(DMesh3 m, double maxError)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            m = new DMesh3(m, true);
            // Reducer.MaxDeviation from the mesh given, for every region and the last pass: by default each Reducer would
            // measure from the mesh it starts on (the region of a later round, the last pass's mesh: already reduced), and
            // the deviations of the rounds would add up (issue #747). One tree, built on first use, only read
            // (a copy only if Configure sets a MaxDeviation: probed on an empty Reducer. A Configure that sets MaxDeviation for some
            // Reducers only gets no shared reference: each of those measures from its own start mesh, as before)
            var probe = new Reducer(DMesh3.WithoutNormals());
            Configure?.Invoke(probe);
            DMesh3 reference = (probe.MaxDeviation > 0 && probe.HasDeviationReference == false) ? new DMesh3(m) : null;
            var referenceTree = new Lazy<DMeshAABBTree3>(() => new DMeshAABBTree3(reference, true), System.Threading.LazyThreadSafetyMode.ExecutionAndPublication);
            // (the flat regions of the reference too, for the Reducers with the same MaxDeviation)
            double flatEps = probe.MaxDeviation;
            var flatRegions = new Lazy<FlatRegions>(() => FlatRegions.For(reference, flatEps), System.Threading.LazyThreadSafetyMode.ExecutionAndPublication);
            configure = (r) => {
                Configure?.Invoke(r);
                if (reference != null && r.MaxDeviation > 0 && r.HasDeviationReference == false)
                    r.SetDeviationReference(referenceTree.Value, r.MaxDeviation == flatEps ? flatRegions : null);
            };
            Vector3d origin;
            double scale;
            QuadricError[] q = SeededReducer.Compute(m, Configure, out origin, out scale);

            RegionTriangles = FrozenTriangles = 0; RegionCollapses = 0; SerialFallbacks = 0;
            Round0 = null;
            Round1 = null;
            LastReplayStats = UseLocalizedReplay ? new Reducer.LocalizedReplayStats() : null;
            SlabReplayRounds = 0;
            SetupMs = sw.ElapsedMilliseconds; sw.Restart();
            DMesh3 res = m;
            QuadricError[] resQ = q;
            Vector3d[] rn; double[] rl;
            Reducer.ComputeReferenceNormals(m, out rn, out rl);
            // (an empty mesh has no partition)
            for (int r = 0; r < Rounds && m.TriangleCount > 0; ++r) {
                QuadricError[] nq; Vector3d[] nn; double[] nl;
                Round0Snapshot snap;
                DMesh3 next = round(res, resQ, rn, rl, origin, scale, maxError, r % 2 == 1, out nq, out nn, out nl, out snap);
                if (next == null) {
                    // (the slabs cannot be kept apart: one serial run on the input)
                    SerialFallbacks++;
                    Round0 = null;
                    Round1 = null;
                    res = m; resQ = q;
                    Reducer.ComputeReferenceNormals(m, out rn, out rl);
                    break;
                }
                if (r == 0 && snap != null) Round0 = snap;
                else if (r == 1 && snap != null) {
                    // Round1 reuse only needs boxes/cuts/results/owned counts and InputMaxVertexID; drop the Round-0
                    // stitched mesh and its per-vertex/triangle arrays before last pass and pass-1 certify (#2356 O1).
                    snap.Input = null; snap.InputQ = null; snap.InputN = null; snap.InputL = null;
                    snap.Owner = null; snap.TriBox = null; snap.StitchVertStart = null;
                    Round1 = snap;
                }
                res = next; resQ = nq; rn = nn; rl = nl;
                if (CancelF()) { Round0 = null; Round1 = null; return new DMesh3(res, true); }
            }
            RegionMs = sw.ElapsedMilliseconds; sw.Restart();
            StitchMs = sw.ElapsedMilliseconds; sw.Restart();
            // the last pass, serial, on the whole mesh, with the carried quadrics
            if (UseLocalizedReplay && probe.PreventSelfIntersections) {
                var lastSt = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    res, maxError, configure, MeshRepairMetrics.SelfIntersectionPairs,
                    baselineSelfIntersections: 0, marginRings: 3, maxReplayRounds: 2, cancelF: CancelF,
                    createReducer: (dm) => new SeededReducer(dm, resQ, origin, scale) { SeedReferenceNormals = rn, SeedReferenceLengths = rl });
                accumulate_replay_stats(LastReplayStats, lastSt);
                var lastR = lastSt.FinalReducer as SeededReducer;
                LastCollapses = lastR != null ? lastR.Collapses : 0;
            } else {
                var last = new SeededReducer(res, resQ, origin, scale) { SeedReferenceNormals = rn, SeedReferenceLengths = rl };
                configure(last);
                last.ReduceToMaxQuadricError(maxError);
                LastCollapses = last.Collapses;
            }
            LastMs = sw.ElapsedMilliseconds;
            return new DMesh3(res, true);
        }

        // Parallel sub-partitioned reduction of one bad Round-0 slab k: keeps slab k's outer frozen seam triangles
        // frozen and confines every collapse to snap.Boxes[k], running sub-slabs across threads so a single bad slab
        // still utilizes all cores and restricts retryConfigure to sub-slabs overlapping badBox (+ pad).
        // Falls back to single-threaded run_region if the slab is small or its sub-slabs cannot be kept apart.
        void run_region_parallel(int k, Round0Snapshot snap, AxisAlignedBox3d badBox, double pad,
            Action<Reducer> retryConfigure, Action<Reducer> cleanConfigure, bool pinCleanInLastPass,
            DMesh3[] results, int[][] subToGlobal, QuadricError[][] subQuadrics, Vector3d[][] subNormals, double[][] subLengths,
            HashSet<int>[] subFrozenTris, long[] collapses)
        {
            DMesh3 m = snap.Input;
            int NT = m.MaxTriangleID;
            AxisAlignedBox3d outerBox = snap.Boxes[k];
            var sub = DMesh3.WithoutNormals();
            var g2s = new Dictionary<int, int>();
            var s2gList = new List<int>();
            var outerFrozen = new HashSet<int>();
            Func<int, int> vid = (gv) => {
                int sv;
                if (g2s.TryGetValue(gv, out sv)) return sv;
                sv = sub.AppendVertex(m.GetVertex(gv));
                g2s[gv] = sv; s2gList.Add(gv);
                return sv;
            };
            for (int t = 0; t < NT; ++t) {
                if (!m.IsTriangle(t)) continue;
                bool own = snap.Owner[t] == k;
                if (!own && !(snap.Owner[t] < 0 && overlaps(ref snap.TriBox[t], ref outerBox))) continue;
                Index3i tv = m.GetTriangle(t);
                int st = sub.AppendTriangle(vid(tv.a), vid(tv.b), vid(tv.c));
                if (st < 0) throw new InvalidOperationException("PartitionedReduction: region triangle refused");
                if (!own) outerFrozen.Add(st);
            }
            if (sub.TriangleCount < 2000 || Slabs < 2) {
                run_region(k, snap.Input, snap.InputQ, snap.InputN, snap.InputL, snap.Origin, snap.Scale, snap.MaxError,
                    outerBox, snap.Owner, snap.TriBox, retryConfigure,
                    results, subToGlobal, subQuadrics, subNormals, subLengths, subFrozenTris, collapses,
                    UseLocalizedReplay, CancelF);
                return;
            }
            var sq = new QuadricError[sub.MaxVertexID];
            var sn = new Vector3d[sub.MaxVertexID];
            var sl = new double[sub.MaxVertexID];
            int[] curS2G = s2gList.ToArray();
            for (int sv = 0; sv < curS2G.Length; ++sv) {
                sq[sv] = snap.InputQ[curS2G[sv]]; sn[sv] = snap.InputN[curS2G[sv]]; sl[sv] = snap.InputL[curS2G[sv]];
            }

            bool hasBadBox = badBox.Min.x <= badBox.Max.x;
            Func<int, double, double, Action<Reducer>> subCfg = (subAxis, sLo, sHi) => {
                if (!hasBadBox) return retryConfigure;
                double bLo = badBox.Min[subAxis] - pad;
                double bHi = badBox.Max[subAxis] + pad;
                return (sHi >= bLo && sLo <= bHi) ? retryConfigure : cleanConfigure;
            };

            DMesh3 cur = sub;
            HashSet<int> curFrozen = outerFrozen;
            bool savedCapture = CaptureRound0;
            CaptureRound0 = false;
            bool subOk = true;
            try {
                for (int r = 0; r < 2; ++r) {
                    QuadricError[] nq; Vector3d[] nn; double[] nl;
                    Round0Snapshot ignored;
                    var nextFrozen = new HashSet<int>();
                    var nextS2GList = new List<int>();
                    DMesh3 next = round(cur, sq, sn, sl, snap.Origin, snap.Scale, snap.MaxError, r % 2 == 1,
                        out nq, out nn, out nl, out ignored, subCfg, outerBox, curFrozen, curS2G, nextFrozen, nextS2GList);
                    if (next == null) { subOk = false; break; }
                    cur = next; sq = nq; sn = nn; sl = nl;
                    curFrozen = nextFrozen;
                    curS2G = nextS2GList.ToArray();
                    if (CancelF()) return;
                }
            } finally {
                CaptureRound0 = savedCapture;
            }
            if (!subOk) {
                run_region(k, snap.Input, snap.InputQ, snap.InputN, snap.InputL, snap.Origin, snap.Scale, snap.MaxError,
                    outerBox, snap.Owner, snap.TriBox, retryConfigure,
                    results, subToGlobal, subQuadrics, subNormals, subLengths, subFrozenTris, collapses,
                    UseLocalizedReplay, CancelF);
                return;
            }

            // Serial last pass inside slab k, keeping outerFrozen pinned/constrained and staying inside outerBox
            var cons = new MeshConstraints();
            foreach (int st in curFrozen) {
                Index3i tv = cur.GetTriangle(st), te = cur.GetTriEdges(st);
                for (int j = 0; j < 3; ++j) {
                    cons.SetOrUpdateVertexConstraint(tv[j], VertexConstraint.Pinned);
                    cons.SetOrUpdateEdgeConstraint(te[j], EdgeConstraint.FullyConstrained);
                }
            }
            if (pinCleanInLastPass && hasBadBox) {
                AxisAlignedBox3d paddedBad = new AxisAlignedBox3d(
                    badBox.Min - new Vector3d(pad, pad, pad),
                    badBox.Max + new Vector3d(pad, pad, pad));
                foreach (int v in cur.VertexIndices()) {
                    Vector3d p = cur.GetVertex(v);
                    if (!inside(ref paddedBad, ref p))
                        cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
                }
                foreach (int eid in cur.EdgeIndices()) {
                    Index2i ev = cur.GetEdgeV(eid);
                    if (cons.GetVertexConstraint(ev.a).Fixed && cons.GetVertexConstraint(ev.b).Fixed)
                        cons.SetOrUpdateEdgeConstraint(eid, EdgeConstraint.FullyConstrained);
                }
            }
            SeededReducer last;
            if (UseLocalizedReplay && config_prevents_si(retryConfigure)) {
                var lastSt = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    cur, snap.MaxError,
                    (red) => {
                        retryConfigure?.Invoke(red);
                        red.PreserveBoundaryShape = false;
                        red.SetExternalConstraints(cons);
                    },
                    MeshRepairMetrics.SelfIntersectionPairs,
                    baselineSelfIntersections: -1, marginRings: 3, maxReplayRounds: 2, cancelF: CancelF,
                    createReducer: (dm) => new SeededReducer(dm, sq, snap.Origin, snap.Scale) {
                        Box = outerBox, LimitToBox = true, SeedReferenceNormals = sn, SeedReferenceLengths = sl
                    });
                last = lastSt.FinalReducer as SeededReducer;
            } else {
                last = new SeededReducer(cur, sq, snap.Origin, snap.Scale) {
                    Box = outerBox, LimitToBox = true, SeedReferenceNormals = sn, SeedReferenceLengths = sl
                };
                retryConfigure?.Invoke(last);
                last.PreserveBoundaryShape = false;
                last.SetExternalConstraints(cons);
                last.ReduceToMaxQuadricError(snap.MaxError);
            }

            results[k] = cur;
            subToGlobal[k] = curS2G;
            subQuadrics[k] = last != null ? last.VertexQuadrics : sq;
            subNormals[k] = last != null ? last.ReferenceNormals : sn;
            subLengths[k] = last != null ? last.ReferenceLengths : sl;
            subFrozenTris[k] = curFrozen;
            collapses[k] = last != null ? last.Collapses : 0;
        }

        /// <summary>
        /// Localized retry (#2226 B2): re-reduces only the Round-0 slabs marked in badSlabs (sub-partitioning each bad
        /// slab in parallel across cores when few slabs failed), reuses Pass-1 Round-1 shifted submeshes strictly
        /// outside the dirty region when snap1 is available, and localizes the serial last pass to the padded bad
        /// region. Returns null if a shifted round cannot keep slabs apart, or if the localized replay left a part on another side of the surface
        /// (caller falls back to full-mesh Reduce).
        /// Deterministic: independent of MaxThreads (MaxThreads == 1 equals parallel bit for bit).
        /// </summary>
        internal DMesh3 RetrySlabs(Round0Snapshot snap, Round0Snapshot snap1, bool[] badSlabs, AxisAlignedBox3d badBox,
            double pad, Action<Reducer> retryConfigure, Action<Reducer> cleanConfigure, bool pinCleanInLastPass = false)
        {
            DMesh3 reduced = retry_slabs_once(snap, snap1, badSlabs, badBox, pad, retryConfigure, cleanConfigure, pinCleanInLastPass);
            if (reduced == null || UseLocalizedReplay == false || parts_moved(snap.Input, reduced, retryConfigure) == false)
                return reduced;
            PartRedos++;
            return null;
        }

        DMesh3 retry_slabs_once(Round0Snapshot snap, Round0Snapshot snap1, bool[] badSlabs, AxisAlignedBox3d badBox,
            double pad, Action<Reducer> retryConfigure, Action<Reducer> cleanConfigure, bool pinCleanInLastPass)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            if (!(pad >= 0)) pad = 0;
            ReusedRound1 = false;
            LocalizedLast = false;
            DirtyRound1Slabs = 0;
            int K = snap.Boxes.Length;
            var results = (DMesh3[])snap.Results.Clone();
            var subToGlobal = (int[][])snap.SubToGlobal.Clone();
            var subQuadrics = (QuadricError[][])snap.SubQuadrics.Clone();
            var subNormals = (Vector3d[][])snap.SubNormals.Clone();
            var subLengths = (double[][])snap.SubLengths.Clone();
            var subFrozenTris = (HashSet<int>[])snap.SubFrozenTris.Clone();
            long[] collapses = new long[K];

            var toRun = new List<int>(K);
            for (int k = 0; k < K; ++k)
                if (badSlabs[k]) toRun.Add(k);

            RegionTriangles = FrozenTriangles = 0; RegionCollapses = 0; SerialFallbacks = 0;
            SetupMs = sw.ElapsedMilliseconds; sw.Restart();

            if (toRun.Count < K && toRun.Count <= Math.Max(2, K / 2)) {
                // Few bad slabs: sub-partition each bad slab across cores so 1-2 bad slabs still saturate the CPU
                // and localize retryConfigure inside the bad slab to badBox + pad.
                for (int i = 0; i < toRun.Count; ++i) {
                    run_region_parallel(toRun[i], snap, badBox, pad, retryConfigure, cleanConfigure, pinCleanInLastPass,
                        results, subToGlobal, subQuadrics, subNormals, subLengths, subFrozenTris, collapses);
                    if (CancelF()) return null;
                }
            } else {
                Action<int> runOne = (idx) => {
                    int k = toRun[idx];
                    run_region(k, snap.Input, snap.InputQ, snap.InputN, snap.InputL, snap.Origin, snap.Scale, snap.MaxError,
                        snap.Boxes[k], snap.Owner, snap.TriBox, retryConfigure,
                        results, subToGlobal, subQuadrics, subNormals, subLengths, subFrozenTris, collapses,
                        UseLocalizedReplay, CancelF);
                };
                if (MaxThreads == 1 || toRun.Count <= 1) {
                    for (int i = 0; i < toRun.Count; ++i) runOne(i);
                } else {
                    var opt = new ParallelOptions();
                    if (MaxThreads > 0) opt.MaxDegreeOfParallelism = MaxThreads;
                    Parallel.For(0, toRun.Count, opt, runOne);
                }
            }
            foreach (long c in collapses) RegionCollapses += c;
            if (CancelF()) return null;

            QuadricError[] resQ; Vector3d[] rn; double[] rl;
            int newFrozenVertCount; int[] newStitchVertStart;
            DMesh3 res = stitch_round(snap.Input, snap.InputQ, snap.InputN, snap.InputL, snap.Owner, snap.Boxes,
                results, subToGlobal, subQuadrics, subNormals, subLengths, subFrozenTris, out resQ, out rn, out rl,
                out newFrozenVertCount, out newStitchVertStart);

            // helper: does [slabLo, slabHi] along snap.Axis overlap any padded bad slab?
            Func<double, double, bool> overlapsBad = (slabLo, slabHi) => {
                for (int k = 0; k < K; ++k) {
                    if (!badSlabs[k]) continue;
                    double bLo = (k == 0) ? double.NegativeInfinity : snap.Cut[k] - pad;
                    double bHi = (k == K - 1) ? double.PositiveInfinity : snap.Cut[k + 1] + pad;
                    if (slabHi >= bLo && slabLo <= bHi) return true;
                }
                return false;
            };

            // Round 1 (shifted): when Pass-1's Round-1 snapshot is available along the same axis, reuse clean shifted
            // submeshes verbatim (remapping their vertex IDs via exact stitch offsets) and only re-run shifted slabs
            // that overlap the dirty Round-0 slabs (+ pad).
            bool reusedRound1 = false;
            if (Rounds == 2 && snap1 != null && snap1.Axis == snap.Axis && newFrozenVertCount == snap.FrozenVertCount
                && res.TriangleCount > 0) {
                int oldNV = snap1.InputMaxVertexID;
                int[] oldToNew = new int[oldNV];
                for (int i = 0; i < oldNV; ++i) oldToNew[i] = -1;
                for (int v = 0; v < snap.FrozenVertCount && v < oldNV; ++v) oldToNew[v] = v;
                for (int k = 0; k < K; ++k) {
                    if (badSlabs[k]) continue;
                    int oldStart = snap.StitchVertStart[k];
                    int oldEnd = (k + 1 < K) ? snap.StitchVertStart[k + 1] : oldNV;
                    int newStart = newStitchVertStart[k];
                    int newEnd = (k + 1 < K) ? newStitchVertStart[k + 1] : res.MaxVertexID;
                    if (oldEnd - oldStart != newEnd - newStart) { oldToNew = null; break; }
                    for (int i = 0; i < oldEnd - oldStart; ++i)
                        oldToNew[oldStart + i] = newStart + i;
                }
                if (oldToNew != null) {
                    // Exact dirty axis intervals of every bad Round-0 slab (both old Pass-1 and new retried vertices + pad)
                    double[] dirtyLo = new double[K], dirtyHi = new double[K];
                    for (int k = 0; k < K; ++k) {
                        if (!badSlabs[k]) continue;
                        double lo = (k == 0) ? double.NegativeInfinity : snap.Cut[k] - pad;
                        double hi = (k == K - 1) ? double.PositiveInfinity : snap.Cut[k + 1] + pad;
                        foreach (DMesh3 rm in new[] { snap.Results[k], results[k] }) {
                            foreach (int v in rm.VertexIndices()) {
                                double c = rm.GetVertex(v)[snap.Axis];
                                if (c < lo) lo = c;
                                if (c > hi) hi = c;
                            }
                        }
                        dirtyLo[k] = lo; dirtyHi[k] = hi;
                    }
                    int K1 = snap1.Boxes.Length;
                    int NT1 = res.MaxTriangleID;
                    int[] owner1 = new int[NT1];
                    var triBox1 = new AxisAlignedBox3d[NT1];
                    HashSet<int> flat1 = Reducer.FlatComponentTriangles(res, MinComponentVolumeRelative);
                    int[] ownedCount1 = new int[K1];
                    foreach (int t in res.TriangleIndices()) {
                        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                        res.GetTriVertices(t, ref a, ref b, ref c);
                        AxisAlignedBox3d tb = new AxisAlignedBox3d(a); tb.Contain(b); tb.Contain(c);
                        triBox1[t] = tb;
                        owner1[t] = -1;
                        if (flat1 != null && flat1.Contains(t)) continue;
                        for (int j = 0; j < K1; ++j)
                            if (inside(ref snap1.Boxes[j], ref a) && inside(ref snap1.Boxes[j], ref b) && inside(ref snap1.Boxes[j], ref c)) {
                                owner1[t] = j; break;
                            }
                        if (owner1[t] >= 0) ownedCount1[owner1[t]]++;
                    }
                    var results1 = new DMesh3[K1];
                    var subToGlobal1 = new int[K1][];
                    var subQuadrics1 = new QuadricError[K1][];
                    var subNormals1 = new Vector3d[K1][];
                    var subLengths1 = new double[K1][];
                    var subFrozenTris1 = new HashSet<int>[K1];
                    long[] collapses1 = new long[K1];
                    var dirtySlabs1 = new List<int>(K1);
                    for (int j = 0; j < K1; ++j) {
                        double sLo = (j == 0) ? double.NegativeInfinity : snap1.Cut[j];
                        double sHi = (j == K1 - 1) ? double.PositiveInfinity : snap1.Cut[j + 1];
                        bool dirty = ownedCount1[j] != snap1.OwnedTriCount[j];
                        if (!dirty) {
                            for (int k = 0; k < K; ++k) {
                                if (badSlabs[k] && sHi >= dirtyLo[k] && sLo <= dirtyHi[k]) { dirty = true; break; }
                            }
                        }
                        if (!dirty) {
                            int[] oldS2G = snap1.SubToGlobal[j];
                            int[] remapped = new int[oldS2G.Length];
                            for (int sv = 0; sv < oldS2G.Length; ++sv) {
                                int og = oldS2G[sv];
                                if (og < 0 || og >= oldNV || oldToNew[og] < 0) { dirty = true; break; }
                                remapped[sv] = oldToNew[og];
                            }
                            if (!dirty) {
                                results1[j] = snap1.Results[j];
                                subToGlobal1[j] = remapped;
                                subQuadrics1[j] = snap1.SubQuadrics[j];
                                subNormals1[j] = snap1.SubNormals[j];
                                subLengths1[j] = snap1.SubLengths[j];
                                subFrozenTris1[j] = snap1.SubFrozenTris[j];
                            }
                        }
                        if (dirty) dirtySlabs1.Add(j);
                    }
                    Action<int> runDirty1 = (idx) => {
                        int j = dirtySlabs1[idx];
                        run_region(j, res, resQ, rn, rl, snap.Origin, snap.Scale, snap.MaxError,
                            snap1.Boxes[j], owner1, triBox1, retryConfigure,
                            results1, subToGlobal1, subQuadrics1, subNormals1, subLengths1, subFrozenTris1, collapses1,
                            UseLocalizedReplay, CancelF);
                    };
                    if (MaxThreads == 1 || dirtySlabs1.Count <= 1) {
                        for (int i = 0; i < dirtySlabs1.Count; ++i) runDirty1(i);
                    } else {
                        var opt = new ParallelOptions();
                        if (MaxThreads > 0) opt.MaxDegreeOfParallelism = MaxThreads;
                        Parallel.For(0, dirtySlabs1.Count, opt, runDirty1);
                    }
                    foreach (long c in collapses1) RegionCollapses += c;
                    if (CancelF()) return null;
                    res = stitch_round(res, resQ, rn, rl, owner1, snap1.Boxes,
                        results1, subToGlobal1, subQuadrics1, subNormals1, subLengths1, subFrozenTris1,
                        out resQ, out rn, out rl, out _, out _);
                    reusedRound1 = true;
                    ReusedRound1 = true;
                    DirtyRound1Slabs = dirtySlabs1.Count;
                }
            }

            if (!reusedRound1) {
                bool savedCapture = CaptureRound0;
                CaptureRound0 = false;
                try {
                    for (int r = 1; r < Rounds && res.TriangleCount > 0; ++r) {
                        QuadricError[] nq; Vector3d[] nn; double[] nl;
                        Round0Snapshot ignored;
                        DMesh3 next = round(res, resQ, rn, rl, snap.Origin, snap.Scale, snap.MaxError, r % 2 == 1,
                            out nq, out nn, out nl, out ignored,
                            (axis1, sLo, sHi) => (axis1 == snap.Axis && !overlapsBad(sLo, sHi)) ? cleanConfigure : retryConfigure);
                        if (next == null) {
                            SerialFallbacks++;
                            return null;
                        }
                        res = next; resQ = nq; rn = nn; rl = nl;
                        if (CancelF()) return null;
                    }
                } finally {
                    CaptureRound0 = savedCapture;
                }
            }
            RegionMs = sw.ElapsedMilliseconds; sw.Restart();
            StitchMs = sw.ElapsedMilliseconds; sw.Restart();

            // Last pass (N1 option a): keep clean slabs at full-mesh last-pass quality so flat/low-curvature clean
            // regions do not retain unreduced Round-1 frozen seam strips.
            // - For pinCleanInLastPass == true (retry2 / MaxDeviation, 10-30x slower per collapse): run MaxDeviation
            //   only inside disjoint padded bad intervals, then run one fast cleanConfigure pass with the bad
            //   intervals pinned so clean Round-1 seams still collapse at plain pass-1 speed.
            // - For pinCleanInLastPass == false (retrySampled): run the full-mesh last pass directly with retryConfigure.
            if (pinCleanInLastPass) {
                var merged = new List<(double lo, double hi)>();
                for (int k = 0; k < K; ++k) {
                    if (!badSlabs[k]) continue;
                    double lo = (k == 0) ? double.NegativeInfinity : snap.Cut[k] - pad;
                    double hi = (k == K - 1) ? double.PositiveInfinity : snap.Cut[k + 1] + pad;
                    if (merged.Count > 0 && !(merged[merged.Count - 1].hi + snap.Gap < lo)) {
                        var prev = merged[merged.Count - 1];
                        merged[merged.Count - 1] = (prev.lo, Math.Max(prev.hi, hi));
                    } else {
                        merged.Add((lo, hi));
                    }
                }
                bool fullSpan = merged.Count == 0 || (merged.Count == 1 && double.IsNegativeInfinity(merged[0].lo) && double.IsPositiveInfinity(merged[0].hi));
                if (!fullSpan && res.TriangleCount > 0) {
                    int M = merged.Count;
                    var lastBoxes = new AxisAlignedBox3d[M];
                    for (int i = 0; i < M; ++i) {
                        Vector3d mn = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
                        Vector3d mx = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
                        mn[snap.Axis] = merged[i].lo;
                        mx[snap.Axis] = merged[i].hi;
                        lastBoxes[i] = new AxisAlignedBox3d { Min = mn, Max = mx };
                    }
                    int NTL = res.MaxTriangleID;
                    int[] ownerL = new int[NTL];
                    var triBoxL = new AxisAlignedBox3d[NTL];
                    HashSet<int> flatL = Reducer.FlatComponentTriangles(res, MinComponentVolumeRelative);
                    foreach (int t in res.TriangleIndices()) {
                        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                        res.GetTriVertices(t, ref a, ref b, ref c);
                        AxisAlignedBox3d tb = new AxisAlignedBox3d(a); tb.Contain(b); tb.Contain(c);
                        triBoxL[t] = tb;
                        ownerL[t] = -1;
                        if (flatL != null && flatL.Contains(t)) continue;
                        for (int i = 0; i < M; ++i)
                            if (inside(ref lastBoxes[i], ref a) && inside(ref lastBoxes[i], ref b) && inside(ref lastBoxes[i], ref c)) {
                                ownerL[t] = i; break;
                            }
                    }
                    var resultsL = new DMesh3[M];
                    var s2gL = new int[M][];
                    var qL = new QuadricError[M][];
                    var nL = new Vector3d[M][];
                    var lL = new double[M][];
                    var fL = new HashSet<int>[M];
                    long[] cL = new long[M];
                    for (int i = 0; i < M; ++i) {
                        run_region(i, res, resQ, rn, rl, snap.Origin, snap.Scale, snap.MaxError,
                            lastBoxes[i], ownerL, triBoxL, retryConfigure,
                            resultsL, s2gL, qL, nL, lL, fL, cL,
                            UseLocalizedReplay, CancelF);
                        if (CancelF()) return null;
                    }
                    LastCollapses = 0;
                    foreach (long c in cL) LastCollapses += c;
                    res = stitch_round(res, resQ, rn, rl, ownerL, lastBoxes,
                        resultsL, s2gL, qL, nL, lL, fL, out resQ, out rn, out rl, out _, out _);
                    // Clean slabs' Round-1 seam strips: reduce with fast cleanConfigure while pinning vertices inside
                    // any failing slab [Cut[k], Cut[k+1]] or padded badBox, keeping the MaxDeviation-certified region
                    // protected while letting the seam strip around lastBoxes' outer boundary collapse cleanly.
                    var cons = new MeshConstraints();
                    bool hasBadBoxLast = badBox.Min.x <= badBox.Max.x;
                    AxisAlignedBox3d paddedBadLast = hasBadBoxLast
                        ? new AxisAlignedBox3d(badBox.Min - new Vector3d(pad, pad, pad), badBox.Max + new Vector3d(pad, pad, pad))
                        : AxisAlignedBox3d.Empty;
                    foreach (int vid in res.VertexIndices()) {
                        Vector3d p = res.GetVertex(vid);
                        bool pin = hasBadBoxLast && inside(ref paddedBadLast, ref p);
                        if (!pin) {
                            double coord = p[snap.Axis];
                            for (int k = 0; k < K; ++k) {
                                if (!badSlabs[k]) continue;
                                double kLo = (k == 0) ? double.NegativeInfinity : snap.Cut[k];
                                double kHi = (k == K - 1) ? double.PositiveInfinity : snap.Cut[k + 1];
                                if (coord >= kLo && coord <= kHi) { pin = true; break; }
                            }
                        }
                        if (pin)
                            cons.SetOrUpdateVertexConstraint(vid, VertexConstraint.Pinned);
                    }
                    foreach (int eid in res.EdgeIndices()) {
                        Index2i ev = res.GetEdgeV(eid);
                        if (cons.GetVertexConstraint(ev.a).Fixed && cons.GetVertexConstraint(ev.b).Fixed)
                            cons.SetOrUpdateEdgeConstraint(eid, EdgeConstraint.FullyConstrained);
                    }
                    if (UseLocalizedReplay && config_prevents_si(cleanConfigure)) {
                        var clSt = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                            res, snap.MaxError,
                            (red) => { cleanConfigure?.Invoke(red); red.SetExternalConstraints(cons); },
                            MeshRepairMetrics.SelfIntersectionPairs,
                            baselineSelfIntersections: 0, marginRings: 3, maxReplayRounds: 2, cancelF: CancelF,
                            createReducer: (dm) => new SeededReducer(dm, resQ, snap.Origin, snap.Scale) { SeedReferenceNormals = rn, SeedReferenceLengths = rl });
                        var clR = clSt.FinalReducer as SeededReducer;
                        LastCollapses += clR != null ? clR.Collapses : 0;
                    } else {
                        var cleanLast = new SeededReducer(res, resQ, snap.Origin, snap.Scale) { SeedReferenceNormals = rn, SeedReferenceLengths = rl };
                        cleanConfigure?.Invoke(cleanLast);
                        cleanLast.SetExternalConstraints(cons);
                        cleanLast.ReduceToMaxQuadricError(snap.MaxError);
                        LastCollapses += cleanLast.Collapses;
                    }
                    LocalizedLast = true;
                    LastMs = sw.ElapsedMilliseconds;
                    if (CancelF()) return null;
                    return new DMesh3(res, true);
                }
            }

            if (UseLocalizedReplay && config_prevents_si(retryConfigure)) {
                var lastSt = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    res, snap.MaxError, retryConfigure, MeshRepairMetrics.SelfIntersectionPairs,
                    baselineSelfIntersections: 0, marginRings: 3, maxReplayRounds: 2, cancelF: CancelF,
                    createReducer: (dm) => new SeededReducer(dm, resQ, snap.Origin, snap.Scale) { SeedReferenceNormals = rn, SeedReferenceLengths = rl });
                var lastR = lastSt.FinalReducer as SeededReducer;
                LastCollapses = lastR != null ? lastR.Collapses : 0;
            } else {
                var last = new SeededReducer(res, resQ, snap.Origin, snap.Scale) { SeedReferenceNormals = rn, SeedReferenceLengths = rl };
                retryConfigure?.Invoke(last);
                last.ReduceToMaxQuadricError(snap.MaxError);
                LastCollapses = last.Collapses;
            }
            LastMs = sw.ElapsedMilliseconds;
            if (CancelF()) return null;
            return new DMesh3(res, true);
        }
    }
}
