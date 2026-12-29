// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Exact arrangement: finding the candidate triangle pairs and the shared planes
namespace g3
{
    internal partial class ExactMeshArrangement
    {
        [MethodImpl(JitHints.Optimize)]
        void find_intersections(PhaseClock clock)
        {
            checkPrefilter = CheckPrefilterOnThisThread;
            UsedLinearCoplanarPairs = false;
            UsedPrecomputedSelfPairs = 0;
            SelfJoinHubs = 0; SelfJoinBoxPairs = 0;
            SelfJoinStarsAllPairs = 0;
            ProxySelfJoinHubMeshes = 0;
            ProxyNeededHits = 0; ProxyLeavesPutOff = 0;
            activeCoplanar = null;
            reset_stage5_diagnostics();
            // boxes of the exact input coordinates
            var boxes = new List<AxisAlignedBox3d>[Meshes.Count];
            var trees = Trees = new TriangleBoxTree[Meshes.Count];
            gParallel.ForRange(Meshes.Count, (mi) => {
                boxes[mi] = new List<AxisAlignedBox3d>(MeshTriangles[mi].Count);
                foreach (int ti in MeshTriangles[mi])
                    boxes[mi].Add(triangle_box(Triangles[ti]));
                trees[mi] = new TriangleBoxTree(boxes[mi]);
            });
            clock.Lap("intersections.trees");
            cull(boxes, trees);
            for (int ti = coverFirst; ti >= 0 && ti < Triangles.Count; ++ti)
                Culled[ti] = true;      // (not in CulledCount: no input triangle)
            if (has_covers)
                cull_covered();
            clock.Lap("intersections.cull");
            ulong[] crossMask = (TrackCrossMeshTouch && Meshes.Count <= 64) ? new ulong[Triangles.Count] : null;
            crossMeshMask = crossMask;
            var pairs = new List<long>();
            cornerContactPairs = 0;
            int self = 0;
            bool[] extraNeeded = null;
            List<Index2i> extraPoints = null;
            List<Index2i> extraCrossTouches = null;
            List<Index2i> extraPointTouches = null;
            int extraIntersecting = 0;
            LinearCoplanarState linearState = null;
            List<AxisAlignedBox3d> meshBoxes = null;
            TriangleBoxTree meshTree = null;
            bool skipLinearForPrecomputed = false;
            if (PrecomputedSelfPairs != null) {
                int nonEmpty = 0, covered = 0;
                for (int mi = 0; mi < Meshes.Count; ++mi) {
                    if (boxes[mi].Count == 0)
                        continue;
                    nonEmpty++;
                    if (has_precomputed_self_pairs(mi))
                        covered++;
                }
                skipLinearForPrecomputed = nonEmpty <= 1 && covered == nonEmpty;
            }
            bool usedLinear = LinearCoplanarPairs && RegionClipping && SelfIntersections && skipLinearForPrecomputed == false
                && find_intersections_linear(boxes, trees, pairs, out self, out extraNeeded, out extraPoints, out extraCrossTouches, out extraPointTouches, out extraIntersecting, out linearState, out meshBoxes, out meshTree);
            UsedLinearCoplanarPairs = usedLinear;
            if (usedLinear == false) {
                // the pairs of meshes to intersect (their boxes overlap; with many meshes most pairs are far apart),
                // in the order (ma, mb), mb >= ma (> ma without self-intersections)
                if (meshBoxes == null) {
                    meshBoxes = new List<AxisAlignedBox3d>(Meshes.Count);
                    for (int mi = 0; mi < Meshes.Count; ++mi) {
                        AxisAlignedBox3d mb = AxisAlignedBox3d.Empty;
                        foreach (AxisAlignedBox3d b in boxes[mi])
                            mb.Contain(b);
                        meshBoxes.Add(mb);
                    }
                    meshTree = new TriangleBoxTree(meshBoxes);
                }
                var meshPairs = new List<Index2i>();
                var near = new List<int>();
                for (int ma = 0; ma < Meshes.Count; ++ma) {
                    if (boxes[ma].Count == 0)
                        continue;
                    near.Clear();
                    meshTree.Query(meshBoxes[ma], (mb) => {
                        if (mb > ma || (mb == ma && SelfIntersections && SelfJoin == false && skip_self_pairs(ma) == false && has_precomputed_self_pairs(ma) == false))
                            near.Add(mb);
                    });
                    near.Sort();
                    foreach (int mb in near)
                        meshPairs.Add(new Index2i(ma, mb));
                }
                // candidate pairs (boxes overlap, not separated by a plane, not only touching), in parallel per
                // triangle of the first mesh of each pair of meshes; in batches of consecutive pairs, so that the
                // per-triangle lists stay bounded with many overlapping meshes (the order is that of the pairs)
                bool useTighterBv = OutlierBoxPartition.DisableOnThisThread == false;
                for (int p0 = 0, p1 = 0; p0 < meshPairs.Count; p0 = p1) {
                    long size = 0;
                    p1 = p0;
                    while (p1 < meshPairs.Count && (p1 == p0 || size + MeshTriangles[meshPairs[p1].a].Count <= CandidateBatchSize))
                        size += MeshTriangles[meshPairs[p1++].a].Count;
                    var offsets = new int[p1 - p0 + 1];
                    for (int p = p0; p < p1; ++p)
                        offsets[p - p0 + 1] = offsets[p - p0] + MeshTriangles[meshPairs[p].a].Count;
                    var found = new List<long>[offsets[p1 - p0]];
                    var dropped = new long[found.Length];
                    gParallel.ForRange(found.Length, () => new List<int>(), (j, hits) => {
                        int p = Array.BinarySearch(offsets, j);
                        if (p < 0)      // (the offsets increase strictly: every pair has triangles of its first mesh)
                            p = ~p - 1;
                        int ma = meshPairs[p0 + p].a, mb = meshPairs[p0 + p].b, ka = j - offsets[p];
                        int s = candidates(ma, ka, mb, boxes[ma][ka], trees[mb], hits, useTighterBv, ref found[j], ref dropped[j]);
                        if (s > 0)
                            System.Threading.Interlocked.Add(ref self, s);
                    });
                    foreach (var list in found)
                        if (list != null)
                            pairs.AddRange(list);
                    foreach (long d in dropped)
                        cornerContactPairs += d;
                }
                if (SelfIntersections) {
                    if (SelfJoin)
                        self += self_pairs(boxes, trees, pairs);
                    else if (PrecomputedSelfPairs != null) {
                        for (int m = 0; m < Meshes.Count; ++m)
                            if (has_precomputed_self_pairs(m) && MeshTriangles[m].Count >= 2)
                                self += precomputed_self_pairs(m, pairs);
                    }
                }
            }
            SelfIntersectingPairs += self;
            clock.Lap("intersections.pairs");
            // (cancelled: Compute stops after this phase, with no intersections)
            if (Cancellation.IsCancellationRequested)
                return;
            CoversDoNotPay = has_covers && covers_pay(pairs) == false;
            if (CoversDoNotPay || (OnlyAskCovers && has_covers))
                return;
            if (has_covers) {
                cull_core(pairs);
                clock.Lap("intersections.core");
                if (Cancellation.IsCancellationRequested)
                    return;
            }
            // planes of the triangles involved (computed once, before the parallel use)
            if (KeepCandidatePairs) {
                NeededExtraList = new List<int>();
                if (extraNeeded != null)
                    for (int i = 0; i < extraNeeded.Length; ++i)
                        if (extraNeeded[i])
                            NeededExtraList.Add(i);
            }
            var needed = extraNeeded ?? new bool[Triangles.Count];
            foreach (long pr in pairs) {
                needed[(int)(pr >> 32)] = true;
                needed[(int)(pr & 0xFFFFFFFF)] = true;
            }
            if (extraPoints != null)
                foreach (Index2i ep in extraPoints)
                    needed[ep.a] = true;
            // (the cover triangles are in no pair, their planes are compared with those of the others; a degenerate one has none)
            for (int ti = coverFirst; ti >= 0 && ti < Triangles.Count; ++ti)
                needed[ti] = triDegenerate[ti] == false;
            // and the same plane for triangles in one plane: candidates by a key from the plane's double
            // approximation (normalized by its largest normal component, rounded), then compared exactly with at most
            // MaxPlaneCandidates planes of the bucket. Equal planes whose keys round apart, or that are not among those
            // candidates, are only constructed separately, as before; planes whose approximation is not finite too.
            var bucketKeys = new (double, double, double, double)[Triangles.Count];
            gParallel.ForRange(Triangles.Count, (ti) => {
                if (needed[ti])
                    bucketKeys[ti] = plane_bucket(Triangles[ti].PlaneApprox);
            });
            var buckets = new Dictionary<(double, double, double, double), List<int>>();
            var rep = new int[Triangles.Count];
            for (int ti = 0; ti < Triangles.Count; ++ti) {
                rep[ti] = ti;
                var bucketKey = bucketKeys[ti];
                if (needed[ti] == false || finite(bucketKey) == false)
                    continue;
                List<int> reps;
                if (buckets.TryGetValue(bucketKey, out reps) == false)
                    buckets[bucketKey] = reps = new List<int>(1);
                int same = -1;
                foreach (int r in reps)
                    if (same_plane(Triangles[r].P, Triangles[ti].P)) { same = r; break; }
                if (same >= 0)
                    rep[ti] = same;
                else if (reps.Count < MaxPlaneCandidates)
                    reps.Add(ti);
            }
            if (linearState != null)
                apply_active_plane_reps(linearState, rep);
            planeRep = rep;
            if (has_covers) {
                prepare_covers();
                find_open_cells(pairs);
            }
            if (RegionClipping) {
                build_regions(needed);
                if (linearState != null)
                    apply_certified_regions(linearState);
            } else if (BuildRegions)
                build_regions();
            clock.Lap("intersections.planes");
            // (cancelled: the pairs left are skipped; Compute stops after this phase)
            bool stageA = StageIntersectWrites && !has_covers;
            bool singleThread = gParallel.SerialOnThisThread || Environment.ProcessorCount <= 1;
            int cacheSize = (UseKeyIndexReadCache && pairs.Count >= 256) ? KeyCache.ClampPow2(pairs.Count, 256, 1 << 14) : 0;
            if (!stageA && cacheSize == 0) {
                gParallel.ForRange(pairs.Count, (k) => {
                    if (Cancellation.IsCancellationRequested == false)
                        intersect((int)(pairs[k] >> 32), (int)(pairs[k] & 0xFFFFFFFF));
                });
            } else if (stageA && singleThread && !ForceStageIntersectOnSingleThread) {
                var w = new IntersectWorker(cacheSize, directNoLock: true);
                for (int k = 0; k < pairs.Count; ++k) {
                    if (Cancellation.IsCancellationRequested)
                        break;
                    intersect((int)(pairs[k] >> 32), (int)(pairs[k] & 0xFFFFFFFF), w);
                }
                IntersectingPairs += w.IntersectingPairs;
                PreDecidedPairs += w.PreDecidedPairs;
                PrefilterRejected += w.PrefilterRejected;
                PrefilterChecked += w.PrefilterChecked;
            } else if (stageA) {
                int triCount = Triangles.Count;
                int maxBuckets = (pairs.Count < 2048 || triCount < 256) ? 1 : Math.Min(32, Math.Max(4, Environment.ProcessorCount * 4));
                int strideShift = 0;
                if (triCount > 0) {
                    while (((triCount - 1) >> strideShift) >= maxBuckets)
                        strideShift++;
                }
                int numBuckets = (triCount > 0) ? (((triCount - 1) >> strideShift) + 1) : 1;
                var workers = new List<IntersectWorker>();
                gParallel.ForRange(pairs.Count, () => {
                    var w = new IntersectWorker(cacheSize, stageWrites: true, numBuckets: numBuckets, strideShift: strideShift);
                    lock (workers)
                        workers.Add(w);
                    return w;
                }, (k, w) => {
                    if (Cancellation.IsCancellationRequested == false)
                        intersect((int)(pairs[k] >> 32), (int)(pairs[k] & 0xFFFFFFFF), w);
                });
                int ip = 0, pd = 0, pr = 0, pc = 0;
                for (int wi = 0; wi < workers.Count; ++wi) {
                    ip += workers[wi].IntersectingPairs;
                    pd += workers[wi].PreDecidedPairs;
                    pr += workers[wi].PrefilterRejected;
                    pc += workers[wi].PrefilterChecked;
                }
                IntersectingPairs += ip;
                PreDecidedPairs += pd;
                PrefilterRejected += pr;
                PrefilterChecked += pc;
                flush_staged_intersections(workers, numBuckets, strideShift);
            } else {
                // Part (b) alone: keep original per-triangle locks and Interlocked counters, only pass per-worker KeyCache.
                gParallel.ForRange(pairs.Count, () => new IntersectWorker(cacheSize), (k, w) => {
                    if (Cancellation.IsCancellationRequested == false)
                        intersect((int)(pairs[k] >> 32), (int)(pairs[k] & 0xFFFFFFFF), w);
                });
            }
            if (has_covers)
                cut_coplanar_lines();
            if (Cancellation.IsCancellationRequested == false)
                IntersectingPairs = clamped(IntersectingPairs + cornerContactPairs);
            if (Cancellation.IsCancellationRequested == false) {
                if (extraPoints != null)
                    foreach (Index2i ep in extraPoints)
                        Triangles[ep.a].AddPoint(ep.b);
                if (extraIntersecting != 0)
                    IntersectingPairs = clamped((long)IntersectingPairs + extraIntersecting);
                if (linearState != null)
                    run_active_coplanar_passes(linearState);
                if (crossMask != null) {
                    if (extraCrossTouches != null)
                        foreach (Index2i ec in extraCrossTouches)
                            crossMask[ec.a] |= 1UL << ec.b;
                    var ptMask = new ulong[PointCount];
                    for (int ti = 0; ti < Triangles.Count; ++ti) {
                        if (triDegenerate[ti] || Culled[ti])
                            continue;
                        ulong bit = 1UL << triMesh[ti];
                        Index3i c = triCorners[ti];
                        ptMask[c.a] |= bit;
                        ptMask[c.b] |= bit;
                        ptMask[c.c] |= bit;
                    }
                    if (extraPointTouches != null)
                        foreach (Index2i ep in extraPointTouches)
                            ptMask[ep.a] |= 1UL << ep.b;
                    for (int ti = 0; ti < Triangles.Count; ++ti) {
                        if (triDegenerate[ti] || Culled[ti])
                            continue;
                        Index3i c = triCorners[ti];
                        ulong shared = (ptMask[c.a] | ptMask[c.b] | ptMask[c.c]) & ~(1UL << triMesh[ti]);
                        if (shared != 0)
                            crossMask[ti] |= shared;
                    }
                }
            }
            clock.Lap("intersections.intersect");
            CandidatePairs = clamped(pairs.Count + cornerContactPairs);
            if (KeepCandidatePairs) {
                CandidatePairList = new List<long>(pairs);
                NeededList = new List<int>();
                for (int i = 0; i < needed.Length; ++i)
                    if (needed[i])
                        NeededList.Add(i);
            }
        }
        public int CandidatePairs;

        // per triangle: a triangle in the same plane that stands for its plane (after find_intersections; null before:
        // each its own)
        int[] planeRep;
        // planes of one bucket compared exactly (distinct planes rarely share a bucket; bounds the time if they do)
        const int MaxPlaneCandidates = 8;

        static bool finite((double, double, double, double) k)
        {
            double s = k.Item1 + k.Item2 + k.Item3 + k.Item4;
            return double.IsNaN(s) == false && double.IsInfinity(s) == false;
        }

        /// <summary>
        /// the key of a plane (PlaneOf) that stands for equal planes: a triangle's plane by the first triangle (in the
        /// order of the triangles) in the same plane and the same rounding bucket (see find_intersections), so that the
        /// same point is the same construction (a key) when it is constructed with different triangles in one plane
        /// (grids of coplanar faces); edge planes as they are
        /// </summary>
        internal int CanonicalPlane(int key)
        {
            int[] r = planeRep;
            return (r == null || ShareCoplanarConstructions == false || (key & 3) != 0) ? key : 4 * r[key >> 2];
        }

        // the plane's approximation pa[0..3] divided by its largest normal component (sign included), each rounded to a
        // multiple of 2^-30 times the power of two at or below the larger of 1 and its magnitude: equal planes give the
        // same key unless a value is within the approximation's error of a rounding boundary
        static (double, double, double, double) plane_bucket(double[] pa)
        {
            double a = pa[0], b = pa[1], c = pa[2], d = pa[3];
            double m = (Math.Abs(a) >= Math.Abs(b) && Math.Abs(a) >= Math.Abs(c)) ? a : (Math.Abs(b) >= Math.Abs(c)) ? b : c;
            return (round_key(a / m), round_key(b / m), round_key(c / m), round_key(d / m));
        }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static double round_key(double x)
        {
            if (double.IsNaN(x) || double.IsInfinity(x))
                return x;
            // 2^(e - 30) for the exponent e of max(1, |x|): a power of two, so that values a few ulps apart round alike
            long e = (BitConverter.DoubleToInt64Bits(MathUtil.MaxExact(1, Math.Abs(x))) >> 52) & 0x7FF;
            double scale = BitConverter.Int64BitsToDouble((e - 30) << 52);
            double r = Math.Round(x / scale) * scale;
            return (r == 0) ? 0 : r;    // (-0)
        }

        // the planes are the same point set: (A, B, C, D) proportional (all 2x2 minors zero)
        internal static bool same_plane(Plane p, Plane q)
        {
            return p.A * q.B == q.A * p.B && p.A * q.C == q.A * p.C && p.B * q.C == q.B * p.C
                && p.A * q.D == q.A * p.D && p.B * q.D == q.B * p.D && p.C * q.D == q.C * p.D;
        }
    }
}
