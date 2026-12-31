// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: simplifying and checking the alpha wrap (quality pass, thin shell)
namespace gs
{
    public partial class MeshRobustRepair
    {
        // the wrap simplified within half the offset, without self-intersections; null if that is not clean or certified
        DMesh3 simplify_wrap(DMesh3 wrap, double offset, DMesh3 input)
        {
            if (CancelF())
                return null;
            int subdivisions;
            return SimplifyWithin(wrap, 0.5 * offset, 0.5 * offset, CheckSelfIntersections, CancelF, out subdivisions,
                WrapSimplifyMinQuality, true, WrapSimplifySlabs, 0, null, input);
        }

        /// <summary>
        /// the triangle quality (Reducer.MinCollapseTriangleQuality, 4 sqrt(3) area / sum of squared edge lengths) below
        /// which the simplification of the wrap creates no triangle, unless it replaces a worse one around the collapsed
        /// edge (CollapseQualityAgainstWorst). 0.3 is an isosceles cap of 150 degrees; the earlier 0.05 (about 175 degrees)
        /// left caps above 170 degrees on nearly every wrap (benchmarks/MeshRepairBenchmark README, "Simplification
        /// quality guard")
        /// </summary>
        internal const double WrapSimplifyMinQuality = 0.3;

        /// <summary>
        /// mesh reduced (quadric error up to quadricDistance^2, no collapse that creates a self-intersection), or null
        /// if the result is not clean or not certified within maxDistance of the mesh (one-sided Hausdorff upper
        /// bound, from the result to the mesh). The distance is checked afterwards rather than per collapse
        /// (Reducer.MaxDeviation): on alpha wraps that check took 10 to 30 times longer and changed nothing on most. A
        /// reduction that is not certified is done once more with MaxDeviation (issue #747; 5 of the 800 sample wraps).
        /// </summary>
        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF)
        {
            int subdivisions;
            return SimplifyWithin(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF, out subdivisions);
        }

        /// <summary> SimplifyWithin; hausdorffSubdivisions: the subdivisions of the distance check (for tests) </summary>
        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            out int hausdorffSubdivisions, Dictionary<string, long> phases = null)
        {
            return SimplifyWithin(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF, out hausdorffSubdivisions,
                WrapSimplifyMinQuality, true, WrapSimplifySlabs, 0, phases);
        }

        /// <summary> SimplifyWithin with the quality guard given, one serial Reducer run (tests: the earlier 0.05 per triangle
        /// leaves the caps that AlphaWrapQualityPass is tested on, the inputs those tests were chosen on) </summary>
        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            out int hausdorffSubdivisions, double minQuality, bool qualityAgainstWorst, Dictionary<string, long> phases = null)
        {
            return SimplifyWithin(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF, out hausdorffSubdivisions,
                minQuality, qualityAgainstWorst, 0, 0, phases);
        }

        /// <summary>
        /// the slabs of the wrap simplification (PartitionedReduction; Alpha Wrap 2.0 option A, owner decision 2026-11-08).
        /// Fixed, not the core count: the partition decides the result
        /// </summary>
        internal const int WrapSimplifySlabs = 8;

        /// <summary>
        /// SimplifyWithin on slabs (0: one serial Reducer run) with at most maxThreads threads (0: the platform default; the
        /// result does not depend on it)
        /// </summary>
        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            out int hausdorffSubdivisions, int slabs, int maxThreads)
        {
            return SimplifyWithin(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF, out hausdorffSubdivisions,
                WrapSimplifyMinQuality, true, slabs, maxThreads);
        }

        [ThreadStatic]
        static bool disableLocalizedReplay;

        /// <summary>
        /// (#2226 / #2429 / #2452) When true on the current thread (default), SimplifyWithin uses Reducer's localized
        /// replay (Pass 1 with KeepClearOf active and no si_grid, localized SI replay only around SI ancestors,
        /// plus localized deviation replay via LocalizedDeviationVertices on certification failure — zero seams).
        /// Set false on the current thread (tests and benchmarks only) to restore the per-collapse si_grid path;
        /// this opt-out is per thread and is not passed on to worker threads (no worker thread reads it —
        /// PartitionedReduction copies the value on the calling thread into an instance field).
        /// </summary>
        internal static bool UseLocalizedReplay {
            get { return !disableLocalizedReplay; }
            set { disableLocalizedReplay = !value; }
        }

        /// <summary> Diagnostics of the last SimplifyWithin localized-replay run on the current thread (benchmarks/tests). </summary>
        [ThreadStatic]
        internal static Reducer.LocalizedReplayStats LastWrapReplayStats;

        /// <summary> the retry of SimplifyWithin bounds every collapse to this fraction of maxDistance (Reducer.MaxDeviation) </summary>
        internal const double RetryDeviationFraction = 0.8;
        /// <summary> the first retry of SimplifyWithin keeps sample points of every new triangle within this fraction of maxDistance (Reducer.SampleDeviation) </summary>
        internal const double RetrySampleFraction = 0.5;

        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            out int hausdorffSubdivisions, double minQuality, bool qualityAgainstWorst, int slabs, int maxThreads,
            Dictionary<string, long> phases = null, DMesh3 keepClearOf = null, bool retryWithDeviation = true,
            bool retrySampled = true)
        {
            if (UseLocalizedReplay && slabs <= 0) {
                return simplify_within_localized_replay(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF,
                    out hausdorffSubdivisions, minQuality, qualityAgainstWorst, maxThreads, phases, keepClearOf,
                    retryWithDeviation, retrySampled);
            }
            hausdorffSubdivisions = 0;
            Stopwatch timer = Stopwatch.StartNew();
            // (the wrap's input, read only: no collapse creates a triangle that touches it)
            DMeshAABBTree3 clearTree = keepClearOf != null ? new DMeshAABBTree3(keepClearOf, true) : null;
            Action<Reducer> configure = wrap_reducer(clearTree, cancelF, minQuality, qualityAgainstWorst);
            PartitionedReduction.Round0Snapshot round0, round1;
            DMesh3 m = reduce(mesh, quadricDistance, slabs, maxThreads, configure, cancelF, phases, "",
                retryWithDeviation && slabs > 0, out round0, out round1);
            lap(phases, "reduce", timer);
            if (cancelF() || NotCleanReason(m, checkSelfIntersections) != "")
                return null;
            lap(phases, "check", timer);
            // build the reference tree once over a compact mesh (matching PartitionedReduction's compact reference copy
            // even when mesh has vertex/triangle id gaps) and share it across certification and deviation-bounded retries (#2226 B1)
            DMesh3 rawCompact = mesh.IsCompact ? mesh : new DMesh3(mesh, true);
            var rawTree = new DMeshAABBTree3(rawCompact, true);
            bool within = certified_within(m, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
            lap(phases, "certify", timer);
            if (within || !retryWithDeviation || cancelF()) {
                round0 = null;
                round1 = null;
                return within ? m : null;
            }

            // Localized per-slab retry (#2226 B2): find which Round-0 slabs contain triangles exceeding maxDistance so
            // we only re-reduce failing slabs (with seam padding) rather than the entire mesh. Final certification
            // remains global over the whole result, and any uncovered or unclean case falls back to full-mesh retry.
            bool[] badSlabs = null;
            int badCount = 0;
            AxisAlignedBox3d badBox = AxisAlignedBox3d.Empty;
            double retryPad = 0;
            if (round0 != null) {
                retryPad = Math.Max(4.0 * round0.Gap, 4.0 * maxDistance);
                badSlabs = find_violating_slabs(m, rawCompact, rawTree, maxDistance, round0.Axis, round0.Cut, retryPad, maxThreads, cancelF, out badCount, out badBox);
                lap(phases, "retry/find_bad", timer);
                if (phases != null)
                    phases["retry/slabs"] = badCount;
                if (cancelF())
                    return null;
            }

            // Not certified: the quadric error bounds the distance of each vertex to the planes it absorbed, not of the
            // triangles to the mesh (on the Thingi10K 800 sample 5 of 800 wraps, 1.2 to 10.7 times maxDistance, at a fold of
            // the wrap and elsewhere; issue 747). First once more with Reducer.SampleDeviation (the new triangles' centroids
            // and edge midpoints within RetrySampleFraction of maxDistance of the mesh: a few nearest-point queries per
            // collapse, about 1.3 times the plain reduction; it certified all 5), then certified again as a whole
            if (retrySampled) {
                Action<Reducer> sampled = (r) => { configure(r); r.SampleDeviation = RetrySampleFraction * maxDistance; r.SampleReference = rawTree; };
                DMesh3 retryMesh = null;
                bool triedLocalized = false;
                if (round0 != null && badSlabs != null && badCount > 0 && badCount < round0.Boxes.Length) {
                    triedLocalized = true;
                    retryMesh = retry_slabs(round0, round1, badSlabs, badBox, retryPad, slabs, maxThreads, sampled, configure, cancelF, phases, "retry/", pinCleanInLastPass: false);
                }
                if (retryMesh == null && !cancelF())
                    retryMesh = reduce(mesh, quadricDistance, slabs, maxThreads, sampled, cancelF, phases, "retry/", false, out _, out _);
                lap(phases, "retry", timer);
                if (cancelF())
                    return null;
                if (retryMesh != null && NotCleanReason(retryMesh, checkSelfIntersections) == "") {
                    within = certified_within(retryMesh, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
                    lap(phases, "retry/certify", timer);
                    if (within || cancelF())
                        return within ? retryMesh : null;
                    // Localized retrySampled succeeded cleanly but still failed global certification: union any newly
                    // violating slabs and bad box into badSlabs/badBox before proceeding to retry2.
                    if (triedLocalized && round0 != null) {
                        int newBadCount;
                        AxisAlignedBox3d newBadBox;
                        bool[] newBad = find_violating_slabs(retryMesh, rawCompact, rawTree, maxDistance, round0.Axis, round0.Cut, retryPad, maxThreads, cancelF, out newBadCount, out newBadBox);
                        if (cancelF())
                            return null;
                        if (newBad == null || newBadCount == 0) {
                            badSlabs = null;
                            badCount = 0;
                        } else {
                            badCount = 0;
                            for (int k = 0; k < badSlabs.Length; ++k) {
                                badSlabs[k] |= newBad[k];
                                if (badSlabs[k]) badCount++;
                            }
                            if (newBadBox.Min.x <= newBadBox.Max.x) badBox.Contain(newBadBox);
                        }
                    }
                } else if (triedLocalized) {
                    badSlabs = null;
                    badCount = 0;
                }
            }
            // Still not: with Reducer.MaxDeviation, which certifies every collapse against the mesh (10 to 30 times slower,
            // so only here), then certified again as a whole (the bound with a margin: the certification's own bound cannot
            // prove a distance right at maxDistance)
            // (PartitionedReduction measures every slab and its last pass from the mesh given)
            Action<Reducer> bounded = (r) => { configure(r); r.MaxDeviation = RetryDeviationFraction * maxDistance; r.SetDeviationReference(rawTree); };
            if (round0 != null && badSlabs != null && badCount > 0 && badCount < round0.Boxes.Length) {
                if (phases != null)
                    phases["retry2/slabs"] = badCount;
                DMesh3 loc2 = retry_slabs(round0, round1, badSlabs, badBox, retryPad, slabs, maxThreads, bounded, configure, cancelF, phases, "retry2/", pinCleanInLastPass: true);
                lap(phases, "retry2", timer);
                if (cancelF())
                    return null;
                if (loc2 != null && NotCleanReason(loc2, checkSelfIntersections) == "") {
                    within = certified_within(loc2, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
                    lap(phases, "retry2/certify", timer);
                    if (within) {
                        if (phases != null) phases["retry2/localized"] = 1;
                        return loc2;
                    }
                    if (cancelF())
                        return null;
                }
            }
            if (phases != null)
                phases["retry2/localized"] = 0;
            round0 = null;
            round1 = null;
            m = reduce(mesh, quadricDistance, slabs, maxThreads, bounded, cancelF, phases, "retry2/", false, out _, out _);
            lap(phases, "retry2", timer);
            if (cancelF() || NotCleanReason(m, checkSelfIntersections) != "")
                return null;
            within = certified_within(m, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
            lap(phases, "retry2/certify", timer);
            return within ? m : null;
        }

        // the settings of every reduction of a wrap: no contact with keepClear's mesh, no self-intersection, the quality guard
        static Action<Reducer> wrap_reducer(DMeshAABBTree3 clearTree, Func<bool> cancelF, double minQuality, bool qualityAgainstWorst)
        {
            return (r) => {
                r.KeepClearOf = clearTree;
                r.PreventSelfIntersections = true; r.Progress = new ProgressCancel(cancelF);
                r.AreaWeightedQuadrics = false; r.MinCollapseTriangleQuality = minQuality; r.CollapseQualityAgainstWorst = qualityAgainstWorst;
                r.EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad);
            };
        }

        /// <summary> (tests) when true on this thread, ReduceToTarget returns null as if its result were not certified </summary>
        [ThreadStatic] internal static bool ForceReduceToTargetNullOnThisThread;

        /// <summary>
        /// simplified (a certified reduction of wrap) reduced further until it has at most target triangles or no allowed collapse is
        /// left: one serial Reducer from simplified with MaxDeviation (RetryDeviationFraction of maxDistance, a certified bound on every
        /// collapse) measured from wrap, and the exact checks of SimplifyWithin (no self-intersection, no contact with keepClearOf).
        /// The result is checked clean and certified within maxDistance of wrap as a whole (one-sided Hausdorff upper bound); null
        /// if it is not, or on cancel (the caller keeps simplified). The count may stay above target
        /// </summary>
        internal static DMesh3 ReduceToTarget(DMesh3 simplified, DMesh3 wrap, int target, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF, DMesh3 keepClearOf)
        {
            if (ForceReduceToTargetNullOnThisThread)
                return null;
            DMesh3 m = new DMesh3(simplified);
            var reducer = Reducer.OnOneCore(m);
            wrap_reducer(keepClearOf != null ? new DMeshAABBTree3(keepClearOf, true) : null, cancelF, WrapSimplifyMinQuality, true)(reducer);
            reducer.MaxDeviation = RetryDeviationFraction * maxDistance;
            var wrapTree = new DMeshAABBTree3(wrap, true);
            reducer.SetDeviationReference(wrapTree);
            reducer.ReduceToTriangleCount(target);
            m = new DMesh3(m, true);
            if (cancelF() || NotCleanReason(m, checkSelfIntersections) != "")
                return null;
            int subdivisions = 0;
            return certified_within(m, wrap, maxDistance, cancelF, ref subdivisions, wrapTree) ? m : null;
        }

        // a copy of mesh reduced to the quadric error quadricDistance^2 (PartitionedReduction on slabs, or one Reducer)
        static DMesh3 reduce(DMesh3 mesh, double quadricDistance, int slabs, int maxThreads, Action<Reducer> configure, Func<bool> cancelF,
            Dictionary<string, long> phases, string prefix, bool captureRound0,
            out PartitionedReduction.Round0Snapshot round0, out PartitionedReduction.Round0Snapshot round1)
        {
            round0 = null;
            round1 = null;
            DMesh3 m = new DMesh3(mesh);
            if (slabs > 0) {
                var partitioned = new PartitionedReduction() {
                    Slabs = slabs, MaxThreads = maxThreads, Configure = configure, CancelF = cancelF,
                    CaptureRound0 = captureRound0, UseLocalizedReplay = UseLocalizedReplay
                };
                m = partitioned.Reduce(m, quadricDistance * quadricDistance);
                if (prefix == "")
                    LastWrapReplayStats = UseLocalizedReplay ? partitioned.LastReplayStats : null;
                round0 = partitioned.Round0;
                round1 = partitioned.Round1;
                // (benchmarks: the parts of the reduction; the rounds run the slabs in parallel, setup and the last pass are serial)
                if (phases != null) {
                    phases[prefix + "reduce/setup"] = partitioned.SetupMs;
                    phases[prefix + "reduce/rounds"] = partitioned.RegionMs;
                    phases[prefix + "reduce/last"] = partitioned.LastMs;
                }
            } else {
                if (prefix == "")
                    LastWrapReplayStats = null;
                Reducer reducer = Reducer.OnOneCore(m);
                configure(reducer);
                reducer.ReduceToMaxQuadricError(quadricDistance * quadricDistance);
                m = new DMesh3(m, true);
            }
            return m;
        }

        // localized per-slab retry using the Round-0/Round-1 snapshots of pass 1 (#2226 B2)
        static DMesh3 retry_slabs(PartitionedReduction.Round0Snapshot snap, PartitionedReduction.Round0Snapshot snap1,
            bool[] badSlabs, AxisAlignedBox3d badBox, double pad, int slabs, int maxThreads,
            Action<Reducer> retryConfigure, Action<Reducer> cleanConfigure, Func<bool> cancelF,
            Dictionary<string, long> phases, string prefix, bool pinCleanInLastPass)
        {
            var partitioned = new PartitionedReduction() {
                Slabs = slabs, MaxThreads = maxThreads, CancelF = cancelF, UseLocalizedReplay = UseLocalizedReplay
            };
            DMesh3 m = partitioned.RetrySlabs(snap, snap1, badSlabs, badBox, pad, retryConfigure, cleanConfigure, pinCleanInLastPass);
            if (m != null && phases != null) {
                phases[prefix + "reduce/setup"] = partitioned.SetupMs;
                phases[prefix + "reduce/rounds"] = partitioned.RegionMs;
                phases[prefix + "reduce/last"] = partitioned.LastMs;
            }
            return m;
        }

        // Opt-in localized replay path for SimplifyWithin (#2226 / #2429):
        // Uses Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay (KeepClearOf active on every collapse, si_grid only on
        // collapses touching SI ancestors + margin) and, if global Hausdorff certification fails, marks ancestor vertices
        // of the violating triangles and replays with LocalizedDeviationVertices (zero seams, deterministic).
        static DMesh3 simplify_within_localized_replay(DMesh3 mesh, double quadricDistance, double maxDistance,
            bool checkSelfIntersections, Func<bool> cancelF, out int hausdorffSubdivisions, double minQuality,
            bool qualityAgainstWorst, int maxThreads, Dictionary<string, long> phases, DMesh3 keepClearOf,
            bool retryWithDeviation, bool retrySampled)
        {
            hausdorffSubdivisions = 0;
            int cancelHit = 0;
            Func<bool> userCancel = cancelF;
            cancelF = userCancel == null ? (Func<bool>)(() => false) : () => {
                if (System.Threading.Volatile.Read(ref cancelHit) != 0) return true;
                if (userCancel()) {
                    System.Threading.Volatile.Write(ref cancelHit, 1);
                    return true;
                }
                return false;
            };
            Stopwatch timer = Stopwatch.StartNew();
            DMeshAABBTree3 clearTree = keepClearOf != null ? new DMeshAABBTree3(keepClearOf, true) : null;
            Action<Reducer> configure = wrap_reducer(clearTree, cancelF, minQuality, qualityAgainstWorst);

            DMesh3 rawCompact = mesh.IsCompact ? mesh : new DMesh3(mesh, true);
            DMesh3 m = new DMesh3(rawCompact);
            double qErr = quadricDistance * quadricDistance;

            Reducer.LocalizedReplayStats stats = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                m, qErr, configure, (dm) => MeshRepairMetrics.SelfIntersectionPairsAtMost(dm, int.MaxValue, default(System.Threading.CancellationToken), cancelF),
                baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2, cancelF: cancelF);
            LastWrapReplayStats = stats;
            lap(phases, "reduce", timer);
            if (cancelF()) return null;

            DMesh3 compact = new DMesh3(m, true);
            if (NotCleanReasonCancellable(compact, checkSelfIntersections, cancelF) != "")
                return null;
            lap(phases, "check", timer);

            var rawTree = new DMeshAABBTree3(rawCompact, true);
            bool within = certified_within(compact, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
            lap(phases, "certify", timer);
            if (within || !retryWithDeviation || cancelF())
                return within ? compact : null;

            // Deviation localized replay (#2226 B2 without seams): mark ancestors of violating triangles from last collapse log
            bool[] badTri = find_violating_triangles(m, rawCompact, rawTree, maxDistance, maxThreads, cancelF);
            lap(phases, "retry/find_bad", timer);
            if (cancelF()) return null;

            bool[] devMarked = null;
            if (badTri != null) {
                var badList = new List<int>();
                for (int t = 0; t < badTri.Length; ++t) if (badTri[t]) badList.Add(t);
                if (badList.Count > 0)
                    devMarked = Reducer.MarkAncestorRegion(rawCompact, stats.FinalCollapseLog, m, badList, marginRings: 2);
            }

            if (retrySampled) {
                DMesh3 retryM = new DMesh3(rawCompact);
                Action<Reducer> sampled = (r) => {
                    configure(r);
                    r.SampleDeviation = RetrySampleFraction * maxDistance;
                    r.SampleReference = rawTree;
                    if (devMarked != null) r.LocalizedDeviationVertices = devMarked;
                };
                var retryStats = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    retryM, qErr, sampled, (dm) => MeshRepairMetrics.SelfIntersectionPairsAtMost(dm, int.MaxValue, default(System.Threading.CancellationToken), cancelF),
                    baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2, cancelF: cancelF);
                lap(phases, "retry", timer);
                if (cancelF()) return null;
                DMesh3 retryCompact = new DMesh3(retryM, true);
                if (NotCleanReasonCancellable(retryCompact, checkSelfIntersections, cancelF) == "") {
                    within = certified_within(retryCompact, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
                    lap(phases, "retry/certify", timer);
                    if (within || cancelF())
                        return within ? retryCompact : null;
                    bool[] newBad = find_violating_triangles(retryM, rawCompact, rawTree, maxDistance, maxThreads, cancelF);
                    if (cancelF()) return null;
                    if (newBad != null) {
                        var badList = new List<int>();
                        for (int t = 0; t < newBad.Length; ++t) if (newBad[t]) badList.Add(t);
                        if (badList.Count > 0)
                            devMarked = Reducer.MarkAncestorRegion(rawCompact, retryStats.FinalCollapseLog, retryM, badList, marginRings: 2, existing: devMarked);
                        else
                            devMarked = null;
                    } else {
                        devMarked = null;
                    }
                } else {
                    devMarked = null;
                }
            }

            // Localized MaxDeviation replay (falling back to global MaxDeviation if still not certified)
            for (int pass = 0; pass < 2; ++pass) {
                bool useLocalDev = (pass == 0 && devMarked != null);
                if (pass == 0 && !useLocalDev) continue;
                DMesh3 m2 = new DMesh3(rawCompact);
                Action<Reducer> bounded = (r) => {
                    configure(r);
                    r.MaxDeviation = RetryDeviationFraction * maxDistance;
                    r.SetDeviationReference(rawTree);
                    if (useLocalDev) r.LocalizedDeviationVertices = devMarked;
                };
                Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    m2, qErr, bounded, (dm) => MeshRepairMetrics.SelfIntersectionPairsAtMost(dm, int.MaxValue, default(System.Threading.CancellationToken), cancelF),
                    baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2, cancelF: cancelF);
                lap(phases, "retry2", timer);
                if (cancelF()) return null;
                DMesh3 c2 = new DMesh3(m2, true);
                if (NotCleanReasonCancellable(c2, checkSelfIntersections, cancelF) == "") {
                    within = certified_within(c2, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
                    lap(phases, "retry2/certify", timer);
                    if (within) {
                        if (phases != null) phases["retry2/localized"] = useLocalDev ? 1 : 0;
                        return c2;
                    }
                    if (cancelF()) return null;
                }
            }
            return null;
        }

        // Conservative, deterministic identification of triangles of m that exceed (or cannot be quickly bounded within)
        // maxDistance of rawCompact. Shared by find_violating_slabs (#2226 B2) and simplify_within_localized_replay.
        static bool[] find_violating_triangles(DMesh3 m, DMesh3 rawCompact, DMeshAABBTree3 rawTree, double maxDistance,
            int maxThreads, Func<bool> cancelF)
        {
            if (!(maxDistance > 0) || !MathUtil.IsFinite(maxDistance) || m.TriangleCount == 0 || rawCompact.TriangleCount == 0)
                return null;
            // Same plain-range guard as MeshHausdorffDistance (extents in [2^-32, 2^65), coordinates within 2^24 * extent):
            // outside that range, fall back to full-mesh retry so MeshHausdorffDistance handles scaling/shifting.
            AxisAlignedBox3d combined = m.CachedBounds;
            combined.Contain(rawCompact.CachedBounds);
            if (!combined.Min.IsFinite || !combined.Max.IsFinite)
                return null;
            double maxSpan = 0;
            for (int d = 0; d < 3; ++d) {
                double span = combined.Max[d] - combined.Min[d];
                if (!MathUtil.IsFinite(span)) return null;
                if (span > maxSpan) maxSpan = span;
            }
            if (!(maxSpan >= Math.Pow(2, -32) && maxSpan < Math.Pow(2, 65)))
                return null;
            double maxCoord = Math.Max(
                Math.Max(Math.Abs(combined.Min.x), Math.Abs(combined.Max.x)),
                Math.Max(Math.Max(Math.Abs(combined.Min.y), Math.Abs(combined.Max.y)),
                         Math.Max(Math.Abs(combined.Min.z), Math.Abs(combined.Max.z))));
            if (!(maxCoord <= maxSpan * Math.Pow(2, 24)))
                return null;

            int NV = m.MaxVertexID;
            double[] vd = new double[NV];
            int[] vt = new int[NV];
            bool serial = maxThreads == 1 || gParallel.SerialOnThisThread;
            bool needExactPointDist = maxDistance < 1e-6 * Math.Max(maxSpan, maxCoord);
            double nearLimitSqr = 0.81 * maxDistance * maxDistance;

            Action<int> evalVertex = (v) => {
                if (!m.IsVertex(v)) return;
                Vector3d p = m.GetVertex(v);
                double d2;
                int tid = rawTree.FindNearestTriangle(p, out d2, maxDistance);
                vt[v] = tid;
                if (tid < 0) vd[v] = double.MaxValue;
                else if (needExactPointDist || d2 > nearLimitSqr) vd[v] = point_triangle_distance(rawCompact, tid, p);
                else vd[v] = Math.Sqrt(d2);
            };
            if (serial) {
                for (int v = 0; v < NV; ++v) evalVertex(v);
            } else {
                var opt = new System.Threading.Tasks.ParallelOptions();
                if (maxThreads > 0) opt.MaxDegreeOfParallelism = maxThreads;
                System.Threading.Tasks.Parallel.For(0, NV, opt, evalVertex);
            }
            if (cancelF())
                return null;

            int NT = m.MaxTriangleID;
            bool[] badTri = new bool[NT];
            var bounds = new TriangleDeviationBounds(rawCompact) {
                PatchBound = true,
                PatchTouchingEdges = true,
                PatchMinTargetSize = 1.0,
                PointDistance = needExactPointDist
            };
            const int MaxLocalPieces = 64;

            Action<int> evalTri = (t) => {
                if (!m.IsTriangle(t)) return;
                Index3i tv = m.GetTriangle(t);
                double d0 = vd[tv.a], d1 = vd[tv.b], d2 = vd[tv.c];
                if (!(d0 <= maxDistance && d1 <= maxDistance && d2 <= maxDistance)) {
                    badTri[t] = true;
                    return;
                }
                int n0 = vt[tv.a], n1 = vt[tv.b], n2 = vt[tv.c];
                if (n0 == n1 && n1 == n2)
                    return;
                Vector3d p0 = m.GetVertex(tv.a), p1 = m.GetVertex(tv.b), p2 = m.GetVertex(tv.c);
                // Zero-allocation fast upper bound check (triangle inequality + covering radius) before full UpperBound
                double e01 = p0.Distance(p1), e12 = p1.Distance(p2), e20 = p2.Distance(p0);
                double u1 = Math.Min(d0 + Math.Max(e01, e20), Math.Min(d1 + Math.Max(e01, e12), d2 + Math.Max(e12, e20)));
                if (u1 <= maxDistance)
                    return;
                double dmax = Math.Max(d0, Math.Max(d1, d2));
                if (dmax + TriangleDeviationBounds.covering_radius(e01, e12, e20) <= maxDistance)
                    return;
                if (bounds.UpperBound(p0, p1, p2, d0, d1, d2, n0, n1, n2, maxDistance) <= maxDistance)
                    return;
                // Triangle not certified at root: locally 1-to-4 subdivide up to MaxLocalPieces; conservatively mark bad if unresolved.
                var stack = new Stack<(Vector3d p0, Vector3d p1, Vector3d p2, double d0, double d1, double d2, int n0, int n1, int n2)>();
                stack.Push((p0, p1, p2, d0, d1, d2, n0, n1, n2));
                int pieces = 0;
                while (stack.Count > 0) {
                    if (pieces >= MaxLocalPieces) {
                        badTri[t] = true;
                        return;
                    }
                    pieces++;
                    var cur = stack.Pop();
                    Vector3d m01 = 0.5 * (cur.p0 + cur.p1), m12 = 0.5 * (cur.p1 + cur.p2), m20 = 0.5 * (cur.p2 + cur.p0);
                    double md2;
                    int n01 = rawTree.FindNearestTriangle(m01, out md2, maxDistance);
                    double d01 = (n01 < 0) ? double.MaxValue : ((needExactPointDist || md2 > nearLimitSqr) ? point_triangle_distance(rawCompact, n01, m01) : Math.Sqrt(md2));
                    if (!(d01 <= maxDistance)) { badTri[t] = true; return; }
                    int n12 = rawTree.FindNearestTriangle(m12, out md2, maxDistance);
                    double d12 = (n12 < 0) ? double.MaxValue : ((needExactPointDist || md2 > nearLimitSqr) ? point_triangle_distance(rawCompact, n12, m12) : Math.Sqrt(md2));
                    if (!(d12 <= maxDistance)) { badTri[t] = true; return; }
                    int n20 = rawTree.FindNearestTriangle(m20, out md2, maxDistance);
                    double d20 = (n20 < 0) ? double.MaxValue : ((needExactPointDist || md2 > nearLimitSqr) ? point_triangle_distance(rawCompact, n20, m20) : Math.Sqrt(md2));
                    if (!(d20 <= maxDistance)) { badTri[t] = true; return; }

                    if (!(bounds.UpperBound(cur.p0, m01, m20, cur.d0, d01, d20, cur.n0, n01, n20, maxDistance) <= maxDistance))
                        stack.Push((cur.p0, m01, m20, cur.d0, d01, d20, cur.n0, n01, n20));
                    if (!(bounds.UpperBound(m01, cur.p1, m12, d01, cur.d1, d12, n01, cur.n1, n12, maxDistance) <= maxDistance))
                        stack.Push((m01, cur.p1, m12, d01, cur.d1, d12, n01, cur.n1, n12));
                    if (!(bounds.UpperBound(m20, m12, cur.p2, d20, d12, cur.d2, n20, n12, cur.n2, maxDistance) <= maxDistance))
                        stack.Push((m20, m12, cur.p2, d20, d12, cur.d2, n20, n12, cur.n2));
                    if (!(bounds.UpperBound(m01, m12, m20, d01, d12, d20, n01, n12, n20, maxDistance) <= maxDistance))
                        stack.Push((m01, m12, m20, d01, d12, d20, n01, n12, n20));
                }
            };
            if (serial) {
                for (int t = 0; t < NT; ++t) evalTri(t);
            } else {
                var opt = new System.Threading.Tasks.ParallelOptions();
                if (maxThreads > 0) opt.MaxDegreeOfParallelism = maxThreads;
                System.Threading.Tasks.Parallel.For(0, NT, opt, evalTri);
            }
            if (cancelF())
                return null;
            return badTri;
        }

        // Conservative, deterministic identification of which Round-0 slabs contain triangles of m that exceed (or cannot be
        // quickly bounded within) maxDistance of rawCompact (#2226 B2). Returns null outside the plain floating-point range
        // or on cancel (caller falls back to full-mesh retry). Independent of thread count.
        static bool[] find_violating_slabs(DMesh3 m, DMesh3 rawCompact, DMeshAABBTree3 rawTree, double maxDistance,
            int axis, double[] cut, double pad, int maxThreads, Func<bool> cancelF, out int badCount, out AxisAlignedBox3d badBox)
        {
            badCount = 0;
            badBox = AxisAlignedBox3d.Empty;
            int K = cut.Length - 1;
            if (K <= 1)
                return null;
            bool[] badTri = find_violating_triangles(m, rawCompact, rawTree, maxDistance, maxThreads, cancelF);
            if (badTri == null)
                return null;
            int NT = m.MaxTriangleID;

            bool[] badSlabs = new bool[K];
            for (int t = 0; t < NT; ++t) {
                if (!badTri[t]) continue;
                Index3i tv = m.GetTriangle(t);
                Vector3d v0 = m.GetVertex(tv.a), v1 = m.GetVertex(tv.b), v2 = m.GetVertex(tv.c);
                badBox.Contain(v0); badBox.Contain(v1); badBox.Contain(v2);
                double c0 = v0[axis], c1 = v1[axis], c2 = v2[axis];
                double tmin = Math.Min(c0, Math.Min(c1, c2));
                double tmax = Math.Max(c0, Math.Max(c1, c2));
                for (int k = 0; k < K; ++k) {
                    if (badSlabs[k]) continue;
                    double sLo = (k == 0) ? double.NegativeInfinity : cut[k] - pad;
                    double sHi = (k == K - 1) ? double.PositiveInfinity : cut[k + 1] + pad;
                    if (tmax >= sLo && tmin <= sHi)
                        badSlabs[k] = true;
                }
            }
            for (int k = 0; k < K; ++k)
                if (badSlabs[k]) badCount++;
            return badSlabs;
        }

        static double point_triangle_distance(DMesh3 target, int tid, Vector3d p)
        {
            Index3i tv = target.GetTriangle(tid);
            Triangle3d tri = new Triangle3d(target.GetVertex(tv.a), target.GetVertex(tv.b), target.GetVertex(tv.c));
            Vector3d closest, bary;
            DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out closest, out bary);
            return p.Distance(closest);
        }

        // the smallest and largest triangle angle (degrees) and the share of triangles with an angle above 170 degrees
        /// <summary> the boundary loops filled before the alpha wrap (RobustRepairWrapHoleFill) in the last Apply() that wrapped </summary>
        internal int WrapFilledLoops;
        /// <summary> the boundary loops short enough to be filled (some may be skipped: invalid, or a fill larger than half its component) </summary>
        internal int WrapFillCandidateLoops;
        /// <summary> (tests) the thin-shell check of the wrap is off </summary>
        internal bool NoThinShellCheck;
        /// <summary> (tests) skip the solidify stage and fall straight through to the alpha wrap </summary>
        internal bool SkipSolidifyForTests;

        /// <summary> ResultReason when the alpha wrap is a thin shell around the input's surface, which has a solid (volume of the reference more than twice the wrap's): holes wider than alpha that the fill did not close let the ball pass, and the wrap covers both sides of the surface. Apply() is false, the shell is in Mesh </summary>
        public const string ThinShellWrap = "the wrap is a thin shell around the surface (holes wider than alpha: both sides of the surface are wrapped, a thin shell, not the solid; a smaller WrapRelativeAlpha (a larger alpha) closes wider holes, or close the holes first, eg ConfigureRepair with MeshAutoRepair.HoleFillMode)";
        /// <summary> ResultReason when the alpha wrap leaves out more than 5 % of the input's solid (RefuseWrapMissingVolume) and a wrap with alpha x2 and x4 does too. Apply() is false, the wrap is in Mesh </summary>
        public const string WrapMissingVolume = "the wrap leaves out a part of the input's solid (openings wider than alpha: both sides of the surface are wrapped; a smaller WrapRelativeAlpha (a larger alpha) closes wider openings)";
        /// <summary> the shell test: the volume of the wrap is at most this many times area * offset (a wrap of both sides of a sheet has volume = area * offset: 2 * offset thick, the area counted on both sides; a solid has the volume of its size) </summary>
        internal const double ThinShellVolumeFactor = 2;

        /// <summary> the solid of the reference for the shell test: the points where the magnitude of its generalized winding number exceeds this. Above 0.5 (the
        /// solid of MeshRepairMetrics) because an open sheet with a slight curvature has a winding number just above 0.5 in the thin lens between it and the plane
        /// of its rim: measured 0.508 for a 10 x 10 plate with a sag of 0.01, 0.66 at a sag of 0.2; a closed surface with holes is near 1 inside, a shallow cap
        /// (the bowl of the tests) 0.76 </summary>
        internal const double ThinShellWinding = 0.6;
        /// <summary> the cells per axis of the grid on which the solid of the reference is sampled (at the cell centers, in its bounding box) </summary>
        internal const int ThinShellGrid = 32;

        // The wrap is a thin shell around an input that has a solid (#1575): its volume is at most ThinShellVolumeFactor * area * offset (both sides of a sheet
        // are wrapped), the wrapped surface still has a boundary (a closed one is a solid, a flattened one a solid of no thickness, whose wrap is its wrap), and
        // the solid of the reference (|winding number| > ThinShellWinding, sampled on a grid in its bounding box) has more than twice the volume of the wrap.
        // A wrap encloses its input: it has the volume of the solid and more, so that this cannot hold for a repair, and a small solid (a few offsets across,
        // thin by the first test) or a sheet, flat or curved (no point enclosed enough), is not taken for a shell. The magnitude, because an open reference
        // has no orientation of its own. Cells are counted per slab in parallel and summed in order: deterministic
        internal bool is_thin_shell(DMesh3 wrapped, double offset, DMesh3 wrapFrom, DMesh3 reference)
        {
            if (NoThinShellCheck || !(offset > 0) || wrapFrom.IsClosed() || reference.TriangleCount == 0)
                return false;
            Vector2d va = MeshMeasurements.VolumeArea(wrapped, wrapped.TriangleIndices(), wrapped.GetVertex);
            if (!(va.y > 0) || !(Math.Abs(va.x) <= ThinShellVolumeFactor * va.y * offset))
                return false;
            return enclosed_volume(reference, ThinShellWinding, ThinShellGrid) > 2 * Math.Abs(va.x);
        }

        // the volume of the points of the bounding box of mesh where |winding number| > tau, sampled at the centers of n^3 cells
        internal static double enclosed_volume(DMesh3 mesh, double tau, int n)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(mesh);
            if (!(box.Volume > 0))
                return 0;
            var tree = new DMeshAABBTree3(mesh, true);
            tree.FastWindingNumber(box.Center);   // builds the cache before the parallel queries
            Vector3d d = new Vector3d(box.Width / n, box.Height / n, box.Depth / n);
            var count = new int[n];
            gParallel.ForEach(Interval1i.Range(n), (i) => {
                int c = 0;
                for (int j = 0; j < n; ++j)
                    for (int k = 0; k < n; ++k) {
                        Vector3d q = new Vector3d(box.Min.x + (i + 0.5) * d.x, box.Min.y + (j + 0.5) * d.y, box.Min.z + (k + 0.5) * d.z);
                        if (Math.Abs(tree.FastWindingFor(q, tau)) > tau)
                            c++;
                    }
                count[i] = c;
            });
            long total = 0;
            for (int i = 0; i < n; ++i)
                total += count[i];
            return total * (d.x * d.y * d.z);
        }

        internal static void angle_stats(DMesh3 m, out double minAngle, out double maxAngle, out double shareAbove170)
        {
            minAngle = double.MaxValue; maxAngle = 0;
            int above = 0, n = 0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in m.TriangleIndices()) {
                m.GetTriVertices(t, ref a, ref b, ref c);
                double A = corner(a, b, c), B = corner(b, c, a), C = corner(c, a, b);
                minAngle = Math.Min(minAngle, Math.Min(A, Math.Min(B, C)));
                double mx = Math.Max(A, Math.Max(B, C));
                maxAngle = Math.Max(maxAngle, mx);
                if (mx > 170) above++;
                n++;
            }
            if (n == 0) { minAngle = maxAngle = shareAbove170 = double.NaN; return; }
            shareAbove170 = (double)above / n;
        }

        // the angle at p between the edges to q and r (degrees; atan2, accurate also near 0 and 180)
        static double corner(Vector3d p, Vector3d q, Vector3d r)
        {
            Vector3d u = q - p, v = r - p;
            return Math.Atan2(u.Cross(v).Length, u.Dot(v)) * MathUtil.Rad2Deg;
        }

        /// <summary>
        /// the settings of the quality pass in the alpha wrap fallback (variant G1 of the 7b benchmark,
        /// docs/design/ALPHA_WRAP_QUALITY.md): the normal-deviation guard with 0.1 degree slack per operation, cap
        /// flips above 150 degrees, cap splits above 160 degrees
        /// </summary>
        internal static void DefaultWrapQuality(AlphaWrapQualityPass p)
        {
            p.KeepNormalDeviation = true;
            p.NormalDeviationSlackDegrees = 0.1;
            p.CapAngleDegrees = 150;
            p.SplitCapsAboveDegrees = 160;
        }

        /// <summary>
        /// the simplified wrap with a better triangle quality (AlphaWrapQualityPass), or null if the pass changed
        /// nothing, was cancelled, or its result is not clean.
        /// simplified must be certified within maxDistance of wrap (SimplifyWithin does that). The result is then
        /// certified within maxDistance by construction, without a second Hausdorff check: every operation of the pass
        /// certifies each of its new triangles, exactly as it puts them into the mesh, within 0.95 maxDistance of wrap
        /// (AlphaWrapQualityPass.accept, TriangleDeviationBounds.IsWithin), and the triangles it does not touch keep the
        /// certificate of simplified (AlphaWrapQualityPassTests.ImproveWrapQuality_CertifiedByConstruction checks it). If
        /// configure widens the operations' tolerance beyond that, the Hausdorff check decides as before. (After a reduction to a
        /// target with WrapTargetMaxDistance above 0.5 the untouched triangles keep the larger distance of ReduceToTarget, the new ones are
        /// held to 0.95 of the half offset passed here: the result is within the larger of the two.)
        /// </summary>
        internal static DMesh3 ImproveWrapQuality(DMesh3 simplified, DMesh3 wrap, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            Action<AlphaWrapQualityPass> configure = null, Dictionary<string, long> phases = null)
        {
            bool hausdorffChecked;
            return ImproveWrapQuality(simplified, wrap, maxDistance, checkSelfIntersections, cancelF, configure, out hausdorffChecked, phases);
        }

        /// <summary> ImproveWrapQuality; hausdorffChecked: whether the final Hausdorff check ran (tests) </summary>
        internal static DMesh3 ImproveWrapQuality(DMesh3 simplified, DMesh3 wrap, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            Action<AlphaWrapQualityPass> configure, out bool hausdorffChecked, Dictionary<string, long> phases = null)
        {
            hausdorffChecked = false;
            Stopwatch timer = Stopwatch.StartNew();
            // (the operations within 0.95 of maxDistance, by default: a margin below the distance that the result is
            // certified within; it also lets the Hausdorff check decide when a configuration widens the tolerance)
            var pass = new AlphaWrapQualityPass(new DMesh3(simplified), wrap, 0.95 * maxDistance) { CancelF = cancelF };
            configure?.Invoke(pass);
            // (the intersections are always checked, as by the simplification: an intersecting result is rejected below)
            bool computed = pass.Compute();
            lap(phases, "pass", timer);
            if (computed == false || pass.Flips + pass.Moves + pass.Splits + pass.Collapses == 0)
                return null;
            DMesh3 m = new DMesh3(pass.Mesh, true);
            if (cancelF() || NotCleanReason(m, checkSelfIntersections) != "")
                return null;
            lap(phases, "check", timer);
            // (a configuration that widened the operations' tolerance beyond 0.95 maxDistance: no certificate by
            // construction, the Hausdorff check decides)
            if (!(pass.Tolerance <= 0.95 * maxDistance)) {
                hausdorffChecked = true;
                int subdivisions = 0;
                bool within = certified_within(m, wrap, maxDistance, cancelF, ref subdivisions);
                lap(phases, "certify", timer);
                return within ? m : null;
            }
            return m;
        }

        // (benchmarks) adds the time since the last lap to phases[name], if phases is given
        static void lap(Dictionary<string, long> phases, string name, Stopwatch timer)
        {
            if (phases == null)
                return;
            phases.TryGetValue(name, out long ms);
            phases[name] = ms + timer.ElapsedMilliseconds;
            timer.Restart();
        }

        // is m certified within maxDistance of mesh (one-sided Hausdorff upper bound, from m to mesh)?
        static bool certified_within(DMesh3 m, DMesh3 mesh, double maxDistance, Func<bool> cancelF, ref int hausdorffSubdivisions, DMeshAABBTree3 spatial = null)
        {
            // only the upper bound has to stay below maxDistance: a coarse tolerance first, a finer one if the
            // distance is close to maxDistance. With the patch bound: the large triangles of the result over the
            // many small, nearly flat ones of the mesh need few subdivisions (on the alpha wraps of the repair benchmark the check took 16 times less time)
            if (spatial == null)
                spatial = new DMeshAABBTree3(mesh, true);
            foreach (double tol in new double[] { 0.1, 0.01 }) {
                var hd = new MeshHausdorffDistance(m, mesh) { Symmetric = false, SpatialB = spatial, Tolerance = tol * maxDistance, CancelF = cancelF, PatchBound = true, StopAboveLowerBound = maxDistance };
                bool computed = hd.Compute();
                hausdorffSubdivisions += hd.Subdivisions;
                if (computed == false || !(hd.LowerBound <= maxDistance))
                    return false;
                if (hd.UpperBound <= maxDistance)
                    return true;
            }
            return false;
        }
    }
}
