using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
	public partial class Reducer
	{
        /// <summary>
        /// Diagnostics returned by <see cref="ReduceToMaxQuadricErrorWithLocalizedReplay"/>.
        /// </summary>
        internal sealed class LocalizedReplayStats
        {
            public int Rounds;
            public int InitialSelfIntersections;
            public int FinalSelfIntersections;
            public int MarkedVertices;
            public bool UsedFullFallback;
            public int ReplayedCollapses;       // of the last round, with replayLog
            public long Pass1Ms;
            public long DetectMs;
            public long ReplayMs;
            public List<Index2i> FinalCollapseLog;
            public bool[] MarkedSiVertices;
            public Reducer FinalReducer;
        }

        /// <summary>
        /// Trace bad triangles in <paramref name="reduced"/> backwards through <paramref name="collapseLog"/> to mark
        /// every ancestor vertex in <paramref name="original"/>, then expand by <paramref name="marginRings"/>
        /// topological 1-rings on <paramref name="original"/>. Deterministic.
        /// </summary>
        internal static bool[] MarkAncestorRegion(
            DMesh3 original,
            IReadOnlyList<Index2i> collapseLog,
            DMesh3 reduced,
            IEnumerable<int> badTriangles,
            int marginRings = 2,
            bool[] existing = null)
        {
            int maxV = original.MaxVertexID;
            var marked = new bool[maxV];

            if (badTriangles != null) {
                foreach (int tid in badTriangles) {
                    if (!reduced.IsTriangle(tid)) continue;
                    Index3i t = reduced.GetTriangle(tid);
                    if ((uint)t.a < (uint)maxV) marked[t.a] = true;
                    if ((uint)t.b < (uint)maxV) marked[t.b] = true;
                    if ((uint)t.c < (uint)maxV) marked[t.c] = true;
                }
            }

            if (collapseLog != null) {
                for (int i = collapseLog.Count - 1; i >= 0; --i) {
                    Index2i c = collapseLog[i]; // c.a = kept, c.b = removed
                    if ((uint)c.a < (uint)maxV && marked[c.a] && (uint)c.b < (uint)maxV)
                        marked[c.b] = true;
                }
            }

            if (marginRings > 0) {
                var frontier = new List<int>();
                for (int v = 0; v < maxV; ++v)
                    if (marked[v] && original.IsVertex(v))
                        frontier.Add(v);
                var next = new List<int>();
                for (int ring = 0; ring < marginRings && frontier.Count > 0; ++ring) {
                    next.Clear();
                    for (int i = 0; i < frontier.Count; ++i) {
                        int v = frontier[i];
                        foreach (int nb in original.VtxVerticesFast(v)) {
                            if ((uint)nb < (uint)maxV && !marked[nb]) {
                                marked[nb] = true;
                                next.Add(nb);
                            }
                        }
                    }
                    var tmp = frontier; frontier = next; next = tmp;
                }
            }

            if (existing != null) {
                int n = Math.Min(existing.Length, maxV);
                for (int i = 0; i < n; ++i)
                    if (existing[i]) marked[i] = true;
            }
            return marked;
        }

        /// <summary> Overload of <see cref="MarkAncestorRegion(DMesh3, IReadOnlyList{Index2i}, DMesh3, IEnumerable{int}, int, bool[])"/> taking self-intersection triangle pairs. </summary>
        internal static bool[] MarkAncestorRegion(
            DMesh3 original,
            IReadOnlyList<Index2i> collapseLog,
            DMesh3 reduced,
            IReadOnlyList<Index2i> badPairs,
            int marginRings = 2,
            bool[] existing = null)
        {
            var tris = new List<int>(badPairs != null ? badPairs.Count * 2 : 0);
            if (badPairs != null) {
                for (int i = 0; i < badPairs.Count; ++i) {
                    tris.Add(badPairs[i].a);
                    tris.Add(badPairs[i].b);
                }
            }
            return MarkAncestorRegion(original, collapseLog, reduced, tris, marginRings, existing);
        }

        /// <summary>
        /// Opt-in localized self-intersection replay in Reducer:
        /// 1. Pass 1 runs without the self-intersection triangle grid (recording the collapse log; KeepClearOf stays active).
        /// 2. If exact self-intersection detection finds more pairs than the original mesh, marks ancestor vertices plus
        ///    marginRings on the original mesh and replays from it with PreventSelfIntersections active only on collapses
        ///    touching the marked region (deterministic, zero seams).
        ///    A result without crossings whose closed parts lie inside each other in another way than in the input (a small part that the surface
        ///    jumped over, or crossed and left again) has no triangle to mark: it goes to the full pass.
        /// 3. Repeats up to maxReplayRounds (widening the marked region on any residual SI pair), falling back to a full
        ///    PreventSelfIntersections pass if needed.
        /// With <paramref name="replayLog"/> the replay applies the collapses of the pass before that do not touch the marked region, and only reduces what they leave
        /// (<see cref="ReplayLog"/>), in place of a reduction of the whole mesh.
        /// When <paramref name="cancelF"/> is non-null, it is also wired into each pass's <see cref="MeshRefinerBase.Progress"/>
        /// (if not already set by <paramref name="configure"/>) so cancellation halts inside the reduction loop and
        /// sets <see cref="LocalizedReplayStats.FinalSelfIntersections"/> to -1.
        /// </summary>
        internal static LocalizedReplayStats ReduceToMaxQuadricErrorWithLocalizedReplay(
            DMesh3 mesh,
            double maxQuadricError,
            Action<Reducer> configure,
            Func<DMesh3, List<Index2i>> findSelfIntersectionPairs,
            int baselineSelfIntersections = -1,
            int marginRings = 3,
            int maxReplayRounds = 2,
            Func<bool> cancelF = null,
            Func<DMesh3, Reducer> createReducer = null,
            bool replayLog = false)
        {
            var stats = new LocalizedReplayStats();
            if (mesh.TriangleCount == 0 || (cancelF != null && cancelF()))
                return stats;

            DMesh3 original = new DMesh3(mesh);
            ShellNesting nesting = null;
            // (a small part can jump over the surface or cross it and be on its other side at the end, without a crossing left)
            bool partsMoved() {
                nesting = nesting ?? ShellNesting.Of(original);
                return ShellNesting.Of(mesh).SameAs(nesting, null) == false;
            }
            var sw = Stopwatch.StartNew();

            // Pass 1: no si_grid (KeepClearOf stays active if configured) + record collapse log
            Reducer pass1 = createReducer != null ? createReducer(mesh) : new Reducer(mesh);
            configure?.Invoke(pass1);
            pass1.CheckSelfIntersections = false;     // (this method checks and repeats itself)
            if (cancelF != null && pass1.Progress == null) pass1.Progress = new ProgressCancel(cancelF);
            pass1.RecordCollapseLog = true;
            pass1.PreventPartJumps = false;     // (partsMoved finds the parts on another side at the end)
            if (pass1.KeepClearOf != null) {
                pass1.PreventSelfIntersections = true;
                pass1.LocalizedSelfIntersectionVertices = new bool[0];
            } else {
                pass1.PreventSelfIntersections = false;
                pass1.LocalizedSelfIntersectionVertices = null;
            }
            pass1.ReduceToMaxQuadricError(maxQuadricError);
            stats.Pass1Ms = sw.ElapsedMilliseconds;
            stats.FinalCollapseLog = pass1.CollapseLog;
            stats.FinalReducer = pass1;
            if (cancelF != null && cancelF()) {
                stats.FinalSelfIntersections = -1;
                return stats;
            }

            sw.Restart();
            List<Index2i> pairs = findSelfIntersectionPairs(mesh);
            stats.InitialSelfIntersections = pairs.Count;
            stats.FinalSelfIntersections = pairs.Count;
            bool moved = pairs.Count == 0 && partsMoved();
            if (pairs.Count == 0 && moved == false) {
                stats.DetectMs = sw.ElapsedMilliseconds;
                return stats;
            }
            if (baselineSelfIntersections < 0)
                baselineSelfIntersections = findSelfIntersectionPairs(original).Count;
            stats.DetectMs = sw.ElapsedMilliseconds;
            if ((pairs.Count <= baselineSelfIntersections && moved == false) || (cancelF != null && cancelF()))
                return stats;

            // Localized replay rounds from original
            var swReplay = Stopwatch.StartNew();
            bool[] marked = null;
            List<Index2i> lastLog = pass1.CollapseLog;
            List<Vector3d> lastPositions = pass1.CollapsePositions;
            for (int round = 1; round <= maxReplayRounds && moved == false; ++round) {
                if (cancelF != null && cancelF()) {
                    stats.FinalSelfIntersections = -1;
                    break;
                }
                marked = MarkAncestorRegion(original, lastLog, mesh, pairs, marginRings, marked);
                stats.Rounds = round;
                int markedCount = 0;
                for (int i = 0; i < marked.Length; ++i) if (marked[i]) markedCount++;
                stats.MarkedVertices = markedCount;
                stats.MarkedSiVertices = marked;

                mesh.Copy(original);
                Reducer rep = createReducer != null ? createReducer(mesh) : new Reducer(mesh);
                configure?.Invoke(rep);
                rep.CheckSelfIntersections = false;     // (this method checks and repeats itself)
                if (cancelF != null && rep.Progress == null) rep.Progress = new ProgressCancel(cancelF);
                rep.PreventSelfIntersections = true;
                rep.PreventPartJumps = false;
                rep.LocalizedSelfIntersectionVertices = marked;
                rep.RecordCollapseLog = true;
                if (replayLog) {
                    rep.ReplayLog = lastLog;
                    rep.ReplayPositions = lastPositions;
                    rep.ReplayWithout = marked;
                }
                rep.ReduceToMaxQuadricError(maxQuadricError);
                stats.ReplayedCollapses = rep.ReplayedCollapses;
                lastLog = rep.CollapseLog;
                lastPositions = rep.CollapsePositions;
                stats.FinalCollapseLog = lastLog;
                stats.FinalReducer = rep;
                if (cancelF != null && cancelF()) {
                    stats.FinalSelfIntersections = -1;
                    break;
                }

                var swDet = Stopwatch.StartNew();
                pairs = findSelfIntersectionPairs(mesh);
                stats.DetectMs += swDet.ElapsedMilliseconds;
                stats.FinalSelfIntersections = pairs.Count;
                moved = pairs.Count == 0 && partsMoved();
                if (pairs.Count <= baselineSelfIntersections && moved == false) {
                    stats.ReplayMs = swReplay.ElapsedMilliseconds;
                    return stats;
                }
            }

            // Fail-closed fallback: full PreventSelfIntersections reduction
            if (cancelF == null || !cancelF()) {
                stats.UsedFullFallback = true;
                mesh.Copy(original);
                Reducer full = createReducer != null ? createReducer(mesh) : new Reducer(mesh);
                configure?.Invoke(full);
                full.CheckSelfIntersections = false;     // (this method checks and repeats itself)
                if (cancelF != null && full.Progress == null) full.Progress = new ProgressCancel(cancelF);
                full.PreventSelfIntersections = true;
                full.LocalizedSelfIntersectionVertices = null;
                full.RecordCollapseLog = true;
                full.ReduceToMaxQuadricError(maxQuadricError);
                stats.FinalCollapseLog = full.CollapseLog;
                stats.FinalReducer = full;
                if (cancelF != null && cancelF()) {
                    stats.FinalSelfIntersections = -1;
                } else {
                    var swDet = Stopwatch.StartNew();
                    stats.FinalSelfIntersections = findSelfIntersectionPairs(mesh).Count;
                    stats.DetectMs += swDet.ElapsedMilliseconds;
                }
            }
            stats.ReplayMs = swReplay.ElapsedMilliseconds;
            return stats;
        }
	}
}
