// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    // Steiner-point removal in the coarsening rounds
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            static int Prev(int e) => e % 3 == 0 ? e + 2 : e - 1;

            /// <summary> a coarsening round is idle when it removes fewer than ceil(steiner / this) live Steiner vertices (#1990) </summary>
            internal const int IdleRemovalRatio = 1000;

            /// <summary> tests only (per thread): the coarsening rounds the last run started (0 when it did not coarsen) </summary>
            [ThreadStatic] internal static int CoarseningRoundsRunForTests;

            /// <summary> removed &lt; max(1, ceil(steiner / IdleRemovalRatio)), in integers </summary>
            internal static bool IdleRound(int removed, int steiner) => removed == 0 || (long)removed * IdleRemovalRatio < steiner;

            /// <summary> the Steiner vertices still in the mesh (a deleted vertex keeps its index with an empty star) </summary>
            int LiveSteinerCount()
            {
                int n = 0;
                for (int v = firstSteiner; v < k.VertexCount; ++v) {
                    if (v == k.Infinite) continue;
                    foreach (int e in k.Star(v)) { ++n; break; }
                }
                return n;
            }

            bool LockedSeg(int segId)
            {
                if (!anyLocked) return false;
                var srcs = k.Sources[segId];
                for (int i = 0; i < srcs.Count; ++i) if (b.sources[srcs[i]].Locked) return true;
                return false;
            }

            /// <summary>
            /// The frontier of <see cref="QualityMesh2.CoarseningLocalSmoothing"/>: per vertex, one bit per pass (removal, (2,1) move,
            /// smoothing), set while the vertex's neighbourhood changed since that pass last tried it. Every decision of the three passes
            /// reads only the triangles at the vertex and those sharing an edge with them (the (2,1) move: also those of its neighbours),
            /// so a vertex whose bit is clear would be refused again: skipping it changes nothing. The smoothing bit is set only by
            /// removals and (2,1) moves, not by the smoothing's own moves: that is the local smoothing (after the first round, which tries
            /// every vertex). Null when the option is off and on the snap grid (every vertex is tried).
            /// </summary>
            byte[] coarseDirty;
            const byte DirtyReduce = 1, DirtySift = 2, DirtyOdt = 4, DirtyAll = 7;

            /// <summary> v is to be tried by the pass of <paramref name="bit"/> (clears the bit: it is tried now) </summary>
            bool TakeDirty(int v, byte bit)
            {
                if (coarseDirty == null || v >= coarseDirty.Length) return true;
                if ((coarseDirty[v] & bit) == 0) return false;
                coarseDirty[v] &= (byte)~bit;
                return true;
            }

            void MarkDirty(int v, byte bits)
            {
                if (v < 0 || v == k.Infinite) return;
                if (v >= coarseDirty.Length) {
                    int old = coarseDirty.Length;
                    Array.Resize(ref coarseDirty, Math.Max(v + 1, 2 * old));
                    for (int i = old; i < coarseDirty.Length; ++i) coarseDirty[i] = DirtyAll;
                }
                coarseDirty[v] |= bits;
            }

            /// <summary>
            /// Marks the neighbourhood of every triangle slot the kernel wrote since the last call (k.Dirty) and of the star of
            /// <paramref name="moved"/> (a vertex the smoothing moved, or -1): the vertices of those triangles and of the triangles sharing
            /// an edge with them, and their neighbours for the (2,1) move (a pair is tried from its smaller vertex). A smoothing move marks
            /// the removal and the (2,1) move only
            /// </summary>
            void FlushChanges(int moved)
            {
                if (coarseDirty == null) return;
                int vc = k.VertexCount;
                if (coarseStamp.Length < vc) Array.Resize(ref coarseStamp, Math.Max(vc, 2 * coarseStamp.Length));
                int tick = ++coarseStampTick;
                if (tick == 0) { Array.Clear(coarseStamp, 0, coarseStamp.Length); tick = ++coarseStampTick; }
                var stamp = coarseStamp;
                var touched = coarseTouched; touched.Clear();
                void Touch(int u)
                {
                    if ((uint)u < (uint)vc && u != k.Infinite && stamp[u] != tick) {
                        stamp[u] = tick;
                        touched.Add(u);
                    }
                }
                void Around(int t)
                {
                    if (t < 0 || t >= k.TriangleSlots) return;
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        Touch(k.V[e]);
                        int f = k.H[e];
                        if (f >= 0) Touch(k.V[Prev(f)]);
                    }
                }
                foreach (int t in k.Dirty) Around(t);
                k.Dirty.Clear();
                if (moved >= 0) foreach (int e in k.Star(moved)) Around(e / 3);
                byte bits = moved >= 0 && !FrontierOnlyForTests ? (byte)(DirtyReduce | DirtySift) : DirtyAll;
                for (int i = 0; i < touched.Count; ++i) {
                    int v = touched[i];
                    MarkDirty(v, bits);
                    foreach (int e in k.Star(v)) MarkDirty(k.V[Next(e)], DirtySift);
                }
            }

            readonly List<int> coarseTouched = new List<int>(64);
            int[] coarseStamp = new int[0];
            int coarseStampTick;

            /// <summary> tests only (per thread): the frontier with the global smoothing (a smoothing move marks every pass); the result
            /// must be the default's bit for bit </summary>
            [ThreadStatic] internal static bool FrontierOnlyForTests;
            /// <summary> tests only (per thread): the vertices the three passes tried, summed over the runs (also those of
            /// <see cref="QualityMesh2.ReduceSteiner"/> outside the coarsening) </summary>
            [ThreadStatic] internal static long CoarseningTriesForTests;

            /// <summary>
            /// Post-refinement Steiner-point reduction (spec O14): deterministically removes redundant free interior
            /// Steiner vertices when the exact Delaunay retriangulation of their star polygon satisfies every active
            /// minimum-angle, area, non-encroachment, and Delaunay constraint. Disabled when SizeFunction is set.
            /// Uses a deterministic dirty-neighbor frontier after the first pass so total work stays O(V).
            /// </summary>
            int ReduceSteiner()
            {
                int vc = k.VertexCount;
                if (firstSteiner >= vc) return 0;

                var frontier = redListA; frontier.Clear();
                for (int v = firstSteiner; v < vc; ++v)
                    if (v != k.Infinite) frontier.Add(v);
                var nextFrontier = redListB; nextFrontier.Clear();
                if (redInNext.Length < vc) redInNext = new bool[vc];
                var inNext = redInNext;

                int checkedCount = 0, removed = 0;
                while (frontier.Count > 0) {
                    nextFrontier.Clear();
                    redNextFrontier = nextFrontier;
                    if (SpecEnabled(frontier.Count, SpecPassKind.Reduce)) removed += SpecPass(SpecPassKind.Reduce, frontier);
                    else
                        for (int fi = 0; fi < frontier.Count; ++fi) {
                            if ((++checkedCount & 255) == 0) b.cancel.ThrowIfCancellationRequested();
                            int v = frontier[fi];
                            // (with the local smoothing, only the vertices whose neighbourhood changed since their last try, read when they are
                            // reached: a removal before them in this sweep marks them, so the neighbours a removal collects for the next sweep
                            // are marked too, unless a try after the removal cleared the mark with nothing changed since)
                            if (!TakeDirty(v, DirtyReduce)) continue;
                            ++CoarseningTriesForTests;
                            if (RemoveOne(v)) ++removed;
                        }
                    if (nextFrontier.Count == 0) break;
                    nextFrontier.Sort();
                    for (int i = 0; i < nextFrontier.Count; ++i) inNext[nextFrontier[i]] = false;
                    var tmp = frontier; frontier = nextFrontier; nextFrontier = tmp;
                }
                return removed;
            }

            /// <summary> the removal passes cap the star degree of a removed vertex at this </summary>
            const int MaxRemovalDegree = 64;
            readonly List<int> redListA = new List<int>(), redListB = new List<int>(), redNeighbours = new List<int>(32);
            List<int> redNextFrontier;
            bool[] redInNext = new bool[0];

            /// <summary>
            /// The removal of v (spec O14), the serial step: the retriangulation of its star is prepared on the kernel's scratch, checked
            /// against every bound, and made only if it passes; the Steiner neighbours of the removal go to the next sweep. True when v was removed
            /// </summary>
            bool RemoveOne(int v)
            {
                var s = serialWorker.Del;
                if (!k.PrepareDeletion(v, MaxRemovalDegree, s) || !RemovalBoundsOk(s)) return false;
                // Collect boundary ring and immediate opposite vertices whose local neighborhood changed
                var neighbors = redNeighbours; neighbors.Clear();
                for (int bi = 0; bi < s.Degree; ++bi) {
                    int twin = s.Outer[bi];
                    int nt = twin / 3;
                    int rv = k.V[twin];
                    if (rv >= firstSteiner && rv != k.Infinite) neighbors.Add(rv);
                    if (!k.IsGhost(nt)) {
                        int opp = k.V[Prev(twin)];
                        if (opp >= firstSteiner && opp != k.Infinite) neighbors.Add(opp);
                    }
                }
                if (specActive) SpecMarkStar(v);
                k.CommitDeletion(v, s);
                if (specActive) NoteSlotChanges();
                FlushChanges(-1);
                if (specActive) k.Dirty.Clear();
                var inNext = redInNext; var nextFrontier = redNextFrontier;
                for (int ni = 0; ni < neighbors.Count; ++ni) {
                    int u = neighbors[ni];
                    if (!inNext[u]) {
                        inNext[u] = true;
                        nextFrontier.Add(u);
                    }
                }
                return true;
            }

            /// <summary> the prepared removal (<see cref="DelaunayKernel2.PrepareDeletion"/>) meets every bound: reads the kernel and the scratch only </summary>
            bool RemovalBoundsOk(DelaunayKernel2.DeletionScratch s)
            {
                int tag = s.Tag, m = s.M;
                var tV = s.TV; var tH = s.TH; var outer = s.Outer; var outerSeg = s.OuterSeg;
                if (tag < 0) return false;
                double? regionMaxArea = options.MaxArea;
                if (tag > 0) {
                    var ra = b.input.Regions[tag - 1].MaxArea;
                    if (ra != null) regionMaxArea = regionMaxArea == null ? ra : Math.Min(regionMaxArea.Value, ra.Value);
                }
                for (int i = 0; i < m; ++i) {
                    int a = tV[3 * i], c = tV[3 * i + 1], d = tV[3 * i + 2];
                    var pa = k.Point(a); var pc = k.Point(c); var pd = k.Point(d);
                    if (!NewTriangleWithinBounds(pa, pc, pd, regionMaxArea, out _)) return false;

                    for (int j = 0; j < 3; ++j) {
                        int lh = tH[3 * i + j];
                        if (lh >= 0) continue;
                        int bi = -lh - 1;
                        int twin = outer[bi];
                        int nt = twin / 3;
                        int segId = outerSeg[bi];
                        int u = tV[3 * i + j];
                        int w = tV[3 * i + (j + 1) % 3];
                        int apex = tV[3 * i + (j + 2) % 3];
                        var pu = k.Point(u); var pw = k.Point(w); var pApex = k.Point(apex);
                        if (segId < 0) {
                            if (!k.IsGhost(nt)) {
                                int opp = k.V[Prev(twin)];
                                if (ExactPredicates.InCircle(pu, pw, pApex, k.Point(opp)) > 0) return false;
                            }
                        } else {
                            if (!LockedSeg(segId) && EncroachesOn(pu, pw, pApex)) return false;
                            if (options.Conforming && !k.IsGhost(nt)) {
                                int opp = k.V[Prev(twin)];
                                if (ExactPredicates.InCircle(pu, pw, pApex, k.Point(opp)) > 0) return false;
                            }
                        }
                    }
                }
                return true;
            }
        }
    }
}
