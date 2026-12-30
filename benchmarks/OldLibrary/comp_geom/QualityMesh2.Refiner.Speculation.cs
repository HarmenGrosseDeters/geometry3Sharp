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
    // speculative parallel evaluation of the coarsening passes
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            // ------------------------------------------------------------ speculative parallel passes

            /// <summary> the vertices consecutive tries are evaluated for at once on the parallel path </summary>
            internal const int SpecBlock = 256;
            /// <summary> the parallel passes start above this many Steiner vertices (a worker team costs more below) </summary>
            internal const int SpecMinVertices = 4000;
            /// <summary> tests only (per thread): the vertex threshold of the parallel passes instead of <see cref="SpecMinVertices"/> </summary>
            [ThreadStatic] internal static int? SpecMinVerticesForTests;
            /// <summary> tests only (per thread): the passes that may run speculatively, one bit per <see cref="SpecPassKind"/> (null: all) </summary>
            [ThreadStatic] internal static int? SpecPassesForTests;
            /// <summary> tests only (per thread): called on the caller's thread before each block of the parallel passes </summary>
            [ThreadStatic] internal static Action SpecBlockForTests;
            /// <summary> tests only (per thread): per pass (index 3 * kind): the speculative tries that were used, [+1] the ones invalidated by an
            /// earlier commit of the same block (and tried again serially), [+2] the used ones that found a move; summed over the runs </summary>
            [ThreadStatic] static long[] specCountsForTests;
            internal static long[] SpecCountsForTests => specCountsForTests ?? (specCountsForTests = new long[9]);

            internal enum SpecPassKind { Reduce = 0, Sift = 1, Odt = 2 }

            /// <summary> the worker threads of the passes: <see cref="QualityMesh2.CoarseningMaxThreads"/>, by default the processor count up to 8 (1 on a thread pool thread) </summary>
            int CoarseningThreads()
            {
                int n = options.CoarseningMaxThreads;
                if (n > 0) return n;
                if (gParallel.SerialOnThisThread || System.Threading.Thread.CurrentThread.IsThreadPoolThread) return 1;
                return Math.Min(8, Environment.ProcessorCount);
            }

            /// <summary> true while the coarsening rounds run (the passes may be speculative then, and only then) </summary>
            bool coarsening;
            int specThreads;

            /// <summary> a pass over <paramref name="count"/> vertices runs speculatively: coarsening, not on the snap grid, large enough, more than one thread </summary>
            bool SpecEnabled(int count, SpecPassKind kind)
            {
                if (!coarsening || grid != null || count < (SpecMinVerticesForTests ?? SpecMinVertices)) return false;
                if (SpecPassesForTests != null && (SpecPassesForTests.Value & (1 << (int)kind)) == 0) return false;
                if (specThreads == 0) specThreads = CoarseningThreads();
                return specThreads > 1;
            }

            /// <summary> the buffers of one thread of the passes (the serial path has its own: <see cref="serialWorker"/>) </summary>
            sealed class SpecWorker
            {
                // the (2,1) move
                internal readonly List<int> Ring = new List<int>(), Nbrs = new List<int>();
                internal readonly List<Vector2d> Cands = new List<Vector2d>();
                internal readonly SiftPocketScratch Pocket = new SiftPocketScratch();
                // the removal
                internal readonly DelaunayKernel2.DeletionScratch Del = new DelaunayKernel2.DeletionScratch();
                // the smoothing
                internal readonly List<int> OdtStar = new List<int>(16);
                internal readonly List<(double ux, double uy, double wx, double wy)> OdtOff = new List<(double, double, double, double)>(16);
                // the vertices whose triangles the evaluation in progress read (its own vertex, and for the (2,1) move the neighbours it tried)
                internal List<int> Reads;
            }

            readonly SpecWorker serialWorker = new SpecWorker();

            /// <summary> the outcome of the speculative evaluation of one vertex: 0 not evaluated, 1 nothing to try (not free), 2 every try failed, 3 a move was found </summary>
            const byte SpecNone = 0, SpecSkip = 1, SpecFailed = 2, SpecMove = 3;

            WorkerTeam specTeam;
            SpecWorker[] specWorkers;
            byte[] specStatus; int[] specMoveW, specMoveE; Vector2d[] specCand; List<int>[] specReads;
            Action<int, int> specBody;
            int specFirst; SpecPassKind specKind; List<int> specFrontier;

            /// <summary> per vertex: the block stamp of the last commit that changed it (changes since the snapshot of the block); the stamp never repeats in a run </summary>
            int[] specChanged = new int[0];
            int specStamp;
            /// <summary> a speculative pass is running (commits record what they change); <see cref="specAny"/>: one did in this block </summary>
            bool specActive, specAny;

            void SpecMark(int v)
            {
                if (v < 0 || v == k.Infinite) return;
                if (v >= specChanged.Length) Array.Resize(ref specChanged, Math.Max(v + 1, 2 * specChanged.Length));
                specChanged[v] = specStamp;
                specAny = true;
            }

            /// <summary>
            /// Marks as changed every vertex a speculative evaluation could have read through the triangle t: the vertices of t (the
            /// evaluations read the triangles at their vertices) and those of the three triangles across its edges (they read the apex
            /// across an edge of a triangle at their vertex). An evaluation of a vertex reads exactly the vertices of the triangles at it
            /// and the apexes across their edges (<see cref="SpecEvaluate"/> records the vertices it started from), so it read t, or
            /// what lies across an edge of t, only if its vertex is marked here
            /// </summary>
            void SpecMarkNear(int t)
            {
                if (t < 0 || t >= k.TriangleSlots) return;
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * t + j;
                    SpecMark(k.V[e]);
                    int f = k.H[e];
                    if (f >= 0) { int n3 = f / 3 * 3; SpecMark(k.V[n3]); SpecMark(k.V[n3 + 1]); SpecMark(k.V[n3 + 2]); }
                }
            }

            /// <summary> <see cref="SpecMarkNear"/> for every triangle at u (before a commit changes them) </summary>
            void SpecMarkStar(int u)
            {
                foreach (int e in k.Star(u)) SpecMarkNear(e / 3);
            }

            /// <summary> after a commit: <see cref="SpecMarkNear"/> for every triangle slot the kernel wrote since the last flush (k.Dirty) </summary>
            void NoteSlotChanges()
            {
                foreach (int t in k.Dirty) SpecMarkNear(t);
            }

            /// <summary> adds to the read set of the evaluation in progress the vertex u whose triangles it reads </summary>
            static void SpecRead(SpecWorker w, int u) => w.Reads.Add(u);

            /// <summary> a commit of this block changed a vertex the evaluation read </summary>
            bool SpecReadsChanged(List<int> reads)
            {
                var ch = specChanged; int stamp = specStamp;
                for (int r = 0; r < reads.Count; ++r) { int u = reads[r]; if ((uint)u < (uint)ch.Length && ch[u] == stamp) return true; }
                return false;
            }

            void SpecSetUp()
            {
                if (specTeam != null) return;
                int threads = specThreads == 0 ? (specThreads = CoarseningThreads()) : specThreads;
                specTeam = new WorkerTeam(Math.Min(threads, SpecBlock));
                specWorkers = new SpecWorker[specTeam.Threads];
                for (int i = 0; i < specWorkers.Length; ++i) specWorkers[i] = new SpecWorker();
                specStatus = new byte[SpecBlock]; specMoveW = new int[SpecBlock]; specMoveE = new int[SpecBlock]; specCand = new Vector2d[SpecBlock];
                specReads = new List<int>[SpecBlock];
                for (int i = 0; i < SpecBlock; ++i) specReads[i] = new List<int>(64);
                specBody = SpecEvaluate;
            }

            void SpecTearDown()
            {
                specTeam?.Dispose(); specTeam = null; specWorkers = null;
                specActive = false; coarsening = false;
            }

            static byte DirtyBitOf(SpecPassKind kind) => kind == SpecPassKind.Reduce ? DirtyReduce : kind == SpecPassKind.Sift ? DirtySift : DirtyOdt;

            /// <summary> the evaluation of item i of the block on the unchanged mesh, on the thread's own buffers (the body of the team's loop) </summary>
            void SpecEvaluate(int i, int wid)
            {
                int j = specFirst + i;
                int v = specFrontier != null ? specFrontier[j] : firstSteiner + j;
                // (a vertex the frontier will not take is not evaluated; a bit set after the snapshot takes the serial code)
                if (v == k.Infinite || (coarseDirty != null && v < coarseDirty.Length && (coarseDirty[v] & DirtyBitOf(specKind)) == 0)) { specStatus[i] = SpecNone; return; }
                var w = specWorkers[wid];
                w.Reads = specReads[i]; w.Reads.Clear();
                switch (specKind) {
                    case SpecPassKind.Sift:
                        specStatus[i] = SiftSpeculate(v, w, out specMoveW[i], out specMoveE[i]);
                        break;
                    case SpecPassKind.Reduce:
                        SpecRead(w, v);
                        specStatus[i] = k.PrepareDeletion(v, MaxRemovalDegree, w.Del) && RemovalBoundsOk(w.Del) ? SpecMove : SpecFailed;
                        break;
                    default:
                        SpecRead(w, v);
                        specStatus[i] = OdtEvaluate(v, w, out specCand[i]);
                        break;
                }
            }

            /// <summary>
            /// The tries of v on the unchanged mesh (the body of <see cref="SiftVertex"/> without the commit), and in the worker's read set
            /// the vertices of every triangle it read (those at v and at each neighbour w &gt; v, and the apexes across their edges)
            /// </summary>
            byte SiftSpeculate(int v, SpecWorker s, out int moveW, out int moveE)
            {
                moveW = -1; moveE = -1;
                SpecRead(s, v);
                var nbrs = s.Nbrs;
                if (!CollectFreeStarEdges(v, nbrs)) return SpecSkip;
                for (int ni = 0; ni < nbrs.Count; ++ni) {
                    int eVW = nbrs[ni];
                    int w = k.V[Next(eVW)];
                    if (w <= v) continue;
                    SpecRead(s, w);
                    if (EvaluateSift(v, w, eVW, s.Ring, s.Cands, s.Pocket, out _, out _, out _)) { moveW = w; moveE = eVW; return SpecMove; }
                }
                return SpecFailed;
            }

            /// <summary>
            /// A pass of the coarsening with speculative parallel evaluation and a serial commit in the serial order (the frontier's
            /// order for the removal, the vertex-index order for the (2,1) move and the smoothing). A block of consecutive vertices is evaluated
            /// at once on the unchanged mesh (the evaluations are read-only: <see cref="EvaluateSift"/>, <see cref="DelaunayKernel2.PrepareDeletion"/>,
            /// <see cref="OdtEvaluate"/>); then the block is visited in order exactly as the serial pass does. A speculative result stands
            /// when no vertex it read was changed by a commit earlier in the block (<see cref="NoteSlotChanges"/>): a try with no move
            /// is skipped, a smoothing step is made as evaluated, any other vertex takes the serial code. The mesh is the serial
            /// pass's, bit for bit, for every team size. Returns what the serial pass returns (removals, sifts, moves)
            /// </summary>
            int SpecPass(SpecPassKind kind, List<int> frontier)
            {
                SpecSetUp();
                bool ownDirty = k.Dirty == null;
                if (ownDirty) k.Dirty = new List<int>();
                specActive = true; specKind = kind; specFrontier = frontier;
                var counts = SpecCountsForTests; int ci = 3 * (int)kind;
                byte bit = DirtyBitOf(kind);
                try {
                    int result = 0, checkedCount = 0;
                    for (int lo = 0; ;) {
                        if (siftAborted) return result;
                        int total = frontier != null ? frontier.Count : k.VertexCount - firstSteiner;
                        if (lo >= total) break;
                        int n = Math.Min(SpecBlock, total - lo);
                        specFirst = lo;
                        ++specStamp; specAny = false;
                        SpecBlockForTests?.Invoke();
                        specTeam.For(n, specBody);
                        b.cancel.ThrowIfCancellationRequested();
                        for (int i = 0; i < n; ++i) {
                            int v = frontier != null ? frontier[lo + i] : firstSteiner + lo + i;
                            if ((++checkedCount & 255) == 0) b.cancel.ThrowIfCancellationRequested();
                            if (siftAborted) return result;
                            if (v == k.Infinite || !TakeDirty(v, bit)) continue;
                            ++CoarseningTriesForTests;
                            bool valid = false; byte st = specStatus[i];
                            if (st != SpecNone) {
                                valid = !specAny || !SpecReadsChanged(specReads[i]);
                                if (valid) {
                                    ++counts[ci];
                                    if (st != SpecMove) continue;
                                    ++counts[ci + 2];
                                } else ++counts[ci + 1];
                            }
                            switch (kind) {
                                case SpecPassKind.Reduce: if (RemoveOne(v)) ++result; break;
                                case SpecPassKind.Sift:
                                    if (valid) {
                                        if (TrySift(v, specMoveW[i], specMoveE[i], siftRing, siftCandidates, serialWorker.Pocket)) {
                                            NoteSlotChanges();
                                            FlushChanges(-1);
                                            k.Dirty.Clear();
                                            ++result;
                                        }
                                    } else if (SiftVertex(v)) ++result;
                                    break;
                                default:
                                    if (valid) { OdtApply(v, specCand[i]); ++result; }
                                    else if (OdtTry(v)) ++result;
                                    break;
                            }
                        }
                        lo += n;
                    }
                    return result;
                } finally {
                    specActive = false; specFrontier = null;
                    if (ownDirty) k.Dirty = null;
                }
            }
        }
    }
}
