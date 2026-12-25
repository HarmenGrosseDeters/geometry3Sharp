// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using g3;
using g3.CoreMathPort;

// Tetrahedralization: the Delaunay refiner
namespace gs
{
    public partial class MeshTetrahedralization
    {
        internal struct RefinerWorkStats
        {
            public long QueuePushesInit, QueuePushesAccept, QueuePops, QueueStale, QueueNotBad, QueueSplits;
            public long TryInsertCalls, TryInsertNaN;
            public long InsertOutside, InsertTooClose, InsertFailed, InsertInserted;
            public long UndosSurface, UndosSliver, UndoCalls, ReinsertBestCalls;
            public long AcceptedCenter, AcceptedRing, CenterTrials, RingTrials;
            public long LocateCalls, LocateStepsTotal, LocateStepsMax, LocateFallbackScans;
            public long CavityCalls, CavitySizeTotal, CavitySizeMax, CavityStarGrows, BoundaryFacetsTotal, InSphereCallsTotal;
            public long CavSizeSurface, CavSizeSliverUndo, CavSizeAccepted, CavSizeOther;
            public long PeelCalls, PeelSweepPasses, PeelSweepCellsVisited;
        }

        /// <summary>
        /// The refinement of the inside cells (label 1) of a Delaunay3 whose inside / outside facets are the surface. The surface is
        /// never changed: a point is kept only if every cell its insertion removes is inside (then no surface facet is in the
        /// cavity's interior, so all of them stay facets, and the new cells are inside); otherwise the insertion is undone.
        /// Labels are exact, so this test is exact.
        /// </summary>
        internal sealed class Refiner
        {
            readonly Delaunay3 dt;
            readonly double floor, rho, size, sliver;
            readonly int maxPoints;
            readonly Func<bool> cancel;
            readonly Queue<(int cell, int stamp)> tetQueue = new Queue<(int, int)>();
            internal readonly Dictionary<string, long> Counts = new Dictionary<string, long>();
            readonly List<int> removed = new List<int>(), added = new List<int>();
            int inserted;
            readonly int firstSteiner;
            /// <summary> stop after this many trial insertions (the work bound); infinity = none </summary>
            internal double TrialLimit = double.PositiveInfinity;
            internal bool WorkLimitHit;
            /// <summary> size control: the wanted edge length at a point (null = none), its lower clamp MinSize; see MeshTetrahedralization.SizeFunction </summary>
            internal SizeField SizeAt;
            internal double MinSize;
            internal long InvalidTets;
            /// <summary> trial insertions a point inserted for the size alone adds to the work bound (like a wrap vertex); 0 = none </summary>
            internal double TrialsPerSizeSplit;
            // the trials of points inserted for the size alone follow the volume (bounded by the packing, the floor, and MaxSteinerPoints); each such point
            // raises the work bound by TrialsPerSizeSplit, as a wrap vertex does (measured: at most 10 trials per such point)
            long sizeSplits;
            bool sizeCause;
            // a tet is too large if its circumradius exceeds 0.75 h. The regular tet of edge h has circumradius 0.612 h, but the refined tets are not regular:
            // measured: the mean edge of the result is 0.81 h with 0.612 and about h with 0.75, which gives the count volume / (0.12 h^3) within a factor 1.5
            const double RegularCircumradius = 0.75;

            internal bool UseFastPreview = true;
            internal int MaxThreads = 0;
            internal RefinerWorkStats WorkStats { get { return stats; } }
            RefinerWorkStats stats;
            FloorVertexGrid floorGrid;
            WorkerTeam workerTeam;
            Delaunay3.PreviewScratch[] workerScratches;
            RingEvalResult[] ringResults;
            List<int>[] ringCavities;

            struct RingEvalResult
            {
                public bool IsNaN;
                public Delaunay3.PreviewStatus Status;
                public double MinDihedral;
                public int C0;
                public uint RngAfter;
                public int WalkSteps, CavitySize, BoundarySize, StarGrows, InSphereCalls;
                public bool LocateFallback;
            }

            sealed class FloorVertexGrid
            {
                struct Slot { public int X, Y, Z, Head; }
                readonly Delaunay3 dt;
                readonly Vector3d origin;
                readonly int exp;
                Slot[] slots;
                int mask;
                int occupied;
                int[] nextVertex;

                FloorVertexGrid(Delaunay3 dt, Vector3d origin, int exp, int initialVertices)
                {
                    this.dt = dt;
                    this.origin = origin;
                    this.exp = exp;
                    int cap = 64;
                    while (cap < 2 * initialVertices) cap <<= 1;
                    slots = new Slot[cap];
                    for (int i = 0; i < cap; ++i) slots[i].Head = -1;
                    mask = cap - 1;
                    nextVertex = new int[Math.Max(64, initialVertices * 2)];
                }

                static int Pow2Exp(double v)
                {
                    long bits = BitConverter.DoubleToInt64Bits(v);
                    int biased = (int)((bits >> 52) & 0x7FFL);
                    if (biased != 0) return biased - 1023;
                    long sbits = BitConverter.DoubleToInt64Bits(v * 18014398509481984.0); // 2^54
                    return (int)((sbits >> 52) & 0x7FFL) - 1023 - 54;
                }

                public static FloorVertexGrid TryCreate(Delaunay3 dt, double floor)
                {
                    if (!(floor > 0) || double.IsInfinity(floor)) return null;
                    Vector3d origin = dt.Box.Min;
                    Vector3d span = dt.Box.Max - origin;
                    if (!span.IsFinite) return null;
                    int exp = Pow2Exp(floor) + 2;
                    double maxCells = ExactPoint3.ScaleB(span.MaxAbs, -exp);
                    if (!(maxCells >= 0 && maxCells < 5e8)) return null;
                    int nv = dt.VertexCount;
                    var g = new FloorVertexGrid(dt, origin, exp, nv);
                    for (int v = 0; v < nv; ++v) g.Add(v, dt.GetVertex(v));
                    return g;
                }

                static int Hash(int x, int y, int z)
                {
                    unchecked { return (x * 73856093) ^ (y * 19349663) ^ (z * 83492791); }
                }

                void CellOf(Vector3d p, out int gx, out int gy, out int gz)
                {
                    gx = (int)Math.Floor(ExactPoint3.ScaleB(p.x - origin.x, -exp));
                    gy = (int)Math.Floor(ExactPoint3.ScaleB(p.y - origin.y, -exp));
                    gz = (int)Math.Floor(ExactPoint3.ScaleB(p.z - origin.z, -exp));
                }

                void Grow()
                {
                    Slot[] old = slots;
                    int cap = old.Length * 2;
                    slots = new Slot[cap];
                    for (int i = 0; i < cap; ++i) slots[i].Head = -1;
                    mask = cap - 1;
                    for (int i = 0; i < old.Length; ++i) {
                        if (old[i].Head < 0) continue;
                        int idx = Hash(old[i].X, old[i].Y, old[i].Z) & mask;
                        while (slots[idx].Head >= 0) idx = (idx + 1) & mask;
                        slots[idx] = old[i];
                    }
                }

                public void Add(int vid, Vector3d p)
                {
                    if (vid >= nextVertex.Length) Array.Resize(ref nextVertex, Math.Max(vid + 1, nextVertex.Length * 2));
                    CellOf(p, out int gx, out int gy, out int gz);
                    if (2 * (occupied + 1) > slots.Length) Grow();
                    int idx = Hash(gx, gy, gz) & mask;
                    while (true) {
                        int head = slots[idx].Head;
                        if (head < 0) {
                            slots[idx].X = gx; slots[idx].Y = gy; slots[idx].Z = gz; slots[idx].Head = vid;
                            nextVertex[vid] = -1;
                            occupied++;
                            return;
                        }
                        if (slots[idx].X == gx && slots[idx].Y == gy && slots[idx].Z == gz) {
                            nextVertex[vid] = head;
                            slots[idx].Head = vid;
                            return;
                        }
                        idx = (idx + 1) & mask;
                    }
                }

                public bool HasVertexWithin(Vector3d p, double minSep)
                {
                    if (!(p.x > dt.Box.Min.x && p.x < dt.Box.Max.x && p.y > dt.Box.Min.y && p.y < dt.Box.Max.y && p.z > dt.Box.Min.z && p.z < dt.Box.Max.z))
                        return false;
                    CellOf(p, out int gx, out int gy, out int gz);
                    for (int dx = -1; dx <= 1; ++dx) {
                        int cx = gx + dx;
                        for (int dy = -1; dy <= 1; ++dy) {
                            int cy = gy + dy;
                            for (int dz = -1; dz <= 1; ++dz) {
                                int cz = gz + dz;
                                int idx = Hash(cx, cy, cz) & mask;
                                while (true) {
                                    int head = slots[idx].Head;
                                    if (head < 0) break;
                                    if (slots[idx].X == cx && slots[idx].Y == cy && slots[idx].Z == cz) {
                                        for (int v = head; v >= 0; v = nextVertex[v])
                                            if (Delaunay3.WithinSeparation(dt.GetVertex(v), p, minSep))
                                                return true;
                                        break;
                                    }
                                    idx = (idx + 1) & mask;
                                }
                            }
                        }
                    }
                    return false;
                }
            }

            internal Refiner(Delaunay3 dt, double floor, double rho, double size, double sliver, int maxPoints, Func<bool> cancel)
            {
                this.dt = dt; this.floor = floor; this.rho = rho; this.size = size; this.sliver = sliver; this.maxPoints = maxPoints;
                this.cancel = cancel ?? (() => false);
                firstSteiner = dt.VertexCount;
                foreach (string k in new[] { "tet_splits", "refused_floor", "refused_surface", "trial_insertions", "sliver_free_choice", "peeled", "peeled_in_sweep", "peel_refused_input", "peel_refused_edge" })
                    Counts[k] = 0;
                foreach (int c in dt.CellIndices())
                    if (dt.CellLabel(c) == 1) { tetQueue.Enqueue((c, dt.CellStamp(c))); stats.QueuePushesInit++; }
            }

            void inc(string k) { Counts[k] = Counts[k] + 1; }

            internal TetStatus Run()
            {
                if (UseFastPreview && dt.SymbolicPerturbation)
                    UseFastPreview = false;
                if (UseFastPreview) {
                    if (floor > 0 && !double.IsInfinity(floor))
                        floorGrid = FloorVertexGrid.TryCreate(dt, floor);
                    int ringCount = Rings.Length * Directions.Length;
                    int threads = (sliver > 0 && tetQueue.Count > 0)
                        ? Math.Min(AlphaWrapVertexRounds.ResolveThreads(MaxThreads), ringCount)
                        : 1;
                    workerScratches = new Delaunay3.PreviewScratch[threads];
                    for (int i = 0; i < threads; ++i)
                        workerScratches[i] = new Delaunay3.PreviewScratch();
                    if (threads > 1) {
                        ringResults = new RingEvalResult[ringCount];
                        ringCavities = new List<int>[ringCount];
                        for (int i = 0; i < ringCount; ++i)
                            ringCavities[i] = new List<int>(128);
                        workerTeam = new WorkerTeam(threads);
                    }
                }
                try {
                    while (tetQueue.Count > 0) {
                        if (cancel()) return TetStatus.Cancelled;
                        if (inserted >= maxPoints) return TetStatus.PointLimitReached;
                        if (Counts["trial_insertions"] >= TrialLimit + TrialsPerSizeSplit * sizeSplits) { WorkLimitHit = true; return TetStatus.PointLimitReached; }
                        var (c, st) = tetQueue.Dequeue();
                        stats.QueuePops++;
                        if (!dt.IsCell(c) || dt.CellStamp(c) != st || dt.CellLabel(c) != 1) { stats.QueueStale++; continue; }
                        if (!is_bad(c)) { stats.QueueNotBad++; continue; }
                        stats.QueueSplits++;
                        split_tet(c);
                    }
                    if (Input != null)
                        peel_sweep();
                    return cancel() ? TetStatus.Cancelled : TetStatus.Success;
                } finally {
                    workerTeam?.Dispose();
                    workerTeam = null;
                }
            }

            internal bool is_bad(int c) { return shape_bad(c) || field_bad(c); }

            // the wanted size at point p: false = no size here (no valid source); clamped = raised to MinSize
            bool wanted_size(Vector3d p, out double h, out bool clamped, out bool invalid)
            {
                h = SizeAt(p, out invalid);                  // invalid: SizeFunction gave no usable value here (counted even if another source gives a size)
                clamped = false;
                if (!(h > 0) || double.IsPositiveInfinity(h)) return false;       // no valid source
                if (h < MinSize) { clamped = true; h = MinSize; }
                return true;
            }

            // the circumradius of the tet exceeds 0.75 times the wanted edge length at its centroid
            bool field_bad(int c)
            {
                if (SizeAt == null) return false;
                Index4i t = dt.GetCell(c);
                Vector3d a = dt.GetVertex(t.a), b = dt.GetVertex(t.b), d = dt.GetVertex(t.c), e = dt.GetVertex(t.d);
                if (!wanted_size((a + b + d + e) * 0.25, out double h, out _, out _)) return false;
                double R = Delaunay3.Circumcenter(a, b, d, e).Distance(a);       // not squared: lim * lim would underflow for inputs of 1e-160 and below
                return !(R <= RegularCircumradius * h);
            }

            internal void CountClamped()
            {
                long n = 0, bad = 0;
                foreach (int c in dt.CellIndices()) {
                    if (dt.CellLabel(c) != 1) continue;
                    Index4i t = dt.GetCell(c);
                    wanted_size((dt.GetVertex(t.a) + dt.GetVertex(t.b) + dt.GetVertex(t.c) + dt.GetVertex(t.d)) * 0.25, out _, out bool clamped, out bool invalid);
                    if (clamped) n++;
                    if (invalid) bad++;
                }
                if (n > 0) Counts["size_clamped_tets"] = n;          // only then: a size that never applied leaves the counts as they are
                InvalidTets = bad;
            }

            // the shape criteria (radius-edge, dihedral, degenerate) and the fixed circumradius bound
            internal bool shape_bad(int c)
            {
                Index4i t = dt.GetCell(c);
                Vector3d a = dt.GetVertex(t.a), b = dt.GetVertex(t.b), d = dt.GetVertex(t.c), e = dt.GetVertex(t.d);
                if (!TetMeshQuality.Measure(a, b, d, e, out double re, out double mind, out _)) return true;   // degenerate
                if (!(re <= rho)) return true;
                if (sliver > 0 && mind < sliver) return true;
                if (size > 0) {
                    Vector3d cc = Delaunay3.Circumcenter(a, b, d, e);
                    if (!(cc.DistanceSquared(a) <= size * size)) return true;
                }
                return false;
            }

            // fixed candidate directions (6 axes, 8 diagonals): no random numbers, so the result is deterministic and scales by 2^k
            static readonly Vector3d[] Directions = make_directions();
            static Vector3d[] make_directions()
            {
                var l = new List<Vector3d>();
                for (int i = 0; i < 3; ++i) for (int sgn = -1; sgn <= 1; sgn += 2) { var v = Vector3d.Zero; v[i] = sgn; l.Add(v); }
                double k = 1 / Math.Sqrt(3);
                for (int m = 0; m < 8; ++m) l.Add(new Vector3d((m & 1) != 0 ? k : -k, (m & 2) != 0 ? k : -k, (m & 4) != 0 ? k : -k));
                return l.ToArray();
            }
            static readonly double[] Rings = { 0.3, 0.6 };

            readonly List<Vector3d> candidates = new List<Vector3d>();

            // the smallest dihedral angle of the cells added by the last insertion
            double added_min_dihedral()
            {
                double q = 180;
                foreach (int nc in added) {
                    Index4i t = dt.GetCell(nc);
                    if (!TetMeshQuality.Measure(dt.GetVertex(t.a), dt.GetVertex(t.b), dt.GetVertex(t.c), dt.GetVertex(t.d), out _, out double mind, out _))
                        return 0;
                    q = Math.Min(q, mind);
                }
                return q;
            }

            // tentative insertion (legacy path): Inserted and every removed cell inside (else undone); the new cells stay
            bool try_insert(Vector3d p, int hint, out bool surface, bool isRing, out int cavSize)
            {
                surface = false;
                cavSize = 0;
                stats.TryInsertCalls++;
                if (isRing) stats.RingTrials++; else stats.CenterTrials++;
                if (double.IsNaN(p.x) || double.IsNaN(p.y) || double.IsNaN(p.z)) { stats.TryInsertNaN++; return false; }
                removed.Clear(); added.Clear();
                Delaunay3.InsertResult res = dt.Insert(p, hint, floor, out _, removed, added);
                int walkSteps = dt.LastWalkSteps;
                cavSize = dt.LastCavitySize;
                if (walkSteps > 0) {
                    stats.LocateCalls++;
                    stats.LocateStepsTotal += walkSteps;
                    if (walkSteps > stats.LocateStepsMax) stats.LocateStepsMax = walkSteps;
                    if (dt.LastLocateFallback) stats.LocateFallbackScans++;
                }
                if (cavSize > 0) {
                    stats.CavityCalls++;
                    stats.CavitySizeTotal += cavSize;
                    if (cavSize > stats.CavitySizeMax) stats.CavitySizeMax = cavSize;
                    stats.CavityStarGrows += dt.LastStarGrows;
                    stats.BoundaryFacetsTotal += dt.LastBoundarySize;
                }
                stats.InSphereCallsTotal += dt.LastInSphereCalls;
                if (res != Delaunay3.InsertResult.Inserted) {
                    stats.CavSizeOther += cavSize;
                    if (res == Delaunay3.InsertResult.Outside) stats.InsertOutside++;
                    else if (res == Delaunay3.InsertResult.TooClose) stats.InsertTooClose++;
                    else stats.InsertFailed++;
                    return false;
                }
                stats.InsertInserted++;
                Counts["trial_insertions"]++;
                foreach (int k in removed)        // dead, but their labels stay until the ids are reused
                    if (dt.CellLabel(k) != 1) {
                        dt.UndoLastInsert();
                        stats.UndoCalls++;
                        stats.UndosSurface++;
                        stats.CavSizeSurface += cavSize;
                        surface = true;
                        return false;
                    }
                return true;
            }

            void record_preview_stats(Delaunay3.PreviewStatus res, int walkSteps, int cavSize, int bndSize, int starGrows, int inSphereCalls, bool locateFallback)
            {
                if (walkSteps > 0) {
                    stats.LocateCalls++;
                    stats.LocateStepsTotal += walkSteps;
                    if (walkSteps > stats.LocateStepsMax) stats.LocateStepsMax = walkSteps;
                    if (locateFallback) stats.LocateFallbackScans++;
                }
                if (cavSize > 0) {
                    stats.CavityCalls++;
                    stats.CavitySizeTotal += cavSize;
                    if (cavSize > stats.CavitySizeMax) stats.CavitySizeMax = cavSize;
                    stats.CavityStarGrows += starGrows;
                    stats.BoundaryFacetsTotal += bndSize;
                }
                stats.InSphereCallsTotal += inSphereCalls;
                if (res == Delaunay3.PreviewStatus.Outside) {
                    stats.InsertOutside++;
                    stats.CavSizeOther += cavSize;
                } else if (res == Delaunay3.PreviewStatus.TooClose) {
                    stats.InsertTooClose++;
                    stats.CavSizeOther += cavSize;
                } else if (res == Delaunay3.PreviewStatus.Failed) {
                    stats.InsertFailed++;
                    stats.CavSizeOther += cavSize;
                } else {
                    stats.InsertInserted++;
                    Counts["trial_insertions"]++;
                    if (res == Delaunay3.PreviewStatus.SurfaceEncroached) {
                        stats.UndosSurface++;
                        stats.CavSizeSurface += cavSize;
                    } else if (res == Delaunay3.PreviewStatus.DihedralBelowAbort) {
                        stats.UndosSliver++;
                        stats.CavSizeSliverUndo += cavSize;
                    }
                }
            }

            bool allow_early_abort(Vector3d p)
            {
                if (floorGrid != null) return !floorGrid.HasVertexWithin(p, floor);
                return !(floor > 0);
            }

            readonly List<(int k, double ub, int c0)> pass2 = new List<(int, double, int)>(32);
            readonly List<int> bestCavity = new List<int>(256);

            void save_best_cavity(List<int> src)
            {
                bestCavity.Clear();
                bestCavity.AddRange(src);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static bool Pass2CanSkipSerial(int best, double bestQ, int k, double ub)
                => best >= 0 && (ub < bestQ || (ub == bestQ && k > best));

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static bool Pass2SerialAbortStrictLess(int best, int k)
                => best >= 0 && k < best;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static bool Pass2CanSkipParallel(double curBest, double ub)
                => ub < curBest;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static bool Pass2BeatsBest(int best, double bestQ, int k, double q)
                => best < 0 || q > bestQ || (q == bestQ && k < best);

            internal static int Pass2SortCompare((int k, double ub, int c0) a, (int k, double ub, int c0) b)
            {
                int cmp = b.ub.CompareTo(a.ub);
                return cmp != 0 ? cmp : a.k.CompareTo(b.k);
            }

            void split_tet_fast(int c)
            {
                sizeCause = SizeAt != null && !shape_bad(c);
                Index4i t = dt.GetCell(c);
                Vector3d cc = dt.Circumcenter(c);
                double R = cc.Distance(dt.GetVertex(t.a));
                int best = -1; double bestQ = -1; bool anySurface = false;
                candidates.Clear();
                candidates.Add(cc);
                pass2.Clear();
                bestCavity.Clear();

                // k == 0 (circumcentre): evaluate serially without dihedral abort so surface encroachment is decided
                // exactly and bestQ is initialized.
                Delaunay3.PreviewScratch sc0 = workerScratches[0];
                int noStop = int.MaxValue;
                long noSharedBest = BitConverter.DoubleToInt64Bits(-1.0);
                {
                    stats.TryInsertCalls++;
                    stats.CenterTrials++;
                    bool surface = false;
                    Delaunay3.PreviewStatus res;
                    if (double.IsNaN(cc.x) || double.IsNaN(cc.y) || double.IsNaN(cc.z)) {
                        stats.TryInsertNaN++;
                        res = Delaunay3.PreviewStatus.Outside;
                    } else {
                        bool canAbort = allow_early_abort(cc);
                        uint baseRng = dt.RngState;
                        res = dt.TryPreviewRefinementInsertReadOnly(cc, c, floor, 1, canAbort, sliver, -1.0, false, baseRng, sc0, ref noStop, 0, ref noSharedBest);
                        record_preview_stats(res, sc0.WalkSteps, sc0.CavitySize, sc0.BoundarySize, sc0.StarGrows, sc0.InSphereCalls, sc0.LocateFallback);
                        surface = res == Delaunay3.PreviewStatus.SurfaceEncroached;
                        if (res == Delaunay3.PreviewStatus.Outside || res == Delaunay3.PreviewStatus.TooClose || res == Delaunay3.PreviewStatus.Failed)
                            dt.RngState = sc0.RngAfter;
                    }
                    anySurface |= surface;
                    if (res == Delaunay3.PreviewStatus.Ready) {
                        double q = sc0.MinDihedral;
                        if (sliver <= 0 || q >= sliver) {
                            removed.Clear(); added.Clear();
                            dt.CommitPreviewFromCavity(cc, sc0.C0, sc0.Cavity, sc0.RngAfter, out int vid, removed, added);
                            floorGrid?.Add(vid, cc);
                            stats.CavSizeAccepted += sc0.CavitySize;
                            accept(false);
                            return;
                        }
                        bestQ = q; best = 0;
                        save_best_cavity(sc0.Cavity);
                        stats.UndosSliver++;
                        stats.CavSizeSliverUndo += sc0.CavitySize;
                    }
                    if (sliver > 0 && !surface)
                        foreach (double ring in Rings) foreach (Vector3d u in Directions) candidates.Add(cc + (ring * R) * u);
                }

                // Pass 1 for ring candidates (k = 1..28): abort immediately on any permanent boundary facet with dihedral < sliver,
                // recording its dihedral as an upper bound for Pass 2 if no candidate meets sliver.
                // When workerTeam != null, try the first two ring candidates serially (avoiding thread wakeup and speculative waste
                // on the common fast early-stop splits) and evaluate the remaining candidates in parallel with deterministic
                // ascending-k selection and atomic stopAt early-stop (bit-identical to serial and to the legacy path).
                if (candidates.Count > 1) {
                    int totalCand = candidates.Count;
                    int serialEnd = workerTeam == null ? totalCand : Math.Min(totalCand, 3);
                    for (int k = 1; k < serialEnd; ++k) {
                        Vector3d p = candidates[k];
                        stats.TryInsertCalls++;
                        stats.RingTrials++;
                        if (double.IsNaN(p.x) || double.IsNaN(p.y) || double.IsNaN(p.z)) {
                            stats.TryInsertNaN++;
                            continue;
                        }
                        bool canAbort = allow_early_abort(p);
                        uint baseRng = dt.RngState;
                        Delaunay3.PreviewStatus res = dt.TryPreviewRefinementInsertReadOnly(p, c, floor, 1, canAbort, sliver, sliver, true, baseRng, sc0, ref noStop, 0, ref noSharedBest);
                        record_preview_stats(res, sc0.WalkSteps, sc0.CavitySize, sc0.BoundarySize, sc0.StarGrows, sc0.InSphereCalls, sc0.LocateFallback);
                        if (res == Delaunay3.PreviewStatus.SurfaceEncroached) {
                            anySurface = true;
                            continue;
                        }
                        if (res == Delaunay3.PreviewStatus.DihedralBelowAbort) {
                            pass2.Add((k, sc0.MinDihedral, sc0.C0));
                            continue;
                        }
                        if (res != Delaunay3.PreviewStatus.Ready) {
                            dt.RngState = sc0.RngAfter;
                            continue;
                        }
                        double q = sc0.MinDihedral;
                        if (sliver <= 0 || q >= sliver) {
                            removed.Clear(); added.Clear();
                            dt.CommitPreviewFromCavity(p, sc0.C0, sc0.Cavity, sc0.RngAfter, out int vid, removed, added);
                            floorGrid?.Add(vid, p);
                            stats.CavSizeAccepted += sc0.CavitySize;
                            accept(true);
                            return;
                        }
                        if (Pass2BeatsBest(best, bestQ, k, q)) {
                            bestQ = q; best = k;
                            save_best_cavity(sc0.Cavity);
                        }
                        stats.UndosSliver++;
                        stats.CavSizeSliverUndo += sc0.CavitySize;
                    }

                    if (workerTeam != null && serialEnd < totalCand) {
                        int nextK = serialEnd;
                        while (nextK < totalCand) {
                            int batchCount = totalCand - nextK;
                            uint baseRng = dt.RngState;
                            int stopAt = batchCount;
                            int startK = nextK;
                            workerTeam.For(batchCount, (idx, workerId) => {
                                if (idx > Volatile.Read(ref stopAt)) return;
                                int k = startK + idx;
                                Vector3d p = candidates[k];
                                if (double.IsNaN(p.x) || double.IsNaN(p.y) || double.IsNaN(p.z)) {
                                    ringResults[idx] = new RingEvalResult { IsNaN = true, Status = Delaunay3.PreviewStatus.Outside, RngAfter = baseRng };
                                    return;
                                }
                                var sc = workerScratches[workerId];
                                bool canAbort = allow_early_abort(p);
                                long localNoShared = BitConverter.DoubleToInt64Bits(-1.0);
                                Delaunay3.PreviewStatus res = dt.TryPreviewRefinementInsertReadOnly(
                                    p, c, floor, 1, canAbort, sliver, sliver, true, baseRng, sc, ref stopAt, idx, ref localNoShared);
                                if (res == Delaunay3.PreviewStatus.Aborted) return;
                                bool isWinner = res == Delaunay3.PreviewStatus.Ready && (sliver <= 0 || sc.MinDihedral >= sliver);
                                bool rngMutated = (res == Delaunay3.PreviewStatus.Outside || res == Delaunay3.PreviewStatus.TooClose || res == Delaunay3.PreviewStatus.Failed)
                                    && sc.RngAfter != baseRng;
                                ringResults[idx] = new RingEvalResult {
                                    Status = res,
                                    MinDihedral = sc.MinDihedral,
                                    C0 = sc.C0,
                                    RngAfter = sc.RngAfter,
                                    WalkSteps = sc.WalkSteps,
                                    CavitySize = sc.CavitySize,
                                    BoundarySize = sc.BoundarySize,
                                    StarGrows = sc.StarGrows,
                                    InSphereCalls = sc.InSphereCalls,
                                    LocateFallback = sc.LocateFallback
                                };
                                if (res == Delaunay3.PreviewStatus.Ready) {
                                    var cavCopy = ringCavities[idx];
                                    cavCopy.Clear();
                                    cavCopy.AddRange(sc.Cavity);
                                }
                                if (isWinner || rngMutated) {
                                    int cur = Volatile.Read(ref stopAt);
                                    while (idx < cur) {
                                        int prev = Interlocked.CompareExchange(ref stopAt, idx, cur);
                                        if (prev == cur) break;
                                        cur = prev;
                                    }
                                }
                            });

                            int limit = Math.Min(batchCount, stopAt + 1);
                            bool restartBatch = false;
                            for (int idx = 0; idx < limit; ++idx) {
                                int k = startK + idx;
                                ref RingEvalResult r = ref ringResults[idx];
                                stats.TryInsertCalls++;
                                stats.RingTrials++;
                                if (r.IsNaN) {
                                    stats.TryInsertNaN++;
                                    continue;
                                }
                                record_preview_stats(r.Status, r.WalkSteps, r.CavitySize, r.BoundarySize, r.StarGrows, r.InSphereCalls, r.LocateFallback);
                                if (r.Status == Delaunay3.PreviewStatus.SurfaceEncroached) {
                                    anySurface = true;
                                    continue;
                                }
                                if (r.Status == Delaunay3.PreviewStatus.DihedralBelowAbort) {
                                    pass2.Add((k, r.MinDihedral, r.C0));
                                    continue;
                                }
                                if (r.Status != Delaunay3.PreviewStatus.Ready) {
                                    if (r.RngAfter != baseRng) {
                                        dt.RngState = r.RngAfter;
                                        nextK = k + 1;
                                        restartBatch = true;
                                        break;
                                    }
                                    continue;
                                }
                                if (sliver <= 0 || r.MinDihedral >= sliver) {
                                    removed.Clear(); added.Clear();
                                    dt.CommitPreviewFromCavity(candidates[k], r.C0, ringCavities[idx], r.RngAfter, out int vid, removed, added);
                                    floorGrid?.Add(vid, candidates[k]);
                                    stats.CavSizeAccepted += r.CavitySize;
                                    accept(true);
                                    return;
                                }
                                if (Pass2BeatsBest(best, bestQ, k, r.MinDihedral)) {
                                    bestQ = r.MinDihedral; best = k;
                                    save_best_cavity(ringCavities[idx]);
                                }
                                stats.UndosSliver++;
                                stats.CavSizeSliverUndo += r.CavitySize;
                            }
                            if (!restartBatch) break;
                        }
                    }
                }

                // Pass 2 (only reached when no candidate reached sliver): branch-and-bound over Pass-1 dihedral-aborted ring candidates
                // in descending upper-bound order (tie-broken by ascending k), pruning any candidate whose UB cannot beat (bestQ, best).
                if (pass2.Count > 0) {
                    pass2.Sort(Pass2SortCompare);
                    // Count active prefix whose upper bound can still beat or tie (bestQ, best).
                    int active = 0;
                    for (int pi = 0; pi < pass2.Count; ++pi) {
                        var (k, ub, _) = pass2[pi];
                        if (Pass2CanSkipSerial(best, bestQ, k, ub)) break;
                        active = pi + 1;
                    }
                    if (workerTeam == null || active < 2) {
                        for (int pi = 0; pi < active; ++pi) {
                            var (k, ub, hintC0) = pass2[pi];
                            if (Pass2CanSkipSerial(best, bestQ, k, ub))
                                continue;
                            Vector3d p = candidates[k];
                            bool canAbort = allow_early_abort(p);
                            bool strictLess = Pass2SerialAbortStrictLess(best, k);
                            double abortThr = best >= 0 ? bestQ : -1.0;
                            // Pass 2 does not double-count trial_insertions (already counted in Pass 1) and never mutates dt.RngState.
                            Delaunay3.PreviewStatus res = dt.TryPreviewRefinementInsertReadOnly(
                                p, hintC0, floor, 1, canAbort, sliver, abortThr, strictLess, dt.RngState, sc0, ref noStop, 0, ref noSharedBest);
                            if (sc0.CavitySize > 0) {
                                stats.CavityCalls++;
                                stats.CavitySizeTotal += sc0.CavitySize;
                                stats.CavSizeSliverUndo += sc0.CavitySize;
                                stats.InSphereCallsTotal += sc0.InSphereCalls;
                            }
                            if (res == Delaunay3.PreviewStatus.SurfaceEncroached) {
                                anySurface = true;
                            } else if (res == Delaunay3.PreviewStatus.Ready) {
                                double q = sc0.MinDihedral;
                                if (Pass2BeatsBest(best, bestQ, k, q)) {
                                    bestQ = q; best = k;
                                    save_best_cavity(sc0.Cavity);
                                }
                            }
                        }
                    } else {
                        // Parallel Pass 2: monotonic lower-bound pruning via sharedBestBits with strict '<' abort
                        // so the true maximum (and any tie with smaller k) can never be pruned; deterministic reduction after For().
                        long sharedBestBits = BitConverter.DoubleToInt64Bits(best >= 0 ? bestQ : -1.0);
                        uint p2Rng = dt.RngState;
                        workerTeam.For(active, (pi, workerId) => {
                            var (k, ub, hintC0) = pass2[pi];
                            double curBest = BitConverter.Int64BitsToDouble(Volatile.Read(ref sharedBestBits));
                            if (Pass2CanSkipParallel(curBest, ub)) {
                                ringResults[pi] = new RingEvalResult { Status = Delaunay3.PreviewStatus.Aborted };
                                return;
                            }
                            Vector3d p = candidates[k];
                            var sc = workerScratches[workerId];
                            bool canAbort = allow_early_abort(p);
                            int localNoStop = int.MaxValue;
                            Delaunay3.PreviewStatus res = dt.TryPreviewRefinementInsertReadOnly(
                                p, hintC0, floor, 1, canAbort, sliver, curBest, true, p2Rng, sc, ref localNoStop, 0, ref sharedBestBits);
                            ringResults[pi] = new RingEvalResult {
                                Status = res,
                                MinDihedral = sc.MinDihedral,
                                CavitySize = sc.CavitySize,
                                InSphereCalls = sc.InSphereCalls
                            };
                            if (res == Delaunay3.PreviewStatus.Ready) {
                                double q = sc.MinDihedral;
                                var cavCopy = ringCavities[pi];
                                cavCopy.Clear();
                                cavCopy.AddRange(sc.Cavity);
                                long qBits = BitConverter.DoubleToInt64Bits(q);
                                long curBits = Volatile.Read(ref sharedBestBits);
                                while (q > BitConverter.Int64BitsToDouble(curBits)) {
                                    long prev = Interlocked.CompareExchange(ref sharedBestBits, qBits, curBits);
                                    if (prev == curBits) break;
                                    curBits = prev;
                                }
                            }
                        });

                        for (int pi = 0; pi < active; ++pi) {
                            ref RingEvalResult r = ref ringResults[pi];
                            if (r.Status == Delaunay3.PreviewStatus.Aborted) continue;
                            if (r.CavitySize > 0) {
                                stats.CavityCalls++;
                                stats.CavitySizeTotal += r.CavitySize;
                                stats.CavSizeSliverUndo += r.CavitySize;
                                stats.InSphereCallsTotal += r.InSphereCalls;
                            }
                            if (r.Status == Delaunay3.PreviewStatus.SurfaceEncroached) {
                                anySurface = true;
                            } else if (r.Status == Delaunay3.PreviewStatus.Ready) {
                                int k = pass2[pi].k;
                                if (Pass2BeatsBest(best, bestQ, k, r.MinDihedral)) {
                                    bestQ = r.MinDihedral; best = k;
                                    save_best_cavity(ringCavities[pi]);
                                }
                            }
                        }
                    }
                }

                if (best >= 0) {
                    stats.ReinsertBestCalls++;
                    Vector3d bp = candidates[best];
                    bool isRing = best > 0;
                    stats.TryInsertCalls++;
                    if (isRing) stats.RingTrials++; else stats.CenterTrials++;
                    if (!(double.IsNaN(bp.x) || double.IsNaN(bp.y) || double.IsNaN(bp.z))) {
                        int c0 = dt.LocatePreview(bp, c, dt.RngState, out uint rngAfter, out int walkSteps, out bool locateFallback);
                        if (c0 >= 0 && bestCavity.Count > 0) {
                            if (walkSteps > 0) {
                                stats.LocateCalls++;
                                stats.LocateStepsTotal += walkSteps;
                                if (walkSteps > stats.LocateStepsMax) stats.LocateStepsMax = walkSteps;
                                if (locateFallback) stats.LocateFallbackScans++;
                            }
                            stats.InsertInserted++;
                            Counts["trial_insertions"]++;
                            removed.Clear(); added.Clear();
                            dt.CommitPreviewFromCavity(bp, c0, bestCavity, rngAfter, out int vid, removed, added);
                            floorGrid?.Add(vid, bp);
                            stats.CavSizeAccepted += bestCavity.Count;
                            accept(isRing);
                            return;
                        }
                        // Defensive fallback (should not be reached since bp already passed PreviewStatus.Ready).
                        bool canAbort = allow_early_abort(bp);
                        Delaunay3.PreviewStatus res = dt.TryPreviewRefinementInsertReadOnly(
                            bp, c, floor, 1, canAbort, 0, -1, false, dt.RngState, sc0, ref noStop, 0, ref noSharedBest);
                        record_preview_stats(res, sc0.WalkSteps, sc0.CavitySize, sc0.BoundarySize, sc0.StarGrows, sc0.InSphereCalls, sc0.LocateFallback);
                        if (res == Delaunay3.PreviewStatus.Ready) {
                            removed.Clear(); added.Clear();
                            dt.CommitPreviewFromCavity(bp, sc0.C0, sc0.Cavity, sc0.RngAfter, out int vid, removed, added);
                            floorGrid?.Add(vid, bp);
                            stats.CavSizeAccepted += sc0.CavitySize;
                            accept(isRing);
                            return;
                        }
                        if (res == Delaunay3.PreviewStatus.Outside || res == Delaunay3.PreviewStatus.TooClose || res == Delaunay3.PreviewStatus.Failed)
                            dt.RngState = sc0.RngAfter;
                    }
                }
                if (Input != null && !sizeCause && try_peel(c)) return;   // a tet too large is not peeled away
                inc(anySurface ? "refused_surface" : "refused_floor");
            }

            void split_tet(int c)
            {
                if (UseFastPreview) { split_tet_fast(c); return; }
                sizeCause = SizeAt != null && !shape_bad(c);
                Index4i t = dt.GetCell(c);
                Vector3d cc = dt.Circumcenter(c);
                double R = cc.Distance(dt.GetVertex(t.a));
                // the circumcentre first; if it is refused by the floor or its new tets have a sliver: the rings around it (points
                // towards the centroid were tried for tets refused at the surface and made the result worse on the procedural set)
                int best = -1; double bestQ = -1; bool anySurface = false;
                candidates.Clear();
                candidates.Add(cc);
                for (int k = 0; k < candidates.Count; ++k) {
                    bool ok = try_insert(candidates[k], c, out bool surface, k > 0, out int cavSize);
                    anySurface |= surface;
                    if (k == 0) {
                        if (sliver > 0 && !surface)
                            foreach (double ring in Rings) foreach (Vector3d u in Directions) candidates.Add(cc + (ring * R) * u);
                    }
                    if (!ok) continue;
                    double q = sliver > 0 ? added_min_dihedral() : 180;
                    if (q >= sliver) {
                        stats.CavSizeAccepted += cavSize;
                        accept(k > 0); return;
                    }
                    if (q > bestQ) { bestQ = q; best = k; }
                    dt.UndoLastInsert();
                    stats.UndoCalls++;
                    stats.UndosSliver++;
                    stats.CavSizeSliverUndo += cavSize;
                }
                if (best >= 0) {
                    stats.ReinsertBestCalls++;
                    if (try_insert(candidates[best], c, out _, best > 0, out int bestCav)) {
                        stats.CavSizeAccepted += bestCav;
                        accept(best > 0); return;
                    }
                }
                if (Input != null && !sizeCause && try_peel(c)) return;   // a tet too large is not peeled away
                inc(anySurface ? "refused_surface" : "refused_floor");
            }

            /// <summary> (peeling) the input the surface must keep enclosing; null = no peeling </summary>
            internal DMesh3 Input;
            DMeshAABBTree3 inputTree;
            public TetInputStructures Shared;

            /// <summary> (tests) TryPeel of cell c: true if it was moved outside </summary>
            internal bool TryPeel(int c) { return try_peel(c); }

            // after the queue: peel the remaining bad inside tets with two surface facets until none can be (a peel exposes
            // neighbours, which can become peelable in turn)
            void peel_sweep()
            {
                bool changed = true;
                while (changed && !cancel()) {
                    changed = false;
                    stats.PeelSweepPasses++;
                    foreach (int c in dt.CellIndices()) {
                        stats.PeelSweepCellsVisited++;
                        if (dt.CellLabel(c) == 1 && shape_bad(c) && try_peel(c)) { changed = true; inc("peeled_in_sweep"); }
                    }
                }
            }

            bool try_peel(int c)
            {
                stats.PeelCalls++;
                int i1 = -1, i2 = -1, nsurf = 0;
                for (int i = 0; i < 4; ++i) {
                    int nb = dt.Neighbour(c, i);
                    if (nb < 0 || dt.CellLabel(nb) != 1) { nsurf++; if (i1 < 0) i1 = i; else i2 = i; }
                }
                if (nsurf != 2) return false;
                int p = dt.CellVertex(c, i1), q = dt.CellVertex(c, i2);
                // the new surface edge (p, q) must not be on the surface already (else three or four surface facets around it)
                dt.IncidentCells(p, peelStar);
                foreach (int k in peelStar) {
                    if (dt.VertexIndexIn(k, q) < 0) continue;
                    for (int i = 0; i < 4; ++i) {
                        int w = dt.CellVertex(k, i);
                        if (w == p || w == q) continue;          // facet opposite w contains p and q
                        int nb = dt.Neighbour(k, i);
                        int lk = k == c ? 0 : dt.CellLabel(k), ln = nb < 0 ? 0 : nb == c ? 0 : dt.CellLabel(nb);
                        if (k == c || nb == c) continue;         // c's own facets around (p, q) become surface or vanish
                        if (lk != ln) { inc("peel_refused_edge"); return false; }
                    }
                }
                Index4i t = dt.GetCell(c);
                if (Input.TriangleCount > 0 && inputTree == null) inputTree = Shared != null ? Shared.Tree(Input) : new DMeshAABBTree3(Input, true);
                if (inputTree != null && TetTouchesMesh(inputTree, dt.GetVertex(t.a), dt.GetVertex(t.b), dt.GetVertex(t.c), dt.GetVertex(t.d))) {
                    inc("peel_refused_input");
                    return false;
                }
                dt.SetCellLabel(c, 0);
                inc("peeled");
                return true;
            }
            readonly List<int> peelStar = new List<int>();

            /// <summary>
            /// does the closed tet (a, b, c, d) share a point with a triangle of the tree's mesh? Exact: a triangle meets one of the
            /// four faces (ExactTriangleIntersection, degenerate triangles as segments), or, meeting none, lies inside (one vertex in
            /// the closed tet). Only reads the tree.
            /// </summary>
            internal static bool TetTouchesMesh(DMeshAABBTree3 tree, Vector3d a, Vector3d b, Vector3d c, Vector3d d)
            {
                DMesh3 mesh = tree.Mesh;
                var box = new AxisAlignedBox3d(a); box.Contain(b); box.Contain(c); box.Contain(d);
                Triangle3d[] faces = { new Triangle3d(b, c, d), new Triangle3d(a, d, c), new Triangle3d(a, b, d), new Triangle3d(a, c, b) };
                bool hit = false;
                Func<AxisAlignedBox3d, bool> touch = (bx) => bx.Min.x <= box.Max.x && bx.Max.x >= box.Min.x && bx.Min.y <= box.Max.y && bx.Max.y >= box.Min.y
                    && bx.Min.z <= box.Max.z && bx.Max.z >= box.Min.z;
                int o = ExactPredicates.Orient3d(a, b, c, d);
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                    NextBoxDF = (bx, depth) => !hit && touch(bx),
                    NextTriangleF = (tid) => {
                        if (hit) return;
                        Index3i it = mesh.GetTriangle(tid);
                        var T = new Triangle3d(mesh.GetVertex(it.a), mesh.GetVertex(it.b), mesh.GetVertex(it.c));
                        var tb = new AxisAlignedBox3d(T.V0); tb.Contain(T.V1); tb.Contain(T.V2);
                        if (!touch(tb)) return;
                        for (int k = 0; k < 4 && !hit; ++k)
                            if (ExactTriangleIntersection.Intersects(ref faces[k], ref T)) hit = true;
                        // inside: on the side of each face where its opposite vertex is (Orient3d(face, opposite) = -o)
                        if (!hit && o != 0 && ExactPredicates.Orient3d(b, c, d, T.V0) * o <= 0 && ExactPredicates.Orient3d(a, d, c, T.V0) * o <= 0
                            && ExactPredicates.Orient3d(a, b, d, T.V0) * o <= 0 && ExactPredicates.Orient3d(a, c, b, T.V0) * o <= 0) hit = true;
                    }
                });
                return hit;
            }

            void accept(bool moved)
            {
                inserted++;
                if (sizeCause) sizeSplits++;
                inc("tet_splits");
                if (moved) { inc("sliver_free_choice"); stats.AcceptedRing++; }
                else stats.AcceptedCenter++;
                foreach (int nc in added) { tetQueue.Enqueue((nc, dt.CellStamp(nc))); stats.QueuePushesAccept++; }
            }

            internal long CountBadInside()
            {
                long n = 0;
                var byWrapVertices = new long[5];
                foreach (int c in dt.CellIndices())
                    if (dt.CellLabel(c) == 1 && is_bad(c)) {
                        n++;
                        int k = 0;
                        for (int i = 0; i < 4; ++i) if (dt.CellVertex(c, i) < firstSteiner) k++;
                        byWrapVertices[k]++;
                        int f = 0;
                        for (int i = 0; i < 4; ++i) { int nb = dt.Neighbour(c, i); if (nb < 0 || dt.CellLabel(nb) != 1) f++; }
                        string key = "bad_with_" + f + "_surface_facets";
                        Counts[key] = (Counts.TryGetValue(key, out long x) ? x : 0) + 1;
                    }
                for (int k = 0; k <= 4; ++k) Counts["bad_with_" + k + "_wrap_vertices"] = byWrapVertices[k];
                return n;
            }

            internal TetMesh3 Extract()
            {
                var tm = new TetMesh3();
                var map = new Dictionary<int, int>();
                Func<int, int> vid = (v) => {
                    if (!map.TryGetValue(v, out int id)) { id = tm.Vertices.Count; tm.Vertices.Add(dt.GetVertex(v)); map[v] = id; }
                    return id;
                };
                foreach (int c in dt.CellIndices()) {
                    if (dt.CellLabel(c) != 1) continue;
                    Index4i q = dt.GetCell(c);
                    tm.Tets.Add(new Index4i(vid(q.a), vid(q.b), vid(q.c), vid(q.d)));
                    for (int i = 0; i < 4; ++i) {
                        int n = dt.Neighbour(c, i);
                        if (n >= 0 && dt.CellLabel(n) == 1) continue;
                        Index3i f = dt.FacetVertices(c, i);
                        tm.BoundaryTriangles.Add(new Index3i(vid(f.a), vid(f.b), vid(f.c)));
                    }
                }
                return tm;
            }
        }
    }
}
