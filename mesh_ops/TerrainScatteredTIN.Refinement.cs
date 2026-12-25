// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    public partial class TerrainScatteredTIN
    {
        /// <summary> the error of the finished surface over the points (upper bounds, see <see cref="AchievedError"/>) </summary>
        struct Bound
        {
            public double MaxError, MaxMargin, MaxRawError;
            /// <summary> a point is surely over MaxError although the refinement ended without the vertex limit (a fault) </summary>
            public bool Violated;
            /// <summary> some raw duplicate is over MaxError </summary>
            public bool DuplicateOverMax;
        }

        /// <summary> t is a triangle of the result: no ghost, and not cut away by the outline or a hole (their tag is 1) </summary>
        static bool InDomain(DelaunayKernel2 kernel, int t) => !kernel.IsGhost(t) && kernel.Tag[t] == 0;

        /// <summary>
        /// The error-driven insertion on the exact kernel: seed, assign the points to the triangles, insert the worst point until all
        /// are within MaxError. With breaklines and rings <see cref="ComputeConstrained"/> fixes edges between these steps.
        /// </summary>
        sealed class Refinement
        {
            public readonly Cloud Cloud;
            double[] ux, uy, uz;
            readonly Func<bool> cancel;
            readonly double maxError;
            readonly int maxVertices;

            public DelaunayKernel2 Kernel;
            public RefineState State;
            IndexedMaxHeap heap;
            readonly List<int> dirty = new List<int>(64);
            int workCounter;

            public int TotalVertices, Inserted;
            /// <summary> <see cref="MaxVertices"/> stopped the refinement </summary>
            public bool HitLimit;
            public TerrainScatteredTINStatus FailStatus;
            public string FailMessage;

            public Refinement(Cloud cloud, Func<bool> cancel, double maxError, int maxVertices)
            {
                Cloud = cloud;
                ux = cloud.X; uy = cloud.Y; uz = cloud.Z;
                this.cancel = cancel;
                this.maxError = maxError;
                this.maxVertices = maxVertices;
            }

            public bool Fail(TerrainScatteredTINStatus status, string message)
            {
                FailStatus = status;
                FailMessage = message;
                return false;
            }

            bool Cancelled() => Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");

            /// <summary> Seeds the kernel with these points (the hull corners first); kernel vertex i is seeds[i], later vertices follow after the infinite one. </summary>
            public bool Seed(int[] seeds)
            {
                int hn = seeds.Length;
                var hullPts = new Vector2d[hn];
                var hullIdx = new int[hn];
                for (int i = 0; i < hn; ++i) {
                    int u = seeds[i];
                    hullPts[i] = new Vector2d(ux[u], uy[u]);
                    hullIdx[i] = u;
                }

                var kernel = new DelaunayKernel2(hullPts, hullIdx);
                try {
                    if (!kernel.Build(CancellationToken.None))
                        return Fail(TerrainScatteredTINStatus.CollinearPoints, "convex hull has zero area");
                } catch (Exception ex) {
                    return Fail(TerrainScatteredTINStatus.TriangulationFailed, ex.Message);
                }
                if (cancel())
                    return Cancelled();
                kernel.BeginConstraints();
                kernel.Dirty = dirty;

                // Map kernel vertex id -> unique point index.
                // Kernel seed vertices are 0..hn-1; Infinite is hn; inserted vertices start at hn+1.
                var kToU = new int[Math.Max(64, hn + 256)];
                for (int i = 0; i < kToU.Length; ++i) kToU[i] = -1;
                for (int i = 0; i < hn; ++i) kToU[i] = seeds[i];

                Kernel = kernel;
                State = new RefineState(kernel, ux, uy, uz, Cloud.Rank, kToU, maxError);
                TotalVertices = hn;
                return true;
            }

            /// <summary>
            /// Assigns every unique point to the triangle that holds it, in Hilbert order. Points of <paramref name="skip"/> are left out.
            /// With <paramref name="onLines"/>, a point exactly on a fixed edge goes there instead.
            /// </summary>
            public bool AssignPoints(bool[] skip, List<LinePoint> onLines)
            {
                DelaunayKernel2 kernel = Kernel;
                RefineState state = State;
                state.EnsureTriCapacity(kernel.TriangleSlots);

                int lastTri = -1;
                for (int t = 0; t < kernel.TriangleSlots; ++t) {
                    if (!kernel.IsGhost(t)) { lastTri = t; break; }
                }
                if (lastTri < 0)
                    return Fail(TerrainScatteredTINStatus.TriangulationFailed, "no real triangle in initial hull");

                int[] kV = kernel.V;
                Vector2d[] kPts = kernel.Pts;
                int un = Cloud.Count;
                if (skip == null) {
                    skip = new bool[un];
                    for (int i = 0; i < kernel.N; ++i) skip[state.KToU[i]] = true;
                }

                for (int u = 0; u < un; ++u) {
                    if ((++workCounter & 4095) == 0 && cancel())
                        return Cancelled();
                    if (skip[u]) continue;
                    double px = ux[u], py = uy[u];
                    int tri = lastTri;
                    if (kernel.IsGhost(tri) || !ContainsClosed(kPts, kV, tri, px, py)) {
                        tri = kernel.LocatePointFrom(px, py, lastTri, out int existing);
                        if (existing >= 0) continue; // should not happen after dedup
                        if (kernel.IsGhost(tri)) {
                            tri = FindContainingRealTriangle(kernel, px, py, cancel, out bool scanCancelled);
                            if (scanCancelled) return Cancelled();
                            if (tri < 0)
                                return Fail(TerrainScatteredTINStatus.TriangulationFailed, "point outside convex hull");
                        }
                    }
                    lastTri = tri;
                    if (onLines != null) {
                        int on = FixedEdgeAt(kernel, tri, px, py);
                        if (on >= 0) {
                            onLines.Add(new LinePoint { U = u, A = kV[on], B = kV[NextEdge(on)] });
                            continue;
                        }
                    }
                    state.AddPointToTriangle(tri, u);
                }
                return true;
            }

            /// <summary> the half-edge of t that is fixed and holds the point exactly, or -1 </summary>
            static int FixedEdgeAt(DelaunayKernel2 kernel, int t, double px, double py)
            {
                var p = new Vector2d(px, py);
                for (int k = 0; k < 3; ++k) {
                    int e = 3 * t + k;
                    if (kernel.Seg[e] >= 0 && ExactPredicates.Orient2d(kernel.Pts[kernel.V[e]], kernel.Pts[kernel.V[NextEdge(e)]], p) == 0)
                        return e;
                }
                return -1;
            }

            static int NextEdge(int e) => e % 3 == 2 ? e - 2 : e + 1;

            /// <summary> Computes the initial triangle errors and pushes the violating triangles to the indexed max-heap. </summary>
            public bool EvaluateAll()
            {
                DelaunayKernel2 kernel = Kernel;
                heap = new IndexedMaxHeap(kernel.TriangleSlots, Cloud.Rank);
                try {
                    for (int t = 0; t < kernel.TriangleSlots; ++t) {
                        if ((++workCounter & 4095) == 0 && cancel())
                            return Cancelled();
                        if (kernel.IsGhost(t)) continue;
                        if (!State.EvaluateTriangle(t, heap, cancel, ref workCounter, out bool evalCancelled) && evalCancelled)
                            return Cancelled();
                    }
                } catch (InvalidOperationException ex) {
                    return Fail(TerrainScatteredTINStatus.TriangulationFailed, ex.Message);
                }
                return true;
            }

            /// <summary> The greedy insertion loop: inserts the point with the largest error until all are within MaxError or MaxVertices is reached. </summary>
            public bool Refine()
            {
                DelaunayKernel2 kernel = Kernel;
                RefineState state = State;
                HitLimit = false;
                var uniqueDirty = new List<int>(32);
                var starFan = new StarFanLocator();

                try {
                    while (heap.Count > 0) {
                        if (cancel())
                            return Cancelled();
                        heap.Peek(out int t, out int cand);
                        if (TotalVertices >= maxVertices) {
                            HitLimit = true;
                            break;
                        }
                        heap.Pop(state.Slots);

                        // Determine if cand lies on an edge of t (exact Orient2d).
                        double px = ux[cand], py = uy[cand];
                        int onEdge = FindOnEdge(kernel, t, px, py);

                        // Insert cand with exact Lawson legalization and capture all rewritten triangle slots.
                        dirty.Clear();
                        int kv = kernel.InsertPointLocated(px, py, t, onEdge);
                        state.EnsureVertexCapacity(kv + 1);
                        state.KToU[kv] = cand;
                        state.EnsureTriCapacity(kernel.TriangleSlots);
                        TotalVertices++;
                        Inserted++;

                        // Deduplicate dirty slots, remove them from heap, and collect unassigned points.
                        int stamp = state.NextStamp();
                        uniqueDirty.Clear();
                        collected.Clear();
                        RefineState.TriSlot[] slots = state.Slots;
                        for (int i = 0; i < dirty.Count; ++i) {
                            int dt = dirty[i];
                            if (slots[dt].DirtyStamp == stamp) continue;
                            slots[dt].DirtyStamp = stamp;
                            TakePoints(dt, cand);
                            if (InDomain(kernel, dt))
                                uniqueDirty.Add(dt);
                        }

                        int nd = uniqueDirty.Count;
                        if (collected.Count == 0) continue;

                        // Cache triangle geometry once for fast containment + error evaluation across collected points.
                        state.PrepareDirtyCache(uniqueDirty);

                        bool useStar = nd > 64;
                        if (useStar) {
                            useStar = starFan.Build(kernel, kv);
                        }
                        int walkHint = nd > 0 ? uniqueDirty[0] : -1;

                        for (int i = 0; i < collected.Count; ++i) {
                            if ((++workCounter & 8191) == 0 && cancel())
                                return Cancelled();
                            int p = collected[i];
                            double qx = ux[p], qy = uy[p];
                            if (useStar) {
                                int triHit = starFan.Locate(kernel, qx, qy);
                                if (triHit >= 0 && InDomain(kernel, triHit)) {
                                    if (state.Slots[triHit].DirtyStamp == stamp) {
                                        state.AddPointAndEvaluateCached(state.CacheSlotOfTri[triHit], p);
                                    } else {
                                        state.AddPointAndEvaluate(triHit, p, heap);
                                    }
                                    continue;
                                }
                            }
                            int target = useStar ? -1 : state.AssignToDirty(nd, qx, qy);
                            if (target < 0) {
                                int triHit = kernel.LocatePointFrom(qx, qy, walkHint, out int existing);
                                if (existing >= 0) continue;
                                if (kernel.IsGhost(triHit)) {
                                    triHit = FindContainingRealTriangle(kernel, qx, qy, cancel, out bool scanCancelled);
                                    if (scanCancelled) return Cancelled();
                                    if (triHit < 0)
                                        return Fail(TerrainScatteredTINStatus.TriangulationFailed, "lost point during redistribution");
                                }
                                walkHint = triHit;
                                triHit = DomainSide(kernel, triHit, qx, qy);
                                if (triHit < 0)
                                    return Fail(TerrainScatteredTINStatus.TriangulationFailed, "point left the domain during redistribution");
                                if (state.Slots[triHit].DirtyStamp == stamp) {
                                    state.AddPointAndEvaluateCached(state.CacheSlotOfTri[triHit], p);
                                } else {
                                    state.AddPointAndEvaluate(triHit, p, heap);
                                }
                                continue;
                            }
                            state.AddPointAndEvaluateCached(target, p);
                        }

                        // Push updated dirty triangles whose worst point exceeds MaxError.
                        slots = state.Slots;
                        for (int i = 0; i < nd; ++i) {
                            int dt = uniqueDirty[i];
                            if (slots[dt].BestPt >= 0 && slots[dt].BestExceeds)
                                heap.Push(slots, dt, slots[dt].BestErr, slots[dt].BestPt);
                        }
                    }
                } catch (Exception ex) {
                    return Fail(TerrainScatteredTINStatus.TriangulationFailed, ex.Message);
                }
                return true;
            }

            /// <summary> removes the points of slot t from it (and t from the heap) and appends them to collected, without the point omit </summary>
            void TakePoints(int t, int omit)
            {
                RefineState.TriSlot[] slots = State.Slots;
                if (slots[t].HeapPos >= 0)
                    heap.Remove(slots, t);
                int p = slots[t].Head;
                while (p >= 0) {
                    int nx = State.Next[p];
                    if (p != omit) collected.Add(p);
                    State.Next[p] = -1;
                    p = nx;
                }
                slots[t].Head = -1;
                slots[t].BestPt = -1;
                slots[t].BestErr = 0;
                slots[t].BestExceeds = false;
            }

            readonly List<int> collected = new List<int>(256);

            /// <summary> t, or, if t is cut away, the triangle of the domain across the edge of t that holds the point exactly; -1 if there is none </summary>
            static int DomainSide(DelaunayKernel2 kernel, int t, double px, double py)
            {
                if (kernel.Tag[t] == 0) return t;
                var p = new Vector2d(px, py);
                for (int k = 0; k < 3; ++k) {
                    int e = 3 * t + k, twin = kernel.H[e] / 3;
                    if (InDomain(kernel, twin) && ExactPredicates.Orient2d(kernel.Pts[kernel.V[e]], kernel.Pts[kernel.V[NextEdge(e)]], p) == 0)
                        return twin;
                }
                return -1;
            }

            /// <summary>
            /// The final sound upper-bound error across all live triangles of the domain, which also verifies the bound; <paramref name="bound"/>
            /// holds what other points contributed before. <paramref name="used"/>: the vertices of the domain (null: all).
            /// </summary>
            public bool FinalBound(ref Bound bound, bool[] used)
            {
                DelaunayKernel2 kernel = Kernel;
                RefineState state = State;
                double[] uHalfSpread = Cloud.HalfSpread, uZMin = Cloud.ZMin, uZMax = Cloud.ZMax;
                double maxUpperErr = bound.MaxError;
                double maxMargin = bound.MaxMargin;
                double maxRawUpperErr = bound.MaxRawError;
                bool boundViolated = bound.Violated;
                bool anyDupOverMax = bound.DuplicateOverMax;

                // Inserted vertices (hull + interior) interpolate their representative height exactly; include their duplicate spread.
                for (int kv = 0; kv < kernel.VertexCount; ++kv) {
                    if (kv == kernel.Infinite || (used != null && !used[kv])) continue;
                    int u = state.KToU[kv];
                    if (u < 0 || uHalfSpread[u] == 0) continue;
                    if (uHalfSpread[u] > maxRawUpperErr) maxRawUpperErr = uHalfSpread[u];
                    // (only here the surface passes through the representative height; elsewhere it can lie between the duplicates)
                    if (!anyDupOverMax && (ExactDiffExceeds(uZMax[u], uz[u], maxError) || ExactDiffExceeds(uz[u], uZMin[u], maxError)))
                        anyDupOverMax = true;
                }
                try {
                    for (int t = 0; t < kernel.TriangleSlots; ++t) {
                        if ((++workCounter & 4095) == 0 && cancel())
                            return Cancelled();
                        if (!InDomain(kernel, t)) continue;
                        int p = state.Slots[t].Head;
                        while (p >= 0) {
                            if ((++workCounter & 16383) == 0 && cancel())
                                return Cancelled();
                            state.EvalError(t, p, out double errD, out double margin);
                            double ub = errD + margin;
                            if (!IsFinite(errD) || !IsFinite(margin) || !IsFinite(ub))
                                return Fail(TerrainScatteredTINStatus.TriangulationFailed, "non-finite error bound in final check");
                            if (!HitLimit && errD - margin > maxError)
                                boundViolated = true;
                            if (ub > maxUpperErr) maxUpperErr = ub;
                            if (margin > maxMargin) maxMargin = margin;
                            double hs = uHalfSpread[p];
                            double rawUb = hs > 0 ? ub + hs : ub;
                            if (hs > 0 && rawUb >= SubnormalSafeFloor) rawUb += 2.0 * UnitRoundoff * rawUb;
                            if (rawUb > maxRawUpperErr) maxRawUpperErr = rawUb;
                            // Only points with exact (x, y) duplicates of different heights need the raw bound check;
                            // unique points are already certified by the exact check behind MaxErrorMet.
                            if (!HitLimit && hs > 0 && !anyDupOverMax && rawUb > maxError) {
                                if (state.ExactExceedsAtZ(t, p, uZMin[p]) || state.ExactExceedsAtZ(t, p, uZMax[p]))
                                    anyDupOverMax = true;
                            }
                            p = state.Next[p];
                        }
                    }
                } catch (Exception ex) {
                    return Fail(TerrainScatteredTINStatus.TriangulationFailed, ex.Message);
                }

                bound.MaxError = maxUpperErr;
                bound.MaxMargin = maxMargin;
                bound.MaxRawError = maxRawUpperErr;
                bound.Violated = boundViolated;
                bound.DuplicateOverMax = anyDupOverMax;
                return true;
            }

            // ---------------------------------------------------------------- fixed edges (breaklines and rings)

            /// <summary> the kinds of fixed edges, kept as the sources of the kernel's constraints: a piece can be both </summary>
            public const int LineEdge = 0, RingEdge = 1;

            /// <summary> half-edge e is fixed as this kind </summary>
            public bool IsFixed(int e, int kind) => Kernel.Seg[e] >= 0 && Kernel.Sources[Kernel.Seg[e]].Contains(kind);

            readonly List<int> crossed = new List<int>();
            readonly Stack<Index2i> pieces = new Stack<Index2i>();

            /// <summary>
            /// Makes the segment between the kernel vertices u and w a chain of fixed edges. A vertex exactly on it splits it, so the
            /// chain runs through that vertex; nothing moves. The caller guarantees that it crosses no fixed edge (the plan stage made
            /// both), which is checked: a crossing is a fault and throws. Decisions by exact Orient2d; the walk is that of
            /// ConstrainedDelaunayMesh2.InsertPiece without its tolerance.
            /// </summary>
            public void FixSegment(int u0, int w0, int kind)
            {
                DelaunayKernel2 k = Kernel;
                pieces.Clear();
                pieces.Push(new Index2i(u0, w0));
                while (pieces.Count > 0) {
                    Index2i piece = pieces.Pop();
                    int u = piece.a, w = piece.b;
                    if (u == w) continue;
                    int edge = k.FindEdge(u, w);
                    if (edge < 0) {
                        int on = Walk(u, w);
                        if (on >= 0) {
                            pieces.Push(new Index2i(on, w));
                            pieces.Push(new Index2i(u, on));
                            continue;
                        }
                        edge = k.RecoverEdge(u, w, crossed);
                    }
                    if (k.Seg[edge] >= 0) k.AddConstraintSource(k.Seg[edge], kind);
                    else k.SetConstraint(edge, k.NewConstraint(kind));
                }
            }

            /// <summary> Walks from u to w and lists the crossed edges in <see cref="crossed"/>. Returns the first vertex exactly on the open segment, or -1. </summary>
            int Walk(int u, int w)
            {
                DelaunayKernel2 k = Kernel;
                int[] V = k.V, H = k.H;
                Vector2d pu = k.Pts[u], pw = k.Pts[w];
                crossed.Clear();
                int h = -1;
                foreach (int e in k.Star(u)) {
                    int e1 = NextEdge(e), a = V[e1], b = V[NextEdge(e1)];
                    if (a == k.Infinite || b == k.Infinite) continue;
                    int oa = ExactPredicates.Orient2d(pu, pw, k.Pts[a]), ob = ExactPredicates.Orient2d(pu, pw, k.Pts[b]);
                    if (oa == 0 && Ahead(pu, pw, k.Pts[a])) return a;
                    if (ob == 0 && Ahead(pu, pw, k.Pts[b])) return b;
                    if (oa < 0 && ob > 0) { h = e1; break; }
                }
                if (h < 0) throw new InvalidOperationException("TerrainScatteredTIN: no triangle at a segment's end point");
                while (true) {
                    if (k.Seg[h] >= 0) throw new InvalidOperationException("TerrainScatteredTIN: a breakline or ring piece crosses another one");
                    crossed.Add(h);
                    int g = H[h], g1 = NextEdge(g), g2 = NextEdge(g1), v = V[g2];
                    if (v == w) return -1;
                    if (v == k.Infinite) throw new InvalidOperationException("TerrainScatteredTIN: a segment leaves the triangulation");
                    int ov = ExactPredicates.Orient2d(pu, pw, k.Pts[v]);
                    if (ov == 0) return v;
                    h = ov > 0 ? g1 : g2;
                }
            }

            // a, collinear with u-w, lies on the side of u towards w (coordinate comparisons, exact)
            static bool Ahead(Vector2d pu, Vector2d pw, Vector2d pa)
            {
                if (pw.x != pu.x) return pa.x != pu.x && (pw.x > pu.x) == (pa.x > pu.x);
                return pa.y != pu.y && (pw.y > pu.y) == (pa.y > pu.y);
            }

            int insertHint = -1;

            /// <summary> Replaces the point arrays by copies with room for n points (cloud positions beyond the scan are for line and ring vertices). </summary>
            public void Grow(int n)
            {
                Extend(Cloud, n);
                ux = Cloud.X; uy = Cloud.Y; uz = Cloud.Z;
                State.SetPoints(ux, uy, uz);
            }

            /// <summary> Inserts point u (not a scan point waiting in a list) as a vertex, inside the hull or outside it; returns its kernel id. </summary>
            public int InsertFixedVertex(int u)
            {
                int t = Kernel.LocatePointFrom(ux[u], uy[u], insertHint, out int existing);
                if (existing >= 0) return existing;
                insertHint = Kernel.IsGhost(t) ? -1 : t;
                int kv = Kernel.InsertPointLocated(ux[u], uy[u], t, Kernel.IsGhost(t) ? -1 : FindOnEdge(Kernel, t, ux[u], uy[u]));
                State.EnsureVertexCapacity(kv + 1);
                State.KToU[kv] = u;
                TotalVertices++;
                return kv;
            }

            /// <summary>
            /// The height of the surface at (x, y), rounded once from the exact value; beyond a hull edge (a crossing of a ring with the
            /// hull that was rounded outwards) the height on that edge at the nearest end or by the edge's own line.
            /// </summary>
            public double HeightAt(double x, double y, ref int hint)
            {
                int t = Kernel.LocatePointFrom(x, y, hint, out int existing);
                if (existing >= 0) return uz[State.KToU[existing]];
                if (Kernel.IsGhost(t)) {
                    // along the hull to the side that the point is beside (a point beyond a side can be beyond the next one's line too)
                    for (int turn = 0; ; ) {
                        int k = 0;
                        while (Kernel.V[3 * t + k] != Kernel.Infinite) ++k;
                        int e = NextEdge(3 * t + k);
                        int a = State.KToU[Kernel.V[e]], b = State.KToU[Kernel.V[NextEdge(e)]];
                        double dx = ux[b] - ux[a], dy = uy[b] - uy[a];
                        double s = ((x - ux[a]) * dx + (y - uy[a]) * dy) / (dx * dx + dy * dy);
                        int way = s < 0 ? -1 : s > 1 ? 1 : 0;
                        if (way == 0 || turn == -way)   // (beside the corner between the last two sides: its height)
                            return uz[a] + Math.Max(0, Math.Min(1, s)) * (uz[b] - uz[a]);
                        turn = way;
                        t = Kernel.H[s < 0 ? 3 * t + k : NextEdge(e)] / 3;
                    }
                }
                hint = t;
                return HeightIn(t, x, y);
            }

            /// <summary> the height of the plane of triangle t at (x, y), rounded once from the exact value </summary>
            public double HeightIn(int t, double x, double y)
            {
                int[] kV = Kernel.V, kToU = State.KToU;
                int a = kToU[kV[3 * t]], b = kToU[kV[3 * t + 1]], c = kToU[kV[3 * t + 2]];
                ComputeExactNumeratorAndDet(ux[a], uy[a], uz[a], ux[b], uy[b], uz[b], ux[c], uy[c], uz[c], x, y, 0.0,
                    out var num, out int eNum, out var det, out int eDet);
                return ConstrainedDelaunayMesh2.Builder.RatioToDouble(num, det, eNum - eDet);
            }

            /// <summary> a place P where a segment a-b meets the surface's edges, about a + T (b - a), at height Z; Vertex: the kernel vertex exactly there, or -1 </summary>
            public struct Place { public double T, Z; public int Vertex; public Vector2d P; }

            int[] seen = Array.Empty<int>();
            int seenStamp;
            List<int> hullTriangles, hullVertices, hullEdges;
            List<Place> behindHull;
            readonly Stack<int> sweep = new Stack<int>();

            /// <summary>
            /// Lists where the segment a-b crosses an edge of the surface or runs through a vertex (exact decisions, rounded places, in no
            /// order, a place possibly several times). Between them the surface is linear along the segment. Only for a finished surface:
            /// the hull is remembered. True if an end lies outside the hull.
            /// </summary>
            public bool Profile(Vector2d a, Vector2d b, ref int hint, List<Place> places)
            {
                DelaunayKernel2 k = Kernel;
                places.Clear();
                if (seen.Length < k.TriangleSlots) { seen = new int[k.TriangleSlots]; seenStamp = 0; }
                seenStamp++;
                int start = k.LocatePointFrom(a.x, a.y, hint, out _), end = k.LocatePointFrom(b.x, b.y, hint, out _);
                bool outside = k.IsGhost(start) || k.IsGhost(end);
                if (k.IsGhost(start)) start = end;
                if (!k.IsGhost(start)) {
                    hint = start;
                } else {
                    // both ends outside the hull: the segment may still pass over it, and then over all that its straight line meets
                    FindHull();
                    start = -1;
                    foreach (int t in hullTriangles)
                        if (LineMeets(k, t, a, b)) { start = t; break; }
                    if (start < 0) return true;
                }
                // all triangles that the segment meets are connected across edges that it meets
                sweep.Push(start);
                while (sweep.Count > 0) {
                    int t = sweep.Pop();
                    if (seen[t] == seenStamp) continue;
                    seen[t] = seenStamp;
                    for (int e = 3 * t; e < 3 * t + 3; ++e) {
                        int c = k.V[e], d = k.V[NextEdge(e)];
                        if (c > d) (c, d) = (d, c);   // (the same place from both sides of the edge)
                        Vector2d pc = k.Pts[c], pd = k.Pts[d];
                        int oc = ExactPredicates.Orient2d(a, b, pc), od = ExactPredicates.Orient2d(a, b, pd);
                        if (oc != 0 && oc == od) continue;
                        int oa = ExactPredicates.Orient2d(pc, pd, a), ob = ExactPredicates.Orient2d(pc, pd, b);
                        if (oa != 0 && oa == ob) continue;
                        double zc = uz[State.KToU[c]], zd = uz[State.KToU[d]];
                        if (oc == 0) AddPlace(places, a, b, pc, zc, c);
                        if (od == 0) AddPlace(places, a, b, pd, zd, d);
                        if (oc * od < 0) {
                            double dc = Math.Abs(Area(a, b, pc)), dd = Math.Abs(Area(a, b, pd)), s = dc + dd > 0 ? dc / (dc + dd) : 0.5;
                            AddPlace(places, a, b, new Vector2d(pc.x + s * (pd.x - pc.x), pc.y + s * (pd.y - pc.y)), zc + s * (zd - zc), -1);
                        }
                        int next = k.H[e] / 3;
                        if (!k.IsGhost(next)) sweep.Push(next);
                    }
                }
                return outside;
            }

            void FindHull()
            {
                if (hullTriangles != null) return;
                hullTriangles = new List<int>();
                hullVertices = new List<int>();
                hullEdges = new List<int>();
                for (int e = 0; e < 3 * Kernel.TriangleSlots; ++e) {
                    if (!Kernel.IsGhost(e / 3) || Kernel.IsGhost(Kernel.H[e] / 3)) continue;
                    hullTriangles.Add(Kernel.H[e] / 3);
                    hullEdges.Add(Kernel.H[e]);
                    hullVertices.Add(Kernel.V[e]);
                }
            }

            /// <summary> Adds the vertices of the hull within a distance of a-b: a segment along a hull side that was rounded outwards passes them by. </summary>
            public void AddHullVertices(Vector2d a, Vector2d b, double distance, List<Place> places)
            {
                FindHull();
                double limit = distance * (b - a).Length;
                foreach (int v in hullVertices) {
                    Vector2d p = Kernel.Pts[v];
                    if (Math.Abs(Area(a, b, p)) <= limit) places.Add(new Place { Z = uz[State.KToU[v]], Vertex = -1, P = p });
                }
            }

            /// <summary>
            /// The places for a border piece a-b along the hull: all vertices and points of the surface at most 8 units in the last place behind a
            /// side of the hull and <paramref name="distance"/> off the piece (a ring corner beside the hull is an end of a piece too). A side of
            /// the hull passes by scan points on one straight line that are off it by rounding, so that the surface has a wall there, a few units
            /// thin; a border through these points follows the terrain behind it.
            /// </summary>
            public void PlacesAlongHull(Vector2d a, Vector2d b, double distance, List<Place> places)
            {
                FindHull();
                FindPlacesBehindHull();
                places.Clear();
                double limit = distance * (b - a).Length;
                foreach (Place p in behindHull)
                    if (Math.Abs(Area(a, b, p.P)) <= limit) places.Add(p);
            }

            // From every side c-d of the hull inwards, across the edges of thin triangles only: behind such an edge the next vertex can be as near.
            void FindPlacesBehindHull()
            {
                if (behindHull != null) return;
                behindHull = new List<Place>();
                if (seen.Length < Kernel.TriangleSlots) { seen = new int[Kernel.TriangleSlots]; seenStamp = 0; }
                foreach (int v in hullVertices) behindHull.Add(new Place { Z = uz[State.KToU[v]], Vertex = v, P = Kernel.Pts[v] });
                foreach (int side in hullEdges) {
                    Vector2d c = Kernel.Pts[Kernel.V[side]], d = Kernel.Pts[Kernel.V[NextEdge(side)]];
                    double limit = 8 * Unit(c, d) * (d - c).Length;
                    seenStamp++;
                    sweep.Push(side);
                    while (sweep.Count > 0) {
                        int e = sweep.Pop(), t = e / 3, next = NextEdge(e), last = NextEdge(next), v = Kernel.V[last];
                        if (seen[t] == seenStamp) continue;   // (a vertex can have thin triangles all around)
                        seen[t] = seenStamp;
                        for (int p = State.Slots[t].Head; p >= 0; p = State.Next[p])
                            if (Math.Abs(Area(c, d, new Vector2d(ux[p], uy[p]))) <= limit)
                                behindHull.Add(new Place { Z = uz[p], Vertex = -1, P = new Vector2d(ux[p], uy[p]) });
                        if (Math.Abs(Area(c, d, Kernel.Pts[v])) > limit) continue;
                        behindHull.Add(new Place { Z = uz[State.KToU[v]], Vertex = v, P = Kernel.Pts[v] });
                        // (the two other edges, seen from the triangles behind them)
                        if (!Kernel.IsGhost(Kernel.H[next] / 3)) sweep.Push(Kernel.H[next]);
                        if (!Kernel.IsGhost(Kernel.H[last] / 3)) sweep.Push(Kernel.H[last]);
                    }
                }
            }

            static void AddPlace(List<Place> places, Vector2d a, Vector2d b, Vector2d p, double z, int vertex)
            {
                double dx = b.x - a.x, dy = b.y - a.y, t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / (dx * dx + dy * dy);
                if (t >= 0 && t <= 1) places.Add(new Place { T = t, Z = z, Vertex = vertex, P = vertex >= 0 ? p : new Vector2d(a.x + t * dx, a.y + t * dy) });
            }

            static double Area(Vector2d a, Vector2d b, Vector2d c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);

            // the straight line through a and b meets the closed triangle t (exact)
            static bool LineMeets(DelaunayKernel2 k, int t, Vector2d a, Vector2d b)
            {
                int s = 0;
                for (int e = 3 * t; e < 3 * t + 3; ++e) s += ExactPredicates.Orient2d(a, b, k.Pts[k.V[e]]);
                return Math.Abs(s) != 3;
            }

            /// <summary>
            /// Finds the triangles of the domain: from outside the hull, every fixed ring edge crossed changes the side. Triangles outside
            /// get the tag 1, which splits and flips hand on. False if two ways to a triangle disagree (a fault).
            /// </summary>
            public bool TagDomain()
            {
                DelaunayKernel2 k = Kernel;
                int slots = k.TriangleSlots;
                var side = new sbyte[slots];
                var queue = new Queue<int>();
                for (int t = 0; t < slots; ++t) {
                    if (k.IsGhost(t)) queue.Enqueue(t);
                    else side[t] = -1;
                }
                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    for (int e = 3 * t; e < 3 * t + 3; ++e) {
                        int n = k.H[e] / 3;
                        sbyte want = IsFixed(e, RingEdge) ? (sbyte)(1 - side[t]) : side[t];
                        if (side[n] < 0) { side[n] = want; queue.Enqueue(n); }
                        else if (side[n] != want) return false;
                    }
                }
                for (int t = 0; t < slots; ++t) k.Tag[t] = side[t] == 1 ? 0 : 1;
                return true;
            }

            /// <summary>
            /// After vertices and fixed edges were added and the domain was tagged: gives the points of all changed triangles and of
            /// those outside the domain to the triangles that now hold them. Points outside the domain leave the lists for good and go
            /// to <paramref name="outside"/>.
            /// </summary>
            public bool Reassign(List<int> outside)
            {
                DelaunayKernel2 kernel = Kernel;
                State.EnsureTriCapacity(kernel.TriangleSlots);
                collected.Clear();
                for (int i = 0; i < dirty.Count; ++i) TakePoints(dirty[i], -1);
                dirty.Clear();
                for (int t = 0; t < kernel.TriangleSlots; ++t)
                    if (kernel.Tag[t] != 0) TakePoints(t, -1);
                int hint = -1;
                var place = new int[collected.Count];
                for (int i = 0; i < place.Length; ++i) {
                    if ((++workCounter & 4095) == 0 && cancel())
                        return Cancelled();
                    int p = collected[i];
                    place[i] = -1;
                    int t = kernel.LocatePointFrom(ux[p], uy[p], hint, out int existing);
                    if (existing >= 0) {
                        // a vertex added for a ring is at a scan point: it is that point, with its own height
                        State.KToU[existing] = p;
                        continue;
                    }
                    if (kernel.IsGhost(t))
                        return Fail(TerrainScatteredTINStatus.TriangulationFailed, "point outside convex hull");
                    place[i] = hint = t;
                }
                for (int i = 0; i < place.Length; ++i) {
                    if ((++workCounter & 4095) == 0 && cancel())
                        return Cancelled();
                    if (place[i] < 0) continue;
                    int p = collected[i], t = DomainSide(kernel, place[i], ux[p], uy[p]);
                    if (t < 0) { outside.Add(p); continue; }
                    State.AddPointAndEvaluate(t, p, heap);
                }
                return true;
            }

            /// <summary> per kernel vertex: a corner of a triangle of the domain </summary>
            public bool[] VerticesInDomain()
            {
                var used = new bool[Kernel.VertexCount];
                for (int t = 0; t < Kernel.TriangleSlots; ++t)
                    if (InDomain(Kernel, t))
                        for (int k = 0; k < 3; ++k) used[Kernel.V[3 * t + k]] = true;
                return used;
            }
        }
    }
}
