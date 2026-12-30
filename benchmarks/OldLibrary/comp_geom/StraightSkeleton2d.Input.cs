// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using static g3.StraightSkeleton2dKernel;

// Straight skeleton solver: input validation, oriented rings and planes, and the node, arc and segment helpers of all stages
namespace g3
{
    public partial class StraightSkeleton2d
    {
        partial class Solver
        {
            // =========================================================================
            // Phase 1: Exact input validation, orientation normalization, initial SLAV
            // =========================================================================

            sealed class RawRing
            {
                public int RingIndex; // -1 outer, >= 0 hole
                public Vector2d[] WorldVerts;
                public Vector2d[] NormVerts;
                public int[] OrigVertIndices;
                public int[] OrigEdgeIndices;
            }

            StraightSkeleton2dResult ValidateAndInitialize()
            {
                if (polygon == null || polygon.Outer == null || polygon.Outer.VertexCount < 3)
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, "Polygon outer ring is null or has fewer than 3 vertices.");

                var allWorldPts = new List<Vector2d>(polygon.VertexCount);
                for (int i = 0; i < polygon.Outer.VertexCount; ++i)
                    allWorldPts.Add(polygon.Outer[i]);

                int holeCount = polygon.Holes != null ? polygon.Holes.Count : 0;
                for (int h = 0; h < holeCount; ++h) {
                    Polygon2d hole = polygon.Holes[h];
                    if (hole == null || hole.VertexCount < 3)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, $"Hole {h} is null or has fewer than 3 vertices.");
                    for (int i = 0; i < hole.VertexCount; ++i)
                        allWorldPts.Add(hole[i]);
                }

                if (!TryBuildFrame(allWorldPts, out frame, out string frameErr))
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, frameErr);

                hasMaxTime = !double.IsPositiveInfinity(options.MaxTime);
                if (hasMaxTime) {
                    maxTimeWorld = options.MaxTime;
                    maxTimeNorm = frame.ScaleTimeToNormalized(maxTimeWorld);
                    if (!MathUtil.IsFinite(maxTimeNorm) || maxTimeNorm <= 0.0 ||
                        frame.ScaleTimeToWorld(maxTimeNorm) != maxTimeWorld) {
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, "MaxTime cannot be represented exactly in the normalized coordinate frame.");
                    }
                }

                // Extract & orient rings: outer CCW (signed area > 0), holes CW (signed area < 0)
                var rings = new List<RawRing>(1 + holeCount);
                if (!BuildOrientedRing(-1, polygon.Outer, wantCCW: true, out RawRing outerRing, out string ringErr))
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, ringErr);
                rings.Add(outerRing);

                for (int h = 0; h < holeCount; ++h) {
                    if (!BuildOrientedRing(h, polygon.Holes[h], wantCCW: false, out RawRing holeRing, out string hErr))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, hErr);
                    rings.Add(holeRing);
                }

                // Exact non-intersection check across ALL edges of all rings (sweep-line on X intervals)
                if (!VerifyAllRingsSimpleAndDisjoint(rings, out string simpleErr))
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, simpleErr);

                // Exact hole containment & non-nesting check
                for (int h = 1; h < rings.Count; ++h) {
                    Vector2d witness = rings[h].NormVerts[0];
                    if (!ExactPointStrictlyInRing(rings[0].NormVerts, witness))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, $"Hole {h - 1} is not strictly inside the outer ring.");
                    for (int h2 = 1; h2 < rings.Count; ++h2) {
                        if (h2 == h) continue;
                        if (ExactPointStrictlyInRing(rings[h2].NormVerts, witness))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, $"Hole {h - 1} lies inside hole {h2 - 1}.");
                    }
                }

                // Compute normalized outer bounding box and exact proven global upper bound on skeleton time
                bboxMinX = double.PositiveInfinity; bboxMaxX = double.NegativeInfinity;
                bboxMinY = double.PositiveInfinity; bboxMaxY = double.NegativeInfinity;
                for (int i = 0; i < outerRing.NormVerts.Length; ++i) {
                    Vector2d p = outerRing.NormVerts[i];
                    if (p.x < bboxMinX) bboxMinX = p.x;
                    if (p.x > bboxMaxX) bboxMaxX = p.x;
                    if (p.y < bboxMinY) bboxMinY = p.y;
                    if (p.y > bboxMaxY) bboxMaxY = p.y;
                }
                double spanX = ExactInterval.Up(bboxMaxX - bboxMinX);
                double spanY = ExactInterval.Up(bboxMaxY - bboxMinY);
                tGlobalMax = ExactInterval.Up(spanX + spanY);
                if (hasMaxTime && maxTimeNorm < tGlobalMax)
                    tGlobalMax = ExactInterval.Up(maxTimeNorm);

                totalInputEdges = 0;
                for (int r = 0; r < rings.Count; ++r)
                    totalInputEdges += rings[r].NormVerts.Length;

                maxWorkSteps = options.MaxWorkSteps > 0
                    ? (long)options.MaxWorkSteps
                    : Math.Max(2_000_000L, 40_000L * totalInputEdges);

                inputEdges = new InputEdge[totalInputEdges];
                heap = new EventMinHeap(this);

                // Build initial nodes, RoofPlanes, InputEdges, WaveSegments, and WaveVertices
                int edgeCursor = 0;
                for (int r = 0; r < rings.Count; ++r) {
                    RawRing ring = rings[r];
                    int m = ring.NormVerts.Length;
                    var ringNodeIds = new int[m];
                    for (int i = 0; i < m; ++i) {
                        ringNodeIds[i] = AddInputNode(ring.WorldVerts[i], ring.NormVerts[i], ring.RingIndex, ring.OrigVertIndices[i]);
                    }

                    var ringSegs = new WaveSegment[m];
                    var ringVerts = new WaveVertex[m];
                    for (int i = 0; i < m; ++i) {
                        int next = (i + 1) % m;
                        int eid = edgeCursor++;
                        var plane = CreatePlane(ring.NormVerts[i], ring.NormVerts[next], isVertical: false);
                        var ie = new InputEdge(eid, ring.RingIndex, ring.OrigEdgeIndices[i], ringNodeIds[i], ringNodeIds[next], plane);
                        inputEdges[eid] = ie;

                        var seg = CreateSegment(eid);
                        ringSegs[i] = seg;
                    }

                    for (int i = 0; i < m; ++i) {
                        int prev = (i - 1 + m) % m;
                        WaveVertex v = CreateVertex(ringNodeIds[i]);
                        v.InSeg = ringSegs[prev];
                        v.OutSeg = ringSegs[i];
                        ringSegs[prev].End = v;
                        ringSegs[i].Start = v;

                        int dSign = Det2Sign(v.InSeg.Plane, v.OutSeg.Plane);
                        if (dSign < 0) {
                            v.IsReflex = true;
                        } else if (dSign == 0) {
                            int dotSign = DotDirSign(v.InSeg.Plane, v.OutSeg.Plane);
                            if (dotSign <= 0)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, "Polygon contains a 180-degree foldback spike.");
                            // 180-degree forward collinear corner: vertical bisector plane perpendicular to OutSeg through vertex i
                            v.CollinearPlane = CreatePlane(ring.NormVerts[i], ring.NormVerts[(i + 1) % m], isVertical: true);
                        }
                        ringVerts[i] = v;
                    }
                }

                // Schedule initial edge events and initial reflex split events
                for (int i = 0; i < allSegments.Count; ++i) {
                    if (!TryScheduleEdgeEvent(allSegments[i]))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable initial edge event.", workSteps);
                }

                // Build certified 3D dual-plane BVH once over all input edges (O(n log n))
                BuildSplitPlaneBvh();

                for (int i = 0; i < allVertices.Count; ++i) {
                    WaveVertex v = allVertices[i];
                    if (v.IsReflex) {
                        if (!AdvanceAndScheduleNextSplit(v)) {
                            if (budgetExceeded)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps) during initialization.", workSteps);
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable initial split event.", workSteps);
                        }
                    }
                }

                return null;
            }

            bool BuildOrientedRing(int ringIndex, Polygon2d poly, bool wantCCW, out RawRing ring, out string error)
            {
                ring = null;
                error = null;
                int m = poly.VertexCount;
                var world = new Vector2d[m];
                var norm = new Vector2d[m];
                var origV = new int[m];
                var origE = new int[m];
                for (int i = 0; i < m; ++i) {
                    world[i] = poly[i];
                    norm[i] = frame.ToNormalized(poly[i]);
                    origV[i] = i;
                    origE[i] = i;
                }

                // Check zero-length edges
                for (int i = 0; i < m; ++i) {
                    int next = (i + 1) % m;
                    if (norm[i].x == norm[next].x && norm[i].y == norm[next].y) {
                        error = ringIndex < 0
                            ? $"Outer ring has zero-length edge at vertex {i}."
                            : $"Hole {ringIndex} has zero-length edge at vertex {i}.";
                        return false;
                    }
                }

                // Exact signed twice-area in normalized coordinates
                ExactDyadic twiceArea = ExactDyadic.Zero;
                for (int i = 0; i < m; ++i) {
                    int next = (i + 1) % m;
                    ExactDyadic xi = ExactDyadic.Of(norm[i].x), yi = ExactDyadic.Of(norm[i].y);
                    ExactDyadic xn = ExactDyadic.Of(norm[next].x), yn = ExactDyadic.Of(norm[next].y);
                    twiceArea = twiceArea + (xi * yn - yi * xn);
                }
                if (twiceArea.Sign == 0) {
                    error = ringIndex < 0 ? "Outer ring has zero area." : $"Hole {ringIndex} has zero area.";
                    return false;
                }

                bool isCCW = twiceArea.Sign > 0;
                if (isCCW != wantCCW) {
                    // Reverse vertex order while preserving exact caller edge mapping:
                    // original edge k connected origV[k] -> origV[(k+1)%m].
                    // Reversed vertex sequence: rev[j] = old[m - 1 - j].
                    // Reversed edge j connects old[m - 1 - j] -> old[(m - 2 - j + m) % m], which is original edge (m - 2 - j + m) % m.
                    var rWorld = new Vector2d[m];
                    var rNorm = new Vector2d[m];
                    var rOrigV = new int[m];
                    var rOrigE = new int[m];
                    for (int j = 0; j < m; ++j) {
                        int oi = m - 1 - j;
                        rWorld[j] = world[oi];
                        rNorm[j] = norm[oi];
                        rOrigV[j] = origV[oi];
                        rOrigE[j] = (m - 2 - j + m) % m;
                    }
                    world = rWorld;
                    norm = rNorm;
                    origV = rOrigV;
                    origE = rOrigE;
                }

                // Check for 180-degree foldback spikes
                for (int i = 0; i < m; ++i) {
                    Vector2d a = norm[(i - 1 + m) % m];
                    Vector2d b = norm[i];
                    Vector2d c = norm[(i + 1) % m];
                    if (ExactPredicates.Orient2d(a, b, c) == 0) {
                        ExactDyadic dx1 = ExactDyadic.Of(b.x) - ExactDyadic.Of(a.x);
                        ExactDyadic dy1 = ExactDyadic.Of(b.y) - ExactDyadic.Of(a.y);
                        ExactDyadic dx2 = ExactDyadic.Of(c.x) - ExactDyadic.Of(b.x);
                        ExactDyadic dy2 = ExactDyadic.Of(c.y) - ExactDyadic.Of(b.y);
                        if ((dx1 * dx2 + dy1 * dy2).Sign <= 0) {
                            error = ringIndex < 0
                                ? $"Outer ring has a 180-degree foldback spike at vertex {origV[i]}."
                                : $"Hole {ringIndex} has a 180-degree foldback spike at vertex {origV[i]}.";
                            return false;
                        }
                    }
                }

                ring = new RawRing {
                    RingIndex = ringIndex,
                    WorldVerts = world,
                    NormVerts = norm,
                    OrigVertIndices = origV,
                    OrigEdgeIndices = origE
                };
                return true;
            }

            readonly struct InputSegItem
            {
                public readonly int RingIdx;
                public readonly int LocalIdx;
                public readonly int RingLen;
                public readonly Vector2d A;
                public readonly Vector2d B;
                public readonly double MinX, MaxX, MinY, MaxY;

                public InputSegItem(int ringIdx, int localIdx, int ringLen, Vector2d a, Vector2d b)
                {
                    RingIdx = ringIdx;
                    LocalIdx = localIdx;
                    RingLen = ringLen;
                    A = a; B = b;
                    MinX = a.x < b.x ? a.x : b.x;
                    MaxX = a.x > b.x ? a.x : b.x;
                    MinY = a.y < b.y ? a.y : b.y;
                    MaxY = a.y > b.y ? a.y : b.y;
                }
            }

            static bool VerifyAllRingsSimpleAndDisjoint(List<RawRing> rings, out string error)
            {
                error = null;
                int total = 0;
                for (int r = 0; r < rings.Count; ++r) total += rings[r].NormVerts.Length;
                var segs = new InputSegItem[total];
                int k = 0;
                for (int r = 0; r < rings.Count; ++r) {
                    Vector2d[] nv = rings[r].NormVerts;
                    int m = nv.Length;
                    for (int i = 0; i < m; ++i)
                        segs[k++] = new InputSegItem(r, i, m, nv[i], nv[(i + 1) % m]);
                }

                // Sweep-line by MinX
                Array.Sort(segs, (x, y) => {
                    int c = x.MinX.CompareTo(y.MinX);
                    if (c != 0) return c;
                    c = x.MaxX.CompareTo(y.MaxX);
                    if (c != 0) return c;
                    c = x.RingIdx.CompareTo(y.RingIdx);
                    return c != 0 ? c : x.LocalIdx.CompareTo(y.LocalIdx);
                });

                for (int i = 0; i < segs.Length; ++i) {
                    InputSegItem si = segs[i];
                    for (int j = i + 1; j < segs.Length; ++j) {
                        InputSegItem sj = segs[j];
                        if (sj.MinX > si.MaxX) break;
                        if (sj.MinY > si.MaxY || si.MinY > sj.MaxY) continue;

                        if (si.RingIdx == sj.RingIdx) {
                            int diff = Math.Abs(si.LocalIdx - sj.LocalIdx);
                            if (diff == 1 || diff == si.RingLen - 1)
                                continue; // adjacent edges share endpoint (already verified non-spike)
                        }

                        if (ExactSegmentsIntersect(si.A, si.B, sj.A, sj.B)) {
                            error = si.RingIdx == sj.RingIdx
                                ? $"Ring {si.RingIdx} is self-intersecting or self-touching."
                                : $"Rings {si.RingIdx} and {sj.RingIdx} intersect or touch.";
                            return false;
                        }
                    }
                }
                return true;
            }

            static bool ExactSegmentsIntersect(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                int o1 = ExactPredicates.Orient2d(a, b, c);
                int o2 = ExactPredicates.Orient2d(a, b, d);
                int o3 = ExactPredicates.Orient2d(c, d, a);
                int o4 = ExactPredicates.Orient2d(c, d, b);

                if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) &&
                    ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)))
                    return true;

                if (o1 == 0 && OnSegmentClosed(a, b, c)) return true;
                if (o2 == 0 && OnSegmentClosed(a, b, d)) return true;
                if (o3 == 0 && OnSegmentClosed(c, d, a)) return true;
                if (o4 == 0 && OnSegmentClosed(c, d, b)) return true;
                return false;
            }

            static bool OnSegmentClosed(Vector2d a, Vector2d b, Vector2d p)
            {
                return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
                       p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
            }

            /// <summary> Exact horizontal ray-casting point-in-ring test (assuming p is not on the ring boundary). </summary>
            static bool ExactPointStrictlyInRing(Vector2d[] ring, Vector2d p)
            {
                int winding = 0;
                int m = ring.Length;
                for (int i = 0; i < m; ++i) {
                    Vector2d a = ring[i];
                    Vector2d b = ring[(i + 1) % m];
                    if (a.y <= p.y) {
                        if (b.y > p.y && ExactPredicates.Orient2d(a, b, p) > 0)
                            winding++;
                    } else {
                        if (b.y <= p.y && ExactPredicates.Orient2d(a, b, p) < 0)
                            winding--;
                    }
                }
                return winding != 0;
            }

            // =========================================================================
            // Allocation helpers
            // =========================================================================

            RoofPlane CreatePlane(Vector2d u, Vector2d v, bool isVertical)
            {
                var p = new RoofPlane(allPlanes.Count, u, v, isVertical);
                allPlanes.Add(p);
                return p;
            }

            int AddInputNode(Vector2d worldPos, Vector2d normPos, int sourceRing, int sourceVert)
            {
                int id = nodes.Count;
                nodes.Add(new StraightSkeleton2dNode(id, worldPos, 0.0, true, sourceRing, sourceVert));
                nodeRefs.Add(CompactNodeRef.FromInput(normPos));
                return id;
            }

            int AddEventNode(Vector2d worldPos, double worldTime, in EventTriple ev)
            {
                int id = nodes.Count;
                nodes.Add(new StraightSkeleton2dNode(id, worldPos, worldTime, false, -2, -1));
                nodeRefs.Add(CompactNodeRef.FromEvent(ev));
                return id;
            }

            int AddTruncationNode(Vector2d worldPos, double worldTime, RoofPlane pA, RoofPlane pB, double tNorm)
            {
                int id = nodes.Count;
                nodes.Add(new StraightSkeleton2dNode(id, worldPos, worldTime, false, -2, -1));
                nodeRefs.Add(CompactNodeRef.FromTruncation(pA, pB, tNorm));
                return id;
            }

            int AddCutHitNode(Vector2d worldPos, double worldTime)
            {
                int id = nodes.Count;
                nodes.Add(new StraightSkeleton2dNode(id, worldPos, worldTime, false, -2, -1));
                nodeRefs.Add(default(CompactNodeRef));
                return id;
            }

            int FindCoplanar(int edgeId)
            {
                if (coplanarParent == null) return edgeId;
                while (coplanarParent[edgeId] != edgeId) {
                    coplanarParent[edgeId] = coplanarParent[coplanarParent[edgeId]];
                    edgeId = coplanarParent[edgeId];
                }
                return edgeId;
            }

            void UnionCoplanar(int a, int b)
            {
                if (coplanarParent == null) {
                    coplanarParent = new int[totalInputEdges];
                    for (int i = 0; i < totalInputEdges; ++i) coplanarParent[i] = i;
                }
                int ra = FindCoplanar(a);
                int rb = FindCoplanar(b);
                if (ra == rb) return;
                if (ra < rb) coplanarParent[rb] = ra;
                else coplanarParent[ra] = rb;
            }

            void AddArc(int startNode, int endNode, int leftFace, int rightFace, bool isRidge, bool isTruncation)
            {
                if (startNode == endNode) return;
                arcs.Add(new StraightSkeleton2dArc(arcs.Count, startNode, endNode, leftFace, rightFace, isRidge, isTruncation));
            }

            void MarkInputEdgeChanged(int inputEdgeId)
            {
                if (trackBatchEdgeChanges && batchChangedEdgeSet.Add(inputEdgeId))
                    batchChangedEdgeIds.Add(inputEdgeId);
            }

            WaveSegment CreateSegment(int inputEdgeId)
            {
                var seg = new WaveSegment(allSegments.Count, inputEdgeId, inputEdges[inputEdgeId].Plane);
                allSegments.Add(seg);
                List<WaveSegment> active = inputEdges[inputEdgeId].ActiveSegments;
                active.Add(seg);
                if (active.Count == 1 && bvhNodes != null)
                    UpdateBvhEdgeAlive(inputEdgeId, +1);
                MarkInputEdgeChanged(inputEdgeId);
                return seg;
            }

            void KillSegment(WaveSegment seg)
            {
                if (!seg.Alive) return;
                seg.Alive = false;
                List<WaveSegment> active = inputEdges[seg.InputEdgeId].ActiveSegments;
                active.Remove(seg);
                if (active.Count == 0 && bvhNodes != null)
                    UpdateBvhEdgeAlive(seg.InputEdgeId, -1);
                MarkInputEdgeChanged(seg.InputEdgeId);
            }

            WaveVertex CreateVertex(int startNodeId)
            {
                var v = new WaveVertex(allVertices.Count, startNodeId);
                allVertices.Add(v);
                return v;
            }

            // =========================================================================
            // Edge & Split Event Generation (zero epsilon, exact 3-plane times)
            // =========================================================================

            bool TryScheduleEdgeEvent(WaveSegment seg)
            {
                if (!seg.Alive || seg.Start == null || seg.End == null) return true;
                if (seg.Start.IsAntiparallel || seg.End.IsAntiparallel) return true;

                RoofPlane pStart = seg.Start.PlaneForOutSegStart();
                RoofPlane pEdge = seg.Plane;
                RoofPlane pEnd = seg.End.PlaneForInSegEnd();

                int dStart = Det2Sign(pStart, pEdge);
                int dEnd = Det2Sign(pEdge, pEnd);
                if (dStart == 0 || dEnd == 0) return true;

                ExactSignResult mSign = TryCreateEventTriple(pStart, pEdge, pEnd, maxRadicalBits, out EventTriple triple, computeXY: false);
                if (mSign == ExactSignResult.Undecidable) {
                    predicateUndecidable = true;
                    undecidableReason = "Exact denominator sign for edge event exceeded radical precision budget.";
                    return false;
                }
                if (mSign == ExactSignResult.Zero) return true; // constant length

                // Universal shrinking condition: d(length)/dt = -L_j * M_ijk / (D_ij * D_jk) < 0  <=>  sign(M) == sign(D_ij) * sign(D_jk)
                int wantSignM = dStart * dEnd;
                if ((int)mSign != wantSignM) return true; // edge is growing

                // Must be >= current simulation time (and <= tGlobalMax)
                ExactSignResult cmpNow = CompareToCurrentTime(ref triple);
                if (cmpNow == ExactSignResult.Undecidable) {
                    predicateUndecidable = true;
                    undecidableReason = "Comparing edge event time to current time exceeded radical precision budget.";
                    return false;
                }
                if (cmpNow == ExactSignResult.Negative) return true; // in the past (already passed / diverging)

                if (triple.TimeInterval.Lo > tGlobalMax) return true;

                heap.Push(new QueueEvent(nextEventSeq++, triple, seg));
                return !predicateUndecidable;
            }

            ExactSignResult CompareToCurrentTime(ref EventTriple t)
            {
                if (!hasCurrentTime)
                    return CompareEventTimeToDouble(t, 0.0, maxRadicalBits);
                return CompareEventTimes(ref t, ref currentTimeEvent, maxRadicalBits);
            }
        }
    }
}
