// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using static g3.StraightSkeleton2dKernel;

// Straight skeleton solver: split events, the split-plane BVH and the deferred candidates
namespace g3
{
    public partial class StraightSkeleton2d
    {
        partial class Solver
        {
            bool AdvanceAndScheduleNextSplit(WaveVertex v)
            {
                EventTriple unused = default(EventTriple);
                return AdvanceAndScheduleNextSplit(v, out _, checkSameTime: false, ref unused);
            }

            /// <summary>
            /// Advances reflex vertex <paramref name="v"/> to its next candidate split event strictly after its cursor
            /// <c>(SplitCursorTime, SplitCursorEdgeId)</c> in lexicographic order.
            /// If <paramref name="checkSameTime"/> is true and the next candidate has exact time equal to
            /// <paramref name="batchTime"/>, returns it in <paramref name="sameTimeEvent"/> instead of pushing to the heap.
            /// </summary>
            bool AdvanceAndScheduleNextSplit(
                WaveVertex v,
                out QueueEvent? sameTimeEvent,
                bool checkSameTime,
                ref EventTriple batchTime)
            {
                sameTimeEvent = null;
                if (!v.Alive || !v.IsReflex || v.SplitExhausted) return true;

                while (true) {
                    if (v.SplitCache == null || v.SplitCachePos >= v.SplitCache.Count) {
                        if (!RefillSplitCache(v)) return false;
                        if (v.SplitCache == null || v.SplitCache.Count == 0) {
                            v.SplitExhausted = true;
                            return true;
                        }
                    }

                    SplitCandidate cand = v.SplitCache[v.SplitCachePos++];
                    v.HasSplitCursor = true;
                    v.SplitCursorTime = cand.Triple;
                    v.SplitCursorEdgeId = cand.TargetEdgeId;

                    // Skip candidates whose target input edge has already completely died
                    if (inputEdges[cand.TargetEdgeId].ActiveSegments.Count == 0)
                        continue;

                    if (checkSameTime) {
                        ExactSignResult cmp = CompareEventTimes(ref cand.Triple, ref batchTime, maxRadicalBits);
                        if (cmp == ExactSignResult.Undecidable) {
                            predicateUndecidable = true;
                            undecidableReason = "Comparing rescan split event against current batch time exceeded radical precision budget.";
                            return false;
                        }
                        v.SplitCursorTime = cand.Triple;
                        if (cmp == ExactSignResult.Zero) {
                            sameTimeEvent = new QueueEvent(nextEventSeq++, cand.Triple, v, cand.TargetEdgeId);
                            return true;
                        }
                        if (cmp == ExactSignResult.Negative) {
                            predicateUndecidable = true;
                            undecidableReason = "Split candidate cursor regressed below current batch time.";
                            return false;
                        }
                    }

                    heap.Push(new QueueEvent(nextEventSeq++, cand.Triple, v, cand.TargetEdgeId));
                    return !predicateUndecidable;
                }
            }

            // =========================================================================
            // Certified 3D Dual-Plane BVH over Normalized Supporting Planes (#3441)
            // =========================================================================

            void BuildSplitPlaneBvh()
            {
                if (totalInputEdges <= SplitBvhLeafSize) {
                    bvhNodes = null;
                    return;
                }

                var iaArr = new ExactInterval[totalInputEdges];
                var ibArr = new ExactInterval[totalInputEdges];
                var icArr = new ExactInterval[totalInputEdges];
                var midA = new double[totalInputEdges];
                var midB = new double[totalInputEdges];
                var midC = new double[totalInputEdges];
                var midX = new double[totalInputEdges];
                var midY = new double[totalInputEdges];
                bvhEdgeOrder = new int[totalInputEdges];
                bvhLeafOfEdge = new int[totalInputEdges];

                for (int k = 0; k < totalInputEdges; ++k) {
                    bvhEdgeOrder[k] = k;
                    RoofPlane p = inputEdges[k].Plane;
                    ExactInterval ia = p.iA / p.iL;
                    ExactInterval ib = p.iB / p.iL;
                    ExactInterval ic = p.iC / p.iL;

                    double aLo = Math.Max(-1.0, ia.Lo), aHi = Math.Min(1.0, ia.Hi);
                    if (double.IsNaN(aLo) || double.IsNaN(aHi) || aLo > aHi) { aLo = -1.0; aHi = 1.0; }
                    ia = new ExactInterval(aLo, aHi);

                    double bLo = Math.Max(-1.0, ib.Lo), bHi = Math.Min(1.0, ib.Hi);
                    if (double.IsNaN(bLo) || double.IsNaN(bHi) || bLo > bHi) { bLo = -1.0; bHi = 1.0; }
                    ib = new ExactInterval(bLo, bHi);

                    if (double.IsNaN(ic.Lo) || double.IsNaN(ic.Hi) || ic.Lo > ic.Hi)
                        ic = new ExactInterval(double.NegativeInfinity, double.PositiveInfinity);

                    iaArr[k] = ia;
                    ibArr[k] = ib;
                    icArr[k] = ic;
                    midA[k] = 0.5 * (ia.Lo + ia.Hi);
                    midB[k] = 0.5 * (ib.Lo + ib.Hi);
                    double mc = 0.5 * (ic.Lo + ic.Hi);
                    midC[k] = MathUtil.IsFinite(mc) ? mc : 0.0;
                    midX[k] = 0.5 * (p.U.x + p.V.x);
                    midY[k] = 0.5 * (p.U.y + p.V.y);
                }

                var nodeList = new List<SplitBvhNode>((totalInputEdges / 4) + 16);

                int BuildRecursive(int start, int count, int parent)
                {
                    int nodeIdx = nodeList.Count;
                    nodeList.Add(default(SplitBvhNode));

                    double aLo = double.PositiveInfinity, aHi = double.NegativeInfinity;
                    double bLo = double.PositiveInfinity, bHi = double.NegativeInfinity;
                    double minMa = double.PositiveInfinity, maxMa = double.NegativeInfinity;
                    double minMb = double.PositiveInfinity, maxMb = double.NegativeInfinity;
                    double minMc = double.PositiveInfinity, maxMc = double.NegativeInfinity;
                    double minMx = double.PositiveInfinity, maxMx = double.NegativeInfinity;
                    double minMy = double.PositiveInfinity, maxMy = double.NegativeInfinity;

                    for (int i = start; i < start + count; ++i) {
                        int e = bvhEdgeOrder[i];
                        ExactInterval ia = iaArr[e], ib = ibArr[e];
                        if (ia.Lo < aLo) aLo = ia.Lo; if (ia.Hi > aHi) aHi = ia.Hi;
                        if (ib.Lo < bLo) bLo = ib.Lo; if (ib.Hi > bHi) bHi = ib.Hi;
                        double ma = midA[e], mb = midB[e], mc = midC[e], mx = midX[e], my = midY[e];
                        if (ma < minMa) minMa = ma; if (ma > maxMa) maxMa = ma;
                        if (mb < minMb) minMb = mb; if (mb > maxMb) maxMb = mb;
                        if (mc < minMc) minMc = mc; if (mc > maxMc) maxMc = mc;
                        if (mx < minMx) minMx = mx; if (mx > maxMx) maxMx = mx;
                        if (my < minMy) minMy = my; if (my > maxMy) maxMy = my;
                    }

                    // Reparameterize all supporting lines in this subtree around the subtree's 2D center (cx, cy):
                    //   a_k * x + b_k * y + c_k == a_k * (x - cx) + b_k * (y - cy) + (a_k * cx + b_k * cy + c_k)
                    // This eliminates interval dependency blow-up between (a_k, b_k) and c_k for spatially localized edges.
                    double cx = 0.5 * (minMx + maxMx);
                    double cy = 0.5 * (minMy + maxMy);
                    if (!MathUtil.IsFinite(cx)) cx = 0.0;
                    if (!MathUtil.IsFinite(cy)) cy = 0.0;
                    ExactInterval iCx = ExactInterval.Of(cx);
                    ExactInterval iCy = ExactInterval.Of(cy);

                    double cLocLo = double.PositiveInfinity, cLocHi = double.NegativeInfinity;
                    for (int i = start; i < start + count; ++i) {
                        int e = bvhEdgeOrder[i];
                        RoofPlane pe = inputEdges[e].Plane;
                        ExactInterval cLoc = !pe.IsVertical
                            ? (iaArr[e] * (iCx - ExactInterval.Of(pe.U.x)) + ibArr[e] * (iCy - ExactInterval.Of(pe.U.y)))
                            : (iaArr[e] * iCx + ibArr[e] * iCy + icArr[e]);
                        if (cLoc.Lo < cLocLo) cLocLo = cLoc.Lo;
                        if (cLoc.Hi > cLocHi) cLocHi = cLoc.Hi;
                    }
                    if (double.IsNaN(cLocLo) || double.IsNaN(cLocHi) || cLocLo > cLocHi) {
                        cLocLo = double.NegativeInfinity;
                        cLocHi = double.PositiveInfinity;
                    }

                    var node = new SplitBvhNode {
                        BoxA = new ExactInterval(aLo, aHi),
                        BoxB = new ExactInterval(bLo, bHi),
                        BoxCLocal = new ExactInterval(cLocLo, cLocHi),
                        AnchorX = cx,
                        AnchorY = cy,
                        Parent = parent,
                        AliveCount = count
                    };

                    if (count <= SplitBvhLeafSize) {
                        node.Left = start;
                        node.Right = -count;
                        nodeList[nodeIdx] = node;
                        for (int i = start; i < start + count; ++i)
                            bvhLeafOfEdge[bvhEdgeOrder[i]] = nodeIdx;
                        return nodeIdx;
                    }

                    double spanA = maxMa - minMa;
                    double spanB = maxMb - minMb;
                    double spanC = maxMc - minMc;
                    double[] keys = (spanA >= spanB && spanA >= spanC)
                        ? midA
                        : (spanB >= spanC ? midB : midC);

                    Array.Sort(bvhEdgeOrder, start, count, Comparer<int>.Create((x, y) => {
                        int cmp = keys[x].CompareTo(keys[y]);
                        return cmp != 0 ? cmp : x.CompareTo(y);
                    }));

                    int leftCount = count >> 1;
                    int leftChild = BuildRecursive(start, leftCount, nodeIdx);
                    int rightChild = BuildRecursive(start + leftCount, count - leftCount, nodeIdx);
                    node.Left = leftChild;
                    node.Right = rightChild;
                    nodeList[nodeIdx] = node;
                    return nodeIdx;
                }

                BuildRecursive(0, totalInputEdges, -1);
                bvhNodes = nodeList.ToArray();
                bvhHeap = new BvhQueueItem[Math.Max(16, bvhNodes.Length)];
                bvhHeapCount = 0;
            }

            void UpdateBvhEdgeAlive(int edgeId, int delta)
            {
                int cur = bvhLeafOfEdge[edgeId];
                while (cur >= 0) {
                    bvhNodes[cur].AliveCount += delta;
                    cur = bvhNodes[cur].Parent;
                }
            }

            [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
            void BvhHeapPush(double tLo, int nodeIdx)
            {
                if (bvhHeapCount == bvhHeap.Length)
                    Array.Resize(ref bvhHeap, bvhHeap.Length * 2);
                int i = bvhHeapCount++;
                while (i > 0) {
                    int parent = (i - 1) >> 1;
                    BvhQueueItem p = bvhHeap[parent];
                    if (tLo < p.TLo || (tLo == p.TLo && nodeIdx < p.NodeIdx)) {
                        bvhHeap[i] = p;
                        i = parent;
                    } else {
                        break;
                    }
                }
                bvhHeap[i] = new BvhQueueItem(tLo, nodeIdx);
            }

            [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
            BvhQueueItem BvhHeapPop()
            {
                BvhQueueItem root = bvhHeap[0];
                int n = --bvhHeapCount;
                if (n > 0) {
                    BvhQueueItem last = bvhHeap[n];
                    int i = 0;
                    while (true) {
                        int left = (i << 1) + 1;
                        if (left >= n) break;
                        int smallest = left;
                        int right = left + 1;
                        if (right < n) {
                            BvhQueueItem rl = bvhHeap[left], rr = bvhHeap[right];
                            if (rr.TLo < rl.TLo || (rr.TLo == rl.TLo && rr.NodeIdx < rl.NodeIdx))
                                smallest = right;
                        }
                        BvhQueueItem sm = bvhHeap[smallest];
                        if (sm.TLo < last.TLo || (sm.TLo == last.TLo && sm.NodeIdx < last.NodeIdx)) {
                            bvhHeap[i] = sm;
                            i = smallest;
                        } else {
                            break;
                        }
                    }
                    bvhHeap[i] = last;
                }
                return root;
            }

            /// <summary>
            /// Evaluates sound certified interval bounds for dual-plane BVH node <paramref name="node"/> against reflex
            /// vertex <paramref name="pre"/> on <c>[tMinLo, tMaxHi]</c>. Returns false iff every edge in the subtree is
            /// mathematically proven dead, non-approaching (<c>M &gt;= 0</c>), or outside <c>[tMinLo, tMaxHi]</c>.
            /// </summary>
            [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
            static bool TryBoundBvhNode(
                in SplitBvhNode node,
                in SplitVertexPrecomp pre,
                double tMinLo,
                double tMaxHi,
                in ExactInterval iXMin, in ExactInterval iYMin,
                in ExactInterval iXMax, in ExactInterval iYMax,
                out double tNodeLo)
            {
                tNodeLo = tMinLo;
                if (node.AliveCount <= 0) return false;

                // Approaching rate R_k = 1 - (a_k * vx + b_k * vy) > 0 <=> M_ijk < 0 (since L_k > 0 and D_ij < 0)
                ExactInterval iR = ExactInterval.Of(1.0) - (node.BoxA * pre.Vx + node.BoxB * pre.Vy);
                if (iR.Hi <= 0.0) return false;

                // Signed distance at tMinLo via exact local anchor identity:
                //   D_k(t) = a_k * (x(t) - AnchorX) + b_k * (y(t) - AnchorY) + cLocal_k - t
                ExactInterval iDxMin = iXMin - ExactInterval.Of(node.AnchorX);
                ExactInterval iDyMin = iYMin - ExactInterval.Of(node.AnchorY);
                ExactInterval iDMin = node.BoxA * iDxMin + node.BoxB * iDyMin + node.BoxCLocal - ExactInterval.Of(tMinLo);
                if (iDMin.Hi < 0.0) return false;

                // Certified lower bound on earliest hit time t_k = tMinLo + D_k(tMinLo) / R_k
                if (iDMin.Lo > 0.0 && MathUtil.IsFinite(iDMin.Lo) && MathUtil.IsFinite(iR.Hi)) {
                    double dtLo = ExactInterval.Down(iDMin.Lo / iR.Hi);
                    if (!double.IsNaN(dtLo) && dtLo > 0.0) {
                        double candLo = ExactInterval.Down(tMinLo + dtLo);
                        if (!double.IsNaN(candLo) && candLo > tNodeLo)
                            tNodeLo = candLo;
                    }
                    if (tNodeLo > tMaxHi) return false;
                }

                // Signed distance D_k(tMaxHi) > 0 certifies every approaching edge hits strictly after tMaxHi
                if (MathUtil.IsFinite(tMaxHi)) {
                    ExactInterval iDxMax = iXMax - ExactInterval.Of(node.AnchorX);
                    ExactInterval iDyMax = iYMax - ExactInterval.Of(node.AnchorY);
                    ExactInterval iDMax = node.BoxA * iDxMax + node.BoxB * iDyMax + node.BoxCLocal - ExactInterval.Of(tMaxHi);
                    if (iDMax.Lo > 0.0) return false;
                }

                return true;
            }

            bool EnsureCornerRay(WaveVertex u)
            {
                if (u.HasCornerRay)
                    return u.CornerRay.HasFiniteRay;
                u.HasCornerRay = true;
                if (u.IsAntiparallel || u.InSeg == null || u.OutSeg == null) {
                    u.CornerRay = default(CornerRay);
                    return false;
                }
                if (u.HasSplitPrecomp) {
                    u.CornerRay = new CornerRay(
                        u.SplitPrecomp.X0, u.SplitPrecomp.Y0,
                        u.SplitPrecomp.Vx, u.SplitPrecomp.Vy,
                        u.SplitPrecomp.HasFiniteRay);
                    return u.CornerRay.HasFiniteRay;
                }
                u.CornerRay = ComputeCornerRay(u.PlaneForOutSegStart(), u.OutSeg.Plane, maxRadicalBits);
                return u.CornerRay.HasFiniteRay;
            }

            /// <summary>
            /// Returns true iff candidate split <paramref name="triple"/> (on supporting line of <paramref name="edgeId"/>)
            /// is mathematically certified to miss every currently active segment of <paramref name="edgeId"/> at event
            /// time <c>triple.TimeInterval</c>, assuming no corner or segment of <paramref name="edgeId"/> changes before
            /// that time (Idea A: A.1 convex-bounded slab fast path + A.2 velocity-bounded 2D segment AABB).
            /// Never has false positives while endpoints of <paramref name="edgeId"/> remain unchanged.
            /// </summary>
            bool CanCertifySplitMissesEdge(int edgeId, in EventTriple triple)
            {
                List<WaveSegment> segs = inputEdges[edgeId].ActiveSegments;
                if (segs.Count == 0) return false;

                ComputeEventXY(triple, out ExactInterval xIv, out ExactInterval yIv);
                if (!MathUtil.IsFinite(xIv.Lo) || !MathUtil.IsFinite(xIv.Hi) ||
                    !MathUtil.IsFinite(yIv.Lo) || !MathUtil.IsFinite(yIv.Hi))
                    return false;

                RoofPlane pk = inputEdges[edgeId].Plane;
                ExactInterval tHit = triple.TimeInterval;
                bool finiteT = MathUtil.IsFinite(tHit.Lo) && MathUtil.IsFinite(tHit.Hi);

                bool hasSHit = false;
                ExactInterval sHit = default(ExactInterval);
                ExactInterval ux = ExactInterval.Of(pk.U.x);
                ExactInterval uy = ExactInterval.Of(pk.U.y);

                for (int i = 0; i < segs.Count; ++i) {
                    WaveSegment seg = segs[i];
                    if (!seg.Alive) continue;
                    WaveVertex uS = seg.Start;
                    WaveVertex uE = seg.End;
                    if (uS == null || uE == null || uS.IsAntiparallel || uE.IsAntiparallel)
                        return false;

                    // A.1 fast path: when both endpoints are non-reflex (convex or collinear), uS moves monotonically
                    // in +d_k and uE in -d_k, so seg(t) stays inside its birth slab for all t >= t_birth until a corner changes.
                    if (!uS.IsReflex && !uE.IsReflex) {
                        if (!hasSHit) {
                            sHit = pk.iB * (xIv - ux) - pk.iA * (yIv - uy);
                            hasSHit = true;
                        }
                        ExactInterval sSB;
                        if (uS.HasBirthEvent) {
                            ComputeEventXY(uS.BirthEvent, out ExactInterval bx, out ExactInterval by);
                            if (!uS.BirthEvent.HasXY) uS.BirthEvent = WithEventXY(uS.BirthEvent, bx, by);
                            sSB = pk.iB * (bx - ux) - pk.iA * (by - uy);
                        } else {
                            CompactNodeRef crS = nodeRefs[uS.StartNodeId];
                            if (crS.X == pk.U.x && crS.Y == pk.U.y)
                                sSB = ExactInterval.Of(0.0);
                            else
                                sSB = pk.iB * (ExactInterval.Of(crS.X) - ux) - pk.iA * (ExactInterval.Of(crS.Y) - uy);
                        }
                        ExactInterval sEB;
                        if (uE.HasBirthEvent) {
                            ComputeEventXY(uE.BirthEvent, out ExactInterval bx, out ExactInterval by);
                            if (!uE.BirthEvent.HasXY) uE.BirthEvent = WithEventXY(uE.BirthEvent, bx, by);
                            sEB = pk.iB * (bx - ux) - pk.iA * (by - uy);
                        } else {
                            CompactNodeRef crE = nodeRefs[uE.StartNodeId];
                            if (crE.X == pk.V.x && crE.Y == pk.V.y)
                                sEB = ExactInterval.Square(pk.iB) + ExactInterval.Square(pk.iA);
                            else
                                sEB = pk.iB * (ExactInterval.Of(crE.X) - ux) - pk.iA * (ExactInterval.Of(crE.Y) - uy);
                        }
                        if (sHit.Hi < sSB.Lo || sHit.Lo > sEB.Hi)
                            continue;
                    }

                    // A.2 velocity-bounded 2D segment AABB at exact hit time t* in tHit:
                    // seg(t*) is the closed segment [uS(t*), uE(t*)], which lies strictly inside the bounding box of
                    // the certified endpoint enclosures uS.CornerRay(tHit) and uE.CornerRay(tHit) until a corner changes.
                    if (!finiteT || !EnsureCornerRay(uS) || !EnsureCornerRay(uE))
                        return false;

                    ExactInterval xSH = uS.CornerRay.X0 + tHit * uS.CornerRay.Vx;
                    ExactInterval xEH = uE.CornerRay.X0 + tHit * uE.CornerRay.Vx;
                    if (!double.IsNaN(xSH.Lo) && !double.IsNaN(xEH.Lo) && !double.IsNaN(xSH.Hi) && !double.IsNaN(xEH.Hi)) {
                        double xMin = xSH.Lo < xEH.Lo ? xSH.Lo : xEH.Lo;
                        double xMax = xSH.Hi > xEH.Hi ? xSH.Hi : xEH.Hi;
                        if (xIv.Hi < xMin || xIv.Lo > xMax)
                            continue;
                    }

                    ExactInterval ySH = uS.CornerRay.Y0 + tHit * uS.CornerRay.Vy;
                    ExactInterval yEH = uE.CornerRay.Y0 + tHit * uE.CornerRay.Vy;
                    if (!double.IsNaN(ySH.Lo) && !double.IsNaN(yEH.Lo) && !double.IsNaN(ySH.Hi) && !double.IsNaN(yEH.Hi)) {
                        double yMin = ySH.Lo < yEH.Lo ? ySH.Lo : yEH.Lo;
                        double yMax = ySH.Hi > yEH.Hi ? ySH.Hi : yEH.Hi;
                        if (yIv.Hi < yMin || yIv.Lo > yMax)
                            continue;
                    }

                    return false;
                }

                return true;
            }

            void RegisterRefillDeferred(WaveVertex v, double tMaxHi)
            {
                for (int i = 0; i < refillDeferred.Count; ++i) {
                    RefillDeferredEntry e = refillDeferred[i];
                    // Any deferred split with t_hit > tMaxHi lies strictly beyond v.SplitCache[last]; if v survives
                    // past v.SplitCache[last], RefillSplitCache will revisit e.EdgeId with its updated corners.
                    if (MathUtil.IsFinite(tMaxHi) && e.Triple.TimeInterval.Lo > tMaxHi)
                        continue;
                    InputEdge ie = inputEdges[e.EdgeId];
                    if (ie.DeferredSplits == null)
                        ie.DeferredSplits = new List<DeferredSplitCandidate>(4);
                    ie.DeferredSplits.Add(new DeferredSplitCandidate(v, e.Triple));
                }
                refillDeferred.Clear();
            }

            /// <summary>
            /// Re-evaluates deferred split candidates on every input edge whose active segments or endpoints changed
            /// during the current simultaneous batch at <c>currentTimeEvent</c>, bringing back any candidate that is
            /// no longer certified outside the edge (Idea A corner-change wake-up).
            /// </summary>
            bool WakeDeferredSplitsForChangedEdges()
            {
                if (batchChangedEdgeIds.Count == 0)
                    return true;

                for (int ei = 0; ei < batchChangedEdgeIds.Count; ++ei) {
                    int edgeId = batchChangedEdgeIds[ei];
                    InputEdge ie = inputEdges[edgeId];
                    List<DeferredSplitCandidate> list = ie.DeferredSplits;
                    if (list == null || list.Count == 0)
                        continue;

                    wakeDrainBuffer.Clear();
                    wakeDrainBuffer.AddRange(list);
                    list.Clear();

                    if (ie.ActiveSegments.Count == 0)
                        continue;

                    wakeSeenVertices.Clear();
                    for (int i = 0; i < wakeDrainBuffer.Count; ++i) {
                        DeferredSplitCandidate dc = wakeDrainBuffer[i];
                        WaveVertex v = dc.Vertex;
                        if (!v.Alive || !v.IsReflex || !wakeSeenVertices.Add(v.Id))
                            continue;

                        if (++workSteps > maxWorkSteps) {
                            budgetExceeded = true;
                            return false;
                        }

                        EventTriple triple = dc.Triple;
                        // At the instant t* of a corner/segment change, seg(t*) still equals its pre-change point set,
                        // so any candidate certified outside seg at t_hit <= t* cannot hit seg at or before t*.
                        ExactSignResult cmpNow = CompareToCurrentTime(ref triple);
                        if (cmpNow == ExactSignResult.Undecidable) {
                            predicateUndecidable = true;
                            undecidableReason = "Exact wake-up time comparison exceeded radical precision budget.";
                            return false;
                        }
                        if (cmpNow != ExactSignResult.Positive)
                            continue;

                        // Still certified outside all updated segments of edgeId? Re-park without pushing to heap.
                        if (CanCertifySplitMissesEdge(edgeId, triple)) {
                            ie.DeferredSplits.Add(new DeferredSplitCandidate(v, triple));
                            continue;
                        }

                        // No longer certified outside: bring candidate back!
                        bool needsDirectWakePush = v.SplitExhausted;
                        if (!needsDirectWakePush && v.HasSplitCursor) {
                            ExactSignResult cmpCur = CompareEventTimes(ref triple, ref v.SplitCursorTime, maxRadicalBits);
                            if (cmpCur == ExactSignResult.Undecidable) {
                                predicateUndecidable = true;
                                undecidableReason = "Exact wake-up cursor comparison exceeded radical precision budget.";
                                return false;
                            }
                            if (cmpCur == ExactSignResult.Negative || (cmpCur == ExactSignResult.Zero && edgeId <= v.SplitCursorEdgeId))
                                needsDirectWakePush = true;
                        }

                        if (needsDirectWakePush) {
                            // Main cursor already passed (t_hit, edgeId) or v was exhausted: push directly onto heap.
                            heap.Push(new QueueEvent(nextEventSeq++, triple, v, edgeId, isWokenSplit: true));
                            if (predicateUndecidable)
                                return false;
                        } else if (v.SplitCache != null) {
                            // Still strictly after v's pending split cursor: invalidate cached suffix so v refills past cursor.
                            v.SplitCachePos = v.SplitCache.Count;
                        }
                    }
                }

                batchChangedEdgeIds.Clear();
                batchChangedEdgeSet.Clear();
                return true;
            }

            /// <summary>
            /// Finds up to <see cref="SplitCacheCapacity"/> earliest alive input-edge split candidates (plus all exact
            /// ties at the boundary) ordered strictly by <c>(exact time, targetEdgeId)</c>, using invariant
            /// supporting-line conditions (fixing Felkel Errors 1-3) plus Idea A certified segment-extent rejection
            /// with exact corner-change wake-up. Uses the certified best-first dual-plane BVH when
            /// <c>totalInputEdges &gt; SplitBvhLeafSize</c>, producing canonical exact-bit identical skeleton nodes,
            /// faces, truncation loops, and 3D roof meshes as an exhaustive scan.
            /// </summary>
            bool RefillSplitCache(WaveVertex v)
            {
                RoofPlane pi = v.InSeg.Plane;
                RoofPlane pj = v.OutSeg.Plane;
                int inEdgeId = v.InSeg.InputEdgeId;
                int outEdgeId = v.OutSeg.InputEdgeId;

                if (v.SplitCache == null) v.SplitCache = new List<SplitCandidate>(SplitCacheCapacity + 2);
                else v.SplitCache.Clear();
                v.SplitCachePos = 0;
                refillDeferred.Clear();

                if (!v.HasSplitPrecomp) {
                    v.SplitPrecomp = new SplitVertexPrecomp(pi, pj, bboxMinX, bboxMaxX, bboxMinY, bboxMaxY, maxRadicalBits);
                    v.HasSplitPrecomp = true;
                }
                SplitVertexPrecomp pre = v.SplitPrecomp;

                double tMinLo = v.HasSplitCursor
                    ? (MathUtil.IsFinite(v.SplitCursorTime.TimeInterval.Lo) ? Math.Max(0.0, v.SplitCursorTime.TimeInterval.Lo) : 0.0)
                    : (hasCurrentTime && MathUtil.IsFinite(currentTimeEvent.TimeInterval.Lo) ? Math.Max(0.0, currentTimeEvent.TimeInterval.Lo) : 0.0);
                double tMaxHi = tGlobalMax;
                if (pre.TRayExitHi < tMaxHi)
                    tMaxHi = pre.TRayExitHi;

                if (bvhNodes == null || !pre.HasFiniteRay) {
                    for (int k = 0; k < totalInputEdges; ++k) {
                        if (!TryProcessSplitEdgeCandidate(v, pi, pj, pre, inEdgeId, outEdgeId, k, tMinLo, ref tMaxHi))
                            return false;
                    }
                    RegisterRefillDeferred(v, tMaxHi);
                    return true;
                }

                ExactInterval iTMin = ExactInterval.Of(tMinLo);
                ExactInterval iXMin = pre.X0 + iTMin * pre.Vx;
                ExactInterval iYMin = pre.Y0 + iTMin * pre.Vy;

                double boundTMaxHi = tMaxHi;
                ExactInterval iTMax = ExactInterval.Of(boundTMaxHi);
                ExactInterval iXMax = MathUtil.IsFinite(boundTMaxHi) ? (pre.X0 + iTMax * pre.Vx) : default(ExactInterval);
                ExactInterval iYMax = MathUtil.IsFinite(boundTMaxHi) ? (pre.Y0 + iTMax * pre.Vy) : default(ExactInterval);

                bvhHeapCount = 0;
                if (TryBoundBvhNode(bvhNodes[0], pre, tMinLo, tMaxHi, iXMin, iYMin, iXMax, iYMax, out double rootTLo))
                    BvhHeapPush(rootTLo, 0);

                while (bvhHeapCount > 0) {
                    BvhQueueItem item = BvhHeapPop();
                    if (item.TLo > tMaxHi)
                        break; // certified: every remaining node in heap has tLo >= item.TLo > tMaxHi

                    if (++workSteps > maxWorkSteps) {
                        budgetExceeded = true;
                        return false;
                    }

                    ref readonly SplitBvhNode node = ref bvhNodes[item.NodeIdx];
                    if (node.AliveCount <= 0) continue;

                    // Re-check upper-time distance bound whenever tMaxHi tightened after this node was queued
                    if (tMaxHi < boundTMaxHi) {
                        boundTMaxHi = tMaxHi;
                        iTMax = ExactInterval.Of(boundTMaxHi);
                        iXMax = pre.X0 + iTMax * pre.Vx;
                        iYMax = pre.Y0 + iTMax * pre.Vy;
                    }
                    if (MathUtil.IsFinite(boundTMaxHi)) {
                        ExactInterval iDxMax = iXMax - ExactInterval.Of(node.AnchorX);
                        ExactInterval iDyMax = iYMax - ExactInterval.Of(node.AnchorY);
                        ExactInterval iDMax = node.BoxA * iDxMax + node.BoxB * iDyMax + node.BoxCLocal - iTMax;
                        if (iDMax.Lo > 0.0) continue;
                    }

                    if (node.Right >= 0) {
                        int lc = node.Left;
                        if (bvhNodes[lc].AliveCount > 0 &&
                            TryBoundBvhNode(bvhNodes[lc], pre, tMinLo, tMaxHi, iXMin, iYMin, iXMax, iYMax, out double lTLo))
                            BvhHeapPush(lTLo, lc);

                        int rc = node.Right;
                        if (bvhNodes[rc].AliveCount > 0 &&
                            TryBoundBvhNode(bvhNodes[rc], pre, tMinLo, tMaxHi, iXMin, iYMin, iXMax, iYMax, out double rTLo))
                            BvhHeapPush(rTLo, rc);
                    } else {
                        int start = node.Left;
                        int end = start - node.Right;
                        for (int idx = start; idx < end; ++idx) {
                            int k = bvhEdgeOrder[idx];
                            if (!TryProcessSplitEdgeCandidate(v, pi, pj, pre, inEdgeId, outEdgeId, k, tMinLo, ref tMaxHi))
                                return false;
                        }
                    }
                }

                RegisterRefillDeferred(v, tMaxHi);
                return true;
            }

            bool TryProcessSplitEdgeCandidate(
                WaveVertex v,
                RoofPlane pi, RoofPlane pj,
                in SplitVertexPrecomp pre,
                int inEdgeId, int outEdgeId, int k,
                double tMinLo, ref double tMaxHi)
            {
                if (k == inEdgeId || k == outEdgeId) return true;
                InputEdge target = inputEdges[k];
                if (target.ActiveSegments.Count == 0) return true;

                if (++workSteps > maxWorkSteps) {
                    budgetExceeded = true;
                    return false;
                }

                RoofPlane pk = target.Plane;

                // Fused O(1) certified rejection + time-only EventTriple creation (reuses pre.Ux/Uy/UL/X0/Y0 once,
                // skips X/Y interval divisions until needed).
                ExactSignResult mSign = TryCreateSplitEventTriple(pre, pk, tMinLo, tMaxHi, maxRadicalBits, out EventTriple triple);
                if (mSign == ExactSignResult.Undecidable) {
                    predicateUndecidable = true;
                    undecidableReason = "Exact split-event denominator exceeded radical precision budget.";
                    return false;
                }
                if (mSign != ExactSignResult.Negative) return true;

                // Global upper bound & outer bounding-box filter (100% conservative using certified intervals)
                if (triple.TimeInterval.Lo > tGlobalMax) return true;
                if (pre.HasFiniteRay) {
                    ExactInterval xIv = pre.X0 + triple.TimeInterval * pre.Vx;
                    ExactInterval yIv = pre.Y0 + triple.TimeInterval * pre.Vy;
                    if (xIv.Hi < bboxMinX || xIv.Lo > bboxMaxX ||
                        yIv.Hi < bboxMinY || yIv.Lo > bboxMaxY)
                        return true;
                    triple = WithEventXY(triple, xIv, yIv);
                } else {
                    ComputeEventXY(triple, out ExactInterval xIv, out ExactInterval yIv);
                    if (xIv.Hi < bboxMinX || xIv.Lo > bboxMaxX ||
                        yIv.Hi < bboxMinY || yIv.Lo > bboxMaxY)
                        return true;
                    triple = WithEventXY(triple, xIv, yIv);
                }

                // Must be >= birth time / current time, and strictly after cursor (SplitCursorTime, SplitCursorEdgeId)
                if (v.HasSplitCursor) {
                    ExactSignResult cmpCur = CompareEventTimes(ref triple, ref v.SplitCursorTime, maxRadicalBits);
                    if (cmpCur == ExactSignResult.Undecidable) {
                        predicateUndecidable = true;
                        undecidableReason = "Exact split cursor comparison exceeded radical precision budget.";
                        return false;
                    }
                    if (cmpCur == ExactSignResult.Negative) return true;
                    if (cmpCur == ExactSignResult.Zero && k <= v.SplitCursorEdgeId) return true;
                } else {
                    ExactSignResult cmpNow = CompareToCurrentTime(ref triple);
                    if (cmpNow == ExactSignResult.Undecidable) {
                        predicateUndecidable = true;
                        undecidableReason = "Exact split time comparison to current time exceeded radical precision budget.";
                        return false;
                    }
                    // At the time of its birth a corner lies at its birth point, whose event is already resolved: taking a split there again would never end
                    if (cmpNow == ExactSignResult.Negative || (v.HasBirthEvent && cmpNow == ExactSignResult.Zero)) return true;
                }

                // If cache is already full, reject immediately if strictly later than the worst cached entry
                if (v.SplitCache.Count >= SplitCacheCapacity) {
                    int lastIdx = v.SplitCache.Count - 1;
                    SplitCandidate worst = v.SplitCache[lastIdx];
                    bool worstWasTight = worst.Triple.IsTimeTightened;
                    ExactSignResult cmpWorst = CompareEventTimes(ref triple, ref worst.Triple, maxRadicalBits);
                    if (!worstWasTight && worst.Triple.IsTimeTightened) {
                        v.SplitCache[lastIdx] = worst;
                        double wHi = worst.Triple.TimeInterval.Hi;
                        if (MathUtil.IsFinite(wHi) && wHi < tMaxHi)
                            tMaxHi = wHi;
                    }
                    if (cmpWorst == ExactSignResult.Undecidable) {
                        predicateUndecidable = true;
                        undecidableReason = "Exact split cache comparison exceeded radical precision budget.";
                        return false;
                    }
                    if (cmpWorst == ExactSignResult.Positive) return true;
                }

                // Idea A: if certified outside every currently active segment of edge k at t_hit, defer and wake on corner change
                if (CanCertifySplitMissesEdge(k, triple)) {
                    refillDeferred.Add(new RefillDeferredEntry(k, triple));
                    return true;
                }

                // Insert in exact sorted order by (Triple, TargetEdgeId)
                var cand = new SplitCandidate(k, triple);
                int pos = v.SplitCache.Count;
                while (pos > 0) {
                    SplitCandidate prev = v.SplitCache[pos - 1];
                    bool prevWasTight = prev.Triple.IsTimeTightened;
                    ExactSignResult cmp = CompareEventTimes(ref cand.Triple, ref prev.Triple, maxRadicalBits);
                    if (!prevWasTight && prev.Triple.IsTimeTightened)
                        v.SplitCache[pos - 1] = prev;
                    if (cmp == ExactSignResult.Undecidable) {
                        predicateUndecidable = true;
                        undecidableReason = "Exact split cache sort exceeded radical precision budget.";
                        return false;
                    }
                    if (cmp == ExactSignResult.Negative || (cmp == ExactSignResult.Zero && cand.TargetEdgeId < prev.TargetEdgeId))
                        pos--;
                    else
                        break;
                }
                v.SplitCache.Insert(pos, cand);

                // Trim excess entries strictly later than SplitCacheCapacity-th entry (keep all exact ties at the cut)
                if (v.SplitCache.Count > SplitCacheCapacity) {
                    SplitCandidate cut = v.SplitCache[SplitCacheCapacity - 1];
                    bool cutWasTight = cut.Triple.IsTimeTightened;
                    while (v.SplitCache.Count > SplitCacheCapacity) {
                        int tailIdx = v.SplitCache.Count - 1;
                        SplitCandidate tail = v.SplitCache[tailIdx];
                        bool tailWasTight = tail.Triple.IsTimeTightened;
                        ExactSignResult cmpTail = CompareEventTimes(ref tail.Triple, ref cut.Triple, maxRadicalBits);
                        if (!cutWasTight && cut.Triple.IsTimeTightened) {
                            v.SplitCache[SplitCacheCapacity - 1] = cut;
                            cutWasTight = true;
                        }
                        if (cmpTail == ExactSignResult.Undecidable) {
                            predicateUndecidable = true;
                            undecidableReason = "Exact split cache trim exceeded radical precision budget.";
                            return false;
                        }
                        if (cmpTail == ExactSignResult.Positive) {
                            v.SplitCache.RemoveAt(tailIdx);
                        } else {
                            if (!tailWasTight && tail.Triple.IsTimeTightened)
                                v.SplitCache[tailIdx] = tail;
                            break;
                        }
                    }
                }

                // Tighten the certified upper-bound window once the cache is full
                if (v.SplitCache.Count >= SplitCacheCapacity) {
                    double worstHi = v.SplitCache[v.SplitCache.Count - 1].Triple.TimeInterval.Hi;
                    if (MathUtil.IsFinite(worstHi) && worstHi < tMaxHi)
                        tMaxHi = worstHi;
                }

                return true;
            }
        }
    }
}
