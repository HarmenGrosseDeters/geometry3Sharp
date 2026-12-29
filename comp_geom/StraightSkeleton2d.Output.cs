// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using static g3.StraightSkeleton2dKernel;

// Straight skeleton solver: collinear cuts, the result's faces and its verification after rounding
namespace g3
{
    public partial class StraightSkeleton2d
    {
        partial class Solver
        {
            // =========================================================================
            // Phase 3b: Exact Post-Propagation Chord Split for Irrational Collinear Merges (#3451)
            // =========================================================================

            readonly struct DirectedNodePair : IEquatable<DirectedNodePair>
            {
                public readonly int U;
                public readonly int V;
                public DirectedNodePair(int u, int v) { U = u; V = v; }
                public bool Equals(DirectedNodePair other) => U == other.U && V == other.V;
                public override bool Equals(object obj) => obj is DirectedNodePair o && Equals(o);
                public override int GetHashCode() => unchecked((U * 397) ^ V);
            }

            sealed class ArcSplitRecord
            {
                public int NodeId;
                public readonly CutHitExact Hit;
                public readonly int GroupId;
                public readonly int ChordIndex;

                public ArcSplitRecord(int nodeId, in CutHitExact hit, int groupId, int chordIndex)
                {
                    NodeId = nodeId;
                    Hit = hit;
                    GroupId = groupId;
                    ChordIndex = chordIndex;
                }
            }

            struct ResolvedChord
            {
                public int StartNode;
                public int EndNode;
                public int LeftFace;
                public int RightFace;
            }

            readonly struct UnionHalfEdge
            {
                public readonly int From;
                public readonly int To;
                public readonly int ArcIndex;   // -1 for input boundary edge, >= 0 for arc index
                public readonly bool IsForward; // true if arc runs From -> To (LeftFace side), false if To -> From (RightFace side)
                public readonly int OtherFace;  // -1 for truncation or input edge
                public readonly bool IsTruncation;

                public UnionHalfEdge(int from, int to, int arcIndex, bool isForward, int otherFace, bool isTruncation)
                {
                    From = from;
                    To = to;
                    ArcIndex = arcIndex;
                    IsForward = isForward;
                    OtherFace = otherFace;
                    IsTruncation = isTruncation;
                }
            }

            bool TryMaterializeNodeRef(int nodeId, Dictionary<int, ExactNodeRef> cache, out ExactNodeRef result)
            {
                if (cache.TryGetValue(nodeId, out result))
                    return true;
                CompactNodeRef cr = nodeRefs[nodeId];
                if (cr.Kind == ExactNodeKind.Input) {
                    result = ExactNodeRef.FromInput(new Vector2d(cr.X, cr.Y));
                } else if (cr.Kind == ExactNodeKind.Truncation) {
                    result = ExactNodeRef.FromTruncation(allPlanes[cr.PlaneA], allPlanes[cr.PlaneB], cr.X);
                } else {
                    ExactSignResult ms = TryCreateEventTriple(
                        allPlanes[cr.PlaneA], allPlanes[cr.PlaneB], allPlanes[cr.PlaneC],
                        maxRadicalBits, out EventTriple ev, computeXY: true);
                    if (ms == ExactSignResult.Undecidable || ms == ExactSignResult.Zero) {
                        result = default(ExactNodeRef);
                        return false;
                    }
                    result = ExactNodeRef.FromEvent(ev);
                }
                cache[nodeId] = result;
                return true;
            }

            StraightSkeleton2dResult ResolveDeferredCollinearCuts(List<int[]> truncLoops)
            {
                // Lazily materialized ExactNodeRefs for nodes participating in coplanar union boundaries
                var exactNodeCache = new Dictionary<int, ExactNodeRef>(deferredCuts.Count * 8);

                // Group deferred cuts and input edges by canonical coplanar root g in ascending order (deterministic)
                var cutsByGroup = new Dictionary<int, List<DeferredCollinearCut>>();
                var edgesByGroup = new Dictionary<int, List<int>>();
                var activeGroups = new List<int>();
                for (int i = 0; i < deferredCuts.Count; ++i) {
                    DeferredCollinearCut dc = deferredCuts[i];
                    int g = FindCoplanar(dc.LeftInputEdgeId);
                    if (!cutsByGroup.TryGetValue(g, out List<DeferredCollinearCut> list)) {
                        list = new List<DeferredCollinearCut>(2);
                        cutsByGroup[g] = list;
                        edgesByGroup[g] = new List<int>(2);
                        activeGroups.Add(g);
                    }
                    list.Add(dc);
                }
                activeGroups.Sort();
                for (int e = 0; e < totalInputEdges; ++e) {
                    int g = FindCoplanar(e);
                    if (edgesByGroup.TryGetValue(g, out List<int> elist))
                        elist.Add(e);
                }

                var resolvedChordsByGroup = new Dictionary<int, List<ResolvedChord>>(activeGroups.Count);
                var preExistingInternalArcs = new HashSet<int>();
                var preExistingChordsByGroup = new Dictionary<int, List<(int U, int V)>>();
                var splitsByArc = new Dictionary<int, List<ArcSplitRecord>>();

                // 1. For each active coplanar group, trace its outer union boundary cycle on original arcs
                //    and locate the exact first exit hit q* along sigma = sigma(p*) strictly above t(p*).
                for (int gi = 0; gi < activeGroups.Count; ++gi) {
                    int g = activeGroups[gi];
                    List<int> groupEdges = edgesByGroup[g];
                    List<DeferredCollinearCut> groupCuts = cutsByGroup[g];
                    var groupPreChords = new List<(int U, int V)>();

                    if (!TryTraceUnionBoundaryCycle(g, groupEdges, arcs, out List<UnionHalfEdge> boundary, groupPreChords, preExistingInternalArcs, out string traceErr))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, traceErr, workSteps);
                    preExistingChordsByGroup[g] = groupPreChords;

                    int bn = boundary.Count;
                    var groupChords = new List<ResolvedChord>(groupCuts.Count);
                    resolvedChordsByGroup[g] = groupChords;

                    for (int ci = 0; ci < groupCuts.Count; ++ci) {
                        DeferredCollinearCut cut = groupCuts[ci];

                        // Cache exact along-edge comparison sign(sigma(v) - sigma(cut)) for every vertex on the union boundary
                        var sigmaCache = new Dictionary<int, ExactSignResult>(bn);
                        for (int bi = 0; bi < bn; ++bi) {
                            if (++workSteps > maxWorkSteps)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps) during collinear cut resolution.", workSteps);
                            int nid = boundary[bi].From;
                            if (!sigmaCache.ContainsKey(nid)) {
                                if (nid == cut.MergeNodeId) {
                                    sigmaCache[nid] = ExactSignResult.Zero;
                                } else {
                                    if (!TryMaterializeNodeRef(nid, exactNodeCache, out ExactNodeRef nRef))
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing exact union-face boundary node exceeded radical precision budget.", workSteps);
                                    ExactSignResult s = CompareExactNodeAlongEdge(nRef, cut.MergeEvent, cut.EdgePlane, maxRadicalBits);
                                    if (s == ExactSignResult.Undecidable)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing union-face vertex along collinear cut ray exceeded radical precision budget.", workSteps);
                                    sigmaCache[nid] = s;
                                }
                            }
                        }

                        bool hasBest = false;
                        bool bestIsExistingVertex = false;
                        int bestVertexNodeId = -1;
                        int bestArcIdx = -1;
                        CutHitExact bestHit = default(CutHitExact);

                        for (int bi = 0; bi < bn; ++bi) {
                            UnionHalfEdge edge = boundary[bi];
                            int u = edge.From;
                            int v = edge.To;
                            ExactSignResult sU = sigmaCache[u];
                            ExactSignResult sV = sigmaCache[v];

                            // Case A: Existing boundary vertex hit at v (sigma(v) == sigma(cut), t(v) > t(cut)),
                            // including upper crossings (+, -), vertical-edge junctions, and side-grazing pinches
                            // (+, +) or (-, -) where one of the merged collinear edges collapses to zero length at sigma*.
                            // Bottom-pinch pocket closures (-, +) are excluded (an exit must strictly precede them).
                            if (sV == ExactSignResult.Zero && v != cut.MergeNodeId) {
                                UnionHalfEdge nextEdge = boundary[(bi + 1) % bn];
                                ExactSignResult sW = sigmaCache[nextEdge.To];
                                bool isUpperOrGrazingVertex =
                                    !(sU == ExactSignResult.Negative && sW == ExactSignResult.Positive);
                                if (isUpperOrGrazingVertex) {
                                    if (!TryMaterializeNodeRef(v, exactNodeCache, out ExactNodeRef vRef))
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing exact union-face vertex exceeded radical precision budget.", workSteps);
                                    ExactSignResult cmpTime = CompareExactNodeTimeToEvent(vRef, cut.MergeEvent, maxRadicalBits);
                                    if (cmpTime == ExactSignResult.Undecidable)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing union-face vertex time to collinear merge exceeded radical precision budget.", workSteps);
                                    if (cmpTime == ExactSignResult.Positive) {
                                        bool isEarlier;
                                        if (!hasBest) {
                                            isEarlier = true;
                                        } else if (bestIsExistingVertex) {
                                            if (bestVertexNodeId == v) {
                                                isEarlier = false;
                                            } else {
                                                if (!TryMaterializeNodeRef(bestVertexNodeId, exactNodeCache, out ExactNodeRef bestVRef))
                                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing exact union-face vertex exceeded radical precision budget.", workSteps);
                                                ExactSignResult c = CompareExactNodesTime(vRef, bestVRef);
                                                if (c == ExactSignResult.Undecidable)
                                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing collinear cut vertex hit times exceeded radical precision budget.", workSteps);
                                                isEarlier = c == ExactSignResult.Negative;
                                            }
                                        } else {
                                            ExactSignResult c = CompareCutHitToNodeTime(bestHit, vRef, maxRadicalBits);
                                            if (c == ExactSignResult.Undecidable)
                                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing collinear cut hit times exceeded radical precision budget.", workSteps);
                                            // Prefer existing vertex on exact tie (c >= 0 means bestHit >= v)
                                            isEarlier = c != ExactSignResult.Negative;
                                        }
                                        if (isEarlier) {
                                            hasBest = true;
                                            bestIsExistingVertex = true;
                                            bestVertexNodeId = v;
                                            bestArcIdx = -1;
                                        }
                                    }
                                }
                            }

                            // Case B: Strict upper-boundary edge crossing (right-to-left: sigma(u) > sigma* > sigma(v))
                            if (edge.ArcIndex >= 0 && sU == ExactSignResult.Positive && sV == ExactSignResult.Negative) {
                                RoofPlane otherPlane = edge.IsTruncation ? null : inputEdges[edge.OtherFace].Plane;
                                if (!TryCreateCutHitOnArc(cut.MergeEvent, cut.EdgePlane, otherPlane, edge.IsTruncation, maxTimeNorm, maxRadicalBits, out CutHitExact candHit, out bool hitUndec)) {
                                    if (hitUndec)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Computing exact collinear cut intersection exceeded radical precision budget.", workSteps);
                                    continue;
                                }

                                bool isEarlier;
                                if (!hasBest) {
                                    isEarlier = true;
                                } else if (bestIsExistingVertex) {
                                    if (!TryMaterializeNodeRef(bestVertexNodeId, exactNodeCache, out ExactNodeRef bestVRef))
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing exact union-face vertex exceeded radical precision budget.", workSteps);
                                    ExactSignResult c = CompareCutHitToNodeTime(candHit, bestVRef, maxRadicalBits);
                                    if (c == ExactSignResult.Undecidable)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing collinear cut hit to vertex time exceeded radical precision budget.", workSteps);
                                    isEarlier = c == ExactSignResult.Negative;
                                } else {
                                    ExactSignResult c = CompareCutHitTimes(candHit, bestHit, maxRadicalBits);
                                    if (c == ExactSignResult.Undecidable)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing two collinear cut hit times exceeded radical precision budget.", workSteps);
                                    isEarlier = c == ExactSignResult.Negative;
                                }
                                if (isEarlier) {
                                    hasBest = true;
                                    bestIsExistingVertex = false;
                                    bestVertexNodeId = -1;
                                    bestArcIdx = edge.ArcIndex;
                                    bestHit = candHit;
                                }
                            }
                        }

                        if (!hasBest)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Could not locate an upper boundary exit hit for collinear merge node {cut.MergeNodeId}.", workSteps);

                        int qNodeId;
                        int chordIdx = groupChords.Count;
                        if (bestIsExistingVertex) {
                            qNodeId = bestVertexNodeId;
                        } else {
                            qNodeId = -1; // assigned after exact hit sorting and deduplication in step 2
                            if (!splitsByArc.TryGetValue(bestArcIdx, out List<ArcSplitRecord> sList)) {
                                sList = new List<ArcSplitRecord>(2);
                                splitsByArc[bestArcIdx] = sList;
                            }
                            sList.Add(new ArcSplitRecord(-1, bestHit, g, chordIdx));
                        }

                        groupChords.Add(new ResolvedChord {
                            StartNode = cut.MergeNodeId,
                            EndNode = qNodeId,
                            LeftFace = -1,
                            RightFace = -1
                        });
                    }
                }

                // 2. Globally subdivide every hit arc on BOTH sides (and splice into TruncationLoops) in canonical arc order
                var subdividedArcs = new List<StraightSkeleton2dArc>(arcs.Count + deferredCuts.Count);
                var truncEdgeSplits = new Dictionary<DirectedNodePair, List<int>>();

                for (int ai = 0; ai < arcs.Count; ++ai) {
                    StraightSkeleton2dArc a = arcs[ai];
                    if (preExistingInternalArcs.Contains(ai)) continue;

                    if (!splitsByArc.TryGetValue(ai, out List<ArcSplitRecord> sList) || sList.Count == 0) {
                        subdividedArcs.Add(new StraightSkeleton2dArc(subdividedArcs.Count, a.StartNode, a.EndNode, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));
                        continue;
                    }

                    bool isHorizontal = a.IsTruncationEdge || a.IsRidge;
                    RoofPlane dirPlane = isHorizontal ? inputEdges[a.RightFace].Plane : null;
                    int arcDirSign = 1;
                    if (isHorizontal) {
                        if (!TryMaterializeNodeRef(a.EndNode, exactNodeCache, out ExactNodeRef endRef) ||
                            !TryMaterializeNodeRef(a.StartNode, exactNodeCache, out ExactNodeRef startRef))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing horizontal arc endpoints during collinear cut subdivision exceeded radical precision budget.", workSteps);
                        ExactSignResult ds = CompareExactNodesAlongEdge(endRef, startRef, dirPlane, maxRadicalBits);
                        if (ds == ExactSignResult.Undecidable)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Determining horizontal arc orientation during collinear cut subdivision exceeded radical precision budget.", workSteps);
                        if (ds == ExactSignResult.Zero)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Zero-length horizontal arc encountered during collinear cut subdivision.", workSteps);
                        arcDirSign = (int)ds;
                    }

                    // Deterministic exact insertion sort along a.StartNode -> a.EndNode
                    for (int i = 1; i < sList.Count; ++i) {
                        ArcSplitRecord key = sList[i];
                        int j = i - 1;
                        while (j >= 0) {
                            ExactSignResult cmp;
                            if (isHorizontal) {
                                cmp = CompareEventPointsAlongEdge(sList[j].Hit.CutEvent, key.Hit.CutEvent, dirPlane, maxRadicalBits);
                                if (cmp != ExactSignResult.Undecidable && arcDirSign < 0)
                                    cmp = cmp == ExactSignResult.Positive ? ExactSignResult.Negative : cmp == ExactSignResult.Negative ? ExactSignResult.Positive : ExactSignResult.Zero;
                            } else {
                                cmp = CompareCutHitTimes(sList[j].Hit, key.Hit, maxRadicalBits);
                            }
                            if (cmp == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Sorting multiple collinear cut hits along a shared arc exceeded radical precision budget.", workSteps);
                            if (cmp == ExactSignResult.Positive) {
                                sList[j + 1] = sList[j];
                                j--;
                            } else {
                                break;
                            }
                        }
                        sList[j + 1] = key;
                    }

                    // Deduplicate any exact coincident hits along the same arc and allocate each distinct node once
                    var splitNodeChain = new List<int>(sList.Count);
                    for (int i = 0; i < sList.Count; ++i) {
                        int assignedNodeId;
                        if (i > 0) {
                            ExactSignResult cmpPrev = isHorizontal
                                ? CompareEventPointsAlongEdge(sList[i - 1].Hit.CutEvent, sList[i].Hit.CutEvent, dirPlane, maxRadicalBits)
                                : CompareCutHitTimes(sList[i - 1].Hit, sList[i].Hit, maxRadicalBits);
                            if (cmpPrev == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Deduplicating collinear cut hits exceeded radical precision budget.", workSteps);
                            if (cmpPrev == ExactSignResult.Zero) {
                                assignedNodeId = splitNodeChain[splitNodeChain.Count - 1];
                                sList[i].NodeId = assignedNodeId;
                                List<ResolvedChord> gChordsDup = resolvedChordsByGroup[sList[i].GroupId];
                                ResolvedChord chDup = gChordsDup[sList[i].ChordIndex];
                                chDup.EndNode = assignedNodeId;
                                gChordsDup[sList[i].ChordIndex] = chDup;
                                continue;
                            }
                        }

                        if (!TryRoundCutHitPosition(sList[i].Hit, frame, maxTimeWorld, maxRadicalBits, out Vector2d qPos, out double qTime))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, "Failed to round exact collinear cut hit coordinates.", workSteps);
                        assignedNodeId = AddCutHitNode(qPos, qTime);
                        sList[i].NodeId = assignedNodeId;
                        List<ResolvedChord> gChords = resolvedChordsByGroup[sList[i].GroupId];
                        ResolvedChord ch = gChords[sList[i].ChordIndex];
                        ch.EndNode = assignedNodeId;
                        gChords[sList[i].ChordIndex] = ch;
                        splitNodeChain.Add(assignedNodeId);
                    }

                    int prevNode = a.StartNode;
                    for (int i = 0; i < splitNodeChain.Count; ++i) {
                        int curNode = splitNodeChain[i];
                        subdividedArcs.Add(new StraightSkeleton2dArc(subdividedArcs.Count, prevNode, curNode, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));
                        prevNode = curNode;
                    }
                    subdividedArcs.Add(new StraightSkeleton2dArc(subdividedArcs.Count, prevNode, a.EndNode, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));

                    if (a.IsTruncationEdge)
                        truncEdgeSplits[new DirectedNodePair(a.StartNode, a.EndNode)] = splitNodeChain;
                }

                // Splice split nodes into matching truncation loops so flat-top cap shares every vertex (zero T-junctions)
                if (truncEdgeSplits.Count > 0) {
                    for (int li = 0; li < truncLoops.Count; ++li) {
                        int[] oldLoop = truncLoops[li];
                        var expanded = new List<int>(oldLoop.Length + 4);
                        for (int k = 0; k < oldLoop.Length; ++k) {
                            int u = oldLoop[k];
                            int v = oldLoop[(k + 1) % oldLoop.Length];
                            expanded.Add(u);
                            if (truncEdgeSplits.TryGetValue(new DirectedNodePair(u, v), out List<int> mids)) {
                                for (int mi = 0; mi < mids.Count; ++mi)
                                    expanded.Add(mids[mi]);
                            }
                        }
                        truncLoops[li] = expanded.ToArray();
                    }
                }

                // 3. Split each active coplanar union face cycle along its vertical chords and relabel incident arc faces
                var newLeftFace = new int[subdividedArcs.Count];
                var newRightFace = new int[subdividedArcs.Count];
                for (int i = 0; i < subdividedArcs.Count; ++i) {
                    newLeftFace[i] = subdividedArcs[i].LeftFace;
                    newRightFace[i] = subdividedArcs[i].RightFace;
                }

                var finalChordArcs = new List<StraightSkeleton2dArc>(deferredCuts.Count);

                for (int gi = 0; gi < activeGroups.Count; ++gi) {
                    int g = activeGroups[gi];
                    List<int> groupEdges = edgesByGroup[g];
                    List<ResolvedChord> groupChords = resolvedChordsByGroup[g];
                    List<(int U, int V)> preChords = preExistingChordsByGroup[g];

                    if (!TryTraceUnionBoundaryCycle(g, groupEdges, subdividedArcs, out List<UnionHalfEdge> subBoundary, null, null, out string subErr))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, subErr, workSteps);

                    // EdgeTag >= 0: index into subBoundary; EdgeTag <= -1: encoded chord -(2*ci+1) fwd, -(2*ci+2) rev
                    var initialCycle = new List<(int From, int To, int Tag)>(subBoundary.Count);
                    for (int bi = 0; bi < subBoundary.Count; ++bi)
                        initialCycle.Add((subBoundary[bi].From, subBoundary[bi].To, bi));

                    for (int pi = 0; pi < preChords.Count; ++pi) {
                        groupChords.Add(new ResolvedChord {
                            StartNode = preChords[pi].U,
                            EndNode = preChords[pi].V,
                            LeftFace = -1,
                            RightFace = -1
                        });
                    }

                    var activeCycles = new List<List<(int From, int To, int Tag)>> { initialCycle };
                    for (int ci = 0; ci < groupChords.Count; ++ci) {
                        ResolvedChord ch = groupChords[ci];
                        int p = ch.StartNode, q = ch.EndNode;
                        if (p == q)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Collinear cut collapsed to a zero-length chord.", workSteps);

                        int targetIdx = -1, idxP = -1, idxQ = -1;
                        for (int cyi = 0; cyi < activeCycles.Count; ++cyi) {
                            List<(int From, int To, int Tag)> cy = activeCycles[cyi];
                            int fp = -1, fq = -1;
                            for (int k = 0; k < cy.Count; ++k) {
                                if (cy[k].From == p) fp = k;
                                if (cy[k].From == q) fq = k;
                            }
                            if (fp >= 0 && fq >= 0 && fp != fq) {
                                targetIdx = cyi;
                                idxP = fp;
                                idxQ = fq;
                                break;
                            }
                        }
                        if (targetIdx < 0)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Could not locate active union cycle containing collinear chord ({p} -> {q}).", workSteps);

                        List<(int From, int To, int Tag)> orig = activeCycles[targetIdx];
                        int m = orig.Count;
                        int fwdTag = -(2 * ci + 1);
                        int revTag = -(2 * ci + 2);

                        var cy1 = new List<(int From, int To, int Tag)>();
                        for (int k = idxQ; k != idxP; k = (k + 1) % m)
                            cy1.Add(orig[k]);
                        cy1.Add((p, q, fwdTag));

                        var cy2 = new List<(int From, int To, int Tag)>();
                        for (int k = idxP; k != idxQ; k = (k + 1) % m)
                            cy2.Add(orig[k]);
                        cy2.Add((q, p, revTag));

                        activeCycles[targetIdx] = cy1;
                        activeCycles.Add(cy2);
                    }

                    if (activeCycles.Count != groupEdges.Count)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Collinear union split produced {activeCycles.Count} cycles for {groupEdges.Count} input edges.", workSteps);

                    // Match each resulting cycle to its unique input edge in groupEdges
                    var inputEdgeByNodes = new Dictionary<DirectedNodePair, int>(groupEdges.Count);
                    for (int ei = 0; ei < groupEdges.Count; ++ei) {
                        int eid = groupEdges[ei];
                        inputEdgeByNodes[new DirectedNodePair(inputEdges[eid].StartNodeId, inputEdges[eid].EndNodeId)] = eid;
                    }

                    var assignedEdges = new HashSet<int>();
                    for (int cyi = 0; cyi < activeCycles.Count; ++cyi) {
                        List<(int From, int To, int Tag)> cy = activeCycles[cyi];
                        int owner = -1;
                        for (int k = 0; k < cy.Count; ++k) {
                            if (inputEdgeByNodes.TryGetValue(new DirectedNodePair(cy[k].From, cy[k].To), out int foundE)) {
                                if (owner >= 0 && owner != foundE)
                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Split collinear face cycle owns more than one input edge.", workSteps);
                                owner = foundE;
                            }
                        }
                        if (owner < 0 || !assignedEdges.Add(owner))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Split collinear face cycle failed unique input-edge assignment.", workSteps);

                        for (int k = 0; k < cy.Count; ++k) {
                            int tag = cy[k].Tag;
                            if (tag >= 0) {
                                UnionHalfEdge uhe = subBoundary[tag];
                                if (uhe.ArcIndex >= 0) {
                                    if (uhe.IsForward) newLeftFace[uhe.ArcIndex] = owner;
                                    else newRightFace[uhe.ArcIndex] = owner;
                                }
                            } else {
                                int enc = -tag - 1;
                                int ci = enc >> 1;
                                bool isFwd = (enc & 1) == 0;
                                ResolvedChord ch = groupChords[ci];
                                if (isFwd) ch.LeftFace = owner;
                                else ch.RightFace = owner;
                                groupChords[ci] = ch;
                            }
                        }
                    }

                    for (int ci = 0; ci < groupChords.Count; ++ci) {
                        ResolvedChord ch = groupChords[ci];
                        if (ch.LeftFace < 0 || ch.RightFace < 0)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Resolved collinear chord missing incident face owner.", workSteps);
                        finalChordArcs.Add(new StraightSkeleton2dArc(0, ch.StartNode, ch.EndNode, ch.LeftFace, ch.RightFace, isRidge: false, isTruncationEdge: false));
                    }
                }

                // 4. Replace arcs with the subdivided, relabeled arcs plus all resolved vertical chord arcs
                arcs.Clear();
                for (int i = 0; i < subdividedArcs.Count; ++i) {
                    StraightSkeleton2dArc a = subdividedArcs[i];
                    arcs.Add(new StraightSkeleton2dArc(arcs.Count, a.StartNode, a.EndNode, newLeftFace[i], newRightFace[i], a.IsRidge, a.IsTruncationEdge));
                }
                for (int i = 0; i < finalChordArcs.Count; ++i) {
                    StraightSkeleton2dArc c = finalChordArcs[i];
                    arcs.Add(new StraightSkeleton2dArc(arcs.Count, c.StartNode, c.EndNode, c.LeftFace, c.RightFace, isRidge: false, isTruncationEdge: false));
                }

                return null;
            }

            bool TryTraceUnionBoundaryCycle(
                int groupRoot,
                List<int> groupEdges,
                List<StraightSkeleton2dArc> arcList,
                out List<UnionHalfEdge> orderedBoundary,
                List<(int U, int V)> preExistingChords,
                HashSet<int> preExistingArcIndices,
                out string error)
            {
                orderedBoundary = null;
                error = null;
                var halfEdges = new List<UnionHalfEdge>(groupEdges.Count * 4);

                for (int i = 0; i < groupEdges.Count; ++i) {
                    int eid = groupEdges[i];
                    halfEdges.Add(new UnionHalfEdge(inputEdges[eid].StartNodeId, inputEdges[eid].EndNodeId, -1, true, -1, false));
                }

                for (int ai = 0; ai < arcList.Count; ++ai) {
                    StraightSkeleton2dArc a = arcList[ai];
                    bool leftIn = a.LeftFace >= 0 && FindCoplanar(a.LeftFace) == groupRoot;
                    bool rightIn = a.RightFace >= 0 && FindCoplanar(a.RightFace) == groupRoot;
                    if (leftIn && rightIn) {
                        if (preExistingChords != null) preExistingChords.Add((a.StartNode, a.EndNode));
                        if (preExistingArcIndices != null) preExistingArcIndices.Add(ai);
                        continue;
                    }
                    if (leftIn)
                        halfEdges.Add(new UnionHalfEdge(a.StartNode, a.EndNode, ai, isForward: true, a.RightFace, isTruncation: false));
                    else if (rightIn)
                        halfEdges.Add(new UnionHalfEdge(a.EndNode, a.StartNode, ai, isForward: false, a.LeftFace, isTruncation: a.IsTruncationEdge));
                }

                var nextByNode = new Dictionary<int, UnionHalfEdge>(halfEdges.Count);
                for (int i = 0; i < halfEdges.Count; ++i) {
                    UnionHalfEdge he = halfEdges[i];
                    if (he.From == he.To) {
                        error = $"Collinear union group {groupRoot} contains zero-length self-edge at node {he.From}.";
                        return false;
                    }
                    if (nextByNode.ContainsKey(he.From)) {
                        error = $"Collinear union group {groupRoot} has branching out-degree > 1 at node {he.From}.";
                        return false;
                    }
                    nextByNode[he.From] = he;
                }

                int startNode = inputEdges[groupEdges[0]].StartNodeId;
                orderedBoundary = new List<UnionHalfEdge>(halfEdges.Count);
                int cur = startNode;
                for (int step = 0; step < halfEdges.Count; ++step) {
                    if (!nextByNode.TryGetValue(cur, out UnionHalfEdge he)) {
                        error = $"Collinear union group {groupRoot} boundary broke at node {cur}.";
                        return false;
                    }
                    orderedBoundary.Add(he);
                    cur = he.To;
                }
                if (cur != startNode) {
                    error = $"Collinear union group {groupRoot} boundary is not a single closed cycle.";
                    return false;
                }
                return true;
            }

            ExactSignResult CompareExactNodesTime(in ExactNodeRef a, in ExactNodeRef b)
            {
                if (b.Kind == ExactNodeKind.Event)
                    return CompareExactNodeTimeToEvent(a, b.Event, maxRadicalBits);
                if (a.Kind == ExactNodeKind.Event) {
                    ExactSignResult r = CompareExactNodeTimeToEvent(b, a.Event, maxRadicalBits);
                    return r == ExactSignResult.Positive ? ExactSignResult.Negative : r == ExactSignResult.Negative ? ExactSignResult.Positive : r;
                }
                double ta = a.Kind == ExactNodeKind.Input ? 0.0 : a.TruncTimeNorm;
                double tb = b.Kind == ExactNodeKind.Input ? 0.0 : b.TruncTimeNorm;
                int c = ta.CompareTo(tb);
                return c > 0 ? ExactSignResult.Positive : c < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
            }

            // =========================================================================
            // Phase 4: DCEL Face Assembly & Strict Self-Verification Gate
            // =========================================================================

            StraightSkeleton2dResult BuildAndVerifyResult()
            {
                // 1. Collect truncation loops (if any) or verify all wavefront vertices/segments terminated
                var truncLoops = new List<int[]>();
                if (hasMaxTime) {
                    var visited = new HashSet<int>();
                    for (int i = 0; i < allVertices.Count; ++i) {
                        WaveVertex v = allVertices[i];
                        if (!v.Alive || visited.Contains(v.Id)) continue;

                        var loop = new List<int>();
                        WaveVertex cur = v;
                        int guard = 0;
                        while (cur != null && visited.Add(cur.Id)) {
                            if (cur.TruncNodeId < 0)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Alive vertex at truncation has no truncation node.", workSteps);
                            loop.Add(cur.TruncNodeId);
                            if (cur.OutSeg == null || !cur.OutSeg.Alive)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Open wavefront chain at truncation time.", workSteps);
                            cur = cur.OutSeg.End;
                            if (++guard > allVertices.Count + 1)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Cycle guard exceeded while tracing truncation loop.", workSteps);
                        }
                        if (cur != v || loop.Count < 3)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Invalid truncation loop (closed={cur == v}, count={loop.Count}).", workSteps);
                        truncLoops.Add(loop.ToArray());
                    }
                } else {
                    for (int i = 0; i < allVertices.Count; ++i) {
                        if (allVertices[i].Alive)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Wavefront propagation terminated with active vertices remaining.", workSteps);
                    }
                    for (int i = 0; i < allSegments.Count; ++i) {
                        if (allSegments[i].Alive)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Wavefront propagation terminated with active segments remaining.", workSteps);
                    }
                }

                // 1b. Resolve any deferred irrational collinear merges via exact post-propagation vertical chord splitting (#3451)
                if (deferredCuts != null && deferredCuts.Count > 0) {
                    StraightSkeleton2dResult cutErr = ResolveDeferredCollinearCuts(truncLoops);
                    if (cutErr != null) return cutErr;
                }

                // 2. Verify all nodes finite and non-negative time
                double maxTimeFound = 0.0;
                for (int i = 0; i < nodes.Count; ++i) {
                    StraightSkeleton2dNode nd = nodes[i];
                    if (!MathUtil.IsFinite(nd.Position.x) || !MathUtil.IsFinite(nd.Position.y) ||
                        !MathUtil.IsFinite(nd.Time) || nd.Time < 0.0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Node {i} has non-finite or negative-time coordinates.", workSteps);
                    if (nd.Time > maxTimeFound) maxTimeFound = nd.Time;
                }

                // 2b. Contract strictly bit-identical (0.0 ULP) rounded internal skeleton arcs:
                // When two algebraically distinct internal nodes lie < 0.5 ULP apart, IEEE-754 rounding maps both
                // to identical (x, y, t). Merging them changes zero bits of any coordinate and eliminates zero-length edges.
                bool anyZeroInternalArc = false;
                for (int i = 0; i < arcs.Count; ++i) {
                    StraightSkeleton2dArc a = arcs[i];
                    StraightSkeleton2dNode nu = nodes[a.StartNode];
                    StraightSkeleton2dNode nv = nodes[a.EndNode];
                    if (!nu.IsInputVertex && !nv.IsInputVertex &&
                        nu.Position.x == nv.Position.x && nu.Position.y == nv.Position.y && nu.Time == nv.Time) {
                        anyZeroInternalArc = true;
                        break;
                    }
                }

                List<StraightSkeleton2dNode> outNodes = nodes;
                List<StraightSkeleton2dArc> outArcs = arcs;
                if (anyZeroInternalArc) {
                    int nc = nodes.Count;
                    var parent = new int[nc];
                    for (int i = 0; i < nc; ++i) parent[i] = i;

                    int Find(int x)
                    {
                        while (parent[x] != x) {
                            parent[x] = parent[parent[x]];
                            x = parent[x];
                        }
                        return x;
                    }

                    for (int i = 0; i < arcs.Count; ++i) {
                        StraightSkeleton2dArc a = arcs[i];
                        StraightSkeleton2dNode nu = nodes[a.StartNode];
                        StraightSkeleton2dNode nv = nodes[a.EndNode];
                        if (!nu.IsInputVertex && !nv.IsInputVertex &&
                            nu.Position.x == nv.Position.x && nu.Position.y == nv.Position.y && nu.Time == nv.Time) {
                            int ru = Find(a.StartNode), rv = Find(a.EndNode);
                            if (ru != rv) {
                                if (ru < rv) parent[rv] = ru;
                                else parent[ru] = rv;
                            }
                        }
                    }

                    var remap = new int[nc];
                    outNodes = new List<StraightSkeleton2dNode>(nc);
                    for (int i = 0; i < nc; ++i) {
                        int r = Find(i);
                        if (r == i) {
                            StraightSkeleton2dNode nd = nodes[i];
                            int newId = outNodes.Count;
                            remap[i] = newId;
                            outNodes.Add(new StraightSkeleton2dNode(newId, nd.Position, nd.Time, nd.IsInputVertex, nd.SourceRingIndex, nd.SourceVertexIndex));
                        }
                    }
                    for (int i = 0; i < nc; ++i)
                        remap[i] = remap[Find(i)];

                    outArcs = new List<StraightSkeleton2dArc>(arcs.Count);
                    for (int i = 0; i < arcs.Count; ++i) {
                        StraightSkeleton2dArc a = arcs[i];
                        int ns = remap[a.StartNode], ne = remap[a.EndNode];
                        if (ns == ne) continue;
                        outArcs.Add(new StraightSkeleton2dArc(outArcs.Count, ns, ne, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));
                    }

                    for (int li = 0; li < truncLoops.Count; ++li) {
                        int[] oldLoop = truncLoops[li];
                        var compact = new List<int>(oldLoop.Length);
                        for (int k = 0; k < oldLoop.Length; ++k) {
                            int nid = remap[oldLoop[k]];
                            if (compact.Count == 0 || compact[compact.Count - 1] != nid)
                                compact.Add(nid);
                        }
                        while (compact.Count > 1 && compact[compact.Count - 1] == compact[0])
                            compact.RemoveAt(compact.Count - 1);
                        if (compact.Count < 3)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} collapsed below 3 vertices after double rounding.", workSteps);
                        truncLoops[li] = compact.ToArray();
                    }
                }

                StraightSkeleton2dResult verified = VerifyRoundedResult(outNodes, outArcs, truncLoops, maxTimeFound);
                if (verified.Status != StraightSkeleton2dStatus.RoundingFailed && !(options.JoinRoundedNodes && verified.Ok))
                    return verified;

                // Rounding made a face invalid. Join the nodes that rounding can no longer tell apart and verify again;
                // if that does not give a valid result either, report the first failure.
                bool anyJoined = TryJoinRoundedNodes(outNodes, outArcs, truncLoops, out var joinedNodes, out var joinedArcs, out var joinedLoops);
                double joinedMaxTime = 0.0;         // the highest node may have been joined to a slightly lower one
                if (anyJoined) {
                    foreach (StraightSkeleton2dNode nd in joinedNodes) joinedMaxTime = Math.Max(joinedMaxTime, nd.Time);
                    StraightSkeleton2dResult joined = VerifyRoundedResult(joinedNodes, joinedArcs, joinedLoops, joinedMaxTime);
                    if (joined.Ok) return joined;
                }
                if (verified.Ok) return verified;

                // A node can also lie on, or next to, an edge of its face that it does not end, and round to the wrong side. Move
                // such nodes by a few ulps, within the same height bound, and verify again.
                StraightSkeleton2dResult moved = VerifyWithMovedNodes(outNodes, outArcs, truncLoops, maxTimeFound);
                if (moved == null && anyJoined)
                    moved = VerifyWithMovedNodes(joinedNodes, joinedArcs, joinedLoops, joinedMaxTime);
                if (moved != null) return moved;
                return StraightSkeleton2dResult.Failed(verified.Status,
                    verified.FailureReason + " Part of the face is thinner than doubles resolve at these coordinates; " +
                    "snapping the outline to a coarser grid (eg whole millimetres) usually avoids this.", workSteps);
            }

            /// <summary>
            /// Steps 3 and 4 of the gate: traces every face and truncation loop on the rounded nodes and verifies them.
            /// </summary>
            StraightSkeleton2dResult VerifyRoundedResult(
                List<StraightSkeleton2dNode> outNodes, List<StraightSkeleton2dArc> outArcs, List<int[]> truncLoops, double maxTimeFound)
            {
                // 3. Collect directed half-edges per face and verify arc time monotonicity
                var faceEdges = new List<(int From, int To)>[totalInputEdges];
                for (int e = 0; e < totalInputEdges; ++e) {
                    faceEdges[e] = new List<(int, int)>(4);
                    // Input vertices are never merged, so their IDs remain identical to inputEdges[e].Start/EndNodeId
                    faceEdges[e].Add((inputEdges[e].StartNodeId, inputEdges[e].EndNodeId));
                }

                for (int i = 0; i < outArcs.Count; ++i) {
                    StraightSkeleton2dArc a = outArcs[i];
                    double t0 = outNodes[a.StartNode].Time;
                    double t1 = outNodes[a.EndNode].Time;
                    if (!a.IsRidge && !a.IsTruncationEdge && t1 < t0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Skeleton arc {i} regresses in time ({t0} -> {t1}).", workSteps);
                    if (a.LeftFace >= 0) {
                        if (a.LeftFace >= totalInputEdges)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Arc {i} references invalid LeftFace {a.LeftFace}.", workSteps);
                        faceEdges[a.LeftFace].Add((a.StartNode, a.EndNode));
                    }
                    if (a.RightFace < 0 || a.RightFace >= totalInputEdges)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Arc {i} references invalid RightFace {a.RightFace}.", workSteps);
                    faceEdges[a.RightFace].Add((a.EndNode, a.StartNode));
                }

                // 4. Trace each face into a single closed CCW polygon cycle containing its input edge
                var faces = new StraightSkeleton2dFace[totalInputEdges];
                for (int e = 0; e < totalInputEdges; ++e) {
                    List<(int From, int To)> edges = faceEdges[e];
                    if (edges.Count < 3)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} has fewer than 3 boundary half-edges ({edges.Count}).", workSteps);

                    var nextMap = new Dictionary<int, int>(edges.Count);
                    var inDeg = new Dictionary<int, int>(edges.Count);
                    for (int k = 0; k < edges.Count; ++k) {
                        int u = edges[k].From, w = edges[k].To;
                        if (u == w)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} contains zero-length self-edge at node {u}.", workSteps);
                        if (nextMap.ContainsKey(u))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Face {e} has branching out-degree > 1 at node {u}.", workSteps);
                        nextMap[u] = w;
                        inDeg.TryGetValue(w, out int deg);
                        if (deg > 0)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Face {e} has branching in-degree > 1 at node {w}.", workSteps);
                        inDeg[w] = deg + 1;
                    }

                    int start = inputEdges[e].StartNodeId;
                    var cycle = new int[edges.Count];
                    int cur = start;
                    for (int step = 0; step < edges.Count; ++step) {
                        cycle[step] = cur;
                        if (!nextMap.TryGetValue(cur, out int nxt))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Face {e} boundary cycle broke at node {cur}.", workSteps);
                        cur = nxt;
                    }
                    if (cur != start)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Face {e} boundary is not a single closed cycle.", workSteps);

                    // Verify distinct nodes, non-zero 2D rounded edges, and strictly positive exact 2D area
                    var seenNodes = new HashSet<int>(cycle);
                    if (seenNodes.Count != cycle.Length)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} boundary visits a node more than once.", workSteps);

                    ExactDyadic faceTwiceArea = ExactDyadic.Zero;
                    for (int k = 0; k < cycle.Length; ++k) {
                        Vector2d a = outNodes[cycle[k]].Position;
                        Vector2d b = outNodes[cycle[(k + 1) % cycle.Length]].Position;
                        if (a.x == b.x && a.y == b.y)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} has zero-length 2D edge after double rounding.", workSteps);
                        faceTwiceArea = faceTwiceArea + (ExactDyadic.Of(a.x) * ExactDyadic.Of(b.y) - ExactDyadic.Of(a.y) * ExactDyadic.Of(b.x));
                    }
                    if (faceTwiceArea.Sign <= 0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} has non-positive 2D area after double rounding.", workSteps);
                    if (CycleSelfCrossesExact(outNodes, cycle))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} boundary self-intersects after double rounding.", workSteps);

                    faces[e] = new StraightSkeleton2dFace(
                        e,
                        inputEdges[e].RingIndex,
                        inputEdges[e].OriginalEdgeIndex,
                        cycle);
                }

                // Verify truncation loops also have distinct vertices, non-zero edges, non-zero exact area, and no self-crossings
                for (int li = 0; li < truncLoops.Count; ++li) {
                    int[] loop = truncLoops[li];
                    var seen = new HashSet<int>(loop);
                    if (seen.Count != loop.Length)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} visits a node more than once after rounding.", workSteps);
                    ExactDyadic loopTwiceArea = ExactDyadic.Zero;
                    for (int k = 0; k < loop.Length; ++k) {
                        Vector2d a = outNodes[loop[k]].Position;
                        Vector2d b = outNodes[loop[(k + 1) % loop.Length]].Position;
                        if (a.x == b.x && a.y == b.y)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} has zero-length 2D edge after rounding.", workSteps);
                        loopTwiceArea = loopTwiceArea + (ExactDyadic.Of(a.x) * ExactDyadic.Of(b.y) - ExactDyadic.Of(a.y) * ExactDyadic.Of(b.x));
                    }
                    if (loopTwiceArea.Sign == 0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} has zero area after rounding.", workSteps);
                    if (CycleSelfCrossesExact(outNodes, loop))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} self-intersects after rounding.", workSteps);
                }

                return new StraightSkeleton2dResult(
                    StraightSkeleton2dStatus.Success,
                    "",
                    outNodes.AsReadOnly(),
                    outArcs.AsReadOnly(),
                    faces,
                    truncLoops.AsReadOnly(),
                    maxTimeFound,
                    workSteps);
            }

            /// <summary>Cycle nodes <see cref="VerifyWithMovedNodes"/> may look at before it gives up (outlines it solves need far less).</summary>
            const int MaxMoveWork = 200000;

            /// <summary>
            /// Moves nodes of invalid faces by up to 4 ulps of the largest input coordinate. A move is kept only if every face of
            /// the node keeps its height within the bound of <see cref="TryJoinRoundedNodes"/> and those faces have fewer faults,
            /// so this ends. Returns the verified result, or null if a face stays invalid or the work limit is reached (long faces with
            /// many faults, which would take minutes).
            /// </summary>
            StraightSkeleton2dResult VerifyWithMovedNodes(
                List<StraightSkeleton2dNode> inNodes, List<StraightSkeleton2dArc> inArcs, List<int[]> loops, double maxTime)
            {
                var nodes2 = new List<StraightSkeleton2dNode>(inNodes);
                double maxAbs = 0.0;
                for (int e = 0; e < totalInputEdges; ++e) {
                    Vector2d p = nodes2[inputEdges[e].StartNodeId].Position;
                    maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
                }
                double ulp = PolygonRoofGenerator.DoubleUlp(maxAbs);

                var next = new Dictionary<int, int>[totalInputEdges];
                for (int e = 0; e < totalInputEdges; ++e)
                    next[e] = new Dictionary<int, int> { { inputEdges[e].StartNodeId, inputEdges[e].EndNodeId } };
                foreach (StraightSkeleton2dArc a in inArcs) {
                    if (a.LeftFace >= 0) next[a.LeftFace][a.StartNode] = a.EndNode;
                    next[a.RightFace][a.EndNode] = a.StartNode;
                }
                var cycles = new int[totalInputEdges][];
                var facesOf = new List<int>[nodes2.Count];
                for (int e = 0; e < totalInputEdges; ++e) {
                    var cycle = new int[next[e].Count];
                    int cur = inputEdges[e].StartNodeId;
                    for (int k = 0; k < cycle.Length; ++k) {
                        cycle[k] = cur;
                        (facesOf[cur] ?? (facesOf[cur] = new List<int>())).Add(e);
                        if (!next[e].TryGetValue(cur, out cur))
                            return null;
                    }
                    cycles[e] = cycle;
                }

                long work = 0;
                int Faults(int e)
                {
                    int[] c = cycles[e];
                    work += c.Length;
                    int faults = 0;
                    ExactDyadic area = ExactDyadic.Zero;
                    for (int k = 0; k < c.Length; ++k) {
                        Vector2d a = nodes2[c[k]].Position, b = nodes2[c[(k + 1) % c.Length]].Position;
                        if (a.x == b.x && a.y == b.y)
                            ++faults;
                        area = area + (ExactDyadic.Of(a.x) * ExactDyadic.Of(b.y) - ExactDyadic.Of(a.y) * ExactDyadic.Of(b.x));
                    }
                    if (area.Sign <= 0)     // (a triangle that turned over has no other fault)
                        ++faults;
                    if (CycleSelfCrossesExact(nodes2, c))
                        ++faults;
                    return faults;
                }

                bool KeepsHeights(int node, Vector2d p)
                {
                    foreach (int e in facesOf[node]) {
                        if (!PolygonRoofGenerator.CheckExactHeightWithinTightBound(p.x, p.y, nodes2[node].Time, 1.0,
                                nodes2[inputEdges[e].StartNodeId].Position, nodes2[inputEdges[e].EndNodeId].Position))
                            return false;
                    }
                    return true;
                }

                // Faces and nodes are taken in an order by geometry, so that the result does not depend on the ids
                int ComparePoints(Vector2d a, Vector2d b)
                {
                    int c = a.x.CompareTo(b.x);
                    return c != 0 ? c : a.y.CompareTo(b.y);
                }
                var order = new int[totalInputEdges];
                var faults2 = new int[totalInputEdges];
                for (int e = 0; e < totalInputEdges; ++e) {
                    order[e] = e;
                    faults2[e] = Faults(e);
                }
                work = 0;       // the first look at every face is not part of the search
                Array.Sort(order, (i, j) => ComparePoints(inNodes[inputEdges[i].StartNodeId].Position, inNodes[inputEdges[j].StartNodeId].Position));

                bool TryMove(int node)
                {
                    StraightSkeleton2dNode nd = nodes2[node];
                    if (nd.IsInputVertex)
                        return false;
                    int before = 0;
                    foreach (int e in facesOf[node]) before += faults2[e];
                    for (int k = 1; k <= 4; k *= 2) {
                        for (int d = 0; d < 9 && work <= MaxMoveWork; ++d) {
                            if (d == 4) continue;
                            var p = new Vector2d(nd.Position.x + (d % 3 - 1) * k * ulp, nd.Position.y + (d / 3 - 1) * k * ulp);
                            if (!KeepsHeights(node, p))
                                continue;
                            nodes2[node] = new StraightSkeleton2dNode(nd.Id, p, nd.Time, false, nd.SourceRingIndex, nd.SourceVertexIndex);
                            int after = 0;
                            foreach (int e in facesOf[node]) after += Faults(e);
                            if (after < before) {
                                foreach (int e in facesOf[node]) faults2[e] = Faults(e);
                                return true;
                            }
                            nodes2[node] = nd;
                        }
                    }
                    return false;
                }

                while (true) {
                    int bad = -1;
                    foreach (int e in order) {
                        if (faults2[e] > 0) {
                            bad = e;
                            break;
                        }
                    }
                    if (bad < 0)
                        break;
                    // only the nodes of zero-length and crossing edges; all of them if the face just has no area
                    var hits = new HashSet<int>();
                    int[] face = cycles[bad];
                    for (int k = 0; k < face.Length; ++k) {
                        Vector2d a = nodes2[face[k]].Position, b = nodes2[face[(k + 1) % face.Length]].Position;
                        if (a.x == b.x && a.y == b.y) {
                            hits.Add(face[k]);
                            hits.Add(face[(k + 1) % face.Length]);
                        }
                    }
                    CycleSelfCrossesExact(nodes2, face, hits);
                    work += face.Length;
                    var candidates = hits.Count > 0 ? new List<int>(hits).ToArray() : (int[])face.Clone();
                    Array.Sort(candidates, (i, j) => {
                        int c = nodes2[i].Time.CompareTo(nodes2[j].Time);
                        return c != 0 ? c : ComparePoints(nodes2[i].Position, nodes2[j].Position);
                    });
                    bool any = false;
                    foreach (int node in candidates) {
                        if (TryMove(node)) {
                            any = true;
                            break;
                        }
                    }
                    if (!any || work > MaxMoveWork)
                        return null;
                }

                StraightSkeleton2dResult result = VerifyRoundedResult(nodes2, inArcs, loops, maxTime);
                return result.Ok ? result : null;
            }

            /// <summary>
            /// Largest distance, in units of the ulp of the largest input coordinate, between two nodes that may be joined.
            /// </summary>
            const double JoinUlps = 16.0;

            /// <summary>
            /// Several exact skeleton nodes can lie closer together than doubles resolve (three walls that almost meet in
            /// one point, eg a plan typed in decimals or a round end built with sine and cosine). Rounded one by one they can
            /// make a face cross itself or lose an edge. This joins nodes connected by an arc a few ulps long, shortest
            /// first. A join is made only if one of the nodes keeps every incident face's height within
            /// 4 ulp(coordinate) + 2 ulp(height) of the distance to that face's edge line, and no arc runs downwards.
            /// Returns false if nothing was joined.
            /// </summary>
            bool TryJoinRoundedNodes(
                List<StraightSkeleton2dNode> inNodes, List<StraightSkeleton2dArc> inArcs, List<int[]> inLoops,
                out List<StraightSkeleton2dNode> outNodes, out List<StraightSkeleton2dArc> outArcs, out List<int[]> outLoops)
            {
                outNodes = null;
                outArcs = null;
                outLoops = null;

                double maxAbs = 0.0;
                for (int e = 0; e < totalInputEdges; ++e) {
                    Vector2d p = inNodes[inputEdges[e].StartNodeId].Position;
                    maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
                }
                double maxGap = JoinUlps * PolygonRoofGenerator.DoubleUlp(maxAbs);

                int n = inNodes.Count;
                var onTruncation = new bool[n];
                for (int li = 0; li < inLoops.Count; ++li) {
                    for (int k = 0; k < inLoops[li].Length; ++k)
                        onTruncation[inLoops[li][k]] = true;
                }

                var candidates = new List<int>();
                for (int i = 0; i < inArcs.Count; ++i) {
                    StraightSkeleton2dArc a = inArcs[i];
                    StraightSkeleton2dNode u = inNodes[a.StartNode], v = inNodes[a.EndNode];
                    if (u.IsInputVertex || v.IsInputVertex || onTruncation[a.StartNode] != onTruncation[a.EndNode])
                        continue;
                    if (Math.Abs(u.Position.x - v.Position.x) <= maxGap && Math.Abs(u.Position.y - v.Position.y) <= maxGap &&
                        Math.Abs(u.Time - v.Time) <= maxGap)
                        candidates.Add(i);
                }
                if (candidates.Count == 0)
                    return false;

                // Order by geometry, not by id: ids depend on the start vertex of the input rings.
                double Gap(int arc)
                {
                    StraightSkeleton2dNode u = inNodes[inArcs[arc].StartNode], v = inNodes[inArcs[arc].EndNode];
                    return Math.Max(Math.Max(Math.Abs(u.Position.x - v.Position.x), Math.Abs(u.Position.y - v.Position.y)), Math.Abs(u.Time - v.Time));
                }
                int CompareNodes(int i, int j)
                {
                    StraightSkeleton2dNode u = inNodes[i], v = inNodes[j];
                    int c = u.Time.CompareTo(v.Time);
                    if (c == 0) c = u.Position.x.CompareTo(v.Position.x);
                    if (c == 0) c = u.Position.y.CompareTo(v.Position.y);
                    return c != 0 ? c : i.CompareTo(j);
                }
                candidates.Sort((i, j) => {
                    int c = Gap(i).CompareTo(Gap(j));
                    if (c == 0) c = CompareNodes(inArcs[i].EndNode, inArcs[j].EndNode);
                    if (c == 0) c = CompareNodes(inArcs[i].StartNode, inArcs[j].StartNode);
                    return c != 0 ? c : i.CompareTo(j);
                });

                // groupOf[node] = representative; members, incident faces and arcs are kept per representative
                var groupOf = new int[n];
                var members = new List<int>[n];
                var faceSets = new HashSet<int>[n];
                var arcSets = new List<int>[n];
                for (int i = 0; i < n; ++i) {
                    groupOf[i] = i;
                    members[i] = new List<int> { i };
                    faceSets[i] = new HashSet<int>();
                    arcSets[i] = new List<int>();
                }
                for (int i = 0; i < inArcs.Count; ++i) {
                    StraightSkeleton2dArc a = inArcs[i];
                    foreach (int node in new[] { a.StartNode, a.EndNode }) {
                        if (a.LeftFace >= 0) faceSets[node].Add(a.LeftFace);
                        faceSets[node].Add(a.RightFace);
                        arcSets[node].Add(i);
                    }
                }

                double HeightError(int node, HashSet<int> faceIds)
                {
                    StraightSkeleton2dNode nd = inNodes[node];
                    double worst = 0.0;
                    foreach (int e in faceIds) {
                        Vector2d a = inNodes[inputEdges[e].StartNodeId].Position, b = inNodes[inputEdges[e].EndNodeId].Position;
                        double dx = b.x - a.x, dy = b.y - a.y;
                        double dist = (dx * (nd.Position.y - a.y) - dy * (nd.Position.x - a.x)) / Math.Sqrt(dx * dx + dy * dy);
                        worst = Math.Max(worst, Math.Abs(dist - nd.Time));
                    }
                    return worst;
                }

                bool KeepsHeights(int node, HashSet<int> faceIds)
                {
                    StraightSkeleton2dNode nd = inNodes[node];
                    foreach (int e in faceIds) {
                        if (!PolygonRoofGenerator.CheckExactHeightWithinTightBound(nd.Position.x, nd.Position.y, nd.Time, 1.0,
                                inNodes[inputEdges[e].StartNodeId].Position, inNodes[inputEdges[e].EndNodeId].Position))
                            return false;
                    }
                    return true;
                }
                bool KeepsArcsRising(int node, int gu, int gv)
                {
                    double t = inNodes[node].Time;
                    foreach (int g in new[] { gu, gv }) {
                        foreach (int i in arcSets[g]) {
                            StraightSkeleton2dArc a = inArcs[i];
                            if (a.IsRidge || a.IsTruncationEdge) continue;
                            int s = groupOf[a.StartNode], en = groupOf[a.EndNode];
                            bool startIn = s == gu || s == gv, endIn = en == gu || en == gv;
                            if (startIn && endIn) continue;
                            // A neighbour a few ulps away may be joined next; the final gate still rejects a falling arc
                            if (Gap(i) <= maxGap) continue;
                            if (startIn && inNodes[en].Time < t) return false;
                            if (endIn && inNodes[s].Time > t) return false;
                        }
                    }
                    return true;
                }

                bool any = false;
                foreach (int arc in candidates) {
                    int gu = groupOf[inArcs[arc].StartNode], gv = groupOf[inArcs[arc].EndNode];
                    if (gu == gv) continue;
                    var faceIds = new HashSet<int>(faceSets[gu]);
                    faceIds.UnionWith(faceSets[gv]);

                    var pool = new List<int>(members[gu]);
                    pool.AddRange(members[gv]);
                    // Highest first; among equals the node that sits best on the cluster's faces, which mirroring and
                    // quarter turns do not change
                    pool.Sort((i, j) => {
                        int c = inNodes[j].Time.CompareTo(inNodes[i].Time);
                        if (c == 0) c = HeightError(i, faceIds).CompareTo(HeightError(j, faceIds));
                        return c != 0 ? c : CompareNodes(i, j);
                    });
                    int keep = -1;
                    foreach (int node in pool) {
                        if (KeepsArcsRising(node, gu, gv) && KeepsHeights(node, faceIds)) { keep = node; break; }
                    }
                    if (keep < 0) continue;

                    any = true;
                    var allMembers = new List<int>(members[gu]);
                    allMembers.AddRange(members[gv]);
                    var allArcs = new List<int>(arcSets[gu]);
                    allArcs.AddRange(arcSets[gv]);
                    foreach (int node in allMembers) groupOf[node] = keep;
                    members[gu] = members[gv] = arcSets[gu] = arcSets[gv] = null;
                    faceSets[gu] = faceSets[gv] = null;
                    members[keep] = allMembers;
                    arcSets[keep] = allArcs;
                    faceSets[keep] = faceIds;
                }
                if (!any)
                    return false;

                var remap = new int[n];
                outNodes = new List<StraightSkeleton2dNode>(n);
                for (int i = 0; i < n; ++i) {
                    if (groupOf[i] != i) continue;
                    StraightSkeleton2dNode nd = inNodes[i];
                    remap[i] = outNodes.Count;
                    outNodes.Add(new StraightSkeleton2dNode(remap[i], nd.Position, nd.Time, nd.IsInputVertex, nd.SourceRingIndex, nd.SourceVertexIndex));
                }
                for (int i = 0; i < n; ++i)
                    remap[i] = remap[groupOf[i]];

                outArcs = new List<StraightSkeleton2dArc>(inArcs.Count);
                for (int i = 0; i < inArcs.Count; ++i) {
                    StraightSkeleton2dArc a = inArcs[i];
                    int s = remap[a.StartNode], en = remap[a.EndNode];
                    if (s != en)
                        outArcs.Add(new StraightSkeleton2dArc(outArcs.Count, s, en, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));
                }

                outLoops = new List<int[]>(inLoops.Count);
                for (int li = 0; li < inLoops.Count; ++li) {
                    var compact = new List<int>(inLoops[li].Length);
                    foreach (int node in inLoops[li]) {
                        if (compact.Count == 0 || compact[compact.Count - 1] != remap[node])
                            compact.Add(remap[node]);
                    }
                    while (compact.Count > 1 && compact[compact.Count - 1] == compact[0])
                        compact.RemoveAt(compact.Count - 1);
                    if (compact.Count < 3)
                        return false;
                    outLoops.Add(compact.ToArray());
                }
                return true;
            }

            /// <summary>With <paramref name="hits"/>, all crossing pairs are looked for and their end nodes are added to it.</summary>
            static bool CycleSelfCrossesExact(List<StraightSkeleton2dNode> outNodes, int[] cycle, HashSet<int> hits = null)
            {
                int m = cycle.Length;
                if (m <= 3) return false;
                bool crosses = false;
                var segs = new (double MinX, double MaxX, double MinY, double MaxY, Vector2d A, Vector2d B, int Idx)[m];
                for (int i = 0; i < m; ++i) {
                    Vector2d a = outNodes[cycle[i]].Position;
                    Vector2d b = outNodes[cycle[(i + 1) % m]].Position;
                    segs[i] = (
                        a.x < b.x ? a.x : b.x, a.x > b.x ? a.x : b.x,
                        a.y < b.y ? a.y : b.y, a.y > b.y ? a.y : b.y,
                        a, b, i);
                }
                Array.Sort(segs, (x, y) => {
                    int c = x.MinX.CompareTo(y.MinX);
                    return c != 0 ? c : x.Idx.CompareTo(y.Idx);
                });
                for (int i = 0; i < m; ++i) {
                    var si = segs[i];
                    for (int j = i + 1; j < m; ++j) {
                        var sj = segs[j];
                        if (sj.MinX > si.MaxX) break;
                        if (sj.MinY > si.MaxY || si.MinY > sj.MaxY) continue;
                        int diff = Math.Abs(si.Idx - sj.Idx);
                        if (diff == 1 || diff == m - 1) {
                            // Adjacent edges: reject 180-degree collinear foldback overlap
                            Vector2d shared, otherA, otherB;
                            if ((si.Idx + 1) % m == sj.Idx) { shared = si.B; otherA = si.A; otherB = sj.B; }
                            else { shared = sj.B; otherA = sj.A; otherB = si.B; }
                            if (ExactPredicates.Orient2d(otherA, shared, otherB) == 0 &&
                                (OnSegmentClosed(otherA, shared, otherB) || OnSegmentClosed(otherB, shared, otherA))) {
                                if (hits == null) return true;
                                crosses = true;
                                AddEnds(si.Idx);
                                AddEnds(sj.Idx);
                            }
                            continue;
                        }
                        if (ExactSegmentsIntersect(si.A, si.B, sj.A, sj.B)) {
                            if (hits == null) return true;
                            crosses = true;
                            AddEnds(si.Idx);
                            AddEnds(sj.Idx);
                        }
                    }
                }
                return crosses;

                void AddEnds(int edge)
                {
                    hits.Add(cycle[edge]);
                    hits.Add(cycle[(edge + 1) % m]);
                }
            }
        }
    }
}
