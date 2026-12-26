// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using static g3.StraightSkeleton2dKernel;

// Straight skeleton solver: wavefront propagation, simultaneous event batches and antiparallel edges
namespace g3
{
    public partial class StraightSkeleton2d
    {
        partial class Solver
        {
            // =========================================================================
            // Phase 2: Main Exact Wavefront Propagation Loop
            // =========================================================================

            StraightSkeleton2dResult PropagateWavefront()
            {
                while (!heap.IsEmpty) {
                    if (predicateUndecidable)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason, workSteps);

                    QueueEvent first = heap.Pop();
                    if (++workSteps > maxWorkSteps)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} event pops).", workSteps);
                    if (predicateUndecidable)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason, workSteps);

                    if (IsStale(first)) continue;

                    // Check bevel truncation limit MaxTime: process all events with t <= MaxTime, stop when t > MaxTime
                    if (hasMaxTime) {
                        ExactSignResult cmpMax = CompareEventTimeToDouble(first.Triple, maxTimeNorm, maxRadicalBits);
                        if (cmpMax == ExactSignResult.Undecidable)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing event time to MaxTime exceeded radical precision budget.", workSteps);
                        if (cmpMax == ExactSignResult.Positive)
                            break;
                    }

                    // Enforce exact time monotonicity
                    ExactSignResult cmpMono = CompareToCurrentTime(ref first.Triple);
                    if (cmpMono == ExactSignResult.Undecidable)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Event time monotonicity check exceeded radical precision budget.", workSteps);
                    if (cmpMono == ExactSignResult.Negative)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Event time regressed below current wavefront time.", workSteps);

                    // Collect ALL simultaneous events at exact time t* = first.Triple
                    var batch = new List<QueueEvent>(4) { first };
                    while (!heap.IsEmpty) {
                        ref QueueEvent next = ref heap.PeekRef();
                        ExactSignResult cmpBatch = CompareEventTimes(ref next.Triple, ref first.Triple, maxRadicalBits);
                        if (cmpBatch == ExactSignResult.Undecidable)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Simultaneous batch comparison exceeded radical precision budget.", workSteps);
                        if (cmpBatch == ExactSignResult.Positive) break;

                        QueueEvent popped = heap.Pop();
                        if (++workSteps > maxWorkSteps)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} event pops).", workSteps);
                        if (predicateUndecidable)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason, workSteps);
                        if (!IsStale(popped))
                            batch.Add(popped);
                    }

                    // Classify every event in the batch; advance phantom splits immediately so any real split at t* joins the batch
                    var validEdgeEvents = new List<QueueEvent>();
                    var validSplitHits = new List<ResolvedSplitHit>();

                    for (int bi = 0; bi < batch.Count; ++bi) {
                        QueueEvent ev = batch[bi];
                        if (IsStale(ev)) continue;

                        if (ev.Kind == QueueEventKind.Edge) {
                            validEdgeEvents.Add(ev);
                        } else {
                            // Test split point against all currently active segments of TargetInputEdgeId
                            bool hitAny = false;
                            List<WaveSegment> targetSegs = inputEdges[ev.TargetInputEdgeId].ActiveSegments;
                            for (int si = 0; si < targetSegs.Count; ++si) {
                                WaveSegment seg = targetSegs[si];
                                if (!seg.Alive || seg == ev.ReflexVertex.InSeg || seg == ev.ReflexVertex.OutSeg)
                                    continue;
                                SplitHitKind kind = ClassifyPointOnSegmentAtEvent(ev.Triple, seg, out bool undec);
                                if (undec)
                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Split on-segment 4-plane check exceeded radical precision budget.", workSteps);
                                if (kind != SplitHitKind.None) {
                                    validSplitHits.Add(new ResolvedSplitHit(ev.ReflexVertex, seg, kind, ev.Triple));
                                    hitAny = true;
                                }
                            }

                            if (!hitAny && !ev.IsWokenSplit) {
                                // Phantom split event: advance reflex vertex to next candidate in (t, k) order
                                if (!AdvanceAndScheduleNextSplit(ev.ReflexVertex, out QueueEvent? sameTimeNext, checkSameTime: true, ref first.Triple)) {
                                    if (budgetExceeded)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps).", workSteps);
                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Phantom split advancement undecidable.", workSteps);
                                }
                                if (sameTimeNext.HasValue) {
                                    if (++workSteps > maxWorkSteps)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps).", workSteps);
                                    batch.Add(sameTimeNext.Value);
                                }
                            }
                        }
                    }

                    if (validEdgeEvents.Count == 0 && validSplitHits.Count == 0)
                        continue;

                    hasCurrentTime = true;
                    currentTimeEvent = first.Triple;

                    StraightSkeleton2dResult batchErr = ProcessSimultaneousBatch(validEdgeEvents, validSplitHits);
                    if (batchErr != null) return batchErr;
                }

                // Freeze any remaining active wavefront loops at MaxTime (bevel mode)
                if (hasMaxTime) {
                    StraightSkeleton2dResult truncErr = FreezeAtMaxTime();
                    if (truncErr != null) return truncErr;
                }

                return null;
            }

            bool IsStale(in QueueEvent ev)
            {
                if (ev.Kind == QueueEventKind.Edge)
                    return !ev.Segment.Alive || ev.Segment.Start != ev.ExpectedStart || ev.Segment.End != ev.ExpectedEnd;
                return !ev.ReflexVertex.Alive;
            }

            /// <summary>
            /// Exact 4-plane check testing whether event point <paramref name="ev"/> (already on <c>seg.Plane</c>)
            /// lies strictly inside, at an endpoint of, or outside active wavefront segment <paramref name="seg"/>.
            /// </summary>
            SplitHitKind ClassifyPointOnSegmentAtEvent(in EventTriple ev, WaveSegment seg, out bool undecidable)
            {
                undecidable = false;
                RoofPlane pStart = seg.Start.PlaneForOutSegStart();
                RoofPlane pEnd = seg.End.PlaneForInSegEnd();

                int dStart = Det2Sign(pStart, seg.Plane);
                int dEnd = Det2Sign(seg.Plane, pEnd);
                if (dStart == 0 || dEnd == 0) {
                    undecidable = true;
                    return SplitHitKind.None;
                }

                EventTriple evXY = ev;
                if (!evXY.HasXY) {
                    ComputeEventXY(evXY, out ExactInterval ex, out ExactInterval ey);
                    evXY = WithEventXY(evXY, ex, ey);
                }

                ExactSignResult sStartRaw = EvaluatePlaneAtEvent(pStart, evXY, maxRadicalBits);
                if (sStartRaw == ExactSignResult.Undecidable) { undecidable = true; return SplitHitKind.None; }
                int sStart = (int)sStartRaw * dStart;
                if (sStart < 0) return SplitHitKind.None;

                ExactSignResult sEndRaw = EvaluatePlaneAtEvent(pEnd, evXY, maxRadicalBits);
                if (sEndRaw == ExactSignResult.Undecidable) { undecidable = true; return SplitHitKind.None; }
                int sEnd = (int)sEndRaw * dEnd;
                if (sEnd < 0) return SplitHitKind.None;

                if (sStart == 0) return SplitHitKind.StartEndpoint;
                if (sEnd == 0) return SplitHitKind.EndEndpoint;
                return SplitHitKind.StrictInterior;
            }

            // =========================================================================
            // Simultaneous Multi-Way Event Batch Resolution (Cyclic Fan + Antiparallel)
            // =========================================================================

            StraightSkeleton2dResult ProcessSimultaneousBatch(
                List<QueueEvent> validEdgeEvents,
                List<ResolvedSplitHit> validSplitHits)
            {
                batchChangedEdgeIds.Clear();
                batchChangedEdgeSet.Clear();
                trackBatchEdgeChanges = true;
                var clusters = new List<EventCluster>(validEdgeEvents.Count + validSplitHits.Count);

                EventCluster FindOrCreateCluster(in EventTriple triple, out bool undec)
                {
                    undec = false;
                    for (int i = 0; i < clusters.Count; ++i) {
                        ExactSignResult same = SameEventPointAtEqualTime(clusters[i].Rep, triple, maxRadicalBits);
                        if (same == ExactSignResult.Undecidable) { undec = true; return null; }
                        if (same == ExactSignResult.Positive) return clusters[i];
                    }
                    var nc = new EventCluster(clusters.Count, triple);
                    clusters.Add(nc);
                    return nc;
                }

                // 1. Add all collapsing edges
                for (int i = 0; i < validEdgeEvents.Count; ++i) {
                    QueueEvent ev = validEdgeEvents[i];
                    EventCluster c = FindOrCreateCluster(ev.Triple, out bool undec);
                    if (undec)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Spatial clustering of edge events exceeded radical precision budget.", workSteps);
                    c.AddCollapsingSeg(ev.Segment);
                    c.AddIncidentVert(ev.Segment.Start);
                    c.AddIncidentVert(ev.Segment.End);
                }

                // 2. Add all valid split hits
                for (int i = 0; i < validSplitHits.Count; ++i) {
                    ResolvedSplitHit hit = validSplitHits[i];
                    EventCluster c = FindOrCreateCluster(hit.Triple, out bool undec);
                    if (undec)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Spatial clustering of split events exceeded radical precision budget.", workSteps);
                    c.AddIncidentVert(hit.ReflexVertex);
                    if (hit.HitKind == SplitHitKind.StartEndpoint) {
                        c.AddIncidentVert(hit.HitSegment.Start);
                    } else if (hit.HitKind == SplitHitKind.EndEndpoint) {
                        c.AddIncidentVert(hit.HitSegment.End);
                    } else if (hit.HitKind == SplitHitKind.StrictInterior) {
                        c.AddInteriorSplitSeg(hit.HitSegment);
                    }
                }

                // 3. Belt-and-suspenders: if any alive segment has BOTH endpoints in the same cluster, mark it collapsing
                var globallyCollapsingSegIds = new HashSet<int>();
                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];
                    for (int vi = 0; vi < c.IncidentVerts.Count; ++vi) {
                        WaveVertex v = c.IncidentVerts[vi];
                        if (v.OutSeg != null && v.OutSeg.Alive && c.IncidentVertIds.Contains(v.OutSeg.End.Id))
                            c.AddCollapsingSeg(v.OutSeg);
                    }
                    for (int si = 0; si < c.CollapsingSegs.Count; ++si)
                        globallyCollapsingSegIds.Add(c.CollapsingSegs[si].Id);
                }

                // Verify no vertex is claimed by two distinct spatial clusters at the same time
                var claimedVerts = new HashSet<int>();
                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];
                    for (int vi = 0; vi < c.IncidentVerts.Count; ++vi) {
                        if (!claimedVerts.Add(c.IncidentVerts[vi].Id))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Wavefront vertex mapped to two distinct spatial clusters at the same event time.", workSteps);
                    }
                }

                // 4. Create rounded skeleton node for each cluster
                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];
                    if (!TryRoundEventPosition(c.Rep, frame, maxRadicalBits, out Vector2d worldPos, out double worldTime))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, "Failed to round skeleton event node to finite double coordinates.", workSteps);
                    c.NodeId = AddEventNode(worldPos, worldTime, c.Rep);
                }

                // 5. Subdivide any non-collapsing active segment split in its strict interior by >= 1 clusters at t*
                var splitsBySeg = new Dictionary<int, (WaveSegment Seg, List<EventCluster> SplitClusters)>();
                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];
                    for (int si = 0; si < c.InteriorSplitSegs.Count; ++si) {
                        WaveSegment seg = c.InteriorSplitSegs[si];
                        if (globallyCollapsingSegIds.Contains(seg.Id)) continue;
                        if (!splitsBySeg.TryGetValue(seg.Id, out var entry)) {
                            entry = (seg, new List<EventCluster>(2));
                            splitsBySeg[seg.Id] = entry;
                        }
                        entry.SplitClusters.Add(c);
                    }
                }

                // Process split segments in deterministic segment-ID order
                if (splitsBySeg.Count > 0) {
                    var splitSegIds = new List<int>(splitsBySeg.Keys);
                    splitSegIds.Sort();
                    for (int idx = 0; idx < splitSegIds.Count; ++idx) {
                        var entry = splitsBySeg[splitSegIds[idx]];
                        WaveSegment origSeg = entry.Seg;
                        List<EventCluster> sClusters = entry.SplitClusters;

                        if (sClusters.Count > 1) {
                            // Sort split points strictly along +d_seg
                            bool sortUndec = false;
                            bool sortTie = false;
                            sClusters.Sort((a, b) => {
                                if (a.ClusterId == b.ClusterId) return 0;
                                ExactSignResult cmp = CompareEventPointsAlongEdge(a.Rep, b.Rep, origSeg.Plane, maxRadicalBits);
                                if (cmp == ExactSignResult.Undecidable) { sortUndec = true; return a.ClusterId.CompareTo(b.ClusterId); }
                                if (cmp == ExactSignResult.Zero) { sortTie = true; return a.ClusterId.CompareTo(b.ClusterId); }
                                return (int)cmp;
                            });
                            if (sortUndec)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Ordering multiple simultaneous split points along an edge exceeded precision budget.", workSteps);
                            if (sortTie)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Two distinct clusters projected to the same point on a split edge.", workSteps);
                        }

                        WaveVertex origStart = origSeg.Start;
                        WaveVertex origEnd = origSeg.End;
                        int eid = origSeg.InputEdgeId;
                        KillSegment(origSeg);

                        int k = sClusters.Count;
                        var subs = new WaveSegment[k + 1];
                        for (int m = 0; m <= k; ++m)
                            subs[m] = CreateSegment(eid);

                        subs[0].Start = origStart;
                        origStart.OutSeg = subs[0];

                        subs[k].End = origEnd;
                        origEnd.InSeg = subs[k];

                        for (int m = 0; m < k; ++m) {
                            sClusters[m].ExtraInSegs.Add(subs[m]);
                            sClusters[m].ExtraOutSegs.Add(subs[m + 1]);
                        }
                    }
                }

                // 6. Resolve each cluster via the Cyclic Fan Rule
                var newlyCreatedVerts = new List<WaveVertex>();
                var antiparallelQueue = new Queue<WaveVertex>();
                var sameEdgeMergeQueue = new Queue<WaveVertex>();
                var mergedSegments = new List<WaveSegment>();

                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];

                    // Close incident vertices and emit traced skeleton arcs
                    for (int vi = 0; vi < c.IncidentVerts.Count; ++vi) {
                        WaveVertex v = c.IncidentVerts[vi];
                        v.Alive = false;
                        AddArc(v.StartNodeId, c.NodeId, v.InSeg.InputEdgeId, v.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                    }

                    // Kill collapsing segments
                    for (int si = 0; si < c.CollapsingSegs.Count; ++si)
                        KillSegment(c.CollapsingSegs[si]);

                    // Gather surviving incoming and outgoing segments around cluster c
                    var rays = new List<FanRay>(2 * c.IncidentVerts.Count + 2 * c.ExtraInSegs.Count);
                    var seenInSeg = new HashSet<int>();
                    var seenOutSeg = new HashSet<int>();

                    for (int vi = 0; vi < c.IncidentVerts.Count; ++vi) {
                        WaveVertex v = c.IncidentVerts[vi];
                        if (v.InSeg != null && v.InSeg.Alive && seenInSeg.Add(v.InSeg.Id))
                            rays.Add(new FanRay(v.InSeg, isIncoming: true));
                        if (v.OutSeg != null && v.OutSeg.Alive && seenOutSeg.Add(v.OutSeg.Id))
                            rays.Add(new FanRay(v.OutSeg, isIncoming: false));
                    }
                    for (int ei = 0; ei < c.ExtraInSegs.Count; ++ei) {
                        WaveSegment s = c.ExtraInSegs[ei];
                        if (s.Alive && seenInSeg.Add(s.Id))
                            rays.Add(new FanRay(s, isIncoming: true));
                    }
                    for (int ei = 0; ei < c.ExtraOutSegs.Count; ++ei) {
                        WaveSegment s = c.ExtraOutSegs[ei];
                        if (s.Alive && seenOutSeg.Add(s.Id))
                            rays.Add(new FanRay(s, isIncoming: false));
                    }

                    if (rays.Count == 0)
                        continue; // Complete local collapse (e.g., triangle or square collapsing to a point)

                    if (seenInSeg.Count != seenOutSeg.Count)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Cluster {c.ClusterId} has unbalanced surviving edges ({seenInSeg.Count} in vs {seenOutSeg.Count} out).", workSteps);

                    // Sort rays in exact CCW cyclic order; on exact ray tie place OUT immediately before IN (0-degree antiparallel interior)
                    bool duplicateSameKindRay = false;
                    rays.Sort((a, b) => {
                        if (a.Seg.Id == b.Seg.Id && a.IsIncoming == b.IsIncoming) return 0;
                        int cmp = CompareRayDirectionCCW(a.Seg.Plane, a.ReverseDir, b.Seg.Plane, b.ReverseDir);
                        if (cmp != 0) return cmp;
                        if (a.IsIncoming == b.IsIncoming) {
                            duplicateSameKindRay = true;
                            return a.Seg.Id.CompareTo(b.Seg.Id);
                        }
                        return a.IsIncoming ? 1 : -1; // OUT before IN
                    });
                    if (duplicateSameKindRay)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Two surviving wavefront edges of the same orientation coincided on the same ray at an event cluster.", workSteps);

                    // Verify strict alternation OUT, IN, OUT, IN, ...
                    int rc = rays.Count;
                    for (int r = 0; r < rc; ++r) {
                        if (rays[r].IsIncoming == rays[(r + 1) % rc].IsIncoming)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Surviving rays around an event cluster do not strictly alternate OUT/IN.", workSteps);
                    }

                    // Pair each OUT ray with the immediately following CCW IN ray
                    int startIdx = rays[0].IsIncoming ? 1 : 0;
                    for (int k = 0; k < rc; k += 2) {
                        FanRay rOut = rays[(startIdx + k) % rc];
                        FanRay rIn = rays[(startIdx + k + 1) % rc];
                        WaveSegment sIn = rIn.Seg;
                        WaveSegment sOut = rOut.Seg;

                        StraightSkeleton2dResult wireErr = WireNewCorner(
                            sIn, sOut, c.NodeId, c.Rep, newlyCreatedVerts, antiparallelQueue, sameEdgeMergeQueue);
                        if (wireErr != null) return wireErr;
                    }
                }

                // 7. Immediately resolve all same-edge collinear reunions and 0-degree antiparallel pairs (horizontal ridges) at time t*
                StraightSkeleton2dResult apErr = ResolveAntiparallelQueue(antiparallelQueue, sameEdgeMergeQueue, newlyCreatedVerts, mergedSegments);
                trackBatchEdgeChanges = false;
                if (apErr != null) return apErr;

                // 7b. Idea A: wake deferred split candidates on any input edge whose segments or endpoints changed at t*
                if (!WakeDeferredSplitsForChangedEdges()) {
                    if (budgetExceeded)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps).", workSteps);
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Wake-up of deferred split candidates exceeded precision budget.", workSteps);
                }

                // 8. Schedule edge events and reflex split events for all newly created alive vertices and merged segments
                var scheduledEdgeSegs = new HashSet<int>();
                for (int i = 0; i < mergedSegments.Count; ++i) {
                    WaveSegment seg = mergedSegments[i];
                    if (seg.Alive && scheduledEdgeSegs.Add(seg.Id)) {
                        if (!TryScheduleEdgeEvent(seg))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable edge event after same-edge merge.", workSteps);
                    }
                }
                for (int i = 0; i < newlyCreatedVerts.Count; ++i) {
                    WaveVertex v = newlyCreatedVerts[i];
                    if (!v.Alive) continue;

                    if (v.InSeg != null && v.InSeg.Alive && scheduledEdgeSegs.Add(v.InSeg.Id)) {
                        if (!TryScheduleEdgeEvent(v.InSeg))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable edge event after batch.", workSteps);
                    }
                    if (v.OutSeg != null && v.OutSeg.Alive && scheduledEdgeSegs.Add(v.OutSeg.Id)) {
                        if (!TryScheduleEdgeEvent(v.OutSeg))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable edge event after batch.", workSteps);
                    }
                    if (v.IsReflex) {
                        if (!AdvanceAndScheduleNextSplit(v)) {
                            if (budgetExceeded)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps).", workSteps);
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable split event for new reflex vertex.", workSteps);
                        }
                    }
                }

                return null;
            }

            StraightSkeleton2dResult WireNewCorner(
                WaveSegment sIn, WaveSegment sOut,
                int nodeId, in EventTriple birthEvent,
                List<WaveVertex> newlyCreatedVerts,
                Queue<WaveVertex> antiparallelQueue,
                Queue<WaveVertex> sameEdgeMergeQueue)
            {
                WaveVertex newV = CreateVertex(nodeId);
                newV.InSeg = sIn;
                newV.OutSeg = sOut;
                newV.HasBirthEvent = true;
                newV.BirthEvent = birthEvent;
                sIn.End = newV;
                sOut.Start = newV;
                MarkInputEdgeChanged(sIn.InputEdgeId);
                MarkInputEdgeChanged(sOut.InputEdgeId);

                int dSign = Det2Sign(sIn.Plane, sOut.Plane);
                if (dSign != 0) {
                    newV.IsReflex = dSign < 0;
                    newlyCreatedVerts.Add(newV);
                    return null;
                }

                int dotSign = DotDirSign(sIn.Plane, sOut.Plane);
                if (dotSign < 0) {
                    newV.IsAntiparallel = true;
                    antiparallelQueue.Enqueue(newV);
                    return null;
                }

                // Mid-propagation 180-degree collinear merge (same direction, same supporting line).
                // Case 1: Two wavefront fragments of the same input edge (or already unified coplanar component)
                // reuniting after a reflex pocket vanished. No new vertical bisector arc is needed; merge sOut into sIn.
                if (sIn.InputEdgeId == sOut.InputEdgeId || FindCoplanar(sIn.InputEdgeId) == FindCoplanar(sOut.InputEdgeId)) {
                    sameEdgeMergeQueue.Enqueue(newV);
                    return null;
                }

                // Case 2: Two distinct collinear input edges meeting mid-propagation.
                // Prefer an exact dyadic vertical bisector plane when the along-edge projection is rational (P / Q);
                // otherwise unify their identical roof plane during propagation (Held & Palfrader 2016) and resolve
                // the exact perpendicular bisector chord post-propagation without altering any wavefront event (#3451).
                if (TryCreateExactRationalVerticalPlane(birthEvent, sOut.Plane, out RoofPlane piPerp)) {
                    newV.CollinearPlane = piPerp;
                    newlyCreatedVerts.Add(newV);
                    return null;
                }

                UnionCoplanar(sIn.InputEdgeId, sOut.InputEdgeId);
                if (deferredCuts == null) deferredCuts = new List<DeferredCollinearCut>(4);
                deferredCuts.Add(new DeferredCollinearCut(sIn.InputEdgeId, sOut.InputEdgeId, nodeId, birthEvent, sIn.Plane));
                sameEdgeMergeQueue.Enqueue(newV);
                return null;
            }

            /// <summary>
            /// Attempts to construct an exact <see cref="RoofPlane"/> vertical bisector at <paramref name="ev"/>
            /// perpendicular to <paramref name="edgePlane"/> whenever the along-edge projection of <paramref name="ev"/>
            /// simplifies to an exact rational <c>P / Q</c> within the operand bit cap.
            /// </summary>
            bool TryCreateExactRationalVerticalPlane(in EventTriple ev, RoofPlane edgePlane, out RoofPlane verticalPlane)
            {
                if (!StraightSkeleton2dKernel.TryCreateExactRationalVerticalPlane(
                        allPlanes.Count, ev, edgePlane, maxRadicalBits, out verticalPlane))
                    return false;
                allPlanes.Add(verticalPlane);
                return true;
            }

            StraightSkeleton2dResult ResolveAntiparallelQueue(
                Queue<WaveVertex> antiparallelQueue,
                Queue<WaveVertex> sameEdgeMergeQueue,
                List<WaveVertex> newlyCreatedVerts,
                List<WaveSegment> mergedSegments)
            {
                while (sameEdgeMergeQueue.Count > 0 || antiparallelQueue.Count > 0) {
                    // Drain same-edge collinear reunions first so segment pointers stay merged before antiparallel checks
                    while (sameEdgeMergeQueue.Count > 0) {
                        WaveVertex m = sameEdgeMergeQueue.Dequeue();
                        if (!m.Alive) continue;
                        WaveSegment msIn = m.InSeg;
                        WaveSegment msOut = m.OutSeg;
                        if (msIn == null || msOut == null || !msIn.Alive || !msOut.Alive || msIn.Id == msOut.Id)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Same-edge collinear merge referenced an inactive or self-looping segment.", workSteps);
                        WaveVertex mw = msOut.End;
                        if (mw == null || mw == msIn.Start)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Same-edge collinear merge formed a degenerate self-loop.", workSteps);
                        m.Alive = false;
                        msIn.End = mw;
                        mw.InSeg = msIn;
                        MarkInputEdgeChanged(msIn.InputEdgeId);
                        KillSegment(msOut);
                        mergedSegments.Add(msIn);
                    }

                    if (antiparallelQueue.Count == 0) break;

                    WaveVertex ap = antiparallelQueue.Dequeue();
                    if (!ap.Alive) continue;

                    WaveSegment sIn = ap.InSeg;
                    WaveSegment sOut = ap.OutSeg;
                    if (!sIn.Alive || !sOut.Alive)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel vertex references an inactive segment.", workSteps);

                    WaveVertex u = sIn.Start;
                    WaveVertex w = sOut.End;

                    // Case A: 2-edge antiparallel loop (u == w)
                    if (u == w) {
                        if (u == ap)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Degenerate 1-vertex antiparallel self-loop.", workSteps);

                        int uNode;
                        if (u.IsAntiparallel) {
                            uNode = u.StartNodeId;
                        } else {
                            // Should not occur unless u was just created at t* without IsAntiparallel
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "2-edge antiparallel loop has non-antiparallel opposite vertex.", workSteps);
                        }

                        // Horizontal ridge: leftFace = sOut gets (uNode -> apNode), rightFace = sIn gets (apNode -> uNode)
                        AddArc(uNode, ap.StartNodeId, sOut.InputEdgeId, sIn.InputEdgeId, isRidge: true, isTruncation: false);
                        ap.Alive = false;
                        u.Alive = false;
                        KillSegment(sIn);
                        KillSegment(sOut);
                        continue;
                    }

                    // Case B: compare distances from ap along ray +d_out to u(t*) and w(t*)
                    ExactSignResult cmp = CompareAntiparallelOppositeEndpoints(ap, sIn, u, sOut, w);
                    if (cmp == ExactSignResult.Undecidable)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing opposite endpoints of an antiparallel collapse exceeded precision budget.", workSteps);

                    if (cmp == ExactSignResult.Negative) {
                        // u is closer to ap than w -> sIn is shorter and collapses completely into ridge (uNode -> apNode)
                        StraightSkeleton2dStatus farSt = TryResolveFarEndpointNode(u, sIn, sOut, ap.BirthEvent, isInEnd: true, out int uNode, out EventTriple uEvent, out string err);
                        if (farSt != StraightSkeleton2dStatus.Success)
                            return StraightSkeleton2dResult.Failed(farSt, err, workSteps);

                        AddArc(uNode, ap.StartNodeId, sOut.InputEdgeId, sIn.InputEdgeId, isRidge: true, isTruncation: false);
                        ap.Alive = false;
                        u.Alive = false;
                        KillSegment(sIn);

                        // Reconnect u.InSeg directly to sOut at uNode
                        WaveSegment prevSeg = u.InSeg;
                        if (prevSeg == null || !prevSeg.Alive)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel collapse found inactive predecessor segment.", workSteps);

                        StraightSkeleton2dResult wireErr = WireNewCorner(
                            prevSeg, sOut, uNode, uEvent, newlyCreatedVerts, antiparallelQueue, sameEdgeMergeQueue);
                        if (wireErr != null) return wireErr;
                    } else if (cmp == ExactSignResult.Positive) {
                        // w is closer to ap than u -> sOut is shorter and collapses completely into ridge (wNode -> apNode)
                        StraightSkeleton2dStatus farSt = TryResolveFarEndpointNode(w, sIn, sOut, ap.BirthEvent, isInEnd: false, out int wNode, out EventTriple wEvent, out string err);
                        if (farSt != StraightSkeleton2dStatus.Success)
                            return StraightSkeleton2dResult.Failed(farSt, err, workSteps);

                        AddArc(wNode, ap.StartNodeId, sOut.InputEdgeId, sIn.InputEdgeId, isRidge: true, isTruncation: false);
                        ap.Alive = false;
                        w.Alive = false;
                        KillSegment(sOut);

                        // Reconnect sIn directly to w.OutSeg at wNode
                        WaveSegment nextSeg = w.OutSeg;
                        if (nextSeg == null || !nextSeg.Alive)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel collapse found inactive successor segment.", workSteps);

                        StraightSkeleton2dResult wireErr = WireNewCorner(
                            sIn, nextSeg, wNode, wEvent, newlyCreatedVerts, antiparallelQueue, sameEdgeMergeQueue);
                        if (wireErr != null) return wireErr;
                    } else {
                        // Equal distance: u(t*) == w(t*) with u != w
                        // Both u and w meet at the exact same point at t*; both sIn and sOut collapse!
                        // Take the end point that already has its node at t*, so that both share it
                        bool viaW = w.IsAntiparallel;
                        if (!viaW && w.HasBirthEvent) {
                            ExactSignResult bornW = CompareEventTimes(w.BirthEvent, ap.BirthEvent, maxRadicalBits);
                            if (bornW == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing equal-length antiparallel endpoint birth time exceeded precision budget.", workSteps);
                            viaW = bornW == ExactSignResult.Zero;
                        }
                        StraightSkeleton2dStatus farSt = TryResolveFarEndpointNode(viaW ? w : u, sIn, sOut, ap.BirthEvent, isInEnd: !viaW, out int meetNode, out EventTriple meetEvent, out string err);
                        if (farSt != StraightSkeleton2dStatus.Success)
                            return StraightSkeleton2dResult.Failed(farSt, err, workSteps);
                        if (viaW) {
                            ExactSignResult bornU = u.HasBirthEvent ? CompareEventTimes(u.BirthEvent, ap.BirthEvent, maxRadicalBits) : ExactSignResult.Negative;
                            if (bornU == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing equal-length antiparallel endpoint birth time exceeded precision budget.", workSteps);
                            if (bornU != ExactSignResult.Zero)
                                AddArc(u.StartNodeId, meetNode, u.InSeg.InputEdgeId, u.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                            else if (u.StartNodeId != meetNode)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel equal-length endpoints had mismatched simultaneous node IDs.", workSteps);
                        }

                        // Also close w's traced arc into meetNode if w was born earlier
                        bool wBornAtSameTime = false;
                        if (w.IsAntiparallel) {
                            wBornAtSameTime = true;
                        } else if (w.HasBirthEvent) {
                            ExactSignResult cmpW = CompareEventTimes(w.BirthEvent, ap.BirthEvent, maxRadicalBits);
                            if (cmpW == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing equal-length antiparallel endpoint birth time exceeded precision budget.", workSteps);
                            wBornAtSameTime = cmpW == ExactSignResult.Zero;
                        }

                        if (!wBornAtSameTime) {
                            AddArc(w.StartNodeId, meetNode, sOut.InputEdgeId, w.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                        } else if (w.StartNodeId != meetNode) {
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel equal-length endpoints had mismatched simultaneous node IDs.", workSteps);
                        }

                        AddArc(meetNode, ap.StartNodeId, sOut.InputEdgeId, sIn.InputEdgeId, isRidge: true, isTruncation: false);
                        ap.Alive = false;
                        u.Alive = false;
                        w.Alive = false;
                        KillSegment(sIn);
                        KillSegment(sOut);

                        WaveSegment prevSeg = u.InSeg;
                        WaveSegment nextSeg = w.OutSeg;
                        if (prevSeg != null && prevSeg.Alive && nextSeg != null && nextSeg.Alive) {
                            if (prevSeg == nextSeg) {
                                // Degenerate 3rd segment vanished too
                                KillSegment(prevSeg);
                            } else {
                                StraightSkeleton2dResult wireErr = WireNewCorner(
                                    prevSeg, nextSeg, meetNode, meetEvent, newlyCreatedVerts, antiparallelQueue, sameEdgeMergeQueue);
                                if (wireErr != null) return wireErr;
                            }
                        }
                    }
                }
                return null;
            }

            ExactSignResult CompareAntiparallelOppositeEndpoints(
                WaveVertex ap, WaveSegment sIn, WaveVertex u, WaveSegment sOut, WaveVertex w)
            {
                bool uAtEvent = u.IsAntiparallel;
                bool wAtEvent = w.IsAntiparallel;

                if (uAtEvent && wAtEvent)
                    return CompareEventPointsAlongEdge(u.BirthEvent, w.BirthEvent, sOut.Plane, maxRadicalBits);

                if (uAtEvent && !wAtEvent) {
                    // Compare known point u.BirthEvent against w = (sOut, w.PlaneForInSegEnd()) along +d_out:
                    // u is before w iff Sign(Pi_q(u)) * Det2(sOut, q) > 0  =>  (u - w).d_out < 0
                    RoofPlane q = w.PlaneForInSegEnd();
                    int d = Det2Sign(sOut.Plane, q);
                    if (d == 0) return ExactSignResult.Undecidable;
                    ExactSignResult eval = EvaluatePlaneAtEvent(q, u.BirthEvent, maxRadicalBits);
                    if (eval == ExactSignResult.Undecidable) return ExactSignResult.Undecidable;
                    int s = (int)eval * d;
                    return s > 0 ? ExactSignResult.Negative : s < 0 ? ExactSignResult.Positive : ExactSignResult.Zero;
                }

                if (!uAtEvent && wAtEvent) {
                    // Compare u = (p, sIn) against known point w.BirthEvent along +d_out = -d_in:
                    // w is before u (along +d_out, i.e., closer to ap than u along -d_in)
                    // <=> w is strictly AFTER u along +d_in
                    // <=> Sign(Pi_p(w)) * Det2(p, sIn) > 0  =>  (u - w).d_out > 0!
                    RoofPlane p = u.PlaneForOutSegStart();
                    int d = Det2Sign(p, sIn.Plane);
                    if (d == 0) return ExactSignResult.Undecidable;
                    ExactSignResult eval = EvaluatePlaneAtEvent(p, w.BirthEvent, maxRadicalBits);
                    if (eval == ExactSignResult.Undecidable) return ExactSignResult.Undecidable;
                    int s = (int)eval * d;
                    return s > 0 ? ExactSignResult.Positive : s < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
                }

                return CompareAntiparallelEndpointsAtEventTime(
                    u.PlaneForOutSegStart(), sIn.Plane,
                    sOut.Plane, w.PlaneForInSegEnd(),
                    ap.BirthEvent, maxRadicalBits);
            }

            StraightSkeleton2dStatus TryResolveFarEndpointNode(
                WaveVertex farVert,
                WaveSegment sIn, WaveSegment sOut,
                in EventTriple tEvent,
                bool isInEnd,
                out int nodeId,
                out EventTriple farEvent,
                out string error)
            {
                nodeId = -1;
                farEvent = default(EventTriple);
                error = null;

                // If farVert was ALREADY born at exact time t*, reuse its exact node and BirthEvent (no zero-length arc!)
                if (farVert.HasBirthEvent) {
                    ExactSignResult cmpBirth = CompareEventTimes(farVert.BirthEvent, tEvent, maxRadicalBits);
                    if (cmpBirth == ExactSignResult.Undecidable) {
                        error = "Comparing far endpoint birth time to antiparallel collapse time exceeded precision budget.";
                        return StraightSkeleton2dStatus.UndecidableEvent;
                    }
                    if (cmpBirth == ExactSignResult.Zero) {
                        nodeId = farVert.StartNodeId;
                        farEvent = farVert.BirthEvent;
                        return StraightSkeleton2dStatus.Success;
                    }
                }

                // farVert was moving before t*: compute exact 3-plane intersection (farPlane, sIn, sOut) at t*
                RoofPlane farPlane = isInEnd ? farVert.PlaneForOutSegStart() : farVert.PlaneForInSegEnd();
                ExactSignResult mSign = TryCreateEventTriple(farPlane, sIn.Plane, sOut.Plane, maxRadicalBits, out farEvent);
                if (mSign == ExactSignResult.Undecidable) {
                    error = "Exact 3-plane intersection for antiparallel ridge far endpoint exceeded precision budget.";
                    return StraightSkeleton2dStatus.UndecidableEvent;
                }
                if (mSign == ExactSignResult.Zero) {
                    error = "Antiparallel ridge far endpoint planes are parallel/degenerate.";
                    return StraightSkeleton2dStatus.TopologyInvariantFailed;
                }

                if (!TryRoundEventPosition(farEvent, frame, maxRadicalBits, out Vector2d worldPos, out double worldTime)) {
                    error = "Failed to round antiparallel ridge far endpoint coordinates.";
                    return StraightSkeleton2dStatus.RoundingFailed;
                }

                nodeId = AddEventNode(worldPos, worldTime, farEvent);
                AddArc(farVert.StartNodeId, nodeId, farVert.InSeg.InputEdgeId, farVert.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                return StraightSkeleton2dStatus.Success;
            }

            // =========================================================================
            // Phase 3: Optional Bevel Truncation at MaxTime
            // =========================================================================

            StraightSkeleton2dResult FreezeAtMaxTime()
            {
                for (int i = 0; i < allVertices.Count; ++i) {
                    WaveVertex v = allVertices[i];
                    if (!v.Alive) continue;

                    RoofPlane pA = v.PlaneForOutSegStart();
                    RoofPlane pB = v.OutSeg.Plane;
                    if (!TryRoundVertexAtTime(pA, pB, maxTimeNorm, frame, maxRadicalBits, out Vector2d worldPos))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, "Failed to round bevel truncation vertex at MaxTime.", workSteps);

                    int tid = AddTruncationNode(worldPos, maxTimeWorld, pA, pB, maxTimeNorm);
                    v.TruncNodeId = tid;
                    AddArc(v.StartNodeId, tid, v.InSeg.InputEdgeId, v.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                }

                for (int i = 0; i < allSegments.Count; ++i) {
                    WaveSegment seg = allSegments[i];
                    if (!seg.Alive) continue;
                    if (seg.Start.TruncNodeId < 0 || seg.End.TruncNodeId < 0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Active truncation segment missing endpoint node.", workSteps);
                    // Active segment runs Start -> End (flat top on left, roof face on right -> reversed half-edge for face)
                    AddArc(seg.Start.TruncNodeId, seg.End.TruncNodeId, leftFace: -1, rightFace: seg.InputEdgeId, isRidge: false, isTruncation: true);
                }

                return null;
            }
        }
    }
}
