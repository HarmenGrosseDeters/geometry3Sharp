// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: resolving self-intersections exactly and dropping components of zero volume
namespace gs
{
    public partial class MeshRobustRepair
    {
        // the parts of m that do not cross themselves as one mesh, then each of the others, with its sign (MeshRobustRepairPartSigns); null if a sign is not certain
        static List<DMesh3> split_crossing_parts(DMesh3 m, List<Index2i> pairs, out List<int> sign)
        {
            var tree = new DMeshAABBTree3(m, true);
            List<MeshRobustRepairPartSigns.Part> parts = MeshRobustRepairPartSigns.Judge(m, tree);
            sign = new List<int>();
            if (parts.Any(p => p.Uncertain))
                return null;
            var partOf = new Dictionary<int, int>();
            for (int k = 0; k < parts.Count; ++k)
                foreach (int t in parts[k].Triangles)
                    partOf[t] = k;
            var crossing = new SortedSet<int>();
            foreach (Index2i pair in pairs ?? MeshRepairMetrics.SelfIntersectionPairs(m))
                if (partOf.TryGetValue(pair.a, out int a) && partOf.TryGetValue(pair.b, out int b) && a == b && parts[a].Sign != 0)
                    crossing.Add(a);
            var rest = new DMesh3(m);
            var meshes = new List<DMesh3> { rest };
            foreach (int k in crossing) {
                meshes.Add(new DSubmesh3(m, parts[k].Triangles).SubMesh);
                sign.Add(parts[k].Sign);
                foreach (int t in parts[k].Triangles)
                    rest.RemoveTriangle(t);
            }
            meshes[0] = new DMesh3(rest, true);
            return meshes;
        }

        // the solid of the mesh with its self-intersections resolved exactly, or null (ExactResolveReason says why)
        // (largestScale: the cleanups relative to the diagonal of the largest component, and a resolve clean but for the
        // degenerate area of NotCleanReason kept as scaleOnly)
        // (nonzero: the space that a part encloses the other way round is solid too (ResolveOpenInputs), in the resolve and in the checks)
        // Parts far from each other (partShare below 1): the cleanups may move surface by a fraction of the largest part only. Real triangles of a small part
        // can lie below the degenerate area of NotCleanReason, which is relative to all triangles, and then need more: where the result is not clean
        // that way, once more with the limit relative to all triangles, but only for triangles below that area (partShareRaised).
        // That limit can take a thin part along, so apply_core accepts such a result only where the limits of the scene succeed too and keep no part better (scene_limits_decide)
        DMesh3 resolve_exactly(DMesh3 from, DMesh3 input, bool orientByInput, bool largestScale = false, bool nonzero = false)
        {
            DMesh3 res = resolve_exactly_once(from, input, orientByInput, largestScale, nonzero);
            if (res != null || largestScale || nonzero || farParts || !(partShare < 1) || CancelF() || ExactResolveReason != "degenerate triangles")
                return res;
            double share = partShare;
            partShare = 1;
            partShareRaised = true;
            try {
                return raisedResult = resolve_exactly_once(from, input, orientByInput, largestScale, false);
            } finally {
                partShare = share;
                partShareRaised = false;
            }
        }
        bool partShareRaised;       // above the part's own limit
        DMesh3 raisedResult;        // the result of that run

        // while oriented_as_given resolves: the key of the input as given; else null
        string refusedAsGiven;

        DMesh3 resolve_exactly_once(DMesh3 from, DMesh3 input, bool orientByInput, bool largestScale, bool nonzero)
        {
            if (refusedAsGiven == null)
                return resolve_oriented(from, input, orientByInput, largestScale, nonzero, out _);
            int rounds = ExactResolveRoundsUsed, pairs = ExactResolvePrecomputedSelfPairsUsed, counts = ExactResolveSelfIntersections.Count, edits = ExactRoundingEdits.Count;
            DMesh3 res = resolve_oriented(from, input, orientByInput, largestScale, nonzero, out string key);
            if (res == null && key != null && CancelF() == false)
                resolves.Refused[key] = new MeshRobustRepairResolves.Refusal { Reason = ExactResolveReason, Rounds = ExactResolveRoundsUsed - rounds, SelfPairs = ExactResolvePrecomputedSelfPairsUsed - pairs,
                    SelfIntersections = ExactResolveSelfIntersections.GetRange(counts, ExactResolveSelfIntersections.Count - counts), Edits = ExactRoundingEdits.GetRange(edits, ExactRoundingEdits.Count - edits) };
            return res;
        }

        // key: of the first round, where refusedAsGiven is set (null: it did not come to it, or was refused before)
        DMesh3 resolve_oriented(DMesh3 from, DMesh3 input, bool orientByInput, bool largestScale, bool nonzero, out string key)
        {
            key = null;
            var timer = Stopwatch.StartNew();
            // components far apart (farParts): the cleanups are relative to the largest component from the first attempt on (they
            // collapsed or eroded the parts that are small next to the diagonal of all triangles, with Apply() true)
            bool relativeScale = largestScale || farParts;
            // inside-out parts flipped, so that the solid is where the winding number is positive (guessed from
            // the nesting of the components, or from the input's solid)
            int flipped = 0;
            DMesh3 m = orientByInput ? oriented_by_reference_cached(from, input, out flipped) : oriented_copy(from);
            add_phase("exact.orient", timer.ElapsedMilliseconds); timer.Restart();
            if (orientByInput && flipped == 0)
                return null;        // the same orientation as before: the same result (ExactResolveReason kept)
            // closed components of numerically zero volume (#1983, the rule of #1067), eg an open sheet that the repair stage capped with a
            // flat fill: exactly flat in one frame, a sub-ulp sliver in a rotated one, so its fate depended on the frame
            // (not with the nonzero rule: a part that crosses itself, eg a figure eight of two equal lobes, has no volume only because the region inside out counts against
            // the other, and that rule fills both; a flat part encloses nothing by it either)
            int thin = 0;
            double thinArea = 0;
            if (nonzero == false)
                m = DropThinComponents(m, out thin, out thinArea, ZeroVolumeUlpsLog, ZeroVolumeProvenance ? () => provenance_positions(input) : (Func<HashSet<Vector3d>>)null);
            bool closed = ExactMeshBoolean.IsWindingClosed(m);
            add_phase("exact.closed", timer.ElapsedMilliseconds); timer.Restart();
            if (closed == false) {
                ExactResolveReason = "not closed (winding number)";
                // (a scale cannot change that: the retry relative to the largest component is not tried for it)
                notClosedFrom = from;
                return null;
            }
            List<Index2i> gatePairs = null;
            long maxPieces = 0;     // (0: no limit)
            if (ExactResolveMaxPairs > 0) {
                gatePairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, ExactResolveMaxPairs);
                add_phase("exact.gate", timer.ElapsedMilliseconds); timer.Restart();
                if (gatePairs.Count > ExactResolveMaxPairs) {
                    if (ExactResolveMaxPieces > ExactResolveMaxPairs) {
                        int most = (int)Math.Min(ExactResolveMaxPieces, int.MaxValue - 2);
                        gatePairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, most);
                        add_phase("exact.gate", timer.ElapsedMilliseconds); timer.Restart();
                        maxPieces = gatePairs.Count > most ? 0 : ExactResolveMaxPieces;
                    }
                    if (maxPieces == 0) {
                        ExactResolveReason = "too many self-intersections";
                        return null;
                    }
                }
            }
            for (int round = 0; round < ExactResolveRounds; ++round) {
                if (CancelF())
                    return null;
                timer.Restart();
                var resolve = new ExactMeshBoolean(m, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                    SafeRounding = SafeRounding, RoundingMaxDisplacement = RoundingMaxDisplacement, RoundingUlpFactor = RoundingUlpFactor,
                    RoundingAbsoluteTolerance = RoundingAbsoluteTolerance, StrictRounding = StrictRounding,
                    RoundingMaxPairTests = RoundingMaxPairTests, RoundingPairTestsDefectScale = RoundingPairTestsDefectScale,
                    RoundingPairTestsMaxGrowth = RoundingPairTestsMaxGrowth, Cancellation = Cancellation,
                    RoundingConflictSearch = false,     // (what the rounding leaves goes to the next round, and then to the wrap: as before)
                    // (every round's mesh is closed: the first by the IsWindingClosed check above, a later one because the round
                    // before continues only with a result whose NotCleanReason, without the self-intersection check, is empty. The
                    // opt-in is kept as a guard, as before the default of AllowOpenMeshes changed)
                    AllowOpenMeshes = true,
                    MaxPieces = maxPieces, EnableEarlyPieceBudgetCheck = maxPieces > 0,
                    // Round 0 only: gatePairs is the complete sorted superset G(m) of m's self-pairs (U(m) <= G(m)): the search for them
                    // did not stop at its limit; later rounds resolve modified res whose triangle IDs and pairs differ.
                    PrecomputedSelfPairs = (round == 0 && gatePairs != null) ? new IReadOnlyList<Index2i>[] { gatePairs, null } : null
                };
                // (the first round only: its result is the boundary of that solid, outward, and a later round resolves what the rounding left)
                bool insideOut = false;
                if (nonzero && round == 0) {
                    // (each part that crosses itself is a mesh of its own, so that the rule sees its winding number)
                    List<DMesh3> meshes = split_crossing_parts(m, gatePairs, out List<int> sign);
                    if (meshes == null) {
                        ExactResolveReason = "a part that crosses itself may be a cavity or a body";
                        return null;
                    }
                    resolve.Meshes = meshes;
                    resolve.PrecomputedSelfPairs = null;
                    resolve.WindingPredicate = (w) => {
                        int sum = w[0];
                        for (int k = 0; k < sign.Count; ++k) {
                            insideOut |= sign[k] * w[k + 1] < 0;
                            sum += sign[k] * Math.Abs(w[k + 1]);
                        }
                        return sum > 0;
                    };
                }
                if (refusedAsGiven != null && round == 0) {
                    string asked = MeshRobustRepairResolves.RefusalKey(MeshRobustRepairResolves.Key(m, resolve), refusedAsGiven, relativeScale, partShareRaised, partShare, lostPartInput != null, FullReading);
                    if (resolves.Refused.TryGetValue(asked, out MeshRobustRepairResolves.Refusal refused)) {
                        ExactResolveReason = refused.Reason;
                        ExactResolveRoundsUsed += refused.Rounds;
                        ExactResolvePrecomputedSelfPairsUsed += refused.SelfPairs;
                        ExactResolveSelfIntersections.AddRange(refused.SelfIntersections);
                        ExactRoundingEdits.AddRange(refused.Edits);
                        ++resolves.RepeatedResults;
                        return null;
                    }
                    key = asked;
                }
                MeshRobustRepairResolves.Outcome outcome = nonzero || resolves == null ? MeshRobustRepairResolves.Run(resolve) : resolves.Compute(m, resolve);
                DMesh3 res = outcome.Result;
                // (the solid of the attempts before, and a closed input decides every point: refused again)
                if (nonzero && round == 0 && insideOut == false && input_solid(input).WindingClosed)
                    return null;
                ExactResolveRounding = outcome.Rounding;
                SeparatedRounding = null;
                add_phase("exact.resolve", timer.ElapsedMilliseconds); timer.Restart();
                ExactResolveRoundsUsed++;
                ExactResolvePrecomputedSelfPairsUsed += outcome.UsedSelfPairs;
                // (a rounding that kept components only because their removal would have emptied a thin input's result,
                // #985: not clean, as an empty result was before; the wrap fallback takes it, as it did then)
                if (res == null || res.TriangleCount == 0 || (outcome.Rounding != null && outcome.Rounding.KeptWhenEmptied > 0)) {
                    ExactResolveReason = outcome.Status == ExactMeshBoolean.BooleanStatus.RoundingNotClean ? "rounding not clean (StrictRounding)"
                        : outcome.Status == ExactMeshBoolean.BooleanStatus.BudgetExceeded ? "too many self-intersections" : "resolve failed";
                    return null;
                }
                // slivers where intersection curves nearly meet: collapsed or flipped by the cleanup
                // (only checks up to "degenerate triangles": avoids running InconsistentlyOrientedEdges and FindInvertedComponents
                // here when the result is only tested for degenerate triangles and checked again after separation below)
                string reason = not_clean_before_orientation(res);
                // the safe rounding's count of intersections holds only for the mesh it returned
                bool editedAfterRounding = false;
                if (reason == "degenerate triangles") {
                    editedAfterRounding = true;
                    // (relative to the largest component, as the safe rounding, where the diagonal of all triangles would
                    // collapse real surface: a small part far from the rest must not make every other triangle
                    // degenerate; elsewhere relative to all triangles, as NotCleanReason, as before)
                    double scale = relativeScale ? MeshRepairMetrics.LargestComponentDiagonal(res) : MeshRepairMetrics.TriangleBounds(res).DiagonalLength;
                    // (how far the cleanups may move the surface: a fraction of the largest part)
                    double moveScale = partShare < 1 ? partShare * MeshRepairMetrics.TriangleBounds(res).DiagonalLength : double.NaN;
                    res = without_degenerate(res, relativeScale, scale, moveScale);
                }
                // where solids touch (at a vertex or along an edge) Resolve gives manifold sheets with duplicated
                // vertices, which touch: separate them minimally
                var separated = new List<int>();
                SeparateTouchingVertices(res, SeparateFraction, separated, remember_contact);
                // (the separation can make new slivers and intersections: repaired again; without moves the safe
                // rounding's counts hold, there were no touching vertices)
                int si = -1;
                if (SafeRounding) {
                    var first = outcome.Rounding;
                    int edits = 0;
                    if (separated.Count == 0) {
                        // (the cleanup and CollapseSlivers above can add intersections, and ScaleNotFinite / OutsideRange
                        // skip the scan with RemainingIntersections == 0: then counted below by MeshRepairMetrics)
                        if (editedAfterRounding == false && first.ScaleNotFinite == false && first.OutsideRange == false)
                            si = first.RemainingIntersections;
                    } else {
                        // (all of the mesh: the edits at the former contacts, which the safe rounding must not
                        // make, are possible now. When the first rounding certified 0 remaining intersections and no
                        // post-rounding cleanup ran, SeparateTouchingVertices placed every vertex at a shared position
                        // in separated, so any pair of triangles with no vertex in separated is untouched, shares no
                        // coincident distinct vertices, and was already certified intersection-free by first)
                        Func<int, bool> cleanUntouched = null;
                        if (applyCache != null && editedAfterRounding == false && first.RemainingIntersections == 0
                            && first.ScaleNotFinite == false && first.OutsideRange == false) {
                            var isSeparated = new bool[res.MaxVertexID];
                            foreach (int vid in separated)
                                isSeparated[vid] = true;
                            cleanUntouched = (v) => v < isSeparated.Length && isSeparated[v] == false;
                        }
                        var rounding = new MeshRoundingRepair(res) {
                            MaxDisplacement = RoundingMaxDisplacement, UlpFactor = StrictRounding ? 0 : RoundingUlpFactor,
                            AbsoluteTolerance = StrictRounding ? 0 : RoundingAbsoluteTolerance, MaxPairTests = RoundingMaxPairTests,
                            PairTestsDefectScale = RoundingPairTestsDefectScale, PairTestsMaxGrowth = RoundingPairTestsMaxGrowth,
                            CleanUntouchedVertexF = cleanUntouched
                        };
                        if (resolves == null)
                            rounding.Apply();
                        else
                            rounding = resolves.Round(rounding, cleanUntouched == null ? null : separated);
                        if (rounding.UsedLocalNonExactScan)
                            ApplyCacheSeparatedLocalScans++;
                        SeparatedRounding = rounding;
                        edits = rounding.Collapses + rounding.Flips + rounding.Moves + rounding.Zips + rounding.VertexRemovals + rounding.RemovedTriangles;
                        if (edits > 0)
                            res = new DMesh3(res, true);
                        if (rounding.ScaleNotFinite == false && rounding.OutsideRange == false)
                            si = rounding.RemainingIntersections;
                    }
                    ExactRoundingEdits.Add(new Index2i(first.Collapses + first.Flips + first.Moves + first.Zips + first.VertexRemovals + first.RemovedTriangles, edits));
                }
                reason = not_clean_reason(res, false);
                // (clean but for the degenerate area of NotCleanReason: the rest of the checks as for a clean one)
                bool onlyScale = relativeScale && nonzero == false && reason == "degenerate triangles" && not_clean_reason_at_scale(res, applyCache?.Inverted) == "";
                if (onlyScale)
                    reason = "";
                if (reason == "" && CheckSelfIntersections) {
                    if (si < 0)
                        si = MeshRepairMetrics.SelfIntersections(res);
                    ExactResolveSelfIntersections.Add(si);
                    if (si > 0)
                        reason = "self-intersections";
                }
                add_phase("exact.check", timer.ElapsedMilliseconds); timer.Restart();
                if (reason == "self-intersections") {
                    // from rounding the new vertices (or the cleanup): tiny, resolved by the next round
                    ExactResolveReason = reason;
                    m = res;
                    continue;
                }
                if (reason != "") {
                    ExactResolveReason = reason;
                    return null;
                }
                {
                    double iou;
                    string differs = nonzero ? open_volume_check(input, res, out iou) : volume_check(input, res, out iou);
                    add_phase("exact.volume", timer.ElapsedMilliseconds);
                    if (differs != "") {
                        ExactResolveReason = differs;
                        if (onlyScale == false && nonzero == false)
                            refused_by_reading(from, res, thin, thinArea);
                        return null;
                    }
                    // (a rejected result must not leave its IoU: checked first)
                    if (topology_changed(from, res) && RejectTopologyChange) {
                        ExactResolveReason = "topology changed (genus " + GenusBefore.ToString(CultureInfo.InvariantCulture)
                            + " -> " + GenusAfter.ToString(CultureInfo.InvariantCulture) + ")";
                        return null;
                    }
                    if (MinVolumeIoU > 0)
                        RepairVolumeIoU = iou;
                }
                // components far apart compared to their size: the cleanups relative to the diagonal of all triangles may have
                // collapsed a part, which the IoU and the box of all triangles do not see: not accepted, the retry relative to the
                // largest component follows
                if (largestScale == false && lostPartInput != null && BypassEarlyLostPartChecks == false) {
                    if (lost_part(input, res)) {
                        ExactResolveReason = PartsLostFarReason;
                        lostFarRejected = true;
                        return null;
                    }
                    lostPartCheckedInput = input;
                    lostPartCheckedMesh = res;
                    lostPartCheckedStamp = res.ShapeTimestamp;
                }
                if (onlyScale) {
                    // (the first one: the repair result's before the input's)
                    if (scaleOnly == null) {
                        scaleOnly = res;
                        scaleOnlyFromInput = from == input;
                        scaleOnlyThin = thin;
                        scaleOnlyThinArea = thinArea * frameAreaBack();
                    }
                    ExactResolveReason = ScaleDisparity;
                    return null;
                }
                ExactResolveReason = "";
                ThinComponentsRemoved = thin;
                ThinComponentsArea = thinArea * frameAreaBack();
                return res;
            }
            return null;
        }

        // The result of an exact resolve without its degenerate triangles; moveScale: how far that may move the surface is relative to it (NaN: to the whole mesh). First only what NotCleanReason calls
        // degenerate: a needle has a real area, and to clean all needles because of one such triangle somewhere flattened walls and plates about as thin as the cleanup may move the surface.
        // The needles too, where that is not enough or takes a part of a component away (beside a far larger one all triangles of a pin can count as degenerate), but not above the part's own limit
        internal DMesh3 without_degenerate(DMesh3 res, bool relativeScale, double scale, double moveScale)
        {
            if (partShareRaised)
                return without_degenerate(res, false, relativeScale, scale, moveScale);
            int[] componentOf;
            int n = MeshRepairMetrics.ComponentBoxes(res, out componentOf).Count;
            // (collapses and flips keep the ids of the triangles)
            var componentOfTriangle = new int[res.MaxTriangleID];
            foreach (int t in res.TriangleIndices())
                componentOfTriangle[t] = componentOf[res.GetTriangle(t).a];
            double[] before = component_volumes(res, componentOfTriangle, n), after = null;
            DMesh3 only = without_degenerate(new DMesh3(res), false, relativeScale, scale, moveScale, m => after = component_volumes(m, componentOfTriangle, n));
            bool kept = true;
            for (int c = 0; c < n; ++c)
                kept &= Math.Abs(after[c] - before[c]) <= CleanedVolumeChange * Math.Abs(before[c]);
            return kept && not_clean_before_orientation(only) != "degenerate triangles" ? only : without_degenerate(res, true, relativeScale, scale, moveScale);
        }

        /// <summary> the volume of a component may change by at most this share where only the degenerate triangles are cleaned </summary>
        internal const double CleanedVolumeChange = 0.01;

        static double[] component_volumes(DMesh3 mesh, int[] componentOfTriangle, int n)
        {
            var volume = new double[n];
            var origin = new Vector3d[n];
            var seen = new bool[n];
            foreach (int t in mesh.TriangleIndices()) {
                int c = componentOfTriangle[t];
                Vector3d a = mesh.GetTriVertex(t, 0);
                if (seen[c] == false) {
                    seen[c] = true;
                    origin[c] = a;
                }
                volume[c] += (a - origin[c]).Dot((mesh.GetTriVertex(t, 1) - origin[c]).Cross(mesh.GetTriVertex(t, 2) - origin[c])) / 6;
            }
            return volume;
        }

        // needles: the cleanup also removes the long thin ones. cleaned: asked with the mesh before its ids change
        DMesh3 without_degenerate(DMesh3 res, bool needles, bool relativeScale, double scale, double moveScale, Action<DMesh3> cleaned = null)
        {
            var cleanup = new MeshPostRepairCleanup(res) { ReferenceDiagonal = relativeScale ? scale : double.NaN, DisplacementDiagonal = moveScale, InvertedCache = applyCache?.Inverted };
            if (needles == false)
                cleanup.MaxAspectRatio = double.PositiveInfinity;
            cleanup.Apply();
            bool seedClean = applyCache != null && cleanup.LastUnitScale == 1 && cleanup.FlippedComponents == 0 && res.IsCompact;
            if (cleaned == null)
                res = new DMesh3(res, true);
            if (seedClean)
                applyCache.Inverted.SeedEmpty(res);
            // the cleanup keeps slivers whose collapse would distort or fold a neighbour: collapsed anyway,
            // the self-intersections that can create are found below and resolved by the next round (so
            // only when they are checked)
            if (CheckSelfIntersections && not_clean_before_orientation(res) == "degenerate triangles"
                && collapse_slivers(res, 1e-4, 5, scale > 0 && scale < double.PositiveInfinity ? scale : MeshRepairMetrics.TriangleBounds(res).DiagonalLength, moveScale) > 0 && cleaned == null)
                res = new DMesh3(res, true);
            if (cleaned == null)
                return res;
            cleaned(res);
            return new DMesh3(res, true);
        }

        // the area of the working frame in the caller's units (the frame scales lengths by frameScale)
        double frameAreaBack() { return 1 / (frameScale * frameScale); }

        /// <summary>
        /// m without its closed connected components of numerically zero volume (#1983) that come from no closed component of the input:
        /// MeshRoundingRepair.numerically_zero_volume, the rule of #1067 with its threshold of one unit in the last place (2 |V| / area below
        /// ulp of the component's largest coordinate, decided exactly; not decided, so kept, where that threshold is zero or subnormal, eg
        /// coordinates near 1e-110 whose volume underflows). The rounding repair removes such components of its result untouched by any edit;
        /// here the rule is applied to the resolve's input, where a component is united with the rest before the rounding repair sees it.
        /// Provenance (reviews of #2000): the repair stage can thin a real small solid of the input below one ulp (a bar of 2.6 ulps became
        /// 0.64 far from the origin), so such a component is kept if any of its vertices lies in P (provenancePositions, ProvenancePositions:
        /// the vertex positions of the qualifying components of the welded input, closed ones whatever their volume and open ones whose capped
        /// volume is not numerically zero, minus every position shared with a component that does not qualify). The repair stage moves some
        /// vertices (a collapse moves one end onto the other), so not every vertex of a thinned solid is at an input position, but the ones it
        /// did not move are, and those belong to that solid alone. A flat open sheet caps to zero volume and does not qualify: the positions it
        /// shares with a box (a vertex on the box's face or corner, a small cube at its corner) leave P, and its pseudo-solid (the sheet capped
        /// with a flat fill by the repair stage, the case of #1983) has no vertex in P and goes. The input, its repair result and m share the
        /// working frame, so positions compare exactly.
        /// Open components are never removed (they may close the rest by position). As the rounding repair with KeepWhenEmptied (#985, which
        /// ExactMeshBoolean sets where an input is itself thin): if every triangle of m would go, nothing is removed, and m is resolved as
        /// before. m itself if nothing goes. provenancePositions is called only if a component of m is numerically zero (null: no
        /// provenance, every such component goes).
        /// zeroVolumeUlps (tests): the thickness 2 |V| / area of each closed component, in units in the last place of its largest coordinate.
        /// </summary>
        internal DMesh3 DropThinComponents(DMesh3 m, out int removed, out double removedArea, List<double> zeroVolumeUlps = null,
            Func<HashSet<Vector3d>> provenancePositions = null)
        {
            removed = 0;
            removedArea = 0;
            if (m.TriangleCount == 0)
                return m;
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var drop = new List<int>();
            HashSet<Vector3d> real = null;
            foreach (var comp in comps.Components) {
                var list = new List<int>(comp.Indices);
                if (zero_volume_closed(m, list, out double area, out double ulps) == false) {
                    if (ulps >= 0)
                        zeroVolumeUlps?.Add(ulps);
                    continue;
                }
                zeroVolumeUlps?.Add(ulps);
                if (provenancePositions != null) {
                    real = real ?? provenancePositions();
                    bool fromReal = false;
                    foreach (int t in list) {
                        Index3i tv = m.GetTriangle(t);
                        fromReal |= real.Contains(m.GetVertex(tv.a)) || real.Contains(m.GetVertex(tv.b)) || real.Contains(m.GetVertex(tv.c));
                        if (fromReal)
                            break;
                    }
                    if (fromReal)
                        continue;
                }
                drop.AddRange(list);
                removed++;
                removedArea += area;
            }
            if (removed > 0 && drop.Count == m.TriangleCount) {
                // (every triangle would go: kept, as the rounding repair's KeepWhenEmptied)
                removed = 0;
                removedArea = 0;
                return m;
            }
            if (removed == 0)
                return m;
            var copy = new DMesh3(m);
            foreach (int t in drop)
                copy.RemoveTriangle(t, true, false);
            return new DMesh3(copy, true);
        }

        // whether the triangles list of m form a closed component of numerically zero volume (MeshRoundingRepair.numerically_zero_volume
        // with the sums of its measure_components_before, relative to the component's first vertex); area its computed area, ulps its
        // thickness 2 |V| / area in units in the last place of its largest coordinate (-1 for an open component)
        static bool zero_volume_closed(DMesh3 m, List<int> list, out double area, out double ulps)
        {
            area = 0;
            ulps = -1;
            foreach (int t in list) {
                Index3i te = m.GetTriEdges(t);
                if (m.IsBoundaryEdge(te.a) || m.IsBoundaryEdge(te.b) || m.IsBoundaryEdge(te.c))
                    return false;
            }
            Vector3d o = m.GetVertex(m.GetTriangle(list[0]).a), a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
            double volume = 0, tripleNorms = 0, largest = 0;
            foreach (int t in list) {
                m.GetTriVertices(t, ref a, ref b, ref d);
                area += 0.5 * (b - a).Cross(d - a).Length;
                volume += (a - o).Dot((b - o).Cross(d - o)) / 6;
                tripleNorms += (a - o).Length * (b - o).Length * (d - o).Length;
                largest = Math.Max(largest, Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, d.MaxAbs)));
            }
            ulps = 2 * Math.Abs(volume) / area / MeshRobustRepairLostArea.Ulp(largest);
            return MeshRoundingRepair.numerically_zero_volume(m, list, volume, area, largest, tripleNorms);
        }

        // the positions P of DropThinComponents' provenance (reviews of #2000): the vertex positions of the qualifying connected components of
        // input (the welded input), minus every position that is also a vertex of a component that does not qualify. A component qualifies
        // if it is closed, whatever its volume, or open with a capped volume that is not numerically zero (CappedZeroVolume). A flat open
        // sheet caps to zero volume and does not qualify, so the positions it shares with a box (a vertex of its interior or boundary on the
        // box's face or corner, a cube at its corner) are not in P, and its pseudo-solid has no vertex in P. One pass over input: the
        // components, and per open component its own boundary (O(n log n) in all, the buffers reused across components)
        internal static HashSet<Vector3d> ProvenancePositions(DMesh3 input)
        {
            var qualifying = new HashSet<Vector3d>();
            var other = new HashSet<Vector3d>();
            var comps = new MeshConnectedComponents(input);
            comps.FindConnectedT();
            var cap = new CapBuffers();
            for (int c = 0; c < comps.Count; ++c) {
                int[] tris = comps.Components[c].Indices;
                bool qualifies = CappedZeroVolume(input, tris, cap) == false;
                HashSet<Vector3d> into = qualifies ? qualifying : other;
                foreach (int t in tris) {
                    Index3i tv = input.GetTriangle(t);
                    into.Add(input.GetVertex(tv.a));
                    into.Add(input.GetVertex(tv.b));
                    into.Add(input.GetVertex(tv.c));
                }
            }
            qualifying.ExceptWith(other);
            return qualifying;
        }

        // sets TopologyChanged, GenusBefore and GenusAfter for the exact resolve of from into res (judged only if from
        // is closed and has no bowtie vertices); returns TopologyChanged
        bool topology_changed(DMesh3 from, DMesh3 res)
        {
            var before = MeshTopologySummary.Compute(from);
            if (before.BoundaryEdges > 0 || before.BowtieVertices > 0) {
                TopologyChanged = false;
                GenusBefore = GenusAfter = double.NaN;
                return false;
            }
            var after = MeshTopologySummary.Compute(res);
            GenusBefore = before.Genus;
            GenusAfter = after.Genus;
            // a union of several parts changes the components and with them the genus by construction (a ring of
            // overlapping parts, parts merged or split): judged only where the components are kept
            TopologyChanged = before.Components == after.Components && GenusBefore != GenusAfter;
            return TopologyChanged;
        }

        // the alpha and offset of the wrap of a small input: alpha from the median length of its edges (those that are not tiny against the
        // diagonal), if that is above the default diag / WrapRelativeAlpha; 0 and 0 (the default alpha) otherwise
        void small_input_wrap(DMesh3 mesh, out double alpha, out double offset)
        {
            alpha = offset = 0;
            if (!(WrapRelativeAlpha > 0) || !(WrapRelativeOffset > 0) || !(SmallInputWrapEdgeDivisor > 0))
                return;
            double diag = mesh.GetBounds().DiagonalLength;
            if (!(diag > 0) || double.IsInfinity(diag))
                return;
            var lengths = new List<double>();
            foreach (int e in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(e);
                double len = mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
                if (len > 1e-6 * diag)
                    lengths.Add(len);
            }
            if (lengths.Count == 0)
                return;
            lengths.Sort();
            double wanted = lengths[lengths.Count / 2] / SmallInputWrapEdgeDivisor;
            if (!(wanted > diag / WrapRelativeAlpha) || double.IsInfinity(wanted))
                return;
            alpha = wanted;
            offset = wanted * (WrapRelativeAlpha / WrapRelativeOffset);
        }
    }
}
