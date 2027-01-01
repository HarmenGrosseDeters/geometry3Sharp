// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using ExactInt3 = g3.ConvexHull3.ExactInt3;

namespace g3
{
    public sealed partial class ExactMeshMinkowskiSum
    {
        sealed class CoplanarPatch
        {
            public List<int> LoopUniqueIds; // CCW loop of unique local vertex ids in G
            public ExactInt3[] LoopPoints;
            public List<Index3i> Triangles; // of the patch, unique local vertex ids in G
        }

        sealed class PatchHullEntry
        {
            public DMesh3 Mesh;
            public ExactInt3 Center2; // sum of bbox min and max (twice the center, exact integer)
            public int CanonicalIndex;
        }

        struct PatchHullWorkResult
        {
            public DMesh3 Mesh;
            public ExactInt3 Center2;
            public bool ExactInputs;
            public double MaxErr;
            public long OrientCalls;
            public long BigIntCalls;
            public long HullTris;
            public MinkowskiStatus Status;
            public string Error;
        }

        struct TreeUnionWorkResult
        {
            public bool RanUnion;
            public DMesh3 Mesh;
            /// <summary>
            /// True when the rounded mesh came from an exact union with <c>op.RoundingClean == true</c>.
            /// That guarantees no self-intersections, no degenerate triangles, and no false contacts from
            /// rounding (sound for <c>ExactMeshArrangement.SkipSelfPairs</c>), though unlike root
            /// <c>IsRoundedMeshClean</c> it does not rule out closed inside-out slivers or non-closed
            /// intermediate meshes (each subsequent union still enforces <c>AllowOpenMeshes = false</c>).
            /// </summary>
            public bool CertifiedClean;
            public int CertifiedInputsUsed;
            public long SelfJoinSkipped;
            public long Pieces;
            public MinkowskiStatus Status;
            public string Error;
            public long Edits;
            public long RemovedComps;
            public long RemovedTris;
            // (op removed a part that its coordinates resolve)
            public bool LostPart;
            public double MaxDrift;
        }

        bool ComputeBoundaryPatchSweep(
            OperandData genOp,
            GridMesh genGrid,
            ExactInt3 centerG,
            ConvexHull3.ExactGridHull convexHull,
            ExactInt3 centerC,
            int scaleExp,
            Stopwatch sw)
        {
            StageProgressReporter rep = activeProgress;
            if (rep != null) {
                rep.BeginStage("partition", 0);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled before partitioning patches");
            }

            List<CoplanarPatch> patches = PartitionCoplanarConvexPatches(genOp);
            Counts["raw_triangles_g"] = genOp.Triangles.Length;
            Counts["coplanar_patch_count"] = patches.Count;
            Counts["convex_hull_vertices_tool"] = convexHull.LocalVertices.Length;

            if (patches.Count == 0)
                return fail(MinkowskiStatus.InvalidInput, "general operand produced no non-degenerate boundary patches");
            if (JoinConvexPatches) {
                try {
                    patches = new ConvexPatchJoiner(patches, genOp.LocalVertices, genGrid, convexHull.LocalVertices.Length, Cancellation).Join(MaxPatchHulls);
                } catch (OperationCanceledException) {
                    return fail(MinkowskiStatus.Cancelled, "cancelled while joining convex patches");
                }
            }
            Counts["patch_count"] = patches.Count;
            if (patches.Count > MaxPatchHulls)
                return fail(MinkowskiStatus.BudgetExceeded,
                    "convex patch count " + patches.Count + (JoinConvexPatches ? " or more" : "") + " exceeds MaxPatchHulls " + MaxPatchHulls);

            // Check total vertex-sum pairs across all patches before building hulls.
            long totalPairs = 0;
            int toolVertCount = convexHull.LocalVertices.Length;
            for (int i = 0; i < patches.Count; ++i)
                totalPairs += (long)patches[i].LoopPoints.Length * toolVertCount;
            if (totalPairs > MaxConvexPointPairs)
                return fail(MinkowskiStatus.BudgetExceeded,
                    "patch vertex sum count " + totalPairs + " exceeds MaxConvexPointPairs " + MaxConvexPointPairs);

            PhaseMilliseconds["partition"] = sw.ElapsedMilliseconds;
            sw.Restart();

            if (Cancellation.IsCancellationRequested)
                return fail(MinkowskiStatus.Cancelled, "cancelled after partitioning patches");

            // Canonical anchor b0 in convexHull minimizing exact squared distance to centerC (= 0 in local coords).
            ExactInt3 anchorB0 = convexHull.LocalVertices[0];
            BigInteger bestDist2 = anchorB0.LengthSquared;
            for (int i = 1; i < convexHull.LocalVertices.Length; ++i) {
                ExactInt3 cand = convexHull.LocalVertices[i];
                BigInteger d2 = cand.LengthSquared;
                if (d2 < bestDist2 || (d2 == bestDist2 && cand.CompareTo(anchorB0) < 0)) {
                    bestDist2 = d2;
                    anchorB0 = cand;
                }
            }

            ExactInt3 totalShift = centerG + centerC;
            bool exactInputs = true;
            double maxInputErr = 0.0;

            // Build base solid G0 = G + b0 in world coordinates.
            DMesh3 g0 = BuildShiftedMesh(genGrid, anchorB0 + totalShift, scaleExp, ref exactInputs, ref maxInputErr, out string g0Error);
            if (g0 == null)
                return fail(MinkowskiStatus.InvalidInput, g0Error);

            // Build exact convex hull H_k = patch_k ⊕ C for every coplanar convex patch (parallel over k, reduced canonically).
            if (rep != null) {
                rep.BeginStage("patch_hulls", patches.Count);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during patch hull construction");
            }
            ExactInt3[] toolVerts = convexHull.LocalVertices;
            var patchResults = new PatchHullWorkResult[patches.Count];
            System.Threading.CancellationToken ct = Cancellation;
            int patchHullsDone = 0;
            gParallel.ForRange(patches.Count, (k) => {
                bool prevSerial = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = true;
                try {
                    if (ct.IsCancellationRequested) {
                        patchResults[k] = new PatchHullWorkResult {
                            Status = MinkowskiStatus.Cancelled,
                            Error = "cancelled during patch hull construction"
                        };
                        return;
                    }

                    ExactInt3[] loopPts = patches[k].LoopPoints;
                    var sums = new ExactInt3[loopPts.Length * toolVertCount];
                    int idx = 0;
                    for (int i = 0; i < loopPts.Length; ++i) {
                        ExactInt3 a = loopPts[i];
                        for (int j = 0; j < toolVertCount; ++j)
                            sums[idx++] = a + toolVerts[j];
                    }

                    ConvexHull3.ExactGridHull h;
                    try {
                        h = ConvexHull3.ComputeExactGrid(sums, mergeCoplanarFaces: true, cancellation: ct);
                    } catch (OperationCanceledException) {
                        patchResults[k] = new PatchHullWorkResult {
                            Status = MinkowskiStatus.Cancelled,
                            Error = "cancelled during patch hull construction"
                        };
                        return;
                    }
                    if (h.Status == ConvexHull3.HullStatus.Cancelled) {
                        patchResults[k] = new PatchHullWorkResult {
                            OrientCalls = h.Orient3dCalls,
                            BigIntCalls = h.BigIntCalls,
                            Status = MinkowskiStatus.Cancelled,
                            Error = "cancelled during patch hull construction"
                        };
                        return;
                    }
                    if (h.Status != ConvexHull3.HullStatus.Success) {
                        patchResults[k] = new PatchHullWorkResult {
                            OrientCalls = h.Orient3dCalls,
                            BigIntCalls = h.BigIntCalls,
                            Status = MinkowskiStatus.InvalidInput,
                            Error = "patch hull " + k + " is degenerate (zero volume)"
                        };
                        return;
                    }

                    bool localExact = true;
                    double localMaxErr = 0.0;
                    DMesh3 hm = BuildHullMesh(h, totalShift, scaleExp, out ExactInt3 center2, ref localExact, ref localMaxErr, out string hmError);
                    if (hm == null) {
                        patchResults[k] = new PatchHullWorkResult {
                            OrientCalls = h.Orient3dCalls,
                            BigIntCalls = h.BigIntCalls,
                            Status = MinkowskiStatus.InvalidInput,
                            Error = hmError
                        };
                        return;
                    }

                    patchResults[k] = new PatchHullWorkResult {
                        Mesh = hm,
                        Center2 = center2,
                        ExactInputs = localExact,
                        MaxErr = localMaxErr,
                        OrientCalls = h.Orient3dCalls,
                        BigIntCalls = h.BigIntCalls,
                        HullTris = hm.TriangleCount,
                        Status = MinkowskiStatus.Success
                    };
                    if (rep != null)
                        rep.ReportParallelStep("patch_hulls", ref patchHullsDone, patches.Count);
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                }
            });

            var patchHulls = new List<PatchHullEntry>(patches.Count);
            long totalHullTris = 0;
            for (int k = 0; k < patchResults.Length; ++k) {
                PatchHullWorkResult r = patchResults[k];
                ExactOrient3dCalls += r.OrientCalls;
                BigIntOrient3dCalls += r.BigIntCalls;
                if (r.Status != MinkowskiStatus.Success)
                    return fail(r.Status, r.Error);
                if (!r.ExactInputs)
                    exactInputs = false;
                if (r.MaxErr > maxInputErr)
                    maxInputErr = r.MaxErr;
                totalHullTris += r.HullTris;
                patchHulls.Add(new PatchHullEntry {
                    Mesh = r.Mesh,
                    Center2 = r.Center2,
                    CanonicalIndex = k
                });
            }

            if (rep != null) {
                rep.CompleteStage("patch_hulls", patches.Count);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled after patch hull construction");
            }

            ExactInputsToUnion = exactInputs;
            MaxInputSumRoundingError = maxInputErr;
            Counts["patch_hull_triangles"] = totalHullTris;

            PhaseMilliseconds["patch_hulls"] = sw.ElapsedMilliseconds;
            sw.Restart();

            bool useTree = UnionMode == UnionModes.HierarchicalTree
                || (UnionMode == UnionModes.Auto && patchHulls.Count > SingleArrangementPatchLimit);

            int unionCalls = 0;
            int treeLevels = 0;
            long cumulativePieces = 0;
            long cumulativeEdits = 0;
            long cumulativeRemovedComps = 0;
            long cumulativeRemovedTris = 0;
            long certifiedInputsPassed = 0;
            long certifiedSelfJoinSkipped = 0;
            double maxDrift = 0.0;
            lostInTree = LostInTreeForTests;
            RepairsForTests = null;
            CuresForTests = 0;
            bool hullsUnionCertified = false;

            int unionTotalSteps = 1;
            unionProgressDone = 0;
            unionProgressTotal = 1;
            if (rep != null) {
                if (useTree && patchHulls.Count > 1) {
                    int gs = TreeGroupSize < 2 ? 2 : TreeGroupSize;
                    int leafBatches = (patchHulls.Count + gs - 1) / gs;
                    unionTotalSteps = leafBatches;
                    int lvl = leafBatches;
                    while (lvl > 1) {
                        lvl = (lvl + 1) / 2;
                        unionTotalSteps += lvl;
                    }
                    unionTotalSteps += 1; // root union G0 U hullsUnion
                }
                unionProgressTotal = unionTotalSteps;
                rep.BeginStage("union", unionTotalSteps);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled before exact union");
            }

            DMesh3 hullsUnion;
            if (!useTree || patchHulls.Count == 1) {
                hullsUnion = ConcatenateMeshes(patchHulls);
                if (hullsUnion == null)
                    return fail(MinkowskiStatus.InvalidInput, "failed to assemble patch hull meshes");
                treeLevels = 0;
            } else {
                hullsUnion = ExecuteHierarchicalTreeUnion(
                    patchHulls,
                    ref unionCalls,
                    ref treeLevels,
                    ref cumulativePieces,
                    ref cumulativeEdits,
                    ref cumulativeRemovedComps,
                    ref cumulativeRemovedTris,
                    ref certifiedInputsPassed,
                    ref certifiedSelfJoinSkipped,
                    ref maxDrift,
                    out hullsUnionCertified,
                    out MinkowskiStatus treeStatus,
                    out string treeError);
                if (treeStatus != MinkowskiStatus.Success) {
                    Counts["arrangement_pieces"] = cumulativePieces;
                    Counts["union_calls"] = unionCalls;
                    Counts["certified_inputs_passed"] = certifiedInputsPassed;
                    Counts["certified_self_join_skipped"] = certifiedSelfJoinSkipped;
                    return fail(treeStatus, treeError);
                }
            }

            if (Cancellation.IsCancellationRequested)
                return fail(MinkowskiStatus.Cancelled, "cancelled before final exact union");

            long rootPieceCap = 0;
            if (MaxArrangementPieces > 0) {
                rootPieceCap = MaxArrangementPieces - cumulativePieces;
                if (rootPieceCap <= 0) {
                    Counts["arrangement_pieces"] = cumulativePieces;
                    Counts["union_calls"] = unionCalls;
                    Counts["certified_inputs_passed"] = certifiedInputsPassed;
                    Counts["certified_self_join_skipped"] = certifiedSelfJoinSkipped;
                    return fail(MinkowskiStatus.BudgetExceeded,
                        "cumulative arrangement pieces " + cumulativePieces + " reached MaxArrangementPieces " + MaxArrangementPieces);
                }
            }

            // Final exact union: G0 ∪ hullsUnion, capturing pre-rounding topology & exact vertices.
            if (hullsUnionCertified)
                certifiedInputsPassed++;
            ExactMeshBoolean rootOp = RunBooleanUnion(
                g0, hullsUnion, captureExact: true, forceSafeRounding: false, maxPieces: rootPieceCap,
                certifiedLeft: false, certifiedRight: hullsUnionCertified);
            unionCalls++;
            if (rootOp.Counts != null) {
                if (rootOp.Counts.TryGetValue("pieces", out long rootPieces))
                    cumulativePieces += rootPieces;
                if (rootOp.Counts.TryGetValue("self_join_skipped", out long rootSkipped))
                    certifiedSelfJoinSkipped += rootSkipped;
            }
            if (rootOp.Status != ExactMeshBoolean.BooleanStatus.Success) {
                Counts["arrangement_pieces"] = cumulativePieces;
                Counts["union_calls"] = unionCalls;
                Counts["certified_inputs_passed"] = certifiedInputsPassed;
                Counts["certified_self_join_skipped"] = certifiedSelfJoinSkipped;
                return fail(MapBooleanStatus(rootOp.Status), "root union failed: " + rootOp.Error);
            }

            if (rep != null) {
                rep.CompleteStage("union", unionTotalSteps);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled after exact union");
            }

            if (rootOp.Result == null || rootOp.Result.TriangleCount == 0)
                return fail(MinkowskiStatus.InvalidInput, "union produced an empty mesh");

            // Accumulate rounding diagnostics.
            if (rootOp.Rounding != null) {
                long edits = rootOp.Rounding.Collapses + rootOp.Rounding.Flips + rootOp.Rounding.Moves
                    + rootOp.Rounding.Zips + rootOp.Rounding.VertexRemovals;
                cumulativeEdits += edits;
                cumulativeRemovedComps += rootOp.Rounding.RemovedComponents;
                cumulativeRemovedTris += rootOp.Rounding.RemovedTriangles;
                if (rootOp.Rounding.MaxDrift > maxDrift)
                    maxDrift = rootOp.Rounding.MaxDrift;
            }

            PhaseMilliseconds["union"] = sw.ElapsedMilliseconds;
            sw.Restart();

            if (rep != null) {
                rep.BeginStage("finalize", 1);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during finalize");
            }

            // Pre-rounding exact rational volume from CertificateAssembled + ResultExactVertices.
            if (rootOp.CertificateAssembled == null || rootOp.ResultExactVertices == null)
                return fail(MinkowskiStatus.InvalidInput, "root union did not retain pre-rounding exact certificate");
            if (rootOp.CertificateAssembled.MaxVertexID > rootOp.ResultExactVertices.Length)
                return fail(MinkowskiStatus.InvalidInput, "pre-rounding certificate vertex ID exceeds exact vertex table");

            HasSingleExactVolume = ExactInputsToUnion && unionCalls == 1;
            SetExactVolume(rootOp.CertificateAssembled, rootOp.ResultExactVertices);
            PreRoundingTopology = rootOp.CertificateAssembled;
            ResultExactVertices = rootOp.ResultExactVertices;

            DMesh3 finalMesh = rootOp.Result;
            bool clean = !lostInTree && (!rootOp.SafeRounding || rootOp.RoundingClean) && IsRoundedMeshClean(finalMesh);
            if (!clean && !lostInTree && rootOp.Rounding != null && within_reach(finalMesh, rootOp.Rounding) && !Cancellation.IsCancellationRequested) {
                MeshRoundingRepair repair = repair_contacts(finalMesh, rootOp.Rounding);
                Counts["contacts_separated"] = repair != null ? 1 : 0;
                if (repair == null && LeftoverCure) {
                    // the costly cure (seconds, if it fails) starts from the exact result, so the last union runs once more: only for the sums that nothing else cures
                    ++CuresForTests;
                    ExactMeshBoolean cured = RunBooleanUnion(
                        g0, hullsUnion, captureExact: false, forceSafeRounding: false, maxPieces: rootPieceCap,
                        certifiedLeft: false, certifiedRight: hullsUnionCertified, leftoverCure: true);
                    if (cured.Status == ExactMeshBoolean.BooleanStatus.Cancelled)
                        return fail(MinkowskiStatus.Cancelled, cured.Error);
                    if (cured.Status == ExactMeshBoolean.BooleanStatus.Success && cured.RoundingClean) {
                        if (IsRoundedMeshClean(cured.Result))
                            clean = true;
                        else
                            repair = repair_contacts(cured.Result, cured.Rounding);
                    }
                    if (clean || repair != null) {
                        finalMesh = cured.Result;
                        rootOp = cured;
                        maxDrift = Math.Max(maxDrift, cured.Rounding.MaxDrift);
                    }
                    Counts["leftover_cure"] = clean || repair != null ? 1 : 0;
                }
                if (repair != null) {
                    clean = true;
                    finalMesh = repair.Mesh;
                    cumulativeEdits += repair.Collapses + repair.Flips + repair.Moves + repair.Zips + repair.VertexRemovals;
                    cumulativeRemovedComps += repair.RemovedComponents;
                    cumulativeRemovedTris += repair.RemovedTriangles;
                    maxDrift = Math.Max(maxDrift, rootOp.Rounding.MaxDrift + repair.MaxDrift);
                    RepairsForTests = new[] { rootOp.Rounding, repair };
                }
            }
            RoundingClean = clean;
            MaxRoundingDrift = maxDrift;
            if (!clean && StrictRounding)
                return fail(MinkowskiStatus.RoundingNotClean,
                    "rounding result not clean within MaxDisplacement " + RoundingMaxDisplacement);
            Result = finalMesh;
            SetRoundedVolume(ComputeExactMeshVolume(finalMesh));

            Counts["union_calls"] = unionCalls;
            Counts["arrangement_pieces"] = cumulativePieces;
            Counts["tree_levels"] = treeLevels;
            Counts["union_mode_tree"] = (useTree && patchHulls.Count > 1) ? 1 : 0;
            Counts["certified_inputs_passed"] = certifiedInputsPassed;
            Counts["certified_self_join_skipped"] = certifiedSelfJoinSkipped;
            Counts["rounding_edits"] = cumulativeEdits;
            Counts["rounding_removed_components"] = cumulativeRemovedComps;
            Counts["rounding_removed_triangles"] = cumulativeRemovedTris;
            Counts["result_vertices"] = finalMesh.VertexCount;
            Counts["result_triangles"] = finalMesh.TriangleCount;

            PhaseMilliseconds["finalize"] = sw.ElapsedMilliseconds;
            if (rep != null) {
                rep.CompleteStage("finalize", 1);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during finalize");
            }
            Status = MinkowskiStatus.Success;
            return true;
        }

        int unionProgressDone;
        int unionProgressTotal;

        // a union in between removed a part that its coordinates resolve (MeshRoundingRepair.RemovedResolvable): the sum can lack it, however clean the end is
        bool lostInTree;
        internal bool LostInTreeForTests;
        // the repair of the last union and the second one, if that one made the sum clean
        internal MeshRoundingRepair[] RepairsForTests;
        internal int CuresForTests;        // (with those of the second try)

        // at most one costly cure per sum: the second try with single patches does without
        internal bool LeftoverCure = true;
        internal long LeftoverCureMaxPairTests = 12500000;

        // false if the bound is below the spacing of the doubles: no point can move
        static bool within_reach(DMesh3 mesh, MeshRoundingRepair first)
        {
            AxisAlignedBox3d box = mesh.CachedBounds;
            double most = Math.Max(box.Min.Abs.Max, box.Max.Abs.Max);
            return most + first.MaxLength > most;
        }

        // The union keeps places where the surface touches itself in a point (its two sides have a corner each at one position) and calls them clean; the sum does
        // not. A second repair moves the corners apart, within what the first one left of the bound. null: the mesh is still not clean
        MeshRoundingRepair repair_contacts(DMesh3 mesh, MeshRoundingRepair first)
        {
            double left = first.MaxLength > 0 ? 1 - first.MaxDrift / first.MaxLength : 1;
            // (a part that the first one lost is not in the mesh any more: the second one cannot see it)
            if (!(left > 0) || first.RemovedResolvable > 0)
                return null;
            var repair = new MeshRoundingRepair(new DMesh3(mesh)) {
                MaxDisplacement = left * RoundingMaxDisplacement, UlpFactor = first.UlpFactor, AbsoluteTolerance = first.AbsoluteTolerance, ConflictSearch = true
            };
            repair.Apply();
            return repair.IsClean && IsRoundedMeshClean(repair.Mesh) ? repair : null;
        }

        DMesh3 ExecuteHierarchicalTreeUnion(
            List<PatchHullEntry> entries,
            ref int unionCalls,
            ref int treeLevels,
            ref long cumulativePieces,
            ref long cumulativeEdits,
            ref long cumulativeRemovedComps,
            ref long cumulativeRemovedTris,
            ref long certifiedInputsPassed,
            ref long certifiedSelfJoinSkipped,
            ref double maxDrift,
            out bool rootCertifiedClean,
            out MinkowskiStatus status,
            out string error)
        {
            status = MinkowskiStatus.Success;
            error = null;
            rootCertifiedClean = false;

            // Sort patch hulls by exact integer 3D Morton code (10 bits per axis -> 30-bit Z-order curve, 2^k bit-identical).
            int[] order = SortByExactMorton(entries);
            int groupSize = TreeGroupSize < 2 ? 2 : TreeGroupSize;

            int numLeafBatches = (order.Length + groupSize - 1) / groupSize;
            long leafLevelRemaining = 0;
            if (MaxArrangementPieces > 0) {
                leafLevelRemaining = MaxArrangementPieces - cumulativePieces;
                if (leafLevelRemaining <= 0) {
                    status = MinkowskiStatus.BudgetExceeded;
                    error = "cumulative arrangement pieces " + cumulativePieces + " reached MaxArrangementPieces " + MaxArrangementPieces;
                    return null;
                }
            }

            var leafResults = new TreeUnionWorkResult[numLeafBatches];
            System.Threading.CancellationToken ct = Cancellation;
            StageProgressReporter rep = activeProgress;
            int unionTotalSteps = unionProgressTotal;
            gParallel.ForRange(numLeafBatches, (bi) => {
                bool prevSerial = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = true;
                try {
                    int start = bi * groupSize;
                    int end = Math.Min(start + groupSize, order.Length);
                    int count = end - start;
                    if (count == 1) {
                        // Raw rounded patch hulls are not certified clean unless produced by an exact union with RoundingClean.
                        leafResults[bi] = new TreeUnionWorkResult {
                            RanUnion = false,
                            Mesh = entries[order[start]].Mesh,
                            CertifiedClean = false,
                            Status = MinkowskiStatus.Success
                        };
                        if (rep != null)
                            rep.ReportParallelStep("union", ref unionProgressDone, unionTotalSteps);
                        return;
                    }
                    if (ct.IsCancellationRequested) {
                        leafResults[bi] = new TreeUnionWorkResult {
                            RanUnion = false,
                            Status = MinkowskiStatus.Cancelled,
                            Error = "cancelled during hierarchical union leaf batching"
                        };
                        return;
                    }
                    int mid = start + count / 2;
                    DMesh3 left = ConcatenateRange(entries, order, start, mid);
                    DMesh3 right = ConcatenateRange(entries, order, mid, end);
                    if (left == null || right == null) {
                        leafResults[bi] = new TreeUnionWorkResult {
                            RanUnion = false,
                            Status = MinkowskiStatus.InvalidInput,
                            Error = "failed to assemble tree batch meshes"
                        };
                        return;
                    }
                    ExactMeshBoolean op = RunBooleanUnion(left, right, captureExact: false, forceSafeRounding: true, maxPieces: leafLevelRemaining,
                        certifiedLeft: false, certifiedRight: false);
                    leafResults[bi] = CaptureTreeUnionResult(op, "tree leaf batch union failed: ");
                    if (rep != null && leafResults[bi].Status == MinkowskiStatus.Success)
                        rep.ReportParallelStep("union", ref unionProgressDone, unionTotalSteps);
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                }
            });

            var currentLevel = new List<DMesh3>(numLeafBatches);
            var currentClean = new List<bool>(numLeafBatches);
            if (!ReduceTreeLevel(
                leafResults,
                "tree leaf batch union failed: ",
                currentLevel,
                currentClean,
                ref unionCalls,
                ref cumulativePieces,
                ref cumulativeEdits,
                ref cumulativeRemovedComps,
                ref cumulativeRemovedTris,
                ref certifiedInputsPassed,
                ref certifiedSelfJoinSkipped,
                ref maxDrift,
                out status,
                out error)) {
                return null;
            }
            treeLevels = 1;

            while (currentLevel.Count > 1) {
                int numPairs = (currentLevel.Count + 1) / 2;
                long intLevelRemaining = 0;
                if (MaxArrangementPieces > 0) {
                    intLevelRemaining = MaxArrangementPieces - cumulativePieces;
                    if (intLevelRemaining <= 0) {
                        status = MinkowskiStatus.BudgetExceeded;
                        error = "cumulative arrangement pieces " + cumulativePieces + " reached MaxArrangementPieces " + MaxArrangementPieces;
                        return null;
                    }
                }

                List<DMesh3> prevLevel = currentLevel;
                List<bool> prevClean = currentClean;
                var pairResults = new TreeUnionWorkResult[numPairs];
                gParallel.ForRange(numPairs, (pi) => {
                    bool prevSerial = gParallel.SerialOnThisThread;
                    gParallel.SerialOnThisThread = true;
                    try {
                        int i = pi * 2;
                        if (i + 1 == prevLevel.Count) {
                            pairResults[pi] = new TreeUnionWorkResult {
                                RanUnion = false,
                                Mesh = prevLevel[i],
                                CertifiedClean = prevClean[i],
                                Status = MinkowskiStatus.Success
                            };
                            if (rep != null)
                                rep.ReportParallelStep("union", ref unionProgressDone, unionTotalSteps);
                            return;
                        }
                        if (ct.IsCancellationRequested) {
                            pairResults[pi] = new TreeUnionWorkResult {
                                RanUnion = false,
                                Status = MinkowskiStatus.Cancelled,
                                Error = "cancelled during hierarchical union reduction"
                            };
                            return;
                        }
                        ExactMeshBoolean op = RunBooleanUnion(
                            prevLevel[i], prevLevel[i + 1], captureExact: false, forceSafeRounding: true, maxPieces: intLevelRemaining,
                            certifiedLeft: prevClean[i], certifiedRight: prevClean[i + 1]);
                        TreeUnionWorkResult tr = CaptureTreeUnionResult(op, "tree internal union failed: ");
                        tr.CertifiedInputsUsed = (prevClean[i] ? 1 : 0) + (prevClean[i + 1] ? 1 : 0);
                        pairResults[pi] = tr;
                        if (rep != null && tr.Status == MinkowskiStatus.Success)
                            rep.ReportParallelStep("union", ref unionProgressDone, unionTotalSteps);
                    } finally {
                        gParallel.SerialOnThisThread = prevSerial;
                    }
                });

                var nextLevel = new List<DMesh3>(numPairs);
                var nextClean = new List<bool>(numPairs);
                if (!ReduceTreeLevel(
                    pairResults,
                    "tree internal union failed: ",
                    nextLevel,
                    nextClean,
                    ref unionCalls,
                    ref cumulativePieces,
                    ref cumulativeEdits,
                    ref cumulativeRemovedComps,
                    ref cumulativeRemovedTris,
                    ref certifiedInputsPassed,
                    ref certifiedSelfJoinSkipped,
                    ref maxDrift,
                    out status,
                    out error)) {
                    return null;
                }
                currentLevel = nextLevel;
                currentClean = nextClean;
                treeLevels++;
            }

            rootCertifiedClean = currentClean[0];
            return currentLevel[0];
        }

        static TreeUnionWorkResult CaptureTreeUnionResult(ExactMeshBoolean op, string errorPrefix)
        {
            long pcs = 0;
            long selfJoinSkipped = 0;
            if (op.Counts != null) {
                op.Counts.TryGetValue("pieces", out pcs);
                op.Counts.TryGetValue("self_join_skipped", out selfJoinSkipped);
            }

            long edits = 0, removedComps = 0, removedTris = 0;
            double drift = 0.0;
            if (op.Rounding != null) {
                edits = op.Rounding.Collapses + op.Rounding.Flips + op.Rounding.Moves
                    + op.Rounding.Zips + op.Rounding.VertexRemovals;
                removedComps = op.Rounding.RemovedComponents;
                removedTris = op.Rounding.RemovedTriangles;
                drift = op.Rounding.MaxDrift;
            }

            bool ok = op.Status == ExactMeshBoolean.BooleanStatus.Success && op.Result != null;
            return new TreeUnionWorkResult {
                RanUnion = true,
                Mesh = ok ? op.Result : null,
                // op.RoundingClean guarantees no self-intersections, degenerates, or false contacts (sound for SkipSelfPairs),
                // but does not exclude closed inside-out slivers (unlike root IsRoundedMeshClean) or guarantee closedness.
                CertifiedClean = ok && op.RoundingClean,
                SelfJoinSkipped = selfJoinSkipped,
                Pieces = pcs,
                Status = ok ? MinkowskiStatus.Success : MapBooleanStatus(op.Status),
                Error = ok ? null : (errorPrefix + op.Error),
                Edits = edits,
                RemovedComps = removedComps,
                RemovedTris = removedTris,
                LostPart = op.Rounding != null && op.Rounding.RemovedResolvable > 0,
                MaxDrift = drift
            };
        }

        bool ReduceTreeLevel(
            TreeUnionWorkResult[] results,
            string errorPrefix,
            List<DMesh3> nextLevel,
            List<bool> nextClean,
            ref int unionCalls,
            ref long cumulativePieces,
            ref long cumulativeEdits,
            ref long cumulativeRemovedComps,
            ref long cumulativeRemovedTris,
            ref long certifiedInputsPassed,
            ref long certifiedSelfJoinSkipped,
            ref double maxDrift,
            out MinkowskiStatus status,
            out string error)
        {
            status = MinkowskiStatus.Success;
            error = null;

            for (int i = 0; i < results.Length; ++i) {
                TreeUnionWorkResult r = results[i];
                if (!r.RanUnion) {
                    if (r.Status != MinkowskiStatus.Success) {
                        status = r.Status;
                        error = r.Error;
                        return false;
                    }
                    nextLevel.Add(r.Mesh);
                    nextClean.Add(r.CertifiedClean);
                    continue;
                }

                long remaining = 0;
                if (MaxArrangementPieces > 0) {
                    remaining = MaxArrangementPieces - cumulativePieces;
                    if (remaining <= 0) {
                        status = MinkowskiStatus.BudgetExceeded;
                        error = "cumulative arrangement pieces " + cumulativePieces + " reached MaxArrangementPieces " + MaxArrangementPieces;
                        return false;
                    }
                }

                unionCalls++;
                certifiedInputsPassed += r.CertifiedInputsUsed;
                certifiedSelfJoinSkipped += r.SelfJoinSkipped;
                if (MaxArrangementPieces > 0 && r.Pieces > remaining) {
                    status = MinkowskiStatus.BudgetExceeded;
                    error = errorPrefix + "the arrangement would have " + r.Pieces + " pieces, more than MaxPieces = " + remaining;
                    return false;
                }

                if (r.Status != MinkowskiStatus.Success) {
                    cumulativePieces += r.Pieces;
                    status = r.Status;
                    error = r.Error;
                    return false;
                }

                cumulativePieces += r.Pieces;
                cumulativeEdits += r.Edits;
                cumulativeRemovedComps += r.RemovedComps;
                cumulativeRemovedTris += r.RemovedTris;
                lostInTree |= r.LostPart;
                if (r.MaxDrift > maxDrift)
                    maxDrift = r.MaxDrift;
                nextLevel.Add(r.Mesh);
                nextClean.Add(r.CertifiedClean);
            }

            return true;
        }

        ExactMeshBoolean RunBooleanUnion(
            DMesh3 left,
            DMesh3 right,
            bool captureExact,
            bool forceSafeRounding,
            long maxPieces,
            bool certifiedLeft,
            bool certifiedRight,
            bool leftoverCure = false)
        {
            var op = new ExactMeshBoolean(left, right, ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                AllowOpenMeshes = false,
                Orientation = ExactMeshBoolean.OrientationModes.Refuse,
                SafeRounding = forceSafeRounding || SafeRounding,
                // (StrictRounding speaks of the sum: what a union in between leaves, the next one can cure, and the end is checked)
                StrictRounding = false, RoundingUlpFactor = StrictRounding ? 0 : 256,
                RoundingMaxDisplacement = RoundingMaxDisplacement,
                // (an intermediate union that is not clean is continued from its exact vertices: a clean one would take another path)
                RoundingConflictSearch = false, RoundingLeftoverCure = leftoverCure, RoundingLeftoverCureMaxPairTests = LeftoverCureMaxPairTests,
                MaxPieces = maxPieces,
                EnableEarlyPieceBudgetCheck = maxPieces > 0,
                Cancellation = Cancellation,
                ComputeExactVertices = captureExact,
                RecordCertificate = captureExact
            };
            if (certifiedLeft || certifiedRight)
                op.CertifiedInputs = new bool[] { certifiedLeft, certifiedRight };
            op.Compute();
            return op;
        }

        static MinkowskiStatus MapBooleanStatus(ExactMeshBoolean.BooleanStatus bs)
        {
            switch (bs) {
                case ExactMeshBoolean.BooleanStatus.Success: return MinkowskiStatus.Success;
                case ExactMeshBoolean.BooleanStatus.OpenInput: return MinkowskiStatus.OpenInput;
                case ExactMeshBoolean.BooleanStatus.InconsistentOrientation:
                case ExactMeshBoolean.BooleanStatus.SelfIntersectingInconsistent:
                    return MinkowskiStatus.InconsistentOrientation;
                case ExactMeshBoolean.BooleanStatus.RoundingNotClean: return MinkowskiStatus.RoundingNotClean;
                case ExactMeshBoolean.BooleanStatus.BudgetExceeded: return MinkowskiStatus.BudgetExceeded;
                case ExactMeshBoolean.BooleanStatus.Cancelled: return MinkowskiStatus.Cancelled;
                default: return MinkowskiStatus.InvalidInput;
            }
        }

        // Exact integer 3D Morton code (10 bits per axis) over patch hull box centers.
        // Scale-invariant under 2^k because all coordinates and extents live on the common integer grid.
        static int[] SortByExactMorton(List<PatchHullEntry> entries)
        {
            int n = entries.Count;
            ExactInt3 minC = entries[0].Center2;
            ExactInt3 maxC = entries[0].Center2;
            BigInteger minX = minC.X, minY = minC.Y, minZ = minC.Z;
            BigInteger maxX = maxC.X, maxY = maxC.Y, maxZ = maxC.Z;
            for (int i = 1; i < n; ++i) {
                ExactInt3 c = entries[i].Center2;
                if (c.X < minX) minX = c.X;
                if (c.X > maxX) maxX = c.X;
                if (c.Y < minY) minY = c.Y;
                if (c.Y > maxY) maxY = c.Y;
                if (c.Z < minZ) minZ = c.Z;
                if (c.Z > maxZ) maxZ = c.Z;
            }
            BigInteger span = maxX - minX;
            BigInteger spanY = maxY - minY;
            BigInteger spanZ = maxZ - minZ;
            if (spanY > span) span = spanY;
            if (spanZ > span) span = spanZ;

            var codes = new uint[n];
            if (!span.IsZero) {
                BigInteger scale = new BigInteger(1023);
                for (int i = 0; i < n; ++i) {
                    ExactInt3 c = entries[i].Center2;
                    uint qx = (uint)(((c.X - minX) * scale) / span);
                    uint qy = (uint)(((c.Y - minY) * scale) / span);
                    uint qz = (uint)(((c.Z - minZ) * scale) / span);
                    codes[i] = InterleaveBits10(qx) | (InterleaveBits10(qy) << 1) | (InterleaveBits10(qz) << 2);
                }
            }

            var order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            Array.Sort(order, (a, b) => {
                int c = codes[a].CompareTo(codes[b]);
                if (c != 0) return c;
                return entries[a].CanonicalIndex.CompareTo(entries[b].CanonicalIndex);
            });
            return order;
        }

        static uint InterleaveBits10(uint v)
        {
            v &= 0x3FFu;
            v = (v | (v << 16)) & 0x030000FFu;
            v = (v | (v << 8)) & 0x0300F00Fu;
            v = (v | (v << 4)) & 0x030C30C3u;
            v = (v | (v << 2)) & 0x09249249u;
            return v;
        }

        static DMesh3 BuildShiftedMesh(
            GridMesh gm, ExactInt3 shift, int scaleExp, ref bool exactInputs, ref double maxErr, out string error)
        {
            error = null;
            var mesh = DMesh3.WithoutNormals();
            int nv = gm.UniqueLocalVertices.Length;
            for (int u = 0; u < nv; ++u) {
                ExactInt3 w = gm.UniqueLocalVertices[u] + shift;
                double dx = ExactPoint3.ToDouble(w.X, BigInteger.One, scaleExp);
                double dy = ExactPoint3.ToDouble(w.Y, BigInteger.One, scaleExp);
                double dz = ExactPoint3.ToDouble(w.Z, BigInteger.One, scaleExp);
                if (!IsFinite(dx) || !IsFinite(dy) || !IsFinite(dz)) {
                    error = "Minkowski sum vertex overflows finite double range";
                    return null;
                }
                UpdateInputRoundingError(w, dx, dy, dz, scaleExp, ref exactInputs, ref maxErr);
                mesh.AppendVertex(new Vector3d(dx, dy, dz));
            }
            for (int i = 0; i < gm.Triangles.Length; ++i) {
                Index3i f = gm.Triangles[i];
                int tid = mesh.AppendTriangle(f.a, f.b, f.c);
                if (tid == DMesh3.NonManifoldID) {
                    error = "general operand contains a non-manifold edge";
                    return null;
                }
                if (tid < 0) {
                    error = "general operand failed mesh assembly (invalid or duplicate triangle)";
                    return null;
                }
            }
            return mesh;
        }

        static DMesh3 BuildHullMesh(
            ConvexHull3.ExactGridHull h, ExactInt3 totalShift, int scaleExp, out ExactInt3 center2, ref bool exactInputs, ref double maxErr, out string error)
        {
            center2 = ExactInt3.Zero;
            error = null;
            var mesh = DMesh3.WithoutNormals();
            ExactInt3[] lv = h.LocalVertices;
            BigInteger minX = lv[0].X, minY = lv[0].Y, minZ = lv[0].Z;
            BigInteger maxX = minX, maxY = minY, maxZ = minZ;
            for (int i = 0; i < lv.Length; ++i) {
                ExactInt3 p = lv[i];
                if (p.X < minX) minX = p.X;
                if (p.X > maxX) maxX = p.X;
                if (p.Y < minY) minY = p.Y;
                if (p.Y > maxY) maxY = p.Y;
                if (p.Z < minZ) minZ = p.Z;
                if (p.Z > maxZ) maxZ = p.Z;
                ExactInt3 w = p + totalShift;
                double dx = ExactPoint3.ToDouble(w.X, BigInteger.One, scaleExp);
                double dy = ExactPoint3.ToDouble(w.Y, BigInteger.One, scaleExp);
                double dz = ExactPoint3.ToDouble(w.Z, BigInteger.One, scaleExp);
                if (!IsFinite(dx) || !IsFinite(dy) || !IsFinite(dz)) {
                    error = "Minkowski sum vertex overflows finite double range";
                    return null;
                }
                UpdateInputRoundingError(w, dx, dy, dz, scaleExp, ref exactInputs, ref maxErr);
                mesh.AppendVertex(new Vector3d(dx, dy, dz));
            }
            for (int i = 0; i < h.Triangles.Length; ++i) {
                Index3i f = h.Triangles[i];
                int tid = mesh.AppendTriangle(f.a, f.b, f.c);
                if (tid < 0) {
                    error = "patch hull contains a non-manifold or invalid triangle";
                    return null;
                }
            }
            center2 = new ExactInt3(minX + maxX, minY + maxY, minZ + maxZ);
            return mesh;
        }

        static DMesh3 ConcatenateMeshes(List<PatchHullEntry> entries)
        {
            var combined = DMesh3.WithoutNormals();
            for (int i = 0; i < entries.Count; ++i) {
                if (!AppendDisconnected(combined, entries[i].Mesh))
                    return null;
            }
            return combined;
        }

        static DMesh3 ConcatenateRange(List<PatchHullEntry> entries, int[] order, int start, int end)
        {
            var combined = DMesh3.WithoutNormals();
            for (int i = start; i < end; ++i) {
                if (!AppendDisconnected(combined, entries[order[i]].Mesh))
                    return null;
            }
            return combined;
        }

        // Appends source with fresh vertex IDs so overlapping closed hulls remain valid 2-manifold components.
        static bool AppendDisconnected(DMesh3 target, DMesh3 src)
        {
            var map = new int[src.MaxVertexID];
            for (int i = 0; i < map.Length; ++i) map[i] = -1;
            foreach (int vid in src.VertexIndices())
                map[vid] = target.AppendVertex(src.GetVertex(vid));
            foreach (int tid in src.TriangleIndices()) {
                Index3i f = src.GetTriangle(tid);
                if (target.AppendTriangle(map[f.a], map[f.b], map[f.c]) < 0)
                    return false;
            }
            return true;
        }

        // Exact coplanar convex patch partitioning of ∂G.
        // Triangles sharing an exact outward ExactPlaneKey are sorted canonically and greedily merged
        // across single shared directed boundary edges whenever exact 2D convexity is preserved.
        static List<CoplanarPatch> PartitionCoplanarConvexPatches(OperandData op)
        {
            ExactInt3[] verts = op.LocalVertices;
            var planeGroups = new Dictionary<ExactPlaneKey, List<Index3i>>();

            for (int i = 0; i < op.Triangles.Length; ++i) {
                Index3i f = RotateTriMin(op.Triangles[i]);
                ExactInt3 a = verts[f.a];
                ExactInt3 b = verts[f.b];
                ExactInt3 c = verts[f.c];
                ExactInt3 n = ExactInt3.Cross(b - a, c - a);
                if (n.IsZero) continue;
                ExactPlaneKey key = ExactPlaneKey.Create(n.X, n.Y, n.Z, ExactInt3.Dot(n, a));
                if (!planeGroups.TryGetValue(key, out List<Index3i> list)) {
                    list = new List<Index3i>();
                    planeGroups[key] = list;
                }
                list.Add(f);
            }

            // Order plane groups canonically by exact plane coefficients so patch order is input-order independent.
            var keys = new List<ExactPlaneKey>(planeGroups.Keys);
            keys.Sort((p, q) => {
                int c = p.NX.CompareTo(q.NX); if (c != 0) return c;
                c = p.NY.CompareTo(q.NY); if (c != 0) return c;
                c = p.NZ.CompareTo(q.NZ); if (c != 0) return c;
                return p.D.CompareTo(q.D);
            });

            var result = new List<CoplanarPatch>();
            for (int gi = 0; gi < keys.Count; ++gi) {
                ExactPlaneKey key = keys[gi];
                List<Index3i> gtris = planeGroups[key];
                gtris.Sort((x, y) => {
                    int c = x.a.CompareTo(y.a); if (c != 0) return c;
                    c = x.b.CompareTo(y.b); if (c != 0) return c;
                    return x.c.CompareTo(y.c);
                });

                // Map each directed edge u -> v in this plane group to incident triangle index.
                var triByEdge = new Dictionary<long, List<int>>(EdgeKeyComparer.Instance);
                for (int ti = 0; ti < gtris.Count; ++ti) {
                    Index3i f = gtris[ti];
                    AddDirectedTriRef(triByEdge, f.a, f.b, ti);
                    AddDirectedTriRef(triByEdge, f.b, f.c, ti);
                    AddDirectedTriRef(triByEdge, f.c, f.a, ti);
                }

                // Projection axes (uAxis, vAxis) such that cross((b-a), (c-a)) along DomAxis has sign DomSign.
                int uAxis, vAxis;
                if (key.DomAxis == 0) { uAxis = 1; vAxis = 2; }
                else if (key.DomAxis == 1) { uAxis = 2; vAxis = 0; }
                else { uAxis = 0; vAxis = 1; }
                int orientSign = key.DomSign;

                var used = new bool[gtris.Count];
                for (int seedTi = 0; seedTi < gtris.Count; ++seedTi) {
                    if (used[seedTi]) continue;
                    used[seedTi] = true;
                    Index3i st = gtris[seedTi];
                    var loop = new List<int> { st.a, st.b, st.c };
                    var loopVerts = new HashSet<int> { st.a, st.b, st.c };
                    var patchTriangles = new List<Index3i> { st };

                    bool merged;
                    do {
                        merged = false;
                        int m = loop.Count;
                        for (int e = 0; e < m && !merged; ++e) {
                            int u = loop[e];
                            int v = loop[(e + 1) % m];
                            // Adjacent coplanar triangle shares opposite directed edge v -> u.
                            if (!triByEdge.TryGetValue(DirectedEdgeKey(v, u), out List<int> cands))
                                continue;
                            for (int ci = 0; ci < cands.Count; ++ci) {
                                int nti = cands[ci];
                                if (used[nti]) continue;
                                Index3i nt = gtris[nti];
                                int w = nt.a != u && nt.a != v ? nt.a : (nt.b != u && nt.b != v ? nt.b : nt.c);
                                // Require strictly one shared edge (w not already on boundary loop) to avoid holes/pinches.
                                if (loopVerts.Contains(w))
                                    continue;

                                ExactInt3 pu = verts[u], pv = verts[v], pw = verts[w];
                                ExactInt3 pPrev = verts[loop[(e + m - 1) % m]];
                                ExactInt3 pNext = verts[loop[(e + 2) % m]];

                                // Check convexity at both splice corners (prev -> u -> w) and (w -> v -> next) and tip (u -> w -> v).
                                if (ExactOrient2dProj(pPrev, pu, pw, uAxis, vAxis, orientSign) >= 0 &&
                                    ExactOrient2dProj(pw, pv, pNext, uAxis, vAxis, orientSign) >= 0 &&
                                    ExactOrient2dProj(pu, pw, pv, uAxis, vAxis, orientSign) >= 0) {
                                    used[nti] = true;
                                    patchTriangles.Add(nt);
                                    loop.Insert(e + 1, w);
                                    loopVerts.Add(w);
                                    merged = true;
                                    break;
                                }
                            }
                        }
                    } while (merged);

                    // Drop exact collinear vertices along the finished convex patch loop.
                    bool dropped;
                    do {
                        dropped = false;
                        if (loop.Count <= 3) break;
                        var kept = new List<int>(loop.Count);
                        int m = loop.Count;
                        for (int i = 0; i < m; ++i) {
                            ExactInt3 prev = verts[loop[(i + m - 1) % m]];
                            ExactInt3 curr = verts[loop[i]];
                            ExactInt3 next = verts[loop[(i + 1) % m]];
                            if (ExactInt3.Cross(curr - prev, next - curr).IsZero) {
                                dropped = true;
                                continue;
                            }
                            kept.Add(loop[i]);
                        }
                        if (kept.Count >= 3)
                            loop = kept;
                        else
                            dropped = false;
                    } while (dropped);

                    var pts = new ExactInt3[loop.Count];
                    for (int i = 0; i < loop.Count; ++i)
                        pts[i] = verts[loop[i]];
                    result.Add(new CoplanarPatch {
                        LoopUniqueIds = loop,
                        LoopPoints = pts,
                        Triangles = patchTriangles
                    });
                }
            }

            return result;
        }

        // Directed edge key packed in two uint32 slots without swapping u and v.
        static long DirectedEdgeKey(int u, int v)
        {
            return ((long)u << 32) | (uint)v;
        }

        static void AddDirectedTriRef(Dictionary<long, List<int>> map, int u, int v, int triIdx)
        {
            long key = DirectedEdgeKey(u, v);
            if (!map.TryGetValue(key, out List<int> list)) {
                list = new List<int>(1);
                map[key] = list;
            }
            list.Add(triIdx);
        }

        // Exact 2D orientation sign of (a, b, c) projected onto (uAxis, vAxis), multiplied by orientSign.
        // Cyclic axis choices (1,2), (2,0), (0,1) ensure positive cross corresponds directly to positive DomAxis normal.
        static int ExactOrient2dProj(ExactInt3 a, ExactInt3 b, ExactInt3 c, int uAxis, int vAxis, int orientSign)
        {
            BigInteger det = (b[uAxis] - a[uAxis]) * (c[vAxis] - a[vAxis])
                           - (b[vAxis] - a[vAxis]) * (c[uAxis] - a[uAxis]);
            return det.Sign * orientSign;
        }
    }
}
