using g3;
using gs;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;
using PrintSplit.Core;

namespace PrintSplit.Tests;

public sealed record JudgeVerdict(
    bool Passed,
    IReadOnlyList<string> Failures,
    double PinlessVolumeRelError,
    double RejoinedHausdorff,
    double MaxPinVolumeRelError,
    double MeasuredMinGap,
    double MeasuredMaxGap,
    double WorstHoleWallMm,
    double WorstPieceThinArea);

/// <summary>
/// Independent judge for PrintSplit outputs. Does NOT call any PrintSplit.Core internal planner/pinning logic:
/// verifies conservation, re-union, pinned volumes, cleanliness, plate fit, wall thickness (reusing PrintPrep.Core),
/// and actual pin-to-hole clearance directly from raw meshes.
/// </summary>
public static class IndependentSplitJudge
{
    /// <summary>
    /// What the pieces must add up to: the repaired model without the specks the tool says it left out (each must be
    /// tiny), turned into the frame it says it cut in (which must be a rotation, so no size or side can change).
    /// </summary>
    public static DMesh3 Expected(SplitResult result, double minWallMm)
    {
        CutFrame f = result.Frame;
        foreach ((Vector3d a, Vector3d b, Vector3d c) in new[] { (f.X, f.Y, f.Z), (f.Y, f.Z, f.X), (f.Z, f.X, f.Y) })
        {
            if (Math.Abs(a.LengthSquared - 1) > 1e-9 || Math.Abs(a.Dot(b)) > 1e-9 || a.Cross(b).Distance(c) > 1e-9)
                throw new InvalidOperationException("the cut frame is not a rotation");
        }

        var expected = new DMesh3(result.RepairedMesh!, bCompact: true);
        foreach (DMesh3 speck in result.LeftOutSpecks)
        {
            AxisAlignedBox3d box = speck.GetBounds();
            if (box.DiagonalLength >= 10 * minWallMm)
                throw new InvalidOperationException($"a left out part is not tiny: {box.DiagonalLength} mm across");
            var parts = new MeshConnectedComponents(expected);
            parts.FindConnectedT();
            MeshConnectedComponents.Component match = parts.Components.Single(p =>
            {
                AxisAlignedBox3d pb = AxisAlignedBox3d.Empty;
                foreach (int tid in p.Indices)
                    pb.Contain(expected.GetTriBounds(tid));
                return p.Indices.Length == speck.TriangleCount && pb.Min.Distance(box.Min) == 0 && pb.Max.Distance(box.Max) == 0;
            });
            foreach (int tid in match.Indices)
                expected.RemoveTriangle(tid);
        }

        var turned = new DMesh3(expected, bCompact: true);
        foreach (int vid in turned.VertexIndices())
            turned.SetVertex(vid, f.Apply(turned.GetVertex(vid)));
        return turned;
    }

    public static JudgeVerdict Judge(
        DMesh3 repairedModel,
        IReadOnlyList<DMesh3> pinlessWorldPieces,
        IReadOnlyList<DMesh3> pinnedWorldPieces,
        IReadOnlyList<(int PlateIndex, DMesh3 PlateMesh)> platePieces,
        IReadOnlyList<PinPlacement> expectedPins,
        Vector3d buildVolume,
        double expectedClearance,
        double minWallMm,
        bool expectPins)
    {
        var failures = new List<string>();
        double pinlessVolRelErr = double.NaN;
        double rejoinedHausdorff = double.NaN;
        double maxPinVolRelErr = 0.0;
        double measuredMinGap = double.PositiveInfinity;
        double measuredMaxGap = double.NegativeInfinity;
        double worstHoleWallMm = double.PositiveInfinity;
        double worstPieceThinArea = 0.0;

        if (pinlessWorldPieces.Count == 0 || pinnedWorldPieces.Count == 0)
        {
            failures.Add("no_pieces: output contains zero pieces");
            return new JudgeVerdict(false, failures, pinlessVolRelErr, rejoinedHausdorff, maxPinVolRelErr,
                measuredMinGap, measuredMaxGap, worstHoleWallMm, worstPieceThinArea);
        }

        if (pinlessWorldPieces.Count != pinnedWorldPieces.Count || platePieces.Count != pinnedWorldPieces.Count)
        {
            failures.Add($"piece_count_mismatch: pinless={pinlessWorldPieces.Count}, pinned={pinnedWorldPieces.Count}, plate={platePieces.Count}");
        }

        double repairedDiag = Math.Max(1e-9, repairedModel.GetBounds().DiagonalLength);
        BigRational repairedVol = ExactVolumeOracle.ComputeSignedVolume(repairedModel);
        double repairedVolD = repairedVol.ToDouble();

        // ---------------------------------------------------------------------
        // 1. WITHOUT PINS: disjoint, volume conservation, re-union == repaired
        // ---------------------------------------------------------------------
        BigRational sumPinlessVol = BigRational.Zero;
        for (int i = 0; i < pinlessWorldPieces.Count; i++)
        {
            CleanlinessCheckResult c = MeshCleanlinessOracle.Check(pinlessWorldPieces[i], checkSelfIntersections: true);
            if (!c.Clean)
                failures.Add($"pinless_not_clean[{i}]: {c.Reason}");
            sumPinlessVol += ExactVolumeOracle.ComputeSignedVolume(pinlessWorldPieces[i]);
        }

        pinlessVolRelErr = ExactVolumeOracle.RelativeError(sumPinlessVol, repairedVol);
        if (pinlessVolRelErr > 1e-5)
            failures.Add($"pinless_volume_mismatch: sum={sumPinlessVol.ToDouble():G9} vs repaired={repairedVolD:G9} (relErr={pinlessVolRelErr:E3})");

        // Pairwise disjointness (no common volume).
        for (int i = 0; i < pinlessWorldPieces.Count; i++)
        {
            AxisAlignedBox3d bi = pinlessWorldPieces[i].GetBounds();
            for (int j = i + 1; j < pinlessWorldPieces.Count; j++)
            {
                if (!bi.Intersects(pinlessWorldPieces[j].GetBounds()))
                    continue;
                var inter = new ExactMeshBoolean(pinlessWorldPieces[i], pinlessWorldPieces[j], ExactMeshBoolean.Operations.Intersection)
                {
                    SafeRounding = true
                };
                if (!inter.Compute())
                {
                    failures.Add($"pinless_overlap_check_failed[{i},{j}]: {inter.Status} {inter.Error}");
                }
                else if (inter.Result != null && inter.Result.TriangleCount > 0)
                {
                    double ov = ExactVolumeOracle.ComputeSignedVolume(inter.Result).ToDouble();
                    if (ov > 1e-7 * repairedVolD)
                        failures.Add($"pinless_common_volume[{i},{j}]: overlap volume={ov:G6}");
                }
            }
        }

        // Re-join all pinless pieces and verify exact equality to repairedModel.
        DMesh3? rejoined = null;
        if (pinlessWorldPieces.Count == 1)
        {
            rejoined = pinlessWorldPieces[0];
        }
        else
        {
            var unionOp = new ExactMeshBoolean(pinlessWorldPieces, ExactMeshBoolean.Operations.Union)
            {
                SafeRounding = true
            };
            if (!unionOp.Compute() || unionOp.Result == null || unionOp.Result.TriangleCount == 0)
            {
                failures.Add($"pinless_rejoin_failed: {unionOp.Status} {unionOp.Error}");
            }
            else
            {
                rejoined = unionOp.Result;
            }
        }

        if (rejoined != null)
        {
            CleanlinessCheckResult rc = MeshCleanlinessOracle.Check(rejoined, checkSelfIntersections: true);
            if (!rc.Clean)
                failures.Add($"pinless_rejoined_not_clean: {rc.Reason}");

            BigRational rejoinedVol = ExactVolumeOracle.ComputeSignedVolume(rejoined);
            double rejoinVolErr = ExactVolumeOracle.RelativeError(rejoinedVol, repairedVol);
            if (rejoinVolErr > 1e-5)
                failures.Add($"pinless_rejoined_volume_mismatch: rejoined={rejoinedVol.ToDouble():G9} vs repaired={repairedVolD:G9} (relErr={rejoinVolErr:E3})");

            // Symmetric difference volume check (catches lost piece or shifted geometry).
            double symDiffVol = SymmetricDiffVolume(repairedModel, rejoined, failures, "rejoin_symdiff");
            if (symDiffVol > 1e-4 * repairedVolD)
                failures.Add($"pinless_rejoined_symdiff: symmetric diff volume={symDiffVol:G6} ({symDiffVol / repairedVolD:P3} of repaired)");

            var hd = new MeshHausdorffDistance(repairedModel, rejoined)
            {
                Symmetric = true,
                Tolerance = 1e-4 * repairedDiag
            };
            if (!hd.Compute())
            {
                failures.Add("pinless_rejoined_hausdorff_failed");
            }
            else
            {
                rejoinedHausdorff = hd.UpperBound;
                if (hd.UpperBound > 5e-4 * repairedDiag)
                    failures.Add($"pinless_rejoined_hausdorff_large: upper={hd.UpperBound:G6} (> {5e-4 * repairedDiag:G6})");
            }
        }

        // ---------------------------------------------------------------------
        // 2. WITH PINS: added and removed volumes match pins and holes
        // ---------------------------------------------------------------------
        int count = Math.Min(pinlessWorldPieces.Count, pinnedWorldPieces.Count);
        var actualAddedMeshes = new DMesh3?[count];
        var actualRemovedMeshes = new DMesh3?[count];

        for (int i = 0; i < count; i++)
        {
            DMesh3 pinless = pinlessWorldPieces[i];
            DMesh3 pinned = pinnedWorldPieces[i];

            CleanlinessCheckResult pc = MeshCleanlinessOracle.Check(pinned, checkSelfIntersections: true);
            if (!pc.Clean)
                failures.Add($"pinned_world_not_clean[{i}]: {pc.Reason}");

            double expectedAdded = 0;
            double expectedRemoved = 0;
            foreach (PinPlacement pin in expectedPins)
            {
                if (pin.PinPieceId == i)
                    expectedAdded += PrismVolumeIndependent(pin.Sides, pin.PinApothem, pin.PinLength);
                if (pin.HolePieceId == i)
                    expectedRemoved += PrismVolumeIndependent(pin.Sides, pin.HoleApothem, pin.HoleDepth);
            }

            BigRational vBefore = ExactVolumeOracle.ComputeSignedVolume(pinless);
            BigRational vAfter = ExactVolumeOracle.ComputeSignedVolume(pinned);
            double netActual = (vAfter - vBefore).ToDouble();
            double netExpected = expectedAdded - expectedRemoved;
            double scaleVol = Math.Max(Math.Max(expectedAdded, expectedRemoved), 1e-6 * repairedVolD);

            if (Math.Abs(netActual - netExpected) > 2e-3 * scaleVol + 1e-6 * vBefore.ToDouble())
                failures.Add($"pinned_net_volume_mismatch[{i}]: actualDelta={netActual:F4} vs expectedDelta={netExpected:F4}");

            // Independently extract actual added (pins) and removed (holes) geometry via ExactMeshBoolean.
            if (expectPins)
            {
                var addOp = new ExactMeshBoolean(pinned, pinless, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
                if (addOp.Compute() && addOp.Result != null && addOp.Result.TriangleCount > 0)
                {
                    actualAddedMeshes[i] = addOp.Result;
                    double actualAddVol = ExactVolumeOracle.ComputeSignedVolume(addOp.Result).ToDouble();
                    double err = expectedAdded > 0 ? Math.Abs(actualAddVol - expectedAdded) / expectedAdded : actualAddVol;
                    if (err > maxPinVolRelErr) maxPinVolRelErr = err;
                    if (expectedAdded > 0 ? err > 2e-3 : actualAddVol > 1e-5 * repairedVolD)
                        failures.Add($"added_pin_volume_mismatch[{i}]: actual={actualAddVol:F4} vs expected={expectedAdded:F4} (relErr={err:E3})");
                }
                else if (expectedAdded > 1e-6)
                {
                    failures.Add($"missing_added_pin_volume[{i}]: expected={expectedAdded:F4}, actual=0");
                }

                var remOp = new ExactMeshBoolean(pinless, pinned, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
                if (remOp.Compute() && remOp.Result != null && remOp.Result.TriangleCount > 0)
                {
                    actualRemovedMeshes[i] = remOp.Result;
                    double actualRemVol = ExactVolumeOracle.ComputeSignedVolume(remOp.Result).ToDouble();
                    double err = expectedRemoved > 0 ? Math.Abs(actualRemVol - expectedRemoved) / expectedRemoved : actualRemVol;
                    if (err > maxPinVolRelErr) maxPinVolRelErr = err;
                    if (expectedRemoved > 0 ? err > 2e-3 : actualRemVol > 1e-5 * repairedVolD)
                        failures.Add($"removed_hole_volume_mismatch[{i}]: actual={actualRemVol:F4} vs expected={expectedRemoved:F4} (relErr={err:E3})");
                }
                else if (expectedRemoved > 1e-6)
                {
                    failures.Add($"missing_removed_hole_volume[{i}]: expected={expectedRemoved:F4}, actual=0");
                }
            }
        }

        // ---------------------------------------------------------------------
        // 3. PLATE FIT, CLEANLINESS, AND WALL THICKNESS (reusing PrintPrep.Core)
        // ---------------------------------------------------------------------
        (double[] repThinShares, _, _, _) = PrintableCheck.Thickness(repairedModel, [minWallMm]);
        double baselineThinArea = repThinShares[0];
        double allowedThinArea = Math.Max(PrintableCheck.MaxThinArea, baselineThinArea + 0.02);

        var plateGroups = new Dictionary<int, List<(int idx, DMesh3 mesh, AxisAlignedBox3d box)>>();
        for (int i = 0; i < platePieces.Count; i++)
        {
            (int plateIdx, DMesh3 pm) = platePieces[i];
            CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(pm, checkSelfIntersections: true);
            if (!clean.Clean)
                failures.Add($"plate_piece_not_clean[{i}]: {clean.Reason}");

            AxisAlignedBox3d pb = pm.GetBounds();
            const double fitTol = 1e-3;
            if (pb.Min.x < -fitTol || pb.Max.x > buildVolume.x + fitTol ||
                pb.Min.y < -fitTol || pb.Max.y > buildVolume.y + fitTol ||
                pb.Min.z < -fitTol || pb.Max.z > buildVolume.z + fitTol)
            {
                failures.Add($"piece_exceeds_plate[{i}]: bounds=[{pb.Min.x:F2}..{pb.Max.x:F2}]x[{pb.Min.y:F2}..{pb.Max.y:F2}]x[{pb.Min.z:F2}..{pb.Max.z:F2}] vs build={buildVolume.x:F1}x{buildVolume.y:F1}x{buildVolume.z:F1}");
            }
            if (Math.Abs(pb.Min.z) > 1e-2)
                failures.Add($"piece_not_on_bed[{i}]: minZ={pb.Min.z:F4}");

            // Reuse PrintPrep's wall thickness check on every piece.
            (double[] pThinShares, _, _, _) = PrintableCheck.Thickness(pm, [minWallMm]);
            if (pThinShares[0] > worstPieceThinArea) worstPieceThinArea = pThinShares[0];
            if (pThinShares[0] > allowedThinArea)
                failures.Add($"piece_thin_wall_global[{i}]: thinArea={pThinShares[0]:P2} > allowed={allowedThinArea:P2}");

            if (!plateGroups.TryGetValue(plateIdx, out var list))
            {
                list = new List<(int, DMesh3, AxisAlignedBox3d)>();
                plateGroups[plateIdx] = list;
            }
            list.Add((i, pm, pb));
        }

        // Verify no two pieces overlap on the same plate.
        foreach (var kv in plateGroups)
        {
            var list = kv.Value;
            for (int a = 0; a < list.Count; a++)
            {
                for (int b = a + 1; b < list.Count; b++)
                {
                    AxisAlignedBox3d ba = list[a].box;
                    AxisAlignedBox3d bb = list[b].box;
                    bool overlapXY = ba.Min.x < bb.Max.x - 1e-4 && bb.Min.x < ba.Max.x - 1e-4 &&
                                     ba.Min.y < bb.Max.y - 1e-4 && bb.Min.y < ba.Max.y - 1e-4;
                    if (overlapXY)
                        failures.Add($"plate_overlap[plate={kv.Key},pieces={list[a].idx},{list[b].idx}]");
                }
            }
        }

        // Independent local wall check at every hole and pin (detects "pin through a thin wall" even when global thinArea < 5%).
        if (expectPins)
        {
            var pinlessTrees = pinlessWorldPieces.Select(m => new DMeshAABBTree3(m, autoBuild: true)).ToArray();
            var pinnedTrees = pinnedWorldPieces.Select(m => new DMeshAABBTree3(m, autoBuild: true)).ToArray();

            for (int i = 0; i < count; i++)
            {
                double pieceDiag = Math.Max(1e-6, pinlessWorldPieces[i].GetBounds().DiagonalLength);
                double surfTol = 1e-4 * pieceDiag;

                // Build non-mating exterior surface of pinless[i]: triangles whose centroid is NOT touching any other pinless piece.
                var nonMatingTris = new List<int>(pinlessWorldPieces[i].TriangleCount);
                foreach (int tid in pinlessWorldPieces[i].TriangleIndices())
                {
                    Vector3d c = pinlessWorldPieces[i].GetTriCentroid(tid);
                    bool touchesOther = false;
                    for (int j = 0; j < count; j++)
                    {
                        if (j == i) continue;
                        if (!pinlessWorldPieces[j].CachedBounds.Contains(c) &&
                            pinlessWorldPieces[j].CachedBounds.DistanceSquared(c) > surfTol * surfTol)
                            continue;
                        pinlessTrees[j].FindNearestTriangle(c, out double d2);
                        if (d2 <= surfTol * surfTol)
                        {
                            touchesOther = true;
                            break;
                        }
                    }
                    if (!touchesOther)
                        nonMatingTris.Add(tid);
                }

                DMesh3 nonMatingSurface = CutPlanner.ExtractSubmesh(pinlessWorldPieces[i], nonMatingTris);
                DMeshAABBTree3? nonMatingTree = nonMatingSurface.TriangleCount > 0
                    ? new DMeshAABBTree3(nonMatingSurface, autoBuild: true)
                    : null;

                // (a) Check every actual hole solid (removed = pinless[i] \ pinned[i]):
                //     Must NOT break through nonMatingSurface and every interior hole wall point must keep >= minWallMm of solid behind it.
                DMesh3? removedHole = actualRemovedMeshes[i];
                if (removedHole != null && nonMatingTree != null)
                {
                    foreach (int tid in removedHole.TriangleIndices())
                    {
                        Vector3d c = removedHole.GetTriCentroid(tid);
                        // Check if this hole triangle is the mating entry cap (touches a neighbor pinless piece).
                        bool onMatingFace = false;
                        for (int j = 0; j < count; j++)
                        {
                            if (j == i) continue;
                            pinlessTrees[j].FindNearestTriangle(c, out double dj2);
                            if (dj2 <= surfTol * surfTol)
                            {
                                onMatingFace = true;
                                break;
                            }
                        }
                        if (onMatingFace) continue;

                        // Interior hole wall/bottom face (or a face that punched through an outer wall!).
                        Index3i t = removedHole.GetTriangle(tid);
                        Vector3d[] samples = [c, removedHole.GetVertex(t.a), removedHole.GetVertex(t.b), removedHole.GetVertex(t.c)];
                        Vector3d holeOutwardIntoSolid = removedHole.GetTriNormal(tid); // removed is inside solid, so its outward normal points INTO the surrounding solid!

                        foreach (Vector3d sp in samples)
                        {
                            // Skip vertices right on the entry rim (touching neighbor mating face).
                            bool rimOnMating = false;
                            for (int j = 0; j < count; j++)
                            {
                                if (j == i) continue;
                                pinlessTrees[j].FindNearestTriangle(sp, out double rj2);
                                if (rj2 <= surfTol * surfTol) { rimOnMating = true; break; }
                            }
                            if (rimOnMating) continue;

                            nonMatingTree.FindNearestTriangle(sp, out double dOuter2);
                            double distToOuter = Math.Sqrt(dOuter2);
                            if (distToOuter < worstHoleWallMm) worstHoleWallMm = distToOuter;
                            if (distToOuter < minWallMm - 1e-4)
                            {
                                failures.Add($"thin_wall_at_hole[piece={i}]: hole wall distance to exterior is {distToOuter:F3} mm (< minWall {minWallMm:F3} mm)");
                                break;
                            }
                        }

                        // Also check MaterialBehind (reusing PrintPrep!) from actual hole wall triangles into pinned[i].
                        // Skip microscopic bevel slivers created by boolean rounding whose normals don't align with the hole wall.
                        if (removedHole.GetTriArea(tid) >= 1e-4)
                        {
                            int nearTid = pinnedTrees[i].FindNearestTriangle(c, out double nearD2);
                            if (nearTid != DMesh3.InvalidID && nearD2 <= surfTol * surfTol)
                            {
                                Vector3d pinnedN = pinnedWorldPieces[i].GetTriNormal(nearTid);
                                if (pinnedN.Dot(-holeOutwardIntoSolid) >= 0.90)
                                {
                                    double behind = PrintableCheck.MaterialBehind(
                                        pinnedWorldPieces[i], pinnedTrees[i], c, pinnedN,
                                        limit: Math.Max(4.0 * minWallMm, 2.0), least: minWallMm);
                                    if (behind < worstHoleWallMm) worstHoleWallMm = behind;
                                    if (behind < minWallMm - 1e-4)
                                        failures.Add($"thin_wall_behind_hole[piece={i}]: MaterialBehind={behind:F3} mm (< minWall {minWallMm:F3} mm)");
                                }
                            }
                        }
                    }
                }

                // (b) Check every actual protruding pin (added = pinned[i] \ pinless[i]):
                //     Every point of the protruding pin MUST lie strictly inside some neighbor's pinless[j] (never poking out of the model!).
                DMesh3? addedPin = actualAddedMeshes[i];
                if (addedPin != null)
                {
                    foreach (int tid in addedPin.TriangleIndices())
                    {
                        Vector3d c = addedPin.GetTriCentroid(tid);
                        pinlessTrees[i].FindNearestTriangle(c, out double dSelf2);
                        if (dSelf2 <= surfTol * surfTol)
                            continue; // base face sitting on piece i's cut plane

                        bool insideAnyNeighbor = false;
                        for (int j = 0; j < count; j++)
                        {
                            if (j == i) continue;
                            if (pinlessTrees[j].IsInside(c))
                            {
                                insideAnyNeighbor = true;
                                break;
                            }
                        }
                        if (!insideAnyNeighbor)
                        {
                            failures.Add($"pin_protrudes_outside_model[piece={i}]: protruding pin face at ({c.x:F2},{c.y:F2},{c.z:F2}) is outside every mating piece");
                            break;
                        }
                    }
                }
            }

            // ---------------------------------------------------------------------
            // 4. MEASURED GAP BETWEEN PIN AND HOLE IS THE CLEARANCE, EVERYWHERE
            // ---------------------------------------------------------------------
            // (a) No two pinned pieces may share any common volume in assembled coordinates.
            for (int i = 0; i < count; i++)
            {
                AxisAlignedBox3d bi = pinnedWorldPieces[i].GetBounds();
                for (int j = i + 1; j < count; j++)
                {
                    if (!bi.Intersects(pinnedWorldPieces[j].GetBounds()))
                        continue;
                    var inter = new ExactMeshBoolean(pinnedWorldPieces[i], pinnedWorldPieces[j], ExactMeshBoolean.Operations.Intersection)
                    {
                        SafeRounding = true
                    };
                    if (!inter.Compute())
                    {
                        failures.Add($"pinned_overlap_check_failed[{i},{j}]: {inter.Status} {inter.Error}");
                    }
                    else if (inter.Result != null && inter.Result.TriangleCount > 0)
                    {
                        double ov = ExactVolumeOracle.ComputeSignedVolume(inter.Result).ToDouble();
                        if (ov > 1e-9 * repairedVolD)
                            failures.Add($"pinned_interference[{i},{j}]: pin/hole pieces overlap with volume {ov:G6}");
                    }
                }
            }

            // (b) Measure exact Euclidean gap from every point on every protruding pin to its mating pinned piece.
            double gapTol = Math.Max(0.02 * expectedClearance, 1e-3);
            int totalGapSamples = 0;

            for (int i = 0; i < count; i++)
            {
                DMesh3? addedPin = actualAddedMeshes[i];
                if (addedPin == null || addedPin.TriangleCount == 0)
                    continue;

                double surfTol = 1e-4 * Math.Max(1e-6, pinlessWorldPieces[i].GetBounds().DiagonalLength);

                // Extract ONLY protruding faces (off pinless[i]'s cut plane) before connected-component splitting,
                // so separate pins on the same cut plane never bridge through a shared base triangle.
                var protrudingTids = new List<int>();
                foreach (int tid in addedPin.TriangleIndices())
                {
                    Vector3d tc = addedPin.GetTriCentroid(tid);
                    pinlessTrees[i].FindNearestTriangle(tc, out double dBase2);
                    if (dBase2 > surfTol * surfTol)
                        protrudingTids.Add(tid);
                }
                if (protrudingTids.Count == 0)
                    continue;

                DMesh3 protrudingMesh = CutPlanner.ExtractSubmesh(addedPin, protrudingTids);
                var cc = new MeshConnectedComponents(protrudingMesh);
                cc.FindConnectedT();
                foreach (MeshConnectedComponents.Component comp in cc)
                {
                    // Find centroid of protruding faces to locate mating piece j.
                    Vector3d mean = Vector3d.Zero;
                    int cnt = 0;
                    foreach (int tid in comp.Indices)
                    {
                        mean += protrudingMesh.GetTriCentroid(tid);
                        cnt++;
                    }
                    if (cnt == 0) continue;
                    mean /= cnt;

                    int mateJ = -1;
                    for (int j = 0; j < count; j++)
                    {
                        if (j == i) continue;
                        if (pinlessTrees[j].IsInside(mean))
                        {
                            mateJ = j;
                            break;
                        }
                    }
                    if (mateJ < 0)
                    {
                        failures.Add($"pin_without_mating_piece[piece={i}]: protruding pin at ({mean.x:F2},{mean.y:F2},{mean.z:F2}) has no enclosing neighbor");
                        continue;
                    }

                    double pinMinGap = double.PositiveInfinity;
                    double pinMaxGap = double.NegativeInfinity;

                    foreach (int tid in comp.Indices)
                    {
                        Vector3d tc = protrudingMesh.GetTriCentroid(tid);
                        Index3i t = protrudingMesh.GetTriangle(tid);
                        Vector3d va = protrudingMesh.GetVertex(t.a);
                        Vector3d vb = protrudingMesh.GetVertex(t.b);
                        Vector3d vc = protrudingMesh.GetVertex(t.c);

                        // Sample vertices, edge midpoints, centroid, and interior barycentric points across every pin face.
                        Vector3d[] pts =
                        [
                            va, vb, vc,
                            0.5 * (va + vb), 0.5 * (vb + vc), 0.5 * (vc + va),
                            tc,
                            (2.0 * va + vb + vc) * 0.25,
                            (va + 2.0 * vb + vc) * 0.25,
                            (va + vb + 2.0 * vc) * 0.25
                        ];

                        foreach (Vector3d p in pts)
                        {
                            pinnedTrees[mateJ].FindNearestTriangle(p, out double d2);
                            double dist = Math.Sqrt(d2);
                            // If p is inside pinned[mateJ], signed gap is negative (interference!).
                            if (pinnedTrees[mateJ].IsInside(p))
                                dist = -dist;

                            if (dist < pinMinGap) pinMinGap = dist;
                            if (dist > pinMaxGap) pinMaxGap = dist;
                            totalGapSamples++;
                        }
                    }

                    if (pinMinGap < measuredMinGap) measuredMinGap = pinMinGap;
                    if (pinMaxGap > measuredMaxGap) measuredMaxGap = pinMaxGap;

                    if (pinMinGap < expectedClearance - gapTol)
                        failures.Add($"pin_hole_gap_too_small[pinPiece={i},holePiece={mateJ}]: minGap={pinMinGap:F4} mm < expected={expectedClearance:F4} mm (tol={gapTol:F4})");
                    if (pinMaxGap > expectedClearance + gapTol)
                        failures.Add($"pin_hole_gap_too_large[pinPiece={i},holePiece={mateJ}]: maxGap={pinMaxGap:F4} mm > expected={expectedClearance:F4} mm (tol={gapTol:F4})");
                }
            }

            if (expectedPins.Count > 0 && totalGapSamples == 0)
                failures.Add("no_pin_gap_samples: expected pins but found no protruding pin surfaces");
        }

        return new JudgeVerdict(
            Passed: failures.Count == 0,
            Failures: failures,
            PinlessVolumeRelError: pinlessVolRelErr,
            RejoinedHausdorff: rejoinedHausdorff,
            MaxPinVolumeRelError: maxPinVolRelErr,
            MeasuredMinGap: measuredMinGap,
            MeasuredMaxGap: measuredMaxGap,
            WorstHoleWallMm: worstHoleWallMm,
            WorstPieceThinArea: worstPieceThinArea);
    }

    private static double PrismVolumeIndependent(int sides, double apothem, double height) =>
        sides * apothem * apothem * Math.Tan(Math.PI / sides) * height;

    private static double SymmetricDiffVolume(DMesh3 a, DMesh3 b, List<string> failures, string label)
    {
        double sum = 0;
        var ab = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
        if (!ab.Compute())
            failures.Add($"{label}_a_minus_b_failed: {ab.Status} {ab.Error}");
        else if (ab.Result != null && ab.Result.TriangleCount > 0)
            sum += Math.Abs(ExactVolumeOracle.ComputeSignedVolume(ab.Result).ToDouble());

        var ba = new ExactMeshBoolean(b, a, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
        if (!ba.Compute())
            failures.Add($"{label}_b_minus_a_failed: {ba.Status} {ba.Error}");
        else if (ba.Result != null && ba.Result.TriangleCount > 0)
            sum += Math.Abs(ExactVolumeOracle.ComputeSignedVolume(ba.Result).ToDouble());

        return sum;
    }
}
