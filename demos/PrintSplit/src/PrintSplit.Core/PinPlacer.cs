using System.Diagnostics;
using g3;
using g3.Clipper2;
using gs;
using PrintPrep.Core.Oracles;

namespace PrintSplit.Core;

public sealed record PinPlacementResult(
    bool Ok,
    string Message,
    string? FailingLibraryCall,
    IReadOnlyList<DMesh3> FinalPieces,
    IReadOnlyList<PinPlacement> Pins,
    IReadOnlyList<string> Warnings,
    double ElapsedMs);

/// <summary>
/// Step 4: for every mating cut interface between final pinless pieces, find the shared 2D cross-section
/// (using Clipper2Polygons), offset inward away from thin walls, verify 3D wall thickness around pins and holes,
/// construct exact-apothem cylindrical pins and holes (hole apothem = pin apothem + clearance, hole depth = pin length + clearance),
/// and apply them with ExactMeshBoolean.
/// </summary>
public static class PinPlacer
{
    private readonly record struct PlacedCylinder(Vector3d Center, Vector3d Axis, double ZMin, double ZMax, double Radius);

    public static PinPlacementResult AddPinsAndHoles(
        IReadOnlyList<DMesh3> pinlessPieces,
        IReadOnlyList<CutRecord> cuts,
        SplitOptions options)
    {
        var sw = Stopwatch.StartNew();
        var warnings = new List<string>();
        int nPieces = pinlessPieces.Count;

        if (!options.AddPins || options.PinsPerInterface == 0 || cuts.Count == 0 || nPieces <= 1)
        {
            var copies = pinlessPieces.Select(m => new DMesh3(m, bCompact: true)).ToList();
            sw.Stop();
            return new PinPlacementResult(true, "No pins requested or single piece.", null, copies, [], warnings, sw.Elapsed.TotalMilliseconds);
        }

        double wallMargin = Math.Max(options.MinWall, options.PinWallMargin);

        // Precompute full AABB trees for all pinless pieces.
        var fullTrees = new DMeshAABBTree3[nPieces];
        var pieceDiags = new double[nPieces];
        for (int i = 0; i < nPieces; i++)
        {
            fullTrees[i] = new DMeshAABBTree3(pinlessPieces[i], autoBuild: true);
            pieceDiags[i] = Math.Max(1e-6, pinlessPieces[i].GetBounds().DiagonalLength);
        }

        // Per-piece lists of planned pin/hole boolean solids and exclusion cylinders (to avoid cross-cut collisions).
        var pinsToAdd = Enumerable.Range(0, nPieces).Select(_ => new List<DMesh3>()).ToArray();
        var holesToSub = Enumerable.Range(0, nPieces).Select(_ => new List<DMesh3>()).ToArray();
        var usedCylinders = Enumerable.Range(0, nPieces).Select(_ => new List<PlacedCylinder>()).ToArray();
        var placements = new List<PinPlacement>();

        int nextPinId = 0;

        foreach (CutRecord cut in cuts)
        {
            Vector3d origin = cut.PlaneOrigin;
            Vector3d normal = cut.PlaneNormal.Normalized; // points from Kept to Removed

            foreach (int keptId in cut.KeptPieceIds)
            {
                DMesh3 keptMesh = pinlessPieces[keptId];
                if (!HasCutFaceTriangles(keptMesh, origin, normal, pieceDiags[keptId]))
                    continue;

                foreach (int remId in cut.RemovedPieceIds)
                {
                    DMesh3 remMesh = pinlessPieces[remId];
                    if (!BoxNearlyTouches(keptMesh.CachedBounds, remMesh.CachedBounds, 1e-3 * Math.Max(pieceDiags[keptId], pieceDiags[remId])))
                        continue;
                    if (!HasCutFaceTriangles(remMesh, origin, -normal, pieceDiags[remId]))
                        continue;

                    // Choose a deterministic 2D frame on the cut plane aligned with the shared triangles' principal axis.
                    (Vector3d u, Vector3d v) = BuildCutPlaneBasis(keptMesh, origin, normal, pieceDiags[keptId]);

                    List<GeneralPolygon2d> polyA = ExtractCutFacePolygons2D(keptMesh, origin, normal, u, v, pieceDiags[keptId], warnings);
                    List<GeneralPolygon2d> polyB = ExtractCutFacePolygons2D(remMesh, origin, -normal, u, v, pieceDiags[remId], warnings);
                    if (polyA.Count == 0 || polyB.Count == 0)
                        continue;

                    Clipper2Result shared = Clipper2Polygons.Intersection(polyA, polyB);
                    if (!shared.Ok)
                        warnings.Add($"Cut {cut.CutId} interface ({keptId}, {remId}): Clipper2Polygons.Intersection failed; no pins there.");
                    if (!shared.Ok || shared.Polygons == null || shared.Polygons.Count == 0)
                        continue;

                    // Build non-cut-face AABB trees for 3D wall distance checks on Kept and Removed.
                    DMesh3 nonCutA = ExtractNonCutSubmesh(keptMesh, origin, normal, pieceDiags[keptId]);
                    DMesh3 nonCutB = ExtractNonCutSubmesh(remMesh, origin, -normal, pieceDiags[remId]);
                    if (nonCutA.TriangleCount == 0 || nonCutB.TriangleCount == 0)
                        continue;
                    var nonCutTreeA = new DMeshAABBTree3(nonCutA, autoBuild: true);
                    var nonCutTreeB = new DMeshAABBTree3(nonCutB, autoBuild: true);

                    // Place pins on each shared mating island (largest area first).
                    var islands = shared.Polygons
                        .Where(p => p.Area > 1e-9)
                        .OrderByDescending(p => p.Area)
                        .ToList();

                    foreach (GeneralPolygon2d island in islands)
                    {
                        // Re-orient 2D basis locally to this island's principal axis for rotation-invariant pin placement.
                        (Vector3d iu, Vector3d iv) = AlignBasisToPolygon(origin, normal, u, v, island);
                        GeneralPolygon2d localIsland = ReprojectPolygon(island, u, v, iu, iv);

                        var placedOnIsland = PlacePinsOnIsland(
                            cut.CutId,
                            keptId, remId,
                            keptMesh, remMesh,
                            fullTrees[keptId], fullTrees[remId],
                            nonCutTreeA, nonCutTreeB,
                            origin, normal, iu, iv,
                            localIsland,
                            usedCylinders[keptId], usedCylinders[remId],
                            options, wallMargin,
                            warnings,
                            ref nextPinId);

                        if (placedOnIsland.Count == 0)
                        {
                            warnings.Add($"Cut {cut.CutId} interface ({keptId}, {remId}) island (area {island.Area:F1} mm^2) too narrow/thin for a safe pin (minWall={wallMargin:F2} mm); skipped pin on this island.");
                            continue;
                        }

                        foreach (PinPlacement p in placedOnIsland)
                        {
                            placements.Add(p);

                            // Pin cylinder extends from -PinEmbed inside PinPiece to +PinLength outside PinPiece.
                            DMesh3 pinMesh = BuildPrismCylinder(
                                p.Center, p.Axis, p.TangentU, p.TangentV,
                                p.PinApothem, -p.PinEmbed, p.PinLength, p.Sides);

                            // Hole cylinder extends from -holeOverhang (strictly outside HolePiece) to +HoleDepth inside HolePiece.
                            double holeOverhang = Math.Max(0.5 * p.PinLength, p.Clearance * 2.0);
                            DMesh3 holeMesh = BuildPrismCylinder(
                                p.Center, p.Axis, p.TangentU, p.TangentV,
                                p.HoleApothem, -holeOverhang, p.HoleDepth, p.Sides);

                            pinsToAdd[p.PinPieceId].Add(pinMesh);
                            holesToSub[p.HolePieceId].Add(holeMesh);

                            usedCylinders[p.PinPieceId].Add(new PlacedCylinder(p.Center, p.Axis, -p.PinEmbed, p.PinLength, p.PinCircumradius));
                            usedCylinders[p.HolePieceId].Add(new PlacedCylinder(p.Center, p.Axis, 0.0, p.HoleDepth, p.HoleCircumradius));
                        }
                    }
                }
            }
        }

        // Apply all hole subtractions and pin unions per piece using ExactMeshBoolean (StrictRounding = true).
        var finalPieces = new List<DMesh3>(nPieces);
        for (int i = 0; i < nPieces; i++)
        {
            DMesh3 current = new DMesh3(pinlessPieces[i], bCompact: true);

            if (holesToSub[i].Count > 0)
            {
                var diffInputs = new List<DMesh3>(1 + holesToSub[i].Count) { current };
                diffInputs.AddRange(holesToSub[i]);
                var diffOp = new ExactMeshBoolean(diffInputs, ExactMeshBoolean.Operations.Difference)
                {
                    SafeRounding = true,
                    StrictRounding = true
                };
                bool ok = diffOp.Compute();
                if (!ok || !diffOp.RoundingClean || diffOp.Result == null)
                {
                    // Try SolidBooleanPipeline as a diagnostic/fallback (record clearly if ExactMeshBoolean failed).
                    warnings.Add($"ExactMeshBoolean.Difference failed on piece {i} ({diffOp.Status}: {diffOp.Error}); retrying via SolidBooleanPipeline.");
                    var pipe = new SolidBooleanPipeline(diffInputs, ExactMeshBoolean.Operations.Difference);
                    if (!pipe.Compute() || pipe.Result == null || !pipe.Report.Clean)
                    {
                        sw.Stop();
                        return new PinPlacementResult(false,
                            $"Failed subtracting {holesToSub[i].Count} hole(s) from piece {i}: ExactMeshBoolean={diffOp.Status} ({diffOp.Error}), Pipeline={pipe.Status} ({pipe.Error}).",
                            "ExactMeshBoolean.Difference", [], placements, warnings, sw.Elapsed.TotalMilliseconds);
                    }
                    current = new DMesh3(pipe.Result, bCompact: true);
                }
                else
                {
                    current = new DMesh3(diffOp.Result, bCompact: true);
                }
            }

            if (pinsToAdd[i].Count > 0)
            {
                var unionInputs = new List<DMesh3>(1 + pinsToAdd[i].Count) { current };
                unionInputs.AddRange(pinsToAdd[i]);
                var unionOp = new ExactMeshBoolean(unionInputs, ExactMeshBoolean.Operations.Union)
                {
                    SafeRounding = true,
                    StrictRounding = true
                };
                bool ok = unionOp.Compute();
                if (!ok || !unionOp.RoundingClean || unionOp.Result == null)
                {
                    warnings.Add($"ExactMeshBoolean.Union failed on piece {i} ({unionOp.Status}: {unionOp.Error}); retrying via SolidBooleanPipeline.");
                    var pipe = new SolidBooleanPipeline(unionInputs, ExactMeshBoolean.Operations.Union);
                    if (!pipe.Compute() || pipe.Result == null || !pipe.Report.Clean)
                    {
                        sw.Stop();
                        return new PinPlacementResult(false,
                            $"Failed unioning {pinsToAdd[i].Count} pin(s) onto piece {i}: ExactMeshBoolean={unionOp.Status} ({unionOp.Error}), Pipeline={pipe.Status} ({pipe.Error}).",
                            "ExactMeshBoolean.Union", [], placements, warnings, sw.Elapsed.TotalMilliseconds);
                    }
                    current = new DMesh3(pipe.Result, bCompact: true);
                }
                else
                {
                    current = new DMesh3(unionOp.Result, bCompact: true);
                }
            }

            CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(current, checkSelfIntersections: true);
            if (!clean.Clean)
            {
                sw.Stop();
                return new PinPlacementResult(false,
                    $"Piece {i} is not clean after adding pins/holes: {clean.Reason}.",
                    "ExactMeshBoolean", [], placements, warnings, sw.Elapsed.TotalMilliseconds);
            }

            finalPieces.Add(current);
        }

        sw.Stop();
        return new PinPlacementResult(true,
            $"Placed {placements.Count} pin/hole pair(s) across {nPieces} piece(s).",
            null, finalPieces, placements, warnings, sw.Elapsed.TotalMilliseconds);
    }

    /// <summary>
    /// Builds a closed, outward-oriented double-precision regular N-gon prism along <paramref name="axis"/>
    /// from <paramref name="zStart"/> to <paramref name="zEnd"/> with exact face apothem <paramref name="apothem"/>.
    /// Using apothem_hole = apothem_pin + clearance guarantees exact uniform face-to-face and vertex-to-face clearance everywhere.
    /// </summary>
    public static DMesh3 BuildPrismCylinder(
        Vector3d center,
        Vector3d axis,
        Vector3d tangentU,
        Vector3d tangentV,
        double apothem,
        double zStart,
        double zEnd,
        int sides)
    {
        double cosHalf = Math.Cos(Math.PI / sides);
        double circumradius = apothem / cosHalf;

        var mesh = new DMesh3(MeshComponents.None);
        int[] bot = new int[sides];
        int[] top = new int[sides];
        for (int k = 0; k < sides; k++)
        {
            double ang = (2.0 * Math.PI * k) / sides;
            double c = Math.Cos(ang);
            double s = Math.Sin(ang);
            Vector3d radial = (circumradius * c) * tangentU + (circumradius * s) * tangentV;
            bot[k] = mesh.AppendVertex(center + radial + zStart * axis);
            top[k] = mesh.AppendVertex(center + radial + zEnd * axis);
        }

        int cBot = mesh.AppendVertex(center + zStart * axis);
        int cTop = mesh.AppendVertex(center + zEnd * axis);

        for (int k = 0; k < sides; k++)
        {
            int kn = (k + 1) % sides;
            mesh.AppendTriangle(bot[k], bot[kn], top[kn]);
            mesh.AppendTriangle(bot[k], top[kn], top[k]);
            mesh.AppendTriangle(cTop, top[k], top[kn]);
            mesh.AppendTriangle(cBot, bot[kn], bot[k]);
        }

        return mesh;
    }

    public static double ExactPrismVolume(int sides, double apothem, double height) =>
        sides * apothem * apothem * Math.Tan(Math.PI / sides) * height;

    private sealed record EvaluatedCandidate(
        Vector2d Point2D,
        Vector3d Center3D,
        double PinApothem,
        double PinCircumradius,
        double PinLength,
        double PinEmbed,
        double HoleApothem,
        double HoleCircumradius,
        double HoleDepth,
        double MinWallHole,
        double MinWallEmbed,
        double MarginScore);

    private static List<PinPlacement> PlacePinsOnIsland(
        int cutId,
        int keptId,
        int remId,
        DMesh3 keptMesh,
        DMesh3 remMesh,
        DMeshAABBTree3 treeA,
        DMeshAABBTree3 treeB,
        DMeshAABBTree3 nonCutTreeA,
        DMeshAABBTree3 nonCutTreeB,
        Vector3d origin,
        Vector3d normal,
        Vector3d u,
        Vector3d v,
        GeneralPolygon2d island,
        List<PlacedCylinder> usedA,
        List<PlacedCylinder> usedB,
        SplitOptions options,
        double wallMargin,
        List<string> warnings,
        ref int nextPinId)
    {
        double cosHalf = Math.Cos(Math.PI / options.PinSides);

        // Try descending pin apothems from PinRadius down to MinPinRadius.
        var radiiToTry = new List<double> { options.PinRadius };
        foreach (double f in new[] { 0.75, 0.55, 0.40 })
        {
            double r = options.PinRadius * f;
            if (r > options.MinPinRadius + 1e-6 && r < options.PinRadius - 1e-6)
                radiiToTry.Add(r);
        }
        if (options.MinPinRadius < options.PinRadius - 1e-6)
            radiiToTry.Add(options.MinPinRadius);

        foreach (double pinApothem in radiiToTry)
        {
            if (2.0 * pinApothem < options.MinWall)
                continue;

            double holeApothem = pinApothem + options.Clearance;
            double pinCircum = pinApothem / cosHalf;
            double holeCircum = holeApothem / cosHalf;

            // Offset mating island inward by holeCircum + wallMargin so the full hole cylinder keeps >= wallMargin in 2D.
            double offset2D = holeCircum + wallMargin;
            Clipper2Result shrunk = Clipper2Polygons.Offset(
                [island], -offset2D,
                new Clipper2Options { JoinType = JoinType.Miter, MiterLimit = 2.0 });

            if (!shrunk.Ok)
                warnings.Add($"Cut {cutId}: Clipper2Polygons.Offset failed for a pin of radius {pinApothem.ToString("G3", System.Globalization.CultureInfo.InvariantCulture)}.");
            if (!shrunk.Ok || shrunk.Polygons == null || shrunk.Polygons.Count == 0)
                continue;

            List<Vector2d> candPts = SampleCandidatePoints2D(shrunk.Polygons);
            if (candPts.Count == 0)
                continue;

            var valid = new List<EvaluatedCandidate>();
            foreach (Vector2d q in candPts)
            {
                double d2d = DistanceToPolygonBoundary(island, q);
                if (d2d < offset2D - 1e-6)
                    continue;

                Vector3d center3D = origin + q.x * u + q.y * v;

                EvaluatedCandidate? eval = EvaluatePinCandidate(
                    q, center3D, normal, u, v,
                    pinApothem, pinCircum, holeApothem, holeCircum,
                    keptMesh, remMesh, treeA, treeB, nonCutTreeA, nonCutTreeB,
                    usedA, usedB, options, wallMargin);

                if (eval != null)
                    valid.Add(eval);
            }

            if (valid.Count == 0)
                continue;

            // Pick up to PinsPerInterface well-separated candidates.
            var chosen = new List<EvaluatedCandidate>();
            valid.Sort((a, b) => b.MarginScore.CompareTo(a.MarginScore));
            chosen.Add(valid[0]);

            double minSep = 2.5 * holeCircum + wallMargin;
            while (chosen.Count < options.PinsPerInterface)
            {
                EvaluatedCandidate? bestNext = null;
                double bestNextScore = double.NegativeInfinity;
                foreach (EvaluatedCandidate c in valid)
                {
                    double nearestExisting = chosen.Min(e => (e.Point2D - c.Point2D).Length);
                    if (nearestExisting < minSep)
                        continue;

                    // Prefer wide spacing between pins while keeping comfortable wall margin.
                    double s = nearestExisting + 0.5 * Math.Min(c.MinWallHole, c.MinWallEmbed);
                    if (s > bestNextScore)
                    {
                        bestNextScore = s;
                        bestNext = c;
                    }
                }
                if (bestNext == null)
                    break;
                chosen.Add(bestNext);
            }

            var placements = new List<PinPlacement>(chosen.Count);
            foreach (EvaluatedCandidate c in chosen)
            {
                placements.Add(new PinPlacement(
                    PinId: nextPinId++,
                    CutId: cutId,
                    PinPieceId: keptId,
                    HolePieceId: remId,
                    Center: c.Center3D,
                    Axis: normal,
                    TangentU: u,
                    TangentV: v,
                    PinApothem: c.PinApothem,
                    PinCircumradius: c.PinCircumradius,
                    PinLength: c.PinLength,
                    PinEmbed: c.PinEmbed,
                    HoleApothem: c.HoleApothem,
                    HoleCircumradius: c.HoleCircumradius,
                    HoleDepth: c.HoleDepth,
                    Clearance: options.Clearance,
                    Sides: options.PinSides,
                    MinWallAroundHole: c.MinWallHole,
                    MinWallAroundPinEmbed: c.MinWallEmbed));
            }
            return placements;
        }

        return [];
    }

    private static EvaluatedCandidate? EvaluatePinCandidate(
        Vector2d point2D,
        Vector3d center3D,
        Vector3d axis,
        Vector3d u,
        Vector3d v,
        double pinApothem,
        double pinCircum,
        double holeApothem,
        double holeCircum,
        DMesh3 keptMesh,
        DMesh3 remMesh,
        DMeshAABBTree3 treeA,
        DMeshAABBTree3 treeB,
        DMeshAABBTree3 nonCutTreeA,
        DMeshAABBTree3 nonCutTreeB,
        List<PlacedCylinder> usedA,
        List<PlacedCylinder> usedB,
        SplitOptions options,
        double wallMargin)
    {
        double minPinLen = Math.Max(2.0 * options.Clearance + options.MinWall, Math.Min(options.PinLength, 1.5 * pinApothem));
        double[] lengthsToTry =
        [
            options.PinLength,
            options.PinLength * 0.75,
            options.PinLength * 0.5,
            minPinLen
        ];

        const int ringSamples = 16;
        // Precompute unit ring offsets.
        Span<Vector3d> ringDirs = stackalloc Vector3d[ringSamples];
        for (int k = 0; k < ringSamples; k++)
        {
            double ang = (2.0 * Math.PI * k) / ringSamples;
            ringDirs[k] = Math.Cos(ang) * u + Math.Sin(ang) * v;
        }

        foreach (double rawLen in lengthsToTry)
        {
            double pinLen = Math.Min(options.PinLength, rawLen);
            if (pinLen < minPinLen - 1e-9)
                continue;

            double holeDepth = pinLen + options.Clearance;
            double pinEmbed = Math.Max(0.25 * pinLen, Math.Min(0.4 * pinLen, options.PinLength * 0.4));

            // Check exclusion against already-placed cylinders on other cuts.
            if (ConflictsWithExisting(usedB, center3D, axis, 0.0, holeDepth, holeCircum, wallMargin))
                continue;
            if (ConflictsWithExisting(usedA, center3D, axis, -pinEmbed, pinLen, pinCircum, wallMargin))
                continue;

            // Verify 3D wall safety around the hole in PieceB (Rem): z in (0, holeDepth].
            double minWallHole = double.PositiveInfinity;
            bool holeOk = true;
            double[] holeZFracs = [0.02, 0.25, 0.50, 0.75, 1.0];
            foreach (double zf in holeZFracs)
            {
                double z = zf * holeDepth;
                Vector3d axisPt = center3D + z * axis;
                if (!treeB.IsInside(axisPt))
                {
                    holeOk = false;
                    break;
                }
                nonCutTreeB.FindNearestTriangle(axisPt, out double axisD2);
                double axisMargin = Math.Sqrt(axisD2) - (zf < 1.0 ? holeCircum : 0.0);
                if (axisMargin < wallMargin)
                {
                    holeOk = false;
                    break;
                }
                if (axisMargin < minWallHole) minWallHole = axisMargin;

                for (int k = 0; k < ringSamples; k++)
                {
                    Vector3d rimPt = axisPt + holeCircum * ringDirs[k];
                    if (!treeB.IsInside(rimPt))
                    {
                        holeOk = false;
                        break;
                    }
                    nonCutTreeB.FindNearestTriangle(rimPt, out double d2);
                    double dist = Math.Sqrt(d2);
                    if (dist < wallMargin)
                    {
                        holeOk = false;
                        break;
                    }
                    if (dist < minWallHole) minWallHole = dist;
                }
                if (!holeOk) break;
            }
            if (!holeOk)
                continue;

            // Also cast axial rays past the hole bottom (+axis) to verify back wall thickness >= wallMargin.
            if (!CheckRayClearance(remMesh, treeB, center3D + holeDepth * axis, axis, wallMargin, ref minWallHole))
                continue;
            for (int k = 0; k < ringSamples; k += 2)
            {
                Vector3d rimBot = center3D + holeDepth * axis + holeCircum * ringDirs[k];
                if (!CheckRayClearance(remMesh, treeB, rimBot, axis, wallMargin, ref minWallHole))
                {
                    holeOk = false;
                    break;
                }
            }
            if (!holeOk)
                continue;

            // Verify 3D wall safety around the pin embed inside PieceA (Kept): z in [-pinEmbed, 0).
            double minWallEmbed = double.PositiveInfinity;
            bool embedOk = true;
            double[] embedZFracs = [0.02, 0.50, 1.0];
            foreach (double zf in embedZFracs)
            {
                double z = -zf * pinEmbed;
                Vector3d axisPt = center3D + z * axis;
                if (!treeA.IsInside(axisPt))
                {
                    embedOk = false;
                    break;
                }
                nonCutTreeA.FindNearestTriangle(axisPt, out double axisD2);
                double axisMargin = Math.Sqrt(axisD2) - (zf < 1.0 ? pinCircum : 0.0);
                if (axisMargin < wallMargin)
                {
                    embedOk = false;
                    break;
                }
                if (axisMargin < minWallEmbed) minWallEmbed = axisMargin;

                for (int k = 0; k < ringSamples; k++)
                {
                    Vector3d rimPt = axisPt + pinCircum * ringDirs[k];
                    if (!treeA.IsInside(rimPt))
                    {
                        embedOk = false;
                        break;
                    }
                    nonCutTreeA.FindNearestTriangle(rimPt, out double d2);
                    double dist = Math.Sqrt(d2);
                    if (dist < wallMargin)
                    {
                        embedOk = false;
                        break;
                    }
                    if (dist < minWallEmbed) minWallEmbed = dist;
                }
                if (!embedOk) break;
            }
            if (!embedOk)
                continue;

            // Ensure the protruding pin in PieceA (z in (0, pinLen]) stays strictly outside PieceA (no self-bridge).
            bool protrusionClearOfA = true;
            for (int k = 0; k < ringSamples; k += 2)
            {
                Vector3d tipPt = center3D + pinLen * axis + pinCircum * ringDirs[k];
                if (treeA.IsInside(tipPt))
                {
                    protrusionClearOfA = false;
                    break;
                }
            }
            if (!protrusionClearOfA || treeA.IsInside(center3D + pinLen * axis))
                continue;

            double score = Math.Min(minWallHole, minWallEmbed) + 0.25 * pinLen;
            return new EvaluatedCandidate(
                point2D, center3D,
                pinApothem, pinCircum, pinLen, pinEmbed,
                holeApothem, holeCircum, holeDepth,
                minWallHole, minWallEmbed, score);
        }

        return null;
    }

    private static bool CheckRayClearance(DMesh3 mesh, DMeshAABBTree3 tree, Vector3d start, Vector3d dir, double minWall, ref double minObserved)
    {
        var ray = new Ray3d(start, dir);
        int hit = tree.FindNearestHitTriangle(ray, minWall);
        if (hit == DMesh3.InvalidID)
            return true;
        double t = MeshQueries.TriangleIntersection(mesh, hit, ray).RayParameter;
        if (t < minWall)
            return false;
        if (t < minObserved) minObserved = t;
        return true;
    }

    private static bool ConflictsWithExisting(
        List<PlacedCylinder> existing,
        Vector3d center,
        Vector3d axis,
        double zMin,
        double zMax,
        double radius,
        double margin)
    {
        if (existing.Count == 0) return false;
        Vector3d p0 = center + zMin * axis;
        Vector3d p1 = center + zMax * axis;
        foreach (PlacedCylinder ex in existing)
        {
            Vector3d q0 = ex.Center + ex.ZMin * ex.Axis;
            Vector3d q1 = ex.Center + ex.ZMax * ex.Axis;
            double dist = SegmentSegmentDistance(p0, p1, q0, q1);
            if (dist < radius + ex.Radius + margin)
                return true;
        }
        return false;
    }

    private static double SegmentSegmentDistance(Vector3d p0, Vector3d p1, Vector3d q0, Vector3d q1)
    {
        Vector3d d1 = p1 - p0;
        Vector3d d2 = q1 - q0;
        Vector3d r = p0 - q0;
        double a = d1.Dot(d1);
        double e = d2.Dot(d2);
        double f = d2.Dot(r);
        double s, t;
        const double eps = 1e-30;

        if (a <= eps && e <= eps)
            return r.Length;
        if (a <= eps)
        {
            s = 0.0;
            t = Math.Clamp(f / e, 0.0, 1.0);
        }
        else
        {
            double c = d1.Dot(r);
            if (e <= eps)
            {
                t = 0.0;
                s = Math.Clamp(-c / a, 0.0, 1.0);
            }
            else
            {
                double b = d1.Dot(d2);
                double denom = a * e - b * b;
                s = denom > eps ? Math.Clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
                t = (b * s + f) / e;
                if (t < 0.0)
                {
                    t = 0.0;
                    s = Math.Clamp(-c / a, 0.0, 1.0);
                }
                else if (t > 1.0)
                {
                    t = 1.0;
                    s = Math.Clamp((b - c) / a, 0.0, 1.0);
                }
            }
        }
        return ((p0 + s * d1) - (q0 + t * d2)).Length;
    }

    private static List<Vector2d> SampleCandidatePoints2D(IReadOnlyList<GeneralPolygon2d> safePolys)
    {
        var pts = new List<Vector2d>();
        foreach (GeneralPolygon2d poly in safePolys)
        {
            AxisAlignedBox2d box = poly.Bounds;
            if (box.Width <= 1e-12 && box.Height <= 1e-12)
            {
                if (poly.Outer.VertexCount > 0)
                    pts.Add(poly.Outer[0]);
                continue;
            }

            // Include bounding-box center and polygon vertex average if inside.
            Vector2d vAvg = Vector2d.Zero;
            for (int i = 0; i < poly.Outer.VertexCount; i++)
                vAvg += poly.Outer[i];
            if (poly.Outer.VertexCount > 0)
            {
                vAvg /= poly.Outer.VertexCount;
                if (poly.Contains(vAvg))
                    pts.Add(vAvg);
            }
            if (poly.Contains(box.Center))
                pts.Add(box.Center);

            // Sample outer vertices pulled slightly inward (great for narrow offset corridors).
            for (int i = 0; i < poly.Outer.VertexCount; i++)
            {
                Vector2d p = poly.Outer[i];
                pts.Add(p);
                Vector2d mid = 0.5 * (p + poly.Outer[(i + 1) % poly.Outer.VertexCount]);
                pts.Add(mid);
            }

            // Regular 9x9 grid across the safe polygon bounds.
            const int gridN = 9;
            for (int iy = 0; iy < gridN; iy++)
            {
                double fy = (iy + 0.5) / gridN;
                double y = box.Min.y + fy * box.Height;
                for (int ix = 0; ix < gridN; ix++)
                {
                    double fx = (ix + 0.5) / gridN;
                    double x = box.Min.x + fx * box.Width;
                    var p = new Vector2d(x, y);
                    if (poly.Contains(p))
                        pts.Add(p);
                }
            }
        }
        return pts;
    }

    private static double DistanceToPolygonBoundary(GeneralPolygon2d poly, Vector2d pt)
    {
        double minD2 = double.PositiveInfinity;
        void ScanRing(Polygon2d ring)
        {
            int n = ring.VertexCount;
            for (int i = 0; i < n; i++)
            {
                Vector2d a = ring[i];
                Vector2d b = ring[(i + 1) % n];
                Vector2d ab = b - a;
                double len2 = ab.LengthSquared;
                double t = len2 > 1e-30 ? Math.Clamp((pt - a).Dot(ab) / len2, 0.0, 1.0) : 0.0;
                Vector2d proj = a + t * ab;
                double d2 = (pt - proj).LengthSquared;
                if (d2 < minD2) minD2 = d2;
            }
        }
        ScanRing(poly.Outer);
        foreach (Polygon2d hole in poly.Holes)
            ScanRing(hole);
        return Math.Sqrt(minD2);
    }

    private static bool HasCutFaceTriangles(DMesh3 mesh, Vector3d origin, Vector3d outwardNormal, double diag)
    {
        double tol = 1e-4 * diag;
        foreach (int tid in mesh.TriangleIndices())
        {
            if (IsTriangleOnCutPlane(mesh, tid, origin, outwardNormal, tol))
                return true;
        }
        return false;
    }

    public static bool IsTriangleOnCutPlane(DMesh3 mesh, int tid, Vector3d origin, Vector3d outwardNormal, double planeTol)
    {
        Vector3d n = mesh.GetTriNormal(tid);
        if (n.Dot(outwardNormal) < 0.995)
            return false;
        Index3i t = mesh.GetTriangle(tid);
        return Math.Abs((mesh.GetVertex(t.a) - origin).Dot(outwardNormal)) <= planeTol &&
               Math.Abs((mesh.GetVertex(t.b) - origin).Dot(outwardNormal)) <= planeTol &&
               Math.Abs((mesh.GetVertex(t.c) - origin).Dot(outwardNormal)) <= planeTol;
    }

    public static DMesh3 ExtractNonCutSubmesh(DMesh3 mesh, Vector3d origin, Vector3d outwardNormal, double diag)
    {
        double tol = 1e-4 * diag;
        var keep = new List<int>(mesh.TriangleCount);
        foreach (int tid in mesh.TriangleIndices())
        {
            if (!IsTriangleOnCutPlane(mesh, tid, origin, outwardNormal, tol))
                keep.Add(tid);
        }
        return CutPlanner.ExtractSubmesh(mesh, keep);
    }

    private static (Vector3d U, Vector3d V) BuildCutPlaneBasis(DMesh3 mesh, Vector3d origin, Vector3d normal, double diag)
    {
        Vector3d u = Math.Abs(normal.x) < 0.9
            ? Vector3d.AxisX.Cross(normal).Normalized
            : Vector3d.AxisY.Cross(normal).Normalized;
        Vector3d v = normal.Cross(u).Normalized;
        return (u, v);
    }

    private static (Vector3d U, Vector3d V) AlignBasisToPolygon(
        Vector3d origin, Vector3d normal, Vector3d u0, Vector3d v0, GeneralPolygon2d poly)
    {
        // Compute area-weighted / vertex 2D covariance of poly.Outer to make (u, v) rotation-invariant.
        Polygon2d ring = poly.Outer;
        int n = ring.VertexCount;
        if (n < 3) return (u0, v0);

        Vector2d mean = Vector2d.Zero;
        double wSum = 0;
        for (int i = 0; i < n; i++)
        {
            Vector2d a = ring[i];
            Vector2d b = ring[(i + 1) % n];
            double w = (b - a).Length;
            mean += w * 0.5 * (a + b);
            wSum += w;
        }
        if (wSum <= 1e-12) return (u0, v0);
        mean /= wSum;

        double cxx = 0, cxy = 0, cyy = 0;
        for (int i = 0; i < n; i++)
        {
            Vector2d a = ring[i];
            Vector2d b = ring[(i + 1) % n];
            double w = (b - a).Length;
            Vector2d d = 0.5 * (a + b) - mean;
            cxx += w * d.x * d.x;
            cxy += w * d.x * d.y;
            cyy += w * d.y * d.y;
        }

        double diff = cxx - cyy;
        double trace = cxx + cyy;
        if (Math.Sqrt(diff * diff + 4.0 * cxy * cxy) <= 1e-6 * Math.Max(1e-12, trace))
            return (u0, v0);

        double theta = 0.5 * Math.Atan2(2.0 * cxy, diff);
        double ct = Math.Cos(theta), st = Math.Sin(theta);
        Vector3d u = (ct * u0 + st * v0).Normalized;
        Vector3d v = normal.Cross(u).Normalized;
        return (u, v);
    }

    private static GeneralPolygon2d ReprojectPolygon(GeneralPolygon2d poly, Vector3d u0, Vector3d v0, Vector3d u1, Vector3d v1)
    {
        double a = u0.Dot(u1), b = v0.Dot(u1);
        double c = u0.Dot(v1), d = v0.Dot(v1);
        Polygon2d MapRing(Polygon2d r)
        {
            var pts = new Vector2d[r.VertexCount];
            for (int i = 0; i < r.VertexCount; i++)
            {
                Vector2d p = r[i];
                pts[i] = new Vector2d(a * p.x + b * p.y, c * p.x + d * p.y);
            }
            return new Polygon2d(pts);
        }

        var gp = new GeneralPolygon2d(MapRing(poly.Outer));
        foreach (Polygon2d h in poly.Holes)
            gp.AddHole(MapRing(h), bCheckContainment: false);
        return gp;
    }

    private static List<GeneralPolygon2d> ExtractCutFacePolygons2D(
        DMesh3 mesh, Vector3d origin, Vector3d outwardNormal, Vector3d u, Vector3d v, double diag, List<string> warnings)
    {
        double tol = 1e-4 * diag;
        // Collect directed half-edges of coplanar cut-face triangles in (u, v) plane where u x v = +planeNormal.
        // Note: if outwardNormal is -planeNormal (Removed side), triangle winding in (u, v) is CW, so reverse edge orientation to CCW.
        bool flipWinding = u.Cross(v).Dot(outwardNormal) < 0;

        var edgeCounts = new Dictionary<(int, int), int>();
        var cutTris = new List<int>();
        foreach (int tid in mesh.TriangleIndices())
        {
            if (!IsTriangleOnCutPlane(mesh, tid, origin, outwardNormal, tol))
                continue;
            cutTris.Add(tid);
            Index3i t = mesh.GetTriangle(tid);
            int a = t.a, b = flipWinding ? t.c : t.b, c = flipWinding ? t.b : t.c;
            AddDirectedEdge(edgeCounts, a, b);
            AddDirectedEdge(edgeCounts, b, c);
            AddDirectedEdge(edgeCounts, c, a);
        }

        if (cutTris.Count == 0)
            return [];

        // Keep only boundary directed half-edges (edges whose opposite is not in cutTris).
        var nextMap = new Dictionary<int, List<int>>();
        foreach (var kv in edgeCounts)
        {
            if (kv.Value <= 0) continue;
            var rev = (kv.Key.Item2, kv.Key.Item1);
            int revCount = edgeCounts.TryGetValue(rev, out int rc) ? rc : 0;
            int net = kv.Value - revCount;
            for (int k = 0; k < net; k++)
            {
                if (!nextMap.TryGetValue(kv.Key.Item1, out var list))
                {
                    list = new List<int>(1);
                    nextMap[kv.Key.Item1] = list;
                }
                list.Add(kv.Key.Item2);
            }
        }

        // Trace closed boundary rings.
        var rings = new List<(Polygon2d poly, double signedArea)>();
        while (nextMap.Count > 0)
        {
            int start = nextMap.Keys.Min();
            var verts = new List<Vector2d>();
            int curr = start;
            int guard = 0;
            while (guard++ <= cutTris.Count * 3 + 4)
            {
                Vector3d p3 = mesh.GetVertex(curr) - origin;
                verts.Add(new Vector2d(p3.Dot(u), p3.Dot(v)));
                if (!nextMap.TryGetValue(curr, out var outs) || outs.Count == 0)
                    break;
                int nxt = outs[0];
                outs.RemoveAt(0);
                if (outs.Count == 0) nextMap.Remove(curr);
                curr = nxt;
                if (curr == start)
                    break;
            }
            if (verts.Count >= 3 && curr == start)
            {
                var p = new Polygon2d(verts);
                double sa = p.SignedArea;
                if (Math.Abs(sa) > 1e-12)
                    rings.Add((p, sa));
            }
        }

        if (rings.Count == 0)
            return [];

        // Assemble nested outer rings (+) and hole rings (-) in descending |area| order via Clipper2Polygons.
        rings.Sort((a, b) => Math.Abs(b.signedArea).CompareTo(Math.Abs(a.signedArea)));
        var current = new List<GeneralPolygon2d>();
        foreach (var (ring, sa) in rings)
        {
            if (sa > 0)
            {
                var gp = new GeneralPolygon2d(ring);
                if (current.Count == 0)
                {
                    current.Add(gp);
                }
                else
                {
                    var all = new List<GeneralPolygon2d>(current) { gp };
                    Clipper2Result res = Clipper2Polygons.Union(all);
                    if (res.Ok && res.Polygons != null)
                        current = new List<GeneralPolygon2d>(res.Polygons);
                    else
                        warnings.Add("Clipper2Polygons.Union of cut face outlines failed; pins may be missing there.");
                }
            }
            else if (current.Count > 0)
            {
                var revRing = new Polygon2d(ring);
                revRing.Reverse();
                var holeGp = new GeneralPolygon2d(revRing);
                Clipper2Result res = Clipper2Polygons.Difference(current, [holeGp]);
                if (res.Ok && res.Polygons != null)
                    current = new List<GeneralPolygon2d>(res.Polygons);
                else
                    warnings.Add("Clipper2Polygons.Difference of cut face outlines failed; a pin may sit over a hole.");
            }
        }

        return current;
    }

    private static void AddDirectedEdge(Dictionary<(int, int), int> counts, int a, int b)
    {
        var key = (a, b);
        counts[key] = counts.TryGetValue(key, out int c) ? c + 1 : 1;
    }

    private static bool BoxNearlyTouches(AxisAlignedBox3d a, AxisAlignedBox3d b, double tol)
    {
        return a.Max.x + tol >= b.Min.x && b.Max.x + tol >= a.Min.x &&
               a.Max.y + tol >= b.Min.y && b.Max.y + tol >= a.Min.y &&
               a.Max.z + tol >= b.Min.z && b.Max.z + tol >= a.Min.z;
    }
}
