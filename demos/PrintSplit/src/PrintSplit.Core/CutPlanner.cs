using System.Diagnostics;
using g3;
using gs;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Pipeline;

namespace PrintSplit.Core;

/// <summary>Node in the binary cut tree (used both to track cuts and to verify bottom-up BSP assembly).</summary>
public sealed class CutTreeNode
{
    public int CutId { get; init; } = -1;
    public Vector3d PlaneOrigin { get; init; }
    public Vector3d PlaneNormal { get; init; }
    public bool UsedExactBoolean { get; init; }
    public double CutAreaEstimate { get; init; }
    public double ElapsedMs { get; init; }
    public List<CutTreeNode> KeptChildren { get; } = new();
    public List<CutTreeNode> RemovedChildren { get; } = new();

    /// <summary>Non-negative only for leaf pieces.</summary>
    public int LeafPieceId { get; set; } = -1;
    public DMesh3? LeafMesh { get; set; }
    public List<Vector3d> LeafCutNormals { get; } = new();

    public bool IsLeaf => LeafPieceId >= 0;

    public void CollectLeafIds(List<int> ids)
    {
        if (IsLeaf)
        {
            ids.Add(LeafPieceId);
            return;
        }
        foreach (CutTreeNode c in KeptChildren) c.CollectLeafIds(ids);
        foreach (CutTreeNode c in RemovedChildren) c.CollectLeafIds(ids);
    }
}

public sealed record CutPlanResult(
    bool Ok,
    string Message,
    string? FailingLibraryCall,
    CutTreeNode? Root,
    IReadOnlyList<DMesh3> LeafPieces,
    IReadOnlyList<IReadOnlyList<Vector3d>> LeafCutNormals,
    IReadOnlyList<CutRecord> Cuts,
    IReadOnlyList<string> Warnings,
    double ElapsedMs);

/// <summary>
/// Steps 2 &amp; 3: recursively choose flat cut planes with few cuts and no thin slivers,
/// and cut the solid with gs.SolidPlaneCut.
/// </summary>
public static class CutPlanner
{
    private const int MaxTotalCuts = 64;
    private const int CandidateSamples = 11;

    public static CutPlanResult PlanAndCut(DMesh3 repairedSolid, SplitOptions options)
    {
        var sw = Stopwatch.StartNew();
        Vector3d usableBuild = UsableBuildVolume(options);

        // If the entire repaired model already fits on one build plate, no cuts are needed.
        if (PieceOrientation.FitsBuildVolume(repairedSolid, usableBuild))
        {
            var leafMesh = new DMesh3(repairedSolid, bCompact: true);
            var singleRoot = new CutTreeNode { LeafPieceId = 0, LeafMesh = leafMesh };
            sw.Stop();
            return new CutPlanResult(true, "Model already fits build volume (0 cuts needed).", null,
                singleRoot, [leafMesh], [[]], [], [], sw.Elapsed.TotalMilliseconds);
        }

        Vector3d cutTargetBuild = EffectiveCutTargetVolume(options);
        int nextCutId = 0;
        var cuts = new List<CutRecord>();
        var warnings = new List<string>();
        var leafMeshes = new List<DMesh3>();
        var leafNormals = new List<List<Vector3d>>();
        string? failMsg = null;
        string? failCall = null;

        CutTreeNode? Recurse(DMesh3 piece, List<Vector3d> existingCutNormals, int depth)
        {
            if (options.TimeoutSeconds > 0 && sw.Elapsed.TotalSeconds > options.TimeoutSeconds)
            {
                failMsg = "Cut planning timed out.";
                failCall = "SolidPlaneCut.Compute";
                return null;
            }

            // Check whether this piece fits within the pin-buffered target build volume.
            if (PieceOrientation.FitsBuildVolume(piece, cutTargetBuild, existingCutNormals))
            {
                int id = leafMeshes.Count;
                var compact = new DMesh3(piece, bCompact: true);
                leafMeshes.Add(compact);
                var normalsCopy = new List<Vector3d>(existingCutNormals);
                leafNormals.Add(normalsCopy);
                var leaf = new CutTreeNode { LeafPieceId = id, LeafMesh = compact };
                leaf.LeafCutNormals.AddRange(normalsCopy);
                return leaf;
            }

            if (nextCutId >= MaxTotalCuts || depth > 16)
            {
                failMsg = $"Exceeded maximum cut limit ({MaxTotalCuts} cuts / depth {depth}).";
                failCall = "CutPlanner";
                return null;
            }

            // Choose and execute the best flat cut using SolidPlaneCut.
            var cutAttempt = ChooseAndExecuteCut(piece, cutTargetBuild, options);
            if (!cutAttempt.Ok)
            {
                failMsg = cutAttempt.Error;
                failCall = cutAttempt.FailingLibraryCall ?? "SolidPlaneCut.Compute";
                return null;
            }

            int cutId = nextCutId++;
            if (cutAttempt.ConformedCutVertices > 0)
            {
                warnings.Add($"Cut {cutId}: SolidPlaneCut produced {cutAttempt.ConformedCutVertices} off-plane or non-identical cut-face vertex/vertices between Kept and Removed; clamped/snapped cut vertices so ExactMeshBoolean.Union rejoins cleanly.");
            }
            Vector3d origin = cutAttempt.Origin;
            Vector3d normal = cutAttempt.Normal;

            var node = new CutTreeNode
            {
                CutId = cutId,
                PlaneOrigin = origin,
                PlaneNormal = normal,
                UsedExactBoolean = cutAttempt.UsedExact,
                CutAreaEstimate = cutAttempt.CrossSectionArea,
                ElapsedMs = cutAttempt.ElapsedMs
            };

            // Separate disconnected positive shells while keeping enclosed cavities with their enclosing shell.
            List<DMesh3> keptParts = SplitPhysicalSolids(cutAttempt.Kept!);
            List<DMesh3> removedParts = SplitPhysicalSolids(cutAttempt.Removed!);

            var keptNormals = new List<Vector3d>(existingCutNormals) { normal };      // outward normal of cut face on Kept is +normal
            var removedNormals = new List<Vector3d>(existingCutNormals) { -normal };  // outward normal of cut face on Removed is -normal

            foreach (DMesh3 kp in keptParts)
            {
                CutTreeNode? child = Recurse(kp, keptNormals, depth + 1);
                if (child == null) return null;
                node.KeptChildren.Add(child);
            }

            foreach (DMesh3 rp in removedParts)
            {
                CutTreeNode? child = Recurse(rp, removedNormals, depth + 1);
                if (child == null) return null;
                node.RemovedChildren.Add(child);
            }

            var keptIds = new List<int>();
            foreach (CutTreeNode c in node.KeptChildren) c.CollectLeafIds(keptIds);
            var removedIds = new List<int>();
            foreach (CutTreeNode c in node.RemovedChildren) c.CollectLeafIds(removedIds);

            cuts.Add(new CutRecord(
                cutId, origin, normal, cutAttempt.UsedExact,
                cutAttempt.CrossSectionArea, cutAttempt.ElapsedMs,
                keptIds, removedIds));

            return node;
        }

        // Handle input that already has multiple disconnected positive solids (each becomes a child under a virtual root or recursed cleanly).
        List<DMesh3> initialSolids = SplitPhysicalSolids(repairedSolid);
        CutTreeNode? root;
        if (initialSolids.Count == 1)
        {
            root = Recurse(initialSolids[0], new List<Vector3d>(), 0);
        }
        else
        {
            root = new CutTreeNode { CutId = -1, PlaneOrigin = Vector3d.Zero, PlaneNormal = Vector3d.AxisZ };
            foreach (DMesh3 s in initialSolids)
            {
                CutTreeNode? child = Recurse(s, new List<Vector3d>(), 0);
                if (child == null) { root = null; break; }
                root.KeptChildren.Add(child);
            }
        }

        sw.Stop();
        if (root == null)
        {
            return new CutPlanResult(false, failMsg ?? "Cut planning failed.", failCall, null, [], [], cuts, warnings, sw.Elapsed.TotalMilliseconds);
        }

        cuts.Sort((a, b) => a.CutId.CompareTo(b.CutId));
        return new CutPlanResult(true, $"Split into {leafMeshes.Count} piece(s) using {cuts.Count} flat cut(s).", null,
            root, leafMeshes, leafNormals, cuts, warnings, sw.Elapsed.TotalMilliseconds);
    }

    public static Vector3d UsableBuildVolume(SplitOptions options) =>
        new(
            options.BuildVolume.x - 2.0 * options.PlateMargin,
            options.BuildVolume.y - 2.0 * options.PlateMargin,
            options.BuildVolume.z);

    public static Vector3d EffectiveCutTargetVolume(SplitOptions options)
    {
        Vector3d usable = UsableBuildVolume(options);
        double minUsable = Math.Min(usable.x, Math.Min(usable.y, usable.z));
        double headroom = options.AddPins
            ? Math.Min(options.PinLength + Math.Max(0.5, options.Clearance), 0.25 * minUsable)
            : 0.0;
        return new Vector3d(
            Math.Max(1e-3, usable.x - headroom),
            Math.Max(1e-3, usable.y - headroom),
            Math.Max(1e-3, usable.z - headroom));
    }

    private sealed record CutExecution(
        bool Ok,
        string Error,
        string? FailingLibraryCall,
        Vector3d Origin,
        Vector3d Normal,
        DMesh3? Kept,
        DMesh3? Removed,
        bool UsedExact,
        double CrossSectionArea,
        double ElapsedMs,
        int ConformedCutVertices = 0);

    private sealed record CutCandidate(
        Vector3d Origin,
        Vector3d Normal,
        double Offset,
        double Score,
        double CrossSectionArea,
        double MinHalfExtent);

    private static CutExecution ChooseAndExecuteCut(DMesh3 piece, Vector3d targetBuild, SplitOptions options)
    {
        (Vector3d u0, Vector3d u1, Vector3d u2, Vector3d ext) = PieceOrientation.ComputeCutFrame(piece);

        double[] sortedBuild = [targetBuild.x, targetBuild.y, targetBuild.z];
        Array.Sort(sortedBuild);
        // ext is sorted descending: ext.x >= ext.y >= ext.z; match against sortedBuild[2] >= [1] >= [0].
        var axes = new (Vector3d normal, double len, double limit)[]
        {
            (u0, ext.x, sortedBuild[2]),
            (u1, ext.y, sortedBuild[1]),
            (u2, ext.z, sortedBuild[0])
        };

        // Order axes by overflow ratio descending so we cut the most-oversized axis first (minimizing total cuts).
        var candidateAxes = axes
            .Select(a => (a.normal, a.len, a.limit, ratio: a.len / Math.Max(1e-9, a.limit)))
            .OrderByDescending(a => a.ratio)
            .ToList();

        double parentVolume = Math.Abs(MeshMeasurements.VolumeArea(piece, piece.TriangleIndices(), piece.GetVertex).x);
        double minPinThickness = options.AddPins
            ? 2.0 * (options.PinLength + options.Clearance + options.PinWallMargin)
            : 4.0 * options.MinWall;

        var allCandidates = new List<CutCandidate>();
        foreach (var ax in candidateAxes)
        {
            if (ax.ratio <= 1.0 + 1e-6 && allCandidates.Count > 0)
                continue;

            List<CutCandidate> axisCands = ScoreAxisCandidates(piece, ax.normal, ax.limit, minPinThickness, options);
            allCandidates.AddRange(axisCands);
            // Only fall back to non-overflowing axes if overflowing axes fail.
            if (ax.ratio > 1.0 + 1e-6 && allCandidates.Count >= CandidateSamples)
                break;
        }

        if (allCandidates.Count == 0)
            return new CutExecution(false, "No valid cut candidate planes could be generated.", "CutPlanner", Vector3d.Zero, Vector3d.AxisX, null, null, false, 0, 0);

        allCandidates.Sort((a, b) => a.Score.CompareTo(b.Score));

        // Ensure triangle groups are enabled on a copy so SolidPlaneCut tags cut faces with CutGroupID.
        var cutInput = new DMesh3(piece, bCompact: true);
        if (!cutInput.HasTriangleGroups)
            cutInput.EnableTriangleGroups(0);

        CutExecution? sliverFallback = null;
        double bestFallbackSliverMetric = -1.0;
        string lastError = "SolidPlaneCut failed on all candidates.";

        foreach (CutCandidate cand in allCandidates)
        {
            var swCut = Stopwatch.StartNew();
            SolidPlaneCut cut;
            bool ok;
            try
            {
                cut = new SolidPlaneCut(cutInput, cand.Origin, cand.Normal) { ComputeRemoved = true };
                ok = cut.Compute();
            }
            catch (Exception ex)
            {
                lastError = $"SolidPlaneCut threw {ex.GetType().Name}: {ex.Message}";
                continue;
            }
            swCut.Stop();

            if (!ok || cut.Status != SolidPlaneCut.CutStatus.Success ||
                cut.Kept == null || cut.Removed == null ||
                cut.KeptKind == SolidPlaneCut.HalfKind.Empty ||
                cut.RemovedKind == SolidPlaneCut.HalfKind.Empty)
            {
                lastError = $"SolidPlaneCut returned {cut.Status} (Kept={cut.KeptKind}, Removed={cut.RemovedKind}): {cut.Error}";
                continue;
            }

            // Independently verify cleanliness of both halves.
            CleanlinessCheckResult cleanK = MeshCleanlinessOracle.Check(cut.Kept, checkSelfIntersections: true);
            CleanlinessCheckResult cleanR = MeshCleanlinessOracle.Check(cut.Removed, checkSelfIntersections: true);
            if (!cleanK.Clean || !cleanR.Clean)
            {
                lastError = $"SolidPlaneCut returned Success but a half failed cleanliness check (Kept='{cleanK.Reason}', Removed='{cleanR.Reason}').";
                continue;
            }

            // Explicit workaround for SolidPlaneCut non-conformal / non-planar cuts:
            // SolidPlaneCut computes Kept (+n) and Removed (-n) separately via MeshPlaneCut, which can leave cut-face vertices
            // ~1-2 ULP apart between halves or ~1 ULP off even an axis-aligned cut plane, breaking ExactMeshBoolean.Union.
            (DMesh3 conformedKept, DMesh3 conformedRemoved, int snappedVerts) =
                TryConformCutFaceVertices(cut.Kept, cut.Removed, cand.Origin, cand.Normal);

            // Check that no disconnected physical solid in either half is a thin sliver.
            double minExtent = Math.Min(
                MinPhysicalExtentAlong(conformedKept, cand.Normal),
                MinPhysicalExtentAlong(conformedRemoved, cand.Normal));
            double minVolShare = Math.Min(
                MinPhysicalVolumeShare(conformedKept, parentVolume),
                MinPhysicalVolumeShare(conformedRemoved, parentVolume));

            double sliverFloor = Math.Min(Math.Max(2.0 * options.MinWall, options.AddPins ? options.PinLength + options.Clearance : 2.0 * options.MinWall), 0.15 * cand.MinHalfExtent);
            var exec = new CutExecution(
                true, "", null, cand.Origin, cand.Normal,
                conformedKept, conformedRemoved, cut.IsExact, cand.CrossSectionArea, swCut.Elapsed.TotalMilliseconds, snappedVerts);

            if (minExtent >= sliverFloor && minVolShare >= 1e-4)
                return exec;

            double metric = minExtent * Math.Sqrt(Math.Max(0, minVolShare));
            if (metric > bestFallbackSliverMetric)
            {
                bestFallbackSliverMetric = metric;
                sliverFallback = exec;
            }
        }

        if (sliverFallback != null)
            return sliverFallback;

        return new CutExecution(false, lastError, "SolidPlaneCut.Compute", Vector3d.Zero, Vector3d.AxisX, null, null, false, 0, 0);
    }

    private static List<CutCandidate> ScoreAxisCandidates(
        DMesh3 piece,
        Vector3d normal,
        double axisLimit,
        double minPieceThickness,
        SplitOptions options)
    {
        Vector3d u = normal.Normalized;
        double tMin = double.PositiveInfinity, tMax = double.NegativeInfinity;
        Vector3d centroidSum = Vector3d.Zero;
        int vCount = 0;
        foreach (int vid in piece.VertexIndices())
        {
            Vector3d v = piece.GetVertex(vid);
            double t = v.Dot(u);
            if (t < tMin) tMin = t;
            if (t > tMax) tMax = t;
            centroidSum += v;
            vCount++;
        }
        double len = tMax - tMin;
        if (len <= 1e-9 || vCount == 0)
            return [];

        Vector3d center = centroidSum / vCount;
        int k = Math.Max(2, (int)Math.Ceiling(len / Math.Max(1e-6, axisLimit)));
        int kLeft = k / 2;
        int kRight = k - kLeft;
        double tIdeal = tMin + len * ((double)kLeft / k);

        double minPiece = Math.Min(minPieceThickness, 0.30 * len);
        double tLo = Math.Max(tMin + minPiece, tMax - kRight * axisLimit);
        double tHi = Math.Min(tMax - minPiece, tMin + kLeft * axisLimit);

        // Keep a small search window around tIdeal without forcing an extra cut.
        if (tLo > tHi)
        {
            double halfSpan = Math.Min(0.15 * len, Math.Max(0, tIdeal - tMin - minPiece));
            tLo = Math.Max(tMin + 0.15 * len, tIdeal - halfSpan);
            tHi = Math.Min(tMax - 0.15 * len, tIdeal + halfSpan);
        }

        var offsets = new List<double>(CandidateSamples);
        if (tHi - tLo <= 1e-6 * len)
        {
            offsets.Add(tIdeal);
        }
        else
        {
            for (int i = 0; i < CandidateSamples; i++)
            {
                double alpha = (double)i / (CandidateSamples - 1);
                offsets.Add(tLo + alpha * (tHi - tLo));
            }
            // Ensure exact midpoint/ideal is included.
            offsets.Add(tIdeal);
        }

        // Precompute vertex projections for fast grazing detection and triangle bounds along u.
        var vProj = new double[piece.MaxVertexID];
        foreach (int vid in piece.VertexIndices())
            vProj[vid] = piece.GetVertex(vid).Dot(u);

        var triSpans = new List<(double a, double b, double c, Vector3d va, Vector3d vb, Vector3d vc)>(piece.TriangleCount);
        foreach (int tid in piece.TriangleIndices())
        {
            Index3i t = piece.GetTriangle(tid);
            triSpans.Add((vProj[t.a], vProj[t.b], vProj[t.c], piece.GetVertex(t.a), piece.GetVertex(t.b), piece.GetVertex(t.c)));
        }

        // Orthonormal basis on the cut plane for cross-section thickness estimation.
        Vector3d basisX = Math.Abs(u.x) < 0.9 ? Vector3d.AxisX.Cross(u).Normalized : Vector3d.AxisY.Cross(u).Normalized;
        Vector3d basisY = u.Cross(basisX).Normalized;
        double minCrossWidth = options.AddPins ? 2.0 * (options.MinPinRadius + options.Clearance + options.PinWallMargin) : 2.0 * options.MinWall;

        var results = new List<CutCandidate>(offsets.Count);
        double grazeTol = 1e-4 * len;
        foreach (double t in offsets)
        {
            Vector3d origin = center + (t - center.Dot(u)) * u;
            int grazingVerts = 0;
            foreach (int vid in piece.VertexIndices())
            {
                if (Math.Abs(vProj[vid] - t) <= grazeTol)
                    grazingVerts++;
            }

            // Compute fast cross-section segments by intersecting triangles with plane p.u = t.
            double xMin = double.PositiveInfinity, xMax = double.NegativeInfinity;
            double yMin = double.PositiveInfinity, yMax = double.NegativeInfinity;
            double segLenSum = 0;
            double signedArea2 = 0;
            int hitCount = 0;

            foreach (var tri in triSpans)
            {
                double da = tri.a - t, db = tri.b - t, dc = tri.c - t;
                if ((da > 0 && db > 0 && dc > 0) || (da < 0 && db < 0 && dc < 0))
                    continue;
                if (Math.Abs(da) <= 1e-12 && Math.Abs(db) <= 1e-12 && Math.Abs(dc) <= 1e-12)
                {
                    // Coplanar face on candidate plane: strong grazing penalty.
                    grazingVerts += 10;
                    continue;
                }

                Vector3d p0 = Vector3d.Zero, p1 = Vector3d.Zero;
                int found = 0;
                void CheckEdge(Vector3d v1, double d1, Vector3d v2, double d2)
                {
                    if ((d1 <= 0 && d2 > 0) || (d2 <= 0 && d1 > 0))
                    {
                        double frac = d1 / (d1 - d2);
                        Vector3d p = v1 + frac * (v2 - v1);
                        if (found == 0) p0 = p;
                        else if (found == 1) p1 = p;
                        found++;
                    }
                }
                CheckEdge(tri.va, da, tri.vb, db);
                CheckEdge(tri.vb, db, tri.vc, dc);
                CheckEdge(tri.vc, dc, tri.va, da);

                if (found == 2)
                {
                    hitCount++;
                    double x0 = (p0 - origin).Dot(basisX), y0 = (p0 - origin).Dot(basisY);
                    double x1 = (p1 - origin).Dot(basisX), y1 = (p1 - origin).Dot(basisY);
                    if (x0 < xMin) xMin = x0; if (x0 > xMax) xMax = x0;
                    if (y0 < yMin) yMin = y0; if (y0 > yMax) yMax = y0;
                    if (x1 < xMin) xMin = x1; if (x1 > xMax) xMax = x1;
                    if (y1 < yMin) yMin = y1; if (y1 > yMax) yMax = y1;
                    double dx = x1 - x0, dy = y1 - y0;
                    segLenSum += Math.Sqrt(dx * dx + dy * dy);
                    signedArea2 += x0 * y1 - x1 * y0;
                }
            }

            if (hitCount < 3) continue;

            double csWidth = Math.Max(0, xMax - xMin);
            double csHeight = Math.Max(0, yMax - yMin);
            double csMinSpan = Math.Min(csWidth, csHeight);
            double csBoxArea = csWidth * csHeight;
            double csAreaEst = Math.Max(0.5 * Math.Abs(signedArea2), Math.Min(csBoxArea, 0.25 * segLenSum * csMinSpan));

            double balancePenalty = Math.Abs(t - tIdeal) / Math.Max(1e-9, len);
            double grazePenalty = (double)grazingVerts / Math.Max(1, vCount);
            double narrowPenalty = csMinSpan < minCrossWidth ? 5.0 * (1.0 - csMinSpan / Math.Max(1e-9, minCrossWidth)) : 0.0;
            double areaTerm = csAreaEst / Math.Max(1e-9, len * len);

            // Lower score is better: balanced cuts, no grazing faces, wide enough for pins, modest seam area.
            double score = 1.5 * balancePenalty + 4.0 * grazePenalty + narrowPenalty + 0.5 * areaTerm;
            double minHalf = Math.Min(t - tMin, tMax - t);
            results.Add(new CutCandidate(origin, u, t, score, csAreaEst, minHalf));
        }

        return results;
    }

    /// <summary>
    /// Splits a closed solid mesh into physically separate solids, keeping any negative-volume enclosed cavity shells
    /// attached to their enclosing positive-volume shell without dropping small valid components.
    /// </summary>
    public static List<DMesh3> SplitPhysicalSolids(DMesh3 mesh)
    {
        var cc = new MeshConnectedComponents(mesh);
        cc.FindConnectedT();
        if (cc.Count <= 1)
            return [new DMesh3(mesh, bCompact: true)];

        var positives = new List<(double volume, int[] tris)>();
        var negatives = new List<(double volume, int[] tris)>();
        foreach (MeshConnectedComponents.Component comp in cc)
        {
            Vector3d o = mesh.GetTriVertex(comp.Indices[0], 0);
            double v6 = 0;
            foreach (int tid in comp.Indices)
                v6 += (mesh.GetTriVertex(tid, 0) - o).Dot(Vector3d.Cross(mesh.GetTriVertex(tid, 1) - o, mesh.GetTriVertex(tid, 2) - o));
            double vol = v6 / 6.0;
            if (vol >= 0)
                positives.Add((vol, comp.Indices));
            else
                negatives.Add((vol, comp.Indices));
        }

        positives.Sort((a, b) => b.volume.CompareTo(a.volume));
        if (positives.Count <= 1)
            return [new DMesh3(mesh, bCompact: true)];

        // Build each positive outer shell and attach any negative cavity contained inside it.
        var outerMeshes = positives.Select(p => ExtractSubmesh(mesh, p.tris)).ToList();
        var outerTrees = outerMeshes.Select(m => new DMeshAABBTree3(m, autoBuild: true)).ToList();
        var groupedTris = positives.Select(p => new List<int>(p.tris)).ToList();

        foreach (var neg in negatives)
        {
            Vector3d probe = mesh.GetTriCentroid(neg.tris[0]);
            int bestOwner = -1;
            double bestOwnerVol = double.PositiveInfinity;
            for (int i = 0; i < outerMeshes.Count; i++)
            {
                if (!outerMeshes[i].CachedBounds.Contains(probe)) continue;
                if (outerTrees[i].IsInside(probe) && positives[i].volume < bestOwnerVol)
                {
                    bestOwnerVol = positives[i].volume;
                    bestOwner = i;
                }
            }
            if (bestOwner >= 0)
                groupedTris[bestOwner].AddRange(neg.tris);
        }

        var result = new List<DMesh3>(groupedTris.Count);
        foreach (List<int> tris in groupedTris)
            result.Add(ExtractSubmesh(mesh, tris));
        return result;
    }

    public static DMesh3 ExtractSubmesh(DMesh3 source, IEnumerable<int> triangleIds)
    {
        var sub = new DMesh3(MeshComponents.None);
        if (source.HasTriangleGroups)
            sub.EnableTriangleGroups(0);

        var vertMap = new Dictionary<int, int>();
        foreach (int tid in triangleIds)
        {
            Index3i t = source.GetTriangle(tid);
            int MapV(int oldVid)
            {
                if (!vertMap.TryGetValue(oldVid, out int newVid))
                {
                    newVid = sub.AppendVertex(source.GetVertex(oldVid));
                    vertMap[oldVid] = newVid;
                }
                return newVid;
            }
            int gid = source.HasTriangleGroups ? source.GetTriangleGroup(tid) : 0;
            sub.AppendTriangle(MapV(t.a), MapV(t.b), MapV(t.c), gid);
        }
        return sub;
    }

    private static double MinPhysicalExtentAlong(DMesh3 mesh, Vector3d axis)
    {
        double minExt = double.PositiveInfinity;
        foreach (DMesh3 part in SplitPhysicalSolids(mesh))
        {
            double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
            foreach (int vid in part.VertexIndices())
            {
                double p = part.GetVertex(vid).Dot(axis);
                if (p < lo) lo = p;
                if (p > hi) hi = p;
            }
            minExt = Math.Min(minExt, Math.Max(0, hi - lo));
        }
        return double.IsFinite(minExt) ? minExt : 0;
    }

    private static double MinPhysicalVolumeShare(DMesh3 mesh, double parentVolume)
    {
        if (parentVolume <= 0) return 0;
        double minShare = double.PositiveInfinity;
        foreach (DMesh3 part in SplitPhysicalSolids(mesh))
        {
            double v = Math.Abs(MeshMeasurements.VolumeArea(part, part.TriangleIndices(), part.GetVertex).x);
            minShare = Math.Min(minShare, v / parentVolume);
        }
        return double.IsFinite(minShare) ? minShare : 0;
    }

    private static (DMesh3 Kept, DMesh3 Removed, int SnappedCount) TryConformCutFaceVertices(
        DMesh3 kept, DMesh3 removed, Vector3d planeOrigin, Vector3d planeNormal)
    {
        double diag = Math.Max(1e-6, Math.Max(kept.GetBounds().DiagonalLength, removed.GetBounds().DiagonalLength));
        double planeTol = 1e-6 * diag;
        double snapTol = 1e-10 * diag;
        double snapTolSq = snapTol * snapTol;

        // 1. For axis-aligned cut planes, clamp 1-ULP off-plane jitter on BOTH Kept and Removed to exact planeCoord,
        //    so recursive child cuts on Kept and Removed stay strictly coplanar and cancel cleanly in ExactMeshBoolean.Union.
        int axisIdx = -1;
        double planeCoord = 0;
        if (Math.Abs(Math.Abs(planeNormal.x) - 1.0) <= 1e-12 && Math.Abs(planeNormal.y) <= 1e-12 && Math.Abs(planeNormal.z) <= 1e-12)
        { axisIdx = 0; planeCoord = planeOrigin.x; }
        else if (Math.Abs(Math.Abs(planeNormal.y) - 1.0) <= 1e-12 && Math.Abs(planeNormal.x) <= 1e-12 && Math.Abs(planeNormal.z) <= 1e-12)
        { axisIdx = 1; planeCoord = planeOrigin.y; }
        else if (Math.Abs(Math.Abs(planeNormal.z) - 1.0) <= 1e-12 && Math.Abs(planeNormal.x) <= 1e-12 && Math.Abs(planeNormal.y) <= 1e-12)
        { axisIdx = 2; planeCoord = planeOrigin.z; }

        DMesh3 outKept = kept;
        DMesh3 outRemoved = removed;
        int totalSnapped = 0;

        if (axisIdx >= 0)
        {
            var clampedK = ClampAxisCutPlane(kept, axisIdx, planeCoord, snapTol, out int ck);
            var clampedR = ClampAxisCutPlane(removed, axisIdx, planeCoord, snapTol, out int cr);
            if (ck > 0 && MeshCleanlinessOracle.Check(clampedK, checkSelfIntersections: true).Clean)
            {
                outKept = clampedK;
                totalSnapped += ck;
            }
            if (cr > 0 && MeshCleanlinessOracle.Check(clampedR, checkSelfIntersections: true).Clean)
            {
                outRemoved = clampedR;
                totalSnapped += cr;
            }
        }

        // 2. Snap any cut-face vertices on Removed that still differ by (0, snapTol] from Kept's cut-face vertices.
        var keptCutVerts = new List<Vector3d>();
        foreach (int vid in outKept.VertexIndices())
        {
            Vector3d v = outKept.GetVertex(vid);
            if (Math.Abs((v - planeOrigin).Dot(planeNormal)) <= planeTol)
                keptCutVerts.Add(v);
        }
        if (keptCutVerts.Count > 0)
        {
            var copy = new DMesh3(outRemoved, bCompact: true);
            int snapped = 0;
            foreach (int vid in copy.VertexIndices())
            {
                Vector3d v = copy.GetVertex(vid);
                if (Math.Abs((v - planeOrigin).Dot(planeNormal)) > planeTol)
                    continue;
                double bestD2 = double.PositiveInfinity;
                Vector3d bestV = v;
                for (int i = 0; i < keptCutVerts.Count; i++)
                {
                    double d2 = v.DistanceSquared(keptCutVerts[i]);
                    if (d2 < bestD2)
                    {
                        bestD2 = d2;
                        bestV = keptCutVerts[i];
                    }
                }
                if (bestD2 > 0 && bestD2 <= snapTolSq)
                {
                    copy.SetVertex(vid, bestV);
                    snapped++;
                }
            }
            if (snapped > 0 && MeshCleanlinessOracle.Check(copy, checkSelfIntersections: true).Clean)
            {
                outRemoved = copy;
                totalSnapped += snapped;
            }
        }

        return (outKept, outRemoved, totalSnapped);
    }

    private static DMesh3 ClampAxisCutPlane(DMesh3 mesh, int axisIdx, double planeCoord, double snapTol, out int clampedCount)
    {
        clampedCount = 0;
        var copy = new DMesh3(mesh, bCompact: true);
        foreach (int vid in copy.VertexIndices())
        {
            Vector3d v = copy.GetVertex(vid);
            double c = axisIdx == 0 ? v.x : (axisIdx == 1 ? v.y : v.z);
            double diff = Math.Abs(c - planeCoord);
            if (diff > 0 && diff <= snapTol)
            {
                if (axisIdx == 0) v.x = planeCoord;
                else if (axisIdx == 1) v.y = planeCoord;
                else v.z = planeCoord;
                copy.SetVertex(vid, v);
                clampedCount++;
            }
        }
        return copy;
    }
}
