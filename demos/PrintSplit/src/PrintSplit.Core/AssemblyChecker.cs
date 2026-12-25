using System.Diagnostics;
using g3;

namespace PrintSplit.Core;

public sealed record AssemblyCheckResult(
    bool Ok,
    string Message,
    string? FailingLibraryCall,
    IReadOnlyList<AssemblySweepRecord> Sweeps,
    double ElapsedMs);

/// <summary>
/// Step 5: verify assembly by moving each piece (and each cut-tree half) into its assembled position
/// along its pin direction using g3.MeshSweepCollision.
/// </summary>
public static class AssemblyChecker
{
    public static AssemblyCheckResult CheckAssembly(
        IReadOnlyList<DMesh3> pieces,
        CutTreeNode cutRoot,
        IReadOnlyList<PinPlacement> pins,
        SplitOptions options)
    {
        var sw = Stopwatch.StartNew();
        var records = new List<AssemblySweepRecord>();

        if (pieces.Count <= 1 || cutRoot.IsLeaf)
        {
            sw.Stop();
            return new AssemblyCheckResult(true, "Single piece; no assembly sweep needed.", null, records, sw.Elapsed.TotalMilliseconds);
        }

        // Precompute per-piece bounds in world frame.
        var bounds = new AxisAlignedBox3d[pieces.Count];
        double maxDiag = 1.0;
        for (int i = 0; i < pieces.Count; i++)
        {
            bounds[i] = pieces[i].GetBounds();
            maxDiag = Math.Max(maxDiag, bounds[i].DiagonalLength);
        }

        // Collect all cut nodes bottom-up so inner subassemblies are verified before outer cuts.
        var cutNodes = new List<CutTreeNode>();
        CollectCutsPostOrder(cutRoot, cutNodes);

        double stopGap = options.AddPins
            ? Math.Max(1e-4, 0.05 * options.Clearance)
            : Math.Max(1e-4, 1e-4 * maxDiag);

        foreach (CutTreeNode node in cutNodes)
        {
            if (node.CutId < 0) continue;

            var keptIds = new List<int>();
            foreach (CutTreeNode kc in node.KeptChildren) kc.CollectLeafIds(keptIds);
            var remIds = new List<int>();
            foreach (CutTreeNode rc in node.RemovedChildren) rc.CollectLeafIds(remIds);
            if (keptIds.Count == 0 || remIds.Count == 0) continue;

            Vector3d normal = node.PlaneNormal.Normalized; // Kept -> Removed
            Vector3d insertDir = -normal;                  // Removed moves along -normal onto Kept

            // Compute backoff distance so every Removed piece starts completely separated from every Kept piece.
            double maxKeptProj = double.NegativeInfinity;
            foreach (int ki in keptIds)
                maxKeptProj = Math.Max(maxKeptProj, MaxProjection(pieces[ki], normal));
            double minRemProj = double.PositiveInfinity;
            foreach (int ri in remIds)
                minRemProj = Math.Min(minRemProj, MinProjection(pieces[ri], normal));

            double overlapDepth = Math.Max(0.0, maxKeptProj - minRemProj);
            double maxPinOnCut = pins.Where(p => p.CutId == node.CutId).Select(p => p.PinLength).DefaultIfEmpty(options.PinLength).Max();
            double startBackoff = overlapDepth + Math.Max(maxPinOnCut, 5.0 * options.Clearance) + 1.0;

            foreach (int ki in keptIds)
            {
                DMesh3 stationary = pieces[ki];
                AxisAlignedBox3d statBox = bounds[ki];

                foreach (int ri in remIds)
                {
                    DMesh3 movingAssembled = pieces[ri];
                    AxisAlignedBox3d sweptBox = SweptBox(bounds[ri], startBackoff * normal, stopGap * normal);
                    if (!statBox.Intersects(sweptBox))
                        continue;

                    var swPair = Stopwatch.StartNew();
                    AssemblySweepRecord rec = SweepPair(
                        $"cut{node.CutId}_piece{ri}_into_piece{ki}",
                        node.CutId,
                        ki, ri,
                        stationary, movingAssembled,
                        normal, insertDir,
                        startBackoff, stopGap);
                    swPair.Stop();
                    rec = rec with { ElapsedMs = swPair.Elapsed.TotalMilliseconds };
                    records.Add(rec);

                    if (rec.Status != MeshSweepStatus.NoCollision)
                    {
                        sw.Stop();
                        return new AssemblyCheckResult(
                            false,
                            $"Assembly sweep failed for {rec.Label}: status={rec.Status}, toi={rec.EarliestTimeOfImpact:G6}, candidates={rec.CandidatePairs}.",
                            "MeshSweepCollision.Compute",
                            records,
                            sw.Elapsed.TotalMilliseconds);
                    }
                }
            }
        }

        sw.Stop();
        return new AssemblyCheckResult(true,
            $"All {records.Count} assembly sweep(s) passed collision-free along pin directions.",
            null, records, sw.Elapsed.TotalMilliseconds);
    }

    /// <summary>
    /// Runs MeshSweepCollision moving <paramref name="movingAssembled"/> from <c>+startBackoff * normal</c>
    /// to <c>+stopGap * normal</c> (moving along <paramref name="insertDir"/> = <c>-normal</c>) against stationary <paramref name="stationary"/>.
    /// </summary>
    public static AssemblySweepRecord SweepPair(
        string label,
        int cutId,
        int stationaryId,
        int movingId,
        DMesh3 stationary,
        DMesh3 movingAssembled,
        Vector3d normal,
        Vector3d insertDir,
        double startBackoff,
        double stopGap,
        double minSeparation = 0.0)
    {
        var sw = Stopwatch.StartNew();

        // MeshSweepCollision has no rigid-translation overload, so we allocate full vertex end-position arrays for both meshes.
        var endA = new Vector3d[stationary.MaxVertexID];
        foreach (int vid in stationary.VertexIndices())
            endA[vid] = stationary.GetVertex(vid);

        var movingStart = new DMesh3(movingAssembled, bCompact: true);
        Vector3d startShift = startBackoff * normal;
        Vector3d endShift = stopGap * normal;
        var endB = new Vector3d[movingStart.MaxVertexID];
        foreach (int vid in movingStart.VertexIndices())
        {
            Vector3d pAssembled = movingStart.GetVertex(vid);
            movingStart.SetVertex(vid, pAssembled + startShift);
            endB[vid] = pAssembled + endShift;
        }

        var sweep = new MeshSweepCollision(stationary, endA, movingStart, endB)
        {
            Parallel = true,
            CollectAll = false,
            SolidParts = true,
            ExactCertification = minSeparation == 0.0
        };
        sweep.Options.MinSeparation = minSeparation;

        MeshSweepStatus status = sweep.Compute();
        sw.Stop();

        return new AssemblySweepRecord(
            label, cutId,
            [stationaryId], [movingId],
            insertDir, startBackoff, stopGap,
            status, sweep.EarliestTimeOfImpact, sweep.CandidatePairCount,
            sw.Elapsed.TotalMilliseconds);
    }

    private static void CollectCutsPostOrder(CutTreeNode node, List<CutTreeNode> output)
    {
        if (node.IsLeaf) return;
        foreach (CutTreeNode c in node.KeptChildren) CollectCutsPostOrder(c, output);
        foreach (CutTreeNode c in node.RemovedChildren) CollectCutsPostOrder(c, output);
        output.Add(node);
    }

    private static double MaxProjection(DMesh3 mesh, Vector3d axis)
    {
        double m = double.NegativeInfinity;
        foreach (int vid in mesh.VertexIndices())
        {
            double p = mesh.GetVertex(vid).Dot(axis);
            if (p > m) m = p;
        }
        return m;
    }

    private static double MinProjection(DMesh3 mesh, Vector3d axis)
    {
        double m = double.PositiveInfinity;
        foreach (int vid in mesh.VertexIndices())
        {
            double p = mesh.GetVertex(vid).Dot(axis);
            if (p < m) m = p;
        }
        return m;
    }

    private static AxisAlignedBox3d SweptBox(AxisAlignedBox3d baseBox, Vector3d shift0, Vector3d shift1)
    {
        var b = new AxisAlignedBox3d(baseBox.Min + shift0, baseBox.Max + shift0);
        b.Contain(baseBox.Min + shift1);
        b.Contain(baseBox.Max + shift1);
        return b;
    }
}
