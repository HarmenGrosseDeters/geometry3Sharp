using System.Diagnostics;
using g3;
using gs;

namespace RepairDesktop.Core;

/// <summary>
/// Collects defect counts and element IDs strictly from existing library checks
/// (no custom geometry predicates or repairs).
/// </summary>
public static class MeshInspector
{
    public static DefectReport Inspect(
        DMesh3 mesh,
        bool checkSelfIntersections = true,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        var sw = Stopwatch.StartNew();

        if (mesh.TriangleCount == 0)
        {
            sw.Stop();
            return new DefectReport(
                mesh.VertexCount, 0, mesh.EdgeCount,
                MeshRobustRepair.Defects.Empty,
                MeshRobustRepair.DescribeDefects(MeshRobustRepair.Defects.Empty),
                0, [], 0, 0, 0, [], [], 0, false, [],
                checkSelfIntersections, sw.Elapsed.TotalSeconds);
        }

        cancellationToken.ThrowIfCancellationRequested();

        // Topology queries on DMesh3 directly.
        var openEdges = new List<Index2i>();
        foreach (int eid in mesh.EdgeIndices())
        {
            if (mesh.IsBoundaryEdge(eid))
                openEdges.Add(mesh.GetEdgeV(eid));
        }

        int bowtieCount = 0;
        foreach (int vid in mesh.VertexIndices())
        {
            if (mesh.IsBowtieVertex(vid))
                bowtieCount++;
        }

        cancellationToken.ThrowIfCancellationRequested();

        int inconsistentEdges = MeshRepairMetrics.InconsistentlyOrientedEdges(mesh);

        // Library flag report (uses nonzero winding rule for InsideOutComponents).
        // Defer self-intersection check so SelfIntersectionPairs runs at most once below.
        MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(mesh, checkSelfIntersections: false);

        cancellationToken.ThrowIfCancellationRequested();

        // Public triangle-level inverted component lookup uses parity rule, which can differ
        // from FindDefects' nonzero rule on outward-in-outward nested shells.
        List<int[]> inverted = MeshPostRepairCleanup.FindInvertedComponents(mesh);
        var invertedTris = new List<int>();
        foreach (int[] comp in inverted)
            invertedTris.AddRange(comp);
        bool nonZeroFlag = (defects & MeshRobustRepair.Defects.InsideOutComponents) != 0;
        bool parityDiffers = (inverted.Count > 0) != nonZeroFlag;

        cancellationToken.ThrowIfCancellationRequested();

        List<Index2i> crossingPairs = [];
        List<int> crossingTris = [];
        if (checkSelfIntersections)
        {
            crossingPairs = MeshRepairMetrics.SelfIntersectionPairs(mesh);
            if (crossingPairs.Count > 0)
                defects |= MeshRobustRepair.Defects.SelfIntersections;
            var triSet = new SortedSet<int>();
            foreach (Index2i pair in crossingPairs)
            {
                triSet.Add(pair.a);
                triSet.Add(pair.b);
            }
            crossingTris = new List<int>(triSet);
        }

        string summary = MeshRobustRepair.DescribeDefects(defects);

        sw.Stop();
        return new DefectReport(
            mesh.VertexCount,
            mesh.TriangleCount,
            mesh.EdgeCount,
            defects,
            summary,
            openEdges.Count,
            openEdges,
            bowtieCount,
            inconsistentEdges,
            crossingPairs.Count,
            crossingPairs,
            crossingTris,
            inverted.Count,
            parityDiffers,
            invertedTris,
            checkSelfIntersections,
            sw.Elapsed.TotalSeconds);
    }
}
