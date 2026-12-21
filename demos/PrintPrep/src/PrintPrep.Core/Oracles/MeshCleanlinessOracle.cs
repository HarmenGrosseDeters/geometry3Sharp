using g3;
using gs;

namespace PrintPrep.Core.Oracles;

public sealed record CleanlinessCheckResult(bool Clean, string Reason);

/// <summary>
/// Combines independent finiteness, closed 2-manifold, and orientation checks with MeshRobustRepair.NotCleanReason.
/// </summary>
public static class MeshCleanlinessOracle
{
    public static CleanlinessCheckResult Check(DMesh3 mesh, bool checkSelfIntersections = true)
    {
        if (mesh.TriangleCount == 0)
            return new CleanlinessCheckResult(false, "empty");

        foreach (int vid in mesh.VertexIndices())
        {
            Vector3d v = mesh.GetVertex(vid);
            if (!double.IsFinite(v.x) || !double.IsFinite(v.y) || !double.IsFinite(v.z))
                return new CleanlinessCheckResult(false, "non-finite vertex");
        }

        var edgeDirs = new Dictionary<(int, int), int>(mesh.EdgeCount * 2);
        foreach (int tid in mesh.TriangleIndices())
        {
            Index3i t = mesh.GetTriangle(tid);
            AddHalfEdge(edgeDirs, t.a, t.b);
            AddHalfEdge(edgeDirs, t.b, t.c);
            AddHalfEdge(edgeDirs, t.c, t.a);
        }

        foreach (var kv in edgeDirs)
        {
            var rev = (kv.Key.Item2, kv.Key.Item1);
            int revCount = edgeDirs.TryGetValue(rev, out int rc) ? rc : 0;
            if (kv.Value != 1 || revCount != 1)
                return new CleanlinessCheckResult(false, "not closed or inconsistent orientation/manifoldness");
        }

        string reason = MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections);
        return string.IsNullOrEmpty(reason)
            ? new CleanlinessCheckResult(true, "")
            : new CleanlinessCheckResult(false, reason);
    }

    private static void AddHalfEdge(Dictionary<(int, int), int> counts, int u, int v)
    {
        var key = (u, v);
        counts[key] = counts.TryGetValue(key, out int c) ? c + 1 : 1;
    }

    /// <summary>
    /// Computes the minimum Euclidean distance from every vertex and triangle centroid of <paramref name="inner"/>
    /// to the surface of <paramref name="outer"/> using a spatial AABB tree.
    /// </summary>
    public static double ComputeMinDistanceToOuter(DMesh3 inner, DMesh3 outer)
    {
        var tree = new DMeshAABBTree3(outer, true);
        double minDistSq = double.PositiveInfinity;

        foreach (int vid in inner.VertexIndices())
        {
            Vector3d p = inner.GetVertex(vid);
            double d2;
            tree.FindNearestTriangle(p, out d2);
            if (d2 < minDistSq)
                minDistSq = d2;
        }

        foreach (int tid in inner.TriangleIndices())
        {
            Vector3d c = inner.GetTriCentroid(tid);
            double d2;
            tree.FindNearestTriangle(c, out d2);
            if (d2 < minDistSq)
                minDistSq = d2;
        }

        return Math.Sqrt(minDistSq);
    }

    /// <summary>
    /// Counts surface area of triangles whose outward normal points strictly inside the overhang cone.
    /// </summary>
    public static double ComputeOverhangArea(DMesh3 mesh, double maxOverhangDeg)
    {
        double threshold = -Math.Cos(maxOverhangDeg * Math.PI / 180.0);
        double overhangArea = 0.0;
        foreach (int tid in mesh.TriangleIndices())
        {
            Vector3d n = mesh.GetTriNormal(tid);
            if (n.z < threshold)
                overhangArea += mesh.GetTriArea(tid);
        }
        return overhangArea;
    }
}
