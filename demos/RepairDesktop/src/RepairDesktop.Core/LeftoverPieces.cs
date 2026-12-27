using g3;

namespace RepairDesktop.Core;

/// <summary>Two checks that the counts of the library do not cover: open pieces of the file that are gone as a whole, and places of the result without thickness.</summary>
public static class LeftoverPieces
{
    /// <summary>Two sides of the surface closer than this times the diagonal of the mesh have no thickness between them.</summary>
    public const double FlatDistanceFactor = 1e-9;

    /// <summary>Less flat area than this share of the surface is not counted: large scans have single narrow folds far below anything printable.</summary>
    public const double FlatAreaShare = 1e-6;

    /// <summary>
    /// Connected pieces of the input that have open edges and whose triangles are all in lostTriangles. Corners at the same position count as one,
    /// so a file that stores every triangle with its own corners is read as the bodies it shows.
    /// </summary>
    public static int CountLostOpenPieces(DMesh3 input, IReadOnlyCollection<int> lostTriangles)
    {
        if (lostTriangles.Count == 0)
            return 0;

        var idOfPosition = new Dictionary<Vector3d, int>(input.VertexCount);
        var corner = new int[input.MaxVertexID];
        foreach (int vid in input.VertexIndices())
        {
            Vector3d p = input.GetVertex(vid);
            if (!idOfPosition.TryGetValue(p, out int id))
                idOfPosition.Add(p, id = idOfPosition.Count);
            corner[vid] = id;
        }

        var parent = new int[idOfPosition.Count];
        for (int i = 0; i < parent.Length; ++i)
            parent[i] = i;
        int Root(int i)
        {
            while (parent[i] != i)
                i = parent[i] = parent[parent[i]];
            return i;
        }

        var edgeUses = new Dictionary<(int, int), int>(input.EdgeCount);
        foreach (int tid in input.TriangleIndices())
        {
            Index3i t = input.GetTriangle(tid);
            for (int j = 0; j < 3; ++j)
            {
                int a = corner[t[j]], b = corner[t[(j + 1) % 3]];
                parent[Root(a)] = Root(b);
                if (a == b)
                    continue;
                var key = (Math.Min(a, b), Math.Max(a, b));
                edgeUses[key] = edgeUses.GetValueOrDefault(key) + 1;
            }
        }

        var open = new HashSet<int>();
        foreach (var (edge, uses) in edgeUses)
        {
            if (uses == 1)
                open.Add(Root(edge.Item1));
        }
        var lost = new HashSet<int>(lostTriangles);
        foreach (int tid in input.TriangleIndices())
        {
            if (!lost.Contains(tid))
                open.Remove(Root(corner[input.GetTriangle(tid).a]));
        }
        return open.Count;
    }

    /// <summary>
    /// Triangles of the result with the opposite side of the surface directly behind them: a flat body, or a flat fin on a solid. Such places cannot be printed.
    /// 0 when their area together is at most FlatAreaShare of the surface.
    /// </summary>
    public static int CountFlatTriangles(DMesh3 result)
    {
        double near = FlatDistanceFactor * result.CachedBounds.DiagonalLength;
        if (!(near > 0) || !double.IsFinite(near))
            return 0;
        var normals = new Vector3d[result.MaxTriangleID];
        foreach (int tid in result.TriangleIndices())
            normals[tid] = result.GetTriNormal(tid);
        // Only triangles that face the other way: the neighbours of a narrow triangle are no opposite side. (The rays are cast on all cores, so each thread has its own normal to compare with.)
        using var normal = new ThreadLocal<Vector3d>();
        var tree = new DMeshAABBTree3(result, true) { TriangleFilterF = tid => normals[tid].Dot(normal.Value) < -0.99 };
        var isFlat = new bool[normals.Length];
        Parallel.For(0, normals.Length, tid =>
        {
            Vector3d n = normals[tid];
            if (!result.IsTriangle(tid) || n.LengthSquared < 0.5)
                return;     // no area, so no direction
            normal.Value = n;
            // Rounding may put the opposite side a little in front: the ray starts there.
            var ray = new Ray3d(result.GetTriCentroid(tid) + near * n, -n, true);
            isFlat[tid] = tree.FindNearestHitTriangle(ray, 2 * near) != DMesh3.InvalidID;
        });
        int flat = 0;
        double flatArea = 0, area = 0;
        foreach (int tid in result.TriangleIndices())
        {
            double triArea = result.GetTriArea(tid);
            area += triArea;
            if (isFlat[tid])
            {
                flat++;
                flatArea += triArea;
            }
        }
        return flatArea > FlatAreaShare * area ? flat : 0;
    }
}
