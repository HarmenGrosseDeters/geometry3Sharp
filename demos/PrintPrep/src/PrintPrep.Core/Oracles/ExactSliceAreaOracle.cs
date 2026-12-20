using g3;

namespace PrintPrep.Core.Oracles;

public sealed record ExactSliceAreaResult(
    BigRational ExactArea,
    bool IsGrazing,
    int CrossingTriangles,
    int OnPlaneVertices,
    int CoplanarTriangles);

/// <summary>
/// Independent exact cross-section area oracle for a horizontal plane z = zPlane.
/// Uses exact BigRational vertex classification, edge interpolation, and Green's theorem.
/// Shares zero code with MeshPlaneCut.
/// </summary>
public static class ExactSliceAreaOracle
{
    public static ExactSliceAreaResult ComputeHorizontalSliceArea(DMesh3 mesh, double zPlane)
    {
        BigRational zp = BigRational.FromDouble(zPlane);
        int onPlaneVertices = 0;
        var signs = new Dictionary<int, int>(mesh.VertexCount);

        // IEEE-754 comparison between two finite binary64 values is mathematically exact.
        foreach (int vid in mesh.VertexIndices())
        {
            double zv = mesh.GetVertex(vid).z;
            int s = zv < zPlane ? -1 : (zv > zPlane ? 1 : 0);
            if (s == 0)
                onPlaneVertices++;
            signs[vid] = s;
        }

        int coplanar = 0;
        int crossing = 0;
        BigRational area2 = BigRational.Zero;

        foreach (int tid in mesh.TriangleIndices())
        {
            Index3i t = mesh.GetTriangle(tid);
            int s0 = signs[t.a], s1 = signs[t.b], s2 = signs[t.c];

            if (s0 == 0 && s1 == 0 && s2 == 0)
            {
                coplanar++;
                continue;
            }

            // Skip triangles strictly on one side or only touching the plane.
            bool hasPos = s0 > 0 || s1 > 0 || s2 > 0;
            bool hasNeg = s0 < 0 || s1 < 0 || s2 < 0;
            if (!hasPos || !hasNeg)
                continue;

            crossing++;

            // Reorder cyclically so vertex 'va' is the lone vertex on its side (if non-grazing).
            int va, vb, vc, sa;
            if (s0 != 0 && s0 != s1 && s0 != s2)
            {
                va = t.a; vb = t.b; vc = t.c; sa = s0;
            }
            else if (s1 != 0 && s1 != s2 && s1 != s0)
            {
                va = t.b; vb = t.c; vc = t.a; sa = s1;
            }
            else if (s2 != 0 && s2 != s0 && s2 != s1)
            {
                va = t.c; vb = t.a; vc = t.b; sa = s2;
            }
            else
            {
                continue;
            }

            (BigRational x1, BigRational y1) = IntersectEdge(mesh, zp, va, vb);
            (BigRational x2, BigRational y2) = IntersectEdge(mesh, zp, va, vc);

            // Directed segment aligned so (+Z) x n_xy matches p_to - p_from (outer CCW, cavity CW).
            BigRational px1, py1, px2, py2;
            if (sa > 0)
            {
                px1 = x1; py1 = y1;
                px2 = x2; py2 = y2;
            }
            else
            {
                px1 = x2; py1 = y2;
                px2 = x1; py2 = y1;
            }

            area2 += px1 * py2 - px2 * py1;
        }

        bool isGrazing = onPlaneVertices > 0 || coplanar > 0;
        BigRational area = area2 / new BigRational(2, 1);
        return new ExactSliceAreaResult(area, isGrazing, crossing, onPlaneVertices, coplanar);
    }

    private static (BigRational x, BigRational y) IntersectEdge(
        DMesh3 mesh,
        BigRational zp,
        int vFrom,
        int vTo)
    {
        Vector3d p0 = mesh.GetVertex(vFrom);
        Vector3d p1 = mesh.GetVertex(vTo);
        BigRational z0 = BigRational.FromDouble(p0.z);
        BigRational z1 = BigRational.FromDouble(p1.z);
        BigRational t = (zp - z0) / (z1 - z0);

        BigRational x0 = BigRational.FromDouble(p0.x);
        BigRational y0 = BigRational.FromDouble(p0.y);
        BigRational x1 = BigRational.FromDouble(p1.x);
        BigRational y1 = BigRational.FromDouble(p1.y);
        return (x0 + t * (x1 - x0), y0 + t * (y1 - y0));
    }

    public static double ComputePolygonListSignedArea(IReadOnlyList<Polygon2d> rings)
    {
        BigRational total2 = BigRational.Zero;
        foreach (Polygon2d ring in rings)
            total2 += ComputeRingSignedArea2(ring);
        return (total2 / new BigRational(2, 1)).ToDouble();
    }

    public static BigRational ComputeRingSignedArea(Polygon2d ring)
    {
        return ComputeRingSignedArea2(ring) / new BigRational(2, 1);
    }

    public static BigRational ComputeRingSignedArea2(Polygon2d ring)
    {
        int n = ring.VertexCount;
        if (n < 3)
            return BigRational.Zero;

        BigRational sum = BigRational.Zero;
        for (int i = 0; i < n; i++)
        {
            Vector2d a = ring[i];
            Vector2d b = ring[(i + 1) % n];
            sum += BigRational.FromDouble(a.x) * BigRational.FromDouble(b.y)
                 - BigRational.FromDouble(b.x) * BigRational.FromDouble(a.y);
        }
        return sum;
    }
}
