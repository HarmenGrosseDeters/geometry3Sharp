using g3;

namespace PrintPrep.Core.Oracles;

public sealed record BitIdentityResult(bool Identical, string Reason);

/// <summary>
/// Checks exact 2^k scale invariance of sliced layer polygons via IEEE-754 bit comparison.
/// </summary>
public static class ScaleInvarianceOracle
{
    public static DMesh3 ScaleByPowerOfTwo(DMesh3 source, int k)
    {
        var copy = new DMesh3(source);
        if (k == 0)
            return copy;

        foreach (int vid in copy.VertexIndices())
        {
            Vector3d v = copy.GetVertex(vid);
            copy.SetVertex(vid, new Vector3d(
                Math.ScaleB(v.x, k),
                Math.ScaleB(v.y, k),
                Math.ScaleB(v.z, k)));
        }
        return copy;
    }

    public static BitIdentityResult CompareUnscaledRings(
        IReadOnlyList<Polygon2d> baseline,
        IReadOnlyList<Polygon2d> scaled,
        int k)
    {
        if (baseline.Count != scaled.Count)
            return new BitIdentityResult(false, $"Ring count mismatch at 2^{k}: baseline={baseline.Count}, scaled={scaled.Count}");

        for (int r = 0; r < baseline.Count; r++)
        {
            Polygon2d b = baseline[r];
            Polygon2d s = scaled[r];
            if (b.VertexCount != s.VertexCount)
                return new BitIdentityResult(false, $"Ring {r} vertex count mismatch at 2^{k}: baseline={b.VertexCount}, scaled={s.VertexCount}");

            for (int i = 0; i < b.VertexCount; i++)
            {
                double ux = Math.ScaleB(s[i].x, -k);
                double uy = Math.ScaleB(s[i].y, -k);
                long bx = BitConverter.DoubleToInt64Bits(b[i].x);
                long by = BitConverter.DoubleToInt64Bits(b[i].y);
                long sx = BitConverter.DoubleToInt64Bits(ux);
                long sy = BitConverter.DoubleToInt64Bits(uy);
                if (bx != sx || by != sy)
                {
                    return new BitIdentityResult(false,
                        $"Ring {r} vertex {i} bit mismatch at 2^{k}: baseline=({b[i].x:R}, {b[i].y:R}), unscaled=({ux:R}, {uy:R})");
                }
            }
        }

        return new BitIdentityResult(true, "");
    }
}
