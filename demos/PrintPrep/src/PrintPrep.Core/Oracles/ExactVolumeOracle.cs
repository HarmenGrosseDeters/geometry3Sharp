using System.Numerics;
using g3;

namespace PrintPrep.Core.Oracles;

/// <summary>
/// Independent exact signed-volume oracle for a closed oriented triangle mesh.
/// Computes sum(det(a, b, c)) / 6 exactly in BigInteger over IEEE-754 binary64 coordinates.
/// </summary>
public static class ExactVolumeOracle
{
    public static BigRational ComputeSignedVolume(DMesh3 mesh)
    {
        if (mesh.TriangleCount == 0)
            return BigRational.Zero;

        int minExp = int.MaxValue;
        var coords = new Dictionary<int, (BigInteger xm, int xe, BigInteger ym, int ye, BigInteger zm, int ze)>(mesh.VertexCount);
        foreach (int vid in mesh.VertexIndices())
        {
            Vector3d v = mesh.GetVertex(vid);
            BigRational.DecomposeDouble(v.x, out BigInteger xm, out int xe);
            BigRational.DecomposeDouble(v.y, out BigInteger ym, out int ye);
            BigRational.DecomposeDouble(v.z, out BigInteger zm, out int ze);
            if (!xm.IsZero && xe < minExp) minExp = xe;
            if (!ym.IsZero && ye < minExp) minExp = ye;
            if (!zm.IsZero && ze < minExp) minExp = ze;
            coords[vid] = (xm, xe, ym, ye, zm, ze);
        }

        if (minExp == int.MaxValue)
            return BigRational.Zero;

        var scaled = new Dictionary<int, (BigInteger x, BigInteger y, BigInteger z)>(coords.Count);
        foreach (var kv in coords)
        {
            var c = kv.Value;
            BigInteger x = c.xm.IsZero ? BigInteger.Zero : c.xm << (c.xe - minExp);
            BigInteger y = c.ym.IsZero ? BigInteger.Zero : c.ym << (c.ye - minExp);
            BigInteger z = c.zm.IsZero ? BigInteger.Zero : c.zm << (c.ze - minExp);
            scaled[kv.Key] = (x, y, z);
        }

        BigInteger sumDet = BigInteger.Zero;
        foreach (int tid in mesh.TriangleIndices())
        {
            Index3i t = mesh.GetTriangle(tid);
            var a = scaled[t.a];
            var b = scaled[t.b];
            var c = scaled[t.c];

            BigInteger cx = b.y * c.z - b.z * c.y;
            BigInteger cy = b.z * c.x - b.x * c.z;
            BigInteger cz = b.x * c.y - b.y * c.x;
            sumDet += a.x * cx + a.y * cy + a.z * cz;
        }

        if (sumDet.IsZero)
            return BigRational.Zero;

        int exp3 = 3 * minExp;
        BigInteger num = exp3 >= 0 ? sumDet << exp3 : sumDet;
        BigInteger den = exp3 >= 0 ? new BigInteger(6) : new BigInteger(6) << (-exp3);
        return new BigRational(num, den);
    }

    public static double RelativeError(BigRational actual, BigRational expected)
    {
        BigRational diff = BigRational.Abs(actual - expected);
        if (diff.IsZero)
            return 0.0;
        BigRational denom = BigRational.Abs(expected);
        BigRational floor = BigRational.FromDouble(1e-300);
        if (denom < floor)
            denom = floor;
        return (diff / denom).ToDouble();
    }
}
