// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// Convex hull: exact volume, area and the shifted integer grid
namespace g3
{
    public partial class ConvexHull3
    {
        static void computeExactVolume(
            Vector3d[] verts,
            Index3i[] tris,
            out BigInteger num,
            out BigInteger den)
        {
            ExactInt3[] gridPts = buildShiftedIntegerGrid(verts, out int eMin);
            BigInteger vol6 = computeVolume6(gridPts, tris);
            BigInteger rawNum;
            BigInteger rawDen;
            if (eMin >= 0) {
                rawNum = vol6 << (3 * eMin);
                rawDen = new BigInteger(6);
            } else {
                rawNum = vol6;
                rawDen = new BigInteger(6) << (-3 * eMin);
            }
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(rawNum), rawDen);
            if (!g.IsOne && !g.IsZero) {
                rawNum /= g;
                rawDen /= g;
            }
            num = rawNum;
            den = rawDen;
        }

        static double computeArea(Vector3d[] verts, Index3i[] tris)
        {
            // Compute each triangle's area scale-safely (with exact BigInteger cross product on wide/cancelling triangles),
            // normalize each term to (m in [0.5, 1), exp), and sum relative to maxExp for 2^k bit-identity.
            var triMant = new double[tris.Length];
            var triExp = new int[tris.Length];
            int maxExp = int.MinValue;
            for (int i = 0; i < tris.Length; ++i) {
                Index3i f = tris[i];
                computeTriangleAreaTerm(verts[f.a], verts[f.b], verts[f.c], out double tm, out int te);
                triMant[i] = tm;
                triExp[i] = te;
                if (tm > 0.0 && te > maxExp)
                    maxExp = te;
            }
            if (maxExp == int.MinValue)
                return 0.0;
            double sum = 0.0;
            for (int i = 0; i < tris.Length; ++i) {
                if (triMant[i] > 0.0)
                    sum += ExactPoint3.ScaleB(triMant[i], triExp[i] - maxExp);
            }
            return ExactPoint3.ScaleB(sum, maxExp);
        }

        static void computeTriangleAreaTerm(Vector3d va, Vector3d vb, Vector3d vc, out double normMant, out int exp)
        {
            int eMinT = int.MaxValue;
            int eMaxT = int.MinValue;
            updateExpRange(va.x, ref eMinT, ref eMaxT);
            updateExpRange(va.y, ref eMinT, ref eMaxT);
            updateExpRange(va.z, ref eMinT, ref eMaxT);
            updateExpRange(vb.x, ref eMinT, ref eMaxT);
            updateExpRange(vb.y, ref eMinT, ref eMaxT);
            updateExpRange(vb.z, ref eMinT, ref eMaxT);
            updateExpRange(vc.x, ref eMinT, ref eMaxT);
            updateExpRange(vc.y, ref eMinT, ref eMaxT);
            updateExpRange(vc.z, ref eMinT, ref eMaxT);
            if (eMaxT == int.MinValue) {
                normMant = 0.0;
                exp = 0;
                return;
            }

            if (eMaxT - eMinT <= 40) {
                Vector3d a = scaleVector(va, -eMaxT);
                Vector3d b = scaleVector(vb, -eMaxT);
                Vector3d c = scaleVector(vc, -eMaxT);
                Vector3d u = b - a;
                Vector3d v = c - a;
                double clen = u.Cross(v).Length;
                double ul = u.Length;
                double vl = v.Length;
                if (clen > 1e-6 * ul * vl) {
                    normalizeDoublePow2(0.5 * clen, 2 * eMaxT, out normMant, out exp);
                    return;
                }
            }

            // Exact BigInteger cross product on the triangle's local 2^eMinT grid (no overflow or cancellation).
            BigInteger ax = toGridInt(va.x, eMinT), ay = toGridInt(va.y, eMinT), az = toGridInt(va.z, eMinT);
            BigInteger ux = toGridInt(vb.x, eMinT) - ax, uy = toGridInt(vb.y, eMinT) - ay, uz = toGridInt(vb.z, eMinT) - az;
            BigInteger vx = toGridInt(vc.x, eMinT) - ax, vy = toGridInt(vc.y, eMinT) - ay, vz = toGridInt(vc.z, eMinT) - az;
            BigInteger cx = uy * vz - uz * vy;
            BigInteger cy = uz * vx - ux * vz;
            BigInteger cz = ux * vy - uy * vx;

            long bx = ExactPoint3.BitLength(cx);
            long by = ExactPoint3.BitLength(cy);
            long bz = ExactPoint3.BitLength(cz);
            long maxB = bx > by ? (bx > bz ? bx : bz) : (by > bz ? by : bz);
            if (maxB == 0) {
                normMant = 0.0;
                exp = 0;
                return;
            }
            int drop = maxB > 500 ? (int)(maxB - 500) : 0;
            double fx = ExactPoint3.ToDoubleNearest(drop > 0 ? cx >> drop : cx);
            double fy = ExactPoint3.ToDoubleNearest(drop > 0 ? cy >> drop : cy);
            double fz = ExactPoint3.ToDoubleNearest(drop > 0 ? cz >> drop : cz);
            double maxF = Math.Max(Math.Abs(fx), Math.Max(Math.Abs(fy), Math.Abs(fz)));
            double nx = fx / maxF, ny = fy / maxF, nz = fz / maxF;
            double areaScaled = 0.5 * maxF * Math.Sqrt(nx * nx + ny * ny + nz * nz);
            normalizeDoublePow2(areaScaled, drop + 2 * eMinT, out normMant, out exp);
        }

        static void normalizeDoublePow2(double v, int baseExp, out double normMant, out int exp)
        {
            if (v == 0.0) {
                normMant = 0.0;
                exp = 0;
                return;
            }
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            int top = e + (int)ExactPoint3.BitLength(m);
            normMant = ExactPoint3.ScaleB(v, -top);
            exp = baseExp + top;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void updateMaxTopExp(double v, ref int eScale)
        {
            if (v == 0.0)
                return;
            // |v| < 2^top; a normal double has it in its exponent bits.
            int biased = (int)((BitConverter.DoubleToInt64Bits(v) >> 52) & 0x7FF);
            int top = biased - 1022;
            if (biased == 0) {
                ExactPoint3.Decompose(v, out BigInteger m, out int e);
                if (m.IsZero)
                    return;
                top = e + (int)ExactPoint3.BitLength(m);
            }
            if (top > eScale)
                eScale = top;
        }

        static Vector3d scaleVector(Vector3d v, int exp)
        {
            return new Vector3d(
                ExactPoint3.ScaleB(v.x, exp),
                ExactPoint3.ScaleB(v.y, exp),
                ExactPoint3.ScaleB(v.z, exp));
        }

        static ExactInt3[] buildShiftedIntegerGrid(IReadOnlyList<Vector3d> verts, out int eMin)
        {
            eMin = int.MaxValue;
            for (int i = 0; i < verts.Count; ++i) {
                Vector3d v = verts[i];
                updateMinExp(v.x, ref eMin);
                updateMinExp(v.y, ref eMin);
                updateMinExp(v.z, ref eMin);
            }
            if (eMin == int.MaxValue)
                eMin = 0;

            var grid = new ExactInt3[verts.Count];
            ExactInt3 p0 = new ExactInt3(
                toGridInt(verts[0].x, eMin),
                toGridInt(verts[0].y, eMin),
                toGridInt(verts[0].z, eMin));
            grid[0] = ExactInt3.Zero;
            for (int i = 1; i < verts.Count; ++i) {
                Vector3d v = verts[i];
                grid[i] = new ExactInt3(
                    toGridInt(v.x, eMin) - p0.X,
                    toGridInt(v.y, eMin) - p0.Y,
                    toGridInt(v.z, eMin) - p0.Z);
            }
            return grid;
        }

        static void updateMinExp(double v, ref int eMin)
        {
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (!m.IsZero && e < eMin)
                eMin = e;
        }

        static BigInteger toGridInt(double v, int eMin)
        {
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (m.IsZero)
                return BigInteger.Zero;
            return m << (e - eMin);
        }

        static BigInteger computeVolume6(ExactInt3[] pts, IReadOnlyList<Index3i> tris)
        {
            BigInteger sum = BigInteger.Zero;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i f = tris[i];
                ExactInt3 a = pts[f.a];
                ExactInt3 b = pts[f.b];
                ExactInt3 c = pts[f.c];
                sum += ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z);
            }
            return sum;
        }
    }
}
