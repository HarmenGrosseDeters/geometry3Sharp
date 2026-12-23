// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    // scaled predicates on triangles that stay finite at every magnitude
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            /// <summary>
            /// Exact 2^n as a normal double when n is in [-1022, 1023], or 0.0 when out of normal range.
            /// In IEEE-754 double precision, multiplying any double x by a normal power of two 2^n is bit-identical
            /// to <see cref="ExactPoint3.ScaleB(double, int)"/> (exact exponent shift when normal, single round-to-nearest-even
            /// when subnormal, and sign/NaN/Inf preservation).
            /// </summary>
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static double Pow2OrZero(int n) => (uint)(n + 1022) <= 2045u
                ? BitConverter.Int64BitsToDouble((long)(n + 1023) << 52)
                : 0.0;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static double ScaleBFast(double x, int n)
            {
                double s = Pow2OrZero(n);
                return s != 0.0 ? x * s : ExactPoint3.ScaleB(x, n);
            }

            [MethodImpl(JitHints.Optimize)]
            static double TriMinSin2(Vector2d a, Vector2d b, Vector2d c) => TriMinSin2Local(a, b, c, out _, out _);

            /// <summary>
            /// Computes the triangle's minimum corner sin^2 while returning the scaling exponent <paramref name="ex"/> and
            /// scaled signed area <paramref name="localArea"/> so callers checking area on the same vertex order
            /// (<see cref="ExceedsScaledAreaFromLocal"/>) do not re-scale or re-compute the cross product.
            /// </summary>
            [MethodImpl(JitHints.Optimize)]
            internal static double TriMinSin2Local(Vector2d a, Vector2d b, Vector2d c, out int ex, out double localArea)
            {
                double qx = b.x - a.x, qy = b.y - a.y, rx = c.x - a.x, ry = c.y - a.y;
                if (qx == 0 && qy == 0 && rx == 0 && ry == 0) { ex = 0; localArea = 0; return 0; }
                ex = ScaleOf(qx, qy, rx, ry);
                double inv = Pow2OrZero(-ex);
                double q0x, q0y, r0x, r0y;
                if (inv != 0.0) {
                    q0x = qx * inv; q0y = qy * inv;
                    r0x = rx * inv; r0y = ry * inv;
                } else {
                    q0x = ExactPoint3.ScaleB(qx, -ex); q0y = ExactPoint3.ScaleB(qy, -ex);
                    r0x = ExactPoint3.ScaleB(rx, -ex); r0y = ExactPoint3.ScaleB(ry, -ex);
                }
                localArea = 0.5 * (q0x * r0y - q0y * r0x);
                double area2 = 2.0 * localArea;
                if (!(area2 > 0)) return 0;
                double dx = r0x - q0x, dy = r0y - q0y;
                double lq = q0x * q0x + q0y * q0y;
                double lr = r0x * r0x + r0y * r0y;
                double ld = dx * dx + dy * dy;
                // Because C / x is monotone non-increasing in x > 0 in IEEE-754, min_j(area2^2 / prod_j) == area2^2 / max_j(prod_j) bit-for-bit.
                double p0 = lq * lr;
                double p1 = ld * lq;
                double p2 = lr * ld;
                double maxProd = p0 >= p1 ? (p0 >= p2 ? p0 : p2) : (p1 >= p2 ? p1 : p2);
                return area2 * area2 / maxProd;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static bool ExceedsScaledAreaFromLocal(double localArea, int ex, double maxArea)
            {
                if (double.IsPositiveInfinity(maxArea)) return false;
                double scaledBound = ScaleBFast(maxArea, -2 * ex);
                if (double.IsPositiveInfinity(scaledBound)) return false;
                return localArea > scaledBound * (1.0 - 1.0 / (1L << 40));
            }

            /// <summary>
            /// Fast-path equivalent of <c>a2sq / maxProd &lt; sin2Min</c> on the <see cref="EvalSiftFan"/> scaled-triangle
            /// domain (<c>a2sq &gt;= 0</c>, <c>0 &lt; maxProd &lt;= 256</c>, <c>0 &lt;= sin2Min &lt; 1</c>), avoiding
            /// floating-point division whenever <paramref name="a2sq"/> lies below <c>rhs * (1 - 1e-13)</c> or above
            /// <c>rhs = sin2Min * maxProd</c> (guarded by <c>rhs &gt;= 1e-290</c> so the guard band cannot collapse in
            /// subnormal range). For any normal <c>a2sq &gt; rhs</c>, <c>a2sq &gt;= rhs + ulp(rhs) &gt; sin2Min * maxProd</c>
            /// in IEEE-754 round-to-nearest-even, so <c>fl(a2sq / maxProd) &gt;= sin2Min</c> and the inequality is strictly false.
            /// </summary>
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static bool FanAngleBelowMin(double a2sq, double maxProd, double sin2Min)
            {
                Debug.Assert(a2sq >= 0 && maxProd > 0 && maxProd <= 256.0 && sin2Min >= 0 && sin2Min < 1.0);
                double rhs = sin2Min * maxProd;
                if (rhs >= 1e-290) {
                    if (a2sq < rhs * (1.0 - 1e-13)) return true;
                    if (a2sq <= rhs) return a2sq / maxProd < sin2Min;
                    return false;
                }
                return a2sq / maxProd < sin2Min;
            }

            [MethodImpl(JitHints.Optimize)]
            static bool ExceedsScaledArea(Vector2d a, Vector2d b, Vector2d c, double maxArea)
            {
                if (double.IsPositiveInfinity(maxArea)) return false;
                double qx = b.x - a.x, qy = b.y - a.y, rx = c.x - a.x, ry = c.y - a.y;
                if (qx == 0 && qy == 0 && rx == 0 && ry == 0) return false;
                int ex = ScaleOf(qx, qy, rx, ry);
                double inv = Pow2OrZero(-ex);
                if (inv != 0.0) { qx *= inv; qy *= inv; rx *= inv; ry *= inv; }
                else { qx = ExactPoint3.ScaleB(qx, -ex); qy = ExactPoint3.ScaleB(qy, -ex); rx = ExactPoint3.ScaleB(rx, -ex); ry = ExactPoint3.ScaleB(ry, -ex); }
                double localArea = 0.5 * (qx * ry - qy * rx);
                double scaledBound = ScaleBFast(maxArea, -2 * ex);
                if (double.IsPositiveInfinity(scaledBound)) return false;
                return localArea > scaledBound * (1.0 - 1.0 / (1L << 40));
            }

            static int CompareScaledTriArea(Vector2d a1, Vector2d b1, Vector2d c1, Vector2d a2, Vector2d b2, Vector2d c2)
            {
                double q1x = b1.x - a1.x, q1y = b1.y - a1.y, r1x = c1.x - a1.x, r1y = c1.y - a1.y;
                double q2x = b2.x - a2.x, q2y = b2.y - a2.y, r2x = c2.x - a2.x, r2y = c2.y - a2.y;
                int ex = Math.Max(ScaleOf(q1x, q1y, r1x, r1y), ScaleOf(q2x, q2y, r2x, r2y));
                double s1 = ScaleBFast(q1x, -ex) * ScaleBFast(r1y, -ex) - ScaleBFast(q1y, -ex) * ScaleBFast(r1x, -ex);
                double s2 = ScaleBFast(q2x, -ex) * ScaleBFast(r2y, -ex) - ScaleBFast(q2y, -ex) * ScaleBFast(r2x, -ex);
                return s1.CompareTo(s2);
            }

            static bool ExceedsScaledSize(Vector2d a, Vector2d b, Vector2d c, double h)
            {
                if (double.IsPositiveInfinity(h)) return false;
                double qx = b.x - a.x, qy = b.y - a.y, rx = c.x - a.x, ry = c.y - a.y;
                if (qx == 0 && qy == 0 && rx == 0 && ry == 0) return false;
                int ex = ScaleOf(qx, qy, rx, ry);
                double inv = Pow2OrZero(-ex);
                if (inv != 0.0) { qx *= inv; qy *= inv; rx *= inv; ry *= inv; }
                else { qx = ExactPoint3.ScaleB(qx, -ex); qy = ExactPoint3.ScaleB(qy, -ex); rx = ExactPoint3.ScaleB(rx, -ex); ry = ExactPoint3.ScaleB(ry, -ex); }
                double l0 = (rx - qx) * (rx - qx) + (ry - qy) * (ry - qy);
                double l1 = rx * rx + ry * ry;
                double l2 = qx * qx + qy * qy;
                double localLong2 = Math.Max(l0, Math.Max(l1, l2));
                double sh = ScaleBFast(h, -ex);
                if (double.IsPositiveInfinity(sh)) return false;
                double hBound = sh * sh * (1.0 - 1.0 / (1L << 40));
                return localLong2 > hBound;
            }

            static int CompareScaledTriLongestEdge(Vector2d a1, Vector2d b1, Vector2d c1, Vector2d a2, Vector2d b2, Vector2d c2)
            {
                double q1x = b1.x - a1.x, q1y = b1.y - a1.y, r1x = c1.x - a1.x, r1y = c1.y - a1.y;
                double q2x = b2.x - a2.x, q2y = b2.y - a2.y, r2x = c2.x - a2.x, r2y = c2.y - a2.y;
                int ex = Math.Max(ScaleOf(q1x, q1y, r1x, r1y), ScaleOf(q2x, q2y, r2x, r2y));
                double sq1x = ScaleBFast(q1x, -ex), sq1y = ScaleBFast(q1y, -ex), sr1x = ScaleBFast(r1x, -ex), sr1y = ScaleBFast(r1y, -ex);
                double sq2x = ScaleBFast(q2x, -ex), sq2y = ScaleBFast(q2y, -ex), sr2x = ScaleBFast(r2x, -ex), sr2y = ScaleBFast(r2y, -ex);
                double m1 = Math.Max((sr1x - sq1x) * (sr1x - sq1x) + (sr1y - sq1y) * (sr1y - sq1y), Math.Max(sr1x * sr1x + sr1y * sr1y, sq1x * sq1x + sq1y * sq1y));
                double m2 = Math.Max((sr2x - sq2x) * (sr2x - sq2x) + (sr2y - sq2y) * (sr2y - sq2y), Math.Max(sr2x * sr2x + sr2y * sr2y, sq2x * sq2x + sq2y * sq2y));
                return m1.CompareTo(m2);
            }

            [MethodImpl(JitHints.Optimize)]
            static bool TryLocalCircumcentreOffset(double qx, double qy, double rx, double ry, out double ccDx, out double ccDy)
            {
                ccDx = 0; ccDy = 0;
                if (qx == 0 && qy == 0 && rx == 0 && ry == 0) return false;
                int ex = ScaleOf(qx, qy, rx, ry);
                double inv = Pow2OrZero(-ex);
                if (inv != 0.0) { qx *= inv; qy *= inv; rx *= inv; ry *= inv; }
                else { qx = ExactPoint3.ScaleB(qx, -ex); qy = ExactPoint3.ScaleB(qy, -ex); rx = ExactPoint3.ScaleB(rx, -ex); ry = ExactPoint3.ScaleB(ry, -ex); }
                double det = 2.0 * (qx * ry - qy * rx);
                if (Math.Abs(det) < 1e-12) return false;
                double q2 = qx * qx + qy * qy, r2 = rx * rx + ry * ry;
                double cx = (ry * q2 - qy * r2) / det;
                double cy = (qx * r2 - rx * q2) / det;
                if (cx * cx + cy * cy > 16.0) return false;
                double fwd = Pow2OrZero(ex);
                if (fwd != 0.0) { ccDx = cx * fwd; ccDy = cy * fwd; }
                else { ccDx = ExactPoint3.ScaleB(cx, ex); ccDy = ExactPoint3.ScaleB(cy, ex); }
                return !double.IsNaN(ccDx) && !double.IsInfinity(ccDx) && !double.IsNaN(ccDy) && !double.IsInfinity(ccDy);
            }
        }
    }
}
