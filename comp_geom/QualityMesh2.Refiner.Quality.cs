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
    // which triangles are bad: angles, area and size
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            // ------------------------------------------------------------ bad triangles

            /// <summary> floor(log2 |x|) for finite x != 0, from the bits </summary>
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static int Exponent(double x)
            {
                long bits = BitConverter.DoubleToInt64Bits(Math.Abs(x));
                int e = (int)((bits >> 52) & 0x7FF);
                if (e != 0) return e - 1023;
                bits = BitConverter.DoubleToInt64Bits(Math.Abs(x) * 18446744073709551616.0);   // subnormal: times 2^64 (exact)
                return (int)((bits >> 52) & 0x7FF) - 1023 - 64;
            }

            /// <summary> the exponent that brings the largest of the values to [1, 2), 0 if all are zero </summary>
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static int ScaleOf(double a, double b, double c, double d)
            {
                double m = Math.Max(Math.Max(Math.Abs(a), Math.Abs(b)), Math.Max(Math.Abs(c), Math.Abs(d)));
                return m > 0 ? Exponent(m) : 0;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static Vector2d ScaleB(Vector2d v, int n)
            {
                double s = Pow2OrZero(n);
                return s != 0.0 ? new Vector2d(v.x * s, v.y * s) : new Vector2d(ExactPoint3.ScaleB(v.x, n), ExactPoint3.ScaleB(v.y, n));
            }

            /// <summary>
            /// The triangle's edges from its first vertex, scaled by a power of two to unit size: the products of the angle and
            /// circumcentre computations then neither underflow nor overflow, and an input scaled by 2^k gives the same values bit
            /// for bit (review of M3: at 2^-500 the squared lengths underflowed and no triangle counted as bad)
            /// </summary>
            Vector2d Local(int t, out Vector2d q, out Vector2d r, out int ex)
            {
                var a = k.Point(k.V[3 * t]);
                var d1 = k.Point(k.V[3 * t + 1]) - a; var d2 = k.Point(k.V[3 * t + 2]) - a;
                ex = ScaleOf(d1.x, d1.y, d2.x, d2.y);
                q = ScaleB(d1, -ex); r = ScaleB(d2, -ex);
                return a;
            }

            /// <summary> the area of the scaled triangle of <see cref="Local"/> </summary>
            static double LocalArea(Vector2d q, Vector2d r) => 0.5 * (q.x * r.y - q.y * r.x);

            double Area(int t)
            {
                Local(t, out var q, out var r, out int ex);
                return ExactPoint3.ScaleB(LocalArea(q, r), 2 * ex);
            }

            static Vector2d Corner(int j, Vector2d q0, Vector2d r0) { j %= 3; return j == 0 ? Vector2d.Zero : j == 1 ? q0 : r0; }

            /// <summary> sin^2 of the smallest angle </summary>
            double MinSin2(int t) => MinSin2AndLocalArea(t, out _, out _);

            /// <summary> sin^2 of the smallest angle along with the <see cref="Local"/> exponent and scaled signed 2*area </summary>
            double MinSin2AndLocalArea(int t, out int ex, out double area2)
            {
                double best = double.MaxValue;
                Local(t, out var q0, out var r0, out ex);
                area2 = 2 * LocalArea(q0, r0);
                for (int j = 0; j < 3; ++j) {
                    // (the corners 0, q0, r0 without an array: this runs for every triangle queued)
                    var p = Corner(j, q0, r0); var q = Corner(j + 1, q0, r0); var r = Corner(j + 2, q0, r0);
                    double l1 = (q - p).LengthSquared, l2 = (r - p).LengthSquared;
                    double s2 = area2 * area2 / (l1 * l2);
                    if (s2 < best) best = s2;
                }
                return best;
            }

            /// <summary> for the output's list of bad triangles: below the minimum angle </summary>
            internal bool BelowAngle(int t) => options.MinAngle > 0 && MinSin2(t) < sin2Min || hasMax && AboveMaxReport(t);
            internal bool InputAngleExempted(int t) => options.MinAngle > 0 && MinSin2(t) < sin2Min && !BadByAngle(t);

            bool AboveMaxReport(int t) => maxReport.AnyCornerAbove(k.Point(k.V[3 * t]), k.Point(k.V[3 * t + 1]), k.Point(k.V[3 * t + 2]));

            /// <summary>
            /// The maximum angle is refined for in a second phase (Q3_MAX_ANGLE.md 4.2): the first phase refines for every other bound and
            /// leaves the triangles above the maximum angle alone; when its queues drain, the free Steiner vertices are moved to lower the
            /// largest angles of their stars (<see cref="RelocateForMaxAngle"/>), every triangle is queued again, and those still above the
            /// maximum angle are split. Neither part gains alone; together they need about a third fewer triangles at 100 degrees and a quarter fewer at 95
            /// (measured 2026-12-01, Q3_MAX_ANGLE.md 4.2)
            /// </summary>
            bool maxPhase;

            /// <summary> t has an angle above MaxAngle (the refinement bound, a hair stricter than the reported one; MaxAngleBound.ForRefine),
            /// counted only in the second phase </summary>
            bool BadByMaxAngle(int t) => hasMax && maxPhase && maxRefine.AnyCornerAbove(k.Point(k.V[3 * t]), k.Point(k.V[3 * t + 1]), k.Point(k.V[3 * t + 2]));

            /// <summary> t is bad by either angle bound (the angle part of Bad, and what a candidate point's score counts) </summary>
            bool BadByAnyAngle(int t) => BadByAngle(t) || BadByMaxAngle(t);

            /// <summary> the squared length of the longest locked edge of t, in the scale of <see cref="Local"/> </summary>
            double LongestLocked2(int t, Vector2d q, Vector2d r)
            {
                if (!anyLocked) return 0;
                double best = 0;
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * t + j;
                    if (k.Seg[e] >= 0 && Locked(e)) best = Math.Max(best, (Corner(j + 1, q, r) - Corner(j, q, r)).LengthSquared);
                }
                return best;
            }

            /// <summary> exact check whether any unlocked edge of t is strictly longer than every locked edge of t (BigInteger tie-breaker for BadBySize) </summary>
            bool UnlockedLongerThanLocked(int t)
            {
                var p0 = k.Point(k.V[3 * t]); var p1 = k.Point(k.V[3 * t + 1]); var p2 = k.Point(k.V[3 * t + 2]);
                double[] v = { p0.x, p0.y, p1.x, p1.y, p2.x, p2.y };
                var m = new BigInteger[6];
                var ex = new int[6];
                int emin = int.MaxValue;
                for (int i = 0; i < 6; ++i) { ExactPoint3.Decompose(v[i], out m[i], out ex[i]); if (!m[i].IsZero) emin = Math.Min(emin, ex[i]); }
                if (emin == int.MaxValue) return false;
                var q = new BigInteger[6];
                for (int i = 0; i < 6; ++i) q[i] = m[i].IsZero ? BigInteger.Zero : m[i] << (ex[i] - emin);
                BigInteger maxUnlocked = BigInteger.Zero, maxLocked = BigInteger.Zero;
                for (int j = 0; j < 3; ++j) {
                    int a = j, c = (j + 1) % 3;
                    BigInteger dx = q[2 * c] - q[2 * a], dy = q[2 * c + 1] - q[2 * a + 1];
                    BigInteger len2 = dx * dx + dy * dy;
                    int e = 3 * t + j;
                    if (k.Seg[e] >= 0 && Locked(e)) { if (len2 > maxLocked) maxLocked = len2; }
                    else { if (len2 > maxUnlocked) maxUnlocked = len2; }
                }
                return maxUnlocked > maxLocked;
            }

            bool BadBySize(int t)
            {
                if (!hasSizeBound) return false;
                Local(t, out var q0, out var r0, out int ex);
                double localArea = LocalArea(q0, r0), area = ExactPoint3.ScaleB(localArea, 2 * ex);
                double localLocked2 = LongestLocked2(t, q0, r0);
                // O5, O9: a triangle over a locked edge of length L cannot shrink below (L^2 / 4) * tan(theta) without
                // violating MinAngle = theta (isosceles with base L and base angles theta). With no angle bound (tanMin == 0)
                // there is no area floor (F-25). Relative margin on the threshold plus an absolute cancellation bound on 4 * localArea
                // (2 * (q0.x * r0.y - q0.y * r0.x)) guarantees areaExempt is never true when the oracle's exact rational test is false.
                double areaErr = (Math.Abs(q0.x * r0.y) + Math.Abs(q0.y * r0.x)) * (1.0 / (1L << 40));
                bool areaExempt = tanMin > 0 && localLocked2 * tanMin * (1 - 1.0 / (1L << 40)) > 4 * localArea + areaErr;
                // with MaxAngle too the floor is the joint one (never below the one above)
                if (!areaExempt && hasMax && areaFloor4 > 0) areaExempt = localLocked2 * areaFloor4 * (1 - 1.0 / (1L << 40)) > 4 * localArea + areaErr;
                double? maxArea = options.MaxArea;
                if (k.Tag[t] > 0) {
                    var ra = b.input.Regions[k.Tag[t] - 1].MaxArea;
                    if (ra != null) maxArea = maxArea == null ? ra : Math.Min(maxArea.Value, ra.Value);
                }
                if (triangleAreas != null) {
                    var ta = triangleAreas.At(k.Point(k.V[3 * t]), k.Point(k.V[3 * t + 1]), k.Point(k.V[3 * t + 2]));
                    if (ta != null) maxArea = maxArea == null ? ta : Math.Min(maxArea.Value, ta.Value);
                }
                // (a margin of 2^-40 below the bound: the area in doubles may round down below it while the exact area is above)
                if (maxArea != null && area > maxArea.Value * (1 - 1.0 / (1L << 40)) && !areaExempt) return true;
                if (options.SizeFunction != null) {
                    var a = k.Point(k.V[3 * t]); var c = k.Point(k.V[3 * t + 1]); var d = k.Point(k.V[3 * t + 2]);
                    var g = (a + c + d) / 3;
                    double h = options.SizeFunction(g.x, g.y);
                    double localUnlocked2 = 0, localLongest = 0;
                    for (int j = 0; j < 3; ++j) {
                        double l2 = (Corner(j + 1, q0, r0) - Corner(j, q0, r0)).LengthSquared;
                        if (l2 > localLongest) localLongest = l2;
                        int e = 3 * t + j;
                        if (!(k.Seg[e] >= 0 && Locked(e)) && l2 > localUnlocked2) localUnlocked2 = l2;
                    }
                    double longest = ExactPoint3.ScaleB(localLongest, 2 * ex);
                    if (longest > h * h * (1 - 1.0 / (1L << 40))) {
                        if (localLocked2 == 0 || localUnlocked2 > localLocked2 * (1 + 1.0 / (1L << 40))) return true;
                        if (localUnlocked2 >= localLocked2 * (1 - 1.0 / (1L << 40)) && UnlockedLongerThanLocked(t)) return true;
                    }
                }
                return false;
            }

            bool Bad(int t)
            {
                if (exempt.Contains(TriangleKey(t))) return false;
                // on the grid: at two pixels or less no better point can be placed, so neither angle nor size is refined (section 3g)
                if (grid != null && BelowFloor(t)) return false;
                return BadBySize(t) || BadByAngle(t) || BadByMaxAngle(t);
            }

            /// <summary> t is below the angle bound and that is not forced by the input (the angle part of <see cref="Bad"/>) </summary>
            bool BadByAngle(int t)
            {
                if (options.MinAngle <= 0) return false;
                if (MinSin2(t) >= sin2Min) return false;
                int corner = SmallestAngleCorner(t);
                // the small angle lies between two constrained edges: forced by the input (O3)
                int ea = 3 * t + corner, eb = 3 * t + (corner + 2) % 3;
                if (k.Seg[ea] >= 0 && k.Seg[eb] >= 0) return false;
                // the shortest edge spans a small input angle: its ends lie on two input segments that meet at an angle below 60
                // degrees (SmallPairSin2), at about the same distance from where they meet. Such a triangle cannot be improved without refining towards
                // the apex for ever (Shewchuk 2002, small input angles)
                if (SpansSmallAngle(k.V[3 * t + (corner + 1) % 3], k.V[3 * t + (corner + 2) % 3])) return false;
                return true;
            }
        }
    }
}
