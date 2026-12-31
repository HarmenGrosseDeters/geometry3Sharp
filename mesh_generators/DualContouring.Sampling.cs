// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;

namespace g3
{
    // the sampled grid, exact crossings and gradients
    public partial class DualContouring
    {
        // The grid stores float. A value that is not a normal float (nonzero below 2^-126, or above the clamp of about 2^127) is damaged.
        const double FloatNormalMin = 1.1754943508222875e-38;      // 2^-126
        const double FloatClamp = float.MaxValue / 2;

        // dense mode: node value of grid index c, as stored times 2^valueShift (an exact scaling)
        double grid_value(int c) { return valueShift == 0 ? values[c] : ExactPoint3.ScaleB(values[c], valueShift); }

        // floor(log2 |x|) of a finite nonzero double
        internal static int exponent_of(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(Math.Abs(x));
            int e = (int)((bits >> 52) & 0x7FF);
            if (e == 0) {
                bits = BitConverter.DoubleToInt64Bits(Math.Abs(x) * 18446744073709551616.0);
                return (int)((bits >> 52) & 0x7FF) - 1023 - 64;
            }
            return e - 1023;
        }

        void sample_grid()
        {
            values = new float[NI * NJ * NK];
            valueShift = 0;
            // the doubles of the slabs that hold a damaged value (null for the others): the only second copy, and no second evaluation
            double[][] exactSlabs = new double[NK][];
            Action<int> sample_slab = (k) => {
                if (is_cancelled()) return;
                double[] slab = new double[NI * NJ];
                bool bad = false;
                for (int j = 0; j < NJ; ++j) {
                    if ((j & 7) == 0 && is_cancelled()) return;
                    for (int i = 0; i < NI; ++i) {
                        Vector3d pos = origin + CellSize * new Vector3d(i, j, k);
                        double f = Implicit.Value(ref pos);
                        double a = Math.Abs(f);
                        if ((a < FloatNormalMin && a != 0) || a > FloatClamp) bad = true;
                        slab[i + NI * j] = f;
                        // keep values finite, a float overflow would turn edge interpolation into NaN
                        values[i + NI * (j + NJ * k)] = (float)MathUtil.Clamp(f, -FloatClamp, FloatClamp);
                    }
                }
                if (bad && ExactHermite) exactSlabs[k] = slab;
            };
            if (ParallelCompute)
                gParallel.ForEach(Interval1i.Range(NK), sample_slab);
            else
                for (int k = 0; k < NK; ++k) {
                    if (is_cancelled()) return;
                    sample_slab(k);
                }
            if (is_cancelled()) return;
            // ExactHermite: the size of the values is not part of the level set, so a grid that the float range damages is
            // stored times a power of two (below). ExactHermite = false keeps the clamped floats, its output as before 2026-11.
            if (Array.Exists(exactSlabs, x => x != null))
                rescale_grid(exactSlabs);
        }

        // The values at the ends of the sign-changing grid edges (the only ones the crossings and the Hermite data read) are
        // brought into [1, 2) at their largest, by a power of two taken from that largest value: 2^k times a field gives
        // k shifted by exactly that factor, so the stored floats (and the mesh) have the same bits. Values far from the surface that
        // are still not floats (a Gaussian's tail) are 0 or clamped, as before: they have the sign they had, which is all
        // that is read of them. Cost: one more double per node in the slabs that hold a damaged value (a Gaussian's tail
        // damages most of them), and one pass over the grid; Implicit is not evaluated again, so an impure Implicit stays consistent.
        void rescale_grid(double[][] exactSlabs)
        {
            // the value of node (i, j, k) as sampled: the double where the slab was kept, the stored float elsewhere (a normal float
            // whose scaling is exact, so it rounds to the same float as the double would)
            Func<int, int, int, double> at = (i, j, k) => exactSlabs[k] != null ? exactSlabs[k][i + NI * j] : values[i + NI * (j + NJ * k)];
            double largest = 0;
            for (int k = 0; k < NK; ++k)
                for (int j = 0; j < NJ; ++j)
                    for (int i = 0; i < NI; ++i) {
                        double f = at(i, j, k);
                        if (double.IsNaN(f) || double.IsInfinity(f)) continue;
                        bool ins = is_inside(f);
                        for (int a = 0; a < 3; ++a) {
                            int ni = i + (a == 0 ? 1 : 0), nj = j + (a == 1 ? 1 : 0), nk = k + (a == 2 ? 1 : 0);
                            if (ni >= NI || nj >= NJ || nk >= NK) continue;
                            double g = at(ni, nj, nk);
                            if (double.IsNaN(g) || double.IsInfinity(g) || is_inside(g) == ins) continue;
                            largest = Math.Max(largest, Math.Max(Math.Abs(f), Math.Abs(g)));
                        }
                    }
            if (largest == 0) return;       // no sign change (or only zeros): nothing is read of the values
            int shift = exponent_of(largest);
            for (int k = 0; k < NK; ++k)
                for (int j = 0; j < NJ; ++j)
                    for (int i = 0; i < NI; ++i)
                        values[i + NI * (j + NJ * k)] = (float)MathUtil.Clamp(ExactPoint3.ScaleB(at(i, j, k), -shift), -FloatClamp, FloatClamp);
            valueShift = shift;
        }
        int valueShift;


        // halvings of an edge: 2^-60 of its length, below double precision of any point on it
        const int ExactBisectionSteps = 60;
        // central-difference step of the exact normal: a power of two (1/32) of the grid edge, so it scales exactly
        const double ExactGradientStep = 1.0 / 32;

        // Implicit has the signs of the stored node values at the ends of the edge (they are floats, or signs imposed on a
        // transition face): otherwise the edge keeps the interpolated crossing
        bool bracketed(Vector3d pa, Vector3d pb, bool aInside)
        {
            return is_inside(Implicit.Value(ref pa)) == aInside && is_inside(Implicit.Value(ref pb)) != aInside;
        }

        // central difference divided by its step 2s: about |grad| (unit_normal normalizes it at any magnitude)
        Vector3d exact_gradient(Vector3d p)
        {
            double s = h * ExactGradientStep;
            Vector3d g = Vector3d.Zero;
            for (int c = 0; c < 3; ++c) {
                Vector3d d = Vector3d.Zero; d[c] = s;
                Vector3d p0 = p + d, p1 = p - d;
                g[c] = (Implicit.Value(ref p0) - Implicit.Value(ref p1)) / (2 * s);
            }
            return g;
        }

        volatile bool gradientWithoutImplicit;
        Vector3d gradient(Vector3d p)
        {
            if (Implicit == null) {
                gradientWithoutImplicit = true;
                return Vector3d.AxisZ;
            }
            double h = CellSize * 0.25;
            Vector3d g = Vector3d.Zero;
            for (int c = 0; c < 3; ++c) {
                Vector3d d = Vector3d.Zero; d[c] = h;
                Vector3d p0 = p + d, p1 = p - d;
                g[c] = Implicit.Value(ref p0) - Implicit.Value(ref p1);
            }
            return g;
        }
    }
}
