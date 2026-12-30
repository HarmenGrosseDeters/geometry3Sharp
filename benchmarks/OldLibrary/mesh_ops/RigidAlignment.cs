// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;

namespace g3
{
    /// <summary>
    /// Weighted least-squares rigid motion between two sets of paired points, after B. K. P. Horn, "Closed-form solution
    /// of absolute orientation using unit quaternions", JOSA A 4(4), 1987, own implementation: the best translation
    /// maps the weighted centroid of x to that of y, and the best rotation is the unit quaternion that is the eigenvector
    /// of the largest eigenvalue of a symmetric 4x4 matrix built from the cross-covariance of the centered points. The
    /// eigenvector comes from cyclic Jacobi rotations (Golub and Van Loan, "Matrix Computations", section 8.5).
    /// A quaternion is never a reflection, so mirrored and rank-deficient data also give a proper rotation.
    /// The loops are serial and in index order; both point sets are normalized by exact powers of two, so there is no
    /// absolute tolerance and scaling all points by 2^k gives the same rotation bit for bit.
    /// </summary>
    internal static class RigidAlignment
    {
        const int MaxSweeps = 30;                    // converges quadratically, 4 to 6 sweeps are usual
        const double JacobiTol = 1.0 / (1L << 56);   // off-diagonal entries below this fraction of the matrix are zero

        /// <summary>
        /// The rotation R and translation t that minimize sum_i w_i |R x_i + t - y_i|^2 over the first n entries.
        /// Entries with weight 0 are ignored, their points may be NaN or infinite. If several rotations are optimal the
        /// result is one of them (the identity if all used x or all used y coincide).
        /// Returns false, with identity and zero, if no weight is positive, a weight is negative or not finite, a
        /// point with a positive weight is not finite, or the translation is outside the double range.
        /// A weight that is more than 2^1074 times smaller than the largest one counts as zero.
        /// </summary>
        internal static bool Solve(Vector3d[] x, Vector3d[] y, double[] w, int n, out Quaterniond rotation, out Vector3d translation)
        {
            rotation = Quaterniond.Identity;
            translation = Vector3d.Zero;

            double maxX = 0, maxY = 0, maxW = 0;
            int anchor = -1;
            for (int i = 0; i < n; ++i) {
                if (w[i] == 0)
                    continue;
                if (!(w[i] > 0) || !MathUtil.IsFinite(w[i]) || !x[i].IsFinite || !y[i].IsFinite)
                    return false;
                if (w[i] > maxW) { maxW = w[i]; anchor = i; }
                maxX = Math.Max(maxX, x[i].MaxAbs);
                maxY = Math.Max(maxY, y[i].MaxAbs);
            }
            if (anchor < 0)
                return false;

            // differences to the point with the largest weight: they are exactly zero for coincident points and keep
            // the digits of a small cloud that is far from the origin
            int ex = Exponent(maxX), ey = Exponent(maxY), ew = Exponent(maxW);
            Vector3d x0 = Scale(x[anchor], -ex), y0 = Scale(y[anchor], -ey);
            double spreadX = 0, spreadY = 0, sumW = 0;
            Vector3d meanX = Vector3d.Zero, meanY = Vector3d.Zero;
            for (int i = 0; i < n; ++i) {
                if (w[i] == 0)
                    continue;
                double wi = Scale(w[i], -ew);
                Vector3d dx = Scale(x[i], -ex) - x0, dy = Scale(y[i], -ey) - y0;
                spreadX = Math.Max(spreadX, dx.MaxAbs);
                spreadY = Math.Max(spreadY, dy.MaxAbs);
                sumW += wi;
                meanX += wi * dx;
                meanY += wi * dy;
            }
            meanX /= sumW;
            meanY /= sumW;

            Quaterniond q = Quaterniond.Identity;
            if (spreadX > 0 && spreadY > 0) {
                int sx = Exponent(spreadX), sy = Exponent(spreadY);
                double[,] S = new double[3, 3];      // S[a, b] = sum_i w_i x_i[a] y_i[b], centered
                for (int i = 0; i < n; ++i) {
                    if (w[i] == 0)
                        continue;
                    Vector3d dx = Scale(w[i], -ew) * Scale(Scale(x[i], -ex) - x0 - meanX, -sx);
                    Vector3d dy = Scale(Scale(y[i], -ey) - y0 - meanY, -sy);
                    for (int a = 0; a < 3; ++a)
                        for (int b = 0; b < 3; ++b)
                            S[a, b] += dx[a] * dy[b];
                }
                q = RotationFromCovariance(S);
            }

            // centroid of y minus the rotated centroid of x, at the larger of the two scales
            int e = Math.Max(ex, ey);
            Vector3d t = Scale(Scale(y0 + meanY, ey - e) - q * Scale(x0 + meanX, ex - e), e);
            if (!t.IsFinite)
                return false;
            rotation = q;
            translation = t;
            return true;
        }


        // Horn's matrix N, with q^T N q = sum_i w_i (R(q) x_i) . y_i for a unit quaternion q = (w, x, y, z)
        static Quaterniond RotationFromCovariance(double[,] S)
        {
            double max = 0;
            foreach (double s in S)
                max = Math.Max(max, Math.Abs(s));
            if (max == 0)
                return Quaterniond.Identity;         // every rotation is optimal
            int e = Exponent(max);
            double xx = Scale(S[0, 0], -e), xy = Scale(S[0, 1], -e), xz = Scale(S[0, 2], -e);
            double yx = Scale(S[1, 0], -e), yy = Scale(S[1, 1], -e), yz = Scale(S[1, 2], -e);
            double zx = Scale(S[2, 0], -e), zy = Scale(S[2, 1], -e), zz = Scale(S[2, 2], -e);
            double[,] N = {
                { xx + yy + zz, yz - zy,      zx - xz,      xy - yx      },
                { yz - zy,      xx - yy - zz, xy + yx,      zx + xz      },
                { zx - xz,      xy + yx,      yy - xx - zz, yz + zy      },
                { xy - yx,      zx + xz,      yz + zy,      zz - xx - yy }
            };
            double[,] V = JacobiEigenvectors(N);

            int k = 0;
            for (int i = 1; i < 4; ++i)
                if (N[i, i] > N[k, k]) k = i;
            Quaterniond q = new Quaterniond(V[1, k], V[2, k], V[3, k], V[0, k]);
            q.Normalize();
            return (q.w < 0) ? -q : q;
        }


        // Cyclic Jacobi: makes the symmetric A diagonal (its eigenvalues) and returns the eigenvectors as columns
        static double[,] JacobiEigenvectors(double[,] A)
        {
            double[,] V = { { 1, 0, 0, 0 }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 }, { 0, 0, 0, 1 } };
            double tol = 0;
            foreach (double a in A)
                tol = Math.Max(tol, JacobiTol * Math.Abs(a));

            bool rotated = true;
            for (int sweep = 0; sweep < MaxSweeps && rotated; ++sweep) {
                rotated = false;
                for (int p = 0; p < 3; ++p) {
                    for (int q = p + 1; q < 4; ++q) {
                        double apq = A[p, q];
                        if (Math.Abs(apq) <= tol)
                            continue;
                        rotated = true;
                        // the smaller root of t^2 + 2 theta t - 1 = 0, t = tan of the rotation angle
                        double theta = (A[q, q] - A[p, p]) / (2 * apq);
                        double t = 1 / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                        if (theta < 0) t = -t;
                        double c = 1 / Math.Sqrt(t * t + 1), s = t * c;
                        A[p, p] -= t * apq;
                        A[q, q] += t * apq;
                        A[p, q] = A[q, p] = 0;
                        for (int r = 0; r < 4; ++r) {
                            if (r != p && r != q) {
                                double arp = A[r, p], arq = A[r, q];
                                A[r, p] = A[p, r] = c * arp - s * arq;
                                A[r, q] = A[q, r] = s * arp + c * arq;
                            }
                            double vrp = V[r, p], vrq = V[r, q];
                            V[r, p] = c * vrp - s * vrq;
                            V[r, q] = s * vrp + c * vrq;
                        }
                    }
                }
            }
            return V;
        }


        /// <summary> e with 2^e &lt;= v &lt; 2^(e+1) for a positive finite v, 0 for v = 0 </summary>
        static int Exponent(double v)
        {
            if (v == 0)
                return 0;
            int e = (int)(BitConverter.DoubleToInt64Bits(v) >> 52);
            if (e > 0)
                return e - 1023;
            return (int)(BitConverter.DoubleToInt64Bits(v * (1L << 54)) >> 52) - 1023 - 54;     // subnormal
        }

        /// <summary> 2^e for e in [-1074, 1023], 0 below </summary>
        static double PowerOfTwo(int e)
        {
            if (e >= -1022)
                return BitConverter.Int64BitsToDouble((long)(e + 1023) << 52);
            return (e >= -1074) ? BitConverter.Int64BitsToDouble(1L << (e + 1074)) : 0;
        }

        /// <summary> v * 2^e for e &lt;= 2046, exact in the normal range </summary>
        static double Scale(double v, int e)
        {
            return (e <= 1023) ? v * PowerOfTwo(e) : v * PowerOfTwo(1023) * PowerOfTwo(e - 1023);
        }

        static Vector3d Scale(Vector3d v, int e)
        {
            return new Vector3d(Scale(v.x, e), Scale(v.y, e), Scale(v.z, e));
        }
    }
}
