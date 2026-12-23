// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;

namespace g3
{
    public sealed partial class ConvexHull3
    {
        /// <summary>Exact integer 3D point/vector for exact-grid convex hulls and volume/plane computations.</summary>
        internal readonly struct ExactInt3 : IEquatable<ExactInt3>, IComparable<ExactInt3>
        {
            public readonly BigInteger X, Y, Z;
            public static readonly ExactInt3 Zero = new ExactInt3(BigInteger.Zero, BigInteger.Zero, BigInteger.Zero);

            public ExactInt3(BigInteger x, BigInteger y, BigInteger z)
            {
                X = x; Y = y; Z = z;
            }

            public BigInteger this[int axis]
            {
                get {
                    if (axis == 0) return X;
                    if (axis == 1) return Y;
                    return Z;
                }
            }

            public static ExactInt3 operator +(ExactInt3 a, ExactInt3 b) => new ExactInt3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static ExactInt3 operator -(ExactInt3 a, ExactInt3 b) => new ExactInt3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

            public static ExactInt3 Cross(ExactInt3 a, ExactInt3 b)
            {
                return new ExactInt3(
                    a.Y * b.Z - a.Z * b.Y,
                    a.Z * b.X - a.X * b.Z,
                    a.X * b.Y - a.Y * b.X);
            }

            public static BigInteger Dot(ExactInt3 a, ExactInt3 b)
            {
                return a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            }

            public BigInteger LengthSquared => X * X + Y * Y + Z * Z;

            public bool IsZero => X.IsZero && Y.IsZero && Z.IsZero;

            public bool Equals(ExactInt3 other) => X == other.X && Y == other.Y && Z == other.Z;
            public override bool Equals(object obj) => obj is ExactInt3 && Equals((ExactInt3)obj);

            public override int GetHashCode()
            {
                unchecked {
                    int h = X.GetHashCode();
                    h = h * 31 + Y.GetHashCode();
                    return h * 31 + Z.GetHashCode();
                }
            }

            public int CompareTo(ExactInt3 other)
            {
                int c = X.CompareTo(other.X);
                if (c != 0) return c;
                c = Y.CompareTo(other.Y);
                if (c != 0) return c;
                return Z.CompareTo(other.Z);
            }
        }

        /// <summary>Result returned by <see cref="ComputeExactGrid"/>.</summary>
        internal sealed class ExactGridHull
        {
            public ExactInt3[] LocalVertices = new ExactInt3[0];
            public Index3i[] Triangles = EmptyTris;
            public int[][] Facets = EmptyFacets;
            BigInteger? volume6;
            HashSet<ExactPlaneKey> planeKeys;

            /// <summary>Exact six times volume (positive for a successful hull), computed on first use; not thread-safe.</summary>
            public BigInteger Volume6 {
                get {
                    if (!volume6.HasValue) {
                        BigInteger vol6 = BigInteger.Zero;
                        for (int i = 0; i < Triangles.Length; ++i) {
                            Index3i f = Triangles[i];
                            ExactInt3 a = LocalVertices[f.a] - LocalVertices[0];
                            ExactInt3 b = LocalVertices[f.b] - LocalVertices[0];
                            ExactInt3 c = LocalVertices[f.c] - LocalVertices[0];
                            vol6 += ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z);
                        }
                        volume6 = vol6;
                    }
                    return volume6.Value;
                }
            }

            /// <summary>The exact planes of the facets, computed on first use; not thread-safe.</summary>
            public HashSet<ExactPlaneKey> PlaneKeys {
                get {
                    if (planeKeys == null) {
                        planeKeys = new HashSet<ExactPlaneKey>();
                        for (int i = 0; i < Facets.Length; ++i) {
                            int[] facet = Facets[i];
                            ExactInt3 a = LocalVertices[facet[0]];
                            ExactInt3 b = LocalVertices[facet[1]];
                            ExactInt3 c = LocalVertices[facet[2]];
                            ExactInt3 n = ExactInt3.Cross(b - a, c - a);
                            if (!n.IsZero)
                                planeKeys.Add(ExactPlaneKey.Create(n.X, n.Y, n.Z, ExactInt3.Dot(n, a)));
                        }
                    }
                    return planeKeys;
                }
            }

            public long Orient3dCalls;
            public long BigIntCalls;
            public int Dimension = -1;
            public HullStatus Status = HullStatus.NotComputed;
            public string Error = string.Empty;
        }

        /// <summary>
        /// Compute the exact 3D convex hull of arbitrary-precision integer points using the same generic Quickhull
        /// kernel as <see cref="Compute()"/>. The points are taken relative to the first one. <see cref="ExactPredicates.Orient3d"/>
        /// decides when all four operands fit in 53 bits; otherwise a double filter with a static error bound decides, and
        /// <see cref="ExactPoint3.Det3"/> the cases it leaves open. The filter changes no result.
        /// </summary>
        internal static ExactGridHull ComputeExactGrid(
            IReadOnlyList<ExactInt3> points,
            bool mergeCoplanarFaces = true,
            long maxOrient3dCalls = 0,
            CancellationToken cancellation = default(CancellationToken))
        {
            var result = new ExactGridHull();
            if (points == null || points.Count == 0) {
                result.Status = HullStatus.InvalidInput;
                result.Error = points == null ? "points is null" : "points is empty";
                return result;
            }

            try {
                cancellation.ThrowIfCancellationRequested();

                var sorted = new ExactInt3[points.Count];
                for (int i = 0; i < points.Count; ++i) {
                    if ((i & 255) == 0)
                        cancellation.ThrowIfCancellationRequested();
                    sorted[i] = points[i];
                }
                Array.Sort(sorted);

                var uniqueList = new List<ExactInt3>(sorted.Length);
                for (int i = 0; i < sorted.Length; ++i) {
                    if ((i & 255) == 0)
                        cancellation.ThrowIfCancellationRequested();
                    if (i == 0 || !sorted[i].Equals(sorted[i - 1]))
                        uniqueList.Add(sorted[i]);
                }

                ExactInt3[] unique = uniqueList.ToArray();
                var kernel = new GridIntKernel(unique, maxOrient3dCalls, cancellation);
                try {
                    RawHull raw = RunQuickhull(ref kernel, mergeCoplanarFaces, cancellation);
                    result.Orient3dCalls = kernel.Orient3dCalls;
                    result.BigIntCalls = kernel.BigIntCalls;
                    result.Dimension = raw.Dimension;

                    if (raw.Dimension < 3) {
                        result.Status = HullStatus.Degenerate;
                        result.Error = "input points have affine dimension " + raw.Dimension + " (expected 3)";
                        return result;
                    }

                    int vCount = raw.CompactToInput.Length;
                    var localVerts = new ExactInt3[vCount];
                    for (int i = 0; i < vCount; ++i)
                        localVerts[i] = unique[raw.CompactToInput[i]];

                    result.LocalVertices = localVerts;
                    result.Triangles = raw.Triangles;
                    result.Facets = raw.Facets;

                    result.Status = HullStatus.Success;
                    return result;
                } catch (OperationCanceledException) {
                    result.Orient3dCalls = kernel.Orient3dCalls;
                    result.BigIntCalls = kernel.BigIntCalls;
                    result.Status = HullStatus.Cancelled;
                    result.Error = "exact-grid convex hull computation cancelled";
                    return result;
                } catch (BudgetExceededException ex) {
                    result.Orient3dCalls = kernel.Orient3dCalls;
                    result.BigIntCalls = kernel.BigIntCalls;
                    result.Status = HullStatus.BudgetExceeded;
                    result.Error = ex.Message;
                    return result;
                }
            } catch (OperationCanceledException) {
                result.Status = HullStatus.Cancelled;
                result.Error = "exact-grid convex hull computation cancelled";
                return result;
            }
        }

        readonly struct CachedGridPoint
        {
            public readonly ExactInt3 Int;
            /// <summary>The point rounded to the nearest double per coordinate; exact when <see cref="Exact53"/>.</summary>
            public readonly Vector3d Double;
            public readonly bool Exact53;

            public CachedGridPoint(ExactInt3 p)
            {
                Int = p;
                Exact53 = ExactPoint3.BitLength(p.X) <= 53
                       && ExactPoint3.BitLength(p.Y) <= 53
                       && ExactPoint3.BitLength(p.Z) <= 53;
                Double = Exact53
                    ? new Vector3d((double)(long)p.X, (double)(long)p.Y, (double)(long)p.Z)
                    : new Vector3d(ExactPoint3.ToDoubleNearest(p.X), ExactPoint3.ToDoubleNearest(p.Y), ExactPoint3.ToDoubleNearest(p.Z));
            }
        }

        // Error bounds of the double filter. M is the largest absolute coordinate, u = 2^-53. A rounded coordinate is off by
        // at most u M, so a difference of two is at most 2M (1 + u) in size and off by at most 5 u M; a product of two
        // differences is off by at most 25 u M^2 and a 2x2 minor (at most 8 M^2) by at most 60 u M^2.
        //   det3:    three terms difference * minor, each off by at most 2*60 + 8*5 + 16 = 176 u M^3, plus 96 u M^3 for
        //            the two sums (each at most 48 M^3): 624 u M^3, less than 2^10 u M^3; the filter uses 2^11 u M^3 = 2^-42 M^3.
        //   |n|^2:   three squares of a minor, each off by at most 2*8*60 + 64 = 1024 u M^4, plus 384 u M^4 for the two sums
        //            (each at most 192 M^4): 3456 u M^4, less than 2^12 u M^4; the filter uses 2^13 u M^4 = 2^-40 M^4.
        // The factor 2 left over covers the rounding of the bounds themselves and all terms in u^2.
        const double det3_error = 1.0 / (1L << 42);
        const double normal2_error = 1.0 / (1L << 40);
        // Above this size of M the fourth power could overflow: every comparison is then made exactly.
        const double filter_max_coordinate = 1e70;

        struct GridIntKernel : IHullKernel
        {
            readonly CachedGridPoint[] pts;
            readonly long maxOrient3dCalls;
            readonly CancellationToken ct;
            long orient3dCalls;
            long bigIntCalls;
            readonly bool useFilter;
            readonly double det3Bound;
            readonly double normal2Bound;

            public int Count => pts.Length;
            public long Orient3dCalls => orient3dCalls;
            public long BigIntCalls => bigIntCalls;

            public GridIntKernel(ExactInt3[] uniqueSortedPts, long maxOrient3dCalls, CancellationToken ct)
            {
                pts = new CachedGridPoint[uniqueSortedPts.Length];
                // Every predicate is invariant under translation: relative to the first point the numbers are shorter,
                // so more of them fit in 53 bits and the error bounds of the filter follow the size of the point set.
                double m = 0.0;
                for (int i = 0; i < uniqueSortedPts.Length; ++i) {
                    pts[i] = new CachedGridPoint(uniqueSortedPts[i] - uniqueSortedPts[0]);
                    m = Math.Max(m, pts[i].Double.MaxAbs);
                }
                useFilter = m < filter_max_coordinate;
                det3Bound = det3_error * m * m * m;
                normal2Bound = normal2_error * m * m * m * m;
                this.maxOrient3dCalls = maxOrient3dCalls;
                this.ct = ct;
                orient3dCalls = 0;
                bigIntCalls = 0;
            }

            static BigInteger exactDet3(ExactInt3 a, ExactInt3 b, ExactInt3 c, ExactInt3 d)
            {
                ExactInt3 u = b - a;
                ExactInt3 v = c - a;
                ExactInt3 w = d - a;
                return ExactPoint3.Det3(u.X, u.Y, u.Z, v.X, v.Y, v.Z, w.X, w.Y, w.Z);
            }

            // Orientation determinant from the rounded coordinates, off by at most det3Bound.
            static double approxDet3(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
            {
                double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
                double vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
                double wx = d.x - a.x, wy = d.y - a.y, wz = d.z - a.z;
                double mx = uy * vz - uz * vy;
                double my = uz * vx - ux * vz;
                double mz = ux * vy - uy * vx;
                return wx * mx + wy * my + wz * mz;
            }

            public int Orient3d(int a, int b, int c, int d)
            {
                orient3dCalls++;
                if (maxOrient3dCalls > 0 && orient3dCalls > maxOrient3dCalls)
                    throw new BudgetExceededException("Orient3d call count exceeded MaxOrient3dCalls " + maxOrient3dCalls);
                CachedGridPoint pa = pts[a];
                CachedGridPoint pb = pts[b];
                CachedGridPoint pc = pts[c];
                CachedGridPoint pd = pts[d];
                if (pa.Exact53 && pb.Exact53 && pc.Exact53 && pd.Exact53)
                    return ExactPredicates.Orient3d(pa.Double, pb.Double, pc.Double, pd.Double);
                if (useFilter) {
                    double approx = approxDet3(pa.Double, pb.Double, pc.Double, pd.Double);
                    if (approx > det3Bound) return 1;
                    if (approx < -det3Bound) return -1;
                }
                bigIntCalls++;
                return exactDet3(pa.Int, pb.Int, pc.Int, pd.Int).Sign;
            }

            public int SelectInitialSimplex(out int i0, out int i1, out int i2, out int i3)
            {
                int n = pts.Length;
                i0 = 0;
                i1 = n - 1;
                i2 = -1;
                i3 = -1;
                if (n <= 1)
                    return 0;

                ExactInt3 p0 = pts[i0].Int;
                ExactInt3 e01 = pts[i1].Int - p0;
                // The largest value is found among the points whose rounded value lies within twice the error bound of the
                // largest rounded value; only those are compared exactly, in the same order as before.
                double[] approx = null;
                double keep = double.NegativeInfinity;
                if (useFilter) {
                    approx = new double[n];
                    Vector3d a = pts[i0].Double, b = pts[i1].Double;
                    double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
                    double max = 0.0;
                    for (int i = 0; i < n; ++i) {
                        Vector3d p = pts[i].Double;
                        double wx = p.x - a.x, wy = p.y - a.y, wz = p.z - a.z;
                        double mx = uy * wz - uz * wy;
                        double my = uz * wx - ux * wz;
                        double mz = ux * wy - uy * wx;
                        approx[i] = mx * mx + my * my + mz * mz;
                        max = Math.Max(max, approx[i]);
                    }
                    keep = max - 2.0 * normal2Bound;
                }

                BigInteger bestArea2 = BigInteger.Zero;
                for (int i = 0; i < n; ++i) {
                    if ((i & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1) continue;
                    if (useFilter && approx[i] < keep) continue;
                    BigInteger a2 = ExactInt3.Cross(e01, pts[i].Int - p0).LengthSquared;
                    if (a2 > bestArea2) {
                        bestArea2 = a2;
                        i2 = i;
                    }
                }
                if (i2 < 0 || bestArea2.IsZero)
                    return 1;

                if (useFilter) {
                    double max = 0.0;
                    for (int i = 0; i < n; ++i) {
                        approx[i] = Math.Abs(approxDet3(pts[i0].Double, pts[i1].Double, pts[i2].Double, pts[i].Double));
                        max = Math.Max(max, approx[i]);
                    }
                    keep = max - 2.0 * det3Bound;
                }

                BigInteger bestVol = BigInteger.Zero;
                for (int i = 0; i < n; ++i) {
                    if ((i & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1 || i == i2) continue;
                    orient3dCalls++;
                    if (maxOrient3dCalls > 0 && orient3dCalls > maxOrient3dCalls)
                        throw new BudgetExceededException("Orient3d call count exceeded MaxOrient3dCalls " + maxOrient3dCalls);
                    if (useFilter && approx[i] < keep) continue;
                    bigIntCalls++;
                    BigInteger v = BigInteger.Abs(exactDet3(p0, pts[i1].Int, pts[i2].Int, pts[i].Int));
                    if (v > bestVol) {
                        bestVol = v;
                        i3 = i;
                    }
                }
                if (i3 < 0 || bestVol.IsZero)
                    return 2;

                if (Orient3d(i0, i1, i2, i3) > 0) {
                    int tmp = i1; i1 = i2; i2 = tmp;
                }
                return 3;
            }

            public bool HasCachedFarthest => false;
            public bool IsPreSorted => true;
            public bool IsBefore(int a, int b) => a < b;
            public void SortCompactVertices(int[] indices, int count, double[] keys) { }
            public Vector3d GetScaled(int p) => default(Vector3d);

            public void MakePlane(int a, int b, int c, out FacePlane plane) { plane = default(FacePlane); }
            public void MakePlanePts(Vector3d pa, Vector3d pb, Vector3d pc, out FacePlane plane) { plane = default(FacePlane); }

            public int Side(ref FacePlane plane, int a, int b, int c, int p) => Orient3d(a, b, c, p);

            public int SidePt(ref FacePlane plane, int a, int b, int c, int p, Vector3d q, out double score)
            {
                score = 0.0;
                return Orient3d(a, b, c, p);
            }

            public int PickFarthestPoint(ref FacePlane plane, int fa, int fb, int fc, int head, int[] next)
            {
                ExactInt3 a = pts[fa].Int;
                ExactInt3 b = pts[fb].Int;
                ExactInt3 c = pts[fc].Int;
                double keep = double.NegativeInfinity;
                if (useFilter) {
                    double max = double.NegativeInfinity;
                    for (int pi = head; pi >= 0; pi = next[pi])
                        max = Math.Max(max, approxDet3(pts[fa].Double, pts[fb].Double, pts[fc].Double, pts[pi].Double));
                    keep = max - 2.0 * det3Bound;
                }

                int apex = -1;
                BigInteger maxDist = -BigInteger.One;
                int k = 0;
                for (int pi = head; pi >= 0; pi = next[pi]) {
                    if ((k++ & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    orient3dCalls++;
                    if (maxOrient3dCalls > 0 && orient3dCalls > maxOrient3dCalls)
                        throw new BudgetExceededException("Orient3d call count exceeded MaxOrient3dCalls " + maxOrient3dCalls);
                    if (useFilter && approxDet3(pts[fa].Double, pts[fb].Double, pts[fc].Double, pts[pi].Double) < keep) continue;
                    bigIntCalls++;
                    BigInteger d = exactDet3(a, b, c, pts[pi].Int);
                    if (d.Sign <= 0) continue;
                    if (d > maxDist || (d == maxDist && (apex < 0 || pi < apex))) {
                        maxDist = d;
                        apex = pi;
                    }
                }
                return apex;
            }
        }
    }
}
