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
            public BigInteger Volume6 = BigInteger.Zero;
            public HashSet<ExactPlaneKey> PlaneKeys = new HashSet<ExactPlaneKey>();
            public long Orient3dCalls;
            public long BigIntCalls;
            public int Dimension = -1;
            public HullStatus Status = HullStatus.NotComputed;
            public string Error = string.Empty;
        }

        /// <summary>
        /// Compute the exact 3D convex hull of arbitrary-precision integer points using the same generic Quickhull
        /// kernel as <see cref="Compute()"/>. Uses an exact 53-bit fast path to <see cref="ExactPredicates.Orient3d"/>
        /// when all four operands fit strictly in 53 bits, falling back to <see cref="ExactPoint3.Det3"/> otherwise.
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

                    // Compute exact 6 * volume shifted by localVerts[0].
                    ExactInt3 p0 = localVerts[0];
                    BigInteger vol6 = BigInteger.Zero;
                    for (int i = 0; i < raw.Triangles.Length; ++i) {
                        if ((i & 255) == 0)
                            cancellation.ThrowIfCancellationRequested();
                        Index3i f = raw.Triangles[i];
                        ExactInt3 a = localVerts[f.a] - p0;
                        ExactInt3 b = localVerts[f.b] - p0;
                        ExactInt3 c = localVerts[f.c] - p0;
                        vol6 += ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z);
                    }
                    result.Volume6 = vol6;

                    var planeKeys = new HashSet<ExactPlaneKey>();
                    for (int i = 0; i < raw.Facets.Length; ++i) {
                        if ((i & 255) == 0)
                            cancellation.ThrowIfCancellationRequested();
                        int[] facet = raw.Facets[i];
                        ExactInt3 a = localVerts[facet[0]];
                        ExactInt3 b = localVerts[facet[1]];
                        ExactInt3 c = localVerts[facet[2]];
                        ExactInt3 n = ExactInt3.Cross(b - a, c - a);
                        if (!n.IsZero)
                            planeKeys.Add(ExactPlaneKey.Create(n.X, n.Y, n.Z, ExactInt3.Dot(n, a)));
                    }
                    result.PlaneKeys = planeKeys;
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
            public readonly Vector3d ExactDouble;
            public readonly bool Exact53;

            public CachedGridPoint(ExactInt3 p)
            {
                Int = p;
                bool fits = ExactPoint3.BitLength(p.X) <= 53
                         && ExactPoint3.BitLength(p.Y) <= 53
                         && ExactPoint3.BitLength(p.Z) <= 53;
                Exact53 = fits;
                ExactDouble = fits ? new Vector3d((double)(long)p.X, (double)(long)p.Y, (double)(long)p.Z) : Vector3d.Zero;
            }
        }

        struct GridIntKernel : IHullKernel
        {
            readonly CachedGridPoint[] pts;
            readonly long maxOrient3dCalls;
            readonly CancellationToken ct;
            long orient3dCalls;
            long bigIntCalls;

            public int Count => pts.Length;
            public long Orient3dCalls => orient3dCalls;
            public long BigIntCalls => bigIntCalls;

            public GridIntKernel(ExactInt3[] uniqueSortedPts, long maxOrient3dCalls, CancellationToken ct)
            {
                pts = new CachedGridPoint[uniqueSortedPts.Length];
                for (int i = 0; i < uniqueSortedPts.Length; ++i)
                    pts[i] = new CachedGridPoint(uniqueSortedPts[i]);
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
                    return ExactPredicates.Orient3d(pa.ExactDouble, pb.ExactDouble, pc.ExactDouble, pd.ExactDouble);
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
                BigInteger bestArea2 = BigInteger.Zero;
                for (int i = 0; i < n; ++i) {
                    if ((i & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1) continue;
                    BigInteger a2 = ExactInt3.Cross(e01, pts[i].Int - p0).LengthSquared;
                    if (a2 > bestArea2) {
                        bestArea2 = a2;
                        i2 = i;
                    }
                }
                if (i2 < 0 || bestArea2.IsZero)
                    return 1;

                BigInteger bestVol = BigInteger.Zero;
                for (int i = 0; i < n; ++i) {
                    if ((i & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1 || i == i2) continue;
                    orient3dCalls++;
                    if (maxOrient3dCalls > 0 && orient3dCalls > maxOrient3dCalls)
                        throw new BudgetExceededException("Orient3d call count exceeded MaxOrient3dCalls " + maxOrient3dCalls);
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

            public void MakePlane(int a, int b, int c, out FacePlane plane) { plane = default(FacePlane); }

            public int Side(ref FacePlane plane, int a, int b, int c, int p) => Orient3d(a, b, c, p);

            public int PickFarthestPoint(ref FacePlane plane, int fa, int fb, int fc, int head, int[] next)
            {
                ExactInt3 a = pts[fa].Int;
                ExactInt3 b = pts[fb].Int;
                ExactInt3 c = pts[fc].Int;
                int apex = -1;
                BigInteger maxDist = -BigInteger.One;
                int k = 0;
                for (int pi = head; pi >= 0; pi = next[pi]) {
                    if ((k++ & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    orient3dCalls++;
                    if (maxOrient3dCalls > 0 && orient3dCalls > maxOrient3dCalls)
                        throw new BudgetExceededException("Orient3d call count exceeded MaxOrient3dCalls " + maxOrient3dCalls);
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
