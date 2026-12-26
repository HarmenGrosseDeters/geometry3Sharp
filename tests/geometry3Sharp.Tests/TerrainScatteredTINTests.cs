// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for <see cref="TerrainScatteredTIN"/> (issue #2973): scattered-point terrain TIN with
    /// guaranteed vertical height error verified by an independent exact plane-normal oracle.
    /// </summary>
    public class TerrainScatteredTINTests
    {
        const double E0 = 324300.0, N0 = 5642300.0; // UTM 32N frame

        static int Clamp(int v, int lo, int hi) => v < lo ? lo : v > hi ? hi : v;

        // ---------------------------------------------------------------- independent exact oracle (plane-normal form)

        static (BigInteger m, int e) Dec(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            bool neg = bits < 0;
            int re = (int)((bits >> 52) & 0x7FFL);
            long f = bits & ((1L << 52) - 1);
            if (re == 0) return f == 0 ? (BigInteger.Zero, 0) : (new BigInteger(neg ? -f : f), -1074);
            long m = (1L << 52) | f;
            return (new BigInteger(neg ? -m : m), re - 1023 - 52);
        }

        static void ExactPlaneNormal(Vector3d a, Vector3d b, Vector3d c, Vector3d p,
            out BigInteger absDot, out BigInteger absNz, out int ez)
        {
            var (ax, eax) = Dec(a.x); var (ay, eay) = Dec(a.y); var (az, eaz) = Dec(a.z);
            var (bx, ebx) = Dec(b.x); var (by, eby) = Dec(b.y); var (bz, ebz) = Dec(b.z);
            var (cx, ecx) = Dec(c.x); var (cy, ecy) = Dec(c.y); var (cz, ecz) = Dec(c.z);
            var (px, epx) = Dec(p.x); var (py, epy) = Dec(p.y); var (pz, epz) = Dec(p.z);
            int ex = new[] { (ax, eax), (ay, eay), (bx, ebx), (by, eby), (cx, ecx), (cy, ecy), (px, epx), (py, epy) }
                .Where(t => !t.Item1.IsZero).Select(t => t.Item2).DefaultIfEmpty(0).Min();
            ez = new[] { (az, eaz), (bz, ebz), (cz, ecz), (pz, epz) }
                .Where(t => !t.Item1.IsZero).Select(t => t.Item2).DefaultIfEmpty(0).Min();
            BigInteger S(BigInteger m, int e, int t) => m.IsZero ? BigInteger.Zero : (m << (e - t));
            BigInteger ux = S(bx, ebx, ex) - S(ax, eax, ex), uy = S(by, eby, ex) - S(ay, eay, ex), uz = S(bz, ebz, ez) - S(az, eaz, ez);
            BigInteger vx = S(cx, ecx, ex) - S(ax, eax, ex), vy = S(cy, ecy, ex) - S(ay, eay, ex), vz = S(cz, ecz, ez) - S(az, eaz, ez);
            BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            BigInteger dx = S(px, epx, ex) - S(ax, eax, ex), dy = S(py, epy, ex) - S(ay, eay, ex), dz = S(pz, epz, ez) - S(az, eaz, ez);
            absDot = BigInteger.Abs(dx * nx + dy * ny + dz * nz);
            absNz = BigInteger.Abs(nz);
        }

        // Exact inequality |(p - a) . n| > eps * |n.z| (zero division, zero formula sharing with library barycentrics).
        static bool ExactExceedsNormal(Vector3d a, Vector3d b, Vector3d c, Vector3d p, double eps)
        {
            ExactPlaneNormal(a, b, c, p, out BigInteger lhs, out BigInteger absNz, out int ez);
            if (lhs.IsZero || absNz.IsZero) return false;
            var (em, ee) = Dec(eps);
            if (em.IsZero) return true;
            BigInteger rhs = em * absNz;
            if (ez > ee) lhs <<= (ez - ee);
            else if (ee > ez) rhs <<= (ee - ez);
            return lhs > rhs;
        }

        // Rounded-up double upper bound of exact vertical distance |(p - a) . n| / |n.z|.
        static double ExactVerticalErrorNormal(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
        {
            ExactPlaneNormal(a, b, c, p, out BigInteger an, out BigInteger ad, out int ez);
            if (an.IsZero || ad.IsZero) return 0;
            int shift = ez;
            int extra = 52 - (BitLen(an) - BitLen(ad));
            if (shift - extra < -1074) extra = shift + 1074;
            BigInteger q;
            if (extra >= 0) { q = BigInteger.DivRem(an << extra, ad, out BigInteger r); if (!r.IsZero) q += 1; }
            else { q = BigInteger.DivRem(an, ad << -extra, out BigInteger r); if (!r.IsZero) q += 1; }
            if (BitLen(q) > 53) { bool odd = !q.IsEven; q >>= 1; if (odd) q += 1; extra -= 1; }
            return ExactPoint3.ScaleB((double)q, shift - extra);
        }

        static int BitLen(BigInteger v)
        {
#if NETCOREAPP3_0_OR_GREATER || NET5_0_OR_GREATER
            return (int)v.GetBitLength();
#else
            byte[] bytes = v.ToByteArray();
            int top = bytes.Length - 1;
            while (top > 0 && bytes[top] == 0) top--;
            int b = bytes[top];
            int bits = top * 8;
            while (b != 0) { bits++; b >>= 1; }
            return bits;
#endif
        }

        /// <summary>
        /// Independent exact check of a height-field mesh against raw input points:
        /// checks CCW orientation in XY, zero XY overlap (via TerrainVolumeDifference),
        /// locates every point with exact Orient2d, and computes exact vertical error via plane normal.
        /// </summary>
        static (double maxErr, int outside, int flipped, int violations, int worstIdx) VerifyIndependent(
            DMesh3 mesh, IReadOnlyList<Vector3d> pts, double? checkEps = null, bool checkOverlaps = true)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0);
            int flipped = 0;
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                Assert.True(a.IsFinite && b.IsFinite && c.IsFinite);
                if (ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y)) <= 0)
                    flipped++;
            }
            if (checkOverlaps)
                Assert.Empty(TerrainVolumeDifference.XYOverlapPairs(mesh));

            double minX = double.MaxValue, maxX = double.MinValue, minY = double.MaxValue, maxY = double.MinValue;
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                if (p.x < minX) minX = p.x;
                if (p.x > maxX) maxX = p.x;
                if (p.y < minY) minY = p.y;
                if (p.y > maxY) maxY = p.y;
            }
            double span = Math.Max(maxX - minX, maxY - minY);
            if (!(span > 0)) span = 1;
            int grid = Math.Max(1, Math.Min(64, (int)Math.Sqrt(mesh.TriangleCount)));
            double cell = span / grid;
            var bins = new List<int>[grid * grid];
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                int i0 = Clamp((int)Math.Floor((Math.Min(a.x, Math.Min(b.x, c.x)) - minX) / cell), 0, grid - 1);
                int i1 = Clamp((int)Math.Floor((Math.Max(a.x, Math.Max(b.x, c.x)) - minX) / cell), 0, grid - 1);
                int j0 = Clamp((int)Math.Floor((Math.Min(a.y, Math.Min(b.y, c.y)) - minY) / cell), 0, grid - 1);
                int j1 = Clamp((int)Math.Floor((Math.Max(a.y, Math.Max(b.y, c.y)) - minY) / cell), 0, grid - 1);
                for (int j = j0; j <= j1; ++j)
                    for (int i = i0; i <= i1; ++i) {
                        int k = i + grid * j;
                        if (bins[k] == null) bins[k] = new List<int>();
                        bins[k].Add(t);
                    }
            }

            double maxErr = 0;
            int outside = 0, violations = 0, worstIdx = -1;
            for (int idx = 0; idx < pts.Count; ++idx) {
                Vector3d p = pts[idx];
                var p2 = new Vector2d(p.x, p.y);
                int found = -1;
                if (cell > 0 && !double.IsInfinity(cell)) {
                    int bi = Clamp((int)Math.Floor((p.x - minX) / cell), 0, grid - 1);
                    int bj = Clamp((int)Math.Floor((p.y - minY) / cell), 0, grid - 1);
                    var list = bins[bi + grid * bj];
                    if (list != null) {
                        foreach (int t in list) {
                            Index3i tri = mesh.GetTriangle(t);
                            Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                            if (ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), p2) >= 0
                                && ExactPredicates.Orient2d(new Vector2d(b.x, b.y), new Vector2d(c.x, c.y), p2) >= 0
                                && ExactPredicates.Orient2d(new Vector2d(c.x, c.y), new Vector2d(a.x, a.y), p2) >= 0) {
                                found = t;
                                break;
                            }
                        }
                    }
                }
                if (found < 0) {
                    foreach (int t in mesh.TriangleIndices()) {
                        Index3i tri = mesh.GetTriangle(t);
                        Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                        if (ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), p2) >= 0
                            && ExactPredicates.Orient2d(new Vector2d(b.x, b.y), new Vector2d(c.x, c.y), p2) >= 0
                            && ExactPredicates.Orient2d(new Vector2d(c.x, c.y), new Vector2d(a.x, a.y), p2) >= 0) {
                            found = t;
                            break;
                        }
                    }
                }
                if (found < 0) { outside++; continue; }
                Index3i ftri = mesh.GetTriangle(found);
                Vector3d va = mesh.GetVertex(ftri.a), vb = mesh.GetVertex(ftri.b), vc = mesh.GetVertex(ftri.c);
                double e = ExactVerticalErrorNormal(va, vb, vc, p);
                if (e > maxErr) { maxErr = e; worstIdx = idx; }
                if (checkEps.HasValue && ExactExceedsNormal(va, vb, vc, p, checkEps.Value))
                    violations++;
            }
            return (maxErr, outside, flipped, violations, worstIdx);
        }

        static List<Vector3d> BenchedPitScan(double x0, double y0, double size, double cell, double noiseM, int seed)
        {
            double cx = x0 + size / 2, cy = y0 + size / 2;
            var rnd = new Random(seed);
            int n = (int)Math.Round(size / cell);
            var pts = new List<Vector3d>(n * n);
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    double x = x0 + (i + rnd.NextDouble()) * cell;
                    double y = y0 + (j + rnd.NextDouble()) * cell;
                    double s = 0.45 * size - Math.Sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy));
                    double z = 100;
                    if (s > 0) {
                        double f = s % 27;
                        double depth = Math.Floor(s / 27) * 15 + (f > 20 ? (f - 20) / 7.0 * 15 : 0);
                        z = 100 - Math.Min(150, depth);
                    }
                    pts.Add(new Vector3d(x, y, z + noiseM * (rnd.NextDouble() - 0.5)));
                }
            return pts;
        }

        // ---------------------------------------------------------------- tests

        [Fact]
        public void Canary_TiltedPlane_UsesOnlyHullVertices_AndMatchesExactly()
        {
            var rnd = new Random(17);
            var pts = new List<Vector3d> {
                new Vector3d(0, 0, 7), new Vector3d(100, 0, 207),
                new Vector3d(100, 100, -93), new Vector3d(0, 100, -293)
            };
            for (int i = 0; i < 200; ++i) {
                double x = 1 + 98 * rnd.NextDouble();
                double y = 1 + 98 * rnd.NextDouble();
                pts.Add(new Vector3d(x, y, 2 * x - 3 * y + 7));
            }
            var tin = new TerrainScatteredTIN(pts) { MaxError = 1e-6 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(TerrainScatteredTINStatus.Ok, tin.Status);
            Assert.True(tin.MaxErrorMet);
            Assert.Equal(4, tin.HullVertexCount);
            Assert.Equal(0, tin.InsertedInteriorCount);
            Assert.Equal(2, tin.Result.TriangleCount);
            var (maxErr, outside, flipped, violations, _) = VerifyIndependent(tin.Result, pts, 1e-6);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
            Assert.Equal(0, violations);
            Assert.True(maxErr <= 1e-12, $"plane error {maxErr}");
            Assert.True(tin.AchievedError >= maxErr);
        }

        [Fact]
        public void Canary_ObliqueWedge_MeetsBoundForEveryPoint_AndPlacesVerticesOnCrease()
        {
            var rnd = new Random(23);
            var pts = new List<Vector3d>();
            double Z(double x, double y) => Math.Abs(0.6 * x + 0.8 * y - 60.0);
            pts.Add(new Vector3d(0, 0, Z(0, 0)));
            pts.Add(new Vector3d(100, 0, Z(100, 0)));
            pts.Add(new Vector3d(100, 100, Z(100, 100)));
            pts.Add(new Vector3d(0, 100, Z(0, 100)));
            for (int i = 0; i < 400; ++i) {
                double x = 100 * rnd.NextDouble();
                double y = 100 * rnd.NextDouble();
                pts.Add(new Vector3d(x, y, Z(x, y)));
            }
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0.1 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.True(tin.MaxErrorMet);
            var (maxErr, outside, flipped, violations, worstIdx) = VerifyIndependent(tin.Result, pts, 0.1);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
            Assert.Equal(0, violations);
            Assert.True(maxErr <= 0.1, $"maxErr={maxErr} at idx={worstIdx}");
            Assert.True(tin.AchievedError >= maxErr && tin.AchievedError <= 0.1 + tin.RoundingMargin + 1e-15);
            int nearCrease = 0;
            foreach (int v in tin.Result.VertexIndices()) {
                Vector3d p = tin.Result.GetVertex(v);
                if (p.x > 0 && p.x < 100 && p.y > 0 && p.y < 100 && Math.Abs(0.6 * p.x + 0.8 * p.y - 60.0) < 5.0)
                    nearCrease++;
            }
            Assert.True(nearCrease >= Math.Max(1, tin.InsertedInteriorCount / 2), $"nearCrease={nearCrease} / {tin.InsertedInteriorCount}");
        }

        [Fact]
        public void Canary_RaisedPointOnHullEdge_SplitsHullEdgeCleanly()
        {
            var pts = new List<Vector3d> {
                new Vector3d(0, 0, 0),
                new Vector3d(10, 0, 0),
                new Vector3d(10, 10, 0),
                new Vector3d(0, 10, 0),
                new Vector3d(5, 0, 10),   // collinear on bottom hull edge, raised by 10 m
                new Vector3d(5, 5, 0),
            };
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0.01 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(4, tin.HullVertexCount);
            Assert.Equal(2, tin.InsertedInteriorCount);
            var (maxErr, outside, flipped, violations, _) = VerifyIndependent(tin.Result, pts, 0.01);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
            Assert.Equal(0, violations);
            Assert.Equal(0, maxErr);
        }

        [Fact]
        public void Canary_BenchedPit_InUtm_MeetsExactBoundForEveryPoint()
        {
            var scan = BenchedPitScan(E0, N0, 256, 4, 0.06, 7);
            var tin = new TerrainScatteredTIN(scan) { MaxError = 0.2 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.True(tin.MaxErrorMet);
            Assert.Equal(0, tin.DuplicateCount);
            var (maxErr, outside, flipped, violations, worstIdx) = VerifyIndependent(tin.Result, scan, 0.2);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
            Assert.Equal(0, violations);
            Assert.True(maxErr <= 0.2, $"independent maxErr={maxErr} at idx={worstIdx}");
            Assert.True(tin.AchievedError >= maxErr, $"AchievedError {tin.AchievedError} < exact {maxErr}");
            Assert.True(tin.AchievedError <= 0.2 + 1e-9, $"AchievedError {tin.AchievedError} too high");
        }

        [Fact]
        public void ZeroMaxError_InterpolatesEveryUniquePointExactly()
        {
            var rnd = new Random(99);
            var pts = new List<Vector3d>();
            for (int i = 0; i < 80; ++i) {
                double x = 50 * rnd.NextDouble();
                double y = 50 * rnd.NextDouble();
                pts.Add(new Vector3d(x, y, Math.Sin(x * 0.2) * Math.Cos(y * 0.17) * 5));
            }
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.True(tin.MaxErrorMet);
            Assert.Equal(pts.Count, tin.Result.VertexCount);
            var (maxErr, outside, flipped, violations, _) = VerifyIndependent(tin.Result, pts, 0);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
            Assert.Equal(0, violations);
            Assert.Equal(0, maxErr);
        }

        [Fact]
        public void ExactBoundaryThreshold_TiltedTriangle_UsesExactBigIntegerCheck()
        {
            // Tilted triangle in UTM coordinates where exact height at (E0+1, N0+1) is 100 + 2/3,
            // which is strictly irrational in binary64. Choose pz = 101 so exact error is 1/3.
            // With MaxError = exact upper double vs lower double of |z_TIN - pz|, ExactExceeds decides cleanly.
            var a = new Vector3d(E0, N0, 100.0);
            var b = new Vector3d(E0 + 3.0, N0, 101.0);
            var c = new Vector3d(E0, N0 + 3.0, 101.0);
            var p = new Vector3d(E0 + 1.0, N0 + 1.0, 101.0); // exact plane z = 100 + 2/3, exact error = 1/3
            var pts = new List<Vector3d> { a, b, c, p };

            double eps = 1.0 / 3.0; // nearest double to 1/3 is 6004799503160661 * 2^-54 < 1/3
            Assert.True(ExactExceedsNormal(a, b, c, p, eps), "nearest double to 1/3 is strictly below exact 1/3");
            var tinBelow = new TerrainScatteredTIN(pts) { MaxError = eps };
            Assert.True(tinBelow.Compute(), tinBelow.Message);
            Assert.Equal(1, tinBelow.InsertedInteriorCount);

            double epsAbove = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(eps) + 1);
            Assert.False(ExactExceedsNormal(a, b, c, p, epsAbove), "next double above 1/3 is strictly above exact 1/3");
            var tinAbove = new TerrainScatteredTIN(pts) { MaxError = epsAbove };
            Assert.True(tinAbove.Compute(), tinAbove.Message);
            Assert.Equal(0, tinAbove.InsertedInteriorCount);
            var (_, _, flipped, violations, _) = VerifyIndependent(tinAbove.Result, pts, epsAbove);
            Assert.Equal(0, flipped);
            Assert.Equal(0, violations);
        }

        [Fact]
        public void ExactBoundaryThreshold_OnExactSliver_InsertsWhenDoubleRoundsDown()
        {
            // Very flat sliver with large z difference in UTM frame: exact error equals 10.0 * (1/3) vs nearest double.
            double zOff = 1e-12;
            var a = new Vector3d(E0, N0, 100.0);
            var b = new Vector3d(E0 + 100.0, N0, 100.0 + 3.0);
            var c = new Vector3d(E0 + 50.0, N0 + 1e-9, 100.0);
            // Midpoint of a-b is (E0+50, N0, 101.5); shift slightly inside by 0.5e-9 -> near edge a-b.
            var p = new Vector3d(E0 + 50.0, N0 + 0.25e-9, 101.5 + zOff);
            var pts = new List<Vector3d> { a, b, c, p };
            double exactErr = ExactVerticalErrorNormal(a, b, c, p);
            double epsTight = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(exactErr) - 2);
            var tin = new TerrainScatteredTIN(pts) { MaxError = epsTight };
            Assert.True(tin.Compute(), tin.Message);
            var (_, outside, flipped, violations, _) = VerifyIndependent(tin.Result, pts, epsTight);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
            Assert.Equal(0, violations);
            Assert.Equal(1, tin.InsertedInteriorCount);
        }

        [Fact]
        public void SubnormalAndMixedExponent_PreservesExactBound()
        {
            // 1. Small normal XY (~1e-158) whose cross-product terms are subnormal (~1e-316).
            double s = 1e-158;
            var ptsSmall = new List<Vector3d> {
                new Vector3d(0, 0, 0),
                new Vector3d(s, 0, 0),
                new Vector3d(s, s, 0),
                new Vector3d(0, s, 0),
                new Vector3d(0.5 * s, 0.5 * s, 1e-312), // subnormal z error
            };
            var tinZero = new TerrainScatteredTIN(ptsSmall) { MaxError = 0 };
            Assert.True(tinZero.Compute(), tinZero.Message);
            Assert.Equal(1, tinZero.InsertedInteriorCount);
            var (maxErr0, out0, flip0, viol0, _) = VerifyIndependent(tinZero.Result, ptsSmall, 0, checkOverlaps: false);
            Assert.Equal(0, out0);
            Assert.Equal(0, flip0);
            Assert.Equal(0, viol0);
            Assert.Equal(0, maxErr0);

            // Subnormal MaxError strictly below 1e-312 must insert the point; strictly above must omit it.
            var tinSubBelow = new TerrainScatteredTIN(ptsSmall) { MaxError = 5e-313 };
            Assert.True(tinSubBelow.Compute(), tinSubBelow.Message);
            Assert.Equal(1, tinSubBelow.InsertedInteriorCount);

            var tinSubAbove = new TerrainScatteredTIN(ptsSmall) { MaxError = 2e-312 };
            Assert.True(tinSubAbove.Compute(), tinSubAbove.Message);
            Assert.Equal(0, tinSubAbove.InsertedInteriorCount);

            // 2. Mixed exponent inside [0, 1] with a tiny sliver near the origin.
            var ptsMixed = new List<Vector3d> {
                new Vector3d(0, 0, 0),
                new Vector3d(1, 0, 0),
                new Vector3d(0, 1, 0),
                new Vector3d(1e-158, 1e-158, 1e-160),
                new Vector3d(0.5e-158, 0.5e-158, 0),
            };
            var tinMixed = new TerrainScatteredTIN(ptsMixed) { MaxError = 0 };
            Assert.True(tinMixed.Compute(), tinMixed.Message);
            var (mErr, mOut, mFlip, mViol, _) = VerifyIndependent(tinMixed.Result, ptsMixed, 0, checkOverlaps: false);
            Assert.Equal(0, mOut);
            Assert.Equal(0, mFlip);
            Assert.Equal(0, mViol);
            Assert.Equal(0, mErr);
        }

        [Theory]
        [InlineData(DuplicateHeightMode.Mean, 12.0, 2.0)]
        [InlineData(DuplicateHeightMode.First, 10.0, 4.0)]
        [InlineData(DuplicateHeightMode.Min, 10.0, 4.0)]
        [InlineData(DuplicateHeightMode.Max, 14.0, 4.0)]
        public void DuplicateXY_ReportsCountAndSpread_AndRespectsMode(DuplicateHeightMode mode, double expectedZ, double expectedRawErr)
        {
            var pts = new List<Vector3d> {
                new Vector3d(0.0, 0.0, 0),
                new Vector3d(10, 0, 0),
                new Vector3d(10, 10, 0),
                new Vector3d(0, 10, 0),
                new Vector3d(5.0, 5.0, 10.0),
                new Vector3d(5.0, 5.0, 14.0),
                new Vector3d(-0.0, -0.0, 0.0),
            };
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0.1, DuplicateMode = mode };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(2, tin.DuplicateCount);
            Assert.True(tin.MaxDuplicateSpread >= 4.0 && tin.MaxDuplicateSpread <= 4.0 + 1e-13,
                $"MaxDuplicateSpread={tin.MaxDuplicateSpread}");
            Vector3d centerV = tin.Result.Vertices().First(v => v.x == 5.0 && v.y == 5.0);
            Assert.Equal(expectedZ, centerV.z);
            Assert.True(tin.RawAchievedError >= expectedRawErr, $"raw {tin.RawAchievedError} vs {expectedRawErr}");
        }

        [Fact]
        public void DuplicateXY_Mean_IsInputOrderIndependent_BitForBit()
        {
            var ptsA = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(10, 10, 0), new Vector3d(0, 10, 0),
                new Vector3d(5, 5, 1.0), new Vector3d(5, 5, 1.0 + 1e-15), new Vector3d(5, 5, 1.0 + 3e-15), new Vector3d(5, 5, 2.0)
            };
            var ptsB = new List<Vector3d>(ptsA);
            ptsB.Reverse();
            var tinA = new TerrainScatteredTIN(ptsA) { MaxError = 0.1, DuplicateMode = DuplicateHeightMode.Mean };
            var tinB = new TerrainScatteredTIN(ptsB) { MaxError = 0.1, DuplicateMode = DuplicateHeightMode.Mean };
            Assert.True(tinA.Compute() && tinB.Compute());
            Assert.Equal(tinA.Result.VertexCount, tinB.Result.VertexCount);
            for (int v = 0; v < tinA.Result.VertexCount; ++v)
                Assert.Equal(tinA.Result.GetVertex(v), tinB.Result.GetVertex(v));
        }

        [Fact]
        public void NonFiniteAndOutOfRangePoints_AreSkippedAndCounted()
        {
            var pts = new List<Vector3d> {
                new Vector3d(0, 0, 0),
                new Vector3d(10, 0, 0),
                new Vector3d(0, 10, 0),
                new Vector3d(double.NaN, 1, 1),
                new Vector3d(1, double.PositiveInfinity, 1),
                new Vector3d(1, 1, double.NegativeInfinity),
                new Vector3d(1e80, 1, 1),
            };
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0.1 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(4, tin.SkippedNonFiniteCount);
            Assert.Equal(3, tin.Result.VertexCount);
        }

        [Fact]
        public void InvalidInputs_MaxVertices_AndCancellation_ReportHonestStatus()
        {
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput, InvokeStatus(new TerrainScatteredTIN(null)));
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput, InvokeStatus(new TerrainScatteredTIN(new List<Vector3d>()) { MaxError = -1 }));
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput, InvokeStatus(new TerrainScatteredTIN(new List<Vector3d>()) { MaxError = double.NaN }));
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput, InvokeStatus(new TerrainScatteredTIN(new List<Vector3d>()) { MaxError = double.PositiveInfinity }));
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput, InvokeStatus(new TerrainScatteredTIN(new List<Vector3d>()) { MaxVertices = 2 }));
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput, InvokeStatus(new TerrainScatteredTIN(new List<Vector3d>()) { DuplicateMode = (DuplicateHeightMode)99 }));
            Assert.Equal(TerrainScatteredTINStatus.TooFewPoints, InvokeStatus(new TerrainScatteredTIN(new List<Vector3d> { new Vector3d(double.NaN, 0, 0), new Vector3d(0, double.NaN, 0), new Vector3d(1e80, 0, 0) })));
            Assert.Equal(TerrainScatteredTINStatus.TooFewPoints, InvokeStatus(new TerrainScatteredTIN(new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0) })));
            Assert.Equal(TerrainScatteredTINStatus.TooFewPoints, InvokeStatus(new TerrainScatteredTIN(new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(0, 0, 5), new Vector3d(1, 0, 0), new Vector3d(1, 0, 2) })));
            Assert.Equal(TerrainScatteredTINStatus.CollinearPoints, InvokeStatus(new TerrainScatteredTIN(new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(1, 1, 0), new Vector3d(2, 2, 5)
            })));

            var scan = BenchedPitScan(0, 0, 128, 4, 0.05, 3);
            var capped = new TerrainScatteredTIN(scan) { MaxError = 0.01, MaxVertices = 60 };
            Assert.False(capped.Compute());
            Assert.Equal(TerrainScatteredTINStatus.VertexLimitReached, capped.Status);
            Assert.False(capped.MaxErrorMet);
            Assert.NotNull(capped.Result);
            Assert.True(capped.HullVertexCount <= 60);
            Assert.True(capped.Result.VertexCount <= 60);
            Assert.True(capped.AchievedError > 0.01);

            var belowHull = new TerrainScatteredTIN(scan) { MaxError = 0.01, MaxVertices = 5 };
            Assert.False(belowHull.Compute());
            Assert.Equal(TerrainScatteredTINStatus.VertexLimitReached, belowHull.Status);
            Assert.Equal(belowHull.HullVertexCount, belowHull.Result.VertexCount);
            Assert.Contains("HullVertexCount", belowHull.Message);

            // When error is already <= MaxError, hull alone succeeds even if MaxVertices < HullVertexCount.
            var belowHullOk = new TerrainScatteredTIN(scan) { MaxError = 1000.0, MaxVertices = 5 };
            Assert.True(belowHullOk.Compute(), belowHullOk.Message);
            Assert.Equal(TerrainScatteredTINStatus.Ok, belowHullOk.Status);
            Assert.True(belowHullOk.MaxErrorMet);

            // Null CancelF behaves as non-cancelling.
            var noCancel = new TerrainScatteredTIN(scan) { MaxError = 0.2, CancelF = null };
            Assert.True(noCancel.Compute(), noCancel.Message);

            // Cancellation followed by reuse on the same instance succeeds cleanly.
            int checks = 0;
            var reusable = new TerrainScatteredTIN(scan) { MaxError = 0.05, CancelF = () => ++checks > 5 };
            Assert.False(reusable.Compute());
            Assert.Equal(TerrainScatteredTINStatus.Cancelled, reusable.Status);
            Assert.Null(reusable.Result);
            reusable.CancelF = null;
            Assert.True(reusable.Compute(), reusable.Message);
            Assert.Equal(TerrainScatteredTINStatus.Ok, reusable.Status);
            Assert.True(reusable.MaxErrorMet);
        }

        static TerrainScatteredTINStatus InvokeStatus(TerrainScatteredTIN tin)
        {
            Assert.False(tin.Compute());
            Assert.Null(tin.Result);
            return tin.Status;
        }

        [Fact]
        public void PowerOfTwoScaling_IsBitIdentical_AcrossWideExponents()
        {
            var pts = BenchedPitScan(E0, N0, 128, 4, 0.05, 11);
            var baseTin = new TerrainScatteredTIN(pts) { MaxError = 0.25 };
            Assert.True(baseTin.Compute(), baseTin.Message);

            foreach (int k in new[] { -50, -5, 1, 7, 50 }) {
                double s = Math.Pow(2, k);
                var scaledPts = pts.Select(p => new Vector3d(p.x * s, p.y * s, p.z * s)).ToList();
                var scaledTin = new TerrainScatteredTIN(scaledPts) { MaxError = 0.25 * s };
                Assert.True(scaledTin.Compute(), scaledTin.Message);
                Assert.Equal(baseTin.Result.VertexCount, scaledTin.Result.VertexCount);
                Assert.Equal(baseTin.Result.TriangleCount, scaledTin.Result.TriangleCount);
                Assert.Equal(baseTin.HullVertexCount, scaledTin.HullVertexCount);
                Assert.Equal(baseTin.InsertedInteriorCount, scaledTin.InsertedInteriorCount);

                var bTris = baseTin.Result.Triangles().ToList();
                var sTris = scaledTin.Result.Triangles().ToList();
                for (int i = 0; i < bTris.Count; ++i)
                    Assert.Equal(bTris[i], sTris[i]);
                for (int v = 0; v < baseTin.Result.VertexCount; ++v) {
                    Vector3d bp = baseTin.Result.GetVertex(v), sp = scaledTin.Result.GetVertex(v);
                    Assert.Equal(bp.x * s, sp.x);
                    Assert.Equal(bp.y * s, sp.y);
                    Assert.Equal(bp.z * s, sp.z);
                }
            }
        }

        [Fact]
        public void Translation_And_RotationReflection_PreserveExactBound()
        {
            var scan = BenchedPitScan(0, 0, 128, 4, 0.05, 13);
            var local = new TerrainScatteredTIN(scan) { MaxError = 0.2 };
            Assert.True(local.Compute(), local.Message);

            var utmPts = scan.Select(p => new Vector3d(p.x + E0, p.y + N0, p.z)).ToList();
            var utm = new TerrainScatteredTIN(utmPts) { MaxError = 0.2 };
            Assert.True(utm.Compute(), utm.Message);
            Assert.Equal(local.HullVertexCount, utm.HullVertexCount);
            var (_, uOut, uFlip, uViol, _) = VerifyIndependent(utm.Result, utmPts, 0.2);
            Assert.Equal(0, uOut);
            Assert.Equal(0, uFlip);
            Assert.Equal(0, uViol);

            double[] angles = { Math.PI / 2, Math.PI, 3 * Math.PI / 2, 37.0 * Math.PI / 180.0 };
            foreach (double ang in angles) {
                double cs = Math.Cos(ang), sn = Math.Sin(ang);
                var rot = scan.Select(p => new Vector3d(cs * p.x - sn * p.y, sn * p.x + cs * p.y, p.z)).ToList();
                var rTin = new TerrainScatteredTIN(rot) { MaxError = 0.2 };
                Assert.True(rTin.Compute(), rTin.Message);
                var (_, rOut, rFlip, rViol, _) = VerifyIndependent(rTin.Result, rot, 0.2);
                Assert.Equal(0, rOut);
                Assert.Equal(0, rFlip);
                Assert.Equal(0, rViol);
            }
            var refl = scan.Select(p => new Vector3d(-p.x, p.y, p.z)).ToList();
            var fTin = new TerrainScatteredTIN(refl) { MaxError = 0.2 };
            Assert.True(fTin.Compute(), fTin.Message);
            var (_, fOut, fFlip, fViol, _) = VerifyIndependent(fTin.Result, refl, 0.2);
            Assert.Equal(0, fOut);
            Assert.Equal(0, fFlip);
            Assert.Equal(0, fViol);
        }

        [Fact]
        public void Reuse_Determinism_And_InputOrderInvariance()
        {
            var scan = BenchedPitScan(E0, N0, 128, 4, 0.05, 5);
            var tin = new TerrainScatteredTIN(scan) { MaxError = 0.2 };
            Assert.True(tin.Compute(), tin.Message);
            var freshVerts = tin.Result.Vertices().ToList();
            var freshTris = tin.Result.Triangles().ToList();
            double e1 = tin.AchievedError;

            tin.MaxError = 0.5;
            Assert.True(tin.Compute(), tin.Message);
            Assert.True(tin.Result.VertexCount < freshVerts.Count);
            tin.MaxError = 0.2;
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(freshVerts, tin.Result.Vertices().ToList());
            Assert.Equal(freshTris, tin.Result.Triangles().ToList());
            Assert.Equal(e1, tin.AchievedError);

            tin.MaxError = -1;
            Assert.False(tin.Compute());
            Assert.Null(tin.Result);
            Assert.False(tin.MaxErrorMet);

            var rnd = new Random(77);
            var shuffled = scan.OrderBy(_ => rnd.Next()).ToList();
            var tin2 = new TerrainScatteredTIN(shuffled) { MaxError = 0.2 };
            Assert.True(tin2.Compute(), tin2.Message);
            Assert.Equal(freshVerts, tin2.Result.Vertices().ToList());
            Assert.Equal(freshTris, tin2.Result.Triangles().ToList());
            Assert.Equal(e1, tin2.AchievedError);
        }

        [Fact]
        public void DuplicateXY_ExceedingMaxError_ReportsRawMaxErrorMetFalse_AndMessage()
        {
            var pts = new List<Vector3d> {
                new Vector3d(0, 0, 0),
                new Vector3d(10, 0, 0),
                new Vector3d(10, 10, 0),
                new Vector3d(0, 10, 0),
                new Vector3d(5, 4, 0),
                new Vector3d(5, 4, 10),
            };
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0.2, DuplicateMode = DuplicateHeightMode.Mean };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(TerrainScatteredTINStatus.Ok, tin.Status);
            Assert.True(tin.MaxErrorMet);
            Assert.False(tin.RawMaxErrorMet);
            Assert.True(tin.RawAchievedError >= 5.0, $"RawAchievedError={tin.RawAchievedError}");
            Assert.True(tin.MaxDuplicateSpread >= 10.0, $"MaxDuplicateSpread={tin.MaxDuplicateSpread}");
            Assert.False(string.IsNullOrWhiteSpace(tin.Message));
            Assert.Contains("duplicates", tin.Message, StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void DuplicateXY_NonInsertedDuplicate_UpdatesRawAchievedErrorAndRawMaxErrorMet()
        {
            // Mean height is 0.0 (lies directly on the flat z=0 square), so (5,5) is never inserted,
            // yet the raw duplicate points at z=-0.3 and z=+0.3 exceed MaxError=0.2.
            var pts = new List<Vector3d> {
                new Vector3d(0, 0, 0),
                new Vector3d(10, 0, 0),
                new Vector3d(10, 10, 0),
                new Vector3d(0, 10, 0),
                new Vector3d(5, 5, -0.3),
                new Vector3d(5, 5, 0.3),
            };
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0.2, DuplicateMode = DuplicateHeightMode.Mean };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(TerrainScatteredTINStatus.Ok, tin.Status);
            Assert.Equal(4, tin.Result.VertexCount);
            Assert.Equal(0, tin.InsertedInteriorCount);
            Assert.True(tin.MaxErrorMet);
            Assert.False(tin.RawMaxErrorMet);
            Assert.True(tin.RawAchievedError >= 0.3, $"RawAchievedError={tin.RawAchievedError}");
            Assert.Equal(0.0, tin.AchievedError);
            Assert.False(string.IsNullOrWhiteSpace(tin.Message));
        }

        [Fact]
        public void ExtremeSeparateXYAndZScaling_PreservesExactBound()
        {
            var rng = new Random(1234);
            var basePts = new List<Vector3d>(300);
            for (int i = 0; i < 300; ++i) {
                double x = rng.NextDouble() * 100.0;
                double y = rng.NextDouble() * 100.0;
                double z = 10.0 * Math.Sin(x * 0.07) * Math.Cos(y * 0.05) + (rng.NextDouble() - 0.5) * 2.0;
                basePts.Add(new Vector3d(x, y, z));
            }
            double baseEps = 0.5;
            var baseTin = new TerrainScatteredTIN(basePts) { MaxError = baseEps };
            Assert.True(baseTin.Compute(), baseTin.Message);
            int expectedTris = baseTin.Result.TriangleCount;

            (int kxy, int kz)[] cases = { (-300, -800), (-440, -650), (-470, -600), (215, -900) };
            foreach (var (kxy, kz) in cases) {
                double sxy = Math.Pow(2.0, kxy);
                double sz = Math.Pow(2.0, kz);
                var pts = basePts.Select(p => new Vector3d(p.x * sxy, p.y * sxy, p.z * sz)).ToList();
                double eps = baseEps * sz;
                var tin = new TerrainScatteredTIN(pts) { MaxError = eps };
                Assert.True(tin.Compute(), $"kxy={kxy}, kz={kz}: {tin.Message}");
                Assert.Equal(TerrainScatteredTINStatus.Ok, tin.Status);
                Assert.True(tin.MaxErrorMet);
                Assert.True(tin.RawMaxErrorMet);
                Assert.Equal(expectedTris, tin.Result.TriangleCount);
                Assert.True(tin.AchievedError <= eps * 1.0001, $"kxy={kxy}, kz={kz}: ach={tin.AchievedError} eps={eps}");
                var (_, outCnt, flip, viol, _) = VerifyIndependent(tin.Result, pts, eps, checkOverlaps: false);
                Assert.Equal(0, outCnt);
                Assert.Equal(0, flip);
                Assert.Equal(0, viol);
            }
        }

        [Fact]
        public void CachedEval_MarginIsSoundAndTight_OnRandomUtmSlivers()
        {
            // Verifies the cached plane error margin against the exact BigInteger plane-normal error
            // on both ill-conditioned UTM slivers and near-origin tilted triangles where cancellation
            // drives |err - exact| up to ~0.5% of margin. Kills dividing the cached margin by 6400.
            var rng = new Random(9001);
            double maxRatio = 0.0;
            int cachedCount = 0;

            for (int iter = 0; iter < 4000; ++iter) {
                double ax, ay, az, bx, by, bz, cx, cy, cz, px, py, pz;
                if (iter < 2000) {
                    az = 100.0 + (rng.NextDouble() - 0.5) * 20.0;
                    ax = E0 + rng.NextDouble() * 500.0;
                    ay = N0 + rng.NextDouble() * 500.0;
                    double dx1 = 0.5 + rng.NextDouble() * 50.0;
                    double dy1 = (rng.NextDouble() - 0.5) * 50.0;
                    double tSliver = Math.Pow(10.0, -2.0 - rng.NextDouble() * 11.0);
                    double dx2 = dx1 * (0.3 + rng.NextDouble() * 0.6) - dy1 * tSliver;
                    double dy2 = dy1 * (0.3 + rng.NextDouble() * 0.6) + dx1 * tSliver;
                    bx = ax + dx1; by = ay + dy1; bz = az + (rng.NextDouble() - 0.5) * 40.0;
                    cx = ax + dx2; cy = ay + dy2; cz = az + (rng.NextDouble() - 0.5) * 40.0;
                    if (ExactPredicates.Orient2d(new Vector2d(ax, ay), new Vector2d(bx, by), new Vector2d(cx, cy)) <= 0) {
                        (bx, cx) = (cx, bx); (by, cy) = (cy, by); (bz, cz) = (cz, bz);
                        if (ExactPredicates.Orient2d(new Vector2d(ax, ay), new Vector2d(bx, by), new Vector2d(cx, cy)) <= 0)
                            continue;
                    }
                    double u = 0.1 + 0.35 * rng.NextDouble();
                    double v = 0.1 + 0.35 * rng.NextDouble();
                    px = ax + u * (bx - ax) + v * (cx - ax);
                    py = ay + u * (by - ay) + v * (cy - ay);
                    pz = az + u * (bz - az) + v * (cz - az) + (rng.NextDouble() - 0.5) * 2.0;
                } else {
                    ax = rng.NextDouble() * 1e-2;
                    ay = rng.NextDouble() * 1e-2;
                    az = 100.0;
                    bx = ax + 1.0 + rng.NextDouble();
                    by = ay + rng.NextDouble() * 0.01;
                    bz = 100.1;
                    cx = ax + rng.NextDouble() * 0.01;
                    cy = ay + 1.0 + rng.NextDouble();
                    cz = 100.1;
                    double u = 0.2 + 0.2 * rng.NextDouble();
                    double v = 0.2 + 0.2 * rng.NextDouble();
                    px = ax + u * (bx - ax) + v * (cx - ax);
                    py = ay + u * (by - ay) + v * (cy - ay);
                    pz = az + 0.1 * (u + v);
                }

                TerrainScatteredTIN.DebugEvalCached(ax, ay, az, bx, by, bz, cx, cy, cz, px, py, pz, 0.2,
                    out double err, out double margin, out bool exactFallback);
                if (exactFallback) continue;
                cachedCount++;

                double exact = ExactVerticalErrorNormal(
                    new Vector3d(ax, ay, az), new Vector3d(bx, by, bz), new Vector3d(cx, cy, cz), new Vector3d(px, py, pz));
                double diff = Math.Abs(err - exact);
                Assert.True(diff <= margin, $"iter={iter}: |err-exact|={diff} > margin={margin}");
                if (margin > 0) {
                    double ratio = diff / margin;
                    if (ratio > maxRatio) maxRatio = ratio;
                }
            }

            Assert.True(cachedCount > 500, $"expected many cached evaluations, got {cachedCount}");
            Assert.True(maxRatio > 1.0 / 6400.0, $"max |err-exact|/margin={maxRatio} too small to kill margin/6400 mutant");
        }

        [Fact]
        public void RejectFilter_MarginPreventsFalseInsert_NearThreshold()
        {
            // Construct valid CCW local sliver triangles where double err rounds strictly above exact error
            // (errD > exact && errD - margin < exact). Setting MaxError = exact must NOT trigger insertion.
            var rng = new Random(9001);
            int tested = 0;
            for (int iter = 0; iter < 5000 && tested < 5; ++iter) {
                double ax = (rng.NextDouble() - 0.5) * 20.0;
                double ay = (rng.NextDouble() - 0.5) * 20.0;
                double az = (rng.NextDouble() - 0.5) * 20.0;
                double dx1 = 0.5 + rng.NextDouble() * 4.5;
                double dy1 = (rng.NextDouble() - 0.5) * 10.0;
                double tSliver = Math.Pow(10.0, -3.0 - 9.0 * rng.NextDouble());
                double k = 0.3 + 0.6 * rng.NextDouble();
                double dx2 = dx1 * k - dy1 * tSliver;
                double dy2 = dy1 * k + dx1 * tSliver;
                double bx = ax + dx1, by = ay + dy1, bz = az + (rng.NextDouble() - 0.5) * 40.0;
                double cx = ax + dx2, cy = ay + dy2, cz = az + (rng.NextDouble() - 0.5) * 40.0;
                if (ExactPredicates.Orient2d(new Vector2d(ax, ay), new Vector2d(bx, by), new Vector2d(cx, cy)) <= 0)
                    continue;
                double u = 0.1 + 0.35 * rng.NextDouble();
                double v = 0.1 + 0.35 * rng.NextDouble();
                double px = ax + u * (bx - ax) + v * (cx - ax);
                double py = ay + u * (by - ay) + v * (cy - ay);
                double pz = az + u * (bz - az) + v * (cz - az) + (rng.NextDouble() - 0.5) * 4.0;
                TerrainScatteredTIN.DebugEvalCached(ax, ay, az, bx, by, bz, cx, cy, cz, px, py, pz, 1.0,
                    out double errD, out double margin, out bool fb);
                if (fb || margin <= 0) continue;
                double exact = ExactVerticalErrorNormal(
                    new Vector3d(ax, ay, az), new Vector3d(bx, by, bz), new Vector3d(cx, cy, cz), new Vector3d(px, py, pz));
                if (errD > exact && errD - margin < exact) {
                    var pts = new List<Vector3d> {
                        new Vector3d(ax, ay, az),
                        new Vector3d(bx, by, bz),
                        new Vector3d(cx, cy, cz),
                        new Vector3d(px, py, pz),
                    };
                    var tin = new TerrainScatteredTIN(pts) { MaxError = exact };
                    Assert.True(tin.Compute(), tin.Message);
                    Assert.Equal(3, tin.Result.VertexCount);
                    Assert.Equal(0, tin.InsertedInteriorCount);
                    tested++;
                }
            }
            Assert.True(tested > 0, "failed to construct a point where double err rounds strictly above exact error");
        }

        [Fact]
        public void SimilarityAll_PreservesExactBound_AndPow2BitIdentity()
        {
            // Gentle rolling height field stays single-valued under all 3D rotations in Similarity.All().
            var scan = new List<Vector3d>();
            var rng = new Random(31);
            for (int j = 0; j < 20; ++j)
                for (int i = 0; i < 20; ++i) {
                    double x = i * 2.0 + rng.NextDouble() * 0.4;
                    double y = j * 2.0 + rng.NextDouble() * 0.4;
                    double z = 2.0 * Math.Sin(x * 0.12) * Math.Cos(y * 0.12);
                    scan.Add(new Vector3d(x, y, z));
                }
            double baseEps = 0.25;
            var baseTin = new TerrainScatteredTIN(scan) { MaxError = baseEps };
            Assert.True(baseTin.Compute(), baseTin.Message);

            foreach (Similarity sim in Similarity.All()) {
                var pts = scan.Select(p => sim.Apply(p)).ToList();
                double eps = sim.ApplyLength(baseEps);
                var tin = new TerrainScatteredTIN(pts) { MaxError = eps };
                Assert.True(tin.Compute(), $"{sim.Name}: {tin.Message}");
                Assert.Equal(TerrainScatteredTINStatus.Ok, tin.Status);
                Assert.True(tin.MaxErrorMet, sim.Name);
                Assert.True(tin.RawMaxErrorMet, sim.Name);
                var (_, outCnt, flip, viol, _) = VerifyIndependent(tin.Result, pts, eps, checkOverlaps: false);
                Assert.Equal(0, outCnt);
                Assert.Equal(0, flip);
                Assert.Equal(0, viol);
                if (sim.IsExact) {
                    Assert.Equal(baseTin.Result.VertexCount, tin.Result.VertexCount);
                    Assert.Equal(baseTin.Result.TriangleCount, tin.Result.TriangleCount);
                    for (int v = 0; v < baseTin.Result.VertexCount; ++v) {
                        Vector3d bp = baseTin.Result.GetVertex(v), sp = tin.Result.GetVertex(v);
                        Assert.Equal(bp.x * sim.Scale, sp.x);
                        Assert.Equal(bp.y * sim.Scale, sp.y);
                        Assert.Equal(bp.z * sim.Scale, sp.z);
                    }
                }
            }
        }

        [Fact]
        public void LargeStarFan_LocatesAllPoints_AndReportsZeroViolations()
        {
            // Forces nd > 64 (StarFanLocator path) on a 200-vertex circle hull with 400 interior points.
            var rng = new Random(55);
            var pts = new List<Vector3d>(600);
            int hullN = 200;
            for (int i = 0; i < hullN; ++i) {
                double a = 2.0 * Math.PI * i / hullN;
                pts.Add(new Vector3d(1000.0 * Math.Cos(a), 1000.0 * Math.Sin(a), 0.0));
            }
            for (int i = 0; i < 400; ++i) {
                double r = rng.NextDouble() * 20.0;
                double a = 2.0 * Math.PI * rng.NextDouble();
                pts.Add(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), (rng.NextDouble() - 0.5) * 4.0));
            }
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0.2 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(hullN, tin.HullVertexCount);
            var (_, outCnt, flip, viol, _) = VerifyIndependent(tin.Result, pts, 0.2, checkOverlaps: false);
            Assert.Equal(0, outCnt);
            Assert.Equal(0, flip);
            Assert.Equal(0, viol);
        }

        [Fact]
        public void SkippedPoints_AreMentionedInMessage()
        {
            var pts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(0, 10, 0),
                new Vector3d(1e80, 0, 0),
            };
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0.1 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(1, tin.SkippedNonFiniteCount);
            Assert.Contains("Skipped 1", tin.Message);
        }

        [Fact]
        public void TerrainScatteredTINExample_RunsAndMeetsBound()
        {
            var tin = g3.Examples.TerrainScatteredTINExample.Run(0.2);
            Assert.Equal(TerrainScatteredTINStatus.Ok, tin.Status);
            Assert.True(tin.MaxErrorMet);
            Assert.True(tin.RawMaxErrorMet);
            Assert.True(tin.Result.TriangleCount > 0);
        }

        [Fact]
        public void DuplicateFreeCloud_ReportsRawMaxErrorMetTrue_AndEmptyMessage()
        {
            // Flat 10x10 grid at z=5 with MaxError=0.
            var flat = new List<Vector3d>(100);
            for (int j = 0; j < 10; ++j)
                for (int i = 0; i < 10; ++i)
                    flat.Add(new Vector3d(i, j, 5.0));
            var tinFlat = new TerrainScatteredTIN(flat) { MaxError = 0.0 };
            Assert.True(tinFlat.Compute(), tinFlat.Message);
            Assert.Equal(TerrainScatteredTINStatus.Ok, tinFlat.Status);
            Assert.Equal(0, tinFlat.DuplicateCount);
            Assert.True(tinFlat.MaxErrorMet);
            Assert.True(tinFlat.RawMaxErrorMet);
            Assert.Equal("", tinFlat.Message);

            // Height steps of exactly 1 with MaxError=1 and MaxError=0.5 (no duplicates).
            var steps = new List<Vector3d>(100);
            for (int j = 0; j < 10; ++j)
                for (int i = 0; i < 10; ++i)
                    steps.Add(new Vector3d(i, j, (i >= 5 ? 1.0 : 0.0)));
            foreach (double eps in new[] { 1.0, 0.5 }) {
                var tinStep = new TerrainScatteredTIN(steps) { MaxError = eps };
                Assert.True(tinStep.Compute(), tinStep.Message);
                Assert.Equal(TerrainScatteredTINStatus.Ok, tinStep.Status);
                Assert.Equal(0, tinStep.DuplicateCount);
                Assert.True(tinStep.MaxErrorMet);
                Assert.True(tinStep.RawMaxErrorMet);
                Assert.Equal("", tinStep.Message);
            }
        }

        [Fact]
        public void ExactDupOverMax_KillsMutantOnBoundaryDuplicate()
        {
            // Corners at z=-10 guarantee the duplicate at (5, 4) is inserted (InsertedInteriorCount == 1),
            // so exactDupOverMax is the sole check deciding RawMaxErrorMet.
            var exactAt = new List<Vector3d> {
                new Vector3d(0, 0, -10), new Vector3d(10, 0, -10),
                new Vector3d(10, 10, -10), new Vector3d(0, 10, -10),
                new Vector3d(5, 4, 0.0), new Vector3d(5, 4, 0.5),
            };
            var tinAt = new TerrainScatteredTIN(exactAt) { MaxError = 0.25, DuplicateMode = DuplicateHeightMode.Mean };
            Assert.True(tinAt.Compute(), tinAt.Message);
            Assert.Equal(1, tinAt.InsertedInteriorCount);
            Assert.True(tinAt.MaxErrorMet);
            Assert.True(tinAt.RawMaxErrorMet, $"expected exact boundary raw error to pass: {tinAt.Message}");
            Assert.Equal("", tinAt.Message);

            // Nudging zMax by 2^-48 pushes the exact half-spread strictly above MaxError=0.25 (kills removing exactDupOverMax).
            var exactOver = new List<Vector3d> {
                new Vector3d(0, 0, -10), new Vector3d(10, 0, -10),
                new Vector3d(10, 10, -10), new Vector3d(0, 10, -10),
                new Vector3d(5, 4, 0.0), new Vector3d(5, 4, 0.5 + Math.Pow(2.0, -48)),
            };
            var tinOver = new TerrainScatteredTIN(exactOver) { MaxError = 0.25, DuplicateMode = DuplicateHeightMode.Mean };
            Assert.True(tinOver.Compute(), tinOver.Message);
            Assert.Equal(1, tinOver.InsertedInteriorCount);
            Assert.True(tinOver.MaxErrorMet);
            Assert.False(tinOver.RawMaxErrorMet);
            Assert.Contains("duplicates", tinOver.Message, StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void IndexedMaxHeap_RandomizedOperations_MatchLinearScan()
        {
            const int nSlots = 512;
            var slots = new TerrainScatteredTIN.RefineState.TriSlot[nSlots];
            for (int i = 0; i < nSlots; ++i) slots[i].HeapPos = -1;
            var heap = new TerrainScatteredTIN.IndexedMaxHeap(8);
            var truth = new Dictionary<int, (double key, int cand)>();
            var rng = new Random(20261224);

            void CheckTop()
            {
                Assert.Equal(truth.Count, heap.Count);
                if (truth.Count == 0) return;
                int bt = -1, bc = 0;
                double bk = double.NegativeInfinity;
                foreach (var kv in truth) {
                    int t = kv.Key;
                    double k = kv.Value.key;
                    int c = kv.Value.cand;
                    bool better = bt < 0
                        || k > bk
                        || (k == bk && c < bc)
                        || (k == bk && c == bc && t < bt);
                    if (better) { bt = t; bk = k; bc = c; }
                }
                heap.Peek(out int ht, out int hc);
                Assert.Equal(bt, ht);
                Assert.Equal(bc, hc);
            }

            // Targeted check: removing a tiny-key element swapped with a large-key leaf must sift UP.
            double[] keys = { 100.0, 90.0, 10.0, 1.0, 2.0, 5.0, 6.0, 0.5, 0.4, 0.3, 0.2, 80.0 };
            for (int t = 0; t < keys.Length; ++t) {
                heap.Push(slots, t, keys[t], t);
                truth[t] = (keys[t], t);
            }
            heap.Remove(slots, 7);
            truth.Remove(7);
            CheckTop();

            // 10,000 randomized push/update/remove/pop steps.
            for (int step = 0; step < 10000; ++step) {
                int op = rng.Next(100);
                if (op < 35) {
                    int t = rng.Next(nSlots);
                    double k = rng.Next(200) * 0.5;
                    int c = rng.Next(1000);
                    if (slots[t].HeapPos >= 0) {
                        heap.Update(slots, t, k, c);
                    } else {
                        heap.Push(slots, t, k, c);
                    }
                    truth[t] = (k, c);
                } else if (op < 65) {
                    int t = rng.Next(nSlots);
                    if (slots[t].HeapPos >= 0) {
                        heap.Remove(slots, t);
                        truth.Remove(t);
                    }
                } else if (op < 85) {
                    int t = rng.Next(nSlots);
                    if (slots[t].HeapPos >= 0) {
                        double k = rng.Next(200) * 0.5;
                        int c = rng.Next(1000);
                        heap.Update(slots, t, k, c);
                        truth[t] = (k, c);
                    }
                } else if (heap.Count > 0) {
                    heap.Peek(out int pt, out _);
                    heap.Pop(slots);
                    truth.Remove(pt);
                    Assert.Equal(-1, slots[pt].HeapPos);
                }
                CheckTop();
            }
        }

        // the flag against a plain check of every raw point. All numbers are small multiples of 1/64, so the products below are exact in double
        [Theory]
        [InlineData(DuplicateHeightMode.Mean)]
        [InlineData(DuplicateHeightMode.First)]
        [InlineData(DuplicateHeightMode.Min)]
        [InlineData(DuplicateHeightMode.Max)]
        public void RawMaxErrorMet_IsTrueExactlyIfEveryRawPointMeetsIt(DuplicateHeightMode mode)
        {
            int met = 0, notMet = 0;
            for (int seed = 0; seed < 150; ++seed) {
                var rng = new Random(seed);
                int size = rng.Next(5, 30), count = rng.Next(20, 700);
                var pts = new List<Vector3d>();
                for (int i = 0; i < count; ++i) {
                    double x = rng.Next(8 * size) / 8.0, y = rng.Next(8 * size) / 8.0;
                    if (rng.Next(3) == 0) { x = Math.Floor(x); y = Math.Floor(y); }
                    pts.Add(new Vector3d(x, y, Math.Round(64 * (Math.Sin(x * 0.4) * Math.Cos(y * 0.3) + 0.4 * rng.NextDouble())) / 64));
                }
                double maxError = rng.Next(8, 33) / 64.0;
                var tin = new TerrainScatteredTIN(pts) { MaxError = maxError, DuplicateMode = mode };
                Assert.True(tin.Compute(), tin.Message);
                DMesh3 m = tin.Result;
                bool all = true;
                foreach (Vector3d p in pts) {
                    bool found = false;
                    foreach (int t in m.TriangleIndices()) {
                        Vector3d a = m.GetTriVertex(t, 0) - p, b = m.GetTriVertex(t, 1) - p, c = m.GetTriVertex(t, 2) - p;
                        double wa = b.x * c.y - b.y * c.x, wb = c.x * a.y - c.y * a.x, wc = a.x * b.y - a.y * b.x;
                        if (wa < 0 || wb < 0 || wc < 0)
                            continue;
                        found = true;
                        all &= Math.Abs(wa * a.z + wb * b.z + wc * c.z) <= maxError * (wa + wb + wc);
                        break;
                    }
                    Assert.True(found);
                }
                Assert.True(all == tin.RawMaxErrorMet, "seed " + seed + ": " + all + " " + tin.Message);
                if (all) met++; else notMet++;
            }
            Assert.True(met > 10 && notMet > 10, met + " and " + notMet);
        }
    }
}
