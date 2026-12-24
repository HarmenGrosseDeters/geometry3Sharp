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
    /// guaranteed vertical height error verified by an independent exact point-in-triangle oracle.
    /// </summary>
    public class TerrainScatteredTINTests
    {
        const double E0 = 324300.0, N0 = 5642300.0; // UTM 32N frame

        // ---------------------------------------------------------------- independent exact oracle

        /// <summary>
        /// Independent exact check of a height-field mesh against raw input points:
        /// checks CCW orientation in XY, zero XY overlap (via TerrainVolumeDifference),
        /// locates every point with exact Orient2d, and computes exact vertical error via BigInteger.
        /// </summary>
        static (double maxErr, int outside, int flipped, int worstIdx) VerifyIndependent(
            DMesh3 mesh, IReadOnlyList<Vector3d> pts, bool checkOverlaps = true)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0);
            int flipped = 0;
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                Assert.True(a.IsFinite && b.IsFinite && c.IsFinite);
                int o = ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y));
                if (o <= 0) flipped++;
            }
            if (checkOverlaps) {
                var overlaps = TerrainVolumeDifference.XYOverlapPairs(mesh);
                Assert.Empty(overlaps);
            }

            // Spatial bin index over mesh triangles (independent of TerrainScatteredTIN).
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
                int i0 = Math.Clamp((int)Math.Floor((Math.Min(a.x, Math.Min(b.x, c.x)) - minX) / cell), 0, grid - 1);
                int i1 = Math.Clamp((int)Math.Floor((Math.Max(a.x, Math.Max(b.x, c.x)) - minX) / cell), 0, grid - 1);
                int j0 = Math.Clamp((int)Math.Floor((Math.Min(a.y, Math.Min(b.y, c.y)) - minY) / cell), 0, grid - 1);
                int j1 = Math.Clamp((int)Math.Floor((Math.Max(a.y, Math.Max(b.y, c.y)) - minY) / cell), 0, grid - 1);
                for (int j = j0; j <= j1; ++j)
                    for (int i = i0; i <= i1; ++i) {
                        int k = i + grid * j;
                        if (bins[k] == null) bins[k] = new List<int>();
                        bins[k].Add(t);
                    }
            }

            double maxErr = 0;
            int outside = 0, worstIdx = -1;
            for (int idx = 0; idx < pts.Count; ++idx) {
                Vector3d p = pts[idx];
                var p2 = new Vector2d(p.x, p.y);
                int bi = Math.Clamp((int)Math.Floor((p.x - minX) / cell), 0, grid - 1);
                int bj = Math.Clamp((int)Math.Floor((p.y - minY) / cell), 0, grid - 1);
                int found = -1;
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
                if (found < 0) {
                    // Fallback linear scan for points on bin borders.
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
                double e = ExactVerticalError(
                    mesh.GetVertex(ftri.a), mesh.GetVertex(ftri.b), mesh.GetVertex(ftri.c), p);
                if (e > maxErr) { maxErr = e; worstIdx = idx; }
            }
            return (maxErr, outside, flipped, worstIdx);
        }

        static double ExactVerticalError(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
        {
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
            var (ax, eax) = Dec(a.x); var (ay, eay) = Dec(a.y); var (az, eaz) = Dec(a.z);
            var (bx, ebx) = Dec(b.x); var (by, eby) = Dec(b.y); var (bz, ebz) = Dec(b.z);
            var (cx, ecx) = Dec(c.x); var (cy, ecy) = Dec(c.y); var (cz, ecz) = Dec(c.z);
            var (px, epx) = Dec(p.x); var (py, epy) = Dec(p.y); var (pz, epz) = Dec(p.z);
            int ex = new[] { (ax, eax), (ay, eay), (bx, ebx), (by, eby), (cx, ecx), (cy, ecy), (px, epx), (py, epy) }
                .Where(t => !t.Item1.IsZero).Select(t => t.Item2).DefaultIfEmpty(0).Min();
            int ez = new[] { (az, eaz), (bz, ebz), (cz, ecz), (pz, epz) }
                .Where(t => !t.Item1.IsZero).Select(t => t.Item2).DefaultIfEmpty(0).Min();
            BigInteger S(BigInteger m, int e, int t) => m.IsZero ? BigInteger.Zero : (m << (e - t));
            BigInteger AX = S(ax, eax, ex), AY = S(ay, eay, ex), BX = S(bx, ebx, ex), BY = S(by, eby, ex);
            BigInteger CX = S(cx, ecx, ex), CY = S(cy, ecy, ex), PX = S(px, epx, ex), PY = S(py, epy, ex);
            BigInteger det = (BX - AX) * (CY - AY) - (BY - AY) * (CX - AX);
            BigInteger w0 = (BX - PX) * (CY - PY) - (BY - PY) * (CX - PX);
            BigInteger w1 = (CX - PX) * (AY - PY) - (CY - PY) * (AX - PX);
            BigInteger w2 = det - w0 - w1;
            BigInteger num = (w0 * S(az, eaz, ez) + w1 * S(bz, ebz, ez) + w2 * S(cz, ecz, ez)) - det * S(pz, epz, ez);
            if (num.IsZero || det.IsZero) return 0;
            // Convert exact ratio |num| / |det| * 2^ez to nearest double.
            BigInteger an = BigInteger.Abs(num), ad = BigInteger.Abs(det);
            int shift = ez;
            int extra = 56 - (BitLen(an) - BitLen(ad));
            BigInteger q = extra >= 0 ? (an << extra) / ad : an / (ad << -extra);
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
            var (maxErr, outside, flipped, _) = VerifyIndependent(tin.Result, pts);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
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
            var (maxErr, outside, flipped, worstIdx) = VerifyIndependent(tin.Result, pts);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
            Assert.True(maxErr <= 0.1, $"maxErr={maxErr} at idx={worstIdx}");
            Assert.True(tin.AchievedError >= maxErr && tin.AchievedError <= 0.1 + tin.RoundingMargin + 1e-15);
            // At least half of the inserted interior vertices lie near the crease |0.6x + 0.8y - 60| < 5.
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
            // Inserting (5,0,10) raises the plane over (5,5,0) to z=5, so (5,5,0) is also inserted.
            Assert.Equal(2, tin.InsertedInteriorCount);
            var (maxErr, outside, flipped, _) = VerifyIndependent(tin.Result, pts);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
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
            var (maxErr, outside, flipped, worstIdx) = VerifyIndependent(tin.Result, scan);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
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
            var (maxErr, outside, flipped, _) = VerifyIndependent(tin.Result, pts);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
            Assert.Equal(0, maxErr);
        }

        [Fact]
        public void ExactBoundaryThreshold_UsesExactBigIntegerCheck_OnSliverInUtm()
        {
            // Narrow triangle in UTM frame with height difference matching MaxError exactly (or +1 ULP).
            var pts = new List<Vector3d> {
                new Vector3d(E0, N0, 100.0),
                new Vector3d(E0 + 100.0, N0, 100.0),
                new Vector3d(E0 + 50.0, N0 + 1e-6, 100.0),
                new Vector3d(E0 + 50.0, N0 + 100.0, 100.0),
                // Point at z = 100.25 -> must NOT be inserted for MaxError = 0.25
                new Vector3d(E0 + 50.0, N0 + 0.5e-6, 100.25),
            };
            var tinExact = new TerrainScatteredTIN(pts) { MaxError = 0.25 };
            Assert.True(tinExact.Compute(), tinExact.Message);
            Assert.Equal(0, tinExact.InsertedInteriorCount);

            // Slightly smaller tolerance -> witness point MUST be inserted; neighbour (E0+50, N0+1e-6) stays <= MaxError.
            double tightEps = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(0.25) - 1);
            var tinTight = new TerrainScatteredTIN(pts) { MaxError = tightEps };
            Assert.True(tinTight.Compute(), tinTight.Message);
            Assert.Equal(1, tinTight.InsertedInteriorCount);
            Assert.Contains(tinTight.Result.Vertices(), v => v.x == E0 + 50.0 && v.y == N0 + 0.5e-6 && v.z == 100.25);
            var (maxErr, outside, flipped, _) = VerifyIndependent(tinTight.Result, pts);
            Assert.Equal(0, outside);
            Assert.Equal(0, flipped);
            Assert.True(maxErr <= tightEps, $"maxErr={maxErr} > {tightEps}");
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
                new Vector3d(-0.0, -0.0, 0.0), // signed-zero duplicate of (0,0)
            };
            var tin = new TerrainScatteredTIN(pts) { MaxError = 0.1, DuplicateMode = mode };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(2, tin.DuplicateCount);
            Assert.Equal(4.0, tin.MaxDuplicateSpread);
            // Vertex at (5,5) has the chosen representative height.
            Vector3d centerV = tin.Result.Vertices().First(v => v.x == 5.0 && v.y == 5.0);
            Assert.Equal(expectedZ, centerV.z);
            Assert.True(tin.RawAchievedError >= expectedRawErr - 1e-12, $"raw {tin.RawAchievedError} vs {expectedRawErr}");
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
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput,
                InvokeStatus(new TerrainScatteredTIN(null)));
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput,
                InvokeStatus(new TerrainScatteredTIN(new List<Vector3d>()) { MaxError = -1 }));
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput,
                InvokeStatus(new TerrainScatteredTIN(new List<Vector3d>()) { MaxError = double.NaN }));
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput,
                InvokeStatus(new TerrainScatteredTIN(new List<Vector3d>()) { MaxVertices = 2 }));
            Assert.Equal(TerrainScatteredTINStatus.TooFewPoints,
                InvokeStatus(new TerrainScatteredTIN(new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0) })));
            Assert.Equal(TerrainScatteredTINStatus.CollinearPoints,
                InvokeStatus(new TerrainScatteredTIN(new List<Vector3d> {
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

            int checks = 0;
            var cancelled = new TerrainScatteredTIN(scan) { MaxError = 0.05, CancelF = () => ++checks > 5 };
            Assert.False(cancelled.Compute());
            Assert.Equal(TerrainScatteredTINStatus.Cancelled, cancelled.Status);
            Assert.Null(cancelled.Result);
        }

        static TerrainScatteredTINStatus InvokeStatus(TerrainScatteredTIN tin)
        {
            Assert.False(tin.Compute());
            Assert.Null(tin.Result);
            return tin.Status;
        }

        [Fact]
        public void PowerOfTwoScaling_IsBitIdentical()
        {
            var pts = BenchedPitScan(E0, N0, 128, 4, 0.05, 11);
            var baseTin = new TerrainScatteredTIN(pts) { MaxError = 0.25 };
            Assert.True(baseTin.Compute(), baseTin.Message);

            foreach (int k in new[] { -5, 1, 7 }) {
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
                Assert.Equal(bTris.Count, sTris.Count);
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
            var (uErr, uOut, uFlip, _) = VerifyIndependent(utm.Result, utmPts);
            Assert.Equal(0, uOut);
            Assert.Equal(0, uFlip);
            Assert.True(uErr <= 0.2, $"utm maxErr={uErr}");

            // Rotations (0, 90, 180, 270, 37 deg) and X reflection.
            double[] angles = { Math.PI / 2, Math.PI, 3 * Math.PI / 2, 37.0 * Math.PI / 180.0 };
            foreach (double ang in angles) {
                double cs = Math.Cos(ang), sn = Math.Sin(ang);
                var rot = scan.Select(p => new Vector3d(cs * p.x - sn * p.y, sn * p.x + cs * p.y, p.z)).ToList();
                var rTin = new TerrainScatteredTIN(rot) { MaxError = 0.2 };
                Assert.True(rTin.Compute(), rTin.Message);
                var (rErr, rOut, rFlip, _) = VerifyIndependent(rTin.Result, rot);
                Assert.Equal(0, rOut);
                Assert.Equal(0, rFlip);
                Assert.True(rErr <= 0.2, $"rot {ang} maxErr={rErr}");
            }
            var refl = scan.Select(p => new Vector3d(-p.x, p.y, p.z)).ToList();
            var fTin = new TerrainScatteredTIN(refl) { MaxError = 0.2 };
            Assert.True(fTin.Compute(), fTin.Message);
            var (fErr, fOut, fFlip, _) = VerifyIndependent(fTin.Result, refl);
            Assert.Equal(0, fOut);
            Assert.Equal(0, fFlip);
            Assert.True(fErr <= 0.2, $"refl maxErr={fErr}");
        }

        [Fact]
        public void Reuse_Determinism_And_InputOrderInvariance()
        {
            var scan = BenchedPitScan(E0, N0, 128, 4, 0.05, 5);
            var tin = new TerrainScatteredTIN(scan) { MaxError = 0.2 };
            Assert.True(tin.Compute(), tin.Message);
            int vt1 = tin.Result.VertexCount, tr1 = tin.Result.TriangleCount;
            double e1 = tin.AchievedError;

            // Compute twice on the same instance with different MaxError, then back to 0.2.
            tin.MaxError = 0.5;
            Assert.True(tin.Compute(), tin.Message);
            Assert.True(tin.Result.VertexCount < vt1);
            tin.MaxError = 0.2;
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(vt1, tin.Result.VertexCount);
            Assert.Equal(tr1, tin.Result.TriangleCount);
            Assert.Equal(e1, tin.AchievedError);

            // Failure clears stale Result.
            tin.MaxError = -1;
            Assert.False(tin.Compute());
            Assert.Null(tin.Result);
            Assert.False(tin.MaxErrorMet);

            // Shuffled input gives identical counts and error.
            var rnd = new Random(77);
            var shuffled = scan.OrderBy(_ => rnd.Next()).ToList();
            var tin2 = new TerrainScatteredTIN(shuffled) { MaxError = 0.2 };
            Assert.True(tin2.Compute(), tin2.Message);
            Assert.Equal(vt1, tin2.Result.VertexCount);
            Assert.Equal(tr1, tin2.Result.TriangleCount);
            Assert.Equal(e1, tin2.AchievedError);
        }
    }
}
