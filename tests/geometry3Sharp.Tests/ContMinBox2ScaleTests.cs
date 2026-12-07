using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, scale-invariance, and mutant-killing tests for R47 (ContMinBox2 extreme-scale normalization &amp; hull collapse).
    /// </summary>
    public class ContMinBox2ScaleTests
    {
        static readonly Vector2d[] DiamondPts = {
            new Vector2d(0, 0), new Vector2d(2, 1), new Vector2d(1, 3), new Vector2d(-1, 2)
        };

        static void AssertContainsAll(Box2d box, Vector2d[] pts, double tol)
        {
            Assert.True(box.Center.IsFinite);
            Assert.True(box.AxisX.IsFinite && box.AxisY.IsFinite);
            Assert.True(box.Extent.IsFinite);
            Assert.Equal(1.0, box.AxisX.Length, 12);
            Assert.Equal(1.0, box.AxisY.Length, 12);
            Assert.True(Math.Abs(box.AxisX.Dot(box.AxisY)) <= 1e-12);
            foreach (Vector2d p in pts) {
                Vector2d d = p - box.Center;
                Assert.True(Math.Abs(d.Dot(box.AxisX)) <= box.Extent.x + tol, $"X overflow for {p}");
                Assert.True(Math.Abs(d.Dot(box.AxisY)) <= box.Extent.y + tol, $"Y overflow for {p}");
            }
        }

        [Theory]
        [InlineData(-56, false)]
        [InlineData(-56, true)]
        [InlineData(-200, false)]
        [InlineData(-200, true)]
        [InlineData(-500, false)]
        [InlineData(20, false)]
        [InlineData(200, false)]
        [InlineData(200, true)]
        [InlineData(500, false)]
        public void PowerOfTwoScales_BitIdenticalBoxAcrossHullAndConvexPaths(int exp, bool isConvexPolygon)
        {
            double s = Math.Pow(2, exp);
            Box2d reference = new ContMinBox2(DiamondPts, 1e-9, QueryNumberType.QT_DOUBLE, isConvexPolygon).MinBox;
            Vector2d[] scaledPts = DiamondPts.Select(p => s * p).ToArray();
            Box2d scaled = new ContMinBox2(scaledPts, 1e-9, QueryNumberType.QT_DOUBLE, isConvexPolygon).MinBox;

            Assert.Equal(s * reference.Center, scaled.Center);
            Assert.Equal(s * reference.Extent, scaled.Extent);
            Assert.Equal(reference.AxisX, scaled.AxisX);
            Assert.Equal(reference.AxisY, scaled.AxisY);
            AssertContainsAll(scaled, scaledPts, 1e-12 * s);
            if (exp >= -150 && exp <= 150)
                Assert.Equal(5.0, scaled.Area / (s * s), 12);
        }

        [Theory]
        [InlineData(-56)]
        [InlineData(-200)]
        [InlineData(200)]
        public void CollinearPoints_ExtremePowerOfTwoScales_BitIdentical(int exp)
        {
            // Kills omitting RescaleBox(scaleK) in the hullDim == 1 path.
            Vector2d[] line = { new Vector2d(0, 0), new Vector2d(1, 1), new Vector2d(3, 3), new Vector2d(2, 2) };
            double s = Math.Pow(2, exp);
            Box2d reference = new ContMinBox2(line, 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;
            Box2d scaled = new ContMinBox2(line.Select(p => s * p).ToArray(), 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;

            Assert.Equal(s * reference.Center, scaled.Center);
            Assert.Equal(s * reference.Extent, scaled.Extent);
            Assert.Equal(reference.AxisX, scaled.AxisX);
            Assert.Equal(reference.AxisY, scaled.AxisY);
            Assert.Equal(0.0, scaled.Extent.y);
        }

        [Fact]
        public void MixedExponentHugeCoordinate_OverflowingRange_Int64AndLargeEpsilon_WorkCleanly()
        {
            // Kills omitting origin shift when scaleK < 0 and maxAbs * 2^-scaleK would overflow (Review B1).
            Vector2d[] mixed = { new Vector2d(1e308, 0.0), new Vector2d(1e308, 0.5) };
            Box2d mixedBox = new ContMinBox2(mixed, 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;
            Assert.True(mixedBox.Center.IsFinite && mixedBox.Extent.IsFinite);
            Assert.Equal(1e308, mixedBox.Center.x);
            Assert.Equal(0.25, mixedBox.Center.y, 12);
            Assert.Equal(0.25, mixedBox.Extent.x, 12);
            Assert.Equal(0.0, mixedBox.Extent.y);

            Vector2d[] mixedSmall = { new Vector2d(1e200, 0.0), new Vector2d(1e200, 1e-120) };
            Box2d mixedSmallBox = new ContMinBox2(mixedSmall, 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;
            Assert.True(mixedSmallBox.Center.IsFinite && mixedSmallBox.Extent.IsFinite);
            Assert.Equal(1e200, mixedSmallBox.Center.x);
            Assert.Equal(0.5e-120, mixedSmallBox.Extent.x, 12);

            // Huge signed range where maxx - minx overflows double (tests double.IsInfinity(range) branch).
            Vector2d[] huge = { new Vector2d(-1e308, -1e308), new Vector2d(1e308, -1e308), new Vector2d(1e308, 1e308), new Vector2d(-1e308, 1e308) };
            Box2d hugeBox = new ContMinBox2(huge, 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;
            Assert.True(hugeBox.Center.IsFinite && hugeBox.Extent.IsFinite);
            Assert.Equal(1e308, hugeBox.Extent.x, 6);
            Assert.Equal(1e308, hugeBox.Extent.y, 6);

            // QT_INT64 at scale 2^-56.
            double s = Math.Pow(2, -56);
            Box2d int64Box = new ContMinBox2(DiamondPts.Select(p => s * p).ToArray(), 1e-9, QueryNumberType.QT_INT64, false).MinBox;
            Assert.Equal(5.0, int64Box.Area / (s * s), 6);

            // Kills scaling when !isConvexPolygon && epsilon >= 1 (Review B3): preserves upstream ConvexHull2 epsilon >= 1 behaviour.
            Vector2d[] sq10 = { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) };
            Box2d bigEpsBox = new ContMinBox2(sq10, 1.5, QueryNumberType.QT_DOUBLE, false).MinBox;
            Assert.True(bigEpsBox.Extent.x > 0, "epsilon >= 1 should keep upstream 1D result rather than collapsing to 0D");
        }

        [Fact]
        public void SinglePointAndNonFinite_PreserveExistingBehaviour()
        {
            Vector2d p = new Vector2d(3.5, -2.25);
            Box2d ptBox = new ContMinBox2(new[] { p, p, p }, 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;
            Assert.Equal(p, ptBox.Center);
            Assert.Equal(Vector2d.Zero, ptBox.Extent);

            Assert.Throws<ArgumentException>(() =>
                new ContMinBox2(new[] { Vector2d.Zero, new Vector2d(double.NaN, 1), Vector2d.AxisX }, 1e-9, QueryNumberType.QT_DOUBLE, false));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void AllSimilarities2D_SameAreaContainsAllAndBitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            Box2d reference = new ContMinBox2(DiamondPts, 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;
            Vector2d[] movedPts = DiamondPts.Select(s.Apply2d).ToArray();
            Box2d moved = new ContMinBox2(movedPts, 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;

            double expectedArea = reference.Area * s.Scale * s.Scale;
            double relTol = 1e-8 + 16 * s.Resolution(3);
            Assert.True(Math.Abs(moved.Area - expectedArea) <= relTol * expectedArea + 1e-12 * s.Scale * s.Scale,
                $"{name}: area {moved.Area} vs {expectedArea}");
            AssertContainsAll(moved, movedPts, 1e-8 * s.Scale + 32 * s.Scale * s.Resolution(3));

            if (s.IsExact) {
                Assert.Equal(s.Apply2d(reference.Center), moved.Center);
                Assert.Equal(s.Scale * reference.Extent, moved.Extent);
                Assert.Equal(reference.AxisX, moved.AxisX);
                Assert.Equal(reference.AxisY, moved.AxisY);
            }
        }
    }
}
