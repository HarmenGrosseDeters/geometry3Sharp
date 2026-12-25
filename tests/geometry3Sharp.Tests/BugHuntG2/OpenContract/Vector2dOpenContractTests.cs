using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class Vector2dOpenContractTests
    {
        [Fact]
        public void GetInformation_EmptyList_ThrowsInsteadOfSilentZeroDim()
        {
            var pts = new List<Vector2d>();
            Assert.Throws<ArgumentException>(() => {
                Vector2d.GetInformation(pts, 0.0, out Vector2d.Information _);
            });
        }

        [Fact]
        public void GetInformation_NegativeEpsilon_ThrowsInsteadOfSilentZeroDim()
        {
            var pts = new List<Vector2d> {
                new Vector2d(0.0, 0.0),
                new Vector2d(10.0, 0.0),
                new Vector2d(0.0, 10.0)
            };
            Assert.Throws<ArgumentOutOfRangeException>(() => {
                Vector2d.GetInformation(pts, -1.0, out Vector2d.Information _);
            });
        }

        [Fact]
        public void GetInformation_NaNEpsilonOnCollinearPoints_DoesNotReportDimension2()
        {
            var pts = new List<Vector2d> {
                new Vector2d(0.0, 0.0),
                new Vector2d(1.0, 0.0),
                new Vector2d(2.0, 0.0)
            };

            Vector2d.GetInformation(pts, double.NaN, out Vector2d.Information info);

            Assert.True(info.mDimension != 2,
                string.Format("Expected mDimension != 2 for collinear points with NaN epsilon, actual: mDimension={0}, mExtreme=({1},{2},{3})",
                    info.mDimension, info.mExtreme.x, info.mExtreme.y, info.mExtreme.z));
        }

        [Fact]
        public void GetInformation_ExactRightTriangleNear1e6WithZeroEpsilon_ReturnsDimension2()
        {
            // Exact binary64 powers of two: 2^20 and 2^20 + 2^-30 are exact with zero rounding error.
            // The 3 points form an exact 1:1 isosceles right triangle (area = 2^-61 > 0),
            // but the 8 * Epsilon * maxAbs threshold for epsilon == 0 classifies it as 1D.
            double origin = Math.Pow(2.0, 20);
            double step = Math.Pow(2.0, -30);
            var pts = new List<Vector2d> {
                new Vector2d(origin, origin),
                new Vector2d(origin + step, origin),
                new Vector2d(origin, origin + step)
            };

            Assert.Equal(step, pts[1].x - pts[0].x);
            Assert.Equal(step, pts[2].y - pts[0].y);

            Vector2d.GetInformation(pts, 0.0, out Vector2d.Information info);

            Assert.Equal(2, info.mDimension);
        }

        [Fact]
        public void GetInformation_RelativeEpsilonOnSmallTriangle_ReturnsDimension2()
        {
            // Comment states epsilon is used as a relative error, but the 0D check uses mMaxRange < epsilon
            // (absolute), collapsing a 1:1 right triangle of side 1e-6 under epsilon = 1e-5 to mDimension = 0.
            var pts = new List<Vector2d> {
                new Vector2d(0.0, 0.0),
                new Vector2d(1e-6, 0.0),
                new Vector2d(0.0, 1e-6)
            };

            Vector2d.GetInformation(pts, 1e-5, out Vector2d.Information info);

            Assert.Equal(2, info.mDimension);
        }

        [Fact]
        public void GetInformation_NaNPointInInput_DoesNotThrowArithmeticException()
        {
            var pts = new List<Vector2d> {
                new Vector2d(0.0, 0.0),
                new Vector2d(1.0, 0.0),
                new Vector2d(0.0, double.NaN)
            };

            Exception ex = Record.Exception(() => Vector2d.GetInformation(pts, 0.0, out Vector2d.Information _));
            Assert.False(ex is ArithmeticException,
                "Unexpected ArithmeticException from Math.Sign(NaN): " + ex);
        }

        [Fact]
        public void GetInformation_LargeFinite2DTriangle_ReturnsDimension2AndUnitDirections()
        {
            double s = 1e200;
            var pts = new List<Vector2d> {
                new Vector2d(0.0, 0.0),
                new Vector2d(s, 0.0),
                new Vector2d(0.0, s)
            };

            Vector2d.GetInformation(pts, 0.0, out Vector2d.Information info);

            Assert.Equal(2, info.mDimension);
            Assert.True(info.mDirection0.IsNormalized,
                "Expected unit-length mDirection0, actual: " + info.mDirection0);
            Assert.True(info.mDirection1.IsNormalized,
                "Expected unit-length mDirection1, actual: " + info.mDirection1);
        }

        [Fact]
        public void GetInformation_OppositeLargeFinite2DTriangle_DoesNotThrowArithmeticException()
        {
            double s = 1e308;
            var pts = new List<Vector2d> {
                new Vector2d(-s, 0.0),
                new Vector2d(s, 0.0),
                new Vector2d(0.0, s)
            };

            Vector2d.GetInformation(pts, 0.0, out Vector2d.Information info);

            Assert.Equal(2, info.mDimension);
            Assert.True(info.mDirection0.IsNormalized,
                "Expected unit-length mDirection0, actual: " + info.mDirection0);
        }

        [Fact]
        public void Normalize_NegativeEpsilonOnZeroVector_DoesNotProduceNaN()
        {
            var v = Vector2d.Zero;
            double len = v.Normalize(-1.0);

            Assert.Equal(0.0, len);
            Assert.True(v.IsFinite, "Zero vector normalized with negative epsilon became non-finite: " + v);
            Assert.Equal(Vector2d.Zero, v);
        }

        [Fact]
        public void Normalize_NaNVector_DoesNotSilentlyZeroOutNaN()
        {
            var v = new Vector2d(double.NaN, 1.0);
            double len = v.Normalize();

            Assert.True(double.IsNaN(len), "Expected NaN length for NaN vector, actual: " + len);
            Assert.True(double.IsNaN(v.x) || double.IsNaN(v.y),
                "Expected NaN preserved after Normalize(), actual: " + v);
        }

        [Fact]
        public void Normalized_AndUnitPerp_NaNVector_DoNotSilentlyReturnZero()
        {
            var v = new Vector2d(double.NaN, 1.0);
            var n = v.Normalized;
            var up = v.UnitPerp;

            Assert.True(double.IsNaN(n.x) || double.IsNaN(n.y),
                "Expected NaN in Normalized, actual: " + n);
            Assert.True(double.IsNaN(up.x) || double.IsNaN(up.y),
                "Expected NaN in UnitPerp, actual: " + up);
        }

        [Fact]
        public void Normalize_LargeFiniteVector_ReturnsUnitVectorAndFiniteLength()
        {
            var v = new Vector2d(1e200, 0.0);
            double len = v.Normalize();

            Assert.True(!double.IsNaN(len) && !double.IsInfinity(len) && Math.Abs(len - 1e200) <= 1e185,
                "Expected length 1e200, actual: " + len + ", vector after Normalize: " + v);
            Assert.Equal(1.0, v.x, 12);
            Assert.Equal(0.0, v.y, 12);
        }

        [Fact]
        public void Normalized_AndUnitPerp_LargeFiniteVector_ReturnUnitVectors()
        {
            var v = new Vector2d(1e200, 0.0);
            var n = v.Normalized;
            var up = v.UnitPerp;

            Assert.Equal(1.0, n.x, 12);
            Assert.Equal(0.0, n.y, 12);
            Assert.Equal(0.0, up.x, 12);
            Assert.Equal(-1.0, up.y, 12);
        }

        [Fact]
        public void Normalize_ZeroEpsilonOnSmallNormalVector_ReturnsUnitVector()
        {
            var v = new Vector2d(1e-200, 0.0);
            double len = v.Normalize(0.0);

            Assert.True(len > 0.0, "Expected length 1e-200, actual: " + len);
            Assert.Equal(1.0, v.x, 12);
            Assert.Equal(0.0, v.y, 12);
        }

        [Fact]
        public void Normalize_ZeroEpsilonOnSubnormalSquareVector_IsUnitLength()
        {
            // 3e-162 is a normal double; squaring drops into subnormals with ~2 bits precision.
            var v = new Vector2d(3e-162, 0.0);
            double len = v.Normalize(0.0);

            Assert.True(v.IsNormalized,
                "Expected normalized unit vector (1, 0), actual: (" + v.x + ", " + v.y + "), len=" + len);
            Assert.Equal(1.0, v.x, 12);
        }

        [Fact]
        public void Length_LargeFiniteVector_DoesNotOverflow()
        {
            var v = new Vector2d(1e200, 0.0);
            double len = v.Length;

            Assert.True(!double.IsNaN(len) && !double.IsInfinity(len),
                "Expected finite length 1e200, actual: " + len);
            Assert.True(Math.Abs(len - 1e200) <= 1e185,
                "Expected 1e200, actual: " + len);
        }

        [Fact]
        public void Length_SmallNormalVector_DoesNotUnderflow()
        {
            var v = new Vector2d(1e-200, 0.0);
            double len = v.Length;

            Assert.True(Math.Abs(len - 1e-200) <= 1e-214,
                "Expected 1e-200, actual: " + len);
        }

        [Fact]
        public void Distance_LargeFinitePoints_DoesNotOverflow()
        {
            var a = new Vector2d(0.0, 0.0);
            var b = new Vector2d(1e200, 0.0);
            double d = a.Distance(b);

            Assert.True(!double.IsNaN(d) && !double.IsInfinity(d),
                "Expected finite distance 1e200, actual: " + d);
            Assert.True(Math.Abs(d - 1e200) <= 1e185,
                "Expected 1e200, actual: " + d);
        }

        [Fact]
        public void Distance_SmallNormalPoints_DoesNotUnderflow()
        {
            var a = new Vector2d(0.0, 0.0);
            var b = new Vector2d(1e-200, 0.0);
            double d = a.Distance(b);

            Assert.True(Math.Abs(d - 1e-200) <= 1e-214,
                "Expected 1e-200, actual: " + d);
        }

        [Fact]
        public void Indexer_OutOfRangeIndex_ThrowsInsteadOfAliasingY()
        {
            var v = new Vector2d(1.0, 2.0);
            Assert.Throws<IndexOutOfRangeException>(() => {
                double _ = v[2];
            });
        }

        [Fact]
        public void Indexer_NegativeIndexSet_DoesNotSilentlyCorruptY()
        {
            var v = new Vector2d(1.0, 2.0);
            Assert.Throws<IndexOutOfRangeException>(() => {
                v[-1] = 99.0;
            });
        }

        [Fact]
        public void AngleD_NonUnitVectors_ReturnsGeometricAngle()
        {
            var a = new Vector2d(2.0, 0.0);
            var b = new Vector2d(2.0, 2.0);
            double angle = a.AngleD(b);

            Assert.True(Math.Abs(angle - 45.0) < 1e-9,
                "Expected 45 deg for (2,0) and (2,2), actual: " + angle);
        }

        [Fact]
        public void AngleR_SmallAngleBetweenUnitVectors_PreservesPrecision()
        {
            double theta = 1e-8;
            var a = Vector2d.AxisX;
            var b = Vector2d.FromAngleRad(theta);

            Assert.True(b.IsNormalized);
            double angle = a.AngleR(b);

            Assert.True(Math.Abs(angle - theta) < 1e-12,
                "Expected " + theta + " rad, actual: " + angle);
        }

        [Fact]
        public void Lerp_IdenticalEndpoints_PreservesEndpointExactly()
        {
            var a = new Vector2d(0.1, 0.1);
            var r = Vector2d.Lerp(a, a, 0.2);

            Assert.Equal(a.x, r.x);
            Assert.Equal(a.y, r.y);
        }

        [Fact]
        public void Lerp_AtZeroWithInfiniteSecondEndpoint_ReturnsFirstEndpoint()
        {
            var a = new Vector2d(1.0, 2.0);
            var b = new Vector2d(double.PositiveInfinity, 0.0);
            var r = Vector2d.Lerp(a, b, 0.0);

            Assert.Equal(a, r);
        }

        [Fact]
        public void EpsilonEqual_EqualPositiveInfinityVectors_ReturnsTrue()
        {
            var a = new Vector2d(double.PositiveInfinity, 0.0);
            var b = new Vector2d(double.PositiveInfinity, 0.0);

            Assert.True(a == b);
            Assert.True(a.EpsilonEqual(b, 1e-6));
        }
    }
}
