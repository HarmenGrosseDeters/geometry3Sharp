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
            // Exact binary64 powers of two within realistic bounds (origin = 2^20 ~ 1.05e6,
            // step = 2^-29 ~ 1.86e-9 >= 1e-9). The 3 points form an exact 1:1 isosceles right triangle,
            // yet the 8 * Epsilon * maxAbs threshold for epsilon == 0 classifies it as 1D.
            double origin = Math.Pow(2.0, 20);
            double step = Math.Pow(2.0, -29);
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
        public void AngleD_NonUnitVectors_ReturnsGeometricAngle()
        {
            var a = new Vector2d(2.0, 0.0);
            var b = new Vector2d(2.0, 2.0);
            double angle = a.AngleD(b);

            Assert.True(Math.Abs(angle - 45.0) < 1e-9,
                "Expected 45 deg for (2,0) and (2,2), actual: " + angle);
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
        public void EpsilonEqual_EqualPositiveInfinityVectors_ReturnsTrue()
        {
            var a = new Vector2d(double.PositiveInfinity, 0.0);
            var b = new Vector2d(double.PositiveInfinity, 0.0);

            Assert.True(a == b);
            Assert.True(a.EpsilonEqual(b, 1e-6));
        }
    }
}
