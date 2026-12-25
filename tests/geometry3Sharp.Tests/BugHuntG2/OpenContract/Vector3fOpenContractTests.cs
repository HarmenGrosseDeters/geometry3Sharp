using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class Vector3fOpenContractTests
    {
        // S06: Normalize() and Normalized silently swallow NaN components into finite Vector3f.Zero
        // (and Normalize returns 0.0f) because `NaN > epsilon` evaluates to false.
        [Fact]
        public void Normalize_And_Normalized_WithNaNComponent_DoesNotSilentlyReturnZero()
        {
            var v = new Vector3f(float.NaN, 1.0f, 0.0f);
            Vector3f u = v.Normalized;
            float len = v.Normalize();

            Assert.True(
                !u.IsFinite && float.IsNaN(len) && !v.IsFinite,
                $"Expected non-finite Normalized, NaN len, non-finite v; got Normalized=({u}), len={len}, v=({v})");
        }

        // S07: Normalize with negative epsilon on Vector3f.Zero enters the division branch (0 > -1),
        // computes invLength = 1 / 0 = +Infinity, and corrupts Zero into (NaN, NaN, NaN) while returning 0.
        [Fact]
        public void Normalize_ZeroVectorWithNegativeEpsilon_DoesNotProduceNaN()
        {
            var v = Vector3f.Zero;
            float len = v.Normalize(-1.0f);

            Assert.Equal(0.0f, len);
            Assert.True(v.IsFinite, $"Expected finite Vector3f.Zero, got ({v})");
        }

        // S08: Normalized zeroes valid normal vector (1e-7f, 0, 0) because the hardcoded threshold is
        // MathUtil.Epsilonf (~1.192e-7f), whereas Vector3d.Normalized returns (1, 0, 0).
        [Fact]
        public void Normalized_SmallVectorBelowEpsilonf_ReturnsUnitVectorLikeDoubleTwin()
        {
            var vf = new Vector3f(1e-7f, 0.0f, 0.0f);
            var vd = new Vector3d(1e-7, 0.0, 0.0);

            Vector3f uf = vf.Normalized;
            Vector3d ud = vd.Normalized;

            Assert.True(ud.EpsilonEqual(Vector3d.AxisX, 1e-12));
            Assert.True(uf.EpsilonEqual(Vector3f.AxisX, 1e-6f), $"Expected (1, 0, 0) matching Vector3d twin, got ({uf})");
        }

        // S13: AngleD and AngleR have no documentation restricting inputs to unit vectors, yet they
        // pass the raw Dot product to Clamp/Acos: identical parallel vectors (0.5f, 0, 0) report ~75.52 deg
        // and 45-degree vectors (2, 0, 0) vs (2, 2, 0) report 0 deg.
        [Fact]
        public void AngleD_And_AngleR_NonUnitVectors_ReturnsTrueGeometricAngle()
        {
            var a = new Vector3f(0.5f, 0.0f, 0.0f);
            float selfAngleD = a.AngleD(a);

            var u = new Vector3f(2.0f, 0.0f, 0.0f);
            var v = new Vector3f(2.0f, 2.0f, 0.0f);
            float angle45D = Vector3f.AngleD(u, v);
            float angle45R = Vector3f.AngleR(u, v);

            Assert.True(
                selfAngleD <= 1e-3f && Math.Abs(angle45D - 45.0f) <= 1e-2f && Math.Abs(angle45R - (float)(Math.PI / 4.0)) <= 1e-4f,
                $"Expected selfAngleD~0 and 45-deg pair~45 deg (0.7854 rad); got selfAngleD={selfAngleD} deg, angle45D={angle45D} deg, angle45R={angle45R} rad");
        }

        // S14: AngleD and AngleR on a zero vector compute Dot = 0 and Acos(0) = 90 degrees (pi/2 rad),
        // silently reporting that the zero vector is perpendicular to itself and to every vector.
        [Fact]
        public void AngleD_And_AngleR_ZeroVector_DoesNotSilentlyReport90Degrees()
        {
            float zeroSelfD = Vector3f.Zero.AngleD(Vector3f.Zero);
            float zeroAxisR = Vector3f.Zero.AngleR(Vector3f.AxisX);

            Assert.True(
                (float.IsNaN(zeroSelfD) || zeroSelfD == 0.0f) && (float.IsNaN(zeroAxisR) || zeroAxisR == 0.0f),
                $"Expected NaN or 0 for zero vector angle, got Zero.AngleD(Zero)={zeroSelfD} deg, Zero.AngleR(AxisX)={zeroAxisR} rad");
        }

        // S15: AngleD and AngleR clamp Dot(+Infinity) to 1.0f and silently return finite 0.0f
        // for a vector containing PositiveInfinity.
        [Fact]
        public void AngleD_And_AngleR_InfiniteVector_ReturnsNaN()
        {
            var inf = new Vector3f(float.PositiveInfinity, 1.0f, 0.0f);
            var v = new Vector3f(1.0f, 1.0f, 0.0f).Normalized;

            float angleD = inf.AngleD(v);
            float angleR = inf.AngleR(v);

            Assert.True(
                float.IsNaN(angleD) && float.IsNaN(angleR),
                $"Expected NaN for infinite input, got AngleD={angleD}, AngleR={angleR}");
        }

        // S18: Indexer this[int key] silently reads and overwrites z for out-of-range indices (< 0 or > 2)
        // instead of throwing IndexOutOfRangeException or ArgumentOutOfRangeException.
        [Fact]
        public void Indexer_OutOfRangeKey_ThrowsInsteadOfSilentlyAliasingZ()
        {
            var v = new Vector3f(1.0f, 2.0f, 3.0f);

            Assert.ThrowsAny<Exception>(() => { var _ = v[-1]; });
            Assert.ThrowsAny<Exception>(() => { var _ = v[3]; });
            Assert.ThrowsAny<Exception>(() => { v[3] = 99.0f; });
        }

        // S22: EpsilonEqual computes Math.Abs(x - v2.x) <= epsilon; for identical infinite vectors,
        // +Inf - +Inf = NaN so EpsilonEqual returns false even though a == b is true.
        [Fact]
        public void EpsilonEqual_IdenticalInfiniteVectors_ReturnsTrue()
        {
            var inf1 = new Vector3f(float.PositiveInfinity, 0.0f, 0.0f);
            var inf2 = new Vector3f(float.PositiveInfinity, 0.0f, 0.0f);

            Assert.True(inf1 == inf2);
            Assert.True(inf1.EpsilonEqual(inf2, 0.0f), "Expected identical infinite vectors to be EpsilonEqual (actual: false)");
        }

        // S23: Cross(v, v) for finite v = (1e20f, 1e20f, 1e20f) overflows intermediate products to +Infinity
        // and computes +Inf - +Inf = NaN instead of the mathematical zero vector.
        [Fact]
        public void Cross_LargeFiniteVectorWithItself_ReturnsZeroInsteadOfNaN()
        {
            var v = new Vector3f(1e20f, 1e20f, 1e20f);
            Vector3f c = v.Cross(v);

            Assert.Equal(Vector3f.Zero, c);
        }

        // S25: Dot of large finite orthogonal vectors (1e20f, 1e20f, 0) and (1e20f, -1e20f, 0)
        // overflows intermediate products to +Inf and -Inf and returns NaN instead of 0.
        [Fact]
        public void Dot_LargeFiniteOrthogonalVectors_ReturnsZeroInsteadOfNaN()
        {
            var a = new Vector3f(1e20f, 1e20f, 0.0f);
            var b = new Vector3f(1e20f, -1e20f, 0.0f);
            float d = a.Dot(b);

            Assert.Equal(0.0f, d);
        }

        // S26: Lerp(a, b, 0.0f) evaluates 0.0f * b.x; when b contains Infinity, 0 * Inf = NaN
        // instead of returning exact start vector a.
        [Fact]
        public void Lerp_AtZeroWithInfiniteOtherEndpoint_ReturnsStartVector()
        {
            var a = Vector3f.One;
            var b = new Vector3f(float.PositiveInfinity, 0.0f, 0.0f);
            Vector3f r = Vector3f.Lerp(a, b, 0.0f);

            Assert.Equal(a, r);
        }
    }
}
