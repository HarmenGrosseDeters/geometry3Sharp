using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class Vector2fOpenContractTests
    {
        [Fact]
        public void Normalize_NaNInput_PropagatesNaN()
        {
            Vector2f v = new Vector2f(float.NaN, 1.0f);
            float len = v.Normalize();
            Assert.True(
                float.IsNaN(len) && (float.IsNaN(v.x) || float.IsNaN(v.y)),
                $"Expected NaN length and NaN vector component, actual: length={len}, v=({v.x}, {v.y})");
        }

        [Fact]
        public void Normalized_And_UnitPerp_NaNInput_PropagateNaN()
        {
            Vector2f v = new Vector2f(float.NaN, 1.0f);
            Vector2f n = v.Normalized;
            Vector2f up = v.UnitPerp;
            Assert.True(
                (float.IsNaN(n.x) || float.IsNaN(n.y)) && (float.IsNaN(up.x) || float.IsNaN(up.y)),
                $"Expected NaN propagation, actual: Normalized=({n.x}, {n.y}), UnitPerp=({up.x}, {up.y})");
        }

        [Fact]
        public void Normalize_NaNEpsilon_DoesNotSilentlyZeroValidVector()
        {
            Vector2f v = new Vector2f(3.0f, 4.0f);
            float len = v.Normalize(float.NaN);
            Assert.True(
                float.IsNaN(len) || (Math.Abs(len - 5.0f) <= 1e-5f && v.IsNormalized),
                $"Expected NaN or valid normalization for (3, 4).Normalize(NaN), actual: length={len}, v=({v.x}, {v.y})");
        }

        [Fact]
        public void AngleD_And_AngleR_NonUnitVectors_ReturnTrueAngle()
        {
            Vector2f a = new Vector2f(0.5f, 0.0f);
            float degSame = a.AngleD(a);
            float radSame = a.AngleR(a);

            Vector2f u = new Vector2f(2.0f, 0.0f);
            Vector2f v = new Vector2f(2.0f, 2.0f);
            float deg45 = Vector2f.AngleD(u, v);
            float rad45 = Vector2f.AngleR(u, v);

            Assert.True(
                Math.Abs(degSame) <= 1e-4f && Math.Abs(radSame) <= 1e-6f &&
                Math.Abs(deg45 - 45.0f) <= 1e-4f && Math.Abs(rad45 - (float)(Math.PI / 4.0)) <= 1e-5f,
                $"Expected (0.5,0) self-angle=0 deg (0 rad) and (2,0)-(2,2) angle=45 deg (pi/4 rad), actual: self=({degSame} deg, {radSame} rad), 45deg=({deg45} deg, {rad45} rad)");
        }

        [Fact]
        public void AngleD_And_AngleR_ZeroVector_DoesNotReturn90Degrees()
        {
            float degZeroX = Vector2f.Zero.AngleD(Vector2f.AxisX);
            float radZeroSelf = Vector2f.Zero.AngleR(Vector2f.Zero);
            Assert.True(
                Math.Abs(degZeroX - 90.0f) > 1.0f && Math.Abs(radZeroSelf - (float)(Math.PI / 2.0)) > 0.1f,
                $"Zero vector is not perpendicular to AxisX or itself, actual: Zero.AngleD(AxisX)={degZeroX} deg, Zero.AngleR(Zero)={radZeroSelf} rad");
        }

        [Fact]
        public void AngleD_And_AngleR_InfiniteVector_DoesNotReturnZeroForNonParallel()
        {
            Vector2f v1 = new Vector2f(float.PositiveInfinity, 1.0f);
            Vector2f v2 = new Vector2f(1.0f, 1.0f).Normalized;
            float deg = v1.AngleD(v2);
            float rad = v1.AngleR(v2);
            Assert.True(
                float.IsNaN(deg) || Math.Abs(deg - 45.0f) <= 1e-3f,
                $"Expected NaN or 45 deg for (+Inf, 1) vs (1, 1).Normalized, actual: {deg} deg ({rad} rad)");
        }

        [Fact]
        public void Lerp_IdenticalFiniteEndpoints_ReturnsEndpoint()
        {
            // 1.0f + 2^-23 and t = 0.25f + 2^-25
            Vector2f a = new Vector2f(1.0000001f, 1.0000001f);
            float t = 0.25000003f;
            Vector2f rVal = Vector2f.Lerp(a, a, t);
            Vector2f rRef = Vector2f.Lerp(ref a, ref a, t);
            Assert.True(
                rVal == a && rRef == a,
                $"Expected Lerp(a, a, t) == a ({a.x:G9}, {a.y:G9}), actual: val=({rVal.x:G9}, {rVal.y:G9}), ref=({rRef.x:G9}, {rRef.y:G9})");
        }

        [Fact]
        public void EpsilonEqual_EqualInfiniteVectors_ReturnsTrue()
        {
            Vector2f a = new Vector2f(float.PositiveInfinity, 0.0f);
            Vector2f b = new Vector2f(float.PositiveInfinity, 0.0f);
            Assert.True(a == b);
            Assert.True(a.EpsilonEqual(b, 1e-5f),
                $"Expected (+Inf, 0).EpsilonEqual((+Inf, 0), 1e-5f) == true because a == b, actual: false");
        }
    }
}
