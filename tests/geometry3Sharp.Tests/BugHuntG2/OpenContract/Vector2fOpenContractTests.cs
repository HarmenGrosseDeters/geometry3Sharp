using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class Vector2fOpenContractTests
    {
        [Fact]
        public void Normalize_NegativeEpsilonOnZero_DoesNotProduceNaN()
        {
            Vector2f v = Vector2f.Zero;
            float len = v.Normalize(-1.0f);
            Assert.True(
                len == 0.0f && v.IsFinite && v == Vector2f.Zero,
                $"Expected length=0 and finite Zero vector, actual: length={len}, v=({v.x}, {v.y})");
        }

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
        public void Normalize_InfiniteComponent_DoesNotReturnInfinityWithPartialNaN()
        {
            Vector2f v = new Vector2f(float.PositiveInfinity, 1.0f);
            float len = v.Normalize();
            Assert.True(
                Math.Abs(v.x - 1.0f) <= 1e-6f && Math.Abs(v.y) <= 1e-6f,
                $"Expected (+Inf, 1).Normalize() to yield (1, 0), actual: length={len}, v=({v.x}, {v.y})");
        }

        [Fact]
        public void Normalize_ZeroEpsilon_SubnormalLengthSquared_IsAccurateUnitVector()
        {
            Vector2f v = new Vector2f(1e-22f, 0.0f);
            float len = v.Normalize(0.0f);
            Assert.True(
                Math.Abs(v.x - 1.0f) <= 1e-6f && v.IsNormalized,
                $"Expected v=(1, 0) (IsNormalized=true) for (1e-22, 0).Normalize(0), actual: length={len:G9}, v=({v.x:G9}, {v.y:G9}), IsNormalized={v.IsNormalized}");
        }

        [Fact]
        public void Normalize_ZeroEpsilon_SmallNormalVector_DoesNotUnderflowToZero()
        {
            Vector2f v = new Vector2f(1e-23f, 0.0f);
            float len = v.Normalize(0.0f);
            Assert.True(
                Math.Abs(len - 1e-23f) <= 1e-29f && Math.Abs(v.x - 1.0f) <= 1e-6f && v.IsNormalized,
                $"Expected length=1e-23 and v=(1, 0), actual: length={len:G9}, v=({v.x:G9}, {v.y:G9})");
        }

        [Fact]
        public void Length_LargeFiniteVector_DoesNotOverflowToInfinity()
        {
            Vector2f v = new Vector2f(1e20f, 0.0f);
            float len = v.Length;
            Assert.True(
                !float.IsInfinity(len) && Math.Abs(len - 1e20f) <= 1e14f,
                $"Expected Length=1e20, actual: {len}");
        }

        [Fact]
        public void Length_SmallNormalVector_DoesNotUnderflowToZero()
        {
            Vector2f v = new Vector2f(1e-23f, 0.0f);
            float len = v.Length;
            Assert.True(
                Math.Abs(len - 1e-23f) <= 1e-29f,
                $"Expected Length=1e-23, actual: {len:G9}");
        }

        [Fact]
        public void Distance_LargeFiniteVectors_DoesNotOverflowToInfinity()
        {
            Vector2f a = Vector2f.Zero;
            Vector2f b = new Vector2f(1e20f, 0.0f);
            float dist = a.Distance(b);
            Assert.True(
                !float.IsInfinity(dist) && Math.Abs(dist - 1e20f) <= 1e14f,
                $"Expected Distance=1e20, actual: {dist}");
        }

        [Fact]
        public void Distance_SmallNormalVectors_DoesNotUnderflowToZero()
        {
            Vector2f a = Vector2f.Zero;
            Vector2f b = new Vector2f(1e-23f, 0.0f);
            float dist = a.Distance(b);
            Assert.True(
                Math.Abs(dist - 1e-23f) <= 1e-29f,
                $"Expected Distance=1e-23, actual: {dist:G9}");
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
        public void Indexer_OutOfRangeIndex_ThrowsInsteadOfAccessingY()
        {
            Vector2f v = new Vector2f(1.0f, 2.0f);
            Assert.Throws<IndexOutOfRangeException>(() =>
            {
                float _ = v[2];
            });
        }

        [Fact]
        public void Indexer_OutOfRangeSet_ThrowsInsteadOfMutatingY()
        {
            Vector2f v = new Vector2f(1.0f, 2.0f);
            Assert.Throws<IndexOutOfRangeException>(() =>
            {
                v[2] = 99.0f;
            });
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
        public void Lerp_AtEndpointOne_WithInfiniteStart_ReturnsEndEndpoint()
        {
            Vector2f a = new Vector2f(float.PositiveInfinity, 0.0f);
            Vector2f b = new Vector2f(5.0f, 6.0f);
            Vector2f r = Vector2f.Lerp(a, b, 1.0f);
            Assert.True(
                r == b,
                $"Expected Lerp((+Inf, 0), (5, 6), 1) == (5, 6), actual: ({r.x}, {r.y})");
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

        [Fact]
        public void Cross_And_DotPerp_NearlyParallelExactFloats_DoNotCancelToZero()
        {
            // Exact binary32 integers: 1000001*1000001 - 1000000*1000002 = +1 exactly.
            Vector2f u = new Vector2f(1000001.0f, 1000000.0f);
            Vector2f v = new Vector2f(1000002.0f, 1000001.0f);
            float cross = u.Cross(v);
            float dotPerp = u.DotPerp(v);
            Assert.True(
                Math.Abs(cross - 1.0f) <= 1e-5f && Math.Abs(dotPerp - 1.0f) <= 1e-5f,
                $"Expected exact Cross/DotPerp=+1, actual: Cross={cross}, DotPerp={dotPerp}");
        }

        [Fact]
        public void Cross_And_DotPerp_IdenticalLargeVector_DoNotOverflowToNaN()
        {
            Vector2f u = new Vector2f(1e20f, 1e20f);
            float cross = u.Cross(u);
            float dotPerp = u.DotPerp(u);
            Assert.True(
                cross == 0.0f && dotPerp == 0.0f,
                $"Expected u.Cross(u) == 0 and u.DotPerp(u) == 0 for (1e20, 1e20), actual: Cross={cross}, DotPerp={dotPerp}");
        }

        [Fact]
        public void Dot_NearlyOrthogonalExactFloats_DoesNotCancelToZero()
        {
            // Exact binary32 integers: 1000001*1000001 + (-1000000)*1000002 = +1 exactly.
            Vector2f u = new Vector2f(1000001.0f, -1000000.0f);
            Vector2f v = new Vector2f(1000001.0f, 1000002.0f);
            float dot = u.Dot(v);
            Assert.True(
                Math.Abs(dot - 1.0f) <= 1e-5f,
                $"Expected exact Dot=+1, actual: {dot}");
        }

        [Fact]
        public void Dot_OrthogonalLargeVectors_DoesNotOverflowToNaN()
        {
            Vector2f u = new Vector2f(1e20f, 1e20f);
            Vector2f v = u.Perp; // (1e20, -1e20)
            float dot = u.Dot(v);
            Assert.True(
                dot == 0.0f,
                $"Expected u.Dot(u.Perp) == 0 for (1e20, 1e20), actual: {dot}");
        }

        [Fact]
        public void ArrayConstructors_NullArray_ThrowArgumentNullException()
        {
            Assert.Throws<ArgumentNullException>(() => new Vector2f((float[])null));
            Assert.Throws<ArgumentNullException>(() => new Vector2f((double[])null));
        }
    }
}
