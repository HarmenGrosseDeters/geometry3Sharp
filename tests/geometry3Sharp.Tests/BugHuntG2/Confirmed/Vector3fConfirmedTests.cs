using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class Vector3fConfirmedTests
    {
        // S01: Length overflows intermediate LengthSquared to +Infinity for finite vector (1e20f, 0, 0)
        // whose true Euclidean norm 1e20f is well within float range (float.MaxValue ~ 3.4e38f).
        [Fact]
        public void Length_LargeFiniteVector_ReturnsFiniteEuclideanNorm()
        {
            var v = new Vector3f(1e20f, 0.0f, 0.0f);
            float len = v.Length;

            Assert.True(MathUtil.IsFinite(len), $"Expected finite length 1e20f, got {len}");
            Assert.InRange(len, 1e20f * 0.9999f, 1e20f * 1.0001f);
        }

        // S02: Length underflows intermediate LengthSquared to 0 for normal finite vector (1e-23f, 0, 0)
        // whose true Euclidean norm 1e-23f is 15 orders of magnitude above min normal float (~1.18e-38f).
        [Fact]
        public void Length_SmallNormalFiniteVector_ReturnsNonZeroNorm()
        {
            var v = new Vector3f(1e-23f, 0.0f, 0.0f);
            float len = v.Length;

            Assert.InRange(len, 1e-23f * 0.9999f, 1e-23f * 1.0001f);
        }

        // S03: Normalize() overflows Length to +Infinity on finite (1e20f, 0, 0), computes invLength = 0,
        // silently zeroes the vector to (0, 0, 0) and returns +Infinity.
        [Fact]
        public void Normalize_LargeFiniteVector_ReturnsTrueLengthAndUnitDirection()
        {
            var v = new Vector3f(1e20f, 0.0f, 0.0f);
            float len = v.Normalize();

            Assert.True(
                MathUtil.IsFinite(len) && v.EpsilonEqual(Vector3f.AxisX, 1e-6f),
                $"Expected len=1e20f and v=(1, 0, 0), got len={len}, v=({v})");
            Assert.InRange(len, 1e20f * 0.9999f, 1e20f * 1.0001f);
        }

        // S04: Normalized overflows Length to +Infinity on finite (1e20f, 2e20f, 2e20f)
        // (true length 3e20f, true unit direction (1/3, 2/3, 2/3)) and silently returns Vector3f.Zero.
        [Fact]
        public void Normalized_LargeFiniteVector_ReturnsUnitVector()
        {
            var v = new Vector3f(1e20f, 2e20f, 2e20f);
            Vector3f u = v.Normalized;
            var expected = new Vector3f(1.0f / 3.0f, 2.0f / 3.0f, 2.0f / 3.0f);

            Assert.True(u.EpsilonEqual(expected, 1e-6f), $"Expected ({expected}), got ({u})");
        }

        // S05: Normalize(0.0f) with explicit zero epsilon underflows Length on normal finite (1e-23f, 0, 0),
        // silently returning 0 and overwriting the vector with (0, 0, 0).
        [Fact]
        public void Normalize_ExplicitZeroEpsilonOnSmallNormalVector_NormalizesVector()
        {
            var v = new Vector3f(1e-23f, 0.0f, 0.0f);
            float len = v.Normalize(0.0f);

            Assert.True(
                len >= 1e-23f * 0.9999f && len <= 1e-23f * 1.0001f && v.EpsilonEqual(Vector3f.AxisX, 1e-6f),
                $"Expected len=1e-23f and v=(1, 0, 0), got len={len}, v=({v})");
        }

        // S09: UnitCross on strictly orthogonal vectors of length 1e-4f (800x larger than MathUtil.Epsilonf)
        // squares the scale to 1e-8f < Epsilonf and silently returns Vector3f.Zero instead of AxisZ.
        // Twin Vector3d.UnitCross returns (0, 0, 1) for the same coordinates.
        [Fact]
        public void UnitCross_SmallOrthogonalVectors_ReturnsUnitNormal()
        {
            var a = new Vector3f(1e-4f, 0.0f, 0.0f);
            var b = new Vector3f(0.0f, 1e-4f, 0.0f);
            Vector3f n = a.UnitCross(b);

            Assert.True(n.EpsilonEqual(Vector3f.AxisZ, 1e-6f), $"Expected (0, 0, 1), got ({n})");
        }

        // S10: UnitCross on strictly orthogonal finite vectors of length 1e10f has finite cross product
        // (0, 0, 1e20f) yet Normalize() overflows Length to +Infinity and silently returns Vector3f.Zero.
        [Fact]
        public void UnitCross_LargeOrthogonalVectors_ReturnsUnitNormal()
        {
            var a = new Vector3f(1e10f, 0.0f, 0.0f);
            var b = new Vector3f(0.0f, 1e10f, 0.0f);
            Vector3f n = a.UnitCross(b);

            Assert.True(n.EpsilonEqual(Vector3f.AxisZ, 1e-6f), $"Expected (0, 0, 1), got ({n})");
        }

        // S11: AngleD and AngleR of the built-in unit constant Vector3f.OneNormalized with itself
        // return ~0.0198 degrees (~3.45e-4 rad) instead of 0 because Dot(v, v) = 1 - 2^-24 and Acos amplifies
        // the 1-ULP error by sqrt(2 / eps).
        [Fact]
        public void AngleD_And_AngleR_OneNormalizedWithItself_IsZero()
        {
            Vector3f u = Vector3f.OneNormalized;
            float angleD = u.AngleD(u);
            float angleR = u.AngleR(u);

            Assert.True(
                angleD >= 0.0f && angleD <= 1e-4f && angleR >= 0.0f && angleR <= 1e-6f,
                $"Expected AngleD<=1e-4 deg and AngleR<=1e-6 rad, got AngleD={angleD} deg, AngleR={angleR} rad");
        }

        // S12: AngleR and AngleD lose all significant digits on distinct unit vectors separated by 2e-4 rad
        // (~0.01146 deg): Dot rounds to 1.0f so Acos(Dot) returns exact 0.0f (100% relative error).
        [Fact]
        public void AngleR_And_AngleD_SmallAngleBetweenUnitVectors_ReturnsAccurateAngle()
        {
            var u = Vector3f.AxisX;
            var v = new Vector3f(1.0f, 2e-4f, 0.0f).Normalized;
            Assert.True(v.IsNormalized);

            float expectedR = (float)Math.Atan2(2e-4, 1.0);
            float expectedD = (float)(expectedR * MathUtil.Rad2Deg);

            float actualR = u.AngleR(v);
            float actualD = u.AngleD(v);

            Assert.True(
                actualR >= expectedR * 0.99f && actualR <= expectedR * 1.01f &&
                actualD >= expectedD * 0.99f && actualD <= expectedD * 1.01f,
                $"Expected AngleR~{expectedR} rad ({expectedD} deg), got AngleR={actualR} rad ({actualD} deg)");
        }

        // S16: Distance overflows intermediate dx*dx to +Infinity on finite vectors at distance 1e20f.
        [Fact]
        public void Distance_LargeFiniteVectors_DoesNotOverflow()
        {
            var a = Vector3f.Zero;
            var b = new Vector3f(1e20f, 0.0f, 0.0f);
            float d = a.Distance(b);

            Assert.True(MathUtil.IsFinite(d), $"Expected finite distance 1e20f, got {d}");
            Assert.InRange(d, 1e20f * 0.9999f, 1e20f * 1.0001f);
        }

        // S17: Distance underflows intermediate dx*dx to 0.0f on distinct finite vectors at normal-float distance 1e-23f.
        [Fact]
        public void Distance_SmallNormalFiniteVectors_DoesNotUnderflow()
        {
            var a = Vector3f.Zero;
            var b = new Vector3f(1e-23f, 0.0f, 0.0f);
            float d = a.Distance(b);

            Assert.InRange(d, 1e-23f * 0.9999f, 1e-23f * 1.0001f);
        }

        // S19: CompareTo implements IComparable<Vector3f> using != and < without NaN handling:
        // nan.CompareTo(nan) returns 1 (violates reflexivity), and nan.CompareTo(zero) == 1 while
        // zero.CompareTo(nan) == 1 (violates antisymmetry).
        [Fact]
        public void CompareTo_WithNaN_SatisfiesIComparableTotalOrder()
        {
            var nan = new Vector3f(float.NaN, 0.0f, 0.0f);
            var zero = Vector3f.Zero;

            int selfCmp = nan.CompareTo(nan);
            int nanToZero = nan.CompareTo(zero);
            int zeroToNan = zero.CompareTo(nan);

            Assert.True(
                selfCmp == 0 && nanToZero == -zeroToNan,
                $"Expected selfCmp=0 and antisymmetric comparisons, got nan.CompareTo(nan)={selfCmp}, nan.CompareTo(zero)={nanToZero}, zero.CompareTo(nan)={zeroToNan}");
        }

        // S20: Equals(Vector3f) and Equals(object) violate IEquatable<T>/Object.Equals reflexivity for NaN,
        // breaking HashSet<Vector3f> membership lookup immediately after insertion.
        [Fact]
        public void Equals_WithNaN_SatisfiesReflexivityAndHashSetMembership()
        {
            var nan = new Vector3f(float.NaN, 0.0f, 0.0f);
            bool eqTyped = nan.Equals(nan);
            bool eqObj = nan.Equals((object)nan);
            var set = new HashSet<Vector3f>();
            set.Add(nan);
            bool inSet = set.Contains(nan);

            Assert.True(
                eqTyped && eqObj && inSet,
                $"Expected all true for NaN reflexivity, got Equals(Vector3f)={eqTyped}, Equals(object)={eqObj}, HashSet.Contains={inSet}");
        }
    }
}
