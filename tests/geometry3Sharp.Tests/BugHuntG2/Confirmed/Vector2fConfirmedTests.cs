using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class Vector2fConfirmedTests
    {
        [Fact]
        public void CompareTo_NaN_IsReflexive()
        {
            Vector2f vx = new Vector2f(float.NaN, 0.0f);
            Vector2f vy = new Vector2f(0.0f, float.NaN);
            int cmpX = vx.CompareTo(vx);
            int cmpY = vy.CompareTo(vy);
            Assert.True(cmpX == 0 && cmpY == 0,
                $"Expected CompareTo(self) == 0 for (NaN, 0) and (0, NaN), actual: cmpX={cmpX}, cmpY={cmpY}");
        }

        [Fact]
        public void CompareTo_NaN_IsAntisymmetric()
        {
            Vector2f a = new Vector2f(float.NaN, 0.0f);
            Vector2f b = new Vector2f(1.0f, 0.0f);
            int ab = a.CompareTo(b);
            int ba = b.CompareTo(a);
            Assert.True(Math.Sign(ab) == -Math.Sign(ba),
                $"Expected antisymmetric CompareTo for (NaN, 0) vs (1, 0), actual: a.CompareTo(b)={ab}, b.CompareTo(a)={ba}");
        }

        [Fact]
        public void Equals_NaN_IsReflexive()
        {
            Vector2f v = new Vector2f(float.NaN, 0.0f);
            bool eqTyped = v.Equals(v);
            bool eqObj = ((object)v).Equals((object)v);
            var set = new HashSet<Vector2f> { v };
            bool inSet = set.Contains(v);
            Assert.True(eqTyped && eqObj && inSet,
                $"Expected reflexive Equals and HashSet lookup for (NaN, 0), actual: Equals(Vector2f)={eqTyped}, Equals(object)={eqObj}, HashSet.Contains={inSet}");
        }

        [Fact]
        public void Normalize_LargeFiniteVector_ProducesUnitVectorAndFiniteLength()
        {
            Vector2f v = new Vector2f(1e20f, 0.0f);
            float len = v.Normalize();
            Assert.True(
                !float.IsInfinity(len) && Math.Abs(len - 1e20f) <= 1e14f &&
                Math.Abs(v.x - 1.0f) <= 1e-6f && Math.Abs(v.y) <= 1e-6f && v.IsNormalized,
                $"Expected length=1e20 and v=(1, 0) (IsNormalized=true), actual: length={len}, v=({v.x}, {v.y}), IsNormalized={v.IsNormalized}");
        }

        [Fact]
        public void Normalized_LargeFiniteVector_ProducesUnitVector()
        {
            Vector2f v = new Vector2f(1e20f, 0.0f);
            Vector2f n = v.Normalized;
            Assert.True(
                Math.Abs(n.x - 1.0f) <= 1e-6f && Math.Abs(n.y) <= 1e-6f && n.IsNormalized,
                $"Expected Normalized=(1, 0), actual: ({n.x}, {n.y}), IsNormalized={n.IsNormalized}");
        }

        [Fact]
        public void UnitPerp_LargeFiniteVector_ProducesUnitRightPerp()
        {
            Vector2f v = new Vector2f(1e20f, 0.0f);
            Vector2f up = v.UnitPerp;
            Assert.True(
                Math.Abs(up.x) <= 1e-6f && Math.Abs(up.y - (-1.0f)) <= 1e-6f && up.IsNormalized,
                $"Expected UnitPerp=(0, -1), actual: ({up.x}, {up.y}), IsNormalized={up.IsNormalized}");
        }

        [Fact]
        public void AngleD_And_AngleR_SmallAngleBetweenUnitVectors_DoesNotCollapseToZero()
        {
            Vector2f v1 = Vector2f.AxisX;
            Vector2f v2 = new Vector2f(1.0f, 2e-4f).Normalized;
            Assert.True(v1.IsNormalized && v2.IsNormalized);

            float expectedRad = (float)Math.Atan2(2e-4, 1.0);
            float expectedDeg = (float)(expectedRad * MathUtil.Rad2Deg);
            float actualRad = v1.AngleR(v2);
            float actualDeg = v1.AngleD(v2);

            Assert.True(
                Math.Abs(actualRad - expectedRad) <= 1e-6f && Math.Abs(actualDeg - expectedDeg) <= 1e-4f,
                $"Expected angle=({expectedDeg:G9} deg, {expectedRad:G9} rad) between unit vectors (1,0) and (1,2e-4).Normalized, actual: ({actualDeg:G9} deg, {actualRad:G9} rad)");
        }
    }
}
