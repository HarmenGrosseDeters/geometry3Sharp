using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class Vector2dConfirmedTests
    {
        [Fact]
        public void GetInformation_NullPoints_DoesNotDereferenceBeforeNullCheck()
        {
            // Line 357 explicitly checks (numPoints == 0 || points == null || epsilon < 0),
            // but line 356 dereferences points.Count first, making the null check dead code
            // and throwing NullReferenceException.
            Vector2d.Information info = default(Vector2d.Information);
            Exception ex = Record.Exception(() => Vector2d.GetInformation(null, 0.0, out info));
            Assert.False(ex is NullReferenceException,
                "Expected guard (or ArgumentNullException), not NullReferenceException from dead null check; got: " + ex);
        }

        [Fact]
        public void GetInformation_ExactCollinearIntegersWithTinyPositiveEpsilon_ReturnsDimension1()
        {
            // (0,0), (1,3), (3,9) are exact integers on y = 3x (perpendicular distance = 0).
            // With epsilon = 0 GetInformation returns mDimension = 1, but increasing tolerance
            // to epsilon = 1e-20 skips the epsilon==0 rounding margin and reports mDimension = 2.
            var pts = new List<Vector2d> {
                new Vector2d(0.0, 0.0),
                new Vector2d(1.0, 3.0),
                new Vector2d(3.0, 9.0)
            };

            Vector2d.GetInformation(pts, 0.0, out Vector2d.Information info0);
            Vector2d.GetInformation(pts, 1e-20, out Vector2d.Information infoEps);

            Assert.Equal(1, info0.mDimension);
            Assert.Equal(1, infoEps.mDimension);
        }

        [Fact]
        public void AngleR_And_AngleD_SmallAngleBetweenUnitVectors_PreservesPrecision()
        {
            // Realistic angle 1e-8 rad (>= 1e-9 rad) between unit vectors:
            // Dot rounds to 1.0 so Acos(Dot) collapses to exact 0.0 (100% relative error).
            double theta = 1e-8;
            var a = Vector2d.AxisX;
            var b = Vector2d.FromAngleRad(theta);

            Assert.True(b.IsNormalized);
            double actualR = a.AngleR(b);
            double actualD = a.AngleD(b);
            double expectedD = theta * MathUtil.Rad2Deg;

            Assert.True(Math.Abs(actualR - theta) < 1e-12,
                "Expected AngleR=" + theta + " rad, actual: " + actualR);
            Assert.True(Math.Abs(actualD - expectedD) < 1e-10,
                "Expected AngleD=" + expectedD + " deg, actual: " + actualD);
        }

        [Fact]
        public void CompareTo_WithNaN_SatisfiesReflexivityAndAntisymmetry()
        {
            // IComparable<T>.CompareTo must define a total order: a.CompareTo(a) == 0
            // and sgn(a.CompareTo(b)) == -sgn(b.CompareTo(a)).
            var nanVec = new Vector2d(double.NaN, 0.0);
            var finiteVec = new Vector2d(1.0, 0.0);

            int selfCmp = nanVec.CompareTo(nanVec);
            int ab = nanVec.CompareTo(finiteVec);
            int ba = finiteVec.CompareTo(nanVec);

            Assert.Equal(0, selfCmp);
            Assert.Equal(-Math.Sign(ba), Math.Sign(ab));
        }

        [Fact]
        public void Equals_WithNaN_IsReflexive()
        {
            // Object.Equals and IEquatable<T>.Equals must be reflexive (x.Equals(x) == true,
            // matching double.Equals) so HashSet<Vector2d> and Dictionary<Vector2d, T> work.
            var v = new Vector2d(double.NaN, 0.0);

            Assert.True(v.Equals(v), "IEquatable<Vector2d>.Equals must be reflexive");
            Assert.True(((object)v).Equals((object)v), "Object.Equals must be reflexive");

            var set = new HashSet<Vector2d>();
            set.Add(v);
            Assert.Contains(v, set);
        }
    }
}
