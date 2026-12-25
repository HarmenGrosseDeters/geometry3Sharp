using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G8_R1_OpenContractTests
    {
        static bool IsFiniteDouble(double x)
        {
            return !double.IsNaN(x) && !double.IsInfinity(x);
        }

        [Fact]
        public void IntrLine2Line2_Classify_ParallelLines_OriginShiftInvariance()
        {
            Vector2d s1 = Vector2d.Zero;
            Vector2d s2 = Vector2d.Zero;
            IntersectionType t1 = IntrLine2Line2.Classify(
                Vector2d.Zero, Vector2d.AxisX,
                new Vector2d(0.0, 0.005), Vector2d.AxisX,
                MathUtil.ZeroTolerance, ref s1);
            IntersectionType t2 = IntrLine2Line2.Classify(
                Vector2d.Zero, Vector2d.AxisX,
                new Vector2d(1e6, 0.005), Vector2d.AxisX,
                MathUtil.ZeroTolerance, ref s2);

            Assert.Equal(IntersectionType.Empty, t1);
            Assert.Equal(IntersectionType.Empty, t2);
        }

        [Fact]
        public void IntrLine2Line2_Classify_NonFiniteOrigin_NotPoint()
        {
            Vector2d s = Vector2d.Zero;
            IntersectionType t = IntrLine2Line2.Classify(
                new Vector2d(double.NaN, 0.0), Vector2d.AxisX,
                Vector2d.Zero, Vector2d.AxisY,
                MathUtil.ZeroTolerance, ref s);

            Assert.Equal(IntersectionType.Empty, t);
        }
}
}
