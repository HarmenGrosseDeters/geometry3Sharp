using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G8_R2_OpenContractTests
    {
        [Fact]
        public void IntrLine2Line2_Classify_ParallelShiftedOrigin()
        {
            Vector2d s = Vector2d.Zero;
            IntersectionType type = IntrLine2Line2.Classify(
                Vector2d.Zero, Vector2d.AxisX,
                new Vector2d(2.0e9, 10.0), Vector2d.AxisX,
                MathUtil.ZeroTolerance, ref s);

            Assert.Equal(IntersectionType.Empty, type);
        }

        [Fact]
        public void IntrLine2Line2_Classify_NaNOrigin()
        {
            Vector2d s = Vector2d.Zero;
            IntersectionType type = IntrLine2Line2.Classify(
                new Vector2d(double.NaN, 0.0), Vector2d.AxisX,
                Vector2d.Zero, Vector2d.AxisY,
                MathUtil.ZeroTolerance, ref s);

            Assert.NotEqual(IntersectionType.Point, type);
        }
}
}
