using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class CircleTilingTests
    {
        // random boxes: inside the bounds, the spacing kept, and no further circle fits beside the last of a row or above
        [Fact]
        public void CircleTiling_StaysInside_KeepsTheSpacing_AndFillsTheRows()
        {
            var random = new Random(3898);
            for (int round = 0; round < 400; ++round) {
                double d = 0.5 + 2 * random.NextDouble(), spacing = round % 3 == 0 ? 0 : random.NextDouble();
                var element = new AxisAlignedBox2d(3, -2, 3 + d, -2 + d);
                var bounds = new AxisAlignedBox2d(-5, 7, -5 + d + 15 * random.NextDouble(), 7 + d + 15 * random.NextDouble());
                List<Vector2d> t = TilingUtil.BoundedCircleTiling2(element, bounds, spacing);
                double right = double.MinValue, top = double.MinValue, gap = double.MaxValue;
                for (int i = 0; i < t.Count; ++i) {
                    Vector2d min = element.Min + t[i];
                    Assert.True(min.x >= bounds.Min.x - 1e-9 && min.y >= bounds.Min.y - 1e-9);
                    right = Math.Max(right, min.x + d);
                    top = Math.Max(top, min.y + d);
                    for (int j = 0; j < i; ++j)
                        gap = Math.Min(gap, (t[i] - t[j]).Length - d);
                }
                Assert.True(right <= bounds.Max.x + 1e-9 && top <= bounds.Max.y + 1e-9);
                Assert.True(gap >= spacing - 1e-9);
                Assert.True(right + d + spacing > bounds.Max.x);
                // (where the shifted rows hold no circle, the last row may be two rows below the top)
                int rows = bounds.Width >= d + (d + spacing) / 2 ? 1 : 2;
                Assert.True(top + rows * (d + spacing) * Math.Sqrt(3) / 2 > bounds.Max.y - 1e-9);
            }
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1.0 / 1048576)]
        [InlineData(1048576.0)]
        public void CircleTiling_ExactFitCounts_AtEveryScale(double s)
        {
            var element = new AxisAlignedBox2d(0, 0, 2 * s, 2 * s);
            // three circles fill the width; the second row just fits in the height
            var bounds = new AxisAlignedBox2d(0, 0, 6 * s, (2 + Math.Sqrt(3)) * s);
            Assert.Equal(5, TilingUtil.BoundedCircleTiling2(element, bounds, 0).Count);
        }

        [Fact]
        public void CircleTiling_SpacingOfMinusTheDiameter_Throws()
        {
            var box = new AxisAlignedBox2d(0, 0, 1, 1);
            Assert.Throws<ArgumentOutOfRangeException>(() => TilingUtil.BoundedCircleTiling2(box, box, -1));
        }
    }
}
