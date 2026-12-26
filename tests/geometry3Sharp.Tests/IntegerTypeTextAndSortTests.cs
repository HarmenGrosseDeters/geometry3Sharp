using System.Collections.Generic;
using System.Globalization;
using g3;
using Xunit;

namespace g3.Tests
{
    /// <summary> Integer vectors and index types write the same text in every culture and sort (#3947). </summary>
    public class IntegerTypeTextAndSortTests
    {
        [Fact]
        public void ToString_CultureWithItsOwnMinusSign_WritesTheAsciiMinus()
        {
            CultureInfo before = CultureInfo.CurrentCulture;
            try {
                // the minus sign of eg nb-NO and sv-SE under ICU
                var culture = (CultureInfo)CultureInfo.InvariantCulture.Clone();
                culture.NumberFormat.NegativeSign = "\u2212";
                CultureInfo.CurrentCulture = culture;

                Assert.Equal("-1 -2", new Vector2i(-1, -2).ToString());
                Assert.Equal("-1 -2", new Vector2l(-1, -2).ToString());
                Assert.Equal("-1 -2 -3", new Vector3i(-1, -2, -3).ToString());
                Assert.Equal("[-1,-2]", new Index2i(-1, -2).ToString());
                Assert.Equal("[-1,-2,-3]", new Index3i(-1, -2, -3).ToString());
                Assert.Equal("[-1,-2,-3,-4]", new Index4i(-1, -2, -3, -4).ToString());
                Assert.Equal("[-2,-1]", new Interval1i(-2, -1).ToString());
                Assert.Equal("x[-2,-1] y[-4,-3]", new AxisAlignedBox2i(-2, -4, -1, -3).ToString());
                Assert.Equal("x[-2,-1] y[-4,-3] z[-6,-5]", new AxisAlignedBox3i(-2, -4, -6, -1, -3, -5).ToString());
            } finally {
                CultureInfo.CurrentCulture = before;
            }
        }

        [Fact]
        public void Index4i_Sort_OrdersByTheFirstDifferingMember()
        {
            var list = new List<Index4i> {
                new Index4i(2, 0, 0, 0), new Index4i(1, 0, 0, 1), new Index4i(1, 0, 0, 0), new Index4i(1, -1, 5, 5), new Index4i(1, 0, 1, 0) };
            list.Sort();
            Assert.Equal(new[] {
                new Index4i(1, -1, 5, 5), new Index4i(1, 0, 0, 0), new Index4i(1, 0, 0, 1), new Index4i(1, 0, 1, 0),
                new Index4i(2, 0, 0, 0) }, list);
            Assert.True(list.BinarySearch(new Index4i(1, 0, 0, 1)) == 2);
            Assert.IsAssignableFrom<System.IEquatable<Index4i>>(list[0]);
        }
    }
}
