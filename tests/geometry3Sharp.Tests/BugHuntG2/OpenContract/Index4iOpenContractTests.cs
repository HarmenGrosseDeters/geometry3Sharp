using System.Globalization;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class Index4iOpenContractTests
    {
        [Fact]
        public void ToString_NegativeIndex_IsInvariantUnderSwedishCulture()
        {
            CultureInfo prev = CultureInfo.CurrentCulture;
            try
            {
                CultureInfo.CurrentCulture = CultureInfo.GetCultureInfo("sv-SE");
                var idx = new Index4i(0, 1, 2, -1);

                string text = idx.ToString();

                Assert.Equal("[0,1,2,-1]", text);
            }
            finally
            {
                CultureInfo.CurrentCulture = prev;
            }
        }
    }
}
