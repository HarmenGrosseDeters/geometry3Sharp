using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class LigniteWindowFitTests
    {
        /// <summary> screen pixels and display scaling, a 48 unit taskbar: the restore size of the 1600 x 980 window stays inside the work area </summary>
        [Theory]
        [InlineData(1920, 1200, 1.00, 1600, 980)]
        [InlineData(1920, 1200, 1.25, 1536, 912)]
        [InlineData(1920, 1200, 1.50, 1280, 752)]
        [InlineData(1920, 1080, 2.00, 960, 492)]
        [InlineData(1366, 768, 1.00, 1366, 720)]
        [InlineData(3840, 2160, 1.50, 1600, 980)]
        public void TheRestoreSizeFitsTheWorkArea(int pixelsX, int pixelsY, double scaling, double width, double height)
        {
            var (w, h) = WindowFit.Size(1600, 980, pixelsX / scaling, pixelsY / scaling - 48);
            Assert.Equal(width, w, 6);
            Assert.Equal(height, h, 6);
        }
    }
}
