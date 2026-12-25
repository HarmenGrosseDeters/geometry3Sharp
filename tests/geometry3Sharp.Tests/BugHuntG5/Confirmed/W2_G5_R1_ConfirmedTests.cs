using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G5_R1_ConfirmedTests
    {
        [Fact]
        public void FrameGridIndexer3_FromGridInt_UtmOriginPreservesSubMetreOffsetAndRoundTrips()
        {
            Vector3f origin = new Vector3f(500000f, 5000000f, 4194304f);
            Vector3f cellSize = new Vector3f(0.015625f, 0.125f, 0.125f);
            var indexer = new FrameGridIndexer3(new Frame3f(origin), cellSize);

            Vector3i[] indices = new Vector3i[] {
                new Vector3i(1, 1, 1),
                new Vector3i(-1, -1, -1),
                new Vector3i(2, 2, 2)
            };

            foreach (Vector3i idx in indices) {
                double expectedX = 500000.0 + idx.x * 0.015625;
                double expectedY = 5000000.0 + idx.y * 0.125;
                double expectedZ = 4194304.0 + idx.z * 0.125;

                Vector3d actual = indexer.FromGrid(idx);
                Assert.Equal(expectedX, actual.x);
                Assert.Equal(expectedY, actual.y);
                Assert.Equal(expectedZ, actual.z);
                Assert.Equal(idx, indexer.ToGrid(actual));
            }
        }

        [Fact]
        public void FrameGridIndexer3_FromGridInt_LargeIntegerGridIndexPreservesExactBits()
        {
            var indexer = new FrameGridIndexer3(Frame3f.Identity, Vector3f.One);
            Vector3i idx = new Vector3i(16777217, -16777217, 100000003);

            Vector3d actual = indexer.FromGrid(idx);
            Assert.Equal(16777217.0, actual.x);
            Assert.Equal(-16777217.0, actual.y);
            Assert.Equal(100000003.0, actual.z);
            Assert.Equal(idx, indexer.ToGrid(actual));
        }

        [Fact]
        public void FrameGridIndexer3_FromGridInt_RotatedFrameAtUtmOriginPreservesOffsetAndRoundTrips()
        {
            Quaternionf axisPermute = new Quaternionf(0.5f, 0.5f, 0.5f, 0.5f);
            Frame3f frame = new Frame3f(new Vector3f(4194304f, 4194304f, 4194304f), axisPermute);
            Vector3f cellSize = new Vector3f(0.125f, 0.125f, 0.125f);
            var indexer = new FrameGridIndexer3(frame, cellSize);

            Vector3i idx = new Vector3i(1, -1, 2);
            double expectedX = 4194304.0 + 2 * 0.125;
            double expectedY = 4194304.0 + 1 * 0.125;
            double expectedZ = 4194304.0 - 1 * 0.125;

            Vector3d actual = indexer.FromGrid(idx);
            Assert.Equal(expectedX, actual.x);
            Assert.Equal(expectedY, actual.y);
            Assert.Equal(expectedZ, actual.z);
            Assert.Equal(idx, indexer.ToGrid(actual));
        }
    }
}
