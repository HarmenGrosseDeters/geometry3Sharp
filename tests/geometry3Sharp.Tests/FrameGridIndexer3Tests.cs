using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class FrameGridIndexer3Tests
    {
        // C48: the corner was computed in float; with cell 0.1, 445 of 1000 indices did not come back
        [Theory]
        [InlineData(0.1f)]
        [InlineData(0.3f)]
        [InlineData(0.003f)]
        public void CellCorner_ComesBackFromToGrid(float cell)
        {
            var indexer = new FrameGridIndexer3(Frame3f.Identity, new Vector3f(cell, cell, cell));
            for (int i = -500; i < 500; ++i) {
                var index = new Vector3i(i, 3 * i + 1, 1000000 + i);
                Vector3d corner = indexer.FromGrid(index);
                Assert.Equal(index.x * (double)cell, corner.x);
                Assert.Equal(index.z * (double)cell, corner.z);
                Assert.Equal(index, indexer.ToGrid(corner));
            }
        }

        [Fact]
        public void CellCorner_AgreesWithTheRealValuedMapUnderSimilarity()
        {
            foreach (Similarity s in Similarity.All()) {
                var frame = new Frame3f((Vector3f)s.Translation, (Quaternionf)Quaterniond.Identity);
                var indexer = new FrameGridIndexer3(frame, Vector3f.One * (float)s.ApplyLength(0.1));
                var index = new Vector3i(7, -13, 29);
                Assert.Equal(indexer.FromGrid(new Vector3d(7, -13, 29)), indexer.FromGrid(index));
                Assert.Equal(index, indexer.ToGrid(indexer.FromGrid(new Vector3d(7.5, -12.5, 29.5))));
            }
        }
    }
}
