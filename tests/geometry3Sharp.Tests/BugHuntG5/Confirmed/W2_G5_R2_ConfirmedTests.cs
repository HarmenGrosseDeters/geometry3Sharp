using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G5_R2_ConfirmedTests
    {
        [Fact]
        public void FrameGridIndexer3_FromGridInt_UtmOriginSubCellSize_PreservesSubUlpOffset()
        {
            Frame3f frame = new Frame3f(new Vector3f(4194304f, 5242880f, 0f));
            var indexer = new FrameGridIndexer3(frame, new Vector3f(0.125f, 0.125f, 0.125f));

            Vector3i cell = new Vector3i(1, 2, 3);
            Vector3d expected = new Vector3d(4194304.125, 5242880.25, 0.375);

            Vector3d fromInt = indexer.FromGrid(cell);
            Vector3d fromDbl = indexer.FromGrid(new Vector3d(cell.x, cell.y, cell.z));

            Assert.Equal(expected, fromInt);
            Assert.Equal(fromDbl, fromInt);
            Assert.Equal(cell, indexer.ToGrid(fromInt));
        }

        [Fact]
        public void FrameGridIndexer3_FromGridInt_LargeGridIndexBeyondFloat24Bit_IsExact()
        {
            var indexer = new FrameGridIndexer3(Frame3f.Identity, Vector3f.One);

            Vector3i cell = new Vector3i(16777217, -16777217, 100000001);
            Vector3d expected = new Vector3d(16777217.0, -16777217.0, 100000001.0);

            Vector3d fromInt = indexer.FromGrid(cell);
            Vector3d fromDbl = indexer.FromGrid(new Vector3d(cell.x, cell.y, cell.z));

            Assert.Equal(expected, fromInt);
            Assert.Equal(fromDbl, fromInt);
            Assert.Equal(cell, indexer.ToGrid(fromInt));
        }

        [Fact]
        public void FrameGridIndexer3_FromGridInt_Exact180RotationWithUtmOrigin_MatchesFromGridDouble()
        {
            Quaternionf rot180Z = new Quaternionf(0f, 0f, 1f, 0f);
            Frame3f frame = new Frame3f(new Vector3f(4194304f, 5242880f, 0f), rot180Z);
            var indexer = new FrameGridIndexer3(frame, new Vector3f(0.125f, 0.25f, 0.5f));

            Vector3i cell = new Vector3i(1, 1, 1);
            Vector3d expected = new Vector3d(4194303.875, 5242879.75, 0.5);

            Vector3d fromInt = indexer.FromGrid(cell);
            Vector3d fromDbl = indexer.FromGrid(new Vector3d(cell.x, cell.y, cell.z));

            Assert.Equal(expected, fromInt);
            Assert.Equal(fromDbl, fromInt);
            Assert.Equal(cell, indexer.ToGrid(fromInt));
        }

        [Fact]
        public void MultigridIndexer3_NonPositiveBlockSize_RejectsInvalidBlockSize()
        {
            Assert.ThrowsAny<ArgumentException>(() => {
                var neg = new MultigridIndexer3(new Vector3i(-4, 4, 4));
                neg.ToBlock(new Vector3i(1, 0, 0));
            });

            Assert.ThrowsAny<ArgumentException>(() => {
                var zero = new MultigridIndexer3(new Vector3i(0, 4, 4));
                zero.FromBlock(new Vector3i(1, 0, 0));
            });
        }

        [Fact]
        public void MultigridIndexer2_NonPositiveBlockSize_RejectsInvalidBlockSize()
        {
            Assert.ThrowsAny<ArgumentException>(() => {
                var neg = new MultigridIndexer2(new Vector2i(-4, 4));
                neg.ToBlock(new Vector2i(1, 0));
            });

            Assert.ThrowsAny<ArgumentException>(() => {
                var zero = new MultigridIndexer2(new Vector2i(0, 4));
                zero.FromBlock(new Vector2i(1, 0));
            });
        }
    }
}
