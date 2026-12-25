using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class PointHashGrid3dOpenContractTests
    {
        // spatial/PointHashGrid3d.cs:96-106 (UpdatePoint): when value is not present in old_pos's cell
        // and old_idx != new_idx, remove_point returns false (silently swallowed when gDevAssert is inactive),
        // yet insert_point still executes unconditionally and fabricates a phantom point at new_pos.
        [Fact]
        public void S03_UpdatePoint_MissingPoint_SilentlyInsertsGhostPoint()
        {
            PointHashGrid3d<int> grid = new PointHashGrid3d<int>(1.0, -1);
            Vector3d oldPos = new Vector3d(0.2, 0.2, 0.2);
            Vector3d newPos = new Vector3d(5.2, 0.2, 0.2);

            grid.UpdatePoint(42, oldPos, newPos);

            KeyValuePair<int, double> found = grid.FindNearestInRadius(
                newPos,
                1.0,
                id => id == 42 ? 0.0 : 100.0);
            Assert.Equal(-1, found.Key);
            Assert.Equal(double.MaxValue, found.Value);
        }

        // spatial/PointHashGrid3d.cs:112-122 (UpdatePointUnsafe): same unconditional insert_point after
        // remove_point returns false silently fabricates a phantom point at new_pos.
        [Fact]
        public void S04_UpdatePointUnsafe_MissingPoint_SilentlyInsertsGhostPoint()
        {
            PointHashGrid3d<int> grid = new PointHashGrid3d<int>(1.0, -1);
            Vector3d oldPos = new Vector3d(0.2, 0.2, 0.2);
            Vector3d newPos = new Vector3d(5.2, 0.2, 0.2);

            grid.UpdatePointUnsafe(42, oldPos, newPos);

            KeyValuePair<int, double> found = grid.FindNearestInRadius(
                newPos,
                1.0,
                id => id == 42 ? 0.0 : 100.0);
            Assert.Equal(-1, found.Key);
            Assert.Equal(double.MaxValue, found.Value);
        }

        // spatial/PointHashGrid3d.cs:96-106 (UpdatePoint): when old_pos lies in the wrong cell,
        // remove_point returns false (swallowed) and insert_point still inserts into new_pos,
        // silently duplicating the point in two distinct grid cells simultaneously.
        [Fact]
        public void S05_UpdatePoint_WrongOldPos_SilentlyDuplicatesPointAcrossTwoCells()
        {
            PointHashGrid3d<int> grid = new PointHashGrid3d<int>(1.0, -1);
            Vector3d actualPos = new Vector3d(0.2, 0.2, 0.2);
            Vector3d wrongOldPos = new Vector3d(2.2, 0.2, 0.2);
            Vector3d newPos = new Vector3d(5.2, 0.2, 0.2);

            grid.InsertPoint(7, actualPos);
            grid.UpdatePoint(7, wrongOldPos, newPos);

            bool inActual = grid.RemovePoint(7, actualPos);
            bool inNew = grid.RemovePoint(7, newPos);
            Assert.False(inActual && inNew);
        }

        // spatial/PointHashGrid3d.cs:112-122 (UpdatePointUnsafe): same silent duplication across two cells
        // when old_pos lies in the wrong cell.
        [Fact]
        public void S06_UpdatePointUnsafe_WrongOldPos_SilentlyDuplicatesPointAcrossTwoCells()
        {
            PointHashGrid3d<int> grid = new PointHashGrid3d<int>(1.0, -1);
            Vector3d actualPos = new Vector3d(0.2, 0.2, 0.2);
            Vector3d wrongOldPos = new Vector3d(2.2, 0.2, 0.2);
            Vector3d newPos = new Vector3d(5.2, 0.2, 0.2);

            grid.InsertPointUnsafe(7, actualPos);
            grid.UpdatePointUnsafe(7, wrongOldPos, newPos);

            bool inActual = grid.RemovePointUnsafe(7, actualPos);
            bool inNew = grid.RemovePointUnsafe(7, newPos);
            Assert.False(inActual && inNew);
        }
    }
}
