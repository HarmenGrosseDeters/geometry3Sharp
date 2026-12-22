using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// (#3201) An inset a little deeper than half a plate is thick. Only the public API, in a file of its own, so that it also compiles against the
    /// library before the proof on cubes and fails there with NotResolved (MeshOffsetEmptyProofTests has the rest)
    /// </summary>
    public class MeshOffsetThinPlateTests
    {
        [Fact]
        public void InsetJustBeyondHalfThePlate_IsEmpty()
        {
            // half thickness 0.05, turned so that the grid is not parallel to it
            DMesh3 plate = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.3, 0.05)) }.Generate().MakeDMesh();
            MeshTransforms.Rotate(plate, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 40));
            var op = new MeshOffset(plate, -0.0501) { RelativeCellSize = 0.5 };
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.Empty, op.ResultStatus);

            // a smaller inset leaves a plate of half thickness 0.025
            var left = new MeshOffset(plate, -0.025) { RelativeCellSize = 0.5 };
            Assert.True(left.Compute(), left.ResultStatus.ToString());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(left.Result));
            double volume = MeshMeasurements.VolumeArea(left.Result, left.Result.TriangleIndices(), left.Result.GetVertex).x;
            Assert.InRange(volume, 0.95 * 8 * 0.475 * 0.275 * 0.025, 1.05 * 8 * 0.475 * 0.275 * 0.025);
        }
    }
}
