using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.LargerCells with and without the proof that lets LargeCellContour take more large cells beside long triangles (#3201; the proof itself: LargeCellContourClearPartTests)
    /// </summary>
    [Collection("LargeCellContour switches")]     // (its statics)
    public class MeshOffsetClearPartTests
    {
        // the large cells of a turned thin plate: with the proof more of them inside, so fewer triangles (outside its long triangles block none); the result as clean and as near as without it
        [Theory]
        [InlineData(0.3, 1)] [InlineData(-0.12, 1.2)]
        public void WithTheProof_TheOffsetHasFewerTriangles_AndIsAsGood(double d, double fewer)
        {
            DMesh3 m = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(Vector3d.Zero, new Vector3d(3, 2, 0.3)) }.Generate().MakeDMesh();
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25));
            Func<MeshOffset> run = () => {
                var o = new MeshOffset(m, d) { RelativeCellSize = 0.25, LargerCells = true, MaxLargerShare = 1 };
                Assert.True(o.Compute() && o.UsedLargerCells, o.LargerReason);
                Assert.True(o.BandCertified && o.SurfaceComplete);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
                return o;
            };
            MeshOffset now = run(), before;
            LargeCellContour.ProveClearParts = false;
            try { before = run(); } finally { LargeCellContour.ProveClearParts = true; }
            Assert.True(fewer * now.Result.TriangleCount <= before.Result.TriangleCount, $"{now.Result.TriangleCount}, before {before.Result.TriangleCount}");
            Assert.Equal("", Invariance.Difference(now.Result, run().Result));
        }
    }
}
