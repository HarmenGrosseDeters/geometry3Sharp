using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3366: in a file of its own with public members only, so that it also compiles against the library before the change
    public class SolidPlaneCutThinLayerTests
    {
        // a plane 1e-12 diagonals under the top of a prism with three sides: the exact boolean left a flake of four triangles beyond it
        [Fact]
        public void LayerUnderATriangle_IsEmpty_NotAFlake()
        {
            var prism = new DMesh3();
            for (int i = 0; i < 6; ++i) {
                double angle = 2 * Math.PI * (i / 2) / 3 + 0.1;
                prism.AppendVertex(new Vector3d(Math.Cos(angle), Math.Sin(angle), i % 2));
            }
            for (int i = 0; i < 6; i += 2) {
                int j = (i + 2) % 6;
                prism.AppendTriangle(i, j, j + 1);
                prism.AppendTriangle(i, j + 1, i + 1);
            }
            prism.AppendTriangle(1, 3, 5);
            prism.AppendTriangle(0, 4, 2);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(prism));
            var cut = new SolidPlaneCut(prism, new Vector3d(0, 0, 1 - 1e-12 * prism.CachedBounds.DiagonalLength), Vector3d.AxisZ);
            Assert.True(cut.Compute());
            Assert.Equal(SolidPlaneCut.HalfKind.Empty, cut.RemovedKind);
            Assert.Equal(0, cut.Removed.TriangleCount);
            Assert.Equal(SolidPlaneCut.HalfKind.Solid, cut.KeptKind);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cut.Kept));
            Assert.InRange(MeshMeasurements.VolumeArea(cut.Kept, cut.Kept.TriangleIndices(), cut.Kept.GetVertex).x, 1.29903, 1.29905);
        }
    }
}
