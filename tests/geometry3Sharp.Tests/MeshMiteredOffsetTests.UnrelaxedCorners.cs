// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> (#2363) The counter of the corners cut back with the unrelaxed edge planes: set where the vertex would have lost its corner, reset by the next run, zero on inputs that never relax to the box. </summary>
    public class MeshMiteredOffsetTests_UnrelaxedCorners
    {
        // the first shape of MeshMiteredOffsetExposedVertexTests: dihedral angles 11.7, 4.5, 0.3 and 7.5 degrees at vertex 0
        static DMesh3 ExposedVertex()
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(0.25, -4.57, 0.92), new Vector3d(0.03, 3.19, -0.62), new Vector3d(-0.02, 4.11, -0.81), new Vector3d(-0.28, 3.1, -0.66), new Vector3d(0.27, -0.31, -1.59) })
                m.AppendVertex(v);
            for (int k = 0; k < 4; ++k) {
                m.AppendTriangle(0, 1 + k, 1 + (k + 1) % 4);
                m.AppendTriangle(5, 1 + (k + 1) % 4, 1 + k);
            }
            return m;
        }

        [Fact]
        public void CounterNamesTheCutBackCorners()
        {
            var op = new MeshMiteredOffset { Mesh = ExposedVertex(), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.05 };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UnrelaxedCornerCount >= 1);

            var box = new TrivialBox3Generator { Box = Box3d.UnitZeroCentered };
            op.Mesh = box.Generate().MakeDMesh();
            if (Invariance.Volume(op.Mesh) < 0) op.Mesh.ReverseOrientation();
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0, op.UnrelaxedCornerCount);

            op.Mesh = null;
            Assert.False(op.Compute());
            Assert.Equal(0, op.UnrelaxedCornerCount);
        }
    }
}
