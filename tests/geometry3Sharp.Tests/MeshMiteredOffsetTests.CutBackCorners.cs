// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> (#2363) The counter of the corners cut back by tighter edge planes: set where the vertex would have lost its corner, reset by the next run, zero on inputs whose corners stay inside the box. </summary>
    public class MeshMiteredOffsetTests_CutBackCorners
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
            Assert.True(op.CutBackCornerCount >= 1);

            DMesh3 exposed = op.Mesh;
            op.Mesh = null;
            Assert.False(op.Compute());
            Assert.Equal(0, op.CutBackCornerCount);

            op.Mesh = exposed;
            Assert.True(op.Compute(), op.Error);
            var box = new TrivialBox3Generator { Box = Box3d.UnitZeroCentered };
            op.Mesh = box.Generate().MakeDMesh();
            if (Invariance.Volume(op.Mesh) < 0) op.Mesh.ReverseOrientation();
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0, op.CutBackCornerCount);
        }

        // A folded star (an invalid input, refused as inside-out) whose corner has no bound between its edges: it is rejected, not kept as cut by the clipping box.
        [Fact]
        public void UnboundedCornerIsRejected()
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(-0.04, -1.16, -0.02), new Vector3d(0.742, -1.18, -0.1), new Vector3d(1.224, 2.25, -0.08), new Vector3d(1.367, 2.27, -0.08), new Vector3d(-0.017, 1.54, 0.02), new Vector3d(-1.021, 0.16, -2) })
                m.AppendVertex(v);
            for (int k = 0; k < 5; ++k) {
                m.AppendTriangle(0, 1 + k, 1 + (k + 1) % 5);
                m.AppendTriangle(6, 1 + (k + 1) % 5, 1 + k);
            }
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.181 };
            Assert.False(op.Compute());
            Assert.Equal(0, op.CutBackCornerCount);
        }
    }
}
