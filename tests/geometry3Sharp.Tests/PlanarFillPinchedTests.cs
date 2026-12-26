using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class PlanarFillPinchedTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, int sub)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)),
                EdgeVertices = sub + 1
            };
            g.Generate();
            return g.MakeDMesh();
        }

        // #3930 (bug hunt G5 chains): the corner of a turned box touches the side of a box, so the cap's loop passes one place twice
        [Fact]
        public void PinchedLoop_OpenFillIsReported()
        {
            DMesh3 outer = Box(new Vector3d(0, 0, 0), new Vector3d(20, 20, 10), 4);
            DMesh3 inner = Box(new Vector3d(0, 0, -2), new Vector3d(6, 6, 12), 1);
            MeshTransforms.Rotate(inner, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, 45));
            MeshTransforms.Translate(inner, new Vector3d(10, 0, 0));
            var difference = new ExactMeshBoolean(outer, inner, ExactMeshBoolean.Operations.Difference);
            Assert.True(difference.Compute());

            var mesh = new DMesh3(difference.Result);
            var cut = new MeshPlaneCut(mesh, new Vector3d(10, 10, 5), Vector3d.AxisZ);
            Assert.True(cut.Cut());
            var filler = new PlanarHoleFiller(cut);
            bool filled = filler.Fill();

            if (mesh.IsClosed()) {
                Assert.True(filled);
                return;
            }
            Assert.False(filled);
            Assert.True(filler.OutputHasCracks && filler.FailedMerges > 0);
        }
    }
}
