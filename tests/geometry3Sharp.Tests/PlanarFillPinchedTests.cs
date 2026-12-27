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
        public void PinchedLoop_IsClosed()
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

            Assert.True(filled);
            Assert.True(mesh.IsClosed());
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
        }

        // turned boxes whose corners touch the sides at a vertex or beside one, exactly or off by rounding: what the filler says is what it did
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void CornersThatTouchASide_AreClosedOrReported(int side)
        {
            int closed = 0, open = 0;
            for (int sub = 1; sub <= 4; ++sub) {
                for (int at = 0; at <= 4; ++at) {
                    foreach (double height in new[] { 2.0, 6.0 }) {
                        DMesh3 tool = Box(new Vector3d(0, 0, -2), new Vector3d(3, height, 12), 1);
                        MeshTransforms.Rotate(tool, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, 45));
                        MeshTransforms.Translate(tool, new Vector3d(5 * at - 10, -10, 0));
                        MeshTransforms.Rotate(tool, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, 90 * side));
                        MeshTransforms.Translate(tool, new Vector3d(10, 10, 0));
                        var difference = new ExactMeshBoolean(Box(Vector3d.Zero, new Vector3d(20, 20, 10), sub), tool, ExactMeshBoolean.Operations.Difference);
                        Assert.True(difference.Compute());
                        var mesh = new DMesh3(difference.Result);
                        var cut = new MeshPlaneCut(mesh, new Vector3d(10, 10, 5.1), Vector3d.AxisZ);
                        Assert.True(cut.Cut());
                        var filler = new PlanarHoleFiller(cut);
                        Assert.Equal(filler.Fill(), mesh.IsClosed());
                        if (mesh.IsClosed()) closed++;
                        else {
                            open++;
                            Assert.True(filler.FailedMerges + filler.FailedInsertions + filler.DroppedHoleLoops > 0);
                        }
                    }
                }
            }
            Assert.True(closed > 12, closed + " closed, " + open + " open");
        }
    }
}
