using System.Linq;
using Xunit;
using g3;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    /// <summary> repair --method auto keeps hollow spaces and reports them (#1786). </summary>
    public class RepairHollowSpacesCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public RepairHollowSpacesCliTests(TestMeshes meshes) { m = meshes; }

        static void Box(DMesh3 to, double a, double b, bool inward, double x = 0)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(a + x, a, a), new Vector3d(b + x, b, b))), NoSharedVertices = false }.Generate().MakeDMesh();
            if (MeshMeasurements.VolumeArea(box, box.TriangleIndices(), box.GetVertex).x < 0 != inward)
                box.ReverseOrientation();
            MeshEditor.Append(to, box);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Auto_KeepsTheHollowSpace(bool freePartTurnedWrong)
        {
            var mesh = new DMesh3();
            Box(mesh, 0, 10, false);
            Box(mesh, 3, 6, true);
            Box(mesh, 1, 2, freePartTurnedWrong, 20);
            string input = m.Path_("hollow_" + freePartTurnedWrong + ".obj");
            StandardMeshWriter.WriteMesh(input, mesh, WriteOptions.Defaults);
            var (exit, r) = Run("repair", input, m.Path_("hollow_out.obj"), "--method", "auto", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(1000 - 27 + 1, D(r["mesh"]["volume"]), 6);
            Assert.Equal(1, I(r["hollow_spaces_kept"]));
            Assert.Equal(freePartTurnedWrong ? 1 : 0, I(r["hollow_spaces_doubtful"]));
            Assert.Equal(0, I(r["hollow_spaces_unclear"]));
            Assert.Equal(freePartTurnedWrong, r["warnings"].AsArray().Any(w => S(w).Contains("only turned wrong")));
        }

        [Fact]
        public void Auto_WarnsOfAWallThatReachesOut()
        {
            var mesh = new DMesh3();
            Box(mesh, 0, 10, false);
            Box(mesh, 4, 8, true, 3);       // (x from 7 to 11)
            string input = m.Path_("hollow_reaching.obj");
            StandardMeshWriter.WriteMesh(input, mesh, WriteOptions.Defaults);
            var (exit, r) = Run("repair", input, m.Path_("hollow_reaching_out.obj"), "--method", "auto", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal((1, 1), (I(r["hollow_spaces_kept"]), I(r["hollow_spaces_doubtful"])));
            Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("reaches out of the solid"));
        }

        // two walls with a hole above each other: closed, the space between them and the inside was open before
        [Theory]
        [InlineData("auto")]
        [InlineData("robust")]
        public void BothMethods_WarnOfASpaceThatGotALid(string method)
        {
            var mesh = new DMesh3();
            foreach (var (a, b) in new[] { (0, 10), (1, 9) }) {
                DMesh3 box = new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(a * Vector3d.One, b * Vector3d.One)), EdgeVertices = 6, NoSharedVertices = false }.Generate().MakeDMesh();
                if (MeshMeasurements.VolumeArea(box, box.TriangleIndices(), box.GetVertex).x < 0 != a > 0)
                    box.ReverseOrientation();
                foreach (int t in box.TriangleIndices().ToArray())
                    if (box.GetTriCentroid(t).z > b - 0.01 && System.Math.Abs(box.GetTriCentroid(t).x - 5) < 1 && System.Math.Abs(box.GetTriCentroid(t).y - 5) < 1)
                        box.RemoveTriangle(t);
                MeshEditor.Append(mesh, box);
            }
            string input = m.Path_("hollow_open_" + method + ".obj");
            StandardMeshWriter.WriteMesh(input, mesh, WriteOptions.Defaults);
            var (exit, r) = Run("repair", input, m.Path_("hollow_open_out_" + method + ".obj"), "--method", method, "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(1, I(r["hollow_spaces_doubtful"]));
            Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("got a lid"));
        }
    }
}
