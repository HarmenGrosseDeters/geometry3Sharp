using System;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using Xunit;
using g3;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    /// <summary> simplify, tetmesh, mesh2d and cell_volumes say in warnings when the result misses the target they measured (#1836). </summary>
    public class TargetMissedWarningsCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public TargetMissedWarningsCliTests(TestMeshes meshes) { m = meshes; }

        static string[] Warn(JsonObject r) => r["warnings"].AsArray().Select(w => S(w)).ToArray();

        static void AppendBox(DMesh3 mesh, double half, bool inside)
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(half, half, half)) }.Generate().MakeDMesh();
            if (inside) box.ReverseOrientation();
            new MeshEditor(mesh).AppendMesh(box);
        }

        // the walls would cross: the reducer repeats with the self-intersection guard, which cannot reach six triangles
        [Fact]
        public void Simplify_HollowCubeToSixTriangles_ReportsTheRepeatAndTheMissedTarget()
        {
            var hollow = new DMesh3();
            AppendBox(hollow, 1.0, false);
            AppendBox(hollow, 0.95, true);
            string input = m.Path_("hollow.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, hollow, WriteOptions.Defaults).code);
            var (exit, r) = Run("simplify", input, m.Path_("hollow_s.obj"), "--triangles", "6", "--keep_shape=false", "--compact");
            Assert.Equal(0, exit);
            Assert.True(B(r["mesh"]["clean"]));
            Assert.Equal("Repeated", (string)r["self_intersection_check"]);
            Assert.Contains(Warn(r), w => w.Contains("triangle target 6 was not reached"));

            // (the partitioned reduction is not checked)
            (exit, r) = Run("simplify", input, m.Path_("hollow_p.obj"), "--max_error", "10", "--partitioned", "--compact");
            Assert.Equal(0, exit);
            Assert.Contains(Warn(r), w => w.Contains("simplified mesh is not clean"));
        }

        // #4613: a remesh that loses more than 5 % of the volume, or of the area of the open parts, says so; it is information, the exit code stays 0
        [Fact]
        public void Remesh_ThatLosesVolumeOrOpenArea_SaysHowMuchIsLeft()
        {
            // (an open sheet with waves shorter than the long edges, which flatten them)
            var sheet = new DMesh3();
            for (int j = 0; j <= 40; ++j)
                for (int i = 0; i <= 40; ++i)
                    sheet.AppendVertex(new Vector3d(0.05 * i, 0.05 * j, 0.05 * Math.Sin(0.8 * i)));
            for (int j = 0; j < 40; ++j)
                for (int i = 0; i < 40; ++i) {
                    sheet.AppendTriangle(j * 41 + i, j * 41 + i + 1, j * 41 + i + 42);
                    sheet.AppendTriangle(j * 41 + i, j * 41 + i + 42, j * 41 + i + 41);
                }
            string input = m.Path_("waves.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, sheet, WriteOptions.Defaults).code);
            foreach (string length in new[] { "0.1", "0.6" }) {
                foreach (string file in new[] { input, m.Sphere }) {
                    string edge = file == input ? length : (length == "0.1" ? "0.1" : "0.9");
                    var (exit, r) = Run("remesh", file, m.Path_("lost.obj"), "--edge-length", edge, "--crease-angle", "0", "--preserve-boundary", "false", "--compact");
                    Assert.Equal(0, exit);
                    string field = file == input ? "open_area_ratio" : "volume_ratio", other = file == input ? "volume_ratio" : "open_area_ratio";
                    double left = (double)r[field];
                    Assert.Null(r[other]);
                    string words = file == input ? "of the area of the input's open parts" : "of the input's volume";
                    Assert.True(length == "0.1" ? left > 0.97 : left < 0.95, $"{field} {left} at {edge}");
                    Assert.False((bool)r["surface_lost"], $"{edge}");
                    Assert.Equal(length != "0.1", Warn(r).Any(w => w.Contains($"{100 * left:F0} % " + words)));
                }
            }
        }

        // a loss of more than 25 % has the warning about the lost shape, and not a second one for the same loss
        [Fact]
        public void Remesh_ThatLosesTheShape_SaysSoOnce()
        {
            var (exit, r) = Run("remesh", m.Sphere, m.Path_("lost.obj"), "--edge-length", "1.6", "--crease-angle", "0", "--compact");
            Assert.Equal(0, exit);
            Assert.True((bool)r["surface_lost"] && (double)r["volume_ratio"] < 0.75, $"{r["volume_ratio"]}");
            Assert.Single(Warn(r), w => w.Contains("volume"));
            Assert.DoesNotContain(Warn(r), w => w.Contains("a smaller edge length keeps more"));
        }

        [Fact]
        public void Simplify_ReachableTarget_HasNoWarning()
        {
            var (exit, r) = Run("simplify", m.Sphere, m.Path_("sph_s.obj"), "--triangles", "300", "--compact");
            Assert.Equal(0, exit);
            Assert.Empty(Warn(r));
            Assert.InRange((double)r["largest_error_estimate"], 1e-6, 0.1);
        }

        // many small parts: a quarter of the triangles is out of reach, and the parts lose their shape
        [Fact]
        public void Simplify_ManySmallParts_ReportsTheMissedRatioAndTheLostShape()
        {
            var boxes = new DMesh3();
            for (int i = 0; i < 4; ++i) {
                DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(3 * i, 0, 0), Vector3d.One) }.Generate().MakeDMesh();
                new MeshEditor(boxes).AppendMesh(box);
            }
            string input = m.Path_("boxes.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, boxes, WriteOptions.Defaults).code);
            var (exit, r) = Run("simplify", input, m.Path_("boxes_s.obj"), "--ratio", "0.25", "--keep_shape=false", "--compact");
            Assert.Equal(0, exit);
            Assert.Contains(Warn(r), w => w.Contains("triangle target 12 was not reached"));
            Assert.Contains(Warn(r), w => w.Contains("lost their shape"));
            Assert.Equal("NotChecked", (string)r["shape_check"]);

            // the default keeps the four boxes, and says why there are more triangles
            (exit, r) = Run("simplify", input, m.Path_("boxes_s.obj"), "--ratio", "0.25", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(48, (int)r["mesh"]["triangles"]);
            Assert.Equal("KeptByRepeat", (string)r["shape_check"]);
            Assert.Contains(Warn(r), w => w.Contains("The count is too small for the shape"));
            Assert.DoesNotContain(Warn(r), w => w.Contains("lost their shape"));
        }

        [Fact]
        public void TetMesh_TargetsNotMet_AreWarnedAbout_AndMetOnesAreNot()
        {
            var (exit, r) = Run("tetmesh", m.Sphere, m.Path_("sph_t.mesh"), "--min-dihedral", "20", "--relative-alpha", "10", "--compact");
            Assert.Equal(0, exit);
            Assert.False(B(r["targets"]["met"]));
            Assert.Contains(Warn(r), w => w.StartsWith("the quality targets are not met"));

            var (e2, ok) = Run("tetmesh", m.Cube, m.Path_("cube_t.mesh"), "--min-dihedral", "1", "--max-radius-edge", "100", "--relative-alpha", "10", "--compact");
            Assert.Equal(0, e2);
            Assert.True(B(ok["targets"]["met"]));
            Assert.DoesNotContain(Warn(ok), w => w.StartsWith("the quality targets"));
        }

        [Fact]
        public void Mesh2d_InputAngleBelowMinAngle_WarnsAboutBadTriangles()
        {
            string wedge = m.Path_("wedge.json");
            File.WriteAllText(wedge, "{\"points\":[[0,0],[10,0],[9.8481,1.7365]],\"rings\":[[0,1,2]]}");
            var (exit, r) = Run("mesh2d", wedge, m.Path_("wedge.off"), "--min-angle", "30", "--compact");
            Assert.Equal(0, exit);
            Assert.True(I(r["bad_triangles"]) > 0);
            Assert.Contains(Warn(r), w => w.Contains("miss the quality bounds"));
        }

        static DMesh3 Plane(double x0, double z)
        {
            var mesh = new DMesh3();
            for (int j = 0; j < 3; ++j) for (int i = 0; i < 3; ++i) mesh.AppendVertex(new Vector3d(x0 + 5 * i, 5 * j, z));
            for (int j = 0; j < 2; ++j)
                for (int i = 0; i < 2; ++i) {
                    int v = j * 3 + i;
                    mesh.AppendTriangle(v, v + 1, v + 4); mesh.AppendTriangle(v, v + 4, v + 3);
                }
            return mesh;
        }

        [Fact]
        public void CellVolumes_SurfacesWithoutOverlap_WarnsAndOverlappingOnesDoNot()
        {
            string a = m.Path_("cvw_a.obj"), b = m.Path_("cvw_b.obj"), c = m.Path_("cvw_c.obj");
            StandardMeshWriter.WriteMesh(a, Plane(0, 0), WriteOptions.Defaults);
            StandardMeshWriter.WriteMesh(b, Plane(20, 1), WriteOptions.Defaults);
            StandardMeshWriter.WriteMesh(c, Plane(0, 1), WriteOptions.Defaults);
            var (exit, r) = Run("cell_volumes", a, b, "--cell-size", "5", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(0, I(r["cells_with_overlap"]));
            Assert.Contains(Warn(r), w => w.Contains("no overlap in XY"));
            var (e2, ok) = Run("cell_volumes", a, c, "--cell-size", "5", "--compact");
            Assert.Equal(0, e2);
            Assert.Empty(Warn(ok));
        }
    }
}
