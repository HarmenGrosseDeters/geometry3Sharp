using System.Linq;
using System;
using System.IO;
using System.Text.Json.Nodes;
using g3;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class ExactSpatialCutCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public ExactSpatialCutCliTests(TestMeshes meshes) { m = meshes; }

        string WriteBox(string name, Vector3d min, Vector3d max)
        {
            string p = m.Path_(name);
            var gen = new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) };
            gen.Generate();
            StandardMeshWriter.WriteMesh(p, gen.MakeDMesh(), WriteOptions.Defaults);
            return p;
        }

        [Fact]
        public void Hull3d_CubeWithInteriorPoint_MatchesExactVolume()
        {
            string input = m.Path_("h3_in.ply");
            string output = m.Path_("h3_out.obj");
            var pts = new DMesh3();
            pts.AppendVertex(new Vector3d(0, 0, 0));
            pts.AppendVertex(new Vector3d(2, 0, 0));
            pts.AppendVertex(new Vector3d(2, 2, 0));
            pts.AppendVertex(new Vector3d(0, 2, 0));
            pts.AppendVertex(new Vector3d(0, 0, 2));
            pts.AppendVertex(new Vector3d(2, 0, 2));
            pts.AppendVertex(new Vector3d(2, 2, 2));
            pts.AppendVertex(new Vector3d(0, 2, 2));
            pts.AppendVertex(new Vector3d(1, 1, 1)); // interior
            StandardMeshWriter.WriteMesh(input, pts, WriteOptions.Defaults);

            var (exit, r) = Run("hull3d", input, output);
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.Equal(8, I(r["hull_vertices"]));
            Assert.Equal(6, I(r["hull_facets"]));
            Assert.Equal("8", S(r["exact_volume_num"]));
            Assert.Equal("1", S(r["exact_volume_den"]));
            Assert.True(B(r["mesh"]["closed"]));
            Assert.True(File.Exists(output));
        }

        [Fact]
        public void PlaneCut_CutsUnitCubeInHalfAndCaps()
        {
            string input = WriteBox("pc_in.obj", new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            string output = m.Path_("pc_out.obj");

            var (exit, r) = Run("plane_cut", input, output, "--origin", "0,0,1", "--normal", "0,0,1");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.True(B(r["holes_filled"]));
            Assert.True(B(r["mesh"]["closed"]));
            Assert.Equal(4.0, D(r["mesh"]["volume"]), 6);
            Assert.True(File.Exists(output));

            Assert.False(B(r["exact_cut"]));

            Assert.Equal(2, Run("plane_cut", input, m.Path_("pc_bad.obj"), "--origin", "0,0,1", "--normal", "0,0,0").exit);
        }

        [Fact]
        public void PlaneCut_CapsOnEachOther_AreAWarning()
        {
            // inside-out shells, one in the other: their caps overlap
            string input = m.Path_("pc_caps.obj");
            DMesh3 body = StandardMeshReader.ReadMesh(WriteBox("pc_caps_outer.obj", new Vector3d(0, 0, 0), new Vector3d(3, 3, 3)));
            MeshEditor.Append(body, StandardMeshReader.ReadMesh(WriteBox("pc_caps_inner.obj", new Vector3d(1, 1, 1), new Vector3d(2, 2, 2))));
            body.ReverseOrientation();
            StandardMeshWriter.WriteMesh(input, body, WriteOptions.Defaults);
            var (exit, r) = Run("plane_cut", input, m.Path_("pc_caps_out.obj"), "--origin", "0,0,1.5", "--normal", "0,0,1");
            Assert.Equal(0, exit);
            Assert.False(B(r["holes_filled"]));
            Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("a cap is degenerate or crosses"));
        }

        [Fact]
        public void PlaneCut_NestedShells_AreCutExactly_AndARefusalIsAWarning()
        {
            // two shells that face the same way: the plain cut caps both, one cap inside the other
            var min = new Vector3d(0, 0, 0);
            string input = m.Path_("pc_nested.obj"), output = m.Path_("pc_nested_out.obj");
            DMesh3 body = StandardMeshReader.ReadMesh(WriteBox("pc_outer.obj", min, new Vector3d(3, 3, 3)));
            MeshEditor.Append(body, StandardMeshReader.ReadMesh(WriteBox("pc_inner.obj", new Vector3d(1, 1, 1), new Vector3d(2, 2, 2))));
            StandardMeshWriter.WriteMesh(input, body, WriteOptions.Defaults);
            var (exit, r) = Run("plane_cut", input, output, "--origin", "0,0,1.5", "--normal", "0,0,1", "--self-intersections");
            Assert.Equal(0, exit);
            Assert.True(B(r["exact_cut"]));
            Assert.True(B(r["holes_filled"]));
            Assert.Equal(13.5, D(r["mesh"]["volume"]), 6);
            Assert.Empty(r["warnings"].AsArray());
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(StandardMeshReader.ReadMesh(output)));

            // at map coordinates the two caps can be a rounding apart: then the half passes NotCleanReason, but not the check of the caps
            var map = new Vector3d(632000.123, 5712000.456, 312.7);
            string Vec(Vector3d v) => string.Join(",", new[] { v.x, v.y, v.z }.Select(c => c.ToString("R", System.Globalization.CultureInfo.InvariantCulture)));
            foreach (int turn in new[] { 8, 10, 17, 18, 28 }) {
                var frame = new Quaterniond(new Vector3d(1, 0.3, 0).Normalized, turn);
                var moved = new DMesh3(body);
                MeshTransforms.Rotate(moved, Vector3d.Zero, frame);
                MeshTransforms.Translate(moved, map);
                string far = m.Path_("pc_far.obj");
                StandardMeshWriter.WriteMesh(far, moved, new WriteOptions() { RealPrecisionDigits = 17 });
                (exit, r) = Run("plane_cut", far, output, "--origin", Vec(frame * new Vector3d(0, 0, 1.4) + map), "--normal=" + Vec(frame * Vector3d.AxisZ));
                Assert.True(B(r["exact_cut"]));
                Assert.True(B(r["holes_filled"]));
            }

            // a slab of slivers without the edge collapse: the checked cut needs no exact boolean
            string box = WriteBox("pc_slab.obj", min, new Vector3d(1, 1, 1));
            (exit, r) = Run("plane_cut", box, output, "--origin", "0,0,0.000000001", "--normal", "0,0,1", "--collapse-degenerate", "false");
            Assert.False(B(r["exact_cut"]));
            Assert.Empty(r["warnings"].AsArray());
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(StandardMeshReader.ReadMesh(output)));

            // vertex colors are lost there: a warning says so
            var colored = new DMesh3(body);
            colored.EnableVertexColors(new Vector3f(1, 0, 0));
            string plyInput = m.Path_("pc_nested.ply");
            StandardMeshWriter.WriteMesh(plyInput, colored, new WriteOptions() { bPerVertexColors = true });
            Assert.True(StandardMeshReader.ReadMesh(plyInput).HasVertexColors);
            (exit, r) = Run("plane_cut", plyInput, output, "--origin", "0,0,1.5", "--normal", "0,0,1");
            Assert.True(B(r["exact_cut"]));
            Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("colors"));

            // inside-out: the exact cut refuses, the plain result is written with a warning
            body.ReverseOrientation();
            StandardMeshWriter.WriteMesh(input, body, WriteOptions.Defaults);
            (exit, r) = Run("plane_cut", input, output, "--origin", "0,0,1.5", "--normal", "0,0,1");
            Assert.Equal(0, exit);
            Assert.False(B(r["exact_cut"]));
            Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("not a clean solid"));
        }

        [Fact]
        public void Partition_TwoOverlappingBoxes_ExportsMaterialMeshes()
        {
            string a = WriteBox("pt_a.obj", new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            string b = WriteBox("pt_b.obj", new Vector3d(1, 0, 0), new Vector3d(3, 2, 2));
            string outDir = m.Path_("pt_out");

            var (exit, r) = Run("partition", $"{a},{b}", "--output-dir", outDir);
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.True(B(r["rounding_clean"]));
            Assert.Equal(2, I(r["material_count"]));
            Assert.True(Directory.Exists(outDir));
            Assert.True(D(r["materials"][0]["volume"]["min"]) <= 8 && 8 <= D(r["materials"][0]["volume"]["max"]));
            Assert.True(D(r["materials"][1]["volume"]["min"]) <= 4 && 4 <= D(r["materials"][1]["volume"]["max"]));
            // the first box keeps the overlap: its wall to the second is x = 2
            JsonArray walls = r["interfaces"].AsArray();
            Assert.Equal(new[] { (1, 0, 20.0), (2, 0, 12.0), (2, 1, 4.0) }, walls.Select(w => (I(w["material_id"]), I(w["other_id"]), Math.Round(D(w["area"]), 12))));
            Assert.True(walls.Sum(w => I(w["triangles"])) > 3 * 2);
            Assert.Null(r["walls_output"]);
        }

        [Fact]
        public void Partition_WallsOutput_HoldsAllMaterialsInOneFile()
        {
            string a = WriteBox("pw_a.obj", new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            string b = WriteBox("pw_b.obj", new Vector3d(1, 0, 0), new Vector3d(3, 2, 2));
            string file = m.Path_("pw_walls.ply");
            foreach (string binary in new[] { "true", "false" }) {
                var (exit, r) = Run("partition", $"{a},{b}", "--walls-output", file, "--binary=" + binary);
                Assert.Equal(0, exit);
                Assert.Equal(file, S(r["walls_output"]));
                Assert.Equal(binary == "false", System.IO.File.ReadAllText(file).StartsWith("ply\nformat ascii"));
                Assert.Equal(IOCode.Ok, MaterialComplexIO.ReadFile(file, ReadOptions.Defaults, out MaterialComplex walls).code);
                Assert.Equal(new[] { 1, 2 }, walls.MaterialIds());
                Assert.All(walls.MaterialIds(), id => Assert.True(walls.ExtractMaterial(id).IsClosed()));
                Assert.Equal(r["interfaces"].AsArray().Select(w => I(w["triangles"])), walls.Interfaces().Select(w => w.TriangleCount));
            }
            Assert.Equal("unknown_format", S(Run("partition", $"{a},{b}", "--walls-output", m.Path_("pw_walls.obj")).result["code"]));
            Assert.Equal("write_error", S(Run("partition", $"{a},{b}", "--walls-output", m.Path_("pw_none/walls.ply")).result["code"]));

            // in the folder of the materials: made by the command, and no material's file is replaced
            string dir = m.Path_("pw_out"), inDir = System.IO.Path.Combine(dir, "walls.ply");
            Assert.Equal(0, Run("partition", $"{a},{b}", "--output-dir", dir, "--output-ext", "ply", "--walls-output", inDir).exit);
            Assert.Equal(new[] { "mat_1.ply", "mat_2.ply", "walls.ply" }, Directory.GetFiles(dir).Select(f => System.IO.Path.GetFileName(f)).OrderBy(f => f, StringComparer.Ordinal));
            Assert.Equal(IOCode.Ok, MaterialComplexIO.ReadFile(inDir, ReadOptions.Defaults, out _).code);
            string taken = m.Path_("pw_out2"), slash = taken + System.IO.Path.DirectorySeparatorChar;
            foreach (string outDir in new[] { taken, slash, System.IO.Path.GetRelativePath(Directory.GetCurrentDirectory(), taken) })
                foreach (string name in new[] { "mat_1.ply", "mat_12.ply", "MAT_1.PLY", System.IO.Path.Combine("..", "pw_out2", "mat_2.ply") }) {
                    Assert.Equal("invalid_arguments", S(Run("partition", $"{a},{b}", "--output-dir", outDir, "--output-ext", "ply", "--walls-output", slash + name).result["code"]));
                    Assert.False(Directory.Exists(taken));
                }
            // names that no material has: another ending of the materials, more before or behind the name, another folder
            string free = m.Path_("pw_out3") + System.IO.Path.DirectorySeparatorChar;
            Assert.Equal(0, Run("partition", $"{a},{b}", "--output-dir", free, "--output-ext", "obj", "--walls-output", free + "mat_1.ply").exit);
            Assert.Equal(new[] { "mat_1.obj", "mat_1.ply", "mat_2.obj" }, Directory.GetFiles(free).Select(f => System.IO.Path.GetFileName(f)).OrderBy(f => f, StringComparer.Ordinal));
            foreach (string name in new[] { "x_mat_1.ply", "mat_1.ply.ply", "mat_.ply", "mat_1_ply.ply" })
                Assert.Equal(0, Run("partition", $"{a},{b}", "--output-dir", free, "--output-ext", "ply", "--walls-output", free + name).exit);
            Assert.Equal(0, Run("partition", $"{a},{b}", "--output-dir", free, "--output-ext", "ply", "--walls-output", m.Path_("mat_1.ply")).exit);
            // a write that fails after the check of the path
            string blocked = m.Path_("pw_blocked.ply");
            Directory.CreateDirectory(blocked);
            Assert.Equal("write_error", S(Run("partition", $"{a},{b}", "--walls-output", blocked).result["code"]));
        }

        [Fact]
        public void ToleranceBoolean_NominalDifference_ReturnsCertifiedIntervals()
        {
            string a = WriteBox("tb_a.obj", new Vector3d(0, 0, 0), new Vector3d(8, 8, 6));
            string b = WriteBox("tb_b.obj", new Vector3d(2, 2, -1), new Vector3d(6, 6, 7));

            var (exit, r) = Run("tolerance_boolean", a, b, "--op", "difference", "--tolerance", "0.1");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            double cMin = D(r["certain_volume"]["min"]);
            double pMax = D(r["possible_volume"]["max"]);
            Assert.True(cMin > 0 && cMin < pMax);
            Assert.Equal(2, Run("tolerance_boolean", a, b, "--tolerance", "-0.1").exit);
        }
    }
}
