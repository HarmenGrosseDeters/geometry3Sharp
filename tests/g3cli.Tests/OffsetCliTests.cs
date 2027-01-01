using System;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using Xunit;
using g3;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    /// <summary> offset (MeshSignedDistanceGrid + MarchingCubes, root modes incl. LinearEdges; docs/design/CLI_MCP_UPDATE.md section 1). The cube is [-1, 1]^3. </summary>
    public class OffsetCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public OffsetCliTests(TestMeshes meshes) { m = meshes; }

        static void AssertError(int exit, JsonObject r, string code)
        {
            Assert.Equal("error", S(r["status"]));
            Assert.Equal(code, S(r["code"]));
            Assert.Equal(ResultCodes.ExitCode(code), exit);
        }

        // the volume of the cube [-1,1]^3 grown by d: 8 + 6 * 4 d + 12 * 2 * pi d^2 / 4 + 4 pi d^3 / 3
        static double RoundedBoxVolume(double d) => 8 + 24 * d + 6 * Math.PI * d * d + 4 * Math.PI * d * d * d / 3;

        [Fact]
        public void Outward_IsTheRoundedBox()
        {
            string output = m.Path_("off_out.obj");
            var (exit, r) = Run("offset", m.Cube, output, "--distance", "0.5", "--cell-size", "0.1", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["offset_status"]));
            Assert.Equal("none", S(r["enclosure_claim"]));
            Assert.Equal("single_lerp", S(r["root_mode"]));
            Assert.Null(r["root_steps"]);
            Assert.True(B(r["mesh"]["closed"]));
            Assert.InRange(D(r["mesh"]["volume"]), 0.99 * RoundedBoxVolume(0.5), 1.01 * RoundedBoxVolume(0.5));
            Assert.Equal(1.5, D(r["mesh"]["bounds"]["max"][0]), 3);
            Assert.Equal(-1.5, D(r["mesh"]["bounds"]["min"][2]), 3);
            Assert.Equal(8.0, D(r["input_mesh"]["volume"]), 9);
            Assert.Equal(35, I(r["cells"][0]));
            Assert.Equal(35L * 35 * 35, r["grid_cells"].GetValue<long>());
            Assert.True(File.Exists(output));
            Assert.Equal(I(r["mesh"]["triangles"]), StandardMeshReader.ReadMesh(output).TriangleCount);
        }

        // #1597: Empty means that nothing is left (proven from the distances at the nodes); a part that may be left between the nodes is NotResolved
        static void AssertEmptyWording(JsonObject r)
        {
            string msg = S(r["message"]);
            Assert.DoesNotContain("surface is empty", msg);
            Assert.Contains("nothing is left", msg);
        }

        [Fact]
        public void Inward_IsTheSmallerCube_AndTooDeepIsEmpty()
        {
            var (exit, r) = Run("offset", m.Cube, m.Path_("off_in.obj"), "--distance=-0.5", "--cell-size", "0.1", "--compact");
            Assert.Equal(0, exit);
            Assert.InRange(D(r["mesh"]["volume"]), 0.9, 1.05);                        // the cube [-0.5, 0.5]^3, its edges cut by the cells
            Assert.Equal(0.5, D(r["mesh"]["bounds"]["max"][1]), 3);
            string never = m.Path_("never.obj");
            var (e2, r2) = Run("offset", m.Cube, never, "--distance=-1.5", "--cell-size", "0.1", "--compact");
            AssertError(e2, r2, "operation_failed");
            Assert.Equal("empty", S(r2["offset_status"]));
            Assert.False(File.Exists(never));
        }

        [Fact]
        public void RelativeCellSize_DefaultsToAHundredthOfTheDiagonal()
        {
            double diagonal = 2 * Math.Sqrt(3);                                            // the box [-1, 1]^3
            var (e1, r1) = Run("offset", m.Cube, m.Path_("off_rel.obj"), "--distance", "0.2", "--compact");
            Assert.Equal(0, e1);
            Assert.Equal(0.01 * diagonal, D(r1["cell_size"]), 12);
            var (e2, r2) = Run("offset", m.Cube, m.Path_("off_rel2.obj"), "--distance", "0.2", "--relative-cell-size", "0.05", "--compact");
            Assert.Equal(0, e2);
            Assert.Equal(0.05 * diagonal, D(r2["cell_size"]), 12);
        }

        [Theory]
        [InlineData("single_lerp", null)]
        [InlineData("lerp_steps", "3")]
        [InlineData("bisection", "8")]
        [InlineData("linear_edges", null)]
        public void RootModes_GiveTheSameBoxWithinACell(string mode, string steps)
        {
            var args = new System.Collections.Generic.List<string> { "offset", m.Cube, m.Path_($"off_{mode}.obj"), "--distance", "0.5", "--cell-size", "0.1", "--root-mode", mode, "--compact" };
            if (steps != null) { args.Add("--root-steps"); args.Add(steps); }
            var (exit, r) = Run(args.ToArray());
            Assert.Equal(0, exit);
            Assert.Equal(mode, S(r["root_mode"]));
            if (steps != null) Assert.Equal(int.Parse(steps), I(r["root_steps"]));
            Assert.True(B(r["mesh"]["closed"]));
            Assert.InRange(D(r["mesh"]["volume"]), 0.99 * RoundedBoxVolume(0.5), 1.01 * RoundedBoxVolume(0.5));
        }

        [Fact]
        public void LinearEdges_FailsOnAViolatedPrecondition_WritesNothing_OtherModesAreFine()
        {
            // distance 0 on a grid whose corners lie on the faces of the cube: samples exactly at the iso value
            string output = m.Path_("off_linear.obj");
            var (exit, r) = Run("offset", m.Cube, output, "--distance", "0", "--cell-size", "0.25", "--root-mode", "linear_edges", "--compact");
            AssertError(exit, r, "operation_failed");
            Assert.Equal("linear_edges_precondition", S(r["offset_status"]));
            Assert.Equal("none", S(r["enclosure_claim"]));
            Assert.False(File.Exists(output));
            var (e2, ok) = Run("offset", m.Cube, m.Path_("off_single.obj"), "--distance", "0", "--cell-size", "0.25", "--compact");
            Assert.Equal(0, e2);
            Assert.True(B(ok["mesh"]["closed"]));
        }

        [Fact]
        public void ParallelOrNot_AndPowerOfTwoScales_GiveTheSameMesh()
        {
            var (_, a) = Run("offset", m.Cube, m.Path_("off_p.obj"), "--distance", "0.5", "--cell-size", "0.125", "--compact");
            var (e, b) = Run("offset", m.Cube, m.Path_("off_s.obj"), "--distance", "0.5", "--cell-size", "0.125", "--no-parallel", "--compact");
            Assert.Equal(0, e);
            Assert.Equal(I(a["mesh"]["triangles"]), I(b["mesh"]["triangles"]));
            Assert.Equal(D(a["mesh"]["volume"]), D(b["mesh"]["volume"]));
            // the cube scaled by 2^k, distance and cell with it: the same triangles, the volume times s^3
            foreach (int k in new[] { -3, 4 }) {
                double s = Math.Pow(2, k);
                DMesh3 cube = StandardMeshReader.ReadMesh(m.Cube);
                MeshTransforms.Scale(cube, s, s, s);
                string scaled = m.Path_($"cube_{k}.obj");
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(scaled, cube, WriteOptions.Defaults).code);
                var (e2, c) = Run("offset", scaled, m.Path_($"off_k{k}.obj"), "--distance", (0.5 * s).ToString("R", System.Globalization.CultureInfo.InvariantCulture),
                    "--cell-size", (0.125 * s).ToString("R", System.Globalization.CultureInfo.InvariantCulture), "--compact");
                Assert.Equal(0, e2);
                Assert.Equal(I(a["mesh"]["triangles"]), I(c["mesh"]["triangles"]));
                Assert.Equal(D(a["mesh"]["volume"]) * s * s * s, D(c["mesh"]["volume"]), 6);
            }
        }

        [Theory]
        [InlineData("--distance", "NaN")]
        [InlineData("--distance", "0.5", "--cell-size", "0")]
        [InlineData("--distance", "0.5", "--cell-size", "-1")]
        [InlineData("--distance", "0.5", "--relative-cell-size", "0")]
        [InlineData("--distance", "0.5", "--relative-cell-size", "1.5")]
        [InlineData("--distance", "0.5", "--cell-size", "0.1", "--relative-cell-size", "0.01")]
        [InlineData("--distance", "0.5", "--root-steps", "3")]                                       // single_lerp
        [InlineData("--distance", "0.5", "--root-mode", "bisection", "--root-steps", "0")]
        [InlineData("--distance", "0.5", "--root-mode", "bisection", "--root-steps", "65")]
        [InlineData("--distance", "0.5", "--max-cells", "0")]
        [InlineData("--distance", "0.5", "--cell-size", "0.01", "--max-cells", "1000")]                // too many cells
        [InlineData("--distance", "1e9", "--cell-size", "0.1")]                                      // more than a million cells of distance
        [InlineData("--distance=-25", "--cell-size", "0.1")]                                         // the signed distance grid is padded by the band on each side
        [InlineData("--distance", "3", "--cell-size", "0.1", "--max-cells", "1000000")]              // 83^3 marching cubes cells, but 149^3 signed distance cells
        public void BadArguments_AreInvalidArguments_AndWriteNothing(params string[] more)
        {
            string output = m.Path_("off_bad.obj");
            if (File.Exists(output)) File.Delete(output);
            var (exit, r) = Run(new[] { "offset", m.Cube, output, "--compact" }.Concat(more).ToArray());
            AssertError(exit, r, "invalid_arguments");
            Assert.False(File.Exists(output));
        }

        [Fact]
        public void AnInsideOutClosedInput_IsRefused()
        {
            DMesh3 cube = StandardMeshReader.ReadMesh(m.Cube);
            cube.ReverseOrientation();
            string flipped = m.Path_("cube_flipped.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(flipped, cube, WriteOptions.Defaults).code);
            string output = m.Path_("off_flipped.obj");
            var (exit, r) = Run("offset", flipped, output, "--distance", "0.2", "--cell-size", "0.1", "--compact");
            AssertError(exit, r, "operation_failed");
            Assert.Equal("inside_out_input", S(r["offset_status"]));
            Assert.Contains("negative volume", S(r["message"]));
            Assert.False(File.Exists(output));
        }

        [Fact]
        public void MissingDistance_OpenMesh_AndFormats()
        {
            var (e1, r1) = Run("offset", m.Cube, m.Path_("x.obj"), "--compact");
            AssertError(e1, r1, "invalid_arguments");
            string output = m.Path_("off_open.obj");
            var (e2, r2) = Run("offset", m.Open, output, "--distance", "0.1", "--cell-size", "0.1", "--compact");
            AssertError(e2, r2, "operation_failed");
            Assert.Contains("closed", S(r2["message"]));
            Assert.False(File.Exists(output));
            var (e3, r3) = Run("offset", m.Cube, m.Path_("x.dwg"), "--distance", "0.1", "--compact");
            AssertError(e3, r3, "unknown_format");
            var (e4, r4) = Run("offset", m.Path_("missing.obj"), m.Path_("x.obj"), "--distance", "0.1", "--compact");
            AssertError(e4, r4, "read_error");
            var (e5, r5) = Run("offset", m.Empty, m.Path_("x.obj"), "--distance", "0.1", "--compact");
            AssertError(e5, r5, "empty_mesh");
        }

        // ---- method mesh_offset (gs.MeshOffset, opt-in; the default stays sdf_mc) ----

        [Fact]
        public void MeshOffset_Outward_IsTheRoundedBox_WithACertifiedBand()
        {
            string output = m.Path_("mo_out.obj");
            var (exit, r) = Run("offset", m.Cube, output, "--distance", "0.5", "--cell-size", "0.1", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["offset_status"]));
            Assert.Equal("mesh_offset", S(r["method"]));
            Assert.Equal("band", S(r["enclosure_claim"]));
            Assert.Equal(0.1, D(r["cell_size"]), 12);
            Assert.True(B(r["band_certified"]));
            Assert.InRange(D(r["band_deviation"]), 0, 0.05 + 1e-12);           // half a cell
            Assert.True(B(r["self_intersection_free"]));
            Assert.Equal(0, I(r["uncertified_triangles"]));
            Assert.Empty(r["warnings"].AsArray());
            Assert.True(B(r["mesh"]["closed"]));
            Assert.InRange(D(r["mesh"]["volume"]), 0.99 * RoundedBoxVolume(0.5), 1.01 * RoundedBoxVolume(0.5));
            Assert.Null(r["root_mode"]);
            Assert.Null(r["cells"]);
            Assert.True(File.Exists(output));
            Assert.Equal(I(r["mesh"]["triangles"]), StandardMeshReader.ReadMesh(output).TriangleCount);
        }

        // the warning about the distance asks for the distance, not for the certificate: a result that crosses itself is not certified either, and can be beyond the tolerance too
        [Theory]
        [InlineData(0, 0.05, false)] [InlineData(0, 0.0500001, true)] [InlineData(3, 0.2, true)] [InlineData(1, 0.05, true)]
        public void MeshOffset_TheDistanceWarning_AsksForTheDistance(int uncertified, double deviation, bool warns)
        {
            Assert.Equal(warns, Commands.BeyondTheBand(uncertified, deviation, 0.05));
        }

        // far from the origin the rounding on the way back takes the bound over half a cell, with no triangle counted
        [Fact]
        public void MeshOffset_FarFromTheOrigin_WarnsOfTheDistance()
        {
            const double Far = 1L << 45;
            var g = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) };
            g.Generate();
            DMesh3 box = g.MakeDMesh();
            MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, 20));
            MeshTransforms.Translate(box, Far, 0, 0);
            string input = m.Path_("mo_far.obj");
            StandardMeshWriter.WriteMesh(input, box, new WriteOptions { RealPrecisionDigits = 17 });
            var (exit, r) = Run("offset", input, m.Path_("mo_far_out.obj"), "--distance", "0.3", "--cell-size", "0.1", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(0, I(r["uncertified_triangles"]));
            Assert.True(D(r["band_deviation"]) > 0.05);
            Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("half a cell of the offset distance"));
        }

        [Fact]
        public void MeshOffset_Inward_IsTheSharpSmallerCube()
        {
            var (exit, r) = Run("offset", m.Cube, m.Path_("mo_in.obj"), "--distance=-0.5", "--cell-size", "0.1", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, exit);
            Assert.True(B(r["band_certified"]));
            Assert.InRange(D(r["mesh"]["volume"]), 0.999, 1.001);                 // the cube [-0.5, 0.5]^3 with its corners (dual contouring)
            Assert.Equal(0.5, D(r["mesh"]["bounds"]["max"][1]), 6);
        }

        [Fact]
        public void MeshOffset_CellMapping_RelativeCellSize_AndTheHalfDistanceLimit()
        {
            double diagonal = 2 * Math.Sqrt(3);
            var (e1, r1) = Run("offset", m.Cube, m.Path_("mo_rel.obj"), "--distance", "0.5", "--relative-cell-size", "0.04", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, e1);
            Assert.Equal(0.04 * diagonal, D(r1["cell_size"]), 12);
            // the cell must be at most |distance| / 2 (a hundredth of the diagonal, 0.0346 here, is too large for 0.05)
            var (e2, r2) = Run("offset", m.Cube, m.Path_("mo_big.obj"), "--distance", "0.05", "--relative-cell-size", "0.01", "--method", "mesh_offset", "--compact");
            AssertError(e2, r2, "invalid_arguments");
            var (e3, r3) = Run("offset", m.Cube, m.Path_("mo_big2.obj"), "--distance", "0.5", "--cell-size", "0.3", "--method", "mesh_offset", "--compact");
            AssertError(e3, r3, "invalid_arguments");
        }

        [Fact]
        public void MeshOffset_DefaultCell_IsAQuarterOfTheDistance()
        {
            // owner decision 2026-11-14: without cell_size / relative_cell_size, mesh_offset uses |distance| / 4 (sdf_mc keeps a hundredth of the diagonal)
            var (e1, r1) = Run("offset", m.Cube, m.Path_("mo_def_out.obj"), "--distance", "0.5", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, e1);
            Assert.Equal(0.125, D(r1["cell_size"]));
            Assert.True(B(r1["band_certified"]));
            var (e2, r2) = Run("offset", m.Cube, m.Path_("mo_def_in.obj"), "--distance=-0.5", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, e2);
            Assert.Equal(0.125, D(r2["cell_size"]));
            var (e3, r3) = Run("offset", m.Cube, m.Path_("sm_def_cell.obj"), "--distance", "0.5", "--compact");
            Assert.Equal(0, e3);
            Assert.Equal(0.01 * 2 * Math.Sqrt(3), D(r3["cell_size"]), 12);
        }

        [Fact]
        public void MeshOffset_MaxCells_BoundsTheGridNodes()
        {
            string never = m.Path_("mo_never.obj");
            var (exit, r) = Run("offset", m.Cube, never, "--distance", "0.5", "--cell-size", "0.1", "--max-cells", "1000", "--method", "mesh_offset", "--compact");
            AssertError(exit, r, "invalid_arguments");
            Assert.Equal("grid_too_large", S(r["offset_status"]));
            Assert.False(File.Exists(never));
            Assert.Contains("stored nodes (MaxStoredNodes", S(r["message"]));
            // an axis of more than 2^21 cells: refused as well, the message names the axis limit
            var (ea, ra) = Run("offset", m.Cube, never, "--distance", "1e-7", "--cell-size", "5e-8", "--method", "mesh_offset", "--compact");
            AssertError(ea, ra, "invalid_arguments");
            Assert.Contains("2^21 cells", S(ra["message"]));
            var (e2, r2) = Run("offset", m.Cube, m.Path_("mo_ok.obj"), "--distance", "0.5", "--cell-size", "0.1", "--max-cells", "200000", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, e2);
        }

        [Fact]
        public void MeshOffset_ParallelOrNot_AndPowerOfTwoScales_GiveTheSameMesh()
        {
            // parallel and serial write the same file; the cube scaled by 2^k (distance and cell with it) gives the vertices times 2^k, bit for bit
            string pPath = m.Path_("mo_p.obj"), sPath = m.Path_("mo_s.obj");
            var (e1, a) = Run("offset", m.Cube, pPath, "--distance", "0.5", "--cell-size", "0.125", "--method", "mesh_offset", "--compact");
            var (e2, b) = Run("offset", m.Cube, sPath, "--distance", "0.5", "--cell-size", "0.125", "--method", "mesh_offset", "--no-parallel", "--compact");
            Assert.Equal(0, e1);
            Assert.Equal(0, e2);
            Assert.Equal(File.ReadAllText(pPath), File.ReadAllText(sPath));
            Assert.Equal(D(a["band_deviation"]), D(b["band_deviation"]));
            DMesh3 baseMesh = StandardMeshReader.ReadMesh(pPath);
            foreach (int k in new[] { -3, 4 }) {
                double s = Math.Pow(2, k);
                DMesh3 cube = StandardMeshReader.ReadMesh(m.Cube);
                MeshTransforms.Scale(cube, s, s, s);
                string scaled = m.Path_($"mo_cube_{k}.obj"), outPath = m.Path_($"mo_k{k}.obj");
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(scaled, cube, WriteOptions.Defaults).code);
                var (e3, c) = Run("offset", scaled, outPath, "--distance", (0.5 * s).ToString("R", System.Globalization.CultureInfo.InvariantCulture),
                    "--cell-size", (0.125 * s).ToString("R", System.Globalization.CultureInfo.InvariantCulture), "--method", "mesh_offset", "--compact");
                Assert.Equal(0, e3);
                Assert.Equal(D(a["band_deviation"]) * s, D(c["band_deviation"]));
                DMesh3 sm = StandardMeshReader.ReadMesh(outPath);
                Assert.Equal(baseMesh.VertexCount, sm.VertexCount);
                Assert.Equal(baseMesh.TriangleCount, sm.TriangleCount);
                foreach (int vid in baseMesh.VertexIndices())
                    Assert.Equal(baseMesh.GetVertex(vid) * s, sm.GetVertex(vid));
            }
        }

        [Fact]
        public void MeshOffset_Binary_And_EmptyInset()
        {
            string bin = m.Path_("mo_bin.stl"), ascii = m.Path_("mo_ascii.stl");
            var (e1, _) = Run("offset", m.Cube, bin, "--distance", "0.5", "--cell-size", "0.25", "--method", "mesh_offset", "--compact");
            var (e2, _) = Run("offset", m.Cube, ascii, "--distance", "0.5", "--cell-size", "0.25", "--method", "mesh_offset", "--binary=false", "--compact");
            Assert.Equal(0, e1);
            Assert.Equal(0, e2);
            Assert.StartsWith("solid", File.ReadAllText(ascii));
            Assert.NotEqual(File.ReadAllBytes(bin).Length, File.ReadAllBytes(ascii).Length);
            // an inset deeper than the half thickness of the cube [-1, 1]^3 leaves nothing
            string never = m.Path_("mo_empty.obj");
            var (e3, r3) = Run("offset", m.Cube, never, "--distance=-1.5", "--cell-size", "0.25", "--method", "mesh_offset", "--compact");
            AssertError(e3, r3, "operation_failed");
            Assert.Equal("empty", S(r3["offset_status"]));
            AssertEmptyWording(r3);
            Assert.False(File.Exists(never));
        }

        [Fact]
        public void MeshOffset_RefusesDistanceZero()
        {
            string never = m.Path_("mo_zero.obj");
            var (exit, r) = Run("offset", m.Cube, never, "--distance", "0", "--cell-size", "0.1", "--method", "mesh_offset", "--compact");
            AssertError(exit, r, "invalid_arguments");
            Assert.Contains("nonzero distance", S(r["message"]));
            Assert.False(File.Exists(never));
        }

        [Fact]
        public void MeshOffset_RefusesRootModeAndRootSteps()
        {
            var (e1, r1) = Run("offset", m.Cube, m.Path_("mo_rm.obj"), "--distance", "0.5", "--cell-size", "0.1", "--method", "mesh_offset", "--root-mode", "bisection", "--compact");
            AssertError(e1, r1, "invalid_arguments");
            var (e2, r2) = Run("offset", m.Cube, m.Path_("mo_rs.obj"), "--distance", "0.5", "--cell-size", "0.1", "--method", "mesh_offset", "--root-steps", "4", "--compact");
            AssertError(e2, r2, "invalid_arguments");
        }

        [Fact]
        public void SdfMc_IsTheDefault_AndClaimsNoEnclosure()
        {
            var (exit, r) = Run("offset", m.Cube, m.Path_("sm_def.obj"), "--distance", "0.5", "--cell-size", "0.1", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal("sdf_mc", S(r["method"]));
            Assert.Equal("none", S(r["enclosure_claim"]));
            Assert.Null(r["band_deviation"]);
            Assert.Null(r["band_certified"]);
            var (e2, r2) = Run("offset", m.Cube, m.Path_("sm_exp.obj"), "--distance", "0.5", "--cell-size", "0.1", "--method", "sdf_mc", "--compact");
            Assert.Equal(0, e2);
            Assert.Equal("none", S(r2["enclosure_claim"]));
            var (e3, r3) = Run("offset", m.Cube, m.Path_("sm_bad.obj"), "--distance", "0.5", "--method", "exact", "--compact");
            AssertError(e3, r3, "invalid_arguments");
        }

        // #1597: an inset that leaves a part thinner than a cell is not "empty": at the default cell it is refined (MaxCellRefinements), with
        // --cell-size given the same; the status of a part that cannot be found within max_cells is not_resolved with a suggested cell size
        [Fact]
        public void MeshOffset_ThinPartLeft_IsFoundOrNotResolved_NotEmpty()
        {
            string thin = m.Path_("box_thin.obj");
            var box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.35, 0.25)) }.Generate().MakeDMesh();
            StandardMeshWriter.WriteMesh(thin, box, WriteOptions.Defaults);
            string output = m.Path_("box_thin_out.obj");
            var (exit, r) = Run("offset", thin, output, "--distance=-0.24", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["offset_status"]));
            Assert.InRange(D(r["mesh"]["volume"]), 0.002288 * 0.9, 0.002288 * 1.1);
            // the narrow band refines within max_cells (6000 stored nodes resolve this part); with too few nodes to refine: not resolved, with a suggested cell
            var (e3, r3) = Run("offset", thin, m.Path_("box_thin_6000.obj"), "--distance=-0.24", "--max-cells", "6000", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, e3);
            Assert.Equal("ok", S(r3["offset_status"]));
            var (e2, r2) = Run("offset", thin, m.Path_("box_thin_nr.obj"), "--distance=-0.24", "--max-cells", "400", "--method", "mesh_offset", "--compact");
            AssertError(e2, r2, "operation_failed");
            Assert.Equal("not_resolved", S(r2["offset_status"]));
            Assert.Contains("try cell_size", S(r2["message"]));
            Assert.Contains("raise max_cells", S(r2["message"]));   // the grid limit stopped the refinement, not the count
        }

        string Star(double inner = 0.2, double height = 0.6)
        {
            string star = m.Path_("off_star.obj");
            var mesh = new DMesh3();
            var lo = new int[10];
            var hi = new int[10];
            for (int i = 0; i < 10; ++i) {
                double radius = (i % 2 == 0) ? 1 : inner, angle = Math.PI * i / 5;
                lo[i] = mesh.AppendVertex(new Vector3d(radius * Math.Cos(angle), radius * Math.Sin(angle), 0));
                hi[i] = mesh.AppendVertex(new Vector3d(radius * Math.Cos(angle), radius * Math.Sin(angle), height));
            }
            int bottom = mesh.AppendVertex(new Vector3d(0, 0, 0)), top = mesh.AppendVertex(new Vector3d(0, 0, height));
            for (int i = 0; i < 10; ++i) {
                int j = (i + 1) % 10;
                mesh.AppendTriangle(lo[i], lo[j], hi[j]);
                mesh.AppendTriangle(lo[i], hi[j], hi[i]);
                mesh.AppendTriangle(bottom, lo[j], lo[i]);
                mesh.AppendTriangle(top, hi[i], hi[j]);
            }
            Assert.True(StandardMeshWriter.WriteMesh(star, mesh, WriteOptions.Defaults).code == IOCode.Ok);
            return star;
        }

        // an inward offset of a star prism with sharp tips is not certified without the repair of missing surface: the warning names the two options, and they bring it within the band; its
        // tips (0.7 distances long) are missing in either: refine_missing_surface, named too and on by default, brings them back, and only then it is certified
        [Fact]
        public void MeshOffset_Uncertified_NamesTheOptions_AndTheyCertify()
        {
            string star = Star();

            var (exit, r) = Run("offset", star, m.Path_("off_star_out.obj"), "--distance=-0.08", "--method", "mesh_offset", "--refine-missing-surface", "false", "--fallback-to-finer-cell", "false", "--compact");
            Assert.Equal(0, exit);
            Assert.False(r["band_certified"].GetValue<bool>());
            string warnings = r["warnings"].ToJsonString();
            Assert.Contains("refine_uncertified and fallback_to_finer_cell", warnings);

            var (e2, on) = Run("offset", star, m.Path_("off_star_on.obj"), "--distance=-0.08", "--method", "mesh_offset", "--refine-uncertified", "--fallback-to-finer-cell", "--refine-missing-surface", "false", "--compact");
            Assert.Equal(0, e2);
            Assert.DoesNotContain("refine_uncertified", on["warnings"].ToJsonString());
            Assert.Equal(0, on["uncertified_triangles"].GetValue<int>());
            Assert.False(on["band_certified"].GetValue<bool>());
            Assert.Contains("refine_missing_surface", warnings);
            Assert.Contains("refine_missing_surface", on["warnings"].ToJsonString());

            var (e3, whole) = Run("offset", star, m.Path_("off_star_whole.obj"), "--distance=-0.08", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, e3);
            Assert.True(whole["band_certified"].GetValue<bool>() && whole["surface_complete"].GetValue<bool>());
        }

        // each option alone reaches the library: the fallback is within the band on half the cell (0.01), refinement keeps the cell 0.02; the
        // warning names only what is off, and says when the finer grid did not fit
        [Theory]
        [InlineData("--refine-uncertified", 0.02, "16000000", true, null)]
        [InlineData("--fallback-to-finer-cell", 0.01, "16000000", true, null)]
        [InlineData("--fallback-to-finer-cell", 0.02, "100000", false, "refine_uncertified brings most such results within it (slower); the finer grid of fallback_to_finer_cell did not fit")]
        public void MeshOffset_EachCertificationOptionAlone(string option, double cell, string maxCells, bool within, string warning)
        {
            string output = m.Path_("off_star_one.obj");
            var (exit, r) = Run("offset", Star(), output, "--distance=-0.08", "--method", "mesh_offset", "--max-cells", maxCells, option, "--refine-missing-surface", "false", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(within, r["uncertified_triangles"].GetValue<int>() == 0);
            Assert.Equal(cell, r["cell_size"].GetValue<double>(), 12);
            if (warning != null)
                Assert.Contains(warning, r["warnings"].ToJsonString());
        }

        // two parts 2 distances and an eighth of a cell apart: the slit between their offsets is thinner than a cell. The default keeps it open; without the option it is filled, and that is said
        [Fact]
        public void MeshOffset_MissingSurface_IsBroughtBackByDefault_AndNamedWithoutTheOption()
        {
            DMesh3 two = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 0), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            MeshEditor.Append(two, new TrivialBox3Generator { Box = new Box3d(new Vector3d(1.305, 0, 0), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh());
            string input = m.Path_("off_slit.obj");
            Assert.True(StandardMeshWriter.WriteMesh(input, two, WriteOptions.Defaults).code == IOCode.Ok);

            var (exit, r) = Run("offset", input, m.Path_("off_slit_out.obj"), "--distance", "0.15", "--method", "mesh_offset", "--refine-missing-surface", "false", "--compact");
            AssertError(exit, r, "operation_failed");       // (the walls of the slit are missing farther than the distance)
            Assert.Equal("large_part_missing", S(r["offset_status"]));
            Assert.Contains("or refine_missing_surface", S(r["message"]));

            var (e2, on) = Run("offset", input, m.Path_("off_slit_on.obj"), "--distance", "0.15", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, e2);
            Assert.True(on["surface_complete"].GetValue<bool>());
            Assert.True(on["band_certified"].GetValue<bool>());
            Assert.Equal(0, on["missing_points"].GetValue<int>());
            Assert.True(on["missing_bound"].GetValue<double>() <= 0.5 * on["cell_size"].GetValue<double>() * (1 + 1e-9));
            Assert.DoesNotContain("missing", on["warnings"].ToJsonString());
        }

        // the same with a slit of 0.01 cells: no option finds it, so the option is not offered
        [Fact]
        public void MeshOffset_MissingThinPart_IsNamed()
        {
            DMesh3 two = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 0), new Vector3d(0.5, 1, 1)) }.Generate().MakeDMesh();
            MeshEditor.Append(two, new TrivialBox3Generator { Box = new Box3d(new Vector3d(1.3004, 0, 0), new Vector3d(0.5, 1, 1)) }.Generate().MakeDMesh());
            string input = m.Path_("off_thin_slit.obj");
            Assert.True(StandardMeshWriter.WriteMesh(input, two, WriteOptions.Defaults).code == IOCode.Ok);
            var (exit, r) = Run("offset", input, m.Path_("off_thin_slit_out.obj"), "--distance", "0.15", "--method", "mesh_offset", "--refine-missing-surface", "--compact");
            Assert.Equal(0, exit);
            Assert.False(r["surface_complete"].GetValue<bool>());
            Assert.True(r["missing_thin_points"].GetValue<int>() > 0);
            Assert.True(r["missing_thin_distance"].GetValue<double>() > 0.5);
            Assert.Contains("only a much smaller cell_size can bring it back", r["warnings"].ToJsonString());
        }

        // after refinement no triangle is left without a proof, so the warnings name neither option, though the tips are missing
        [Fact]
        public void MeshOffset_CertifiedByRefinement_NamesNoOptionForIt()
        {
            var (exit, r) = Run("offset", Star(0.2, 0.08), m.Path_("off_star_sharp.obj"), "--distance=-0.01", "--method", "mesh_offset", "--refine-uncertified", "--fallback-to-finer-cell", "false", "--refine-missing-surface", "false", "--compact");
            Assert.Equal(0, exit);
            Assert.False(r["band_certified"].GetValue<bool>());
            Assert.Equal(0, r["uncertified_triangles"].GetValue<int>());
            string warnings = r["warnings"].ToJsonString();
            Assert.DoesNotContain("fallback_to_finer_cell", warnings);
            Assert.DoesNotContain("refine_uncertified", warnings);
        }

        // (#4492) a whole sheet is missing, farther than the distance: an error, and no file. With the defaults it is there
        [Fact]
        public void MeshOffset_LargePartMissing_IsAnError()
        {
            Func<Vector3d, Vector3d, DMesh3> box = (a, b) => new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(0.5 * (a + b), 0.5 * (b - a)) }.Generate().MakeDMesh();
            var both = new ExactMeshBoolean(box(Vector3d.Zero, Vector3d.One), box(new Vector3d(0.5, 0.1, 0.25), new Vector3d(1.8, 0.9, 0.7625)), ExactMeshBoolean.Operations.Union);
            Assert.True(both.Compute());
            string input = m.Path_("off_plate.obj"), never = m.Path_("off_plate_never.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, both.Result, WriteOptions.Defaults).code);
            var (exit, r) = Run("offset", input, never, "--distance=-0.25", "--method", "mesh_offset", "--refine-missing-surface", "false", "--fallback-to-finer-cell", "false", "--compact");
            AssertError(exit, r, "operation_failed");
            Assert.Equal("large_part_missing", S(r["offset_status"]));
            Assert.True(D(r["missing_distance"]) > 0.25);
            Assert.False(File.Exists(never));
            var (e2, all) = Run("offset", input, m.Path_("off_plate_all.obj"), "--distance=-0.25", "--method", "mesh_offset", "--compact");
            Assert.Equal(0, e2);
            Assert.True(all["surface_complete"].GetValue<bool>());
        }

        // the limit on the repair of missing surface: one cell of work repairs nothing, and the warning names the option; without a limit the tips are back
        [Fact]
        public void MeshOffset_WorkLimitOfTheRepair_IsNamed()
        {
            string star = Star();
            var (exit, r) = Run("offset", star, m.Path_("off_star_cut.obj"), "--distance=-0.08", "--method", "mesh_offset", "--max-missing-refine-cells", "1", "--fallback-to-finer-cell", "false", "--compact");
            Assert.Equal(0, exit);
            Assert.False(r["surface_complete"].GetValue<bool>());
            Assert.Contains("max_missing_refine_cells 0 can bring it back", r["warnings"].ToJsonString());
            var (e2, all) = Run("offset", star, m.Path_("off_star_all.obj"), "--distance=-0.08", "--method", "mesh_offset", "--max-missing-refine-cells", "0", "--compact");
            Assert.Equal(0, e2);
            Assert.True(all["surface_complete"].GetValue<bool>());
        }

        [Theory]
        [InlineData("--refine-uncertified")]
        [InlineData("--fallback-to-finer-cell")]
        [InlineData("--refine-missing-surface")]
        [InlineData("--max-missing-refine-cells=5")]
        public void CertificationOptions_NeedMeshOffset(string option)
        {
            string output = m.Path_("off_never.obj");
            var (exit, r) = Run("offset", m.Cube, output, "--distance", "0.2", option, "--compact");
            AssertError(exit, r, "invalid_arguments");
            Assert.False(File.Exists(output));
        }
    }
}
