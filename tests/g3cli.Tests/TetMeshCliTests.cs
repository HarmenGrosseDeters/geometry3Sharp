using System;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using Xunit;
using g3;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    /// <summary>
    /// tetmesh (MeshTetrahedralization, TetMeshWriter, TetMeshMarkers; docs/algorithms/TET_MESHING.md stage P2): formats, markers, regions, the
    /// target flags (P5(a)), deviation, errors. The file contents are checked in detail by TetMeshExportTests in the library tests; here the
    /// files are only checked for their counts against the report.
    /// </summary>
    public class TetMeshCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public TetMeshCliTests(TestMeshes meshes) { m = meshes; }

        // a coarse wrap keeps the runs short; the defaults are tested in the library
        static readonly string[] Fast = { "--relative-alpha", "10", "--compact" };

        static void AssertError(int exit, JsonObject r, string code)
        {
            Assert.Equal("error", S(r["status"]));
            Assert.Equal(code, S(r["code"]));
            Assert.Equal(ResultCodes.ExitCode(code), exit);
        }

        static int CountLines(string path, string startsWith) => File.ReadAllLines(path).Count(l => l.StartsWith(startsWith));

        [Fact]
        public void Medit_ReportsStatusCountsQualityTargetsAndDeviation()
        {
            string output = m.Path_("tet.mesh");
            var (exit, r) = Run(new[] { "tetmesh", m.Cube, output, "--deviation" }.Concat(Fast).ToArray());
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["status"]));
            Assert.Equal("success", S(r["tet_status"]));
            Assert.NotNull(r["fidelity"]["volume_drift"]);
            Assert.Equal("success", S(r["wrap_status"]));
            Assert.Equal("medit", S(r["format"]));
            Assert.True(B(r["valid"]));
            Assert.Null(r["not_valid_reason"]);
            Assert.True(D(r["used_alpha"]) > 0 && D(r["used_offset"]) > 0);
            JsonNode c = r["counts"];
            Assert.True(I(c["tets"]) > 100);
            Assert.Equal(1, I(c["regions"]));
            // the file has the reported counts: the line after "Tetrahedra" / "Triangles" / "Vertices"
            string[] lines = File.ReadAllLines(output);
            Assert.Equal(I(c["tets"]), int.Parse(lines[Array.IndexOf(lines, "Tetrahedra") + 1]));
            Assert.Equal(I(c["boundary_triangles"]), int.Parse(lines[Array.IndexOf(lines, "Triangles") + 1]));
            Assert.Equal(I(c["vertices"]), int.Parse(lines[Array.IndexOf(lines, "Vertices") + 1]));
            Assert.Equal(I(c["boundary_triangles"]), I(r["boundary_mesh"]["triangles"]));
            Assert.True(B(r["boundary_mesh"]["closed"]));
            Assert.True(B(r["boundary_mesh"]["clean"]));
            // quality and targets (P5(a)): checked on the output
            JsonNode t = r["targets"];
            Assert.Equal(10, D(t["min_dihedral_degrees"]));
            Assert.Equal(2, D(t["max_radius_edge"]));
            Assert.Equal(D(r["quality"]["min_dihedral_degrees"]["worst"]), D(t["worst_min_dihedral_degrees"]));
            Assert.Equal(D(r["quality"]["radius_edge"]["worst"]), D(t["worst_radius_edge"]));
            Assert.Equal(I(r["quality"]["tets_below_10_degrees"]), I(t["tets_below_min_dihedral"]));
            Assert.Equal(I(r["quality"]["tets_radius_edge_above_2"]), I(t["tets_above_max_radius_edge"]));
            Assert.Equal(I(t["tets_below_min_dihedral"]) == 0, B(t["min_dihedral_met"]));
            Assert.Equal(I(t["tets_above_max_radius_edge"]) == 0, B(t["radius_edge_met"]));
            Assert.Equal(B(t["min_dihedral_met"]) && B(t["radius_edge_met"]), B(t["met"]));
            // markers and deviation: the cube has 12 triangles, the boundary is the offset wrap around it
            Assert.Equal("triangle_id", S(r["markers"]["kind"]));
            Assert.InRange(I(r["markers"]["distinct"]), 1, 12);
            Assert.Equal(1, I(r["markers"]["ref_offset"]));
            double maxDist = D(r["deviation"]["boundary_to_input_max"]);
            Assert.InRange(maxDist, D(r["used_offset"]) * 0.99, D(r["used_alpha"]) * 1.5);
            Assert.True(D(r["deviation"]["boundary_to_input_mean"]) <= maxDist);
            Assert.True(B(r["deviation"]["hausdorff"]["converged"]));
            Assert.True(D(r["deviation"]["hausdorff"]["distance"]) >= D(r["used_offset"]) * 0.99);
            // (a target that is not met is the only warning, #1836)
            Assert.Equal((B(t["met"]) ? 0 : 1) + (Math.Abs(D(r["fidelity"]["volume_drift"])) > 0.05 ? 1 : 0), r["warnings"].AsArray().Count);
            // the steps of the run are reported
            Assert.True(I(r["steps"]["tet_splits"]) > 0);
        }

        [Theory]
        [InlineData("tet.msh", "auto", "msh41", "$MeshFormat\n4.1 0 8\n")]
        [InlineData("tet22.msh", "msh22", "msh22", "$MeshFormat\n2.2 0 8\n")]
        [InlineData("tet41.out", "msh41", "msh41", "$MeshFormat\n4.1 0 8\n")]
        [InlineData("tet.vtk", "auto", "vtk", "# vtk DataFile Version 3.0\n")]
        [InlineData("tet_v.out", "vtk", "vtk", "# vtk DataFile Version 3.0\n")]
        [InlineData("tet_m.out", "medit", "medit", "MeshVersionFormatted 2\n")]
        public void Format_FollowsTheExtensionOrTheOption(string file, string format, string reported, string header)
        {
            string output = m.Path_(file);
            var (exit, r) = Run(new[] { "tetmesh", m.Cube, output, "--format", format }.Concat(Fast).ToArray());
            Assert.Equal(0, exit);
            Assert.Equal(reported, S(r["format"]));
            string text = File.ReadAllText(output);
            Assert.StartsWith(header, text);
            Assert.DoesNotContain("\r", text);
            if (reported == "vtk")
                Assert.Equal(I(r["counts"]["tets"]) + I(r["counts"]["boundary_triangles"]), int.Parse(text.Split('\n').First(l => l.StartsWith("CELL_TYPES")).Split(' ')[1]));
            else if (reported.StartsWith("msh"))
                Assert.Equal(I(r["counts"]["tets"]) + I(r["counts"]["boundary_triangles"]), int.Parse(reported == "msh22"
                    ? text.Split('\n')[text.Split('\n').ToList().IndexOf("$Elements") + 1]
                    : text.Split('\n')[text.Split('\n').ToList().IndexOf("$Elements") + 1].Split(' ')[1]));
        }

        // #2081: an input with an enclosed cavity (the hollow cube) is refused, an error that names the status and the components
        [Fact]
        public void EnclosedCavity_IsAnOperationFailedError()
        {
            string input = m.Path_("hollow_cube.obj");
            var outer = new g3.TrivialBox3Generator { Box = new g3.Box3d(new g3.Vector3d(1, 1, 1), new g3.Vector3d(1, 1, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            var inner = new g3.TrivialBox3Generator { Box = new g3.Box3d(new g3.Vector3d(1, 1, 1), new g3.Vector3d(0.5, 0.5, 0.5)), NoSharedVertices = false }.Generate().MakeDMesh();
            inner.ReverseOrientation(false);
            new g3.MeshEditor(outer).AppendMesh(inner);
            Assert.Equal(g3.IOCode.Ok, g3.StandardMeshWriter.WriteMesh(input, outer, g3.WriteOptions.Defaults).code);
            var (exit, r) = Run(new[] { "tetmesh", input, m.Path_("hollow.mesh") }.Concat(Fast).ToArray());
            AssertError(exit, r, ResultCodes.OperationFailed);
            Assert.Equal("cavity_input", S(r["tet_status"]));
            Assert.Null(r["wrap_status"]);      // (the wrap did not run)
            Assert.Contains("tet mesh failed: cavity_input", S(r["message"]));
            Assert.Contains("is a cavity of", S(r["message"]));
            Assert.Contains("--fill-enclosed-cavities", S(r["message"]));
            Assert.False(File.Exists(m.Path_("hollow.mesh")));
            // the opt-out: meshed as before, the cavity filled
            var (exit2, r2) = Run(new[] { "tetmesh", input, m.Path_("hollow_filled.mesh"), "--fill-enclosed-cavities" }.Concat(Fast).ToArray());
            Assert.Equal(0, exit2);
            Assert.Equal("success", S(r2["tet_status"]));
            Assert.True(File.Exists(m.Path_("hollow_filled.mesh")));
        }

        [Fact]
        public void Markers_AreGroupIds_IfTheInputHasGroups()
        {
            // the cube as an OBJ with two groups: the bottom (two triangles) and the rest
            string input = m.Path_("two_groups.obj");
            File.WriteAllText(input, string.Join("\n", File.ReadAllLines(m.Cube).Where(l => l.StartsWith("v ")).Concat(new[] {
                "g bottom", "f 1 3 2", "f 1 4 3", "g rest", "f 5 6 7", "f 5 7 8", "f 1 2 6", "f 1 6 5", "f 2 3 7", "f 2 7 6", "f 3 4 8", "f 3 8 7", "f 4 1 5", "f 4 5 8" })) + "\n");
            var (exit, r) = Run(new[] { "tetmesh", input, m.Path_("grouped.mesh") }.Concat(Fast).ToArray());
            Assert.Equal(0, exit);
            Assert.Equal("group_id", S(r["markers"]["kind"]));
            Assert.Equal(2, I(r["markers"]["distinct"]));
        }

        [Fact]
        public void MarkersOff_WritesZeroRefs_AndNoRegions()
        {
            string output = m.Path_("nomarkers.mesh");
            var (exit, r) = Run(new[] { "tetmesh", m.Cube, output, "--no-markers" }.Concat(Fast).ToArray());
            Assert.Equal(0, exit);
            Assert.Null(r["markers"]);
            Assert.Null(r["counts"]["regions"]);
            Assert.Null(r["deviation"]["boundary_to_input_max"]);
            string[] lines = File.ReadAllLines(output);
            Assert.All(lines.Skip(Array.IndexOf(lines, "Tetrahedra") + 2).TakeWhile(l => l != "End"), l => Assert.EndsWith(" 0", l));
            Assert.All(lines.Skip(Array.IndexOf(lines, "Triangles") + 2).TakeWhile(l => l != "Tetrahedra"), l => Assert.EndsWith(" 0", l));
        }

        [Fact]
        public void FinalMinDihedral_ImprovesTheFinishedTets()
        {
            var (exit, r) = Run(new[] { "tetmesh", m.Cube, m.Path_("t_final.mesh"), "--final-min-dihedral", "15" }.Concat(Fast).ToArray());
            Assert.Equal(0, exit); Assert.Equal("success", S(r["tet_status"])); Assert.Equal(1, I(r["steps"]["final_angle"]));
            Assert.True(D(r["targets"]["worst_min_dihedral_degrees"]) >= 15); Assert.Equal(10, D(r["targets"]["min_dihedral_degrees"]));
            foreach (string wrong in new[] { "-1", "71" }) {
                (exit, r) = Run("tetmesh", m.Cube, m.Path_("t_final2.mesh"), "--final-min-dihedral", wrong); AssertError(exit, r, ResultCodes.InvalidArguments);
            }
        }

        [Fact]
        public void Targets_FollowTheOptions()
        {
            var (e1, off) = Run(new[] { "tetmesh", m.Cube, m.Path_("t_off.mesh"), "--min-dihedral", "0", "--max-radius-edge", "1000" }.Concat(Fast).ToArray());
            Assert.Equal(0, e1);
            Assert.True(B(off["targets"]["min_dihedral_met"]));                         // a target that is off is met
            Assert.True(B(off["targets"]["radius_edge_met"]));
            Assert.Equal(0, D(off["targets"]["min_dihedral_degrees"]));
            Assert.Equal(1000, D(off["targets"]["max_radius_edge"]));
            Assert.True(B(off["targets"]["met"]));
            // a demanding radius-edge target stays false where tets at the fixed surface cannot be refined: the flag is measured, not assumed
            var (e2, tight) = Run(new[] { "tetmesh", m.Cube, m.Path_("t_tight.mesh"), "--max-radius-edge", "1.5" }.Concat(Fast).ToArray());
            Assert.Equal(0, e2);
            Assert.False(B(tight["targets"]["radius_edge_met"]));
            Assert.False(B(tight["targets"]["met"]));
            Assert.True(I(tight["targets"]["tets_above_max_radius_edge"]) > 0);
        }

        [Fact]
        public void PointLimit_IsAValidMeshWithAWarning()
        {
            string output = m.Path_("limit.mesh");
            var (exit, r) = Run(new[] { "tetmesh", m.Cube, output, "--max-steiner-points", "5" }.Concat(Fast).ToArray());
            Assert.Equal(0, exit);
            Assert.Equal("point_limit_reached", S(r["tet_status"]));
            Assert.True(B(r["valid"]));
            Assert.True(File.Exists(output));
            Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("max_steiner_points"));
        }

        // which of the two ways gave the tets, and why
        [Fact]
        public void Method_SaysHowTheTetsWereMade()
        {
            var (exit, r) = Run("tetmesh", m.Cube, m.Path_("m_auto.mesh"), "--compact");
            Assert.Equal((0, "without_wrap"), (exit, S(r["method"]))); Assert.Null(r["wrap_status"]); Assert.Equal(0, D(r["used_alpha"])); Assert.Null(r["without_wrap_refusal"]); Assert.True(B(r["small_parts_kept"])); Assert.True(B(r["valid"])); Assert.Equal(1, I(r["steps"]["envelope"]));
            Assert.InRange(Math.Abs(D(r["fidelity"]["volume_drift"])), 0, 0.01);
            foreach (string[] asked in new[] { new[] { "--method", "wrap", "--max-volume-error", "0" }, new[] { "--relative-alpha", "10", "--relative-offset", "200" } }) {
                (exit, r) = Run(new[] { "tetmesh", m.Cube, m.Path_("m_wrap.mesh"), "--compact" }.Concat(asked).ToArray());
                Assert.Equal((0, "wrap", "success"), (exit, S(r["method"]), S(r["wrap_status"]))); Assert.True(D(r["used_alpha"]) > 0); Assert.Null(r["without_wrap_refusal"]); Assert.Null(r["small_parts_kept"]);
            }
        }

        // an open input is refused without a wrap, a tiny box beside a large one gets lost: the result says both
        [Fact]
        public void Method_ItsRefusal_AndLostSmallParts_AreSaid()
        {
            DMesh3 box(double x, double size) { var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, 0, 0), 0.5 * size * Vector3d.One) }; g.Generate(); return g.MakeDMesh(); }
            (int, JsonObject) run(string name, params DMesh3[] parts)
            {
                string file = m.Path_(name + ".obj"); Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(file, parts.Select(p => new WriteMesh(p)).ToList(), WriteOptions.Defaults).code);
                return Run("tetmesh", file, m.Path_(name + ".mesh"), "--compact");
            }
            var loose = new DMesh3(); loose.AppendTriangle(loose.AppendVertex(new Vector3d(-1, -1, 0)), loose.AppendVertex(new Vector3d(1, -1, 0)), loose.AppendVertex(new Vector3d(0, 1, 0)));
            var (exit, r) = run("m_open", box(0, 10), loose);
            Assert.Equal((0, "wrap"), (exit, S(r["method"]))); Assert.Contains("open", S(r["without_wrap_refusal"])); Assert.Null(r["small_parts_kept"]);
            (exit, r) = run("m_tiny", box(0, 10), box(5.1, 1e-4));
            Assert.Equal((0, "without_wrap"), (exit, S(r["method"]))); Assert.False(B(r["small_parts_kept"])); Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("1 % of the"));
            (exit, r) = run("m_large", box(0, 10));
            Assert.True(B(r["small_parts_kept"])); Assert.DoesNotContain(r["warnings"].AsArray(), w => S(w).Contains("1 % of the"));
        }

        /// <summary> an input the wrap refuses (coordinates outside the supported range, not invalid parameters) fails with operation_failed
        /// and both statuses, and writes nothing </summary>
        [Fact]
        public void InvalidInput_FailsWithOperationFailed_AndWritesNothing()
        {
            string huge = m.Path_("tet_huge.obj");
            File.WriteAllText(huge, "v 0 0 0\nv 1e300 0 0\nv 0 1e300 0\nf 1 2 3\n");
            string output = m.Path_("tet_huge.mesh");
            var (exit, r) = Run("tetmesh", huge, output, "--compact");
            AssertError(exit, r, "operation_failed");
            Assert.Equal("wrap_failed", S(r["tet_status"]));
            Assert.Equal("invalid_input", S(r["wrap_status"]));
            Assert.Contains("tet mesh failed: wrap_failed (invalid_input)", S(r["message"]));
            Assert.False(File.Exists(output));
        }

        [Fact]
        public void WrapFailure_FailsWithStatus_AndWritesNothing()
        {
            string point = m.Path_("tet_point.obj");
            File.WriteAllText(point, "v 1 1 1\nv 1 1 1\nv 1 1 1\nf 1 2 3\n");
            string output = m.Path_("tet_point.mesh");
            var (exit, r) = Run("tetmesh", point, output, "--compact");
            Assert.NotEqual(0, exit);
            Assert.Equal("error", S(r["status"]));
            Assert.False(File.Exists(output));
            Assert.NotNull(r["tet_status"]);
            Assert.NotNull(r["wrap_status"]);
        }

        [Fact]
        public void Errors_HaveTheirResultCodes()
        {
            var (e, r) = Run("tetmesh", m.Cube, m.Path_("x.stl"), "--compact"); AssertError(e, r, "unknown_format");
            (e, r) = Run("tetmesh", m.Cube, m.Path_("x.mesh"), "--format", "gmsh", "--compact"); AssertError(e, r, "invalid_arguments");
            (e, r) = Run("tetmesh", m.Path_("missing.obj"), m.Path_("x.mesh"), "--compact"); AssertError(e, r, "read_error");
            (e, r) = Run("tetmesh", m.Garbage, m.Path_("x.mesh"), "--compact"); Assert.NotEqual(0, e); Assert.Equal("error", S(r["status"]));
            (e, r) = Run("tetmesh", m.Empty, m.Path_("x.mesh"), "--compact"); AssertError(e, r, "empty_mesh");
            (e, r) = Run("tetmesh", m.Cube, Path.Combine(m.Dir, "no_such_dir", "x.mesh"), "--compact"); AssertError(e, r, "write_error");
            (e, r) = Run("tetmesh", m.Cube, "--compact"); AssertError(e, r, "invalid_arguments");
            // an output path that is an existing directory: the writer's exception becomes write_error, nothing else is written
            string asDir = m.Path_("is_a_dir.mesh");
            Directory.CreateDirectory(asDir);
            (e, r) = Run("tetmesh", m.Cube, asDir, "--compact", "--relative-alpha", "10"); AssertError(e, r, "write_error");
            Assert.Contains("cannot write", S(r["message"]));
            Assert.True(Directory.Exists(asDir) && Directory.GetFileSystemEntries(asDir).Length == 0);
            foreach (string[] bad in new[] {
                new[] { "--relative-alpha", "0" }, new[] { "--relative-alpha", "1001" }, new[] { "--relative-offset", "100001" },
                new[] { "--min-dihedral", "-1" }, new[] { "--min-dihedral", "71" }, new[] { "--max-radius-edge", "1.4" }, new[] { "--max-radius-edge", "1001" },
                new[] { "--max-circumradius", "-1" }, new[] { "--max-circumradius", "0.001" }, new[] { "--target-edge-length", "-1" }, new[] { "--target-edge-length", "1e-9" }, new[] { "--grading-factor", "-1" }, new[] { "--grading-factor", "101" }, new[] { "--curvature-sizing-factor", "-1" }, new[] { "--curvature-sizing-factor", "101" }, new[] { "--target-tet-count", "-1" }, new[] { "--target-tet-count", "10000001" }, new[] { "--max-steiner-points", "0" }, new[] { "--max-steiner-points", "2000001" } }) {
                (e, r) = Run(new[] { "tetmesh", m.Cube, m.Path_("lim.mesh"), "--compact" }.Concat(bad).ToArray());
                AssertError(e, r, "invalid_arguments");
                Assert.False(File.Exists(m.Path_("lim.mesh")), string.Join(" ", bad));
            }
        }

        [Fact]
        public void MaxCircumradius_IsAcceptedAndRefines()
        {
            var (e1, plain) = Run(new[] { "tetmesh", m.Cube, m.Path_("c0.mesh") }.Concat(Fast).ToArray());
            var (e2, sized) = Run(new[] { "tetmesh", m.Cube, m.Path_("c1.mesh"), "--max-circumradius", "0.5" }.Concat(Fast).ToArray());
            Assert.Equal(0, e1); Assert.Equal(0, e2);
            Assert.True(I(sized["counts"]["tets"]) > I(plain["counts"]["tets"]));
            Assert.True(B(sized["valid"]));
        }

        [Fact]
        public void TargetEdgeLengthAndGrading_AreAcceptedAndRefine()
        {
            var (e0, plain) = Run(new[] { "tetmesh", m.Cube, m.Path_("s0.mesh") }.Concat(Fast).ToArray());
            double alpha = D(plain["used_alpha"]);
            string h = (0.5 * alpha).ToString("R", System.Globalization.CultureInfo.InvariantCulture);
            var (e1, sized) = Run(new[] { "tetmesh", m.Cube, m.Path_("s1.mesh"), "--target-edge-length", h }.Concat(Fast).ToArray());
            var (e2, graded) = Run(new[] { "tetmesh", m.Cube, m.Path_("s2.mesh"), "--grading-factor", "0.25" }.Concat(Fast).ToArray());
            Assert.Equal(0, e0); Assert.Equal(0, e1); Assert.Equal(0, e2);
            Assert.True(I(sized["counts"]["tets"]) > 2 * I(plain["counts"]["tets"]));
            Assert.True(I(graded["counts"]["tets"]) > I(plain["counts"]["tets"]));
            Assert.True(B(sized["valid"]) && B(graded["valid"]));
        }

        [Fact]
        public void CurvatureAndBoundaryFollowsSize_AreAcceptedAndPreserveOffDefault()
        {
            string plainPath = m.Path_("p3_plain.mesh"), offPath = m.Path_("p3_off.mesh");
            var (e0, plain) = Run(new[] { "tetmesh", m.Sphere, plainPath, "--no-markers" }.Concat(Fast).ToArray());
            var (eOff, off) = Run(new[] { "tetmesh", m.Sphere, offPath, "--no-markers", "--curvature-sizing-factor", "0", "--target-tet-count", "0", "--boundary-follows-size=false" }.Concat(Fast).ToArray());
            Assert.Equal(0, e0); Assert.Equal(0, eOff);
            Assert.Equal(File.ReadAllBytes(plainPath), File.ReadAllBytes(offPath));

            var (eCurv, curv) = Run(new[] { "tetmesh", m.Sphere, m.Path_("p3_curv.mesh"), "--no-markers", "--curvature-sizing-factor", "0.25" }.Concat(Fast).ToArray());
            var (eBnd, bnd) = Run(new[] { "tetmesh", m.Sphere, m.Path_("p3_bnd.mesh"), "--no-markers", "--curvature-sizing-factor", "0.25", "--boundary-follows-size" }.Concat(Fast).ToArray());
            Assert.Equal(0, eCurv); Assert.Equal(0, eBnd);
            Assert.True(B(curv["valid"]) && B(bnd["valid"]));
            Assert.True(I(curv["counts"]["tets"]) > I(plain["counts"]["tets"]));
            Assert.True(I(bnd["steps"]["boundary_size_fine_samples"]) > 0);
        }

        [Fact]
        public void TargetTetCount_IsAcceptedAndLandsNearTarget()
        {
            var (eTgt, tgt) = Run("tetmesh", m.Cube, m.Path_("p3_tgt.mesh"), "--no-markers", "--target-tet-count", "1500", "--compact");
            Assert.Equal(0, eTgt);
            Assert.True(B(tgt["valid"]));
            Assert.InRange(I(tgt["counts"]["tets"]), 750, 3000);
        }

        [Fact]
        public void Help_ListsTheCommandAndItsArguments()
        {
            var (exit, r) = Run("help", "tetmesh");
            Assert.Equal(0, exit);
            Assert.Equal("tetmesh", S(r["name"]));
            JsonNode a = r["arguments"];
            Assert.True(B(a["input"]["required"]) && B(a["output"]["required"]));
            Assert.Equal(new[] { "auto", "medit", "msh41", "msh22", "vtk" }, a["format"]["enum"].AsArray().Select(x => S(x)).ToArray());
            foreach (string name in new[] { "relative_alpha", "relative_offset", "min_dihedral", "final_min_dihedral", "max_radius_edge", "max_circumradius", "target_edge_length", "grading_factor", "curvature_sizing_factor", "target_tet_count", "boundary_follows_size", "max_steiner_points", "improve", "markers", "deviation", "self_intersections" })
                Assert.NotNull(a[name]);
            Assert.Equal("boolean", S(a["markers"]["type"]));
            Assert.Equal("boolean", S(a["boundary_follows_size"]["type"]));
            Assert.Contains("Medit", S(r["description"]));
            Assert.Contains("no reader", S(r["description"]));
            Assert.Contains("tetmesh", Run("help").result["commands"].AsArray().Select(c => S(c["name"])));
        }

        // a plate with a narrow slot through it, and a bar that crosses the plate: the wrap fills the slot (#2964)
        [Fact]
        public void ShapeOfAnInputWhoseFacesCross_IsReported()
        {
            DMesh3 box(double x0, double y0, double z0, double x1, double y1, double z1) { var g = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)) }; g.Generate(); return g.MakeDMesh(); }
            var plate = new ExactMeshBoolean(box(0, 0, 0, 40, 40, 10), box(10, 10, -1, 11, 11, 11), ExactMeshBoolean.Operations.Difference); Assert.True(plate.Compute());
            DMesh3 both = plate.Result; MeshEditor.Append(both, box(25, 25, -5, 32, 32, 15)); string file = m.Path_("crossing.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(file, new System.Collections.Generic.List<WriteMesh> { new WriteMesh(both) }, WriteOptions.Defaults).code);
            // by default the best try is written, with a status and a warning; without limits it is a success, and the warning stays
            foreach (string[] more in new[] { new string[0], new[] { "--max-volume-error", "0" } }) {
                var (exit, r) = Run(new[] { "tetmesh", file, m.Path_("crossing.msh"), "--compact", "--no-improve", "--relative-alpha", "15", "--relative-offset", "300" }.Concat(more).ToArray());
                Assert.Equal(0, exit); Assert.Equal(more.Length == 0 ? "input_not_followed" : "success", S(r["tet_status"])); Assert.Equal("not_comparable", S(r["fidelity"]["topology"]));
                Assert.Equal("different", S(r["fidelity"]["solid_topology"])); Assert.Equal("0 through holes instead of 1", S(r["fidelity"]["shape_note"]));
                Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("0 through holes instead of 1"));
                Assert.True(r["fidelity"]["whole_surface_distance"].GetValue<double>() > 0);
            }
        }

        // a block with a groove 5.4 % of the diagonal deep, which the first wrap fills
        [Fact]
        public void MaxSurfaceDistance_IsTheLimitOfTheDistance()
        {
            DMesh3 box(double x0, double y0, double z0, double x1, double y1, double z1) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)) }.Generate().MakeDMesh();
            var block = new ExactMeshBoolean(box(0, 0, 0, 40, 38, 10), box(-1, 19, 7, 41, 21, 11), ExactMeshBoolean.Operations.Difference); Assert.True(block.Compute()); string file = m.Path_("groove.obj"), output = m.Path_("groove.msh");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(file, new System.Collections.Generic.List<WriteMesh> { new WriteMesh(block.Result) }, WriteOptions.Defaults).code);
            (int, JsonObject) run(string limit) => Run("tetmesh", file, output, "--compact", "--no-improve", "--relative-alpha", "15", "--relative-offset", "900", "--max-surface-distance", limit);
            var (exit, r) = run("0.08"); Assert.Equal(0, exit); Assert.Equal("success", S(r["tet_status"])); Assert.Null(r["steps"]["fidelity_retries"]); Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("of the diagonal apart"));
            (exit, r) = run("0.02"); Assert.Equal(0, exit); Assert.Equal("success", S(r["tet_status"])); Assert.True(I(r["steps"]["fidelity_retries"]) > 0); Assert.DoesNotContain(r["warnings"].AsArray(), w => S(w).Contains("of the diagonal apart"));
            File.Delete(output); (exit, r) = run("0.0001"); AssertError(exit, r, ResultCodes.OperationFailed); Assert.False(File.Exists(output));
            (exit, r) = run("-1"); AssertError(exit, r, ResultCodes.InvalidArguments);
            // 0 asks for less, not for more: a result that misses the volume is still written, as without the option
            var slab = m.Path_("slab.obj"); Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(slab, new System.Collections.Generic.List<WriteMesh> { new WriteMesh(box(0, 0, 0, 100, 100, 2)) }, WriteOptions.Defaults).code);
            foreach (string[] more in new[] { new string[0], new[] { "--max-surface-distance", "0" } }) {
                (exit, r) = Run(new[] { "tetmesh", slab, output, "--compact", "--no-improve", "--target-tet-count", "300" }.Concat(more).ToArray());
                Assert.Equal(0, exit); Assert.Equal("input_not_followed", S(r["tet_status"])); Assert.True(File.Exists(output)); File.Delete(output);
            }
        }

        [Fact]
        public void VolumeError_IsAWarning_AndALimitRepairsOrFails()
        {
            string plate = m.Path_("plate.obj"), output = m.Path_("plate.msh");
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(10, 10, 0.4)) }; gen.Generate();
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(plate, new System.Collections.Generic.List<WriteMesh> { new WriteMesh(gen.MakeDMesh()) }, WriteOptions.Defaults).code);
            var (exit, r) = Run("tetmesh", plate, output, "--compact", "--max-volume-error", "0");
            Assert.Equal(0, exit); Assert.Equal("success", S(r["tet_status"])); Assert.True(D(r["fidelity"]["volume_drift"]) > 0.1); Assert.Equal(D(r["fidelity"]["volume_drift"]), D(r["fidelity"]["volume_error"]));
            Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("do not follow the input"));
            // the default: finer tries, and if they do not reach 5 % the best one with a status and a warning
            (exit, r) = Run("tetmesh", plate, output, "--compact", "--relative-alpha", "5", "--relative-offset", "8");
            Assert.Equal(0, exit); Assert.Equal("input_not_followed", S(r["tet_status"])); Assert.True(File.Exists(output)); Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("do not follow the input"));
            // the third try makes the offset as fine as needed, at most 20 times
            (exit, r) = Run("tetmesh", plate, output, "--compact", "--relative-alpha", "5", "--relative-offset", "20");
            Assert.Equal(0, exit); Assert.Equal("success", S(r["tet_status"])); Assert.Equal(3, I(r["steps"]["fidelity_retries"]));
            (exit, r) = Run("tetmesh", plate, output, "--compact", "--method", "wrap");
            Assert.Equal(0, exit); Assert.Equal("success", S(r["tet_status"])); Assert.True(D(r["fidelity"]["volume_drift"]) <= 0.05);
            Assert.Equal(1, I(r["steps"]["fidelity_retries"])); Assert.DoesNotContain(r["warnings"].AsArray(), w => S(w).Contains("do not follow"));
            File.Delete(output);
            (exit, r) = Run("tetmesh", plate, output, "--compact", "--max-volume-error", "0.0001", "--relative-alpha", "10", "--relative-offset", "100");
            AssertError(exit, r, ResultCodes.OperationFailed); Assert.Equal("input_not_followed", S(r["details"]?["tet_status"] ?? r["tet_status"])); Assert.False(File.Exists(output));
            (exit, r) = Run("tetmesh", plate, output, "--max-volume-error", "-1"); AssertError(exit, r, ResultCodes.InvalidArguments);
        }
    }
}
