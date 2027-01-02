using System;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using Xunit;
using g3;
using gs;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    /// <summary> The additive result fields of boolean / resolve / repair (statuses, contacts, counters, scale codes) and of mesh2d. </summary>
    public class ResultFieldsCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public ResultFieldsCliTests(TestMeshes meshes) { m = meshes; }

        [Fact]
        public void Boolean_ReportsStatusCountsAndContacts()
        {
            var (exit, r) = Run("boolean", m.Cube, m.Shifted, m.Path_("u.stl"), "--op", "union", "--compact");
            Assert.Equal(0, exit);
            var b = r["boolean"];
            Assert.Equal("success", S(b["status"]));
            Assert.Equal(0, I(b["contacts"]));
            Assert.Equal(0, I(b["reoriented_triangles"]));
            Assert.True(I(b["counts"]["intersecting_pairs"]) > 0);
            Assert.Equal(I(b["intersecting_pairs"]), I(b["counts"]["intersecting_pairs"]));
            Assert.True(I(b["counts"]["points"]) > 0);
            Assert.True(I(b["counts"]["pieces"]) > 0);
            Assert.Equal(I(b["contacts"]), I(b["counts"]["contacts"]));
            Assert.Equal(0, I(b["rounding"]["initial_false_contacts"]));
            Assert.Equal(0, I(b["rounding"]["remaining_false_contacts"]));
            Assert.Equal(0, I(b["rounding"]["remaining_crossed_contacts"]));
            Assert.Equal(0, I(b["rounding"]["vertex_removals"]));
            Assert.Null(b["rounding"]["smallest_rejected_drift"]);              // no edit was rejected
            Assert.Null(b["rounding"]["remaining_defect_at"]);
        }

        [Fact]
        public void Boolean_SolidsThatTouchAtAPoint_CountTheContact()
        {
            string corner = m.Path_("corner.stl");
            var cube = TestMeshes.CubeMesh(new Vector3d(2, 2, 2));          // touches the cube [-1,1]^3 at (1,1,1) only
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(corner, cube, WriteOptions.Defaults).code);
            var (exit, r) = Run("boolean", m.Cube, corner, m.Path_("touch.3mf"), "--op", "union", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(1, I(r["boolean"]["contacts"]));                      // the shared corner
            Assert.Equal(1, I(r["boolean"]["counts"]["contacts"]));
        }

        [Fact]
        public void Boolean_ReorientedTriangles_AreCounted()
        {
            // the sphere with every 20th triangle reversed is closed but not consistently oriented: the exact operation reorients them
            var (exit, r) = Run("resolve", m.Flipped, m.Path_("resolved_flipped.ply"), "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(39, I(r["boolean"]["reoriented_triangles"]));          // 768 triangles, every 20th reversed
        }

        [Fact]
        public void Boolean_InconsistentlyOrientedInput_IsRefusedByDefault_AndOrientedOnRequest()
        {
            // the sphere with every 20th triangle reversed: the boolean refuses it by default (#1210), area_majority orients it
            var (exit, r) = Run("boolean", m.Flipped, m.Cube, m.Path_("o.stl"), "--op", "union", "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("inconsistent_orientation", S(r["boolean_status"]));
            var (exit2, r2) = Run("boolean", m.Flipped, m.Cube, m.Path_("o2.stl"), "--op", "union", "--orientation", "area_majority", "--compact");
            Assert.Equal(0, exit2);
            Assert.Equal(39, I(r2["boolean"]["reoriented_triangles"]));
        }

        [Fact]
        public void Boolean_InputStoredInsideOut_IsRefusedByDefault_AndTakenAsGivenOnRequest()
        {
            string turned = m.Path_("turned.stl");
            DMesh3 cube = TestMeshes.CubeMesh(new Vector3d(1, 1, 1));
            cube.ReverseOrientation();
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(turned, cube, WriteOptions.Defaults).code);
            var (exit, r) = Run("boolean", m.Cube, turned, m.Path_("t.stl"), "--op", "union", "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("inside_out_input", S(r["boolean_status"]));
            Assert.Contains("input mesh 1", S(r["boolean_error"]));
            Assert.False(File.Exists(m.Path_("t.stl")));
            var (exit2, r2) = Run("boolean", m.Cube, turned, m.Path_("t2.stl"), "--op", "union", "--no-refuse-inside-out", "--compact");
            Assert.Equal(0, exit2);
            Assert.Equal("success", S(r2["boolean"]["status"]));
            // (resolve repairs one mesh as before: an empty result, reported)
            var (exit3, r3) = Run("resolve", turned, m.Path_("t3.ply"), "--compact");
            Assert.Equal(0, exit3);
            Assert.True((bool)r3["empty_result"]);
        }

        [Fact]
        public void Boolean_ByNesting_OrientsByTheEnclosedSolid_AndCountsInsideOutOnRequest()
        {
            var (exit, r) = Run("boolean", m.Flipped, m.Cube, m.Path_("n.stl"), "--op", "union", "--orientation", "by_nesting", "--count-inside-out", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(39, I(r["boolean"]["reoriented_triangles"]));
            Assert.Equal(0, I(r["boolean"]["inside_out_cells"]));
            // not computed unless asked for
            var (exit2, r2) = Run("boolean", m.Flipped, m.Cube, m.Path_("n2.stl"), "--op", "union", "--orientation", "by_nesting", "--compact");
            Assert.Equal(0, exit2);
            Assert.Null(r2["boolean"]["inside_out_cells"]);
        }

        [Fact]
        public void Boolean_Failure_CarriesTheStatusAndTheLibraryText()
        {
            var (exit, r) = Run("boolean", m.Open, m.Cube, m.Path_("f.stl"), "--op", "union", "--allow-open=false", "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("open_input", S(r["boolean_status"]));
            Assert.False(string.IsNullOrEmpty(S(r["boolean_error"])));
            Assert.Equal("open_input", S(r["boolean"]["status"]));
            Assert.False(File.Exists(m.Path_("f.stl")));
        }

        [Fact]
        public void Repair_ScaleDisparity_HasItsCodeInTheErrorResult()
        {
            // two overlapping cubes of size 2e-3 and a third one 1e5 away: degenerate triangles only by the diagonal of all of them
            DMesh3 a = TestMeshes.CubeMesh(Vector3d.Zero);
            var editor = new MeshEditor(a);
            editor.AppendMesh(TestMeshes.CubeMesh(new Vector3d(1, 0, 0)));
            editor.AppendMesh(TestMeshes.CubeMesh(new Vector3d(1e8, 0, 0)));
            MeshTransforms.Scale(a, 1e-3, 1e-3, 1e-3);
            string input = m.Path_("disparity.obj"), output = m.Path_("disparity_out.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, a, WriteOptions.Defaults).code);
            var (exit, r) = Run("repair", input, output, "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("scale_disparity", S(r["result_code"]));
            Assert.Equal("scale_disparity", S(r["exact_resolve_code"]));
            Assert.StartsWith("scale disparity", S(r["result_reason"]));
            Assert.False(File.Exists(output));
        }

        [Fact]
        public void Repair_ASmallPartThatCameOutFlat_IsNamed()
        {
            // a small box of loose triangles far from a large one (#4386): in some of these files the repair leaves a flat remnant of it
            int flat = 0;
            for (int seed = 0; seed < 8; ++seed) {
                var rnd = new Random(seed);
                var mesh = new DMesh3();
                foreach (var (size, x, crack) in new[] { (1.0, 0.0, 1e-6), (0.05, 100.0, 2e-6) }) {
                    DMesh3 box = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.6, 0.4)), EdgeVertices = 2, NoSharedVertices = false }.Generate().MakeDMesh();
                    foreach (int t in box.TriangleIndices()) {
                        int[] v = Enumerable.Range(0, 3).Select(j => mesh.AppendVertex(new Vector3d(x, 0, 0) + size * box.GetTriVertex(t, j) +
                            crack * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1))).ToArray();
                        mesh.AppendTriangle(v[0], v[1], v[2]);
                    }
                }
                string input = m.Path_("flat" + seed + ".obj");
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, mesh, new WriteOptions() { RealPrecisionDigits = 17 }).code);
                var (exit, r) = Run("repair", input, m.Path_("flat_out.obj"), "--compact");
                if (exit != 0) {
                    Assert.Null(r["parts_changed"]);
                    continue;
                }
                int shrunk = (int)r["parts_changed"];
                flat += shrunk;
                // (a remnant that is flat has lost its walls too: from SmallLossMarkShare on that is named, and the body is not named beside it)
                string[] losses = r["result_losses"].AsArray().Select(S).ToArray();
                Assert.Equal(shrunk > 0 ? 1 : 0, losses.Count(l => l == "body" || l == "outer_surface"));
                Assert.Equal(shrunk > 0, r.ToJsonString().Contains("the repair did not keep 1 separate part of the input (eg only a flat remnant is left, a very thin pin lost its ends or a thin gap is filled)"));
            }
            Assert.True(flat > 0);
        }

        [Fact]
        public void Repair_ARefusal_NamesTheLostParts()
        {
            // a box without one side and two loose open sheets apart: refused, as the sheets have no place in a solid
            DMesh3 a = TestMeshes.CubeMesh(Vector3d.Zero);
            foreach (int t in a.TriangleIndices().Take(2).ToList())
                a.RemoveTriangle(t, true, false);
            a = new DMesh3(a, true);
            foreach (var (x, radius) in new[] { (-4.0, 0.01), (4.0, 0.02) }) {
                int o = a.AppendVertex(new Vector3d(x, 3, 3));
                var v = Enumerable.Range(0, 8).Select(i => a.AppendVertex(new Vector3d(x + radius * Math.Cos(Math.PI * i / 4), 3 + radius * Math.Sin(Math.PI * i / 4), 3))).ToArray();
                for (int i = 0; i < 8; ++i)
                    a.AppendTriangle(o, v[i], v[(i + 1) % 8]);
            }
            string input = m.Path_("loose.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, a, WriteOptions.Defaults).code);
            var (exit, r) = Run("repair", input, m.Path_("loose_out.obj"), "--wrap-input", "none", "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("lost_far_open_part", S(r["result_code"]));
            Assert.Equal(2, I(r["lost_part_count"]));
            var parts = r["lost_parts"].AsArray();
            Assert.Equal(2, parts.Count);
            Assert.All(parts, p => Assert.True(B(p["open"])));
            Assert.True(D(parts[0]["area_share"]) > D(parts[1]["area_share"]));      // the largest first
            Assert.Equal(3.98, D(parts[0]["min"][0]), 6);
            Assert.Equal(-3.99, D(parts[1]["max"][0]), 6);
            Assert.Contains("; 2 separate parts are lost (", r.ToJsonString());
            Assert.Contains("of the surface), open", r.ToJsonString());
            // at most 20 are listed, all are counted
            DMesh3 many = a;
            for (int k = 0; k < 21; ++k) {
                int o = many.AppendVertex(new Vector3d(-9 - k, 3, 3));
                var v = Enumerable.Range(0, 6).Select(i => many.AppendVertex(new Vector3d(-9 - k + 0.02 * Math.Cos(Math.PI * i / 3), 3 + 0.02 * Math.Sin(Math.PI * i / 3), 3))).ToArray();
                for (int i = 0; i < 6; ++i)
                    many.AppendTriangle(o, v[i], v[(i + 1) % 6]);
            }
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, many, WriteOptions.Defaults).code);
            (_, r) = Run("repair", input, m.Path_("loose_out.obj"), "--wrap-input", "none", "--compact");
            Assert.Equal(23, I(r["lost_part_count"]));
            Assert.Equal(20, r["lost_parts"].AsArray().Count);
        }

        [Fact]
        public void Repair_AndQa_SayThatAnOpenSheetIsLost()
        {
            // a cube [-1,1]^3 with an open sheet through its face x = 1: no solid keeps the sheet
            DMesh3 a = TestMeshes.CubeMesh(Vector3d.Zero);
            int p = a.AppendVertex(new Vector3d(0.8, 0, -1)), q = a.AppendVertex(new Vector3d(3, 0, -1));
            int s = a.AppendVertex(new Vector3d(3, 0, 1)), t = a.AppendVertex(new Vector3d(0.8, 0, 1));
            a.AppendTriangle(p, q, s);
            a.AppendTriangle(p, s, t);
            string input = m.Path_("fin.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, a, WriteOptions.Defaults).code);

            // a seventh of the surface is gone: a rough shell of the file, with a warning
            string output = m.Path_("fin_out.obj");
            var (exit, r) = Run("repair", input, m.Path_("fin_shell.obj"), "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(MeshRobustRepair.SurfaceLost, S(r["input_wrap_reason"]));
            Assert.Contains(r["warnings"].AsArray().Select(S), w => w.StartsWith("the result is a rough shell around the surfaces of the file") && w.Contains(MeshRobustRepair.SurfaceLost));
            (_, r) = Run("qa", input, "--repair-mode", "robust", "--output", m.Path_("fin_qa_shell.obj"), "--compact");
            Assert.True(B(r["repair_actions"]["succeeded"]));
            Assert.Contains(r["warnings"].AsArray().Select(S), w => w.StartsWith("the result is a rough shell around the surfaces of the file"));

            // refused without it, unless the loss is accepted
            (exit, r) = Run("repair", input, output, "--wrap-input", "none", "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("surface_lost", S(r["result_code"]));
            Assert.Equal(MeshRobustRepair.SurfaceLost, S(r["result_reason"]));
            Assert.Equal(new[] { "open_surface" }, r["result_losses"].AsArray().Select(S));
            Assert.InRange(D(r["gone_surface_share"]), 0.12, 0.15);
            Assert.Contains("--max-lost-surface-share", r.ToJsonString());
            Assert.Null(r["next_step"]);
            Assert.False(System.IO.File.Exists(output));
            (_, r) = Run("qa", input, "--repair-mode", "robust", "--wrap-input", "none", "--output", m.Path_("fin_qa_refused.obj"), "--compact");
            Assert.False(B(r["repair_actions"]["succeeded"]));
            Assert.Equal("surface_lost", S(r["repair_actions"]["result_code"]));
            Assert.Null(r["repair_actions"]["next_step"]);
            foreach (string wrong in new[] { "-0.1", "1.5" })
                Assert.Equal(ResultCodes.ExitCode("invalid_arguments"), Run("repair", input, output, "--max-lost-surface-share", wrong, "--compact").Item1);

            (exit, r) = Run("repair", input, output, "--max-lost-surface-share", "0.2", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(new[] { "open_surface" }, r["result_losses"].AsArray().Select(S));
            Assert.InRange(D(r["lost_surface_share"]), 0.13, 0.15);                  // 4 of 28.4
            string step = S(r["next_step"]);
            Assert.Contains("Next step: --wrap-input surface_files_and_failures gives", step);
            Assert.DoesNotContain("WrapInput", step);
            Assert.Contains(r["warnings"].AsArray().Select(S), w => w == step);
            Assert.Equal(D(r["lost_surface_share"]), D(r["lost_open_surface_share"]));
            Assert.Contains(r["warnings"].AsArray().Select(S), w => w == "the repair lost open surface (eg a sheet) of the input: " +
                (100 * D(r["lost_surface_share"])).ToString("0.#", System.Globalization.CultureInfo.InvariantCulture) + " % of its area");

            // (a loss below the limit)
            string small = m.Path_("small_fin.obj");
            foreach (int v in new[] { p, q, s, t })
                a.SetVertex(v, new Vector3d(a.GetVertex(v).x, 0, 0.3 * a.GetVertex(v).z));
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(small, a, WriteOptions.Defaults).code);
            (_, r) = Run("qa", small, "--repair-mode", "robust", "--output", m.Path_("fin_qa.obj"), "--compact");
            Assert.True(B(r["repair_actions"]["succeeded"]));
            Assert.Equal(new[] { "open_surface" }, r["repair_actions"]["result_losses"].AsArray().Select(S));
            Assert.Contains(r["warnings"].AsArray().Select(S), w => w.StartsWith("the repair lost open surface"));

            (exit, r) = Run("repair", m.Overlapping, m.Path_("fin_none.stl"), "--compact");
            Assert.Equal(0, exit);
            Assert.Empty(r["result_losses"].AsArray());
            Assert.Equal(0.0, D(r["lost_surface_share"]));
            Assert.DoesNotContain(r["warnings"].AsArray().Select(S), w => w.StartsWith("the repair lost"));
        }

        [Fact]
        public void LossWarning_NamesWhatIsLost()
        {
            // a box and a thin closed plate above it that the repair stage drops: surface of a solid
            DMesh3 a = TestMeshes.CubeMesh(Vector3d.Zero);
            var plate = TestMeshes.CubeMesh(Vector3d.Zero);
            MeshTransforms.Scale(plate, 1, 1, 0.002);
            MeshTransforms.Translate(plate, 0, 0, 1.08);
            new MeshEditor(a).AppendMesh(plate);
            var repair = new MeshRobustRepair(a) {
                RepairF = x => TestMeshes.CubeMesh(Vector3d.Zero), PassThroughCleanParts = false, ExactResolve = false, CheckLostComponents = false, MinVolumeIoU = 0, MaxLostSurfaceShare = 1
            };
            Assert.True(repair.Apply(), repair.ResultReason);
            var o = new JsonObject();
            Commands.AddLosses(o, repair);
            Assert.Equal(new[] { "outer_surface" }, o["result_losses"].AsArray().Select(S));
            Assert.Equal(0.0, D(o["lost_open_surface_share"]));
            Assert.StartsWith("the repair did not keep 1 separate part of the input (eg only a flat remnant is left, a very thin pin lost its ends or a thin gap is filled); the repair lost surface of a solid (eg a thin wall) of the input: 25", Commands.LossWarning(repair));
        }

        // one bar above a box that is gone, and a gap between two boxes that is filled: small shares of the area, long pieces
        [Fact]
        public void LossWarning_NamesASingleLongPiece()
        {
            static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            {
                return new TrivialBox3Generator() { Box = new Box3d(new Vector3d(x0 + x1, y0 + y1, z0 + z1) / 2, new Vector3d(x1 - x0, y1 - y0, z1 - z0) / 2) }.Generate().MakeDMesh();
            }
            static DMesh3 Two(DMesh3 a, DMesh3 b) { new MeshEditor(a).AppendMesh(b); return a; }
            foreach (bool filled in new[] { false, true }) {
                DMesh3 result = filled ? Box(0, 0, 0, 2, 1, 1) : Box(0, 0, 0, 1, 1, 1);
                var repair = new MeshRobustRepair(filled ? Two(Box(0, 0, 0, 1, 1, 1), Box(1.1, 0, 0, 2, 1, 1)) : Two(Box(0, 0, 0, 1, 1, 1), Box(0.1, 0.5, 1.1, 0.3, 0.52, 1.12))) {
                    RepairF = x => new DMesh3(result), PassThroughCleanParts = false, ExactResolve = false, AlphaWrapFallback = false, CheckLostComponents = false, MinVolumeIoU = 0
                };
                Assert.True(repair.Apply(), repair.ResultReason);
                var o = new JsonObject();
                Commands.AddLosses(o, repair);
                Assert.Equal(new[] { filled ? "narrow_space" : "outer_surface" }, o["result_losses"].AsArray().Select(S));
                Assert.Equal(filled, D(o["filled_piece_length"]) > 0.3);
                Assert.Equal(filled == false, D(o["lost_piece_length"]) > 0.1);
                string text = Commands.LossWarning(repair);
                Assert.StartsWith(filled ? "the repair filled space of the input (eg a bore or a narrow gap), the longest piece " : "the repair did not keep 1 separate part of the input (eg only a flat remnant is left, a very thin pin lost its ends or a thin gap is filled); the repair lost surface of a solid (eg a thin wall) of the input: 0.3 % of its area, the longest piece 11", text);
                Assert.EndsWith(" % of its diagonal", text);
            }
        }

        [Fact]
        public void LossWarning_NamesASheetThatBecameAPlate()
        {
            // a cube and a flat sheet beside it: a closed result can only have it as a thin plate
            DMesh3 a = TestMeshes.CubeMesh(Vector3d.Zero);
            int i = a.AppendVertex(new Vector3d(2, 0, 0)), j = a.AppendVertex(new Vector3d(3, 0, 0)), k = a.AppendVertex(new Vector3d(3, 1, 0)), l = a.AppendVertex(new Vector3d(2, 1, 0));
            a.AppendTriangle(i, j, k);
            a.AppendTriangle(i, k, l);
            var repair = new MeshRobustRepair(a) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
            Assert.True(repair.Apply(), repair.ResultReason);
            var o = new JsonObject();
            Commands.AddLosses(o, repair);
            Assert.Equal(new[] { "thickened_surface" }, o["result_losses"].AsArray().Select(S));
            Assert.InRange(D(o["thickened_surface_share"]), 0.035, 0.042);        // (1 of 25)
            Assert.StartsWith("the repair made thin plates of surface without thickness (eg a flat sheet): ", Commands.LossWarning(repair));
        }

        [Fact]
        public void LossWarning_NamesAnUnclearHollowSpace()
        {
            // two boxes that touch at x = 0, and a wall that runs inward across the joint: a hollow space, or a box stored inside out
            var a = new DMesh3();
            foreach (var (center, half, sign) in new[] { (-0.5, new Vector3d(0.5, 1, 1), 1), (0.5, new Vector3d(0.5, 1, 1), 1), (0.0, new Vector3d(0.7, 0.6, 0.6), -1) }) {
                DMesh3 box = new GridBox3Generator() { Box = new Box3d(new Vector3d(center, 0, 0), half), EdgeVertices = 2, NoSharedVertices = false }.Generate().MakeDMesh();
                if (MeshMeasurements.VolumeArea(box, box.TriangleIndices(), box.GetVertex).x * sign < 0)
                    box.ReverseOrientation();
                new MeshEditor(a).AppendMesh(box);
            }
            var repair = new MeshRobustRepair(a) { MarkLostSurface = false };
            Assert.True(repair.Apply(), repair.ResultReason);
            var o = new JsonObject();
            Commands.AddLosses(o, repair);
            Assert.Equal(new[] { "unclear_hollow_space" }, o["result_losses"].AsArray().Select(S));
            Assert.Equal("a wall that lies in several bodies together is that of a hollow space or a body stored inside out, and the result has one of the two: 1", Commands.LossWarning(repair));
        }

        [Fact]
        public void LossWarning_NamesAWallUnderAHole()
        {
            // a box with a large hole in its top, and under it a closed box that runs inward: a hollow space, or a box stored inside out
            DMesh3 a = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 9, NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int t in a.TriangleIndices().ToArray()) {
                Vector3d c = a.GetTriCentroid(t);
                if (c.z > 0.99 && Math.Abs(c.x) < 0.75 && Math.Abs(c.y) < 0.75)
                    a.RemoveTriangle(t);
            }
            DMesh3 box = new GridBox3Generator() { Box = new Box3d(new Vector3d(0, 0, 0.74), new Vector3d(0.5, 0.5, 0.2)), EdgeVertices = 2, NoSharedVertices = false }.Generate().MakeDMesh();
            if (MeshMeasurements.VolumeArea(box, box.TriangleIndices(), box.GetVertex).x > 0)
                box.ReverseOrientation();
            new MeshEditor(a).AppendMesh(box);
            var repair = new MeshRobustRepair(a) { MarkLostSurface = false };
            Assert.True(repair.Apply(), repair.ResultReason);
            var o = new JsonObject();
            Commands.AddLosses(o, repair);
            Assert.Equal(new[] { "unclear_hollow_space" }, o["result_losses"].AsArray().Select(S));
            Assert.Equal("a closed wall that runs inward under a hole of the surface around it is that of a hollow space or a body stored inside out, and the result has one of the two: 1", Commands.LossWarning(repair));
        }

        [Fact]
        public void LossWarning_NamesAClosedSpaceThatIsPartlyFilled()
        {
            // a cube of 2 x 2 x 2 cells without the one at the corner, and over the notch the outer faces of the cube again: a file that does not say whether the notch is solid
            // (the walls of the notch have vertices of their own, 27 to 53: an edge of a DMesh3 has two triangles at the most)
            var a = new DMesh3();
            for (int i = 0; i < 54; ++i)
                a.AppendVertex(new Vector3d(i / 9 % 3, i / 3 % 3, i % 3));
            int[] step = { 9, 3, 1 };
            for (int cell = 0; cell < 8; ++cell) {
                for (int axis = 0; axis < 3; ++axis) {
                    int[] c = { cell >> 2, cell >> 1 & 1, cell & 1 };
                    bool upper = c[axis] == 1;
                    int u = step[(axis + 1) % 3], v = step[(axis + 2) % 3], low = 9 * c[0] + 3 * c[1] + c[2], up = low + step[axis];
                    void quad(int o, bool outward) { a.AppendTriangle(o, outward ? o + u : o + v, o + u + v); a.AppendTriangle(o, o + u + v, outward ? o + v : o + u); }
                    if (upper)
                        quad(up, true);         // (the outer faces, over the notch too)
                    else
                        quad(low, false);
                    if (cell == 7)
                        quad(27 + low, true);       // (the walls of the notch: outward from the cells beside it)
                }
            }
            Assert.Equal(2 * 27, a.TriangleCount);
            var repair = new MeshRobustRepair(a);
            Assert.True(repair.Apply(), repair.ResultReason);
            var o = new JsonObject();
            Commands.AddLosses(o, repair);
            Assert.Contains("divided_space", o["result_losses"].AsArray().Select(S));
            Assert.InRange(D(o["divided_space_share"]), 0.02, 0.08);        // (half of 1 of 8 at the most)
            Assert.Contains("the repair filled a part of a space that the file closes on all sides (eg a notch with its own walls and faces over it): at least ", Commands.LossWarning(repair));
        }

        [Fact]
        public void LossWarning_NamesAThinNewWall()
        {
            const string text = "the repair made a thin wall that the input does not have, eg a sheet across a bore or a window";
            var losses = new Commands.RepairLosses(MeshRobustRepair.Losses.ThinNewWall, 0, 0, double.NaN, double.NaN, double.NaN, 0, 0, 0, 0, 0, 0, 0, 0.0123);
            Assert.Equal(text + ": 1.2 % of the result's area. It may be wrong: look at it", Commands.LossWarning(losses));
            Assert.Equal(text + ". It may be wrong: look at it", Commands.LossWarning(losses with { ThinNew = double.NaN }));
            var o = new JsonObject();
            Commands.AddLosses(o, losses);
            Assert.Equal("thin_new_wall", S(o["result_losses"].AsArray().Single()));
            // a repair that puts a thin plate above the box
            DMesh3 withPlate(DMesh3 m)
            {
                DMesh3 box = TestMeshes.CubeMesh(Vector3d.Zero), plate = TestMeshes.CubeMesh(Vector3d.Zero);
                MeshTransforms.Scale(plate, 1, 1, 0.002);
                MeshTransforms.Translate(plate, 0, 0, 1.08);
                new MeshEditor(box).AppendMesh(plate);
                return box;
            }
            var repair = new MeshRobustRepair(TestMeshes.CubeMesh(Vector3d.Zero)) { RepairF = withPlate, PassThroughCleanParts = false, ExactResolve = false, CheckLostComponents = false, MinVolumeIoU = 0 };
            Assert.True(repair.Apply(), repair.ResultReason);
            o = new JsonObject();
            Commands.AddLosses(o, repair);
            Assert.Contains("thin_new_wall", o["result_losses"].AsArray().Select(S));
            Assert.InRange(D(o["thin_new_wall_share"]), 0.24, 0.26);       // (2 of 8 sides)
            Assert.Contains(text + ": 25", Commands.LossWarning(repair));
        }

        [Fact]
        public void LossWarning_NamesEnclosedSpaceThatIsEmpty()
        {
            // a box of side 1 with an opening in its top, and a closed box beside it: a wrap with a small alpha goes in and leaves a skin of the first
            DMesh3 a = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, 0.5 * Vector3d.One), EdgeVertices = 11, NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int t in a.TriangleIndices().ToArray()) {
                Vector3d c = a.GetTriCentroid(t);
                if (c.z > 0.49 && Math.Abs(c.x) < 0.1 && Math.Abs(c.y) < 0.1)
                    a.RemoveTriangle(t);
            }
            new MeshEditor(a).AppendMesh(new GridBox3Generator() { Box = new Box3d(new Vector3d(1, 0, 0), 0.3 * Vector3d.One), EdgeVertices = 5, NoSharedVertices = false }.Generate().MakeDMesh());
            var repair = new MeshRobustRepair(a) { RepairF = x => new DMesh3(x), ExactResolve = false, SolidifyResolution = 1, NoClusterRepair = true, WrapRelativeAlpha = 40, WrapRelativeOffset = 400 };
            Assert.True(repair.Apply(), repair.ResultReason);
            var o = new JsonObject();
            Commands.AddLosses(o, repair);
            Assert.Contains("enclosed_space", o["result_losses"].AsArray().Select(S));
            Assert.InRange(repair.WrapMissingVolumeShare, 0.7, 0.9);
            string percent = (100 * repair.WrapMissingVolumeShare).ToString("0.#", System.Globalization.CultureInfo.InvariantCulture);
            Assert.Contains("space that the input's surface encloses is empty in the result: " + percent + " % ", Commands.LossWarning(repair));
        }

        [Fact]
        public void LossWarning_CountsLostBodies()
        {
            // a hollow cube, and in its hollow a plate far thinner than a cell that crosses itself (a vertex of its top pushed through its bottom): it cannot be put back
            DMesh3 a = TestMeshes.CubeMesh(Vector3d.Zero), wall = TestMeshes.CubeMesh(Vector3d.Zero);
            MeshTransforms.Scale(wall, 0.8);
            wall.ReverseOrientation();
            new MeshEditor(a).AppendMesh(wall);
            DMesh3 plate = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.2, 0.2, 0.002)), EdgeVertices = 5, NoSharedVertices = false }.Generate().MakeDMesh();
            if (MeshMeasurements.VolumeArea(plate, plate.TriangleIndices(), plate.GetVertex).x < 0)
                plate.ReverseOrientation();
            int v = plate.VertexIndices().Where(i => plate.GetVertex(i).z > 0).OrderBy(i => plate.GetVertex(i).LengthSquared).First();
            plate.SetVertex(v, plate.GetVertex(v) - new Vector3d(0, 0, 0.01));
            new MeshEditor(a).AppendMesh(plate);
            var repair = new MeshRobustRepair(a) { RepairF = x => new DMesh3(), ExactResolve = false, SolidifyResolution = 48 };
            Assert.True(repair.Apply(), repair.ResultReason);
            var o = new JsonObject();
            Commands.AddLosses(o, repair);
            Assert.Contains("body", o["result_losses"].AsArray().Select(S));
            Assert.StartsWith("the repair lost 1 closed body of the input", Commands.LossWarning(repair));
        }

        [Fact]
        public void Repair_ResultCodes_AreNullForOrdinaryRepairs()
        {
            var (exit, r) = Run("repair", m.Overlapping, m.Path_("rep.stl"), "--compact");
            Assert.Equal(0, exit);
            Assert.Null(r["result_code"]);
            Assert.Null(r["exact_resolve_code"]);
        }

        // ---- repair: the options and result fields added with the CLI / MCP update (docs/design/CLI_MCP_UPDATE.md, PR A) ----

        [Fact]
        public void Repair_NewOptions_ReachTheLibraryAndAreReported()
        {
            var (e0, d) = Run("repair", m.Overlapping, m.Path_("rep_defaults.obj"), "--compact");
            Assert.Equal(0, e0);
            var o = d["robust_options"];                                        // the library's defaults
            Assert.Equal(4, I(o["exact_resolve_rounds"]));
            Assert.Equal(300.0, D(o["wrap_relative_alpha"]));
            Assert.Equal(3000.0, D(o["wrap_relative_offset"]));
            Assert.False(B(o["alpha_wrap_quality_pass"]));
            Assert.True(B(o["passthrough_clean_parts"]));
            Assert.Equal(1e-4, D(o["separate_fraction"]));
            Assert.Equal(0, I(o["wrap_target_triangles"]));
            Assert.Equal(0.0, D(o["wrap_target_factor"]));
            Assert.Equal(0.5, D(o["wrap_target_max_distance"]));
            Assert.Equal(0, I(d["alpha_wrap_target"]));
            Assert.Equal(0, I(d["alpha_wrap_target_reached"]));
            Assert.Null(d["alpha_wrap_target_limit"]);

            var (exit, r) = Run("repair", m.Overlapping, m.Path_("rep_opts.obj"), "--compact", "--exact-resolve-rounds", "2",
                "--wrap-relative-alpha", "150", "--wrap-relative-offset", "1500", "--alpha-wrap-quality-pass",
                "--no-passthrough-clean-parts", "--separate-fraction", "0.001", "--wrap-target-triangles", "5000", "--wrap-target-factor", "1.5",
                "--wrap-target-max-distance", "2");
            Assert.Equal(0, exit);
            o = r["robust_options"];
            Assert.Equal(5000, I(o["wrap_target_triangles"]));
            Assert.Equal(1.5, D(o["wrap_target_factor"]));
            Assert.Equal(2.0, D(o["wrap_target_max_distance"]));
            Assert.Equal(2, I(o["exact_resolve_rounds"]));
            Assert.Equal(150.0, D(o["wrap_relative_alpha"]));
            Assert.Equal(1500.0, D(o["wrap_relative_offset"]));
            Assert.True(B(o["alpha_wrap_quality_pass"]));
            Assert.False(B(o["passthrough_clean_parts"]));
            Assert.Equal(1e-3, D(o["separate_fraction"]));
            Assert.InRange(I(r["exact_resolve_rounds_used"]), 1, 2);
        }

        [Fact]
        public void Repair_ABudgetOfPieces_LetsTheExactResolveRunAboveThePairLimit()
        {
            string[] limit = { "--compact", "--exact-resolve-max-pairs", "1", "--solidify-resolution", "32" };
            var (e0, r0) = Run(new[] { "repair", m.Overlapping, m.Path_("rep_pieces0.obj") }.Concat(limit).ToArray());
            Assert.Equal(0, e0);
            Assert.False(B(r0["used_exact_resolve"]));
            Assert.Equal(0, I(r0["robust_options"]["exact_resolve_max_pieces"]));
            var (e1, r1) = Run(new[] { "repair", m.Overlapping, m.Path_("rep_pieces1.obj"), "--exact-resolve-max-pieces", "100000" }.Concat(limit).ToArray());
            Assert.Equal(0, e1);
            Assert.True(B(r1["used_exact_resolve"]));
            Assert.Equal(100000, I(r1["robust_options"]["exact_resolve_max_pieces"]));
            Assert.NotEqual(0, Run("repair", m.Overlapping, m.Path_("rep_pieces2.obj"), "--compact", "--exact-resolve-max-pieces", "-1").Item1);
        }

        [Fact]
        public void Repair_NewResultFields_AreReported()
        {
            var (exit, r) = Run("repair", m.Overlapping, m.Path_("rep_fields.obj"), "--compact");
            Assert.Equal(0, exit);
            Assert.True(I(r["exact_resolve_rounds_used"]) >= 1);               // the exact stage ran
            Assert.Equal(0, I(r["passed_through_triangles"]));
            Assert.False(B(r["alpha_wrap_quality_improved"]));
            Assert.Null(r["alpha_wrap_min_angle"]);                            // the result is not an alpha wrap: NaN is null
            Assert.Null(r["alpha_wrap_max_angle"]);
            Assert.Null(r["alpha_wrap_share_above_170"]);
            var phases = r["phase_milliseconds"].AsObject();
            Assert.True(phases.ContainsKey("repair"));
            Assert.True(phases.ContainsKey("exact"));
            Assert.All(phases, kv => Assert.True(kv.Value.GetValue<long>() >= 0));
        }

        [Fact]
        public void Repair_ResultVolumeIoU_IsAnOptInDiagnostic_ThatChangesNoOtherField()
        {
            var (e0, off) = Run("repair", m.Overlapping, m.Path_("rep_iou_off.obj"), "--compact");
            Assert.Equal(0, e0);
            Assert.Equal("ExactResolve", S(off["result_path"]));
            Assert.Null(off["result_volume_iou"]);                              // not measured: NaN is null
            var (e1, on) = Run("repair", m.Overlapping, m.Path_("rep_iou_off.obj"), "--compact", "--measure-result-iou");
            Assert.Equal(0, e1);
            Assert.Equal("ExactResolve", S(on["result_path"]));
            Assert.InRange(D(on["result_volume_iou"]), 0.99, 1.0001);
            // every other field is the same (but the times, which vary between runs)
            foreach (var kv in off.AsObject()) {
                if (kv.Key == "result_volume_iou" || kv.Key == "phase_milliseconds" || kv.Key == "elapsed_ms")
                    continue;
                Assert.True(kv.Value?.ToJsonString() == on[kv.Key]?.ToJsonString(), kv.Key + ": " + kv.Value?.ToJsonString() + " against " + on[kv.Key]?.ToJsonString());
            }
        }

        [Fact]
        public void Repair_PassThroughCleanParts_PassesAFarCleanCubeThrough()
        {
            // two overlapping cubes and a clean cube 10 away: the far cube is passed through untouched (12 triangles)
            DMesh3 mesh = TestMeshes.CubeMesh(Vector3d.Zero);
            var editor = new MeshEditor(mesh);
            editor.AppendMesh(TestMeshes.CubeMesh(new Vector3d(1, 0, 0)));
            editor.AppendMesh(TestMeshes.CubeMesh(new Vector3d(10, 0, 0)));
            string input = m.Path_("three_cubes.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, mesh, WriteOptions.Defaults).code);
            var (e1, on) = Run("repair", input, m.Path_("three_on.obj"), "--compact");
            Assert.Equal(0, e1);
            Assert.Equal(12, I(on["passed_through_triangles"]));
            var (e2, off) = Run("repair", input, m.Path_("three_off.obj"), "--compact", "--no-passthrough-clean-parts");
            Assert.Equal(0, e2);
            Assert.Equal(0, I(off["passed_through_triangles"]));
            Assert.True(B(on["mesh"]["clean"]));
            Assert.True(B(off["mesh"]["clean"]));
        }

        // a loose triangle beside a clean cube is left out, and said so (#3824)
        [Fact]
        public void Repair_ALooseTriangle_IsLeftOutWithAWarning()
        {
            DMesh3 mesh = TestMeshes.CubeMesh(Vector3d.Zero);
            mesh.AppendTriangle(mesh.AppendVertex(new Vector3d(5, 0, 0)), mesh.AppendVertex(new Vector3d(6, 0, 0)), mesh.AppendVertex(new Vector3d(5, 1, 0)));
            string input = m.Path_("cube_and_triangle.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, mesh, WriteOptions.Defaults).code);
            var (exit, r) = Run("repair", input, m.Path_("cube_and_triangle_out.obj"), "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(12, I(r["mesh"]["triangles"]));
            Assert.Equal(1, I(r["loose_triangles_left_out"]));
            Assert.Contains("loose triangle", r["warnings"].ToJsonString());
        }

        // a clean single part is returned as it is (#1337); a set 'tolerance' asks for a change of a clean mesh, the repair runs
        [Fact]
        public void Repair_CleanSinglePart_PassesThrough_UnlessToleranceIsSet()
        {
            var (e0, r0) = Run("repair", m.Cube, m.Path_("clean_single.obj"), "--compact");
            Assert.Equal(0, e0);
            Assert.Equal("PassThrough", S(r0["result_path"]));
            Assert.Equal(12, I(r0["passed_through_triangles"]));
            var (e1, r1) = Run("repair", m.Cube, m.Path_("clean_single_tol.obj"), "--compact", "--tolerance", "1e-6");
            Assert.Equal(0, e1);
            Assert.Equal("Repair", S(r1["result_path"]));
            Assert.Equal(0, I(r1["passed_through_triangles"]));
        }

        // two clean parts too
        [Fact]
        public void Repair_TwoCleanParts_ATolerance_RunsTheRepair()
        {
            DMesh3 mesh = TestMeshes.CubeMesh(Vector3d.Zero);
            MeshEditor.Append(mesh, TestMeshes.CubeMesh(new Vector3d(5, 0, 0)));
            string input = m.Path_("two_clean_cubes.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, mesh, WriteOptions.Defaults).code);
            var (e0, r0) = Run("repair", input, m.Path_("two_clean_out.obj"), "--compact");
            Assert.Equal(0, e0);
            Assert.Equal("PassThrough", S(r0["result_path"]));
            var (e1, r1) = Run("repair", input, m.Path_("two_clean_tol.obj"), "--compact", "--tolerance", "1e-6");
            Assert.Equal(0, e1);
            Assert.Equal("Repair", S(r1["result_path"]));
            Assert.Equal(0, I(r1["passed_through_triangles"]));
            Assert.Equal(24, I(r1["mesh"]["triangles"]));
        }

        [Fact]
        public void Repair_NewOptions_AreValidated()
        {
            string[][] bad = {
                new[] { "--exact-resolve-rounds", "0" }, new[] { "--exact-resolve-rounds", "65" },
                new[] { "--exact-resolve-rounds", "-1" },
                new[] { "--wrap-relative-alpha", "0" }, new[] { "--wrap-relative-alpha", "-3" }, new[] { "--wrap-relative-alpha", "0.99" }, new[] { "--wrap-relative-alpha", "1e7" }, new[] { "--wrap-relative-alpha", "NaN" },
                new[] { "--wrap-relative-offset", "0" }, new[] { "--wrap-relative-offset", "-3" }, new[] { "--wrap-relative-offset", "0.99" }, new[] { "--wrap-relative-offset", "1e7" }, new[] { "--wrap-relative-offset", "NaN" },
                new[] { "--wrap-target-triangles", "-1" }, new[] { "--wrap-target-factor", "-1" }, new[] { "--wrap-target-factor", "NaN" },
                new[] { "--wrap-target-max-distance", "0.49" }, new[] { "--wrap-target-max-distance", "0" }, new[] { "--wrap-target-max-distance", "NaN" },
                new[] { "--separate-fraction", "0" }, new[] { "--separate-fraction", "1" }, new[] { "--separate-fraction", "NaN" }, new[] { "--separate-fraction", "-0.1" },
            };
            foreach (var a in bad) {
                string output = m.Path_("rep_bad.obj");
                var (exit, r) = Run(new[] { "repair", m.Overlapping, output, "--compact" }.Concat(a).ToArray());
                Assert.Equal(ResultCodes.ExitCode("invalid_arguments"), exit);
                Assert.Equal("invalid_arguments", S(r["code"]));
                Assert.False(File.Exists(output));
            }
        }

        [Fact]
        public void Repair_NewOptions_AcceptTheirBoundaries()
        {
            foreach (var a in new[] { new[] { "--exact-resolve-rounds", "1" }, new[] { "--exact-resolve-rounds", "64" },
                new[] { "--wrap-relative-alpha", "1" }, new[] { "--wrap-relative-alpha", "1e6" },
                new[] { "--wrap-relative-offset", "1" }, new[] { "--wrap-relative-offset", "1e6" }, new[] { "--separate-fraction", "0.999" } }) {
                var (exit, r) = Run(new[] { "repair", m.Overlapping, m.Path_("rep_ok.obj"), "--compact" }.Concat(a).ToArray());
                Assert.Equal(0, exit);
            }
        }

        [Fact]
        public void Repair_ReasonCodes_MapEveryScaleReason()
        {
            Assert.Null(Commands.ReasonCode(null));
            Assert.Null(Commands.ReasonCode(""));
            Assert.Null(Commands.ReasonCode("some other reason"));
            Assert.Equal("scale_not_finite", S(Commands.ReasonCode(MeshRobustRepair.ScaleNotFinite)));
            Assert.Equal("scale_disparity", S(Commands.ReasonCode(MeshRobustRepair.ScaleDisparity)));
            Assert.Equal("outside_range", S(Commands.ReasonCode(MeshRobustRepair.OutsideRange)));
            Assert.Equal("no_area", S(Commands.ReasonCode(MeshRobustRepair.NoArea)));
            Assert.Equal("lost_far_part", S(Commands.ReasonCode(MeshRobustRepair.LostFarPart)));
            Assert.Equal("lost_far_open_part", S(Commands.ReasonCode(MeshRobustRepair.LostFarOpenPart)));
            Assert.Equal("lost_separate_part", S(Commands.ReasonCode(MeshRobustRepair.LostSeparatePart)));
            Assert.Equal("lost_hollow_space", S(Commands.ReasonCode(MeshRobustRepair.LostHollowSpace)));
            // (a reason the stages set follows the lost-part reason)
            Assert.Equal("lost_separate_part", S(Commands.ReasonCode(MeshRobustRepair.LostSeparatePart + "; self-intersections")));
            Assert.Equal("wrap_too_coarse", S(Commands.ReasonCode(MeshRobustRepair.WrapTooCoarse)));
            // (the library appends text to a reason)
            Assert.Equal("lost_far_part", S(Commands.ReasonCode("x; " + MeshRobustRepair.LostFarPart)));
        }

        // the outer cube (half size 1) with an inner cube of half size 0.9 in the same orientation: an outward inner shell (#1566) of 73 % of the outer volume,
        // above half, so the nonzero rule refuses it as ambiguous (#2609; a smaller inner box merges)
        static DMesh3 NestedOutward()
        {
            DMesh3 outer = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1, 1, 1), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            DMesh3 inner = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1, 1, 1), new Vector3d(0.9, 0.9, 0.9)) }.Generate().MakeDMesh();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        // an open bowl (a sphere cut at z = -0.2, #1575): the alpha wrap of it is a thin shell around the surface
        static DMesh3 Bowl()
        {
            DMesh3 b = new Sphere3Generator_NormalizedCube() { Radius = 0.5, EdgeVertices = 8 }.Generate().MakeDMesh();
            foreach (int tid in b.TriangleIndices().Where(t => b.GetTriCentroid(t).z > -0.2).ToList())
                b.RemoveTriangle(tid, true);
            return b;
        }

        string Write(string name, DMesh3 mesh)
        {
            string path = m.Path_(name);
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(path, mesh, WriteOptions.Defaults).code);
            return path;
        }

        [Fact]
        public void Repair_NestedOutwardShell_HasTheNestingAmbiguousCode()
        {
            string input = Write("nested_out.obj", NestedOutward()), output = m.Path_("nested_out_result.obj");
            var (exit, r) = Run("repair", input, output, "--measure-result-iou", "true", "--compact");
            Assert.Equal("nesting_ambiguous", S(r["result_code"]));
            Assert.StartsWith(MeshRobustRepair.NestingAmbiguous, S(r["result_reason"]));
        }

        [Fact]
        public void Repair_AFilledHollowSpace_IsRefused_OrCounted()
        {
            // a hollow ball 0.02 below the face of a box, a second box crosses it: with cells of 0.8 the solidify's face runs through the ball's wall
            DMesh3 body = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, 5 * Vector3d.One), EdgeVertices = 6 }.Generate().MakeDMesh();
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 0.5, EdgeVertices = 8 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, 0, 0, 4.45);
            DMesh3 crossing = new GridBox3Generator() { Box = new Box3d(new Vector3d(5, 0, 0), Vector3d.One), EdgeVertices = 3 }.Generate().MakeDMesh();
            foreach (DMesh3 part in new[] { body, ball, crossing })
                if (MeshMeasurements.VolumeArea(part, part.TriangleIndices(), part.GetVertex).x < 0 != (part == ball))
                    part.ReverseOrientation();
            MeshEditor.Append(body, ball);
            MeshEditor.Append(body, crossing);
            string input = Write("hollow.obj", body), output = m.Path_("hollow_result.obj");
            var (exit, r) = Run("repair", input, output, "--exact-resolve", "false", "--solidify-resolution", "14", "--wrap-input", "none", "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("hollow_filled", S(r["result_code"]));
            Assert.False(System.IO.File.Exists(output));

            (exit, r) = Run("repair", input, output, "--exact-resolve", "false", "--solidify-resolution", "14", "--refuse-filled-hollows", "false", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal(1, (int)r["hollow_spaces_filled"]);
            Assert.Equal(0, (int)r["thin_hollow_spaces_filled"]);
            Assert.Equal(0, (int)r["unclear_shells_filled"]);
            Assert.Equal(0, (int)r["walls_across_bodies"]);
            Assert.Equal(0, (int)r["walls_under_a_hole"]);
            Assert.Equal(0, (int)r["lost_parts_put_back"]);
            Assert.False((bool)r["solidify_resolved"]);
            Assert.False((bool)r["hollow_spaces_put_back"]);
        }

        [Fact]
        public void Repair_ThinShellWrap_HasTheThinShellWrapCode()
        {
            // Stretch the open bowl 6x along X and use --solidify-resolution 8 (the CLI's minimum valid value) so Stage 1
            // Solidify misses the 0.3-deep cap and reaches AlphaWrap -> ThinShellWrap deliberately (since #2135, the unstretched
            // Bowl(8, -0.2) solidifies cleanly in Stage 1 even at resolution 8).
            DMesh3 bowl = Bowl();
            MeshTransforms.Scale(bowl, 6.0, 1.0, 1.0);
            string input = Write("bowl.obj", bowl), output = m.Path_("bowl_result.obj");
            var (exit, r) = Run("repair", input, output, "--wrap-relative-alpha", "50", "--wrap-relative-offset", "500", "--solidify-resolution", "8",
                "--simplify-alpha-wrap", "false", "--wrap-input", "none", "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("thin_shell_wrap", S(r["result_code"]));
            Assert.Equal(MeshRobustRepair.ThinShellWrap, S(r["result_reason"]));
        }

        /// <summary> a bowl and a solid box: at the given alpha the wrap is a skin around both, refused. With the option it is tried with a larger alpha, which keeps the solid </summary>
        [Fact]
        public void Repair_RefuseWrapMissingVolume_TriesALargerAlpha()
        {
            DMesh3 open = Bowl(), solid = TestMeshes.CubeMesh(Vector3d.Zero);
            MeshTransforms.Scale(open, 6.0, 1.0, 1.0);
            MeshTransforms.Scale(solid, 0.8);
            MeshTransforms.Translate(solid, new Vector3d(0, 0, 4));
            MeshEditor.Append(open, solid);
            string input = Write("bowl_and_box.obj", open);
            string[] options = { "--wrap-relative-alpha", "50", "--wrap-relative-offset", "500", "--solidify-resolution", "8", "--wrap-input", "none", "--compact" };
            var (exit, r) = Run(new[] { "repair", input, m.Path_("open_off.obj") }.Concat(options).ToArray());
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("thin_shell_wrap", S(r["result_code"]));
            var (exit2, r2) = Run(new[] { "repair", input, m.Path_("open_on.obj"), "--refuse-wrap-missing-volume" }.Concat(options).ToArray());
            Assert.Equal(0, exit2);
            Assert.Equal("AlphaWrap", S(r2["result_path"]));
            Assert.InRange((double)r2["wrap_missing_volume_share"], 0.001, 0.05);
        }

        // a wrap of the file as given is named (#3759). (straight from the library: the sheet takes the way of every such wrap, and the CLI has no switch for files of surfaces)
        [Fact]
        public void AWrapOfTheFileAsGiven_IsNamed()
        {
            var sheet = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(10, 1, 0), new Vector3d(0, 1, 0) })
                sheet.AppendVertex(v);
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);
            var repair = new MeshRobustRepair(sheet) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles, SimplifyAlphaWrap = false };
            Assert.True(repair.Apply(), repair.ResultReason);
            var o = new System.Text.Json.Nodes.JsonObject();
            Commands.AddLosses(o, repair);
            Assert.Equal(MeshRobustRepair.InputWrapSurfaceFile, S(o["input_wrap_reason"]));
            Assert.Contains("thickened_surface", o["result_losses"].AsArray().Select(S));
            Assert.EndsWith(MeshRobustRepair.InputWrapSurfaceFile, repair.InputWrapWarning);

            var none = new System.Text.Json.Nodes.JsonObject();
            Commands.AddLosses(none, new MeshRobustRepair(new DMesh3()));
            Assert.Null(none["input_wrap_reason"]);
            Assert.Null(none["next_step"]);
        }

        // the step that the message names works, in both commands; the default is that of the library
        [Fact]
        public void Repair_AndQa_WrapInput_GivesTheShapeThatTheMessageNames()
        {
            DMesh3 a = TestMeshes.CubeMesh(Vector3d.Zero);
            int p = a.AppendVertex(new Vector3d(0.8, 0, -1)), q = a.AppendVertex(new Vector3d(3, 0, -1)), s = a.AppendVertex(new Vector3d(3, 0, 1)), t = a.AppendVertex(new Vector3d(0.8, 0, 1));
            a.AppendTriangle(p, q, s);
            a.AppendTriangle(p, s, t);
            string input = m.Path_("fin_wrap.obj"), output = m.Path_("fin_wrap_out.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, a, WriteOptions.Defaults).code);
            var (exit, r) = Run("repair", input, output, "--wrap-input", "surface_files_and_failures", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal("AlphaWrap", S(r["result_path"]));
            Assert.NotNull(r["input_wrap_reason"]);
            Assert.Null(r["next_step"]);
            Assert.Equal(new[] { "thickened_surface" }, r["result_losses"].AsArray().Select(S));
            DMesh3 made = StandardMeshReader.ReadMesh(output);
            Assert.True(made.IsClosed());
            Assert.True(made.GetBounds().Max.x > 3, "the sheet is there");
            (_, r) = Run("qa", input, "--repair-mode", "robust", "--wrap-input", "surface_files_and_failures", "--output", m.Path_("fin_wrap_qa.obj"), "--compact");
            Assert.True(B(r["repair_actions"]["succeeded"]));
            Assert.Equal("AlphaWrap", S(r["repair_actions"]["result_path"]));

            Assert.Equal(ResultCodes.ExitCode("invalid_arguments"), Run("repair", input, output, "--wrap-input", "all", "--compact").Item1);
            foreach (string name in new[] { "repair", "qa" })
                Assert.Equal(new MeshRobustRepair(new DMesh3()).WrapInput, Commands.WrapInputOf((string)Commands.All.Single(c => c.Name == name).Params.Single(c => c.Name == "wrap_input").Default));
            Assert.Equal(System.Enum.GetValues<MeshRobustRepair.InputWraps>().OrderBy(w => w), Commands.WrapInputs.Select(Commands.WrapInputOf).OrderBy(w => w));
        }

        [Fact]
        public void Repair_EveryResultReasonOfMeshRobustRepair_HasACode()
        {
            // the next new reason constant must get a code in Commands.ReasonCode (the TargetLimit* texts are values of AlphaWrapTargetLimit and the InputWrap* texts of InputWrapReason and NextStepWrapInput of NextStep, not of ResultReason)
            var reasons = typeof(MeshRobustRepair).GetFields(System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.DeclaredOnly)
                .Where(f => f.IsLiteral && f.FieldType == typeof(string) && !f.Name.StartsWith("TargetLimit") && f.Name != nameof(MeshRobustRepair.NextStepWrapInput)
                    && f.Name != nameof(MeshRobustRepair.InputWrapSurfaceFile) && f.Name != nameof(MeshRobustRepair.InputWrapLostSurface) && f.Name != nameof(MeshRobustRepair.InputWrapFilledSpace)).ToList();
            Assert.True(reasons.Count >= 9, reasons.Count + " reason constants");
            foreach (var f in reasons)
                Assert.True(Commands.ReasonCode((string)f.GetRawConstantValue()) != null, "MeshRobustRepair." + f.Name + " has no code in Commands.ReasonCode");
            Assert.Equal("nesting_ambiguous", S(Commands.ReasonCode(MeshRobustRepair.NestingAmbiguous)));
            Assert.Equal("new_surface_needed", S(Commands.ReasonCode(MeshRobustRepair.NewSurfaceNeeded + ": " + MeshRobustRepair.LostSeparatePart)));
            Assert.Equal("hollow_filled", S(Commands.ReasonCode(MeshRobustRepair.HollowFilled)));
            Assert.Equal("inside_out_part_lost", S(Commands.ReasonCode(MeshRobustRepair.InsideOutPartLost)));
            Assert.Equal("hollow_filled", S(Commands.ReasonCode(MeshRobustRepair.HollowFilled + "; " + MeshRobustRepair.LostHollowSpace)));
            Assert.Equal("thin_shell_wrap", S(Commands.ReasonCode(MeshRobustRepair.ThinShellWrap)));
            Assert.Equal("solidify_too_coarse", S(Commands.ReasonCode(MeshRobustRepair.SolidifyTooCoarse)));
            Assert.Equal("solidify_too_coarse", S(Commands.ReasonCode(MeshRobustRepair.SolidifyTooCoarse + "; self-intersections")));
            Assert.Equal("wrap_part_not_kept", S(Commands.ReasonCode(MeshRobustRepair.WrapPartNotKept)));
            Assert.Equal("wrap_missing_volume", S(Commands.ReasonCode(MeshRobustRepair.WrapMissingVolume)));
        }

        [Fact]
        public void Repair_OutsideRange_HasItsCodeInTheErrorResult()
        {
            // a coordinate beyond 2^400 is not repaired
            DMesh3 big = TestMeshes.CubeMesh(Vector3d.Zero);
            MeshTransforms.Scale(big, 1e150, 1e150, 1e150);
            string input = m.Path_("huge.obj"), output = m.Path_("huge_out.obj");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(input, big, WriteOptions.Defaults).code);
            var (exit, r) = Run("repair", input, output, "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("outside_range", S(r["result_code"]));
            Assert.False(File.Exists(output));
        }

        [Fact]
        public void Repair_WithoutArea_IsRefusedWithItsCode()
        {
            string input = m.Path_("line.obj"), output = m.Path_("line_out.obj");
            File.WriteAllText(input, "v 0 0 0\nv 1 0 0\nv 2 0 0\nv 3 0 0\nf 1 2 3\nf 2 4 3\n");
            var (exit, r) = Run("repair", input, output, "--compact");
            Assert.Equal(ResultCodes.ExitCode("operation_failed"), exit);
            Assert.Equal("no_area", S(r["result_code"]));
            Assert.Contains("zero area", r.ToJsonString());
            Assert.False(File.Exists(output));
        }

        [Fact]
        public void Mesh2d_ReportsTheEffectiveOptionsAndTheBadTriangles()
        {
            const string geometry = "{\"points\": [[0,0],[10,0],[10,10],[0,10]]}";
            var (e1, plain) = Run("mesh2d", "--geometry", geometry, "--output", m.Path_("q1.obj"), "--min-angle", "25", "--compact");
            Assert.Equal(0, e1);
            Assert.False(B(plain["conforming"]));
            Assert.True(B(plain["resolve_crossings"]));
            Assert.Null(plain["steiner_limit"]);                                // not given: the library's default applies
            Assert.Equal(0, I(plain["peeled_hull_triangles"]));
            Assert.Equal(0.0, D(plain["peeled_hull_area"]));
            Assert.Empty(plain["bad_triangle_ids"].AsArray());
            var (e2, conf) = Run("mesh2d", "--geometry", geometry, "--output", m.Path_("q2.obj"), "--conforming", "--steiner-limit", "500", "--no-resolve-crossings", "--compact");
            Assert.Equal(0, e2);
            Assert.True(B(conf["conforming"]));
            Assert.False(B(conf["resolve_crossings"]));
            Assert.Equal(500, I(conf["steiner_limit"]));
            var (e3, cdt) = Run("mesh2d", "--geometry", geometry, "--output", m.Path_("q3.obj"), "--no-quality", "--compact");
            Assert.Equal(0, e3);
            Assert.False(B(cdt["conforming"]));
            Assert.Null(cdt["steiner_limit"]);
            Assert.Equal(0, I(cdt["peeled_hull_triangles"]));
            Assert.Equal(0.0, D(cdt["peeled_hull_area"]));
        }

        [Fact]
        public void Mesh2d_HullSliver_ReportsPeeledFieldsAndWarning()
        {
            const string geometry = "{\"points\": [[0,0],[25,0.0001],[50,0.0002],[75,0.0001],[100,0],[100,100],[0,100]], \"segments\": [[0,1],[1,2],[2,3],[3,4],[4,5],[5,6],[6,0]]}";
            string output = m.Path_("peeled.obj");
            var (exit, r) = Run("mesh2d", "--geometry", geometry, "--output", output, "--min-angle", "20", "--steiner-limit", "4000", "--compact");
            Assert.Equal(0, exit);
            Assert.False(B(r["steiner_limit_reached"]));
            Assert.True(I(r["peeled_hull_triangles"]) >= 3);
            Assert.True(Math.Abs(D(r["peeled_hull_area"]) - 0.01) <= 1e-12);
            Assert.Contains("hull slivers peeled", r["warnings"].ToJsonString(), StringComparison.OrdinalIgnoreCase);
            Assert.True(D(r["smallest_angle"]) >= 20.0 - 1e-5);
        }

        [Fact]
        public void Mesh2d_BadTriangles_AreListedByTheirIdInTheWrittenMesh()
        {
            // a 10 degree corner cannot meet a 30 degree bound: the triangles at it are bad
            const string geometry = "{\"points\": [[0,0],[10,0],[9.8481,1.7365]], \"rings\": [[0,1,2]]}";
            string output = m.Path_("bad.obj");
            var (exit, r) = Run("mesh2d", "--geometry", geometry, "--output", output, "--min-angle", "30", "--compact");
            Assert.Equal(0, exit);
            int bad = I(r["bad_triangles"]);
            Assert.True(bad > 0);
            var ids = r["bad_triangle_ids"].AsArray().Select(I).ToArray();
            Assert.Equal(Math.Min(bad, 100), ids.Length);
            DMesh3 mesh = StandardMeshReader.ReadMesh(output);
            foreach (int t in ids) {
                Assert.True(mesh.IsTriangle(t));
                Vector3d a = mesh.GetVertex(mesh.GetTriangle(t).a), b = mesh.GetVertex(mesh.GetTriangle(t).b), c = mesh.GetVertex(mesh.GetTriangle(t).c);
                double min = Math.Min(Math.Min(Vector3d.AngleD(b - a, c - a), Vector3d.AngleD(a - b, c - b)), Vector3d.AngleD(a - c, b - c));
                Assert.True(min < 30 - 1e-6, $"triangle {t} has min angle {min}");
            }
            Assert.True(I(r["diagnostics_count"]) >= 0);
        }
    }
}
