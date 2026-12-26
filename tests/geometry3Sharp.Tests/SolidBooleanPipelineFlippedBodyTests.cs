using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using Orient = g3.ExactMeshBoolean.OrientationModes;
using Repair = gs.SolidBooleanPipeline.InputRepairModes;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A closed body with flipped triangles is not an open sheet (#3930, wave T2, F01): ThickenOpenSheet made a hollow shell of it, with Success and Clean, when another
    /// input, or another part of the same mesh, was open. And the messages name the caller's input, not its place in the list that a boolean got (F12).
    /// </summary>
    public class SolidBooleanPipelineFlippedBodyTests
    {
        const double HalfThickness = 0.05;

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x0 + x1, y0 + y1, z0 + z1) / 2, new Vector3d(x1 - x0, y1 - y0, z1 - z0) / 2), NoSharedVertices = false };
            return new DMesh3(g.Generate().MakeDMesh(), false, MeshComponents.None);
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var all = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(all, p);
            return all;
        }

        static DMesh3 Flipped(DMesh3 m, params int[] triangles)
        {
            var r = new DMesh3(m);
            foreach (int t in triangles)
                r.ReverseTriOrientation(t);
            return r;
        }

        static DMesh3 Reversed(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return r;
        }

        // a horizontal plate of 2 x 1
        static DMesh3 Sheet(double x, double y, double z)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(x, y, z)), b = m.AppendVertex(new Vector3d(x + 2, y, z)), c = m.AppendVertex(new Vector3d(x + 2, y + 1, z)), d = m.AppendVertex(new Vector3d(x, y + 1, z));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        static DMesh3 Body() => Box(0, 0, 0, 2, 2, 2);
        // a body of 8 with a hollow space of 1
        static DMesh3 HollowBody(bool flip)
        {
            DMesh3 outer = Body(), hollow = Reversed(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5));
            return flip ? Join(Flipped(outer, 3), Flipped(hollow, 7)) : Join(outer, hollow);
        }

        static SolidBooleanPipeline Pipe(Ops op, Orient orientation, Repair repair, double scale, params DMesh3[] inputs)
        {
            return new SolidBooleanPipeline(inputs, op) { Orientation = orientation, InputRepair = repair, OpenSheetHalfThickness = repair == Repair.ThickenOpenSheet ? HalfThickness * scale : 0 };
        }

        static double SolidVolume(SolidBooleanPipeline p)
        {
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(SolidBooleanResultKind.Solid, p.Report.ResultKind);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            return Invariance.Volume(p.Result);
        }

        // the volume by hand: the plate of 2 x 1 x 0.1 lies half in the body where it crosses it (x from 1 to 3, inside up to 2)
        const double Plate = 2 * 1 * 2 * HalfThickness;

        public static IEnumerable<object[]> Scenes()
        {
            foreach (Orient o in new[] { Orient.AreaMajority, Orient.ByNesting }) {
                yield return new object[] { "two inputs", o, Ops.Union, new[] { Flipped(Body(), 0), Sheet(1, 0.5, 1) }, 8 + Plate / 2, new[] { 1 } };
                yield return new object[] { "the open one first", o, Ops.Union, new[] { Sheet(1, 0.5, 1), Flipped(Body(), 0, 5, 9) }, 8 + Plate / 2, new[] { 0 } };
                yield return new object[] { "difference", o, Ops.Difference, new[] { Flipped(Body(), 4), Sheet(1, 0.5, 1) }, 8 - Plate / 2, new[] { 1 } };
                yield return new object[] { "intersection", o, Ops.Intersection, new[] { Flipped(Body(), 4), Sheet(1, 0.5, 1) }, Plate / 2, new[] { 1 } };
                yield return new object[] { "hollow body", o, Ops.Union, new[] { HollowBody(true), Sheet(5, 0, 0) }, 7 + Plate, new[] { 1 } };
                yield return new object[] { "one mesh, crossing", o, Ops.Union, new[] { Join(Flipped(Body(), 0), Sheet(1, 0.5, 1)), Box(10, 0, 0, 11, 1, 1) }, 9 + Plate / 2, new[] { 0 } };
                // one mesh with both the body and the open part
                yield return new object[] { "one mesh", o, Ops.Union, new[] { Join(Flipped(Body(), 0), Sheet(5, 0, 0)), Box(10, 0, 0, 11, 1, 1) }, 9 + Plate, new[] { 0 } };
                yield return new object[] { "one mesh, hollow body", o, Ops.Union, new[] { Join(Sheet(5, 0, 0), HollowBody(true)), Box(10, 0, 0, 11, 1, 1) }, 8 + Plate, new[] { 0 } };
            }
        }

        [Theory]
        [MemberData(nameof(Scenes))]
        public void ThickenOpenSheet_KeepsABodyWithFlippedTriangles(string what, Orient orientation, Ops op, DMesh3[] given, double volume, int[] repaired)
        {
            Assert.NotNull(what);
            DMesh3 atOne = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3[] inputs = given.Select(m => Invariance.Transformed(m, s)).ToArray();
                DMesh3[] before = inputs.Select(m => new DMesh3(m)).ToArray();
                SolidBooleanPipeline p = Pipe(op, orientation, Repair.ThickenOpenSheet, s.Scale, inputs);
                for (int run = 0; run < 2; ++run) {
                    double v = SolidVolume(p) / (s.Scale * s.Scale * s.Scale);
                    // (the coordinates of the far copies in millimetres are rounded to 1e-9 / 1e-3 of the unit)
                    Assert.True(Math.Abs(v - volume) < 2e-5 * volume, s + ": volume " + v + " instead of " + volume);
                    Assert.Equal(repaired, p.Report.RepairedInputs.Select(r => r.Index));
                    Assert.False(p.Report.RepairVolumeNotConfirmed);
                }
                for (int i = 0; i < inputs.Length; ++i)
                    Assert.True(before[i].IsSameMesh(inputs[i], true));
                if (s.Name == Similarity.Identity.Name)
                    atOne = p.Result;
                else if (s.IsExact)
                    Assert.True(atOne.IsSameMesh(Invariance.Transformed(p.Result, new Similarity("back", 1 / s.Scale, Matrix3d.Identity, Vector3d.Zero)), true));
            }
        }

        [Theory]
        [InlineData(Repair.AutoRepair)]
        [InlineData(Repair.AutoRepairThenRobust)]
        public void ARepairOfTheOpenInput_LeavesTheOneWithFlippedTriangles(Repair repair)
        {
            // (a solid with one face missing beside a body with a flipped triangle: only the first is open)
            DMesh3 open = Box(5, 0, 0, 7, 2, 2);
            open.RemoveTriangle(0, false);
            SolidBooleanPipeline p = Pipe(Ops.Union, Orient.AreaMajority, repair, 1, Flipped(Body(), 0), open);
            Assert.Equal(16, SolidVolume(p), 9);
            Assert.Equal(new[] { 1 }, p.Report.RepairedInputs.Select(r => r.Index));
            Assert.Equal(new[] { 1 }, p.Report.Route.Where(s => s.Name == "InputRepair").Select(s => s.Input));
        }

        // a plate of 2 x 1 stored twice the same way round: with the same triangles, with the other diagonal, with a vertex of its own inside the second copy, bent
        static DMesh3 Twice(string how, bool turned)
        {
            var m = new DMesh3();
            for (int copy = 0; copy < 2; ++copy) {
                double bend = how.StartsWith("bent") ? 0.3 : 0;
                int a = m.AppendVertex(new Vector3d(5, 0, 0)), b = m.AppendVertex(new Vector3d(7, 0, bend)), c = m.AppendVertex(new Vector3d(7, 1, 2 * bend)), d = m.AppendVertex(new Vector3d(5, 1, bend));
                if (copy == 1 && how.EndsWith("own vertex")) {
                    int e = m.AppendVertex(new Vector3d(6.2, 0.3, 0.45 * 2 * bend));
                    m.AppendTriangle(a, b, e); m.AppendTriangle(b, c, e); m.AppendTriangle(c, d, e); m.AppendTriangle(d, a, e);
                } else if (copy == 1 && how.EndsWith("other diagonal")) {
                    m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d);
                } else {
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                }
            }
            if (turned)
                MeshTransforms.Rotate(m, new Vector3d(1, 2, 3), new Quaterniond(new Vector3d(1, 2, 3).Normalized, 40));
            return m;
        }

        // a sheet stored twice the same way round closes once one copy is turned, and then the copies cancel: it must not be gone with Success
        [Theory]
        [InlineData("same", false)]
        [InlineData("same", true)]
        [InlineData("other diagonal", false)]
        [InlineData("other diagonal", true)]
        [InlineData("own vertex", false)]
        [InlineData("own vertex", true)]
        [InlineData("bent, same", false)]
        public void ASheetStoredTwice_BesideAnotherOpenOne_IsNotTakenForAClosedBody(string how, bool turned)
        {
            DMesh3 twice = Twice(how, turned), other = Sheet(5, 5, 5), box = Box(10, 0, 0, 11, 1, 1);
            Assert.True(MeshMiteredOffset.ClosesByFoldingASheet(twice));
            NotGone(twice, other, box);
            NotGone(Join(twice, other), box);
            NotGone(Join(twice, Flipped(Body(), 0)), other, box);
        }

        [Fact]
        public void AFinStoredTwiceOnABody_IsNotGone()
        {
            DMesh3 fin = new DMesh3();
            int a = fin.AppendVertex(new Vector3d(0, 2, 2)), b = fin.AppendVertex(new Vector3d(2, 2, 2)), c = fin.AppendVertex(new Vector3d(2, 2, 3)), d = fin.AppendVertex(new Vector3d(0, 2, 3));
            fin.AppendTriangle(a, b, c);
            fin.AppendTriangle(a, c, d);
            NotGone(Join(Body(), fin, fin), Sheet(5, 5, 5), Box(10, 0, 0, 11, 1, 1));
            NotGone(Join(Body(), fin, fin, Sheet(5, 5, 5)), Box(10, 0, 0, 11, 1, 1));
        }

        static void NotGone(params DMesh3[] inputs)
        {
            foreach (Similarity s in Similarity.All()) {
                SolidBooleanPipeline p = Pipe(Ops.Union, Orient.AreaMajority, Repair.ThickenOpenSheet, s.Scale, inputs.Select(m => Invariance.Transformed(m, s)).ToArray());
                if (p.Compute()) {
                    Assert.True(p.Report.RepairVolumeNotConfirmed, s + ": volume " + Invariance.Volume(p.Result) + ", not marked");
                    Assert.Contains("1 part(s) have a sheet stored twice", string.Join(" ", p.Report.Route.Select(x => x.Change)));
                } else
                    Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            }
        }

        [Fact]
        public void ClosesByFoldingASheet_IsNoForBodies()
        {
            Assert.False(MeshMiteredOffset.ClosesByFoldingASheet(Body()));
            Assert.False(MeshMiteredOffset.ClosesByFoldingASheet(Flipped(Body(), 0)));
            Assert.False(MeshMiteredOffset.ClosesByFoldingASheet(HollowBody(true)));
            // a thin plate, and a sheet stored with both sides, which cancels as given
            Assert.False(MeshMiteredOffset.ClosesByFoldingASheet(Flipped(Box(0, 0, 0, 1, 1, 1e-5), 0)));
            Assert.False(MeshMiteredOffset.ClosesByFoldingASheet(Join(Sheet(0, 0, 0), Reversed(Sheet(0, 0, 0)), Flipped(Box(5, 0, 0, 6, 1, 1), 3))));
            Assert.False(MeshMiteredOffset.ClosesByFoldingASheet(Sheet(0, 0, 0)));
        }

        [Fact]
        public void WithByNesting_AHollowBodyCrossedByAPlateInOneMesh_IsRefused_FlippedOrNot()
        {
            // (one mesh that crosses itself: a wall that runs inward may be a hollow space or a body inside out, so nothing is guessed. With flipped triangles a wrong solid came back)
            foreach (bool flip in new[] { false, true }) {
                SolidBooleanPipeline p = Pipe(Ops.Union, Orient.ByNesting, Repair.ThickenOpenSheet, 1, Box(10, 0, 0, 11, 1, 1), Join(HollowBody(flip), Sheet(1.75, 0.5, 1)));
                Assert.False(p.Compute());
                Assert.Null(p.Result);
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.InconsistentOrientation, p.Status);
                Assert.StartsWith("input mesh 1 is closed modulo 2 but not embedded", p.Error);
                p.Orientation = Orient.AreaMajority;
                Assert.Equal(8 + Plate * 1.75 / 2, SolidVolume(p), 9);
            }
        }

        [Fact]
        public void OrientedByNesting_TurnsWhatTheNestingTurns_AndLeavesWhatItRefuses()
        {
            DMesh3 given = Join(Reversed(Body()), Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5)), before = new DMesh3(given);
            Assert.Equal(7, Invariance.Volume(ExactMeshBoolean.OrientedByNesting(given, default)), 12);
            Assert.True(before.IsSameMesh(given, true));
            DMesh3 refused = NotEmbedded(0);
            Assert.Same(refused, ExactMeshBoolean.OrientedByNesting(refused, default));
            Assert.Same(given, ExactMeshBoolean.OrientedByNesting(given, new System.Threading.CancellationToken(true)));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ABodyJoinedToAPlateAlongAnEdge_IsMarked(bool flip)
        {
            // (documented: the two are one open part and are thickened as a whole. The body is a shell then, so the result is marked)
            DMesh3 fin = new DMesh3();
            int a = fin.AppendVertex(new Vector3d(0, 2, 2)), b = fin.AppendVertex(new Vector3d(2, 2, 2)), c = fin.AppendVertex(new Vector3d(2, 2, 3)), d = fin.AppendVertex(new Vector3d(0, 2, 3));
            fin.AppendTriangle(a, b, c);
            fin.AppendTriangle(a, c, d);
            DMesh3 body = flip ? Flipped(Body(), 0) : Body();
            SolidBooleanPipeline p = Pipe(Ops.Union, Orient.AreaMajority, Repair.ThickenOpenSheet, 1, Join(body, fin), Box(10, 0, 0, 11, 1, 1));
            Assert.True(SolidVolume(p) < 8);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            Assert.Contains("encloses 1 hollow space(s)", p.Report.Route.Single(s => s.Name == "InputRepair").Change);
            // the mark belongs to its own run
            p.Inputs = new List<DMesh3> { Sheet(1, 0.5, 1), Box(10, 0, 0, 11, 1, 1) };
            Assert.Equal(1 + Plate, SolidVolume(p), 9);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            Assert.DoesNotContain("hollow", p.Report.Route.Single(s => s.Name == "InputRepair").Change);
            // also where the next run repairs in another way
            DMesh3 open = Body();
            open.RemoveTriangle(0, false);
            foreach (DMesh3 first in new[] { Join(body, fin), Join(Twice("own vertex", false), Sheet(5, 5, 5)), open }) {
                p.Inputs = new List<DMesh3> { first, Box(10, 0, 0, 11, 1, 1) };
                p.InputRepair = first == open ? Repair.AutoRepair : Repair.ThickenOpenSheet;
                p.OpenSheetHalfThickness = first == open ? 0 : HalfThickness;
                Assert.True(p.Compute(), p.Error);
            }
            Assert.Equal(9, Invariance.Volume(p.Result), 9);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            Assert.DoesNotContain("hollow", p.Report.Route.Single(s => s.Name == "InputRepair").Change);
            Assert.DoesNotContain("stored twice", p.Report.Route.Single(s => s.Name == "InputRepair").Change);
        }

        [Theory]
        [InlineData(Orient.AreaMajority, 8)]
        [InlineData(Orient.ByNesting, 7)]
        public void AWallStoredOutward_IsAHollowSpaceWithByNestingOnly_AlsoBesideAnOpenPart(Orient orientation, double body)
        {
            DMesh3 mesh = Join(Body(), Flipped(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5), 0), Sheet(5, 0, 0));
            Assert.Equal(body + Plate, SolidVolume(Pipe(Ops.Union, orientation, Repair.ThickenOpenSheet, 1, mesh)), 9);
        }

        [Fact]
        public void HollowSpacesOf_CountsTheInwardShells()
        {
            Assert.Equal(0, SolidBooleanPipeline.HollowSpacesOf(new DMesh3()));
            Assert.Equal(0, SolidBooleanPipeline.HollowSpacesOf(Join(Body(), Box(5, 0, 0, 6, 1, 1))));
            Assert.Equal(2, SolidBooleanPipeline.HollowSpacesOf(Join(HollowBody(false), Box(5, 0, 0, 6, 1, 1), Reversed(Box(5.25, 0.25, 0.25, 5.75, 0.75, 0.75)))));
        }

        // ---- the input that a message names ----

        static DMesh3 Thin() => Box(20, 0, 0, 21, 1, 1e-4);

        // two boxes that cross, and an inside-out one: closed, not embedded, and refused with ByNesting
        static DMesh3 NotEmbedded(double x) => Join(Box(x, 0, 0, x + 2, 2, 2), Box(x + 1, 1, 1, x + 3, 3, 3), Reversed(Box(x + 5, 0, 0, x + 6, 1, 1)));

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void AMessageOfTheBoolean_NamesTheCallersInput_WhereAThinOneIsLeftOut(int thinAt)
        {
            var inputs = new List<DMesh3> { Body(), Flipped(Box(10, 0, 0, 11, 1, 1), 0) };
            inputs.Insert(thinAt, Thin());
            var p = new SolidBooleanPipeline(inputs, Ops.Union) { MinThickness = 0.01, ThinInputs = SolidBooleanPipeline.ThinInputModes.TreatAsEmpty };
            Assert.False(p.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.InconsistentOrientation, p.Status);
            Assert.StartsWith("input mesh 2 is inconsistently oriented", p.Error);
            Assert.All(p.Report.Remediations, r => Assert.Equal(2, r.TargetInput));
        }

        [Fact]
        public void ARefusedSheet_IsNamedByTheCallersNumber_WhereAThinOneIsLeftOut()
        {
            var roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet };
            // a sheet whose triangles disagree, one that ends inside the body, and one that only touches it
            var sheets = new[] { Flipped(Sheet(1, 0.5, 1), 0), Sheet(1, 0.5, 1), Sheet(0, 0, 2) };
            var texts = new[] { "input 2 (a sheet)", "a free edge of sheet 2 ", "sheet 2 only touches" };
            for (int i = 0; i < sheets.Length; ++i) {
                var p = new SolidBooleanPipeline(new List<DMesh3> { Body(), Thin(), sheets[i] }, Ops.Difference) {
                    MinThickness = 0.01, ThinInputs = SolidBooleanPipeline.ThinInputModes.TreatAsEmpty, InputRoles = roles, SheetExtension = SolidBooleanPipeline.SheetExtensionModes.Off
                };
                Assert.False(p.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.SheetRefused, p.BooleanStatus);
                Assert.Contains(texts[i], p.Error);
            }
        }

        [Fact]
        public void InputNumbers_ReplaceTheIndexInEveryTextThatNamesAnInput()
        {
            string Text(Ops op, int[] numbers, DMesh3 a, DMesh3 b, bool sheet, Orient o = Orient.Refuse)
            {
                var e = new ExactMeshBoolean(new List<DMesh3> { a, b }, op) { InputNumbers = numbers, Orientation = o,
                    Roles = sheet ? new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet } : null };
                Assert.False(e.Compute());
                return e.Error;
            }
            var cases = new List<(string text, Ops op, DMesh3 a, DMesh3 b, bool sheet, Orient o)> {
                ("input mesh {0} is not closed", Ops.Union, Body(), Sheet(5, 0, 0), false, Orient.Refuse),
                ("input mesh {0} is inconsistently oriented", Ops.Union, Body(), Flipped(Body(), 0), false, Orient.Refuse),
                ("input mesh {0} is closed modulo 2 but not embedded", Ops.Union, Body(), NotEmbedded(50), false, Orient.ByNesting),
                ("input mesh {0} is closed modulo 2 but not embedded", Ops.Union, Body(), Flipped(NotEmbedded(50), 0), false, Orient.ByNesting),
                ("input {0} (a sheet): ", Ops.Difference, Body(), Flipped(Sheet(1, 0.5, 1), 0), true, Orient.Refuse),
                ("a free edge of sheet {0} lies", Ops.Difference, Body(), Sheet(1, 0.5, 1), true, Orient.Refuse),
                ("one piece of sheet {0} and", Ops.Difference, Body(), Join(Plane(0.5), Plane(1.5)), true, Orient.Refuse),
                ("part(s) of sheet {0} float", Ops.Difference, Body(), Join(Plane(0.5), Box(0.5, 0.5, 1, 1, 1, 1.5)), true, Orient.Refuse),
                ("sheet {0} only touches", Ops.Difference, Body(), Sheet(0, 0, 2), true, Orient.Refuse),
                ("not touched by sheet {0} (", Ops.Difference, Join(Body(), Box(10, 0, 0, 11, 1, 1)), Plane(0.5), true, Orient.Refuse),
            };
            foreach (var c in cases) {
                Assert.Contains(string.Format(c.text, 1), Text(c.op, null, c.a, c.b, c.sheet, c.o));
                Assert.Contains(string.Format(c.text, 7), Text(c.op, new[] { 3, 7 }, c.a, c.b, c.sheet, c.o));
            }
        }

        // a horizontal plate wider than the body
        static DMesh3 Plane(double z)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(-1, -1, z)), b = m.AppendVertex(new Vector3d(3, -1, z)), c = m.AppendVertex(new Vector3d(3, 3, z)), d = m.AppendVertex(new Vector3d(-1, 3, z));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        [Theory]
        [InlineData(4)]
        [InlineData(11)]
        public void ABatchedUnion_NamesTheCallersInput(int bad)
        {
            List<DMesh3> inputs = Enumerable.Range(0, 12).Select(i => i == bad ? NotEmbedded(50) : Box(0.7 * i, 0, 0, 0.7 * i + 1, 1, 1)).ToList();
            var p = new SolidBooleanPipeline(inputs, Ops.Union) { RepairOnRefusal = false, Orientation = Orient.ByNesting, BatchUnion = SolidBooleanPipeline.BatchUnionModes.ForceBatched };
            Assert.False(p.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.InconsistentOrientation, p.Status);
            Assert.StartsWith("input mesh " + bad + " is closed modulo 2", p.Error);
        }

        [Fact]
        public void AMergeOfABatchedUnion_SaysWhatItsNumbersMean()
        {
            // (three inputs in groups of two: the last by its place on the curve comes to the merge as it is)
            int merges = 0;
            for (int bad = 0; bad < 3; ++bad) {
                List<DMesh3> inputs = Enumerable.Range(0, 3).Select(i => i == bad ? NotEmbedded(100 * i) : Box(100 * i, 0, 0, 100 * i + 1, 1, 1)).ToList();
                var p = new SolidBooleanPipeline(inputs, Ops.Union) { RepairOnRefusal = false, Orientation = Orient.ByNesting, BatchUnion = SolidBooleanPipeline.BatchUnionModes.ForceBatched };
                Assert.False(p.Compute());
                bool merge = p.Error.StartsWith("batch merge 1 ");
                Assert.True(merge ? p.Error.Contains("input mesh 1 is input " + bad + "): input mesh 1 is closed") : p.Error.StartsWith("input mesh " + bad + " is closed"), p.Error);
                merges += merge ? 1 : 0;
            }
            Assert.InRange(merges, 1, 2);
        }

        // a hollow box whose hollow space holds a block stored with both sides: nothing says which side is solid, and no part of it counts as doubled
        static DMesh3 UnclearOnly()
        {
            DMesh3 block = Box(1, 1, 1, 3, 3, 3);
            return Join(Box(0, 0, 0, 4, 4, 4), Reversed(block), block, Reversed(block));
        }

        [Fact]
        public void DoubledPartsRefuse_NamesAnInputThatHasSuchAPart()
        {
            DMesh3 block = Box(10, 0, 0, 12, 2, 2), doubled = Join(block, Reversed(block));
            var p = new SolidBooleanPipeline(new List<DMesh3> { UnclearOnly(), doubled }, Ops.Union) { DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Refuse };
            for (int run = 0; run < 2; ++run) {
                Assert.False(run == 0 ? p.Compute() : p.Diagnose());
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.DoubledInput, p.Status);
                Assert.Equal(0, p.Report.DoubledInputs[0].Parts);
                Assert.StartsWith("input 1 has 1 part(s)", p.Error);
                Assert.DoesNotContain("more input(s)", p.Error);
                SolidBooleanRemediation r = p.Report.Remediations.Single(x => x.TargetInput == 1);
                Assert.Equal(1, r.Metrics["parts"]);
            }
        }

        [Fact]
        public void DoubledPartsRefuse_ComesAfterCoordinatesThatAreNotFinite_AndWrongOptions()
        {
            DMesh3 block = Box(10, 0, 0, 12, 2, 2), doubled = Join(block, Reversed(block)), broken = Body();
            broken.SetVertex(3, new Vector3d(double.NaN, 0, 0));
            var p = new SolidBooleanPipeline(new List<DMesh3> { doubled, broken }, Ops.Union) { DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Refuse };
            Assert.False(p.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.InvalidInput, p.Status);
            Assert.Equal("input 1 has a non-finite coordinate at vertex 3", p.Error);
            Assert.Contains(p.Report.Remediations, r => r.TargetInput == 1);
            p = new SolidBooleanPipeline(new List<DMesh3> { doubled, Body() }, Ops.Union) { DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Refuse, MinThickness = -1 };
            Assert.False(p.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.InvalidInput, p.Status);
            p.MinThickness = 0;
            Assert.False(p.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.DoubledInput, p.Status);
        }

        [Fact]
        public void AStatedSheetThatWasRefused_IsNotCalledTheOpenTool()
        {
            DMesh3 open = Box(0.5, 0.25, 0.25, 1, 0.75, 0.75);
            open.RemoveTriangle(0, false);
            var p = new SolidBooleanPipeline(new List<DMesh3> { Body(), Sheet(1, 0.5, 1), open }, Ops.Difference) {
                InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet }, SheetExtension = SolidBooleanPipeline.SheetExtensionModes.Off
            };
            Assert.False(p.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            Assert.Contains("(a sheet stated in InputRoles was refused first: RimInsideWorkpiece: a free edge of sheet 1 ", p.Error);
            Assert.DoesNotContain("the open tool was tried", p.Error);
        }
    }
}
