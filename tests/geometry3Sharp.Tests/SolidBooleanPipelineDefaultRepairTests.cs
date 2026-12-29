using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using PS = gs.SolidBooleanPipeline.PipelineStatus;

namespace geometry3Sharp.Tests
{
    /// <summary> What SolidBooleanPipeline does with defective inputs when no option is set (#1786, owner decision 2026-12-25): it repairs them exactly, and refuses what it cannot confirm </summary>
    public class SolidBooleanPipelineDefaultRepairTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();

        // [0, 4]^3 and [1, 3] x [1, 3] x [2, 6]: union 72, intersection 8, difference 56
        static DMesh3 Workpiece() => Box(0, 0, 0, 4, 4, 4);
        static DMesh3 Tool() => Box(1, 1, 2, 3, 3, 6);
        static double Expected(Ops op) => op == Ops.Union ? 72 : op == Ops.Intersection ? 8 : 56;

        static DMesh3 Defective(DMesh3 m, string defect)
        {
            switch (defect) {
                case "missing": m.RemoveTriangle(0); break;
                case "flipped": m.ReverseTriOrientation(0); break;
                case "inside-out": m.ReverseOrientation(); break;
                case "inside-out part":     // (a second box beside it)
                    DMesh3 part = Box(20, 20, 20, 21, 21, 21);
                    part.ReverseOrientation();
                    MeshEditor.Append(m, part);
                    break;
                default: throw new ArgumentException(defect);
            }
            return m;
        }

        static void AssertSolid(DMesh3 m, double volume, double tolerance)
        {
            Assert.True(Invariance.AllFinite(m));
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.InRange(Invariance.Volume(m), volume - tolerance, volume + tolerance);
        }

        public static IEnumerable<object[]> Cases()
            => from d in new[] { "missing", "flipped", "inside-out", "inside-out part" } from op in new[] { Ops.Union, Ops.Intersection, Ops.Difference } select new object[] { d, op };

        [Theory]
        [MemberData(nameof(Cases))]
        public void ADefectiveSolid_IsAnswered_InEveryFrame_AndRefusedWithTheSwitchOff(string defect, Ops op)
        {
            DMesh3 a = Defective(Workpiece(), defect), b = Tool();
            double volume = Expected(op) + (defect == "inside-out part" && op != Ops.Intersection ? 1 : 0);
            DMesh3 first = null;
            foreach (Similarity s in Similarity.All()) {
                var p = new SolidBooleanPipeline(Invariance.Transformed(a, s), Invariance.Transformed(b, s), op);
                DMesh3 last = null;
                for (int run = 0; run < 2; ++run) {
                    Assert.True(p.Compute(), s.Name + ": " + p.Error);
                    DMesh3 back = Invariance.MappedBack(p.Result, s);
                    AssertSolid(back, volume, s.IsExact ? 1e-9 : 1e-4);
                    // the report says what was done
                    if (defect == "inside-out part")
                        Assert.Equal(1, Assert.Single(p.Report.TurnedInputs).Parts);
                    else
                        Assert.Equal(0, Assert.Single(p.Report.RepairedInputs).Index);
                    Assert.False(p.Report.RepairVolumeNotConfirmed);
                    if (last != null)
                        Assert.Equal("", Invariance.Difference(last, p.Result));
                    last = p.Result;
                    first = first ?? back;
                    if (s.IsExact)
                        Assert.Equal("", Invariance.GeometricDifference(back, first));
                }
                p.RepairOnRefusal = false;
                Assert.False(p.Compute());
                Assert.True(p.Status == PS.OpenInput || p.Status == PS.InconsistentOrientation || p.Status == PS.InsideOutInput, s.Name + ": " + p.Status);
                Assert.True(p.Result == null && p.Report.RepairedInputs.Count == 0 && p.Report.TurnedInputs.Count == 0);
            }
        }

        // a box without its lid and one more wall: what was there nobody knows
        [Fact]
        public void AWideOpenInput_IsRefused_WithTheFirstRefusal_AndTheReasonInTheRoute()
        {
            DMesh3 open = Tool();
            foreach (int t in open.TriangleIndices().Where(t => open.GetTriNormal(t).z > 0.5 || Math.Abs(open.GetTriNormal(t).x) > 0.5).ToArray())
                open.RemoveTriangle(t);
            var p = new SolidBooleanPipeline(Workpiece(), open, Ops.Union);
            Assert.False(p.Compute());
            var off = new SolidBooleanPipeline(Workpiece(), open, Ops.Union) { RepairOnRefusal = false };
            Assert.False(off.Compute());
            Assert.Equal(off.Status, p.Status);
            Assert.StartsWith(off.Error.TrimEnd(), p.Error);
            Assert.True(p.Result == null && p.Report.RepairResultRefused && p.Report.RepairedInputs.Count == 0);
            Assert.Contains("wide open", p.Report.Route.Last().Change);
            // the caller who wants it anyway gets a guess, marked (here one that lacks 6 of 72: the openings are not closed by the planes that were there)
            p.RepairOnRefusalRefuseNotConfirmed = false;
            p.RepairOnRefusalNewSurface = true;
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.Report.RepairVolumeNotConfirmed && !p.Report.RepairResultRefused);
            Assert.True(p.Result.IsClosed() && Invariance.AllFinite(p.Result));
        }

        // The tool is wide open and no surface by its own triangles, so no repair of the workpiece can help: it is not repaired (web models: up to 65 s before the same refusal)
        [Theory]
        [InlineData("fin", "NotSurface", false)] [InlineData("flipped", "OrientationInconsistent", false)] [InlineData("fin", "NotSurface", true)] [InlineData("flipped", "OrientationInconsistent", true)]
        public void AWideOpenToolThatIsNoSurface_IsRefused_BeforeTheWorkpieceIsRepaired(string defect, string reason, bool mayBeClosed)
        {
            // (may be closed: OpenShare between the two limits. Then the caller gets a marked result without RepairOnRefusalRefuseNotConfirmed, above both never)
            DMesh3 tool = mayBeClosed ? WithoutASideAndAHalf(Tool()) : WideOpen(Tool());
            if (defect == "fin")
                AddFin(tool);
            else
                tool.ReverseTriOrientation(tool.TriangleIndices().First());
            Assert.InRange(SolidBooleanPipeline.OpenShare(tool), mayBeClosed ? 0.26 : 0.46, mayBeClosed ? 0.45 : 2);
            foreach (Similarity s in Similarity.All()) {
                int repairs = 0;
                var p = new SolidBooleanPipeline(Invariance.Transformed(Defective(Workpiece(), "missing"), s), Invariance.Transformed(tool, s), Ops.Difference) { RobustRepairSetupForTests = r => ++repairs };
                for (int run = 0; run < 2; ++run) {
                    Assert.False(p.Compute());
                    Assert.Equal(PS.OpenInput, p.Status);
                    Assert.True(p.Result == null && p.Report.RepairResultRefused == mayBeClosed && p.Report.RepairedInputs.Count == 0);
                    Assert.Contains("no cutting surface either (" + reason, p.Report.Route.Last().Change);
                    Assert.Equal(mayBeClosed, p.Report.Route.Last().Change.Contains("RepairOnRefusalRefuseNotConfirmed"));
                    Assert.Equal(0, repairs);
                }
                // reuse: a wide open tool that is a surface in its place, then a closed one, and nothing of the refusal stays
                foreach ((DMesh3 other, double volume) in new[] { (Cut(), 48.0), (Tool(), 56.0) }) {
                    p.Inputs[1] = Invariance.Transformed(other, s);
                    Assert.True(p.Compute(), p.Error);
                    Assert.Equal(volume, Invariance.Volume(p.Result) / (s.Scale * s.Scale * s.Scale), 1e-3);
                }
                Assert.True(repairs > 0);
            }
        }

        // ... but where InputRepair may close the tool, the workpiece is repaired as before
        [Fact]
        public void AWideOpenToolThatIsNoSurface_DoesNotStopTheRepair_WhereInputRepairMayCloseIt()
        {
            DMesh3 tool = WideOpen(Tool());
            tool.ReverseTriOrientation(tool.TriangleIndices().First());
            int repairs = 0;
            var p = new SolidBooleanPipeline(Defective(Workpiece(), "missing"), tool, Ops.Difference) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair, RobustRepairSetupForTests = r => ++repairs };
            p.Compute();
            Assert.True(repairs > 0);
            Assert.DoesNotContain(p.Report.Route, r => r.Change.Contains("no cutting surface either"));
        }

        // ... and a wide open tool that is a surface still cuts the repaired workpiece
        [Fact]
        public void AWideOpenToolThatIsASurface_CutsTheRepairedWorkpiece()
        {
            var p = new SolidBooleanPipeline(Defective(Workpiece(), "missing"), Cut(), Ops.Difference);
            Assert.True(p.Compute(), p.Error);
            AssertSolid(p.Result, 48, 1e-9);
        }

        // ... and a solid with a small hole is closed as before, also where one of its triangles is turned
        [Fact]
        public void AToolWithASmallHole_ThatIsNoSurface_IsStillRepaired()
        {
            var p = new SolidBooleanPipeline(Defective(Workpiece(), "missing"), SmallHole(), Ops.Difference);
            Assert.True(p.Compute(), p.Error);
            AssertSolid(p.Result, 56, 1e-9);
        }

        // ... and beside a cutting surface (z = 1), a second tool that is no surface but a solid with a small hole
        [Fact]
        public void ACuttingSurface_BesideAToolWithASmallHole_ThatIsNoSurface_StillCuts()
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { Defective(Workpiece(), "missing"), Cut(), SmallHole() }, Ops.Difference);
            Assert.True(p.Compute(), p.Error);
            // (above the plane 48, and the second tool takes 2 x 2 x 2 of it)
            AssertSolid(p.Result, 40, 1e-9);
        }

        // the plane z = 1 across the workpiece
        static DMesh3 Cut()
        {
            var cut = new DMesh3();
            int a = cut.AppendVertex(new Vector3d(-1, -1, 1)), b = cut.AppendVertex(new Vector3d(5, -1, 1)), c = cut.AppendVertex(new Vector3d(5, 5, 1)), d = cut.AppendVertex(new Vector3d(-1, 5, 1));
            cut.AppendTriangle(a, b, c);
            cut.AppendTriangle(a, c, d);
            return cut;
        }

        // the tool with one of 300 triangles missing and one turned
        static DMesh3 SmallHole()
        {
            DMesh3 tool = new GridBox3Generator { Box = new Box3d(new Vector3d(2, 2, 4), new Vector3d(1, 1, 2)), EdgeVertices = 6, NoSharedVertices = false }.Generate().MakeDMesh();
            tool = new DMesh3(tool, true, false, false, false);
            tool.RemoveTriangle(0);
            tool.ReverseTriOrientation(tool.TriangleIndices().Last());
            return tool;
        }

        static DMesh3 WithoutASideAndAHalf(DMesh3 m)
        {
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriNormal(t).x > 0.5).Append(m.TriangleIndices().First(t => m.GetTriNormal(t).z > 0.5)).ToArray())
                m.RemoveTriangle(t);
            return m;
        }

        static DMesh3 WideOpen(DMesh3 m)
        {
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriNormal(t).z > 0.5 || Math.Abs(m.GetTriNormal(t).x) > 0.5).ToArray())
                m.RemoveTriangle(t);
            return m;
        }

        // a third triangle at an inner edge (by position: vertices of its own)
        static void AddFin(DMesh3 m)
        {
            int e = m.EdgeIndices().First(k => !m.IsBoundaryEdge(k));
            Index2i v = m.GetEdgeV(e);
            Vector3d p = m.GetVertex(v.a), q = m.GetVertex(v.b);
            m.AppendTriangle(m.AppendVertex(p), m.AppendVertex(q), m.AppendVertex(0.5 * (p + q) + new Vector3d(0.3, 0.2, 0.1)));
        }

        // a repair that loses a part of the solid: its result is not returned as an answer, but handed over
        [Fact]
        public void AResultThatIsNotConfirmed_IsRefused_ButHandedOver()
        {
            var p = new SolidBooleanPipeline(Workpiece(), Defective(Tool(), "missing"), Ops.Union) {
                RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 11) { r.PassThroughCleanParts = false; r.MinVolumeIoU = 0; r.RepairF = m => Box(1, 1, 2, 3, 3, 5); } }
            };
            Assert.False(p.Compute());
            Assert.Equal(PS.OpenInput, p.Status);
            Assert.True(p.Result == null && p.Report.RepairResultRefused);
            AssertSolid(p.Report.UnconfirmedResult, 68, 1e-9);
        }

        // sound inputs: the run is the one without the option, bit for bit, and nothing is repaired or turned. A hollow space stays one
        [Fact]
        public void SoundInputs_GiveTheSameRun_BitForBit()
        {
            DMesh3 hollow = Workpiece(), wall = Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5);
            wall.ReverseOrientation();
            MeshEditor.Append(hollow, wall);
            foreach (DMesh3 a in new[] { Workpiece(), hollow })
                foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                    var on = new SolidBooleanPipeline(a, Tool(), op) { RobustRepairSetupForTests = r => throw new InvalidOperationException("repaired") };
                    var off = new SolidBooleanPipeline(a, Tool(), op) { RepairOnRefusal = false };
                    Assert.True(on.Compute(), on.Error);
                    Assert.True(off.Compute(), off.Error);
                    Assert.Equal("", Invariance.Difference(off.Result, on.Result));
                    Assert.True(on.Report.Route.Count == 0 && on.Report.TurnedInputs.Count == 0 && !on.Report.RepairVolumeNotConfirmed);
                    AssertSolid(on.Result, Expected(op) - (a == hollow && op != Ops.Intersection ? 1 : 0), 1e-9);
                }
        }

        // an open cutting surface that ends in the workpiece is no solid with holes: it is not closed, the refusal stays
        [Fact]
        public void AnOpenCuttingSurface_StaysRefused()
        {
            var sheet = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(-1, -1, 2), new Vector3d(2, -1, 2), new Vector3d(2, 5, 2), new Vector3d(-1, 5, 2) })
                sheet.AppendVertex(v);
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);
            var p = new SolidBooleanPipeline(Workpiece(), sheet, Ops.Difference);
            Assert.False(p.Compute());
            Assert.True(p.Status == PS.OpenInput && p.Result == null && p.Report.RepairedInputs.Count == 0, p.Status + " " + p.Error);
        }

        // the plane cut has refusals of its own
        [Theory]
        [InlineData("missing", SolidPlaneCut.CutStatus.OpenInput)]
        [InlineData("inside-out part", SolidPlaneCut.CutStatus.InconsistentOrientation)]
        public void ThePlaneCut_KeepsItsRefusal(string defect, SolidPlaneCut.CutStatus expected)
        {
            var cut = new SolidPlaneCut(Defective(Workpiece(), defect), new Vector3d(0, 0, 1.3), Vector3d.AxisZ);
            Assert.False(cut.Compute());
            Assert.Equal(expected, cut.Status);
        }

        // a thin inside-out leftover is dropped only from a closed file. In an open one it stays in the result, and the report says that it was turned
        [Fact]
        public void AThinLeftover_InAnOpenFile_IsReportedAsTurned()
        {
            DMesh3 a = SolidBooleanPipelineThinInsideOutTests.BoxWithLens(SolidBooleanPipelineThinInsideOutTests.Outside, SolidBooleanPipelineThinInsideOutTests.ThinLift);
            a.RemoveTriangle(a.TriangleIndices().First(t => a.GetTriNormal(t).z > 0.5 && a.GetTriCentroid(t).z > 0.9));
            var p = new SolidBooleanPipeline(a, SolidBooleanPipelineThinInsideOutTests.Other(), Ops.Intersection);
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(1, Assert.Single(p.Report.TurnedInputs).Parts);
            Assert.Empty(p.Report.DroppedInsideOutComponents);
            Assert.Equal(0.5 + 0.25 * SolidBooleanPipelineThinInsideOutTests.ThinLift / 3, Invariance.Volume(p.Result), 12);
        }

        // a paper-thin inside-out leftover stored several times, or as loose triangles, is no closed component. It is dropped too, and not turned: that would add a sliver to a right result
        [Theory]
        [InlineData(1, 1e-9, false)] [InlineData(2, 1e-9, false)] [InlineData(3, 1e-9, false)] [InlineData(2, 1e-6, false)] [InlineData(1, 1e-9, true)] [InlineData(2, 1e-9, true)]
        public void AThinLeftoverStoredSeveralTimes_IsNotTurned(int copies, double thickness, bool loose)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 leftover = Box(3.3, 0.3, 0.3, 3.3 + thickness, 0.7, 0.7);
                leftover.ReverseOrientation();
                DMesh3 a = Box(0, 0, 0, 2, 2, 2);
                for (int i = 0; i < copies; ++i)
                    if (loose)
                        foreach (Index3i t in leftover.Triangles())
                            a.AppendTriangle(a.AppendVertex(leftover.GetVertex(t.a)), a.AppendVertex(leftover.GetVertex(t.b)), a.AppendVertex(leftover.GetVertex(t.c)));
                    else
                        MeshEditor.Append(a, leftover);
                a = Invariance.Transformed(a, s);
                foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                    var p = new SolidBooleanPipeline(a, Invariance.Transformed(Box(1, 1, 1, 3, 3, 3), s), op);
                    Assert.True(p.Compute(), s + " " + p.Status + " " + p.Error);
                    Assert.Empty(p.Report.TurnedInputs);
                    Assert.Single(MeshConnectedComponents.Separate(p.Result));
                    AssertSolid(p.Result, (op == Ops.Union ? 15 : 7) * Math.Pow(s.Scale, 3), 1e-6 * Math.Pow(s.Scale, 3) + 200 * s.Resolution(3) * Math.Pow(s.Scale, 3));
                }
            }
        }

        // a leftover that would be neither (it comes out of the solid) does not keep a real inside-out part from being turned
        [Fact]
        public void AThinLeftoverThroughTheSurface_DoesNotKeepAnotherPartFromBeingTurned()
        {
            DMesh3 leftover = Box(1.5, 0.3, 0.3, 2.5, 0.7, 0.3 + 1e-6), part = Box(20, 20, 20, 21, 21, 21), a = Box(0, 0, 0, 2, 2, 2);
            leftover.ReverseOrientation();
            part.ReverseOrientation();
            MeshEditor.Append(a, leftover);
            MeshEditor.Append(a, part);
            var p = new SolidBooleanPipeline(a, Box(1, 1, 1, 3, 3, 3), Ops.Union);
            Assert.True(p.Compute(), p.Status + " " + p.Error);
            Assert.Equal(1, Assert.Single(p.Report.TurnedInputs).Parts);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            AssertSolid(p.Result, 16, 1e-9);
        }

        // an open input keeps everything: there the rest says nothing about where a part lies
        [Fact]
        public void AnInputThatIsNoSolid_KeepsItsLeftovers()
        {
            DMesh3 a = Box(0, 0, 0, 2, 2, 2), leftover = Box(3.3, 0.3, 0.3, 3.3 + 1e-9, 0.7, 0.7);
            foreach (Index3i t in leftover.Triangles())
                a.AppendTriangle(a.AppendVertex(leftover.GetVertex(t.a)), a.AppendVertex(leftover.GetVertex(t.c)), a.AppendVertex(leftover.GetVertex(t.b)));
            var given = new List<DMesh3> { a };
            var dropped = new List<SolidBooleanDroppedComponent>();
            Assert.Same(given, SolidBooleanPipeline.DropThinInsideOut(given, new[] { false }, dropped));
            Assert.Empty(dropped);
            Assert.NotSame(given, SolidBooleanPipeline.DropThinInsideOut(given, new[] { true }, dropped));
            Assert.Equal(12, Assert.Single(dropped).Triangles);
        }

        // the same shape 100 times as thick is a part that was meant, also where it is stored twice
        [Theory]
        [InlineData(1)] [InlineData(2)]
        public void APlateThatIsNotPaperThin_IsTurned_AlsoStoredTwice(int copies)
        {
            DMesh3 plate = Box(3.3, 0.3, 0.3, 3.31, 0.7, 0.7);
            plate.ReverseOrientation();
            DMesh3 a = Box(0, 0, 0, 2, 2, 2);
            for (int i = 0; i < copies; ++i)
                MeshEditor.Append(a, plate);
            var p = new SolidBooleanPipeline(a, Box(1, 1, 1, 3, 3, 3), Ops.Union);
            Assert.True(p.Compute(), p.Status + " " + p.Error);
            Assert.Single(p.Report.TurnedInputs);
            AssertSolid(p.Result, 15 + 0.01 * 0.16, 1e-9);
        }

        // a hollow stored more often than the solid around it: it may not be filled without a word
        [Theory]
        [InlineData(2, 3)] [InlineData(3, 5)]
        public void AHollowStoredMoreOftenThanItsSolid_IsNotFilledWithoutAWord(int solid, int wall)
        {
            var a = new DMesh3();
            for (int i = 0; i < solid; ++i)
                MeshEditor.Append(a, Box(0, 0, 0, 6, 6, 6));
            DMesh3 hollow = Box(2, 2, 2, 4, 4, 4);
            hollow.ReverseOrientation();
            for (int i = 0; i < wall; ++i)
                MeshEditor.Append(a, hollow);
            var p = new SolidBooleanPipeline(a, Box(10, 0, 0, 11, 1, 1), Ops.Union);
            Assert.False(p.Compute());
            Assert.True(p.Result == null && p.Report.RepairResultRefused);
            Assert.Equal(217, Invariance.Volume(p.Report.UnconfirmedResult), 9);
        }

        // only what is inside out is a leftover: a thin plate that faces out stays, also stored twice with the copy as loose triangles
        [Fact]
        public void AThinPlateThatFacesOut_StoredTwice_IsKept()
        {
            DMesh3 box(Vector3d a, Vector3d b) => DegenerateFamilies.Box(a, b);
            DMesh3 m = box(Vector3d.Zero, 2 * Vector3d.One), plate = box(new Vector3d(3, 0.3, 0.3), new Vector3d(3 + 1e-6, 0.7, 0.7));
            MeshEditor.Append(m, plate);
            foreach (Index3i t in plate.Triangles())
                m.AppendTriangle(m.AppendVertex(plate.GetVertex(t.a)), m.AppendVertex(plate.GetVertex(t.b)), m.AppendVertex(plate.GetVertex(t.c)));
            foreach (bool repair in new[] { false, true }) {
                var p = new SolidBooleanPipeline(m, box(Vector3d.One, 3 * Vector3d.One), ExactMeshBoolean.Operations.Union) { RepairOnRefusal = repair };
                Assert.True(p.Compute(), p.Error);
                Assert.Empty(p.Report.DroppedInsideOutComponents);
                Assert.Equal(48, p.Result.TriangleCount);
            }
        }
    }
}
