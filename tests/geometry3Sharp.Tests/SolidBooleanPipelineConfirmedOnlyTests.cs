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
    /// <summary> RepairOnRefusal with the exact repair only (RepairOnRefusalNewSurface) and without results that the inputs as given do not confirm (RepairOnRefusalRefuseNotConfirmed) (#1786) </summary>
    public class SolidBooleanPipelineConfirmedOnlyTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();
        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Workpiece() => Box(0, 0, 0, 4, 4, 4);
        static DMesh3 Tool() => Box(1, 1, 2, 3, 3, 6);
        // the mesh without its first most triangles whose normal drop selects
        static DMesh3 Without(DMesh3 m, Func<Vector3d, bool> drop, int most = int.MaxValue)
        {
            foreach (int t in m.TriangleIndices().Where(t => drop(m.GetTriNormal(t))).Take(most).ToArray())
                m.RemoveTriangle(t);
            return m;
        }
        static DMesh3 Holed(DMesh3 m) => Without(m, n => n.z > 0.5, 1);

        // an open bowl that the exact stages refuse and the solidify closes (a coarse grid: a test takes a second)
        static DMesh3 Bowl() => RobustRepairHollowWrapTests.Bowl(8, 0.1);
        static void Coarse(MeshRobustRepair r) { r.SolidifyResolution = 80; r.SimplifyAlphaWrap = false; r.WrapRelativeAlpha = 50; r.WrapRelativeOffset = 500; }

        static SolidBooleanPipeline Run(DMesh3 a, DMesh3 b, Ops op, bool newSurface, bool refuse, SolidBooleanRepairCache cache = null, Action<MeshRobustRepair> setup = null)
        {
            var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = newSurface, RepairOnRefusalRefuseNotConfirmed = refuse, RepairOnRefusalCache = cache,
                RepairOnRefusalMarkOpenShare = 10, RepairOnRefusalMaxOpenShare = 10, RobustRepairSetupForTests = setup ?? Coarse };
            p.Compute();
            return p;
        }

        static string Route(SolidBooleanPipeline p) => string.Join(" | ", p.Report.Route.Select(s => s.Name + ": " + s.Change));

        static void Same(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexIndices().Select(a.GetVertex), b.VertexIndices().Select(b.GetVertex));
            Assert.Equal(a.TriangleIndices().Select(a.GetTriangle), b.TriangleIndices().Select(b.GetTriangle));
        }

        // the first refusal, as without RepairOnRefusal
        static void Refused(SolidBooleanPipeline p, bool byMark)
        {
            var off = new SolidBooleanPipeline(p.Inputs[0], p.Inputs[1], p.Operation) { RepairOnRefusal = false };
            Assert.False(off.Compute());
            Assert.Equal(off.Status, p.Status);
            Assert.StartsWith(off.Error.TrimEnd(), p.Error);
            Assert.Null(p.Result);
            Assert.Empty(p.Report.RepairedInputs);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            Assert.Equal(byMark, p.Report.RepairResultRefused);
        }

        [Fact]
        public void TheRepairWithoutANewSurface_RefusesWithItsReason_AndIsTheSameWhereItNeedsNone()
        {
            var with = new MeshRobustRepair(Bowl());
            Coarse(with);
            Assert.True(with.Apply(), with.ResultReason);
            Assert.True(with.UsedSolidify);
            var without = new MeshRobustRepair(Bowl()) { NewSurfaceFallback = false };
            Coarse(without);
            for (int i = 0; i < 2; ++i) {
                without.Mesh = Bowl();
                Assert.False(without.Apply());
                Assert.StartsWith(MeshRobustRepair.NewSurfaceNeeded + ": ", without.ResultReason);
                Assert.Equal(MeshRobustRepair.ResultPaths.None, without.ResultPath);
                Assert.True(without.Solidify == null && without.AlphaWrap == null && !without.UsedSolidify && !without.UsedAlphaWrap);
            }
            // a hole that the exact stages close, two boxes through each other
            foreach (DMesh3 m in new[] { Holed(Tool()), Join(Workpiece(), Tool()) }) {
                MeshRobustRepair a = new MeshRobustRepair(new DMesh3(m)), b = new MeshRobustRepair(new DMesh3(m)) { NewSurfaceFallback = false };
                Assert.True(a.Apply() && b.Apply(), a.ResultReason + b.ResultReason);
                Assert.Equal((a.ResultPath, a.ResultReason), (b.ResultPath, b.ResultReason));
                Same(a.Mesh, b.Mesh);
            }
            // (no triangle: not for want of a new surface)
            without.Mesh = new DMesh3();
            without.Apply();
            Assert.DoesNotContain(MeshRobustRepair.NewSurfaceNeeded, without.ResultReason);
        }

        [Fact]
        public void AnInputThatNeedsANewSurface_IsRefused_InEveryFrame()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 bowl = Invariance.Transformed(Bowl(), s), box = Invariance.Transformed(Box(-0.1, -0.3, -0.6, 0.5, 0.3, 0), s);
                SolidBooleanPipeline p = Run(bowl, box, Ops.Union, false, false);
                Refused(p, false);
                Assert.Contains(MeshRobustRepair.NewSurfaceNeeded, Route(p));
            }
            SolidBooleanPipeline on = Run(Bowl(), Box(-0.1, -0.3, -0.6, 0.5, 0.3, 0), Ops.Union, true, false);
            Assert.True(on.Status == PS.Success, on.Error + Route(on));
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, Assert.Single(on.Report.RepairedInputs).RepairPath);
        }

        [Fact]
        public void AConfirmedResult_IsTheSameWithBothOptions_InEveryFrame()
        {
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference })
                foreach (Similarity s in Similarity.All()) {
                    DMesh3 a = Invariance.Transformed(Holed(Workpiece()), s), b = Invariance.Transformed(Tool(), s);
                    SolidBooleanPipeline plain = Run(a, b, op, true, false), strict = Run(a, b, op, false, true);
                    Assert.True(strict.Status == PS.Success, strict.Error + Route(strict));
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(strict.Result));
                    double v = op == Ops.Union ? 72 : op == Ops.Intersection ? 8 : 56;
                    Assert.Equal(1, Invariance.Volume(strict.Result) / (v * s.Scale * s.Scale * s.Scale), 1e-6);
                    Assert.False(strict.Report.RepairVolumeNotConfirmed || strict.Report.RepairResultRefused);
                    Same(plain.Result, strict.Result);
                    if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                        Same(Invariance.Transformed(Run(Holed(Workpiece()), Tool(), op, false, true).Result, s), strict.Result);
                }
        }

        [Fact]
        public void AResultThatDiffersFromTheInputs_IsRefused_NotOnlyMarked()
        {
            // the repair of the test gives a tool that is 0.5 shorter
            Action<MeshRobustRepair> loses = r => { if (r.Mesh.TriangleCount == 11) { r.RepairF = m => Box(1, 1, 2, 3, 3, 5.5); r.MinVolumeIoU = 0; r.PassThroughCleanParts = false; } };
            SolidBooleanPipeline marked = Run(Workpiece(), Holed(Tool()), Ops.Union, true, false, null, loses);
            Assert.True(marked.Status == PS.Success && marked.Report.RepairVolumeNotConfirmed && !marked.Report.RepairResultRefused);
            SolidBooleanPipeline p = Run(Workpiece(), Holed(Tool()), Ops.Union, true, true, null, loses);
            Refused(p, true);
            Assert.Contains("of the solid is on the wrong side", Route(p));
            // reuse: the limit is the caller's, and nothing of the refused run stays
            p.RepairOnRefusalMaxResultError = 0.1;
            Assert.True(p.Compute());
            Assert.False(p.Report.RepairResultRefused);
            p.RepairOnRefusalMaxResultError = 0.01;
            Assert.False(p.Compute());
            Refused(p, true);
            p.Inputs[1] = Tool();
            Assert.True(p.Compute());
            Assert.False(p.Report.RepairResultRefused);
        }

        [Fact]
        public void WideOpenInputsAndLooseSheets_AreRefused_WithTheReason()
        {
            // (the default limits of the openness; no top and no bottom: the caps have 8 of 32)
            DMesh3 open = Without(Tool(), n => Math.Abs(n.x) > 0.5 || n.z > 0.5);
            var p = new SolidBooleanPipeline(Workpiece(), open, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute() && p.Report.RepairVolumeNotConfirmed, p.Error);
            p.RepairOnRefusalRefuseNotConfirmed = true;
            Assert.False(p.Compute());
            Refused(p, true);
            Assert.Contains("input 1 is wide open", Route(p));
            // (no repair could change that, so none runs)
            p.RobustRepairSetupForTests = r => throw new InvalidOperationException("repaired");
            Assert.False(p.Compute());
            p.RobustRepairSetupForTests = null;
            p.RepairOnRefusalMarkOpenShare = 10;
            p.RepairOnRefusalMaxResultError = 1;
            Assert.True(p.Compute(), Route(p));

            // a flat sheet of 4 x 4 cells beside the workpiece
            var sheet = new DMesh3();
            for (int i = 0; i < 25; ++i)
                sheet.AppendVertex(new Vector3d(9 + 0.2 * (i % 5), 0.2 * (i / 5), 0.1));
            for (int i = 0; i < 16; ++i) {
                int v = i % 4 + 5 * (i / 4);
                sheet.AppendTriangle(v, v + 1, v + 6);
                sheet.AppendTriangle(v, v + 6, v + 5);
            }
            SolidBooleanPipeline q = Run(Join(Holed(Workpiece()), sheet), Tool(), Ops.Union, false, false);
            Assert.True(q.Status == PS.Success && q.Report.RepairedInputs[0].OpenPartsLost == 1, q.Error + Route(q));
            q = Run(Join(Holed(Workpiece()), sheet), Tool(), Ops.Union, false, true);
            Refused(q, true);
            Assert.Contains("the copy of input 0 lacks loose sheets", Route(q));
        }

        // the limit of the early refusal is the one of the mark: an input that is open by RepairOnRefusalMarkOpenShare itself, or a little less, has the result it has without the option
        [Theory]
        [InlineData(3.0, false)]     // open top: a share of 1/7
        [InlineData(1.5, false)]     // 1/4, the limit
        [InlineData(1.25, true)]     // 2/7
        public void AnInputOpenByLessThanTheLimit_IsNotRefused(double height, bool refused)
        {
            DMesh3 open = Without(Box(0, 0, 0, 2, 2, height), n => n.z > 0.5);
            var results = new List<SolidBooleanPipeline>();
            foreach (bool strict in new[] { false, true }) {
                var p = new SolidBooleanPipeline(open, Box(4, 0, 0, 6, 2, 2), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = false, RepairOnRefusalRefuseNotConfirmed = strict };
                p.Compute();
                results.Add(p);
            }
            Assert.True(results[0].Status == PS.Success && results[0].Report.RepairVolumeNotConfirmed == refused, results[0].Error);
            Assert.Equal(refused, results[1].Status != PS.Success);
            Assert.Equal(refused, results[1].Report.RepairResultRefused);
            if (!refused)
                Same(results[0].Result, results[1].Result);
        }

        // a tool that may be a cutting surface: it stays one where that works, and is never closed into a solid that would be marked
        [Fact]
        public void AToolThatMayBeACuttingSurface_IsNotClosed()
        {
            // no face at x = 1, x = 3 and z = 6: caps of 20 for 20, so the limits are raised; the rim of the opening lies in the workpiece, which refuses it as a cutting surface
            foreach (bool holed in new[] { false, true }) {
                DMesh3 a = holed ? Holed(Workpiece()) : Workpiece(), open = Without(Tool(), n => Math.Abs(n.x) > 0.5 || n.z > 0.5);
                var p = new SolidBooleanPipeline(a, open, Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalMaxOpenShare = 10 };
                Assert.True(p.Compute() && p.Report.RepairedInputs.Exists(r => r.ClosedSurface) && p.Report.RepairVolumeNotConfirmed, p.Error + Route(p));
                p.RepairOnRefusalRefuseNotConfirmed = true;
                int repaired = 0;
                p.RobustRepairSetupForTests = r => ++repaired;
                Assert.False(p.Compute());
                Refused(p, true);
                Assert.Contains("a tool that may be a cutting surface", Route(p));
                Assert.Equal(1, repaired);       // (the workpiece alone)
            }
        }

        [Fact]
        public void APartThatCanBeReadInTwoWays_IsRefusedWithARepair_AndMarkedWithoutOne()
        {
            // two hollow spaces that cross (SolidBooleanPipelineTurnedPartsTests): the boolean does not refuse the file, so nothing is repaired and the result stays, marked
            Func<DMesh3, DMesh3> Turned = m => { m.ReverseOrientation(); return m; };
            DMesh3 file = Join(Workpiece(), Turned(Box(0.75, 1, 0.5, 2, 2, 2)), Turned(Box(1, 0.75, 0.75, 1.75, 1.75, 1.5))), far = Box(50, 50, 50, 51, 51, 51);
            SolidBooleanPipeline given = Run(file, far, Ops.Union, true, true);
            Assert.True(given.Status == PS.Success && given.Report.RepairedInputs.Count == 0 && given.Report.RepairVolumeNotConfirmed && !given.Report.RepairResultRefused);
            // a hollow part that is inside out as a whole: refused, repaired and right, but it may be meant otherwise
            DMesh3 shell = Join(Box(7, 1, 1, 8, 2, 2), Turned(Box(6, 0, 0, 9, 3, 3)));
            file = Join(Workpiece(), shell);
            SolidBooleanPipeline marked = Run(file, far, Ops.Union, true, false);
            Assert.True(marked.Status == PS.Success && marked.Report.RepairedInputs.Count > 0 && marked.Report.RepairVolumeNotConfirmed, marked.Error + Route(marked));
            SolidBooleanPipeline p = Run(file, far, Ops.Union, true, true);
            Refused(p, true);
            Assert.Contains("read in two ways", Route(p));
        }

        // a tiny part of the input that the rounding cannot keep (SolidBooleanPipelineResidueTests)
        [Fact]
        public void ALostDustPart_IsRefused()
        {
            double e = Math.Pow(2, -10);
            DMesh3 big = Box(0, 0, 0, 1024, 1024, 1024), cube = Box(1100, 0, 0, 1100 + e, e, e);
            Action<MeshRobustRepair> keep = r => r.RepairF = m => m;
            SolidBooleanPipeline p = Run(big, cube, Ops.Union, true, false, null, keep);
            Assert.True(p.Status == PS.Success && p.Report.RepairVolumeNotConfirmed, p.Error);
            p = Run(big, cube, Ops.Union, true, true, null, keep);
            Assert.Equal(PS.BooleanFailed, p.Status);
            Assert.Null(p.Result);
            Assert.Contains("tiny whole component", Route(p));
            // (named also where no repair changed an input; not in the next run, which refuses nothing for that)
            Assert.True(p.Report.RepairResultRefused);
            p.Inputs[1] = Bowl();
            p.RobustRepairSetupForTests = Coarse;
            p.RepairOnRefusalNewSurface = false;
            Assert.False(p.Compute());
            Assert.False(p.Report.RepairResultRefused);
        }

        [Fact]
        public void OneCache_ServesBothKindsOfRepair()
        {
            var cache = new SolidBooleanRepairCache();
            DMesh3 bowl = Bowl(), box = Box(-0.1, -0.3, -0.6, 0.5, 0.3, 0);
            for (int i = 0; i < 2; ++i) {
                SolidBooleanPipeline on = Run(bowl, box, Ops.Union, true, false, cache), off = Run(bowl, box, Ops.Union, false, false, cache), again = Run(bowl, box, Ops.Difference, false, false, cache);
                Assert.True(on.Status == PS.Success, on.Error);
                Refused(off, false);
                Refused(again, false);
            }
        }

        // a part that got lost is put back repaired by itself: that repair keeps to the exact stages too
        [Fact]
        public void ALostPartThatNeedsANewSurface_IsNotPutBack()
        {
            DMesh3 ball = RobustRepairHollowWrapTests.Bowl(8, 1), part = RobustRepairHollowWrapTests.Bowl(4, 0.3);      // (the second one has an opening that only the solidify closes)
            MeshTransforms.Scale(part, 0.1);       // (so small that the solid as a whole passes without it)
            MeshTransforms.Translate(part, new Vector3d(3, 0, 0));
            foreach (bool newSurface in new[] { true, false }) {
                var r = new MeshRobustRepair(Join(ball, part)) { NewSurfaceFallback = newSurface, RepairF = m => new DMesh3(ball), PassThroughCleanParts = false };
                Assert.True(newSurface == r.Apply(), r.ResultPath + " " + r.ResultReason + " " + r.LostPartsPutBack);
                Assert.Equal(newSurface ? 1 : 0, r.LostPartsPutBack);
            }
        }

        [Fact]
        public void TheDefaults_RepairExactly_AndRefuseWhatIsUnsure()
        {
            var p = new SolidBooleanPipeline(Workpiece(), Tool(), Ops.Union);
            // (the owner's decision of 2026-12-25, #1786. A repair by itself makes a new surface as before)
            Assert.True(p.RepairOnRefusal && !p.RepairOnRefusalNewSurface && p.RepairOnRefusalRefuseNotConfirmed && new MeshRobustRepair(new DMesh3()).NewSurfaceFallback);
        }
    }
}
