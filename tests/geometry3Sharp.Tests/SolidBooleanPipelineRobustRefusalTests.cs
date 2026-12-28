using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// SolidBooleanPipeline with InputRepair = AutoRepairThenRobust used the mesh of MeshRobustRepair whenever it was winding closed, also where
    /// Apply() was false (ThinShellWrap: a wrap that is a thin shell around an input that has a solid; NestingAmbiguous; a lost part). The run then
    /// cut with a wrong solid and reported Success. Now a refused result is not used: Status OpenInput, Error names the ResultReason.
    /// MeshAutoRepair closes nearly every open surface before MeshRobustRepair is reached, so these tests skip it (SkipAutoRepairForTests).
    /// </summary>
    public class SolidBooleanPipelineRobustRefusalTests
    {
        const ExactMeshBoolean.Operations U = ExactMeshBoolean.Operations.Union;

        static DMesh3 Box(Vector3d c, double h)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(h, h, h)), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        // an open bowl whose wrap (default settings of the pipeline's repair) is a thin shell: ThinShellWrap
        static DMesh3 ShellBowl() { return RobustRepairHollowWrapTests.Bowl(8, -0.2); }
        // an open bowl that the repair solidifies: a valid repair
        static DMesh3 GoodBowl() { return RobustRepairHollowWrapTests.Bowl(8, 0.1); }

        // the settings of RobustRepairHollowWrapTests (a coarse grid and wrap: a test takes a second, not ten).
        // CheapWrap skips Stage 1 (SkipSolidifyForTests) so ShellBowl reaches AlphaWrap -> ThinShellWrap deliberately
        // in every frame (Solidify succeeds on ShellBowl since #2135, even at resolution 4); GoodBowl keeps Cheap (Solidify runs).
        static void Cheap(MeshRobustRepair r) { r.SolidifyResolution = 80; r.SimplifyAlphaWrap = false; r.WrapRelativeAlpha = 50; r.WrapRelativeOffset = 500; }
        static void CheapWrap(MeshRobustRepair r) { Cheap(r); r.SkipSolidifyForTests = true; }

        static SolidBooleanPipeline Pipeline(DMesh3 open, DMesh3 other = null, Action<MeshRobustRepair> setup = null)
        {
            return new SolidBooleanPipeline(open, other ?? Box(new Vector3d(0.2, 0, -0.3), 0.3), U) {
                InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust, SkipAutoRepairForTests = true, RobustRepairSetupForTests = setup ?? CheapWrap };
        }

        static bool RobustApply(DMesh3 m, out string reason, out bool closed, Action<MeshRobustRepair> setup = null)
        {
            var r = new MeshRobustRepair(new DMesh3(m));
            (setup ?? CheapWrap)(r);
            bool ok = r.Apply();
            reason = r.ResultReason;
            closed = ExactMeshBoolean.IsWindingClosed(r.Mesh) && r.Mesh.TriangleCount > 0;
            return ok;
        }

        [Fact]
        public void ThinShellWrap_IsNotUsed_TheRunIsRefusedWithTheReason()
        {
            DMesh3 bowl = ShellBowl();
            // setup: the repair refuses with ThinShellWrap, and its mesh is closed (the old code took it)
            Assert.False(RobustApply(bowl, out string reason, out bool closed));
            Assert.Equal(MeshRobustRepair.ThinShellWrap, reason);
            Assert.True(closed, "setup: the refused mesh is closed");
            SolidBooleanPipeline p = Pipeline(bowl);
            Assert.False(p.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            Assert.Null(p.Result);
            Assert.Empty(p.Report.RepairedInputs);
            Assert.Contains("input 0 is not closed and no allowed repair closed it", p.Error);
            Assert.Contains("MeshRobustRepair did not repair it", p.Error);
            Assert.Contains(MeshRobustRepair.ThinShellWrap, p.Error);
            var step = p.Report.Route.Single(s => s.Name == "Refused");
            Assert.Equal(0, step.Input);
            Assert.Contains(MeshRobustRepair.ThinShellWrap, step.Reason);
        }

        [Fact]
        public void NestingAmbiguous_IsNotUsed_TheRunIsRefusedWithTheReason()
        {
            // an outer cube around an inner cube oriented outward that fills most of it (73 % of the volume: the parity reading, a cavity, is not the
            // union by more than half, #2609), plus a separate open box so that the input needs a repair
            DMesh3 outer = Box(new Vector3d(1, 1, 1), 1.0);
            MeshEditor.Append(outer, Box(new Vector3d(1, 1, 1), 0.9));
            DMesh3 open = Box(new Vector3d(5, 1, 1), 0.5);
            open.RemoveTriangle(0);
            MeshEditor.Append(outer, open);
            Assert.False(RobustApply(outer, out string reason, out bool closed));
            Assert.StartsWith(MeshRobustRepair.NestingAmbiguous, reason);
            Assert.True(closed, "setup: the refused mesh is winding closed, so the old code would have used it");
            SolidBooleanPipeline p = Pipeline(outer, Box(new Vector3d(-3, 1, 1), 0.5));
            Assert.False(p.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            Assert.Contains(MeshRobustRepair.NestingAmbiguous, p.Error);
            Assert.Null(p.Result);
            Assert.Empty(p.Report.RepairedInputs);
        }

        static void ShapeLosingCleanup(MeshAutoRepair repair) => repair.CleanupKeepShape = false;

        [Fact]
        public void FarPartsWithAnOpenPart_TheCleanupKeepsTheirShape()
        {
            // the same input with the library's own stage: still refused (the parts are too far apart to judge), but the returned mesh is the union of the
            // two sphere cubes and the closed tetrahedron, not 37 % of the spheres
            DMesh3 scene = RobustRepairFarPartTests.Scene(1e8, 2);
            scene.RemoveTriangle(scene.MaxTriangleID - 1);
            var repair = new MeshRobustRepair(scene) { PassThroughCleanParts = false, NoClusterRepair = true };
            Assert.False(repair.Apply());
            Assert.Equal(MeshRobustRepair.ScaleDisparity, repair.ResultReason);
            Assert.True(repair.Mesh.IsClosed());
            double side = 2 / Math.Sqrt(3);
            double union = 2 * side * side * side - (side - 0.5) * (side - 0.3) * (side - 0.2);
            Assert.Equal(union + 1.0 / 6, RobustRepairFarPartTests.Volume(repair.Mesh), 6);
        }

        [Fact]
        public void FarPartsWithAnOpenPart_IsRefused_TheWrongStageResultIsNotTaken()
        {
            // components far apart compared with their size, the far one open. Before #1932 the volume check accepted, by NaN (the whole-mesh flip of the
            // reference turned the closed spheres inside out), a repair stage result that lacked about 63 % of the two spheres (volume 1.19 against
            // 3.08, missing share 0.634), and only that led to the ScaleDisparity path (a closed resolved mesh, not used by the pipeline). Now the
            // stage result is refused, the open input cannot be resolved, and the run ends with "not repaired": Apply() is false either way, and the
            // pipeline does not use a mesh.
            DMesh3 scene = RobustRepairFarPartTests.Scene(1e8, 2);
            scene.RemoveTriangle(scene.MaxTriangleID - 1);       // (a triangle of the far tetrahedron: open, so that the input needs a repair)
            // (the stage result of the repair as a whole: without the per-cluster repair of #1930, which repairs the parts one by one and returns
            // their union with ScaleDisparity: refused by the pipeline as well)
            // (ConfigureRepair: the cleanup as it was before MeshPostRepairCleanup.KeepShape, which is what builds that wrong stage result; with KeepShape the
            // stage result keeps the spheres, see FarPartsWithAnOpenPart_TheCleanupKeepsTheirShape)
            var direct = new MeshRobustRepair(new DMesh3(scene)) { PassThroughCleanParts = false, NoClusterRepair = true, ConfigureRepair = ShapeLosingCleanup };
            Assert.False(direct.Apply());
            Assert.Equal("not repaired", direct.ResultReason);
            Assert.NotEqual(MeshRobustRepair.ScaleDisparity, direct.ResultReason);
            // (no closed resolved mesh any more: Mesh is the refused 12-triangle stage result, which is not winding-closed with its far part open)
            Assert.Equal(12, direct.Mesh.TriangleCount);
            var p = new SolidBooleanPipeline(scene, Box(new Vector3d(0.2, 0, -0.3), 0.3), U) {
                InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust, SkipAutoRepairForTests = true,
                RobustRepairSetupForTests = r => { r.PassThroughCleanParts = false; r.NoClusterRepair = true; r.ConfigureRepair = ShapeLosingCleanup; } };
            Assert.False(p.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            Assert.DoesNotContain(MeshRobustRepair.ScaleDisparity, p.Error);
            Assert.Contains("not repaired", p.Error);
            Assert.Null(p.Result);
            Assert.Empty(p.Report.RepairedInputs);
        }

        [Fact]
        public void ARepairThatSucceeds_IsUsedAsBefore_SameAsTheRepairedMeshGivenClosed()
        {
            DMesh3 bowl = GoodBowl();
            var robust = new MeshRobustRepair(new DMesh3(bowl));
            Cheap(robust);
            Assert.True(robust.Apply());
            Assert.True(robust.UsedSolidify);
            Assert.NotNull(robust.Solidify);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, robust.ResultPath);
            Assert.Equal("", robust.ResultReason);
            MeshRobustRepair pipelineRepair = null;
            SolidBooleanPipeline p = Pipeline(bowl, setup: r => { Cheap(r); pipelineRepair = r; });
            Assert.True(p.Compute(), p.Error);
            Assert.NotNull(pipelineRepair);
            Assert.True(pipelineRepair.UsedSolidify);
            Assert.NotNull(pipelineRepair.Solidify);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, pipelineRepair.ResultPath);
            SolidBooleanInputRepair rep = Assert.Single(p.Report.RepairedInputs);
            Assert.Equal("MeshRobustRepair", rep.Method);
            Assert.Equal(robust.Mesh.TriangleCount, rep.TrianglesAfter);
            Assert.True(p.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            // the same run on the repaired mesh as a closed input (no repair): the same result, bit for bit
            var closed = new SolidBooleanPipeline(new DMesh3(robust.Mesh), Box(new Vector3d(0.2, 0, -0.3), 0.3), U);
            Assert.True(closed.Compute(), closed.Error);
            Assert.Equal(closed.Result.TriangleCount, p.Result.TriangleCount);
            Assert.Equal(closed.Result.VertexCount, p.Result.VertexCount);
            foreach (int v in closed.Result.VertexIndices())
                Assert.Equal(closed.Result.GetVertex(v), p.Result.GetVertex(v));
        }

        public static IEnumerable<object[]> Names() { return Similarity.NamesExceptExtremeFrame(); }

        // (without RotatedUtmMillimetre: its design is near the frame's MinFeatureSize, three builds by design, 2-3 times the cost, and it is not
        // an additional case for the decision: the repair's own invariance tests leave it out too)
        // With CheapWrap (SkipSolidifyForTests = true), ShellBowl reaches AlphaWrap -> ThinShellWrap in every similarity frame (previously utm/rotated
        // succeeded in Solidify because the grid differed; now every frame exercises the ThinShellWrap refusal consistently).
        static readonly HashSet<string> Succeeding = new HashSet<string>();

        [Theory, MemberData(nameof(Names))]
        public void TheRefusal_IsTheSameUnderEverySimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            SolidBooleanPipeline p = Pipeline(Invariance.Transformed(ShellBowl(), s), Invariance.Transformed(Box(new Vector3d(0.2, 0, -0.3), 0.3), s));
            bool ran = p.Compute();
            Assert.Equal(Succeeding.Contains(name), ran);
            if (s.IsExact)
                Assert.False(ran, name);
            if (ran == false) {
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
                Assert.Contains(MeshRobustRepair.ThinShellWrap, p.Error);
                // (a power-of-two scale runs the same stages bit for bit: the same text, not only the same status)
                double log = Math.Log(s.Scale, 2);
                if (s.IsExact && log == Math.Round(log)) {
                    SolidBooleanPipeline id = Pipeline(ShellBowl(), Box(new Vector3d(0.2, 0, -0.3), 0.3));
                    Assert.False(id.Compute());
                    Assert.Equal(id.Error, p.Error);
                }
            } else {
                Assert.Single(p.Report.RepairedInputs);
                Assert.True(p.Result.IsClosed(), name);
                Assert.True(p.Result.CheckValidity(false, FailMode.ReturnOnly), name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            }
        }

        [Fact]
        public void ACancelAfterAFewChecks_StopsTheRobustRepairPromptly_StatusCancelled()
        {
            // the token is cancelled from inside the repair's own cancel check, at its CancelAt-th call (by count, not by time). With the pipeline's
            // token wired into CancelF the repair stops at once: few further checks, Status Cancelled. Without the wiring its CancelF stays false and
            // the repair runs to its end (many further checks). The pipeline would also see the token after the repair, so the checks are counted
            const int CancelAt = 3, MaxFurther = 8;
            using (var cts = new System.Threading.CancellationTokenSource()) {
                int calls = 0, further = 0;
                var p = new SolidBooleanPipeline(ShellBowl(), Box(new Vector3d(0.2, 0, -0.3), 0.3), U) {
                    InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust, SkipAutoRepairForTests = true,
                    Cancellation = cts.Token,
                    RobustRepairSetupForTests = r => {
                        CheapWrap(r);
                        Func<bool> wired = r.CancelF;
                        r.CancelF = () => {
                            if (++calls == CancelAt)
                                cts.Cancel();
                            if (calls > CancelAt)
                                ++further;
                            return wired();
                        };
                    } };
                Assert.False(p.Compute());
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.Cancelled, p.Status);
                Assert.Null(p.Result);
                Assert.True(calls >= CancelAt, "setup: the repair checks for a cancel at least " + CancelAt + " times, it made " + calls);
                Assert.True(further <= MaxFurther, "the repair went on after the cancel: " + further + " further checks");
            }
        }

        [Fact]
        public void Reuse_AnotherRepairMode_DropsTheOldRefusalText()
        {
            SolidBooleanPipeline p = Pipeline(ShellBowl());
            Assert.False(p.Compute());
            Assert.Contains("MeshRobustRepair did not repair it", p.Error);
            foreach (var mode in new[] { SolidBooleanPipeline.InputRepairModes.AutoRepair, SolidBooleanPipeline.InputRepairModes.Refuse }) {
                p.InputRepair = mode;
                Assert.False(p.Compute());
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
                Assert.DoesNotContain("MeshRobustRepair did not repair it", p.Error);
                Assert.DoesNotContain(MeshRobustRepair.ThinShellWrap, p.Error);
                Assert.All(p.Report.Route, step => Assert.DoesNotContain("MeshRobustRepair did not repair it", step.Reason));
            }
            // and back: the refusal is named again
            p.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
            Assert.False(p.Compute());
            Assert.Contains(MeshRobustRepair.ThinShellWrap, p.Error);
        }

        [Fact]
        public void Reuse_ComputeTwice_RefusesTwiceTheSame()
        {
            SolidBooleanPipeline p = Pipeline(ShellBowl());
            Assert.False(p.Compute());
            string error = p.Error;
            Assert.False(p.Compute());
            Assert.Equal(error, p.Error);
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            Assert.Single(p.Report.Route, s => s.Name == "Refused");
        }
    }
}
