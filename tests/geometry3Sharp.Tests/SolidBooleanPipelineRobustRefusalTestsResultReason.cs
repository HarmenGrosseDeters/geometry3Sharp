using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// SolidBooleanInputRepair.ResultReason: #2733 made MeshRobustRepair.Apply() return false for an unclean solidify result
    /// (eg "self-intersections"), so SolidBooleanPipeline refuses such an input with Status OpenInput (Error naming the ResultReason,
    /// RepairedInputs empty), while clean repairs keep ResultReason == "".
    /// The unclean case is reachable only through test hooks (no alpha wrap or invalid wrap alpha, the contour's repair skipped).
    /// </summary>
    public class SolidBooleanPipelineRobustRefusalTestsResultReason : IClassFixture<SolidBooleanPipelineRobustRefusalTestsResultReason.IdentityRefusalFixture>
    {
        public sealed class IdentityRefusalFixture
        {
            public readonly SolidBooleanPipeline UncleanIdentity;
            public readonly SolidBooleanPipeline CleanIdentity;
            public IdentityRefusalFixture()
            {
                UncleanIdentity = MeshRobustRepairTests.WithUnrepairedContour(() => {
                    var q = InFrame(Similarity.Identity, UncleanSetup);
                    Assert.False(q.Compute());
                    return q;
                });
                CleanIdentity = InFrame(Similarity.Identity, PlatesSetup);
                Assert.True(CleanIdentity.Compute(), CleanIdentity.Error);
            }
        }

        readonly ITestOutputHelper o;
        readonly IdentityRefusalFixture fixture;
        public SolidBooleanPipelineRobustRefusalTestsResultReason(ITestOutputHelper output, IdentityRefusalFixture fixture) { o = output; this.fixture = fixture; }

        const ExactMeshBoolean.Operations U = ExactMeshBoolean.Operations.Union;

        static DMesh3 Box(Vector3d c, double h)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(h, h, h)), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 OpenPlates()
        {
            DMesh3 plates = MeshRobustRepairTests.ThinPlates(6);
            plates.RemoveTriangle(3, true, false);
            return plates;
        }

        // NoClusterRepair = true: test the whole-scene unclean solidify refusal directly (now that unclean solidify returns false,
        // apply_checked_whole would otherwise enter per-cluster repair on multi-cluster inputs)
        static void PlatesSetup(MeshRobustRepair x) { x.RepairF = m => new DMesh3(m); x.ExactResolve = false; x.SolidifyResolution = 16; x.NoClusterRepair = true; }
        static void UncleanSetup(MeshRobustRepair x) { PlatesSetup(x); x.AlphaWrapFallback = false; }
        static void WrapFailsSetup(MeshRobustRepair x) { PlatesSetup(x); x.WrapRelativeAlpha = 0; }

        // (at SolidifyResolution 16 the clean copy of the plates lost parts of two of them, 4 % of the volume: these tests are about the reason that is reported, not about the solid, so the limit of the result is wide. #3414)
        const double CoarseError = 0.2;

        static SolidBooleanPipeline Pipe(DMesh3 input, Action<MeshRobustRepair> setup, bool skipAuto = true)
        {
            return new SolidBooleanPipeline(new DMesh3(input), Box(new Vector3d(0.5, 0.5, 0.5), 0.2), U) {
                InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust, SkipAutoRepairForTests = skipAuto, RobustRepairSetupForTests = setup, RepairOnRefusalMaxResultError = CoarseError };
        }

        static List<SolidBooleanInputRepair> Entries(SolidBooleanPipeline p) => p.Report.RepairedInputs;

        static string Key(SolidBooleanPipeline p) =>
            string.Join(";", Entries(p).Select(r => r.Index + ":" + r.Method + ":" + r.TrianglesBefore + ":" + r.TrianglesAfter + ":" + r.ResultReason));

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void UncleanSolidify_RefusedWithOpenInput_AndErrorNamesTheReason(bool wrapFails)
        {
            var p = MeshRobustRepairTests.WithUnrepairedContour(() => {
                var q = Pipe(OpenPlates(), wrapFails ? (Action<MeshRobustRepair>)WrapFailsSetup : UncleanSetup);
                Assert.False(q.Compute());
                return q;
            });
            o.WriteLine($"wrapFails={wrapFails} Status={p.Status} Kind={p.Report.ResultKind} Error='{p.Error}'");
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            Assert.Null(p.Result);
            Assert.Equal(SolidBooleanResultKind.None, p.Report.ResultKind);
            Assert.Empty(Entries(p));
            Assert.Contains("self-intersections", p.Error);
        }

        [Fact]
        public void CleanRobustRepair_ResultReasonIsEmpty()
        {
            var p = Pipe(OpenPlates(), PlatesSetup);
            Assert.True(p.Compute(), p.Error);
            Assert.Single(Entries(p));
            Assert.Equal("MeshRobustRepair", Entries(p)[0].Method);
            Assert.Equal("", Entries(p)[0].ResultReason);
            Assert.True(p.Report.Clean, p.Report.NotCleanReason);
        }

        [Fact]
        public void MeshAutoRepair_ResultReasonIsEmpty()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            box.RemoveTriangle(0, true, false);
            var p = new SolidBooleanPipeline(box, Box(new Vector3d(0.6, 0.1, 0.1), 0.3), U) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair };
            Assert.True(p.Compute(), p.Error);
            Assert.Single(Entries(p));
            Assert.Equal("MeshAutoRepair", Entries(p)[0].Method);
            Assert.Equal("", Entries(p)[0].ResultReason);
            Assert.True(p.Report.Clean, p.Report.NotCleanReason);
        }

        // ThickenOpenSheet: the entry of the MeshMiteredOffset path has no ResultReason
        [Fact]
        public void MeshMiteredOffset_ResultReasonIsEmpty()
        {
            var sheet = new DMesh3();
            int a = sheet.AppendVertex(new Vector3d(-0.5, -0.5, 0)), b = sheet.AppendVertex(new Vector3d(0.5, -0.5, 0));
            int c = sheet.AppendVertex(new Vector3d(0.5, 0.5, 0)), d = sheet.AppendVertex(new Vector3d(-0.5, 0.5, 0));
            sheet.AppendTriangle(a, b, c);
            sheet.AppendTriangle(a, c, d);
            var p = new SolidBooleanPipeline(Box(new Vector3d(0.3, 0, 0), 0.2), sheet, U) {
                InputRepair = SolidBooleanPipeline.InputRepairModes.ThickenOpenSheet, OpenSheetHalfThickness = 0.05 };
            Assert.True(p.Compute(), p.Error);
            SolidBooleanInputRepair e = Assert.Single(Entries(p));
            Assert.Equal("MeshMiteredOffset", e.Method);
            Assert.Equal("", e.ResultReason);
        }

        // one instance: the unclean setup (refused), then (the setup changed) the clean one; the entry follows the repair of the last run
        [Fact]
        public void Reuse_ComputeTwice_FollowsTheRepairOfTheRun()
        {
            var p = Pipe(OpenPlates(), UncleanSetup);
            Assert.False(MeshRobustRepairTests.WithUnrepairedContour(() => p.Compute()));
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            string firstError = p.Error;
            Assert.Contains("self-intersections", firstError);
            Assert.Empty(Entries(p));
            Assert.False(MeshRobustRepairTests.WithUnrepairedContour(() => p.Compute()));
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            Assert.Equal(firstError, p.Error);
            Assert.Empty(Entries(p));
            p.RobustRepairSetupForTests = PlatesSetup;
            Assert.True(p.Compute(), p.Error);
            Assert.Single(Entries(p));
            Assert.Equal("MeshRobustRepair", Entries(p)[0].Method);
            Assert.Equal("", Entries(p)[0].ResultReason);
            Assert.True(p.Report.Clean, p.Report.NotCleanReason);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        static SolidBooleanPipeline InFrame(Similarity s, Action<MeshRobustRepair> setup)
        {
            var p = new SolidBooleanPipeline(Invariance.Transformed(OpenPlates(), s), Invariance.Transformed(Box(new Vector3d(0.5, 0.5, 0.5), 0.2), s), U) {
                InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust, SkipAutoRepairForTests = true, RobustRepairSetupForTests = setup, RepairOnRefusalMaxResultError = CoarseError };
            return p;
        }

        // the unclean case in every frame: refused with OpenInput and Error naming self-intersections; in the 2^k frames the Error is identical
        [Theory]
        [MemberData(nameof(Frames))]
        public void UncleanSolidify_Invariance(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            SolidBooleanPipeline p = MeshRobustRepairTests.WithUnrepairedContour(() => { var q = InFrame(s, UncleanSetup); Assert.False(q.Compute()); return q; });
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            Assert.Null(p.Result);
            Assert.Equal(SolidBooleanResultKind.None, p.Report.ResultKind);
            Assert.Empty(Entries(p));
            Assert.Contains("self-intersections", p.Error);
            if (s.IsExact) {
                SolidBooleanPipeline r = fixture.UncleanIdentity;
                Assert.Equal(r.Status, p.Status);
                Assert.Equal(r.Error, p.Error);
            }
        }

        // the clean case in every frame (the same plates, the contour repaired): ResultReason "", Clean; the 2^k frames as above
        [Theory]
        [MemberData(nameof(Frames))]
        public void CleanRobustRepair_Invariance(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            SolidBooleanPipeline p = InFrame(s, PlatesSetup);
            Assert.True(p.Compute(), p.Error);
            Assert.Single(Entries(p));
            Assert.Equal("MeshRobustRepair", Entries(p)[0].Method);
            Assert.Equal("", Entries(p)[0].ResultReason);
            Assert.True(p.Report.Clean, p.Report.NotCleanReason);
            if (s.IsExact) {
                SolidBooleanPipeline r = fixture.CleanIdentity;
                Assert.Equal(Key(r), Key(p));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ResultChecks.Volume(r.Result)),
                    BitConverter.DoubleToInt64Bits(ResultChecks.Volume(p.Result) / (s.Scale * s.Scale * s.Scale)));
            }
        }
    }
}
