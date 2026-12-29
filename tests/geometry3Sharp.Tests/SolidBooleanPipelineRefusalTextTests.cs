using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using PS = gs.SolidBooleanPipeline.PipelineStatus;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The Error of a refused boolean says what RepairOnRefusal tried, why its result was not taken and which setting returns it (#1786: on 82 refusals of real files it only named the open input)
    /// </summary>
    public class SolidBooleanPipelineRefusalTextTests
    {
        static DMesh3 Box(double x0, double z0, double x1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, x0, z0), new Vector3d(x1, x1, z1))) }.Generate().MakeDMesh();
        static DMesh3 Workpiece() => Box(0, 0, 4, 4);
        static DMesh3 Tool() => Box(1, 2, 3, 6);
        static DMesh3 Holed()
        {
            DMesh3 m = Tool();
            m.RemoveTriangle(m.TriangleIndices().First(t => m.GetTriNormal(t).z > 0.5));
            return m;
        }
        // the top and two sides are missing
        static DMesh3 WideOpen()
        {
            DMesh3 m = Tool();
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriNormal(t).z > 0.5 || Math.Abs(m.GetTriNormal(t).x) > 0.5).ToArray())
                m.RemoveTriangle(t);
            return m;
        }

        static SolidBooleanPipeline Run(DMesh3 a, DMesh3 b, Action<SolidBooleanPipeline> set = null)
        {
            var p = new SolidBooleanPipeline(a, b, Ops.Union);
            set?.Invoke(p);
            p.Compute();
            return p;
        }

        [Fact]
        public void AWideOpenInput_NamesTheReasonAndTheSetting_AndTheSettingReturnsAMarkedResult()
        {
            DMesh3 a = Workpiece(), b = WideOpen();
            SolidBooleanPipeline off = Run(a, b, q => q.RepairOnRefusal = false), p = Run(a, b);
            Assert.Equal(PS.OpenInput, p.Status);
            Assert.StartsWith(off.Error.TrimEnd(), p.Error);
            Assert.DoesNotContain("RepairOnRefusal", off.Error);
            Assert.Contains("RepairOnRefusal gave no answer: input 1 is wide open", p.Error);
            Assert.Contains("RepairOnRefusalRefuseNotConfirmed = false (enough alone where the openings are flat) together with SolidBooleanPipeline.RepairOnRefusalNewSurface = true", p.Error);
            SolidBooleanPipeline q2 = Run(a, b, q => q.RepairOnRefusalRefuseNotConfirmed = false);
            // (these openings need a new surface too: the text then names that setting)
            Assert.DoesNotContain("enough alone", q2.Error);
            Assert.Contains("RepairOnRefusalNewSurface = true lets the repair close the openings", q2.Error);
            q2 = Run(a, b, q => { q.RepairOnRefusalRefuseNotConfirmed = false; q.RepairOnRefusalNewSurface = true; });
            Assert.True(q2.Status == PS.Success, q2.Error);
            Assert.True(q2.Report.RepairVolumeNotConfirmed && q2.Result.IsClosed());
        }

        // what the repair does is set by hand: a repair that is refused, one that needs a new surface, one with a wrong result
        [Fact]
        public void ARefusedRepair_IsNamed_WithTheSettingForANewSurface()
        {
            DMesh3 a = Workpiece(), b = Holed();
            Action<MeshRobustRepair> none = r => { r.RepairF = m => m; r.ExactResolve = false; r.SolidifyResolution = 0; r.AlphaWrapFallback = false; };
            SolidBooleanPipeline p = Run(a, b, q => q.RobustRepairSetupForTests = none);
            Assert.Equal(PS.OpenInput, p.Status);
            Assert.Contains("RepairOnRefusal gave no answer: MeshRobustRepair refused input 1", p.Error);
            Assert.Contains("RepairOnRefusalNewSurface = true", p.Error);
            // (where the new surface is allowed already, no setting is left to name)
            p = Run(a, b, q => { q.RobustRepairSetupForTests = none; q.RepairOnRefusalNewSurface = true; });
            Assert.Contains("MeshRobustRepair refused input 1", p.Error);
            Assert.DoesNotContain("= true", p.Error);
            Assert.DoesNotContain("= false", p.Error);
        }

        [Fact]
        public void AResultThatIsNotConfirmed_IsNamed_AndIsInTheReport()
        {
            DMesh3 a = Workpiece(), b = Holed();
            Action<MeshRobustRepair> smaller = r => { r.PassThroughCleanParts = false; r.MinVolumeIoU = 0; r.RepairF = m => Box(1, 2, 3, 5); };
            SolidBooleanPipeline p = Run(a, b, q => q.RobustRepairSetupForTests = smaller);
            Assert.Equal(PS.OpenInput, p.Status);
            Assert.NotNull(p.Report.UnconfirmedResult);
            Assert.Contains("not confirmed by the inputs as given (", p.Error);
            Assert.Contains("It is in Report.UnconfirmedResult. SolidBooleanPipeline.RepairOnRefusalRefuseNotConfirmed = false returns it", p.Error);
        }

        // the first input is repaired, but the tool may be a cutting surface: the settings that close it are named, and give a marked result
        [Fact]
        public void AnOpenToolBesideARepairedInput_NamesTheSettings_AndTheyReturnAMarkedResult()
        {
            DMesh3 a = Workpiece(), b = Box(1, 2, 3, 5);
            a.RemoveTriangle(a.TriangleIndices().First(t => a.GetTriNormal(t).z < -0.5));
            foreach (int t in b.TriangleIndices().Where(t => b.GetTriNormal(t).z > 0.5).Append(b.TriangleIndices().First(t => b.GetTriNormal(t).x > 0.5)).ToArray())
                b.RemoveTriangle(t);
            Assert.InRange(SolidBooleanPipeline.OpenShare(b), 0.26, 0.44);
            var p = new SolidBooleanPipeline(a, b, Ops.Difference);
            Assert.False(p.Compute());
            Assert.Contains("gave no answer either: input 1 is a tool that may be a cutting surface, and a result with it closed cannot be confirmed. SolidBooleanPipeline.RepairOnRefusalRefuseNotConfirmed = false", p.Error);
            p = new SolidBooleanPipeline(a, b, Ops.Difference) { RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalNewSurface = true };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.Report.RepairVolumeNotConfirmed && p.Result.IsClosed());
        }

        // a step after RepairOnRefusal is cancelled: the text of the repair does not belong to that
        [Fact]
        public void ACancelInALaterStep_HasNoWordAboutTheRepair()
        {
            using (var cts = new System.Threading.CancellationTokenSource()) {
                int booleans = 0;
                var p = new SolidBooleanPipeline(SolidBooleanPipelineInputGridTests.RefusedFragment(), Ops.Difference) {
                    AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None, Cancellation = cts.Token,
                    ConfigureBoolean = op => { if (++booleans == 3) cts.Cancel(); }
                };
                Assert.False(p.Compute());
                Assert.Equal(PS.Cancelled, p.Status);
                Assert.Contains(p.Report.Route, s => s.Name == "RepairOnRefusal");
                Assert.DoesNotContain("RepairOnRefusal", p.Error);
            }
        }

        // no word about the repair where it is off, answers, or can't answer the refusal; and a second Compute gives the same text
        [Fact]
        public void OtherErrors_StayAsTheyWere_AndTheTextRepeats()
        {
            DMesh3 a = Workpiece(), b = WideOpen(), nan = Tool();
            nan.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            Assert.DoesNotContain("RepairOnRefusal", Run(a, nan).Error);
            Assert.Null(Run(a, Tool()).Error);
            SolidBooleanPipeline p = Run(a, b);
            string first = p.Error;
            p.Compute();
            Assert.Equal(first, p.Error);
            Assert.Equal(first.IndexOf("RepairOnRefusal gave", StringComparison.Ordinal), first.LastIndexOf("RepairOnRefusal gave", StringComparison.Ordinal));
        }
    }
}
