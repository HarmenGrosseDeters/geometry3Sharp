using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Losses = gs.MeshRobustRepair.Losses;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// SolidBooleanInputRepair.RepairLosses and its shares (#3494, #1786): what MeshRobustRepair knows that it lost of an input reaches the caller of a boolean. The marks only describe the
    /// copy: result, status and the other marks are those of a repair without them.
    /// </summary>
    public class SolidBooleanPipelineRepairLossesTests
    {
        // a box with a hole in its top and a closed box beside it, of which a coarse wrap makes a skin (#3494); only this input is repaired that way
        static readonly DMesh3 Hollowed = MeshRobustRepairWrapMissingVolumeTests.Scene(2);
        static DMesh3 Tool() => MeshRobustRepairWrapMissingVolumeTests.Box(new Vector3d(0, 0, -0.5), 0.4, 2);

        static void Coarse(MeshRobustRepair r)
        {
            if (r.Mesh.TriangleCount != Hollowed.TriangleCount)
                return;
            r.RepairF = x => new DMesh3(x);
            r.ExactResolve = false;
            r.SolidifyResolution = 1;
            r.NoClusterRepair = true;
            r.WrapRelativeAlpha = 32;
            r.WrapRelativeOffset = 320;
        }

        static SolidBooleanPipeline Run(DMesh3 a, DMesh3 b, Ops op, bool onRefusal, bool strict = false, Action<MeshRobustRepair> setup = null, SolidBooleanRepairCache cache = null)
        {
            var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = onRefusal, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = strict, RepairOnRefusalCache = cache, RobustRepairSetupForTests = setup };
            if (!onRefusal) {
                p.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
                p.SkipAutoRepairForTests = true;
            }
            p.Compute();
            return p;
        }

        // everything a caller sees but the new fields and the times
        static string Seen(SolidBooleanPipeline p)
        {
            SolidBooleanReport r = p.Report;
            return string.Join("|", new object[] { p.Status, p.Error, r.ResultKind, r.Clean, r.RepairVolumeNotConfirmed, r.RepairResultRefused, r.ClosedOpeningNotConfirmed, r.RepairResultError, r.RepairLostParts, r.LeftOutParts.Count, r.LeftOutVolumeShare,
                string.Join(";", r.Route.Select(s => s.Name + "," + s.Input + "," + s.Reason + "," + s.Change)),
                string.Join(";", r.RepairedInputs.Select(x => x.Index + "," + x.Method + "," + x.RepairPath + "," + x.TrianglesAfter + "," + x.VolumeAfter + "," + x.VolumeIoU + "," + x.OpenPartsLost)) });
        }

        static DMesh3 OpenCubeWithSheet(double size = 1)
        {
            DMesh3 m = MeshRobustRepairWrapMissingVolumeTests.Box(Vector3d.Zero, 1, 1);
            m.RemoveTriangle(3);
            int[] v = new[] { new Vector3d(5, 0, 0.1), new Vector3d(5 + size, 0, 0.1), new Vector3d(5 + size, size, 0.1), new Vector3d(5, size, 0.1) }.Select(x => m.AppendVertex(x)).ToArray();
            m.AppendTriangle(v[0], v[1], v[2]);
            m.AppendTriangle(v[0], v[2], v[3]);
            return m;
        }

        [Fact]
        public void AHollowedOutInput_IsNamed_AndTheResultStaysAsItWas()
        {
            foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                SolidBooleanPipeline p = Run(Hollowed, Tool(), op, true, false, Coarse), unmarked = Run(Hollowed, Tool(), op, true, false, r => { Coarse(r); r.MarkLostSurface = false; });
                SolidBooleanInputRepair x = Assert.Single(p.Report.RepairedInputs), y = Assert.Single(unmarked.Report.RepairedInputs);
                Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, x.RepairPath);
                Assert.True(x.RepairLosses.HasFlag(Losses.EnclosedSpace));
                Assert.InRange(x.WrapMissingVolumeShare, 0.7, 0.9);
                Assert.InRange(x.LostSurfaceShare, 0, 1);
                Assert.InRange(x.LostOpenSurfaceShare, 0, 1);
                Assert.InRange(x.ThickenedSurfaceShare, 0, 1);
                Assert.Equal(Losses.None, y.RepairLosses);
                Assert.True(double.IsNaN(y.WrapMissingVolumeShare) && double.IsNaN(y.LostSurfaceShare));
                Assert.Equal(Seen(unmarked), Seen(p));
                Assert.Equal("", Invariance.Difference(unmarked.Result, p.Result));
            }
            // refused as before where the check against the inputs is strict (the default): no repaired input is left to describe
            SolidBooleanPipeline strict = Run(Hollowed, Tool(), Ops.Union, true, true, Coarse), before = Run(Hollowed, Tool(), Ops.Union, true, true, r => { Coarse(r); r.MarkLostSurface = false; });
            Assert.True(strict.Report.RepairResultRefused);
            Assert.Equal(Seen(before), Seen(strict));
        }

        // (the first copy, of MeshAutoRepair, is skipped)
        [Fact]
        public void WithInputRepair_TheLossIsNamedToo()
        {
            SolidBooleanPipeline p = Run(Hollowed, Tool(), Ops.Union, false, false, Coarse), unmarked = Run(Hollowed, Tool(), Ops.Union, false, false, r => { Coarse(r); r.MarkLostSurface = false; });
            Assert.True(p.Report.RepairedInputs.Count == 1, Seen(p));
            SolidBooleanInputRepair x = p.Report.RepairedInputs[0];
            Assert.Equal("MeshRobustRepair", x.Method);
            Assert.True(x.RepairLosses.HasFlag(Losses.EnclosedSpace));
            Assert.InRange(x.WrapMissingVolumeShare, 0.7, 0.9);
            Assert.Equal(Losses.None, Assert.Single(unmarked.Report.RepairedInputs).RepairLosses);
            Assert.Equal(Seen(unmarked), Seen(p));
        }

        [Fact]
        public void ALostSheet_IsNamed_AlsoFromTheCacheAndASecondRun()
        {
            DMesh3 a = OpenCubeWithSheet(), tool = Tool();
            var cache = new SolidBooleanRepairCache();
            SolidBooleanInputRepair first = null;
            foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                SolidBooleanPipeline p = Run(a, tool, op, true, false, null, cache);
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, p.Status);
                SolidBooleanInputRepair x = Assert.Single(p.Report.RepairedInputs);
                Assert.Equal(first != null, x.Reused);
                Assert.Equal(Losses.OpenSurface, x.RepairLosses);
                Assert.InRange(x.LostOpenSurfaceShare, 0.0434, 0.0436);      // 1 of 23 (one triangle of the cube is missing)
                Assert.Equal(x.LostSurfaceShare, x.LostOpenSurfaceShare, 1e-12);
                first = first ?? x;
                Assert.Equal(first.LostOpenSurfaceShare, x.LostOpenSurfaceShare);
            }
        }

        // alone, the repair refuses a result that lacks more than a tenth of the surface (MaxLostSurfaceShare). The boolean measures the volume itself: its copy stays, with the loss named
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void ALargeLostSheet_IsNamed_AndTheResultStaysAsItWas(bool onRefusal)
        {
            DMesh3 a = OpenCubeWithSheet(3);
            var alone = new MeshRobustRepair(new DMesh3(a)) { WrapInput = MeshRobustRepair.InputWraps.None };
            Assert.False(alone.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, alone.ResultReason);
            var used = new List<MeshRobustRepair>();
            SolidBooleanPipeline p = Run(a, Tool(), Ops.Union, onRefusal, false, used.Add), unmarked = Run(a, Tool(), Ops.Union, onRefusal, false, r => r.MarkLostSurface = false);
            SolidBooleanInputRepair x = Assert.Single(p.Report.RepairedInputs);
            Assert.Equal("MeshRobustRepair", x.Method);
            Assert.Equal(Losses.OpenSurface, x.RepairLosses);
            Assert.InRange(x.LostOpenSurfaceShare, 0.28, 0.30);     // 9 of 31.5
            Assert.All(used, y => Assert.True(double.IsNaN(y.LostPieceLength) && double.IsNaN(y.FilledPieceLength)));      // (too slow here, and not handed on)
            Assert.Equal(Seen(unmarked), Seen(p));
            Assert.Equal("", Invariance.Difference(unmarked.Result, p.Result));
        }

        /// <summary> each share is handed on under its own name. On real inputs some of them are equal, so the repair gets different ones here </summary>
        [Fact]
        public void EachShare_IsTheOneOfItsName()
        {
            var repair = new MeshRobustRepair(MeshRobustRepairWrapMissingVolumeTests.Box(Vector3d.Zero, 1, 1));
            string[] names = { "LostSurfaceShare", "LostOpenSurfaceShare", "ThickenedSurfaceShare", "WrapMissingVolumeShare", "DividedSpaceShare" };
            for (int i = 0; i < names.Length; ++i)
                typeof(MeshRobustRepair).GetProperty(names[i]).SetValue(repair, 0.1 * (i + 1));
            var x = new SolidBooleanInputRepair();
            x.SetLosses(new SolidBooleanInputRepair.LossesOfRepair(repair));
            for (int i = 0; i < names.Length; ++i)
                Assert.Equal(0.1 * (i + 1), typeof(SolidBooleanInputRepair).GetField(names[i]).GetValue(x));
        }

        [Fact]
        public void ARepairWithoutLoss_NamesNone()
        {
            DMesh3 a = MeshRobustRepairWrapMissingVolumeTests.Box(Vector3d.Zero, 1, 1);
            a.RemoveTriangle(3);
            SolidBooleanInputRepair x = Assert.Single(Run(a, Tool(), Ops.Union, true).Report.RepairedInputs);
            Assert.Equal(Losses.None, x.RepairLosses);
            Assert.Equal(0, x.LostSurfaceShare);
            Assert.True(double.IsNaN(x.WrapMissingVolumeShare));      // (no wrap)
        }

        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)] [InlineData(3)]
        public void TheLosses_DoNotDependOnTheFrame(int part)
        {
            Func<DMesh3, DMesh3, SolidBooleanInputRepair> of = (a, b) => Assert.Single(Run(a, b, Ops.Union, false, false, Coarse).Report.RepairedInputs);
            SolidBooleanInputRepair first = of(Hollowed, Tool());
            foreach (Similarity s in Similarity.All().Where((_, i) => i % 4 == part)) {
                SolidBooleanInputRepair x = of(Invariance.Transformed(Hollowed, s), Invariance.Transformed(Tool(), s));
                Assert.True(first.RepairLosses == x.RepairLosses, s.Name + ": " + x.RepairLosses);
                Assert.InRange(x.WrapMissingVolumeShare, 0.7, 0.9);
                if (s.IsExact)
                    Assert.Equal((first.WrapMissingVolumeShare, first.LostSurfaceShare, first.LostOpenSurfaceShare), (x.WrapMissingVolumeShare, x.LostSurfaceShare, x.LostOpenSurfaceShare));
            }
        }
    }
}
