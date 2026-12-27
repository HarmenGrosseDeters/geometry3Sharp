using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair.MaxLostSurfaceShare: a clean result that lacks too much of the input's surface is no success </summary>
    public class MeshRobustRepairMaxLostSurfaceTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max) { return new TrivialBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh(); }

        // a unit box and a sheet of 1 x length that sticks out of its face x = 1 and bounds no solid: length of (6 + length) of the area, and the part of it in the box, 0.1
        static DMesh3 BoxWithFin(double length)
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One);
            int a = m.AppendVertex(new Vector3d(0.9, 0.5, 0)), b = m.AppendVertex(new Vector3d(1 + length, 0.5, 0)), c = m.AppendVertex(new Vector3d(1 + length, 0.5, 1)), d = m.AppendVertex(new Vector3d(0.9, 0.5, 1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }

        // a repair result in place of the repair's own, with no other stage: what is asked is only the last question
        static MeshRobustRepair With(DMesh3 input, DMesh3 result, Action<MeshRobustRepair> configure = null)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) {
                RepairF = m => new DMesh3(result), ExactResolve = false, AlphaWrapFallback = false, CheckLostComponents = false, MinVolumeIoU = 0, PassThroughCleanParts = false
            };
            configure?.Invoke(r);
            return r;
        }

        [Fact]
        public void ALargeLoss_IsRefused_WithTheResultInMesh()
        {
            var r = new MeshRobustRepair(BoxWithFin(2));
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, r.ResultReason);
            Assert.Equal(0.1, r.MaxLostSurfaceShare);
            // the sheet of 1 x 2 beyond the box, of 6 + 2.1. (samples within 1 % of the diagonal of the face count as there)
            Assert.InRange(r.GoneSurfaceShare, 0.23, 2 / 8.1);
            Assert.True(r.GoneSurfaceShare <= r.LostSurfaceShare);
            // the result is what a success would give: the clean box, with the marks
            Assert.Equal(MeshRobustRepair.Losses.OpenSurface, r.ResultLosses);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(1.0, Invariance.Volume(r.Mesh), 9);
            Assert.False(r.LostPartsSearched);

            var any = new MeshRobustRepair(BoxWithFin(2)) { MaxLostSurfaceShare = 1 };
            Assert.True(any.Apply(), any.ResultReason);
            Assert.Equal("", any.ResultReason);
            Assert.Equal(r.ResultPath, any.ResultPath);
            Assert.Equal(r.ResultLosses, any.ResultLosses);
            Assert.Equal(r.LostSurfaceShare, any.LostSurfaceShare);
            Assert.True(double.IsNaN(any.GoneSurfaceShare));
            Assert.Equal("", Invariance.Difference(any.Mesh, r.Mesh));
        }

        [Fact]
        public void TheLimitIsOnTheShareOfTheWholeSurface()
        {
            // 0.6 of 6.7 is below a tenth, 0.8 of 6.9 above
            var small = new MeshRobustRepair(BoxWithFin(0.6));
            Assert.True(small.Apply(), small.ResultReason);
            Assert.InRange(small.LostSurfaceShare, 0.08, 0.1);
            Assert.True(double.IsNaN(small.GoneSurfaceShare));          // (what is gone is at most what is lost: not measured)
            var large = new MeshRobustRepair(BoxWithFin(0.8));
            Assert.False(large.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, large.ResultReason);
            // the option moves it, both ways
            var allowed = new MeshRobustRepair(BoxWithFin(0.8)) { MaxLostSurfaceShare = 0.12 };
            Assert.True(allowed.Apply(), allowed.ResultReason);
            var strict = new MeshRobustRepair(BoxWithFin(0.6)) { MaxLostSurfaceShare = 0.05 };
            Assert.False(strict.Apply());
            Assert.InRange(strict.GoneSurfaceShare, 0.05, small.LostSurfaceShare);
            // with 0 no surface may be gone. A clean box lacks none
            var none = new MeshRobustRepair(Box(Vector3d.Zero, Vector3d.One)) { MaxLostSurfaceShare = 0 };
            Assert.True(none.Apply(), none.ResultReason);
        }

        [Theory]
        [InlineData(-0.1)] [InlineData(1.1)] [InlineData(double.NaN)]
        public void AShareOutOfRange_IsAnError(double share)
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => new MeshRobustRepair(BoxWithFin(2)) { MaxLostSurfaceShare = share }.Apply());
        }

        [Fact]
        public void ALostBody_CountsAsWell()
        {
            // a second box that the repair stage drops, without the check for lost parts: half of the surface
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One), two = Joined(box, Box(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1)));
            var r = With(two, box, c => c.NoLostPartCheck = true);
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, r.ResultReason);
            Assert.Equal(0.5, r.GoneSurfaceShare, 9);
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface, r.ResultLosses);
        }

        [Theory]
        [InlineData(0.012, true)]       // 0.7 % of the diagonal
        [InlineData(0.03, false)]       // 1.7 %
        public void SurfaceThatMovedALittle_IsNotGone(double away, bool accepted)
        {
            // the top of a box is a sheet of its own (its winding number says nothing), and the result has it a little lower: lost for the mark, not gone up to 1 % of the diagonal
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One), sheet = new DMesh3();
            int a = sheet.AppendVertex(new Vector3d(0, 0, 1 + away)), b = sheet.AppendVertex(new Vector3d(1, 0, 1 + away)), c = sheet.AppendVertex(new Vector3d(1, 1, 1 + away)), d = sheet.AppendVertex(new Vector3d(0, 1, 1 + away));
            sheet.AppendTriangle(a, b, c);
            sheet.AppendTriangle(a, c, d);
            var r = With(Joined(box, sheet), box, m => m.NoLostPartCheck = true);
            Assert.Equal(accepted, r.Apply());
            Assert.Equal(1 / 7.0, r.LostSurfaceShare, 9);
            Assert.Equal(accepted ? 0 : 1 / 7.0, r.GoneSurfaceShare, 9);
            Assert.Equal(accepted ? "" : MeshRobustRepair.SurfaceLost, r.ResultReason);
        }

        [Fact]
        public void ACoarseGrid_MayMoveTheSurfaceByACell()
        {
            // half a sphere without a lid, on a grid of 8 cells: the cells cut the rim, by more than 1 % of the diagonal and less than a cell
            DMesh3 bowl = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 12 }.Generate().MakeDMesh();
            foreach (int t in bowl.TriangleIndices().Where(t => bowl.GetTriCentroid(t).z > 0).ToList())
                bowl.RemoveTriangle(t, true, false);
            var r = With(bowl, new DMesh3(), c => { c.SolidifyResolution = 8; c.MaxLostSurfaceShare = 0.02; });
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.UsedSolidify);
            Assert.True(r.LostSurfaceShare > 0.02, "lost " + r.LostSurfaceShare);
            Assert.InRange(r.GoneSurfaceShare, 0, 0.02);
            double diagonal = MeshRepairMetrics.LargestPartDiagonal(bowl);
            MeshRobustRepairLostArea.Report at = MeshRobustRepairLostArea.Measure(bowl, r.Mesh, MeshRobustRepair.GoneSurfaceTolerance * diagonal, true, null, true, MeshRobustRepair.GoneSurfaceTolerance * diagonal);
            Assert.True(at.LostOutsideArea / at.InputArea > 0.02, "at 1 % " + at.LostOutsideArea / at.InputArea);
        }

        [Fact]
        public void NotMeasured_IsNotRefused()
        {
            var off = new MeshRobustRepair(BoxWithFin(2)) { MarkLostSurface = false };
            Assert.True(off.Apply(), off.ResultReason);
            Assert.True(double.IsNaN(off.LostSurfaceShare) && double.IsNaN(off.GoneSurfaceShare));
        }

        [Fact]
        public void ACancelDuringTheQuestion_EndsItOnly()
        {
            int all = 0;
            var counted = new MeshRobustRepair(BoxWithFin(2)) { CancelF = () => { all++; return false; } };
            Assert.False(counted.Apply());
            var r = new MeshRobustRepair(BoxWithFin(2));
            int n = 0;
            r.CancelF = () => ++n >= all;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(double.IsNaN(r.GoneSurfaceShare));
            Assert.True(r.LostSurfaceShare > 0.2);
        }

        [Fact]
        public void AskedAfterTheAttemptsThatBringSurfaceBack()
        {
            // a sheet over a box is lost by the repair stage, and the wrap of the file as given brings it back as a plate
            DMesh3 m = BoxWithFin(2);
            var none = new MeshRobustRepair(new DMesh3(m));
            Assert.False(none.Apply());
            var wrap = new MeshRobustRepair(new DMesh3(m)) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures, SurfaceWrapAlpha = 1.0 / 40, SurfaceWrapOffset = 1.0 / 400 };
            Assert.True(wrap.Apply(), wrap.ResultReason);
            Assert.NotEqual("", wrap.InputWrapReason);
            Assert.True(wrap.LostSurfaceShare < 0.01, "lost " + wrap.LostSurfaceShare);
        }

        [Fact]
        public void WithRefuseOpenSurfaces_ItsReasonStays_AndALostWallIsAskedToo()
        {
            var sheet = new MeshRobustRepair(BoxWithFin(2)) { RefuseOpenSurfaces = true };
            Assert.False(sheet.Apply());
            Assert.Equal(MeshRobustRepair.OpenSurfaceLost, sheet.ResultReason);
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One), two = Joined(box, Box(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1)));
            var body = With(two, box, c => { c.NoLostPartCheck = true; c.RefuseOpenSurfaces = true; });
            Assert.False(body.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, body.ResultReason);
        }

        /// <summary> the wall of a hollow space is repaired by itself, and the space is worth more than a sheet that hangs on it: no refusal there </summary>
        [Fact]
        public void TheWallOfAHollowSpace_IsNotRefused()
        {
            DMesh3 wall = BoxWithFin(1);
            var r = new MeshRobustRepair(new DMesh3(wall));
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, r.ResultReason);
            DMesh3 closed = MeshRobustRepairHollows.repaired(new DMesh3(wall), () => false, true);
            Assert.NotNull(closed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(closed));
            Assert.Equal(1, Invariance.Volume(closed), 6);
        }

        [Fact]
        public void Reuse_AndARunWithoutLoss_LeaveNothingOfTheFirst()
        {
            var r = new MeshRobustRepair(BoxWithFin(2));
            Assert.False(r.Apply());
            double first = r.GoneSurfaceShare;
            DMesh3 result = r.Mesh;
            r.Mesh = BoxWithFin(2);
            Assert.False(r.Apply());
            Assert.Equal(BitConverter.DoubleToInt64Bits(first), BitConverter.DoubleToInt64Bits(r.GoneSurfaceShare));
            Assert.Equal("", Invariance.Difference(result, r.Mesh));
            r.Mesh = Box(Vector3d.Zero, Vector3d.One);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", r.ResultReason);
            Assert.True(double.IsNaN(r.GoneSurfaceShare));
        }

        public static IEnumerable<object[]> Names() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Names))]
        public void Invariance_TheAnswerAndTheShare(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (double length in new[] { 0.6, 0.8, 2 }) {
                var b = new MeshRobustRepair(BoxWithFin(length)) { MaxLostSurfaceShare = 0.1 };
                var r = new MeshRobustRepair(Invariance.Transformed(BoxWithFin(length), s));
                Assert.Equal(b.Apply(), r.Apply());
                Assert.Equal(b.ResultReason, r.ResultReason);
                Assert.Equal(length > 0.7, r.ResultReason == MeshRobustRepair.SurfaceLost);
                if (s.IsExact)
                    Assert.Equal(BitConverter.DoubleToInt64Bits(b.GoneSurfaceShare), BitConverter.DoubleToInt64Bits(r.GoneSurfaceShare));
                else if (length > 0.7)
                    Assert.Equal(b.GoneSurfaceShare, r.GoneSurfaceShare, 3);
            }
        }
    }
}
