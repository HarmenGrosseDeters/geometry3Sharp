using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.TwoAnswers (#3248, internal, off): the exact solid, else one marked wrap of the file. Shapes with a known solid: a body with one side missing, an exact result that a volume check refused, and
    /// lids that would bury a surface
    /// </summary>
    public class MeshRobustRepairTwoAnswersTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, bool top, int n = 6, bool insideOut = false)
        {
            var m = new GridBox3Generator() { Box = new Box3d((min + max) / 2, (max - min) / 2), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            if (top == false)
                foreach (int t in m.TriangleIndices().ToArray())
                    if (Enumerable.Range(0, 3).All(i => m.GetVertex(m.GetTriangle(t)[i]).z == max.z)) m.RemoveTriangle(t);
            if (insideOut) m.ReverseOrientation();
            return new DMesh3(m, true);
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        // (a coarser wrap takes a tenth of the time)
        static MeshRobustRepair Repair(DMesh3 input, double alpha = 0.02)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { TwoAnswers = true, SolidifyResolution = 48, WrapRelativeAlpha = 20, SurfaceWrapAlpha = alpha, SurfaceWrapOffset = 0.3 * alpha };
            r.Apply();
            return r;
        }
        static void Clean(MeshRobustRepair r)
        {
            Assert.Equal("", r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
        }
        const MeshRobustRepair.Losses Opened = MeshRobustRepair.Losses.OpenSpaceFilled;

        static string Bits(DMesh3 m) => string.Join(";", m.Vertices().Select(v => $"{v.x:R},{v.y:R},{v.z:R}")) + "|" + string.Join(";", m.Triangles());

        // an open dish, and in it a sheet that faces the opening and ends beside the rim: the lid over the rim would bury it
        static DMesh3 Plate()
        {
            var sheet = new DMesh3();
            sheet.AppendVertex(new Vector3d(0.04, 0.04, 0.1)); sheet.AppendVertex(new Vector3d(0.96, 0.04, 0.1)); sheet.AppendVertex(new Vector3d(0.96, 0.96, 0.1)); sheet.AppendVertex(new Vector3d(0.04, 0.96, 0.1));
            sheet.AppendTriangle(0, 1, 2); sheet.AppendTriangle(0, 2, 3);
            return Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 0.2), false), sheet);
        }
        // the unit cube with a share of its triangles taken away
        static DMesh3 Torn(int n, double share, int seed)
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One, true, n);
            var rnd = new Random(seed);
            foreach (int t in m.TriangleIndices().ToArray())
                if (rnd.NextDouble() < share) m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }

        // the exact result is worse than a wrap, and the wrap of the file goes in through the openings: the answer is the wrap over the lids
        [Theory]
        [InlineData(2, 1)] [InlineData(3, 1)] [InlineData(3, 2)]
        public void WrapOverTheLidsIsTheWholeCubeAndMarked(int n, int seed)
        {
            MeshRobustRepair r = Repair(Torn(n, 0.3, seed));
            Clean(r);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.Equal(Opened | MeshRobustRepair.Losses.ThickenedSurface, r.ResultLosses);
            Assert.InRange(Invariance.Volume(r.Mesh), 1, 1.07);
            Assert.True(r.SecondAnswerLids > 0);
            Assert.Equal(0, r.SecondAnswerHidden);
        }

        // a clean body beside it passes through, so the exact stages see only the torn one: the wrap of the whole file gets the lids all the same
        [Fact]
        public void WrapOverTheLidsWithACleanBodyBesideIt()
        {
            MeshRobustRepair r = Repair(Joined(Torn(3, 0.2, 1), Box(new Vector3d(1.5, 0, 0), new Vector3d(2.5, 1, 1), true, 2)));
            Clean(r);
            Assert.True((r.ResultLosses & Opened) != 0, $"{r.ResultLosses} emptied {r.SecondAnswerEmptied} lids {r.SecondAnswerLids} {r.SecondAnswerEmptiedWithLids} {r.SecondAnswerHidden} volume {Invariance.Volume(r.Mesh)}");
            Assert.InRange(Invariance.Volume(r.Mesh), 1.99, 2.25);
        }

        // two clean bodies beside it with a gap between them that no wrap gets into: the lids do not hide those walls
        [Fact]
        public void WallsThatThePlainWrapCoversAreNotHiddenByTheLids()
        {
            MeshRobustRepair r = Repair(Joined(Torn(3, 0.2, 1), Box(new Vector3d(1.5, 0, 0), new Vector3d(2, 1, 1), true, 2), Box(new Vector3d(2.03, 0, 0), new Vector3d(2.5, 1, 1), true, 2)));
            Clean(r);
            Assert.True((r.ResultLosses & Opened) != 0, r.ResultLosses.ToString());
            Assert.True(r.SecondAnswerLids > 0);
            Assert.InRange(r.SecondAnswerHidden, 0, 0.002);
        }

        static DMesh3 Moved(DMesh3 m, double x)
        {
            MeshTransforms.Translate(m, new Vector3d(x, 0, 0));
            return m;
        }
        // a cube with a fin, an open sheet from the height z on: an exact solid is without the fin
        static DMesh3 WithFin(DMesh3 cube, double z, double top = 1.8)
        {
            var fin = new DMesh3();
            fin.AppendVertex(new Vector3d(0.3, 0.45, z)); fin.AppendVertex(new Vector3d(0.7, 0.45, z)); fin.AppendVertex(new Vector3d(0.7, 0.55, top)); fin.AppendVertex(new Vector3d(0.3, 0.55, top));
            fin.AppendTriangle(0, 1, 2); fin.AppendTriangle(0, 2, 3);
            return Joined(cube, fin);
        }

        // the wrap of a cluster of far parts is only made to compare with: where the wrap of the whole file leaves out nothing and the exact result of the cluster lacks more surface than that, there is
        // nothing to compare (2 wraps: the file as given and without repeated triangles; 3 with one for the first cluster)
        [Fact]
        public void FarPartsNeedNoWrapsOfTheirOwn()
        {
            MeshRobustRepair r = Repair(Joined(WithFin(Cube(0), 1.02, 3), Moved(WithFin(Cube(0), 1.02, 3), 3.5)), 0.012);
            Clean(r);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.Equal(2, r.SecondAnswerWraps);
        }

        // a cluster of far parts gets the lids of its own repair, not those of the whole file as well (68 lids)
        [Fact]
        public void FarPartsGetTheirOwnLids()
        {
            MeshRobustRepair r = Repair(Joined(WithFin(Torn(2, 0.3, 1), 1.02), Moved(WithFin(Torn(2, 0.3, 6), 1.02), 2.5)), 0.012);
            Clean(r);
            Assert.Equal(Opened | MeshRobustRepair.Losses.ThickenedSurface, r.ResultLosses);
            Assert.InRange(Invariance.Volume(r.Mesh), 2, 2.25);
            Assert.InRange(r.SecondAnswerLids, 1, 24);
        }

        // a caller who wants no new surface gets no wrap
        [Fact]
        public void NoWrapWithoutNewSurface()
        {
            var r = new MeshRobustRepair(Torn(3, 0.3, 1)) { TwoAnswers = true, NewSurfaceFallback = false, SurfaceWrapAlpha = 0.02, SurfaceWrapOffset = 0.006 };
            Assert.False(r.Apply());
            Assert.False(r.UsedAlphaWrap);
            Assert.True(double.IsNaN(r.SecondAnswerEmptied));
        }

        // lids that hide a surface are tried once, not again when the file is wrapped as a whole (3 wraps before)
        [Fact]
        public void LidsThatDoNotFitAreTriedOnce()
        {
            MeshRobustRepair r = Repair(WithFin(Torn(2, 0.3, 1), 0.5));
            Assert.Equal(MeshRobustRepair.SecondAnswerEmpties, r.ResultReason);
            Assert.True(r.SecondAnswerHidden > MeshRobustRepair.MaxFrontHidden);
            Assert.Equal(2, r.SecondAnswerWraps);
        }

        static DMesh3 Sheet(double x0, double y0, double x1, double y1, double z)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(x0, y0, z)); m.AppendVertex(new Vector3d(x1, y0, z)); m.AppendVertex(new Vector3d(x1, y1, z)); m.AppendVertex(new Vector3d(x0, y1, z));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            return m;
        }
        static DMesh3 Beside() => Sheet(1.3, -1, 3.3, 2, 0.5);
        static DMesh3 Through() => Sheet(-0.5, -0.5, 1.5, 1.5, 0.5);
        static DMesh3 Cube(double wall, bool insideOut = false) => Box(wall * Vector3d.One, (1 - wall) * Vector3d.One, true, 3, insideOut);

        // the exact stages drop an open sheet and refuse for it. A wrap keeps it, but sees a hollow body from outside only and would fill it, also where the sheet cuts through the hollow space
        [Theory]
        [InlineData("beside", 0.2)] [InlineData("through", 0.2)] [InlineData("under", 0.2)] [InlineData("beside", 0.35)]
        public void HollowSpacesAreNotFilledByTheWrap(string where, double wall)
        {
            DMesh3 sheet = where == "beside" ? Beside() : where == "through" ? Through() : Sheet(-1, -1, 2, 2, -0.1);
            MeshRobustRepair r = Repair(Joined(Cube(0), Cube(wall, true), sheet), 0.012);
            Assert.StartsWith(MeshRobustRepair.SecondAnswerFills, r.ResultReason);
            Assert.Equal("", r.InputWrapReason);
            Assert.Equal("", r.NextStep);
        }

        // a room of six walls that overlap or touch, on open ground: no part of the file is the wall of the hollow space, but the exact result has it
        [Theory]
        [InlineData(0.03)] [InlineData(0)]
        public void RoomOfWallsIsNotFilledByTheWrap(double into)
        {
            const double w = 0.1;
            double a = w - into, b = 1 - a;
            DMesh3 Wall(double x0, double y0, double z0, double x1, double y1, double z1) => Box(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1), true, 1);
            MeshRobustRepair r = Repair(Joined(Wall(0, 0, 0, 1, 1, w), Wall(0, 0, 1 - w, 1, 1, 1), Wall(0, 0, a, 1, w, b), Wall(0, 1 - w, a, 1, 1, b), Wall(0, a, a, w, b, b), Wall(1 - w, a, a, 1, b, b), Beside()), 0.012);
            Assert.StartsWith(MeshRobustRepair.SecondAnswerFills, r.ResultReason);
        }

        // one that is less than a hundredth of the solid is filled and named (0.8 %; 1.6 % is refused), with an opening in its wall, too
        [Theory]
        [InlineData(0.4, false, true)] [InlineData(0.375, false, false)] [InlineData(0.4, true, true)] [InlineData(0.375, true, false)]
        public void TinyHollowSpaceIsNamedNotRefused(double wall, bool open, bool taken)
        {
            DMesh3 inner = Cube(wall, true);
            if (open)
                inner.RemoveTriangle(0);
            MeshRobustRepair r = Repair(Joined(Cube(0), inner, Beside()), 0.012);
            if (taken) {
                Clean(r);
                Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface | MeshRobustRepair.Losses.UnclearHollowSpace, r.ResultLosses);
                Assert.Equal(1, r.HollowSpacesFilled);
            } else
                Assert.StartsWith(MeshRobustRepair.SecondAnswerFills, r.ResultReason);
        }

        // the question about an inner shell that runs outward is asked of the file where the exact stages gave no result to ask
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void QuestionAboutAnInnerShellIsAskedBesideASheet(bool through)
        {
            MeshRobustRepair r = Repair(Joined(Cube(0), Cube(0.05), through ? Sheet(-2, -2, 3, 3, 0.5) : Beside()), 0.012);
            Assert.StartsWith(MeshRobustRepair.NestingAmbiguous, r.ResultReason);
        }

        // the exact result lacks the sheet, which is too much of the file: the wrap takes its place, and the report is that of the wrap
        [Fact]
        public void WrapInPlaceOfAResultThatLacksTooMuch()
        {
            var r = new MeshRobustRepair(Joined(Cube(0), Through())) { TwoAnswers = true, SurfaceWrapAlpha = 0.02, SurfaceWrapOffset = 0.006, MeasureAddedSurface = true, MeasureFilledSpace = true };
            Assert.True(r.Apply());
            Clean(r);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, r.ResultLosses);
            Assert.Equal(MeshRobustRepair.SurfaceLost, r.InputWrapReason);
            Assert.InRange(r.WrapMissingVolumeShare, 0, 0.01);
            Assert.False(r.GoneSurfaceShare > 0.01, r.GoneSurfaceShare.ToString());
            Assert.InRange(r.LostSurfaceShare, 0, 0.01);
            Assert.InRange(r.AddedSurfaceShare, 0.5, 1);         // (a wrap lies its offset away from the file; the exact result adds nothing)
            Assert.InRange(r.FilledSpaceShare, 0, 0.01);
            Assert.False(r.HoldsTrees);
        }

        // a small sheet in an open dish: under the lid lies the share of its area that the front of the sheet has
        [Theory]
        [InlineData(0.1, true)] [InlineData(0.17, false)]
        public void LidsMayHideOnePercentOfTheSurface(double size, bool taken)
        {
            MeshRobustRepair r = Repair(Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 0.2), false), Sheet(0.5 - size / 2, 0.5 - size / 2, 0.5 + size / 2, 0.5 + size / 2, 0.08)), 0.01);
            Assert.InRange(r.SecondAnswerHidden, 0.6 * size * size / 1.8, 1.4 * size * size / 1.8);
            Assert.Equal(taken ? "" : MeshRobustRepair.SecondAnswerEmpties, r.ResultReason);
        }

        // the torn cube with a sheet inside is a small share of the solids of this file, and the lids would hide the sheet: one percent of the solids may be left out, not ten
        [Fact]
        public void WrapMayLeaveOutOnePercentOfTheSolids()
        {
            MeshRobustRepair r = Repair(Joined(Torn(2, 0.3, 1), Sheet(0.04, 0.04, 0.96, 0.96, 0.5), Box(new Vector3d(1.5, 0, 0), new Vector3d(3.6, 2.1, 2.1), true, 2)), 0.012);
            Assert.Equal(MeshRobustRepair.SecondAnswerEmpties, r.ResultReason);
            Assert.InRange(r.SecondAnswerEmptied, 0.02, 0.08);
        }

        // where the exact stages gave no result to compare with, the lids are those of the repaired mesh
        [Fact]
        public void LidsOfTheRepairedMeshWithoutAnExactResult()
        {
            DMesh3 crossing = Joined(Box(Vector3d.Zero, Vector3d.One, true, 2), Box(new Vector3d(0.9, 0.4, 0.4), new Vector3d(1.05, 0.6, 0.6), true, 1));
            var r = new MeshRobustRepair(Torn(3, 0.3, 1)) { TwoAnswers = true, ExactResolve = false, RepairF = m => new DMesh3(crossing), SurfaceWrapAlpha = 0.02, SurfaceWrapOffset = 0.006 };
            r.Apply();
            Assert.True(r.SecondAnswerLids > 0);
        }

        // no third answer: a result that lacks a solid is not completed part by part, the wrap of the file has it
        [Fact]
        public void LostSolidIsNotPutBackBesideTheTwoAnswers()
        {
            DMesh3 big = Box(Vector3d.Zero, Vector3d.One, true, 2), small = Box(new Vector3d(1.4, 0, 0), new Vector3d(1.6, 0.2, 0.2), true, 1);
            var r = new MeshRobustRepair(Joined(big, small)) { TwoAnswers = true, RepairF = m => new DMesh3(big), PassThroughCleanParts = false, SurfaceWrapAlpha = 0.012, SurfaceWrapOffset = 0.0036 };
            r.Apply();
            Clean(r);
            Assert.Equal(0, r.LostPartsPutBack);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.InRange(Invariance.Volume(r.Mesh), 1.008, 1.07);
            Assert.Contains(r.Mesh.Vertices(), v => v.x > 1.5);
        }

        // parts that are small against the space between them: alpha, a share of the whole, would bury them
        [Fact]
        public void PartsFarApartAreRefusedWithTheReason()
        {
            MeshRobustRepair r = Repair(Joined(Torn(3, 0.3, 1), Moved(Torn(3, 0.3, 2), 20)));
            Assert.Equal(MeshRobustRepair.SecondAnswerTooCoarse, r.ResultReason);
            Assert.False(r.HoldsTrees);
        }

        // (the same file without the lids: the wrap coats the inside)
        [Fact]
        public void WithoutTheLidsTheWrapEmptiesTheCube()
        {
            var r = new MeshRobustRepair(Torn(3, 0.3, 1)) { TwoAnswers = true, KeepEmptiedForTests = true, SurfaceWrapAlpha = 0.02, SurfaceWrapOffset = 0.006 };
            r.Apply();
            Assert.True(r.SecondAnswerEmptied > 0.5, r.SecondAnswerEmptied.ToString());
            Assert.True(Invariance.Volume(r.Mesh) < 0.2);
        }

        // an exact result that a volume check refused is kept only with a mark, also where it is right
        [Theory]
        [InlineData(0.2, 1)] [InlineData(0.2, 2)] [InlineData(0.2, 3)] [InlineData(0.3, 2)] [InlineData(0.3, 3)]
        public void RefusedExactResultIsNeverKeptWithoutAMark(double share, int seed)
        {
            MeshRobustRepair r = Repair(Torn(6, share, seed));
            Clean(r);
            Assert.True(r.ExactKeptOnLoss);
            Assert.Equal(Opened, r.ResultLosses);
            Assert.Equal(1, Invariance.Volume(r.Mesh), 9);
        }

        // the food on a plate: the lid over the rim would bury it
        [Fact]
        public void LidThatWouldBuryASurfaceIsRefused()
        {
            MeshRobustRepair r = Repair(Plate(), 0.01);
            Assert.Equal(MeshRobustRepair.SecondAnswerEmpties, r.ResultReason);
            Assert.True(r.SecondAnswerLids > 0);
            Assert.True(r.SecondAnswerEmptiedWithLids < 0.01, r.SecondAnswerEmptiedWithLids.ToString());
            Assert.InRange(r.SecondAnswerHidden, 0.25, 0.4);
        }

        // a shell inside a shell, both outward: a hollow body or two bodies? The refusal asks, and a wrap would give the filled block for an answer
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void QuestionAboutAnInnerShellStaysARefusal(bool crossed)
        {
            DMesh3 input = Joined(Box(Vector3d.Zero, Vector3d.One, true, 2), Box(new Vector3d(0.05, 0.05, 0.05), new Vector3d(0.95, 0.95, 0.95), true, 2));
            if (crossed)
                MeshEditor.Append(input, Box(new Vector3d(0.9, 0.4, 0.4), new Vector3d(1.3, 0.6, 0.6), true, 1));
            var today = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48, WrapRelativeAlpha = 20 };
            Assert.False(today.Apply());
            MeshRobustRepair r = Repair(input);
            Assert.StartsWith(MeshRobustRepair.NestingAmbiguous, today.ResultReason);
            Assert.Equal(today.ResultReason, r.ResultReason);
            Assert.False(r.UsedAlphaWrap);
            Assert.Equal(Bits(today.Mesh), Bits(r.Mesh));
        }

        [Fact]
        public void OffByDefault()
        {
            var r = new MeshRobustRepair(Torn(3, 0.3, 1)) { SolidifyResolution = 48, WrapRelativeAlpha = 20 };
            Assert.False(r.TwoAnswers);
            r.Apply();
            Assert.Equal(0, r.SecondAnswerLids);
            Assert.True(double.IsNaN(r.SecondAnswerEmptied));
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });
        [Theory]
        [MemberData(nameof(Frames))]
        public void FramesGiveTheSameAnswer(string name)
        {
            Similarity sim = Similarity.All().First(s => s.Name == name);
            foreach (int n in new[] { 3, 6 }) {
                DMesh3 input = Torn(n, 0.3, 2), moved = new DMesh3(input);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, sim.Apply(moved.GetVertex(v)));
                MeshRobustRepair r = Repair(moved);
                Clean(r);
                // (rotated, the exact result of the first cube is no worse than its wrap: another answer, as right and as marked)
                Assert.True((r.ResultLosses & Opened) != 0, r.ResultLosses.ToString());
                foreach (int v in r.Mesh.VertexIndices()) r.Mesh.SetVertex(v, sim.Inverse(r.Mesh.GetVertex(v)));
                Assert.InRange(Invariance.Volume(r.Mesh), 0.9999, 1.07);
                if (sim.IsExact)
                    Assert.Equal(Bits(Repair(input).Mesh), Bits(r.Mesh));
            }
        }

        [Fact]
        public void ReusedAndRepeatedGiveTheSame()
        {
            MeshRobustRepair r = Repair(Torn(3, 0.3, 1));
            string first = Bits(r.Mesh);
            r.Mesh = Torn(6, 0.2, 1);
            r.Apply();
            Assert.True(r.ExactKeptOnLoss);
            Assert.True(double.IsNaN(r.SecondAnswerEmptied));
            r.Mesh = Torn(3, 0.3, 1);
            r.Apply();
            Assert.False(r.ExactKeptOnLoss);
            Assert.Equal(first, Bits(r.Mesh));
            Assert.Equal(first, Bits(Repair(Torn(3, 0.3, 1)).Mesh));
        }
    }
}
