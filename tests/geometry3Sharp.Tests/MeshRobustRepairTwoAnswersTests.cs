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
