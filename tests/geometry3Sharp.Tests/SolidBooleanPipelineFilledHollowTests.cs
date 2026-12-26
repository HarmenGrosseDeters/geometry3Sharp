using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary> A hollow space that is solid only because the surface around it is stored more often than its own walls: the file does not say which is meant, so the report names it (#1786) </summary>
    public class SolidBooleanPipelineFilledHollowTests
    {
        static DMesh3 Box(double lo, double hi, bool wall = false, double x = 0)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(lo + x, lo, lo), new Vector3d(hi + x, hi, hi))) }.Generate().MakeDMesh();
            if (wall)
                m.ReverseOrientation();
            return m;
        }

        static void Add(DMesh3 m, DMesh3 part, int times, bool loose = false)
        {
            for (int i = 0; i < times; ++i)
                if (loose && i > 0)
                    foreach (Index3i t in part.Triangles())
                        m.AppendTriangle(m.AppendVertex(part.GetVertex(t.b)), m.AppendVertex(part.GetVertex(t.c)), m.AppendVertex(part.GetVertex(t.a)));
                else
                    MeshEditor.Append(m, part);
        }

        // [0, 6]^3 with the hollow [2, 4]^3
        static DMesh3 Stored(int solid, int wall, bool loose = false)
        {
            var m = new DMesh3();
            Add(m, Box(0, 6), solid, loose);
            Add(m, Box(2, 4, true), wall, loose);
            return m;
        }

        static SolidBooleanPipeline Run(DMesh3 a, DMesh3 b, Ops op)
        {
            var p = new SolidBooleanPipeline(a, b, op);
            Assert.True(p.Compute(), p.Status + " " + p.Error);
            return p;
        }

        static void AssertMarked(SolidBooleanPipeline p, params int[] inputs)
        {
            Assert.Equal(inputs, p.Report.InputsWithFilledHollows);
            Assert.Equal(inputs.Length > 0, p.Report.RepairVolumeNotConfirmed);
            Assert.True(p.Result.TriangleCount == 0 || (p.Result.IsClosed() && Invariance.AllFinite(p.Result)));
        }

        public static IEnumerable<object[]> Counts() => from s in new[] { 1, 2, 3, 4 } from w in new[] { 1, 2, 3 } from loose in new[] { false, true } where s >= w select new object[] { s, w, loose };

        [Theory]
        [MemberData(nameof(Counts))]
        public void AHollowInASolidStoredMoreOften_IsNamed(int solid, int wall, bool loose)
        {
            SolidBooleanPipeline p = Run(Stored(solid, wall, loose), Box(0, 1, false, 10), Ops.Union);
            Assert.Equal(solid > wall ? 217 : 209, Invariance.Volume(p.Result), 9);
            AssertMarked(p, solid > wall ? new[] { 0 } : new int[0]);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ItIsNamed_InEveryFrame_AndInARunRepeated(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var p = new SolidBooleanPipeline(Invariance.Transformed(Stored(3, 2), s), Invariance.Transformed(Box(0, 1, false, 10), s), Ops.Union);
            for (int run = 0; run < 2; ++run) {
                Assert.True(p.Compute(), p.Error);
                AssertMarked(p, 0);
            }
            p.Inputs[0] = Invariance.Transformed(Stored(2, 2), s);
            Assert.True(p.Compute(), p.Error);
            AssertMarked(p);
        }

        // only where the result depends on it
        [Fact]
        public void EachOperation_NamesIt_OnlyWhereItDecides()
        {
            DMesh3 hollow = Stored(2, 1), inside = Box(1, 5), corner = Box(-1, 1), around = Box(-1, 7);
            AssertMarked(Run(hollow, inside, Ops.Union));                   // (the other solid fills it)
            AssertMarked(Run(hollow, corner, Ops.Union), 0);
            AssertMarked(Run(hollow, inside, Ops.Intersection), 0);
            AssertMarked(Run(hollow, corner, Ops.Intersection));
            AssertMarked(Run(hollow, inside, Ops.Difference));              // (cut away)
            AssertMarked(Run(hollow, corner, Ops.Difference), 0);
            AssertMarked(Run(around, hollow, Ops.Difference), 1);           // (a tool with a hollow leaves a core)
            AssertMarked(Run(corner, hollow, Ops.Difference));
            AssertMarked(Run(Stored(1, 1), hollow, Ops.Union), 1);
        }

        // overlapping bodies, an insert that fills a hollow, and copies of the whole file are no such case
        [Fact]
        public void OtherWindingNumbersAboveOne_AreNotNamed()
        {
            DMesh3 overlap = Box(0, 6), insert = Stored(1, 1), across = Stored(1, 1), far = Box(0, 1, false, 20);
            Add(overlap, Box(3, 9), 1);
            Add(insert, Box(2, 4), 1);
            Add(across, Box(3, 9), 1);
            DMesh3 twice = new DMesh3();        // (a face of the second body lies in the doubled one)
            Add(twice, Box(0, 6), 2);
            Add(twice, Box(3, 9), 1);
            foreach (DMesh3 m in new[] { overlap, insert, across, twice, Stored(3, 3) })
                AssertMarked(Run(m, far, Ops.Union));
        }

        // the hollow is found behind another defect too, where the repair fills it, and a repeated triangle of an open solid is none
        [Fact]
        public void ARepairedInput_IsLookedAtAsGiven()
        {
            DMesh3 open = Stored(2, 1), other = Box(0, 1, false, 10), single = Box(0, 6);
            Add(open, Box(0, 1, false, 20), 1);
            open.RemoveTriangle(open.MaxTriangleID - 1);
            SolidBooleanPipeline p;
            foreach (bool first in new[] { false, true }) {
                p = new SolidBooleanPipeline(open, other, Ops.Union) { RepairOnRefusal = !first, RepairOnRefusalRefuseNotConfirmed = false, InputRepair = first ? SolidBooleanPipeline.InputRepairModes.AutoRepair : SolidBooleanPipeline.InputRepairModes.Refuse };
                Assert.True(p.Compute(), p.Error);
                Assert.NotEmpty(p.Report.RepairedInputs);
                Assert.True(Invariance.Volume(p.Result) > 217);
                AssertMarked(p, 0);
            }
            Index3i t = single.GetTriangle(0);
            single.AppendTriangle(single.AppendVertex(single.GetVertex(t.a)), single.AppendVertex(single.GetVertex(t.b)), single.AppendVertex(single.GetVertex(t.c)));
            p = new SolidBooleanPipeline(single, other, Ops.Union) { RepairOnRefusal = true };
            Assert.True(p.Compute(), p.Error);
            Assert.NotEmpty(p.Report.RepairedInputs);
            Assert.Empty(p.Report.InputsWithFilledHollows);
        }

        // by default a repaired result with such a hollow is refused and handed over, and one without a repair is marked
        [Fact]
        public void ByDefault_ARepairedResultWithAFilledHollow_IsRefused()
        {
            DMesh3 open = Stored(2, 1);
            Add(open, Box(0, 1, false, 20), 1);
            open.RemoveTriangle(open.MaxTriangleID - 1);
            var p = new SolidBooleanPipeline(open, Box(0, 1, false, 10), Ops.Union);
            Assert.False(p.Compute());
            Assert.True(p.Result == null && p.Report.RepairResultRefused);
            Assert.Equal(218, Invariance.Volume(p.Report.UnconfirmedResult), 9);
            Assert.Contains(p.Report.Route, r => r.Change.Contains("fill a hollow space of input 0"));
            AssertMarked(Run(Stored(2, 1), Box(0, 1, false, 10), Ops.Union), 0);
        }

        // the repair takes the repeated triangles out and has nothing else to do: its copy is used
        [Theory]
        [InlineData(1, 1)] [InlineData(1, 3)] [InlineData(3, 1)]
        public void ASolidWithRepeatedTriangles_IsAnswered(int triangles, int times)
        {
            foreach (Similarity s in Similarity.All())
                foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                    DMesh3 a = Box(0, 6);
                    for (int k = 0; k < triangles; ++k)
                        for (int i = 0; i < times; ++i) {
                            Index3i t = a.GetTriangle(k);
                            a.AppendTriangle(a.AppendVertex(a.GetVertex(t.a)), a.AppendVertex(a.GetVertex(t.b)), a.AppendVertex(a.GetVertex(t.c)));
                        }
                    var p = new SolidBooleanPipeline(Invariance.Transformed(a, s), Invariance.Transformed(Box(4, 8), s), op) { RepairOnRefusalRefuseNotConfirmed = times == 1 };     // (a triangle there four times changes the winding number near it: 1 % looks wrong)
                    Assert.True(p.Compute(), s + " " + p.Status + " " + p.Error);
                    Assert.Equal(0, Assert.Single(p.Report.RepairedInputs).Index);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                    double volume = op == Ops.Union ? 272 : op == Ops.Intersection ? 8 : 208;
                    Assert.InRange(Invariance.Volume(p.Result) / Math.Pow(s.Scale, 3), volume * (1 - 1e-6), volume * (1 + 1e-6));
                }
        }

        // several solids in one call (its own route for many inputs too)
        [Fact]
        public void ManyInputs_AreNamedByTheirIndex()
        {
            var inputs = Enumerable.Range(0, 12).Select(i => i == 5 || i == 9 ? Stored(2, 1) : Box(0, 6)).ToList();
            for (int i = 0; i < inputs.Count; ++i)
                MeshTransforms.Translate(inputs[i], new Vector3d(10 * i, 0, 0));
            var p = new SolidBooleanPipeline(inputs, Ops.Union);
            Assert.True(p.Compute(), p.Error);
            AssertMarked(p, 5, 9);
        }

        // the other input is not at the walls of the hollow (or everywhere at them), but its surface runs through it: a rod, a body that floats in it, a lining over the walls
        [Theory]
        [InlineData("rod", ExactMeshBoolean.Operations.Intersection, false, true)]
        [InlineData("rod", ExactMeshBoolean.Operations.Difference, true, true)]
        [InlineData("floating", ExactMeshBoolean.Operations.Intersection, false, true)]
        [InlineData("floating", ExactMeshBoolean.Operations.Difference, true, true)]
        [InlineData("lining", ExactMeshBoolean.Operations.Union, false, true)]
        [InlineData("lining", ExactMeshBoolean.Operations.Difference, false, true)]
        [InlineData("same", ExactMeshBoolean.Operations.Union, false, true)]
        [InlineData("filling", ExactMeshBoolean.Operations.Union, false, false)]
        [InlineData("wall", ExactMeshBoolean.Operations.Intersection, false, false)]
        public void AnInputThatRunsThroughTheHollow(string other, ExactMeshBoolean.Operations op, bool swap, bool marked)
        {
            DMesh3 box(double a, double b, bool inward = false)
            {
                DMesh3 m = DegenerateFamilies.Box(a * Vector3d.One, b * Vector3d.One);
                if (inward)
                    m.ReverseOrientation();
                return m;
            }
            DMesh3 hollow = box(0, 10), second = null;
            MeshEditor.Append(hollow, box(0, 10));
            MeshEditor.Append(hollow, box(2, 8, true));
            switch (other) {
                case "rod": second = DegenerateFamilies.Box(new Vector3d(4, 4, -1), new Vector3d(6, 6, 11)); break;
                case "floating": second = box(4, 6); break;
                case "lining": second = box(1.5, 8.5); MeshEditor.Append(second, box(3, 7, true)); break;
                case "same": second = new DMesh3(hollow); break;
                case "filling": second = box(2, 8); break;
                case "wall": second = box(9, 11); break;
            }
            var p = new SolidBooleanPipeline(swap ? second : hollow, swap ? hollow : second, op);
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(marked, p.Report.InputsWithFilledHollows.Contains(swap ? 1 : 0));
            Assert.Equal(marked, p.Report.RepairVolumeNotConfirmed);
        }

        // the quick question before the search: another first corner, corners of their own and -0.0 are no difference
        [Fact]
        public void RepeatedTriangles_AreSeenBeforeTheSearch()
        {
            DMesh3 m = DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One);
            Assert.False(SolidBooleanPipeline.FilledHollows.MayRepeatTriangles(m));
            foreach (int t in new[] { 0, 5, 11 }) {
                var copy = new DMesh3(m);
                Index3i v = m.GetTriangle(t);
                Vector3d at(int id)
                {
                    Vector3d p = m.GetVertex(id);
                    return new Vector3d(p.x == 0 ? -0.0 : p.x, p.y == 0 ? -0.0 : p.y, p.z);
                }
                copy.AppendTriangle(copy.AppendVertex(at(v.b)), copy.AppendVertex(at(v.c)), copy.AppendVertex(at(v.a)));
                Assert.True(SolidBooleanPipeline.FilledHollows.MayRepeatTriangles(copy));
            }
        }

        // the whole file inside out: the space of the hollow is behind its walls, not in front of them. The repair turns the file and fills the hollow
        [Theory]
        [InlineData(2, 1, false)]
        [InlineData(2, 1, true)]
        [InlineData(3, 2, false)]
        [InlineData(4, 1, true)]
        public void AHollowOfAFileThatIsInsideOut_IsNotFilledWithoutAWord(int solid, int wall, bool loose)
        {
            DMesh3 m = Stored(solid, wall, loose);
            m.ReverseOrientation();
            var strict = new SolidBooleanPipeline(m, Box(10, 11), Ops.Union);
            Assert.False(strict.Compute());
            Assert.True(strict.Report.RepairResultRefused);
            var p = new SolidBooleanPipeline(m, Box(10, 11), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Error);
            AssertMarked(p, 0);
        }
    }
}
