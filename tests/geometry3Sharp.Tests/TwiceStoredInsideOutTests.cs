using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #4035: a solid that is stored several times with the same orientation, inside out. In front of its triangles the winding number
    /// is minus the number of copies; an even number was not counted as inside-out, and the solid vanished with Success.
    /// </summary>
    public class TwiceStoredInsideOutTests
    {
        static DMesh3 Box(double lo, double hi, Vector3d shift = default(Vector3d))
        {
            var box = new AxisAlignedBox3d(new Vector3d(lo, lo, lo) + shift, new Vector3d(hi, hi, hi) + shift);
            return new TrivialBox3Generator() { Box = new Box3d(box) }.Generate().MakeDMesh();
        }

        static DMesh3 Inverted(DMesh3 mesh)
        {
            var copy = new DMesh3(mesh);
            foreach (int t in copy.TriangleIndices().ToList())
                copy.ReverseTriOrientation(t);
            return copy;
        }

        static DMesh3 Together(params DMesh3[] parts)
        {
            var all = new DMesh3(parts[0]);
            var editor = new MeshEditor(all);
            for (int i = 1; i < parts.Length; ++i)
                editor.AppendMesh(parts[i]);
            return all;
        }

        /// <summary> the box (0,0,0)-(2,2,2), inside out, stored this many times </summary>
        static DMesh3 Stored(int copies) => Together(Enumerable.Range(0, copies).Select(_ => Inverted(Box(0, 2))).ToArray());

        static DMesh3 Apart() => Box(0, 1, new Vector3d(5, 0, 0));

        static SolidBooleanPipeline Pipeline(DMesh3 a, DMesh3 b, Ops op, bool repair = false) =>
            new SolidBooleanPipeline(new List<DMesh3> { a, b }, op) { RepairOnRefusal = repair };

        static void AssertRefused(SolidBooleanPipeline p)
        {
            Assert.False(p.Compute(), "Success");
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.InsideOutInput, p.Status);
            Assert.Null(p.Result);
        }

        [Theory]
        [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)]
        public void Union_IsRefused(int copies) => AssertRefused(Pipeline(Stored(copies), Apart(), Ops.Union));

        [Theory]
        [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)]
        public void Union_WithRepairOnRefusal_KeepsTheSolid(int copies)
        {
            SolidBooleanPipeline p = Pipeline(Stored(copies), Apart(), Ops.Union, repair: true);
            Assert.True(p.Compute(), p.Status + ": " + p.Error);
            Assert.Equal(9, ResultChecks.Volume(p.Result), 12);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
        }

        // the repaired result is the same bit for bit at the 2^k scales
        [Theory]
        [InlineData(1024)] [InlineData(1.0 / 1024)]
        public void Union_WithRepairOnRefusal_IsBitIdentical_AtPowerOfTwoScales(double scale)
        {
            SolidBooleanPipeline one = Pipeline(Stored(2), Apart(), Ops.Union, repair: true);
            Assert.True(one.Compute(), one.Error);
            Similarity s = scale > 1 ? Similarity.Pow2Large : Similarity.Pow2Small;
            SolidBooleanPipeline scaled = Pipeline(Invariance.Transformed(Stored(2), s), Invariance.Transformed(Apart(), s), Ops.Union, repair: true);
            Assert.True(scaled.Compute(), scaled.Error);
            Assert.Equal("", Invariance.Difference(one.Result, Invariance.MappedBack(scaled.Result, s)));
        }

        [Theory]
        [InlineData(Ops.Union, false)] [InlineData(Ops.Intersection, false)] [InlineData(Ops.Difference, false)]
        [InlineData(Ops.Union, true)] [InlineData(Ops.Intersection, true)] [InlineData(Ops.Difference, true)]
        public void EveryOperation_OnEitherSide_IsRefused(Ops op, bool second)
        {
            DMesh3 twice = Stored(2), other = Box(1, 3);
            AssertRefused(second ? Pipeline(other, twice, op) : Pipeline(twice, other, op));
        }

        [Fact]
        public void BesideABodyThatIsRight_IsRefused()
        {
            DMesh3 mesh = Together(Stored(2), Box(0, 1, new Vector3d(-5, 0, 0)));
            AssertRefused(Pipeline(mesh, Apart(), Ops.Union));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Union_IsRefused_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            AssertRefused(Pipeline(Invariance.Transformed(Stored(2), s), Invariance.Transformed(Apart(), s), Ops.Union));
        }

        // one copy is one shell; several copies meet in every edge, so that each of their triangles is a shell of its own
        [Theory]
        [InlineData(1, 1)] [InlineData(2, 24)] [InlineData(3, 36)] [InlineData(4, 48)]
        public void Boolean_CountsTheShells_AndRepeats(int copies, int shells)
        {
            var op = new ExactMeshBoolean(Stored(copies), Apart(), Ops.Union) { CountInsideOutCells = true, RefuseInsideOutInputs = false, ReadOneSide = false };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(shells, op.InsideOutCells);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(shells, op.InsideOutCells);
        }

        // a body stored with both sides inside the doubled inverted box: its triangles share one ray (#3775), whose -2 counts for
        // each of them
        [Fact]
        public void CancelledPairsInFrontOfMinusTwo_AreCounted_WithAndWithoutTheSharedRay()
        {
            DMesh3 mesh = Together(Stored(2), Box(0.5, 1.5), Inverted(Box(0.5, 1.5)));
            var counts = new List<int>();
            foreach (bool each in new[] { false, true }) {
                var op = new ExactMeshBoolean(mesh, Apart(), Ops.Union) { CountInsideOutCells = true, RefuseInsideOutInputs = false, ReadOneSide = false, NoCancelledPatches = each };
                Assert.True(op.Compute(), op.Error);
                counts.Add(op.InsideOutCells);
            }
            Assert.Equal(new[] { 48, 48 }, counts);
        }

        // what is right stays accepted: a solid stored twice the right way round, and a hollow space
        [Fact]
        public void RightOnes_AreStillAccepted()
        {
            SolidBooleanPipeline twice = Pipeline(Together(Box(0, 2), Box(0, 2)), Apart(), Ops.Union);
            Assert.True(twice.Compute(), twice.Status + ": " + twice.Error);
            Assert.Equal(9, ResultChecks.Volume(twice.Result), 12);
            SolidBooleanPipeline hollow = Pipeline(Together(Box(0, 3), Inverted(Box(1, 2))), Apart(), Ops.Union);
            Assert.True(hollow.Compute(), hollow.Status + ": " + hollow.Error);
            Assert.Equal(27 - 1 + 1, ResultChecks.Volume(hollow.Result), 12);
        }

        // the swept volume refuses an inside-out tool by the same count
        [Fact]
        public void SweptVolume_IsRefused()
        {
            var sweep = new ExactMeshSweptVolume(Stored(2), new Vector3d(5, 0, 0));
            Assert.False(sweep.Compute(), "Success");
            Assert.Equal(SweepStatus.InsideOut, sweep.Status);
        }
    }
}
