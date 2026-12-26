using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// RepairOnRefusal of an input refused as inside out: the repair takes what has a negative winding number for solid, so a hollow
    /// stored more often than the solid around it is filled. The input does not say what was meant; the result must say so.
    /// </summary>
    public class RepairFilledShellMarkTests
    {
        static DMesh3 Cube(double lo, double hi) =>
            new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(lo, lo, lo), new Vector3d(hi, hi, hi))) }.Generate().MakeDMesh();

        static DMesh3 Inverted(DMesh3 mesh)
        {
            var copy = new DMesh3(mesh);
            copy.ReverseOrientation();
            return copy;
        }

        static DMesh3 Together(IEnumerable<DMesh3> parts)
        {
            var all = new DMesh3(parts.First());
            var editor = new MeshEditor(all);
            foreach (DMesh3 part in parts.Skip(1))
                editor.AppendMesh(part);
            return all;
        }

        /// <summary> the box (0,0,0)-(6,6,6) stored this many times, and in it the hollow (2,2,2)-(4,4,4) stored this many times </summary>
        static DMesh3 Stored(int solid, int hollow) =>
            Together(Enumerable.Range(0, solid).Select(_ => Cube(0, 6)).Concat(Enumerable.Range(0, hollow).Select(_ => Inverted(Cube(2, 4)))));

        static SolidBooleanPipeline Run(DMesh3 mesh, DMesh3 other)
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { mesh, other }, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Status + ": " + p.Error);
            return p;
        }

        [Theory]
        [InlineData(2, 3)] [InlineData(2, 5)] [InlineData(3, 4)] [InlineData(3, 6)] [InlineData(4, 5)] [InlineData(4, 7)]
        public void AFilledHollow_IsMarked(int solid, int hollow)
        {
            SolidBooleanPipeline p = Run(Stored(solid, hollow), Cube(8, 9));
            Assert.Equal(217, ResultChecks.Volume(p.Result), 9);
            Assert.True(p.Report.RepairedInputs.Single().UnclearShellsFilled > 0);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // with the default such a result is refused: the refusal says why
        [Fact]
        public void AFilledHollow_IsRefusedByDefault_AndNamed()
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { Stored(2, 3), Cube(8, 9) }, Ops.Union);
            Assert.False(p.Compute());
            Assert.True(p.Report.RepairResultRefused);
            Assert.Equal(217, ResultChecks.Volume(p.Report.UnconfirmedResult), 9);
            Assert.Contains("may be a hollow space", p.Report.Route.Last(r => r.Name == "RepairOnRefusal").Change);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AFilledHollow_IsMarked_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            SolidBooleanPipeline p = Run(Invariance.Transformed(Stored(2, 3), s), Invariance.Transformed(Cube(8, 9), s));
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // the run stops at the first input that it refuses, so the inside-out one may not be the reason of the refusal: another input has
        // a hole (behind or before it in the list) or a flipped triangle, or the hole is in the same mesh
        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)] [InlineData(3)]
        public void AFilledHollow_IsMarked_AlsoWhereAnotherDefectIsRefusedFirst(int scene)
        {
            DMesh3 open = Cube(8, 9), flipped = Cube(8, 9), far = Cube(12, 13);
            open.RemoveTriangle(open.TriangleIndices().First());
            flipped.ReverseTriOrientation(0);
            DMesh3 hollow = Stored(2, 3);
            var inputs = scene == 0 ? new List<DMesh3> { hollow, open } : scene == 1 ? new List<DMesh3> { open, hollow }
                : scene == 2 ? new List<DMesh3> { hollow, flipped } : new List<DMesh3> { Together(new[] { hollow, new DMesh3(open, true) }), far };
            var first = new SolidBooleanPipeline(inputs, Ops.Union) { RepairOnRefusal = false };
            Assert.False(first.Compute());
            Assert.NotEqual(SolidBooleanPipeline.PipelineStatus.InsideOutInput, first.Status);
            var p = new SolidBooleanPipeline(inputs, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Status + ": " + p.Error);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a shell filled in an input without a negative winding number, here one with a hole, is only reported, as before
        [Fact]
        public void AShellFilledInAnOpenInput_IsNotMarkedForIt()
        {
            DMesh3 outer = Cube(0, 6);
            outer.RemoveTriangle(outer.TriangleIndices().First());
            SolidBooleanPipeline p = Run(Together(new[] { outer, Cube(2, 4) }), Cube(8, 9));
            Assert.Equal(1, p.Report.RepairedInputs.Single().UnclearShellsFilled);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // a solid stored several times inside out has no hollow, and an inside-out body with a hollow stored more often has a filled one
        [Fact]
        public void AnInsideOutFile_IsMarkedOnlyForAHollow()
        {
            for (int copies = 1; copies <= 4; ++copies) {
                SolidBooleanPipeline p = Run(Together(Enumerable.Range(0, copies).Select(_ => Inverted(Cube(0, 6)))), Cube(8, 9));
                Assert.Equal(217, ResultChecks.Volume(p.Result), 9);
                Assert.False(p.Report.RepairVolumeNotConfirmed);
            }
            Assert.True(Run(Inverted(Stored(2, 3)), Cube(8, 9)).Report.RepairVolumeNotConfirmed);
        }

        // no shell filled: a hollow that the repair keeps, and a hollow body that is inside out as a whole
        [Fact]
        public void AKeptHollow_IsNotMarkedForIt()
        {
            SolidBooleanPipeline whole = Run(Inverted(Together(new[] { Cube(0, 6), Inverted(Cube(2, 4)) })), Cube(8, 9));
            Assert.Equal(209, ResultChecks.Volume(whole.Result), 9);
            Assert.Equal(0, whole.Report.RepairedInputs.Single().UnclearShellsFilled);
            Assert.False(whole.Report.RepairVolumeNotConfirmed);
        }
    }
}
