using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> the volume check that the pipeline fuzzer judges booleans by </summary>
    public class BooleanVolumeCheckTests
    {
        static DMesh3 Box(double a, double b, bool inward = false, double x = 0)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(a + x, a, a), new Vector3d(b + x, b, b))), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0 != inward)
                m.ReverseOrientation();
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        // the volume check of the fuzzer: a body inside another one counts once, and a union that loses a part is still found
        [Fact]
        public void TheVolumeCheck_CountsCoveredSpaceOnce_AndStillFindsALoss()
        {
            DMesh3 nested = Join(Box(0, 10), Box(3, 6)), hollow = Join(Box(0, 10), Box(3, 6, true)), tool = Box(10.5, 12);
            Assert.Equal(1000, BooleanVolumeCheck.CoveredVolume(nested), 9);
            Assert.Equal(1000 - 27, BooleanVolumeCheck.CoveredVolume(hollow), 9);
            Assert.Equal(1000 - 27 + 1, BooleanVolumeCheck.CoveredVolume(Join(Box(0, 10), Box(3, 6, true), Box(4, 5))), 9);
            Assert.Equal(1000 + 27, BooleanVolumeCheck.CoveredVolume(Join(Box(0, 10), Box(3, 6, false, 20))), 9);
            Assert.Equal(Invariance.Volume(tool), BooleanVolumeCheck.CoveredVolume(tool));

            const ExactMeshBoolean.Operations union = ExactMeshBoolean.Operations.Union;
            Assert.Null(BooleanVolumeCheck.Check(nested, tool, union, Join(Box(0, 10), Box(10.5, 12))));
            Assert.Null(BooleanVolumeCheck.Check(hollow, tool, union, Join(Box(0, 10), Box(3, 6, true), Box(10.5, 12))));
            // planted: 1 % of the body gone, the hollow space filled, and the body inside counted twice
            Assert.NotNull(BooleanVolumeCheck.Check(nested, tool, union, Join(Box(0.034, 10), Box(10.5, 12)), gridCell: 0));
            Assert.NotNull(BooleanVolumeCheck.Check(hollow, tool, union, Join(Box(0, 10), Box(10.5, 12))));
            Assert.NotNull(BooleanVolumeCheck.Check(nested, tool, union, Join(Box(0, 10), Box(3, 6), Box(10.5, 12))));
            Assert.NotNull(BooleanVolumeCheck.Check(nested, tool, union, Box(3, 6)));
        }

        // a whole operand gone: the check with the summed volume saw it (10^3 + 27 apart from 1000), so the one with the covered volume has to
        [Fact]
        public void TheVolumeCheck_FindsALostOperand_WhereTheBoxesDoNotOverlap()
        {
            DMesh3 nested = Join(Box(0, 10), Box(3, 6)), small = Box(0, 9, false, 12), body = Box(0, 10);
            const ExactMeshBoolean.Operations union = ExactMeshBoolean.Operations.Union, difference = ExactMeshBoolean.Operations.Difference, intersection = ExactMeshBoolean.Operations.Intersection;
            Assert.Null(BooleanVolumeCheck.Check(nested, small, union, Join(body, small)));
            Assert.NotNull(BooleanVolumeCheck.Check(nested, small, union, body));
            Assert.NotNull(BooleanVolumeCheck.Check(nested, small, union, small));
            Assert.Null(BooleanVolumeCheck.Check(nested, small, difference, body));
            Assert.NotNull(BooleanVolumeCheck.Check(nested, small, difference, Box(0, 9)));
            // an overlap of 1 x 9 x 9 at most
            DMesh3 near = Box(0, 9, false, 9);
            Assert.Null(BooleanVolumeCheck.Check(nested, near, intersection, Box(0, 4)));
            Assert.NotNull(BooleanVolumeCheck.Check(nested, near, intersection, Box(0, 5)));
            // the inner body adds nothing to the overlap (6^3, not 6^3 + 2^3), and the overlap is no more than either operand
            DMesh3 across = Box(4, 14), around = Box(-1, 11), hollow = Join(Box(0, 10), Box(3, 6, true));
            Assert.Null(BooleanVolumeCheck.Check(nested, across, intersection, Box(4, 10)));
            Assert.NotNull(BooleanVolumeCheck.Check(nested, across, intersection, Box(0, 6.055)));
            Assert.Null(BooleanVolumeCheck.Check(hollow, around, intersection, hollow));
            Assert.NotNull(BooleanVolumeCheck.Check(hollow, around, intersection, Box(0, 9.967)));
        }
    }
}
