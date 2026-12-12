using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2291: the Error of an open input named options (AllowOpenMeshes, the role Sheet) that ExactMeshPartition and ToleranceBandBoolean do not have
    public class OpenInputMessageTests
    {
        static DMesh3 Box(double s, bool open)
        {
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i)
                m.AppendVertex(new Vector3d((i & 1) * s, ((i >> 1) & 1) * s, ((i >> 2) & 1) * s));
            int[][] quads = { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };
            foreach (int[] q in quads) { m.AppendTriangle(q[0], q[1], q[2]); m.AppendTriangle(q[0], q[2], q[3]); }
            if (open) m.RemoveTriangle(0);
            return m;
        }

        static void AssertMessage(string error)
        {
            Assert.NotNull(error);
            Assert.Contains("is not closed", error);
            Assert.DoesNotContain("AllowOpenMeshes", error);
            Assert.DoesNotContain("Sheet", error);
            Assert.Contains("repair or close", error);
        }

        [Fact]
        public void ExactMeshPartition_OpenInput_NamesNoOptionItDoesNotHave()
        {
            var p = new ExactMeshPartition(new[] { Box(1, false), Box(1, true) });
            Assert.False(p.Compute());
            Assert.Equal(PartitionStatus.OpenInput, p.Status);
            AssertMessage(p.Error);
        }

        [Fact]
        public void ToleranceBandBoolean_OpenInput_NamesNoOptionItDoesNotHave()
        {
            var op = new ToleranceBandBoolean(new[] { new ToleranceSolid(null, Box(4, true)) }, ToleranceBooleanExpr.Input(0));
            Assert.False(op.Compute());
            Assert.Equal(ToleranceBandStatus.OpenInput, op.Status);
            AssertMessage(op.Error);
        }
    }
}
