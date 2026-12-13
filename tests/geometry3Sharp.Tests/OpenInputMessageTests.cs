using System;
using g3;
using gs;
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

        // #2651: SolidBooleanPipeline sets AllowOpenMeshes = false itself and exposes no such option; where it forwards the boolean's
        // OpenInput text (the boolean calls the inputs open, the pipeline's own check does not: ForceGeneralizedWinding makes the
        // boolean read closed solids as open), the Error names InputRoles and InputRepair, whatever InputRepair is and for both boolean
        // call sites (the one-pass boolean and the batched union)
        [Theory]
        [InlineData(SolidBooleanPipeline.InputRepairModes.Refuse, 2, false)]
        [InlineData(SolidBooleanPipeline.InputRepairModes.AutoRepair, 2, false)]
        [InlineData(SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust, 2, false)]
        [InlineData(SolidBooleanPipeline.InputRepairModes.Refuse, 12, false)]
        [InlineData(SolidBooleanPipeline.InputRepairModes.AutoRepair, 12, false)]
        [InlineData(SolidBooleanPipeline.InputRepairModes.Refuse, 4, true)]
        [InlineData(SolidBooleanPipeline.InputRepairModes.AutoRepair, 12, true)]
        public void SolidBooleanPipeline_ForwardedOpenInput_NamesItsOwnOptionsOnly(SolidBooleanPipeline.InputRepairModes mode, int count, bool batched)
        {
            var inputs = new System.Collections.Generic.List<DMesh3>();
            for (int i = 0; i < count; ++i) {
                var b = Box(1, false);
                for (int v = 0; v < b.MaxVertexID; ++v)
                    b.SetVertex(v, b.GetVertex(v) + new Vector3d(i * 0.5, 0, 0));
                inputs.Add(b);
            }
            var op = new SolidBooleanPipeline(inputs, ExactMeshBoolean.Operations.Union) { InputRepair = mode, ConfigureBoolean = o => o.ForceGeneralizedWinding = true };
            if (batched)
                op.BatchUnion = SolidBooleanPipeline.BatchUnionModes.ForceBatched;
            op.Compute();
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, op.Status);
            Assert.DoesNotContain("AllowOpenMeshes", op.Error);
            Assert.Contains("InputRoles", op.Error);
            Assert.Contains("InputRepair", op.Error);
        }
    }
}
