using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4653, #4654: a call that CancelF ended says "cancelled", not "not repaired" or nothing
    public class CancelMessageTests
    {
        static DMesh3 Sphere(int n = 8) => new Sphere3Generator_NormalizedCube { EdgeVertices = n }.Generate().MakeDMesh();
        static DMesh3 OpenSphere()
        {
            DMesh3 m = Sphere();
            for (int i = 0; i < 6; ++i) m.RemoveTriangle(i);
            return m;
        }
        static DMesh3 TwoSpheres()
        {
            DMesh3 a = Sphere(), b = Sphere();
            MeshTransforms.Translate(b, new Vector3d(0.7, 0.1, 0.05));
            MeshEditor.Append(a, b);
            return a;
        }
        // true from the call'th poll on
        static Func<bool> CancelAt(int call)
        {
            int n = 0;
            return () => n++ >= call;
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(3)]
        public void Repair_Cancelled_SaysSo(int call)
        {
            var repair = new MeshRobustRepair(TwoSpheres()) { CancelF = CancelAt(call) };
            Assert.False(repair.Apply());
            Assert.Equal("cancelled", repair.ResultReason);
        }

        // a CancelF that says so only once is not asked again for the reason
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(3)]
        public void Repair_CancelSaidOnce_SaysSo(int call)
        {
            int n = 0;
            Func<bool> once = () => n++ == call;
            var repair = new MeshRobustRepair(TwoSpheres()) { CancelF = once };
            // the cancel ends the whole call, or only a part of it and a later stage still succeeds: either way the caller can tell
            bool ok = repair.Apply();
            Assert.Equal(ok, repair.CutShortByCancel);
            Assert.Equal(ok ? "" : "cancelled", repair.ResultReason);
            Assert.Same(once, repair.CancelF);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(5)]
        public void Tetrahedralization_Cancelled_SaysSo(int call)
        {
            var tet = new MeshTetrahedralization(new TrivialBox3Generator().Generate().MakeDMesh()) { CancelF = CancelAt(call) };
            Assert.False(tet.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tet.Status);
            Assert.Equal("cancelled", tet.Error);
        }

        [Fact]
        public void Tetrahedralization_OpenInput_AdvisesToCloseItFirst()
        {
            var tet = new MeshTetrahedralization(OpenSphere());
            Assert.False(tet.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tet.Status);
            Assert.Contains("close it first, eg with MeshRobustRepair", tet.Error);
            Assert.DoesNotContain("finer wrap (RelativeAlpha", tet.Error);
        }

        // closed input, also as a triangle soup: a finer wrap is the advice, not closing it
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Tetrahedralization_ClosedInputNotFollowed_AdvisesAFinerWrap(bool soup)
        {
            // a block with a groove that the coarse wrap fills
            DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
                => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)) }.Generate().MakeDMesh();
            var groove = new ExactMeshBoolean(Box(0, 0, 0, 40, 38, 10), Box(-1, 19, 7, 41, 21, 11), ExactMeshBoolean.Operations.Difference);
            Assert.True(groove.Compute());
            DMesh3 input = groove.Result;
            if (soup) {
                var split = new DMesh3();
                foreach (int t in input.TriangleIndices()) {
                    Index3i tri = input.GetTriangle(t);
                    split.AppendTriangle(split.AppendVertex(input.GetVertex(tri.a)), split.AppendVertex(input.GetVertex(tri.b)), split.AppendVertex(input.GetVertex(tri.c)));
                }
                input = split;
            }
            var tet = new MeshTetrahedralization(input) { RelativeAlpha = 15, RelativeOffset = 900, Improve = false, FidelityRetries = 0 };
            Assert.False(tet.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tet.Status);
            Assert.Contains("finer wrap (RelativeAlpha", tet.Error);
            Assert.DoesNotContain("close it first", tet.Error);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(3)]
        public void AlphaWrap_Cancelled_SaysSo(int call)
        {
            var wrap = new MeshAlphaWrap(Sphere()) { CancelF = CancelAt(call) };
            Assert.False(wrap.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.Cancelled, wrap.Status);
            Assert.Equal("cancelled", wrap.Error);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(3)]
        public void WindingNumberBooleanAndSolidify_Cancelled_SaySo(int call)
        {
            var op = new MeshWindingNumberBoolean(Sphere(), TwoSpheres(), MeshWindingNumberBoolean.Operations.Union) { CancelF = CancelAt(call) };
            Assert.False(op.Compute());
            Assert.Equal("cancelled", op.ResultReason);
            var solidify = new MeshWindingNumberSolidify(OpenSphere()) { CancelF = CancelAt(call) };
            Assert.False(solidify.Compute());
            Assert.Equal("cancelled", solidify.ResultReason);
        }

        // outside the extent band both run on a scaled copy: the reason comes from the outer call
        [Fact]
        public void WindingNumberBooleanAndSolidify_ScaledRun_CancelledSaysSo()
        {
            DMesh3 big = Sphere();
            MeshTransforms.Scale(big, Math.Pow(2, 40));
            var op = new MeshWindingNumberBoolean(big, big, MeshWindingNumberBoolean.Operations.Union) { CancelF = () => true };
            Assert.False(op.Compute());
            Assert.Equal("cancelled", op.ResultReason);
            var solidify = new MeshWindingNumberSolidify(big) { CancelF = () => true };
            Assert.False(solidify.Compute());
            Assert.Equal("cancelled", solidify.ResultReason);
        }
    }
}
