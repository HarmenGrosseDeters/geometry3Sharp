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
        // true from the call'th poll on, or at that poll only
        static Func<bool> CancelAt(int call, bool once)
        {
            int n = 0;
            return () => { int i = n++; return once ? i == call : i >= call; };
        }

        [Theory]
        [InlineData(0, false)]
        [InlineData(1, false)]
        [InlineData(0, true)]
        [InlineData(2, true)]
        public void Repair_Cancelled_SaysSo(int call, bool once)
        {
            var repair = new MeshRobustRepair(TwoSpheres()) { CancelF = CancelAt(call, once) };
            Assert.False(repair.Apply());
            Assert.Equal("cancelled", repair.ResultReason);
        }

        // a cancel that is answered once must not let a fallback go on and succeed by another path
        [Fact]
        public void Repair_OneShotCancel_DoesNotFallBackToAnotherStage()
        {
            var repair = new MeshRobustRepair(TwoSpheres());
            Func<bool> once = CancelAt(1, true);
            repair.CancelF = once;
            Assert.False(repair.Apply());
            Assert.Equal("cancelled", repair.ResultReason);
            Assert.False(repair.UsedSolidify);
            Assert.False(repair.UsedAlphaWrap);
            Assert.Same(once, repair.CancelF);      // (the caller's function is back after the call)
        }

        [Theory]
        [InlineData(0)]
        [InlineData(5)]
        public void Tetrahedralization_Cancelled_SaysSo(int call)
        {
            var tet = new MeshTetrahedralization(new TrivialBox3Generator().Generate().MakeDMesh()) { CancelF = CancelAt(call, false) };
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

        [Theory]
        [InlineData(0)]
        [InlineData(3)]
        public void AlphaWrap_Cancelled_SaysSo(int call)
        {
            var wrap = new MeshAlphaWrap(Sphere()) { CancelF = CancelAt(call, false) };
            Assert.False(wrap.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.Cancelled, wrap.Status);
            Assert.Equal("cancelled", wrap.Error);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(3)]
        public void WindingNumberBooleanAndSolidify_Cancelled_SaySo(int call)
        {
            var op = new MeshWindingNumberBoolean(Sphere(), TwoSpheres(), MeshWindingNumberBoolean.Operations.Union) { CancelF = CancelAt(call, false) };
            Assert.False(op.Compute());
            Assert.Equal("cancelled", op.ResultReason);
            var solidify = new MeshWindingNumberSolidify(OpenSphere()) { CancelF = CancelAt(call, false) };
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
