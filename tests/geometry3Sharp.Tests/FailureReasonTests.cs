using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // every false of MeshOffset.Compute() and AutoHoleFill.Apply() says why
    public class FailureReasonTests
    {
        static DMesh3 Box() => new GridBox3Generator { EdgeVertices = 5 }.Generate().MakeDMesh();

        static void Refused(MeshOffset offset, MeshOffset.Status status, string says)
        {
            Assert.False(offset.Compute());
            Assert.Equal(status, offset.ResultStatus);
            Assert.Contains(says, offset.Error);
        }

        [Fact]
        public void Offset_EveryRefusal_SaysWhy()
        {
            Refused(new MeshOffset(null, 0.1), MeshOffset.Status.InvalidInput, "null or empty");
            Refused(new MeshOffset(new DMesh3(), 0.1), MeshOffset.Status.InvalidInput, "null or empty");
            DMesh3 nan = Box();
            nan.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            Refused(new MeshOffset(nan, 0.1), MeshOffset.Status.InvalidInput, "not finite");
            DMesh3 two = Box(), other = Box();
            MeshTransforms.Translate(other, new Vector3d(0.4, 0.1, 0.05));
            MeshEditor.Append(two, other);
            Refused(new MeshOffset(two, 0.1), MeshOffset.Status.InvalidInput, "overlaps itself");
            DMesh3 open = Box();
            open.RemoveTriangle(0);
            Refused(new MeshOffset(open, 0.1), MeshOffset.Status.NotClosed, "boundary edges");
            DMesh3 inward = Box();
            inward.ReverseOrientation();
            Refused(new MeshOffset(inward, 0.1), MeshOffset.Status.InsideOut, "negative volume");
            Refused(new MeshOffset(Box(), 0), MeshOffset.Status.InvalidParameters, "invalid parameters");
            Refused(new MeshOffset(Box(), 0.1) { CancelF = () => true }, MeshOffset.Status.Cancelled, "cancelled");
            Refused(new MeshOffset(Box(), 0.1) { MaxGridNodes = 1, MaxStoredNodes = 1 }, MeshOffset.Status.GridTooLarge, "MaxGridNodes");
            Refused(new MeshOffset(Box(), -10), MeshOffset.Status.Empty, "nothing is left");
        }

        [Fact]
        public void Offset_ReusedAfterARefusal_HasNoErrorOnSuccess()
        {
            var offset = new MeshOffset(Box(), 0);
            Assert.False(offset.Compute());
            offset.Distance = 0.1;
            Assert.True(offset.Compute());
            Assert.Equal("", offset.Error);
        }

        // what the refusal of a nested shell advises does work
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Offset_NestedShell_FollowingTheAdviceWorks(bool reverse)
        {
            DMesh3 outer = Box(), inner = Box();
            MeshTransforms.Scale(inner, 0.5);
            if (reverse) inner.ReverseOrientation();
            DMesh3 input = new DMesh3(outer);
            if (reverse == false) {
                MeshEditor.Append(input, inner);
                Refused(new MeshOffset(input, 0.05), MeshOffset.Status.InvalidInput, "remove the inner shell, or reverse its orientation");
            } else
                MeshEditor.Append(input, inner);    // a hollow space
            var offset = new MeshOffset(reverse ? input : outer, 0.05);
            Assert.True(offset.Compute(), offset.Error);
        }

        static MeshTetrahedralization RefusedTets(MeshTetrahedralization tet, MeshTetrahedralization.TetStatus status, string says)
        {
            Assert.False(tet.Compute());
            Assert.Equal(status, tet.Status);
            Assert.Contains(says, tet.Error);
            if (tet.EnvelopeRefusal != null) Assert.Contains(tet.EnvelopeRefusal, tet.Error);
            if (tet.SurfaceToleranceRefusal != null) Assert.Contains(tet.SurfaceToleranceRefusal, tet.Error);
            return tet;
        }

        [Fact]
        public void Tetrahedralization_FailedWrap_SaysWhy()
        {
            DMesh3 nan = Box();
            nan.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            RefusedTets(new MeshTetrahedralization(nan), MeshTetrahedralization.TetStatus.WrapFailed, "the alpha wrap failed (InvalidInput)");
            RefusedTets(new MeshTetrahedralization(new DMesh3()), MeshTetrahedralization.TetStatus.WrapFailed, "the alpha wrap failed");
        }

        [Fact]
        public void Tetrahedralization_ErrorHoldsTheRefusalWithoutAWrapAndWithinTolerance()
        {
            DMesh3 open = new Sphere3Generator_NormalizedCube { EdgeVertices = 8 }.Generate().MakeDMesh();
            for (int i = 0; i < 6; ++i) open.RemoveTriangle(i);
            var tet = RefusedTets(new MeshTetrahedralization(open), MeshTetrahedralization.TetStatus.InputNotFollowed, "the tets do not follow the input");
            Assert.NotNull(tet.EnvelopeRefusal);
            var within = RefusedTets(new MeshTetrahedralization(open) { SurfaceTolerance = 0.01 }, MeshTetrahedralization.TetStatus.InputNotFollowed, "Within SurfaceTolerance: ");
            Assert.NotNull(within.SurfaceToleranceRefusal);
        }

        [Fact]
        public void AutoHoleFill_Refusal_SaysWhatEveryFillerSaid_AndSuccessSaysNothing()
        {
            DMesh3 mesh = Box();
            mesh.RemoveTriangle(0);
            var fill = new AutoHoleFill(mesh, new MeshBoundaryLoops(mesh)[0]);
            Assert.True(fill.Apply());
            Assert.Equal("", fill.FailureReason);
            // the loop is filled: nothing can fill it again
            Assert.False(fill.Apply());
            Assert.Contains("minimal fill: ", fill.FailureReason);
            Assert.Contains("liepa fill: ", fill.FailureReason);
            Assert.Contains("smoothed fill: ", fill.FailureReason);
        }
    }
}
