using Xunit;

namespace g3.Tests.BugHuntG5.R1.OpenContract
{
    public class R1_MeshConstraints_OpenContractTests
    {
        [Fact]
        public void GetVertexConstraint_RefOverload_MissingVertex_KeepsUnconstrainedInvalidSetID()
        {
            MeshConstraints constraints = new MeshConstraints();
            VertexConstraint vc = VertexConstraint.Unconstrained;

            bool found = constraints.GetVertexConstraint(0, ref vc);

            Assert.False(found);
            Assert.False(vc.Fixed);
            Assert.Null(vc.Target);
            Assert.Equal(VertexConstraint.InvalidSetID, vc.FixedSetID);
            Assert.Equal(VertexConstraint.Unconstrained, vc);
        }
    }
}
