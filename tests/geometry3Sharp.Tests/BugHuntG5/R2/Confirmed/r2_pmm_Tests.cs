using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_PolyMeshMetrics_Tests
    {

        [Fact]
        public void Compute_CollapsedZeroSizeQuad_DoesNotReportAspectBelowOne()
        {
            var mesh = new DPolyMesh();
            mesh.AppendVertex(1.0, 1.0, 1.0);
            mesh.AppendVertex(1.0, 1.0, 1.0);
            mesh.AppendVertex(1.0, 1.0, 1.0);
            mesh.AppendVertex(1.0, 1.0, 1.0);
            mesh.AppendQuad(0, 1, 2, 3);

            PolyMeshMetrics m = PolyMeshMetrics.Compute(mesh);

            Assert.Equal(1, m.Quads);
            foreach (double aspect in m.Aspects) {
                Assert.False(aspect < 1.0);
            }
        }
    }
}
