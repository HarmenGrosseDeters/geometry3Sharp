using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.EnvelopeB
{
    [Trait("BugHunt", "OpenContract")]
    public class EnvelopeBTests
    {
        static void AddTriangle(DMesh3 m, Vector3d o)
        {
            int a = m.AppendVertex(o);
            int b = m.AppendVertex(o + new Vector3d(1, 0, 0));
            int c = m.AppendVertex(o + new Vector3d(0, 1, 0));
            m.AppendTriangle(a, b, c);
        }

        // The first triangle gets a polyhedron, the second (coordinates 1e7, epsilon 1e-7) is TooThin.
        // The failed envelope contains nothing, but PolyhedronCount is 1; MeshEnvelope.PrismCount is 0.
        [Fact]
        public void PolyhedronCount_AfterFailure_IsZeroLikeMeshEnvelope()
        {
            var m = new DMesh3();
            AddTriangle(m, Vector3d.Zero);
            AddTriangle(m, new Vector3d(1e7, 1e7, 0));

            var sibling = new MeshEnvelope(m, 1e-7);
            Assert.Equal(EnvelopeStatus.TooThin, sibling.Status);
            Assert.Equal(0, sibling.PrismCount);

            var env = new PolyhedralEnvelope(m, 1e-7);
            Assert.Equal(EnvelopeStatus.TooThin, env.Status);
            Assert.False(env.Contains(Vector3d.Zero));
            Assert.Equal(0, env.PolyhedronCount);
        }
    }
}
