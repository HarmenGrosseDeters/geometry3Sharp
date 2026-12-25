using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshEnvelope_B_Tests
    {
        [Fact]
        public void CollinearTriangle_GetsAPrismAroundItsLongestEdge_InEveryCornerOrder()
        {
            Vector3d a = new Vector3d(0, 0.8, 0.3), b = new Vector3d(0.6, 1.2, 1.1), c = new Vector3d(0.3, 1, 0.7);
            Vector3d[][] orders = { new[] { b, a, c }, new[] { a, c, b }, new[] { c, b, a }, new[] { a, b, c }, new[] { b, c, a }, new[] { c, a, b } };
            foreach (Vector3d[] v in orders) {
                var mesh = new DMesh3();
                mesh.AppendTriangle(mesh.AppendVertex(v[0]), mesh.AppendVertex(v[1]), mesh.AppendVertex(v[2]));
                var envelope = new MeshEnvelope(mesh, 0.01);
                Assert.Equal(EnvelopeStatus.Ready, envelope.Status);
                Assert.True(envelope.Contains(c));
                Assert.True(envelope.ContainsTriangle(a, b, c));
            }
        }
    }
}
