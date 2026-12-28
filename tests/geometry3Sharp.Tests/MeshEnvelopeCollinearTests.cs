using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshEnvelope and triangles whose corners lie on one line (bug hunt wave R3): the offset of the third corner from the longest edge is rounding noise, and a
    /// normal made from it could point along the edge, so that the whole envelope was refused as TooThin.
    /// </summary>
    public class MeshEnvelopeCollinearTests
    {
        static MeshEnvelope Envelope(Vector3d a, Vector3d b, Vector3d c, double epsilon)
        {
            var mesh = new DMesh3();
            mesh.AppendTriangle(mesh.AppendVertex(a), mesh.AppendVertex(b), mesh.AppendVertex(c));
            return new MeshEnvelope(mesh, epsilon);
        }

        [Fact]
        public void ACollinearTriangle_IsContained_InEveryCornerOrderAndFrame()
        {
            var a0 = new Vector3d(0, 0.8, 0.3);
            var b0 = new Vector3d(0.6, 1.2, 1.1);
            var c0 = new Vector3d(0.3, 1, 0.7);
            foreach (Similarity s in Similarity.All()) {
                Vector3d a = s.Apply(a0), b = s.Apply(b0), c = s.Apply(c0);
                double eps = s.ApplyLength(0.01);
                foreach (Vector3d[] v in new[] { new[] { a, b, c }, new[] { a, c, b }, new[] { b, a, c }, new[] { b, c, a }, new[] { c, a, b }, new[] { c, b, a } }) {
                    MeshEnvelope envelope = Envelope(v[0], v[1], v[2], eps);
                    Assert.Equal(EnvelopeStatus.Ready, envelope.Status);
                    Assert.True(envelope.ContainsTriangle(a, b, c), s.Name);
                    // and it is the envelope of the segment: nothing beyond epsilon of it
                    Vector3d side = (b - a).Cross(Vector3d.AxisX).Normalized;
                    Assert.True(envelope.Contains(c + 0.5 * eps * side), s.Name);
                    Assert.False(envelope.Contains(c + 1.01 * eps * side), s.Name);
                    Assert.False(envelope.Contains(b + 1.01 * eps * (b - a).Normalized), s.Name);
                }
            }
        }

        [Fact]
        public void ATriangleWithARealHeight_IsNotTakenForASegment()
        {
            // 3 % of its length off the line, three times epsilon: the prism of the longest edge alone could not hold it
            var a = new Vector3d(0, 0, 0);
            var b = new Vector3d(1, 0, 0);
            var c = new Vector3d(0.5, 0, 0.03);
            MeshEnvelope envelope = Envelope(a, b, c, 0.01);
            Assert.Equal(EnvelopeStatus.Ready, envelope.Status);
            Assert.True(envelope.ContainsTriangle(a, b, c));
            Assert.False(envelope.Contains(new Vector3d(0.5, 0.0101, 0.01)));
        }

        // 0.9e-12 off the line, but most of the smallest epsilon that is accepted here: taken for a segment, the slab could not hold it
        [Fact]
        public void ATinyHeight_AtTheSmallestEpsilon_IsNotTakenForASegment()
        {
            var a = new Vector3d(0, 0, 0);
            var b = new Vector3d(1, 0, 0);
            var c = new Vector3d(0.9, 0, 0.9e-12);
            MeshEnvelope envelope = Envelope(a, b, c, 1.4e-12);
            Assert.Equal(EnvelopeStatus.Ready, envelope.Status);
            Assert.True(envelope.ContainsTriangle(a, b, c));
        }

        // the middle of an edge between points with one decimal; all were refused (a random search finds one in 15,000 to 35,000)
        [Theory]
        [InlineData(0, 1, 0.5, 0.3, 0.8, 0.1)]
        [InlineData(0.3, 0.4, 0.5, 0, 0.6, 0.1)]
        [InlineData(1, 0, 0.5, 0.8, 0.3, 0.1)]
        [InlineData(0.3, 0.8, 0.5, 0, 1, 0.1)]
        [InlineData(0.7, 0, 0.5, 0.5, 0.3, 0.1)]
        public void AMidpointTriangle_IsNotTooThin(double ax, double ay, double az, double bx, double by, double bz)
        {
            var a = new Vector3d(ax, ay, az);
            var b = new Vector3d(bx, by, bz);
            MeshEnvelope envelope = Envelope(a, (a + b) / 2, b, 0.01);
            Assert.Equal(EnvelopeStatus.Ready, envelope.Status);
            Assert.True(envelope.ContainsSegment(a, b));
        }
    }
}
