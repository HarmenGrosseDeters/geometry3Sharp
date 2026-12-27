using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> the vertex normals of the generators against the faces next to them </summary>
    public class GeneratorNormalsTests
    {
        static IEnumerable<MeshGenerator> Separate()
        {
            yield return new Radial3DArrowGenerator();
            yield return new CappedCylinderGenerator() { NoSharedVertices = true };
            yield return new CappedCylinderGenerator() { NoSharedVertices = true, EndAngleDeg = 90 };
            yield return new ConeGenerator() { NoSharedVertices = true };
            yield return new OpenCylinderGenerator();
            yield return new TrivialDiscGenerator();
            yield return new PuncturedDiscGenerator();
            yield return new TrivialRectGenerator();
            yield return new GriddedRectGenerator();
            yield return new RoundRectGenerator();
            yield return new Sphere3Generator_NormalizedCube();
        }

        // one normal per vertex at sharp edges: it need not fit every face, but the faces on average
        static IEnumerable<MeshGenerator> Shared()
        {
            yield return new Radial3DArrowGenerator() { NoSharedVertices = false };
            yield return new TrivialBox3Generator();
            yield return new GridBox3Generator();
            yield return new CappedCylinderGenerator();
            yield return new ConeGenerator();
            yield return new Cylinder3Generator();
        }

        [Fact]
        public void NormalsFitEveryFaceWhereVerticesAreNotShared()
        {
            foreach (MeshGenerator g in Separate()) {
                DMesh3 m = g.Generate().MakeDMesh();
                foreach (int t in m.TriangleIndices()) {
                    if (m.GetTriArea(t) < 1e-10) continue;
                    foreach (int v in m.GetTriangle(t).array)
                        Assert.True(((Vector3d)m.GetVertexNormal(v)).Dot(m.GetTriNormal(t)) > 0.9, g.GetType().Name + " vertex " + v);
                }
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void NormalsPointOutwardAlsoForClockwiseTriangles(bool clockwise)
        {
            foreach (MeshGenerator g in Shared()) {
                g.Clockwise = clockwise;
                DMesh3 m = g.Generate().MakeDMesh();
                foreach (int v in m.VertexIndices()) {
                    Vector3d faces = MeshNormals.QuickCompute(m, v);
                    bool hasFace = false;
                    foreach (int t in m.VtxTrianglesItr(v))
                        hasFace = hasFace || m.GetTriArea(t) > 1e-10;
                    if (hasFace)
                        Assert.True((clockwise ? -1 : 1) * ((Vector3d)m.GetVertexNormal(v)).Dot(faces) > 0.3, g.GetType().Name + " vertex " + v);
                }
            }
        }
    }
}
