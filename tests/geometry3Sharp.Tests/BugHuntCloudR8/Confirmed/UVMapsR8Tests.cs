using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR8.Confirmed
{
    public class UVMapsR8Tests
    {
        // a closed, lumpy sphere of 588 triangles: radius 1 to 9, angles from about 9 to 136 degrees, none degenerate
        static DMesh3 lumpySphere()
        {
            DMesh3 s = new Sphere3Generator_NormalizedCube() { EdgeVertices = 8, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in s.VertexIndices().ToList()) {
                Vector3d p = s.GetVertex(v);
                double w = Math.Sin(4 * p.x) * Math.Sin(4 * p.y) * Math.Sin(4 * p.z);
                s.SetVertex(v, p * (1 + 8 * w * w));
            }
            return s;
        }

        static int clockwise(DMesh3 m, Vector2d[] uv)
        {
            return m.TriangleIndices().Count(t => {
                Index3i i = m.GetTriangle(t);
                return !((uv[i.b] - uv[i.a]).Cross(uv[i.c] - uv[i.a]) > 0);
            });
        }

        [Fact]
        public void BoundaryFirstFlattening_Success_HasNoFlippedTriangle()
        {
            var cut = new MeshDiscCut(lumpySphere());
            Assert.True(cut.Compute());
            ParameterizationResult r = new BoundaryFirstFlattening(cut.CutMesh).Compute();
            Assert.True(!r.Succeeded || clockwise(cut.CutMesh, r.UV) == 0, r.Status + " with " + clockwise(cut.CutMesh, r.UV) + " flipped triangles");
        }

        [Fact]
        public void ConeFlattening_Success_HasNoFlippedTriangle()
        {
            var cones = new ConeFlattening(lumpySphere());
            ParameterizationResult r = cones.Compute();
            Assert.True(!r.Succeeded || clockwise(cones.CutMesh, r.UV) == 0, r.Status + " with " + clockwise(cones.CutMesh, r.UV) + " flipped triangles");
        }
    }
}
