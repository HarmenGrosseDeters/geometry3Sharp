using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR8.Confirmed
{
    public class UVMapsR8Tests
    {
        // a closed, lumpy sphere of 588 well-shaped triangles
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

        // 500 separate unit squares
        static DMesh3 squares(out Vector2d[] uv)
        {
            var m = new DMesh3();
            var list = new System.Collections.Generic.List<Vector2d>();
            for (int i = 0; i < 500; ++i) {
                int b = m.VertexCount;
                foreach (var q in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) }) {
                    m.AppendVertex(new Vector3d(q.x + 3 * i, q.y, 0));
                    list.Add(q);
                }
                m.AppendTriangle(b, b + 1, b + 2);
                m.AppendTriangle(b, b + 2, b + 3);
            }
            uv = list.ToArray();
            return m;
        }

        [Fact]
        public void UVPacker_PaddingThatCannotBeMet_ChartsKeepArea()
        {
            DMesh3 m = squares(out Vector2d[] uv);
            var packer = new UVPacker(m) { UV = uv, Padding = 0.05 };
            ParameterizationResult r = packer.Compute();
            Assert.True(!r.Succeeded || packer.Coverage > 0.05, r.Status + " with coverage " + packer.Coverage);
        }

        [Fact]
        public void UVAtlasGenerator_PaddingThatCannotBeMet_ChartsKeepArea()
        {
            var atlas = new UVAtlasGenerator(squares(out _)) { Padding = 0.05 };
            bool ok = atlas.Compute();
            Assert.True(!ok || atlas.Coverage > 0.05, atlas.Status + " with coverage " + atlas.Coverage);
        }
    }
}
