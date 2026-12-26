using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // IntrinsicCommonSubdivision.ToMesh keeps every face (#3930, package 5), also where DMesh3 refuses a third triangle on an edge
    public class IntrinsicCommonSubdivisionToMeshTests
    {
        // a flat two-sided triangle (0,0) (4,0) (2,h): obtuse at the third corner, so its long edge is flipped into a loop
        static void AddTwoSided(DMesh3 m, double h, Similarity s, double y = 0)
        {
            int a = m.AppendVertex(s.Apply(new Vector3d(0, y, 0))), b = m.AppendVertex(s.Apply(new Vector3d(4, y, 0))), c = m.AppendVertex(s.Apply(new Vector3d(2, y + h, 0)));
            m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, b);
        }

        static DMesh3 Subdivide(DMesh3 m, bool integers, out IntrinsicCommonSubdivision cs)
        {
            var T = new IntrinsicTriangulation(m);
            if (integers) T.EnableIntegerCoordinates();
            T.FlipToDelaunay();
            cs = T.ExtractCommonSubdivision();
            Assert.True(cs.Status == CommonSubdivisionStatus.Success, cs.Error);
            return cs.ToMesh();
        }

        static double Area(DMesh3 m) { return m.TriangleIndices().Sum(t => m.GetTriArea(t)); }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FlatTwoSidedTriangle_KeepsEveryFace(bool integers)
        {
            foreach (Similarity s in Similarity.All()) {
                var m = new DMesh3();
                AddTwoSided(m, 1, s);
                DMesh3 sub = Subdivide(m, integers, out IntrinsicCommonSubdivision cs);
                Assert.Equal(cs.Faces.Sum(f => f.Corners.Length - 2), sub.TriangleCount);
                Assert.True(Math.Abs(Area(sub) - Area(m)) <= 1e-4 * Area(m), s + ": " + Area(sub) + " of " + Area(m));
                Assert.True(sub.CheckValidity(true));
                // each triangle, copied or not, faces the same way as its input triangle
                int next = 0;
                foreach (IntrinsicCommonSubdivision.Face f in cs.Faces)
                    for (int k = 1; k + 1 < f.Corners.Length; ++k, ++next)
                        Assert.True(sub.GetTriNormal(next).Dot(m.GetTriNormal(f.InputTriangle)) > 0.99, s + ", triangle " + next);
                // the ids of Points stay the ids of the mesh; copies come after them, at the same places
                for (int i = 0; i < cs.Points.Count; ++i) Assert.Equal(cs.Points[i], sub.GetVertex(i));
                for (int i = cs.Points.Count; i < sub.VertexCount; ++i) Assert.Contains(sub.GetVertex(i), cs.Points);
                Assert.Equal(cs.Faces.Select(f => f.IntrinsicTriangle).OrderBy(g => g).Distinct(), sub.TriangleIndices().Select(t => sub.GetTriangleGroup(t)).OrderBy(g => g).Distinct());
            }
        }

        // beside an ordinary part, which keeps its mesh without copies
        [Fact]
        public void OrdinaryPart_HasNoCopiedVertices()
        {
            var box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0, -8, 0), new Vector3d(3, 1, 0.5)), NoSharedVertices = false };
            DMesh3 m = box.Generate().MakeDMesh();
            DMesh3 alone = Subdivide(m, false, out IntrinsicCommonSubdivision cs);
            Assert.Equal(cs.Points.Count, alone.VertexCount);
            Assert.True(alone.IsClosed());
            AddTwoSided(m, 1, Similarity.Identity);
            DMesh3 both = Subdivide(m, false, out cs);
            Assert.True(both.VertexCount > cs.Points.Count);
            Assert.True(Math.Abs(Area(both) - Area(alone) - 4) < 1e-6, Area(both) + " and " + Area(alone));
        }
    }
}
