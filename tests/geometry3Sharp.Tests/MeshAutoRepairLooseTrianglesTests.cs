using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3930: MeshAutoRepair returned true with most of the model gone if its triangles are not joined and face different ways: the cracks were closed between triangles that do not agree </summary>
    public class MeshAutoRepairLooseTrianglesTests
    {
        static DMesh3 Body(string name)
        {
            DMesh3 m = name == "ball" ? new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 7 }.Generate().MakeDMesh()
                : new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 5 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);
        }

        // every triangle for which loose says so with corners of its own, the others joined to each other; turned: the triangles that face the other way
        static DMesh3 Loose(DMesh3 m, Func<int, bool> turned, Func<int, bool> loose)
        {
            var r = new DMesh3(false, false, false, false);
            var joined = new Dictionary<int, int>();
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                var c = new int[3];
                for (int k = 0; k < 3; ++k) {
                    if (loose(t))
                        c[k] = r.AppendVertex(m.GetVertex(v[k]));
                    else if (joined.TryGetValue(v[k], out c[k]) == false)
                        joined[v[k]] = c[k] = r.AppendVertex(m.GetVertex(v[k]));
                }
                Assert.True((turned(t) ? r.AppendTriangle(c[0], c[2], c[1]) : r.AppendTriangle(c[0], c[1], c[2])) >= 0);
            }
            return r;
        }

        static void IsBody(DMesh3 body, DMesh3 m, double scale, string what)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(body.TriangleCount, m.TriangleCount);
            double v = Invariance.Volume(body);
            Assert.True(Math.Abs(Invariance.Volume(m) / Math.Pow(scale, 3) - v) < 1e-6 * v, what);
        }

        [Theory]
        [InlineData("ball", 2)]
        [InlineData("ball", 3)]
        [InlineData("ball", 5)]
        [InlineData("box", 2)]
        [InlineData("box", 3)]
        [InlineData("box", 5)]
        public void ABodyOfLooseTrianglesThatFaceDifferentWaysStaysWhole(string name, int every)
        {
            DMesh3 body = Body(name), given = Loose(body, t => t % every == 0, t => true), first = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(given, s);
                Assert.True(new MeshAutoRepair(m).Apply(), s.Name);
                IsBody(body, m, s.Scale, s.Name);
                first = first ?? m;
                if (s.IsExact)
                    Assert.True(first.IsSameMesh(Invariance.MappedBack(m, s), true, Epsilon: 0), s.Name);
            }
        }

        // the upper half loose and turned, the lower half joined
        [Theory]
        [InlineData("ball")]
        [InlineData("box")]
        public void AHalfOfLooseTrianglesFollowsTheRest(string name)
        {
            DMesh3 body = Body(name);
            Func<int, bool> upper = t => body.GetTriCentroid(t).z > 0.1;
            DMesh3 m = Loose(body, upper, upper);
            Assert.True(new MeshAutoRepair(m).Apply());
            IsBody(body, m, 1, name);
        }

        [Fact]
        public void TriangleIdsWithGaps()
        {
            DMesh3 body = Body("ball"), other = Body("box"), m = Loose(other, t => false, t => true);
            MeshTransforms.Translate(m, new Vector3d(5, 0, 0));
            MeshEditor.Append(m, Loose(body, t => t % 2 == 0, t => true));
            foreach (int t in Enumerable.Range(0, other.TriangleCount))
                m.RemoveTriangle(t);
            Assert.False(m.IsCompact);
            Assert.True(new MeshAutoRepair(m).Apply());
            IsBody(body, m, 1, "gaps");
        }

        // a whole body, and loose copies of two of its neighbouring triangles, one of them turned: the open sides of the copies are at the same place, but their triangles do not belong together
        [Theory]
        [InlineData("ball", false)]
        [InlineData("ball", true)]
        [InlineData("box", false)]
        [InlineData("box", true)]
        public void CopiesOfNeighboursTurnNothing(string name, bool first)
        {
            DMesh3 body = Body(name);
            for (int t = 0; t < body.TriangleCount; t += 17) {
                var m = new DMesh3(body);
                foreach (int k in new[] { t, body.GetTriNeighbourTris(t).b }) {
                    Index3i c = body.GetTriangle(k);
                    int a = m.AppendVertex(body.GetVertex(c.a)), b = m.AppendVertex(body.GetVertex(c.b)), d = m.AppendVertex(body.GetVertex(c.c));
                    m.AppendTriangle(first == (k == t) ? new Index3i(a, d, b) : new Index3i(a, b, d));
                }
                Assert.True(new MeshAutoRepair(m).Apply());
                IsBody(body, m, 1, name + " " + t);
            }
        }

        // loose copies of the triangles at the rim of a hole: a triangle and its copy have the only two open sides there, but they are no neighbours that have to agree
        [Theory]
        [InlineData("ball")]
        [InlineData("box")]
        public void CopiesAtTheRimOfAHoleTurnNothing(string name)
        {
            DMesh3 body = Body(name);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(body, s);
                int hole = m.TriangleIndices().First();
                Index3i sides = m.GetTriNeighbourTris(hole);
                m.RemoveTriangle(hole);
                for (int k = 0; k < 3; ++k) {
                    Index3i t = m.GetTriangle(sides[k]);
                    m.AppendTriangle(m.AppendVertex(m.GetVertex(t.a)), m.AppendVertex(m.GetVertex(t.b)), m.AppendVertex(m.GetVertex(t.c)));
                }
                Assert.True(new MeshAutoRepair(m).Apply(), s.Name);
                Assert.Equal(body.TriangleCount, m.TriangleCount);
                IsBody(body, m, s.Scale, s.Name);
            }
        }

        [Fact]
        public void TheSameObjectTwice()
        {
            DMesh3 body = Body("ball"), given = Loose(body, t => t % 2 == 0, t => true);
            DMesh3 a = new DMesh3(given), b = new DMesh3(given);
            var repair = new MeshAutoRepair(a);
            Assert.True(repair.Apply());
            repair.Mesh = b;
            Assert.True(repair.Apply());
            Assert.True(a.IsSameMesh(b, true, Epsilon: 0));
        }
    }
}
