using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #4579: a coordinate that is NaN or infinite is refused, not worked on </summary>
    public class NonFiniteRefusalTests
    {
        static DMesh3 Ball(int badVertex, double bad)
        {
            var g = new Sphere3Generator_NormalizedCube { EdgeVertices = 6 };
            g.Generate();
            var mesh = new DMesh3(g.MakeDMesh(), false);
            if (badVertex >= 0)
                mesh.SetVertex(badVertex, new Vector3d(bad, 0.5, 0.5));
            return mesh;
        }

        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        [InlineData(double.NegativeInfinity)]
        public void Reducer_CountsThem(double bad)
        {
            Action<Reducer>[] calls = { r => r.ReduceToTriangleCount(60), r => r.FastCollapsePass(0.5) };
            foreach (var call in calls) {
                var reducer = new Reducer(Ball(7, bad));
                call(reducer);
                Assert.Equal(1, reducer.NonFiniteVertices);
                var clean = new Reducer(Ball(-1, 0));
                call(clean);
                Assert.Equal(0, clean.NonFiniteVertices);
            }
        }

        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        [InlineData(double.NegativeInfinity)]
        public void AutoRepair_DropsThem(double bad)
        {
            foreach (int v in new[] { 0, 7, 100 }) {
                var repair = new MeshAutoRepair(Ball(v, bad));
                Assert.True(repair.Apply());
                Assert.All(repair.Mesh.VertexIndices(), id => Assert.True(repair.Mesh.GetVertex(id).IsFinite));
                Assert.True(repair.Mesh.IsClosed());
                Assert.True(repair.Mesh.TriangleCount > 250);
            }
        }

        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        public void HoleFillers_ReturnFalse_AndLeaveTheMesh(double bad)
        {
            foreach (bool planar in new[] { false, true }) {
                foreach (bool finite in new[] { true, false }) {
                    DMesh3 mesh = Ball(-1, 0);
                    mesh.RemoveTriangle(0, true, false);
                    EdgeLoop loop = new MeshBoundaryLoops(mesh).Loops[0];
                    if (finite == false)
                        mesh.SetVertex(loop.Vertices[1], new Vector3d(bad, 0, 0));
                    int triangles = mesh.TriangleCount, vertices = mesh.VertexCount;
                    bool ok;
                    if (planar) {
                        var filler = new PlanarHoleFiller(mesh);
                        filler.AddFillLoop(loop);
                        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                        new DMesh3(Ball(-1, 0)).GetTriVertices(0, ref a, ref b, ref c);
                        filler.SetPlane(a, (b - a).Cross(c - a).Normalized);
                        ok = filler.Fill();
                    } else {
                        ok = new SimpleHoleFiller(mesh, loop).Fill();
                    }
                    Assert.Equal(finite, ok);
                    if (finite == false) {
                        Assert.Equal(triangles, mesh.TriangleCount);
                        Assert.Equal(vertices, mesh.VertexCount);
                    }
                }
            }
        }

        // the drop comes before the tolerances: the same result as with the bad triangles taken out by hand, bit for bit,
        // on small open and cracked parts
        [Theory]
        [InlineData(double.PositiveInfinity)]
        [InlineData(double.NaN)]
        public void AutoRepair_AsIfTheBadTrianglesWereNeverThere(double bad)
        {
            for (int seed = 0; seed < 40; ++seed) {
                var random = new Random(seed);
                DMesh3 given = CrackedPatch(random);
                int vid = given.AppendVertex(new Vector3d(bad, 0, 0));
                int b = given.AppendVertex(new Vector3d(3, 0, 0)), c = given.AppendVertex(new Vector3d(3, 1, 0));
                given.AppendTriangle(vid, b, c);
                DMesh3 byHand = new DMesh3(given);
                foreach (int tid in byHand.VtxTrianglesItr(vid).ToList())
                    byHand.RemoveTriangle(tid, true, false);
                if (byHand.IsVertex(vid))
                    byHand.RemoveVertex(vid);

                var repair = new MeshAutoRepair(given);
                var reference = new MeshAutoRepair(byHand);
                Assert.Equal(reference.Apply(), repair.Apply());
                Assert.Equal(reference.EffectiveRepairTolerance, repair.EffectiveRepairTolerance);
                Assert.Equal(reference.EffectiveMinEdgeLength, repair.EffectiveMinEdgeLength);
                Assert.Equal(reference.Mesh.Vertices(), repair.Mesh.Vertices());
                Assert.Equal(reference.Mesh.Triangles(), repair.Mesh.Triangles());
            }
        }

        // a small wavy sheet with cracks (vertices doubled a little off) and a hole
        static DMesh3 CrackedPatch(Random random)
        {
            const int n = 5;
            var mesh = new DMesh3();
            var at = new Vector3d[n + 1, n + 1];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    at[i, j] = new Vector3d(i * 0.2, j * 0.2, 0.05 * random.NextDouble());
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < n; ++j) {
                    if (i == 2 && j == 2)
                        continue;
                    double off = random.NextDouble() < 0.3 ? 1e-5 * random.NextDouble() : 0;
                    int a = mesh.AppendVertex(at[i, j] + off * Vector3d.AxisX), b = mesh.AppendVertex(at[i + 1, j] + off * Vector3d.AxisX);
                    int c = mesh.AppendVertex(at[i + 1, j + 1] + off * Vector3d.AxisY), d = mesh.AppendVertex(at[i, j + 1] + off * Vector3d.AxisY);
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        [Fact]
        public void Reducer_CountIsNotLeftFromTheCallBefore()
        {
            var reducer = new Reducer(Ball(7, double.NaN));
            reducer.ReduceToTriangleCount(60);
            Assert.Equal(1, reducer.NonFiniteVertices);
            foreach (int tid in reducer.Mesh.TriangleIndices().ToList())
                reducer.Mesh.RemoveTriangle(tid);
            reducer.ReduceToTriangleCount(10);
            Assert.Equal(0, reducer.NonFiniteVertices);
        }
    }
}
