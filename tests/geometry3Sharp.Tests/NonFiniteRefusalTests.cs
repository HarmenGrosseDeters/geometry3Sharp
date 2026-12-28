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
    }
}
