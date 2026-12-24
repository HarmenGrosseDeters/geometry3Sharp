using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A vertex that splits an edge of a coloured graph takes the colour of its place on the edge, not the middle colour (#3696).
    /// </summary>
    public class SplitVertexColorTests
    {
        static float Red(DGraph2 g, int v) => g.GetVertexColor(v).x;

        [Theory]
        [InlineData(1)]
        [InlineData(2.5)]
        [InlineData(5)]
        [InlineData(9)]
        public void Arrangement2d_ColourFollowsTheCrossing(double x)
        {
            foreach (double s in new[] { 1.0, 1.0 / 1024, 1024.0 }) {
                var arr = new Arrangement2d(new AxisAlignedBox2d(new Vector2d(0, 0), new Vector2d(10 * s, 10 * s)));
                Vector2d p = new Vector2d(0, 5 * s), q = new Vector2d(10 * s, 5 * s);
                int a = arr.Graph.AppendVertex(p), b = arr.Graph.AppendVertex(q);
                arr.Graph.EnableVertexColors(Vector3f.Zero);
                arr.Graph.SetVertexColor(b, Vector3f.One);
                arr.PointHash.InsertPointUnsafe(a, p);
                arr.PointHash.InsertPointUnsafe(b, q);
                arr.Graph.AppendEdge(a, b);
                arr.Insert(new Vector2d(x * s, 0), new Vector2d(x * s, 10 * s));

                int split = arr.Graph.VertexIndices().Single(v => v != a && v != b && arr.Graph.GetVertex(v) == new Vector2d(x * s, 5 * s));
                Assert.Equal((float)(x / 10), Red(arr.Graph, split));
            }
        }

        // red is x / 8 and green is y / 8 on every vertex of the grid: so it is on every vertex that a line adds
        [Theory]
        [InlineData(1.0)]
        [InlineData(1.0 / 1024)]
        [InlineData(1024.0)]
        public void GraphSplitter2d_ColourFollowsTheCrossing(double s)
        {
            DGraph2 g = GraphSplitter2dDefaultPathTests.Grid(4, 8 * s, 8 * s, v => v);
            g.EnableVertexColors(Vector3f.Zero);
            foreach (int v in g.VertexIndices())
                g.SetVertexColor(v, Colour(g.GetVertex(v), s));
            int before = g.VertexCount;
            new GraphSplitter2d(g).InsertLine(new Line2d(new Vector2d(0.5 * s, 0.75 * s), new Vector2d(3, 2).Normalized));

            Assert.True(g.VertexCount > before + 3);
            foreach (int v in g.VertexIndices()) {
                Vector3f want = Colour(g.GetVertex(v), s), got = g.GetVertexColor(v);
                Assert.Equal(want.x, got.x, 5);
                Assert.Equal(want.y, got.y, 5);
            }
        }

        static Vector3f Colour(Vector2d p, double s) => new Vector3f((float)(p.x / (8 * s)), (float)(p.y / (8 * s)), 0);
    }
}
