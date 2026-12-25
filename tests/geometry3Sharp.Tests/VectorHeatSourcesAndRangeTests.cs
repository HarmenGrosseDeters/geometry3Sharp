using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // VectorHeatMethod (#3930, package 2): far vertices, zero and repeated sources, and log map directions at corners
    public class VectorHeatSourcesAndRangeTests
    {
        // flat grid of nx x ny unit squares, vertex (i, j) has the id i * (ny + 1) + j
        static DMesh3 Grid(int nx, int ny)
        {
            var m = new DMesh3();
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j) m.AppendVertex(new Vector3d(i, j, 0));
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    int a = i * (ny + 1) + j, b = a + ny + 1;
                    m.AppendTriangle(a, b, b + 1);
                    m.AppendTriangle(a, b + 1, a + 1);
                }
            return m;
        }

        // surface of the cube [0,n]^3 with n x n squares per side; the diagonals of the sides are mirrored if mirrored is set
        static DMesh3 Cube(int n, bool mirrored, out Func<int, int, int, int> at)
        {
            var m = new DMesh3();
            var ids = new Dictionary<(int, int, int), int>();
            Func<int, int, int, int, int> vid = (axis, side, u, v) => {
                var p = new int[3];
                p[axis] = side; p[(axis + 1) % 3] = u; p[(axis + 2) % 3] = v;
                int id;
                if (ids.TryGetValue((p[0], p[1], p[2]), out id) == false)
                    ids[(p[0], p[1], p[2])] = id = m.AppendVertex(new Vector3d(p[0], p[1], p[2]));
                return id;
            };
            for (int axis = 0; axis < 3; ++axis)
                foreach (int side in new[] { 0, n })
                    for (int i = 0; i < n; ++i)
                        for (int j = 0; j < n; ++j) {
                            int a = vid(axis, side, i, j), b = vid(axis, side, i + 1, j), c = vid(axis, side, i + 1, j + 1), d = vid(axis, side, i, j + 1);
                            if (side == 0) { int h = b; b = d; d = h; }
                            if (mirrored) { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                            else { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                        }
            Assert.True(m.IsClosed() && m.CheckValidity());
            at = (x, y, z) => ids[(x, y, z)];
            return m;
        }

        static double Degrees(Vector3d a, Vector3d b) { return Math.Atan2(a.Cross(b).Length, a.Dot(b)) * 180 / Math.PI; }

        static KeyValuePair<int, T> At<T>(int v, T value) { return new KeyValuePair<int, T>(v, value); }

        // the heat is representable down to 1e-250 there, but its square is not
        [Theory]
        [InlineData(450)]
        [InlineData(600)]
        [InlineData(1100)]
        public void FarFromTheSource_TransportAndLogMap_AreRight(int n)
        {
            DMesh3 m = Grid(n, 1);
            var vh = new VectorHeatMethod(m);
            Vector2d[] tr = vh.TransportVector(0, vh.Triangulation.FromWorld(0, new Vector3d(1, 0, 0))), log = vh.ComputeLogMap(0);
            for (int i = 1; i <= n; ++i) {
                int v = 2 * i;
                Assert.True(vh.Triangulation.ToWorld(v, tr[v]).Distance(new Vector3d(1, 0, 0)) < 1e-6, i + ": " + tr[v]);
                Assert.True(Math.Abs(log[v].Length - i) < 1 + 0.02 * i, i + ": " + log[v]);
            }
        }

        [Fact]
        public void Transport_OfTheZeroVector_IsZero()
        {
            DMesh3 m = Grid(4, 4);
            foreach (Vector2d r in new VectorHeatMethod(m).TransportVector(12, Vector2d.Zero)) Assert.Equal(Vector2d.Zero, r);
        }

        // two parts, one with a zero source; and the documented NaN of vectors that cancel at one vertex
        [Fact]
        public void Transport_ZeroOnOnePart_AndCancelledVectors()
        {
            DMesh3 m = Grid(4, 4);
            int n = m.MaxVertexID;
            MeshEditor.Append(m, Grid(4, 4));
            var vh = new VectorHeatMethod(m);
            Vector2d[] r = vh.TransportVectors(new[] { At(12, Vector2d.Zero), At(n + 12, new Vector2d(0, 3)) });
            for (int v = 0; v < n; ++v) {
                Assert.Equal(Vector2d.Zero, r[v]);
                Assert.True(Math.Abs(r[n + v].Length - 3) < 1e-6);
            }
            r = vh.TransportVectors(new[] { At(12, new Vector2d(1, 0)), At(12, new Vector2d(-1, 0)) });
            Assert.True(double.IsNaN(r[0].x) && double.IsNaN(r[n].x));
        }

        [Theory]
        [InlineData(1e-300)]
        [InlineData(1e-170)]
        [InlineData(1e170)]
        [InlineData(1e300)]
        public void Transport_OfVeryShortAndVeryLongVectors_KeepsTheLength(double length)
        {
            DMesh3 m = Grid(4, 4);
            var vh = new VectorHeatMethod(m);
            Vector2d[] one = vh.TransportVector(12, new Vector2d(0.6, 0.8)), r = vh.TransportVector(12, new Vector2d(0.6 * length, 0.8 * length));
            foreach (int v in m.VertexIndices())
                Assert.True(new Vector2d(r[v].x / length, r[v].y / length).Distance(one[v]) < 1e-9, v + ": " + r[v]);
        }

        [Fact]
        public void SourceGivenTwice_CountsAsOne()
        {
            DMesh3 m = Grid(6, 6);
            var vh = new VectorHeatMethod(m);
            double[] once = vh.ExtendScalar(new[] { At(10, 5.0), At(40, 2.0) });
            double[] f = vh.ExtendScalar(new[] { At(10, 5.0), At(10, 5.0) });
            // one source more than the other: the result stays between the values, and near each source it is its value
            double[] g = vh.ExtendScalar(new[] { At(10, 5.0), At(10, 5.0), At(40, 2.0) });
            Vector2d w = new Vector2d(0.6, 0.8);
            Vector2d[] one = vh.TransportVector(10, w), t = vh.TransportVectors(new[] { At(10, w), At(10, w), At(10, w) });
            foreach (int v in m.VertexIndices()) {
                Assert.True(Math.Abs(f[v] - 5) < 1e-9, v + ": " + f[v]);
                Assert.InRange(g[v], 2 - 1e-9, 5 + 1e-9);
                Assert.True(t[v].Distance(one[v]) < 1e-9, v + ": " + t[v]);
            }
            Assert.True(Math.Abs(g[10] - once[10]) < 0.05 && Math.Abs(g[40] - once[40]) < 0.05);
        }

        // by symmetry the way from the middle of a side to its corners is the diagonal
        [Theory]
        [InlineData(4, false)]
        [InlineData(8, false)]
        [InlineData(8, true)]
        [InlineData(16, false)]
        public void LogMap_AtTheCornersOfACube_IsNotTurned(int n, bool mirrored)
        {
            Func<int, int, int, int> at;
            DMesh3 m = Cube(n, mirrored, out at);
            int s = at(n / 2, n / 2, n);
            var vh = new VectorHeatMethod(m);
            Vector2d[] log = vh.ComputeLogMap(s);
            foreach (int x in new[] { 0, n })
                foreach (int y in new[] { 0, n }) {
                    int v = at(x, y, n);
                    double e = Degrees(vh.Triangulation.ToWorld(s, log[v]), m.GetVertex(v) - m.GetVertex(s));
                    Assert.True(e < 4, "corner " + x + ", " + y + ": " + e + " degrees");
                }
        }

        // the mesh edges 2-1-4 are sqrt 2 + sqrt 3 = 3.146 long, the flipped edge 2-4 round the other side 5.754
        static DMesh3 FiveVertices()
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(5, 6, 4), new Vector3d(2, 3, 1), new Vector3d(2, 4, 0), new Vector3d(5, 1, 0), new Vector3d(3, 2, 2) })
                m.AppendVertex(p);
            foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 4), new Index3i(0, 3, 2), new Index3i(0, 4, 3), new Index3i(1, 2, 3), new Index3i(1, 3, 4) })
                m.AppendTriangle(t);
            return m;
        }

        [Fact]
        public void LogMap_OfANeighbour_DoesNotTakeALongWayRound()
        {
            DMesh3 m = FiveVertices();
            Assert.True(m.IsClosed() && m.FindEdge(2, 4) == DMesh3.InvalidID);
            double path = Math.Sqrt(2) + Math.Sqrt(3);
            Vector2d[] log = new VectorHeatMethod(m).ComputeLogMap(2);
            Assert.InRange(log[4].Length, 0.9 * 3.0588, 1.15 * path);
            foreach (int v in new[] { 0, 1, 3 })        // neighbours by mesh edges: exact
                Assert.True(Math.Abs(log[v].Length - m.GetVertex(2).Distance(m.GetVertex(v))) < 1e-9, v + ": " + log[v]);
        }

        // two edges of the Delaunay triangulation lead from vertex 2 to vertex 3, the long one (3.71) comes first round the source
        [Fact]
        public void LogMap_OfANeighbourByTwoEdges_TakesTheShorterOne()
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(0, 5, 4), new Vector3d(6, 0, 2), new Vector3d(1, 5, 1), new Vector3d(0, 4, 4), new Vector3d(1, 0, 3) })
                m.AppendVertex(p);
            foreach (Index3i t in FiveVertices().Triangles()) m.AppendTriangle(t);
            Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(2, 3));
            var vh = new VectorHeatMethod(m);
            IntrinsicTriangulation T = vh.Triangulation;
            var lengths = new List<double>();
            for (int h = 0; h < T.HalfedgeCount; ++h)
                if (T.VertexID(T.Tail(h)) == 2 && T.VertexID(T.Head(h)) == 3) lengths.Add(T.Length(h));
            Assert.Equal(2, lengths.Count);
            Assert.True(Math.Abs(lengths.Max() - 3.7077) < 1e-3 && Math.Abs(lengths.Min() - Math.Sqrt(11)) < 1e-9, string.Join(", ", lengths));
            Assert.True(Math.Abs(vh.ComputeLogMap(2)[3].Length - Math.Sqrt(11)) < 1e-9);
        }

        // a flipped edge that is a shortest way stays exact
        [Fact]
        public void LogMap_OfANeighbourByAShortFlippedEdge_IsExact()
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(-3, 0, 0), new Vector3d(0, -1, 0), new Vector3d(3, 0, 0), new Vector3d(0, 1, 0) }) m.AppendVertex(p);
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            var vh = new VectorHeatMethod(m);
            Vector2d[] log = vh.ComputeLogMap(1);
            Assert.True(vh.Triangulation.ToWorld(1, log[3]).Distance(new Vector3d(0, 2, 0)) < 1e-9, "" + log[3]);
        }

        [Fact]
        public void AllQueries_RepeatedAndScaled_GiveTheSameBits()
        {
            Func<int, int, int, int> at;
            DMesh3 cube = Cube(4, false, out at);
            foreach (DMesh3 m in new[] { cube, FiveVertices() })
                foreach (int k in new[] { -40, 0, 3 }) {
                    double s = Math.Pow(2, k);
                    var c = new DMesh3(m);
                    foreach (int v in c.VertexIndices()) c.SetVertex(v, s * c.GetVertex(v));
                    var a = new VectorHeatMethod(m); var b = new VectorHeatMethod(c);
                    for (int run = 0; run < 2; ++run) {
                        Assert.Equal(a.ComputeLogMap(2).Select(q => s * q), b.ComputeLogMap(2));
                        Assert.Equal(a.TransportVector(1, new Vector2d(1, 2)), b.TransportVector(1, new Vector2d(1, 2)));
                    }
                }
        }

        // lengths and the angles between the directions stay the same in every similar position of the mesh
        [Fact]
        public void LogMap_InEverySimilarPosition_IsTheSame()
        {
            Func<int, int, int, int> at;
            DMesh3 m = Cube(4, false, out at);
            // sheared: in squares both diagonals are Delaunay, and rounding would choose one
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(p.x + 0.3 * p.y, p.y + 0.2 * p.z, p.z + 0.1 * p.x)); }
            int src = at(2, 2, 4);
            Vector2d[] log = new VectorHeatMethod(m).ComputeLogMap(src);
            foreach (Similarity s in Similarity.All()) {
                var c = new DMesh3(m);
                foreach (int v in c.VertexIndices()) c.SetVertex(v, s.Apply(c.GetVertex(v)));
                Vector2d[] l = new VectorHeatMethod(c).ComputeLogMap(src);
                foreach (int v in m.VertexIndices())
                    Assert.True((l[v] - s.Scale * log[v]).Length <= s.DistanceResolution(4 * s.Scale) + 1e-9 * s.Scale, s + ", " + v + ": " + l[v] + " and " + log[v]);
            }
        }

        // no way between two vertices is shorter than the straight line, and a neighbour over a mesh edge lies at the length of that edge,
        // also where a flip put another, longer edge between the two (scene 0); a neighbour a long way round gets no shorter length (1)
        [Theory]
        [InlineData(0, 2, 4, 10.4881)]
        [InlineData(1, 2, 4, 8.6518)]
        public void LogMap_AtNeighboursOverFlippedEdges_HasTheRightLength(int scene, int source, int vid, double exact)
        {
            double[] p = scene == 0 ? new double[] { 3, 5, 0, 4, 2, 3, 22, 10, 2, 26, 4, 1, 27, 1, 0, 30, 3, 3 }
                                    : new double[] { 3, 2, 0, 5, 8, 2, 15, 2, 1, 16, 6, 2, 18, 10, 2, 27, 4, 1 };
            int[] t = scene == 0 ? new[] { 0, 1, 2, 0, 2, 4, 0, 4, 1, 1, 4, 5, 1, 5, 2, 2, 3, 4, 2, 5, 3, 3, 5, 4 }
                                 : new[] { 0, 1, 4, 0, 2, 1, 0, 4, 5, 0, 5, 2, 1, 2, 3, 1, 3, 4, 2, 5, 3, 3, 5, 4 };
            var m = new DMesh3();
            for (int k = 0; k < p.Length; k += 3) m.AppendVertex(new Vector3d(p[k], p[k + 1], p[k + 2]));
            for (int k = 0; k < t.Length; k += 3) m.AppendTriangle(t[k], t[k + 1], t[k + 2]);
            double length = new VectorHeatMethod(m).ComputeLogMap(source)[vid].Length, straight = m.GetVertex(source).Distance(m.GetVertex(vid));
            Assert.True(length >= straight * (1 - 1e-9), length + ", straight " + straight);
            Assert.True(Math.Abs(length - exact) < 0.01 * exact, length + ", exact " + exact);
        }

        // vectors of any size, far from the source and beside another part whose vector is much larger
        [Theory]
        [InlineData(1e-135, 0)]
        [InlineData(1e-139, 0)]
        [InlineData(1, 1e200)]
        [InlineData(1e-139, 1)]
        public void TransportedVector_KeepsItsLength(double size, double other)
        {
            DMesh3 m = Grid(640, 3);
            int n = m.MaxVertexID, a = m.AppendVertex(new Vector3d(0, 9, 0)), b = m.AppendVertex(new Vector3d(1, 9, 0)), c = m.AppendVertex(new Vector3d(0, 10, 0));
            m.AppendTriangle(a, b, c);
            Vector2d[] v = new VectorHeatMethod(m).TransportVectors(new[] { At(0, new Vector2d(size, 0)), At(a, new Vector2d(other, 0)) });
            for (int i = 0; i < n; ++i)
                Assert.True(Math.Abs(Math.Max(Math.Abs(v[i].x), Math.Abs(v[i].y)) / size - 0.85) < 0.16, i + ": " + v[i].x + " " + v[i].y);
            Assert.True(v[b].Length > 0.9 * other || other == 0);
        }
    }
}
