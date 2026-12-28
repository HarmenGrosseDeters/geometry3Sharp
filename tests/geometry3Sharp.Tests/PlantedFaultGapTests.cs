using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3849: faults planted in these places went unnoticed by every test of the module. Each test here calls the function
    // that holds the fault (they are private, so by reflection).
    public class PlantedFaultGapTests
    {
        static MethodInfo Method(Type owner, string name)
        {
            var all = BindingFlags.Instance | BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly;
            var types = new List<Type> { owner };
            for (int i = 0; i < types.Count; ++i)
                types.AddRange(types[i].GetNestedTypes(all));
            return types.SelectMany(t => t.GetMethods(all)).Single(m => m.Name == name);
        }

        // the bound of a corner's distance to a plane covers a corner that is off by e in every coordinate, in the worst direction
        [Fact]
        public void PlaneDistance_BoundCoversEveryCoordinate()
        {
            MethodInfo plane_dist = Method(typeof(ExactMeshBoolean), "plane_dist");
            var rand = new Random(3849);
            for (int trial = 0; trial < 200; ++trial) {
                double[] pa = { rand.NextDouble() * 2 - 1, rand.NextDouble() * 2 - 1, rand.NextDouble() * 2 - 1, 0 };
                var c = new Vector3d(rand.NextDouble(), rand.NextDouble(), rand.NextDouble());
                double e = 1e-6;
                var args = new object[] { pa, c, e, 0.0 };
                double g = (double)plane_dist.Invoke(null, args);
                double eps = (double)args[3];
                var off = c + new Vector3d(Math.Sign(pa[0]) * e, Math.Sign(pa[1]) * e, Math.Sign(pa[2]) * e);
                double moved = pa[0] * off.x + pa[1] * off.y + pa[2] * off.z - pa[3];
                Assert.True(Math.Abs(moved - g) <= eps, $"{trial}: {Math.Abs(moved - g)} above {eps}");
            }
        }

        // a triangle is never separated from a box that holds one of its points, on any axis
        [Fact]
        public void SeparatingAxis_NeverSeparatesABoxThatHoldsAPointOfTheTriangle()
        {
            MethodInfo separated = Method(typeof(MeshMiteredOffset), "separated_on_axis_3d");
            var rand = new Random(3849);
            Vector3d Next() => new Vector3d(rand.NextDouble() * 4 - 2, rand.NextDouble() * 4 - 2, rand.NextDouble() * 4 - 2);
            for (int trial = 0; trial < 2000; ++trial) {
                Vector3d a = Next(), b = Next(), c = Next(), n = Next();
                double u = rand.NextDouble(), v = rand.NextDouble() * (1 - u);
                Vector3d p = a + u * (b - a) + v * (c - a);
                var h = new Vector3d(0.01, 0.01, 0.01);
                Assert.False((bool)separated.Invoke(null, new object[] { n.x, n.y, n.z, a, b, c, p - h, p + h }), $"trial {trial}");
            }
        }

        // the cut caps of a face whose corners moved past each other along an edge: refused, whichever edge it is
        [Theory]
        [InlineData(-1, true)]
        [InlineData(0, false)]
        [InlineData(1, false)]
        [InlineData(2, false)]
        public void BisectorPolygon_RefusesAnInvertedEdge(int inverted, bool accepted)
        {
            Vector3d[] verts = { new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(5, 8, 0) };
            // (the two cap points of edge i, near its start and near its end; swapped, the edge is inverted)
            var near = new Vector3d[3][];
            for (int i = 0; i < 3; ++i) {
                Vector3d from = verts[i], to = verts[(i + 1) % 3];
                near[i] = new[] { Vector3d.Lerp(from, to, 0.2), Vector3d.Lerp(from, to, 0.8) };
                if (i == inverted) Array.Reverse(near[i]);
            }
            var capArr = new Dictionary<int, List<Vector3d>>[3];
            for (int i = 0; i < 3; ++i)     // (a corner's cap runs from its own edge's start point to the end point of the edge before it)
                capArr[i] = new Dictionary<int, List<Vector3d>> { [0] = new List<Vector3d> { near[i][0], near[(i + 2) % 3][1] } };
            var args = new object[] { 0, new Index3i(0, 1, 2), verts, capArr, null, null, null, null };
            Assert.Equal(accepted, (bool)Method(typeof(MeshMiteredOffset), "build_core_bisector_polygon").Invoke(null, args));
        }

        // the self check of an offset result refuses what is not one solid
        [Fact]
        public void SelfCheck_RefusesInsideOutAndNestedShells()
        {
            MethodInfo clean = Method(typeof(MeshMiteredOffset), "is_clean_solid");
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            var op = new MeshMiteredOffset();
            bool Clean(DMesh3 m) => (bool)clean.Invoke(op, new object[] { m });
            Assert.True(Clean(box));
            var insideOut = new DMesh3(box);
            insideOut.ReverseOrientation();
            Assert.False(Clean(insideOut));
            var nested = new DMesh3(box);
            DMesh3 inner = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            MeshEditor.Append(nested, inner);
            Assert.False(Clean(nested));
        }

        // Two triangles over a shallow bowl of eight: both lie within the distance, shown only by their edge midpoints, and the
        // nearest triangle of one of those is the first one
        [Fact]
        public void ViolatingTriangles_TheFirstTriangleCounts()
        {
            DMesh3 raw = Bowl(2, 0.02), coarse = Bowl(1, 0.02);
            var args = new object[] { coarse, raw, new DMeshAABBTree3(raw, true), 0.01, 1, (Func<bool>)(() => false) };
            var bad = (bool[])Method(typeof(MeshRobustRepair), "find_violating_triangles").Invoke(null, args);
            Assert.Equal(new[] { false, false }, bad);
        }

        // the unit square in n x n cells of two triangles, on the paraboloid of height h about its middle
        static DMesh3 Bowl(int n, double h)
        {
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) {
                    double x = (double)i / n, y = (double)j / n;
                    m.AppendVertex(new Vector3d(x, y, h * ((x - 0.5) * (x - 0.5) + (y - 0.5) * (y - 0.5))));
                }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    int a = i * (n + 1) + j, b = a + n + 1;
                    if ((i + j) % 2 == 0) { m.AppendTriangle(a, b, b + 1); m.AppendTriangle(a, b + 1, a + 1); }
                    else { m.AppendTriangle(a, b, a + 1); m.AppendTriangle(a + 1, b, b + 1); }
                }
            return m;
        }
    }
}
