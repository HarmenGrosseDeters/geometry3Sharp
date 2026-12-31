using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Issue 3698: a collapse with Reducer.PreventSelfIntersections could jump over a small hollow space or a small separate solid, which was then on the
    /// other side of the surface, with no crossing in the result.
    /// </summary>
    public class ReducerPartJumpTests
    {
        internal static DMesh3 Sphere(int n, Func<Vector3d, Vector3d> place = null)
        {
            place = place ?? (p => p);
            var m = new DMesh3();
            int k = 2 * n;
            m.AppendVertex(place(Vector3d.AxisZ));
            for (int i = 1; i < n; ++i)
                for (int j = 0; j < k; ++j) {
                    double u = Math.PI * i / n, v = 2 * Math.PI * j / k;
                    m.AppendVertex(place(new Vector3d(Math.Sin(u) * Math.Cos(v), Math.Sin(u) * Math.Sin(v), Math.Cos(u))));
                }
            int end = m.AppendVertex(place(-Vector3d.AxisZ));
            int V(int i, int j) => 1 + (i - 1) * k + j % k;
            for (int j = 0; j < k; ++j) {
                m.AppendTriangle(0, V(1, j), V(1, j + 1));
                m.AppendTriangle(end, V(n - 1, j + 1), V(n - 1, j));
                for (int i = 1; i < n - 1; ++i) {
                    m.AppendTriangle(V(i, j), V(i + 1, j), V(i + 1, j + 1));
                    m.AppendTriangle(V(i, j), V(i + 1, j + 1), V(i, j + 1));
                }
            }
            return m;
        }

        internal static DMesh3 Octahedron(Vector3d c, double r, bool hollow)
        {
            var m = new DMesh3();
            foreach (var d in new[] { new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(0, -1, 0), new Vector3d(0, 0, 1), new Vector3d(0, 0, -1) })
                m.AppendVertex(c + r * d);
            for (int i = 0; i < 4; ++i) {
                m.AppendTriangle(i, (i + 1) % 4, 4);
                m.AppendTriangle((i + 1) % 4, i, 5);
            }
            if (hollow)
                m.ReverseOrientation();
            return m;
        }

        /// <summary> numbers the parts of the mesh by triangle group, which a reduction keeps </summary>
        internal static DMesh3 Numbered(DMesh3 m)
        {
            var find = new MeshConnectedComponents(m);
            find.FindConnectedT();
            m.EnableTriangleGroups(0);
            int n = 0;
            foreach (MeshConnectedComponents.Component c in find.Components) {
                ++n;
                foreach (int t in c.Indices)
                    m.SetTriangleGroup(t, n);
            }
            return m;
        }

        /// <summary> per part: its orientation and the parts it winds around (solid angles, not the code under test) </summary>
        internal static string Sides(DMesh3 m)
        {
            var parts = new SortedDictionary<int, List<int>>();
            foreach (int t in m.TriangleIndices()) {
                if (parts.TryGetValue(m.GetTriangleGroup(t), out List<int> list) == false)
                    parts[m.GetTriangleGroup(t)] = list = new List<int>();
                list.Add(t);
            }
            var s = new System.Text.StringBuilder();
            foreach (var outer in parts) {
                double volume = 0;
                Vector3d c = m.GetTriCentroid(outer.Value[0]);
                foreach (int t in outer.Value) {
                    Index3i v = m.GetTriangle(t);
                    volume += (m.GetVertex(v.a) - c).Dot((m.GetVertex(v.b) - c).Cross(m.GetVertex(v.c) - c));
                }
                s.Append(outer.Key).Append(volume > 0 ? "+" : "-");
                foreach (var inner in parts) {
                    if (inner.Key == outer.Key)
                        continue;
                    Vector3d p = m.GetVertex(m.GetTriangle(inner.Value[0]).a);
                    double w = 0;
                    foreach (int t in outer.Value)
                        w += m.GetTriSolidAngle(t, ref p);
                    int k = (int)Math.Round(w / (4 * Math.PI));
                    if (k != 0)
                        s.Append(" ").Append(inner.Key).Append("=").Append(k);
                }
                s.Append(";");
            }
            return s.ToString();
        }

        [Theory]
        [InlineData(0.93, 0, 0, true)]              // a hollow space ended outside the ball
        [InlineData(-0.49, -0.88, 0.21, false)]     // a separate small solid ended inside it
        public void GuardedReduction_KeepsEachPartOnItsSide(double x, double y, double z, bool hollow)
        {
            DMesh3 m = Sphere(8);
            MeshEditor.Append(m, Octahedron(new Vector3d(x, y, z), 0.02, hollow));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            string before = Sides(Numbered(m));
            Assert.Equal(hollow ? "1+ 2=1;2-;" : "1+;2+;", before);
            new Reducer(m) { PreventSelfIntersections = true, KeepShape = false }.ReduceToTriangleCount(23);
            Assert.True(m.TriangleCount < 60, "still reduced: " + m.TriangleCount);
            Assert.Equal((before, ""), (Sides(m), MeshRobustRepair.NotCleanReason(m)));
        }

        // many parts at once, on both sides close to the surface, for each way to start a reduction
        [Theory]
        [InlineData(6, "count")]
        [InlineData(60, "count")]
        [InlineData(6, "error")]
        [InlineData(60, "error")]
        [InlineData(6, "fast")]
        [InlineData(60, "fast")]
        [InlineData(60, "slabs")]
        public void ManySmallParts_StayOnTheirSide(int parts, string mode)
        {
            DMesh3 m = Numbered(BallWithParts(12, parts));
            string before = Sides(m);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            if (mode == "count")
                new Reducer(m) { PreventSelfIntersections = true, KeepShape = false }.ReduceToTriangleCount(m.TriangleCount / 12);      // (a repeat would hide a part that is passed)
            else if (mode == "error")
                new Reducer(m) { PreventSelfIntersections = true, AreaWeightedQuadrics = false }.ReduceToMaxQuadricError(0.2);
            else if (mode == "fast")
                new Reducer(m) { PreventSelfIntersections = true }.FastCollapsePass(0.9, 10);
            else {
                var slabs = new PartitionedReducer() { MinTriangles = 50, Configure = (r) => { r.PreventSelfIntersections = true; r.AreaWeightedQuadrics = false; } };
                DMesh3 reduced = slabs.Reduce(m, 0.2);
                Assert.True(slabs.UsedPartition);
                NumberAsNearest(reduced, m);
                m = reduced;
            }
            Assert.Equal((before, ""), (Sides(m), MeshRobustRepair.NotCleanReason(m)));
        }

        internal static DMesh3 BallWithParts(int n, int parts)
        {
            DMesh3 m = Sphere(n);
            for (int i = 0; i < parts; ++i) {       // (spread over the ball, hollow spaces inside and solids outside in turn)
                double z = 1 - (2 * i + 1.0) / parts, a = 2.399963 * i, s = Math.Sqrt(1 - z * z);
                bool hollow = i % 2 == 0;
                m = Joined(m, Octahedron((hollow ? 0.955 : 1.03) * new Vector3d(s * Math.Cos(a), s * Math.Sin(a), z), 0.012, hollow));
            }
            return m;
        }

        internal static DMesh3 Joined(DMesh3 m, DMesh3 other)
        {
            MeshEditor.Append(m, other);
            return m;
        }

        // the partitioned reduction returns a new mesh without groups: a part gets the number of the input part next to it
        static void NumberAsNearest(DMesh3 m, DMesh3 input)
        {
            DMeshAABBTree3 tree = new DMeshAABBTree3(input, true);
            Numbered(m);
            foreach (IGrouping<int, int> part in m.TriangleIndices().ToArray().GroupBy(t => m.GetTriangleGroup(t)).ToArray()) {
                int number = part.Select(t => input.GetTriangleGroup(tree.FindNearestTriangle(m.GetTriCentroid(t)))).GroupBy(g => g).OrderByDescending(g => g.Count()).First().Key;
                foreach (int t in part)
                    m.SetTriangleGroup(t, number);
            }
        }
    }
}
