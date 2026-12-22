using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2749: the constrained fill left triangles of area 0 on straight stretches of the loop. They are removed: by a flip where the longest edge is inside the fill, by
    // moving the vertex off the edge where the longest edge belongs to the input
    public class SmoothedHoleFillFlatTriangleTests
    {
        static SmoothedHoleFill Constrained(DMesh3 m, EdgeLoop l, bool mend, double scale = 1)
            => new SmoothedHoleFill(m, l) { TargetEdgeLength = SmoothedHoleFillVolumeGuardTests.MeanEdge(l), ConstrainToHoleInterior = true, mendSlivers = mend };

        // the first two need a flip, the others a move
        [Theory]
        [InlineData(1786843028)]
        [InlineData(2145370764)]
        [InlineData(2121006363)]
        [InlineData(1969005907)]
        [InlineData(1857005571)]
        public void ConstrainedFill_HasNoFlatTriangle(int seed)
        {
            DMesh3 old = SmoothedHoleFillVolumeGuardTests.PunchedBox(seed, out EdgeLoop l0);
            var f0 = Constrained(old, l0, false);
            Assert.True(f0.Apply());
            Assert.True(f0.FlatTriangleCount > 0, "the fixture must show the triangle");
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(old, true));

            DMesh3 m = SmoothedHoleFillVolumeGuardTests.PunchedBox(seed, out EdgeLoop l);
            var input = new DMesh3(m);
            var f = Constrained(m, l, true);
            Assert.True(f.Apply());
            Assert.Equal(0, f.FlatTriangleCount);
            Assert.Equal(f0.AttemptCount, f.AttemptCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            // the input is untouched and the fill has the same triangle and vertex ids
            foreach (int t in input.TriangleIndices()) Assert.Equal(input.GetTriangle(t), m.GetTriangle(t));
            foreach (int v in input.VertexIndices()) Assert.Equal(input.GetVertex(v), m.GetVertex(v));
            Assert.Equal(old.TriangleIndices(), m.TriangleIndices());
            Assert.Equal(f0.FillTriangles.OrderBy(t => t), f.FillTriangles.OrderBy(t => t));

            // reuse
            DMesh3 m2 = SmoothedHoleFillVolumeGuardTests.PunchedBox(seed, out EdgeLoop l2);
            Assert.True(Constrained(m2, l2, true).Apply());
            foreach (int v in m.VertexIndices()) Assert.Equal(m.GetVertex(v), m2.GetVertex(v));
            foreach (int t in m.TriangleIndices()) Assert.Equal(m.GetTriangle(t), m2.GetTriangle(t));
        }

        [Theory]
        [InlineData(true)] [InlineData(false)]      // (without a loop, Apply() returns before the first attempt)
        public void FlatTriangleCount_IsZeroAfterAFailedApply(bool withLoop)
        {
            DMesh3 m = SmoothedHoleFillVolumeGuardTests.PunchedBox(1786843028, out EdgeLoop l);
            var f = Constrained(m, l, false);
            Assert.True(f.Apply());
            Assert.True(f.FlatTriangleCount > 0);
            if (!withLoop) f.FillLoop = null;
            Assert.False(f.Apply());        // the hole is closed now
            Assert.Equal(0, f.FlatTriangleCount);
        }

        // where the same attempt is accepted. (An attempt that was declined for its flat triangle at the seam can be accepted now, so that a later one is not reached)
        [Fact]
        public void FillWithoutFlatTriangles_IsUnchanged()
        {
            int same = 0;
            for (int seed = 1; seed <= 30; ++seed) {
                DMesh3 a = SmoothedHoleFillVolumeGuardTests.PunchedBox(seed, out EdgeLoop la), b = SmoothedHoleFillVolumeGuardTests.PunchedBox(seed, out EdgeLoop lb);
                var fa = Constrained(a, la, false); var fb = Constrained(b, lb, true);
                bool ok = fa.Apply();
                if (ok && fa.FlatTriangleCount > 0) continue;
                Assert.Equal(ok, fb.Apply());
                foreach (int v in a.VertexIndices()) Assert.Equal(a.GetVertex(v), b.GetVertex(v));
                foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
                same++;
            }
            Assert.True(same > 20);
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().SelectMany(s => new[] { new object[] { s.Name, 1786843028 }, new object[] { s.Name, 2121006363 } });

        [Theory]
        [MemberData(nameof(Frames))]
        public void IsInvariantUnderSimilarities(string name, int seed)
        {
            Similarity s = Similarity.All().First(x => x.Name == name);
            DMesh3 a = SmoothedHoleFillVolumeGuardTests.PunchedBox(seed, out EdgeLoop la);
            double edge = SmoothedHoleFillVolumeGuardTests.MeanEdge(la);
            Assert.True(Constrained(a, la, true).Apply());
            DMesh3 b = SmoothedHoleFillVolumeGuardTests.PunchedBox(seed, out EdgeLoop lb);
            foreach (int v in b.VertexIndices().ToList()) b.SetVertex(v, s.Apply(b.GetVertex(v)));
            var f = new SmoothedHoleFill(b, lb) { TargetEdgeLength = s.ApplyLength(edge), ConstrainToHoleInterior = true };
            bool filled = f.Apply();
            if (!filled) {      // the remeshing is not invariant under rotations and inexact scales: this hole is declined without the change, too
                Assert.False(s.Name.StartsWith("scale 2^") || s.Name == "identity", "declined");
                DMesh3 c = SmoothedHoleFillVolumeGuardTests.PunchedBox(seed, out EdgeLoop lc);
                foreach (int v in c.VertexIndices().ToList()) c.SetVertex(v, s.Apply(c.GetVertex(v)));
                Assert.False(new SmoothedHoleFill(c, lc) { TargetEdgeLength = s.ApplyLength(edge), ConstrainToHoleInterior = true, mendSlivers = false }.Apply());
                return;
            }
            Assert.Equal(0, f.FlatTriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b, true));
            if (s.Name.StartsWith("scale 2^") || s.Name == "identity")
                foreach (int v in a.VertexIndices()) Assert.Equal(s.Apply(a.GetVertex(v)), b.GetVertex(v));
        }

        // ---- the two steps on small meshes. All triangles are the fill, except the ones named as input

        static DMesh3 Mesh(double scale, double[,] p, params int[] t)
        {
            var m = new DMesh3();
            for (int i = 0; i < p.GetLength(0); ++i) m.AppendVertex(new Vector3d(p[i, 0], p[i, 1], p[i, 2]) * scale);
            for (int i = 0; i < t.Length; i += 3) Assert.True(m.AppendTriangle(t[i], t[i + 1], t[i + 2]) >= 0);
            return m;
        }

        // z of the unit normal (GetTriNormal is zero for very small triangles)
        static double Up(DMesh3 m, int t)
        {
            Index3i i = m.GetTriangle(t);
            Vector3d u = m.GetVertex(i.b) - m.GetVertex(i.a), v = m.GetVertex(i.c) - m.GetVertex(i.a);
            return (u / u.MaxAbs).Cross(v / v.MaxAbs).Normalized.z;
        }

        static readonly double[] Scales = { 1, Math.Pow(2, -300), Math.Pow(2, 300), 1e-3 };

        [Fact]
        public void Flip_ReplacesTheCapAndKeepsTheSurface()
        {
            foreach (double s in Scales) {
                // b = 1 on the edge 0-2, d = 3
                DMesh3 m = Mesh(s, new double[,] { { 0, 0, 0 }, { 1, 0, 0 }, { 3, 0, 0 }, { 1, 2, 0 } }, 0, 1, 2, 0, 2, 3);
                Assert.Equal(1, SmoothedHoleFill.CountSlivers(m, new[] { 0, 1 }));
                Assert.Equal(0, SmoothedHoleFill.RemoveFlatCaps(m, new[] { 0, 1 }));
                Assert.Equal(0, SmoothedHoleFill.CountSlivers(m, new[] { 0, 1 }));
                Assert.Equal(DMesh3.InvalidID, m.FindEdge(0, 2));
                Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(1, 3));
                foreach (int t in m.TriangleIndices()) Assert.True(Up(m, t) > 0.99);
                Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            }
        }

        [Fact]
        public void Flip_ResolvesAChainOfPointsOnOneLine()
        {
            // 0 1 2 3 4 on a line, fanned from 0, and one triangle with an area behind the last one
            DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 1, 0, 0 }, { 2, 0, 0 }, { 3, 0, 0 }, { 4, 0, 0 }, { 2, 3, 0 } }, 0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5);
            int[] all = m.TriangleIndices().ToArray();
            Assert.Equal(3, SmoothedHoleFill.CountSlivers(m, all));
            Assert.Equal(0, SmoothedHoleFill.RemoveFlatCaps(m, all));
            Assert.Equal(6.0, all.Sum(t => m.GetTriArea(t)), 12);
            foreach (int t in all) Assert.True(Up(m, t) > 0.99);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        // points on one oblique line: their areas are rounding errors, which differ with the order of the points. A flip "for the better" went back and forth for ever
        [Fact]
        public void Flip_EndsWhereAllAreasAreRoundingErrors()
        {
            var r = new Random(5);
            for (int k = 0; k < 2000; ++k) {
                Vector3d o = new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble()), d = new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble());
                int n = 4 + r.Next(5);
                var m = new DMesh3();
                foreach (double t in Enumerable.Range(0, n).Select(i => r.NextDouble()).ToArray()) m.AppendVertex(o + t * d);
                for (int i = 2; i < n; ++i) m.AppendTriangle(0, i - 1, i);
                int[] all = m.TriangleIndices().ToArray();
                Assert.Equal(n - 2, SmoothedHoleFill.RemoveFlatCaps(m, all));
                Assert.Equal(n - 2, m.TriangleCount);
            }
        }

        [Fact]
        public void Flip_LeavesInputEdgesAndExistingEdgesAlone()
        {
            // the triangle behind the longest edge is input
            DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 1, 0, 0 }, { 3, 0, 0 }, { 1, 2, 0 } }, 0, 1, 2, 0, 2, 3);
            Assert.Equal(1, SmoothedHoleFill.RemoveFlatCaps(m, new[] { 0 }));
            Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(0, 2));
            // the longest edge is on the boundary
            m = Mesh(1, new double[,] { { 0, 0, 0 }, { 1, 0, 0 }, { 3, 0, 0 } }, 0, 1, 2);
            Assert.Equal(1, SmoothedHoleFill.RemoveFlatCaps(m, new[] { 0 }));
            // the edge b-d exists (a triangle below the line uses it)
            m = Mesh(1, new double[,] { { 0, 0, 0 }, { 1, 0, 0 }, { 3, 0, 0 }, { 1, 2, 0 }, { 1, 1, 5 } }, 0, 1, 2, 0, 2, 3, 1, 3, 4);
            Assert.Equal(1, SmoothedHoleFill.RemoveFlatCaps(m, new[] { 0, 1, 2 }));
            Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(0, 2));
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        [Fact]
        public void Flip_LeavesOtherTrianglesAlone()
        {
            // a thin triangle just above the limit, and just below it
            foreach (double h in new[] { 3.1e-6, 2.9e-6 }) {
                DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 1, -h, 0 }, { 3, 0, 0 }, { 1, 2, 0 } }, 0, 1, 2, 0, 2, 3);
                Assert.Equal(0, SmoothedHoleFill.RemoveFlatCaps(m, new[] { 0, 1 }));
                Assert.Equal(h > 3e-6, m.FindEdge(0, 2) != DMesh3.InvalidID);
            }
        }

        [Fact]
        public void Flip_LeavesALineOfPointsAndAFoldAlone()
        {
            // nothing but points on a line: no flip is better, and the search ends
            DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 1, 0, 0 }, { 3, 0, 0 }, { 2, 0, 0 } }, 0, 1, 2, 0, 2, 3);
            Assert.Equal(2, SmoothedHoleFill.RemoveFlatCaps(m, new[] { 0, 1 }));
            Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(0, 2));
            foreach (bool mirrored in new[] { false, true }) {
                double X(double x) => mirrored ? 1 - x : x;
                void Stays(int slivers, double bx, double by, double dx, double dy)
                {
                    DMesh3 q = Mesh(1, new double[,] { { X(0), 0, 0 }, { X(bx), by, 0 }, { X(1), 0, 0 }, { X(dx), dy, 0 } }, mirrored ? new[] { 2, 1, 0, 2, 0, 3 } : new[] { 0, 1, 2, 0, 2, 3 });
                    Assert.Equal(slivers, SmoothedHoleFill.CountSlivers(q, new[] { 0, 1 }));
                    Assert.Equal(slivers, SmoothedHoleFill.RemoveFlatCaps(q, new[] { 0, 1 }));
                    Assert.NotEqual(DMesh3.InvalidID, q.FindEdge(0, 2));
                }
                // the point 1 is above the line 0-3, so the triangle (0,3,1) of the flip would face down
                Stays(1, 0.1, 0.9e-6, 0.7, 1.35e-6);
                // the point 1 is so close to the point 0 that the flip would leave a needle
                Stays(1, 1e-7, 0, 0.5, 1);
                // the neighbour is a sliver, too
                Stays(2, 0.1, -0.9e-6, 0.1, 0.9e-6);
            }
        }

        // a square 0..3 of the fill below the input edge 0-1 (input triangle 0 1 5), with the fill vertex 4 on that edge
        static DMesh3 OnTheSeam(double s, double y = 0)
            => Mesh(s, new double[,] { { 0, 0, 0 }, { 4, 0, 0 }, { 4, -3, 0 }, { 0, -3, 0 }, { 2, y, 0 }, { 2, 3, 0 } }, 0, 1, 5, 1, 0, 4, 2, 1, 4, 3, 2, 4, 0, 3, 4);

        [Fact]
        public void Move_TakesTheVertexOffTheSeam()
        {
            foreach (double s in Scales) {
                DMesh3 m = OnTheSeam(s);
                int[] fill = { 1, 2, 3, 4 };
                Assert.Equal(1, SmoothedHoleFill.RemoveFlatCaps(m, fill));
                var moved = SmoothedHoleFill.MoveVerticesOffSeam(m, fill);
                Assert.Equal(4, Assert.Single(moved).Key);
                Assert.Equal(new Vector3d(2, 0, 0) * s, moved[0].Value);
                Assert.Equal(new Vector3d(2, -1.5, 0) * s, m.GetVertex(4));     // half of the way to the mean of 2 and 3
                Assert.Equal(0, SmoothedHoleFill.CountSlivers(m, fill));
                foreach (int t in fill) Assert.True(Up(m, t) > 0.99);
            }
        }

        [Fact]
        public void Move_ShortensTheStepThatWouldFold()
        {
            // the vertex 6 far below pulls the vertex past the line 0-3: the first three steps would turn the triangle (0,3,4) over
            DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 4, 0, 0 }, { 4, -0.5, 0 }, { 0.5, -0.1, 0 }, { 2, 0, 0 }, { 2, 3, 0 }, { 0, -9, 0 } },
                            0, 1, 5, 1, 0, 4, 2, 1, 4, 6, 2, 4, 3, 6, 4, 0, 3, 4);
            int[] fill = { 1, 2, 3, 4, 5 };
            Assert.Single(SmoothedHoleFill.MoveVerticesOffSeam(m, fill));
            Assert.Equal(0, SmoothedHoleFill.CountSlivers(m, fill));
            foreach (int t in fill) Assert.True(Up(m, t) > 0.99, "triangle " + t);
            Assert.Equal(-0.2, m.GetVertex(4).y, 12);       // a sixteenth of the way to -3.2
        }

        [Fact]
        public void Move_WithoutAGoodStep_PutsTheVertexBack()
        {
            // as above, with the corner 3 so close to the edge that every step turns the triangle (0,3,4) over
            DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 4, 0, 0 }, { 4, -0.5, 0 }, { 0.5, -0.001, 0 }, { 2, 0, 0 }, { 2, 3, 0 }, { 0, -9, 0 } },
                            0, 1, 5, 1, 0, 4, 2, 1, 4, 6, 2, 4, 3, 6, 4, 0, 3, 4);
            Assert.Null(SmoothedHoleFill.MoveVerticesOffSeam(m, new[] { 1, 2, 3, 4, 5 }));
            Assert.Equal(new Vector3d(2, 0, 0), m.GetVertex(4));
        }

        // two added vertices on one input edge: their slivers are stacked, so the second one can move only after the first
        [Theory]
        [InlineData(1.0, 3.0)] [InlineData(0.5, 1.0)] [InlineData(3.0, 3.5)]
        public void Move_UnstacksTheSliversOfOneEdge(double x4, double x6)
        {
            foreach (double s in Scales) {
                DMesh3 m = Mesh(s, new double[,] { { 0, 0, 0 }, { 4, 0, 0 }, { 4, -3, 0 }, { 0, -3, 0 }, { x4, 0, 0 }, { 2, 3, 0 }, { x6, 0, 0 } },
                                0, 1, 5, 1, 0, 4, 1, 4, 6, 2, 1, 6, 3, 2, 6, 3, 6, 4, 0, 3, 4);
                int[] fill = { 1, 2, 3, 4, 5, 6 };
                Assert.Equal(2, SmoothedHoleFill.RemoveFlatCaps(m, fill));
                var moved = SmoothedHoleFill.MoveVerticesOffSeam(m, fill);
                Assert.Equal(new[] { 6, 4 }, moved.Select(x => x.Key));
                Assert.Equal(0, SmoothedHoleFill.CountSlivers(m, fill));
                foreach (int t in fill) Assert.True(Up(m, t) > 0.99, "triangle " + t);
            }
        }

        // a box that is reduced or split at random, with a hole of 20 triangles: larger flat triangles in the input than PunchedBox has
        static DMesh3 UnevenBox(int seed, out EdgeLoop loop)
        {
            var q = new Random(seed);
            double sx = Math.Pow(10, q.NextDouble() * 2 - 1), sy = Math.Pow(10, q.NextDouble() * 2 - 1);
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(sx, sy, 0.4)), EdgeVertices = 3 + q.Next(8) }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            if (seed % 3 == 1) new Reducer(m).ReduceToTriangleCount(Math.Max(30, m.TriangleCount / (2 + q.Next(6))));
            if (seed % 3 == 2) {
                List<int> edges = m.EdgeIndices().ToList();
                for (int i = 0, n = edges.Count / 2; i < n; ++i) {
                    int e = edges[q.Next(edges.Count)];
                    if (m.IsEdge(e)) m.SplitEdge(e, out _, 0.1 + 0.8 * q.NextDouble());
                }
            }
            Assert.True(m.IsClosed());
            int[] all = m.TriangleIndices().ToArray();
            var hole = new List<int> { all[q.Next(all.Length)] };
            for (int i = 0; i < hole.Count && hole.Count < 20; ++i)
                foreach (int nb in m.TriTrianglesItr(hole[i])) if (hole.Count < 20 && !hole.Contains(nb)) hole.Add(nb);
            foreach (int t in hole) m.RemoveTriangle(t, true, false);
            loop = new MeshBoundaryLoops(m).Loops.Single();
            return m;
        }

        // 2600 to 4132: stacked slivers; 3729: the fill is sound only with a short step; 23590: no triangle can be mended with the long step
        [Theory]
        [InlineData(2600)] [InlineData(3460)] [InlineData(3499)] [InlineData(4132)] [InlineData(3729)] [InlineData(23590)]
        public void ConstrainedFill_OfAnUnevenHole_HasNoFlatTriangle(int seed)
        {
            DMesh3 old = UnevenBox(seed, out EdgeLoop l0);
            var f0 = Constrained(old, l0, false);
            bool filled = f0.Apply();
            Assert.Equal(seed != 3729 && seed != 23590, filled);     // (their flat triangle touches the input: declined without the change)
            Assert.True(!filled || f0.FlatTriangleCount > 0, "the fixture must show the triangle");
            DMesh3 m = UnevenBox(seed, out EdgeLoop l);
            var input = new DMesh3(m);
            var f = Constrained(m, l, true);
            Assert.True(f.Apply());
            Assert.Equal(0, f.FlatTriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            foreach (int v in input.VertexIndices()) Assert.Equal(input.GetVertex(v), m.GetVertex(v));
            foreach (int t in input.TriangleIndices()) Assert.Equal(input.GetTriangle(t), m.GetTriangle(t));
        }

        // the fill is a valley with its lowest line 4-6; the move lifts the middle of it, through the input triangle that stands in the valley: a shorter step, or none
        [Theory]
        [InlineData(1.0, 0.5)] [InlineData(-1.2, 1.0 / 16)] [InlineData(-1.46, 1.0 / 128)] [InlineData(-1.4999, 0.0)]
        public void Move_IsShortenedOrUndoneWhereTheFillWouldCutTheInput(double tip, double step)
        {
            DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 4, 0, 0 }, { 4, -3, 0 }, { 0, -3, 0 }, { 2, -1e-9, 0 }, { 2, 3, 0 }, { 2, -3, -3 } },
                            0, 1, 5, 1, 0, 4, 2, 1, 4, 6, 2, 4, 3, 6, 4, 0, 3, 4);      // (the vertex 4 is a little below the edge: exactly on it, the input triangle would touch the others along the edge)
            int[] fill = { 1, 2, 3, 4, 5 };
            m.AppendTriangle(m.AppendVertex(new Vector3d(1.99, -1.5, 2)), m.AppendVertex(new Vector3d(2.01, -1.5, 2)), m.AppendVertex(new Vector3d(2, -1.5, tip)));
            Assert.True(SmoothedHoleFill.FillIsSound(m, fill), "before");
            Assert.True(new SmoothedHoleFill(m).mend_and_check(fill));
            if (step == 0) Assert.Equal(new Vector3d(2, -1e-9, 0), m.GetVertex(4)); else Assert.Equal(-step, m.GetVertex(4).z, 6);
        }

        [Fact]
        public void Move_TakesAwayOneSliverWhereAnotherOneStays()
        {
            // the sliver 4 7 6 points along the move of the vertex 4 and stays one; the vertex 6 is moved for it afterwards
            DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 4, 0, 0 }, { 4, -3, 0 }, { 0, -3, 0 }, { 2, 0, 0 }, { 2, 3, 0 }, { 2, -1, 0 }, { 2, -2, 0 } },
                            0, 1, 5, 1, 0, 4, 2, 1, 4, 7, 2, 4, 6, 7, 4, 3, 6, 4, 0, 3, 4, 3, 7, 6, 3, 2, 7);
            int[] fill = { 1, 2, 3, 4, 5, 6, 7, 8 };
            Assert.Equal(new[] { 4, 6 }, SmoothedHoleFill.MoveVerticesOffSeam(m, fill).Select(x => x.Key));
            Assert.Equal(0, SmoothedHoleFill.CountSlivers(m, fill));
        }

        [Fact]
        public void Move_MakesNoNewSliver()
        {
            // the first step would put the vertex 4 2e-9 above the line 0-3
            DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 4, 0, 0 }, { 4, -3, 0 }, { 1, -0.375 - 1e-9, 0 }, { 2, 0, 0 }, { 2, 3, 0 } }, 0, 1, 5, 1, 0, 4, 2, 1, 4, 3, 2, 4, 0, 3, 4);
            int[] fill = { 1, 2, 3, 4 };
            Assert.Single(SmoothedHoleFill.MoveVerticesOffSeam(m, fill));
            Assert.Equal(2.125, m.GetVertex(4).x, 6);      // a quarter of the way
            Assert.Equal(0, SmoothedHoleFill.CountSlivers(m, fill));
        }

        [Fact]
        public void Move_ThatHelpsNoTriangle_IsNotMade()
        {
            // the mean of the other neighbours 2, 6 and 3 is the vertex 4 itself
            DMesh3 m = Mesh(1, new double[,] { { -2, 0, 0 }, { 2, 0, 0 }, { 2, -2, 0 }, { -2, 2, -3 }, { 0, 0, 0 }, { 0, 3, 0 }, { 0, 0, 3 } },
                            0, 1, 5, 1, 0, 4, 2, 1, 4, 6, 2, 4, 3, 6, 4, 0, 3, 4);
            Assert.Null(SmoothedHoleFill.MoveVerticesOffSeam(m, new[] { 1, 2, 3, 4, 5 }));
            Assert.Equal(Vector3d.Zero, m.GetVertex(4));
        }

        [Fact]
        public void Undo_OfAVertexMovedTwice_GivesTheFirstPosition()
        {
            // the vertex 4 is the middle of two slivers, on 0-1 and on 6-7: the first move goes along 6-7
            DMesh3 m = Mesh(1, new double[,] { { -2, 0, 0 }, { 4, 0, 0 }, { -1, -2, 3 }, { 1, -2, -3 }, { 0, 0, 0 }, { 0, 3, 0 }, { 0, 1, 0 }, { 0, -2, 0 } },
                            0, 1, 5, 1, 0, 4, 0, 2, 4, 2, 6, 4, 6, 7, 4, 7, 3, 4, 3, 1, 4);
            var moves = SmoothedHoleFill.MoveVerticesOffSeam(m, new[] { 1, 2, 3, 4, 5, 6 });
            Assert.Equal(new[] { 4, 4 }, moves.Select(x => x.Key));
            Assert.NotEqual(moves[0].Value, moves[1].Value);
            SmoothedHoleFill.UndoMoves(m, moves);
            Assert.Equal(Vector3d.Zero, m.GetVertex(4));
        }

        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void Mend_UsesAShortStepForWhatTheLongOneLeaves(bool both)
        {
            // two fills: the vertex 4 can move far, the vertex 11 only by 1/128, as its neighbour 10 is close to the edge 7-8
            DMesh3 m = Mesh(1, new double[,] { { 0, 0, 0 }, { 4, 0, 0 }, { 4, -3, 0 }, { 0, -3, 0 }, { 2, -1e-9, 0 }, { 2, 3, 0 }, { 0, -9, 0 },
                                               { 10, 0, 0 }, { 14, 0, 0 }, { 14, -0.5, 0 }, { 10.5, -0.01, 0 }, { 12, -1e-9, 0 }, { 12, 3, 0 }, { 10, -9, 0 } },
                            0, 1, 5, 1, 0, 4, 2, 1, 4, 3, 2, 4, 0, 3, 4,
                            7, 8, 12, 8, 7, 11, 9, 8, 11, 13, 9, 11, 10, 13, 11, 7, 10, 11);
            int[] fill = both ? new[] { 1, 2, 3, 4, 6, 7, 8, 9, 10 } : new[] { 6, 7, 8, 9, 10 };
            Assert.Equal(both ? 2 : 1, SmoothedHoleFill.CountSlivers(m, fill));
            Assert.True(new SmoothedHoleFill(m).mend_and_check(fill));
            Assert.Equal(0, SmoothedHoleFill.CountSlivers(m, fill));
            Assert.Equal(both ? -1.5 : 0, m.GetVertex(4).y, 6);
            Assert.InRange(m.GetVertex(11).y, -0.04, -0.01);
        }

        [Fact]
        public void Move_LeavesVerticesOfTheInputAlone()
        {
            DMesh3 m = OnTheSeam(1);
            Assert.Null(SmoothedHoleFill.MoveVerticesOffSeam(m, new[] { 1, 2, 3 }));       // the triangle 4 at that vertex is input
            Assert.Equal(new Vector3d(2, 0, 0), m.GetVertex(4));
            m.RemoveTriangle(4, true, false);                                              // the vertex is on the boundary
            Assert.Null(SmoothedHoleFill.MoveVerticesOffSeam(m, new[] { 1, 2, 3 }));
            Assert.Equal(new Vector3d(2, 0, 0), m.GetVertex(4));
        }
    }
}
