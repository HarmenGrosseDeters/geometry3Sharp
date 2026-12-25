using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Meshing2Acceptance;
using Xunit;
using Builder = g3.ConstrainedDelaunayMesh2.Builder;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #4024: the segments of a sheared comb, inserted in their order along the ring, crossed n^2 / 8 edges (64,000 corners: 67 s).
    /// Above a budget of crossed edges the remaining segments go in in random order; below it nothing changes.
    /// </summary>
    public class ConstrainedDelaunayMesh2SegmentOrderTests
    {
        // teeth 1 wide and 1000 high, gap 1, sheared
        static ConstrainedMesh2Input Comb(int teeth, double shear, Similarity s = null, bool asSegments = false)
        {
            var p = new List<Vector2d>();
            for (int k = 0; k < teeth; ++k) {
                p.Add(new Vector2d(2 * k, 0)); p.Add(new Vector2d(2 * k, 1000));
                p.Add(new Vector2d(2 * k + 1, 1000)); p.Add(new Vector2d(2 * k + 1, 0));
            }
            p.Add(new Vector2d(2 * teeth, -1)); p.Add(new Vector2d(0, -1));
            var input = new ConstrainedMesh2Input();
            foreach (Vector2d q in p) {
                var sheared = new Vector2d(q.x + shear * q.y, q.y);
                input.Points.Add(s == null ? sheared : s.Apply2d(sheared));
            }
            if (asSegments)
                for (int i = 0; i < p.Count; ++i) input.Segments.Add(new Mesh2Segment(i, (i + 1) % p.Count, 1 + i % 5));
            else
                input.Rings.Add(new Mesh2Ring(Enumerable.Range(0, p.Count).Reverse().ToArray()));
            return input;
        }

        // random segments that cross each other
        static ConstrainedMesh2Input Crossing(int n, int seed)
        {
            var random = new Random(seed);
            var input = new ConstrainedMesh2Input();
            for (int i = 0; i < 2 * n; ++i) input.Points.Add(new Vector2d(random.NextDouble(), random.NextDouble()));
            for (int i = 0; i < n; ++i) input.Segments.Add(new Mesh2Segment(2 * i, 2 * i + 1, 1 + i % 5));
            return input;
        }

        // budget: 0 the default, long.MaxValue input order, -1 random order from the second segment on
        static ConstrainedMesh2 Mesh(ConstrainedMesh2Input input, long budget)
        {
            Builder.CrossedEdgeBudgetForTests = budget;
            try {
                ConstrainedTriangulation2Result r = new ConstrainedDelaunayMesh2().Compute(input);
                Assert.Equal(Triangulation2Status.Success, r.Status);
                return r.Mesh;
            } finally { Builder.CrossedEdgeBudgetForTests = 0; }
        }

        static List<string> Triangles(ConstrainedMesh2 m) => m.Triangles.Select(t => {
            int k = t.a < t.b && t.a < t.c ? 0 : t.b < t.c ? 1 : 2;
            return t[k] + " " + t[(k + 1) % 3] + " " + t[(k + 2) % 3];
        }).OrderBy(x => x, StringComparer.Ordinal).ToList();

        static List<string> Edges(ConstrainedMesh2 m) => m.Subsegments.Select(e => Math.Min(e.A, e.B) + " " + Math.Max(e.A, e.B) + " " + e.Marker)
            .OrderBy(x => x, StringComparer.Ordinal).ToList();

        [Theory]
        [InlineData(3, false)]
        [InlineData(30, false)]
        [InlineData(30, true)]
        public void ShearedComb_CrossesFewEdges(double shear, bool asSegments)
        {
            const int teeth = 4000;
            ConstrainedMesh2Input input = Comb(teeth, shear, null, asSegments);
            int n = input.Points.Count;
            ConstrainedMesh2 m = Mesh(input, 0);
            long crossed = Builder.LastCrossedEdgesOnThisThread;
            Assert.True(Builder.LastSegmentsInRandomOrderOnThisThread > n / 2);
            // (the budget, one long segment more, and about 9 n; in input order 19 and 32 million)
            Assert.True(crossed < 200000 + 8L * n + 20L * n, $"{crossed} crossed edges");
            Assert.Equal(n, m.Vertices.Count);
            if (asSegments == false)
                Assert.Equal(n - 2, m.TriangleCount);
        }

        // without crossings the constrained Delaunay triangulation is one mesh, whatever the order; the same bits for 2^k
        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Comb_AnyOrder_SameMesh(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (double shear in new[] { 0, 3, 30.0 })
                foreach (bool asSegments in new[] { false, true }) {
                    ConstrainedMesh2Input input = Comb(150, shear, s, asSegments);
                    ConstrainedMesh2 inOrder = Mesh(input, long.MaxValue);
                    Assert.Equal(0, Builder.LastSegmentsInRandomOrderOnThisThread);
                    ConstrainedMesh2 random = Mesh(input, -1);
                    Assert.Equal(input.Points.Count - 1, Builder.LastSegmentsInRandomOrderOnThisThread);
                    Assert.Equal(inOrder.Vertices, random.Vertices);
                    Assert.Equal(Triangles(inOrder), Triangles(random));
                    Assert.Equal(Edges(inOrder), Edges(random));
                    if (s.IsExact)
                        Assert.Equal(Mesh(Comb(150, shear, null, asSegments), -1).Triangles, random.Triangles);
                }
        }

        [Fact]
        public void BelowTheBudget_InputOrder()
        {
            Mesh(Comb(200, 30), 0);
            Assert.Equal(0, Builder.LastSegmentsInRandomOrderOnThisThread);
            Assert.InRange(Builder.LastCrossedEdgesOnThisThread, 10000, 200000);
            // (it grows with the input: an ordinary large input crosses up to about 1.4 edges per point and segment)
            Assert.Equal(200000, Builder.CrossedEdgeBudget(0));
            Assert.Equal(4200000, Builder.CrossedEdgeBudget(1000000));
        }

        // crossings: the oracle accepts the mesh in random order too, with every marker
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void CrossingSegments_RandomOrder_PassesTheOracle(int seed)
        {
            ConstrainedMesh2Input input = Crossing(60, seed);
            var pts = input.Points.SelectMany(p => new[] { p.x, p.y }).ToArray();
            Mesh2Input oracle = Generators.Literal(pts);
            foreach (Mesh2Segment e in input.Segments) oracle.Segments.Add(new SegmentInput(e.A, e.B, e.Marker, e.Locked));
            Mesh2Output output;
            Builder.CrossedEdgeBudgetForTests = -1;
            try {
                output = new ConstrainedDelaunayMesh2Candidate().Run(oracle);
                Assert.Equal(59, Builder.LastSegmentsInRandomOrderOnThisThread);
            } finally { Builder.CrossedEdgeBudgetForTests = 0; }
            Assert.Equal(Mesh2Status.Success, output.Status);
            OracleReport report = Oracle.Check(oracle, output, new OracleExpect { Milestone = Milestone.M2 });
            Assert.True(report.Ok, report.ToString());
        }

        // the long segment crosses the edge (2, 1)-(2, -1) when it goes in, and its first piece crosses it again after the split;
        // on the way to the constraint it also crosses the diagonal between that edge and the constraint
        [Theory]
        [InlineData(false, 2)]  // split at the point (5, 0) on it
        [InlineData(true, 3)]   // split where it crosses the constraint (5, 1)-(5, -1)
        public void CrossedEdges_AlsoCountsWalksThatEndInASplit(bool atACrossing, long expected)
        {
            var input = new ConstrainedMesh2Input();
            foreach (var (x, y) in new[] { (0.0, 0.0), (10, 0), (2, 1), (2, -1) }) input.Points.Add(new Vector2d(x, y));
            if (atACrossing) {
                input.Points.Add(new Vector2d(5, 1)); input.Points.Add(new Vector2d(5, -1));
                input.Segments.Add(new Mesh2Segment(4, 5));
            } else
                input.Points.Add(new Vector2d(5, 0));
            input.Segments.Add(new Mesh2Segment(0, 1));
            Mesh(input, 0);
            Assert.Equal(expected, Builder.LastCrossedEdgesOnThisThread);
        }

        // 1,500 long segments with about 280,000 crossings: more crossed edges than the budget for the input alone (218,000)
        [Fact]
        public void Budget_GrowsWithTheCrossingPoints()
        {
            Mesh(Crossing(1500, 1), 0);
            Assert.True(Builder.LastCrossedEdgesOnThisThread > Builder.CrossedEdgeBudget(4500));
            Assert.Equal(0, Builder.LastSegmentsInRandomOrderOnThisThread);
        }

        // a crossing met among the segments in random order is still reported, whichever segment comes last
        [Fact]
        public void ResolveCrossingsOff_RandomOrder_ReportsTheCrossing()
        {
            ConstrainedMesh2Input input = Comb(50, 30, null, true);
            int n = input.Points.Count;
            foreach (var (x, y) in new[] { (0.0, -50.0), (10, -40), (0, -40), (10, -50) }) input.Points.Add(new Vector2d(x, y));
            input.Segments.Add(new Mesh2Segment(n, n + 1));
            input.Segments.Add(new Mesh2Segment(n + 2, n + 3));
            foreach (long budget in new[] { long.MaxValue, -1 }) {
                Builder.CrossedEdgeBudgetForTests = budget;
                try {
                    ConstrainedTriangulation2Result r = new ConstrainedDelaunayMesh2 { ResolveCrossings = false }.Compute(input);
                    Assert.Equal(Triangulation2Status.Failed, r.Status);
                    Assert.Equal(Triangulation2FailureKind.CrossingConstraints, r.FailureKind);
                    Assert.Equal(new Vector2d(5, -45), r.ProblemCoordinate.Value);
                } finally { Builder.CrossedEdgeBudgetForTests = 0; }
            }
        }

        // above 16,384 points the points are triangulated in parallel: the switch comes at the same segment for any thread count
        [Fact]
        public void LargeComb_ReuseAndThreads_SameBits()
        {
            ConstrainedMesh2Input input = Comb(5000, 30);
            var mesher = new ConstrainedDelaunayMesh2();
            ConstrainedMesh2 first = mesher.Compute(input).Mesh;
            long crossed = Builder.LastCrossedEdgesOnThisThread;
            int inRandomOrder = Builder.LastSegmentsInRandomOrderOnThisThread;
            Assert.True(inRandomOrder > 0);
            foreach (ConstrainedDelaunayMesh2 other in new[] { mesher, new ConstrainedDelaunayMesh2 { MaxThreads = 1 }, new ConstrainedDelaunayMesh2 { MaxThreads = 3 } }) {
                ConstrainedMesh2 m = other.Compute(input).Mesh;
                Assert.Equal(crossed, Builder.LastCrossedEdgesOnThisThread);
                Assert.Equal(inRandomOrder, Builder.LastSegmentsInRandomOrderOnThisThread);
                Assert.Equal(first.Triangles, m.Triangles);
                Assert.Equal(first.Vertices, m.Vertices);
            }
        }
    }
}
