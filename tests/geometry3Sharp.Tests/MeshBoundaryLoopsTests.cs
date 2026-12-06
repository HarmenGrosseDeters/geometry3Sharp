using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshBoundaryLoopsTests
    {
        static DMesh3 LoadTestFile(string name)
        {
            string path = Path.Combine(AppContext.BaseDirectory, "test_files", name);
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            Assert.NotNull(mesh);
            return mesh;
        }

        // open box: box without its top face
        static DMesh3 OpenBox()
        {
            DMesh3 mesh = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            foreach (int tid in mesh.TriangleIndices().ToArray())
                if (mesh.GetTriCentroid(tid).y > 0.99)
                    mesh.RemoveTriangle(tid, true, false);
            return mesh;
        }

        // 6x6 grid with two cells removed that touch diagonally at one vertex (a bowtie on the boundary)
        static DMesh3 GridWithBowtieHoles()
        {
            DMesh3 mesh = new GriddedRectGenerator() { Width = 6, Height = 6, EdgeVertices = 7 }.Generate().MakeDMesh();
            foreach (int tid in mesh.TriangleIndices().ToArray()) {
                Vector3d c = mesh.GetTriCentroid(tid);
                bool cellA = c.x > -1 && c.x < 0 && c.z > -1 && c.z < 0;
                bool cellB = c.x > 0 && c.x < 1 && c.z > 0 && c.z < 1;
                if (cellA || cellB)
                    mesh.RemoveTriangle(tid, true, false);
            }
            return mesh;
        }

        // checks the invariants every boundary loop decomposition must have
        static void Validate(DMesh3 mesh, MeshBoundaryLoops loops, bool expectOriented)
        {
            Assert.Equal(0, loops.SpanCount);
            var boundaryEdges = new HashSet<int>(MeshIterators.BoundaryEdges(mesh));
            var seen = new HashSet<int>();
            foreach (EdgeLoop loop in loops) {
                int N = loop.Vertices.Length;
                Assert.True(N >= 3, $"loop with {N} vertices");
                Assert.Equal(N, loop.Edges.Length);
                Assert.Equal(N, loop.Vertices.Distinct().Count());     // simple loop
                for (int i = 0; i < N; ++i) {
                    int eid = loop.Edges[i];
                    Assert.Contains(eid, boundaryEdges);
                    Assert.True(seen.Add(eid), $"edge {eid} in more than one loop");
                    Index2i ev = mesh.GetEdgeV(eid);
                    int a = loop.Vertices[i], b = loop.Vertices[(i + 1) % N];
                    Assert.True((ev.a == a && ev.b == b) || (ev.a == b && ev.b == a), "edge does not connect consecutive loop vertices");
                    if (expectOriented) {
                        Index2i oriented = mesh.GetOrientedBoundaryEdgeV(eid);
                        Assert.True(oriented.a == a && oriented.b == b, "loop does not follow boundary orientation");
                    }
                }
            }
            Assert.Equal(boundaryEdges.Count, seen.Count);
        }


        [Fact]
        public void OpenBox_OneOrientedLoop()
        {
            DMesh3 mesh = OpenBox();
            var loops = new MeshBoundaryLoops(mesh);
            Assert.Equal(1, loops.Count);
            Assert.Equal(4, loops[0].VertexCount);
            Validate(mesh, loops, true);
        }

        [Fact]
        public void BowtieHoles_SeparateSimpleLoops_AndFillable()
        {
            DMesh3 mesh = GridWithBowtieHoles();
            Assert.Single(MeshIterators.BoundaryEdges(mesh).Select(e => mesh.GetEdgeV(e)).SelectMany(ev => new[] { ev.a, ev.b })
                .GroupBy(v => v).Where(g => g.Count() > 2));
            var loops = new MeshBoundaryLoops(mesh);
            Assert.Equal(3, loops.Count);       // outer border + two holes
            Validate(mesh, loops, true);

            foreach (EdgeLoop loop in loops.Where(l => l.VertexCount == 4))
                Assert.True(new SimpleHoleFiller(mesh, loop).Fill());
            Assert.Single(new MeshBoundaryLoops(mesh).Loops);   // only the outer border is left
            // the fills close the holes: no bowtie vertex left, and no fan triangle of zero area
            ResultChecks.AssertValid(mesh);
            Assert.True(mesh.TriangleIndices().All(t => mesh.GetTriArea(t) > 0));
        }

        [Fact]
        public void InconsistentOrientation_StillOneLoop()
        {
            DMesh3 mesh = OpenBox();
            // flip one triangle on the opening: its boundary edge now runs against the others
            int tid = MeshIterators.BoundaryEdges(mesh).Select(e => mesh.GetEdgeT(e).a).First();
            mesh.ReverseTriOrientation(tid);
            var loops = new MeshBoundaryLoops(mesh);
            Assert.Equal(1, loops.Count);
            Assert.Equal(4, loops[0].VertexCount);
            Validate(mesh, loops, false);
            Assert.True(loops.SawInconsistentOrientation);
            Assert.False(loops.IsConsistentlyOriented(loops[0]));
        }

        [Fact]
        public void ConsistentLoops_AreReportedAsOriented()
        {
            DMesh3 mesh = GridWithBowtieHoles();
            var loops = new MeshBoundaryLoops(mesh);
            Assert.False(loops.SawInconsistentOrientation);
            Assert.All(loops.Loops, l => Assert.True(loops.IsConsistentlyOriented(l)));
        }

        sealed class BoundaryFixture
        {
            public DMesh3 Mesh;
            public List<string> Partitions = new List<string>();
        }

        static string PointKey(Vector3d p) => string.Join(",", new[] { p.x, p.y, p.z }
            .Select(x => (x + 0.0).ToString("R", CultureInfo.InvariantCulture)));
        static string EdgeKey(Vector3d a, Vector3d b)
        {
            string x = PointKey(a), y = PointKey(b);
            return string.CompareOrdinal(x, y) <= 0 ? x + "/" + y : y + "/" + x;
        }
        static string CycleKey(IEnumerable<string> edges) => string.Join(";", edges.OrderBy(e => e, StringComparer.Ordinal));
        static string CycleKey(params Vector3d[] vertices) => CycleKey(Enumerable.Range(0, vertices.Length)
            .Select(i => EdgeKey(vertices[i], vertices[(i + 1) % vertices.Length])));
        static List<string> PartitionKeys(DMesh3 mesh, MeshBoundaryLoops loops) => loops.Loops
            .Select(l => CycleKey(l.Edges.Select(e => {
                Index2i v = mesh.GetEdgeV(e);
                return EdgeKey(mesh.GetVertex(v.a), mesh.GetVertex(v.b));
            }))).OrderBy(s => s, StringComparer.Ordinal).ToList();

        static BoundaryFixture Fans(int count)
        {
            var f = new BoundaryFixture { Mesh = new DMesh3() };
            int center = f.Mesh.AppendVertex(Vector3d.Zero);
            for (int i = 0; i < count; ++i) {
                double angle = 2 * Math.PI * i / count;
                Func<double, Vector3d> point = t => new Vector3d(2 * Math.Cos(t), 0, 2 * Math.Sin(t));
                Vector3d a = point(angle), b = point(angle + .3), c = point(angle + .6);
                int va = f.Mesh.AppendVertex(a), vb = f.Mesh.AppendVertex(b), vc = f.Mesh.AppendVertex(c);
                Assert.True(f.Mesh.AppendTriangle(center, va, vb) >= 0);
                Assert.True(f.Mesh.AppendTriangle(center, vb, vc) >= 0);
                f.Partitions.Add(CycleKey(Vector3d.Zero, a, b, c));
            }
            Assert.True(f.Mesh.IsBowtieVertex(center));
            f.Partitions.Sort(StringComparer.Ordinal);
            return f;
        }

        // 7x7 grid with three cells removed that touch diagonally: two bowties in a row
        static BoundaryFixture HoleChain()
        {
            const int n = 7;
            var f = new BoundaryFixture { Mesh = new DMesh3() };
            Func<int, int, Vector3d> p = (x, z) => new Vector3d(x, 0, z);
            var ids = new int[n + 1, n + 1];
            for (int z = 0; z <= n; ++z)
                for (int x = 0; x <= n; ++x) ids[x, z] = f.Mesh.AppendVertex(p(x, z));
            for (int z = 0; z < n; ++z)
                for (int x = 0; x < n; ++x) {
                    if (x == z && x >= 2 && x <= 4) continue;
                    Assert.True(f.Mesh.AppendTriangle(ids[x, z], ids[x + 1, z], ids[x + 1, z + 1]) >= 0);
                    Assert.True(f.Mesh.AppendTriangle(ids[x, z], ids[x + 1, z + 1], ids[x, z + 1]) >= 0);
                }
            for (int h = 2; h <= 4; ++h)
                f.Partitions.Add(CycleKey(p(h, h), p(h + 1, h), p(h + 1, h + 1), p(h, h + 1)));
            var outer = new List<Vector3d>();
            for (int x = 0; x < n; ++x) outer.Add(p(x, 0));
            for (int z = 0; z < n; ++z) outer.Add(p(n, z));
            for (int x = n; x > 0; --x) outer.Add(p(x, n));
            for (int z = n; z > 0; --z) outer.Add(p(0, z));
            f.Partitions.Add(CycleKey(outer.ToArray()));
            f.Partitions.Sort(StringComparer.Ordinal);
            Assert.Contains(f.Mesh.VertexIndices(), v => f.Mesh.IsBowtieVertex(v));
            return f;
        }

        // Two discs that share only the bowtie vertices A and B. These coordinates make the left-turn rule
        // interleave A and B along the closed walk (x B y A z B w A), testing cycle splitting without a
        // simple A->A or B->B sub-loop.
        static void AppendInterleavedBowties(DMesh3 mesh)
        {
            Func<double, double, double, int> add = (x, y, z) => mesh.AppendVertex(new Vector3d(x, y, z));
            int A = add(2, -2, 2), B = add(-1, 2, 3), p = add(0, 2, 1), q = add(-3, 3, 2), r = add(3, -3, 0), s = add(0, -2, 3);
            int c1 = add(1, -1, 0), c2 = add(1, 1, 0);
            foreach (Index3i t in new[] { new Index3i(c1, p, B), new Index3i(c1, B, q), new Index3i(c1, q, A), new Index3i(c1, A, p),
                new Index3i(c2, r, B), new Index3i(c2, B, s), new Index3i(c2, s, A), new Index3i(c2, A, r) })
                Assert.True(mesh.AppendTriangle(t) >= 0);
        }

        static DMesh3 InterleavedBowties()
        {
            var mesh = new DMesh3();
            AppendInterleavedBowties(mesh);
            return mesh;
        }

        static void AssertSnapshot(DMesh3 before, DMesh3 after, int timestamp, int shapeTimestamp)
        {
            Assert.Equal("", Invariance.Difference(before, after));
            Assert.Equal(before.EdgeIndices().ToArray(), after.EdgeIndices().ToArray());
            foreach (int e in before.EdgeIndices()) {
                Assert.Equal(before.GetEdgeV(e), after.GetEdgeV(e));
                Assert.Equal(before.GetEdgeT(e), after.GetEdgeT(e));
            }
            Assert.Equal(timestamp, after.Timestamp);
            Assert.Equal(shapeTimestamp, after.ShapeTimestamp);
        }

        static void AssertSuccessfulCycles(DMesh3 mesh, MeshBoundaryLoops loops)
        {
            Validate(mesh, loops, true);
            Assert.False(loops.SawOpenSpans);
            Assert.False(loops.FellBackToSpansOnFailure);
            Assert.True(loops.FailureBowties == null || loops.FailureBowties.Count == 0);
            Assert.False(loops.SawInconsistentOrientation);
        }

        // Fans(9) has 18 boundary edges at one vertex, more than the walk's initial buffer of 16.
        [Theory]
        [InlineData(9, 19)]
        [InlineData(9, 43)]
        [InlineData(9, 101)]
        [InlineData(0, 19)]
        [InlineData(0, 43)]
        [InlineData(0, 101)]
        public void Bowties_HandBuiltPartition_SurvivesInsertionOrderAndRecompute(int fans, int seed)
        {
            BoundaryFixture f = fans > 0 ? Fans(fans) : HoleChain();
            DMesh3 mesh = Invariance.Permuted(f.Mesh, seed);
            var before = new DMesh3(mesh);
            int stamp = mesh.Timestamp, shape = mesh.ShapeTimestamp;
            var loops = new MeshBoundaryLoops(mesh);
            AssertSuccessfulCycles(mesh, loops);
            Assert.Equal(f.Partitions, PartitionKeys(mesh, loops));
            AssertSnapshot(before, mesh, stamp, shape);
            Assert.True(loops.Compute());
            AssertSuccessfulCycles(mesh, loops);
            Assert.Equal(f.Partitions, PartitionKeys(mesh, loops));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void BowtieAndChain_AllSimilaritiesPreserveDiscreteEdgePartition(string name)
        {
            Similarity s = Similarity.ByName(name);
            // Only the interleaved fixture depends on the turn rule; the others have one simple-loop partition.
            foreach (DMesh3 original in new[] { Fans(2).Mesh, HoleChain().Mesh, InterleavedBowties() }) {
                var baseline = new MeshBoundaryLoops(original);
                DMesh3 mesh = Invariance.Transformed(original, s);
                var loops = new MeshBoundaryLoops(mesh);
                AssertSuccessfulCycles(mesh, loops);
                Func<MeshBoundaryLoops, string[]> ids = x => x.Loops.Select(l => string.Join(",", l.Edges.OrderBy(e => e)))
                    .OrderBy(k => k, StringComparer.Ordinal).ToArray();
                Assert.Equal(ids(baseline), ids(loops));
            }
        }

        // A first Compute that produces the diagnostic (or seeds legacy failure fields kept for 1.0.324 API compat)
        // so the reset test cannot be vacuous.
        static MeshBoundaryLoops ComputedWithDiagnostic(string diagnostic)
        {
            MeshBoundaryLoops loops;
            switch (diagnostic) {
                case nameof(MeshBoundaryLoops.SawOpenSpans):
                    DMesh3 box = OpenBox();
                    int removed = MeshIterators.BoundaryEdges(box).First();
                    loops = new MeshBoundaryLoops(box, false) { EdgeFilterF = e => e != removed };
                    loops.Compute();
                    Assert.True(loops.SawOpenSpans);
                    break;
                case nameof(MeshBoundaryLoops.FellBackToSpansOnFailure):
                    loops = new MeshBoundaryLoops(OpenBox());
                    loops.FellBackToSpansOnFailure = true;
                    Assert.True(loops.FellBackToSpansOnFailure);
                    break;
                case nameof(MeshBoundaryLoops.FailureBowties):
                    loops = new MeshBoundaryLoops(OpenBox());
                    loops.FailureBowties = new List<int> { 0 };
                    Assert.NotEmpty(loops.FailureBowties);
                    break;
                case nameof(MeshBoundaryLoops.SawInconsistentOrientation):
                    DMesh3 flipped = OpenBox();
                    flipped.ReverseTriOrientation(MeshIterators.BoundaryEdges(flipped).Select(e => flipped.GetEdgeT(e).a).First());
                    loops = new MeshBoundaryLoops(flipped);
                    Assert.True(loops.SawInconsistentOrientation);
                    break;
                default: throw new ArgumentOutOfRangeException(nameof(diagnostic));
            }
            return loops;
        }

        public static IEnumerable<object[]> ReuseCases()
        {
            foreach (string diagnostic in new[] { nameof(MeshBoundaryLoops.SawOpenSpans), nameof(MeshBoundaryLoops.FellBackToSpansOnFailure),
                nameof(MeshBoundaryLoops.FailureBowties), nameof(MeshBoundaryLoops.SawInconsistentOrientation) })
                foreach (bool closed in new[] { false, true })
                    foreach (bool filtered in new[] { false, true })
                        yield return new object[] { diagnostic, closed, filtered };
        }

        [Theory]
        [MemberData(nameof(ReuseCases))]
        public void Reuse_RealDiagnosticFromFirstRun_IsClearedOnEveryPathOfTheNextRun(string diagnostic, bool closed, bool filtered)
        {
            MeshBoundaryLoops reused = ComputedWithDiagnostic(diagnostic);
            DMesh3 mesh = closed ? new TrivialBox3Generator().Generate().MakeDMesh() : OpenBox();
            Func<int, bool> filter = filtered ? (Func<int, bool>)(e => true) : null;
            reused.Mesh = mesh;
            reused.EdgeFilterF = filter;
            reused.FailureBehavior = MeshBoundaryLoops.FailureBehaviors.ConvertToOpenSpan;
            Assert.True(reused.Compute());
            AssertSuccessfulCycles(mesh, reused);
            Assert.Null(reused.FailureBowties);
            var fresh = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = filter };
            Assert.True(fresh.Compute());
            Assert.Equal(closed ? 0 : 1, reused.Count);
            Assert.Equal(PartitionKeys(mesh, fresh), PartitionKeys(mesh, reused));
        }

        [Fact]
        public void Reuse_RunThatThrowsBeforeAnyFlag_DoesNotKeepTheFlagOfThePreviousRun()
        {
            MeshBoundaryLoops loops = ComputedWithDiagnostic(nameof(MeshBoundaryLoops.SawOpenSpans));
            loops.SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException;
            Assert.Throws<MeshBoundaryLoopsException>(() => loops.Compute());
            Assert.False(loops.SawOpenSpans);
        }

        [Fact]
        public void Reuse_AfterException_NextRunIsClean()
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(20, 0, 0)), b = mesh.AppendVertex(new Vector3d(21, 0, 0)), c = mesh.AppendVertex(new Vector3d(20, 0, 1));
            Assert.True(mesh.AppendTriangle(a, b, c) >= 0);
            AppendInterleavedBowties(mesh);
            int filteredOut = mesh.FindEdge(a, b);
            var loops = new MeshBoundaryLoops(mesh, false) {
                EdgeFilterF = e => e != filteredOut,
                SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException
            };
            Assert.Throws<MeshBoundaryLoopsException>(() => loops.Compute());

            loops.EdgeFilterF = null;
            loops.SpanBehavior = MeshBoundaryLoops.SpanBehaviors.Compute;
            Assert.True(loops.Compute());
            AssertSuccessfulCycles(mesh, loops);
            Assert.Null(loops.FailureBowties);
            Assert.Equal(3, loops.Count);
            Assert.Equal(PartitionKeys(mesh, new MeshBoundaryLoops(mesh)), PartitionKeys(mesh, loops));
        }

        [Theory]
        [InlineData(MeshBoundaryLoops.SpanBehaviors.Compute)]
        [InlineData(MeshBoundaryLoops.SpanBehaviors.Ignore)]
        public void FilteredRun_SpanPolicy_ReportsTheSpanAndNextRunClearsTheFlag(MeshBoundaryLoops.SpanBehaviors policy)
        {
            DMesh3 mesh = OpenBox();
            int removed = MeshIterators.BoundaryEdges(mesh).OrderBy(e => e).First();
            var loops = new MeshBoundaryLoops(mesh, false) { SpanBehavior = policy, EdgeFilterF = e => e != removed };
            var before = new DMesh3(mesh);
            int stamp = mesh.Timestamp, shape = mesh.ShapeTimestamp;
            Assert.True(loops.Compute());
            Assert.Empty(loops.Loops);
            Assert.True(loops.SawOpenSpans);
            if (policy == MeshBoundaryLoops.SpanBehaviors.Compute) {
                Assert.Single(loops.Spans);
                Assert.True(loops.Spans[0].CheckValidity(FailMode.ReturnOnly));
                int[] expected = MeshIterators.BoundaryEdges(mesh).Where(e => e != removed).OrderBy(e => e).ToArray();
                Assert.Equal(expected, loops.Spans.SelectMany(s => s.Edges).OrderBy(e => e).ToArray());
            } else Assert.Empty(loops.Spans);
            AssertSnapshot(before, mesh, stamp, shape);
            loops.EdgeFilterF = null;
            Assert.True(loops.Compute());
            AssertSuccessfulCycles(mesh, loops);
            Assert.Equal(PartitionKeys(mesh, new MeshBoundaryLoops(mesh)), PartitionKeys(mesh, loops));
        }

        [Fact]
        public void Filtered_InterleavedBowties_DecomposesIntoSimpleLoopsWithoutFallback()
        {
            DMesh3 mesh = InterleavedBowties();
            var unfiltered = new MeshBoundaryLoops(mesh);
            var filtered = new MeshBoundaryLoops(mesh, false) {
                EdgeFilterF = e => true,
                FailureBehavior = MeshBoundaryLoops.FailureBehaviors.ThrowException,
                SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException
            };
            Assert.True(filtered.Compute());
            AssertSuccessfulCycles(mesh, filtered);
            Assert.All(filtered.Loops, l => Assert.True(l.CheckValidity(FailMode.ReturnOnly)));
            Assert.Equal(PartitionKeys(mesh, unfiltered), PartitionKeys(mesh, filtered));
            Assert.Contains(filtered.Loops, l => l.BowtieVertices != null && l.BowtieVertices.Length >= 2);
            foreach (EdgeLoop loop in filtered.Loops) {
                int n = loop.Vertices.Length;
                int[] expectedBowties = Enumerable.Range(0, n)
                    .Select(idx => loop.Vertices[(idx + 1) % n])
                    .Where(v => mesh.IsBowtieVertex(v))
                    .Distinct()
                    .ToArray();
                Assert.Equal(expectedBowties, loop.BowtieVertices);
            }
        }

        [Fact]
        public void Filtered_InconsistentOrientation_ProducesValidLoopsAndSpans()
        {
            DMesh3 mesh = OpenBox();
            int flippedTri = MeshIterators.BoundaryEdges(mesh).Select(e => mesh.GetEdgeT(e).a).First();
            mesh.ReverseTriOrientation(flippedTri);

            // All boundary edges accepted: single valid 4-vertex closed loop.
            var allFiltered = new MeshBoundaryLoops(mesh, false) {
                EdgeFilterF = e => true,
                FailureBehavior = MeshBoundaryLoops.FailureBehaviors.ThrowException
            };
            Assert.True(allFiltered.Compute());
            Assert.Equal(1, allFiltered.Count);
            Assert.Equal(0, allFiltered.SpanCount);
            Assert.True(allFiltered.SawInconsistentOrientation);
            Assert.False(allFiltered.IsConsistentlyOriented(allFiltered[0]));
            Assert.True(allFiltered[0].CheckValidity(FailMode.ReturnOnly));
            Validate(mesh, allFiltered, false);

            // One non-flipped boundary edge removed: single 3-edge open span containing the flipped edge.
            int removed = MeshIterators.BoundaryEdges(mesh).First(e => mesh.GetEdgeT(e).a != flippedTri);
            var openFiltered = new MeshBoundaryLoops(mesh, false) {
                EdgeFilterF = e => e != removed,
                FailureBehavior = MeshBoundaryLoops.FailureBehaviors.ThrowException
            };
            Assert.True(openFiltered.Compute());
            Assert.Empty(openFiltered.Loops);
            Assert.Single(openFiltered.Spans);
            Assert.True(openFiltered.SawOpenSpans);
            Assert.True(openFiltered.SawInconsistentOrientation);
            Assert.True(openFiltered.Spans[0].CheckValidity(FailMode.ReturnOnly));
            int[] expected = MeshIterators.BoundaryEdges(mesh).Where(e => e != removed).OrderBy(e => e).ToArray();
            Assert.Equal(expected, openFiltered.Spans[0].Edges.OrderBy(e => e).ToArray());
        }

        [Fact]
        public void Filtered_LollipopAndOddDegreeJunction_SeparateCyclesAndSpansAndEvaluateFilterOncePerEdge()
        {
            BoundaryFixture f = Fans(4);
            DMesh3 mesh = f.Mesh;
            // Drop one edge incident to the bowtie center from fan 0: center now has odd filtered degree 7
            // (3 intact fans + 1 open 3-edge chain attached at center).
            var baseline = new MeshBoundaryLoops(mesh);
            EdgeLoop victim = baseline[0];
            int center = mesh.VertexIndices().First(v => mesh.IsBowtieVertex(v));
            int dropEdge = victim.Edges.First(e => mesh.edge_has_v(e, center));
            var evalCounts = new Dictionary<int, int>();
            var loops = new MeshBoundaryLoops(mesh, false) {
                EdgeFilterF = e => {
                    evalCounts.TryGetValue(e, out int c);
                    evalCounts[e] = c + 1;
                    return e != dropEdge;
                }
            };
            Assert.True(loops.Compute());
            Assert.Equal(3, loops.Count);
            Assert.Single(loops.Spans);
            Assert.Equal(3, loops.Spans[0].EdgeCount);
            Assert.True(loops.SawOpenSpans);
            Assert.False(loops.FellBackToSpansOnFailure);
            Assert.All(loops.Loops, l => Assert.True(l.CheckValidity(FailMode.ReturnOnly)));
            Assert.All(loops.Spans, s => Assert.True(s.CheckValidity(FailMode.ReturnOnly)));
            Assert.All(evalCounts.Values, c => Assert.Equal(1, c));

            int[] expectedEdges = MeshIterators.BoundaryEdges(mesh).Where(e => e != dropEdge).OrderBy(e => e).ToArray();
            int[] actualEdges = loops.Loops.SelectMany(l => l.Edges).Concat(loops.Spans.SelectMany(s => s.Edges)).OrderBy(e => e).ToArray();
            Assert.Equal(expectedEdges, actualEdges);

            // SpanBehavior.Ignore still extracts all 3 closed loops attached to the odd-degree bowtie.
            loops.SpanBehavior = MeshBoundaryLoops.SpanBehaviors.Ignore;
            Assert.True(loops.Compute());
            Assert.Equal(3, loops.Count);
            Assert.Empty(loops.Spans);
            Assert.True(loops.SawOpenSpans);

            // Y-junction at bowtie center: keep exactly 3 edges incident to center (odd degree 3 at center,
            // odd degree 1 at each of the 3 outer endpoints) -> 0 loops, 2 simple spans covering all 3 edges.
            var yEdges = new HashSet<int>(MeshIterators.BoundaryEdges(mesh).Where(e => mesh.edge_has_v(e, center)).Take(3));
            var yLoops = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = e => yEdges.Contains(e) };
            Assert.True(yLoops.Compute());
            Assert.Empty(yLoops.Loops);
            Assert.Equal(2, yLoops.SpanCount);
            Assert.True(yLoops.SawOpenSpans);
            Assert.All(yLoops.Spans, s => Assert.True(s.CheckValidity(FailMode.ReturnOnly)));
            Assert.Equal(yEdges.OrderBy(e => e).ToArray(), yLoops.Spans.SelectMany(s => s.Edges).OrderBy(e => e).ToArray());
        }

        [Theory]
        [InlineData(1e-310)]
        [InlineData(1e-160)]
        [InlineData(1e160)]
        [InlineData(1e300)]
        public void Bowties_ExtremeScales_DoNotThrowAndProduceValidLoops(double scale)
        {
            foreach (DMesh3 src in new[] { GridWithBowtieHoles(), InterleavedBowties() }) {
                var mesh = new DMesh3(src);
                foreach (int vid in mesh.VertexIndices())
                    mesh.SetVertex(vid, mesh.GetVertex(vid) * scale);

                var loops = new MeshBoundaryLoops(mesh);
                AssertSuccessfulCycles(mesh, loops);
                Assert.All(loops.Loops, l => Assert.True(l.CheckValidity(FailMode.ReturnOnly)));
            }
        }

        [Fact]
        public void Bowties_PowerOfTwoExtremeScales_MatchUnitPartitionBitForBit()
        {
            DMesh3 src = InterleavedBowties();
            var baseline = new MeshBoundaryLoops(src);
            Func<MeshBoundaryLoops, string[]> edgeIds = x => x.Loops
                .Select(l => string.Join(",", l.Edges.OrderBy(e => e)))
                .OrderBy(k => k, StringComparer.Ordinal).ToArray();
            string[] expected = edgeIds(baseline);

            foreach (double scale in new[] { Math.Pow(2.0, -200), Math.Pow(2.0, 200), Math.Pow(2.0, 1022) }) {
                var mesh = new DMesh3(src);
                foreach (int vid in mesh.VertexIndices())
                    mesh.SetVertex(vid, mesh.GetVertex(vid) * scale);
                var loops = new MeshBoundaryLoops(mesh);
                AssertSuccessfulCycles(mesh, loops);
                Assert.Equal(expected, edgeIds(loops));
            }
        }

        [Fact]
        public void Bowties_NonFiniteVerticesAndOpposingNormals_DoNotThrowAndDecomposeCleanly()
        {
            // Non-finite vertex at bowtie must still decompose cleanly without throwing or hanging.
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                DMesh3 mesh = GridWithBowtieHoles();
                int bowtie = mesh.VertexIndices().First(v => mesh.IsBowtieVertex(v));
                mesh.SetVertex(bowtie, new Vector3d(bad, 0, 0));
                var loops = new MeshBoundaryLoops(mesh);
                AssertSuccessfulCycles(mesh, loops);
                Assert.Equal(3, loops.Count);
                Assert.All(loops.Loops, l => Assert.True(l.CheckValidity(FailMode.ReturnOnly)));
            }

            // Two opposite-facing fans touching at a bowtie (summed normal cancels to zero).
            var opposing = new DMesh3();
            int c = opposing.AppendVertex(Vector3d.Zero);
            int a1 = opposing.AppendVertex(new Vector3d(1, 0, 0)), b1 = opposing.AppendVertex(new Vector3d(0, 1, 0));
            int a2 = opposing.AppendVertex(new Vector3d(-1, 0, 0)), b2 = opposing.AppendVertex(new Vector3d(0, -1, 0));
            opposing.AppendTriangle(c, a1, b1);   // +Z normal
            opposing.AppendTriangle(c, b2, a2);   // -Z normal
            var oppLoops = new MeshBoundaryLoops(opposing);
            AssertSuccessfulCycles(opposing, oppLoops);
            Assert.Equal(2, oppLoops.Count);
            Assert.All(oppLoops.Loops, l => Assert.True(l.CheckValidity(FailMode.ReturnOnly)));

            // Mixed-exponent triangle edges (1e200 by 1e-200) meeting at a bowtie must not overflow or throw.
            var mixed = new DMesh3();
            int mc = mixed.AppendVertex(Vector3d.Zero);
            int ma1 = mixed.AppendVertex(new Vector3d(1e200, 0, 0)), mb1 = mixed.AppendVertex(new Vector3d(0, 1e-200, 0));
            int ma2 = mixed.AppendVertex(new Vector3d(-1e200, 0, 0)), mb2 = mixed.AppendVertex(new Vector3d(0, -1e-200, 0));
            mixed.AppendTriangle(mc, ma1, mb1);
            mixed.AppendTriangle(mc, ma2, mb2);
            var mixedLoops = new MeshBoundaryLoops(mixed);
            AssertSuccessfulCycles(mixed, mixedLoops);
            Assert.Equal(2, mixedLoops.Count);
            Assert.All(mixedLoops.Loops, l => Assert.True(l.CheckValidity(FailMode.ReturnOnly)));
        }

        [Fact]
        public void Bowties_OpposingNormalsAtSharedVertices_FallbackSeparatesSheets()
        {
            // Two coplanar 4-triangle diamond sheets with opposite normals (+Z vs -Z) sharing bowtie vertices A and B.
            // Summed vertex normals cancel to zero at both A and B; falling back to the incoming edge's triangle normal
            // must pick the sharper left turn that separates Sheet 1 {p, A, q, B} from Sheet 2 {s, B, r, A},
            // whereas a zero normal falls back to edge-insertion order and mixes the two sheets.
            var mesh = new DMesh3();
            int A = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int B = mesh.AppendVertex(new Vector3d(0, 2, 0));
            int c1 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int p = mesh.AppendVertex(new Vector3d(-2, 1, 0));
            int q = mesh.AppendVertex(new Vector3d(2, 1, 0));
            int c2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int s = mesh.AppendVertex(new Vector3d(-0.3, 1, 0));
            int r = mesh.AppendVertex(new Vector3d(0.3, 1, 0));

            // Append order puts e(A,s) before e(A,q) and e(B,p) before e(B,r) so the fallback-without-normal
            // path mixes sheets into {p, A, s, B} and {r, A, q, B}.
            Assert.True(mesh.AppendTriangle(c1, p, A) >= 0);   // +Z
            Assert.True(mesh.AppendTriangle(c2, A, s) >= 0);   // -Z
            Assert.True(mesh.AppendTriangle(c1, A, q) >= 0);   // +Z
            Assert.True(mesh.AppendTriangle(c1, B, p) >= 0);   // +Z
            Assert.True(mesh.AppendTriangle(c1, q, B) >= 0);   // +Z
            Assert.True(mesh.AppendTriangle(c2, s, B) >= 0);   // -Z
            Assert.True(mesh.AppendTriangle(c2, B, r) >= 0);   // -Z
            Assert.True(mesh.AppendTriangle(c2, r, A) >= 0);   // -Z

            var loops = new MeshBoundaryLoops(mesh);
            AssertSuccessfulCycles(mesh, loops);
            Assert.Equal(2, loops.Count);
            var loopSets = loops.Loops.Select(l => new HashSet<int>(l.Vertices)).ToList();
            Assert.Contains(loopSets, set => set.SetEquals(new[] { p, A, q, B }));
            Assert.Contains(loopSets, set => set.SetEquals(new[] { s, B, r, A }));
        }

        [Fact]
        public void Filtered_PopulatesBowtieVertices_AndPreservesAscendingComponentOrder()
        {
            // Filtered closed loop without bowties leaves BowtieVertices null.
            DMesh3 box = OpenBox();
            var cleanFiltered = new MeshBoundaryLoops(box, false) { EdgeFilterF = e => true };
            Assert.True(cleanFiltered.Compute());
            Assert.Single(cleanFiltered.Loops);
            Assert.Null(cleanFiltered[0].BowtieVertices);

            // Filtered bowtie mesh populates BowtieVertices on loops and spans that touch a filtered bowtie.
            DMesh3 fans = Fans(3).Mesh;
            int center = fans.VertexIndices().First(v => fans.IsBowtieVertex(v));
            var allBowtie = new MeshBoundaryLoops(fans, false) { EdgeFilterF = e => true };
            Assert.True(allBowtie.Compute());
            Assert.Equal(3, allBowtie.Count);
            Assert.All(allBowtie.Loops, l => {
                Assert.NotNull(l.BowtieVertices);
                Assert.Contains(center, l.BowtieVertices);
            });

            int dropEdge = MeshIterators.BoundaryEdges(fans).First(e => fans.edge_has_v(e, center));
            var lollipop = new MeshBoundaryLoops(fans, false) { EdgeFilterF = e => e != dropEdge };
            Assert.True(lollipop.Compute());
            Assert.Equal(2, lollipop.Count);
            Assert.Single(lollipop.Spans);
            Assert.All(lollipop.Loops, l => {
                Assert.NotNull(l.BowtieVertices);
                Assert.Contains(center, l.BowtieVertices);
            });
            Assert.Null(lollipop.Spans[0].BowtieVertices);

            // Mixed components: Comp 0 = closed triangle, Comp 1 = lollipop (span + attached cycle),
            // Comp 2 = closed triangle, Comp 3 = open 2-edge span.
            // Loops and Spans must follow ascending minimum-edge-ID component order (matching upstream).
            var mixed = new DMesh3();
            Func<double, int> addTri = x => {
                int v0 = mixed.AppendVertex(new Vector3d(x, 0, 0));
                int v1 = mixed.AppendVertex(new Vector3d(x + 1, 0, 0));
                int v2 = mixed.AppendVertex(new Vector3d(x, 1, 0));
                return mixed.AppendTriangle(v0, v1, v2);
            };
            int t0 = addTri(0);                                          // Comp 0: closed loop L0
            int lolliCenter = mixed.AppendVertex(new Vector3d(10, 0, 0));
            int l1a = mixed.AppendVertex(new Vector3d(11, 0, 0)), l1b = mixed.AppendVertex(new Vector3d(10, 1, 0));
            int l2a = mixed.AppendVertex(new Vector3d(9, 0, 0)), l2b = mixed.AppendVertex(new Vector3d(10, -1, 0));
            int t1a = mixed.AppendTriangle(lolliCenter, l1a, l1b);       // Comp 1: cycle L1
            int t1b = mixed.AppendTriangle(lolliCenter, l2a, l2b);       // Comp 1: 1 edge dropped -> span S0
            int t2 = addTri(20);                                         // Comp 2: closed loop L2
            int t3 = addTri(30);                                         // Comp 3: 1 edge dropped -> span S1

            int drop1 = mixed.FindEdge(lolliCenter, l2a);
            int drop3 = mixed.GetTriEdges(t3).a;
            var ordered = new MeshBoundaryLoops(mixed, false) { EdgeFilterF = e => e != drop1 && e != drop3 };
            Assert.True(ordered.Compute());
            Assert.Equal(3, ordered.Count);
            Assert.Equal(2, ordered.SpanCount);

            int[] loopMinEdges = ordered.Loops.Select(l => l.Edges.Min()).ToArray();
            Assert.True(loopMinEdges[0] < loopMinEdges[1] && loopMinEdges[1] < loopMinEdges[2],
                $"Expected Loops in ascending component edge-ID order, got [{string.Join(", ", loopMinEdges)}]");
            int[] spanMinEdges = ordered.Spans.Select(s => s.Edges.Min()).ToArray();
            Assert.True(spanMinEdges[0] < spanMinEdges[1],
                $"Expected Spans in ascending component edge-ID order, got [{string.Join(", ", spanMinEdges)}]");
            Assert.Equal(mixed.GetTriEdges(t0).a, loopMinEdges[0]);
            Assert.Equal(mixed.GetTriEdges(t2).a, loopMinEdges[2]);
            Assert.Null(ordered.Loops[0].BowtieVertices);
            Assert.Contains(lolliCenter, ordered.Loops[1].BowtieVertices);
            Assert.Null(ordered.Loops[2].BowtieVertices);
            Assert.Null(ordered.Spans[0].BowtieVertices);
            Assert.Null(ordered.Spans[1].BowtieVertices);
        }

        [Fact]
        public void Filtered_UpstreamParity_LoopOrderBowtiesSpansAndThrowMessage()
        {
            // Case 1 & 3: 8x8 grid with 5 removed cells.
            DMesh3 grid = new GriddedRectGenerator() { Width = 8, Height = 8, EdgeVertices = 9 }.Generate().MakeDMesh();
            foreach (int tid in grid.TriangleIndices().ToArray()) {
                Vector3d c = grid.GetTriCentroid(tid);
                bool h1 = c.x > -1 && c.x < 0 && c.z > -1 && c.z < 0;
                bool h2 = c.x > 0 && c.x < 1 && c.z > 0 && c.z < 1;
                bool h3 = c.x > 1 && c.x < 2 && c.z > -1 && c.z < 0;
                bool h4 = c.x > -3 && c.x < -2 && c.z > 2 && c.z < 3;
                bool h5 = c.x > -2 && c.x < -1 && c.z > 3 && c.z < 4;
                if (h1 || h2 || h3 || h4 || h5)
                    grid.RemoveTriangle(tid, true, false);
            }
            Vector3d center = grid.CachedBounds.Center;

            // Case 1: filter x < cx || z < cz (both Compute and Ignore) preserves master loop order L0, L1.
            Func<int, bool> filterOr = eid => {
                Index2i ev = grid.GetEdgeV(eid);
                Vector3d mid = 0.5 * (grid.GetVertex(ev.a) + grid.GetVertex(ev.b));
                return mid.x < center.x || mid.z < center.z;
            };
            foreach (var policy in new[] { MeshBoundaryLoops.SpanBehaviors.Compute, MeshBoundaryLoops.SpanBehaviors.Ignore }) {
                var loops1 = new MeshBoundaryLoops(grid, false) { SpanBehavior = policy, EdgeFilterF = filterOr };
                Assert.True(loops1.Compute());
                Assert.False(loops1.SawInconsistentOrientation);
                Assert.Equal(2, loops1.Count);
                Assert.Equal(new[] { 30, 31, 40, 39 }, loops1[0].Vertices);
                Assert.Equal(new[] { 55, 56, 65, 64 }, loops1[1].Vertices);
                if (policy == MeshBoundaryLoops.SpanBehaviors.Compute)
                    Assert.All(loops1.Spans, s => Assert.Null(s.BowtieVertices));
            }

            // Case 3: filter x < cx leaves Span.BowtieVertices null like master.
            Func<int, bool> filterX = eid => {
                Index2i ev = grid.GetEdgeV(eid);
                return 0.5 * (grid.GetVertex(ev.a).x + grid.GetVertex(ev.b).x) < center.x;
            };
            var loops3 = new MeshBoundaryLoops(grid, false) { EdgeFilterF = filterX };
            Assert.True(loops3.Compute());
            Assert.False(loops3.SawInconsistentOrientation);
            Assert.NotEmpty(loops3.Spans);
            Assert.All(loops3.Spans, s => Assert.Null(s.BowtieVertices));

            // Case 2: cut normalized-cube sphere with EdgeFilterF = e => true keeps full walk BowtieVertices in walk order.
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { EdgeVertices = 8, Radius = 3 }.Generate().MakeDMesh();
            foreach (int tid in sphere.TriangleIndices().ToArray()) {
                Vector3d c = sphere.GetTriCentroid(tid);
                if (c.x > 2.2 || c.y > 2.4 || (c.z < -2.0 && c.x > 0.0))
                    sphere.RemoveTriangle(tid, true, false);
            }
            var loops2 = new MeshBoundaryLoops(sphere, false) { EdgeFilterF = e => true };
            Assert.True(loops2.Compute());
            Assert.False(loops2.SawInconsistentOrientation);
            Assert.Equal(new[] { 22, 217, 23 }, loops2[0].Vertices);
            Assert.Equal(new[] { 76, 22, 18 }, loops2[0].BowtieVertices);

            // Case 4: open cylinder without bowties with e % 3 != 0 and ThrowException names master's endpoint vertex 22.
            DMesh3 cyl = new OpenCylinderGenerator() { Slices = 24, BaseRadius = 2, TopRadius = 1.5f, Height = 3 }.Generate().MakeDMesh();
            var loops4 = new MeshBoundaryLoops(cyl, false) {
                EdgeFilterF = e => e % 3 != 0,
                SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException
            };
            var ex = Assert.Throws<MeshBoundaryLoopsException>(() => loops4.Compute());
            Assert.Contains("vertex 22", ex.Message);

            // Finding 2 (master defect): 1-edge filtered spans on cut sphere (x < 0) must follow boundary orientation.
            var sphereCutX = new MeshBoundaryLoops(sphere, false) {
                EdgeFilterF = eid => {
                    Index2i ev = sphere.GetEdgeV(eid);
                    return 0.5 * (sphere.GetVertex(ev.a).x + sphere.GetVertex(ev.b).x) < 0.0;
                }
            };
            Assert.True(sphereCutX.Compute());
            Assert.False(sphereCutX.SawInconsistentOrientation);
            EdgeSpan oneEdgeSpan = sphereCutX.Spans.FirstOrDefault(s => s.EdgeCount == 1 && s.Vertices.Contains(3) && s.Vertices.Contains(83));
            Assert.NotNull(oneEdgeSpan);
            Assert.Equal(new[] { 83, 3 }, oneEdgeSpan.Vertices);
            foreach (EdgeSpan s in sphereCutX.Spans) {
                Assert.True(s.CheckValidity(FailMode.ReturnOnly));
                for (int k = 0; k < s.EdgeCount; ++k)
                    Assert.Equal(s.Vertices[k], sphere.GetOrientedBoundaryEdgeV(s.Edges[k]).a);
            }

            // Finding 1 (kills M1): rand3 9x9 grid where an open span ends normally at a filter-cut bowtie.
            // Must close the span as master does and preserve master's exact loop [56, 57, 67, 66].
            uint LowBias32(uint x)
            {
                x ^= x >> 16;
                x *= 0x7feb352du;
                x ^= x >> 15;
                x *= 0x846ca68bu;
                x ^= x >> 16;
                return x;
            }
            DMesh3 rand3 = new GriddedRectGenerator() { Width = 9, Height = 9, EdgeVertices = 10 }.Generate().MakeDMesh();
            foreach (int tid in rand3.TriangleIndices().ToArray()) {
                Vector3d c = rand3.GetTriCentroid(tid);
                int i = (int)Math.Floor(c.x + 4.5);
                int j = (int)Math.Floor(c.z + 4.5);
                if (LowBias32(unchecked((uint)(i * 31 + j * 977 + 3 * 7919 + 1))) % 100 < 30)
                    rand3.RemoveTriangle(tid, true, false);
            }
            Func<int, bool> rand3Filter = e => LowBias32(unchecked((uint)e * 2654435761u + 7u * 97u + 95u)) % 100 < 95;
            var rand3Loops = new MeshBoundaryLoops(rand3, false) { EdgeFilterF = rand3Filter };
            Assert.True(rand3Loops.Compute());
            Assert.False(rand3Loops.SawInconsistentOrientation);
            Assert.Contains(rand3Loops.Loops, l => l.Vertices.SequenceEqual(new[] { 56, 57, 67, 66 }));
            int[] rand3Expected = MeshIterators.BoundaryEdges(rand3).Where(rand3Filter).OrderBy(e => e).ToArray();
            int[] rand3Actual = rand3Loops.Loops.SelectMany(l => l.Edges).Concat(rand3Loops.Spans.SelectMany(s => s.Edges)).OrderBy(e => e).ToArray();
            Assert.Equal(rand3Expected, rand3Actual);

            // Per-component fallback & M6/M6b killer: Comp A has intact cycle T_low (lowest eids, attached at dc2
            // away from the open fan), flipped 2-triangle open fan (mid-low eids, triggering fallback at eStart),
            // and intact cycle T_high (highest eids, bridging dc and dc2), while clean Comp B has mid-high eids.
            // Comp A's open trail walks dc->da1->dp->da2 without touching T_low or T_high, so fallback must
            // re-emit T_low (ce <= eStart, kills M6b) and defer T_high (ce > eStart, kills M6) until after Comp B.
            var deferred = new DMesh3();
            int dc = deferred.AppendVertex(Vector3d.Zero);
            int dc2 = deferred.AppendVertex(new Vector3d(-2, 0, 0));
            int dl1 = deferred.AppendVertex(new Vector3d(-3, 0, 0));
            int dl2 = deferred.AppendVertex(new Vector3d(-2, -1, 0));
            int tLowA = deferred.AppendTriangle(dc2, dl1, dl2);    // Comp A intact cycle (lowest eids < eStart)
            int da1 = deferred.AppendVertex(new Vector3d(1, 0, 0));
            int dp = deferred.AppendVertex(new Vector3d(1, 1, 0));
            int da2 = deferred.AppendVertex(new Vector3d(0, 1, 0));
            deferred.AppendTriangle(dc, da1, dp);                  // Comp A open fan tri 1 (eStart)
            deferred.AppendTriangle(dc, da2, dp);                  // Comp A open fan tri 2 (flipped -> fallback)
            int db0 = deferred.AppendVertex(new Vector3d(10, 0, 0));
            int db1 = deferred.AppendVertex(new Vector3d(11, 0, 0));
            int db2 = deferred.AppendVertex(new Vector3d(10, 1, 0));
            int tCleanB = deferred.AppendTriangle(db0, db1, db2);  // Comp B clean cycle (mid-high eids)
            int dh1 = deferred.AppendVertex(new Vector3d(-1, -1, 0));
            int tHighA = deferred.AppendTriangle(dc, dh1, dc2);    // Comp A intact cycle (highest eids > eStart)
            int dropBack = deferred.FindEdge(dc, da2);
            var defLoops = new MeshBoundaryLoops(deferred, false) { EdgeFilterF = e => e != dropBack };
            Assert.True(defLoops.Compute());
            Assert.True(defLoops.SawInconsistentOrientation);
            Assert.Equal(3, defLoops.Count);
            Assert.Single(defLoops.Spans);
            Assert.Equal(deferred.GetTriEdges(tLowA).a, defLoops.Loops[0].Edges.Min());
            Assert.Equal(deferred.GetTriEdges(tCleanB).a, defLoops.Loops[1].Edges.Min());
            Assert.Equal(deferred.GetTriEdges(tHighA).a, defLoops.Loops[2].Edges.Min());
            Assert.Contains(dc2, defLoops.Loops[0].BowtieVertices);
            Assert.Null(defLoops.Loops[1].BowtieVertices);
            Assert.Contains(dc, defLoops.Loops[2].BowtieVertices);

            // M3 killer: open span whose forward walk turns into a closed bowtie petal (visiting B twice)
            // before hitting open ends on both sides. The repeated-vertex check on checkSpan must detect B
            // and trigger component fallback so the petal is split out as a closed loop and the span stays simple.
            var petalSpan = new DMesh3();
            int psIn = petalSpan.AppendVertex(new Vector3d(-1, 0, 0));
            int psB = petalSpan.AppendVertex(Vector3d.Zero);
            int psInDrop = petalSpan.AppendVertex(new Vector3d(-1, 1, 0));
            int psP1 = petalSpan.AppendVertex(new Vector3d(0, -1, 0));
            int psP2 = petalSpan.AppendVertex(new Vector3d(1, -1, 0));
            int psOut = petalSpan.AppendVertex(new Vector3d(1, 1, 0));
            int psOutDrop = petalSpan.AppendVertex(new Vector3d(0, 1, 0));
            petalSpan.AppendTriangle(psIn, psB, psInDrop);         // lowest eid: psIn -> psB
            petalSpan.AppendTriangle(psB, psP1, psP2);             // closed petal (sharpest turn from psIn->psB)
            petalSpan.AppendTriangle(psB, psOut, psOutDrop);       // outgoing tail: psB -> psOut
            var psKept = new HashSet<int> {
                petalSpan.FindEdge(psIn, psB),
                petalSpan.FindEdge(psB, psP1),
                petalSpan.FindEdge(psP1, psP2),
                petalSpan.FindEdge(psP2, psB),
                petalSpan.FindEdge(psB, psOut)
            };
            var psLoops = new MeshBoundaryLoops(petalSpan, false) { EdgeFilterF = psKept.Contains };
            Assert.True(psLoops.Compute());
            Assert.False(psLoops.SawInconsistentOrientation);
            Assert.Single(psLoops.Loops);
            Assert.Single(psLoops.Spans);
            Assert.Equal(3, psLoops.Loops[0].EdgeCount);
            Assert.Equal(2, psLoops.Spans[0].EdgeCount);
            Assert.Equal(psLoops.Spans[0].Vertices.Length, psLoops.Spans[0].Vertices.Distinct().Count());
            Assert.Equal(new[] { psIn, psB, psOut }, psLoops.Spans[0].Vertices);
        }

        [Fact]
        public void Filtered_InconsistentOrientationAtUncutBowtie_KeepsClosedLoopsWithoutThrowing()
        {
            // Two fans meeting at an uncut bowtie (EdgeFilterF accepts all boundary edges):
            // flipping one triangle makes in_deg != out_deg at the bowtie, but kv.Value == totalBdry
            // so it must NOT be treated as a filter-cut open endpoint (must not throw with ThrowException).
            DMesh3 mesh = Fans(2).Mesh;
            int center = mesh.VertexIndices().First(v => mesh.IsBowtieVertex(v));
            int flipTri = mesh.VtxTrianglesItr(center).First();
            mesh.ReverseTriOrientation(flipTri);

            var loops = new MeshBoundaryLoops(mesh, false) {
                EdgeFilterF = e => true,
                SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException,
                FailureBehavior = MeshBoundaryLoops.FailureBehaviors.ThrowException
            };
            Assert.True(loops.Compute());
            Assert.True(loops.SawInconsistentOrientation);
            Assert.False(loops.SawOpenSpans);
            Assert.Equal(2, loops.Count);
            Assert.Empty(loops.Spans);
            Assert.All(loops.Loops, l => Assert.True(l.CheckValidity(FailMode.ReturnOnly)));
        }

        [Fact]
        public void EdgeLoop_ReverseAndCorrectOrientation_KeepEdgesAlignedWithVertices()
        {
            DMesh3 mesh = OpenBox();
            EdgeLoop loop = new MeshBoundaryLoops(mesh)[0];
            Assert.True(loop.CheckValidity(FailMode.ReturnOnly));
            int[] origVerts = (int[])loop.Vertices.Clone();
            int[] origEdges = (int[])loop.Edges.Clone();

            loop.Reverse();
            Assert.True(loop.CheckValidity(FailMode.ReturnOnly));
            int n = loop.VertexCount;
            for (int i = 0; i < n; ++i) {
                Index2i ev = mesh.GetEdgeV(loop.Edges[i]);
                int a = loop.Vertices[i], b = loop.Vertices[(i + 1) % n];
                Assert.True((ev.a == a && ev.b == b) || (ev.a == b && ev.b == a));
            }

            Assert.True(loop.CorrectOrientation());
            Assert.True(loop.CheckValidity(FailMode.ReturnOnly));
            Assert.Equal(origVerts, loop.Vertices);
            Assert.Equal(origEdges, loop.Edges);

            // Upstream contract: Reverse() with null Edges throws ArgumentNullException.
            var nullEdgesLoop = new EdgeLoop(mesh) { Vertices = new[] { 0, 1, 2 }, Edges = null };
            Assert.Throws<ArgumentNullException>(() => nullEdgesLoop.Reverse());
        }

        [Theory]
        [InlineData(MeshBoundaryLoops.SpanBehaviors.Compute)]
        [InlineData(MeshBoundaryLoops.SpanBehaviors.Ignore)]
        public void Filtered_DiagonalStripGridWithBowties_NeverFlagsFalseInconsistentOrientation(MeshBoundaryLoops.SpanBehaviors policy)
        {
            // 10x10 grid with a diagonal strip of quads removed (creating bowties along the cut),
            // filtered to edges with midpoint x < centre. Consistently oriented mesh must never set
            // SawInconsistentOrientation and every loop/span must follow boundary orientation.
            DMesh3 mesh = new GriddedRectGenerator() { Width = 10, Height = 10, EdgeVertices = 11 }.Generate().MakeDMesh();
            foreach (int tid in mesh.TriangleIndices().ToArray()) {
                Vector3d c = mesh.GetTriCentroid(tid);
                int i = (int)Math.Floor(c.x + 5.0);
                int j = (int)Math.Floor(c.z + 5.0);
                if ((i + j) % 5 == 2 && i >= 3)
                    mesh.RemoveTriangle(tid, true, false);
            }
            Assert.True(mesh.VertexIndices().Any(mesh.IsBowtieVertex));

            double centerX = mesh.CachedBounds.Center.x;
            Func<int, bool> filter = eid => {
                Index2i ev = mesh.GetEdgeV(eid);
                return 0.5 * (mesh.GetVertex(ev.a).x + mesh.GetVertex(ev.b).x) < centerX;
            };

            var loops = new MeshBoundaryLoops(mesh, false) {
                SpanBehavior = policy,
                EdgeFilterF = filter
            };
            Assert.True(loops.Compute());
            Assert.False(loops.SawInconsistentOrientation);
            Assert.False(loops.FellBackToSpansOnFailure);
            Assert.True(loops.SawOpenSpans);

            foreach (EdgeLoop loop in loops.Loops) {
                Assert.True(loop.CheckValidity(FailMode.ReturnOnly));
                Assert.True(loops.IsConsistentlyOriented(loop));
            }
            if (policy == MeshBoundaryLoops.SpanBehaviors.Compute) {
                Assert.NotEmpty(loops.Spans);
                foreach (EdgeSpan span in loops.Spans) {
                    Assert.True(span.CheckValidity(FailMode.ReturnOnly));
                    for (int k = 0; k < span.EdgeCount; ++k)
                        Assert.Equal(span.Vertices[k], mesh.GetOrientedBoundaryEdgeV(span.Edges[k]).a);
                }
                int[] expected = MeshIterators.BoundaryEdges(mesh).Where(filter).OrderBy(e => e).ToArray();
                int[] actual = loops.Loops.SelectMany(l => l.Edges).Concat(loops.Spans.SelectMany(s => s.Edges)).OrderBy(e => e).ToArray();
                Assert.Equal(expected, actual);
            } else {
                Assert.Empty(loops.Spans);
            }

            // Full filter (all boundary edges): upstream fast path populates each sub-loop's BowtieVertices
            // with all bowties encountered on its walk.
            var fullFiltered = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = e => true };
            Assert.True(fullFiltered.Compute());
            Assert.False(fullFiltered.SawInconsistentOrientation);
            Assert.Contains(fullFiltered.Loops, l => l.BowtieVertices != null && l.BowtieVertices.Length > 1);
            foreach (EdgeLoop loop in fullFiltered.Loops) {
                int[] loopBowties = loop.Vertices.Where(mesh.IsBowtieVertex).Distinct().ToArray();
                if (loopBowties.Length == 0) {
                    Assert.Null(loop.BowtieVertices);
                } else {
                    Assert.NotNull(loop.BowtieVertices);
                    Assert.All(loop.BowtieVertices, bv => Assert.True(mesh.IsBowtieVertex(bv)));
                    foreach (int bv in loopBowties)
                        Assert.Contains(bv, loop.BowtieVertices);
                }
            }
        }

        [Fact]
        public void Filtered_BackwardsWalkedSpan_ReversesToBoundaryOrientation_AndSortsComponentEndpoints()
        {
            // Single triangle (0, 1, 2): drop edge (1, 2), keeping e01 (eid 0) and e20 (eid 2).
            // The smallest-eid odd endpoint is vertex 1 (end of oriented chain 2->0->1), so the raw open trail
            // walks backwards 1->0->2 and add_span must reverse it to 2->0->1.
            var tri = new DMesh3();
            int a = tri.AppendVertex(new Vector3d(0, 0, 0));
            int b = tri.AppendVertex(new Vector3d(1, 0, 0));
            int c = tri.AppendVertex(new Vector3d(0, 1, 0));
            tri.AppendTriangle(a, b, c);
            int drop = tri.FindEdge(b, c);
            var triLoops = new MeshBoundaryLoops(tri, false) { EdgeFilterF = e => e != drop };
            Assert.True(triLoops.Compute());
            Assert.False(triLoops.SawInconsistentOrientation);
            Assert.Empty(triLoops.Loops);
            Assert.Single(triLoops.Spans);
            EdgeSpan span = triLoops.Spans[0];
            Assert.True(span.CheckValidity(FailMode.ReturnOnly));
            Assert.Equal(new[] { c, a, b }, span.Vertices);
            for (int k = 0; k < span.EdgeCount; ++k)
                Assert.Equal(span.Vertices[k], tri.GetOrientedBoundaryEdgeV(span.Edges[k]).a);

            // Minimal filter-cut bowtie: two fans meeting at center (4 boundary edges: 2 in, 2 out).
            // Keeping only the two incoming edges leaves center with even filtered degree 2 (in=2, out=0).
            // Open trails must split at center (two 1-edge consistently oriented spans) rather than merging
            // them across center and falsely setting SawInconsistentOrientation.
            var cutBowtie = new DMesh3();
            int cbA = cutBowtie.AppendVertex(new Vector3d(1, 0, 0));
            int cbCenter = cutBowtie.AppendVertex(Vector3d.Zero);
            int cbB = cutBowtie.AppendVertex(new Vector3d(0, 1, 0));
            int cbC = cutBowtie.AppendVertex(new Vector3d(-1, 0, 0));
            int cbD = cutBowtie.AppendVertex(new Vector3d(0, -1, 0));
            cutBowtie.AppendTriangle(cbA, cbCenter, cbB);   // oriented edge cbA -> cbCenter is eid 0
            cutBowtie.AppendTriangle(cbC, cbCenter, cbD);   // oriented edge cbC -> cbCenter
            int eIn1 = cutBowtie.FindEdge(cbA, cbCenter);
            int eIn2 = cutBowtie.FindEdge(cbC, cbCenter);
            var cbLoops = new MeshBoundaryLoops(cutBowtie, false) {
                EdgeFilterF = e => e == eIn1 || e == eIn2
            };
            Assert.True(cbLoops.Compute());
            Assert.False(cbLoops.SawInconsistentOrientation);
            Assert.Empty(cbLoops.Loops);
            Assert.Equal(2, cbLoops.SpanCount);
            Assert.All(cbLoops.Spans, s => {
                Assert.True(s.CheckValidity(FailMode.ReturnOnly));
                Assert.Equal(1, s.EdgeCount);
                Assert.Equal(s.Vertices[0], cutBowtie.GetOrientedBoundaryEdgeV(s.Edges[0]).a);
            });

            // Single component with closed T0 + 2-edge chains (lower eids, depth 2 from center) + 1-edge chains
            // (higher eids, depth 1 from center) meeting at a balanced even-degree center (in=3, out=3):
            // BFS discovers the depth-1 higher-eid endpoints before the depth-2 lower-eid endpoints, so
            // sorting comp_edges is required to order Spans by ascending edge ID.
            var mesh = new DMesh3();
            int center = mesh.AppendVertex(Vector3d.Zero);
            int v0 = mesh.AppendVertex(new Vector3d(1, 0, 0)), v1 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int c1 = mesh.AppendVertex(new Vector3d(-1, 1, 0)), c2 = mesh.AppendVertex(new Vector3d(-2, 1, 0));
            int d1 = mesh.AppendVertex(new Vector3d(-1, -1, 0)), d2 = mesh.AppendVertex(new Vector3d(-2, -1, 0));
            int a1 = mesh.AppendVertex(new Vector3d(1, -1, 0)), a2 = mesh.AppendVertex(new Vector3d(2, -1, 0));
            int b1 = mesh.AppendVertex(new Vector3d(1, 1, 0)), b2 = mesh.AppendVertex(new Vector3d(2, 1, 0));
            mesh.AppendTriangle(v0, v1, center);  // T0 (intact): e0=(v0,v1), e1=(v1,center), e2=(center,v0)
            mesh.AppendTriangle(c2, c1, center);  // Chain C (in): keep c2->c1 and c1->center, drop center->c2
            mesh.AppendTriangle(center, d1, d2);  // Chain D (out): keep center->d1 and d1->d2, drop d2->center
            mesh.AppendTriangle(a1, center, a2);  // Chain A (in): keep only a1->center (depth 1, higher eid)
            mesh.AppendTriangle(center, b1, b2);  // Chain B (out): keep only center->b1 (depth 1, higher eid)
            var kept = new HashSet<int> {
                mesh.FindEdge(v0, v1), mesh.FindEdge(v1, center), mesh.FindEdge(center, v0),
                mesh.FindEdge(c2, c1), mesh.FindEdge(c1, center),
                mesh.FindEdge(center, d1), mesh.FindEdge(d1, d2),
                mesh.FindEdge(a1, center), mesh.FindEdge(center, b1)
            };
            var comp = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = kept.Contains };
            Assert.True(comp.Compute());
            Assert.False(comp.SawInconsistentOrientation);
            Assert.Single(comp.Loops);
            Assert.Equal(2, comp.SpanCount);
            Assert.True(comp.Spans[0].Edges.Min() < comp.Spans[1].Edges.Min(),
                $"Expected Spans[0] min eid ({comp.Spans[0].Edges.Min()}) < Spans[1] min eid ({comp.Spans[1].Edges.Min()})");
        }

        [Fact]
        public void InconsistentOrientation_FlippedLowestEdge_FollowsMajorityOrientation()
        {
            // Flip only the triangle owning the lowest-ID boundary edge of OpenBox (4 boundary edges).
            // The closed walk starts forward along that flipped edge (1 of 4 edges forward, 3 backwards),
            // so BuildOrientedLoop must reverse the loop so 3 of 4 edges follow boundary orientation.
            DMesh3 mesh = OpenBox();
            int lowestBdryEdge = MeshIterators.BoundaryEdges(mesh).Min();
            int flippedTri = mesh.GetEdgeT(lowestBdryEdge).a;
            mesh.ReverseTriOrientation(flippedTri);

            var loops = new MeshBoundaryLoops(mesh);
            Assert.True(loops.SawInconsistentOrientation);
            Assert.Single(loops.Loops);
            EdgeLoop loop = loops[0];
            Assert.Equal(4, loop.VertexCount);
            Assert.True(loop.CheckValidity(FailMode.ReturnOnly));
            int forwardCount = 0;
            for (int i = 0; i < loop.VertexCount; ++i) {
                if (mesh.GetOrientedBoundaryEdgeV(loop.Edges[i]).a == loop.Vertices[i])
                    forwardCount++;
            }
            Assert.Equal(3, forwardCount);
        }

        [Fact]
        public void EmptyMeshAndSingleTriangle_HaveContractBoundaryCounts()
        {
            var empty = new MeshBoundaryLoops(new DMesh3());
            Assert.Equal(0, empty.Count);
            Assert.Equal(0, empty.SpanCount);
            var mesh = new DMesh3();
            mesh.AppendTriangle(mesh.AppendVertex(Vector3d.Zero), mesh.AppendVertex(Vector3d.AxisX), mesh.AppendVertex(Vector3d.AxisY));
            var loops = new MeshBoundaryLoops(mesh);
            AssertSuccessfulCycles(mesh, loops);
            Assert.Equal(3, loops[0].VertexCount);
        }

        [Theory]
        [InlineData("crazy_boundary.obj")]
        [InlineData("bunny_bowties.obj")]
        [InlineData("crazyhole.obj")]
        public void UpstreamProblemMeshes_DecomposeIntoSimpleLoops(string file)
        {
            DMesh3 mesh = LoadTestFile(file);
            var loops = new MeshBoundaryLoops(mesh);
            Validate(mesh, loops, false);
        }
    }
}
