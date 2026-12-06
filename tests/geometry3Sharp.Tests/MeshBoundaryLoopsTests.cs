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

        static uint LowBias32(uint x)
        {
            x ^= x >> 16;
            x *= 0x7feb352du;
            x ^= x >> 15;
            x *= 0x846ca68bu;
            x ^= x >> 16;
            return x;
        }

        static DMesh3 MakeXYRandGrid(int seed)
        {
            var m = new DMesh3();
            for (int j = 0; j < 10; ++j)
                for (int i = 0; i < 10; ++i)
                    m.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < 9; ++j)
                for (int i = 0; i < 9; ++i) {
                    if (LowBias32(unchecked((uint)(i * 31 + j * 977 + seed * 7919 + 1))) % 100 < 30)
                        continue;
                    int v00 = j * 10 + i, v10 = v00 + 1, v01 = v00 + 10, v11 = v01 + 1;
                    m.AppendTriangle(v00, v10, v11);
                    m.AppendTriangle(v00, v11, v01);
                }
            return m;
        }

        static DMesh3 MakeCutNormalizedCubeSphere()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { EdgeVertices = 8, Radius = 3 }.Generate().MakeDMesh();
            foreach (int tid in sphere.TriangleIndices().ToArray()) {
                Vector3d c = sphere.GetTriCentroid(tid);
                if (c.x > 2.2 || c.y > 2.4 || (c.z < -2.0 && c.x > 0.0))
                    sphere.RemoveTriangle(tid, true, false);
            }
            return sphere;
        }

        [Theory]
        [InlineData("loop_order_and_span_bowties_grid")]
        [InlineData("cut_sphere_walk_bowties")]
        [InlineData("open_span_throw_vertex")]
        [InlineData("cut_sphere_one_edge_span")]
        [InlineData("rand3_open_span_end_at_bowtie")]
        [InlineData("rand0_r95_8_closed_walk_one_edge_span")]
        [InlineData("deferred_component_order_and_n1")]
        [InlineData("petal_open_span_repeated_vertex")]
        public void Filtered_UpstreamParity_LoopOrderBowtiesSpansAndThrowMessage(string scenario)
        {
            if (scenario == "loop_order_and_span_bowties_grid") {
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

                Func<int, bool> filterX = eid => {
                    Index2i ev = grid.GetEdgeV(eid);
                    return 0.5 * (grid.GetVertex(ev.a).x + grid.GetVertex(ev.b).x) < center.x;
                };
                var loops3 = new MeshBoundaryLoops(grid, false) { EdgeFilterF = filterX };
                Assert.True(loops3.Compute());
                Assert.False(loops3.SawInconsistentOrientation);
                Assert.NotEmpty(loops3.Spans);
                Assert.All(loops3.Spans, s => Assert.Null(s.BowtieVertices));
            } else if (scenario == "cut_sphere_walk_bowties") {
                DMesh3 sphere = MakeCutNormalizedCubeSphere();
                var loops2 = new MeshBoundaryLoops(sphere, false) { EdgeFilterF = e => true };
                Assert.True(loops2.Compute());
                Assert.False(loops2.SawInconsistentOrientation);
                Assert.Equal(new[] { 22, 217, 23 }, loops2[0].Vertices);
                Assert.Equal(new[] { 76, 22, 18 }, loops2[0].BowtieVertices);
            } else if (scenario == "open_span_throw_vertex") {
                DMesh3 cyl = new OpenCylinderGenerator() { Slices = 24, BaseRadius = 2, TopRadius = 1.5f, Height = 3 }.Generate().MakeDMesh();
                var loops4 = new MeshBoundaryLoops(cyl, false) {
                    EdgeFilterF = e => e % 3 != 0,
                    SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException
                };
                var ex = Assert.Throws<MeshBoundaryLoopsException>(() => loops4.Compute());
                Assert.Contains("vertex 22", ex.Message);
            } else if (scenario == "cut_sphere_one_edge_span") {
                // 1-edge filtered spans on cut sphere (x < 0) must follow boundary orientation (kills F2).
                DMesh3 sphere = MakeCutNormalizedCubeSphere();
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
            } else if (scenario == "rand3_open_span_end_at_bowtie") {
                // Open span ending normally at a filter-cut bowtie closes as master does (kills M1).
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
            } else if (scenario == "rand0_r95_8_closed_walk_one_edge_span") {
                // Finding 1 (7457753536): closed-walk -1 on 1-edge span keeps master's valid convert-to-span output.
                DMesh3 rand0 = MakeXYRandGrid(0);
                Func<int, bool> r95_8 = e => LowBias32(unchecked((uint)e * 2654435761u + 8u * 97u + 95u)) % 100 < 95;
                var bl = new MeshBoundaryLoops(rand0, false) { EdgeFilterF = r95_8 };
                Assert.True(bl.Compute());
                Assert.False(bl.SawInconsistentOrientation);
                Assert.Equal(2, bl.Count);
                Assert.Equal(4, bl.SpanCount);
                Assert.Equal(new[] { 37, 36, 46, 47 }, bl.Loops[0].Vertices);
                Assert.Equal(new[] { 56, 55, 65, 66, 67, 57 }, bl.Loops[1].Vertices);
                Assert.Equal(new[] { 65 }, bl.Loops[1].BowtieVertices);
                Assert.Equal(new[] { 43, 44, 45, 35, 34 }, bl.Spans[2].Vertices);
                Assert.Equal(new[] { 33, 43 }, bl.Spans[3].Vertices);
                int[] expected = MeshIterators.BoundaryEdges(rand0).Where(r95_8).OrderBy(e => e).ToArray();
                int[] actual = bl.Loops.SelectMany(l => l.Edges).Concat(bl.Spans.SelectMany(s => s.Edges)).OrderBy(e => e).ToArray();
                Assert.Equal(expected, actual);
            } else if (scenario == "deferred_component_order_and_n1") {
                // Per-component fallback & M6/M6b/N1 killer: Comp A has T_low (eids < eStart, attached at dc2),
                // flipped 2-triangle open fan (eStart), and flipped 2-triangle closed quad T_high (eids > eStart,
                // bridging dc and dc2), while clean Comp B has mid-high eids.
                // Fallback must re-emit T_low (ce <= eStart, kills M6b), defer T_high (ce > eStart, kills M6),
                // and then walk T_high directly via comp_in_fallback[eid] without re-entering fallback (kills N1).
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
                int dh2 = deferred.AppendVertex(new Vector3d(-1, -2, 0));
                int tHighA = deferred.AppendTriangle(dc, dh1, dc2);    // Comp A closed quad tri 1 (eids > eStart)
                deferred.AppendTriangle(dh1, dc2, dh2);                // Comp A closed quad tri 2 (flipped -> kills N1)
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
            } else if (scenario == "petal_open_span_repeated_vertex") {
                // M3 killer: open span whose forward walk turns into a closed bowtie petal (visiting B twice).
                var petalSpan = new DMesh3();
                int psIn = petalSpan.AppendVertex(new Vector3d(-1, 0, 0));
                int psB = petalSpan.AppendVertex(Vector3d.Zero);
                int psInDrop = petalSpan.AppendVertex(new Vector3d(-1, 1, 0));
                int psP1 = petalSpan.AppendVertex(new Vector3d(0, -1, 0));
                int psP2 = petalSpan.AppendVertex(new Vector3d(1, -1, 0));
                int psOut = petalSpan.AppendVertex(new Vector3d(1, 1, 0));
                int psOutDrop = petalSpan.AppendVertex(new Vector3d(0, 1, 0));
                petalSpan.AppendTriangle(psIn, psB, psInDrop);
                petalSpan.AppendTriangle(psB, psP1, psP2);
                petalSpan.AppendTriangle(psB, psOut, psOutDrop);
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
            } else {
                Assert.Fail("Unknown scenario: " + scenario);
            }
        }

        [Fact]
        public void Filtered_PerComponentFallback_LinearWorkAcrossSizes()
        {
            // Finding 2 (7457753536): K flipped-fan components (each preceded by a clean loop on the same
            // bowtie so fast-path loops must be unwound) must do O(K) total fallback work, not O(K^2).
            int MeasureWork(int K)
            {
                var mesh = new DMesh3();
                for (int c = 0; c < K; ++c) {
                    double x = c * 5.0;
                    int b = mesh.AppendVertex(new Vector3d(x, 0, 0));
                    int l1 = mesh.AppendVertex(new Vector3d(x - 1, 0, 0));
                    int l2 = mesh.AppendVertex(new Vector3d(x, -1, 0));
                    mesh.AppendTriangle(b, l1, l2); // clean fast-path loop unwound when flipped fan falls back
                    int v1 = mesh.AppendVertex(new Vector3d(x + 1, 0, 0));
                    int v2 = mesh.AppendVertex(new Vector3d(x + 1, 1, 0));
                    int v3 = mesh.AppendVertex(new Vector3d(x, 1, 0));
                    mesh.AppendTriangle(b, v1, v2);
                    mesh.AppendTriangle(b, v3, v2); // flipped
                }
                var bl = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = e => true };
                Assert.True(bl.Compute());
                Assert.Equal(2 * K, bl.Count);
                Assert.Empty(bl.Spans);
                Assert.Equal(1, bl.CompactionCount);
                return bl.FallbackWorkCount;
            }

            int w64 = MeasureWork(64);
            int w256 = MeasureWork(256);
            int w1024 = MeasureWork(1024);
            Assert.True(w64 > 0);
            Assert.True(w256 < 5 * w64, $"Expected linear work growth: w64={w64}, w256={w256}");
            Assert.True(w1024 < 5 * w256, $"Expected linear work growth: w256={w256}, w1024={w1024}");
        }

        [Fact]
        public void Filtered_ThrowCompactsNullsAndReuseIsClean_AndOneEdgeRuleIsComponentLocal()
        {
            // F1 (7458829067): fallback unwinds a clean loop (creating a null slot) and a later component throws
            // under SpanBehavior.ThrowException on the fast path. finally must compact Loops/Spans so no nulls leak.
            var throwMesh = new DMesh3();
            int b = throwMesh.AppendVertex(Vector3d.Zero);
            int l1 = throwMesh.AppendVertex(new Vector3d(-1, 0, 0));
            int l2 = throwMesh.AppendVertex(new Vector3d(0, -1, 0));
            throwMesh.AppendTriangle(b, l1, l2); // clean fast-path loop unwound by flipped fan fallback
            int v1 = throwMesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = throwMesh.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = throwMesh.AppendVertex(new Vector3d(0, 1, 0));
            throwMesh.AppendTriangle(b, v1, v2);
            throwMesh.AppendTriangle(b, v3, v2); // flipped
            int oa = throwMesh.AppendVertex(new Vector3d(10, 0, 0));
            int ob = throwMesh.AppendVertex(new Vector3d(11, 0, 0));
            int oc = throwMesh.AppendVertex(new Vector3d(10, 1, 0));
            throwMesh.AppendTriangle(oa, ob, oc);
            int dropOpen = throwMesh.FindEdge(ob, oc);

            var blThrow = new MeshBoundaryLoops(throwMesh, false) {
                EdgeFilterF = e => e != dropOpen,
                SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException
            };
            var ex = Assert.Throws<MeshBoundaryLoopsException>(() => blThrow.Compute());
            Assert.True(ex.UnclosedLoop);
            Assert.All(blThrow.Loops, l => Assert.NotNull(l));
            Assert.All(blThrow.Spans, s => Assert.NotNull(s));
            Assert.Equal(2, blThrow.Count);
            Assert.True(blThrow.MaxVerticesLoopIndex >= 0);

            // F1 reuse: running Compute() twice on the same instance with fallback + open span gives identical output.
            var blReuse = new MeshBoundaryLoops(throwMesh, false) { EdgeFilterF = e => e != dropOpen };
            Assert.True(blReuse.Compute());
            int[][] firstLoops = blReuse.Loops.Select(l => l.Vertices.ToArray()).ToArray();
            int[][] firstSpans = blReuse.Spans.Select(s => s.Vertices.ToArray()).ToArray();
            bool firstSawOpen = blReuse.SawOpenSpans;

            Assert.True(blReuse.Compute());
            Assert.All(blReuse.Loops, l => Assert.NotNull(l));
            Assert.All(blReuse.Spans, s => Assert.NotNull(s));
            Assert.Equal(firstSawOpen, blReuse.SawOpenSpans);
            Assert.Equal(firstLoops.Length, blReuse.Count);
            Assert.Equal(firstSpans.Length, blReuse.SpanCount);
            for (int i = 0; i < firstLoops.Length; ++i)
                Assert.Equal(firstLoops[i], blReuse.Loops[i].Vertices);
            for (int i = 0; i < firstSpans.Length; ++i)
                Assert.Equal(firstSpans[i], blReuse.Spans[i].Vertices);

            // F2 (7458829067): 1-edge closed-walk -1 rule must not depend on an unrelated component's open span.
            // Pinwheel (o,a,b), (o,c,b), (o,c,d), (o,a,d) has 4 alternating boundary edges (a->b, c->b, c->d, a->d)
            // all ending at bowtie sinks b and d (whose clean low-eid loops L_b, L_d consume their only outgoing edges).
            // Every edge hits eNext == -1 at loop_edges.Count == 1 with orig_bdry == bdry_nbrs == 4; with cross-component
            // SawOpenSpans, a preceding unrelated open-span triangle turns the pinwheel loop into four 1-edge spans.
            int AppendAlternatingPinwheel(DMesh3 m)
            {
                int bV = m.AppendVertex(new Vector3d(1, 0, 0));
                int bl1 = m.AppendVertex(new Vector3d(2, 0, 0));
                int bl2 = m.AppendVertex(new Vector3d(2, 1, 0));
                m.AppendTriangle(bV, bl1, bl2);     // clean low-eid loop at bowtie sink bV
                int dV = m.AppendVertex(new Vector3d(-1, 0, 0));
                int dl1 = m.AppendVertex(new Vector3d(-2, 0, 0));
                int dl2 = m.AppendVertex(new Vector3d(-2, -1, 0));
                m.AppendTriangle(dV, dl1, dl2);     // clean low-eid loop at bowtie sink dV
                int o = m.AppendVertex(Vector3d.Zero);
                int aV = m.AppendVertex(new Vector3d(0, 1, 0));
                int cV = m.AppendVertex(new Vector3d(0, -1, 0));
                m.AppendTriangle(o, aV, bV);        // boundary aV -> bV
                m.AppendTriangle(o, cV, bV);        // boundary cV -> bV (flipped)
                m.AppendTriangle(o, cV, dV);        // boundary cV -> dV
                m.AppendTriangle(o, aV, dV);        // boundary aV -> dV (flipped)
                return bV;
            }

            var alone = new DMesh3();
            int bAlone = AppendAlternatingPinwheel(alone);
            var blAlone = new MeshBoundaryLoops(alone, false) { EdgeFilterF = e => true };
            Assert.True(blAlone.Compute());
            Assert.Equal(3, blAlone.Count);
            Assert.Empty(blAlone.Spans);
            Assert.True(blAlone.SawInconsistentOrientation);

            var withUnrelated = new DMesh3();
            int ua = withUnrelated.AppendVertex(new Vector3d(-20, 0, 0));
            int ub = withUnrelated.AppendVertex(new Vector3d(-19, 0, 0));
            int uc = withUnrelated.AppendVertex(new Vector3d(-20, 1, 0));
            withUnrelated.AppendTriangle(ua, ub, uc);
            int dropUnrelated = withUnrelated.FindEdge(ub, uc);
            int bWith = AppendAlternatingPinwheel(withUnrelated);
            var blWith = new MeshBoundaryLoops(withUnrelated, false) { EdgeFilterF = e => e != dropUnrelated };
            Assert.True(blWith.Compute());
            Assert.Equal(3, blWith.Count);
            Assert.Single(blWith.Spans); // only the unrelated triangle's span; pinwheel component has 0 spans
            Assert.DoesNotContain(bWith, blWith.Spans[0].Vertices);
            Assert.Equal(
                blAlone.Loops.Select(l => l.VertexCount).OrderBy(x => x).ToArray(),
                blWith.Loops.Select(l => l.VertexCount).OrderBy(x => x).ToArray());
        }

        [Fact]
        public void Filtered_ReuseResetsFallbackNullCountsAndOpenSpanState()
        {
            // M2 (7459268127): verify reuse across Compute() calls resets all per-call state
            // (null_span_count, null_loop_count, open_span_bowties, ignored_span_edges).

            // 1. N4/N5 mesh (lower-eid open-span triangle + higher-eid interleaved-bowtie component):
            //    compute twice on one instance and verify identical SawOpenSpans, Loops, and Spans.
            var n45 = new DMesh3();
            int n45a = n45.AppendVertex(new Vector3d(-10, 0, 0));
            int n45b = n45.AppendVertex(new Vector3d(-9, 0, 0));
            int n45c = n45.AppendVertex(new Vector3d(-10, 1, 0));
            n45.AppendTriangle(n45a, n45b, n45c);
            int n45Drop = n45.FindEdge(n45b, n45c);
            AppendInterleavedBowties(n45);

            var blN45 = new MeshBoundaryLoops(n45, false) { EdgeFilterF = e => e != n45Drop };
            Assert.True(blN45.Compute());
            bool saw1 = blN45.SawOpenSpans;
            int[][] loops1 = blN45.Loops.Select(l => l.Vertices.ToArray()).ToArray();
            int[][] spans1 = blN45.Spans.Select(s => s.Vertices.ToArray()).ToArray();
            Assert.True(saw1);
            Assert.Equal(2, loops1.Length);
            Assert.Single(spans1);

            Assert.True(blN45.Compute());
            Assert.Equal(saw1, blN45.SawOpenSpans);
            Assert.Equal(loops1.Length, blN45.Count);
            Assert.Equal(spans1.Length, blN45.SpanCount);
            for (int i = 0; i < loops1.Length; ++i)
                Assert.Equal(loops1[i], blN45.Loops[i].Vertices);
            for (int i = 0; i < spans1.Length; ++i)
                Assert.Equal(spans1[i], blN45.Spans[i].Vertices);

            // 2. Kills M2a (persistent null_span_count): Comp 1 emits a fast-path span [b, a] that is unwound
            //    (null_span_count++) by a flipped fan on b (both fan edges incoming to b) and re-emitted; Comp 2
            //    is an interleaved bowtie with 0 spans that recomputes SawOpenSpans = (Spans.Count > null_span_count).
            //    If null_span_count persists across Compute(), Run 2 has Spans.Count == 2 <= null_span_count == 2 -> SawOpenSpans == false.
            var spanUnwind = new DMesh3();
            int b = spanUnwind.AppendVertex(Vector3d.Zero);
            int a = spanUnwind.AppendVertex(new Vector3d(-1, 0, 0));
            int c = spanUnwind.AppendVertex(new Vector3d(-1, -1, 0));
            spanUnwind.AppendTriangle(b, a, c); // lowest eid: b->a (fast-path span), drop (a,c) & (c,b)
            int v1 = spanUnwind.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = spanUnwind.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = spanUnwind.AppendVertex(new Vector3d(0, 1, 0));
            spanUnwind.AppendTriangle(v1, b, v2); // incoming v1->b
            spanUnwind.AppendTriangle(v3, b, v2); // flipped, incoming v3->b -> triggers fallback unwinding [b,a]
            int dropAC = spanUnwind.FindEdge(a, c), dropCB = spanUnwind.FindEdge(c, b);
            AppendInterleavedBowties(spanUnwind);

            var blSpanReuse = new MeshBoundaryLoops(spanUnwind, false) { EdgeFilterF = e => e != dropAC && e != dropCB };
            Assert.True(blSpanReuse.Compute());
            Assert.True(blSpanReuse.SawOpenSpans);
            int[][] suLoops1 = blSpanReuse.Loops.Select(l => l.Vertices.ToArray()).ToArray();
            int[][] suSpans1 = blSpanReuse.Spans.Select(s => s.Vertices.ToArray()).ToArray();
            Assert.Single(suSpans1);
            Assert.Equal(3, suLoops1.Length);

            Assert.True(blSpanReuse.Compute());
            Assert.True(blSpanReuse.SawOpenSpans);
            Assert.Equal(suLoops1.Length, blSpanReuse.Count);
            Assert.Equal(suSpans1.Length, blSpanReuse.SpanCount);
            for (int i = 0; i < suLoops1.Length; ++i)
                Assert.Equal(suLoops1[i], blSpanReuse.Loops[i].Vertices);
            for (int i = 0; i < suSpans1.Length; ++i)
                Assert.Equal(suSpans1[i], blSpanReuse.Spans[i].Vertices);

            // 3. Kills M2b (persistent open_span_bowties) and M2c (persistent null_loop_count):
            //    Run 1 drops one edge on each clean loop of the alternating pinwheel (adding bV and dV to
            //    open_span_bowties); Run 2 restores e => true on the same instance and must recover 3 closed loops,
            //    0 spans, and CompactionCount == 1 (only from unwinding clean loops, not stale counts).
            var pinwheel = new DMesh3();
            int bV = pinwheel.AppendVertex(new Vector3d(1, 0, 0));
            int bl1 = pinwheel.AppendVertex(new Vector3d(2, 0, 0));
            int bl2 = pinwheel.AppendVertex(new Vector3d(2, 1, 0));
            pinwheel.AppendTriangle(bV, bl1, bl2);
            int dV = pinwheel.AppendVertex(new Vector3d(-1, 0, 0));
            int dl1 = pinwheel.AppendVertex(new Vector3d(-2, 0, 0));
            int dl2 = pinwheel.AppendVertex(new Vector3d(-2, -1, 0));
            pinwheel.AppendTriangle(dV, dl1, dl2);
            int o = pinwheel.AppendVertex(Vector3d.Zero);
            int aV = pinwheel.AppendVertex(new Vector3d(0, 1, 0));
            int cV = pinwheel.AppendVertex(new Vector3d(0, -1, 0));
            pinwheel.AppendTriangle(o, aV, bV);
            pinwheel.AppendTriangle(o, cV, bV);
            pinwheel.AppendTriangle(o, cV, dV);
            pinwheel.AppendTriangle(o, aV, dV);
            int dropB = pinwheel.FindEdge(bl1, bl2), dropD = pinwheel.FindEdge(dl1, dl2);

            var blPin = new MeshBoundaryLoops(pinwheel, false) { EdgeFilterF = e => e != dropB && e != dropD };
            Assert.True(blPin.Compute());
            Assert.True(blPin.SawOpenSpans);

            blPin.EdgeFilterF = e => true;
            Assert.True(blPin.Compute());
            Assert.False(blPin.SawOpenSpans);
            Assert.Equal(3, blPin.Count);
            Assert.Empty(blPin.Spans);
            Assert.Equal(1, blPin.CompactionCount);

            // Reuse after a run with null_loop_count > 0 on a mesh with 0 unwound loops must have CompactionCount == 0 (kills M2c).
            blPin.Mesh = n45;
            blPin.EdgeFilterF = e => e != n45Drop;
            Assert.True(blPin.Compute());
            Assert.Equal(0, blPin.CompactionCount);
        }

        [Theory]
        [InlineData("N2_ce_gt_eStart_interleaved_order")]
        [InlineData("N4_N5_saw_open_spans_preserved")]
        [InlineData("N12_even_degree_cut_bowties_imbalanced")]
        [InlineData("N13_open_trail_uncut_bowtie_no_matching_orientation")]
        [InlineData("N18_fallback_span_behavior_throw_exception")]
        [InlineData("N19_bowtie_closes_at_loop_verts_0")]
        public void Filtered_FallbackAndFastPathMutantGuards(string scenario)
        {
            if (scenario == "N2_ce_gt_eStart_interleaved_order") {
                DMesh3 mesh = InterleavedBowties();
                var bl = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = e => true };
                Assert.True(bl.Compute());
                Assert.Equal(2, bl.Count);
                Assert.Empty(bl.Spans);
                Assert.Equal(new[] { 1, 3, 0, 4 }, bl.Loops[0].Vertices);
                Assert.Equal(new[] { 2, 1, 5, 0 }, bl.Loops[1].Vertices);
                Assert.False(bl.FellBackToSpansOnFailure);
            } else if (scenario == "N4_N5_saw_open_spans_preserved") {
                // Lower-eid triangle with one edge filtered out + higher-eid interleaved component.
                var mesh = new DMesh3();
                int a = mesh.AppendVertex(new Vector3d(-10, 0, 0));
                int b = mesh.AppendVertex(new Vector3d(-9, 0, 0));
                int c = mesh.AppendVertex(new Vector3d(-10, 1, 0));
                mesh.AppendTriangle(a, b, c);
                int drop = mesh.FindEdge(b, c);
                AppendInterleavedBowties(mesh);

                foreach (var policy in new[] { MeshBoundaryLoops.SpanBehaviors.Compute, MeshBoundaryLoops.SpanBehaviors.Ignore }) {
                    var bl = new MeshBoundaryLoops(mesh, false) { SpanBehavior = policy, EdgeFilterF = e => e != drop };
                    Assert.True(bl.Compute());
                    Assert.True(bl.SawOpenSpans, $"SawOpenSpans lost under {policy} after later component fallback");
                    Assert.Equal(2, bl.Count);
                    if (policy == MeshBoundaryLoops.SpanBehaviors.Compute)
                        Assert.Single(bl.Spans);
                    else
                        Assert.Empty(bl.Spans);
                }
            } else if (scenario == "N12_even_degree_cut_bowties_imbalanced") {
                // Two filter-cut bowties w (out=2, in=0) and v (in=2, out=0) connected by two oriented chains;
                // every vertex in the filtered component has EVEN degree 2 (no odd-degree endpoints).
                // Must split into 2 consistently oriented spans via cut_bowties && ri != ro (kills N12).
                var mesh = new DMesh3();
                int w = mesh.AppendVertex(new Vector3d(0, 0, 0));
                int v = mesh.AppendVertex(new Vector3d(2, 0, 0));
                int m1 = mesh.AppendVertex(new Vector3d(1, 1, 0));
                int m2 = mesh.AppendVertex(new Vector3d(1, -1, 0));
                int wDrop1 = mesh.AppendVertex(new Vector3d(0, 2, 0));
                int wDrop2 = mesh.AppendVertex(new Vector3d(0, -2, 0));
                int vDrop1 = mesh.AppendVertex(new Vector3d(2, 2, 0));
                int vDrop2 = mesh.AppendVertex(new Vector3d(2, -2, 0));
                // Upper chain w -> m1 -> v (from two triangles sharing w and v as bowties)
                mesh.AppendTriangle(w, m1, wDrop1);
                mesh.AppendTriangle(m1, v, vDrop1);
                // Lower chain w -> m2 -> v
                mesh.AppendTriangle(w, m2, wDrop2);
                mesh.AppendTriangle(m2, v, vDrop2);
                var kept = new HashSet<int> {
                    mesh.FindEdge(w, m1), mesh.FindEdge(m1, v),
                    mesh.FindEdge(w, m2), mesh.FindEdge(m2, v)
                };
                var bl = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = kept.Contains };
                Assert.True(bl.Compute());
                Assert.False(bl.SawInconsistentOrientation);
                Assert.Empty(bl.Loops);
                Assert.Equal(2, bl.SpanCount);
                Assert.All(bl.Spans, s => {
                    Assert.True(s.CheckValidity(FailMode.ReturnOnly));
                    for (int k = 0; k < s.EdgeCount; ++k)
                        Assert.Equal(s.Vertices[k], mesh.GetOrientedBoundaryEdgeV(s.Edges[k]).a);
                });
            } else if (scenario == "N13_open_trail_uncut_bowtie_no_matching_orientation") {
                // Uncut bowtie B with two flipped 2-triangle fans (all 4 boundary edges at B are outgoing: out=4, in=0).
                // Dropping one outer edge of Fan 1 starts a backwards trail into B with nextCount == 3 and
                // find_left_turn_edge == -1, exercising the uncut-bowtie fallback eNext = all_e[0] (kills N13).
                var mesh = new DMesh3();
                int B = mesh.AppendVertex(Vector3d.Zero);
                int c = mesh.AppendVertex(new Vector3d(1, 0, 0));
                int p1 = mesh.AppendVertex(new Vector3d(1, 1, 0));
                int d = mesh.AppendVertex(new Vector3d(0, 1, 0));
                mesh.AppendTriangle(B, c, p1);
                mesh.AppendTriangle(B, d, p1); // flipped -> B->c and B->d both outgoing
                int e = mesh.AppendVertex(new Vector3d(-1, 0, 0));
                int p2 = mesh.AppendVertex(new Vector3d(-1, -1, 0));
                int f = mesh.AppendVertex(new Vector3d(0, -1, 0));
                mesh.AppendTriangle(B, e, p2);
                mesh.AppendTriangle(B, f, p2); // flipped -> B->e and B->f both outgoing
                int drop = mesh.FindEdge(c, p1);
                var bl = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = eid => eid != drop };
                Assert.True(bl.Compute());
                Assert.True(bl.SawInconsistentOrientation);
                int[] expected = MeshIterators.BoundaryEdges(mesh).Where(eid => eid != drop).OrderBy(x => x).ToArray();
                int[] actual = bl.Loops.SelectMany(l => l.Edges).Concat(bl.Spans.SelectMany(s => s.Edges)).OrderBy(x => x).ToArray();
                Assert.Equal(expected, actual);
                Assert.Single(bl.Spans);
                Assert.Single(bl.Loops);
            } else if (scenario == "N18_fallback_span_behavior_throw_exception") {
                // Two incoming edges meeting at filter-cut bowtie cbCenter (filtered degree 2): fast path hits
                // orientation mismatch at cbCenter before seeing any degree-1 vertex, entering fallback which
                // must throw UnclosedLoop under SpanBehavior.ThrowException (kills N18).
                var mesh = new DMesh3();
                int a = mesh.AppendVertex(new Vector3d(1, 0, 0));
                int center = mesh.AppendVertex(Vector3d.Zero);
                int b = mesh.AppendVertex(new Vector3d(0, 1, 0));
                int c = mesh.AppendVertex(new Vector3d(-1, 0, 0));
                int d = mesh.AppendVertex(new Vector3d(0, -1, 0));
                mesh.AppendTriangle(a, center, b);
                mesh.AppendTriangle(c, center, d);
                int e1 = mesh.FindEdge(a, center), e2 = mesh.FindEdge(c, center);
                var bl = new MeshBoundaryLoops(mesh, false) {
                    EdgeFilterF = e => e == e1 || e == e2,
                    SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException
                };
                var ex = Assert.Throws<MeshBoundaryLoopsException>(() => bl.Compute());
                Assert.True(ex.UnclosedLoop);
            } else if (scenario == "N19_bowtie_closes_at_loop_verts_0") {
                // T1=(B,v1,v2), T2=(B,v3,v4), T3=(v4,v5,v6) with EdgeFilterF = e => true:
                // T1 starts at B and returns to B == loop_verts[0], closing immediately via eNext = -2
                // so Loops[0] is T1 with BowtieVertices == [B] (does not walk into T2/T3, kills N19).
                var mesh = new DMesh3();
                int B = mesh.AppendVertex(Vector3d.Zero);
                int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
                int v2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
                int v3 = mesh.AppendVertex(new Vector3d(-1, 0, 0));
                int v4 = mesh.AppendVertex(new Vector3d(0, -1, 0));
                int v5 = mesh.AppendVertex(new Vector3d(-1, -2, 0));
                int v6 = mesh.AppendVertex(new Vector3d(1, -2, 0));
                mesh.AppendTriangle(B, v1, v2);
                mesh.AppendTriangle(B, v3, v4);
                mesh.AppendTriangle(v4, v5, v6);
                var bl = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = e => true };
                Assert.True(bl.Compute());
                Assert.Equal(3, bl.Count);
                Assert.Equal(new[] { B, v1, v2 }, bl.Loops[0].Vertices);
                Assert.Equal(new[] { B }, bl.Loops[0].BowtieVertices);
                Assert.Equal(new[] { v4, v5, v6 }, bl.Loops[1].Vertices);
                Assert.Equal(new[] { v4, B }, bl.Loops[1].BowtieVertices);
                Assert.Equal(new[] { B, v3, v4 }, bl.Loops[2].Vertices);
                Assert.Equal(new[] { v4, B }, bl.Loops[2].BowtieVertices);
            } else {
                Assert.Fail("Unknown scenario: " + scenario);
            }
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
