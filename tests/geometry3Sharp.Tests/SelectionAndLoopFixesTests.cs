using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Bug hunt wave R4b (#3930): neighbours listed twice, bowties of closed fans, a fill that stops at the old selection, and
    // two faults of filtered boundary loops
    public class SelectionAndLoopFixesTests
    {
        static DMesh3 Grid(int n, Func<int, bool> keep = null)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(i, j, 0));
            for (int k = 0; k < 2 * n * n; ++k) {
                if (keep != null && keep(k) == false)
                    continue;
                int a = (k / 2 / n) * (n + 1) + (k / 2) % n;
                if (k % 2 == 0)
                    m.AppendTriangle(a, a + 1, a + n + 2);
                else
                    m.AppendTriangle(a, a + n + 2, a + n + 1);
            }
            return m;
        }

        // ---- MeshFaceSelection.FindNeighbourTris

        [Fact]
        public void FindNeighbourTris_ListsEachTriangleOnce()
        {
            DMesh3 mesh = Grid(12);
            var random = new Random(39307);
            for (int k = 0; k < 50; ++k) {
                var selection = new MeshFaceSelection(mesh);
                selection.Select(t => random.Next(3) == 0);
                List<int> found = selection.FindNeighbourTris();
                var expected = mesh.TriangleIndices().Where(t => selection.IsSelected(t) == false &&
                    Enumerable.Range(0, 3).Any(j => { int n = mesh.GetTriNeighbourTris(t)[j]; return n != DMesh3.InvalidID && selection.IsSelected(n); }));
                Assert.Equal(expected, found.OrderBy(t => t));
            }
        }

        // ---- MeshFaceSelection.RemoveBowties

        // vertex 0 with one closed fan of each number of triangles in "closed", and an open one of each number in "open"
        static DMesh3 Fans(int[] closed, int[] open)
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero);
            foreach (int n in closed) {
                int v0 = m.MaxVertexID;
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(i, v0, 1));
                for (int i = 0; i < n; ++i)
                    Assert.True(m.AppendTriangle(0, v0 + i, v0 + (i + 1) % n) >= 0);
            }
            foreach (int n in open) {
                int v0 = m.MaxVertexID;
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(i, v0, 1));
                for (int i = 0; i < n; ++i)
                    Assert.True(m.AppendTriangle(0, v0 + i, v0 + i + 1) >= 0);
            }
            return m;
        }

        [Theory]
        [InlineData(new[] { 3 }, new int[0], false)]
        [InlineData(new[] { 6 }, new int[0], false)]
        [InlineData(new int[0], new[] { 5 }, false)]
        [InlineData(new int[0], new[] { 1 }, false)]
        [InlineData(new[] { 3, 3 }, new int[0], true)]
        [InlineData(new[] { 5, 3, 4 }, new int[0], true)]
        [InlineData(new[] { 4 }, new[] { 1 }, true)]
        [InlineData(new[] { 3 }, new[] { 4 }, true)]
        [InlineData(new int[0], new[] { 2, 1 }, true)]
        public void RemoveBowties_CountsClosedFans(int[] closed, int[] open, bool bowtie)
        {
            DMesh3 mesh = Fans(closed, open);
            var selection = new MeshFaceSelection(mesh);
            selection.Select(mesh.TriangleIndices());
            Assert.Equal(bowtie, selection.RemoveBowties());
            Assert.Equal(bowtie ? 0 : mesh.TriangleCount, selection.Count);
            Assert.False(selection.RemoveBowties());
        }

        // only the selected fans count
        [Fact]
        public void RemoveBowties_IgnoresFansThatAreNotSelected()
        {
            DMesh3 mesh = Fans(new[] { 4, 3 }, new int[0]);
            var selection = new MeshFaceSelection(mesh);
            selection.Select(Enumerable.Range(0, 4));
            Assert.False(selection.RemoveBowties());
            Assert.Equal(4, selection.Count);
            selection.Select(5);
            Assert.True(selection.RemoveBowties());
            Assert.Equal(0, selection.Count);
        }

        // a closed fan, and the fan of a ring that is selected in part: its other triangles do not count for the selection
        [Fact]
        public void RemoveBowties_ClosedFanBesideAPartOfAFan()
        {
            foreach (int[] fans in new[] { new[] { 6, 3 }, new[] { 3, 6 } }) {
                DMesh3 mesh = Fans(fans, new int[0]);
                var selection = new MeshFaceSelection(mesh);
                int first = (fans[0] == 6) ? 0 : 3;
                selection.Select(mesh.TriangleIndices().Where(t => t < first || t >= first + 6 || t == first + 1 || t == first + 2));
                Assert.Equal(5, selection.Count);
                Assert.True(selection.RemoveBowties());
                Assert.Equal(0, selection.Count);
            }
        }

        // every selected vertex has one group of selected triangles afterwards
        [Fact]
        public void RemoveBowties_OfRandomSelections()
        {
            DMesh3 mesh = Grid(10);
            var random = new Random(39308);
            for (int k = 0; k < 100; ++k) {
                var selection = new MeshFaceSelection(mesh);
                selection.Select(t => random.Next(4) != 0);
                selection.RemoveBowties();
                foreach (int v in mesh.VertexIndices()) {
                    List<int> around = mesh.VtxTrianglesItr(v).Where(selection.IsSelected).ToList();
                    if (around.Count == 0)
                        continue;
                    var group = new HashSet<int>() { around[0] };
                    for (bool grown = true; grown; ) {
                        grown = false;
                        foreach (int t in around)
                            if (group.Contains(t) == false && Enumerable.Range(0, 3).Any(j => group.Contains(mesh.GetTriNeighbourTris(t)[j])
                                    && mesh.edge_has_v(mesh.GetTriEdge(t, j), v)))
                                grown = group.Add(t);
                    }
                    Assert.Equal(around.Count, group.Count);
                }
            }
        }

        // ---- MeshVertexSelection.FloodFill

        [Fact]
        public void VertexFloodFill_PassesTheOldSelection()
        {
            DMesh3 mesh = Grid(6);
            var selection = new MeshVertexSelection(mesh);
            selection.FloodFill(0, v => v % 7 <= 2);
            Assert.Equal(mesh.VertexIndices().Where(v => v % 7 <= 2), selection.OrderBy(v => v));
            selection.FloodFill(0);
            Assert.Equal(mesh.VertexCount, selection.Count);

            // the filter still stops it, at selected vertices too; and seeds that are no vertex or appear twice do no harm
            selection = new MeshVertexSelection(mesh);
            selection.Select(new[] { 3, 5 });
            selection.FloodFill(new[] { 0, 0, 1000, -1 }, v => v % 7 != 3);
            Assert.Equal(mesh.VertexIndices().Where(v => v % 7 < 3 || v == 3 || v == 5), selection.OrderBy(v => v));
        }

        // ---- MeshBoundaryLoops with a filter

        static string Text(IEnumerable<EdgeLoop> loops) { return string.Join(" ", loops.Select(l => "[" + string.Join(",", l.Vertices) + "]")); }

        static void AssertSimple(DMesh3 mesh, MeshBoundaryLoops loops, Func<int, bool> filter, string what)
        {
            var used = new List<int>();
            foreach (EdgeLoop loop in loops) {
                int n = loop.Vertices.Length;
                Assert.True(loop.Vertices.Distinct().Count() == n, what + ": a vertex twice in " + Text(loops));
                Assert.Equal(n, loop.Edges.Length);
                for (int i = 0; i < n; ++i)
                    Assert.Equal(mesh.FindEdge(loop.Vertices[i], loop.Vertices[(i + 1) % n]), loop.Edges[i]);
                used.AddRange(loop.Edges);
            }
            foreach (EdgeSpan span in loops.Spans)
                used.AddRange(span.Edges);
            Assert.Equal(mesh.BoundaryEdgeIndices().Where(filter), used.OrderBy(e => e));
        }

        // three corners meet at vertex 0, and a fan of six triangles hangs on vertex 3: four boundaries. One loop passed vertex 0 twice
        [Fact]
        public void FilteredLoops_ThreeCornersAtOneVertex()
        {
            double[] xy = { 0, 0, -2, 1, -2, -1, 3, -1, 3, 1, -1, 3, -2.5, 2.5, 4, -4, 5, -4, 6, -3.5, 7, -3, 7, -2, 6, -1.2, 5, -1 };
            var mesh = new DMesh3();
            for (int i = 0; i < xy.Length; i += 2)
                mesh.AppendVertex(new Vector3d(xy[i], xy[i + 1], 0));
            // the order of the triangles and of their corners decides where the walk starts, so which part of it is simple
            var corners = new[] { new Index3i(1, 2, 0), new Index3i(0, 3, 4), new Index3i(0, 5, 6) };
            for (int k = 0; k < 18; ++k) {
                var m = new DMesh3(mesh);
                if (k % 2 == 1)
                    AppendFan(m);
                for (int i = 0; i < 3; ++i) {
                    Index3i t = corners[(i + k / 2) % 3];
                    int turn = k / 6;
                    m.AppendTriangle(t[turn], t[(turn + 1) % 3], t[(turn + 2) % 3]);
                }
                if (k % 2 == 0)
                    AppendFan(m);
                var loops = new MeshBoundaryLoops(m, false) { EdgeFilterF = e => true };
                loops.Compute();
                AssertSimple(m, loops, e => true, "corners, order " + k);
                Assert.Equal(new[] { 3, 3, 3, 8 }, loops.Select(l => l.Vertices.Length).OrderBy(n => n));
                Assert.True(loops.FallbackWorkCount == 0, "order " + k);       // found by the walk itself
            }
        }

        static void AppendFan(DMesh3 mesh)
        {
            for (int i = 7; i < 13; ++i)
                mesh.AppendTriangle(3, i, i + 1);
        }

        [Fact]
        public void FilteredLoops_OfRandomMeshes_AreSimple()
        {
            var random = new Random(39309);
            for (int k = 0; k < 1500; ++k) {
                int n = 3 + k % 4, remove = 2 + k % 3;
                DMesh3 mesh = Grid(n, t => random.Next(remove) != 0);
                var loops = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = e => true };
                loops.Compute();
                AssertSimple(mesh, loops, e => true, "all edges, case " + k);
                Assert.Empty(loops.Spans);

                var kept = new HashSet<int>(mesh.BoundaryEdgeIndices().Where(e => random.Next(8) != 0));
                loops.EdgeFilterF = kept.Contains;
                loops.Compute();
                AssertSimple(mesh, loops, kept.Contains, "some edges, case " + k);
            }
        }

        // a quad of two triangles, one flipped, with a third triangle at its corner 0. The filter keeps the four sides of the quad
        [Fact]
        public void ThrowException_NotForAClosedLoopAtABowtie()
        {
            var mesh = new DMesh3();
            foreach (Vector2d p in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1), new Vector2d(-1, 0), new Vector2d(0, -1) })
                mesh.AppendVertex(new Vector3d(p.x, p.y, 0));
            mesh.AppendTriangle(0, 1, 2);
            mesh.AppendTriangle(0, 3, 2);
            mesh.AppendTriangle(0, 4, 5);
            var loops = new MeshBoundaryLoops(mesh, false) {
                EdgeFilterF = e => { Index2i ev = mesh.GetEdgeV(e); return Math.Max(ev.a, ev.b) <= 3; },
                SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException
            };
            loops.Compute();
            Assert.Equal(1, loops.Count);
            Assert.Equal(4, loops[0].Vertices.Length);
            Assert.False(loops.SawOpenSpans);
        }

        // ThrowException throws exactly where the default finds an open span, also with flipped triangles and cut bowties
        [Fact]
        public void ThrowException_ThrowsExactlyForOpenSpans()
        {
            var random = new Random(39310);
            int open = 0, closed = 0;
            for (int k = 0; k < 3000; ++k) {
                DMesh3 grid = Grid(2 + k % 2, t => random.Next(3) != 0), mesh = new DMesh3();
                foreach (int v in grid.VertexIndices())
                    mesh.AppendVertex(grid.GetVertex(v));
                foreach (Index3i t in grid.Triangles()) {
                    if (random.Next(3) == 0)
                        mesh.AppendTriangle(t.b, t.a, t.c);
                    else
                        mesh.AppendTriangle(t);
                }
                // whole triangles: their boundary edges are in or out together, so many cases have no open span
                var chosen = new HashSet<int>(mesh.TriangleIndices().Where(t => random.Next(2) == 0));
                Func<int, bool> filter = e => chosen.Contains(mesh.GetEdgeT(e).a);
                var normal = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = filter };
                normal.Compute();
                var strict = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = filter, SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException };
                Exception thrown = Record.Exception(() => strict.Compute());
                Assert.True(normal.SawOpenSpans == (thrown != null), "case " + k + ": spans " + normal.SawOpenSpans + ", " + thrown?.Message);
                if (thrown == null) {
                    ++closed;
                    Assert.Equal(Text(normal), Text(strict));
                } else {
                    ++open;
                    Assert.True(Assert.IsType<MeshBoundaryLoopsException>(thrown).UnclosedLoop);
                    Assert.Contains("found open span at vertex", thrown.Message);
                    int end = int.Parse(thrown.Message.Substring(thrown.Message.LastIndexOf(' ') + 1));
                    Assert.True(mesh.IsVertex(end) && mesh.VtxEdgesItr(end).Any(e => mesh.IsBoundaryEdge(e) && filter(e)), "case " + k + ": " + thrown.Message);
                }
            }
            Assert.True(open > 300 && closed > 300, open + " open, " + closed + " closed");
        }
    }
}
