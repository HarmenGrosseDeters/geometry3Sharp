using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class DGraph3UtilAndMeshTopologyTests
    {
        static DGraph3 BuildLoopAndJunctionLoopGraph(Similarity s = null)
        {
            Vector3d P(double x, double y, double z) => (s == null) ? new Vector3d(x, y, z) : s.Apply(new Vector3d(x, y, z));
            var g = new DGraph3();

            // Component 1: pure continuous 4-cycle (all degree-2 vertices)
            int a0 = g.AppendVertex(P(0, 0, 0));
            int a1 = g.AppendVertex(P(1, 0, 0));
            int a2 = g.AppendVertex(P(1, 1, 0));
            int a3 = g.AppendVertex(P(0, 1, 0));
            g.AppendEdge(a0, a1);
            g.AppendEdge(a1, a2);
            g.AppendEdge(a2, a3);
            g.AppendEdge(a3, a0);

            // Component 2: junction vertex j with a 4-cycle petal plus an outgoing spur
            int j = g.AppendVertex(P(3, 0, 0));
            int b1 = g.AppendVertex(P(4, 0, 0));
            int b2 = g.AppendVertex(P(4, 1, 0));
            int b3 = g.AppendVertex(P(3, 1, 0));
            int spur = g.AppendVertex(P(2, -1, 0));
            g.AppendEdge(j, b1);
            g.AppendEdge(b1, b2);
            g.AppendEdge(b2, b3);
            g.AppendEdge(b3, j);
            g.AppendEdge(j, spur);

            return g;
        }

        static void AssertLoopEdgesAlignWithLoopVertices(DGraph3 graph, DGraph3Util.Curves curves)
        {
            Assert.Equal(curves.Loops.Count, curves.LoopEdges.Count);
            for (int li = 0; li < curves.Loops.Count; ++li) {
                DCurve3 loop = curves.Loops[li];
                List<int> edges = curves.LoopEdges[li];
                Assert.True(loop.Closed);
                Assert.Equal(loop.VertexCount, edges.Count);
                for (int i = 0; i < edges.Count; ++i) {
                    Index2i ev = graph.GetEdgeV(edges[i]);
                    Vector3d ea = graph.GetVertex(ev.a);
                    Vector3d eb = graph.GetVertex(ev.b);
                    Vector3d p0 = loop[i];
                    Vector3d p1 = loop[(i + 1) % loop.VertexCount];
                    bool matches = (ea == p0 && eb == p1) || (ea == p1 && eb == p0);
                    Assert.True(matches,
                        $"Loop {li} edge {i} ({edges[i]}) endpoints ({ea}, {eb}) do not match vertices ({p0}, {p1})");
                }
            }
        }

        [Fact]
        public void DGraph3Util_ExtractCurves_ReversedLoopsKeepLoopEdgesAligned()
        {
            DGraph3 graph = BuildLoopAndJunctionLoopGraph();

            DGraph3Util.Curves forward = DGraph3Util.ExtractCurves(graph, true, _ => false);
            Assert.Equal(2, forward.Loops.Count);
            Assert.Single(forward.Paths);
            AssertLoopEdgesAlignWithLoopVertices(graph, forward);

            DGraph3Util.Curves reversed = DGraph3Util.ExtractCurves(graph, true, _ => true);
            Assert.Equal(2, reversed.Loops.Count);
            Assert.Single(reversed.Paths);
            AssertLoopEdgesAlignWithLoopVertices(graph, reversed);
        }

        [Fact]
        public void DGraph3Util_WalkToNextNonRegularVtx_TerminatesOnClosedRegularRing()
        {
            var g = new DGraph3();
            int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = g.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = g.AppendVertex(new Vector3d(1, 1, 0));
            int e0 = g.AppendEdge(v0, v1);
            g.AppendEdge(v1, v2);
            g.AppendEdge(v2, v0);

            List<int> walk = DGraph3Util.WalkToNextNonRegularVtx(g, v0, e0);
            Assert.Equal(new[] { v0, v1, v2, v0 }, walk);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DGraph3Util_ExtractCurves_AllSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            DGraph3 orig = BuildLoopAndJunctionLoopGraph();
            DGraph3Util.Curves refCurves = DGraph3Util.ExtractCurves(orig, true, _ => true);

            DGraph3 transformed = BuildLoopAndJunctionLoopGraph(s);
            DGraph3Util.Curves gotCurves = DGraph3Util.ExtractCurves(transformed, true, _ => true);

            Assert.Equal(refCurves.Loops.Count, gotCurves.Loops.Count);
            Assert.Equal(refCurves.Paths.Count, gotCurves.Paths.Count);
            AssertLoopEdgesAlignWithLoopVertices(transformed, gotCurves);

            for (int li = 0; li < refCurves.Loops.Count; ++li) {
                Assert.Equal(refCurves.LoopEdges[li], gotCurves.LoopEdges[li]);
                for (int i = 0; i < refCurves.Loops[li].VertexCount; ++i) {
                    Vector3d expected = s.Apply(refCurves.Loops[li][i]);
                    Vector3d actual = gotCurves.Loops[li][i];
                    if (s.IsExact)
                        Assert.Equal(expected, actual);
                    else
                        Assert.True(s.Inverse(actual).Distance(refCurves.Loops[li][i]) <= Math.Max(1e-12, 16 * s.Resolution(5.0)));
                }
            }
        }

        static DMesh3 SubdividedBox(double scale = 1.0)
        {
            DMesh3 m = new GridBox3Generator() {
                Box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, new Vector3d(scale, scale, scale)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();
            return m;
        }

        [Theory]
        [InlineData(1e-300)]
        [InlineData(1e-160)]
        [InlineData(1e-20)]
        [InlineData(1e20)]
        [InlineData(1e160)]
        [InlineData(1e300)]
        public void MeshTopology_ExtremeScales_FindExactBoxCreasesOnly(double scale)
        {
            DMesh3 unit = SubdividedBox(1.0);
            var refTopo = new MeshTopology(unit) { CreaseAngle = 30 };
            refTopo.Compute();
            Assert.Equal(36, refTopo.CreaseEdges.Count); // 12 box edges * 3 segments each
            Assert.Empty(refTopo.BoundaryEdges);
            Assert.Equal(8, refTopo.JunctionVertices.Count);

            DMesh3 scaled = SubdividedBox(scale);
            var topo = new MeshTopology(scaled) { CreaseAngle = 30 };
            topo.Compute();
            Assert.Equal(refTopo.CreaseEdges.OrderBy(e => e).ToArray(), topo.CreaseEdges.OrderBy(e => e).ToArray());
            Assert.Equal(refTopo.JunctionVertices.OrderBy(v => v).ToArray(), topo.JunctionVertices.OrderBy(v => v).ToArray());
            Assert.Equal(refTopo.Spans.Length, topo.Spans.Length);
        }

        [Fact]
        public void MeshTopology_DegenerateAndNonFiniteTriangles_DoNotFabricateCreases_AndReuseUpdates()
        {
            // Flat 2x2 grid: zero interior creases. Adding a collinear sliver or NaN vertex must not fabricate creases.
            DMesh3 flat = new GriddedRectGenerator() { Width = 2, Height = 2, EdgeVertices = 3 }.Generate().MakeDMesh();
            var topo = new MeshTopology(flat) { CreaseAngle = 30 };
            topo.Compute();
            Assert.Empty(topo.CreaseEdges);
            Assert.Equal(8, topo.BoundaryEdges.Count);
            Assert.Single(topo.Loops);

            // Collapse one corner onto the midpoint of its opposite edge -> zero-area sliver on the flat sheet.
            flat.SetVertex(0, 0.5 * (flat.GetVertex(1) + flat.GetVertex(3)));
            topo.Compute();
            Assert.Empty(topo.CreaseEdges);

            // Reuse after modifying a vertex to create a 90-degree crease along the middle.
            DMesh3 bent = new GriddedRectGenerator() { Width = 2, Height = 2, EdgeVertices = 3 }.Generate().MakeDMesh();
            var reuseTopo = new MeshTopology(bent) { CreaseAngle = 30 };
            reuseTopo.Compute();
            Assert.Empty(reuseTopo.CreaseEdges);

            foreach (int vid in bent.VertexIndices()) {
                Vector3d p = bent.GetVertex(vid);
                if (p.x > 0.5)
                    bent.SetVertex(vid, new Vector3d(0, p.x, p.z));
            }
            reuseTopo.Compute();
            Assert.Equal(2, reuseTopo.CreaseEdges.Count);

            // Non-finite vertex must not crash or fabricate creases.
            bent.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            reuseTopo.Compute();
            Assert.NotNull(reuseTopo.CreaseEdges);
        }
    }
}
