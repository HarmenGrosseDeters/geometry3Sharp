using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class DGraph2BugHuntTests
    {
        [Fact]
        public void CopyConstructorAndAppendGraph_WithVertexColors_PreserveColors()
        {
            // One root cause: AppendGraph calls AppendVertex(pos) without passing color,
            // and DGraph2(DGraph2 copy) delegates to AppendGraph without enabling/copying colors.
            DGraph2 src = new DGraph2();
            src.EnableVertexColors(new Vector3f(0.1f, 0.2f, 0.3f));
            int v0 = src.AppendVertex(new Vector2d(0, 0), new Vector3f(1f, 0f, 0f));
            int v1 = src.AppendVertex(new Vector2d(1, 0), new Vector3f(0f, 1f, 0f));
            src.AppendEdge(v0, v1);

            DGraph2 copy = new DGraph2(src);

            DGraph2 dst = new DGraph2();
            dst.EnableVertexColors(Vector3f.Zero);
            dst.AppendVertex(new Vector2d(-1, 0), new Vector3f(0.2f, 0.3f, 0.4f));
            dst.AppendGraph(src);

            Assert.True(
                copy.HasVertexColors && copy.GetVertexColor(0) == new Vector3f(1f, 0f, 0f) && dst.GetVertexColor(1) == new Vector3f(1f, 0f, 0f),
                $"Expected copy constructor and AppendGraph to preserve vertex colors, but got copy.HasVertexColors={copy.HasVertexColors}, copy[0]={copy.GetVertexColor(0)}, dst[1]={dst.GetVertexColor(1)}.");
        }

        [Fact]
        public void AppendGraph_SelfOnNonCompactGraph_DoublesCountsWithoutCorruptionOrThrow()
        {
            // One root cause: AppendGraph(this) mutates the graph while iterating live VertexIndices()/EdgeIndices().
            // Case 1: freed vertex slot -> spurious 7th vertex instead of 6.
            DGraph2 gV = new DGraph2();
            int a0 = gV.AppendVertex(new Vector2d(0, 0));
            int a1 = gV.AppendVertex(new Vector2d(1, 0));
            int a2 = gV.AppendVertex(new Vector2d(2, 0));
            int a3 = gV.AppendVertex(new Vector2d(3, 0));
            int ea01 = gV.AppendEdge(a0, a1);
            gV.AppendEdge(a0, a2);
            gV.AppendEdge(a2, a3);
            gV.RemoveEdge(ea01, true); // 3 valid vertices, 2 edges, freed slot 1
            gV.AppendGraph(gV);

            // Case 2: freed edge slot -> throws IndexOutOfRangeException mid-mutation.
            DGraph2 gE = new DGraph2();
            int b0 = gE.AppendVertex(new Vector2d(0, 0));
            int b1 = gE.AppendVertex(new Vector2d(1, 0));
            int b2 = gE.AppendVertex(new Vector2d(2, 0));
            int b3 = gE.AppendVertex(new Vector2d(3, 0));
            gE.AppendEdge(b0, b1);
            int eb1 = gE.AppendEdge(b1, b2);
            gE.AppendEdge(b2, b3);
            gE.RemoveEdge(eb1, false); // 4 compact vertices, 2 edges, freed edge slot 1
            Exception edgeEx = Record.Exception(() => gE.AppendGraph(gE));

            Assert.True(
                gV.VertexCount == 6 && gV.EdgeCount == 4 && edgeEx == null && gE.VertexCount == 8 && gE.EdgeCount == 4,
                $"Expected self-append to double counts cleanly, but got nonCompactV VertexCount={gV.VertexCount} (expected 6), nonCompactE ex={edgeEx?.GetType().Name}.");
        }

        [Fact]
        public void SortedVtxEdges_JunctionVertex_ReturnsClockwiseOrderAsDocumented()
        {
            DGraph2 g = new DGraph2();
            int vc = g.AppendVertex(new Vector2d(0, 0));
            int vE = g.AppendVertex(new Vector2d(1, 0));
            int vN = g.AppendVertex(new Vector2d(0, 1));
            int vW = g.AppendVertex(new Vector2d(-1, 0));
            int vS = g.AppendVertex(new Vector2d(0, -1));
            g.AppendEdge(vc, vE);
            g.AppendEdge(vc, vN);
            g.AppendEdge(vc, vW);
            g.AppendEdge(vc, vS);

            int[] sortedEdges = g.SortedVtxEdges(vc);
            Assert.NotNull(sortedEdges);
            Assert.Equal(4, sortedEdges.Length);

            List<Vector2d> orderedNeighbors = new List<Vector2d>();
            for (int i = 0; i < sortedEdges.Length; ++i) {
                Index2i ev = g.GetEdgeV(sortedEdges[i]);
                int nbr = (ev.a == vc) ? ev.b : ev.a;
                orderedNeighbors.Add(g.GetVertex(nbr));
            }

            Polygon2d cycle = new Polygon2d(orderedNeighbors);
            Assert.True(
                cycle.IsClockwise,
                string.Format(
                    "SortedVtxEdges documents clockwise order, but returned neighbor cycle has SignedArea={0} (IsClockwise={1}): ({2}) -> ({3}) -> ({4}) -> ({5}).",
                    cycle.SignedArea, cycle.IsClockwise,
                    orderedNeighbors[0], orderedNeighbors[1], orderedNeighbors[2], orderedNeighbors[3]));
        }

        [Fact]
        public void EnableAndDiscardVertexColors_IncrementTimestamp()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(0, 0));
            int tsBeforeEnable = g.Timestamp;
            g.EnableVertexColors(new Vector3f(1f, 0f, 0f));
            int tsAfterEnable = g.Timestamp;

            g.DiscardVertexColors();
            int tsAfterDiscard = g.Timestamp;

            Assert.True(
                tsAfterEnable > tsBeforeEnable && tsAfterDiscard > tsAfterEnable,
                $"Expected Timestamp to increment on EnableVertexColors and DiscardVertexColors, but got before={tsBeforeEnable}, afterEnable={tsAfterEnable}, afterDiscard={tsAfterDiscard}.");
        }
    }
}
