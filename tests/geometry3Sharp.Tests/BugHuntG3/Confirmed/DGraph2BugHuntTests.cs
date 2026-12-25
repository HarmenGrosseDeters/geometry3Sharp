using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class DGraph2BugHuntTests
    {
        // S1: Copy constructor DGraph2(DGraph2 copy) drops HasVertexColors and all vertex colors.
        [Fact]
        public void CopyConstructor_WithVertexColors_PreservesVertexColors()
        {
            DGraph2 src = new DGraph2();
            src.EnableVertexColors(new Vector3f(0.1f, 0.2f, 0.3f));
            int v0 = src.AppendVertex(new Vector2d(0, 0), new Vector3f(1f, 0f, 0f));
            int v1 = src.AppendVertex(new Vector2d(1, 0), new Vector3f(0f, 1f, 0f));
            src.AppendEdge(v0, v1);

            DGraph2 copy = new DGraph2(src);

            Assert.True(copy.HasVertexColors, "Expected copy constructor to preserve HasVertexColors == true, but got false.");
            Assert.Equal(new Vector3f(1f, 0f, 0f), copy.GetVertexColor(0));
            Assert.Equal(new Vector3f(0f, 1f, 0f), copy.GetVertexColor(1));
        }

        // S2: AppendGraph drops source vertex colors even when both graphs have vertex colors enabled.
        [Fact]
        public void AppendGraph_BothWithVertexColors_PreservesSourceColors()
        {
            DGraph2 dst = new DGraph2();
            dst.EnableVertexColors(Vector3f.Zero);
            dst.AppendVertex(new Vector2d(0, 0), new Vector3f(0.2f, 0.3f, 0.4f));

            DGraph2 src = new DGraph2();
            src.EnableVertexColors(Vector3f.Zero);
            int sv0 = src.AppendVertex(new Vector2d(2, 0), new Vector3f(1f, 0f, 0f));
            int sv1 = src.AppendVertex(new Vector2d(3, 0), new Vector3f(0f, 0f, 1f));
            src.AppendEdge(sv0, sv1);

            dst.AppendGraph(src);

            Assert.Equal(3, dst.VertexCount);
            Assert.Equal(new Vector3f(1f, 0f, 0f), dst.GetVertexColor(1));
            Assert.Equal(new Vector3f(0f, 0f, 1f), dst.GetVertexColor(2));
        }

        // S3: Self-append g.AppendGraph(g) on a graph with freed vertex IDs creates spurious duplicate vertices.
        [Fact]
        public void AppendGraph_SelfAppendOnNonCompactVertices_DoublesVertexCount()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(0, 0));
            int v1 = g.AppendVertex(new Vector2d(1, 0));
            int v2 = g.AppendVertex(new Vector2d(2, 0));
            int v3 = g.AppendVertex(new Vector2d(3, 0));
            int e01 = g.AppendEdge(v0, v1);
            g.AppendEdge(v0, v2);
            g.AppendEdge(v2, v3);
            g.RemoveEdge(e01, true); // frees v1 (slot 1), leaving valid vertices [0, 2, 3]

            Assert.Equal(3, g.VertexCount);
            Assert.False(g.IsVertex(v1));

            int origVerts = g.VertexCount;
            int origEdges = g.EdgeCount;
            g.AppendGraph(g);

            Assert.True(
                g.VertexCount == 2 * origVerts,
                string.Format("Expected VertexCount == {0} after self-append, got {1}.", 2 * origVerts, g.VertexCount));
            Assert.True(
                g.EdgeCount == 2 * origEdges,
                string.Format("Expected EdgeCount == {0} after self-append, got {1}.", 2 * origEdges, g.EdgeCount));
        }

        // S4: Self-append g.AppendGraph(g) on a graph with freed edge IDs throws IndexOutOfRangeException.
        [Fact]
        public void AppendGraph_SelfAppendOnNonCompactEdges_DoesNotThrowAndDoublesCounts()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(0, 0));
            int v1 = g.AppendVertex(new Vector2d(1, 0));
            int v2 = g.AppendVertex(new Vector2d(2, 0));
            int v3 = g.AppendVertex(new Vector2d(3, 0));
            g.AppendEdge(v0, v1); // e0
            int e1 = g.AppendEdge(v1, v2); // e1
            g.AppendEdge(v2, v3); // e2
            g.RemoveEdge(e1, false); // frees edge slot 1; vertices remain compact [0,1,2,3], edges are [0,2]

            int origVerts = g.VertexCount;
            int origEdges = g.EdgeCount;

            g.AppendGraph(g);

            Assert.Equal(2 * origVerts, g.VertexCount);
            Assert.Equal(2 * origEdges, g.EdgeCount);
        }

        // S5: SortedVtxEdges XML doc promises "sorted by angle, in clockwise order",
        // but implementation sorts ascending by Atan2Positive (counter-clockwise in g3's 2D coordinates).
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

        // S6: EnableVertexColors changes HasVertexColors and vertex colors without incrementing Timestamp.
        [Fact]
        public void EnableVertexColors_IncrementsTimestamp()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(0, 0));
            Vector3f colorBefore = g.GetVertexColor(v0);
            int tsBefore = g.Timestamp;

            g.EnableVertexColors(new Vector3f(1f, 0f, 0f));

            Assert.NotEqual(colorBefore, g.GetVertexColor(v0));
            Assert.True(
                g.Timestamp > tsBefore,
                string.Format("Expected Timestamp to increment after EnableVertexColors changed vertex color; before={0}, after={1}.", tsBefore, g.Timestamp));
        }

        // S7: DiscardVertexColors changes HasVertexColors and reverts vertex colors without incrementing Timestamp.
        [Fact]
        public void DiscardVertexColors_IncrementsTimestamp()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(0, 0));
            g.EnableVertexColors(new Vector3f(1f, 0f, 0f));
            Vector3f colorBefore = g.GetVertexColor(v0);
            int tsBefore = g.Timestamp;

            g.DiscardVertexColors();

            Assert.NotEqual(colorBefore, g.GetVertexColor(v0));
            Assert.True(
                g.Timestamp > tsBefore,
                string.Format("Expected Timestamp to increment after DiscardVertexColors reverted vertex color; before={0}, after={1}.", tsBefore, g.Timestamp));
        }

        // S10: OpeningAngle on valid large coordinates (>1e154, valid per CheckValidity) returns 90 deg for a 180 deg straight line.
        [Fact]
        public void OpeningAngle_ValidLargeCoordinates_StraightLineIs180Degrees()
        {
            DGraph2 g = new DGraph2();
            int vA = g.AppendVertex(new Vector2d(-1e200, 0));
            int vM = g.AppendVertex(new Vector2d(0, 0));
            int vB = g.AppendVertex(new Vector2d(1e200, 0));
            g.AppendEdge(vA, vM);
            g.AppendEdge(vM, vB);

            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly), "Precondition: graph must pass CheckValidity.");

            double angle = g.OpeningAngle(vM);
            Assert.True(
                Math.Abs(angle - 180.0) < 1e-6,
                string.Format("Expected OpeningAngle == 180.0 for straight line at 1e200 scale, got {0}.", angle));
        }

        // S12: GetEdgeCenter overflows to Infinity on valid finite coordinates near Double.MaxValue.
        [Fact]
        public void GetEdgeCenter_ValidLargeCoordinates_ReturnsFiniteMidpoint()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(1e308, 0));
            int v1 = g.AppendVertex(new Vector2d(1e308, 2));
            int eid = g.AppendEdge(v0, v1);

            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly), "Precondition: graph must pass CheckValidity.");

            Vector2d center = g.GetEdgeCenter(eid);
            Assert.True(
                !double.IsNaN(center.x) && !double.IsInfinity(center.x) &&
                !double.IsNaN(center.y) && !double.IsInfinity(center.y),
                string.Format("Expected finite edge center (1e308, 1), got ({0}, {1}).", center.x, center.y));
            Assert.Equal(1e308, center.x);
            Assert.Equal(1.0, center.y);
        }

        // S13: SplitEdge (via DGraph2.append_new_split_vertex) inserts an Infinity vertex on valid coordinates near Double.MaxValue.
        [Fact]
        public void SplitEdge_ValidLargeCoordinates_InsertsFiniteVertexAndKeepsGraphValid()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(1e308, 0));
            int v1 = g.AppendVertex(new Vector2d(1e308, 2));
            int eid = g.AppendEdge(v0, v1);

            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly), "Precondition: graph must pass CheckValidity.");

            DGraph.EdgeSplitInfo split;
            MeshResult res = g.SplitEdge(eid, out split);
            Assert.Equal(MeshResult.Ok, res);

            Vector2d vNew = g.GetVertex(split.vNew);
            Assert.True(
                !double.IsNaN(vNew.x) && !double.IsInfinity(vNew.x) &&
                !double.IsNaN(vNew.y) && !double.IsInfinity(vNew.y),
                string.Format("Expected finite split vertex (1e308, 1), got ({0}, {1}).", vNew.x, vNew.y));
            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly), "Expected graph to remain valid after SplitEdge.");
        }

        // S14: SetSplitVertex writes NaN vertex color on a valid large-coordinate edge (1e200).
        [Fact]
        public void SetSplitVertex_ValidLargeCoordinateEdge_InterpolatesFiniteColor()
        {
            DGraph2 g = new DGraph2();
            g.EnableVertexColors(Vector3f.One);
            int v0 = g.AppendVertex(new Vector2d(0, 0), new Vector3f(1f, 0f, 0f));
            int v1 = g.AppendVertex(new Vector2d(1e200, 0), new Vector3f(0f, 0f, 1f));
            int eid = g.AppendEdge(v0, v1);
            Index2i ends = g.GetEdgeV(eid);

            DGraph.EdgeSplitInfo split;
            Assert.Equal(MeshResult.Ok, g.SplitEdge(eid, out split));

            g.SetSplitVertex(split.vNew, new Vector2d(2.5e199, 0), ends);

            Vector3f c = g.GetVertexColor(split.vNew);
            Assert.True(
                !float.IsNaN(c.x) && !float.IsNaN(c.y) && !float.IsNaN(c.z),
                string.Format("Expected finite interpolated color (0.75, 0, 0.25), got ({0}, {1}, {2}).", c.x, c.y, c.z));
            Assert.True(Math.Abs(c.x - 0.75f) < 1e-5f, string.Format("Expected r=0.75, got {0}.", c.x));
            Assert.True(Math.Abs(c.z - 0.25f) < 1e-5f, string.Format("Expected b=0.25, got {0}.", c.z));
        }

        // S15: SetSplitVertex falls back to t=0.5 on a valid tiny-coordinate edge (1e-200) due to LengthSquared underflow.
        [Fact]
        public void SetSplitVertex_ValidTinyCoordinateEdge_InterpolatesColorByFraction()
        {
            DGraph2 g = new DGraph2();
            g.EnableVertexColors(Vector3f.One);
            int v0 = g.AppendVertex(new Vector2d(0, 0), new Vector3f(1f, 0f, 0f));
            int v1 = g.AppendVertex(new Vector2d(1e-200, 0), new Vector3f(0f, 0f, 1f));
            int eid = g.AppendEdge(v0, v1);
            Index2i ends = g.GetEdgeV(eid);

            DGraph.EdgeSplitInfo split;
            Assert.Equal(MeshResult.Ok, g.SplitEdge(eid, out split));

            g.SetSplitVertex(split.vNew, new Vector2d(2.5e-201, 0), ends);

            Vector3f c = g.GetVertexColor(split.vNew);
            Assert.True(
                Math.Abs(c.x - 0.75f) < 1e-5f && Math.Abs(c.z - 0.25f) < 1e-5f,
                string.Format("Expected color (0.75, 0, 0.25) at t=0.25, got ({0}, {1}, {2}).", c.x, c.y, c.z));
        }

        // S17: GetEdgeSegment on a valid large-coordinate edge (1e200) produces NaN endpoints (via Segment2d/Normalize overflow).
        [Fact]
        public void GetEdgeSegment_ValidLargeCoordinateEdge_HasFiniteEndpoints()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(0, 0));
            int v1 = g.AppendVertex(new Vector2d(1e200, 0));
            int eid = g.AppendEdge(v0, v1);

            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly), "Precondition: graph must pass CheckValidity.");

            Segment2d seg = g.GetEdgeSegment(eid);
            Vector2d p0 = seg.P0;
            Vector2d p1 = seg.P1;
            Assert.True(
                !double.IsNaN(p0.x) && !double.IsNaN(p0.y) && !double.IsNaN(p1.x) && !double.IsNaN(p1.y),
                string.Format("Expected finite endpoints (0,0) and (1e200,0), got P0=({0},{1}), P1=({2},{3}), Length={4}.",
                    p0.x, p0.y, p1.x, p1.y, seg.Length));
        }
    }
}
