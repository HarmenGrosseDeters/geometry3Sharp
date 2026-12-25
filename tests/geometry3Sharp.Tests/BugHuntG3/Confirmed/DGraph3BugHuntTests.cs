using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class DGraph3BugHuntTests
    {
        [Fact]
        public void CopyConstructorAndAppendGraph_PreserveVertexColors()
        {
            var src = new DGraph3();
            src.EnableVertexColors(new Vector3f(0.0f, 0.0f, 0.0f));
            var c0 = new Vector3f(0.2f, 0.4f, 0.6f);
            var c1 = new Vector3f(0.8f, 0.1f, 0.3f);
            int sv0 = src.AppendVertex(new Vector3d(0, 0, 0), c0);
            int sv1 = src.AppendVertex(new Vector3d(1, 0, 0), c1);
            src.AppendEdge(sv0, sv1, 7);

            var failures = new List<string>();

            // 1) Copy constructor DGraph3(DGraph3) should preserve HasVertexColors and vertex colors
            var copy = new DGraph3(src);
            if (!copy.HasVertexColors)
                failures.Add("copy.HasVertexColors was false");
            if (copy.GetVertexColor(0) != c0)
                failures.Add("copy.GetVertexColor(0)=" + copy.GetVertexColor(0) + " (expected " + c0 + ")");
            if (copy.GetVertexColor(1) != c1)
                failures.Add("copy.GetVertexColor(1)=" + copy.GetVertexColor(1) + " (expected " + c1 + ")");

            // 2) AppendGraph(DGraph3) when both target and source have vertex colors should preserve source colors
            var target = new DGraph3();
            target.EnableVertexColors(new Vector3f(0.0f, 0.0f, 0.0f));
            var existingColor = new Vector3f(0.5f, 0.5f, 0.5f);
            int tv0 = target.AppendVertex(new Vector3d(10, 0, 0), existingColor);
            target.AppendGraph(src);

            Assert.Equal(existingColor, target.GetVertexColor(tv0));
            if (target.GetVertexColor(1) != c0)
                failures.Add("target.GetVertexColor(1)=" + target.GetVertexColor(1) + " (expected " + c0 + ")");
            if (target.GetVertexColor(2) != c1)
                failures.Add("target.GetVertexColor(2)=" + target.GetVertexColor(2) + " (expected " + c1 + ")");

            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        [Fact]
        public void AppendGraph_SelfAppendOnNonCompactGraph_DuplicatesWithoutCorruption()
        {
            // Build a valid non-compact DGraph3 by removing a middle edge and its isolated vertices.
            var g = new DGraph3();
            int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = g.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = g.AppendVertex(new Vector3d(2, 0, 0));
            int v3 = g.AppendVertex(new Vector3d(3, 0, 0));
            int v4 = g.AppendVertex(new Vector3d(4, 0, 0));
            g.AppendEdge(v0, v2);
            int eRemoved = g.AppendEdge(v1, v3);
            g.AppendEdge(v0, v4);
            Assert.Equal(MeshResult.Ok, g.RemoveEdge(eRemoved, true));
            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly));
            Assert.Equal(3, g.VertexCount);
            Assert.Equal(2, g.EdgeCount);
            Assert.False(g.IsCompact);

            // Self-append should duplicate the 3 vertices and 2 edges (just as it does when compact),
            // leaving v0 with degree 2 and no edge connecting original vertices to copied vertices.
            g.AppendGraph(g);

            bool ok = g.VertexCount == 6 && g.EdgeCount == 4 && g.GetVtxEdgeCount(v0) == 2;
            Assert.True(ok,
                "Expected VertexCount=6, EdgeCount=4, v0Degree=2; actual VertexCount=" + g.VertexCount +
                ", EdgeCount=" + g.EdgeCount + ", v0Degree=" + g.GetVtxEdgeCount(v0));
        }

        [Fact]
        public void EnableAndDiscardVertexColors_UpdateTimestamp()
        {
            var g = new DGraph3();
            int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
            int tsBeforeEnable = g.Timestamp;
            int shapeTsBeforeEnable = g.ShapeTimestamp;
            var failures = new List<string>();

            // Enabling vertex colors with a non-white color changes HasVertexColors and GetVertexColor(v0).
            g.EnableVertexColors(new Vector3f(1.0f, 0.0f, 0.0f));
            Assert.True(g.HasVertexColors);
            Assert.Equal(new Vector3f(1.0f, 0.0f, 0.0f), g.GetVertexColor(v0));
            if (g.Timestamp <= tsBeforeEnable)
                failures.Add("EnableVertexColors left Timestamp=" + g.Timestamp + " (was " + tsBeforeEnable + ")");
            Assert.Equal(shapeTsBeforeEnable, g.ShapeTimestamp);

            // Discarding vertex colors changes HasVertexColors back to false and GetVertexColor(v0) back to One.
            int tsBeforeDiscard = g.Timestamp;
            g.DiscardVertexColors();
            Assert.False(g.HasVertexColors);
            Assert.Equal(Vector3f.One, g.GetVertexColor(v0));
            if (g.Timestamp <= tsBeforeDiscard)
                failures.Add("DiscardVertexColors left Timestamp=" + g.Timestamp + " (was " + tsBeforeDiscard + ")");
            Assert.Equal(shapeTsBeforeEnable, g.ShapeTimestamp);

            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }
    }
}
