using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_08_CopyLosesColors
    {
        // "Each vertex can have a 3-float color" (DGraph2, DGraph3): the colour is part of the graph, so a copy has it too.
        [Fact]
        public void CopyConstructor2_KeepsVertexColors()
        {
            var g = new DGraph2();
            g.EnableVertexColors(Vector3f.One);
            int v = g.AppendVertex(new Vector2d(1, 2), new Vector3f(1, 0, 0));
            var copy = new DGraph2(g);
            Assert.True(copy.HasVertexColors);
            Assert.Equal(g.GetVertexColor(v), copy.GetVertexColor(0));
        }

        [Fact]
        public void AppendGraph2_KeepsVertexColors_IfBothGraphsHaveThem()
        {
            var g = new DGraph2();
            g.EnableVertexColors(Vector3f.One);
            int v = g.AppendVertex(new Vector2d(1, 2), new Vector3f(1, 0, 0));
            var into = new DGraph2();
            into.EnableVertexColors(Vector3f.One);
            into.AppendGraph(g);
            Assert.Equal(g.GetVertexColor(v), into.GetVertexColor(0));
        }

        [Fact]
        public void CopyConstructor3_KeepsVertexColors()
        {
            var g = new DGraph3();
            g.EnableVertexColors(Vector3f.One);
            int v = g.AppendVertex(new Vector3d(1, 2, 3), new Vector3f(1, 0, 0));
            var copy = new DGraph3(g);
            Assert.True(copy.HasVertexColors);
            Assert.Equal(g.GetVertexColor(v), copy.GetVertexColor(0));
        }

        [Fact]
        public void AppendGraph3_KeepsVertexColors_IfBothGraphsHaveThem()
        {
            var g = new DGraph3();
            g.EnableVertexColors(Vector3f.One);
            int v = g.AppendVertex(new Vector3d(1, 2, 3), new Vector3f(1, 0, 0));
            var into = new DGraph3();
            into.EnableVertexColors(Vector3f.One);
            into.AppendGraph(g);
            Assert.Equal(g.GetVertexColor(v), into.GetVertexColor(0));
        }
    }
}
