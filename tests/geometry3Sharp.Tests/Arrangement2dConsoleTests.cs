using System;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class Arrangement2dConsoleTests
    {
        // two crossings of the inserted segment closer than 1e-7 in its parameter: Insert() printed a line to the console
        [Fact]
        public void Insert_WritesNothingToTheConsole()
        {
            var arrangement = new Arrangement2d(new AxisAlignedBox2d(-2, -2, 2, 2)) { VertexSnapTol = 1e-12 };
            arrangement.Insert(new Segment2d(new Vector2d(0, -1), new Vector2d(0, 1)));
            arrangement.Insert(new Segment2d(new Vector2d(1e-8, -1), new Vector2d(1e-8, 1)));
            int vertices = arrangement.Graph.VertexCount;
            TextWriter console = Console.Out;
            var captured = new StringWriter();
            try {
                Console.SetOut(TextWriter.Synchronized(captured));
                arrangement.Insert(new Segment2d(new Vector2d(-1, 0), new Vector2d(1, 0)));
            } finally {
                Console.SetOut(console);
            }
            // (both crossings are vertices of their own, so the branch that printed was reached)
            Assert.Equal(vertices + 4, arrangement.Graph.VertexCount);
            Assert.DoesNotContain("insert_segment", captured.ToString());
        }
    }
}
