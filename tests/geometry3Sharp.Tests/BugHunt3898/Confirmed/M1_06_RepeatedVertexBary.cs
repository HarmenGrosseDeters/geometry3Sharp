using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M1_06_RepeatedVertexBary
    {
        // Barycentric coordinates of the closest point give that point: Triangle0.PointAt(Triangle0BaryCoords) = Triangle0Closest.
        // Triangle 0 has a repeated vertex (it is the segment from (0,0,0) to (1,0,0)); its closest point to triangle 1 is (1,0,0), distance 1.
        [Fact]
        public void BaryCoordsOfATriangleWithARepeatedVertex_GiveTheClosestPoint()
        {
            var a = new Triangle3d(new Vector3d(1, 0, 0), new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            var b = new Triangle3d(new Vector3d(2, 1, 0), new Vector3d(2, -1, 0), new Vector3d(3, 0, 1));
            var q = new DistTriangle3Triangle3(a, b).Compute();
            Assert.Equal(1.0, q.Get(), 12);
            Vector3d p = a.PointAt(q.Triangle0BaryCoords);
            Assert.True(p.Distance(new Vector3d(1, 0, 0)) < 1e-12, $"bary {q.Triangle0BaryCoords} gives {p}");
        }
    }
}
