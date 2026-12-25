using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M1_10_TouchingTriangles
    {
        // Triangle a lies in the plane z = 4 and holds (2, -3, 4): at y = -3 it spans x from 0.5 to 2.2. That point is a vertex of b, so
        // the triangles touch and the distance is exactly 0 (docs/UPSTREAM_CHANGES.md: 0 within 16 ULPs of size/coordinates).
        [Fact]
        public void VertexOnTheOthersFace_HasDistanceZero()
        {
            var a = new Triangle3d(new Vector3d(2, -4, 4), new Vector3d(-1, -2, 4), new Vector3d(3, 1, 4));
            var b = new Triangle3d(new Vector3d(2, -3, 4), new Vector3d(0, 0, 3), new Vector3d(4, -4, 3));
            Assert.Equal(0.0, new DistTriangle3Triangle3(a, b).Get());
        }
    }
}
