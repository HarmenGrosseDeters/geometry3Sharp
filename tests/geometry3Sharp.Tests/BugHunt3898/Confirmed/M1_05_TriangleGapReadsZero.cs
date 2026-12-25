using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M1_05_TriangleGapReadsZero
    {
        // docs/UPSTREAM_CHANGES.md, DistTriangle3Triangle3: "0 only within 16 ULPs of size/coordinates" (about 1e-14 here).
        // Two parallel triangles of size 1, overlapping in xy, in the planes z = 0 and z = 1e-9: the distance is 1e-9 (by geometry).
        [Fact]
        public void SmallGapBetweenParallelTriangles_IsNotZero()
        {
            var a = new Triangle3d(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            var b = new Triangle3d(new Vector3d(0.2, 0.2, 1e-9), new Vector3d(1.2, 0.3, 1e-9), new Vector3d(0.3, 1.1, 1e-9));
            double d = new DistTriangle3Triangle3(a, b).Get();
            Assert.True(Math.Abs(d - 1e-9) < 1e-10, $"distance {d}, the gap is 1e-9");
        }
    }
}
