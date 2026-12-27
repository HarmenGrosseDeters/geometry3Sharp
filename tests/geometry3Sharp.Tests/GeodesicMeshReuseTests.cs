// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for MeshGeodesicDistance cache invalidation on Mesh reference swap
    /// with equal ShapeTimestamp (#3930 Wave B: F05).
    /// </summary>
    public class GeodesicMeshReuseTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int divs = 2)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                EdgeVertices = divs + 1,
                NoSharedVertices = false,
            };
            g.Generate();
            return g.MakeDMesh();
        }

        [Fact]
        public void MeshGeodesicDistance_ReuseDifferentMeshSameTimestamp_Recomputes()
        {
            DMesh3 smallBox = MakeBox(0, 0, 0, 1, 1, 1, 2);
            DMesh3 largeBox = MakeBox(0, 0, 0, 10, 10, 10, 2);
            Assert.Equal(smallBox.ShapeTimestamp, largeBox.ShapeTimestamp);

            // Assigning a different mesh with equal ShapeTimestamp must rebuild cache.
            var gd = new MeshGeodesicDistance(smallBox);
            Assert.True(gd.Compute(new[] { 0 }));
            double smallMax = gd.Distance.Max();

            // Swapping Mesh before recomputing must invalidate TracePath too.
            gd.Mesh = largeBox;
            Assert.Throws<InvalidOperationException>(() => gd.TracePath(largeBox.VertexCount - 1));

            Assert.True(gd.Compute(new[] { 0 }));
            var gdFresh = new MeshGeodesicDistance(largeBox);
            Assert.True(gdFresh.Compute(new[] { 0 }));
            Assert.Equal(gdFresh.Distance.Max(), gd.Distance.Max(), 12);
            Assert.True(gd.Distance.Max() > 5.0 * smallMax);

            // Unit-scale MU cache (same non-zero scaleExp = 9 and equal ShapeTimestamp on both boxes)
            // must invalidate when swapping Mesh, for both vertex and point TracePath calls.
            DMesh3 scaledBoxA = MakeBox(0, 0, 0, 1024, 1024, 1024, 2);
            DMesh3 scaledBoxB = MakeBox(500, 0, 0, 1524, 1024, 1024, 2);
            Assert.Equal(scaledBoxA.ShapeTimestamp, scaledBoxB.ShapeTimestamp);
            var gdScaled = new MeshGeodesicDistance(scaledBoxA);
            Assert.True(gdScaled.Compute(new[] { 0 }));
            int farVid = scaledBoxA.VertexCount - 1;
            var pathA = gdScaled.TracePath(farVid);
            Assert.True(pathA.Count >= 2);
            var ptPathA = gdScaled.TracePath(scaledBoxA.GetVertex(farVid));
            Assert.True(ptPathA.Count >= 2);

            gdScaled.Mesh = scaledBoxB;
            Assert.True(gdScaled.Compute(new[] { 0 }));
            var pathB = gdScaled.TracePath(farVid);
            Assert.True(pathB.Count >= 2);
            Assert.True(pathB[0].Distance(scaledBoxB.GetVertex(farVid)) < 1e-6);
            Assert.True(pathB[pathB.Count - 1].Distance(scaledBoxB.GetVertex(0)) < 1e-6);
            var ptPathB = gdScaled.TracePath(scaledBoxB.GetVertex(farVid));
            Assert.True(ptPathB.Count >= 2);
            Assert.True(ptPathB[0].Distance(scaledBoxB.GetVertex(farVid)) < 1e-6);

            // Similarity.All invariance on reused MeshGeodesicDistance: bit-exact match with fresh instance
            // on every transform, and bit-exact scaling on 2^k scales.
            double refMax = gdFresh.Distance.Max();
            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(largeBox, s);
                gd.Mesh = transformed;
                Assert.True(gd.Compute(new[] { 0 }));
                var freshT = new MeshGeodesicDistance(transformed);
                Assert.True(freshT.Compute(new[] { 0 }));
                Assert.Equal(freshT.Distance.Max(), gd.Distance.Max());
                if (s.IsExact)
                    Assert.Equal(refMax, gd.Distance.Max() / s.Scale);
            }
        }
    }
}
