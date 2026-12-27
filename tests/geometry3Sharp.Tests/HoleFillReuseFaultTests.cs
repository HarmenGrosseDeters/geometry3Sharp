// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for MinimalHoleFill and SmoothedHoleFill reuse state reset on
    /// early failure (#3930 Wave B: F01).
    /// </summary>
    public class HoleFillReuseFaultTests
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

        static DMesh3 MakeBoxWithHole(double size = 2.0, int divs = 4, int removeTriangles = 4)
        {
            DMesh3 m = MakeBox(0, 0, 0, size, size, size, divs);
            Vector3d target = new Vector3d(0.5 * size, 0.5 * size, size);
            List<int> topTris = m.TriangleIndices()
                .Where(tid => {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d c = (m.GetVertex(t.a) + m.GetVertex(t.b) + m.GetVertex(t.c)) / 3.0;
                    return c.z > size - 1e-6;
                })
                .OrderBy(tid => {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d c = (m.GetVertex(t.a) + m.GetVertex(t.b) + m.GetVertex(t.c)) / 3.0;
                    return c.DistanceSquared(target);
                })
                .Take(removeTriangles)
                .ToList();
            Assert.Equal(removeTriangles, topTris.Count);
            foreach (int tid in topTris)
                m.RemoveTriangle(tid, false, false);
            return m;
        }

        [Fact]
        public void HoleFillers_ReuseAfterSuccess_ResetsFillOutputsOnEarlyFailure()
        {
            // SmoothedHoleFill on a 4-triangle (6-vertex) hole so remeshing produces FillVertices > 0 and MostTriangles > 0.
            DMesh3 m1 = MakeBoxWithHole(2.0, 4, removeTriangles: 4);
            var shf = new SmoothedHoleFill(m1) { KeepSurroundings = false, ConstrainToHoleInterior = false, TargetEdgeLength = 0.25 };
            Assert.True(shf.Apply());
            Assert.NotEmpty(shf.FillTriangles);
            Assert.NotEmpty(shf.FillVertices);
            Assert.True(shf.AttemptCount >= 1);
            Assert.True(shf.MostTriangles > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m1, checkSelfIntersections: true));

            // Second Apply() on now-closed mesh must clear FillTriangles, FillVertices, and per-run counters.
            Assert.False(shf.Apply());
            Assert.NotNull(shf.FillTriangles);
            Assert.Empty(shf.FillTriangles);
            Assert.NotNull(shf.FillVertices);
            Assert.Empty(shf.FillVertices);
            Assert.Equal(0, shf.AttemptCount);
            Assert.Equal(0, shf.MostTriangles);
            Assert.Equal(0.0, shf.VolumeChange);
            Assert.False(shf.RestoreIncomplete);
            Assert.False(shf.VolumeGuardRetried);
            Assert.False(shf.ConstrainedFallbackUsed);

            var shfFresh = new SmoothedHoleFill(m1);
            Assert.False(shfFresh.Apply());
            Assert.Equal(shfFresh.FillTriangles.Length, shf.FillTriangles.Length);
            Assert.Equal(shfFresh.FillVertices.Length, shf.FillVertices.Length);

            // MinimalHoleFill: second Apply() on already-filled loop must clear FillTriangles/FillVertices.
            DMesh3 m2 = MakeBoxWithHole(2.0, 4, removeTriangles: 4);
            EdgeLoop loop2 = new MeshBoundaryLoops(m2)[0];
            var mhf = new MinimalHoleFill(m2, loop2);
            Assert.True(mhf.Apply());
            Assert.NotEmpty(mhf.FillTriangles);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m2, checkSelfIntersections: true));

            Assert.False(mhf.Apply());
            Assert.NotNull(mhf.FillTriangles);
            Assert.Empty(mhf.FillTriangles);
            Assert.NotNull(mhf.FillVertices);
            Assert.Empty(mhf.FillVertices);

            var mhfFresh = new MinimalHoleFill(m2, loop2);
            Assert.False(mhfFresh.Apply());
            Assert.Equal(mhfFresh.FillTriangles.Length, mhf.FillTriangles.Length);
            Assert.Equal(mhfFresh.FillVertices.Length, mhf.FillVertices.Length);
        }
    }
}
