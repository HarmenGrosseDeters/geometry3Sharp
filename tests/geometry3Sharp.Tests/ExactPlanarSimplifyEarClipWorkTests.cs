using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // ExactPlanarSimplify.ear_clip (#2257): the work of the emptiness test of an ear. Before, an ear was tested against all the points of
    // the polygon (m^2 / 2 tests for a polygon of m points); the link polygons of a hub grow with the flat region, so the removal of the
    // vertices of a fan cap cost O(n^3). The tests count the points the closed-triangle test is run for (EarTests). Self-contained (the
    // API of the library before the change only), so that they can run against it.
    public class ExactPlanarSimplifyEarClipWorkTests
    {
        // a lattice circle of m points around the origin, counter-clockwise
        static List<Vector2d> CircleRing(int m)
        {
            var r = new List<Vector2d>();
            double radius = 10.0 * m;
            for (int i = 0; i < m; ++i) {
                double a = 2 * Math.PI * i / m;
                r.Add(new Vector2d(Math.Round(radius * Math.Cos(a)), Math.Round(radius * Math.Sin(a))));
            }
            return r;
        }

        // the number of points that ear_clip tests when it triangulates the ring of a fan around the origin
        static long EarTestsOf(int m)
        {
            List<Vector2d> ring = CircleRing(m);
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            foreach (Vector2d p in ring)
                mesh.AppendVertex(new Vector3d(p.x, p.y, 0));
            for (int i = 0; i < m; ++i)
                mesh.AppendTriangle(0, 1 + i, 1 + (i + 1) % m);
            var arr = new ExactMeshArrangement(new List<DMesh3> { mesh });
            arr.Compute();
            var tris = new List<Index3i>();
            var source = new List<int>();
            var flipped = new List<bool>();
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                Index3i f = mesh.GetTriangle(t);
                tris.Add(new Index3i(arr.Canonical(arr.VertexPoints[0][f.a]), arr.Canonical(arr.VertexPoints[0][f.b]), arr.Canonical(arr.VertexPoints[0][f.c])));
                source.Add(arr.MeshTriangles[0][t]);
                flipped.Add(false);
            }
            var s = new ExactPlanarSimplify(arr, tris, source, flipped);
            var poly = new List<int>();
            for (int i = 0; i < m; ++i)
                poly.Add(arr.Canonical(arr.VertexPoints[0][1 + i]));
            var add = new List<Index3i>();
            Assert.True(s.ear_clip(s.group_of(0), poly, add));
            Assert.Equal(m - 2, add.Count);
            return s.EarTests;
        }

        [Fact]
        public void EarClip_OnALargeConvexRing_TestsFewPoints()
        {
            int m = 300;
            long tests = EarTestsOf(m);
            // (the plain loop: about m^2 / 2 = 45 000)
            Assert.True(tests < (long)m * m / 20, $"{tests} points tested for a ring of {m}");
        }

        [Fact]
        public void EarClip_WorkGrowsLessThanQuadratically_WithTheRing()
        {
            long a = EarTestsOf(150), b = EarTestsOf(300), c = EarTestsOf(600);
            // (the plain loop: 4x per doubling)
            Assert.True(b < 3 * Math.Max(a, 1) && c < 3 * Math.Max(b, 1), $"{a} {b} {c}");
        }
    }
}
