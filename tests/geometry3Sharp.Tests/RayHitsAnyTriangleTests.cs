using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // DMeshAABBTree3.HitsAnyTriangle says the same as FindNearestHitTriangle, also for rays through corners and edges, in planes of triangles and from points of the surface
    public class RayHitsAnyTriangleTests
    {
        static DMesh3 Scene(int kind)
        {
            if (kind == 0)
                return DegenerateFamilies.Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            var r = new Random(kind);
            var m = new DMesh3();
            if (kind == 1) {      // (a grid of squares in one plane, with gaps)
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 6; ++j)
                        if (r.Next(3) > 0) {
                            int a = m.AppendVertex(new Vector3d(i, j, 1)), b = m.AppendVertex(new Vector3d(i + 1, j, 1)), c = m.AppendVertex(new Vector3d(i + 1, j + 1, 1)), d = m.AppendVertex(new Vector3d(i, j + 1, 1));
                            m.AppendTriangle(a, b, c);
                            m.AppendTriangle(a, c, d);
                        }
                return m;
            }
            for (int i = 0; i < 60; ++i) {      // (loose triangles, some of them without area)
                Vector3d p() => new Vector3d(r.Next(-8, 9), r.Next(-8, 9), r.Next(-8, 9)) / 4;
                Vector3d a = p(), b = a + 0.3 * p(), c = i % 10 == 0 ? a : a + 0.3 * p();
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            }
            return m;
        }

        static IEnumerable<Ray3d> Rays(DMesh3 m, int n)
        {
            var r = new Random(7);
            AxisAlignedBox3d box = m.GetBounds();
            double size = box.DiagonalLength;
            var ids = new List<int>(m.TriangleIndices());
            Vector3d some() {
                Index3i t = m.GetTriangle(ids[r.Next(ids.Count)]);
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                switch (r.Next(4)) {
                    case 0: return a;
                    case 1: return 0.5 * (a + b);
                    case 2: return (a + b + c) / 3;
                    default: return box.Center + size * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5);
                }
            }
            for (int i = 0; i < n; ++i) {
                Vector3d from = some(), way = r.Next(5) == 0 ? new[] { Vector3d.AxisX, -Vector3d.AxisY, Vector3d.AxisZ }[r.Next(3)] : some() - from;
                if (way.Normalize() > 0)
                    yield return new Ray3d(r.Next(2) == 0 ? from : from - size * way, way, true);
            }
        }

        [Fact]
        public void HitsAnyTriangle_IsTheSameAsANearestHit()
        {
            int hits = 0, misses = 0;
            for (int kind = 0; kind < 6; ++kind)
                foreach (Similarity frame in Similarity.All()) {
                    DMesh3 m = Invariance.Transformed(Scene(kind), frame);
                    var tree = new DMeshAABBTree3(m, true);
                    foreach (bool filtered in new[] { false, true }) {
                        tree.TriangleFilterF = filtered ? t => t % 3 != 0 : (Func<int, bool>)null;
                        foreach (Ray3d ray in Rays(m, 400)) {
                            bool hit = tree.FindNearestHitTriangle(ray) != DMesh3.InvalidID;
                            Assert.Equal(hit, tree.HitsAnyTriangle(ray));
                            hits += hit ? 1 : 0;
                            misses += hit ? 0 : 1;
                        }
                    }
                }
            Assert.True(hits > 5000 && misses > 5000, hits + " hits, " + misses + " misses");
        }

        [Fact]
        public void HitsAnyTriangle_RefusesAChangedMesh_AndADirectionOfAnotherLength()
        {
            DMesh3 m = Scene(0);
            var tree = new DMeshAABBTree3(m, true);
            Assert.ThrowsAny<Exception>(() => tree.HitsAnyTriangle(new Ray3d(Vector3d.Zero, new Vector3d(2, 0, 0), true)));
            Assert.True(tree.HitsAnyTriangle(new Ray3d(Vector3d.Zero, Vector3d.AxisX, true)));
            m.SetVertex(0, new Vector3d(5, 5, 5));
            Assert.ThrowsAny<Exception>(() => tree.HitsAnyTriangle(new Ray3d(Vector3d.Zero, Vector3d.AxisX, true)));
        }
    }
}
