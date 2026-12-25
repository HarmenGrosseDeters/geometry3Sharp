using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The coplanar shortcuts of ExactMeshArrangement.touch_only and ExactTriangleIntersection.IntersectsBeyondSharedCoplanar
    /// (docs/internal/design/CHEAPER_CONSTRUCTIONS.md, 4.1) against IntersectsBeyondShared, the code they replace for coplanar
    /// neighbours (shared edge and shared vertex): on generated
    /// planar patches with folds lying flat, collinear corners, slivers and corners on the other triangle's edges,
    /// every pair of triangles sharing corners gives the same answer.
    /// </summary>
    public class ExactTouchOnlyCoplanarTests
    {
        // a planar patch: a grid triangulation of points o + i e1 + j e2 (exact doubles), plus triangles on duplicated
        // (unwelded, so the arrangement shares them by point id) vertices that fold over grid edges and fan around
        // grid vertices, each with a random third corner on the grid: same side (overlap), opposite side, collinear
        static DMesh3 Patch(Random r, Vector3d o, Vector3d e1, Vector3d e2, int n, int extra)
        {
            var m = new DMesh3();
            Func<int, int, Vector3d> P = (i, j) => o + i * e1 + j * e2;
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(P(i, j));
            Func<int, int, int> V = (i, j) => j * (n + 1) + i;
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    if (r.Next(2) == 0) {
                        m.AppendTriangle(V(i, j), V(i + 1, j), V(i + 1, j + 1));
                        m.AppendTriangle(V(i, j), V(i + 1, j + 1), V(i, j + 1));
                    } else {
                        m.AppendTriangle(V(i, j), V(i + 1, j), V(i, j + 1));
                        m.AppendTriangle(V(i + 1, j), V(i + 1, j + 1), V(i, j + 1));
                    }
                }
            for (int k = 0; k < extra; ++k) {
                int i0 = r.Next(n + 1), j0 = r.Next(n + 1);
                int i1 = Math.Max(0, Math.Min(n, i0 + r.Next(-1, 2))), j1 = Math.Max(0, Math.Min(n, j0 + r.Next(-1, 2)));
                int i2 = r.Next(n + 1), j2 = r.Next(n + 1);
                if ((i0 == i1 && j0 == j1) || (i0 == i2 && j0 == j2) || (i1 == i2 && j1 == j2))
                    continue;
                // (collinear third corners give degenerate triangles, which the arrangement skips: kept as input)
                int a = m.AppendVertex(P(i0, j0)), b = m.AppendVertex(P(i1, j1)), c = m.AppendVertex(P(i2, j2));
                if (r.Next(2) == 0) m.AppendTriangle(a, b, c); else m.AppendTriangle(b, a, c);
            }
            return m;
        }

        static string CheckAllPairs(DMesh3 mesh, ref int coplanarEdge, ref int coplanarVertex, ref int differ)
        {
            var arr = new ExactMeshArrangement(new List<DMesh3> { mesh }) { SelfIntersections = true };
            arr.Compute();
            var byPoint = new Dictionary<int, List<int>>();
            for (int t = 0; t < arr.Triangles.Count; ++t) {
                var T = arr.Triangles[t];
                for (int k = 0; k < 3; ++k) {
                    List<int> l;
                    if (byPoint.TryGetValue(T.Corners[k], out l) == false)
                        byPoint[T.Corners[k]] = l = new List<int>();
                    if (l.Contains(t) == false) l.Add(t);
                }
            }
            var seen = new HashSet<long>();
            var answers = new System.Text.StringBuilder();
            foreach (List<int> l in byPoint.Values)
                for (int x = 0; x < l.Count; ++x)
                    for (int y = x + 1; y < l.Count; ++y) {
                        int ti = Math.Min(l[x], l[y]), ui = Math.Max(l[x], l[y]);
                        if (seen.Add(((long)ti << 32) | (uint)ui) == false)
                            continue;
                        var T = arr.Triangles[ti]; var U = arr.Triangles[ui];
                        if (T.Degenerate || U.Degenerate)
                            continue;
                        int shared = 0;
                        for (int k = 0; k < 3; ++k)
                            if (U.Corners[k] == T.Corners[0] || U.Corners[k] == T.Corners[1] || U.Corners[k] == T.Corners[2])
                                shared++;
                        if (shared == 3)
                            continue;
                        if (shared == 2) coplanarEdge++; else coplanarVertex++;
                        var pa = new Index3i(T.Corners[0], T.Corners[1], T.Corners[2]);
                        var pb = new Index3i(U.Corners[0], U.Corners[1], U.Corners[2]);
                        var A = new Triangle3d(T.V0, T.V1, T.V2); var B = new Triangle3d(U.V0, U.V1, U.V2);
                        bool expected = ExactTriangleIntersection.IntersectsBeyondShared(pa, ref A, pb, ref B) == false;
                        // the entry point itself, on the coplanar pairs (its precondition): it must give IntersectsBeyondShared's
                        // answer, i.e. the opposite of touch-only (expected)
                        if (coplanar(T, U) && (ExactTriangleIntersection.IntersectsBeyondSharedCoplanar(pa, ref A, pb, ref B) != !expected))
                            differ++;
                        bool got = arr.touch_only(T, U);
                        if (got != expected || arr.touch_only(U, T) != expected)
                            differ++;
                        answers.Append(ti).Append(',').Append(ui).Append(got ? '+' : '-').Append(';');
                    }
            return answers.ToString();
        }

        [Fact]
        public void Invariance_OverSimilarities()
        {
            // every similarity: the answers equal IntersectsBeyondShared's (the rotated and translated copies are no
            // longer exactly coplanar, so they mostly test the dispatch); the 2^k scales give the same answers bit for bit
            var r = new Random(8);
            DMesh3 patch = Patch(r, new Vector3d(0.375, -2.5, 7), new Vector3d(0.25, 0, 0.125), new Vector3d(0, 0.5, 0.25), 5, 40);
            int edge = 0, vertex = 0, differ = 0;
            string reference = CheckAllPairs(patch, ref edge, ref vertex, ref differ);
            foreach (Similarity sim in Similarity.All()) {
                var m = new DMesh3(patch);
                foreach (int vid in m.VertexIndices())
                    m.SetVertex(vid, sim.Apply(m.GetVertex(vid)));
                string answers = CheckAllPairs(m, ref edge, ref vertex, ref differ);
                if (sim.IsExact)
                    Assert.Equal(reference, answers);
            }
            Assert.Equal(0, differ);
        }

        static bool coplanar(ExactMeshArrangement.InputTriangle T, ExactMeshArrangement.InputTriangle U)
        {
            return ExactPredicates.Orient3d(T.V0, T.V1, T.V2, U.V0) == 0 && ExactPredicates.Orient3d(T.V0, T.V1, T.V2, U.V1) == 0
                && ExactPredicates.Orient3d(T.V0, T.V1, T.V2, U.V2) == 0;
        }

        [Fact]
        public void CoplanarPatches_SameAsIntersectsBeyondShared()
        {
            var r = new Random(7);
            int edge = 0, vertex = 0, differ = 0;
            // axis-aligned and tilted planes, float-like and large coordinates, slivers (long thin cells)
            var planes = new[] {
                new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0) },
                new[] { new Vector3d(0.375, -2.5, 7), new Vector3d(0.25, 0, 0.125), new Vector3d(0, 0.5, 0.25) },
                new[] { new Vector3d(1024.5, 333.25, -77), new Vector3d(1.0 / 64, 1.0 / 128, 1.0 / 32), new Vector3d(-1.0 / 16, 1.0 / 64, 0) },
                new[] { new Vector3d(632117.25, 5712043.5, 113.75), new Vector3d(0.5, 0.25, 0), new Vector3d(0, 0, 0.75) },
                new[] { new Vector3d(0, 0, 0), new Vector3d(1, 1.0 / 1024, 0), new Vector3d(1.0 / 1024, 1, 1.0 / 2048) },
                new[] { new Vector3d(-3, 2, 1), new Vector3d(8, 0, 0), new Vector3d(1.0 / 256, 1.0 / 128, 0) },
            };
            foreach (var p in planes)
                for (int rep = 0; rep < 4; ++rep)
                    CheckAllPairs(Patch(r, p[0], p[1], p[2], 5, 40), ref edge, ref vertex, ref differ);
            Assert.Equal(0, differ);
            Assert.True(edge > 1000 && vertex > 1000, $"shared edge {edge}, shared vertex {vertex}");
        }

        static ExactMeshArrangement Arrangement(DMesh3 m)
        {
            var arr = new ExactMeshArrangement(new List<DMesh3> { m }) { SelfIntersections = true };
            arr.Compute();
            return arr;
        }

        [Fact]
        public void SharedVertex_OneCornerInThePlane_TakesTheGeneralPath()
        {
            // T = (s, p, q) in z = 0; U = (s, u, w) with u in T's plane (outside T's corner) and w above it, projecting into
            // T's corner: U meets T's plane only in the segment s-u, so they touch only in s. A pair with one corner in
            // the plane and one not must not be taken for coplanar (the 2D test would see w inside T's corner). Both
            // orders of the corners of U (the corner in the plane first and last).
            foreach (bool zeroFirst in new[] { true, false }) {
                var m = new DMesh3();
                m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
                m.AppendVertex(new Vector3d(-1, -1, 0)); m.AppendVertex(new Vector3d(0.25, 0.25, 1));
                m.AppendTriangle(0, 1, 2);
                if (zeroFirst) m.AppendTriangle(0, 3, 4); else m.AppendTriangle(0, 4, 3);
                ExactMeshArrangement arr = Arrangement(m);
                Assert.True(arr.touch_only(arr.Triangles[0], arr.Triangles[1]));
                Assert.True(arr.touch_only(arr.Triangles[1], arr.Triangles[0]));
                // (and the coplanar entry, fed this pair against its precondition, would answer wrongly: the test is not vacuous)
                var T = arr.Triangles[0]; var U = arr.Triangles[1];
                var A = new Triangle3d(T.V0, T.V1, T.V2); var B = new Triangle3d(U.V0, U.V1, U.V2);
                Assert.True(ExactTriangleIntersection.IntersectsBeyondSharedCoplanar(new Index3i(T.Corners[0], T.Corners[1], T.Corners[2]), ref A,
                    new Index3i(U.Corners[0], U.Corners[1], U.Corners[2]), ref B));
            }
        }

        [Fact]
        public void CoplanarSliver_SameProjectionAsIntersectsBeyondShared()
        {
            // the repro of ExactTriangleIntersectionSliverTests (#249): both triangles in y = 0, A a sliver whose
            // floating-point normal is 0, so the projection axis must be chosen exactly; they touch only in the shared vertex
            Vector3d[] a = { new Vector3d(-0.976127129435447, 0, 0.07347307296897497), new Vector3d(-0.9283813883063483, 0, 0.22041939375248493),
                new Vector3d(-0.9522542588708977, 0, 0.14694623336072996) };
            Vector3d[] b = { new Vector3d(-0.8773141400056257, 0, 0.11681076482628214), new Vector3d(-0.9999999999999962, 0, -8.742278000372475E-08) };
            var A = new Triangle3d(a[0], a[1], a[2]); var B = new Triangle3d(b[0], a[1], b[1]);
            Index3i ia = new Index3i(0, 1, 2), ib = new Index3i(3, 1, 4);
            Assert.Equal(ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B), ExactTriangleIntersection.IntersectsBeyondSharedCoplanar(ia, ref A, ib, ref B));
            Assert.False(ExactTriangleIntersection.IntersectsBeyondSharedCoplanar(ia, ref A, ib, ref B));
            Assert.False(ExactTriangleIntersection.IntersectsBeyondSharedCoplanar(ib, ref B, ia, ref A));
            // through the arrangement's pair search
            var m = new DMesh3();
            foreach (Vector3d v in new[] { a[0], a[1], a[2], b[0], b[1] }) m.AppendVertex(v);
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(3, 1, 4);
            ExactMeshArrangement arr = Arrangement(m);
            Assert.True(arr.touch_only(arr.Triangles[0], arr.Triangles[1]));
            Assert.True(arr.touch_only(arr.Triangles[1], arr.Triangles[0]));
        }

        [Fact]
        public void FoldOverlappingFlat_IsNotTouchOnly()
        {
            // two triangles on the edge (0,0)-(1,0) with both far corners above it: they overlap
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0.5, 1, 0));
            m.AppendVertex(new Vector3d(0.25, 0.5, 0));
            m.AppendTriangle(0, 1, 2);
            int a = m.AppendVertex(new Vector3d(1, 0, 0)), b = m.AppendVertex(new Vector3d(0, 0, 0));
            m.AppendTriangle(a, b, 3);
            var arr = new ExactMeshArrangement(new List<DMesh3> { m }) { SelfIntersections = true };
            arr.Compute();
            Assert.False(arr.touch_only(arr.Triangles[0], arr.Triangles[1]));
            // and with the far corner below the edge they only touch
            var m2 = new DMesh3();
            m2.AppendVertex(new Vector3d(0, 0, 0)); m2.AppendVertex(new Vector3d(1, 0, 0)); m2.AppendVertex(new Vector3d(0.5, 1, 0));
            m2.AppendVertex(new Vector3d(0.25, -0.5, 0));
            m2.AppendTriangle(0, 1, 2); m2.AppendTriangle(1, 0, 3);
            var arr2 = new ExactMeshArrangement(new List<DMesh3> { m2 }) { SelfIntersections = true };
            arr2.Compute();
            Assert.True(arr2.touch_only(arr2.Triangles[0], arr2.Triangles[1]));
        }
    }
}
