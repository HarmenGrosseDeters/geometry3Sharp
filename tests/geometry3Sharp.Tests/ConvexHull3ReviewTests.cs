using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The unsorted path of ConvexHull3 (more than 64 points) against the pre-sorted path of the same kernel (#3369). </summary>
    public class ConvexHull3ReviewTests
    {
        static readonly Comparison<(Vector3d P, int I)> ByPointThenIndex = (a, b) => {
            int c = a.P.x.CompareTo(b.P.x);
            if (c == 0) c = a.P.y.CompareTo(b.P.y);
            if (c == 0) c = a.P.z.CompareTo(b.P.z);
            return c != 0 ? c : a.I.CompareTo(b.I);
        };

        static int Lex(int[] a, int[] b)
        {
            for (int i = 0; i < Math.Min(a.Length, b.Length); ++i)
                if (a[i] != b[i])
                    return a[i].CompareTo(b[i]);
            return a.Length.CompareTo(b.Length);
        }

        // Sorts and removes repeated points here, runs the pre-sorted kernel and compares everything. used: the original index of each point.
        static void AssertAsPreSorted(string what, IList<Vector3d> pts, ConvexHull3 hull, IList<int> used = null)
        {
            var items = new List<(Vector3d P, int I)>();
            for (int i = 0; i < pts.Count; ++i)
                items.Add((pts[i] + Vector3d.Zero, used != null ? used[i] : i));    // (-0.0 + 0.0 = 0.0)
            items.Sort(ByPointThenIndex);
            var unique = new List<(Vector3d P, int I)>();
            foreach (var it in items)
                if (unique.Count == 0 || !(unique[unique.Count - 1].P.x == it.P.x && unique[unique.Count - 1].P.y == it.P.y && unique[unique.Count - 1].P.z == it.P.z))
                    unique.Add(it);
            var kernel = new ConvexHull3.DoubleKernel(unique.Select(q => q.P).ToArray(), 0, CancellationToken.None);
            ConvexHull3.RawHull raw = ConvexHull3.RunQuickhull(ref kernel, hull.MergeCoplanarFaces, CancellationToken.None);

            hull.Compute();
            Assert.True(raw.Dimension == hull.Dimension, what + ": dimension " + hull.Dimension + ", expected " + raw.Dimension);
            // (the exact search for the start tetrahedron may test each point once more)
            Assert.True(hull.Orient3dCalls <= kernel.Orient3dCalls + unique.Count, what + ": " + hull.Orient3dCalls + " tests, pre-sorted " + kernel.Orient3dCalls);
            if (raw.Dimension < 3)
                return;
            Assert.True(raw.CompactToInput.Select(k => unique[k].P).SequenceEqual(hull.HullVertices), what + ": vertices");
            Assert.True(raw.CompactToInput.Select(k => unique[k].I).SequenceEqual(hull.HullVertexIndices), what + ": vertex indices");
            Assert.True(raw.Triangles.SequenceEqual(hull.HullTriangles), what + ": triangles");
            Assert.True(raw.Facets.Length == hull.HullFacets.Length && raw.Facets.Zip(hull.HullFacets, (a, b) => a.SequenceEqual(b)).All(same => same), what + ": facets");
            for (int i = 1; i < hull.HullFacets.Length; ++i)
                Assert.True(Lex(hull.HullFacets[i - 1], hull.HullFacets[i]) < 0, what + ": facets not sorted at " + i);
            for (int i = 1; i < hull.HullTriangles.Length; ++i)
                Assert.True(Lex(hull.HullTriangles[i - 1].array, hull.HullTriangles[i].array) < 0, what + ": triangles not sorted at " + i);
        }

        static Vector3d Unit(Random r)
        {
            while (true) {
                var v = new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1);
                if (v.LengthSquared > 0.01 && v.LengthSquared < 1)
                    return v / v.Length;
            }
        }

        static List<Vector3d> Cloud(int family, Random r)
        {
            int n = 65 + r.Next(3) * r.Next(150);
            var p = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                switch (family) {
                    case 0: p.Add(Unit(r)); break;
                    case 1: p.Add(new Vector3d(r.Next(-3, 4), r.Next(-3, 4), r.Next(-3, 4))); break;                     // grid, many repeats
                    case 2: {                                                                                             // surface of a cube
                        var v = new Vector3d(r.Next(9), r.Next(9), r.Next(9));
                        v[r.Next(3)] = 8 * r.Next(2);
                        p.Add(v);
                        break;
                    }
                    case 3: p.Add(new Vector3d(r.Next(-9, 10), r.Next(-9, 10), 0) + (i < 3 ? new Vector3d(0, 0, r.Next(-1, 2)) : Vector3d.Zero)); break;
                    case 4: p.Add(i % 20 == 0 ? new Vector3d(r.Next(-5, 6), r.Next(-5, 6), r.Next(-5, 6)) : r.Next(-40, 41) * new Vector3d(1, 2, -3)); break;
                    case 6: { Vector3d v = 6 * Unit(r); p.Add(new Vector3d(Math.Round(v.x), Math.Round(v.y), Math.Round(v.z))); break; }   // polygons and triangles
                    case 5: p.Add(new Vector3d(1.0 / 3 + r.Next(-3, 4) * Math.Pow(2, -54), 1.0 / 3 + r.Next(-3, 4) * Math.Pow(2, -54), 1.0 / 3 + r.Next(-3, 4) * Math.Pow(2, -54))); break;
                    default: p.Add(new Vector3d(r.Next(-3, 4), 2 * r.Next(2) - 1, r.Next(-60, 61) / 8.0)); break;         // long runs of equal x
                }
            }
            return p;
        }

        [Fact]
        public void UnsortedPath_EqualsPreSortedPath_PointsMeshesAndOneReusedInstance()
        {
            var reused = new ConvexHull3(new List<Vector3d>());
            for (int seed = 0; seed < 800; ++seed) {
                var r = new Random(seed);
                List<Vector3d> pts = Cloud(seed % 8, r);
                string what = "seed " + seed;
                bool merge = seed % 3 != 0;
                AssertAsPreSorted(what, pts, new ConvexHull3(pts.ToArray()) { MergeCoplanarFaces = merge, BuildMesh = false });
                reused.Points = pts;
                reused.MergeCoplanarFaces = merge;
                AssertAsPreSorted(what + " reused", pts, reused);

                // a mesh whose triangles meet the vertices in another order than their ids, with unused vertices and gaps
                var mesh = new DMesh3();
                foreach (Vector3d p in pts)
                    mesh.AppendVertex(p);
                for (int i = pts.Count - 1; i >= 2; --i)
                    mesh.AppendTriangle(i, r.Next(i / 2), i / 2 + r.Next(i - i / 2));
                for (int k = 0; k < 20; ++k)
                    if (mesh.IsTriangle(k * 3))
                        mesh.RemoveTriangle(k * 3);
                int[] used = mesh.TriangleIndices().SelectMany(t => mesh.GetTriangle(t).array).Distinct().ToArray();
                if (used.Length > 64)
                    AssertAsPreSorted(what + " mesh", used.Select(v => mesh.GetVertex(v)).ToList(), new ConvexHull3(mesh) { MergeCoplanarFaces = merge }, used);
            }
        }

        [Fact]
        public void UnsortedPath_ManyFacetsAtOneVertex()
        {
            // the apex of a cone is the smallest vertex of all its faces; the base polygon and a second cone keep polygons in the output
            foreach (int k in new[] { 12, 40 }) {
                var pts = new List<Vector3d> { new Vector3d(-1, 0, 0) };
                for (int i = 0; i < k; ++i) {
                    double a = 2 * Math.PI * i / k;
                    pts.Add(new Vector3d(0, Math.Cos(a), Math.Sin(a)));
                    pts.Add(new Vector3d(1, Math.Cos(a), Math.Sin(a)));
                }
                while (pts.Count <= 64)
                    pts.Add(new Vector3d(0.5, 0.01 * pts.Count, 0));
                pts.Reverse();
                foreach (bool merge in new[] { true, false })
                    AssertAsPreSorted("cone " + k + merge, pts, new ConvexHull3(pts) { MergeCoplanarFaces = merge });
            }
        }

        [Fact]
        public void UnsortedPath_StartTetrahedron_WhereRoundingHidesTheLineOrThePlane()
        {
            // Points exactly on a line (or plane) with 52-bit coordinates: the rounded areas (volumes) of points on it are not 0 and
            // can be larger than that of the few points off it, so the first choice fails and the exact search must run.
            for (int seed = 0; seed < 300; ++seed) {
                var r = new Random(seed);
                double Big() => (1L << 41) + (long)(r.NextDouble() * (1L << 41));
                var u = new Vector3d(Big(), Big(), -Big());
                var v = seed % 2 == 0 ? Vector3d.Zero : new Vector3d(Big(), -Big(), Big());
                var pts = new List<Vector3d>();
                for (int i = 0; i < 100; ++i)
                    pts.Add((v.x == 0 ? r.Next(-2000, 2001) : r.Next(-250, 251)) * u + r.Next(-250, 251) * v);
                for (int i = 0; i < 3; ++i) {
                    int k = r.Next(pts.Count);
                    pts[k] += new Vector3d(r.Next(-1, 2), r.Next(-1, 2), r.Next(-1, 2));
                }
                AssertAsPreSorted("seed " + seed, pts, new ConvexHull3(pts) { BuildMesh = false });
            }
        }

        [Fact]
        public void UnsortedPath_OneLongAxis()
        {
            // the scale comes from the largest coordinate, whichever axis and vertex holds it
            for (int axis = 0; axis < 3; ++axis) {
                var r = new Random(axis);
                var pts = new List<Vector3d>();
                for (int i = 0; i < 90; ++i) {
                    var p = new Vector3d(r.Next(-4, 5), r.Next(-4, 5), r.Next(-4, 5));
                    p[axis] *= Math.Pow(2, 900);
                    pts.Add(p);
                }
                AssertAsPreSorted("array " + axis, pts, new ConvexHull3(pts.ToArray()) { BuildMesh = false, MergeCoplanarFaces = false });
                AssertAsPreSorted("list " + axis, pts, new ConvexHull3(pts) { BuildMesh = false, MergeCoplanarFaces = false });
                AssertAsPreSorted("other " + axis, pts, new ConvexHull3(new ArraySegment<Vector3d>(pts.ToArray())) { BuildMesh = false, MergeCoplanarFaces = false });
            }
        }

        [Fact]
        public void UnsortedPath_MeshWithOneFarVertex_AtEachCornerAndAxis()
        {
            // with the scale of the other vertices the areas for the start tetrahedron would overflow
            for (int k = 0; k < 9; ++k) {
                var r = new Random(k);
                var mesh = new DMesh3();
                for (int i = 0; i < 90; ++i)
                    mesh.AppendVertex(new Vector3d(r.Next(-4, 5), r.Next(-4, 5), r.Next(-4, 5)));
                Vector3d far = Vector3d.Zero;
                far[k / 3] = Math.Pow(2, 520);
                int f = mesh.AppendVertex(far);
                mesh.AppendTriangle(k % 3 == 0 ? f : 0, k % 3 == 1 ? f : 1, k % 3 == 2 ? f : 2);
                for (int i = 3; i + 2 < 90; i += 3)
                    mesh.AppendTriangle(i, i + 1, i + 2);
                int[] used = mesh.TriangleIndices().SelectMany(t => mesh.GetTriangle(t).array).Distinct().ToArray();
                AssertAsPreSorted("case " + k, used.Select(v => mesh.GetVertex(v)).ToList(), new ConvexHull3(mesh) { MergeCoplanarFaces = false }, used);
            }
        }

        [Fact]
        public void UnsortedPath_ScalesThatHideAreaAndVolume()
        {
            // two axes (or one) so much shorter that every rounded area (volume) is 0: all points tie, the exact search decides
            for (int seed = 0; seed < 240; ++seed) {
                var r = new Random(seed);
                double small = Math.Pow(2, -1000), large = Math.Pow(2, 100);
                var scale = new Vector3d(seed % 3 == 0 ? small : large, seed % 3 == 1 ? small : large, seed % 3 == 2 ? small : large);
                if (seed % 2 == 0)
                    scale = new Vector3d(seed % 3 == 0 ? large : small, seed % 3 == 1 ? large : small, seed % 3 == 2 ? large : small);
                var pts = new List<Vector3d>();
                for (int i = 0; i < 100; ++i)
                    pts.Add(scale * (i % (2 + seed % 8) == 0 ? new Vector3d(r.Next(-4, 5), r.Next(-4, 5), r.Next(-4, 5)) : r.Next(-60, 61) * new Vector3d(1, 1, 1) / 15));
                AssertAsPreSorted("seed " + seed, pts, new ConvexHull3(pts) { BuildMesh = false, MergeCoplanarFaces = false });
            }
        }

        [Fact]
        public void UncertainScore_KeepsItsSize()
        {
            // Points near a plane, many heights within the error bound: the farthest one is still chosen by its rounded height.
            // 46 triangles and the checksum are from the version before the unsorted path (322ceefc).
            long state = 8;
            int Next(int m)
            {
                state = (state * 1103515245 + 12345) & 0x7fffffff;
                return (int)((state >> 8) % m);
            }
            var pts = new List<Vector3d>();
            for (int i = 0; i < 80; ++i) {
                int a = Next(10) - 5, b = Next(10) - 5;
                pts.Add(new Vector3d(a * (1.0 / 3) + b * 0.7, a * 0.9 - b * 0.2, a * 0.1 + b * (1.0 / 3) + Next(3) * Math.Pow(2, -24)));
            }
            var hull = new ConvexHull3(pts) { MergeCoplanarFaces = false };
            Assert.True(hull.Compute());
            Assert.Equal(46, hull.HullTriangles.Length);
            long sum = 7;
            unchecked {
                foreach (Index3i t in hull.HullTriangles)
                    sum = sum * 31 + t.a * 10007 + t.b * 101 + t.c;
                foreach (int i in hull.HullVertexIndices)
                    sum = sum * 31 + i;
            }
            Assert.Equal(-7578397312323214889, sum);
        }

        [Fact]
        public void NonFiniteCoordinate_InEveryAxisAndKindOfList()
        {
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity })
                for (int axis = 0; axis < 3; ++axis) {
                    var r = new Random(5);
                    Vector3d[] pts = Enumerable.Range(0, 80).Select(_ => Unit(r)).ToArray();
                    pts[41][axis] = bad;
                    foreach (IReadOnlyList<Vector3d> list in new IReadOnlyList<Vector3d>[] { pts, new List<Vector3d>(pts), new ArraySegment<Vector3d>(pts) }) {
                        var hull = new ConvexHull3(list);
                        Assert.False(hull.Compute());
                        Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hull.Status);
                        Assert.Contains("point 41 ", hull.Error);
                    }
                }
        }

        [Fact]
        public void HullFacets_ReadBeforeReuse_AreNotKept()
        {
            var r = new Random(8);
            var hull = new ConvexHull3(Enumerable.Range(0, 90).Select(_ => Unit(r)).ToList());
            Assert.True(hull.Compute());
            int[][] first = hull.HullFacets;
            hull.Points = Enumerable.Range(0, 120).Select(_ => Unit(r)).ToList();
            Assert.True(hull.Compute());
            Assert.NotSame(first, hull.HullFacets);
            Assert.Equal(hull.HullTriangles.Select(t => t.array), hull.HullFacets);
            hull.Points = new Vector3d[70];
            Assert.False(hull.Compute());
            Assert.Empty(hull.HullFacets);
        }

        [Fact]
        public void RepeatedPoints_CostNoOrientationTests()
        {
            // A triangle soup holds each vertex about six times. The same limit must be enough as for the points once.
            var r = new Random(3);
            List<Vector3d> once = Enumerable.Range(0, 400).Select(_ => Unit(r)).ToList();
            var hull = new ConvexHull3(once);
            Assert.True(hull.Compute());
            var soup = Enumerable.Range(0, 6).SelectMany(_ => once).ToList();
            var repeated = new ConvexHull3(soup) { MaxOrient3dCalls = hull.Orient3dCalls };
            Assert.True(repeated.Compute(), repeated.Error);
            Assert.Equal(hull.Orient3dCalls, repeated.Orient3dCalls);
            Assert.Equal(hull.HullTriangles, repeated.HullTriangles);
            Assert.Equal(hull.HullVertexIndices, repeated.HullVertexIndices);
        }

        // Points of which all have the same place in the table of removeRepeated (its multipliers, solved for z).
        static List<Vector3d> Colliding(int n, Random r)
        {
            const ulong A = 0x9E3779B97F4A7C15UL, B = 0xC2B2AE3D27D4EB4FUL;
            ulong inverse = A;
            for (int i = 0; i < 6; ++i)
                inverse = unchecked(inverse * (2 - A * inverse));
            var pts = new List<Vector3d>();
            while (pts.Count < n) {
                double x = r.NextDouble(), y = r.NextDouble();
                ulong h = unchecked((ulong)BitConverter.DoubleToInt64Bits(x) * A);
                h = unchecked((h ^ (h >> 32) ^ (ulong)BitConverter.DoubleToInt64Bits(y)) * B);
                ulong place = (77UL << 33) | ((ulong)r.Next() << 2);
                ulong w = unchecked(place * inverse) ^ h ^ (h >> 32);
                double z = BitConverter.Int64BitsToDouble((long)(w ^ (w >> 32)));
                if (Math.Abs(z) > 1e-3 && Math.Abs(z) < 1e3)
                    pts.Add(new Vector3d(x, y, z));
            }
            return pts;
        }

        [Fact]
        public void RepeatedPoints_MadeToCollide_StopAtTheLimit_WithTheSameResult()
        {
            for (int seed = 0; seed < 4; ++seed) {
                var r = new Random(seed);
                List<Vector3d> pts = Colliding(1000, r);
                var once = new ConvexHull3(pts.ToArray());
                Assert.True(once.Compute());
                pts.AddRange(pts.ToArray());
                for (int i = pts.Count - 1; i > 0; --i) {
                    int j = r.Next(i + 1);
                    Vector3d t = pts[i]; pts[i] = pts[j]; pts[j] = t;
                }
                var mesh = new DMesh3();
                foreach (Vector3d p in pts)
                    mesh.AppendVertex(p);
                for (int i = pts.Count - 1; i >= 2; i -= 3)
                    mesh.AppendTriangle(i, i - 1, i - 2);
                mesh.AppendTriangle(0, 1, 2);
                foreach (ConvexHull3 twice in new[] { new ConvexHull3(pts), new ConvexHull3(mesh) }) {
                    Assert.True(twice.Compute());
                    // the limit was reached: repeated points that stayed cost tests
                    Assert.True(twice.Orient3dCalls > once.Orient3dCalls, twice.Orient3dCalls + " tests, once " + once.Orient3dCalls);
                    Assert.Equal(once.HullVertices, twice.HullVertices);
                    Assert.Equal(once.HullTriangles, twice.HullTriangles);
                    Assert.Equal(twice.HullVertices.Select(v => pts.IndexOf(v)), twice.HullVertexIndices);
                }
            }
        }

        [Fact]
        public void PointsMadeToCollide_ThePointAtTheLimit_Stays()
        {
            // without repeats point k takes k steps, so the limit of 1,024 + 16 * 1,000 is reached at point 184
            List<Vector3d> pts = Colliding(1000, new Random(5));
            var hull = new ConvexHull3(pts.ToArray());
            Assert.True(hull.Compute());
            foreach (int corner in hull.HullVertexIndices)
                for (int at = 182; at <= 186; ++at) {
                    Vector3d[] moved = pts.ToArray();
                    moved[at] = pts[corner];
                    moved[corner] = pts[at];
                    var again = new ConvexHull3(moved);
                    Assert.True(again.Compute());
                    Assert.Equal(hull.HullVertices, again.HullVertices);
                    Assert.Equal(hull.HullVertices.Select(v => Array.IndexOf(moved, v)), again.HullVertexIndices);
                }
        }

        [Fact]
        public void RepeatedPoints_OnTallGrids_DoNotReachTheLimit()
        {
            // whole numbers have only high bits set, so a table place that ignores high bits of a coordinate puts each column on one place
            for (int axis = 0; axis < 3; ++axis) {
                var pts = new List<Vector3d>();
                for (int i = 0; i < 4 * 4 * 512; ++i) {
                    var p = Vector3d.Zero;
                    p[axis] = i / 16;
                    p[(axis + 1) % 3] = i % 4;
                    p[(axis + 2) % 3] = i / 4 % 4;
                    pts.Add(p);
                }
                var once = new ConvexHull3(pts.ToArray()) { BuildMesh = false };
                Assert.True(once.Compute());
                pts.AddRange(pts.ToArray());
                var twice = new ConvexHull3(pts) { BuildMesh = false };
                Assert.True(twice.Compute());
                Assert.Equal(once.Orient3dCalls, twice.Orient3dCalls);
            }
        }
    }
}
