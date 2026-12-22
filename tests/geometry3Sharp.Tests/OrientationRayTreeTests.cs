using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2359: the ray tree of MeshRepairOrientation.ComputeStatistics that holds long oblique triangles as several boxes. It must give the hits of the plain tree
    /// (and of a brute force search) bit for bit, ties included, and the solver the same orientation with it on, off and automatic.
    /// </summary>
    public class OrientationRayTreeTests
    {
        const int Around = 60, Along = 30;

        // closed tube (radius r, length 100, long thin strips: 60 around, 30 along) with two cap fans, optionally rotated off the axes (the long strips then have big boxes), optionally reversed
        static DMesh3 Tube(double radius, bool rotated, bool reversed, double offset = 0)
        {
            var mesh = new DMesh3(true, false, false, false);
            Quaterniond rot = rotated ? new Quaterniond(new Vector3d(1, 2, 3).Normalized, 40.0) : Quaterniond.Identity;
            Func<Vector3d, Vector3d> place = p => rot * p + new Vector3d(offset, 0, 0);
            var ring = new int[Along + 1][];
            for (int j = 0; j <= Along; ++j) {
                ring[j] = new int[Around];
                for (int i = 0; i < Around; ++i) {
                    double a = 2 * Math.PI * (i + (j % 2) * 0.37) / Around;
                    ring[j][i] = mesh.AppendVertex(place(new Vector3d(100.0 * j / Along, radius * Math.Cos(a), radius * Math.Sin(a))));
                }
            }
            int c0 = mesh.AppendVertex(place(new Vector3d(0, 0, 0))), c1 = mesh.AppendVertex(place(new Vector3d(100, 0, 0)));
            Action<int, int, int> add = (x, y, z) => { if (reversed) mesh.AppendTriangle(x, z, y); else mesh.AppendTriangle(x, y, z); };
            for (int j = 0; j < Along; ++j)
                for (int i = 0; i < Around; ++i) {
                    int i1 = (i + 1) % Around;
                    add(ring[j][i], ring[j + 1][i], ring[j][i1]);
                    add(ring[j][i1], ring[j + 1][i], ring[j + 1][i1]);
                }
            for (int i = 0; i < Around; ++i) {
                int i1 = (i + 1) % Around;
                add(c0, ring[0][i], ring[0][i1]);
                add(c1, ring[Along][i1], ring[Along][i]);
            }
            return mesh;
        }

        static DMesh3 Both(DMesh3 a, DMesh3 b)
        {
            var all = new DMesh3(a);
            MeshEditor.Append(all, b);
            return all;
        }

        static int[] Tris(DMesh3 m) { return m.TriangleIndices().ToArray(); }

        // brute force: the smallest ray parameter, ties to the lowest position
        static int Brute(DMesh3 mesh, int[] order, Ray3d ray)
        {
            Vector3d ld = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            double nearest = double.MaxValue; int best = -1;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            for (int pos = 0; pos < order.Length; ++pos) {
                mesh.GetTriVertices(order[pos], ref a, ref b, ref c);
                if (IntrRay3Triangle3.Intersects(ref ray, ref ld, ref a, ref b, ref c, out double t) && (t < nearest || (t == nearest && pos < best))) { nearest = t; best = pos; }
            }
            return best;
        }

        static List<Ray3d> Rays(DMesh3 mesh, int count)
        {
            var rnd = new Random(7);
            var rays = new List<Ray3d>();
            AxisAlignedBox3d box = mesh.CachedBounds;
            double dist = 2 * box.DiagonalLength;
            int[] tris = Tris(mesh);
            for (int k = 0; k < count; ++k) {
                int t = tris[rnd.Next(tris.Length)];
                Index3i tri = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                Vector3d target;
                switch (k % 4) {
                    case 0: target = (a + b + c) / 3; break;            // through the interior
                    case 1: target = a; break;                          // through a vertex (shared by many triangles)
                    case 2: target = 0.5 * (a + b); break;              // through an edge (shared by two)
                    default: target = a + rnd.NextDouble() * (b - a) + rnd.NextDouble() * 0.3 * (c - a); break;
                }
                Vector3d dir = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                if (dir.LengthSquared < 1e-3) dir = Vector3d.AxisY;
                dir.Normalize();
                if (k % 8 >= 4) { mesh.GetTriInfo(t, out Vector3d n, out double ar, out Vector3d ce); if (n.IsFinite) dir = -n; }   // along the normal, as the solver casts
                rays.Add(new Ray3d(target - dist * dir, dir));
            }
            return rays;
        }

        // two tubes, a coplanar copy of some triangles of the first (same positions, own vertices): hits at exactly the same distance
        static DMesh3 WithCopies(DMesh3 mesh)
        {
            var m = new DMesh3(mesh);
            int n = mesh.MaxTriangleID;
            for (int t = 0; t < n; t += 37) {
                Index3i tri = mesh.GetTriangle(t);
                m.AppendTriangle(m.AppendVertex(mesh.GetVertex(tri.a)), m.AppendVertex(mesh.GetVertex(tri.b)), m.AppendVertex(mesh.GetVertex(tri.c)));
            }
            return m;
        }

        [Fact]
        public void Fixture_RotatedTubeIsWorthwhile_AxisAlignedTubeIsNot()
        {
            DMesh3 rotated = Tube(1, true, false), straight = Tube(1, false, false);
            Assert.True(OrientationRayTree.Worthwhile(rotated, Tris(rotated)));
            Assert.False(OrientationRayTree.Worthwhile(straight, Tris(straight)));
            var tree = new OrientationRayTree(rotated, Tris(rotated));
            Assert.True(tree.SplitTriangles > 100 && tree.EntryCount > rotated.TriangleCount);
        }

        // every triangle is long: the pieces would take 24 entries per triangle, 4 GB for 700,000 (#3184 review)
        [Fact]
        public void EntryCount_HasABudget_WhereEveryTriangleIsLong()
        {
            const int around = 300, along = 10;
            var mesh = new DMesh3();
            var rot = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 40.0);
            for (int j = 0; j <= along; ++j)
                for (int i = 0; i < around; ++i) { double a = 2 * Math.PI * i / around; mesh.AppendVertex(rot * new Vector3d(4 * j, Math.Cos(a), Math.Sin(a))); }
            for (int j = 0; j < along; ++j)
                for (int i = 0; i < around; ++i) {
                    int p = j * around + i, q = j * around + (i + 1) % around;
                    mesh.AppendTriangle(p, p + around, q); mesh.AppendTriangle(q, p + around, q + around);
                }
            int far = mesh.AppendVertex(new Vector3d(double.NaN, 0, 0));
            mesh.AppendTriangle(far, 0, 1);      // (not in the tree)
            int[] order = Tris(mesh);
            var tree = new OrientationRayTree(mesh, order);
            Assert.True(tree.SplitTriangles > 0.95 * mesh.TriangleCount, "split " + tree.SplitTriangles);
            Assert.True(tree.EntryCount <= (1 + OrientationRayTree.MaxExtraPerTriangle) * mesh.TriangleCount, "entries " + tree.EntryCount);
            Assert.True(tree.EntryCount > 0.8 * (1 + OrientationRayTree.MaxExtraPerTriangle) * mesh.TriangleCount, "the budget is used: " + tree.EntryCount);
            int hits = 0;
            mesh.RemoveTriangle(mesh.TriangleCount - 1);
            foreach (Ray3d ray in Rays(mesh, 1000)) {
                int expected = Brute(mesh, order.Take(order.Length - 1).ToArray(), ray);
                Assert.Equal(expected, tree.FindNearestHit(ray));
                if (expected >= 0) hits++;
            }
            Assert.True(hits > 500, "hits " + hits);
        }

        // the pieces are only scaled down beyond the budget: few long triangles keep all of them
        [Fact]
        public void EntryCount_BelowTheBudget_KeepsAllPieces()
        {
            DMesh3 mesh = FatAndSmall(200, 20000);
            var tree = new OrientationRayTree(mesh, Tris(mesh));
            Assert.Equal(200, tree.SplitTriangles);
            Assert.Equal(mesh.TriangleCount + 23 * 200, tree.EntryCount);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FindNearestHit_IsTheBruteForceHit_TiesToTheLowestPosition(bool reorder)
        {
            DMesh3 mesh = WithCopies(Both(Tube(1, true, false), Tube(1.5, true, true, 0.31)));
            int[] order = Tris(mesh);
            if (reorder) order = order.OrderBy(t => (t * 7919) % 1009).ThenBy(t => t).ToArray();      // a component order that is not the id order
            var tree = new OrientationRayTree(mesh, order);
            int hits = 0, ties = 0;
            foreach (Ray3d ray in Rays(mesh, 4000)) {
                int expected = Brute(mesh, order, ray);
                Assert.Equal(expected, tree.FindNearestHit(ray));
                if (expected >= 0) hits++;
                if (expected >= 0 && order[expected] % 37 == 0) ties++;
            }
            Assert.True(hits > 3000);
            Assert.True(ties > 0, "the fixture must have rays through the coplanar copies");
        }

        [Fact]
        public void FindNearestHit_IsTheHitOfThePlainTree()
        {
            DMesh3 mesh = WithCopies(Both(Tube(1, true, false), Tube(1.5, true, true, 0.31)));
            int[] order = Tris(mesh);       // id order: the plain tree's tie rule is the lowest id
            var tree = new OrientationRayTree(mesh, order);
            var plain = new DMeshAABBTree3(mesh, true);
            foreach (Ray3d ray in Rays(mesh, 4000)) {
                int p = plain.FindNearestHitTriangle(ray), q = tree.FindNearestHit(ray);
                Assert.Equal(p, q < 0 ? DMesh3.InvalidID : order[q]);
            }
        }

        [Fact]
        public void FindNearestHit_RaysThroughTheEdgesAndVerticesOfLongRotatedStrips_AreTheBruteForceHit()
        {
            // many rays aimed at the places where a piece box ends: the vertices, edge points and the points of the edges at the slab planes
            DMesh3 mesh = Tube(1, true, false);
            int[] order = Tris(mesh);
            var tree = new OrientationRayTree(mesh, order);
            var rnd = new Random(11);
            double dist = 2 * mesh.CachedBounds.DiagonalLength;
            for (int k = 0; k < 10000; ++k) {
                int t = order[rnd.Next(order.Length)];
                Index3i tri = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                double s = rnd.Next(65) / 64.0;
                Vector3d target = (k % 3 == 0) ? a + s * (b - a) : (k % 3 == 1) ? a + s * (c - a) : b + s * (c - b);
                Vector3d dir = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
                var ray = new Ray3d(target - dist * dir, dir);
                Assert.Equal(Brute(mesh, order, ray), tree.FindNearestHit(ray));
            }
        }

        [Fact]
        public void FindNearestHit_RaysStartingOnACoplanarCopy_TieAtParameterZero_GoToTheLowestPosition()
        {
            DMesh3 mesh = WithCopies(Tube(1, true, false));
            int[] order = Enumerable.Reverse(Tris(mesh)).ToArray();       // the copies (high ids) come first in this order
            var tree = new OrientationRayTree(mesh, order);
            int n = 0;
            for (int t = 0; t < mesh.MaxTriangleID; t += 37) {
                mesh.GetTriInfo(t, out Vector3d normal, out double area, out Vector3d centroid);
                foreach (Vector3d d in new[] { normal, -normal }) {
                    var ray = new Ray3d(centroid, d);
                    Assert.Equal(Brute(mesh, order, ray), tree.FindNearestHit(ray));
                    n++;
                }
            }
            Assert.True(n > 100);
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(1e6)]
        [InlineData(1e12)]
        public void EntryBoxes_ContainEveryPointOfTheirTriangle_AlsoWhenRoundedDifferently(double offset)
        {
            // the padding is a correctness property: the points of a triangle that a ray can hit, computed in other ways than the ones that made the boxes (edge points at the
            // slab planes by a weighted sum, vertices, interior points), lie in the boxes of its entries
            DMesh3 mesh = Tube(1, true, false, offset);
            int[] order = Tris(mesh);
            var tree = new OrientationRayTree(mesh, order, true);
            Assert.True(tree.SplitTriangles > 100);
            var rnd = new Random(3);
            int outside = 0, n = 0;
            for (int pos = 0; pos < order.Length; ++pos) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(order[pos], ref a, ref b, ref c);
                for (int k = 0; k <= 48; ++k) {
                    double s = k / 48.0;
                    foreach (Vector3d p in new[] { a * (1 - s) + b * s, b * (1 - s) + c * s, c * (1 - s) + a * s, a * (1 - s) + c * s, a * (1 - s) + (0.5 * (b + c)) * s }) {
                        n++;
                        if (!tree.EntryBoxesContain(pos, p)) outside++;
                    }
                }
                double u = rnd.NextDouble(), v = rnd.NextDouble() * (1 - u);
                if (!tree.EntryBoxesContain(pos, a + u * (b - a) + v * (c - a))) outside++;
            }
            Assert.True(n > 100000);
            Assert.Equal(0, outside);
        }

        [Fact]
        public void FindNearestHit_TrianglesSpacedByPowersOfTwo_DeepSplits_AreTheBruteForceHit()
        {
            // centres over 100 binary orders of magnitude: the midpoint split would peel one entry per level (depth in the hundreds); the tree falls back to the median split
            var m = new DMesh3(true, false, false, false);
            for (int k = 0; k < 400; ++k) {
                double x = Math.Pow(2, k / 4.0 - 20);
                m.AppendTriangle(m.AppendVertex(new Vector3d(x, 0, 0)), m.AppendVertex(new Vector3d(x * 1.01, 0, 0)), m.AppendVertex(new Vector3d(x, 0.01 * x, 0.02 * x)));
            }
            int[] order = Tris(m);
            var tree = new OrientationRayTree(m, order);
            var rnd = new Random(5);
            int hits = 0;
            for (int k = 0; k < 1000; ++k) {
                int t = order[rnd.Next(order.Length)];
                Index3i tri = m.GetTriangle(t);
                Vector3d target = (m.GetVertex(tri.a) + m.GetVertex(tri.b) + m.GetVertex(tri.c)) / 3;
                Vector3d dir = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
                var ray = new Ray3d(target - 1e32 * dir, dir);
                int e = Brute(m, order, ray);
                Assert.Equal(e, tree.FindNearestHit(ray));
                if (e >= 0) hits++;
            }
            Assert.True(hits > 40);
        }

        [Fact]
        public void FindNearestHit_EmptyAndNonFiniteTriangles()
        {
            DMesh3 mesh = Tube(1, true, false);
            Index3i t0 = mesh.GetTriangle(0);
            mesh.SetVertex(t0.a, new Vector3d(double.NaN, 0, 0));
            int[] order = Tris(mesh);
            var tree = new OrientationRayTree(mesh, order);
            Assert.Equal(-1, tree.FindNearestHit(new Ray3d(new Vector3d(1e4, 1e4, 1e4), Vector3d.AxisX)));
            var none = new OrientationRayTree(mesh, new int[0]);
            Assert.Equal(-1, none.FindNearestHit(new Ray3d(Vector3d.Zero, Vector3d.AxisX)));
            Assert.False(OrientationRayTree.Worthwhile(mesh, new int[0]));
        }

        static DMesh3 Solve(DMesh3 input, bool? split)
        {
            var work = new DMesh3(input);
            var o = new MeshRepairOrientation(work) { SplitLongTriangles = split };
            o.OrientComponents();
            o.SolveGlobalOrientation();
            return work;
        }

        static void AssertSameTriangles(DMesh3 a, DMesh3 b, string what)
        {
            Assert.Equal(a.MaxTriangleID, b.MaxTriangleID);
            for (int t = 0; t < a.MaxTriangleID; ++t)
                Assert.True(a.GetTriangle(t) == b.GetTriangle(t), $"{what}: triangle {t}");
        }

        static double Volume(DMesh3 m, IEnumerable<int> tris)
        {
            double v = 0;
            Vector3d o = m.GetVertex(m.VertexIndices().First());        // (relative to a vertex: the UTM frames would lose the volume to cancellation)
            foreach (int t in tris) { Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero; m.GetTriVertices(t, ref a, ref b, ref c); a -= o; b -= o; c -= o; v += a.Dot(b.Cross(c)) / 6; }
            return v;
        }

        // one inward tube (one component, the tree of the mesh) and two nested tubes of which the inner is reversed (components with trees of their own)
        static DMesh3 Fixture(string kind, Similarity sim)
        {
            DMesh3 m = kind == "single" ? Tube(1, true, false) : Both(Tube(1.5, true, false), Tube(1, true, true));
            return Invariance.Transformed(m, sim);
        }

        [Theory]
        [MemberData(nameof(Names))]
        public void Solver_GivesTheSameOrientationWithTheSplitTreeOnOffAndAutomatic(string name, string kind)
        {
            DMesh3 input = Fixture(kind, Similarity.ByName(name));
            DMesh3 off = Solve(input, false), on = Solve(input, true), auto = Solve(input, null);
            AssertSameTriangles(off, on, $"{name} {kind} on");
            AssertSameTriangles(off, auto, $"{name} {kind} automatic");
            // the fixture asks for a decision: the solver changed something, and the result is what the plain tree gives (checked above); success path: the tube is closed and the volume positive for the outer shell
            int changed = 0;
            for (int t = 0; t < input.MaxTriangleID; ++t) if (input.GetTriangle(t) != on.GetTriangle(t)) changed++;
            Assert.True(changed > 0);
            if (kind == "single") Assert.True(Volume(on, Tris(on)) > 0 && Volume(input, Tris(input)) < 0);
        }

        public static IEnumerable<object[]> Names() => Similarity.All().SelectMany(s => new[] { new object[] { s.Name, "single" }, new object[] { s.Name, "nested" } });

        static DMesh3 FatAndSmall(int fat, int small)
        {
            var m = new DMesh3(true, false, false, false);
            for (int i = 0; i < fat; ++i) {
                double o = 3 * i;       // long oblique sliver: its box is far larger than its area
                m.AppendTriangle(m.AppendVertex(new Vector3d(o, 0, 0)), m.AppendVertex(new Vector3d(o + 100, 100, 100)), m.AppendVertex(new Vector3d(o, 0.01, 0)));
            }
            for (int i = 0; i < small; ++i) {
                double o = 3 * (i % 1000), z = 3 * (i / 1000) + 1000;
                m.AppendTriangle(m.AppendVertex(new Vector3d(o, 5000, z)), m.AppendVertex(new Vector3d(o + 1, 5000, z)), m.AppendVertex(new Vector3d(o, 5001, z)));
            }
            return m;
        }

        [Theory]
        [InlineData(200, 10000, true)]
        [InlineData(199, 10000, false)]       // fewer than 200
        [InlineData(251, 250000, true)]       // just over one per thousand of all the triangles
        [InlineData(250, 250000, false)]      // just under one per thousand
        [InlineData(0, 10000, false)]
        public void Worthwhile_NeedsTwoHundredAndOnePerThousand(int fat, int small, bool expected)
        {
            DMesh3 m = FatAndSmall(fat, small);
            Assert.Equal(expected, OrientationRayTree.Worthwhile(m, Tris(m)));
        }

        [Fact]
        public void Solver_AutomaticRule_UsesTheSplitTreeOnlyWhereWorthwhile()
        {
            DMesh3 rotated = Tube(1, true, false), straight = Tube(1, false, false);
            foreach (var (mesh, split, expected) in new[] { (rotated, (bool?)null, true), (rotated, false, false), (rotated, true, true), (straight, null, false), (straight, true, true) }) {
                var o = new MeshRepairOrientation(new DMesh3(mesh)) { SplitLongTriangles = split };
                o.OrientComponents();
                o.ComputeStatistics();
                Assert.Equal(expected, o.rayTreeComponents > 0);
            }
        }

        [Fact]
        public void Solver_ReuseOnOneInstance_GivesTheResultOfAFreshOne()
        {
            DMesh3 input = Fixture("nested", Similarity.Identity);
            DMesh3 reused = new DMesh3(input);
            var o = new MeshRepairOrientation(reused) { SplitLongTriangles = true };
            o.OrientComponents();
            o.ComputeStatistics();
            o.ComputeStatistics();
            o.SolveGlobalOrientation();
            AssertSameTriangles(Solve(input, true), reused, "reuse");
        }

        [Fact]
        public void Solver_RepeatedRunsOfTheParallelPath_AreIdentical()
        {
            DMesh3 input = Fixture("nested", Similarity.Identity);
            DMesh3 first = Solve(input, true);
            for (int k = 0; k < 3; ++k) AssertSameTriangles(first, Solve(input, true), "run " + k);
        }

        [Fact]
        public void Solver_NonFiniteVertexGivesNoEvidenceAndNoException()
        {
            DMesh3 input = Fixture("single", Similarity.Identity);
            input.SetVertex(input.GetTriangle(5).a, new Vector3d(double.PositiveInfinity, 0, 0));
            AssertSameTriangles(Solve(input, false), Solve(input, true), "non-finite");
        }
    }
}
