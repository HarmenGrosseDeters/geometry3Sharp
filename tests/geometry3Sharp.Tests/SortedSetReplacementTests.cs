using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The priority queues and ordered sets that were SortedSets (RemeshSizing.CurvatureLengths, MeshDiscCut, MeshGeodesicPath,
    /// QuadRemesher.SurfaceVector, the dirty/revert sets of Remesher) are binary heaps and bit arrays that pop and iterate in the
    /// same order, so every result stays bit for bit the same. The pinned values were recorded with the SortedSet implementations
    /// (master 3aa99c5 plus the heap of #2549); the inputs are built with PortableMath so they are the same bits on every runtime.
    /// </summary>
    public class SortedSetReplacementTests
    {
        // ------------------------------------------------------------------ IdBitSet

        [Fact]
        public void IdBitSet_MatchesSortedSet_AddContainsClearEnumerate()
        {
            for (int seed = 0; seed < 30; ++seed) {
                var rng = new Random(seed);
                int bound = 1 + rng.Next(400);
                var bits = new IdBitSet(rng.Next(2) == 0 ? bound : 1);      // also grows past its bound
                var set = new SortedSet<int>();
                for (int step = 0; step < 400; ++step) {
                    int op = rng.Next(12);
                    if (op == 0) { bits.Clear(); set.Clear(); }
                    else if (op < 3) {
                        int id = rng.Next(bound);
                        Assert.Equal(set.Contains(id), bits.Contains(id));
                    } else {
                        int id = rng.Next(bound);
                        Assert.Equal(set.Add(id), bits.Add(id));
                    }
                    Assert.Equal(set.Count, bits.Count);
                    if (step % 37 == 0) {
                        var seen = new List<int>();
                        foreach (int id in bits) seen.Add(id);
                        Assert.Equal(new List<int>(set), seen);
                        Assert.Equal(new List<int>(set).ToArray(), bits.ToArray());
                    }
                }
            }
        }

        [Fact]
        public void IdBitSet_EdgeCases()
        {
            var s = new IdBitSet(0);
            Assert.Equal(0, s.Count);
            foreach (int id in s) Assert.Fail("empty");
            Assert.False(s.Contains(-1));
            Assert.Throws<ArgumentOutOfRangeException>(() => s.Add(-1));
            foreach (int id in new[] { 0, 63, 64, 65, 127, 128, 1000 }) Assert.True(s.Add(id));
            Assert.False(s.Add(64));
            Assert.Equal(new[] { 0, 63, 64, 65, 127, 128, 1000 }, s.ToArray());
            s.Clear();
            Assert.Equal(0, s.Count);
            Assert.False(s.Contains(64));
            Assert.Empty(s.ToArray());
            s.Add(129);
            Assert.Equal(new[] { 129 }, s.ToArray());
        }

        // ------------------------------------------------------------------ inputs and hashes

        static ulong H(ulong h, ulong x) { return (h ^ x) * 1099511628211UL; }
        static ulong Seed() { return 14695981039346656037UL; }
        static ulong Bits(double d) { return (ulong)BitConverter.DoubleToInt64Bits(d); }

        static ulong HashMesh(DMesh3 m)
        {
            ulong h = H(Seed(), (ulong)m.VertexCount);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                h = H(H(H(h, Bits(p.x)), Bits(p.y)), Bits(p.z));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tri = m.GetTriangle(t);
                h = H(H(H(h, (ulong)(uint)tri.a), (ulong)(uint)tri.b), (ulong)(uint)tri.c);
            }
            return h;
        }

        static DMesh3 PortableTorus(double R, double r, int nu, int nv)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    double u = 2 * Math.PI * ((double)i / nu), v = 2 * Math.PI * ((double)j / nv);
                    mesh.AppendVertex(new Vector3d((R + r * PortableMath.Cos(v)) * PortableMath.Cos(u), (R + r * PortableMath.Cos(v)) * PortableMath.Sin(u), r * PortableMath.Sin(v)));
                }
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    int i1 = (i + 1) % nu, j1 = (j + 1) % nv;
                    int a = i * nv + j, b = i1 * nv + j, c = i1 * nv + j1, d = i * nv + j1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            return mesh;
        }

        // an open n x n grid with a smooth bump (curvature varies; the regular spacing gives many equal edge lengths = ties)
        static DMesh3 BumpyGrid(int n, double height)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    double x = (double)i / (n - 1), y = (double)j / (n - 1);
                    double z = height * PortableMath.Sin(3 * x) * PortableMath.Cos(2 * y) + 0.5 * height * x * x * y;
                    m.AppendVertex(new Vector3d(x, y, z));
                }
            for (int j = 0; j + 1 < n; ++j)
                for (int i = 0; i + 1 < n; ++i) {
                    int a = j * n + i, b = a + 1, c = a + n + 1, d = a + n;
                    if (((i + j) & 1) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            return m;
        }

        // a capped cylinder (slices x rings on the side, a fan on each cap)
        static DMesh3 PortableCylinder(int slices, int rings)
        {
            var m = new DMesh3();
            for (int k = 0; k <= rings; ++k)
                for (int i = 0; i < slices; ++i) {
                    double a = 2 * Math.PI * ((double)i / slices);
                    m.AppendVertex(new Vector3d(0.5 * PortableMath.Cos(a), 0.5 * PortableMath.Sin(a), (double)k / rings));
                }
            int cb = m.AppendVertex(new Vector3d(0, 0, 0)), ct = m.AppendVertex(new Vector3d(0, 0, 1));
            for (int k = 0; k < rings; ++k)
                for (int i = 0; i < slices; ++i) {
                    int i1 = (i + 1) % slices;
                    int a = k * slices + i, b = k * slices + i1, c = (k + 1) * slices + i1, d = (k + 1) * slices + i;
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                }
            for (int i = 0; i < slices; ++i) {
                int i1 = (i + 1) % slices;
                m.AppendTriangle(cb, i1, i);
                m.AppendTriangle(ct, rings * slices + i, rings * slices + i1);
            }
            return m;
        }

        // ------------------------------------------------------------------ RemeshSizing.CurvatureLengths

        static ulong HashLengths(DMesh3 m, double dev, double gradation, double minEdge = 1e-3)
        {
            double[] L = RemeshSizing.CurvatureLengths(m, dev, minEdge, gradation, RemeshSizing.DefaultCreaseAngleDegrees, RemeshSizing.DefaultSmoothingRounds);
            ulong h = H(Seed(), (ulong)L.Length);
            foreach (double d in L) h = H(h, Bits(d));
            return h;
        }

        [Fact]
        public void CurvatureLengths_UnchangedFromSortedSetImplementation()
        {
            Assert.Equal(5654263330580488504UL, HashLengths(BumpyGrid(30, 0.3), 0.002, 0.3));
            Assert.Equal(15790068881410067962UL, HashLengths(BumpyGrid(30, 0.3), 0.002, 1.5));
            Assert.Equal(13914667541209191702UL, HashLengths(PortableTorus(2, 0.7, 40, 16), 0.01, 0.3));
            Assert.Equal(1226003456880507945UL, HashLengths(PortableTorus(3, 0.4, 32, 14), 0.05, 5));
        }

        // ------------------------------------------------------------------ MeshDiscCut

        static ulong HashCut(DMesh3 m, double feature, int[] required = null)
        {
            var cut = new MeshDiscCut(m) { FeatureWeight = feature, RequiredVertices = required };
            Assert.True(cut.Compute());
            ulong h = HashMesh(cut.CutMesh);
            h = H(h, Bits(cut.SeamLength));
            foreach (Index2i e in cut.SeamEdges) h = H(H(h, (ulong)(uint)e.a), (ulong)(uint)e.b);
            h = H(h, (ulong)(uint)cut.Genus);
            return h;
        }

        [Fact]
        public void DiscCut_UnchangedFromSortedSetImplementation()
        {
            Assert.Equal(16688102296654203279UL, HashCut(PortableTorus(2, 0.7, 24, 12), 0));
            Assert.Equal(3297770721348493936UL, HashCut(PortableTorus(2, 0.7, 24, 12), 2));
            Assert.Equal(14250434678209351179UL, HashCut(PortableCylinder(12, 6), 0));
            Assert.Equal(5215511607622443678UL, HashCut(PortableTorus(2, 0.7, 20, 10), 0, new[] { 0, 57, 130 }));
            Assert.Equal(18435771065522037282UL, HashCut(BumpyGrid(12, 0.2), 0));
        }

        // ------------------------------------------------------------------ MeshGeodesicPath

        static ulong HashPath(DMesh3 m, int[] waypoints, bool closed, int maxIterations = 0)
        {
            var gp = new MeshGeodesicPath(m) { MaxIterations = maxIterations };
            var status = gp.ComputeThrough(waypoints, closed);
            ulong h = H(Seed(), (ulong)status);
            h = H(h, Bits(gp.Length)); h = H(h, Bits(gp.InitialLength));
            h = H(h, (ulong)(uint)gp.Iterations); h = H(h, (ulong)(uint)gp.Flips);
            foreach (int v in gp.PathVertices) h = H(h, (ulong)(uint)v);
            foreach (Vector3d p in gp.Path) h = H(H(H(h, Bits(p.x)), Bits(p.y)), Bits(p.z));
            return h;
        }

        [Fact]
        public void GeodesicPath_UnchangedFromSortedSetImplementation()
        {
            DMesh3 grid = BumpyGrid(14, 0.3), torus = PortableTorus(2, 0.7, 24, 12);
            Assert.Equal(2641564430914931113UL, HashPath(grid, new[] { 0, 14 * 14 - 1 }, false));
            Assert.Equal(17086619544987138568UL, HashPath(grid, new[] { 3, 100, 14 * 14 - 5, 40 }, false));
            Assert.Equal(18169312998376942567UL, HashPath(torus, new[] { 0, 150 }, false));
            Assert.Equal(16672432855352628867UL, HashPath(torus, new[] { 5, 70, 200, 11 }, true));
            Assert.Equal(467118891106448807UL, HashPath(torus, new[] { 7, 7 }, false));
        }

        [Fact]
        public void GeodesicPath_ReuseOfOneInstance_GivesTheSameResults()
        {
            DMesh3 torus = PortableTorus(2, 0.7, 24, 12);
            var gp = new MeshGeodesicPath(torus);
            gp.ComputeThrough(new[] { 0, 150 }, false);
            ulong first = PathHash(gp);
            // other legs in between (the scratch arrays are stamped, not cleared): then the first again
            gp.ComputeThrough(new[] { 5, 70, 200, 11 }, true);
            gp.ComputeThrough(new[] { 100, 3 }, false);
            gp.ComputeThrough(new[] { 0, 150 }, false);
            Assert.Equal(first, PathHash(gp));
            Assert.Equal(HashPath(torus, new[] { 0, 150 }, false), HashPath(torus, new[] { 0, 150 }, false));
        }

        static ulong PathHash(MeshGeodesicPath gp)
        {
            ulong h = H(Seed(), Bits(gp.Length));
            foreach (int v in gp.PathVertices) h = H(h, (ulong)(uint)v);
            return h;
        }

        // ------------------------------------------------------------------ QuadRemesher.SurfaceVector

        static ulong HashSurfaceVector(DMesh3 m, int tp, Vector3d p, Vector3d q, int maxTris)
        {
            var tree = new DMeshAABBTree3(m, true);
            Vector2d v = QuadRemesher.SurfaceVector(m, tree, tp, p, q, maxTris);
            return H(H(Seed(), Bits(v.x)), Bits(v.y));
        }

        [Fact]
        public void SurfaceVector_UnchangedFromSortedSetImplementation()
        {
            DMesh3 grid = BumpyGrid(20, 0.3);
            var tree = new DMeshAABBTree3(grid, true);
            var p = new Vector3d(0.12, 0.2, 0); p.z = grid.GetVertex(2 * 20 + 2).z;
            ulong h = Seed();
            foreach (var (a, b) in new[] { (new Vector3d(0.1, 0.1, 0.0), new Vector3d(0.5, 0.3, 0.1)), (new Vector3d(0.9, 0.1, 0.0), new Vector3d(0.1, 0.9, 0.0)), (new Vector3d(0.3, 0.3, 0.0), new Vector3d(0.3, 0.3, 0.0)) }) {
                int tp = tree.FindNearestTriangle(a);
                h = H(h, HashSurfaceVector(grid, tp, a, b, 24));
                h = H(h, HashSurfaceVector(grid, tp, a, b, 100));
            }
            Assert.Equal(3170045932089644799UL, h);
            // too far for the expansion bound: NaN
            DMesh3 big = BumpyGrid(60, 0.3);
            var bt = new DMeshAABBTree3(big, true);
            var far0 = new Vector3d(0.01, 0.01, 0); var far1 = new Vector3d(0.99, 0.99, 0);
            Assert.True(double.IsNaN(QuadRemesher.SurfaceVector(big, bt, bt.FindNearestTriangle(far0), far0, far1, 1000).x));
        }


        // ------------------------------------------------------------------ tie-sensitive fixtures
        // flat grids with coordinates i / 2^k: many exactly equal distances, so the pop order among equal keys (by id) decides the tree
        // (the parent edge of a cut, the predecessor of a path, the triangle chain of a surface vector). The sizing field is
        // order-independent (its values are minima), so it has no tie fixture.

        [Fact]
        public void Ties_DiscCut_FlatGrid()
        {
            Assert.Equal(11172268705234358720UL, HashCut(BumpyGrid(9, 0), 0));
            Assert.Equal(17803474192250387984UL, HashCut(BumpyGrid(17, 0), 0));
        }

        [Fact]
        public void Ties_GeodesicPath_FlatGrid()
        {
            DMesh3 g = BumpyGrid(9, 0);
            Assert.Equal(30776511122904383UL, HashPath(g, new[] { 0, 80 }, false));
            Assert.Equal(11421913623889325363UL, HashPath(g, new[] { 4, 76 }, false));
            Assert.Equal(5599735438999774665UL, HashPath(g, new[] { 9, 71, 40 }, true));
        }

        static DMesh3 FlatGrid(int n)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(i / (double)(n - 1), j / (double)(n - 1), 0));
            for (int j = 0; j + 1 < n; ++j)
                for (int i = 0; i + 1 < n; ++i) {
                    int a = j * n + i, b = a + 1, c = a + n + 1, d = a + n;
                    if (((i + j) & 1) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); } else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            return m;
        }

        [Fact]
        public void Ties_SurfaceVector_FlatGrid()
        {
            DMesh3 g = FlatGrid(9);
            var tree = new DMeshAABBTree3(g, true);
            var p = new Vector3d(0.5, 0.5, 0);
            int tp = tree.FindNearestTriangle(p);
            ulong h = Seed();
            foreach (int t in new[] { 0, 5, 20, 33, 47, 60, 90, 127 }) {
                Vector3d q = g.GetTriCentroid(t);
                h = H(h, HashSurfaceVector(g, tp, p, q, 100));
            }
            Assert.Equal(16848285968406807869UL, h);
        }

        /// <summary>
        /// near SurfaceMaxExpanded (400): the search for these triangles finishes within the cap only if the stale duplicate entries
        /// of finished triangles are not counted as expansions (without the done check they are, and the result is NaN)
        /// </summary>
        [Fact]
        public void SurfaceVector_StaleDuplicates_DoNotCountAgainstTheExpansionCap()
        {
            DMesh3 g = FlatGrid(21);
            var tree = new DMeshAABBTree3(g, true);
            var p = new Vector3d(0.52, 0.5, 0);
            int tp = tree.FindNearestTriangle(p);
            ulong h = Seed();
            foreach (int t in new[] { 61, 97, 98 }) {
                Vector3d q = g.GetTriCentroid(t);
                Vector2d v = QuadRemesher.SurfaceVector(g, tree, tp, p, q, 1000);
                Assert.False(double.IsNaN(v.x), "triangle " + t);
                h = H(H(h, Bits(v.x)), Bits(v.y));
            }
            Assert.Equal(10945629779370465170UL, h);
        }

        [Fact]
        public void GeodesicPath_EpochOverflow_RestartsTheStamps()
        {
            DMesh3 torus = PortableTorus(2, 0.7, 24, 12);
            int[][] queries = { new[] { 0, 150 }, new[] { 100, 3 }, new[] { 150, 13 } };
            ulong[] expected = new ulong[queries.Length];
            for (int q = 0; q < queries.Length; ++q) {
                var fresh = new MeshGeodesicPath(torus) { MaxIterations = 1 };
                fresh.ComputeThrough(queries[q], false);
                expected[q] = PathHash(fresh);
            }
            var gp = new MeshGeodesicPath(torus) { MaxIterations = 1 };   // one shortening step: the Dijkstra path is not masked by the flip-out
            gp.ComputeThrough(queries[0], false);                    // leaves stamps behind
            gp.ScratchEpoch = int.MaxValue - 1;                      // the very next leg wraps, with the stamps of the first leg (epoch 1) still in place
            for (int k = 0; k < 9; ++k) {
                int q = (k + 2) % queries.Length;     // the wrap leg is the one that ends next to the first source: stale distances there are short
                gp.ComputeThrough(queries[q], false);
                Assert.Equal(expected[q], PathHash(gp));
            }
            Assert.True(gp.ScratchEpoch < 100);
        }

        // a closed box (every side n x n squares, coordinates k / n: many equal distances); the corners are the vertices of largest defect
        static DMesh3 PortableBox(int n)
        {
            var m = new DMesh3();
            var map = new Dictionary<(int, int, int), int>();
            int V(int x, int y, int z) { int id; if (!map.TryGetValue((x, y, z), out id)) { id = m.AppendVertex(new Vector3d((double)x / n, (double)y / n, (double)z / n)); map[(x, y, z)] = id; } return id; }
            void Quad(int a, int b, int c, int d, bool flip) { if (flip) { m.AppendTriangle(a, c, b); m.AppendTriangle(a, d, c); } else { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); } }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    Quad(V(i, j, 0), V(i, j + 1, 0), V(i + 1, j + 1, 0), V(i + 1, j, 0), false);
                    Quad(V(i, j, n), V(i + 1, j, n), V(i + 1, j + 1, n), V(i, j + 1, n), false);
                    Quad(V(i, 0, j), V(i + 1, 0, j), V(i + 1, 0, j + 1), V(i, 0, j + 1), false);
                    Quad(V(i, n, j), V(i, n, j + 1), V(i + 1, n, j + 1), V(i + 1, n, j), false);
                    Quad(V(0, i, j), V(0, i, j + 1), V(0, i + 1, j + 1), V(0, i + 1, j), false);
                    Quad(V(n, i, j), V(n, i + 1, j), V(n, i + 1, j + 1), V(n, i, j + 1), false);
                }
            return m;
        }

        [Fact]
        public void Ties_Box_DiscCut()
        {
            ulong h = Seed();
            h = H(h, HashCut(PortableBox(3), 0));
            h = H(h, HashCut(PortableBox(4), 0));
            h = H(h, HashCut(PortableBox(5), 1));
            Assert.Equal(8058381005281370190UL, h);
        }

        [Fact]
        public void Ties_Box_GeodesicPath()
        {
            DMesh3 b = PortableBox(4);
            ulong h = Seed();
            int nv = b.MaxVertexID;
            for (int u = 0; u < nv; u += 7)
                for (int v = u + 5; v < nv; v += 11) { h = H(h, HashPath(b, new[] { u, v }, false)); h = H(h, HashPath(b, new[] { u, v }, false, 1)); }
            Assert.Equal(13324461979289117976UL, h);
        }

        // ------------------------------------------------------------------ Remesher dirty / revert sets

        static ulong HashRemesh(bool safePreset, double band, bool parallel, out int deviationRejected, out int intersectionsRejected)
        {
            DMesh3 m = PortableCylinder(24, 6);
            // (the old order: the hashes are from before the sets were replaced)
            var r = new Remesher(m) { SeparateSweeps = false, KeepNarrowGaps = false, MinTriangleQuality = 0, SmoothSpeedT = 0.5, EnableParallelSmooth = parallel, EnableParallelProjection = parallel, MaxDeviation = band };
            if (safePreset) r.ApplySafePreset(); else r.PreventSelfIntersections = true;
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(0.12);
            for (int k = 0; k < 6; ++k) r.BasicRemeshPass();
            deviationRejected = r.DeviationRejected; intersectionsRejected = r.SelfIntersectionsRejected;
            return HashMesh(m);
        }

        [Fact]
        public void RemesherBandAndIntersectionReverts_UnchangedFromSortedSetImplementation()
        {
            int dev, inter;
            ulong a = HashRemesh(false, 2e-3, false, out dev, out inter);
            Assert.True(dev > 0, "the band reverts moves");
            Assert.Equal(18174850295478322952UL, a);
            ulong b = HashRemesh(true, 1e-3, false, out dev, out inter);
            Assert.True(dev > 0);
            Assert.Equal(319517142860030838UL, b);
            // the parallel first rounds give the same
            Assert.Equal(a, HashRemesh(false, 2e-3, true, out dev, out inter));
            Assert.Equal(b, HashRemesh(true, 1e-3, true, out dev, out inter));
        }

        // two plates close to each other, bulging towards each other: the buffered moves make triangles intersect and are reverted
        static DMesh3 TwoPlates(double gap, double bulge)
        {
            DMesh3 a = BumpyGrid(12, 0);
            var m = new DMesh3();
            foreach (int v in a.VertexIndices()) { Vector3d p = a.GetVertex(v); m.AppendVertex(new Vector3d(p.x, p.y, bulge * PortableMath.Sin(3.1 * p.x) * PortableMath.Sin(3.1 * p.y))); }
            foreach (int v in a.VertexIndices()) { Vector3d p = a.GetVertex(v); m.AppendVertex(new Vector3d(p.x, p.y, gap - bulge * PortableMath.Sin(3.1 * p.x) * PortableMath.Sin(3.1 * p.y))); }
            int off = a.VertexCount;
            foreach (int t in a.TriangleIndices()) { Index3i x = a.GetTriangle(t); m.AppendTriangle(x.a, x.b, x.c); }
            foreach (int t in a.TriangleIndices()) { Index3i x = a.GetTriangle(t); m.AppendTriangle(x.a + off, x.c + off, x.b + off); }
            return m;
        }

        static ulong HashPlates(double band, bool parallel, out int intersectionsRejected, out int deviationRejected)
        {
            DMesh3 m = TwoPlates(0.05, 0.06);
            var r = new Remesher(m) { SeparateSweeps = false, KeepNarrowGaps = false, KeepOpenBorders = false, MinTriangleQuality = 0, SmoothSpeedT = 1.0, PreventSelfIntersections = true, MaxDeviation = band, EnableParallelSmooth = parallel, EnableParallelProjection = parallel };
            r.SetTargetEdgeLength(0.08);
            for (int k = 0; k < 6; ++k) r.BasicRemeshPass();
            intersectionsRejected = r.SelfIntersectionsRejected; deviationRejected = r.DeviationRejected;
            return HashMesh(m);
        }

        [Fact]
        public void RemesherIntersectionReverts_TwoPlates_UnchangedFromSortedSetImplementation()
        {
            int inter, dev;
            ulong a = HashPlates(0, false, out inter, out dev);
            Assert.True(inter > 100, "intersecting moves are reverted");
            Assert.Equal(3578576501170721919UL, a);
            Assert.Equal(a, HashPlates(0, true, out inter, out dev));
            ulong b = HashPlates(0.01, false, out inter, out dev);
            Assert.True(inter > 0 && dev > 0);
            Assert.Equal(14121248203911682728UL, b);
            Assert.Equal(b, HashPlates(0.01, true, out inter, out dev));
        }
    }
}
