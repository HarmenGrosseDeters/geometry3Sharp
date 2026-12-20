using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests triangulation reuse across repeated MeshGeodesicPath queries (issue #2970):
    /// bit-for-bit equality with fresh instances, lazy undo preserving Triangulation after each call,
    /// automatic rebuild on external triangulation/mesh mutations, integer-coordinate flip undo,
    /// determinism across query orders, and invariance over Similarity.All().
    /// </summary>
    public class MeshGeodesicPathReuseTests
    {
        static DMesh3 BumpyGrid(int nx, int ny, double h, int seed, out int[,] ids)
        {
            var rand = new Random(seed);
            var m = new DMesh3();
            ids = new int[nx + 1, ny + 1];
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i) {
                    bool inner = i > 0 && j > 0 && i < nx && j < ny;
                    double dx = inner ? 0.25 * h * (rand.NextDouble() - 0.5) : 0;
                    double dy = inner ? 0.25 * h * (rand.NextDouble() - 0.5) : 0;
                    double x = i * h + dx, y = j * h + dy;
                    double z = 0.8 * h * Math.Sin(0.45 * i) * Math.Cos(0.4 * j) + 0.3 * h * Math.Sin(0.2 * (i + j));
                    ids[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = ids[i, j], b = ids[i + 1, j], c = ids[i + 1, j + 1], d = ids[i, j + 1];
                    if (rand.Next(2) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            return m;
        }

        static DMesh3 ClosedCylinder(int n, int rings, double dz, out int[,] ids)
        {
            var m = new DMesh3();
            ids = new int[n, rings + 1];
            for (int j = 0; j <= rings; ++j)
                for (int i = 0; i < n; ++i) {
                    double th = 2 * Math.PI * i / n;
                    ids[i, j] = m.AppendVertex(new Vector3d(Math.Cos(th), Math.Sin(th), j * dz));
                }
            for (int j = 0; j < rings; ++j)
                for (int i = 0; i < n; ++i) {
                    int i2 = (i + 1) % n;
                    int a = ids[i, j], b = ids[i2, j], c = ids[i2, j + 1], d = ids[i, j + 1];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            return m;
        }

        static void AssertBitEqual(MeshGeodesicPath expected, MeshGeodesicPath actual, string label)
        {
            Assert.Equal(expected.Status, actual.Status);
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.Length), BitConverter.DoubleToInt64Bits(actual.Length));
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.InitialLength), BitConverter.DoubleToInt64Bits(actual.InitialLength));
            Assert.Equal(expected.Iterations, actual.Iterations);
            Assert.Equal(expected.Flips, actual.Flips);
            Assert.True(expected.PathVertices.SequenceEqual(actual.PathVertices), $"{label}: PathVertices differ");
            Assert.Equal(expected.Path.Count, actual.Path.Count);
            for (int i = 0; i < expected.Path.Count; ++i) {
                Assert.True(
                    BitConverter.DoubleToInt64Bits(expected.Path[i].x) == BitConverter.DoubleToInt64Bits(actual.Path[i].x) &&
                    BitConverter.DoubleToInt64Bits(expected.Path[i].y) == BitConverter.DoubleToInt64Bits(actual.Path[i].y) &&
                    BitConverter.DoubleToInt64Bits(expected.Path[i].z) == BitConverter.DoubleToInt64Bits(actual.Path[i].z),
                    $"{label}: Path[{i}] differs bit-for-bit");
            }
        }

        static long[] SnapshotTriangulation(IntrinsicTriangulation T)
        {
            int H = T.HalfedgeCount;
            int N = T.VertexCount;
            var data = new long[4 * H + N];
            int p = 0;
            for (int h = 0; h < H; ++h) {
                data[p++] = T.Tail(h);
                data[p++] = T.Twin(h);
                data[p++] = BitConverter.DoubleToInt64Bits(T.Length(h));
                data[p++] = BitConverter.DoubleToInt64Bits(T.Signpost(h));
            }
            for (int v = 0; v < N; ++v) data[p++] = T.VertexHalfedge(v);
            return data;
        }

        [Fact]
        public void Reuse_Compute_ComputeThrough_Shorten_AreBitIdenticalToFresh()
        {
            var mesh = BumpyGrid(16, 14, 1.0, seed: 42, out var ids);
            var cyl = ClosedCylinder(12, 6, 0.5, out var cids);

            var queries = new List<(string name, Func<MeshGeodesicPath, GeodesicPathStatus> run)> {
                ("open short", g => g.Compute(ids[1, 1], ids[4, 3])),
                ("open diagonal", g => g.Compute(ids[0, 0], ids[16, 14])),
                ("open reverse", g => g.Compute(ids[15, 2], ids[2, 12])),
                ("through open", g => g.ComputeThrough(new[] { ids[1, 2], ids[8, 11], ids[14, 3] }, false)),
                ("through closed", g => g.ComputeThrough(new[] { ids[2, 2], ids[12, 2], ids[7, 12] }, true)),
                ("shorten open", g => g.Shorten(new[] { ids[1, 1], ids[2, 1], ids[3, 1], ids[4, 1], ids[4, 2], ids[4, 3], ids[4, 4] }, false)),
                ("single vertex", g => g.Compute(ids[5, 5], ids[5, 5])),
                ("invalid vertex", g => g.Compute(-1, ids[5, 5])),
                ("after invalid", g => g.Compute(ids[2, 2], ids[14, 12])),
            };

            var reused = new MeshGeodesicPath(mesh);
            IntrinsicTriangulation baseT = null;
            int flipQueries = 0;
            foreach (var (name, run) in queries) {
                var fresh = new MeshGeodesicPath(mesh);
                Assert.Equal(run(fresh), run(reused));
                if (name == "open short") baseT = reused.Triangulation;
                else Assert.Same(baseT, reused.Triangulation);
                if (fresh.Flips > 0) flipQueries++;
                AssertBitEqual(fresh, reused, name);
            }
            Assert.True(flipQueries >= 4, "expected several queries to actually flip edges");

            // Closed cylinder loop reuse (exercises closed Shorten)
            var ring = new int[12];
            for (int i = 0; i < 12; ++i) ring[i] = cids[i, 3];
            var cylReused = new MeshGeodesicPath(cyl);
            var cylFresh1 = new MeshGeodesicPath(cyl);
            Assert.Equal(cylFresh1.Shorten(ring, closed: true), cylReused.Shorten(ring, closed: true));
            var cylT = cylReused.Triangulation;
            AssertBitEqual(cylFresh1, cylReused, "cyl closed");

            var cylFresh2 = new MeshGeodesicPath(cyl);
            Assert.Equal(cylFresh2.Compute(cids[0, 0], cids[5, 6]), cylReused.Compute(cids[0, 0], cids[5, 6]));
            Assert.Same(cylT, cylReused.Triangulation);
            AssertBitEqual(cylFresh2, cylReused, "cyl open after closed");
        }

        [Fact]
        public void Reuse_LeavesPathEdgesInTriangulationAfterCall_AndReversesOnNextCall()
        {
            var mesh = BumpyGrid(14, 12, 1.0, seed: 7, out var ids);
            var g = new MeshGeodesicPath(mesh);
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(ids[1, 1], ids[12, 10]));
            Assert.True(g.Flips > 0);
            var afterFirst = SnapshotTriangulation(g.Triangulation);
            var freshFirst = new MeshGeodesicPath(mesh);
            Assert.Equal(GeodesicPathStatus.Success, freshFirst.Compute(ids[1, 1], ids[12, 10]));
            Assert.Equal(SnapshotTriangulation(freshFirst.Triangulation), afterFirst);

            // Second call undoes first call's flips before running; snapshot after an identical no-flip query must match clean base.
            var clean = new IntrinsicTriangulation(mesh);
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(ids[3, 3], ids[3, 3]));
            Assert.Equal(0, g.Flips);
            Assert.Equal(SnapshotTriangulation(clean), SnapshotTriangulation(g.Triangulation));
        }

        [Fact]
        public void Reuse_Determinism_AcrossReversedAndRepeatedQueryOrders()
        {
            var mesh = BumpyGrid(14, 12, 1.0, seed: 99, out var ids);
            var pairs = new[] {
                (ids[0, 0], ids[13, 11]),
                (ids[2, 10], ids[11, 2]),
                (ids[4, 4], ids[9, 8]),
                (ids[1, 6], ids[12, 6]),
                (ids[6, 0], ids[6, 12]),
            };

            var gFwd = new MeshGeodesicPath(mesh);
            var fwd = new Dictionary<(int, int), (GeodesicPathStatus st, long len, int iter, int flips, int[] verts)>();
            foreach (var p in pairs) {
                var st = gFwd.Compute(p.Item1, p.Item2);
                fwd[p] = (st, BitConverter.DoubleToInt64Bits(gFwd.Length), gFwd.Iterations, gFwd.Flips, gFwd.PathVertices.ToArray());
            }

            var gRev = new MeshGeodesicPath(mesh);
            foreach (var p in Enumerable.Reverse(pairs)) {
                var st = gRev.Compute(p.Item1, p.Item2);
                var e = fwd[p];
                Assert.Equal(e.st, st);
                Assert.Equal(e.len, BitConverter.DoubleToInt64Bits(gRev.Length));
                Assert.Equal(e.iter, gRev.Iterations);
                Assert.Equal(e.flips, gRev.Flips);
                Assert.Equal(e.verts, gRev.PathVertices.ToArray());
            }
        }

        [Fact]
        public void Reuse_DetectsExternalTriangulationAndMeshMutations_AndRebuilds()
        {
            var mesh = BumpyGrid(12, 10, 1.0, seed: 13, out var ids);
            var g = new MeshGeodesicPath(mesh);
            int a = ids[1, 1], b = ids[10, 8], c = ids[2, 8], d = ids[10, 2];

            // 1. External FlipEdge
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(a, b));
            var t1 = g.Triangulation;
            bool flippedAny = false;
            for (int h = 0; h < t1.HalfedgeCount; ++h) {
                if (t1.Twin(h) >= 0 && t1.FlipEdge(h)) { flippedAny = true; break; }
            }
            Assert.True(flippedAny);
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(c, d));
            Assert.NotSame(t1, g.Triangulation);
            var fresh1 = new MeshGeodesicPath(mesh);
            fresh1.Compute(c, d);
            AssertBitEqual(fresh1, g, "after external FlipEdge");

            // 2. External EnableIntegerCoordinates (on clean 0-flip triangulation)
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(ids[3, 3], ids[3, 3]));
            var t2 = g.Triangulation;
            Assert.True(t2.EnableIntegerCoordinates());
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(a, b));
            Assert.NotSame(t2, g.Triangulation);
            var fresh2 = new MeshGeodesicPath(mesh);
            fresh2.Compute(a, b);
            AssertBitEqual(fresh2, g, "after external EnableIntegerCoordinates");

            // 3. External SplitEdge
            var t3 = g.Triangulation;
            Assert.True(t3.SplitEdge(0, 0.5) >= 0);
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(c, d));
            Assert.NotSame(t3, g.Triangulation);
            var fresh3 = new MeshGeodesicPath(mesh);
            fresh3.Compute(c, d);
            AssertBitEqual(fresh3, g, "after external SplitEdge");

            // 4. External DMesh3 vertex move (ShapeTimestamp changed)
            var t4 = g.Triangulation;
            int mid = ids[6, 5];
            mesh.SetVertex(mid, mesh.GetVertex(mid) + new Vector3d(0, 0, 2.5));
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(a, b));
            Assert.NotSame(t4, g.Triangulation);
            var fresh4 = new MeshGeodesicPath(mesh);
            fresh4.Compute(a, b);
            AssertBitEqual(fresh4, g, "after DMesh3.SetVertex");
        }

        [Fact]
        public void IntrinsicTriangulation_UndoFlips_RestoresExactBitsIncludingIntegerCoordinates()
        {
            var mesh = BumpyGrid(10, 8, 1.0, seed: 23, out _);
            var T = new IntrinsicTriangulation(mesh);
            Assert.True(T.EnableIntegerCoordinates());
            var before = SnapshotTriangulation(T);
            var beforeN = new int[T.HalfedgeCount];
            var beforeR = new int[T.HalfedgeCount];
            for (int h = 0; h < T.HalfedgeCount; ++h) {
                beforeN[h] = T.normal_coordinate(h);
                beforeR[h] = T.roundabout(h);
            }

            T.BeginFlipUndoLog();
            int mark = T.FlipUndoMark;
            Assert.Equal(0, mark);
            int flips = T.FlipToDelaunay();
            Assert.True(flips > 0);
            Assert.True(T.FlipUndoMark == flips);
            Assert.NotEqual(before, SnapshotTriangulation(T));

            T.UndoFlips(mark);
            Assert.Equal(0, T.FlipUndoMark);
            Assert.Equal(before, SnapshotTriangulation(T));
            Assert.True(T.HasIntegerCoordinates);
            for (int h = 0; h < T.HalfedgeCount; ++h) {
                Assert.Equal(beforeN[h], T.normal_coordinate(h));
                Assert.Equal(beforeR[h], T.roundabout(h));
            }
        }

        [Fact]
        public void Reuse_Invariance_OverSimilarityAll()
        {
            var baseMesh = BumpyGrid(12, 10, 1.0, seed: 101, out var ids);
            var q1 = (ids[1, 1], ids[10, 8]);
            var q2 = (ids[2, 8], ids[11, 2]);
            var q3 = (ids[0, 5], ids[12, 5]);

            foreach (Similarity s in Similarity.All()) {
                var m = new DMesh3(baseMesh);
                MeshTransforms.PerVertexTransform(m, s.Apply);

                var reused = new MeshGeodesicPath(m);
                IntrinsicTriangulation t0 = null;
                foreach (var (a, b) in new[] { q1, q2, q3 }) {
                    var fresh = new MeshGeodesicPath(m);
                    var stF = fresh.Compute(a, b);
                    var stR = reused.Compute(a, b);
                    Assert.Equal(stF, stR);
                    if (t0 == null) t0 = reused.Triangulation;
                    else Assert.Same(t0, reused.Triangulation);
                    AssertBitEqual(fresh, reused, $"{s.Name} ({a}->{b})");
                }
            }
        }

        [Fact]
        public void UndoFlips_PartialMark_PreservesChanged_ValidatesMarks_AndBumpsEpoch()
        {
            var mesh = BumpyGrid(10, 8, 1.0, seed: 31, out _);
            var T = new IntrinsicTriangulation(mesh);
            Assert.Throws<InvalidOperationException>(() => T.UndoFlips(0)); // inactive log

            T.BeginFlipUndoLog();
            long e0 = T.MutationEpoch;
            int flipped = 0;
            long[] afterOne = null;
            int markAfterOne = -1;
            for (int h = 0; h < T.HalfedgeCount && flipped < 3; ++h) {
                if (T.Twin(h) < 0 || !T.FlipEdge(h)) continue;
                flipped++;
                if (flipped == 1) {
                    afterOne = SnapshotTriangulation(T);
                    markAfterOne = T.FlipUndoMark;
                }
            }
            Assert.True(flipped >= 2);
            long eBeforeUndo = T.MutationEpoch;
            Assert.True(eBeforeUndo > e0);

            Assert.Throws<InvalidOperationException>(() => T.UndoFlips(-1));
            Assert.Throws<InvalidOperationException>(() => T.UndoFlips(T.FlipUndoMark + 1));

            // Partial undo back to markAfterOne (> 0): changed must stay true (kills S1) and epoch must bump (kills S4)
            T.UndoFlips(markAfterOne);
            Assert.True(T.MutationEpoch > eBeforeUndo);
            Assert.Equal(markAfterOne, T.FlipUndoMark);
            Assert.Equal(afterOne, SnapshotTriangulation(T));
            Assert.False(T.EnableIntegerCoordinates());

            // InvalidateFlipUndoLog clears log and bumps epoch (kills S3)
            long eBeforeInv = T.MutationEpoch;
            T.InvalidateFlipUndoLog();
            Assert.True(T.MutationEpoch > eBeforeInv);
            Assert.Equal(-1, T.FlipUndoMark);
            Assert.False(T.CanUndoFlipsTo(0));
        }

        [Fact]
        public void Reuse_AbandonmentClearsUndoLog_ComputeInOtherIsIsolated_AndNullThrows()
        {
            var mesh = BumpyGrid(12, 10, 1.0, seed: 55, out var ids);
            var g = new MeshGeodesicPath(mesh);
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(ids[1, 1], ids[10, 8]));
            var t1 = g.Triangulation;
            Assert.True(t1.FlipUndoMark >= 0);

            // ComputeIn on a separate triangulation must not corrupt reusableExpectedEpoch (kills S5)
            var otherT = new IntrinsicTriangulation(mesh);
            Assert.Equal(GeodesicPathStatus.Success, g.ComputeIn(otherT, 0, 20, traceOutput: true));
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(ids[2, 8], ids[10, 2]));
            Assert.Same(t1, g.Triangulation);

            // Abandon via DMesh3 mutation must disable flipUndoLog on t1 (Finding #1)
            mesh.SetVertex(ids[6, 5], mesh.GetVertex(ids[6, 5]) + new Vector3d(0, 0, 1.0));
            Assert.Equal(GeodesicPathStatus.Success, g.Compute(ids[1, 1], ids[10, 8]));
            Assert.NotSame(t1, g.Triangulation);
            Assert.Equal(-1, t1.FlipUndoMark);

            // Null input exceptions unchanged
            Assert.Throws<NullReferenceException>(() => g.ComputeThrough(null));
            Assert.Throws<NullReferenceException>(() => g.Shorten(null));
        }
    }
}
