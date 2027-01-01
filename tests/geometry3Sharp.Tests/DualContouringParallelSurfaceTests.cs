using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the parallel surface-building path of DualContouring (MeshOffset #3201):
    /// bit-identity against the serial path across 1, 2, and 4 threads, adversarial schedules,
    /// small block sizes, ambiguous-face / non-manifold / dense / refined fallbacks, built edge cases
    /// (empty, few triangles, UTM, reuse, cancel-and-repeat, worker exceptions), and Similarity.All() invariance.
    /// </summary>
    public class DualContouringParallelSurfaceTests
    {
        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(min, max)) }.Generate().MakeDMesh();
        }

        static DMesh3 MakeBumpySphere(int edgeVertices)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                m.SetVertex(vid, p * (1 + 0.1 * Math.Sin(5 * p.x + 1) * Math.Cos(4 * p.y - 0.5) + 0.05 * Math.Sin(9 * p.z)));
            }
            return m;
        }

        // Hashes vertices, triangles, edges, per-vertex VtxEdgesItr adjacency order, and optional DualContouring/MeshOffset metadata.
        static string FullMeshHash(DMesh3 m, DualContouring dc = null, MeshOffset mo = null)
        {
            using (var h = IncrementalHash.CreateHash(HashAlgorithmName.SHA256)) {
                byte[] buf = new byte[8];
                void PutInt(int v) {
                    buf[0] = (byte)v; buf[1] = (byte)(v >> 8); buf[2] = (byte)(v >> 16); buf[3] = (byte)(v >> 24);
                    h.AppendData(buf, 0, 4);
                }
                void PutLong(long v) {
                    for (int i = 0; i < 8; ++i) buf[i] = (byte)(v >> (8 * i));
                    h.AppendData(buf, 0, 8);
                }
                void PutDouble(double v) => PutLong(BitConverter.DoubleToInt64Bits(v));

                PutInt(m == null ? 0 : 1);
                if (m != null) {
                    PutInt(m.VertexCount); PutInt(m.MaxVertexID);
                    PutInt(m.TriangleCount); PutInt(m.MaxTriangleID);
                    PutInt(m.EdgeCount); PutInt(m.MaxEdgeID);
                    for (int v = 0; v < m.MaxVertexID; ++v) {
                        bool live = m.IsVertex(v);
                        PutInt(live ? 1 : 0);
                        if (live) {
                            Vector3d p = m.GetVertex(v);
                            PutDouble(p.x); PutDouble(p.y); PutDouble(p.z);
                            foreach (int eid in m.VtxEdgesItr(v))
                                PutInt(eid);
                            PutInt(-999);
                        }
                    }
                    for (int t = 0; t < m.MaxTriangleID; ++t) {
                        bool live = m.IsTriangle(t);
                        PutInt(live ? 1 : 0);
                        if (live) {
                            Index3i tv = m.GetTriangle(t);
                            PutInt(tv.a); PutInt(tv.b); PutInt(tv.c);
                        }
                    }
                    for (int e = 0; e < m.MaxEdgeID; ++e) {
                        bool live = m.IsEdge(e);
                        PutInt(live ? 1 : 0);
                        if (live) {
                            Index4i ev = m.GetEdge(e);
                            PutInt(ev.a); PutInt(ev.b); PutInt(ev.c); PutInt(ev.d);
                        }
                    }
                }
                if (dc != null) {
                    PutInt(dc.NonManifoldTriangles);
                    PutInt(dc.CoveredTriangles);
                    PutInt(dc.FaceVertices);
                    PutInt(dc.EdgeVertices);
                    PutInt(dc.ForcedDiagonals);
                    PutInt(dc.DegenerateSplitsAvoided);
                    PutInt(dc.SelfIntersectionsFound);
                    PutInt(dc.SelfIntersectionsLeft);
                    PutInt(dc.SelfIntersectionFree ? 1 : 0);
                    PutInt(dc.CrossingCount);
                    if (m != null) {
                        for (int t = 0; t < m.MaxTriangleID; ++t)
                            if (m.IsTriangle(t) && dc.coveredTriangles.Contains(t))
                                PutInt(t);
                    }
                }
                if (mo != null) {
                    PutInt((int)mo.ResultStatus);
                    PutInt(mo.SelfIntersectionFree ? 1 : 0);
                    PutInt(mo.BandCertified ? 1 : 0);
                    PutDouble(mo.BandDeviation);
                    PutInt(mo.UncertifiedTriangles);
                    PutInt(mo.SurfaceComplete ? 1 : 0);
                    PutLong(mo.OffsetPointsChecked);
                    PutInt(mo.MissingPoints);
                    PutDouble(mo.MissingBound);
                }
                return BitConverter.ToString(h.GetHashAndReset()).Replace("-", "");
            }
        }

        static void AssertCleanSolid(DMesh3 m)
        {
            Assert.NotNull(m);
            Assert.True(m.TriangleCount > 0);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly), "DMesh3 validity failed");
            Assert.True(m.IsClosed(), "Result mesh is not closed");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        [Theory]
        [InlineData(0.10)]
        [InlineData(-0.10)]
        public void MeshOffset_ParallelSurface_BitIdenticalAcrossThreadsSchedulesAndBlockBorders(double signedFrac)
        {
            DMesh3 input = MakeBumpySphere(6);
            double diag = input.CachedBounds.DiagonalLength;
            try {
                {
                    double d = signedFrac * diag;

                    // Serial baseline (old path)
                    DualContouring.DisableParallelSurfaceForTests = true;
                    DualContouring.ParallelSurfaceBlockSizeForTests = 0;
                    gParallel.MaxThreadsOnThisThread = 0;
                    var baseOp = new MeshOffset(new DMesh3(input), d) { UseParallel = false };
                    Assert.True(baseOp.Compute());
                    Assert.Equal(MeshOffset.Status.Success, baseOp.ResultStatus);
                    AssertCleanSolid(baseOp.Result);
                    Assert.True(baseOp.SelfIntersectionFree);
                    Assert.True(baseOp.BandCertified);
                    string baseHash = FullMeshHash(baseOp.Result, mo: baseOp);

                    // Parallel surface path across 1, 2, 4 threads and UseParallel = false
                    DualContouring.DisableParallelSurfaceForTests = false;
                    foreach (int threads in new[] { 0, 1, 2, 4 }) {
                        gParallel.MaxThreadsOnThisThread = threads;
                        DualContouring.ParallelSurfaceBlockSizeForTests = 0;
                        DualContouring.ParallelSurfaceRunsForTests = 0;
                        var op = new MeshOffset(new DMesh3(input), d) { UseParallel = threads != 0 };
                        Assert.True(op.Compute());
                        Assert.True(DualContouring.ParallelSurfaceRunsForTests > 0, $"Expected parallel surface path for frac={signedFrac}, threads={threads}");
                        AssertCleanSolid(op.Result);
                        Assert.Equal(baseHash, FullMeshHash(op.Result, mo: op));
                    }

                    // Small prime block sizes (stressing row borders, crossing borders, 64-bit covered word borders, edge blocks)
                    gParallel.MaxThreadsOnThisThread = 4;
                    foreach (int bs in new[] { 1, 7, 13 }) {
                        DualContouring.ParallelSurfaceBlockSizeForTests = bs;
                        DualContouring.ParallelSurfaceRunsForTests = 0;
                        var op = new MeshOffset(new DMesh3(input), d) { UseParallel = true };
                        Assert.True(op.Compute());
                        Assert.True(DualContouring.ParallelSurfaceRunsForTests > 0);
                        Assert.Equal(baseHash, FullMeshHash(op.Result, mo: op));
                    }

                    // Adversarial schedule order (reversed and pseudo-random permutations under SerialOnThisThread)
                    DualContouring.ParallelSurfaceBlockSizeForTests = 7;
                    gParallel.MaxThreadsOnThisThread = 0;
                    gParallel.SerialOnThisThread = true;
                    foreach (int seed in new[] { -1, 17, 42 }) {
                        gParallel.SerialOrderOnThisThread = seed;
                        DualContouring.ParallelSurfaceRunsForTests = 0;
                        var op = new MeshOffset(new DMesh3(input), d) { UseParallel = true };
                        Assert.True(op.Compute());
                        Assert.True(DualContouring.ParallelSurfaceRunsForTests > 0);
                        Assert.Equal(baseHash, FullMeshHash(op.Result, mo: op));
                    }
                    gParallel.SerialOrderOnThisThread = 0;
                    gParallel.SerialOnThisThread = false;
                }
            } finally {
                DualContouring.DisableParallelSurfaceForTests = false;
                DualContouring.ParallelSurfaceBlockSizeForTests = 0;
                gParallel.MaxThreadsOnThisThread = 0;
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }
        }

        [Fact]
        public void DualContouring_UnsortedDuplicateCandidates_AndEdgeVertices_BitIdentical()
        {
            // Sharp tilted box produces ForcedDiagonals / EdgeVertices without ambiguous faces
            int N = 16;
            Vector3d center = new Vector3d(N * 0.5, N * 0.5, N * 0.5);
            Matrix3d rot = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 33.0);
            Vector3d half = new Vector3d(4.3, 3.1, 2.7);
            double Eval(Vector3d p) {
                Vector3d q = rot * (p - center);
                Vector3d d = new Vector3d(Math.Abs(q.x) - half.x, Math.Abs(q.y) - half.y, Math.Abs(q.z) - half.z);
                double outside = new Vector3d(Math.Max(d.x, 0), Math.Max(d.y, 0), Math.Max(d.z, 0)).Length;
                double inside = Math.Min(Math.Max(d.x, Math.Max(d.y, d.z)), 0);
                return outside + inside;
            }

            var cells = new List<Vector3i>();
            for (int z = 0; z < N; ++z)
                for (int y = 0; y < N; ++y)
                    for (int x = 0; x < N; ++x)
                        cells.Add(new Vector3i(x, y, z));
            // Shuffle deterministically and add duplicates to exercise the unsorted/dedup path
            var rng = new Random(12345);
            for (int i = cells.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                Vector3i tmp = cells[i]; cells[i] = cells[j]; cells[j] = tmp;
            }
            for (int i = 0; i < 200; ++i) cells.Add(cells[i]);

            DualContouring MakeDc(bool parallel) => new DualContouring {
                Implicit = new FuncImplicit(Eval), InsideIsLess = true, Simplify = false, CellSize = 1.0,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, N * Vector3d.One),
                CandidateCells = cells,
                NodeValueF = v => Eval(new Vector3d(v.x, v.y, v.z)),
                NodeValuesAreStored = true,
                ParallelCompute = parallel
            };

            try {
                DualContouring.DisableParallelSurfaceForTests = true;
                var serial = MakeDc(false);
                serial.Generate();
                AssertCleanSolid(serial.Mesh);
                Assert.False(serial.LastGenerateUsedParallelSurface);
                Assert.Equal(0, serial.FaceVertices);
                Assert.True(serial.ForcedDiagonals > 0 || serial.EdgeVertices > 0);
                string baseHash = FullMeshHash(serial.Mesh, dc: serial);

                DualContouring.DisableParallelSurfaceForTests = false;
                DualContouring.ParallelSurfaceBlockSizeForTests = 7;
                foreach (int threads in new[] { 1, 2, 4 }) {
                    gParallel.MaxThreadsOnThisThread = threads;
                    var dc = MakeDc(true);
                    dc.Generate();
                    Assert.True(dc.LastGenerateUsedParallelSurface, $"Expected parallel surface path on {threads} threads");
                    AssertCleanSolid(dc.Mesh);
                    Assert.Equal(baseHash, FullMeshHash(dc.Mesh, dc: dc));
                }
            } finally {
                DualContouring.DisableParallelSurfaceForTests = false;
                DualContouring.ParallelSurfaceBlockSizeForTests = 0;
                gParallel.MaxThreadsOnThisThread = 0;
            }
        }

        [Fact]
        public void DualContouring_AmbiguousFaces_TakesOldPath_AndIsBitIdentical()
        {
            // Slanted gyroid with saddles creates ambiguous faces (FaceVertices > 0);
            // intended behaviour: keep the old path for the whole mesh.
            const int N = 22;
            double Value(Vector3d p) {
                Vector3d q = 0.55 * new Vector3d(p.x + 0.3 * p.y, p.y - 0.2 * p.z, p.z + 0.1 * p.x);
                double g = Math.Abs(Math.Sin(q.x) * Math.Cos(q.y) + Math.Sin(q.y) * Math.Cos(q.z) + Math.Sin(q.z) * Math.Cos(q.x)) - 0.35;
                return Math.Max(g, (p - new Vector3d(N / 2.0, N / 2.0, N / 2.0)).Length - 0.44 * N);
            }
            var cells = new List<Vector3i>();
            for (int z = 0; z < N; ++z)
                for (int y = 0; y < N; ++y)
                    for (int x = 0; x < N; ++x)
                        cells.Add(new Vector3i(x, y, z));

            DualContouring MakeDc(bool parallel) => new DualContouring {
                Implicit = new FuncImplicit(Value), InsideIsLess = true, Simplify = false, CellSize = 1.0,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, N * Vector3d.One),
                CandidateCells = cells,
                NodeValueF = v => Value(new Vector3d(v.x, v.y, v.z)),
                NodeValuesAreStored = true,
                ParallelCompute = parallel
            };

            try {
                DualContouring.DisableParallelSurfaceForTests = true;
                var oldPath = MakeDc(true);
                oldPath.Generate();
                Assert.True(oldPath.FaceVertices > 0, "Expected ambiguous faces (FaceVertices > 0)");
                Assert.False(oldPath.LastGenerateUsedParallelSurface);
                AssertCleanSolid(oldPath.Mesh);
                string baseHash = FullMeshHash(oldPath.Mesh, dc: oldPath);

                DualContouring.DisableParallelSurfaceForTests = false;
                foreach (int threads in new[] { 1, 2, 4 }) {
                    gParallel.MaxThreadsOnThisThread = threads;
                    var dc = MakeDc(true);
                    dc.Generate();
                    Assert.True(dc.FaceVertices > 0);
                    Assert.False(dc.LastGenerateUsedParallelSurface, "Ambiguous-face mesh must fall back to the old path");
                    AssertCleanSolid(dc.Mesh);
                    Assert.Equal(baseHash, FullMeshHash(dc.Mesh, dc: dc));
                }
            } finally {
                DualContouring.DisableParallelSurfaceForTests = false;
                gParallel.MaxThreadsOnThisThread = 0;
            }
        }

        [Fact]
        public void BulkMeshBuilder_RejectsNonManifoldEdge_SameDirection_DuplicateTriangle_AndIsolatedVertex()
        {
            var dc = new DualContouring { ParallelCompute = true };

            // 1. Edge (0,1) shared by 3 triangles -> null (must fall back)
            double[] pos5 = { 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, -1 };
            int[] threeOnEdge = { 0, 1, 2, 1, 0, 3, 0, 1, 4 };
            Assert.Null(dc.build_dmesh_bulk(pos5, 5, threeOnEdge, 3));

            // 2. Edge (0,1) shared by 2 triangles in same direction -> null
            double[] pos4 = { 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1 };
            int[] sameDir = { 0, 1, 2, 0, 1, 3 };
            Assert.Null(dc.build_dmesh_bulk(pos4, 4, sameDir, 2));

            // 3. Duplicate antipodal triangles (0,1,2) and (0,2,1) -> null
            double[] pos3 = { 0, 0, 0, 1, 0, 0, 0, 1, 0 };
            int[] antipodal = { 0, 1, 2, 0, 2, 1 };
            Assert.Null(dc.build_dmesh_bulk(pos3, 3, antipodal, 2));

            // 4. Isolated vertex (vertex 4 unused) -> null
            int[] validTet = { 0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3 };
            Assert.Null(dc.build_dmesh_bulk(pos5, 5, validTet, 4));

            // 5. Clean tetrahedron (4 verts, 4 tris) -> valid manifold DMesh3 matching serial AppendTriangle
            DMesh3 built = dc.build_dmesh_bulk(pos4, 4, validTet, 4);
            AssertCleanSolid(built);
            DMesh3 serial = DMesh3.WithoutNormals();
            for (int v = 0; v < 4; ++v) serial.AppendVertex(new Vector3d(pos4[3 * v], pos4[3 * v + 1], pos4[3 * v + 2]));
            for (int t = 0; t < 4; ++t) serial.AppendTriangle(validTet[3 * t], validTet[3 * t + 1], validTet[3 * t + 2]);
            Assert.Equal(FullMeshHash(serial), FullMeshHash(built));
        }

        [Fact]
        public void DualContouring_RefinedAndDenseGrids_KeepOldPath()
        {
            double Sphere(Vector3d p) => (p - new Vector3d(4, 4, 4)).Length - 2.2;
            var imp = new FuncImplicit(Sphere);

            // Dense grid
            var dense = new DualContouring {
                Implicit = imp, InsideIsLess = true, Simplify = false, CellSize = 1.0,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, 8 * Vector3d.One),
                ParallelCompute = true
            };
            dense.Generate();
            Assert.False(dense.LastGenerateUsedParallelSurface);
            AssertCleanSolid(dense.Mesh);

            // Refined sparse grid (F = 2)
            var cells = new List<Vector3i>();
            for (int z = 0; z < 8; ++z)
                for (int y = 0; y < 8; ++y)
                    for (int x = 0; x < 8; ++x)
                        cells.Add(new Vector3i(x, y, z));
            var refined = new DualContouring {
                Implicit = imp, InsideIsLess = true, Simplify = false, CellSize = 1.0,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, 8 * Vector3d.One),
                CandidateCells = cells,
                NodeValueF = v => Sphere(new Vector3d(v.x, v.y, v.z)),
                NodeValuesAreStored = true,
                ParallelCompute = true
            };
            var fineCells = new List<Vector3i>();
            for (int dz = 0; dz < 2; ++dz)
                for (int dy = 0; dy < 2; ++dy)
                    for (int dx = 0; dx < 2; ++dx)
                        fineCells.Add(new Vector3i(6 + dx, 6 + dy, 6 + dz));
            refined.SetRefinement(2, new[] { new Vector3i(3, 3, 3) }, fineCells, v => Sphere(0.5 * new Vector3d(v.x, v.y, v.z)));
            refined.Generate();
            Assert.False(refined.LastGenerateUsedParallelSurface);
            AssertCleanSolid(refined.Mesh);
        }

        [Fact]
        public void BuiltCases_Empty_FewTriangles_Utm_Reuse_CancelAndRepeat_BitIdentical()
        {
            DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2));
            try {
                // 1. Empty result: MeshOffset deep inward inset + DualContouring empty CandidateCells
                foreach (int threads in new[] { 1, 2, 4 }) {
                    gParallel.MaxThreadsOnThisThread = threads;
                    DualContouring.DisableParallelSurfaceForTests = true;
                    var emptyBase = new MeshOffset(new DMesh3(box), -1.5) { UseParallel = true };
                    emptyBase.Compute();
                    DualContouring.DisableParallelSurfaceForTests = false;
                    var emptyPar = new MeshOffset(new DMesh3(box), -1.5) { UseParallel = true };
                    emptyPar.Compute();
                    Assert.Equal(MeshOffset.Status.Empty, emptyBase.ResultStatus);
                    Assert.Equal(FullMeshHash(emptyBase.Result, mo: emptyBase), FullMeshHash(emptyPar.Result, mo: emptyPar));
                }
                var emptyDc = new DualContouring {
                    Implicit = new FuncImplicit(_ => 1.0), InsideIsLess = true, Simplify = false, CellSize = 1.0,
                    Bounds = new AxisAlignedBox3d(Vector3d.Zero, 4 * Vector3d.One),
                    CandidateCells = new List<Vector3i>(),
                    NodeValueF = _ => 1.0, NodeValuesAreStored = true, ParallelCompute = true
                };
                emptyDc.Generate();
                Assert.NotNull(emptyDc.Mesh);
                Assert.Equal(0, emptyDc.Mesh.TriangleCount);
                Assert.Equal(0, emptyDc.Mesh.VertexCount);

                // 2. Result of a few triangles (deep coarse inset leaving a small inner cube)
                {
                    DualContouring.DisableParallelSurfaceForTests = true;
                    var fewBase = new MeshOffset(new DMesh3(box), -0.75) { RelativeCellSize = 0.5, UseParallel = true };
                    Assert.True(fewBase.Compute());
                    Assert.True(fewBase.Result.TriangleCount > 0 && fewBase.Result.TriangleCount < 200, "tris=" + fewBase.Result.TriangleCount);
                    string fewHash = FullMeshHash(fewBase.Result, mo: fewBase);

                    DualContouring.DisableParallelSurfaceForTests = false;
                    foreach (int threads in new[] { 1, 2, 4 }) {
                        gParallel.MaxThreadsOnThisThread = threads;
                        DualContouring.ParallelSurfaceRunsForTests = 0;
                        var fewPar = new MeshOffset(new DMesh3(box), -0.75) { RelativeCellSize = 0.5, UseParallel = true };
                        Assert.True(fewPar.Compute());
                        Assert.True(DualContouring.ParallelSurfaceRunsForTests > 0);
                        AssertCleanSolid(fewPar.Result);
                        Assert.Equal(fewHash, FullMeshHash(fewPar.Result, mo: fewPar));
                    }
                }

                // 3. Far from origin (UTM)
                {
                    DMesh3 utmBox = MakeBox(Similarity.Utm.Translation, Similarity.Utm.Translation + new Vector3d(2, 2, 2));
                    DualContouring.DisableParallelSurfaceForTests = true;
                    var utmBase = new MeshOffset(new DMesh3(utmBox), 0.25) { UseParallel = true };
                    Assert.True(utmBase.Compute());
                    string utmHash = FullMeshHash(utmBase.Result, mo: utmBase);

                    DualContouring.DisableParallelSurfaceForTests = false;
                    foreach (int threads in new[] { 1, 2, 4 }) {
                        gParallel.MaxThreadsOnThisThread = threads;
                        DualContouring.ParallelSurfaceRunsForTests = 0;
                        var utmPar = new MeshOffset(new DMesh3(utmBox), 0.25) { UseParallel = true };
                        Assert.True(utmPar.Compute());
                        Assert.True(DualContouring.ParallelSurfaceRunsForTests > 0);
                        AssertCleanSolid(utmPar.Result);
                        Assert.Equal(utmHash, FullMeshHash(utmPar.Result, mo: utmPar));
                    }
                }

                // 4. Same object used twice (reuse) + cancelled in the middle and then repeated
                {
                    gParallel.MaxThreadsOnThisThread = 4;
                    var reuseMo = new MeshOffset(new DMesh3(box), 0.25) { UseParallel = true };
                    Assert.True(reuseMo.Compute());
                    string h1 = FullMeshHash(reuseMo.Result, mo: reuseMo);
                    Assert.True(reuseMo.Compute());
                    Assert.Equal(h1, FullMeshHash(reuseMo.Result, mo: reuseMo));

                    // Cancel partway through, then repeat on the same MeshOffset instance
                    int calls = 0;
                    reuseMo.CancelF = () => Interlocked.Increment(ref calls) > 3;
                    Assert.False(reuseMo.Compute());
                    Assert.Equal(MeshOffset.Status.Cancelled, reuseMo.ResultStatus);
                    Assert.Null(reuseMo.Result);
                    reuseMo.CancelF = () => false;
                    Assert.True(reuseMo.Compute());
                    Assert.Equal(MeshOffset.Status.Success, reuseMo.ResultStatus);
                    Assert.Equal(h1, FullMeshHash(reuseMo.Result, mo: reuseMo));

                    // Same for DualContouring directly: cancel midway through parallel surface, then repeat
                    int N = 12;
                    double Sphere(Vector3d p) => (p - new Vector3d(6, 6, 6)).Length - 3.5;
                    var cells = new List<Vector3i>();
                    for (int z = 0; z < N; ++z)
                        for (int y = 0; y < N; ++y)
                            for (int x = 0; x < N; ++x)
                                cells.Add(new Vector3i(x, y, z));
                    var dc = new DualContouring {
                        Implicit = new FuncImplicit(Sphere), InsideIsLess = true, Simplify = false, CellSize = 1.0,
                        Bounds = new AxisAlignedBox3d(Vector3d.Zero, N * Vector3d.One),
                        CandidateCells = cells,
                        NodeValueF = v => Sphere(new Vector3d(v.x, v.y, v.z)),
                        NodeValuesAreStored = true, ParallelCompute = true
                    };
                    dc.Generate();
                    Assert.True(dc.LastGenerateUsedParallelSurface);
                    string dcHash = FullMeshHash(dc.Mesh, dc: dc);

                    int dcCalls = 0;
                    dc.CancelF = () => Interlocked.Increment(ref dcCalls) > 15;
                    dc.Generate();
                    Assert.Null(dc.Mesh);
                    Assert.False(dc.SelfIntersectionFree);

                    dc.CancelF = () => false;
                    dc.Generate();
                    Assert.True(dc.LastGenerateUsedParallelSurface);
                    AssertCleanSolid(dc.Mesh);
                    Assert.Equal(dcHash, FullMeshHash(dc.Mesh, dc: dc));
                }
            } finally {
                DualContouring.DisableParallelSurfaceForTests = false;
                gParallel.MaxThreadsOnThisThread = 0;
            }
        }

        // One random scene: a smooth or stepped solid with noise, on a grid that may lie at the limit of the cell keys, with candidate cells that may be
        // unsorted, doubled, all cells or not closed, and every setting that the copied steps (cell patches, QEF, quad split, envelope, Hermite data) read.
        static DualContouring RandomScene(int seed, bool parallel)
        {
            var r = new Random(7919 * seed + 13);
            int N = 6 + r.Next(6), shape = r.Next(4), order = r.Next(4), hermite = r.Next(4);
            Vector3i off = new[] { Vector3i.Zero, new Vector3i(-3, -4, -5), new Vector3i(-(1 << 20) + 2, 5, -7), new Vector3i((1 << 20) - N + 2, 0, 0) }[r.Next(4)];
            double cell = new[] { 1, 0.1, 1e6, 1e-17 }[r.Next(4)], noise = new[] { 0, 0.15, 0.5, 1.5 }[r.Next(4)];
            Vector3d c0 = 0.5 * N * Vector3d.One + 0.5 * new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble());
            double R = N * (0.2 + 0.2 * r.NextDouble());
            double Rnd(Vector3i n, int k) {
                unchecked {
                    uint x = (uint)(n.x * 73856093 ^ n.y * 19349663 ^ n.z * 83492791 ^ (seed * 16 + k) * 1540483477);
                    x ^= x >> 13; x *= 0x5bd1e995; x ^= x >> 15; x *= 0x27d4eb2d; x ^= x >> 16;
                    return x / 4294967296.0;
                }
            }
            double Smooth(Vector3d p) {
                Vector3d q = p - c0;
                switch (shape) {
                    case 0: return q.Length - R;
                    case 1: return Math.Round(Math.Abs(q.x) + Math.Abs(q.y) + Math.Abs(q.z) - R);      // (zeros on nodes)
                    case 2: return Math.Max(Math.Abs(0.8 * q.x + 0.6 * q.y) - 0.9 * R, Math.Max(Math.Abs(0.8 * q.y - 0.6 * q.x) - 0.7 * R, Math.Abs(q.z) - 0.5 * R));
                    default: return Math.Min(q.Length - 0.6 * R, (q - new Vector3d(0.9 * R, 0.3 * R, 0)).Length - 0.5 * R);
                }
            }
            double Node(Vector3i n) {
                Vector3i k = n - off;
                if (k.x <= 0 || k.y <= 0 || k.z <= 0 || k.x >= N || k.y >= N || k.z >= N) return 1e3;
                double u = Rnd(k, 0);
                if (noise == 1.5 && u < 0.02) return u < 0.01 ? double.NaN : double.NegativeInfinity;
                return Smooth(new Vector3d(k.x, k.y, k.z)) + noise * (Rnd(k, 1) - 0.5);
            }
            var cells = new List<Vector3i>();
            for (int z = 0; z < N; ++z)
                for (int y = 0; y < N; ++y)
                    for (int x = 0; x < N; ++x) {
                        Vector3i c = new Vector3i(x, y, z) + off;
                        int inside = 0;
                        for (int k = 0; k < 8; ++k)
                            if ((float)Node(c + new Vector3i(k & 1, (k >> 1) & 1, k >> 2)) < 0) inside++;
                        if (order == 0 || (inside > 0 && inside < 8)) cells.Add(c);
                    }
            if (order == 1)
                for (int i = cells.Count - 1; i >= 0; --i) cells.Insert(r.Next(cells.Count + 1), cells[i]);
            if (order == 2 && cells.Count > 0) cells.RemoveAt(r.Next(cells.Count));
            Vector3d At(Vector3d p) => p / cell - new Vector3d(off.x, off.y, off.z);
            bool Hermite(Vector3d p, out Vector3d point, out Vector3d normal) {
                Vector3d q = At(p);
                Vector3i k = new Vector3i((int)Math.Floor(3 * q.x), (int)Math.Floor(3 * q.y), (int)Math.Floor(3 * q.z));
                point = p; normal = q - c0 + 0.4 * R * new Vector3d(Rnd(k, 2) - 0.5, Rnd(k, 3) - 0.5, Rnd(k, 4) - 0.5);
                if (Rnd(k, 5) > 0.9) point += 2 * cell * new Vector3d(Rnd(k, 6) - 0.5, Rnd(k, 7) - 0.5, Rnd(k, 8) - 0.5);
                return Rnd(k, 5) > 0.1;
            }
            var dc = new DualContouring {
                Implicit = new FuncImplicit(p => Smooth(At(p))), InsideIsLess = true, Simplify = false, CellSize = cell,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, N * cell * Vector3d.One), CandidateCells = cells, NodeValueF = Node, NodeValuesAreStored = true,
                ParallelCompute = parallel, ExactHermite = r.Next(3) > 0, ResolveSelfIntersections = r.Next(3) > 0,
                QEFEigenTolerance = r.Next(2) == 0 ? 0.1 : 0.02, QEFCellMargin = r.Next(3) == 0 ? 0 : 0.01, AreaFloor = r.Next(3) == 0 ? 0.05 * cell * cell : 0
            };
            if (hermite == 1 || hermite == 2)
                dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d point, out Vector3d normal) => Hermite(p, out point, out normal);
            if (hermite >= 2)       // (3: without HermiteF, so an edge it finds nothing for goes to the bisection)
                dc.HermiteValuesF = (Vector3d a, Vector3d b, double fa, double fb, out Vector3d point, out Vector3d normal) => {
                    double t = fa / (fa - fb);
                    return Hermite(Vector3d.Lerp(a, b, t >= 0 && t <= 1 ? t : 0.5), out point, out normal);
                };
            return dc;
        }

        // the mesh, the counts, and what the repair of crossings reads per vertex
        static string SceneHash(DualContouring dc)
        {
            string s = FullMeshHash(dc.Mesh, dc: dc);
            foreach (string name in new[] { "genMass", "genPlane", "genLast" }) {
                var list = (List<Vector3d>)typeof(DualContouring).GetField(name, System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic).GetValue(dc);
                long h = list.Count;
                foreach (Vector3d v in list)
                    for (int k = 0; k < 3; ++k) h = unchecked(h * 1000003 + BitConverter.DoubleToInt64Bits(v[k]));
                s += " " + h;
            }
            return s;
        }

        [Fact]
        public void RandomScenes_CopiedSteps_EqualTheOldPath()
        {
            // cell_patches_fast, solve_qef_fast, quad_split_pos, envelope_case_pos, face_may_need_vertex_fast and the Hermite data are copies of the old path's code:
            // a change to one side only must fail here
            int parallel = 0, old = 0;
            try {
                for (int seed = 0; seed < 400; ++seed) {
                    DualContouring.DisableParallelSurfaceForTests = true;
                    DualContouring a = RandomScene(seed, false);
                    a.Generate();
                    DualContouring.DisableParallelSurfaceForTests = false;
                    DualContouring.ParallelSurfaceBlockSizeForTests = 1 + seed % 9;
                    DualContouring b = RandomScene(seed, seed % 2 == 0);
                    b.Generate();
                    Assert.True(SceneHash(a) == SceneHash(b), "seed " + seed);
                    if (b.LastGenerateUsedParallelSurface) { if (b.Mesh.TriangleCount > 0) parallel++; } else old++;
                }
            } finally {
                DualContouring.DisableParallelSurfaceForTests = false;
                DualContouring.ParallelSurfaceBlockSizeForTests = 0;
            }
            Assert.True(parallel >= 100 && old >= 50, parallel + " scenes on the parallel path, " + old + " on the old one");
        }

        [Fact]
        public void DualContouring_ParallelSurface_WorkerExceptionsReachCaller()
        {
            const int N = 10;
            double Sphere(Vector3d p) => (p - new Vector3d(5, 5, 5)).Length - 3.1;
            var cells = new List<Vector3i>();
            for (int z = 0; z < N; ++z)
                for (int y = 0; y < N; ++y)
                    for (int x = 0; x < N; ++x)
                        cells.Add(new Vector3i(x, y, z));

            try {
                DualContouring.ParallelSurfaceBlockSizeForTests = 8;
                gParallel.MaxThreadsOnThisThread = 4;

                // 1. Exception in NodeValueF on worker thread reaches caller
                int nvCount = 0;
                var dc1 = new DualContouring {
                    Implicit = new FuncImplicit(Sphere), InsideIsLess = true, Simplify = false, CellSize = 1.0,
                    Bounds = new AxisAlignedBox3d(Vector3d.Zero, N * Vector3d.One),
                    CandidateCells = cells,
                    NodeValueF = v => {
                        if (Interlocked.Increment(ref nvCount) == 50)
                            throw new InvalidOperationException("node-boom");
                        return Sphere(new Vector3d(v.x, v.y, v.z));
                    },
                    NodeValuesAreStored = true, ParallelCompute = true
                };
                Exception ex1 = Assert.ThrowsAny<Exception>(() => dc1.Generate());
                Assert.Contains("node-boom", ex1.ToString());

                // 2. Exception in HermiteValuesF on worker thread reaches caller
                int hvCount = 0;
                var dc2 = new DualContouring {
                    Implicit = new FuncImplicit(Sphere), InsideIsLess = true, Simplify = false, CellSize = 1.0,
                    Bounds = new AxisAlignedBox3d(Vector3d.Zero, N * Vector3d.One),
                    CandidateCells = cells,
                    NodeValueF = v => Sphere(new Vector3d(v.x, v.y, v.z)),
                    NodeValuesAreStored = true, ParallelCompute = true,
                    HermiteValuesF = (Vector3d a, Vector3d b, double fa, double fb, out Vector3d pt, out Vector3d nm) => {
                        if (Interlocked.Increment(ref hvCount) == 10)
                            throw new InvalidOperationException("hermite-boom");
                        pt = 0.5 * (a + b); nm = Vector3d.AxisZ;
                        return true;
                    }
                };
                Exception ex2 = Assert.ThrowsAny<Exception>(() => dc2.Generate());
                Assert.Contains("hermite-boom", ex2.ToString());

                // 3. Exception in CancelF on worker thread reaches caller
                int cfCount = 0;
                var dc3 = new DualContouring {
                    Implicit = new FuncImplicit(Sphere), InsideIsLess = true, Simplify = false, CellSize = 1.0,
                    Bounds = new AxisAlignedBox3d(Vector3d.Zero, N * Vector3d.One),
                    CandidateCells = cells,
                    NodeValueF = v => Sphere(new Vector3d(v.x, v.y, v.z)),
                    NodeValuesAreStored = true, ParallelCompute = true,
                    CancelF = () => {
                        if (Interlocked.Increment(ref cfCount) == 10)
                            throw new InvalidOperationException("cancel-boom");
                        return false;
                    }
                };
                Exception ex3 = Assert.ThrowsAny<Exception>(() => dc3.Generate());
                Assert.Contains("cancel-boom", ex3.ToString());
            } finally {
                DualContouring.ParallelSurfaceBlockSizeForTests = 0;
                gParallel.MaxThreadsOnThisThread = 0;
            }
        }

        [Fact]
        public void MeshOffset_ParallelSurface_InvarianceOverSimilarityAll()
        {
            DMesh3 baseBox = MakeBox(new Vector3d(-1, -0.75, -0.5), new Vector3d(1, 0.75, 0.5));
            double baseD = 0.25;
            try {
                DualContouring.ParallelSurfaceRunsForTests = 0;
                var refOp = new MeshOffset(new DMesh3(baseBox), baseD) { UseParallel = true };
                Assert.True(refOp.Compute());
                Assert.True(DualContouring.ParallelSurfaceRunsForTests > 0);
                AssertCleanSolid(refOp.Result);
                Assert.True(refOp.BandCertified);
                Assert.True(refOp.SelfIntersectionFree);

                foreach (Similarity sim in Similarity.All()) {
                    DMesh3 moved = new DMesh3(baseBox);
                    foreach (int vid in moved.VertexIndices())
                        moved.SetVertex(vid, sim.Apply(moved.GetVertex(vid)));
                    double d = sim.ApplyLength(baseD);

                    DualContouring.ParallelSurfaceRunsForTests = 0;
                    var op = new MeshOffset(moved, d) { UseParallel = true };
                    Assert.True(op.Compute(), "Failed for similarity " + sim.Name);
                    Assert.Equal(MeshOffset.Status.Success, op.ResultStatus);
                    Assert.True(DualContouring.ParallelSurfaceRunsForTests > 0, "Parallel surface not used for " + sim.Name);
                    AssertCleanSolid(op.Result);
                    Assert.True(op.SelfIntersectionFree, "Self-intersection for " + sim.Name);
                    Assert.True(op.BandCertified, "Not band certified for " + sim.Name);

                    if (sim.IsExact) {
                        Assert.Equal(refOp.Result.VertexCount, op.Result.VertexCount);
                        Assert.Equal(refOp.Result.TriangleCount, op.Result.TriangleCount);
                        for (int v = 0; v < refOp.Result.MaxVertexID; ++v) {
                            Assert.Equal(refOp.Result.IsVertex(v), op.Result.IsVertex(v));
                            if (refOp.Result.IsVertex(v))
                                Assert.Equal(sim.Apply(refOp.Result.GetVertex(v)), op.Result.GetVertex(v));
                        }
                        for (int t = 0; t < refOp.Result.MaxTriangleID; ++t) {
                            Assert.Equal(refOp.Result.IsTriangle(t), op.Result.IsTriangle(t));
                            if (refOp.Result.IsTriangle(t))
                                Assert.Equal(refOp.Result.GetTriangle(t), op.Result.GetTriangle(t));
                        }
                    }
                }
            } finally {
                DualContouring.DisableParallelSurfaceForTests = false;
            }
        }

        sealed class FuncImplicit : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public FuncImplicit(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d pt) => f(pt);
        }
    }
}
