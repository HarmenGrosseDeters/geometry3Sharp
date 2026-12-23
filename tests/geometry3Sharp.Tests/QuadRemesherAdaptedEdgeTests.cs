using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> RetryAdaptedEdge (#2535): the opt-in last run of a refused closed input at a target edge adapted to its wall thickness </summary>
    public class QuadRemesherAdaptedEdgeTests
    {
        // (thickness of the slab, quads per side, target edge over the bounding box diagonal): refused by the default run, closed at the adapted edge
        public static IEnumerable<object[]> Refused() => new[] { new object[] { 2.0, 24, 0.04 }, new object[] { 2.0, 32, 0.06 }, new object[] { 4.0, 32, 0.08 } };

        // a box 100 x 100 x z of n x n quads per large face, split into triangles (a closed sphere-like mesh: Euler characteristic 2)
        internal static DMesh3 Slab(double z, int n)
        {
            const double x = 100, y = 100;
            var m = new DMesh3(); var vid = new Dictionary<(int, int, int), int>();
            int nx = n, ny = n, nz = Math.Max(2, (int)(n * z / x));
            int Get(int i, int j, int k) { if (!vid.TryGetValue((i, j, k), out int v)) { v = m.AppendVertex(new Vector3d(x * i / nx, y * j / ny, z * k / nz)); vid[(i, j, k)] = v; } return v; }
            void Q(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) { Q(Get(i, j, 0), Get(i, j + 1, 0), Get(i + 1, j + 1, 0), Get(i + 1, j, 0)); Q(Get(i, j, nz), Get(i + 1, j, nz), Get(i + 1, j + 1, nz), Get(i, j + 1, nz)); }
            for (int i = 0; i < nx; ++i) for (int k = 0; k < nz; ++k) { Q(Get(i, 0, k), Get(i + 1, 0, k), Get(i + 1, 0, k + 1), Get(i, 0, k + 1)); Q(Get(i, ny, k), Get(i, ny, k + 1), Get(i + 1, ny, k + 1), Get(i + 1, ny, k)); }
            for (int j = 0; j < ny; ++j) for (int k = 0; k < nz; ++k) { Q(Get(0, j, k), Get(0, j, k + 1), Get(0, j + 1, k + 1), Get(0, j + 1, k)); Q(Get(nx, j, k), Get(nx, j + 1, k), Get(nx, j + 1, k + 1), Get(nx, j, k + 1)); }
            return m;
        }

        internal static QuadRemesher Run(DMesh3 m, double edge, bool adapted, bool parallel = true, double floor = 0.01)
        {
            var q = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, TargetEdgeLength = edge, RetryAdaptedEdge = adapted, AdaptedEdgeFloor = floor, Parallel = parallel };
            q.Compute();
            return q;
        }

        internal static ulong HashOf(QuadRemesher q) => q.Result == null ? 0UL : QuadBooleanScenarioShapes.Hash(q.Result);

        [Fact]
        public void TheOptionIsOffByDefault() => Assert.False(new QuadRemesher(Slab(4.0, 16)).RetryAdaptedEdge);

        [Theory, MemberData(nameof(Refused))]
        public void RefusedSlab_ClosesAtTheAdaptedEdge(double z, int n, double rel)
        {
            DMesh3 m = Slab(z, n);
            double edge = rel * m.GetBounds().DiagonalLength;
            Assert.Equal(QuadRemeshStatus.NoFaces, Run(new DMesh3(m), edge, adapted: false).Status);
            QuadRemesher on = Run(new DMesh3(m), edge, adapted: true);
            Assert.True(on.AdaptedEdgeLength > 0 && on.AdaptedEdgeLength <= 0.97 * edge, "AdaptedEdgeLength " + on.AdaptedEdgeLength + " of " + edge);
            // (twice the 5th percentile of the wall thickness: not below the thickness of the slab, and at least the floor)
            Assert.True(on.AdaptedEdgeLength >= 0.01 * m.GetBounds().DiagonalLength && on.AdaptedEdgeLength >= z, "adapted edge " + on.AdaptedEdgeLength + " for a wall of " + z);
            QuadBooleanScenarioShapes.AssertClosed(on, 2, "slab");
            Assert.Equal(edge, on.TargetEdgeLength);
        }

        // one of these slabs with the defaults: the copy that keeps thin walls (RemeshedCopyKeepsWalls, on since 2026-12-23) closes it at the edge asked for, without a fold and near the input
        [Theory, InlineData(2.0, 24, 0.04)]
        public void RefusedSlab_ClosesWithTheDefaults(double z, int n, double rel)
        {
            DMesh3 m = Slab(z, n);
            var q = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = rel * m.GetBounds().DiagonalLength };
            Assert.Equal(QuadRemeshStatus.Success, q.Compute());
            Assert.True(q.RemeshedRun && q.AdaptedEdgeLength == 0 && q.FinerScale == 1 && q.NotCleanReason == null, q.NotCleanReason);
            QuadBooleanScenarioShapes.AssertClosed(q, 2, "slab");
        }

        // a run that closes without the option is the same bit for bit, and nothing is adapted
        [Fact]
        public void ClosedRun_IsUnchanged()
        {
            DMesh3 m = Slab(4.0, 32);
            double edge = 0.04 * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, adapted: false);
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            QuadRemesher on = Run(new DMesh3(m), edge, adapted: true);
            Assert.Equal(0.0, on.AdaptedEdgeLength);
            Assert.Equal(HashOf(off), HashOf(on));
        }

        // the floor: no run below AdaptedEdgeFloor times the diagonal; with a floor at the target nothing is run (the edge would not drop)
        [Fact]
        public void Floor_LimitsTheAdaptedEdge()
        {
            DMesh3 m = Slab(2.0, 32);
            double diag = m.GetBounds().DiagonalLength, edge = 0.06 * diag;
            QuadRemesher atTarget = Run(new DMesh3(m), edge, adapted: true, floor: 0.06);
            Assert.Equal(QuadRemeshStatus.NoFaces, atTarget.Status);
            Assert.Equal(0.0, atTarget.AdaptedEdgeLength);
            QuadRemesher high = Run(new DMesh3(m), edge, adapted: true, floor: 0.055);
            Assert.True(high.AdaptedEdgeLength == 0 || high.AdaptedEdgeLength >= 0.055 * diag * (1 - 1e-12), "floor 0.055: " + high.AdaptedEdgeLength);
            Assert.Equal(QuadRemeshStatus.NoFaces, Run(new DMesh3(m), edge, adapted: true, floor: double.NaN).Status);
        }

        // a supplied Field or Frames prevents the retry like the others (the field belongs to the input mesh)
        [Fact]
        public void SuppliedField_NoRetry()
        {
            DMesh3 m = Slab(2.0, 32);
            double edge = 0.06 * m.GetBounds().DiagonalLength;
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var q = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, Field = cf, TargetEdgeLength = edge, RetryAdaptedEdge = true };
            q.Compute();
            Assert.Equal(0.0, q.AdaptedEdgeLength);
            Assert.NotEqual(QuadRemeshStatus.Success, q.Status);
        }

        // the edge is twice the area-weighted 5th percentile of the wall thickness: a thin slab of a fifth of the area decides, the thick cube does not
        // (a median would give the cube); the floor and the target bound it
        [Fact]
        public void AdaptedEdge_IsTwiceTheFifthPercentileOfTheThickness()
        {
            DMesh3 pair = Slab(2.0, 16);
            DMesh3 cube = Slab(100.0, 16);
            double dx = 300;
            foreach (int v in cube.VertexIndices()) { Vector3d p = cube.GetVertex(v); pair.AppendVertex(new Vector3d(p.x + dx, p.y, p.z)); }
            int off = pair.MaxVertexID - cube.MaxVertexID;
            foreach (int t in cube.TriangleIndices()) { Index3i tr = cube.GetTriangle(t); pair.AppendTriangle(tr.a + off, tr.b + off, tr.c + off); }
            var q = new QuadRemesher(pair) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, TargetEdgeLength = 1000.0 };
            // (the thin slab is about a quarter of the area, so the 5th percentile of the whole is in it, at about its thickness of 2; a median would give the cube's 100)
            double e = q.AdaptedEdgeFor(pair);
            Assert.True(e > 3 && e < 6, "edge " + e);
            // the target caps it, the floor lifts it
            Assert.Equal(1.5, new QuadRemesher(pair) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, TargetEdgeLength = 1.5 }.AdaptedEdgeFor(pair));
            double diag = pair.GetBounds().DiagonalLength;
            Assert.Equal(0.02 * diag, new QuadRemesher(pair) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, TargetEdgeLength = 1000.0, AdaptedEdgeFloor = 0.02 }.AdaptedEdgeFor(pair), 9);
        }

        // the runs that RetryAdaptedEdge itself makes (the remeshed copy, the finer scales, the adapted run) do not adapt again: the thickness is computed once, of the input
        [Theory, MemberData(nameof(Refused))]
        public void TheWallThicknessIsComputedOncePerCompute(double z, int n, double rel)
        {
            DMesh3 m = Slab(z, n);
            double edge = rel * m.GetBounds().DiagonalLength;
            QuadRemesher.AdaptedEdgeCalls = 0;
            var q = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, TargetEdgeLength = edge, RetryAdaptedEdge = true };
            q.Compute();
            Assert.Equal(QuadRemeshStatus.Success, q.Status);
            Assert.Equal(1, QuadRemesher.AdaptedEdgeCalls);
        }

        // the acceptance check of the adapted run: a run that reports Success but covers a sliver of the input (a closed cube, of the right Euler characteristic) is
        // refused, and nothing of the instance changes (the refusal of the default run stays)
        [Fact]
        public void AdaptedRun_ThatSucceedsButDoesNotCover_IsRefused()
        {
            DMesh3 m = Slab(2.0, 32);
            double edge = 0.06 * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, adapted: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, off.Status);
            int probed = 0;
            var q = new QuadRemesher(new DMesh3(m)) {
                ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, TargetEdgeLength = edge, RetryAdaptedEdge = true,
                AdaptedRunProbe = second => {
                    ++probed;
                    Assert.Equal(QuadRemeshStatus.Success, second.Status);        // (the run itself closes: this is the case the check is for)
                    var cube = new DPolyMesh();
                    foreach (int i in Enumerable.Range(0, 8)) cube.AppendVertex(i & 1, (i >> 1) & 1, (i >> 2) & 1);
                    foreach (int[] f in new[] { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } })
                        cube.AppendFace(new List<int>(f), 0);
                    second.Result = cube;
                }
            };
            q.Compute();
            Assert.Equal(1, probed);
            Assert.Equal(QuadRemeshStatus.NoFaces, q.Status);
            Assert.Equal(0.0, q.AdaptedEdgeLength);
            Assert.Equal(edge, q.TargetEdgeLength);
            Assert.Equal(HashOf(off), HashOf(q));
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory, MemberData(nameof(Frames))]
        public void AdaptedRun_IsInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 m = Slab(2.0, 32);
            double edge = 0.06 * m.GetBounds().DiagonalLength;
            QuadRemesher baseQr = Run(new DMesh3(m), edge, adapted: true);
            QuadBooleanScenarioShapes.AssertClosed(baseQr, 2, "identity");
            QuadRemesher qr = Run(Invariance.Transformed(m, sim), sim.Scale * edge, adapted: true);
            if (sim.IsExact) {
                QuadBooleanScenarioShapes.AssertClosed(qr, 2, frame);
                Assert.Equal(baseQr.AdaptedEdgeLength * sim.Scale, qr.AdaptedEdgeLength);
                Assert.Equal(QuadBooleanScenarioShapes.Hash(baseQr.Result), QuadBooleanScenarioShapes.Hash(qr.Result, sim.Scale));
            } else if (qr.Status == QuadRemeshStatus.Success) {
                PolyMeshMetrics b = PolyMeshMetrics.Compute(qr.Result);
                Assert.Equal(0, b.BoundaryVertices);
                Assert.Equal(2, b.EulerCharacteristic);
            }
        }

        // reuse (Compute twice on one instance), determinism (repeated runs) and serial equals parallel
        [Fact]
        public void AdaptedRun_IsReusableDeterministicAndSerialEqualsParallel()
        {
            DMesh3 m = Slab(2.0, 32);
            double edge = 0.06 * m.GetBounds().DiagonalLength;
            QuadRemesher first = Run(new DMesh3(m), edge, adapted: true);
            Assert.True(first.AdaptedEdgeLength > 0);
            ulong h = HashOf(first); double used = first.AdaptedEdgeLength;
            first.Compute();
            Assert.Equal(used, first.AdaptedEdgeLength);
            Assert.Equal(h, HashOf(first));
            Assert.Equal(h, HashOf(Run(new DMesh3(m), edge, adapted: true)));
            Assert.Equal(h, HashOf(Run(new DMesh3(m), edge, adapted: true, parallel: false)));
            first.RetryAdaptedEdge = false;
            first.Compute();
            Assert.Equal(0.0, first.AdaptedEdgeLength);
            Assert.Equal(QuadRemeshStatus.NoFaces, first.Status);
        }

        // combined with RetryFinerScales: the finer scales come first (the cheaper); where they close the input the adapted edge is not used and the result is theirs bit for bit
        [Theory, MemberData(nameof(Refused))]
        public void WithTheFinerScales_TheFinerRunComesFirst(double z, int n, double rel)
        {
            DMesh3 m = Slab(z, n);
            double edge = rel * m.GetBounds().DiagonalLength;
            var both = new QuadRemesher(new DMesh3(m)) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, TargetEdgeLength = edge, RetryFinerScales = true, RetryAdaptedEdge = true };
            both.Compute();
            var finerOnly = new QuadRemesher(new DMesh3(m)) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, TargetEdgeLength = edge, RetryFinerScales = true };
            finerOnly.Compute();
            Assert.Equal(QuadRemeshStatus.Success, both.Status);
            QuadBooleanScenarioShapes.AssertClosed(both, 2, "slab");
            if (finerOnly.Status == QuadRemeshStatus.Success) {
                Assert.Equal(0.0, both.AdaptedEdgeLength);
                Assert.Equal(finerOnly.FinerScale, both.FinerScale);
                Assert.Equal(HashOf(finerOnly), HashOf(both));
            } else
                Assert.True(both.AdaptedEdgeLength > 0);
        }
    }
}
