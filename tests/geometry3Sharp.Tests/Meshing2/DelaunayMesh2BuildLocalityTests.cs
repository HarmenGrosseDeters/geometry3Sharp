using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, boundary, stamp-wraparound, buffer-growth, invariance, reuse, and determinism tests for
    /// serial Build cache-locality and hot-loop changes (#2220 Lever B: single stamp array, interleaved
    /// <see cref="DelaunayKernel2.Pts"/>, and tightened <c>Locate</c>/<c>Cavity</c> inner loops).
    /// </summary>
    public class DelaunayMesh2BuildLocalityTests
    {
        static ulong HashTriangulation(Triangulation2Result res)
        {
            ulong h = 14695981039346656037UL;
            void Mix(ulong v) { h ^= v; h *= 1099511628211UL; }
            Mix((ulong)res.Status);
            var m = res.Mesh;
            if (m == null) return h;
            Mix((ulong)m.Vertices.Count);
            Mix((ulong)m.Triangles.Count);
            for (int i = 0; i < m.Vertices.Count; ++i) {
                Mix((ulong)BitConverter.DoubleToInt64Bits(m.Vertices[i].x));
                Mix((ulong)BitConverter.DoubleToInt64Bits(m.Vertices[i].y));
            }
            for (int i = 0; i < m.InputToVertex.Count; ++i)
                Mix((ulong)(uint)m.InputToVertex[i]);
            for (int i = 0; i < m.Triangles.Count; ++i) {
                var t = m.Triangles[i];
                Mix((ulong)(uint)t.a);
                Mix((ulong)(uint)t.b);
                Mix((ulong)(uint)t.c);
            }
            for (int i = 0; i < m.Neighbours.Count; ++i) {
                var nb = m.Neighbours[i];
                Mix((ulong)(uint)nb.a);
                Mix((ulong)(uint)nb.b);
                Mix((ulong)(uint)nb.c);
            }
            return h;
        }

        static void AssertKernelsSlotIdentical(DelaunayKernel2 expected, DelaunayKernel2 actual, string context)
        {
            Assert.Equal(expected.TriangleSlots, actual.TriangleSlots);
            int slots3 = 3 * expected.TriangleSlots;
            for (int i = 0; i < slots3; ++i) {
                Assert.True(expected.V[i] == actual.V[i], $"{context}: V[{i}] mismatch ({expected.V[i]} vs {actual.V[i]})");
                Assert.True(expected.H[i] == actual.H[i], $"{context}: H[{i}] mismatch ({expected.H[i]} vs {actual.H[i]})");
            }
        }

        static Vector2d[] MakeGrid(int side)
        {
            var pts = new Vector2d[side * side];
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i)
                    pts[j * side + i] = new Vector2d(i, j);
            return pts;
        }

        static Vector2d[] MakeUniform(int n, int seed = 17)
        {
            var rng = new Random(seed);
            var pts = new Vector2d[n];
            for (int i = 0; i < n; ++i) pts[i] = new Vector2d(rng.NextDouble(), rng.NextDouble());
            return pts;
        }

        [Fact]
        public void SingleStamp_WraparoundAtMaxValueBoundaries_MatchesFreshBuildSlotForSlot()
        {
            // Grid + jittered points exercise both Cavity (advances stamp by 2) and CanonicalizeSmallTies (negated ~i marks).
            var pts = new List<Vector2d>(MakeGrid(8));
            pts.AddRange(MakeUniform(80, seed: 23));
            var arr = pts.ToArray();
            int[] order = DelaunayKernel2.InsertionOrder(arr);
            var orderedPts = new Vector2d[arr.Length];
            for (int i = 0; i < arr.Length; ++i) orderedPts[i] = arr[order[i]];

            var baseline = new DelaunayKernel2((Vector2d[])orderedPts.Clone(), order);
            Assert.True(baseline.Build(CancellationToken.None));
            int baseTies = baseline.CanonicalizeTies(out string baseFail);
            Assert.Null(baseFail);
            Assert.True(baseTies > 0);
            Assert.True(baseline.LastCanonicalizeUsedSmallTiePath);
            Assert.False(baseline.HasMarkAboveStampForTests());

            // Pre-seed stamp right at the Cavity wraparound thresholds (int.MaxValue - 4, -3, -2, -1) so Build wraps mid-run.
            foreach (int initStamp in new[] { int.MaxValue - 4, int.MaxValue - 3, int.MaxValue - 2, int.MaxValue - 1 }) {
                var k = new DelaunayKernel2((Vector2d[])orderedPts.Clone(), order) { StampForTests = initStamp };
                Assert.True(k.Build(CancellationToken.None));
                Assert.False(k.HasMarkAboveStampForTests(), $"Build left stray marks after wraparound from {initStamp}");

                // Also force wraparound right at CanonicalizeSmallTies entry (int.MaxValue - 1 and int.MaxValue).
                foreach (int canonStamp in new[] { int.MaxValue - 1, int.MaxValue }) {
                    var kCopy = new DelaunayKernel2((Vector2d[])orderedPts.Clone(), order) { StampForTests = initStamp };
                    Assert.True(kCopy.Build(CancellationToken.None));
                    kCopy.StampForTests = canonStamp;
                    int ties = kCopy.CanonicalizeTies(out string fail);
                    Assert.Null(fail);
                    Assert.Equal(baseTies, ties);
                    Assert.True(kCopy.LastCanonicalizeUsedSmallTiePath);
                    Assert.Equal(1, kCopy.StampForTests);
                    Assert.False(kCopy.HasMarkAboveStampForTests(), $"CanonicalizeSmallTies left negative or out-of-range marks (initStamp={initStamp}, canonStamp={canonStamp})");
                    AssertKernelsSlotIdentical(baseline, kCopy, $"wraparound-{initStamp}-{canonStamp}");
                }
            }
        }

        [Fact]
        public void LargeCavity_AroundAndAboveInitial64SlotBuffers_GrowsCleanlyAndMatchesCanonical()
        {
            // Build an exact integer circle of 180 points on x^2 + y^2 = 5525^2, then test inserting the center (0, 0) last
            // for prefixes of size 62, 63, 64, 65, 66, and 180 (grows cavity[] and tmpU/V/Out[] past initial 64 capacity),
            // plus a cocircular comb triangulation where DFS pushes > 64 leaf triangles before unwinding (grows stack[]).
            const long R = 5525;
            long R2 = R * R;
            var circle = new List<Vector2d>();
            for (long a = 0; a <= R; ++a) {
                long rem = R2 - a * a;
                long b = (long)Math.Round(Math.Sqrt(rem));
                if (b * b == rem) {
                    circle.Add(new Vector2d(a, b));
                    if (a != 0) circle.Add(new Vector2d(-a, b));
                    if (b != 0) circle.Add(new Vector2d(a, -b));
                    if (a != 0 && b != 0) circle.Add(new Vector2d(-a, -b));
                }
            }
            circle.Sort((p, q) => Math.Atan2(p.y, p.x).CompareTo(Math.Atan2(q.y, q.x)));
            Assert.True(circle.Count >= 180, $"Expected >=180 circle points, got {circle.Count}");

            foreach (int kCount in new[] { 62, 63, 64, 65, 66, circle.Count }) {
                // Take kCount well-spaced points around the circle, followed by center (0, 0) as the final insertion.
                var pts = new Vector2d[kCount + 1];
                var input = new int[kCount + 1];
                for (int i = 0; i < kCount; ++i) {
                    pts[i] = circle[(int)((long)i * circle.Count / kCount)];
                    input[i] = i;
                }
                pts[kCount] = new Vector2d(0.0, 0.0);
                input[kCount] = kCount;

                // Direct kernel Build with explicit order (circle first, center last) guarantees one Cavity of size nc = kCount - 2.
                var k = new DelaunayKernel2(pts, input);
                Assert.True(k.Build(CancellationToken.None));
                int ties = k.CanonicalizeTies(out string fail);
                Assert.Null(fail);
                Assert.Equal(0, ties); // center splits the cocircular polygon into kCount radial triangles, no cocircular interior edge left
                Assert.False(k.HasMarkAboveStampForTests());

                // Compare published mesh against full DelaunayMesh2 (BRIO+Hilbert order): must produce the exact same valid triangulation.
                var resDirect = DelaunayMesh2.Publish(k, pts, true, null);
                Assert.Equal(Triangulation2Status.Success, resDirect.Status);
                Assert.True(resDirect.Mesh.IsValid(out string whyDirect), $"k={kCount}: {whyDirect}");
                Assert.Equal(kCount, resDirect.Mesh.Triangles.Count);

                var resAuto = new DelaunayMesh2().Compute(pts);
                Assert.Equal(Triangulation2Status.Success, resAuto.Status);
                Assert.True(resAuto.Mesh.IsValid(out string whyAuto), $"k={kCount} auto: {whyAuto}");
                var directSet = resDirect.Mesh.Triangles.OrderBy(t => t.a).ThenBy(t => t.b).ThenBy(t => t.c).ToArray();
                var autoSet = resAuto.Mesh.Triangles.OrderBy(t => t.a).ThenBy(t => t.b).ThenBy(t => t.c).ToArray();
                Assert.Equal(autoSet, directSet);
            }

            // Cocircular comb triangulation: insert 72 even circle points A_0..A_71 (forming a 70-triangle fan spine T_0..T_69),
            // then insert odd leaf points B_1..B_70 outside each spine hull edge A_j->A_{j+1}, then insert the centroid of
            // T_0 = (A_0, A_1, A_2). Every spine triangle has leaf on edge k=1 and next spine on edge k=2, so LIFO DFS in
            // Cavity pushes all 70 leaves onto stack[] before popping any of them (sp reaches > 64), exercising stack[] resize.
            const int spineCount = 72;
            var combPts = new List<Vector2d>(2 * spineCount);
            for (int j = 0; j < spineCount; ++j) combPts.Add(circle[2 * j]);
            for (int j = 1; j < spineCount - 1; ++j) combPts.Add(circle[2 * j + 1]);
            Vector2d seedInsideT0 = (circle[0] + circle[2] + circle[4]) / 3.0;
            combPts.Add(seedInsideT0);
            var combArr = combPts.ToArray();
            var combInput = Enumerable.Range(0, combArr.Length).ToArray();

            var kComb = new DelaunayKernel2((Vector2d[])combArr.Clone(), combInput);
            Assert.True(kComb.Build(CancellationToken.None));
            Assert.True(kComb.CanonicalizeTies(out string combFail) >= 0, combFail);
            Assert.False(kComb.HasMarkAboveStampForTests());

            var combDirect = DelaunayMesh2.Publish(kComb, combArr, true, null);
            var combAuto = new DelaunayMesh2().Compute(combArr);
            Assert.Equal(Triangulation2Status.Success, combDirect.Status);
            Assert.Equal(Triangulation2Status.Success, combAuto.Status);
            Assert.True(combDirect.Mesh.IsValid(out string whyComb), whyComb);
            Assert.Equal(
                combAuto.Mesh.Triangles.OrderBy(t => t.a).ThenBy(t => t.b).ThenBy(t => t.c).ToArray(),
                combDirect.Mesh.Triangles.OrderBy(t => t.a).ThenBy(t => t.b).ThenBy(t => t.c).ToArray());
        }

        [Fact]
        public void LocateAndCavity_GhostTransitionsAndAllCornerDuplicates_ProduceValidExactMapping()
        {
            // Expand the convex hull outward in concentric rings (forcing Locate and Cavity to visit ghosts with Infinite
            // in all three slots 0, 1, 2) and interleave exact duplicates of earlier points so Locate hits v0, v1, and v2.
            var pts = new List<Vector2d> {
                new Vector2d(0.0, 0.0),
                new Vector2d(2.0, 0.0),
                new Vector2d(1.0, 2.0),
            };
            for (int ring = 1; ring <= 8; ++ring) {
                double rad = 5.0 * ring;
                for (int i = 0; i < 16; ++i) {
                    double ang = 2.0 * Math.PI * i / 16.0 + 0.13 * ring;
                    pts.Add(new Vector2d(Math.Round(rad * Math.Cos(ang), 4), Math.Round(rad * Math.Sin(ang), 4)));
                }
            }
            int uniqueCount = pts.Count;
            // Append exact duplicates of every unique point (including the first 3 vertices)
            for (int i = 0; i < uniqueCount; ++i)
                pts.Add(pts[i]);
            // Also test negative zero normalization (-0.0 == +0.0)
            pts.Add(new Vector2d(-0.0, -0.0));

            // Test both explicit insertion order (kernel.Build directly) and DelaunayMesh2 serial/parallel
            var arr = pts.ToArray();
            var directOrder = Enumerable.Range(0, arr.Length).ToArray();
            var k = new DelaunayKernel2((Vector2d[])arr.Clone(), directOrder);
            Assert.True(k.Build(CancellationToken.None));
            Assert.True(k.CanonicalizeTies(out string fail) >= 0, fail);
            Assert.False(k.HasMarkAboveStampForTests());

            var resSer = new DelaunayMesh2 { MaxThreads = 1 }.Compute(arr);
            var resPar = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = 8 }.Compute(arr);
            Assert.Equal(Triangulation2Status.Success, resSer.Status);
            Assert.Equal(Triangulation2Status.Success, resPar.Status);
            Assert.True(resSer.Mesh.IsValid(out string why), why);
            Assert.Equal(HashTriangulation(resSer), HashTriangulation(resPar));

            // Every duplicate index >= uniqueCount must map to the original index < uniqueCount.
            for (int i = 0; i < uniqueCount; ++i)
                Assert.Equal(i, resSer.Mesh.InputToVertex[uniqueCount + i]);
            Assert.Equal(0, resSer.Mesh.InputToVertex[2 * uniqueCount]);
        }

        static void AssertFiniteAndPositive(ConstrainedMesh2 mesh, string context)
        {
            Assert.True(mesh.TriangleCount > 0, $"{context}: expected triangles");
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                var v = mesh.Vertices[i];
                Assert.True(!double.IsNaN(v.x) && !double.IsInfinity(v.x) && !double.IsNaN(v.y) && !double.IsInfinity(v.y),
                    $"{context}: non-finite vertex {i}");
            }
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                var tri = mesh.Triangles[t];
                Assert.True(ExactPredicates.Orient2d(mesh.Vertices[tri.a], mesh.Vertices[tri.b], mesh.Vertices[tri.c]) > 0,
                    $"{context}: non-CCW triangle {t}");
            }
        }

        [Fact]
        public void InterleavedPts_SerialParallelReuseInvarianceAndM2M3EndToEnd_HoldBitIdentically()
        {
            // M1: serial == parallel across OrderAdversary, reuse across distinct inputs A -> B, and Similarity.All2D()
            var basePts = MakeUniform(512, seed: 31).Select(p =>
                new Vector2d(Math.Floor(p.x * (1 << 18)), Math.Floor(p.y * (1 << 18)))).ToArray();
            var otherPts = MakeGrid(12);

            var reusedMesher = new DelaunayMesh2 { MaxThreads = 1 };
            var serOther = reusedMesher.Compute(otherPts);
            Assert.Equal(Triangulation2Status.Success, serOther.Status);
            var ser1 = reusedMesher.Compute(basePts);
            var freshBase = new DelaunayMesh2 { MaxThreads = 1 }.Compute(basePts);
            Assert.Equal(Triangulation2Status.Success, ser1.Status);
            Assert.True(ser1.Mesh.IsValid(out string why1), why1);
            ulong hBase = HashTriangulation(freshBase);
            Assert.Equal(hBase, HashTriangulation(ser1));

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int dir in new[] { 1, -1 }) {
                    gParallel.SerialOrderOnThisThread = dir;
                    var par = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = 16 }.Compute(basePts);
                    Assert.Equal(Triangulation2Status.Success, par.Status);
                    Assert.Equal(hBase, HashTriangulation(par));
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }

            foreach (var sim in Similarity.All2D()) {
                var moved = new Vector2d[basePts.Length];
                for (int i = 0; i < basePts.Length; ++i)
                    moved[i] = sim.Apply2d(basePts[i]);
                var rSer = new DelaunayMesh2 { MaxThreads = 1 }.Compute(moved);
                var rPar = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = 8 }.Compute(moved);
                Assert.Equal(Triangulation2Status.Success, rSer.Status);
                Assert.True(rSer.Mesh.IsValid(out string whySim), sim.Name + ": " + whySim);
                Assert.Equal(HashTriangulation(rSer), HashTriangulation(rPar));
                if (sim.IsExact)
                    Assert.Equal(ser1.Mesh.Triangles, rSer.Mesh.Triangles);
            }

            // M2 + ConstrainedMesh2.TryLocate (fullPts) + M3 QualityMesh2 (refinement, ODT/coarsening, MaxAngle, snap grid, heights)
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0, 0));
            input.Points.Add(new Vector2d(10, 0));
            input.Points.Add(new Vector2d(10, 8));
            input.Points.Add(new Vector2d(0, 8));
            input.Points.Add(new Vector2d(3, 3));
            input.Points.Add(new Vector2d(7, 3));
            input.Points.Add(new Vector2d(7, 5));
            input.Points.Add(new Vector2d(3, 5));
            input.Heights = new List<double> { 0.0, 1.0, 2.0, 1.0, 0.5, 0.5, 0.5, 0.5 };
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, hole: false, marker: 1));
            input.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, hole: true, marker: 2));
            input.Segments.Add(new Mesh2Segment(0, 2, marker: 3));
            input.Segments.Add(new Mesh2Segment(1, 3, marker: 4));

            var cdt = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, cdt.Status);
            AssertFiniteAndPositive(cdt.Mesh, "cdt");
            Assert.True(cdt.Mesh.TryLocate(new Vector2d(1.0, 1.0), out int tidIn));
            Assert.True(tidIn >= 0);
            Assert.False(cdt.Mesh.TryLocate(new Vector2d(5.0, 4.0), out _)); // inside hole
            Assert.True(cdt.Mesh.TryLocate(new Vector2d(0.0, 0.0), out int tidVert));
            Assert.True(tidVert >= 0);

            var altInput = new ConstrainedMesh2Input();
            altInput.Points.Add(new Vector2d(0, 0));
            altInput.Points.Add(new Vector2d(4, 0));
            altInput.Points.Add(new Vector2d(4, 4));
            altInput.Points.Add(new Vector2d(0, 4));
            altInput.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, hole: false, marker: 1));

            var qm = new QualityMesh2 {
                MinAngle = 25.0,
                MaxAngle = 120.0,
                MaxArea = 0.5,
                SmoothingPasses = 2,
                CoarseningRounds = 3
            };
            Assert.Equal(Triangulation2Status.Success, qm.Compute(altInput).Status);
            var qResReused = qm.Compute(input);
            var qResFresh = new QualityMesh2 {
                MinAngle = 25.0,
                MaxAngle = 120.0,
                MaxArea = 0.5,
                SmoothingPasses = 2,
                CoarseningRounds = 3
            }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, qResReused.Status);
            AssertFiniteAndPositive(qResReused.Mesh, "quality-reused");
            Assert.Equal(qResFresh.Mesh.Triangles, qResReused.Mesh.Triangles);
            Assert.Equal(qResFresh.Mesh.Vertices, qResReused.Mesh.Vertices);
            Assert.Equal(qResFresh.Mesh.Heights, qResReused.Mesh.Heights);

            // Snap-grid QualityMesh2 exercises TrianglesNear / HasConstraintNear using k.Pts and WithInputCount (fullPts)
            var qSnap = new QualityMesh2 { MinAngle = 20.0, SnapTolerance = 0.05, SmoothingPasses = 1 }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, qSnap.Status);
            AssertFiniteAndPositive(qSnap.Mesh, "quality-snap");
            Assert.True(qSnap.Mesh.TryLocate(new Vector2d(1.0, 1.0), out int tidSnap));
            Assert.True(tidSnap >= 0);
        }
    }
}
