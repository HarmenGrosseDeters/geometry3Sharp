using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Bit-identity, cap-boundary, stamp-isolation, invariance, reuse, determinism, and allocation tests for
    /// proportional-to-ties D18 canonicalization in <see cref="DelaunayKernel2.CanonicalizeTies"/> (#2220 M1 TieFan).
    /// </summary>
    public class DelaunayMesh2TieFanTests
    {
        static DelaunayKernel2 BuildKernel(Vector2d[] pts, int smallTieCap)
        {
            int n = pts.Length;
            int[] order = DelaunayKernel2.InsertionOrder(pts);
            var x = new double[n];
            var y = new double[n];
            for (int r = 0; r < n; ++r) { x[r] = pts[order[r]].x; y[r] = pts[order[r]].y; }
            var k = new DelaunayKernel2(x, y, order) { SmallTieCap = smallTieCap };
            Assert.True(k.Build(default));
            return k;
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

        static Vector2d[] MakeMixedCocircularAndRandom(int randomCount, bool includeLargeCircle)
        {
            var pts = new List<Vector2d>();
            ulong s = 0x2545F4914F6CDD1DUL ^ (ulong)randomCount;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }

            // General-position points in [10, 90]^2
            for (int i = 0; i < randomCount; ++i)
                pts.Add(new Vector2d(10.0 + 80.0 * Next(), 10.0 + 80.0 * Next()));

            // Disjoint cocircular quad on the hull (touches ghost triangles)
            pts.Add(new Vector2d(-50.0, -50.0));
            pts.Add(new Vector2d(-40.0, -50.0));
            pts.Add(new Vector2d(-40.0, -40.0));
            pts.Add(new Vector2d(-50.0, -40.0));

            // Disjoint 20-vertex cocircular polygon far outside the random cloud (integer points on circle r = 25)
            int[] px = { 25, 24, 20, 15, 7, 0, -7, -15, -20, -24, -25, -24, -20, -15, -7, 0, 7, 15, 20, 24 };
            int[] py = { 0, 7, 15, 20, 24, 25, 24, 20, 15, 7, 0, -7, -15, -20, -24, -25, -24, -20, -15, -7 };
            for (int i = 0; i < px.Length; ++i)
                pts.Add(new Vector2d(200.0 + px[i], 200.0 + py[i]));

            // Large cocircular cell (> 64 boundary vertices to force EnsureTemp growth 64 -> 128 -> 256 in Fan):
            // R = 5^2 * 13 * 17 = 5525 has 180 exact integer points on x^2 + y^2 = R^2 (R^2 = 30,525,625 < 2^25).
            if (includeLargeCircle) {
                const long R = 5525;
                long R2 = R * R;
                var onCircle = new List<(long x, long y)>();
                for (long a = 0; a <= R; ++a) {
                    long rem = R2 - a * a;
                    long b = (long)Math.Round(Math.Sqrt(rem));
                    if (b * b == rem) {
                        onCircle.Add((a, b));
                        if (a != 0) onCircle.Add((-a, b));
                        if (b != 0) onCircle.Add((a, -b));
                        if (a != 0 && b != 0) onCircle.Add((-a, -b));
                    }
                }
                Assert.True(onCircle.Count > 128, "expected >128 exact cocircular points, got " + onCircle.Count);
                foreach (var p in onCircle)
                    pts.Add(new Vector2d(-50000.0 + p.x, 50000.0 + p.y));
            }
            return pts.ToArray();
        }

        [Fact]
        public void SmallTiePath_MatchesDensePathSlotForSlot_AcrossQuadsPolygonsHullAndLargeCircle()
        {
            var pts = MakeMixedCocircularAndRandom(400, includeLargeCircle: true);

            var smallK = BuildKernel(pts, DelaunayKernel2.DefaultSmallTieCap);
            int smallTies = smallK.CanonicalizeTies(out string smallFail);
            Assert.Null(smallFail);
            Assert.True(smallTies > 128, "expected >128 ties, got " + smallTies);
            Assert.True(smallK.LastCanonicalizeUsedSmallTiePath, "expected small-tie path");

            var denseK = BuildKernel(pts, smallTieCap: 0);
            int denseTies = denseK.CanonicalizeTies(out string denseFail);
            Assert.Null(denseFail);
            Assert.Equal(smallTies, denseTies);
            Assert.False(denseK.LastCanonicalizeUsedSmallTiePath, "expected dense-tie path");

            AssertKernelsSlotIdentical(denseK, smallK, "mixed-with-large-circle");

            // Also verify int.MaxValue cap does not overflow 2 * smallCap during tieEdges growth (Finding 1)
            var maxCapK = BuildKernel(pts, smallTieCap: int.MaxValue);
            Assert.Equal(smallTies, maxCapK.CanonicalizeTies(out string maxFail));
            Assert.Null(maxFail);
            Assert.True(maxCapK.LastCanonicalizeUsedSmallTiePath);
            AssertKernelsSlotIdentical(denseK, maxCapK, "int-maxvalue-cap");

            // Also confirm full DelaunayMesh2.Compute output is valid
            var res = new DelaunayMesh2().Compute(pts);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.True(res.Mesh.IsValid(out string why), why);
        }

        [Fact]
        public void DefaultSmallTieCap_BoundaryAt4096AndJustPast4096_SwitchCleanlyAndMatchSlotForSlot()
        {
            // Pin shipped default cap (checklist class 6)
            Assert.Equal(4096, DelaunayKernel2.DefaultSmallTieCap);

            // 0 ties: LastCanonicalizeUsedSmallTiePath remains false
            var zeroPts = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0.3, 1.1), new Vector2d(0.4, 0.3) };
            var zeroK = BuildKernel(zeroPts, DelaunayKernel2.DefaultSmallTieCap);
            Assert.Equal(0, zeroK.CanonicalizeTies(out string f0));
            Assert.Null(f0);
            Assert.False(zeroK.LastCanonicalizeUsedSmallTiePath);

            // Non-power-of-two cap > 16 (cap = 17: clamps resize 32 -> 34) and small cap < 16 (cap = 1)
            // 5x5 grid has 16 squares (16 ties); adding 1 or 2 unit squares gives 17 and 18 ties.
            var g5 = new List<Vector2d>(MakeGrid(5));
            g5.Add(new Vector2d(5, 0)); g5.Add(new Vector2d(5, 1)); // 17 ties
            var k17At = BuildKernel(g5.ToArray(), smallTieCap: 17);
            Assert.Equal(17, k17At.CanonicalizeTies(out _));
            Assert.True(k17At.LastCanonicalizeUsedSmallTiePath);
            var k17Dense = BuildKernel(g5.ToArray(), smallTieCap: 0);
            Assert.Equal(17, k17Dense.CanonicalizeTies(out _));
            AssertKernelsSlotIdentical(k17Dense, k17At, "non-pow2-cap-17-at");

            g5.Add(new Vector2d(5, 2)); // 18 ties (> 17 -> transitions to dense)
            var k17Past = BuildKernel(g5.ToArray(), smallTieCap: 17);
            Assert.Equal(18, k17Past.CanonicalizeTies(out _));
            Assert.False(k17Past.LastCanonicalizeUsedSmallTiePath);
            var k17PastSmall = BuildKernel(g5.ToArray(), smallTieCap: 18);
            Assert.Equal(18, k17PastSmall.CanonicalizeTies(out _));
            Assert.True(k17PastSmall.LastCanonicalizeUsedSmallTiePath);
            AssertKernelsSlotIdentical(k17Past, k17PastSmall, "non-pow2-cap-17-past");

            var kCap1 = BuildKernel(MakeGrid(5), smallTieCap: 1);
            Assert.Equal(16, kCap1.CanonicalizeTies(out _));
            Assert.False(kCap1.LastCanonicalizeUsedSmallTiePath);
            var kCap1Dense = BuildKernel(MakeGrid(5), smallTieCap: 0);
            Assert.Equal(16, kCap1Dense.CanonicalizeTies(out _));
            AssertKernelsSlotIdentical(kCap1Dense, kCap1, "cap-1-transition");

            // 65x65 grid has 64*64 = 4,096 cocircular unit squares -> exactly 4,096 tie edges (AT cap: small path)
            var atCapPts = MakeGrid(65);
            var atCapSmall = BuildKernel(atCapPts, DelaunayKernel2.DefaultSmallTieCap);
            int tiesAtCap = atCapSmall.CanonicalizeTies(out string f1);
            Assert.Null(f1);
            Assert.Equal(4096, tiesAtCap);
            Assert.True(atCapSmall.LastCanonicalizeUsedSmallTiePath, "ties == DefaultSmallTieCap must use small-tie path");

            var atCapDense = BuildKernel(atCapPts, smallTieCap: 0);
            Assert.Equal(4096, atCapDense.CanonicalizeTies(out string f2));
            Assert.Null(f2);
            Assert.False(atCapDense.LastCanonicalizeUsedSmallTiePath);
            AssertKernelsSlotIdentical(atCapDense, atCapSmall, "at-cap-4096");

            // 65x65 grid + 1 extra unit square = 4,097 tie edges (JUST PAST cap: transitions mid-loop to dense path)
            var pastCapList = new List<Vector2d>(atCapPts);
            pastCapList.Add(new Vector2d(65, 0));
            pastCapList.Add(new Vector2d(65, 1));
            var pastCapPts = pastCapList.ToArray();
            var pastCapDefault = BuildKernel(pastCapPts, DelaunayKernel2.DefaultSmallTieCap);
            int tiesPastCap = pastCapDefault.CanonicalizeTies(out string f3);
            Assert.Null(f3);
            Assert.Equal(4097, tiesPastCap);
            Assert.False(pastCapDefault.LastCanonicalizeUsedSmallTiePath, "ties == DefaultSmallTieCap + 1 must transition to dense path");

            var pastCapSmallForced = BuildKernel(pastCapPts, smallTieCap: 10000);
            Assert.Equal(4097, pastCapSmallForced.CanonicalizeTies(out string f4));
            Assert.Null(f4);
            Assert.True(pastCapSmallForced.LastCanonicalizeUsedSmallTiePath);
            AssertKernelsSlotIdentical(pastCapDefault, pastCapSmallForced, "past-cap-4097");

            // Also verify full mesh validity on both sides of the cap
            var resPast = new DelaunayMesh2().Compute(pastCapPts);
            Assert.Equal(Triangulation2Status.Success, resPast.Status);
            Assert.True(resPast.Mesh.IsValid(out string why), why);
        }

        [Fact]
        public void SmallTiePath_CleansMarkScratchAndIsIdempotentOnRepeatCall()
        {
            // A 5x5 grid has 25 points (Build runs 22 inserts => stamp = 22) and 32 real triangles (all in ties => m = 32).
            // CanonicalizeSmallTies uses st = 23 and writes local indices 0..31 into mark[]; indices 24..31 exceed stamp = 23
            // and would collide with subsequent Cavity / RecoverEdgeCavity stamps if the finally cleanup loop were omitted.
            var grid = MakeGrid(5);
            var k = BuildKernel(grid, DelaunayKernel2.DefaultSmallTieCap);
            int ties = k.CanonicalizeTies(out string fail);
            Assert.Null(fail);
            Assert.Equal(16, ties);
            Assert.True(k.LastCanonicalizeUsedSmallTiePath);
            Assert.False(k.HasMarkAboveStampForTests(), "CanonicalizeSmallTies left local indices > stamp in mark[]");

            // A second CanonicalizeTies call on the same kernel must stay idempotent and leave mark[] clean.
            int ties2 = k.CanonicalizeTies(out string fail2);
            Assert.Null(fail2);
            Assert.Equal(16, ties2);
            Assert.True(k.LastCanonicalizeUsedSmallTiePath);
            Assert.False(k.HasMarkAboveStampForTests(), "second CanonicalizeSmallTies left local indices > stamp in mark[]");
        }

        static Vector2d[] MakeUtmHullCocircular()
        {
            var pts = new List<Vector2d>();
            ulong s = 0x9E3779B97F4A7C15UL;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int i = 0; i < 200; ++i)
                pts.Add(new Vector2d(500000.0 + Math.Floor(Next() * 5000.0) / 100.0, 5700000.0 + Math.Floor(Next() * 5000.0) / 100.0));
            // 36 exact integer points on (x - 500200)^2 + (y - 5700200)^2 = 65^2 (on the NE convex hull, zero trig)
            const int R = 65, R2 = R * R;
            for (int a = 0; a <= R; ++a) {
                int rem = R2 - a * a;
                int b = (int)Math.Round(Math.Sqrt(rem));
                if (b * b == rem) {
                    pts.Add(new Vector2d(500200.0 + a, 5700200.0 + b));
                    if (a != 0) pts.Add(new Vector2d(500200.0 - a, 5700200.0 + b));
                    if (b != 0) pts.Add(new Vector2d(500200.0 + a, 5700200.0 - b));
                    if (a != 0 && b != 0) pts.Add(new Vector2d(500200.0 - a, 5700200.0 - b));
                }
            }
            return pts.ToArray();
        }

        static string Sha256Mesh(Triangulation2Result res)
        {
            using (var ms = new MemoryStream()) {
                using (var bw = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    bw.Write((int)res.Status);
                    var m = res.Mesh;
                    bw.Write(m.Vertices.Count);
                    for (int i = 0; i < m.Vertices.Count; ++i) {
                        bw.Write(BitConverter.DoubleToInt64Bits(m.Vertices[i].x));
                        bw.Write(BitConverter.DoubleToInt64Bits(m.Vertices[i].y));
                    }
                    bw.Write(m.InputToVertex.Count);
                    for (int i = 0; i < m.InputToVertex.Count; ++i) bw.Write(m.InputToVertex[i]);
                    bw.Write(m.TriangleCount);
                    for (int t = 0; t < m.TriangleCount; ++t) {
                        var tr = m.Triangles[t];
                        bw.Write(tr.a); bw.Write(tr.b); bw.Write(tr.c);
                        var nb = m.Neighbours[t];
                        bw.Write(nb.a); bw.Write(nb.b); bw.Write(nb.c);
                    }
                }
                ms.Position = 0;
                using (var sha = SHA256.Create())
                    return BitConverter.ToString(sha.ComputeHash(ms)).Replace("-", "");
            }
        }

        [Fact]
        public void Output_MatchesPinnedMasterSha256Hashes()
        {
            // SHA-256 hashes of Status, Vertices, InputToVertex, Triangles, Neighbours computed on origin/master (64f5532f)
            // before any TieFan change: pins both the small-tie path (<= 4096 ties) and the dense-tie path (> 4096 ties).
            var pinned = new (string name, Vector2d[] pts, bool expectSmallPath, int minTies, string masterSha256)[] {
                ("grid-65", MakeGrid(65), true, 4096, "C3EFD6E7D1C83518624218C981DF5260821CBA930B56F69497BC766B3E0AB116"),
                ("grid-66", MakeGrid(66), false, 4225, "7FFC4BDE6BB0EA6B2346B8AED4530541D9C2FE1136B85659BCE7A4D72598BDE9"),
                ("mixed-400-circle", MakeMixedCocircularAndRandom(400, includeLargeCircle: true), true, 128, "D2ADEDBFA03ACA24FAAF99EF623B8160813D408A1FC80810EDB0DAAF5A18B49B"),
                ("utm-hull-36gon", MakeUtmHullCocircular(), true, 33, "59E2EDE3EB3AE753ADE7DE324188EB10F6CFA518B4037D2E03FE840146ACD5DC"),
            };

            foreach (var c in pinned) {
                var res = new DelaunayMesh2().Compute(c.pts);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                Assert.True(res.Mesh.IsValid(out string why), $"{c.name}: {why}");
                Assert.Equal(c.masterSha256, Sha256Mesh(res));

                // Also verify expected path selection and slot-for-slot agreement with the opposite path on the kernel
                var kDefault = BuildKernel(c.pts, DelaunayKernel2.DefaultSmallTieCap);
                int ties = kDefault.CanonicalizeTies(out string fail);
                Assert.Null(fail);
                Assert.True(ties >= c.minTies, $"{c.name}: expected >={c.minTies} ties, got {ties}");
                Assert.Equal(c.expectSmallPath, kDefault.LastCanonicalizeUsedSmallTiePath);
                var kOther = BuildKernel(c.pts, c.expectSmallPath ? 0 : 10000);
                Assert.Equal(ties, kOther.CanonicalizeTies(out _));
                AssertKernelsSlotIdentical(kOther, kDefault, c.name);
            }
        }

        public static IEnumerable<object[]> Similarities() => Similarity.All2D().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Similarities))]
        public void TieFan_UnderSimilarityAll2D_ValidAndExactOnPow2Scales(string name)
        {
            var s = Similarity.All2D().First(x => x.Name == name);
            var basePts = MakeMixedCocircularAndRandom(150, includeLargeCircle: false);
            var moved = new Vector2d[basePts.Length];
            for (int i = 0; i < basePts.Length; ++i) moved[i] = s.Apply2d(basePts[i]);

            var res = new DelaunayMesh2().Compute(moved);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.True(res.Mesh.TriangleCount > 0);
            Assert.True(res.Mesh.IsValid(out string why), $"{name}: {why}");

            if (s.IsExact) {
                var baseRes = new DelaunayMesh2().Compute(basePts);
                Assert.Equal(baseRes.Mesh.Triangles.Count, res.Mesh.Triangles.Count);
                Assert.Equal(baseRes.Mesh.Vertices.Count, res.Mesh.Vertices.Count);
                for (int t = 0; t < baseRes.Mesh.Triangles.Count; ++t) {
                    Assert.Equal(baseRes.Mesh.Triangles[t], res.Mesh.Triangles[t]);
                    Assert.Equal(baseRes.Mesh.Neighbours[t], res.Mesh.Neighbours[t]);
                }
                for (int i = 0; i < baseRes.Mesh.Vertices.Count; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Mesh.Vertices[i].x * s.Scale), BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Mesh.Vertices[i].y * s.Scale), BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[i].y));
                }
            }
        }

        [Fact]
        public void TieFan_ReuseAndParallelRuns_BitIdentical()
        {
            var pts = MakeMixedCocircularAndRandom(200, includeLargeCircle: false);
            var other = MakeGrid(12);
            var mesher = new DelaunayMesh2();

            var r1 = mesher.Compute(pts);
            Assert.Equal(Triangulation2Status.Success, r1.Status);
            Assert.True(r1.Mesh.IsValid(out string w1), w1);

            mesher.Compute(other);
            var r2 = mesher.Compute(pts);
            Assert.Equal(r1.Mesh.Triangles.Count, r2.Mesh.Triangles.Count);
            for (int t = 0; t < r1.Mesh.Triangles.Count; ++t) {
                Assert.Equal(r1.Mesh.Triangles[t], r2.Mesh.Triangles[t]);
                Assert.Equal(r1.Mesh.Neighbours[t], r2.Mesh.Neighbours[t]);
            }

            var results = new Triangulation2Result[8];
            Parallel.For(0, 8, i => results[i] = mesher.Compute(pts));
            for (int i = 0; i < 8; ++i) {
                Assert.Equal(r1.Mesh.Triangles.Count, results[i].Mesh.Triangles.Count);
                for (int t = 0; t < r1.Mesh.Triangles.Count; ++t) {
                    Assert.Equal(r1.Mesh.Triangles[t], results[i].Mesh.Triangles[t]);
                    Assert.Equal(r1.Mesh.Neighbours[t], results[i].Mesh.Neighbours[t]);
                }
            }
        }

#if NET8_0_OR_GREATER
        [Fact]
        public void SingleTieInLargeMesh_AllocatesProportionalToTiesNotSlots()
        {
            // 65,536 general-position points (~131k triangle slots) + 1 single cocircular quad on the hull.
            // Old code allocated 4*slots + 2*N ints (~2.6 MiB) for that 1 tie; proportional path allocates < 1 KiB.
            const int n = 65536;
            var pts = new Vector2d[n + 4];
            ulong s = 0x2545F4914F6CDD1DUL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int i = 0; i < n; ++i) pts[i] = new Vector2d(Next(), Next());
            pts[n] = new Vector2d(-2.0, -2.0);
            pts[n + 1] = new Vector2d(-1.0, -2.0);
            pts[n + 2] = new Vector2d(-1.0, -1.0);
            pts[n + 3] = new Vector2d(-2.0, -1.0);

            // Warm up JIT
            var warm = BuildKernel(pts, DelaunayKernel2.DefaultSmallTieCap);
            Assert.Equal(1, warm.CanonicalizeTies(out _));

            var kSmall = BuildKernel(pts, DelaunayKernel2.DefaultSmallTieCap);
            long b0 = GC.GetAllocatedBytesForCurrentThread();
            int tSmall = kSmall.CanonicalizeTies(out string f0);
            long allocSmall = GC.GetAllocatedBytesForCurrentThread() - b0;
            Assert.Null(f0);
            Assert.Equal(1, tSmall);
            Assert.True(kSmall.LastCanonicalizeUsedSmallTiePath);

            var kDense = BuildKernel(pts, smallTieCap: 0);
            long b1 = GC.GetAllocatedBytesForCurrentThread();
            int tDense = kDense.CanonicalizeTies(out string f1);
            long allocDense = GC.GetAllocatedBytesForCurrentThread() - b1;
            Assert.Null(f1);
            Assert.Equal(1, tDense);
            Assert.False(kDense.LastCanonicalizeUsedSmallTiePath);

            AssertKernelsSlotIdentical(kDense, kSmall, "single-tie-65k");
            // Small-tie path must allocate < 16 KiB (actually ~256 bytes) vs dense path > 1.5 MiB
            Assert.True(allocSmall < 16384, $"small-tie CanonicalizeTies allocated {allocSmall} bytes (expected < 16 KiB)");
            Assert.True(allocDense > 1_500_000, $"dense-tie baseline allocated {allocDense} bytes (expected > 1.5 MB)");
        }
#endif
    }
}
