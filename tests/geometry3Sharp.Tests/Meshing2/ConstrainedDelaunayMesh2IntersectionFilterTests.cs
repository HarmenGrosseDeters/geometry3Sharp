using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Differential, boundary, invariance, reuse, and allocation tests for the certified double-word crossing filter
    /// <see cref="ConstrainedDelaunayMesh2.Builder.TryIntersectionFast"/> (#2220 Lever A,
    /// docs/internal/design/CDT_M2_INTERSECTION_FILTER.md).
    /// </summary>
    public class ConstrainedDelaunayMesh2IntersectionFilterTests
    {
        static void AssertBitEqual(Vector2d expected, Vector2d actual, string context)
        {
            long ex = BitConverter.DoubleToInt64Bits(expected.x);
            long ey = BitConverter.DoubleToInt64Bits(expected.y);
            long ax = BitConverter.DoubleToInt64Bits(actual.x);
            long ay = BitConverter.DoubleToInt64Bits(actual.y);
            Assert.True(ex == ax && ey == ay,
                $"{context}: expected ({expected.x:R} [0x{ex:X16}], {expected.y:R} [0x{ey:X16}]), actual ({actual.x:R} [0x{ax:X16}], {actual.y:R} [0x{ay:X16}])");
        }

        static bool CheckPair(Vector2d a, Vector2d b, Vector2d c, Vector2d d, string context)
        {
            Vector2d exact = ConstrainedDelaunayMesh2.Builder.IntersectionExact(a, b, c, d);
            bool fastOk = ConstrainedDelaunayMesh2.Builder.TryIntersectionFast(a, b, c, d, out Vector2d fast);
            if (fastOk) AssertBitEqual(exact, fast, context + " [fast]");
            Vector2d combined = ConstrainedDelaunayMesh2.Builder.Intersection(a, b, c, d);
            AssertBitEqual(exact, combined, context + " [combined]");
            return fastOk;
        }

        [Fact]
        public void TryIntersectionFast_MatchesRatioToDouble_OnRandomUtmAndExtremeScales()
        {
            ulong s = 0x517CC1B727220A95UL;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }

            // 1. 10,000 random crossings in [0, 1]^2
            int fastHits = 0, total = 0;
            for (int i = 0; i < 10000; ++i) {
                var a = new Vector2d(Next(), Next());
                var b = new Vector2d(Next(), Next());
                var c = new Vector2d(Next(), Next());
                var d = new Vector2d(Next(), Next());
                if (ExactPredicates.Orient2d(a, b, c) == ExactPredicates.Orient2d(a, b, d)) continue;
                if (ExactPredicates.Orient2d(c, d, a) == ExactPredicates.Orient2d(c, d, b)) continue;
                ++total;
                if (CheckPair(a, b, c, d, $"unit[{i}]")) ++fastHits;
            }
            Assert.True(total > 1500, "enough random crossings: " + total);
            Assert.True(fastHits * 1000 >= total * 999, $"fast hit rate {fastHits}/{total} on [0,1]^2");

            // 2. 2,000 UTM-offset crossings (~500000, ~5700000) with short cm-scale segments
            int utmHits = 0, utmTotal = 0;
            for (int i = 0; i < 2000; ++i) {
                double ox = 500000.0 + Math.Floor(Next() * 1000.0);
                double oy = 5700000.0 + Math.Floor(Next() * 1000.0);
                var a = new Vector2d(ox + Next(), oy + Next());
                var b = new Vector2d(ox + Next(), oy + Next());
                var c = new Vector2d(ox + Next(), oy + Next());
                var d = new Vector2d(ox + Next(), oy + Next());
                if (ExactPredicates.Orient2d(a, b, c) == ExactPredicates.Orient2d(a, b, d)) continue;
                if (ExactPredicates.Orient2d(c, d, a) == ExactPredicates.Orient2d(c, d, b)) continue;
                ++utmTotal;
                if (CheckPair(a, b, c, d, $"utm[{i}]")) ++utmHits;
            }
            Assert.True(utmTotal > 250, "enough UTM crossings: " + utmTotal);
            Assert.True(utmHits * 1000 >= utmTotal * 999, $"fast hit rate {utmHits}/{utmTotal} on UTM");

            // 3. Wide scale sweep: product overflow (> 2^480 at 2^245 -> clean fallback), near CoordinateLimit (1e68, 2^220),
            //    tiny in-range (2^-180, keeping Div's 2^-104*scale^2 residual >= 2^-480), below residual range (2^-220),
            //    below product range (2^-260), and subnormal (2^-1030).
            foreach (int exp in new[] { 245, 220, 60, 0, -60, -180, -220, -260, -500, -1030 }) {
                double sc = ExactPoint3.ScaleB(1.0, exp);
                var a = new Vector2d(1.125 * sc, 0.25 * sc);
                var b = new Vector2d(2.75 * sc, 3.5 * sc);
                var c = new Vector2d(0.5 * sc, 2.875 * sc);
                var d = new Vector2d(3.25 * sc, 0.75 * sc);
                bool ok = CheckPair(a, b, c, d, $"scale[2^{exp}]");
                if (exp >= -180 && exp <= 220) Assert.True(ok, $"expected fast path at 2^{exp}");
                if (exp >= 245 || exp <= -260) Assert.False(ok, $"expected fallback outside DoubleWord product range at 2^{exp}");
            }
            Assert.True(CheckPair(
                new Vector2d(1.125e68, 0.25e68), new Vector2d(2.75e68, 3.5e68),
                new Vector2d(0.5e68, 2.875e68), new Vector2d(3.25e68, 0.75e68), "scale[1e68]"),
                "expected fast path near CoordinateLimit (1e68)");

            // 4. Mixed normal + subnormal (2^-1074) and out-of-range offset (> 2^480) where differences stay in-range
            CheckPair(new Vector2d(1.0, 0.0), new Vector2d(double.Epsilon, 1.0),
                new Vector2d(0.0, 0.5), new Vector2d(2.0, 0.5), "subnormal-mixed-x");
            CheckPair(new Vector2d(0.0, 1.0), new Vector2d(1.0, double.Epsilon),
                new Vector2d(0.5, 0.0), new Vector2d(0.5, 2.0), "subnormal-mixed-y");
            double huge = ExactPoint3.ScaleB(1.0, 481), step = ExactPoint3.ScaleB(1.0, 430);
            Assert.False(CheckPair(new Vector2d(huge, 0.0), new Vector2d(huge, 1.0),
                new Vector2d(huge - step, 0.5), new Vector2d(huge + step, 0.5), "out-of-range-ax"));
            Assert.False(CheckPair(new Vector2d(0.0, huge), new Vector2d(1.0, huge),
                new Vector2d(0.5, huge - step), new Vector2d(0.5, huge + step), "out-of-range-ay"));

            // 5. Signed-zero and exact-zero crossings must return +0.0 (bit pattern 0x0000000000000000), never -0.0.
            var z1 = ConstrainedDelaunayMesh2.Builder.Intersection(
                new Vector2d(-0.0, -1.0), new Vector2d(-0.0, 1.0),
                new Vector2d(-1.0, -0.0), new Vector2d(1.0, -0.0));
            Assert.Equal(0L, BitConverter.DoubleToInt64Bits(z1.x));
            Assert.Equal(0L, BitConverter.DoubleToInt64Bits(z1.y));
            CheckPair(new Vector2d(-1, -1), new Vector2d(1, 1), new Vector2d(-1, 1), new Vector2d(1, -1), "origin-diag");

            // 6. Parallel, zero-denominator, and non-finite inputs return false cleanly on TryIntersectionFast.
            Assert.False(ConstrainedDelaunayMesh2.Builder.TryIntersectionFast(
                new Vector2d(0, 0), new Vector2d(1, 1), new Vector2d(0, 1), new Vector2d(1, 2), out _));
            Assert.False(ConstrainedDelaunayMesh2.Builder.TryIntersectionFast(
                new Vector2d(double.NaN, 0), new Vector2d(1, 1), new Vector2d(0, 1), new Vector2d(1, 0), out _));
            Assert.False(ConstrainedDelaunayMesh2.Builder.TryIntersectionFast(
                new Vector2d(double.PositiveInfinity, 0), new Vector2d(1, 1), new Vector2d(0, 1), new Vector2d(1, 0), out _));
        }

        [Fact]
        public void TryIntersectionFast_ExactTiesNearTiesAndNearParallel_MatchExactBitForBit()
        {
            double ulp1 = ExactPoint3.ScaleB(1.0, -52); // 2^-52 = ulp(1.0)
            double below1 = ExactPoint3.ScaleB(1.0, -53); // 2^-53 = ulp^-(1.0)

            // 1. Exact midpoint ties with t = 1/6 (horizontal line y = 1 crossing a=(x0,0) -> b=(x0 + 3*step, 6)):
            //    x* = x0 + 0.5*step. TryIntersectionFast MUST return false (never certify a tie), and Intersection must match IntersectionExact.
            var tieCases = new (string name, Vector2d a, Vector2d b, Vector2d c, Vector2d d, double expectedX)[] {
                // midpoint between 1.0 (even) and 1.0 + ulp (odd) -> ties to even = 1.0; y = 1.0 certifies
                ("tie-pos-even", new Vector2d(1.0, 0.0), new Vector2d(1.0 + 3.0 * ulp1, 6.0), new Vector2d(0.0, 1.0), new Vector2d(2.0, 1.0), 1.0),
                // midpoint between 1.0 + ulp (odd) and 1.0 + 2*ulp (even) -> ties to even = 1.0 + 2*ulp
                ("tie-pos-odd", new Vector2d(1.0 + ulp1, 0.0), new Vector2d(1.0 + 4.0 * ulp1, 6.0), new Vector2d(0.0, 1.0), new Vector2d(2.0, 1.0), 1.0 + 2.0 * ulp1),
                // negative midpoint between -1.0 (even) and -(1.0 + ulp) (odd) -> -1.0
                ("tie-neg-even", new Vector2d(-1.0, 0.0), new Vector2d(-1.0 - 3.0 * ulp1, 6.0), new Vector2d(-2.0, 1.0), new Vector2d(0.0, 1.0), -1.0),
                // negative midpoint between -(1.0 + ulp) (odd) and -(1.0 + 2*ulp) (even) -> -(1.0 + 2*ulp)
                ("tie-neg-odd", new Vector2d(-1.0 - ulp1, 0.0), new Vector2d(-1.0 - 4.0 * ulp1, 6.0), new Vector2d(-2.0, 1.0), new Vector2d(0.0, 1.0), -1.0 - 2.0 * ulp1),
                // power-of-two lower boundary: midpoint 1.0 - 0.5*below1 = 1 - 2^-54 -> ties to even = 1.0
                ("tie-pow2-below", new Vector2d(1.0, 0.0), new Vector2d(1.0 - 3.0 * below1, 6.0), new Vector2d(0.0, 1.0), new Vector2d(2.0, 1.0), 1.0),
            };
            foreach (var tc in tieCases) {
                Assert.False(ConstrainedDelaunayMesh2.Builder.TryIntersectionFast(tc.a, tc.b, tc.c, tc.d, out _), tc.name + ": tie must fall back");
                Vector2d exact = ConstrainedDelaunayMesh2.Builder.IntersectionExact(tc.a, tc.b, tc.c, tc.d);
                Assert.Equal(BitConverter.DoubleToInt64Bits(tc.expectedX), BitConverter.DoubleToInt64Bits(exact.x));
                AssertBitEqual(exact, ConstrainedDelaunayMesh2.Builder.Intersection(tc.a, tc.b, tc.c, tc.d), tc.name);

                // Swapping x and y puts the tie in Y while X = 1.0 certifies (kills && -> || mutant in RoundsTo check).
                var aSw = new Vector2d(tc.a.y, tc.a.x);
                var bSw = new Vector2d(tc.b.y, tc.b.x);
                var cSw = new Vector2d(tc.c.y, tc.c.x);
                var dSw = new Vector2d(tc.d.y, tc.d.x);
                Assert.False(ConstrainedDelaunayMesh2.Builder.TryIntersectionFast(aSw, bSw, cSw, dSw, out _), tc.name + "-swapped: Y tie must fall back");
                AssertBitEqual(
                    ConstrainedDelaunayMesh2.Builder.IntersectionExact(aSw, bSw, cSw, dSw),
                    ConstrainedDelaunayMesh2.Builder.Intersection(aSw, bSw, cSw, dSw),
                    tc.name + "-swapped");
            }

            // 2. Near-ties: shift the crossing by +-2^-shiftBits away from the odd midpoint 1 + 1.5*ulp1.
            //    With y = 1 + sign * eps where eps = 2^-(shiftBits - 53) (in [2^-52, 2^-7], exact in double),
            //    x* = 1 + 1.5*ulp1 + sign * 0.5 * ulp1 * eps = 1 + 1.5*ulp1 + sign * 2^-shiftBits.
            //    For shiftBits <= 95 (far above DoubleWord Err ~= 2^-100), fast path certifies the right side;
            //    for shiftBits >= 102 (inside DoubleWord Err), fast path falls back and exact decides.
            foreach (int shiftBits in new[] { 60, 70, 85, 95, 102, 105 }) {
                double eps = ExactPoint3.ScaleB(1.0, -(shiftBits - 53));
                foreach (double sign in new[] { -1.0, 1.0 }) {
                    var a = new Vector2d(1.0 + ulp1, 0.0);
                    var b = new Vector2d(1.0 + 4.0 * ulp1, 6.0);
                    var c = new Vector2d(0.0, 1.0 + sign * eps);
                    var d = new Vector2d(2.0, 1.0 + sign * eps);
                    bool fastOk = CheckPair(a, b, c, d, $"near-tie[2^-{shiftBits}, {sign:+0;-0}]");
                    if (shiftBits <= 95) Assert.True(fastOk, $"expected fast path certification at 2^-{shiftBits} from midpoint");
                    if (shiftBits >= 102) Assert.False(fastOk, $"expected fallback inside Err at 2^-{shiftBits} from midpoint");
                }
            }
            // Point at distance 0.75 * 2^-100 below the odd midpoint 1 + 1.5*ulp1: strictly inside the certified
            // exclusion band (Err ~= 2^-100) so TryIntersectionFast must fall back; halving Err wrongly certifies it.
            {
                double epsHalfErr = 3.0 * ExactPoint3.ScaleB(1.0, -49); // 0.5 * ulp1 * epsHalfErr = 0.75 * 2^-100
                var a = new Vector2d(1.0 + ulp1, 0.0);
                var b = new Vector2d(1.0 + 4.0 * ulp1, 6.0);
                var c = new Vector2d(0.0, 1.0 - epsHalfErr);
                var d = new Vector2d(2.0, 1.0 - epsHalfErr);
                Assert.False(CheckPair(a, b, c, d, "near-tie-half-err"), "near-tie within 0.75*Err of midpoint must fall back");
            }

            // 3. Near-parallel lines (condition number 2^20 .. 2^52): exact cancellation & high sensitivity in den.
            foreach (int k in new[] { 20, 35, 45, 50, 52 }) {
                double delta = ExactPoint3.ScaleB(1.0, -k);
                var a = new Vector2d(0.0, 0.0);
                var b = new Vector2d(1.0, 1.0);
                var c = new Vector2d(0.0, delta);
                var d = new Vector2d(1.0, 1.0 - delta);
                CheckPair(a, b, c, d, $"near-parallel-sym[2^-{k}]");

                // Non-symmetric near-parallel with irrational-like coordinates (denominator ~ 2^-k)
                var a2 = new Vector2d(0.1, 0.2);
                var b2 = new Vector2d(1.1, 1.2 + delta);
                var c2 = new Vector2d(0.1 + delta, 0.2 + 3.0 * delta);
                var d2 = new Vector2d(1.1 + 2.0 * delta, 1.2 - delta);
                CheckPair(a2, b2, c2, d2, $"near-parallel-asym[2^-{k}]");
            }

            // 4. Mixed-magnitude endpoints where single-rounded (p - q) drops low bits (2^-40 < 0.5 * ulp(2^20) = 2^-33)
            //    while the exact crossing (~2^-10, ulp = 2^-62) still certifies cleanly (Err ~ 2^-80 << 2^-63),
            //    directly killing DoubleWord.Diff -> DoubleWord.Of(p - q) on all six differences: abx, aby, cdx, cdy, acx, acy.
            double mixed = ExactPoint3.ScaleB(1.0, -10) + ExactPoint3.ScaleB(1.0, -40);
            double big = 1048576.0;                     // 2^20
            double nearOne = 1.0 - ExactPoint3.ScaleB(1.0, -30);
            // abx cancellation (crossing near b where 2^20 cancels leaving ~2^-10 + 2^-40)
            Assert.True(CheckPair(new Vector2d(big, 0.0), new Vector2d(mixed, 1.0), new Vector2d(-1.0, nearOne), new Vector2d(big + 1.0, nearOne), "diff-abx"));
            // aby cancellation (rotated 90 deg)
            Assert.True(CheckPair(new Vector2d(0.0, big), new Vector2d(1.0, mixed), new Vector2d(nearOne, -1.0), new Vector2d(nearOne, big + 1.0), "diff-aby"));
            // cdx cancellation (swapped roles of a-b and c-d from diff-abx so crossing x ~= mixed depends directly on cdx)
            Assert.True(CheckPair(new Vector2d(-1.0, nearOne), new Vector2d(big + 1.0, nearOne), new Vector2d(big, 0.0), new Vector2d(mixed, 1.0), "diff-cdx"));
            // cdy cancellation (swapped roles of a-b and c-d from diff-aby so crossing y ~= mixed depends directly on cdy)
            Assert.True(CheckPair(new Vector2d(nearOne, -1.0), new Vector2d(nearOne, big + 1.0), new Vector2d(0.0, big), new Vector2d(1.0, mixed), "diff-cdy"));
            // acx cancellation (a.x = big, c.x = mixed, vertical c-d at x = mixed)
            Assert.True(CheckPair(new Vector2d(big, 0.0), new Vector2d(0.0, 1.0), new Vector2d(mixed, -1.0), new Vector2d(mixed, 2.0), "diff-acx"));
            // acy cancellation (a.y = big, c.y = mixed, horizontal c-d at y = mixed)
            Assert.True(CheckPair(new Vector2d(0.0, big), new Vector2d(1.0, 0.0), new Vector2d(-1.0, mixed), new Vector2d(2.0, mixed), "diff-acy"));
        }

        [Fact]
        public void CrossingsMeshes_FastPathMatchesExactFallback_AndFallbackShareIsNearZero()
        {
            foreach (string name in new[] { "crossings300", "crossings600lock" }) {
                var input = FilterCases.All().First(p => p.Key == name).Value;
                var fastB = new ConstrainedDelaunayMesh2.Builder(input, true, default);
                var fastRes = fastB.Run();
                var exactB = new ConstrainedDelaunayMesh2.Builder(input, true, default) { ForceIntersectionFallback = true };
                var exactRes = exactB.Run();

                Assert.Equal(Triangulation2Status.Success, fastRes.Status);
                Assert.Equal(Triangulation2Status.Success, exactRes.Status);
                Assert.True(fastRes.Mesh.TriangleCount > 0);
                Assert.Equal(FilterCases.Hash(exactRes), FilterCases.Hash(fastRes));
                Assert.True(fastB.WorkIntersectionCalls > 1000, $"{name}: expected >1000 crossings, got {fastB.WorkIntersectionCalls}");
                Assert.Equal(fastB.WorkIntersectionCalls, exactB.WorkIntersectionCalls);
                Assert.Equal(exactB.WorkIntersectionCalls, exactB.WorkIntersectionFallbacks);
                Assert.True(fastB.WorkIntersectionFallbacks * 100 <= fastB.WorkIntersectionCalls,
                    $"{name}: fallback share {fastB.WorkIntersectionFallbacks}/{fastB.WorkIntersectionCalls} exceeded 1%");
            }
        }

        public static IEnumerable<object[]> Similarities() => Similarity.All2D().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Similarities))]
        public void Crossings_UnderSimilarityAll2D_ValidAndBitIdenticalOnExactScales(string name)
        {
            var s = Similarity.All2D().First(x => x.Name == name);
            var baseInput = FilterCases.Crossings(40, false);
            var moved = new ConstrainedMesh2Input();
            var e = s.Rotation * Vector3d.AxisX;
            double norm = Math.Sqrt(e.x * e.x + e.y * e.y), cos = e.x / norm, sin = e.y / norm;
            foreach (var p in baseInput.Points) {
                double mx = s.Scale * (cos * p.x - sin * p.y) + s.Translation.x;
                double my = s.Scale * (sin * p.x + cos * p.y) + s.Translation.y;
                moved.Points.Add(new Vector2d(mx, my));
            }
            foreach (var seg in baseInput.Segments) moved.Segments.Add(seg);

            var fastB = new ConstrainedDelaunayMesh2.Builder(moved, true, default);
            var fastRes = fastB.Run();
            var exactB = new ConstrainedDelaunayMesh2.Builder(moved, true, default) { ForceIntersectionFallback = true };
            var exactRes = exactB.Run();
            Assert.Equal(Triangulation2Status.Success, fastRes.Status);
            Assert.True(fastRes.Mesh.TriangleCount > 0);
            Assert.Equal(FilterCases.Hash(exactRes), FilterCases.Hash(fastRes));
            Assert.True(fastB.WorkIntersectionCalls > 10);

            if (s.IsExact) {
                var baseRes = new ConstrainedDelaunayMesh2().Compute(baseInput);
                Assert.Equal(baseRes.Mesh.Triangles.Count, fastRes.Mesh.Triangles.Count);
                Assert.Equal(baseRes.Mesh.Vertices.Count, fastRes.Mesh.Vertices.Count);
                for (int i = 0; i < baseRes.Mesh.Vertices.Count; ++i) {
                    Assert.Equal(baseRes.Mesh.Vertices[i].x * s.Scale, fastRes.Mesh.Vertices[i].x);
                    Assert.Equal(baseRes.Mesh.Vertices[i].y * s.Scale, fastRes.Mesh.Vertices[i].y);
                }
            }
        }

        [Fact]
        public void Crossings_ReuseAndParallelRuns_BitIdentical()
        {
            var input = FilterCases.Crossings(120, true);
            var other = FilterCases.Parcels(4);
            var mesher = new ConstrainedDelaunayMesh2();
            var r1 = mesher.Compute(input);
            Assert.Equal(Triangulation2Status.Success, r1.Status);
            Assert.True(r1.Mesh.TriangleCount > 0);
            ulong h1 = FilterCases.Hash(r1);
            mesher.Compute(other);
            var r2 = mesher.Compute(input);
            Assert.Equal(h1, FilterCases.Hash(r2));

            var hashes = new ulong[8];
            Parallel.For(0, 8, i => hashes[i] = FilterCases.Hash(mesher.Compute(input)));
            Assert.All(hashes, h => Assert.Equal(h1, h));

            // Reusing one Builder instance resets WorkIntersectionCalls / WorkIntersectionFallbacks and matches fresh run
            var b = new ConstrainedDelaunayMesh2.Builder(input, true, default);
            var b1 = b.Run();
            long calls1 = b.WorkIntersectionCalls, falls1 = b.WorkIntersectionFallbacks;
            var b2 = b.Run();
            Assert.Equal(h1, FilterCases.Hash(b1));
            Assert.Equal(h1, FilterCases.Hash(b2));
            Assert.True(calls1 > 100);
            Assert.Equal(calls1, b.WorkIntersectionCalls);
            Assert.Equal(falls1, b.WorkIntersectionFallbacks);
        }

#if NET8_0_OR_GREATER
        [Fact]
        public void Crossings_FastPathEliminatesBigIntegerAllocations()
        {
            // On crossings(600) (~9,000 crossings), BigInteger Intersection allocates ~15 MiB extra;
            // the certified DoubleWord fast path allocates 0 bytes in Intersection.
            var input = FilterCases.Crossings(600, false);
            var warmFast = new ConstrainedDelaunayMesh2.Builder(input, true, default);
            warmFast.Run();
            var warmExact = new ConstrainedDelaunayMesh2.Builder(input, true, default) { ForceIntersectionFallback = true };
            warmExact.Run();

            long fastBytes = long.MaxValue, exactBytes = long.MaxValue;
            long calls = 0, fallbacks = 0;
            for (int i = 0; i < 3; ++i) {
                long b0 = GC.GetAllocatedBytesForCurrentThread();
                var bf = new ConstrainedDelaunayMesh2.Builder(input, true, default);
                var rf = bf.Run();
                long df = GC.GetAllocatedBytesForCurrentThread() - b0;
                Assert.Equal(Triangulation2Status.Success, rf.Status);
                if (df < fastBytes) { fastBytes = df; calls = bf.WorkIntersectionCalls; fallbacks = bf.WorkIntersectionFallbacks; }

                long b1 = GC.GetAllocatedBytesForCurrentThread();
                var be = new ConstrainedDelaunayMesh2.Builder(input, true, default) { ForceIntersectionFallback = true };
                var re = be.Run();
                long de = GC.GetAllocatedBytesForCurrentThread() - b1;
                Assert.Equal(Triangulation2Status.Success, re.Status);
                if (de < exactBytes) exactBytes = de;
            }
            Assert.True(calls > 5000, $"expected >5000 crossings, got {calls}");
            Assert.Equal(0L, fallbacks);
            // Fast path must save at least 1,000 B/crossing over the BigInteger fallback (fails if TryIntersectionFast is disabled).
            long savedPerCrossing = (exactBytes - fastBytes) / calls;
            Assert.True(savedPerCrossing > 1000,
                $"expected >1000 B/crossing saved (fast={fastBytes / 1048576.0:F2} MiB, exact={exactBytes / 1048576.0:F2} MiB, calls={calls}, saved={savedPerCrossing} B/call)");
        }
#endif
    }
}
