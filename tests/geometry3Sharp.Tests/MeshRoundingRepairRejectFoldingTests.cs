using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshRoundingRepair.RejectFoldingEdits (#2904): an edit that adds a strictly down-facing triangle (exact xy orientation) while it removes none is refused; off by default.
    public class MeshRoundingRepairRejectFoldingTests
    {
        static Triangle3d Tri(double ax, double ay, double az, double bx, double by, double bz, double cx, double cy, double cz)
        {
            return new Triangle3d(new Vector3d(ax, ay, az), new Vector3d(bx, by, bz), new Vector3d(cx, cy, cz));
        }

        static Triangle3d Up() { return Tri(0, 0, 0, 1, 0, 0, 0, 1, 0); }
        static Triangle3d Down() { return Tri(0, 0, 0, 0, 1, 0, 1, 0, 0); }
        static Triangle3d Wall() { return Tri(0, 0, 0, 1, 0, 0, 0, 0, 1); }   // vertical: xy projection is degenerate

        static bool Folds(Triangle3d[] added, Triangle3d[] removed)
        {
            return MeshRoundingRepair.AddsDownFacingTriangle(added, removed);
        }

        [Fact]
        public void ASliverThatWasDown_DoesNotExcuseALargeOne()
        {
            // the removed down-facing triangle is a thin sliver, the added one is 1e6 times larger: refused; a smaller or equal one passes
            var sliver = Tri(0, 0, 0, 0, 1e-6, 0, 1e-6, 0, 0);
            Assert.True(Folds(new[] { Down() }, new[] { sliver }));
            Assert.False(Folds(new[] { sliver }, new[] { Down() }));
            Assert.False(Folds(new[] { Down() }, new[] { Down() }));
        }

        // F1 of the exact review of #2929: a flip of a flat, down-facing convex quad keeps the down-facing area; at UTM-like coordinates the two double sums differ in
        // the last places and `a > r` refused 17 % of 10,000 such flips. The tolerance of the comparison is the rounding of the sums; a real growth is still refused
        [Fact]
        public void ADiagonalFlipOfAFlatDownFacingQuad_AtUtmCoordinates_IsNeverRefused_ARealGrowthIs()
        {
            var rng = new Random(2929);
            int refused = 0, grown = 0;
            for (int k = 0; k < 10000; ++k) {
                double ox = 5e5 + rng.NextDouble() * 1e4, oy = 5.6e6 + rng.NextDouble() * 1e4, z = 100 * rng.NextDouble();
                double w = 0.05 + 20 * rng.NextDouble(), h = 0.05 + 20 * rng.NextDouble();
                // a convex quad A B C D (clockwise in xy: down-facing), corners perturbed
                var A = new Vector3d(ox + 0.1 * w * rng.NextDouble(), oy + 0.1 * h * rng.NextDouble(), z);
                var B = new Vector3d(ox + 0.1 * w * rng.NextDouble(), oy + h * (0.9 + 0.1 * rng.NextDouble()), z);
                var C = new Vector3d(ox + w * (0.9 + 0.1 * rng.NextDouble()), oy + h * (0.9 + 0.1 * rng.NextDouble()), z);
                var D = new Vector3d(ox + w * (0.9 + 0.1 * rng.NextDouble()), oy + 0.1 * h * rng.NextDouble(), z);
                var rem = new[] { new Triangle3d(A, B, C), new Triangle3d(A, C, D) };
                var add = new[] { new Triangle3d(A, B, D), new Triangle3d(B, C, D) };
                if (Folds(add, rem)) ++refused;
                // the same quad with one corner pulled out by 1 % of its width: the added triangles have more down-facing area
                var C2 = new Vector3d(C.x + 0.01 * w, C.y + 0.01 * h, z);
                if (Folds(new[] { new Triangle3d(A, B, D), new Triangle3d(B, C2, D) }, rem)) ++grown;
            }
            Assert.Equal(0, refused);
            Assert.True(grown > 9900, "grown refused " + grown);
        }

        // the tolerance is the rounding of the sums and no more: a growth of 1e-9 of the area is refused (at local coordinates, where a unit in the last place is 1e-16),
        // and slivers (nearly collinear corners, where the area cancels against the products it is made of) are not refused for the rounding of the sums either
        [Fact]
        public void TheToleranceIsTheRoundingOfTheSums_ASmallRealGrowthIsRefused_SliversAreNotRefusedForNoise()
        {
            var rng = new Random(2930);
            int grownRefused = 0, noiseRefused = 0;
            for (int k = 0; k < 2000; ++k) {
                double w = 1 + rng.NextDouble(), h = 1 + rng.NextDouble();
                var A = new Vector3d(0, 0, 0); var B = new Vector3d(0, h, 0); var C = new Vector3d(w, h, 0); var D = new Vector3d(w, 0, 0);
                var rem = new[] { new Triangle3d(A, B, C), new Triangle3d(A, C, D) };
                var C2 = new Vector3d(w * (1 + 1e-9), h, 0);
                if (Folds(new[] { new Triangle3d(A, B, D), new Triangle3d(B, C2, D) }, rem)) ++grownRefused;
                // a sliver quad: B almost on the line A-C (a thin triangle A B C, area cancels), the flip keeps the area
                double e = 1e-9 * (rng.NextDouble() + 0.1);
                var Bs = new Vector3d(0.5 * w, 0.5 * h + e, 0);   // (clockwise: B above the diagonal A-C)
                var remS = new[] { new Triangle3d(A, Bs, C), new Triangle3d(A, C, D) };
                var addS = new[] { new Triangle3d(A, Bs, D), new Triangle3d(Bs, C, D) };
                if (Folds(addS, remS)) ++noiseRefused;
            }
            Assert.True(grownRefused > 1990, "grown refused " + grownRefused);
            Assert.Equal(0, noiseRefused);
            // the same thin down-facing triangle with its corners cyclically renamed (the products of the area are summed in another order): equal area, not a fold
            int cyc = 0;
            for (int k = 0; k < 2000; ++k) {
                double w = 1 + rng.NextDouble(), e = 1e-9 * (rng.NextDouble() + 0.1);
                var A = new Vector3d(rng.NextDouble(), rng.NextDouble(), 0); var C = new Vector3d(A.x + w, A.y + 0.7 * w, 0);
                var Bs = new Vector3d(A.x + 0.5 * w, A.y + 0.35 * w - e, 0);   // below the line A-C: clockwise A, Bs... made down-facing below
                var T = new Triangle3d(A, C, Bs);
                if (Folds(new[] { new Triangle3d(C, Bs, A) }, new[] { T })) ++cyc;
                if (Folds(new[] { new Triangle3d(Bs, A, C) }, new[] { T })) ++cyc;
            }
            Assert.Equal(0, cyc);
        }

        // delta review of #2929 (mutants T x1000, TA, TR): the tolerance is 16 units in the last place of magA + magR, not 1000 times that and not one side's products only
        static double Ulp16 = 16 * 1.1102230246251565e-16;

        // down-facing xy area and its product magnitude, as the library forms them (a test-side copy: a mismatch shows as a failed precondition below)
        static void Down(Triangle3d t, out double area, out double mag)
        {
            double p = (t.V1.x - t.V0.x) * (t.V2.y - t.V0.y), q = (t.V1.y - t.V0.y) * (t.V2.x - t.V0.x);
            area = -0.5 * (p - q); mag = 0.5 * (Math.Abs(p) + Math.Abs(q));
        }

        [Fact]
        public void NearTheThreshold_AGrowthOfOneE13AtTheOrigin_IsRefused_AGrowthBelowTheRoundingIsNot()
        {
            // unit quad at the origin, one corner pulled out by 1e-13 of the width: added down area grows by about 5e-14, the tolerance is about 3.6e-15 (a tolerance 1000 times as large passes it)
            var A = new Vector3d(0, 0, 0); var B = new Vector3d(0, 1, 0); var C = new Vector3d(1, 1, 0); var D = new Vector3d(1, 0, 0);
            var rem = new[] { new Triangle3d(A, B, C), new Triangle3d(A, C, D) };
            double ar = 0, mr = 0, aa = 0, ma = 0;
            foreach (var t in rem) { Down(t, out double x, out double y); ar += x; mr += y; }
            var C2 = new Vector3d(1 + 1e-13, 1, 0);
            var add = new[] { new Triangle3d(A, B, D), new Triangle3d(B, C2, D) };
            foreach (var t in add) { Down(t, out double x, out double y); aa += x; ma += y; }
            Assert.InRange(aa - ar, 2e-14, 1e-13);              // precondition: the growth is real
            Assert.True(aa - ar > Ulp16 * (ma + mr));            // above the tolerance
            Assert.True(aa - ar < 1000 * Ulp16 * (ma + mr));     // below a tolerance 1000 times as large (the mutant)
            Assert.True(Folds(add, rem));
            // a growth of 1e-16 of the width (below the rounding of the sums) is not a fold
            var C3 = new Vector3d(1 + 2.220446049250313e-16, 1, 0);
            Assert.False(Folds(new[] { new Triangle3d(A, B, D), new Triangle3d(B, C3, D) }, rem));
        }

        [Fact]
        public void AnAsymmetricSliver_TheToleranceCountsTheProductsOfBothSides()
        {
            // a long thin down-facing sliver (area 1e-4 made of products of 5e7: its computed area has an error of about 1e-8) next to a small, compact triangle
            var sliver = Tri(0, 0, 0, 1e4, 5e3, 0, 1e4, 5e3 - 2e-8, 0);
            Down(sliver, out double sa, out double sm);
            Assert.True(sa > 0 && sm > 1e7);
            double tolBig = Ulp16 * sm;
            // (1) the removed side is the sliver, the added one a compact triangle of slightly more area (within the sliver's rounding): not a fold; a tolerance from the added side only would refuse it
            double s1 = Math.Sqrt(2 * (sa + 0.5 * tolBig));
            var small1 = Tri(0, 0, 0, 0, s1, 0, s1, 0, 0);
            Down(small1, out double a1, out double m1);
            Assert.True(a1 - sa > Ulp16 * m1 * 10);              // precondition: the added side's own tolerance would refuse
            Assert.True(a1 - sa < Ulp16 * (m1 + sm));            // within the two sides' tolerance
            Assert.False(Folds(new[] { small1 }, new[] { sliver }));
            // (2) the added side is the sliver, the removed one the compact triangle: the same, with the roles swapped (a tolerance from the removed side only would refuse it)
            double s2 = Math.Sqrt(2 * (sa - 0.5 * tolBig));
            var small2 = Tri(0, 0, 0, 0, s2, 0, s2, 0, 0);
            Down(small2, out double a2, out double m2);
            Assert.True(sa - a2 > Ulp16 * m2 * 10);
            Assert.True(sa - a2 < Ulp16 * (m2 + sm));
            Assert.False(Folds(new[] { sliver }, new[] { small2 }));
            // a real growth well above both is still a fold
            double s3 = Math.Sqrt(2 * (sa + 100 * tolBig));
            Assert.True(Folds(new[] { Tri(0, 0, 0, 0, s3, 0, s3, 0, 0) }, new[] { sliver }));
        }

        [Fact]
        public void UpFacingAdded_IsNotAFold()
        {
            Assert.False(Folds(new[] { Up() }, new[] { Up() }));
            Assert.False(Folds(new[] { Up() }, new Triangle3d[0]));
        }

        [Fact]
        public void DownFacingAdded_WithNoDownRemoved_IsAFold()
        {
            Assert.True(Folds(new[] { Down() }, new[] { Up() }));
            Assert.True(Folds(new[] { Up(), Down() }, new[] { Up(), Wall() }));
            Assert.True(Folds(new[] { Down() }, new Triangle3d[0]));
        }

        [Fact]
        public void DownFacingAdded_ReplacingADownFacingOne_IsNotAFold()
        {
            Assert.False(Folds(new[] { Down() }, new[] { Down() }));
            Assert.False(Folds(new[] { Down() }, new[] { Up(), Down() }));
        }

        [Fact]
        public void VerticalAndDegenerate_AreNeitherDownNorUp()
        {
            Assert.False(Folds(new[] { Wall() }, new[] { Up() }));
            Assert.False(Folds(new[] { Tri(0, 0, 0, 1, 1, 0, 2, 2, 5) }, new[] { Up() }));
            // a vertical removed triangle does not excuse a down-facing added one
            Assert.True(Folds(new[] { Down() }, new[] { Wall() }));
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1048576.0)]
        [InlineData(9.5367431640625e-07)]
        public void DecisionIsExactAndScaleInvariant_AtANearlyVerticalWall(double s)
        {
            // the wall tilts by one ulp of y: still strictly down-facing (not rounded to vertical)
            double e = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) + 1) - 1.0;
            var tilted = Tri(0, 0, 0, s, 0, 0, 0, s * e, s);   // xy orientation: s * (s*e) > 0 is up-facing
            var tiltedDown = Tri(0, 0, 0, 0, s * e, s, s, 0, 0);
            Assert.False(Folds(new[] { tilted }, new[] { Up() }));
            Assert.True(Folds(new[] { tiltedDown }, new[] { Up() }));
        }

        // the zero-area flip fixture of the flap tests, on a repair with the option on and off: no false rejection on horizontal faces
        static DMesh3 CubeWithFlap()
        {
            var m = new DMesh3();
            Vector3d[] p = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1), new Vector3d(0.5, 0, 0) };
            foreach (var q in p) m.AppendVertex(q);
            int[][] t = { new[]{0,3,2}, new[]{0,2,1}, new[]{0,8,5}, new[]{8,1,5}, new[]{0,5,4}, new[]{8,0,1}, new[]{1,2,6}, new[]{1,6,5}, new[]{2,3,7}, new[]{2,7,6}, new[]{3,0,4}, new[]{3,4,7}, new[]{4,5,6}, new[]{4,6,7} };
            foreach (var tr in t) Assert.True(m.AppendTriangle(tr[0], tr[1], tr[2]) >= 0);
            return m;
        }

        static string Key(DMesh3 m)
        {
            return string.Join(";", m.TriangleIndices().Select(t => { Index3i tv = m.GetTriangle(t); var a = new[] { tv.a, tv.b, tv.c }; int k = Array.IndexOf(a, a.Min()); return $"{a[k]},{a[(k + 1) % 3]},{a[(k + 2) % 3]}"; }).OrderBy(x => x, StringComparer.Ordinal));
        }

        [Fact]
        public void OnAFlatFlip_OptionChangesNothing_AndRejectsNothing_AndReuseIsStable()
        {
            DMesh3 a = CubeWithFlap(), b = CubeWithFlap();
            var ra = new MeshRoundingRepair(a) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (x, y) => true, RemoveTinyComponents = false, AllowZeroAreaLockedFlips = true };
            ra.Apply();
            var rb = new MeshRoundingRepair(b) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (x, y) => true, RemoveTinyComponents = false, AllowZeroAreaLockedFlips = true, RejectFoldingEdits = true };
            rb.Apply();
            Assert.Equal(Key(a), Key(b));
            Assert.Equal(1, rb.ZeroAreaLockedFlips);
            Assert.Equal(0, rb.FoldEditsRejected);
            rb.Apply();   // reuse: the counter restarts
            Assert.Equal(0, rb.FoldEditsRejected);
        }

        // the one-cap fixture (a sphere with one collinear-cap defect): a single move of the cap vertex repairs it
        static MeshRoundingRepair RepairCap(DMesh3 m, bool reject, out int moved)
        {
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, SearchWithoutPasses = true, RejectFoldingEdits = reject };
            r.Apply();
            moved = r.Moves;
            return r;
        }

        // the fixture seed is 0 (Make(..., 0, 0, 200)), not 1 as before the F1 fix: with seed 1 the three refusals the old comparison made were rounding noise (a - r = 2e-17 on an area of 0.09);
        // seed 0 has six real refusals, which the tolerance keeps
        [Fact]
        public void OnTheOneCapFixture_TheOptionRefusesSixEdits_AMoveElsewhereIsMade_AndReuseCountsFromZero()
        {
            DMesh3 off = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.Collinear, 0, 0, 200);
            DMesh3 on = new DMesh3(off, false);
            DMesh3 input = new DMesh3(off, false);
            var roff = RepairCap(off, false, out int movesOff);
            Assert.Equal(0, roff.FoldEditsRejected);
            var ron = RepairCap(on, true, out int movesOn);
            Assert.Equal(6, ron.FoldEditsRejected);   // the option changes this outcome: it refuses six edits ...
            Assert.Equal("", MeshRobustRepair.NotCleanReason(off));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on));
            Assert.Equal(movesOff, movesOn);
            // ... and the vertex that the off run moves ends elsewhere with the option on (a different move repairs the cap)
            Assert.True(input.VertexIndices().Any(v => off.GetVertex(v) != on.GetVertex(v)), "the two results differ");
            ron.Apply();
            Assert.Equal(0, ron.FoldEditsRejected);   // reuse: the mesh is repaired now, so nothing is refused, and the counter of the first run is gone (a missing reset keeps 6)
        }

        [Fact]
        public void ZeroDoubleAreaButExactlyDownFacing_StillCounts()
        {
            // (0,0), (1+2^-52, 1), (1, 1-2^-52): clockwise exactly, but the double cross product rounds to 0
            double e = Math.Pow(2, -52);
            var t = Tri(0, 0, 0, 1 + e, 1, 0, 1, 1 - e, 0);
            Assert.True(Folds(new[] { t }, new Triangle3d[0]));
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void OnTheOneCapFixture_InAnyZFrame_RefusesTheSameEdits_ExactFramesBitForBit(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 unit = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.Collinear, 0, 0, 200);
            var runit = RepairCap(unit, true, out _);
            DMesh3 m = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.Collinear, 0, 0, 200);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
            var r = RepairCap(m, true, out _);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            if (sim.IsExact) {
                Assert.True(r.FoldEditsRejected > 0);
                Assert.Equal(runit.FoldEditsRejected, r.FoldEditsRejected);
                Assert.Equal(runit.Moves, r.Moves);
                Assert.Equal(unit.TriangleCount, m.TriangleCount);
                foreach (int v in unit.VertexIndices()) Assert.Equal(sim.Apply(unit.GetVertex(v)), m.GetVertex(v));
            }
            // (frames that are not 2^k scales (1e3, 1e-3, rotations, UTM) round the corners, so the fixture's near-tie differs: there the option may refuse no edit at all, checked by running it; only the clean result is asserted)
        }

        // the 2D frames only: "down" depends on z, so a frame that turns z (the 3D ones of Similarity.All()) changes which triangles are down-facing and the decision with it, by design; the exact frames (identity and 2^±10) are asserted bit for bit
        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names2D();

        [Fact]
        public void TheOptionIsOffByDefault_AndANewRepairRefusesNothing()
        {
            DMesh3 m = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.Collinear, 0, 0, 200);
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, SearchWithoutPasses = true };
            Assert.False(r.RejectFoldingEdits);
            r.Apply();
            Assert.Equal(0, r.FoldEditsRejected);
        }
    }
}
