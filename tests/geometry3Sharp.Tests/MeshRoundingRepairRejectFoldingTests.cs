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

        [Fact]
        public void OnTheOneCapFixture_TheOptionRefusesThreeEdits_AMoveElsewhereIsMade_AndReuseCountsFromZero()
        {
            DMesh3 off = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.Collinear, 0, 1, 200);
            DMesh3 on = new DMesh3(off, false);
            DMesh3 input = new DMesh3(off, false);
            var roff = RepairCap(off, false, out int movesOff);
            Assert.Equal(0, roff.FoldEditsRejected);
            var ron = RepairCap(on, true, out int movesOn);
            Assert.Equal(3, ron.FoldEditsRejected);   // the option changes this outcome: it refuses three edits ...
            Assert.Equal("", MeshRobustRepair.NotCleanReason(off));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on));
            Assert.Equal(movesOff, movesOn);
            // ... and the vertex that the off run moves ends elsewhere with the option on (a different move repairs the cap)
            Assert.True(input.VertexIndices().Any(v => off.GetVertex(v) != on.GetVertex(v)), "the two results differ");
            ron.Apply();
            Assert.Equal(0, ron.FoldEditsRejected);   // reuse: the mesh is repaired now, so nothing is refused, and the counter of the first run is gone (a missing reset keeps 3)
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
            DMesh3 unit = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.Collinear, 0, 1, 200);
            var runit = RepairCap(unit, true, out _);
            DMesh3 m = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.Collinear, 0, 1, 200);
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

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names2D();

        [Fact]
        public void TheOptionIsOffByDefault_AndANewRepairRefusesNothing()
        {
            DMesh3 m = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.Collinear, 0, 1, 200);
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, SearchWithoutPasses = true };
            Assert.False(r.RejectFoldingEdits);
            r.Apply();
            Assert.Equal(0, r.FoldEditsRejected);
        }
    }
}
