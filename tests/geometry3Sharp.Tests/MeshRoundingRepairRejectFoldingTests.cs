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

        [Fact]
        public void UpFacingAdded_IsNotAFold()
        {
            Assert.False(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Up() }, new[] { Up() }));
            Assert.False(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Up() }, new Triangle3d[0]));
        }

        [Fact]
        public void DownFacingAdded_WithNoDownRemoved_IsAFold()
        {
            Assert.True(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Down() }, new[] { Up() }));
            Assert.True(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Up(), Down() }, new[] { Up(), Wall() }));
            Assert.True(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Down() }, new Triangle3d[0]));
        }

        [Fact]
        public void DownFacingAdded_ReplacingADownFacingOne_IsNotAFold()
        {
            Assert.False(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Down() }, new[] { Down() }));
            Assert.False(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Down() }, new[] { Up(), Down() }));
        }

        [Fact]
        public void VerticalAndDegenerate_AreNeitherDownNorUp()
        {
            Assert.False(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Wall() }, new[] { Up() }));
            Assert.False(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Tri(0, 0, 0, 1, 1, 0, 2, 2, 5) }, new[] { Up() }));
            // a vertical removed triangle does not excuse a down-facing added one
            Assert.True(MeshRoundingRepair.AddsDownFacingTriangle(new[] { Down() }, new[] { Wall() }));
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1048576.0)]
        [InlineData(9.5367431640625e-07)]
        public void DecisionIsExactAndScaleInvariant_AtANearlyVerticalWall(double s)
        {
            // the wall tilts by one ulp of y: still strictly down-facing (not rounded to vertical)
            double e = Math.BitIncrement(1.0) - 1.0;
            var tilted = Tri(0, 0, 0, s, 0, 0, 0, s * e, s);   // xy orientation: s * (s*e) > 0 is up-facing
            var tiltedDown = Tri(0, 0, 0, 0, s * e, s, s, 0, 0);
            Assert.False(MeshRoundingRepair.AddsDownFacingTriangle(new[] { tilted }, new[] { Up() }));
            Assert.True(MeshRoundingRepair.AddsDownFacingTriangle(new[] { tiltedDown }, new[] { Up() }));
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
    }
}
