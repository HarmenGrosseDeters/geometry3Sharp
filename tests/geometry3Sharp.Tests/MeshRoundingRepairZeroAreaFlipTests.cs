using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshRoundingRepair.AllowZeroAreaLockedFlips (#2904): a zero-area triangle whose vertices are fixed and whose edges are locked (a seam chunk's rounded sliver)
    // is flipped away without moving a vertex; off by default.
    public class MeshRoundingRepairZeroAreaFlipTests
    {
        // a unit cube (scaled by s) whose front-bottom edge A(0,0,0)-C(1,0,0) has a vertex B(0.5,0,0) on it: the front face is split at B and a triangle of exactly zero area
        // (B, A, C) closes the gap against the bottom face; closed, manifold, every vertex a double that scales exactly
        static DMesh3 CubeWithFlap(double s)
        {
            var m = new DMesh3();
            Vector3d[] p = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1), new Vector3d(0.5, 0, 0) };
            foreach (var q in p) m.AppendVertex(q * s);
            int[][] t = {
                new[]{0,3,2}, new[]{0,2,1},            // bottom (the second keeps the edge 1 -> 0 of the flap)
                new[]{0,8,5}, new[]{8,1,5}, new[]{0,5,4},   // front, split at B (8)
                new[]{8,0,1},                          // the zero-area flap
                new[]{1,2,6}, new[]{1,6,5},            // right
                new[]{2,3,7}, new[]{2,7,6},            // back
                new[]{3,0,4}, new[]{3,4,7},            // left
                new[]{4,5,6}, new[]{4,6,7} };          // top
            foreach (var tr in t) Assert.True(m.AppendTriangle(tr[0], tr[1], tr[2]) >= 0);
            return m;
        }

        static double Volume(DMesh3 m)
        {
            double v = 0;
            foreach (int t in m.TriangleIndices()) { Index3i tv = m.GetTriangle(t); v += m.GetVertex(tv.a).Dot(m.GetVertex(tv.b).Cross(m.GetVertex(tv.c))) / 6.0; }
            return v;
        }

        static MeshRoundingRepair Repair(DMesh3 m, bool allow)
        {
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroAreaLockedFlips = allow };
            r.Apply();
            return r;
        }

        [Fact]
        public void Fixture_HasOneZeroAreaTriangle_AndIsClosed()
        {
            DMesh3 m = CubeWithFlap(1);
            Assert.True(m.IsClosed());
            Assert.Equal(1, m.TriangleIndices().Count(t => { Index3i tv = m.GetTriangle(t); return (m.GetVertex(tv.b) - m.GetVertex(tv.a)).Cross(m.GetVertex(tv.c) - m.GetVertex(tv.a)) == Vector3d.Zero; }));
        }

        [Fact]
        public void Off_TheSliverStays()
        {
            DMesh3 m = CubeWithFlap(1);
            var r = Repair(m, false);
            Assert.True(r.RemainingDegenerate > 0);
            Assert.Equal(0, r.ZeroAreaLockedFlips);
            Assert.Equal(14, m.TriangleCount);
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1048576.0)]
        [InlineData(9.5367431640625e-07)]
        public void On_FlipsTheLongEdge_NothingMoves_AndScalesBitForBit(double s)
        {
            DMesh3 m = CubeWithFlap(s);
            DMesh3 before = new DMesh3(m, false);
            double vol = Volume(m);
            var r = Repair(m, true);
            Assert.Equal(1, r.ZeroAreaLockedFlips);
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.Equal(0, r.RemainingIntersections);
            Assert.Equal(14, m.TriangleCount);
            Assert.True(m.IsClosed());
            foreach (int v in before.VertexIndices()) Assert.Equal(before.GetVertex(v), m.GetVertex(v));
            Assert.True(Math.Abs(vol - Volume(m)) <= 1e-12 * Math.Abs(vol));   // relative: at scale 2^-20 the volume is about 1e-18
            Assert.Equal(0, m.TriangleIndices().Count(t => { Index3i tv = m.GetTriangle(t); return (m.GetVertex(tv.b) - m.GetVertex(tv.a)).Cross(m.GetVertex(tv.c) - m.GetVertex(tv.a)) == Vector3d.Zero; }));
            // (the result is the same set of triangles at every exact scale)
            DMesh3 unit = CubeWithFlap(1);
            Repair(unit, true);
            Assert.Equal(Key(unit, 1), Key(m, s));
        }

        static string Key(DMesh3 m, double s)
        {
            return string.Join(";", m.TriangleIndices().Select(t => { Index3i tv = m.GetTriangle(t); var a = new[] { tv.a, tv.b, tv.c }; int k = Array.IndexOf(a, a.Min()); return $"{a[k]},{a[(k + 1) % 3]},{a[(k + 2) % 3]}"; }).OrderBy(x => x, StringComparer.Ordinal));
        }

        // a sliver of tiny but nonzero area is not "exactly zero area": the option leaves it alone (kills dropping the exactly-one-zero-area check)
        [Fact]
        public void NearZeroAreaButNonzero_IsNotFlipped()
        {
            DMesh3 m = CubeWithFlap(1);
            m.SetVertex(8, new Vector3d(0.5, 1e-12, 0));
            var r = Repair(m, true);
            Assert.Equal(0, r.ZeroAreaLockedFlips);
        }

        // the predicate directly (edge a-b of (a,b,c) and (b,a,d)); each guard has a case that only it rejects
        static bool P(double[] a, double[] b, double[] c, double[] d) =>
            MeshRoundingRepair.ZeroAreaLongEdgeFlip(new Vector3d(a[0], a[1], a[2]), new Vector3d(b[0], b[1], b[2]), new Vector3d(c[0], c[1], c[2]), new Vector3d(d[0], d[1], d[2]));

        [Fact]
        public void Predicate_AcceptsZeroAreaWithLongestEdge_BothOrientations()
        {
            double[] A = { 0, 0, 0 }, B = { 2, 0, 0 }, C = { 1, 0, 0 }, D = { 1, 1, 0 };
            Assert.True(P(A, B, C, D));          // (a,b,c) collinear, a-b longest
            Assert.True(P(A, B, D, C));          // (b,a,d) collinear
        }

        [Fact]
        public void Predicate_RejectsWhenEdgeIsNotTheLongest()
        {
            // (a,b,c) collinear with c beyond b: a-c is longest, so a-b is not; the other two guards pass (one zero area, new triangles positive)
            double[] A = { 0, 0, 0 }, B = { 1, 0, 0 }, C = { 2, 0, 0 }, D = { 1, 1, 0 };
            Assert.False(P(A, B, C, D));
            Assert.False(P(A, B, D, C));
        }

        [Fact]
        public void Predicate_RejectsWhenANewTriangleHasZeroArea()
        {
            // (a,b,c) collinear, a-b longest, but d lies on the line c-b extended: the new triangle (c,d,b) is degenerate
            double[] A = { 0, 0, 0 }, B = { 2, 0, 0 }, C = { 1, 0, 0 }, D = { 3, 0, 0 };
            Assert.False(P(A, B, C, D));          // (b,a,d) is collinear too: z0 == z1, rejected by that guard
            // d off the line but the second new triangle (d,c,a) degenerate cannot occur with c on a-b unless d is on the line, so use a flat d with c = a
            double[] C2 = { 0, 0, 0 }, D2 = { 1, 1, 0 };
            Assert.False(P(A, B, C2, D2));        // c == a: new triangle (d,c,a) has zero area
        }

        [Fact]
        public void Predicate_RejectsNoZeroArea_AndBothZero()
        {
            double[] A = { 0, 0, 0 }, B = { 2, 0, 0 };
            Assert.False(P(A, B, new[] { 1.0, 1, 0 }, new[] { 1.0, -1, 0 }));
            Assert.False(P(A, B, new[] { 1.0, 0, 0 }, new[] { 1.5, 0, 0 }));
        }

        [Fact]
        public void Predicate_RejectsCollinearApexBeyondA()
        {
            double[] A = { 0, 0, 0 }, B = { 2, 0, 0 }, C = { -1, 0, 0 }, D = { 1, 1, 0 };
            Assert.False(P(A, B, C, D));
            Assert.False(P(A, B, D, C));
        }

        [Fact]
        public void Predicate_RejectsApexAtAnEnd_NewTriangleDegenerate()
        {
            double[] A = { 0, 0, 0 }, B = { 2, 0, 0 }, D = { 1, 1, 0 };
            Assert.False(P(A, B, B, D));     // c == b: (c,d,b) has zero area
            Assert.False(P(A, B, A, D));     // c == a: (d,c,a) has zero area
        }

        [Fact]
        public void Predicate_DecidesCollinearityExactly_NotInFloatingPoint()
        {
            // 3 * (1/3) rounds to 1, so the float cross product of (b - a) and (c - a) is zero, but c is not on the line a-b (exact predicates say so)
            double[] A = { 0, 0, 0 }, B = { 3, 1, 0 }, C = { 1, 1.0 / 3.0, 0 }, D = { 1, -1, 0 };
            Assert.False(P(A, B, C, D));
            Assert.False(P(A, B, D, C));
        }

        [Fact]
        public void Predicate_AcceptsExactCollinearApexOnATiltedLine()
        {
            double[] A = { 0, 0, 0 }, B = { 4, 1, 0 }, C = { 2, 0.5, 0 }, D = { 1, 3, 0 };
            Assert.True(P(A, B, C, D));
        }

        [Fact]
        public void Predicate_NewTrianglesAreJudgedExactly_NotByTheFloatingPointCross()
        {
            // (c,d,b) and (d,c,a) are not degenerate although a float cross product of their edges could round to zero or not: decided exactly
            double[] A = { -3, -1, 0 }, B = { 3, 1, 0 }, C = { 0, 0, 0 }, D = { 1, 1.0 / 3.0, 0 };
            Assert.True(P(A, B, C, D));
        }

        [Fact]
        public void Predicate_BoxTestCoversEveryAxis()
        {
            Assert.False(P(new double[] { 0, 0, 0 }, new double[] { 0, 2, 0 }, new double[] { 0, 3, 0 }, new double[] { 1, 1, 0 }));   // apex beyond b along y
            Assert.False(P(new double[] { 0, 0, 0 }, new double[] { 0, 0, 2 }, new double[] { 0, 0, 3 }, new double[] { 1, 0, 1 }));   // along z
            Assert.False(P(new double[] { 0, 0, 0 }, new double[] { 0, 2, 0 }, new double[] { 0, -1, 0 }, new double[] { 1, 1, 0 }));   // below a along y
            Assert.False(P(new double[] { 0, 0, 0 }, new double[] { 0, 0, 2 }, new double[] { 0, 0, -1 }, new double[] { 1, 0, 1 }));   // below a along z
        }

        [Fact]
        public void OrdinaryFlipWithTheOptionOn_IsNotCountedAsAZeroAreaFlip()
        {
            // two triangles forming a bent quad, nothing locked: the repair's normal flips are not zero-area flips
            DMesh3 m = CubeWithFlap(1);
            var r = new MeshRoundingRepair(m) { RemoveTinyComponents = false, AllowZeroAreaLockedFlips = true };
            r.Apply();
            Assert.Equal(0, r.ZeroAreaLockedFlips);
            Assert.True(r.Flips > 0 || r.Collapses > 0);
        }

        [Fact]
        public void RuleLockedEdge_StaysRefused()
        {
            DMesh3 m = CubeWithFlap(1);
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroAreaLockedFlips = true };
            r.RuleLockedEdges = new System.Collections.Generic.HashSet<long> { MeshRoundingRepair.LockedKey(0, 1) };
            r.Apply();
            Assert.Equal(0, r.ZeroAreaLockedFlips);
            Assert.True(r.RemainingDegenerate > 0);
        }

        [Fact]
        public void OtherEdgeInLockedEdgesSet_DoesNotBlockTheFlip()
        {
            DMesh3 m = CubeWithFlap(1);
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroAreaLockedFlips = true };
            r.LockedEdges = new System.Collections.Generic.HashSet<long> { MeshRoundingRepair.LockedKey(4, 5) };
            r.Apply();
            Assert.Equal(1, r.ZeroAreaLockedFlips);
            Assert.Equal(0, r.RemainingDegenerate);
        }

        [Fact]
        public void Reuse_TheCounterIsResetByEveryApply()
        {
            DMesh3 m = CubeWithFlap(1);
            var r = Repair(m, true);
            Assert.Equal(1, r.ZeroAreaLockedFlips);
            r.Apply();   // nothing left to flip
            Assert.Equal(0, r.ZeroAreaLockedFlips);
            Assert.Equal(0, r.Flips);
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void InAnyFrame_ClosedNothingMoves_AndExactFramesAgreeBitForBit(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 unit = CubeWithFlap(1);
            var ru = Repair(unit, true);
            DMesh3 m = CubeWithFlap(1);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
            DMesh3 before = new DMesh3(m, false);
            var r = Repair(m, true);
            Assert.True(m.IsClosed());
            Assert.Equal(0, r.RemainingIntersections);
            Assert.True(r.ZeroAreaLockedFlips <= 1);
            foreach (int v in before.VertexIndices()) Assert.Equal(before.GetVertex(v), m.GetVertex(v));   // no vertex moves, in any frame
            if (sim.IsExact) {
                // (a rotated or translated frame can break the exact collinearity in the roundings: no flip there, still clean)
                Assert.Equal(1, r.ZeroAreaLockedFlips);
                Assert.Equal(Key(unit, 1), Key(m, sim.Scale));
            }
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        // a locked edge held in the explicit lock set stays refused (the set would keep a stale key)
        [Fact]
        public void EdgeInLockedEdgesSet_StaysRefused()
        {
            DMesh3 m = CubeWithFlap(1);
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, RemoveTinyComponents = false, AllowZeroAreaLockedFlips = true, LockedEdges = new System.Collections.Generic.HashSet<long>() };
            foreach (int e in m.EdgeIndices()) { Index2i ev = m.GetEdgeV(e); r.LockedEdges.Add(MeshRoundingRepair.LockedKey(ev.a, ev.b)); }
            r.Apply();
            Assert.Equal(0, r.ZeroAreaLockedFlips);
            Assert.True(r.RemainingDegenerate > 0);
        }

        // without any lock the repair fixes the sliver as before whatever the option: the output with the option equals the output without it
        [Fact]
        public void NoLocks_OptionChangesNothing()
        {
            DMesh3 a = CubeWithFlap(1), b = CubeWithFlap(1);
            var ra = new MeshRoundingRepair(a) { RemoveTinyComponents = false }; ra.Apply();
            var rb = new MeshRoundingRepair(b) { RemoveTinyComponents = false, AllowZeroAreaLockedFlips = true }; rb.Apply();
            Assert.Equal(Key(a, 1), Key(b, 1));
            foreach (int v in a.VertexIndices()) Assert.Equal(a.GetVertex(v), b.GetVertex(v));
            Assert.Equal(0, rb.ZeroAreaLockedFlips);
        }
    }
}
