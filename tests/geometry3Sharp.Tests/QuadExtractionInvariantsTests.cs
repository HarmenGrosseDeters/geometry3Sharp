using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Slot = geometry3Sharp.Tests.QuadExtractionInvariants.Slot;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The checker of the extraction invariants I1-I4 (Harness/QuadExtractionInvariants.cs, docs/internal/design/QUAD_EXTRACTION_GUARANTEE.md, #2338 R2
    /// first step): each invariant on hand-built good and bad inputs, and the current counts on the inputs of #2338, #2339 and #2353 as a pinned
    /// baseline (not a contract: a change of the extraction that changes a count shows here, and the pin is updated with the reason)
    /// </summary>
    public class QuadExtractionInvariantsTests
    {
        // ------------------------------------------------------------------------------------------------ I1

        static Slot Unit(int i, int j, int dir, int rot = 0) => new Slot { I = i, J = j, Dir = dir, Rot = rot };
        static Slot Zero(int i, int j, int rot) => new Slot { I = i, J = j, Zero = true, Rot = rot };

        // a 3 x 3 lattice, member v = x + 3 y in its own cluster, every frame the global one; links E and N
        static List<Slot> Grid()
        {
            var s = new List<Slot>();
            for (int y = 0; y < 3; ++y)
                for (int x = 0; x < 3; ++x) {
                    int v = x + 3 * y;
                    if (x < 2) s.Add(Unit(v, v + 1, 0));
                    if (y < 2) s.Add(Unit(v, v + 3, 1));
                }
            return s;
        }

        // the counter-clockwise order of the grid neighbours from their positions (independent of the checker), starting at the neighbour
        // with index start mod valence
        static Func<int, int[]> GridOrder(int start)
        {
            return v => {
                int x = v % 3, y = v / 3;
                var nb = new List<(double, int)>();
                foreach (var (dx, dy) in new[] { (1, 0), (0, 1), (-1, 0), (0, -1) }) {
                    int xx = x + dx, yy = y + dy;
                    if (xx >= 0 && xx < 3 && yy >= 0 && yy < 3) nb.Add((Math.Atan2(dy, dx), xx + 3 * yy));
                }
                int[] o = nb.OrderBy(t => t.Item1).Select(t => t.Item2).ToArray();
                int k = start % o.Length;
                return o.Skip(k).Concat(o.Take(k)).ToArray();
            };
        }

        static readonly int[] OwnClusters = Enumerable.Range(0, 9).ToArray();

        [Theory, InlineData(0), InlineData(1), InlineData(2)]
        public void I1_Lattice_HasNoViolation(int start)
        {
            QuadExtractionInvariants.I1Result r = QuadExtractionInvariants.CheckI1(9, OwnClusters, Grid(), GridOrder(start));
            Assert.Equal(0, r.Total);
            Assert.Empty(r.BadVertices);
            Assert.Equal(9, r.Clusters);
        }

        // the centre's frame turned a quarter: its q axis is the global N, so a global direction is its own direction + 1; the slots in the
        // frame of their first member, with the quarter turns from the second member's frame (dir_I = dir_J - Rot)
        [Fact]
        public void I1_TurnedFrame_HasNoViolation()
        {
            var s = new List<Slot>();
            foreach (Slot g in Grid()) {
                if (g.I == 4) s.Add(Unit(4, g.J, (g.Dir + 3) & 3, 1));
                else if (g.J == 4) s.Add(Unit(g.I, 4, g.Dir, 3));
                else s.Add(g);
            }
            QuadExtractionInvariants.I1Result r = QuadExtractionInvariants.CheckI1(9, OwnClusters, s, GridOrder(0));
            Assert.Equal(0, r.Total);
        }

        // a cluster of two members, the second's frame turned a quarter (dir_0 = dir_1 - 1): member 1 links the cluster to the east (its own
        // N), member 0 to the north and to the west; in the chart of the cluster all three are where they are, no collision (a chart turned the
        // wrong way puts the east neighbour on the west one)
        [Fact]
        public void I1_ClusterWithATurnedMember_HasNoViolation()
        {
            int[] clusterOf = { 0, 0, 1, 2, 3 };
            var s = new List<Slot> { Zero(0, 1, 1), Zero(1, 0, 3), Unit(1, 2, 1, 3), Unit(0, 3, 1), Unit(0, 4, 2) };
            QuadExtractionInvariants.I1Result r = QuadExtractionInvariants.CheckI1(5, clusterOf, s, null);
            Assert.Equal(0, r.Total);
        }

        // the quarter turns of a cluster's zero slots do not close up (a cluster around a singularity): one inconsistent chart
        [Fact]
        public void I1_ChartThatDoesNotCloseUp_IsAViolation()
        {
            int[] clusterOf = { 0, 0, 0 };
            var s = new List<Slot> { Zero(0, 1, 0), Zero(1, 0, 0), Zero(1, 2, 1), Zero(2, 1, 3), Zero(2, 0, 0), Zero(0, 2, 0) };
            QuadExtractionInvariants.I1Result r = QuadExtractionInvariants.CheckI1(3, clusterOf, s, null);
            Assert.Equal(1, r.ChartInconsistent);
            Assert.Equal(1, r.Total);
            Assert.Equal(new[] { 0 }, r.BadVertices.ToArray());
        }

        // a frame that no quarter turn explains (Rot -1) is an inconsistent chart too
        [Fact]
        public void I1_UnknownFrame_IsAViolation()
        {
            QuadExtractionInvariants.I1Result r = QuadExtractionInvariants.CheckI1(2, new[] { 0, 0 }, new List<Slot> { Zero(0, 1, -1) }, null);
            Assert.Equal(1, r.ChartInconsistent);
        }

        // cluster A (members 0 and 1) reaches cluster B (member 2) to the east and to the north: two directions, at A and at B
        [Fact]
        public void I1_NeighbourInTwoDirections_IsAViolation()
        {
            int[] clusterOf = { 0, 0, 1 };
            var s = new List<Slot> { Zero(0, 1, 0), Zero(1, 0, 0), Unit(0, 2, 0), Unit(1, 2, 1) };
            QuadExtractionInvariants.I1Result r = QuadExtractionInvariants.CheckI1(3, clusterOf, s, null);
            Assert.Equal(2, r.TwoDirections);
            Assert.Equal(2, r.Total);
        }

        // two neighbours east of one vertex: one collision (at the vertex; each neighbour sees it once, to the west)
        [Fact]
        public void I1_TwoNeighboursInOneDirection_IsAViolation()
        {
            QuadExtractionInvariants.I1Result r = QuadExtractionInvariants.CheckI1(3, new[] { 0, 1, 2 }, new List<Slot> { Unit(0, 1, 0), Unit(0, 2, 0) }, null);
            Assert.Equal(1, r.Collisions);
            Assert.Equal(1, r.Total);
            Assert.Equal(new[] { 0 }, r.BadVertices.ToArray());
        }

        // the extraction's order at the centre has N and S swapped: the lattice order is E, S, W, N, not counter-clockwise
        [Fact]
        public void I1_RotationOrderAgainstTheLattice_IsAViolation()
        {
            Func<int, int[]> order = v => v == 4 ? new[] { 5, 1, 3, 7 } : GridOrder(0)(v);
            QuadExtractionInvariants.I1Result r = QuadExtractionInvariants.CheckI1(9, OwnClusters, Grid(), order);
            Assert.Equal(1, r.OrderMismatches);
            Assert.Equal(1, r.Total);
            Assert.Equal(new[] { 4 }, r.BadVertices.ToArray());
        }

        [Fact]
        public void SameCycle_IsCyclicAndCounterClockwise()
        {
            Assert.True(QuadExtractionInvariants.SameCycle(new[] { 0, 1, 2, 3 }));
            Assert.True(QuadExtractionInvariants.SameCycle(new[] { 2, 3, 0, 1 }));
            Assert.True(QuadExtractionInvariants.SameCycle(new[] { 3, 1, 2 }));
            Assert.False(QuadExtractionInvariants.SameCycle(new[] { 0, 3, 2, 1 }));
            Assert.False(QuadExtractionInvariants.SameCycle(new[] { 0, 2, 1 }));
        }

        // ------------------------------------------------------------------------------------------------ I2, I3

        static Vector3d CubeCorner(int i) => new Vector3d(i & 1, (i >> 1) & 1, (i >> 2) & 1);

        // the unit cube as a graph (corners, edges), the normals pointing out of its centre
        static QuadRemesher.PolyGraph Cube(Func<int, Vector3d> pos = null)
        {
            var g = new QuadRemesher.PolyGraph();
            for (int i = 0; i < 8; ++i) g.Add(pos != null ? pos(i) : CubeCorner(i), (CubeCorner(i) - new Vector3d(0.5, 0.5, 0.5)).Normalized, 0);
            for (int i = 0; i < 8; ++i)
                for (int b = 0; b < 3; ++b) { int j = i ^ (1 << b); if (i < j) g.Link(i, j); }
            return g;
        }

        static void AssertSameAsBuildFaces(QuadRemesher.PolyGraph g, int maxSides, int i2, int i3)
        {
            QuadRemesher.BuildFaces(QuadRemesher.CopyGraph(g), maxSides, out int dropped);
            Assert.Equal(dropped, i2 + i3);
        }

        [Fact]
        public void I2I3_Cube_HasNoViolation()
        {
            QuadRemesher.PolyGraph g = Cube();
            Assert.Equal(6, QuadExtractionInvariants.TraceFaces(g).Count);
            QuadExtractionInvariants.CheckI2I3(g, 6, null, out int i2, out int i3, out int _);
            Assert.Equal(0, i2); Assert.Equal(0, i3);
            AssertSameAsBuildFaces(g, 6, i2, i3);
        }

        // without the top-front and top-back edges, the top, front and back faces are one face of 8 sides (bottom, left and right stay): I2 above 6 sides, not at 8
        [Fact]
        public void I2_OversizeFace_IsAViolation()
        {
            QuadRemesher.PolyGraph g = Cube();
            g.Unlink(4, 5); g.Unlink(6, 7);
            int[] sides = QuadExtractionInvariants.TraceFaces(g).Select(f => f.Loop.Length).OrderBy(x => x).ToArray();
            Assert.Equal(new[] { 4, 4, 4, 8 }, sides);
            QuadExtractionInvariants.CheckI2I3(g, 6, new HashSet<int> { 5 }, out int i2, out int i3, out int atI1);
            Assert.Equal(1, i2); Assert.Equal(0, i3); Assert.Equal(1, atI1);
            AssertSameAsBuildFaces(g, 6, i2, i3);
            QuadExtractionInvariants.CheckI2I3(g, 8, null, out i2, out i3, out int _);
            Assert.Equal(0, i2);
        }

        // the corner (1, 1, 1) moved to x = -1, through the cube: the traced faces are 4, 4, 10 and 6 sides, and one of them faces away from the
        // normals; with faces of up to 12 sides allowed, that is the only violation (I3 once)
        [Fact]
        public void I3_FoldedFace_IsAViolation()
        {
            QuadRemesher.PolyGraph g = Cube(i => i == 7 ? new Vector3d(-1, 1, 1) : CubeCorner(i));
            QuadExtractionInvariants.CheckI2I3(g, 12, null, out int i2, out int i3, out int _);
            Assert.Equal(0, i2); Assert.Equal(1, i3);
            AssertSameAsBuildFaces(g, 12, i2, i3);
        }

        // a planar theta graph (paths A-C-B, A-B, A-D-B in z = 0): two inner triangles and the outer quad, which faces away from the normals, for
        // either sign of the normals (the order about the normal and the measure against it turn together): the outer loop is the one violation
        [Theory, InlineData(1.0), InlineData(-1.0)]
        public void I3_ThetaGraph_OuterLoopFacesAway(double nz)
        {
            var g = new QuadRemesher.PolyGraph();
            foreach (Vector3d p in new[] { new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(1, 1, 0), new Vector3d(1, -1, 0) })
                g.Add(p, new Vector3d(0, 0, nz), 0);
            g.Link(0, 2); g.Link(2, 1); g.Link(0, 1); g.Link(0, 3); g.Link(3, 1);
            QuadExtractionInvariants.CheckI2I3(g, 6, null, out int i2, out int i3, out int _);
            Assert.Equal(0, i2); Assert.Equal(1, i3);
            AssertSameAsBuildFaces(g, 6, i2, i3);
        }

        // the vote itself: the same theta graph with normals (0, 0, -3) at the two vertices of valence 2 (they do not change the neighbour order,
        // which only the vertices of valence 3 have): both inner loops then face away by the measure and the outer loop faces the normals, so the
        // majority turns the winding, and the outer loop is again the one violation (without the vote it would be the two inner ones)
        [Fact]
        public void I3_MajorityOfFoldedFaces_TurnsTheWinding()
        {
            var g = new QuadRemesher.PolyGraph();
            g.Add(new Vector3d(0, 0, 0), new Vector3d(0, 0, 1), 0); g.Add(new Vector3d(2, 0, 0), new Vector3d(0, 0, 1), 0);
            g.Add(new Vector3d(1, 1, 0), new Vector3d(0, 0, -3), 0); g.Add(new Vector3d(1, -1, 0), new Vector3d(0, 0, -3), 0);
            g.Link(0, 2); g.Link(2, 1); g.Link(0, 1); g.Link(0, 3); g.Link(3, 1);
            QuadExtractionInvariants.CheckI2I3(g, 6, null, out int i2, out int i3, out int _);
            Assert.Equal(0, i2); Assert.Equal(1, i3);
            AssertSameAsBuildFaces(g, 6, i2, i3);
            Assert.Single(QuadExtractionInvariants.TraceFaces(g), f => !f.Facing && f.Loop.Length == 4);
        }

        // BuildFaces' cap: a walk longer than 4 maxSides + 64 is no face and not dropped. A ring of 80 vertices at maxSides 3 (cap 76): its two
        // loops are given up, nothing is counted, as in BuildFaces; at maxSides 20 (cap 144) both are faces of 80 sides, two I2 violations
        [Fact]
        public void I2_WalkAboveTheCap_IsNoFace()
        {
            var g = new QuadRemesher.PolyGraph();
            for (int i = 0; i < 80; ++i) g.Add(new Vector3d(Math.Cos(i * Math.PI / 40), Math.Sin(i * Math.PI / 40), 0), new Vector3d(0, 0, 1), 0);
            for (int i = 0; i < 80; ++i) g.Link(i, (i + 1) % 80);
            Assert.Empty(QuadExtractionInvariants.TraceFaces(g, 3));
            QuadExtractionInvariants.CheckI2I3(g, 3, null, out int i2, out int i3, out int _);
            Assert.Equal(0, i2 + i3);
            AssertSameAsBuildFaces(g, 3, i2, i3);
            QuadExtractionInvariants.CheckI2I3(g, 20, null, out i2, out i3, out int _);
            Assert.Equal(2, i2);
            AssertSameAsBuildFaces(g, 20, i2, i3);
        }

        // ------------------------------------------------------------------------------------------------ I4

        [Fact]
        public void I4_ClosedBox_HasNoViolation()
        {
            var box = new DPolyMesh();
            for (int i = 0; i < 8; ++i) box.AppendVertex(CubeCorner(i));
            foreach (int[] f in new[] { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } })
                box.AppendFace(f);
            Assert.Equal(0, QuadExtractionInvariants.CheckI4(box));
        }

        // a closed tetrahedron plus a copy of one face: ToDMesh3 skips the copy (one violation, no cut)
        [Fact]
        public void I4_SkippedFace_IsAViolation()
        {
            var pm = new DPolyMesh();
            pm.AppendVertex(new Vector3d(0, 0, 0)); pm.AppendVertex(new Vector3d(1, 0, 0)); pm.AppendVertex(new Vector3d(0, 1, 0)); pm.AppendVertex(new Vector3d(0, 0, 1));
            pm.AppendTriangle(0, 2, 1); pm.AppendTriangle(0, 1, 3); pm.AppendTriangle(1, 2, 3); pm.AppendTriangle(2, 0, 3);
            pm.AppendTriangle(1, 2, 3);
            Assert.Equal(1, QuadExtractionInvariants.CheckI4(pm));
        }

        // the folded dart of QuadRemesherOpenReasonTests: its only ears cut 0-2, an edge of the two back triangles: the dart is cut on an existing
        // edge and both back triangles are skipped (3 faces)
        [Fact]
        public void I4_CutOnAnExistingEdge_IsAViolation()
        {
            var pm = new DPolyMesh();
            foreach (Vector3d p in new[] { new Vector3d(0, 0, 0), new Vector3d(2, -1, 0), new Vector3d(1, 0, 0), new Vector3d(2, 1, 0) }) pm.AppendVertex(p);
            pm.AppendFace(new[] { 0, 1, 2, 3 });
            pm.AppendTriangle(2, 1, 0);
            pm.AppendTriangle(0, 3, 2);
            Assert.Equal(3, QuadExtractionInvariants.CheckI4(pm));
        }

        // ------------------------------------------------------------------------------------------------ the baseline (pinned counts)

        // the inputs of #2338 (the reduced plate, seeds 0-8), #2339 (wedge and twin-box through SafeRemesh, seeds 0-8) and the M3 inputs of
        // #2353, with the counts of master 7b00f223 plus the probe (re-pinned in #2383 after #2326 changed the boolean output, and again for
        // #2230 / #2257 Step B dynamic min-degree removal order, which changes the plate, wedge and twin-box boolean triangulations at cocircular
        // ties), updated for the fallback of #2338 option A (QuadHoleFill): plate seeds 0, 3, 7, 8, wedge seed 7, the refined profile (M3) and
        // the refined torus 4 1, refused before, are closed by it, with I3 0 on the faces it made; closed with the input's Euler characteristic
        // as the harness measures them on the fallback's result (the run without the fallback, for the faces it made, comes after those measures
        // and leaves qr as it was); every pin that was closed before is unchanged. Not a contract: the counts are the current state, so that a
        // change of the extraction or of its inputs shows here. See the PR of this test (#2338 R2 first step) for the analysis
        public static IEnumerable<object[]> Baseline()
        {
            yield return new object[] { "plate", 0, "Success splits 20567 | I1 198 (chart 23, two dirs 13, collisions 161, order 1) | I2 7 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 7 | I1 vertices 169 of 853 | closed | result I2 0 I3 0 | fallback faces 17 I3 0" };
            yield return new object[] { "plate", 1, "NoFaces splits 18518 | I1 205 (chart 41, two dirs 17, collisions 147, order 0) | I2 3 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 3 | I1 vertices 175 of 843 | open | Euler differs | result I2 0 I3 0" };
            yield return new object[] { "plate", 2, "NoFaces splits 18514 | I1 182 (chart 29, two dirs 19, collisions 134, order 0) | I2 2 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 2 | I1 vertices 161 of 848 | open | Euler differs | result I2 0 I3 0" };
            yield return new object[] { "plate", 3, "Success splits 18329 | I1 141 (chart 14, two dirs 18, collisions 109, order 0) | I2 1 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 1 | I1 vertices 125 of 825 | closed | result I2 0 I3 0 | fallback faces 2 I3 0" };
            yield return new object[] { "plate", 4, "NoFaces splits 18727 | I1 168 (chart 32, two dirs 17, collisions 119, order 0) | I2 6 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 6 | I1 vertices 144 of 840 | open | Euler differs | result I2 0 I3 0" };
            yield return new object[] { "plate", 5, "NoFaces splits 17438 | I1 196 (chart 43, two dirs 20, collisions 133, order 0) | I2 1 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 1 | I1 vertices 173 of 820 | open | Euler differs | result I2 0 I3 0" };
            yield return new object[] { "plate", 6, "NoFaces splits 18698 | I1 163 (chart 25, two dirs 22, collisions 116, order 0) | I2 2 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 2 | I1 vertices 140 of 815 | open | result I2 0 I3 0" };
            yield return new object[] { "plate", 7, "Success splits 15553 | I1 159 (chart 24, two dirs 23, collisions 112, order 0) | I2 2 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 2 | I1 vertices 135 of 798 | closed | result I2 0 I3 0 | fallback faces 4 I3 0" };
            yield return new object[] { "plate", 8, "Success splits 16985 | I1 160 (chart 28, two dirs 17, collisions 115, order 0) | I2 1 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 1 | I1 vertices 135 of 847 | closed | result I2 0 I3 0 | fallback faces 3 I3 0" };
            yield return new object[] { "wedge", 0, "Success splits 3659 | I1 27 (chart 10, two dirs 2, collisions 15, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 26 of 480 | closed | result I2 0 I3 0" };
            yield return new object[] { "wedge", 1, "Success splits 0 | I1 36 (chart 1, two dirs 6, collisions 29, order 0) | I2 1 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 1 | I1 vertices 32 of 477 | closed | result I2 0 I3 0" };
            yield return new object[] { "wedge", 2, "Success splits 0 | I1 55 (chart 0, two dirs 8, collisions 47, order 0) | I2 1 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 1 | I1 vertices 52 of 488 | closed | result I2 0 I3 0" };
            yield return new object[] { "wedge", 3, "Success splits 3505 | I1 17 (chart 10, two dirs 0, collisions 7, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 16 of 467 | closed | result I2 0 I3 0" };
            yield return new object[] { "wedge", 4, "Success splits 0 | I1 32 (chart 2, two dirs 8, collisions 22, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 31 of 475 | closed | result I2 0 I3 0" };
            yield return new object[] { "wedge", 5, "Success splits 0 | I1 41 (chart 1, two dirs 8, collisions 32, order 0) | I2 1 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 1 | I1 vertices 41 of 484 | closed | result I2 0 I3 0" };
            yield return new object[] { "wedge", 6, "Success splits 3522 | I1 22 (chart 9, two dirs 1, collisions 12, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 22 of 475 | closed | result I2 0 I3 0" };
            yield return new object[] { "wedge", 7, "Success splits 0 | I1 41 (chart 2, two dirs 9, collisions 29, order 1) | I2 3 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 3 | I1 vertices 39 of 486 | closed | result I2 0 I3 0 | fallback faces 2 I3 0" };
            yield return new object[] { "wedge", 8, "Success splits 3686 | I1 32 (chart 9, two dirs 1, collisions 22, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 31 of 464 | closed | result I2 0 I3 0" };
            yield return new object[] { "twin-box", 0, "Success splits 6178 | I1 23 (chart 12, two dirs 0, collisions 11, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 23 of 584 | closed | result I2 0 I3 0" };
            yield return new object[] { "twin-box", 1, "Success splits 6118 | I1 27 (chart 9, two dirs 2, collisions 16, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 24 of 574 | closed | result I2 0 I3 0" };
            yield return new object[] { "twin-box", 2, "Success splits 6060 | I1 15 (chart 10, two dirs 0, collisions 5, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 14 of 587 | closed | result I2 0 I3 0" };
            yield return new object[] { "twin-box", 3, "Success splits 6084 | I1 17 (chart 11, two dirs 0, collisions 6, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 17 of 605 | closed | result I2 0 I3 0" };
            yield return new object[] { "twin-box", 4, "Success splits 6062 | I1 24 (chart 11, two dirs 2, collisions 11, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 22 of 581 | closed | result I2 0 I3 0" };
            yield return new object[] { "twin-box", 5, "Success splits 6154 | I1 24 (chart 14, two dirs 0, collisions 10, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 23 of 562 | closed | result I2 0 I3 0" };
            yield return new object[] { "twin-box", 6, "Success splits 6264 | I1 23 (chart 13, two dirs 1, collisions 9, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 21 of 587 | closed | result I2 0 I3 0" };
            yield return new object[] { "twin-box", 7, "Success splits 6036 | I1 16 (chart 11, two dirs 0, collisions 5, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 14 of 579 | closed | result I2 0 I3 0" };
            yield return new object[] { "twin-box", 8, "Success splits 6216 | I1 23 (chart 9, two dirs 0, collisions 14, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 23 of 599 | closed | result I2 0 I3 0" };
            yield return new object[] { "profile 16 2", 0, "NoFaces splits 0 | I1 19 (chart 0, two dirs 6, collisions 13, order 0) | I2 5 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 5 | I1 vertices 18 of 59 | open | Euler differs | result I2 0 I3 0" };
            yield return new object[] { "profile 16 2 refined", 0, "Success splits 0 | I1 20 (chart 6, two dirs 4, collisions 10, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 16 of 61 | closed | result I2 0 I3 0 | fallback faces 2 I3 0" };
            yield return new object[] { "torus 4 0 refined", 0, "Success splits 234 | I1 27 (chart 15, two dirs 2, collisions 10, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 25 of 62 | closed | result I2 0 I3 0" };
            yield return new object[] { "torus 4 1 refined", 0, "Success splits 0 | I1 114 (chart 19, two dirs 22, collisions 73, order 0) | I2 0 | I3 0 | I4 0 | I2/I3 faces at I1 vertices 0 | I1 vertices 96 of 531 | closed | result I2 0 I3 0 | fallback faces 2 I3 0" };
        }

        // (the extraction and its repairs under test: without the last run on a remeshed copy, #2535, which closes some of these refusals)
        internal static QuadRemesher CaseOf(string name, int seed)
        {
            QuadRemesher q = CaseOfCore(name, seed);
            q.RemeshRetry = false;
            return q;
        }

        static QuadRemesher CaseOfCore(string name, int seed)
        {
            switch (name) {
                case "plate": {
                    DMesh3 m = QuadBooleanScenarioShapes.Shape("plate");
                    if (seed > 0) m = QuadBooleanScenarioShapes.RandomTieFlips(m, seed);
                    new Reducer(m) { MinCollapseTriangleAreaRelative = 0 }.ReduceToTriangleCount(m.TriangleCount / 3);
                    return new QuadRemesher(new DMesh3(m, true)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = QuadBooleanScenarioShapes.TargetOf("plate") };
                }
                case "wedge":
                case "twin-box": {
                    double t = QuadBooleanScenarioShapes.TargetOf(name);
                    DMesh3 s = QuadBooleanScenarioShapes.Shape(name);
                    if (seed > 0) s = QuadBooleanScenarioShapes.RandomTieFlips(s, seed);
                    DMesh3 r = QuadRemeshBooleanScenarioTests.SafeRemesh(s, (name == "twin-box" ? 2.0 / 3 : 0.5) * t, separateSweeps: false);     // (the counts are pinned on the old order)
                    return new QuadRemesher(r) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = t, PreserveCreases = true };
                }
                case "profile 16 2":
                case "profile 16 2 refined": {
                    DMesh3 p = ProfileInput.Build(16, 2, portable: true);      // (the fuzzer's "profile 16 2" on Linux, the same on every platform)
                    double tp = 0.15 * p.GetBounds().MaxDim;
                    if (name.EndsWith("refined")) p = QuadRemesher.RefinedCopy(p, 0.5 * tp, out int _);
                    return new QuadRemesher(p) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = tp, PreserveCreases = true };
                }
                case "torus 4 0 refined": {
                    DMesh3 m = PipelineFuzzer.BuildInput(PipelineChain.Parse("torus 4 0"));
                    double f = 0.13 * m.GetBounds().MaxDim;
                    return new QuadRemesher(QuadRemesher.RefinedCopy(m, 0.5 * f, out int _)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = 0.8 * f };
                }
                case "torus 4 1 refined": {
                    DMesh3 m = PipelineFuzzer.BuildInput(PipelineChain.Parse("torus 4 1"));
                    double f = 0.05 * m.GetBounds().MaxDim;
                    return new QuadRemesher(QuadRemesher.RefinedCopy(m, 0.5 * f, out int _)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = 0.9 * f, PreserveCreases = true };
                }
            }
            throw new ArgumentException(name);
        }

        [Theory, MemberData(nameof(Baseline))]
        public void Baseline_CountsArePinned(string name, int seed, string expected)
        {
            QuadExtractionInvariants.Report r = QuadExtractionInvariants.Run(CaseOf(name, seed));
            Assert.Equal(r.I2 + r.I3, r.BuildFacesDropped);         // the tracing is BuildFaces'
            Assert.Equal(expected, r.ToString());
        }
    }
}
