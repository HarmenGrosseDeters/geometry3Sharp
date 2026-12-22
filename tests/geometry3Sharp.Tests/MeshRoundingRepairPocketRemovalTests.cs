using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshRoundingRepair.AllowZeroVolumePocketRemoval (#2904): the end of a locked, fixed, zero-length edge is merged into its twin; the triangles that
    // then coincide back to back are removed with it. Off by default.
    public class MeshRoundingRepairPocketRemovalTests
    {
        // an open patch: the twins 3 and 7 sit at the same point and share three neighbours (4, 6, 8) besides the apexes of their edge, so a plain contraction is refused
        // (the link condition) and the merge makes the triangles (3,8,4) and (7,4,8) one back-to-back pair. Vertices 0, 1, 2, 5 and the rim vertices carry the patch.
        static DMesh3 Pocket(double s)
        {
            var m = new DMesh3();
            Vector3d[] p = {
                new Vector3d(-1, 2, 0), new Vector3d(1, 2, 0.5), new Vector3d(-2, 0, 0.25), new Vector3d(0, 0, 0), new Vector3d(-1, -1, 0.75),
                new Vector3d(2, 0, 0.125), new Vector3d(1, -1, 0.5), new Vector3d(0, 0, 0), new Vector3d(0.5, -2, 0.375) };
            foreach (var q in p) m.AppendVertex(q * s);
            int[][] t = { new[]{0,1,3}, new[]{0,3,2}, new[]{2,3,4}, new[]{5,6,3}, new[]{5,3,1}, new[]{6,7,3}, new[]{6,4,7}, new[]{7,8,3}, new[]{7,4,8}, new[]{3,8,4} };
            foreach (var tr in t) Assert.True(m.AppendTriangle(tr[0], tr[1], tr[2]) >= 0);
            return m;
        }

        static MeshRoundingRepair Repair(DMesh3 m, bool allow)
        {
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = allow, MaxDisplacement = 1 };
            r.Apply();
            return r;
        }

        static string Key(DMesh3 m) => string.Join(";", m.TriangleIndices().Select(t => { Index3i tv = m.GetTriangle(t); var a = new[] { tv.a, tv.b, tv.c }; int k = Array.IndexOf(a, a.Min()); return $"{a[k]},{a[(k + 1) % 3]},{a[(k + 2) % 3]}"; }).OrderBy(x => x, StringComparer.Ordinal));

        [Fact]
        public void Fixture_PlainContractionIsRefused_AndTheTwinsShareThreeNeighbours()
        {
            DMesh3 m = Pocket(1);
            Assert.True(m.FindEdge(3, 7) >= 0);
            Assert.Equal(m.GetVertex(3), m.GetVertex(7));
            DMesh3.EdgeCollapseInfo info;
            Assert.NotEqual(MeshResult.Ok, new DMesh3(m, false).CollapseEdge(7, 3, out info));
        }

        [Fact]
        public void Off_TheTwinsStay()
        {
            DMesh3 m = Pocket(1);
            var r = Repair(m, false);
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.Equal(10, m.TriangleCount);
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1048576.0)]
        [InlineData(9.5367431640625e-07)]
        public void On_MergesTheTwins_RemovesThePair_NothingMoves(double s)
        {
            DMesh3 m = Pocket(s);
            DMesh3 before = new DMesh3(m, false);
            var r = Repair(m, true);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.Equal(6, m.TriangleCount);   // 10 - 2 (repeated vertex) - 2 (the back-to-back pair)
            foreach (int v in m.VertexIndices()) Assert.Equal(before.GetVertex(v), m.GetVertex(v));
            Assert.Equal(Key(Reference()), Key(m));
            // the vertex that lost all its triangles (8) and the vanished twin are gone; what is left is a valid mesh
            Assert.False(m.IsVertex(8));
            Assert.False(m.IsVertex(3));
            Assert.Equal(7, m.VertexCount);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        static DMesh3 Reference()
        {
            DMesh3 m = Pocket(1);
            Repair(m, true);
            return m;
        }

        // the twins share a neighbour x (4) that is not an apex of their edge, with no coincident pair: after the merge the direction b -> x would be used twice
        static DMesh3 SharedNeighbour()
        {
            var m = new DMesh3();
            // a = 0, b = 1 at one point; apexes p = 2, q = 3; shared x = 4; y1 = 5, y2 = 6 (a's side), z1 = 7, z2 = 8 (b's side)
            Vector3d[] pt = { new Vector3d(0, 0, 0), new Vector3d(0, 0, 0), new Vector3d(-2, 1, 0), new Vector3d(2, 1, 0), new Vector3d(0, 3, 1),
                new Vector3d(-1, 2, 0), new Vector3d(1, 2, 0.5), new Vector3d(2, -1, 0), new Vector3d(-2, -1, 0.25) };
            foreach (var q in pt) m.AppendVertex(q);
            int[][] t = { new[]{0,2,5}, new[]{0,5,4}, new[]{0,4,6}, new[]{0,6,3}, new[]{1,3,7}, new[]{1,7,4}, new[]{1,4,8}, new[]{1,8,2}, new[]{0,3,1}, new[]{1,2,0} };
            foreach (var tr in t) Assert.True(m.AppendTriangle(tr[0], tr[1], tr[2]) >= 0);
            return m;
        }

        [Fact]
        public void TwinsSharingAnotherNeighbour_WithoutAPair_AreNotMerged_AndTheMeshIsUntouched()
        {
            DMesh3 m = SharedNeighbour();
            Assert.True(m.FindEdge(0, 1) >= 0);
            var ids = m.TriangleIndices().ToArray();
            var tris = ids.Select(i => m.GetTriangle(i)).ToArray();
            var r = Repair(m, true);
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.Equal(ids, m.TriangleIndices().ToArray());
            for (int k = 0; k < ids.Length; ++k) Assert.Equal(tris[k], m.GetTriangle(ids[k]));   // not even a rolled-back edit
        }

        [Fact]
        public void TwinOnTheBoundary_IsNotMerged()
        {
            DMesh3 m = Pocket(1);
            m.RemoveTriangle(0);   // (0,1,3): the twin 3 is now on the rim
            Assert.True(m.IsBoundaryVertex(3));
            var r = Repair(m, true);
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
        }

        // F1: the twins share a back-to-back edge x-y that is no apex of a-b: the merge would split the link of b into two cycles (a bowtie)
        static DMesh3 SplitLink()
        {
            var m = new DMesh3();
            // a = 0, b = 1; apexes p = 2, q = 3; x = 4, y = 5; s1 = 6, t1 = 7, t2 = 8, s2 = 9
            Vector3d[] pt = { new Vector3d(0, 0, 0), new Vector3d(0, 0, 0), new Vector3d(-3, 1, 0), new Vector3d(3, 1, 0), new Vector3d(-1, 2, 0.5), new Vector3d(1, 2, 0.25),
                new Vector3d(-2, 3, 0), new Vector3d(2, 3, 0.125), new Vector3d(2, -2, 0), new Vector3d(-2, -2, 0.375) };
            foreach (var q in pt) m.AppendVertex(q);
            int[][] t = { new[]{0,2,6}, new[]{0,6,4}, new[]{0,4,5}, new[]{0,5,7}, new[]{0,7,3},
                new[]{1,3,8}, new[]{1,8,5}, new[]{1,5,4}, new[]{1,4,9}, new[]{1,9,2}, new[]{0,3,1}, new[]{1,2,0} };
            foreach (var tr in t) Assert.True(m.AppendTriangle(tr[0], tr[1], tr[2]) >= 0);
            return m;
        }

        [Fact]
        public void MergeThatSplitsTheLinkOfB_IsRefused_NoBowtie()
        {
            DMesh3 m = SplitLink();
            var ids = m.TriangleIndices().ToArray();
            var r = Repair(m, true);
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.Equal(ids, m.TriangleIndices().ToArray());
            Assert.Equal(0, m.VertexIndices().Count(v => m.IsBowtieVertex(v)));
        }

        // F2: a closed pillow component whose whole star pairs off, next to a tetrahedron: the merge would delete the component, which is no merge
        [Fact]
        public void MergeThatWouldDeleteAClosedComponent_IsRefused()
        {
            var m = new DMesh3();
            Vector3d[] pt = { new Vector3d(0, 0, 0), new Vector3d(0, 0, 0), new Vector3d(-2, 1, 0), new Vector3d(2, 1, 0), new Vector3d(-1, 2, 0.5), new Vector3d(1, 2, 0.25),
                new Vector3d(10, 0, 0), new Vector3d(11, 0, 0), new Vector3d(10, 1, 0), new Vector3d(10, 0, 1) };
            foreach (var q in pt) m.AppendVertex(q);
            // a = 0, b = 1, p = 2, q = 3, x = 4, y = 5: the pillow; 6..9 a tetrahedron
            int[][] t = { new[]{0,2,4}, new[]{0,4,5}, new[]{0,5,3}, new[]{1,3,5}, new[]{1,5,4}, new[]{1,4,2}, new[]{0,3,1}, new[]{1,2,0},
                new[]{6,8,7}, new[]{6,7,9}, new[]{7,8,9}, new[]{6,9,8} };
            foreach (var tr in t) Assert.True(m.AppendTriangle(tr[0], tr[1], tr[2]) >= 0);
            Assert.True(m.IsClosed());
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                var r = Repair(m, true);
                Assert.Equal(0, r.ZeroLengthEdgesMerged);
                Assert.Equal(12, m.TriangleCount);   // (the pillow's own overlaps stay: its folds are not this option's business)
            } finally { MeshRoundingRepair.CheckOnThisThread = false; }
        }

        // F3: with a LockedEdges entry at the vanishing vertex the merge refuses, and the plain contraction (which moves the lock to b) still happens: never worse than off
        [Fact]
        public void WhereTheMergeRefuses_ThePlainContractionStillRuns()
        {
            DMesh3 off = SplitCorner(), on = SplitCorner();
            var ro = new MeshRoundingRepair(off) { RemoveTinyComponents = false, LockedEdges = new HashSet<long> { MeshRoundingRepair.LockedKey(0, 3) } }; ro.Apply();
            var rn = new MeshRoundingRepair(on) { RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1, LockedEdges = new HashSet<long> { MeshRoundingRepair.LockedKey(0, 3) } }; rn.Apply();
            Assert.Equal(0, rn.ZeroLengthEdgesMerged);
            Assert.Equal(off.TriangleCount, on.TriangleCount);
            Assert.Equal(off.VertexCount, on.VertexCount);
            Assert.True(rn.Collapses >= ro.Collapses);
        }

        static DMesh3 SplitCorner()
        {
            var m = new DMesh3();
            Vector3d[] p = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1), new Vector3d(0, 0, 0) };
            foreach (var q in p) m.AppendVertex(q);
            int[][] t = { new[]{0,3,2}, new[]{3,0,4}, new[]{8,2,1}, new[]{8,1,5}, new[]{8,5,4}, new[]{0,2,8}, new[]{4,0,8},
                new[]{1,2,6}, new[]{1,6,5}, new[]{2,3,7}, new[]{2,7,6}, new[]{3,4,7}, new[]{4,5,6}, new[]{4,6,7} };
            foreach (var tr in t) Assert.True(m.AppendTriangle(tr[0], tr[1], tr[2]) >= 0);
            return m;
        }

        [Fact]
        public void OnWithCheckOnThisThread_TheMaintainedPairListsAgree()
        {
            DMesh3 m = Pocket(1);
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                var r = Repair(m, true);
                Assert.Equal(1, r.ZeroLengthEdgesMerged);
                Assert.Equal(0, r.RemainingIntersections);
                // (G7: the clean flag reads the position index at the end of Apply; a twin that stayed in it is a false contact)
                Assert.Equal(0, r.RemainingFalseContacts);
            } finally { MeshRoundingRepair.CheckOnThisThread = false; }
        }

        // C4: a pillow whose twin b is also a vertex of a tetrahedron: the link of b stays one cycle (the tetrahedron's), so only the added.Count guard keeps the merge from deleting the pillow
        [Fact]
        public void PillowSharingTheTwinWithATetrahedron_IsNotDeleted()
        {
            var m = new DMesh3();
            Vector3d[] pt = { new Vector3d(0, 0, 0), new Vector3d(0, 0, 0), new Vector3d(-2, 1, 0), new Vector3d(2, 1, 0), new Vector3d(-1, 2, 0.5), new Vector3d(1, 2, 0.25),
                new Vector3d(1, 0, 3), new Vector3d(0, 1, 3), new Vector3d(0, -1, 3) };
            foreach (var q in pt) m.AppendVertex(q);
            // pillow on a = 0, b = 1, p = 2, q = 3, x = 4, y = 5 (as in the closed-component test); the tetrahedron on b = 1 and 6, 7, 8
            int[][] t = { new[]{0,2,4}, new[]{0,4,5}, new[]{0,5,3}, new[]{1,3,5}, new[]{1,5,4}, new[]{1,4,2}, new[]{0,3,1}, new[]{1,2,0},
                new[]{1,7,6}, new[]{1,6,8}, new[]{1,8,7}, new[]{6,7,8} };
            foreach (var tr in t) Assert.True(m.AppendTriangle(tr[0], tr[1], tr[2]) >= 0);
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                var r = Repair(m, true);
                Assert.Equal(0, r.ZeroLengthEdgesMerged);
                Assert.Equal(12, m.TriangleCount);
            } finally { MeshRoundingRepair.CheckOnThisThread = false; }
        }

        // G7: with distinct exact points at the twins' position (PointIdF) the repair keeps a position index; the vanished twin must leave it
        [Fact]
        public void WithPointIds_TheVanishedTwinLeavesThePositionIndex()
        {
            DMesh3 m = Pocket(1);
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, PointIdF = v => v, FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
                r.Apply();
                Assert.Equal(1, r.ZeroLengthEdgesMerged);
                Assert.Equal(0, r.RemainingIntersections);
            } finally { MeshRoundingRepair.CheckOnThisThread = false; }
        }

        [Fact]
        public void WithPointIds_TheVanishedTwinLeavesThePositionIndex_NoCheckMode()
        {
            DMesh3 m = Pocket(1);
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, PointIdF = v => v, FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
            r.Apply();
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(0, r.RemainingFalseContacts);
            Assert.True(r.IsClean);
        }

        // the vertex that only the fold used is removed with it and `RemoveTinyComponents` can run after a merge
        [Fact]
        public void WithRemoveTinyComponentsOn_AMergeStillWorks()
        {
            DMesh3 m = Pocket(1);
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
            r.Apply();
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        // a tiny component goes after a merge (the mutant that drops `touched.Add(b)` is killed by AMergeAlone_LetsRemoveTinyComponentsRun below, not by this test)
        [Fact]
        public void AfterAMerge_TinyComponentsAreRemoved()
        {
            DMesh3 m = Pocket(1);
            // a tiny closed tetrahedron far from the patch
            int b0 = m.AppendVertex(new Vector3d(50, 0, 0)), b1 = m.AppendVertex(new Vector3d(50 + 1e-9, 0, 0)), b2 = m.AppendVertex(new Vector3d(50, 1e-9, 0)), b3 = m.AppendVertex(new Vector3d(50, 0, 1e-9));
            m.AppendTriangle(b0, b2, b1); m.AppendTriangle(b0, b1, b3); m.AppendTriangle(b1, b2, b3); m.AppendTriangle(b0, b3, b2);
            var r = new MeshRoundingRepair(m) { FixedVertexF = v => v < 9, LockedEdgeF = (a, b) => a < 9 && b < 9, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
            r.Apply();
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(6, m.TriangleCount);   // the pocket patch after the merge (10 - 4); the tiny tetrahedron is gone
        }

        static DMesh3 ClosedTinyPocket(double scale, double cx)
        {
            DMesh3 m = Pocket(1);
            // close the open patch with a cone over its boundary loop(s): a closed component
            var loops = new MeshBoundaryLoops(m);
            foreach (var loop in loops) {
                Vector3d c = Vector3d.Zero; foreach (int v in loop.Vertices) c += m.GetVertex(v); c /= loop.VertexCount;
                c += new Vector3d(0, 0, -1.5);
                int ap = m.AppendVertex(c);
                for (int i = 0; i < loop.VertexCount; ++i) {
                    int v0 = loop.Vertices[i], v1 = loop.Vertices[(i + 1) % loop.VertexCount];
                    if (m.AppendTriangle(v1, v0, ap) < 0) m.AppendTriangle(v0, v1, ap);
                }
            }
            foreach (int v in m.VertexIndices().ToArray()) m.SetVertex(v, m.GetVertex(v) * scale + new Vector3d(cx, 0, 0));
            return m;
        }

        // B4 (delta review of c2c2da9b): the merge counts as a touch of b. With nothing else touched, no bad triangle and no pair left, that touch is what lets
        // RemoveTinyComponents run: on this closed component of size about 2^-46 at x = 50 the run finds the component numerically thin (ScaleDisparity 1, not clean);
        // without the touch it never runs and the result reads clean. Kills the mutant that drops `touched.Add(b)` of the merge
        [Fact]
        public void AMergeAlone_LetsRemoveTinyComponentsRun()
        {
            DMesh3 m = ClosedTinyPocket(Math.Pow(2, -46), 50);
            var r = new MeshRoundingRepair(m) { AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
            r.Apply();
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(1, r.ScaleDisparity);
            Assert.False(r.IsClean);
            // the same without RemoveTinyComponents: the merge alone reads clean
            DMesh3 m2 = ClosedTinyPocket(Math.Pow(2, -46), 50);
            var r2 = new MeshRoundingRepair(m2) { AllowZeroVolumePocketRemoval = true, RemoveTinyComponents = false };
            r2.Apply();
            Assert.Equal(1, r2.ZeroLengthEdgesMerged);
            Assert.Equal(0, r2.ScaleDisparity);
            Assert.True(r2.IsClean);
        }

        // F1 of the exact delta review: the pair that goes with the merge removes the edges x-y, b-x, b-y of its triangles; a locked one refuses the merge (both sets)
        [Theory]
        [InlineData(4, 8, false)] [InlineData(3, 8, false)] [InlineData(7, 8, false)]
        [InlineData(4, 8, true)] [InlineData(3, 8, true)] [InlineData(7, 8, true)]
        public void LockedEdgeOfTheRemovedPair_StaysRefused(int x, int y, bool rule)
        {
            DMesh3 m = Pocket(1);
            var keys = new HashSet<long> { MeshRoundingRepair.LockedKey(x, y) };
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
            if (rule) r.RuleLockedEdges = keys; else r.LockedEdges = keys;
            r.Apply();
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.Equal(10, m.TriangleCount);
            Assert.True(m.FindEdge(x, y) != DMesh3.InvalidID);
        }

        // F2: the zero-length edge a-b itself locked (kills the mutant that lets it through)
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void LockedZeroLengthEdgeItself_StaysRefused(bool rule)
        {
            DMesh3 m = Pocket(1);
            var keys = new HashSet<long> { MeshRoundingRepair.LockedKey(3, 7) };
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
            if (rule) r.RuleLockedEdges = keys; else r.LockedEdges = keys;
            r.Apply();
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.Equal(10, m.TriangleCount);
        }

        // G7b: the vertex that only the removed fold used (8) leaves the position index too; a separate tetrahedron with a corner at its position would read as a false contact
        [Fact]
        public void WithPointIds_TheFoldOnlyVertexLeavesThePositionIndex_NoCheckMode()
        {
            DMesh3 m = Pocket(1);
            int c0 = m.AppendVertex(new Vector3d(0.5, -2, 0.375)), c1 = m.AppendVertex(new Vector3d(0.5, -3, 0.375)), c2 = m.AppendVertex(new Vector3d(1.5, -3, 0.375)), c3 = m.AppendVertex(new Vector3d(0.5, -3, 1.375));
            m.AppendTriangle(c0, c2, c1); m.AppendTriangle(c0, c1, c3); m.AppendTriangle(c1, c2, c3); m.AppendTriangle(c0, c3, c2);
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, PointIdF = v => v, FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
            r.Apply();
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(0, r.RemainingFalseContacts);
        }

        // completeness of the lock check (exact review of #2917, weak point: argued from one fixture): on two fixtures, whichever single edge is locked (either set),
        // a merge that still happens (the twin pair is tried in both directions, so a lock at one twin only blocks one of them) keeps that edge
        [Theory]
        [InlineData(0)] [InlineData(1)]
        public void WhicheverEdgeIsLocked_AMergeThatHappensKeepsIt(int fixture)
        {
            Func<DMesh3> make = fixture == 0 ? (Func<DMesh3>)(() => Pocket(1)) : () => ClosedTinyPocket(1, 0);
            DMesh3 before = make();
            var edges = new List<Index2i>();
            foreach (int e in before.EdgeIndices()) { Index2i ev = before.GetEdgeV(e); edges.Add(new Index2i(ev.a, ev.b)); }
            int refused = 0, merged = 0;
            foreach (Index2i ed in edges)
                foreach (bool rule in new[] { false, true }) {
                    DMesh3 m = make();
                    var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
                    var keys = new HashSet<long> { MeshRoundingRepair.LockedKey(ed.a, ed.b) };
                    if (rule) r.RuleLockedEdges = keys; else r.LockedEdges = keys;
                    r.Apply();
                    if (r.ZeroLengthEdgesMerged == 0) { ++refused; continue; }
                    ++merged;
                    Assert.True(m.IsVertex(ed.a) && m.IsVertex(ed.b) && m.FindEdge(ed.a, ed.b) != DMesh3.InvalidID, "locked edge " + ed.a + "-" + ed.b + " (rule " + rule + ") was removed by a merge");
                }
            Assert.True(refused > 0 && merged > 0, "refused " + refused + " merged " + merged);
        }

        [Fact]
        public void EdgeAtTheVanishingVertexInLockedEdges_StaysRefused()
        {
            DMesh3 m = Pocket(1);
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1, LockedEdges = new HashSet<long> { MeshRoundingRepair.LockedKey(3, 0), MeshRoundingRepair.LockedKey(7, 4) } };
            r.Apply();
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
        }

        [Fact]
        public void RuleLockedEdgeAtTheVanishingVertex_StaysRefused()
        {
            DMesh3 m = Pocket(1);
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = true, MaxDisplacement = 1 };
            r.RuleLockedEdges = new HashSet<long> { MeshRoundingRepair.LockedKey(3, 0), MeshRoundingRepair.LockedKey(7, 4) };
            r.Apply();
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
        }

        [Fact]
        public void Reuse_TheCounterIsResetByEveryApply()
        {
            DMesh3 m = Pocket(1);
            var r = Repair(m, true);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            r.Apply();
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
        }

        [Fact]
        public void TwinsAtDifferentPoints_AreNotMerged()
        {
            DMesh3 m = Pocket(1);
            m.SetVertex(7, new Vector3d(0, 1e-9, 0));
            var r = Repair(m, true);
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void InAnyFrame_NoVertexMoves_AndExactFramesAgreeBitForBit(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 m = Pocket(1);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
            DMesh3 before = new DMesh3(m, false);
            var r = Repair(m, true);
            Assert.True(r.ZeroLengthEdgesMerged <= 1);
            foreach (int v in m.VertexIndices()) Assert.Equal(before.GetVertex(v), m.GetVertex(v));
            if (sim.IsExact) {
                Assert.Equal(1, r.ZeroLengthEdgesMerged);
                Assert.Equal(Key(Reference()), Key(m));
            }
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();
    }
}
