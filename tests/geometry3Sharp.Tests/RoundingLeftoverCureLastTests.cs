using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactMeshBoolean.RoundingLeftoverCure (#4491, docs/internal/design/SAFE_ROUNDING.md section 9.8): it comes after every other step that could answer the result, so a clean
    /// result stays the same; and its last step takes out the triangles with two corners at one exact point, which no move of points cures
    /// </summary>
    public class RoundingLeftoverCureLastTests
    {
        static ExactMeshBoolean Computed(ExactMeshBoolean op) { Assert.True(op.Compute(), op.Error); return op; }

        // ---- after the other steps ----

        static ExactMeshBoolean Chain(int seed, int step, bool cure)
        {
            (DMesh3 a, DMesh3 b, Ops op) = RoundingCrossedContactRefusalTests.Chain(seed, step);
            return Computed(new ExactMeshBoolean(a, b, op) { RoundingLeftoverCure = cure });
        }

        /// <summary> sheets crossed in a contact edge (#3379): the cure of its own answers them, with the option as without. (It was switched off with the option: the first two were not clean) </summary>
        [Theory]
        [InlineData(465628, 5)]
        [InlineData(1186334, 4)]
        [InlineData(20612, 2)]
        [InlineData(105078, 5)]
        public void CrossedContacts_KeepTheirOwnCure(int seed, int step)
        {
            ExactMeshBoolean off = Chain(seed, step, false), on = Chain(seed, step, true);
            Assert.True(off.RoundingClean && on.RoundingClean, on.Rounding.NotCleanReason);
            Assert.Equal("", BooleanFuzzCheck.SameBits(off.Result, on.Result, 1));
            Assert.False(on.Counts.ContainsKey("rounding_leftover_cure"));
        }

        static ExactMeshBoolean Odd(int seed, bool cure, Action<ExactMeshBoolean> set)
        {
            var op = new ExactMeshBoolean(BooleanManySolidsCases.Make("near", seed, out _).ToList(), w => w.Count(x => x > 0) % 2 == 1) { RoundingLeftoverCure = cure };
            set(op);
            return Computed(op);
        }

        /// <summary> the retries of the caller come first too: what one of them cleans is the same with the option </summary>
        [Theory]
        [InlineData(1050)]
        [InlineData(1103)]
        [InlineData(1239)]
        public void TheCallersRetries_ComeFirst(int seed)
        {
            foreach (bool lastOrders in new[] { false, true }) {
                Action<ExactMeshBoolean> set = op => { if (lastOrders) op.RoundingLastOrders = 3; else op.RoundingRetryOrders = 3; };
                ExactMeshBoolean off = Odd(seed, false, set), on = Odd(seed, true, set);
                if (lastOrders == false)
                    Assert.True(off.RoundingClean);
                if (off.RoundingClean)
                    Assert.Equal("", BooleanFuzzCheck.SameBits(off.Result, on.Result, 1));
                Assert.True(on.RoundingClean, on.Rounding.NotCleanReason);
            }
        }

        /// <summary> what they leave is cured then, and the result says so </summary>
        [Fact]
        public void WhatTheRetriesLeave_IsCured()
        {
            ExactMeshBoolean off = Odd(1146, false, op => op.RoundingRetryOrders = 3), on = Odd(1146, true, op => op.RoundingRetryOrders = 3);
            Assert.False(off.RoundingClean);
            Assert.True(on.RoundingClean, on.Rounding.NotCleanReason);
            Assert.Equal(1, on.Counts["rounding_leftover_cure"]);
            Assert.Equal("", BooleanOracle.CleanReason(on.Result));
            Assert.True(on.Rounding.MaxDrift <= on.Rounding.MaxLength);
        }

        static MeshRoundingRepair Left(int crossings, int degenerate, int contacts, int disparity = 0)
        {
            return new MeshRoundingRepair(new DMesh3()) { RemainingIntersections = crossings, RemainingDegenerate = degenerate, RemainingFalseContacts = contacts, ScaleDisparity = disparity };
        }

        /// <summary> the second result replaces the first one where it is clean, or has fewer defects and no kind of them more </summary>
        [Fact]
        public void TheCure_IsTakenOnlyWhereItIsBetter()
        {
            MeshRoundingRepair failed = Left(1, 3, 1);
            Assert.True(ExactMeshBoolean.leftover_cure_is_better(Left(0, 0, 0), failed));
            Assert.True(ExactMeshBoolean.leftover_cure_is_better(Left(1, 2, 1), failed));
            Assert.False(ExactMeshBoolean.leftover_cure_is_better(Left(1, 3, 1), failed));
            Assert.False(ExactMeshBoolean.leftover_cure_is_better(Left(2, 0, 0), failed));
            Assert.False(ExactMeshBoolean.leftover_cure_is_better(Left(0, 4, 0), failed));
            Assert.False(ExactMeshBoolean.leftover_cure_is_better(Left(0, 1, 2), failed));
            Assert.False(ExactMeshBoolean.leftover_cure_is_better(Left(0, 1, 0, 1), failed));
        }

        // ---- triangles with two corners at one point ----

        static readonly Vector3d P = Vector3d.Zero, C = new Vector3d(1, 0, 0), D = new Vector3d(-1, 0, 0), U = new Vector3d(0, 1, 0), L = new Vector3d(0, -1, 0);

        // corners by name: the letter is the point, a digit one of its copies
        static DMesh3 Named(string tris, out Dictionary<string, int> at, Vector3d shift = default(Vector3d), DMesh3 into = null)
        {
            var points = new Dictionary<char, Vector3d> { { 'P', P }, { 'C', C }, { 'D', D }, { 'U', U }, { 'L', L }, { 'M', new Vector3d(-1, 1, 0) }, { 'Q', new Vector3d(0, 1, 1) }, { 'R', new Vector3d(1, 1, 1) }, { 'X', new Vector3d(0, 0, 1) }, { 'Y', new Vector3d(0, 0, -1) } };
            DMesh3 m = into ?? new DMesh3();
            at = new Dictionary<string, int>();
            foreach (string t in tris.Split(' ')) {
                string[] n = t.Split(',');
                foreach (string s in n)
                    if (at.ContainsKey(s) == false)
                        at[s] = m.AppendVertex(points[s[0]] + shift);
                Assert.True(m.AppendTriangle(at[n[0]], at[n[1]], at[n[2]]) >= 0);
            }
            return m;
        }

        // an exact point id per position
        static MeshRoundingRepair Repair(DMesh3 m)
        {
            Vector3d[] all = m.VertexIndices().Select(v => m.GetVertex(v)).Distinct().ToArray();
            int[] id = Enumerable.Range(0, m.MaxVertexID).Select(v => m.IsVertex(v) ? Array.IndexOf(all, m.GetVertex(v)) : -1).ToArray();
            return new MeshRoundingRepair(m) { PointIdF = v => v < id.Length ? id[v] : -1, SharedPositionsTouch = true, MovePointsAtOpenEdges = true };
        }

        // two triangles over the edge P1-P2 of no length, between an upper and a lower half
        const string Pair = "P1,C,U P1,U,D P2,D,L P2,L,C C,P1,P2 P1,D,P2";
        // the same between two sheets that lie on each other: P1 and P2 have the neighbour U too, so they can't become one vertex
        const string Neck = "P1,C,U P1,U,D P2,D,U P2,U,C C,P1,P2 P1,D,P2";

        [Fact]
        public void APairOnOneEdge_IsTakenOutAndTheRestJoined()
        {
            DMesh3 m = Named(Pair, out _);
            Assert.Equal(2, Repair(m).TakeOutPointTrianglesForTests());
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.Equal(new Vector2i(4, 5), new Vector2i(m.TriangleCount, m.VertexCount));
            Assert.Equal(4, m.BoundaryEdgeIndices().Count());
            Assert.All(m.TriangleIndices(), t => Assert.Equal(.5, m.GetTriArea(t)));
        }

        /// <summary> a repair that only looks takes nothing out, and nothing goes where vertices or edges are held </summary>
        [Fact]
        public void OnlyWhereAllowed()
        {
            MeshRoundingRepair look = Repair(Named(Pair, out _));
            look.MaxPasses = 0;
            look.Apply();
            Assert.Equal(new Vector2i(6, 2), new Vector2i(look.Mesh.TriangleCount, look.RemainingDegenerate));
            MeshRoundingRepair hard = Repair(Named(Pair, out _)), locks = Repair(Named(Pair, out _));
            hard.FixedHard = true;
            locks.LockedEdgeF = (x, y) => true;
            Assert.Equal(0, hard.TakeOutPointTrianglesForTests() + locks.TakeOutPointTrianglesForTests());
            Assert.Equal(12, hard.Mesh.TriangleCount + locks.Mesh.TriangleCount);
        }

        /// <summary> no edge may get open: where the two sides can't be joined everything stays, bit for bit </summary>
        [Fact]
        public void WhatCannotBeJoined_Stays()
        {
            DMesh3 m = Named(Neck, out _), before = new DMesh3(m);
            Assert.True(m.IsClosed());
            MeshRoundingRepair r = Repair(m);
            Assert.Equal(0, r.TakeOutPointTrianglesForTests());
            Assert.Equal("", Invariance.Difference(before, m));
            Assert.True(m.IsClosed() && m.CheckValidity(eFailMode: FailMode.ReturnOnly));
        }

        /// <summary> two sheets that cross in the edge P-C: beside a triangle without an area that can't be seen, so it is looked at again when that is gone </summary>
        [Fact]
        public void ACrossingAtThem_IsCountedOnceTheyAreGone()
        {
            MeshRoundingRepair r = Repair(Named(Pair + " P3,C2,X P3,Y,C2", out _));
            r.MaxPasses = 0;
            r.Apply();
            Assert.Equal(new Vector2i(2, 0), new Vector2i(r.RemainingDegenerate, r.RemainingCrossedContacts));
            Assert.Equal(2, r.TakeOutPointTrianglesForTests());
            Assert.Equal(1, r.RemainingCrossedContacts);
        }

        /// <summary> one that can't be joined holds only its own group back </summary>
        [Fact]
        public void TheGroups_AreTriedOneByOne()
        {
            DMesh3 m = Named(Neck, out _);
            Named(Pair, out _, new Vector3d(5, 0, 0), m);
            Named(Pair, out _, new Vector3d(9, 0, 0), m);
            MeshRoundingRepair r = Repair(m);
            Assert.Equal(4, r.TakeOutPointTrianglesForTests());
            Assert.Equal(6 + 4 + 4, m.TriangleCount);
            Assert.Equal(2, m.TriangleIndices().Count(t => m.GetTriArea(t) == 0));
            Assert.Equal(8, m.BoundaryEdgeIndices().Count());
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            foreach (int v in m.VertexIndices())
                Assert.All(m.VertexIndices().Where(u => m.GetVertex(u) == m.GetVertex(v)), u => Assert.Equal(r.PointIdF(v), r.PointIdF(u)));
        }

        /// <summary>
        /// a vertex left with two fans gets a copy, with the id of its point (a free vertex id of the mesh is used again: that one had no point). The second pair of
        /// triangles, at P3, keeps P1 in the mesh, so that its id is not the free one
        /// </summary>
        [Fact]
        public void TwoFans_GetACopyOfThePoint()
        {
            var m = new DMesh3();
            int free = m.AppendVertex(new Vector3d(7, 7, 7));
            m.AppendVertex(new Vector3d(8, 7, 7));
            m.RemoveVertex(free);
            var first = new DMesh3(m);
            Named("P2,L,C P2,D,M C,P1,P2 P1,D,P2", out Dictionary<string, int> at, default(Vector3d), m);
            // (the free id is taken by the first corner: free another one, after the mesh is built)
            m = first;
            int hold = m.AppendVertex(new Vector3d(6, 7, 7));
            Named("P2,L,C P2,D,M C,P1,P2 P1,D,P2 P1,Q,R", out at, default(Vector3d), m);
            m.RemoveVertex(hold);
            MeshRoundingRepair r = Repair(m);
            int id = r.PointIdF(at["P2"]), open = m.BoundaryEdgeIndices().Count();
            Assert.Equal(2, r.TakeOutPointTrianglesForTests());
            Assert.Equal(3, m.TriangleCount);
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            int[] copies = m.VertexIndices().Where(v => m.GetVertex(v) == P).ToArray();
            Assert.Equal(3, copies.Length);
            Assert.Contains(hold, copies);
            Assert.All(copies, v => Assert.Equal(id, r.PointIdF(v)));
            Assert.Equal(open, m.BoundaryEdgeIndices().Count());
        }

        static ExactMeshBoolean Sheets(int seed, int copies, double small, double far, Func<Vector3d, Vector3d> f = null)
        {
            DMesh3[] ab = RoundingLeftoverCureTests.Sheets(new RoundingLeftoverCureTests.Case { Seed = seed, Copies = copies, Small = small, Far = far });
            if (f != null)
                foreach (DMesh3 m in ab)
                    foreach (int v in m.VertexIndices())
                        m.SetVertex(v, f(m.GetVertex(v)));
            return RoundingLeftoverCureTests.Operation(ab, true);
        }

        /// <summary> booleans that ended with such triangles: clean, the same again on one instance and at 2^k scales, bit for bit </summary>
        [Theory]
        [InlineData(6, 4, 1e-6, 1e3)]
        [InlineData(86, 7, 2e-4, 0)]
        [InlineData(173, 7, 2e-4, 0)]
        [InlineData(174, 4, 2e-4, 1e3)]
        public void ABoolean_IsCleanWithoutThem(int seed, int copies, double small, double far)
        {
            ExactMeshBoolean on = Computed(Sheets(seed, copies, small, far));
            Assert.True(on.RoundingClean, on.Rounding.NotCleanReason);
            Assert.Equal(2, on.Rounding.PointTrianglesRemoved);
            Assert.True(on.Result.CheckValidity(eFailMode: FailMode.ReturnOnly) && Invariance.AllFinite(on.Result));
            Assert.True(on.Rounding.MaxDrift <= on.Rounding.MaxLength);
            // the whole mesh judged anew
            var again = new MeshRoundingRepair(new DMesh3(on.Result)) { PointIdF = on.Rounding.PointIdF, SharedPositionsTouch = true, MaxPasses = 0 };
            again.Apply();
            Assert.Equal(0, again.RemainingIntersections + again.RemainingDegenerate + again.RemainingFalseContacts);
            Assert.Equal(again.RemainingCrossedContacts, on.Rounding.RemainingCrossedContacts);
            DMesh3 first = on.Result;
            Computed(on);
            Assert.Equal("", BooleanFuzzCheck.SameBits(first, on.Result, 1));
            foreach (double s in new[] { 1024.0, 1.0 / 4096 })
                Assert.Equal("", BooleanFuzzCheck.SameBits(first, Computed(Sheets(seed, copies, small, far, p => s * p)).Result, s));
        }

        /// <summary> the option on the frames of the harness: what it calls clean is clean </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void OnEveryFrame_ACleanResultIsClean(string name)
        {
            Similarity s = Similarity.ByName(name);
            ExactMeshBoolean on = Computed(Sheets(6, 4, 1e-6, 1e3, s.Apply));
            Assert.Equal(0, on.Rounding.RemainingIntersections + on.Rounding.RemainingFalseContacts);
            Assert.True(on.RoundingClean, on.Rounding.NotCleanReason);
            Assert.True(on.Result.CheckValidity(eFailMode: FailMode.ReturnOnly) && Invariance.AllFinite(on.Result));
            Assert.True(on.Rounding.MaxDrift <= on.Rounding.MaxLength);
        }
    }
}
