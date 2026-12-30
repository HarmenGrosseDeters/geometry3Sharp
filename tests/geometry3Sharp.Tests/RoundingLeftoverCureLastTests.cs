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

        /// <summary> what they leave is cured then (one degenerate triangle, which they could have answered), and the result says so </summary>
        [Fact]
        public void WhatTheRetriesLeave_IsCured()
        {
            Action<ExactMeshBoolean> set = op => { op.RoundingRetryOrders = 3; op.RoundingLeftoverCureMaxPairTests = 2000000; };
            ExactMeshBoolean off = Odd(1050, false, set), on = Odd(1050, true, set);
            Assert.False(off.RoundingClean);
            Assert.True(on.RoundingClean, on.Rounding.NotCleanReason);
            Assert.Equal(1, on.Counts["rounding_leftover_cure"]);
            Assert.Equal("", BooleanOracle.CleanReason(on.Result));
            Assert.True(on.Rounding.MaxDrift <= on.Rounding.MaxLength);
        }

        static MeshRoundingRepair Left(int crossings, int degenerate, int contacts, int disparity = 0, int removed = 0, int crossed = 0)
        {
            return new MeshRoundingRepair(new DMesh3()) { RemainingIntersections = crossings, RemainingDegenerate = degenerate, RemainingFalseContacts = contacts, ScaleDisparity = disparity,
                RemovedResolvable = removed, RemainingCrossedContacts = crossed };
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
            // (a part that could stay is gone; sheets crossed in a contact edge)
            Assert.False(ExactMeshBoolean.leftover_cure_is_better(Left(0, 1, 0, 0, 1), failed));
            Assert.False(ExactMeshBoolean.leftover_cure_is_better(Left(0, 1, 0, 0, 0, 1), failed));
            Assert.True(ExactMeshBoolean.leftover_cure_is_better(Left(0, 1, 0, 0, 1), Left(1, 3, 1, 0, 1)));
            Assert.True(ExactMeshBoolean.leftover_cure_is_better(Left(0, 0, 0, 0, 0, 1), Left(0, 0, 0, 0, 0, 2)));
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
            MeshRoundingRepair r = Repair(m);
            Assert.Equal(2, r.TakeOutPointTrianglesForTests());
            Assert.Equal(2, r.RemovedTriangles);
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.Equal(new Vector2i(4, 5), new Vector2i(m.TriangleCount, m.VertexCount));
            Assert.Equal(4, m.BoundaryEdgeIndices().Count());
            Assert.All(m.TriangleIndices(), t => Assert.Equal(.5, m.GetTriArea(t)));
        }

        /// <summary> the rounding has put the third corner at the same position too, though it is another point: no edge of the two triangles has a length (this was an exception, on a web model) </summary>
        [Fact]
        public void AThirdCornerRoundedToTheSamePlace_IsStillAnotherPoint()
        {
            DMesh3 m = Named(Pair, out Dictionary<string, int> at);
            MeshRoundingRepair r = Repair(m);
            m.SetVertex(at["C"], m.GetVertex(at["P1"]));
            Assert.Equal(2, r.TakeOutPointTrianglesForTests());
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.Equal(new Vector2i(4, 5), new Vector2i(m.TriangleCount, m.VertexCount));
            Assert.Equal(4, m.BoundaryEdgeIndices().Count());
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
            // (at the start none was seen)
            Assert.Equal(0, r.InitialCrossedContacts);
        }

        const string TwoFans = "P2,L,C P2,D,M C,P1,P2 P1,D,P2";

        /// <summary>
        /// the same where the step also frees a vertex, and a copy at another place takes its id: a list of the positions that still has the vertex at the old place would call that a
        /// contact of two points, and the crossing would not be looked for
        /// </summary>
        [Fact]
        public void AFreedIdUsedAgain_IsNoContact()
        {
            DMesh3 m = Named(Pair + " P3,C2,X P3,Y,C2", out Dictionary<string, int> near);
            Named(TwoFans, out Dictionary<string, int> far, new Vector3d(5, 0, 0), m);
            MeshRoundingRepair r = Repair(m);
            Assert.Equal(4, r.TakeOutPointTrianglesForTests());
            // (the case is that one: an id of the first place is at the second now)
            Assert.Contains(near.Values, v => m.IsVertex(v) && m.GetVertex(v) == new Vector3d(5, 0, 0));
            Assert.Equal(1, r.RemainingCrossedContacts);
        }

        /// <summary> a vertex that only they used goes with them </summary>
        [Fact]
        public void NoVertexStaysAlone()
        {
            DMesh3 m = Named("P1,C,P2 P2,C,P1", out _);
            Named("P1,L,D", out _, new Vector3d(5, 0, 0), m);
            Assert.Equal(2, Repair(m).TakeOutPointTrianglesForTests());
            Assert.Equal(new Vector2i(1, 3), new Vector2i(m.TriangleCount, m.VertexCount));
        }

        /// <summary> the exact points per vertex: a copy has that of its original, with the id of a removed vertex (which had another point) as with a new one </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheExactPoints_FollowTheCopies(bool freeId)
        {
            var m = new DMesh3();
            int free = m.AppendVertex(new Vector3d(7, 7, 7));
            Named(TwoFans + " P1,Q,R", out _, default(Vector3d), m);
            int[] pointId = Enumerable.Range(0, m.MaxVertexID).Select(v => 10 + m.VertexIndices().First(u => m.GetVertex(u) == m.GetVertex(v))).ToArray();
            ExactPoint3[] exact = m.Vertices().Select(p => ExactPoint3.FromInteger((long)p.x, (long)p.y, (long)p.z)).ToArray(), given = (ExactPoint3[])exact.Clone();
            int max = m.MaxVertexID;
            if (freeId)
                m.RemoveVertex(free);
            var r = new MeshRoundingRepair(m) { PointIdF = v => v < pointId.Length ? pointId[v] : -1, SharedPositionsTouch = true, MovePointsAtOpenEdges = true };
            Assert.Same(exact, r.with_points_of_copies(exact, pointId));
            Assert.Equal(2, r.TakeOutPointTrianglesForTests());
            Assert.Equal(freeId, m.MaxVertexID == max);
            Assert.True(freeId ? m.GetVertex(free) == P : m.IsVertex(max));
            ExactPoint3[] after = r.with_points_of_copies(exact, pointId);
            Assert.All(m.VertexIndices(), v => Assert.Equal(m.GetVertex(v), after[v].ToVector3d()));
            Assert.Equal(given, exact);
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
        [InlineData(6, 4, 1e-6, 1e3, 2)]
        // (the box around the result grows in the last place, and the passes that then run once more remove them)
        [InlineData(86, 7, 2e-4, 0, 0)]
        [InlineData(173, 7, 2e-4, 0, 2)]
        [InlineData(174, 4, 2e-4, 1e3, 2)]
        public void ABoolean_IsCleanWithoutThem(int seed, int copies, double small, double far, int takenOut)
        {
            ExactMeshBoolean on = Sheets(seed, copies, small, far);
            on.ComputeExactVertices = true;
            Computed(on);
            Assert.Equal(on.Rounding.OpenEdgePairTests, on.Counts["rounding_leftover_pair_tests"]);
            // (the surface stays within the bound; a vertex can also move along it)
            Assert.All(on.Result.VertexIndices(), v => Assert.InRange(on.ResultExactVertices[v].ToVector3d().Distance(on.Result.GetVertex(v)), 0, 1.5 * on.Rounding.MaxLength));
            Assert.True(on.RoundingClean, on.Rounding.NotCleanReason);
            Assert.Equal(takenOut, on.Rounding.PointTrianglesRemoved);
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

        static Vector3d Offset(Random r, double size) { return new Vector3d((r.NextDouble() - .5) * size, (r.NextDouble() - .5) * size, (r.NextDouble() - .5) * size); }

        static DMesh3 Moved(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            var moved = new DMesh3(m);
            foreach (int v in moved.VertexIndices())
                moved.SetVertex(v, f(m.GetVertex(v)));
            return moved;
        }

        // a rough ball against copies of a part of it, each turned a little (a scene of the review of PR 4524)
        static ExactMeshBoolean RoughBall(int seed)
        {
            var r = new Random(seed * 7919 + 1);
            double small = Math.Pow(10, -3 - r.NextDouble() * 5), far = r.Next(3) == 0 ? Math.Pow(10, r.Next(1, 4)) : 0;
            Ops op = new[] { Ops.Union, Ops.Union, Ops.Intersection, Ops.Difference }[r.Next(4)];
            Func<Vector3d, Vector3d, Vector3d> turn = (p, k) => { Vector3d c = k.Cross(p); return p + 2 / (1 + k.Dot(k)) * (c + k.Cross(c)); };
            Func<Vector3d, Vector3d> single = p => new Vector3d((float)p.x, (float)p.y, (float)p.z);
            Vector3d frame = Offset(r, 3);
            int copies = 1 + r.Next(5);
            DMesh3 a = Moved(new Sphere3Generator_NormalizedCube() { Radius = .5, EdgeVertices = 3 + r.Next(4) }.Generate().MakeDMesh(), p => p + Offset(r, .03));
            a = Moved(a, p => single(turn(p, frame)));
            DMesh3 part = new DMesh3(a), b = new DMesh3();
            foreach (int t in part.TriangleIndices().ToArray())
                if (r.Next(4) == 0)
                    part.RemoveTriangle(t);
            part.CompactInPlace();
            for (int i = 0; i < 1 + copies / 2; i++) {
                Vector3d k = Offset(r, small), shift = Offset(r, r.Next(2) == 0 ? 0 : small * .1);
                MeshEditor.Append(b, Moved(part, p => single(turn(p, k) + shift)));
            }
            if (r.Next(2) == 0) {
                DMesh3 swap = a; a = b; b = swap;
            }
            var away = new Vector3d(far, 1.3 * far, .7 * far);
            return new ExactMeshBoolean(Moved(a, p => p + away), Moved(b, p => p + away), op) { AllowOpenMeshes = true, RoundingLeftoverCure = true, ComputeExactVertices = true };
        }

        /// <summary> results with copies of a vertex: every exact point belongs to its vertex (that of a removed vertex was up to 50,000 times the bound away), and the end is judged on the mesh as it is </summary>
        [Theory]
        [InlineData(712, 0)]
        [InlineData(164, 3)]
        public void ABooleanWithCopies_HasTheRightExactPoints(int seed, int retries)
        {
            ExactMeshBoolean ball = RoughBall(seed);
            ball.RoundingRetryOrders = retries;
            ExactMeshBoolean on = Computed(ball);
            Assert.True(on.RoundingClean, on.Rounding.NotCleanReason);
            Assert.True(on.Rounding.PointTrianglesRemoved > 0);
            Assert.All(on.Result.VertexIndices(), v => Assert.InRange(on.ResultExactVertices[v].ToVector3d().Distance(on.Result.GetVertex(v)), 0, 1.5 * on.Rounding.MaxLength));
        }

        /// <summary> a defect that failed is not tried again after every repair elsewhere: the same result bit for bit, with less work (#4491) </summary>
        [Theory]
        [InlineData(300, 4, .6)]
        [InlineData(280, 4, .8)]
        [InlineData(410, 10, .6)]
        [InlineData(690, 6, .6)]
        // (a repair beside a failed defect makes it curable)
        [InlineData(1100, 5, .96)]
        [InlineData(10100, 6, .85)]
        public void FailedDefects_AreRemembered(int seed, int count, double work)
        {
            ExactMeshBoolean every = NearlyEqualBodiesInARow(seed, count), once = NearlyEqualBodiesInARow(seed, count);
            every.RoundingLeftoverCureMaxPairTests = once.RoundingLeftoverCureMaxPairTests = 20000000;
            EveryTime(every);
            Assert.True(once.Compute());
            Assert.Equal(0, every.Rounding.SampleTriesSaved);
            Assert.True(once.Rounding.SampleTriesSaved > 0);
            Assert.True(once.Rounding.OpenEdgePairTests < work * every.Rounding.OpenEdgePairTests, once.Rounding.OpenEdgePairTests + " of " + every.Rounding.OpenEdgePairTests);
            Assert.Equal("", BooleanFuzzCheck.SameBits(every.Result, once.Result, 1));
            Assert.True(once.Compute());
            Assert.Equal("", BooleanFuzzCheck.SameBits(every.Result, once.Result, 1));
        }

        /// <summary> so the work limit is enough for defects that it did not reach before </summary>
        [Theory]
        [InlineData(420, 10)]
        [InlineData(540, 10)]
        public void FailedDefects_LeaveWorkForTheOthers(int seed, int count)
        {
            ExactMeshBoolean every = NearlyEqualBodiesInARow(seed, count), once = NearlyEqualBodiesInARow(seed, count);
            every.RoundingLeftoverCureMaxPairTests = once.RoundingLeftoverCureMaxPairTests = 300000;
            EveryTime(every);
            Assert.True(once.Compute());
            Assert.True(every.Rounding.RemainingFalseContacts + every.Rounding.RemainingDegenerate > 0);
            Assert.Equal(0, once.Rounding.RemainingFalseContacts + once.Rounding.RemainingDegenerate + once.Rounding.RemainingIntersections);
        }

        /// <summary> the check mode makes every try that was passed over and throws if one succeeds, or if a proposal reaches out of the space remembered for its defect; it
        /// changes nothing else </summary>
        [Theory]
        [InlineData(280, 4)]
        [InlineData(300, 4)]
        public void FailedDefects_FailAgain(int seed, int count) { FailAgain(() => NearlyEqualBodiesInARow(seed, count)); }

        /// <summary> the same with triangles much larger than the bound: the space of a defect reaches as far as those of its neighbours </summary>
        [Fact]
        public void FailedDefects_BetweenLargeTriangles_FailAgain()
        {
            FailAgain(() => new ExactMeshBoolean(BooleanManySolidsCases.Make("near", 1146, out _).ToList(), x => x.Count(y => y > 0) % 2 == 1) { RoundingConflictSearch = true, RoundingLeftoverCure = true });
        }

        static void FailAgain(Func<ExactMeshBoolean> make)
        {
            ExactMeshBoolean plain = make(), check = make();
            Assert.True(plain.Compute());
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                Assert.True(check.Compute());
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.True(check.Rounding.SampleTriesSaved > 0);
            Assert.Equal(plain.Rounding.OpenEdgePairTests, check.Rounding.OpenEdgePairTests);
            Assert.Equal("", BooleanFuzzCheck.SameBits(plain.Result, check.Result, 1));
        }

        /// <summary> the memory works the same in every frame scaled by a power of two </summary>
        [Theory]
        [InlineData(-20)]
        [InlineData(11)]
        public void FailedDefects_AreRememberedAtEveryScale(int exponent)
        {
            double scale = Math.Pow(2, exponent);
            ExactMeshBoolean plain = NearlyEqualBodiesInARow(300, 4), scaled = NearlyEqualBodiesInARow(300, 4, scale);
            Assert.True(plain.Compute());
            Assert.True(scaled.Compute());
            Assert.True(plain.Rounding.SampleTriesSaved > 0);
            Assert.Equal(plain.Rounding.SampleTriesSaved, scaled.Rounding.SampleTriesSaved);
            Assert.Equal("", BooleanFuzzCheck.SameBits(plain.Result, scaled.Result, scale));
        }

        static ExactMeshBoolean SceneByDefault(string kind, int seed, double scale = 1)
        {
            return new ExactMeshBoolean(BooleanManySolidsCases.Make(kind, seed, out _).Select(m => Moved(m, p => scale * p)).ToList(), w => w.Count(x => x > 0) % 2 == 1);
        }

        /// <summary> with few defects the searches of single vertices come before the stage of whole points: it alone leaves these unclean (#4491) </summary>
        [Theory]
        [InlineData("near", 3938)]
        [InlineData("near", 4261)]
        [InlineData("hollow", 2578)]
        public void SingleVerticesFirst_CleanWhatWholePointsLeave(string kind, int seed)
        {
            ExactMeshBoolean on = SceneByDefault(kind, seed), without = SceneByDefault(kind, seed);
            Assert.True(on.Compute());
            Assert.True(on.RoundingClean);
            Assert.Equal("", BooleanOracle.CleanReason(on.Result));
            Assert.Equal(0, on.Rounding.SearchesGivenUp);
            MeshRoundingRepair.NoConflictSearchOnThisThread = true;
            try {
                Assert.True(without.Compute());
            } finally {
                MeshRoundingRepair.NoConflictSearchOnThisThread = false;
            }
            Assert.False(without.RoundingClean);
            DMesh3 first = new DMesh3(on.Result);
            Assert.True(on.Compute());
            Assert.Equal("", BooleanFuzzCheck.SameBits(first, on.Result, 1));
            foreach (double scale in new[] { Math.Pow(2, -9), Math.Pow(2, 14) }) {
                ExactMeshBoolean scaled = SceneByDefault(kind, seed, scale);
                Assert.True(scaled.Compute());
                Assert.Equal("", BooleanFuzzCheck.SameBits(first, scaled.Result, scale));
            }
        }

        static int DefectsBefore(MeshRoundingRepair r) { return r.pairsBeforeOpenEdges + r.badBeforeOpenEdges + r.contactsBeforeOpenEdges; }

        static ExactMeshBoolean InARow(string kind, int seed, int count)
        {
            var parts = BooleanManySolidsCases.Make(kind, seed, out _).ToList();
            double step = Math.Ceiling(1.25 * (parts.Max(m => m.CachedBounds.Max.x) - parts.Min(m => m.CachedBounds.Min.x)));
            return new ExactMeshBoolean(parts.Select(m => {
                var row = new DMesh3();
                for (int k = 0; k < count; k++)
                    MeshEditor.Append(row, Moved(m, p => p + new Vector3d(k * step, 0, 0)));
                return row;
            }).ToList(), w => w.Count(x => x > 0) % 2 == 1);
        }

        // the repair with the cure on what a boolean leaves without it; more than most defects: a search gives up after giveUp pair tests without a repair
        static Func<int, long, MeshRoundingRepair> GivingUp(ExactMeshBoolean off)
        {
            off.RoundingLeftoverCure = false;
            Assert.True(off.Compute());
            return (most, giveUp) => {
                var r = new MeshRoundingRepair(new DMesh3(off.Result)) { SharedPositionsTouch = true, MovePointsAtOpenEdges = true, PointIdF = off.Rounding.PointIdF, PatientSearchMostDefects = most, GiveUpPairTests = giveUp };
                r.Apply();
                return r;
            };
        }

        static int DefectsLeft(MeshRoundingRepair r) { return r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts; }

        /// <summary> exactly at the limit a search does not give up, one defect above it it does; crossings, degenerate triangles and contacts count </summary>
        [Fact]
        public void ASearch_GivesUpOnlyWithManyDefects()
        {
            Func<int, long, MeshRoundingRepair> run = GivingUp(SceneByDefault("hollow", 2578));
            MeshRoundingRepair any = run(0, 1);
            Assert.True(any.pairsBeforeOpenEdges > 0 && any.badBeforeOpenEdges > 0 && any.contactsBeforeOpenEdges > 0);
            MeshRoundingRepair above = run(DefectsBefore(any) - 1, 1), at = run(DefectsBefore(any), 1);
            Assert.True(above.SearchesGivenUp > 0 && above.IsClean == false);
            Assert.True(at.SearchesGivenUp == 0 && at.IsClean);
        }

        /// <summary> each repair gives the search its whole stretch again: here the stretch is shorter than the work of the whole search, and the result is that of a search that never gives up </summary>
        [Fact]
        public void ARepair_GivesTheSearchNewPatience()
        {
            Func<int, long, MeshRoundingRepair> run = GivingUp(InARow("near", 3938, 6));
            MeshRoundingRepair some = run(0, 75000), little = run(0, 1000);
            Assert.True(some.IsClean, some.NotCleanReason);
            Assert.True(some.SearchesGivenUp == 0 && some.JointSampleRepairs > 1);
            Assert.True(little.SearchesGivenUp == 1 && little.JointSampleRepairs < some.JointSampleRepairs);
            Assert.Equal("", BooleanFuzzCheck.SameBits(run(1000, 1).Mesh, some.Mesh, 1));
        }

        /// <summary> a search that repairs nothing more ends early: the same number of defects for less than two thirds of the work </summary>
        [Fact]
        public void GivingUp_SavesWork()
        {
            Func<int, long, MeshRoundingRepair> run = GivingUp(NearlyEqualBodiesInARow(410, 20));
            long stretch = new MeshRoundingRepair(new DMesh3()).GiveUpPairTests;
            MeshRoundingRepair patient = run(1000, stretch), some = run(0, stretch);
            Assert.True(some.SearchesGivenUp > 0 && 3 * some.ExactPairTests < 2 * patient.ExactPairTests, some.ExactPairTests + " of " + patient.ExactPairTests);
            Assert.Equal(DefectsLeft(patient), DefectsLeft(some));
        }

        /// <summary> the conflict stage does not give up: with a stretch of one pair test it makes the same moves </summary>
        [Fact]
        public void TheConflictStage_DoesNotGiveUp()
        {
            Func<int, long, MeshRoundingRepair> run = GivingUp(NearlyEqualBodiesInARow(410, 10));
            MeshRoundingRepair patient = run(1000, 1), some = run(0, 1);
            Assert.True(patient.ConflictMoves > 0 && some.ConflictMoves == patient.ConflictMoves && some.ConflictSearchProposals == patient.ConflictSearchProposals);
        }

        /// <summary> by default: more than 100 defects, which whole points alone leave as they are, and a clean result </summary>
        [Fact]
        public void WithManyDefects_TheSearchesStillCome()
        {
            ExactMeshBoolean on = InARow("near", 3564, 52);
            Assert.True(on.Compute());
            Assert.True(DefectsBefore(on.Rounding) > 100);
            Assert.True(on.RoundingClean, on.Rounding.NotCleanReason);
            Assert.Equal("", BooleanOracle.CleanReason(on.Result));
        }

        /// <summary> the search for contacts passes over points where only open parts meet, not over those where an open part touches a closed one (in check mode the
        /// repair compares it with the search over all points) </summary>
        [Theory]
        [InlineData(300, .3, false)]
        [InlineData(410, .01, false)]
        [InlineData(410, .01, true)]
        [InlineData(300, .01, true)]
        [InlineData(420, .01, true)]
        public void PointsOfOpenParts_ArePassedOverOnlyAlone(int seed, double length, bool sameVertices)
        {
            ExactMeshBoolean off = NearlyEqualBodies(seed);
            off.RoundingLeftoverCure = false;
            Assert.True(off.Compute());
            var m = new DMesh3(off.Result);
            int closed = m.MaxVertexID;
            Vector3d c = m.CachedBounds.Center;
            double far = length * m.CachedBounds.DiagonalLength;
            // open triangles at each point of two or more vertices, away from the middle: one with a vertex of its own, or one at every vertex there
            foreach (var at in off.Result.VertexIndices().GroupBy(v => off.Result.GetVertex(v)).Where(g => g.Count() > 1).ToList()) {
                Vector3d d = (at.Key - c).Normalized, e = d.UnitCross(new Vector3d(.3, .5, .8));
                foreach (int v in sameVertices ? at.ToList() : new List<int> { -1 })
                    Assert.True(m.AppendTriangle(v >= 0 ? v : m.AppendVertex(at.Key), m.AppendVertex(at.Key + far * d), m.AppendVertex(at.Key + far * d + 1e-3 * far * e)) >= 0);
            }
            Assert.True(m.MaxVertexID > closed);
            Func<int, int> id = off.Rounding.PointIdF;
            Func<bool, MeshRoundingRepair> run = check => {
                var r = new MeshRoundingRepair(new DMesh3(m)) { SharedPositionsTouch = true, MovePointsAtOpenEdges = true, PointIdF = v => v < closed ? id(v) : -1 };
                MeshRoundingRepair.CheckOnThisThread = check;
                try { r.Apply(); } finally { MeshRoundingRepair.CheckOnThisThread = false; }
                return r;
            };
            MeshRoundingRepair a = run(true), b = run(false);
            Assert.True(a.openEdgesTried && a.OpenEdgePairTests > 0);
            Assert.Equal("", BooleanFuzzCheck.SameBits(a.Mesh, b.Mesh, 1));
        }

        /// <summary> the call before the first edit: never for a mesh without defects, else once, with the mesh as it was </summary>
        [Fact]
        public void BeforeEdits_OnlyWithADefect()
        {
            var box = new TrivialBox3Generator().Generate().MakeDMesh();
            int calls = 0;
            var repair = new MeshRoundingRepair(box) { BeforeEdits = () => calls++ };
            Assert.True(repair.Apply());
            Assert.Equal(0, calls);
            DMesh3 flat = new DMesh3(box), start = null;
            Assert.Equal(MeshResult.Ok, flat.PokeTriangle(0, out DMesh3.PokeTriangleInfo poke));
            Index3i t = box.GetTriangle(0);
            flat.SetVertex(poke.new_vid, .5 * (box.GetVertex(t.a) + box.GetVertex(t.b)));
            DMesh3 given = new DMesh3(flat);
            repair = new MeshRoundingRepair(flat) { BeforeEdits = () => { calls++; start = new DMesh3(flat); } };
            repair.Apply();
            Assert.Equal(1, calls);
            Assert.Equal("", BooleanFuzzCheck.SameBits(given, start, 1));
            Assert.NotEqual("", BooleanFuzzCheck.SameBits(given, flat, 1));
            // coarse coordinates can lead to an edit without a defect
            DMesh3 far = Moved(box, p => p + new Vector3d(1e12, 0, 0));
            repair = new MeshRoundingRepair(far) { BeforeEdits = () => calls++, SearchesGivenUp = 5 };
            repair.Apply();
            Assert.Equal(2, calls);
            Assert.Equal(0, repair.SearchesGivenUp);
        }

        static void EveryTime(ExactMeshBoolean b)
        {
            MeshRoundingRepair.NoSampleMemoryOnThisThread = true;
            try {
                Assert.True(b.Compute());
            } finally {
                MeshRoundingRepair.NoSampleMemoryOnThisThread = false;
            }
        }

        /// <summary> no kind of defect gets more than there were before the cure (no crossing, two degenerate triangles, nine contacts: once 7 crossings) </summary>
        [Fact]
        public void AnUncleanResult_GetsNoNewKindOfDefect()
        {
            ExactMeshBoolean off = NearlyEqualBodies(2533), on = NearlyEqualBodies(2533);
            off.RoundingLeftoverCure = false;
            off.Compute();
            on.Compute();
            Assert.True(on.Rounding.RemainingIntersections <= off.Rounding.RemainingIntersections && on.Rounding.RemainingDegenerate <= off.Rounding.RemainingDegenerate
                && on.Rounding.RemainingFalseContacts <= off.Rounding.RemainingFalseContacts, on.Rounding.NotCleanReason);
        }

        /// <summary> the repair without the stage is made for comparison where it left more of any one kind, and only there </summary>
        [Theory]
        [InlineData(1, 2, 3, false)]
        [InlineData(2, 0, 0, true)]
        [InlineData(0, 3, 0, true)]
        [InlineData(0, 0, 4, true)]
        [InlineData(0, 0, 0, false)]
        public void MoreOfOneKind_IsNoticed(int crossings, int degenerate, int contacts, bool another)
        {
            MeshRoundingRepair r = Left(crossings, degenerate, contacts);
            r.openEdgesTried = true;
            r.pairsBeforeOpenEdges = 1; r.badBeforeOpenEdges = 2; r.contactsBeforeOpenEdges = 3;
            Assert.Equal(another, r.OpenEdgesLeftAnotherKind);
            r.openEdgesTried = false;
            Assert.False(r.OpenEdgesLeftAnotherKind);
        }

        /// <summary> the stage that runs once more for sheets crossed in a contact edge has its way back too (one of the 17 here) </summary>
        [Fact]
        public void TheSecondStage_HasItsWayBackToo() { Assert.Equal(17, Computed(NearlyEqualBodies(30)).Rounding.SmallerMoves); }

        /// <summary> on its way back a point does not sweep over another part of the mesh either </summary>
        [Fact]
        public void AWayBackOverAnotherPart_IsRefused()
        {
            ExactMeshBoolean on = Computed(RoughBall(118)), first;
            MeshRoundingRepair.FirstMovesOnThisThread = true;
            try { first = Computed(RoughBall(118)); } finally { MeshRoundingRepair.FirstMovesOnThisThread = false; }
            Assert.True(on.Rounding.SmallerMoves > 0);
            Assert.True(on.Rounding.PartJumpsRefused > first.Rounding.PartJumpsRefused, on.Rounding.PartJumpsRefused + " " + first.Rounding.PartJumpsRefused);
        }

        // three to six nearly equal closed boxes or tetrahedra, corners moved by one step of the grid (a scene of the review of PR 4524)
        static ExactMeshBoolean NearlyEqualBodies(int seed) { return OddOf(NearlyEqual(seed)); }

        static ExactMeshBoolean OddOf(List<DMesh3> bodies)
        {
            return new ExactMeshBoolean(bodies, w => w.Count(x => x > 0) % 2 == 1) { AllowOpenMeshes = true, RoundingLeftoverCure = true, RoundingConflictSearch = false };
        }

        // several of them beside each other in one boolean: each has defects of its own, near those of its bodies and far from the others
        static ExactMeshBoolean NearlyEqualBodiesInARow(int seed, int count, double scale = 1)
        {
            var row = new List<DMesh3>();
            for (int k = 0; k < count; k++) {
                List<DMesh3> bodies = NearlyEqual(seed + k);
                for (int i = 0; i < bodies.Count; i++) {
                    if (row.Count <= i)
                        row.Add(new DMesh3());
                    MeshEditor.Append(row[i], Moved(bodies[i], p => scale * (p + new Vector3d(Math.Pow(2, -20) * k, 0, 0))));
                }
            }
            return OddOf(row);
        }

        static List<DMesh3> NearlyEqual(int seed)
        {
            var r = new Random(seed);
            double u = Math.Pow(2, -32 + r.Next(4));
            r.Next(60); r.Next(4);
            int span = 6 + r.Next(20), count = 3 + r.Next(4);
            bool open = r.Next(4) != 0;
            DMesh3 first = null;
            var bodies = new List<DMesh3>();
            for (int i = 0; i < count; i++) {
                DMesh3 m = Body(r, u, span);
                if (open && r.Next(2) == 0)
                    for (int k = 1 + r.Next(3); k > 0 && m.TriangleCount > 2; k--)
                        m.RemoveTriangle(m.TriangleIndices().ElementAt(r.Next(m.TriangleCount)));
                if (i == 0) {
                    first = m;
                } else {
                    m = new DMesh3(first);
                    foreach (int v in m.VertexIndices())
                        if (r.Next(3) == 0)
                            m.SetVertex(v, m.GetVertex(v) + u * new Vector3d(r.Next(-1, 2), r.Next(-1, 2), r.Next(-1, 2)));
                    if (r.Next(3) == 0)
                        m = Moved(m, p => p + u * new Vector3d(r.Next(4), 0, 0));
                }
                bodies.Add(m);
            }
            return bodies;
        }

        static DMesh3 Body(Random r, double u, int span)
        {
            var m = new DMesh3();
            int kind = r.Next(3);
            Func<Vector3d> corner = () => new Vector3d(1 << 20, 1 << 19, -(1 << 20)) + u * new Vector3d(r.Next(span), r.Next(span), r.Next(span));
            int[] v = new int[8], q = { 0, 2, 3, 1, 4, 5, 7, 6, 0, 1, 5, 4, 2, 6, 7, 3, 0, 4, 6, 2, 1, 3, 7, 5 };
            if (kind == 0) {
                for (int i = 0; i < 4; i++)
                    v[i] = m.AppendVertex(corner());
                m.AppendTriangle(v[0], v[2], v[1]); m.AppendTriangle(v[0], v[1], v[3]); m.AppendTriangle(v[1], v[2], v[3]); m.AppendTriangle(v[2], v[0], v[3]);
            } else {
                Vector3d a = corner(), d = u * new Vector3d(3 + r.Next(span / 2), 3 + r.Next(span / 2), kind == 1 ? 1 + r.Next(3) : 3 + r.Next(span / 2));
                int j = kind == 1 ? 2 : 0;
                for (int i = 0; i < 8; i++)
                    v[i] = m.AppendVertex(a + new Vector3d((i & 1) * d.x, ((i >> 1) & 1) * d.y, (i >> 2) * d.z) + u * new Vector3d(r.Next(2) * r.Next(j + 1), r.Next(2), r.Next(2) * r.Next(j + 1)));
                for (int f = 0; f < 24; f += 4) {
                    m.AppendTriangle(v[q[f]], v[q[f + 1]], v[q[f + 2]]); m.AppendTriangle(v[q[f]], v[q[f + 2]], v[q[f + 3]]);
                }
            }
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0)
                m.ReverseOrientation();
            return m;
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
