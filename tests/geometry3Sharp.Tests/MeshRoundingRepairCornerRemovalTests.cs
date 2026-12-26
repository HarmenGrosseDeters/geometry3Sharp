using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The last resort of MeshRoundingRepair for a needle with a corner of valence 3 (#2979, docs/internal/design/SAFE_ROUNDING_D1_DRIFT.md
    /// section 10): the corner is removed and its three triangles become one. The mitered offset of a flat terrain block of 1500 m was
    /// refused with one such needle left: its edges were longer than the bound, or contracting them made another defect.
    /// </summary>
    public class MeshRoundingRepairCornerRemovalTests
    {
        const double Bound = 1e-5;      // of the diagonal

        // a triangle (a, p, q) in a flat face with p and q 1e-3 bounds apart, split by a vertex u length (two) bounds from p and q, height above it (in
        // bounds). a, p and q stay where they are and the edge p-q is locked, so only u can go
        static MeshRoundingRepair NeedleCase(double height, out int u, bool fixU = false, double scale = 1, double length = 2)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 4 }.Generate().MakeDMesh();
            double bound = Bound * m.CachedBounds.DiagonalLength;
            bool inside(int v) => m.GetVertex(v).z == 1 && Math.Abs(m.GetVertex(v).x) < 0.9 && Math.Abs(m.GetVertex(v).y) < 0.9;
            int e = m.EdgeIndices().First(k => inside(m.GetEdgeV(k).a) && inside(m.GetEdgeV(k).b));
            int p = m.GetEdgeV(e).a, c = m.GetEdgeV(e).b, a = m.GetEdgeOpposingV(e).a;
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo split));
            int q = split.vNew;
            m.SetVertex(q, m.GetVertex(p) + 1e-3 * bound * (m.GetVertex(c) - m.GetVertex(p)).Normalized);
            int t = m.FindTriangle(a, p, q);
            Assert.Equal(MeshResult.Ok, m.PokeTriangle(t, out DMesh3.PokeTriangleInfo poke));
            u = poke.new_vid;
            Vector3d mid = 0.5 * (m.GetVertex(p) + m.GetVertex(q));
            m.SetVertex(u, mid + length * bound * (m.GetVertex(a) - mid).Normalized + height * bound * Vector3d.AxisZ);
            foreach (int v in m.VertexIndices().ToList())
                m.SetVertex(v, scale * m.GetVertex(v));
            var stay = new HashSet<int> { a, p, q };
            if (fixU)
                stay.Add(u);
            return new MeshRoundingRepair(m) {
                SharedPositionsTouch = true, MaxDisplacement = Bound, FixedVertexF = stay.Contains, FixedHard = true,
                LockedEdgeF = (x, y) => (x == p && y == q) || (x == q && y == p)
            };
        }

        static void Without(Action run)
        {
            // (nor the joint sample stage after it, which repairs some of these states)
            MeshRoundingRepair.NoCornerRemovalOnThisThread = MeshRoundingRepair.NoJointSampleOnThisThread = true;
            try {
                run();
            } finally {
                MeshRoundingRepair.NoCornerRemovalOnThisThread = MeshRoundingRepair.NoJointSampleOnThisThread = false;
            }
        }

        [Theory]
        [InlineData(0)]
        [InlineData(0.5)]
        public void Needle_IsRepairedByRemovingItsCorner(double height)
        {
            MeshRoundingRepair before = NeedleCase(height, out int _), r = NeedleCase(height, out int u);
            Without(() => before.Apply());
            Assert.True(before.RemainingDegenerate > 0, $"{before.InitialDegenerate} {before.Collapses} {before.Flips} {before.Moves}");
            Assert.True(r.Apply(), $"{r.RemainingDegenerate} {r.RemainingIntersections}");
            Assert.Equal(1, r.VertexRemovals);
            Assert.False(r.Mesh.IsVertex(u));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.InRange(r.MaxDrift, height * r.MaxLength * (1 - 1e-5), r.MaxLength);
        }

        [Fact]
        public void Needle_StaysWhereTheCornerIsFartherThanTheBound_OrFixed()
        {
            foreach (MeshRoundingRepair r in new[] { NeedleCase(1.5, out int _), NeedleCase(0, out int _, true) }) {
                r.Apply();
                Assert.Equal(0, r.VertexRemovals);
            }
        }

        [Fact]
        public void Needle_Pow2ScalesBitIdentical_ReuseSameAsFresh()
        {
            MeshRoundingRepair first = NeedleCase(0.5, out int _);
            Assert.True(first.Apply());
            foreach (double scale in new[] { 1024.0, 1.0 / 4096 }) {
                MeshRoundingRepair r = NeedleCase(0.5, out int _, false, scale);
                Assert.True(r.Apply());
                Assert.Equal(1, r.VertexRemovals);
                foreach (int v in r.Mesh.VertexIndices().ToList())
                    r.Mesh.SetVertex(v, r.Mesh.GetVertex(v) / scale);
                Assert.Equal("", Invariance.Difference(first.Mesh, r.Mesh));
            }
            DMesh3 result = first.Mesh;
            first.Mesh = NeedleCase(0.5, out int _).Mesh;
            Assert.True(first.Apply());
            Assert.Equal(1, first.VertexRemovals);
            Assert.Equal("", Invariance.Difference(result, first.Mesh));
        }

        // the default setting: no list of the vertices at a position is kept
        [Fact]
        public void Needle_WithoutSharedPositionsTouch_IsRepairedToo()
        {
            MeshRoundingRepair r = NeedleCase(0.5, out int u);
            r.SharedPositionsTouch = false;
            Assert.True(r.Apply());
            Assert.Equal(1, r.VertexRemovals);
            Assert.False(r.Mesh.IsVertex(u));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        // three needles in three boxes: each is removed
        [Fact]
        public void Needles_AreAllRepaired()
        {
            MeshRoundingRepair one = NeedleCase(0.5, out int _);
            var all = new DMesh3();
            var stay = new HashSet<int>();
            var locks = new HashSet<Index2i>();
            for (int k = 0; k < 3; ++k) {
                DMesh3 box = NeedleCase(0.5, out int _).Mesh;
                MeshTransforms.Translate(box, new Vector3d(4 * k, 0, 0));
                new MeshEditor(all).AppendMesh(box, out int[] map);
                foreach (int v in box.VertexIndices())
                    if (one.FixedVertexF(v))
                        stay.Add(map[v]);
                foreach (int e in box.EdgeIndices()) {
                    Index2i ev = box.GetEdgeV(e);
                    if (one.LockedEdgeF(ev.a, ev.b)) {
                        locks.Add(new Index2i(map[ev.a], map[ev.b]));
                        locks.Add(new Index2i(map[ev.b], map[ev.a]));
                    }
                }
            }
            var r = new MeshRoundingRepair(all) {
                SharedPositionsTouch = true, MaxDisplacement = Bound, FixedVertexF = stay.Contains, FixedHard = true, LockedEdgeF = (x, y) => locks.Contains(new Index2i(x, y))
            };
            Assert.True(r.Apply(), $"{r.RemainingDegenerate}");
            Assert.Equal(3, r.VertexRemovals);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(all));
        }

        [Fact]
        public void Needle_StaysWhereAnEdgeOfTheCornerIsLocked()
        {
            MeshRoundingRepair r = NeedleCase(0.5, out int u);
            Func<int, int, bool> before = r.LockedEdgeF;
            int x = r.Mesh.VtxVerticesItr(u).First();
            r.LockedEdgeF = (i, j) => before(i, j) || (i == u && j == x) || (i == x && j == u);
            Assert.False(r.Apply());
            Assert.Equal(0, r.VertexRemovals);
            Assert.True(r.Mesh.IsVertex(u));
        }

        // the new triangle belongs to the face of the largest of the three, not to the needle's
        [Fact]
        public void Needle_TheNewTriangleGetsTheGroupOfTheLargest()
        {
            for (int first = 0; first < 3; ++first) {
                MeshRoundingRepair r = NeedleCase(0, out int u);
                DMesh3 m = r.Mesh;
                m.EnableTriangleGroups();
                List<int> fan = m.VtxTrianglesItr(u).ToList();
                for (int k = 0; k < 3; ++k)
                    m.SetTriangleGroup(fan[k], 10 + k);
                List<int> ring = m.VtxVerticesItr(u).ToList();
                // (a third of the way along one of the long edges, so that one triangle is clearly the largest)
                Vector3d far = m.GetVertex(ring.OrderByDescending(v => m.GetVertex(v).Distance(m.GetVertex(u))).First());
                m.SetVertex(u, m.GetVertex(u) + first * 1e-9 * (far - m.GetVertex(u)));
                int largest = m.GetTriangleGroup(fan.OrderByDescending(t => m.GetTriArea(t)).First());
                Assert.True(r.Apply());
                Assert.Equal(1, r.VertexRemovals);
                int made = m.FindTriangle(ring[0], ring[1], ring[2]);
                Assert.True(made >= 0);
                Assert.Equal(largest, m.GetTriangleGroup(made));
            }
        }

        // the step has a budget of its own: where it runs out, only CornerStageStopped says so
        [Fact]
        public void Budget_TheStageHasItsOwn_AndDoesNotReachTheRepairs()
        {
            MeshRoundingRepair r = NeedleCase(0.5, out int _);
            r.CornerEffortDivisor = int.MaxValue;
            r.CollectDiagnostics = true;
            Assert.False(r.Apply());
            Assert.Equal(0, r.VertexRemovals);
            Assert.True(r.CornerStageStopped);
            Assert.False(r.EvaluationLimitReached);
            Assert.False(r.StoppedByPairTests);
            Assert.EndsWith(" corner_stopped=1", r.Diagnostics.Summary());
            r.CornerEffortDivisor = 1;
            Assert.True(r.Apply());
            Assert.False(r.CornerStageStopped);
            Assert.EndsWith(" corner_stopped=0", r.Diagnostics.Summary());
        }

        // also where the measured drift before it has used more pair tests than the repair had left (they count, but that stage has a budget of its own): two
        // boxes that cross far beyond the bound keep it busy
        [Fact]
        public void Budget_PairTestsUsedUpBefore_TheStageStillRuns()
        {
            MeshRoundingRepair Case()
            {
                MeshRoundingRepair r = NeedleCase(0.5, out int _);
                foreach (double x in new[] { 4.0, 4.5 }) {
                    DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, x, x), Vector3d.One) }.Generate().MakeDMesh();
                    new MeshEditor(r.Mesh).AppendMesh(box, out int[] _);
                }
                return r;
            }
            MeshRoundingRepair joint = Case(), measured = Case();
            Without(() => {
                measured.Apply();
                MeshRoundingRepair.NoMeasuredDriftOnThisThread = true;
                try {
                    joint.Apply();
                } finally {
                    MeshRoundingRepair.NoMeasuredDriftOnThisThread = false;
                }
            });
            Assert.True(joint.PairTests > 0 && measured.PairTests > joint.PairTests, $"{joint.PairTests} {measured.PairTests}");
            MeshRoundingRepair all = Case();
            all.MaxPairTests = joint.PairTests;
            all.PairTestsDefectScale = 1e300;      // (the budget does not grow)
            all.Apply();
            Assert.False(all.EvaluationLimitReached);
            Assert.True(all.PairTests > all.MaxPairTests);
            Assert.True(all.VertexRemovals == 1, $"{joint.PairTests} {measured.PairTests} {all.PairTests} {all.CornerStageStopped}");
        }

        // once the needle is gone the step is over: the far corner of its triangle, by then a free corner of valence 3 in the plane, stays
        [Fact]
        public void Needle_AnIntactCornerOfTheNewTriangleStays()
        {
            MeshRoundingRepair r = NeedleCase(0, out int u);
            DMesh3 m = r.Mesh;
            List<int> ring = m.VtxVerticesItr(u).ToList();
            int far = ring.OrderByDescending(v => m.GetVertex(v).Distance(m.GetVertex(u))).First();
            ring.Remove(far);
            // (a free vertex w halfway to the far corner: u is taken out, w put in, and u again next to p and q)
            Vector3d at = m.GetVertex(u), mid = 0.5 * (m.GetVertex(ring[0]) + m.GetVertex(ring[1]));
            m.SetVertex(u, 0.5 * (mid + m.GetVertex(far)));
            int w = u;
            Assert.Equal(MeshResult.Ok, m.PokeTriangle(m.FindTriangle(w, ring[0], ring[1]), out DMesh3.PokeTriangleInfo poke));
            m.SetVertex(poke.new_vid, at);
            Assert.True(r.Apply(), $"{r.RemainingDegenerate}");
            Assert.Equal(1, r.VertexRemovals);
            Assert.False(m.IsVertex(poke.new_vid));
            Assert.True(m.IsVertex(w));
            Assert.Equal(3, m.GetVtxEdgeCount(w));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // crossings that nothing can repair do not keep the step from the needle
        [Fact]
        public void Needle_IsRepairedAlsoWhereCrossingsAreLeft()
        {
            MeshRoundingRepair r = NeedleCase(0.5, out int u);
            Func<int, bool> before = r.FixedVertexF;
            int count = r.Mesh.MaxVertexID;
            foreach (double x in new[] { 4.0, 4.5 }) {
                DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, x, x), Vector3d.One) }.Generate().MakeDMesh();
                new MeshEditor(r.Mesh).AppendMesh(box, out int[] _);
            }
            r.FixedVertexF = v => v >= count || before(v);
            Assert.False(r.Apply());
            Assert.Equal(1, r.VertexRemovals);
            Assert.False(r.Mesh.IsVertex(u));
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.True(r.RemainingIntersections > 0);
        }

        // needles in a needle: the corner w of the inner ones is the first to go, that leaves the outer one degenerate, and then its corner u goes. With w
        // nearer to the one end and to the other
        [Fact]
        public void NestedNeedles_AreRemovedOneAfterTheOther()
        {
            for (int side = 0; side < 2; ++side) {
                MeshRoundingRepair r = NeedleCase(0, out int u, length: 4);
                DMesh3 m = r.Mesh;
                List<int> ring = m.VtxVerticesItr(u).ToList();
                int p = ring[0], q = ring[1];
                foreach (int x in ring)
                    foreach (int y in ring)
                        if (x < y && m.GetVertex(x).Distance(m.GetVertex(y)) < m.GetVertex(p).Distance(m.GetVertex(q))) {
                            p = x; q = y;
                        }
                Assert.Equal(MeshResult.Ok, m.PokeTriangle(m.FindTriangle(u, p, q), out DMesh3.PokeTriangleInfo poke));
                int w = poke.new_vid;
                Vector3d mid = 0.5 * (m.GetVertex(p) + m.GetVertex(q));
                m.SetVertex(w, mid + (side == 0 ? 0.4 : 0.6) * (m.GetVertex(u) - mid));
                long most = 0;
                Without(() => {
                    MeshRoundingRepair other = NeedleCase(0, out int _, length: 4);
                    other.Mesh = new DMesh3(m);
                    other.Apply();
                    most = other.MaxEvaluations;
                });
                Assert.True(r.Apply(), $"{r.RemainingDegenerate} {r.VertexRemovals}");
                Assert.Equal(2, r.VertexRemovals);
                Assert.Equal(most, r.MaxEvaluations);
                Assert.False(m.IsVertex(u) || m.IsVertex(w));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            }
        }

        // the removal is an edit of the full repair only: not of a check without passes or of a search alone
        [Fact]
        public void Needle_StaysWithoutPasses_AndInASearchAlone()
        {
            MeshRoundingRepair none = NeedleCase(0.5, out int _), search = NeedleCase(0.5, out int _);
            none.MaxPasses = 0;
            search.SearchWithoutPasses = true;
            foreach (MeshRoundingRepair r in new[] { none, search }) {
                Assert.False(r.Apply());
                Assert.Equal(0, r.VertexRemovals);
            }
        }

        // end to end: a plate minus a finer copy of it turned by 1e-9, whose strict rounding was refused where the joint stage does not try the
        // pairs with a fixed corner (the first two states of FixedCornerStates, 6 = without the extension)
        static ExactMeshBoolean Plates(int n, Similarity s = null, bool serial = false, int skip = 6)
        {
            return n == 2
                ? MeshRoundingRepairTestsJointMove.RunPlatesStrict("wave", 2, 2, 0.02, 1.4895744956295086E-09, -1.1, 0, false, skip, s, serial)
                : MeshRoundingRepairTestsJointMove.RunPlatesStrict("wave", 3, 3, 0.002, 1.1612562144082896E-09, -1.1, 0, false, skip, s, serial);
        }

        static void AssertClean(ExactMeshBoolean op)
        {
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
            Assert.True(op.Rounding.IsClean);
            Assert.True(op.Rounding.MaxDrift <= op.Rounding.MaxLength);
            Assert.True(op.Result.IsClosed());
            Assert.True(op.Result.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(op.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, false));
        }

        [Theory]
        [InlineData(2)]
        [InlineData(3)]
        public void Boolean_RefusedWithoutTheRemoval_IsCleanWithIt(int n)
        {
            ExactMeshBoolean before = null;
            Without(() => before = Plates(n));
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, before.Status);
            ExactMeshBoolean op = Plates(n);
            AssertClean(op);
            Assert.True(op.Rounding.VertexRemovals > 0);
            Assert.Equal(0, op.Rounding.JointSampleProposals);      // (what the removal repairs never gets to the sample stage)
            // (the same solid as the one the joint moves of the fixed corners repair, which only move vertices)
            ExactMeshBoolean moved = Plates(n, null, false, 0);
            AssertClean(moved);
            Assert.Equal(0, moved.Rounding.VertexRemovals);
            // (the passes after the removal contract one edge more)
            Assert.Equal(moved.Result.VertexCount - op.Rounding.VertexRemovals - (op.Rounding.Collapses - moved.Rounding.Collapses), op.Result.VertexCount);
            double volume = Invariance.Volume(moved.Result), area = Invariance.Area(moved.Result), bound = op.Rounding.MaxLength;
            Assert.True(Math.Abs(volume - Invariance.Volume(op.Result)) <= bound * area, $"{volume:R} {Invariance.Volume(op.Result):R} {bound:R} {area:R}");
            Assert.Equal("", Invariance.Difference(op.Result, Plates(n, null, true).Result));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Boolean_CleanInEveryFrame_BitIdenticalForPow2(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            ExactMeshBoolean op = Plates(2, s);
            AssertClean(op);
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                Assert.True(op.Rounding.VertexRemovals > 0);
                Assert.Equal("", Invariance.Difference(Plates(2).Result, Invariance.MappedBack(op.Result, s)));
            }
        }
    }
}
