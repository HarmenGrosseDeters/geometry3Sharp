using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The last resort of MeshRoundingRepair for a needle with a corner of valence 3 (#2979, docs/design/SAFE_ROUNDING_D1_DRIFT.md
    /// section 10): the corner is removed and its three triangles become one. The mitered offset of a flat terrain block of 1500 m was
    /// refused with one such needle left: its edges were longer than the bound, or contracting them made another defect.
    /// </summary>
    public class MeshRoundingRepairCornerRemovalTests
    {
        const double Bound = 1e-5;      // of the diagonal

        // a triangle (a, p, q) in a flat face with p and q 1e-3 bounds apart, split by a vertex u two bounds from p and q, height above it (in
        // bounds). a, p and q stay where they are and the edge p-q is locked, so only u can go
        static MeshRoundingRepair NeedleCase(double height, out int u, bool fixU = false, double scale = 1)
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
            m.SetVertex(u, mid + 2 * bound * (m.GetVertex(a) - mid).Normalized + height * bound * Vector3d.AxisZ);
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
            MeshRoundingRepair.NoCornerRemovalOnThisThread = true;
            try {
                run();
            } finally {
                MeshRoundingRepair.NoCornerRemovalOnThisThread = false;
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
            Assert.InRange(r.LargestBound(), height * r.MaxLength * (1 - 1e-5), r.MaxLength);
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
