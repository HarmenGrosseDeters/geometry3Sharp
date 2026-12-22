using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshRoundingRepair.AllowZeroVolumePocketRemoval, the folded pair (#2904): two triangles on the same three positions, one in each direction, that
    // share an edge x-y; their third corners are two vertices at one position, not joined by an edge. With both vertices fixed (a seam) no move or
    // contraction removes the crossing; the pair is dropped and the two vertices are merged
    public class MeshRoundingRepairFoldedPairTests
    {
        const int V1 = 0, V2 = 6, X = 1, Y = 3;

        // a dented octahedron, top 0, equator 1 2 3 4, bottom 5; the top is split along 1-0-3 into 0 (at 2's side) and 6 (at 4's side), and the slit
        // 1 0 3 6 is closed by the pair (1, 3, 0), (3, 1, 6)
        static DMesh3 Fold(Similarity s, Vector3d? second = null)
        {
            Vector3d top = new Vector3d(0.125, 0.25, 1.5);
            Vector3d[] p = { top, new Vector3d(2, 0, 0.25), new Vector3d(0.25, 1.75, 0), new Vector3d(-1.5, 0.125, 0.125), new Vector3d(0, -2, 0.5),
                new Vector3d(0.25, 0, -1.25), second ?? top };
            var m = new DMesh3();
            foreach (Vector3d q in p) m.AppendVertex(s.Apply(q));
            int[][] t = { new[]{V1,1,2}, new[]{V1,2,3}, new[]{V2,3,4}, new[]{V2,4,1}, new[]{V1,3,1}, new[]{V2,1,3},
                new[]{5,2,1}, new[]{5,3,2}, new[]{5,4,3}, new[]{5,1,4} };
            foreach (int[] f in t) Assert.True(m.AppendTriangle(f[0], f[1], f[2]) >= 0);
            return m;
        }

        static MeshRoundingRepair Repair(DMesh3 m, bool allow = true, System.Func<int, bool> isFixed = null, HashSet<long> locked = null, double bound = 1)
        {
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, FixedHard = true, FixedVertexF = isFixed ?? (v => true), LockedEdgeF = (a, b) => true,
                RemoveTinyComponents = false, AllowZeroVolumePocketRemoval = allow, LockedEdges = locked, MaxDisplacement = bound };
            r.Apply();
            return r;
        }

        static string Key(DMesh3 m)
        {
            return string.Join(";", m.TriangleIndices().Select(t => {
                Index3i f = m.GetTriangle(t);
                int k = f.a < f.b && f.a < f.c ? 0 : f.b < f.c ? 1 : 2;
                return $"{f[k]},{f[(k + 1) % 3]},{f[(k + 2) % 3]}";
            }).OrderBy(x => x, System.StringComparer.Ordinal));
        }

        public static IEnumerable<object[]> Frames() { return Similarity.All().Select(s => new object[] { s.Name }); }

        static Similarity Frame(string name) { return Similarity.All().First(s => s.Name == name); }

        [Fact]
        public void Fixture_IsClosed_AndTheTwinsAreNotJoinedByAnEdge()
        {
            DMesh3 m = Fold(Similarity.Identity);
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(m.GetVertex(V1), m.GetVertex(V2));
            Assert.True(m.FindEdge(V1, V2) < 0);
            Assert.True(m.FindEdge(X, Y) >= 0);
        }

        // the area of the pair is covered by nothing else once it is gone: its distance to what stays is drift, so a fold larger than the bound stays (#3250)
        [Fact]
        public void AFoldLargerThanTheBound_Stays()
        {
            DMesh3 m = Fold(Similarity.Identity);
            string before = Key(m);
            MeshRoundingRepair r = Repair(m, bound: new MeshRoundingRepair(m).MaxDisplacement);
            Assert.Equal(1, r.RemainingIntersections);
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.Equal(before, Key(m));
            r = Repair(m);
            Assert.Equal(0, r.RemainingIntersections);
            Assert.InRange(r.MaxDrift, 1.329, 1.33);
        }

        [Fact]
        public void Off_TheFoldStays()
        {
            DMesh3 m = Fold(Similarity.Identity);
            string before = Key(m);
            MeshRoundingRepair r = Repair(m, false);
            Assert.Equal(1, r.InitialIntersections);
            Assert.Equal(1, r.RemainingIntersections);
            Assert.Equal(before, Key(m));
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void On_ThePairGoes_TheTwinsAreMerged_NothingMoves(string frame)
        {
            Similarity s = Frame(frame);
            DMesh3 m = Fold(s);
            var before = new DMesh3(m, false);
            MeshRoundingRepair r = Repair(m);
            Assert.Equal(1, r.InitialIntersections);
            Assert.Equal(0, r.RemainingIntersections);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.InRange(r.MaxDrift / s.Scale, 1.328, 1.33);     // (no point moves; the distance is the height of the fold above what stays, #3250)
            Assert.Equal(8, m.TriangleCount);
            Assert.Equal(6, m.VertexCount);
            foreach (int v in m.VertexIndices()) Assert.Equal(before.GetVertex(v), m.GetVertex(v));
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            // the same triangles in every frame
            DMesh3 identity = Fold(Similarity.Identity);
            Repair(identity);
            Assert.Equal(Key(identity), Key(m));
        }

        [Fact]
        public void Reuse_ASecondApplyChangesNothing()
        {
            DMesh3 m = Fold(Similarity.Identity);
            MeshRoundingRepair r = Repair(m);
            string once = Key(m);
            r.Apply();
            Assert.Equal(once, Key(m));
            Assert.Equal(0, r.RemainingIntersections);
        }

        // the vertex that is fixed is the one that stays, whichever of the two it is
        [Theory]
        [InlineData(V1, V2)]
        [InlineData(V2, V1)]
        public void TheFixedTwinIsKept(int kept, int gone)
        {
            DMesh3 m = Fold(Similarity.Identity);
            MeshRoundingRepair r = Repair(m, true, v => v != gone);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.True(m.IsVertex(kept));
            Assert.False(m.IsVertex(gone));
        }

        // third corners one unit in the last place apart are two points: not the merge's case
        [Fact]
        public void TwinsThatDifferInTheLastPlace_AreNotMerged()
        {
            DMesh3 m = Fold(Similarity.Identity, new Vector3d(0.125, 0.25, System.BitConverter.Int64BitsToDouble(System.BitConverter.DoubleToInt64Bits(1.5) + 1)));
            Assert.NotEqual(m.GetVertex(V1), m.GetVertex(V2));
            Assert.Equal(0, Repair(m).ZeroLengthEdgesMerged);
            Assert.Equal(10, m.TriangleCount);
        }

        // third corners apart in the plane of the pair: the two triangles overlap (a crossing), but a merge would move a fixed vertex
        [Fact]
        public void OverlappingPairWithCornersApart_IsNotMerged()
        {
            // the top plus (X - Y) / 32, exact: in the plane of 1, 3 and the top
            DMesh3 m = Fold(Similarity.Identity, new Vector3d(0.125 + 3.5 / 32, 0.25 - 0.125 / 32, 1.5 + 0.125 / 32));
            string before = Key(m);
            MeshRoundingRepair r = Repair(m);
            Assert.True(r.InitialIntersections > 0);
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.Equal(before, Key(m));
        }

        // the edge of the pair is held in LockedEdges: it stays, and so does the fold
        [Fact]
        public void ALockedEdgeOfThePair_RefusesTheMerge()
        {
            DMesh3 m = Fold(Similarity.Identity);
            string before = Key(m);
            MeshRoundingRepair r = Repair(m, true, null, new HashSet<long> { MeshRoundingRepair.LockedKey(X, Y) });
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.Equal(before, Key(m));
        }

        // a lock at one twin refuses to drop that twin; the other one is merged into it
        [Theory]
        [InlineData(V1, 2)]
        [InlineData(V2, 4)]
        public void ALockAtOneTwin_KeepsThatTwin(int twin, int neighbour)
        {
            DMesh3 m = Fold(Similarity.Identity);
            long key = MeshRoundingRepair.LockedKey(twin, neighbour);
            MeshRoundingRepair r = Repair(m, true, null, new HashSet<long> { key });
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.True(m.IsVertex(twin));
            Assert.True(m.FindEdge(twin, neighbour) >= 0);
            Assert.True(m.IsClosed());
        }

        // the free twin cannot go (the lock), and the fixed one is not given up for it: a free vertex in its place could be moved later
        [Theory]
        [InlineData(V1, 2, V2)]
        [InlineData(V2, 4, V1)]
        public void ALockAtTheFreeTwin_KeepsTheFixedOneToo(int free, int neighbour, int isFixed)
        {
            DMesh3 m = Fold(Similarity.Identity);
            string before = Key(m);
            Vector3d at = m.GetVertex(isFixed);
            MeshRoundingRepair r = Repair(m, true, v => v != free, new HashSet<long> { MeshRoundingRepair.LockedKey(free, neighbour) });
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.True(m.IsVertex(isFixed));
            Assert.True(m.FindEdge(free, neighbour) >= 0);
            Assert.Equal(before, Key(m));
            Assert.Equal(at, m.GetVertex(isFixed));
            // (a move of the free one opens the fold instead)
            Assert.Equal(0, r.RemainingIntersections);
        }
    }
}
