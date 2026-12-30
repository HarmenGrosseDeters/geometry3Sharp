using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using H = geometry3Sharp.Tests.MetamorphicGapHelpers;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The conflict stage of MeshRoundingRepair (#2978, docs/internal/design/SAFE_ROUNDING.md section 9.2): the last resort for a crossing, or a contact the
    /// rounding made, on a thin sheet. A move of one corner removes the defect but makes a crossing with the next triangle of the sheet, so no
    /// single move is accepted; that corner moved together with a corner of the crossing it would make is.
    /// Two procedural states: a crossing (the one of the 114 UTM cases of SafeRoundingBoundTests that the strict bound left) and a contact
    /// (#3194: the mitered offset of a seeded solid)
    /// </summary>
    public class MeshRoundingRepairTestsConflict
    {
        static T With<T>(bool conflict, Func<T> f, bool serial = false, bool check = false)
        {
            MeshRoundingRepair.NoConflictSearchOnThisThread = conflict == false;
            MeshRoundingRepair.CheckOnThisThread = check;
            gParallel.SerialOnThisThread = serial;
            try {
                return f();
            } finally {
                MeshRoundingRepair.NoConflictSearchOnThisThread = MeshRoundingRepair.CheckOnThisThread = gParallel.SerialOnThisThread = false;
            }
        }

        static DMesh3 CrossingInput() { return SafeRoundingBoundTests.UtmCases().First(c => c.name == "Cluster k30 count 4 seed 0").mesh; }

        static ExactMeshBoolean Crossing(bool conflict = true, Similarity s = null, bool serial = false, bool check = false)
        {
            DMesh3 m = CrossingInput();
            if (s != null)
                m = Invariance.Transformed(m, s);
            return With(conflict, () => {
                var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { StrictRounding = true, RoundingLeftoverCure = false };
                op.Compute();
                return op;
            }, serial, check);
        }

        static void AssertClean(ExactMeshBoolean op, string what = "")
        {
            Assert.True(op.Status == ExactMeshBoolean.BooleanStatus.Success, what + " " + op.Error);
            // (the exact result touches itself at two points, vertices of one exact point: NotCleanReason reports such a contact as "self-intersections")
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, false));
            Assert.Equal(0, op.Rounding.RemainingFalseContacts);
            Assert.True(op.Result.IsClosed() && Invariance.AllFinite(op.Result), what);
            Assert.True(op.Result.CheckValidity(eFailMode: FailMode.ReturnOnly), what);
            Assert.True(op.Rounding.IsClean && op.Rounding.MaxDrift <= op.Rounding.MaxLength, what);
        }

        [Fact]
        public void Crossing_WithoutTheStage_Left()
        {
            ExactMeshBoolean op = Crossing(conflict: false);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            Assert.Equal(2, op.Rounding.RemainingIntersections);
            Assert.Equal(0, op.Rounding.RemainingDegenerate);
            Assert.Equal(0, op.Rounding.ConflictMoves);
            Assert.Equal(0, op.Rounding.ConflictSearchProposals);
        }

        [Fact]
        public void Crossing_CleanWithinTheBound_OneJointMove()
        {
            ExactMeshBoolean off = Crossing(conflict: false), op = Crossing();
            AssertClean(op);
            MeshRoundingRepair r = op.Rounding;
            Assert.Equal(1, r.ConflictMoves);
            // the contacts are those of the exact result, none is made by the move
            var exact = new ExactMeshBoolean(CrossingInput(), new DMesh3(), ExactMeshBoolean.Operations.Union) { SafeRounding = false };
            Assert.True(exact.Compute());
            Assert.Equal(exact.Contacts, op.Contacts);
            Assert.Equal(off.Rounding.JointMoves + 1, r.JointMoves);
            Assert.Equal(off.Rounding.Moves + 1, r.Moves);
            Assert.InRange(r.ConflictSearchProposals, 2, r.ConflictEvaluationsPerDefect);
            // two vertices moved, no triangle changed; both by their room (as the repair without the stage left it) over the same power of two
            DMesh3 x = off.Rounding.Mesh, y = r.Mesh;
            Assert.Equal(x.TriangleCount, y.TriangleCount);
            foreach (int t in x.TriangleIndices())
                Assert.Equal(x.GetTriangle(t), y.GetTriangle(t));
            List<int> moved = x.VertexIndices().Where(v => x.GetVertex(v) != y.GetVertex(v)).ToList();
            Assert.Equal(2, moved.Count);
            double[] level = moved.Select(v => Math.Log(x.GetVertex(v).Distance(y.GetVertex(v)) / off.Rounding.room_at(v), 2)).ToArray();
            // (the steps are a few units in the last place of these UTM coordinates, so the lengths are the sizes only roughly)
            Assert.InRange(Math.Abs(level[0] - Math.Round(level[0])), 0, 0.4);
            Assert.InRange(Math.Abs(level[1] - Math.Round(level[1])), 0, 0.4);
            Assert.Equal(Math.Round(level[0]), Math.Round(level[1]));
            Assert.InRange(level[0], -7.5, 0.1);
        }

        [Fact]
        public void Crossing_CheckMode_SameResult()
        {
            // every near query, bound, canonical id and pair count against its slow reference (each throws)
            ExactMeshBoolean op = Crossing(check: true);
            AssertClean(op);
            Assert.Equal("", Invariance.Difference(Crossing().Result, op.Result));
        }

        public static IEnumerable<object[]> FrameNames() { return Similarity.Names(); }

        [Theory]
        [MemberData(nameof(FrameNames))]
        public void Crossing_IsInvariantUnderSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            ExactMeshBoolean op = Crossing(s: s);
            if (s.IsExact) {
                ExactMeshBoolean reference = Crossing();
                AssertClean(op, s.Name);
                Assert.Equal(1, op.Rounding.ConflictMoves);
                Assert.Equal(reference.Rounding.ConflictSearchProposals, op.Rounding.ConflictSearchProposals);
                Assert.Equal(reference.Rounding.MaxDrift * s.Scale, op.Rounding.MaxDrift);
                Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
                return;
            }
            // (another frame rounds the input differently: not this state. A result that is claimed clean is clean)
            if (op.Status == ExactMeshBoolean.BooleanStatus.Success)
                AssertClean(op, s.Name);
            else
                Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
        }

        [Fact]
        public void Crossing_Reused_Serial_AndRepeated_Same()
        {
            var op = new ExactMeshBoolean(CrossingInput(), new DMesh3(), ExactMeshBoolean.Operations.Union) { StrictRounding = true };
            Assert.True(op.Compute(), op.Error);
            var first = new DMesh3(op.Result);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.Rounding.ConflictMoves);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            ExactMeshBoolean serial = Crossing(serial: true);
            Assert.Equal("", Invariance.Difference(first, serial.Result));
            Assert.Equal(op.Rounding.ConflictSearchProposals, serial.Rounding.ConflictSearchProposals);
        }

        [Fact]
        public void StarCrossings_LeavesNoProposedPosition()
        {
            // a position that makes a triangle degenerate is refused, and again when asked twice: the first question leaves nothing behind
            // (else the triangle would count as degenerate before)
            DMesh3 m = DegenerateFamilies.Sphere(4);
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true };
            Assert.True(r.Apply());
            int u = m.VertexIndices().First(), w = m.VtxVerticesItr(u).First();
            var found = new HashSet<long>(EdgeKeyComparer.Instance);
            Assert.True(r.star_crossings(u, m.GetVertex(u), 0, found));
            Assert.Empty(found);
            Assert.False(r.star_crossings(u, m.GetVertex(w), int.MaxValue, found));
            Assert.False(r.star_crossings(u, m.GetVertex(w), int.MaxValue, found));
            Assert.True(r.star_crossings(u, m.GetVertex(u), 0, found));
        }

        // #3194: seed 1040110 of MetamorphicGapOffsetRepairTests.Nightly_R3R5R6_OffsetRepairWrapRemesh_SeedsOfTheDay
        static MeshMiteredOffset Contact(bool conflict, bool serial = false, Similarity s = null)
        {
            const int seed = 1040110;
            DMesh3 mesh = H.SeededSolid(seed, allowSlivers: false);
            double d = (0.03 + 0.03 * new Random(unchecked(seed * 3571 + 19)).NextDouble()) * H.TriBounds(mesh).DiagonalLength;
            if (s != null) {
                mesh = Invariance.Transformed(mesh, s);
                d *= s.Scale;
            }
            return With(conflict, () => {
                var op = new MeshMiteredOffset {
                    Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = 4.0, MaxPieces = 1500000,
                    BooleanCreatedHook = b => b.RoundingLeftoverCure = false
                };
                op.Compute();
                return op;
            }, serial);
        }

        [Fact]
        public void Contact_OfAMiteredOffset_Separated()
        {
            MeshMiteredOffset off = Contact(false);
            Assert.NotEqual(MeshMiteredOffset.OffsetStatus.Success, off.Status);
            Assert.Contains("0 intersecting pairs, 0 degenerate triangles, 1 contacts made by the rounding left", off.Error);
            MeshMiteredOffset op = Contact(true);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal("", H.CheckSolidMesh(op.Result, allowEmpty: false));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.Equal("", Invariance.Difference(op.Result, Contact(true, serial: true).Result));
        }

        [Fact]
        public void Contact_PowerOfTwoScale_SameResult()
        {
            Similarity s = Similarity.All().First(x => x.IsExact && x.Scale != 1);
            MeshMiteredOffset a = Contact(true), b = Contact(true, s: s);
            Assert.True(b.Status == MeshMiteredOffset.OffsetStatus.Success, b.Error);
            Assert.Equal("", Invariance.Difference(a.Result, Invariance.MappedBack(b.Result, s)));
        }

        [Fact]
        public void CleanResults_AreNotChanged()
        {
            // the stage runs only where a crossing or a contact is left: the UTM cases that are clean without it are the same with it
            int same = 0;
            foreach (var (name, mesh) in SafeRoundingBoundTests.UtmCases().Where((c, i) => i % 6 == 0)) {
                Func<ExactMeshBoolean> run = () => {
                    var op = new ExactMeshBoolean(new DMesh3(mesh), new DMesh3(), ExactMeshBoolean.Operations.Union);
                    op.Compute();
                    return op;
                };
                ExactMeshBoolean off = With(false, run), on = With(true, run);
                if (off.Rounding.IsClean == false)
                    continue;
                Assert.Equal(0, on.Rounding.ConflictSearchProposals);
                Assert.Equal("", Invariance.Difference(off.Result, on.Result));
                same++;
            }
            Assert.True(same >= 10, same.ToString());
        }
    }
}
