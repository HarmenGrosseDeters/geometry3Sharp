using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Family = geometry3Sharp.Tests.SafeRoundingDegenerateInputTests.Family;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The audit of the cluster stage's pair counting (#1047: RepairDiagnostics.AuditLines; are the pairs a translation adds an artefact of
    /// the count?). A fixture with known answers: a sheet of two cluster triangles and a non-cluster neighbour moved up by 0.01, with blades
    /// above it that the move reaches, blades that pierce it before and after, a triangle that touches a cluster corner at its position
    /// (SharedPositionsTouch) and one that shares a vertex id with the neighbour. Every vertex is hard-fixed, so the repair reaches the
    /// cluster stage with the mesh as built; the test hook replaces the stage and audits one move
    /// </summary>
    public class MeshRoundingRepairClusterAuditTests
    {
        const double Lift = 0.01;

        // ids of the triangles of the fixture
        internal sealed class Ids
        {
            public int T0, T1, T2, B1, B2, B3, B4, P1, P2, Touch, X;
            public int A, B, C, D;
        }

        // a vertical blade in the plane x = x0: its bottom at (x0, y0, zb), its top edge at z = 0.5, 0.2 wide
        static int Blade(DMesh3 m, double x0, double y0, double zb)
        {
            int a = m.AppendVertex(new Vector3d(x0, y0, zb)), b = m.AppendVertex(new Vector3d(x0, y0 - 0.1, 0.5)), c = m.AppendVertex(new Vector3d(x0, y0 + 0.1, 0.5));
            return m.AppendTriangle(a, b, c);
        }

        internal static DMesh3 Sheet(out Ids ids)
        {
            var m = new DMesh3();
            ids = new Ids();
            int a = m.AppendVertex(new Vector3d(-1, -1, 0)), b = m.AppendVertex(new Vector3d(1, -1, 0)), c = m.AppendVertex(new Vector3d(1, 1, 0)),
                d = m.AppendVertex(new Vector3d(-1, 1, 0)), e = m.AppendVertex(new Vector3d(2, 0, 0));
            ids.A = a; ids.B = b; ids.C = c; ids.D = d;
            // the cluster: T0 (y < x) and T1 (y > x); T2, the neighbour over [1, 2], at the moved b, c and the unmoved e
            ids.T0 = m.AppendTriangle(a, b, c);
            ids.T1 = m.AppendTriangle(a, c, d);
            ids.T2 = m.AppendTriangle(b, e, c);
            // blades 0.005 above the sheet: the lift reaches them (T0; T1 twice; T2, which is at 0.01 (2 - x) after the move: 0.008 at 1.2)
            ids.B1 = Blade(m, 0.6, -0.2, 0.005);
            ids.B2 = Blade(m, -0.5, 0.5, 0.005);
            ids.B3 = Blade(m, -0.2, 0.6, 0.005);
            ids.B4 = Blade(m, 1.2, 0.0, 0.005);
            // blades through the sheet, before and after: T0, and the neighbour T2
            ids.P1 = Blade(m, 0.5, -0.6, -0.1);
            ids.P2 = Blade(m, 1.2, -0.5, -0.1);
            // a triangle at d's position (its own vertex there; d is a corner of T1 only), rising over T1: it touches the cluster only there
            // before; after the move it crosses T1 (at height 0.01 its points have y > x)
            int d2 = m.AppendVertex(new Vector3d(-1, 1, 0));
            ids.Touch = m.AppendTriangle(d2, m.AppendVertex(new Vector3d(-0.8, 0, 0.2)), m.AppendVertex(new Vector3d(-0.7, 0.2, 0.2)));
            // a triangle at the neighbour's corner e (the same vertex id), over T2: above it before, across it after (above T2 at x = 1.1,
            // below it at x = 1.5)
            ids.X = m.AppendTriangle(e, m.AppendVertex(new Vector3d(1.1, -0.3, 0.012)), m.AppendVertex(new Vector3d(1.5, 0.3, 0.001)));
            return m;
        }

        // the repair of the sheet up to its cluster stage, where audit runs in place of the stage
        static MeshRoundingRepair Run(bool sharedPositions, Action<MeshRoundingRepair, Ids> audit, bool oldScopeClusterOnly = false)
        {
            DMesh3 m = Sheet(out Ids ids);
            var r = new MeshRoundingRepair(m) {
                FixedHard = true, FixedVertexF = v => true, SharedPositionsTouch = sharedPositions, ClusterMove = true,
                CollectDiagnostics = true, CollectClusterCandidates = true, AuditOldScopeClusterOnlyForTests = oldScopeClusterOnly
            };
            bool ran = false;
            DMesh3 built = Sheet(out _);
            r.AtClusterStageForTests = rr => {
                ran = true;
                // (the hard-fixed mesh reaches the stage as built: no flip or other edit before it)
                Assert.Equal(ClusterMoveFixtures.Print(built), ClusterMoveFixtures.Print(rr.Mesh));
                audit(rr, ids);
            };
            r.Apply();
            Assert.True(ran, "the repair reached the cluster stage");
            return r;
        }

        static Dictionary<int, Vector3d> Lifted(DMesh3 m, Ids ids)
        {
            var many = new Dictionary<int, Vector3d>();
            foreach (int v in new[] { ids.A, ids.B, ids.C, ids.D })
                many[v] = m.GetVertex(v) + new Vector3d(0, 0, Lift);
            return many;
        }

        static (RepairDiagnostics.AuditCandidate a, RepairDiagnostics.ClusterCount c, Ids ids, RepairDiagnostics d) AuditOnce(bool sharedPositions, bool oldScopeClusterOnly = false)
        {
            RepairDiagnostics.AuditCandidate a = null;
            RepairDiagnostics.ClusterCount c = null;
            Ids ids = null;
            MeshRoundingRepair r = Run(sharedPositions, (rr, i) => {
                ids = i;
                a = rr.AuditMoveForTests(new List<int> { i.T0, i.T1 }, Lifted(rr.Mesh, i), 0, out c);
            }, oldScopeClusterOnly);
            return (a, c, ids, r.Diagnostics);
        }

        static string Pairs(RepairDiagnostics.AuditCandidate a) { return string.Join(" ", a.Pairs.Select(p => p.A + "," + p.B)); }

        [Fact]
        public void KnownMove_AddsExactlyTheKnownPairs_Classified()
        {
            var (a, c, ids, d) = AuditOnce(sharedPositions: true);
            // the 6 pairs the lift adds: 4 of a cluster triangle with an unmoved blade or the touching triangle (T1), 2 of the moved neighbour T2
            var want = new[] { (ids.T0, ids.B1), (ids.T1, ids.B2), (ids.T1, ids.B3), (ids.T1, ids.Touch), (ids.T2, ids.B4), (ids.T2, ids.X) }
                .Select(q => q.Item1 < q.Item2 ? q : (q.Item2, q.Item1)).OrderBy(q => q).ToList();
            Assert.Equal(want, a.Pairs.Select(p => (p.A, p.B)).ToList());
            Assert.Equal(6, c.Added);
            Assert.Equal(6, c.AddedAdjacent);
            Assert.Equal(0, c.AddedInside);
            // the piercing blades intersect before and after: neither removed nor added
            Assert.Equal(2, c.IntBefore);
            Assert.Equal(8, c.IntAfter);
            Assert.Equal(0, c.Removed);
            foreach (RepairDiagnostics.AuditPair p in a.Pairs) {
                bool neighbour = p.A == ids.T2;
                Assert.Equal(neighbour ? RepairDiagnostics.AuditMovedNon : RepairDiagnostics.AuditCluster, p.ClassA);
                Assert.Equal(RepairDiagnostics.AuditUnmoved, p.ClassB);
                Assert.False(p.IntersectingBefore, p.A + "," + p.B);
                Assert.False(p.DegenerateBefore);
                // (the touching triangle shares a position, not an id; X shares the vertex e with T2)
                Assert.Equal(p.B == ids.Touch, p.TouchBefore);
                Assert.Equal(p.B == ids.X ? 1 : 0, p.Shares);
            }
            Assert.False(a.OldMismatch, a.OldMissing + " " + a.OldExtra);
            Assert.False(a.NewMismatch, a.NewMissing + " " + a.NewExtra);
            Assert.Equal(0, a.KeyBad);
            Assert.False(a.MovedSetDiffers);
            // the line of its rung (slot 0: e=0)
            string line = d.AuditLines().First();
            Assert.Equal("e=0 candidates=1 added_pairs=6 unique=6 dup=0 already_intersecting_before=0 deg_before=0 first_cluster/first_movednon/first_unmoved=4/2/0"
                + " second_cluster/second_movednon/second_unmoved=0/0/6 combo_cc/cm/cu/mm/mu/uu=0/0/4/0/2/0 shares0/1/2/3=5/1/0/0 touch_before=1"
                + " key_bad=0 moved_set_differs=0 old_mismatch=0 new_mismatch=0", line);
            Assert.True(line.Length < 600);
        }

        [Fact]
        public void KnownMove_WithoutSharedPositions_TheTouchIsAnOldPair()
        {
            // without SharedPositionsTouch the touching triangle meets T1 at a point that no id shares: an intersection before and after,
            // so not added (the 1-ulp coupling of exact-touch neighbours exists only where the touch was taken as shared)
            var (a, c, ids, _) = AuditOnce(sharedPositions: false);
            Assert.True(5 == a.Pairs.Count, Pairs(a));
            Assert.DoesNotContain(a.Pairs, p => p.B == ids.Touch);
            Assert.Equal(3, c.IntBefore);
            Assert.All(a.Pairs, p => Assert.False(p.TouchBefore));
            Assert.False(a.OldMismatch);
            Assert.False(a.NewMismatch);
        }

        [Fact]
        public void ScopeMismatch_PreExistingNeighbourPair_IsCaught()
        {
            // the artefact (a) of the review: old pairs counted only at the cluster's triangles. The neighbour's pre-existing pair with the
            // blade P2 is then counted as added; the audit flags it as intersecting before and the old set as incomplete
            var (a, c, ids, d) = AuditOnce(sharedPositions: true, oldScopeClusterOnly: true);
            Assert.Equal(7, a.Pairs.Count);
            RepairDiagnostics.AuditPair p2 = a.Pairs.Single(p => p.IntersectingBefore);
            Assert.Equal((ids.T2, ids.P2), (p2.A, p2.B));
            Assert.Equal(RepairDiagnostics.AuditMovedNon, p2.ClassA);
            Assert.True(a.OldMismatch);
            Assert.Equal(1, a.OldMissing);
            Assert.Equal(0, a.OldExtra);
            Assert.False(a.NewMismatch);
            Assert.Contains(" already_intersecting_before=1 ", d.AuditLines().First());
            Assert.Contains(" old_mismatch=1 ", d.AuditLines().First());
        }

        [Fact]
        public void SameMoveTwice_CountsDuplicates()
        {
            // two candidates at one rung that add the same pairs (as an unchanged cluster tried again in a later round): unique counts each once
            RepairDiagnostics d = null;
            Run(true, (rr, i) => {
                for (int k = 0; k < 2; ++k)
                    rr.AuditMoveForTests(new List<int> { i.T0, i.T1 }, Lifted(rr.Mesh, i), 2, out _);
                // (slot -1: audited, not tallied)
                rr.AuditMoveForTests(new List<int> { i.T0, i.T1 }, Lifted(rr.Mesh, i), -1, out _);
                d = rr.Diagnostics;
            });
            string[] lines = d.AuditLines().ToArray();
            Assert.Equal(RepairDiagnostics.AuditRungs.Length, lines.Length);
            Assert.StartsWith("e=4 candidates=2 added_pairs=12 unique=6 dup=6 ", lines[2]);
            Assert.StartsWith("e=0 candidates=0 added_pairs=0 unique=0 dup=0 ", lines[0]);
            Assert.Equal(2, d.AuditCandidates.Count);
        }

        [Fact]
        public void PatchMove_OnlyTheClusterVertices_ClassifiesTheNeighbourAsMoved()
        {
            // the cluster T0 alone, its corners a, b, c lifted: T1 (at a and c) and T2 (at b and c) move too, as non-cluster triangles
            RepairDiagnostics.AuditCandidate a = null;
            Ids ids = null;
            Run(true, (rr, i) => {
                ids = i;
                var many = Lifted(rr.Mesh, i);
                many.Remove(i.D);
                a = rr.AuditMoveForTests(new List<int> { i.T0 }, many, 0, out _);
            });
            Assert.Contains(a.Pairs, p => p.A == ids.T0 && p.ClassA == RepairDiagnostics.AuditCluster);
            Assert.Contains(a.Pairs, p => p.A == ids.T2 && p.ClassA == RepairDiagnostics.AuditMovedNon);
            Assert.All(a.Pairs.Where(p => p.A == ids.T1), p => Assert.Equal(RepairDiagnostics.AuditMovedNon, p.ClassA));
            Assert.False(a.OldMismatch);
            Assert.False(a.NewMismatch);
            Assert.False(a.MovedSetDiffers);
        }

        [Fact]
        public void Combo_IsUnordered()
        {
            var seen = new HashSet<int>();
            for (int x = 0; x < 3; ++x)
                for (int y = 0; y < 3; ++y) {
                    Assert.Equal(RepairDiagnostics.AuditCombo(x, y), RepairDiagnostics.AuditCombo(y, x));
                    seen.Add(RepairDiagnostics.AuditCombo(x, y));
                }
            Assert.Equal(new[] { 0, 1, 2, 3, 4, 5 }, seen.OrderBy(k => k).ToArray());
            Assert.Equal(2, RepairDiagnostics.AuditCombo(RepairDiagnostics.AuditCluster, RepairDiagnostics.AuditUnmoved));
            Assert.Equal(4, RepairDiagnostics.AuditCombo(RepairDiagnostics.AuditUnmoved, RepairDiagnostics.AuditMovedNon));
            Assert.Equal(2, MeshRoundingRepair.SharedVertexIds(new Index3i(1, 2, 3), new Index3i(3, 9, 1)));
            Assert.Equal(0, MeshRoundingRepair.SharedVertexIds(new Index3i(1, 2, 3), new Index3i(4, 5, 6)));
            Assert.Equal(3, MeshRoundingRepair.SharedVertexIds(new Index3i(1, 2, 3), new Index3i(3, 1, 2)));
        }

        // the audit over the stage as it runs on every fixture of the cluster tests: the recount's pair sets agree with brute force, no
        // added pair intersected before, the keys are ordered, the classes and shares add up to the pairs
        [Theory]
        [MemberData(nameof(MeshRoundingRepairClusterDiagnosticsTests.InputNames), MemberType = typeof(MeshRoundingRepairClusterDiagnosticsTests))]
        public void Fixtures_RecountMatchesBruteForce(string name)
        {
            MeshRoundingRepair r = ClusterMoveFixtures.Repair(name, out _, rr => { rr.ClusterMove = true; rr.CollectDiagnostics = true; rr.CollectClusterCandidates = true; });
            RepairDiagnostics d = r.Diagnostics;
            long audited = 0;
            for (int s = 0; s < RepairDiagnostics.AuditRungs.Length; ++s) {
                RepairDiagnostics.AuditTally t = d.Audit[s];
                int e = RepairDiagnostics.AuditRungs[s];
                // the audited candidates are those of the tallies' kind patch, sign +, at the rung, and their pairs those tallied there
                Assert.Equal(d.ClusterRung[0, 0, e, RepairDiagnostics.RungN], t.Candidates);
                Assert.Equal(d.ClusterRung[0, 0, e, RepairDiagnostics.RungAddedAdjacent] + d.ClusterRung[0, 0, e, RepairDiagnostics.RungAddedInside], t.Added);
                Assert.Equal(0, t.OldMismatch);
                Assert.Equal(0, t.NewMismatch);
                Assert.Equal(0, t.Before);
                Assert.Equal(0, t.KeyBad);
                Assert.Equal(0, t.MovedSetDiffers);
                Assert.Equal(t.Added, t.First.Sum());
                Assert.Equal(t.Added, t.Second.Sum());
                Assert.Equal(t.Added, t.Combo.Sum());
                Assert.Equal(t.Added, t.Shares.Sum());
                // (a pair of two unmoved triangles is never added: the recount only tests pairs at a moved triangle)
                Assert.Equal(0, t.Combo[5]);
                Assert.True(t.Unique.Count <= t.Added);
                audited += t.Candidates;
            }
            foreach (string line in d.AuditLines()) {
                Assert.True(line.Length < 600, line);
                Assert.Matches(@"^e=\d+ candidates=\d+ added_pairs=\d+ unique=\d+ dup=\d+ already_intersecting_before=\d+ deg_before=\d+ first_cluster/first_movednon/first_unmoved=\d+/\d+/\d+ second_cluster/second_movednon/second_unmoved=\d+/\d+/\d+ combo_cc/cm/cu/mm/mu/uu=\d+(/\d+){5} shares0/1/2/3=\d+(/\d+){3} touch_before=\d+ key_bad=\d+ moved_set_differs=\d+ old_mismatch=\d+ new_mismatch=\d+$", line);
            }
            // the audit's candidates per record match the candidate log: the same pairs, in the same order
            var logged = d.Candidates.Where(c => c.Kind == 0 && c.Sign == 0 && Array.IndexOf(RepairDiagnostics.AuditRungs, c.Exp) >= 0).ToList();
            Assert.Equal(logged.Count, d.AuditCandidates.Count);
            for (int i = 0; i < logged.Count; ++i)
                Assert.Equal(logged[i].AddedPairs, d.AuditCandidates[i].audit.Pairs.Select(p => (p.A, p.B)).ToList());
            Assert.Equal(audited, logged.Count);
        }

        [Fact]
        public void LaterRound_TriesAnUnchangedClusterAgain_TalliesCountItAgain()
        {
            // the parity of the rung tallies: a round in which a cluster moves starts another round, which tries every cluster again; a
            // cluster that did not change adds the same candidates and the same pairs (by id) once more. Here the pyramid on the slab moves in
            // rounds 0 and 1, and a stuck cluster of the raw sphere (no move of it accepted) is tried in rounds 0, 1 and 2
            DMesh3 m = ClusterMoveFixtures.PyramidOnSlab(out int n, out _);
            var raw = new ExactMeshBoolean(SafeRoundingDegenerateInputTests.Make(Family.Cluster, 20, 3, 8), new DMesh3(), ExactMeshBoolean.Operations.Union) { SafeRounding = false };
            Assert.True(raw.Compute(), raw.Error);
            DMesh3 c = raw.Result;
            MeshTransforms.Translate(c, new Vector3d(4, 0, 0) - c.CachedBounds.Center);
            MeshEditor.Append(m, c);
            var r = new MeshRoundingRepair(m) {
                FixedHard = true, FixedVertexF = v => v < n, ClusterMove = true, CollectDiagnostics = true, CollectClusterCandidates = true,
                SharedPositionsTouch = true, MaxSearchRounds = 1
            };
            r.Apply();
            RepairDiagnostics d = r.Diagnostics;
            Assert.True(r.ClusterMoves >= 2);
            // the clusters tried more than once, unchanged (the same triangles in a later round)
            var repeated = d.Clusters.Select((q, i) => (q, i)).GroupBy(x => string.Join(",", x.q.TriangleIds)).Where(g => g.Count() > 1).ToList();
            Assert.NotEmpty(repeated);
            long dupWant = 0;
            foreach (var g in repeated) {
                var tries = g.Select(x => d.Candidates.Where(cd => cd.Cluster == x.i).ToList()).ToList();
                for (int k = 1; k < tries.Count; ++k) {
                    // (the same candidates, the same pairs)
                    Assert.Equal(tries[0].Count, tries[k].Count);
                    for (int j = 0; j < tries[0].Count; ++j)
                        Assert.Equal(tries[0][j].AddedPairs, tries[k][j].AddedPairs);
                    dupWant += tries[k].Where(cd => cd.Kind == 0 && cd.Sign == 0 && cd.Exp == 0).Sum(cd => cd.AddedPairs.Count);
                }
            }
            // the audit at e = 0 sees them as duplicates: every pair of a later try is one the first try added
            RepairDiagnostics.AuditTally t = d.Audit[0];
            Assert.True(dupWant > 0);
            Assert.Equal(dupWant, t.Added - t.Unique.Count);
            Assert.Equal(0, t.OldMismatch + t.NewMismatch + t.Before);
        }
    }
}
