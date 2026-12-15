using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The diagnostics of the cluster stage (spike, #1047 H3: RepairDiagnostics.ClusterRejects, Clusters): read only. With the diagnostics on,
    /// the repair makes the same decisions (the mesh bit for bit and every counter, the effort included), with the stage off and on, in check
    /// mode and not; and what they record adds up to the stage's own counters
    /// </summary>
    public class MeshRoundingRepairClusterDiagnosticsTests
    {
        public static IEnumerable<object[]> InputNames() { return ClusterMoveFixtures.InputNames(); }
        public static IEnumerable<object[]> BooleanCases() { return ClusterMoveFixtures.BooleanCases(); }

        static MeshRoundingRepair Repair(string name, out DMesh3 mesh, bool cluster, bool diag, bool check = false, bool keep = false, bool contact = true)
        {
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                return ClusterMoveFixtures.Repair(name, out mesh, r => { r.ClusterMove = cluster; r.CollectDiagnostics = diag; r.CollectClusterCandidates = keep; r.CollectContact = contact; });
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
        }

        // the stage's counters, and the structures of the near queries (their rebuilds decide the order of later queries)
        static string Stage(MeshRoundingRepair r) { return r.ClusterMoves + " " + r.ClusterProposals + " " + r.ClusterStageRuns + " " + r.DirtyTreeBuilds; }

        // every input with the stage off and on, in check mode and not (one case each: the hub pyramid in check mode takes a second)
        public static IEnumerable<object[]> InputsStageCheck()
        {
            foreach (object[] o in ClusterMoveFixtures.InputNames())
                foreach (bool cluster in new[] { false, true })
                    foreach (bool check in new[] { false, true })
                        yield return new object[] { o[0], cluster, check };
        }

        [Theory]
        [MemberData(nameof(InputsStageCheck))]
        public void DiagnosticsOn_SameMeshAndCounters_StageOnAndOff(string name, bool cluster, bool check)
        {
            MeshRoundingRepair off = Repair(name, out DMesh3 mOff, cluster, diag: false, check: check);
            MeshRoundingRepair on = Repair(name, out DMesh3 mOn, cluster, diag: true, check: check);
            Assert.Equal(ClusterMoveFixtures.Fingerprint(off, mOff), ClusterMoveFixtures.Fingerprint(on, mOn));
            Assert.Equal(Stage(off), Stage(on));
            // (and with the candidate log, which the tests below read)
            MeshRoundingRepair keep = Repair(name, out DMesh3 mKeep, cluster, diag: true, check: check, keep: true);
            Assert.Equal(ClusterMoveFixtures.Fingerprint(off, mOff), ClusterMoveFixtures.Fingerprint(keep, mKeep));
            Assert.Equal(Stage(off), Stage(keep));
            Assert.Equal(Lines(on.Diagnostics), Lines(keep.Diagnostics));
            // (and without the near-contact measurement, MeshRoundingRepairClusterContactTests; not in check mode, where a fourth run of the
            // hub pyramid would pass the 5 s of a test)
            if (check == false) {
                MeshRoundingRepair noContact = Repair(name, out DMesh3 mNoContact, cluster, diag: true, contact: false);
                Assert.Equal(ClusterMoveFixtures.Fingerprint(off, mOff), ClusterMoveFixtures.Fingerprint(noContact, mNoContact));
                Assert.Equal(Stage(off), Stage(noContact));
            }
            Assert.NotNull(on.Diagnostics);
            // (no proposal of the stage left in place: every later position read is the mesh's)
            Assert.False(on.ClusterProposalLeftOpen);
        }

        [Theory]
        [MemberData(nameof(BooleanCases))]
        public void DiagnosticsOn_Boolean_SameResultAndCounters(string name)
        {
            foreach (bool cluster in new[] { false, true }) {
                ExactMeshBoolean off = Boolean(name, cluster, diag: false), on = Boolean(name, cluster, diag: true);
                Assert.Equal(ClusterMoveFixtures.Fingerprint(off.Rounding, off.Result), ClusterMoveFixtures.Fingerprint(on.Rounding, on.Result));
                Assert.Equal(Stage(off.Rounding), Stage(on.Rounding));
            }
        }

        static ExactMeshBoolean Boolean(string name, bool cluster, bool diag)
        {
            MeshRoundingRepair.ClusterMoveOnThisThread = cluster;
            MeshRoundingRepair.DiagnosticsOnThisThread = diag;
            try {
                return ClusterMoveFixtures.Boolean(name);
            } finally {
                MeshRoundingRepair.ClusterMoveOnThisThread = false;
                MeshRoundingRepair.DiagnosticsOnThisThread = false;
            }
        }

        [Theory]
        [MemberData(nameof(InputNames))]
        public void Table_AddsUpToTheStageCounters(string name)
        {
            MeshRoundingRepair r = Repair(name, out _, cluster: true, diag: true);
            RepairDiagnostics d = r.Diagnostics;
            long evaluated = 0, accepted = 0;
            for (int k = 0; k < 3; ++k) {
                for (int q = 0; q <= 5; ++q)
                    evaluated += d.ClusterRejects[k, q];
                accepted += d.ClusterRejects[k, 0];
                // (the split of the new_defect rejections covers each of them)
                Assert.Equal(d.ClusterRejects[k, 1], d.ClusterNewDefect[k, 0] + d.ClusterNewDefect[k, 1] + d.ClusterNewDefect[k, 2]);
            }
            Assert.Equal(r.ClusterProposals, evaluated);
            Assert.Equal(r.ClusterMoves, accepted);
            // the recount agrees with improves on every accepted move
            Assert.Equal(0, d.ClusterAcceptedRecountNotBetter);
            // per cluster: the proposals of the records add up too
            Assert.Equal(r.ClusterProposals, d.Clusters.Sum(c => c.Proposals.Sum()));
            if (r.ClusterStageRuns == 0)
                Assert.Empty(d.Clusters);
            foreach (string line in d.ClusterLines(40).Concat(new[] { d.ClusterSummary() }))
                Assert.True(line.Length < 600, line);
        }

        [Fact]
        public void PyramidOnSlab_TheClusterRecord()
        {
            // one cluster of 8 pairs: the pyramid's bottom fan (k = 12 triangles around a center) against the hard-fixed slab's top
            MeshRoundingRepair r = Repair("pyramid on slab", out _, cluster: true, diag: true);
            RepairDiagnostics d = r.Diagnostics;
            Assert.True(r.ClusterMoves >= 1);
            RepairDiagnostics.ClusterRecord c = d.Clusters[0];
            Assert.Equal(0, c.Round);
            Assert.Equal(2, c.Patches);
            Assert.True(c.FixedVertices > 0, "the slab's corners are hard-fixed");
            Assert.True(c.MovedVertices > 2);
            Assert.True(c.Layers >= 1 && c.Layers <= c.Triangles);
            Assert.True(c.AdjacentTriangles > 0);
            Assert.True(c.MaxDihedral >= 0 && c.MaxDihedral <= 180);
            Assert.True(c.Exact.Any(x => x));
            Assert.Equal(8, d.ClusterStageEntryPairs);
            // (its 8 pairs are the cluster's: not a degenerate-only cluster)
            Assert.Equal(8, c.Pairs);
            Assert.Contains("pairs=8 ", d.ClusterLines(1).First());
            // the slab's patch has no movable vertex: refused before any evaluation
            Assert.True(d.ClusterRejects[0, 6] >= 1);
            string line = d.ClusterLines(40).First();
            Assert.StartsWith("i=0 round=0 tris=" + c.Triangles + " patches=2 ", line);
        }

        [Fact]
        public void Recount_RejectedCandidate_RemovesAndAdds_LeastBadKept()
        {
            // the least bad rejected candidate of every cluster: its counts before and after are those of a full recount (the pairs it
            // removes and adds, by triangle ids); a rejection that is no worse and removes a pair would be accepted unless it folds or adds
            // a degenerate triangle
            MeshRoundingRepair r = Repair("pyramid on slab", out _, cluster: true, diag: true);
            RepairDiagnostics d = r.Diagnostics;
            Assert.True(d.ClusterRecounted > 0);
            foreach (RepairDiagnostics.ClusterRecord c in d.Clusters) {
                if (c.Best == null)
                    continue;
                Assert.Equal(c.Best.IntAfter - c.Best.IntBefore, c.Best.Added - c.Best.Removed);
                Assert.True(c.Best.StepUlps > 0);
            }
        }

        // every line the diagnostics print about the stage
        static string Lines(RepairDiagnostics d)
        {
            return string.Join("\n", new[] { d.ClusterSummary(), d.ClusterClassSummary() }.Concat(d.ClusterRungLines()).Concat(d.ClusterLines(int.MaxValue)));
        }

        [Theory]
        [MemberData(nameof(InputNames))]
        public void Tallies_SameInCheckMode_AndRepeated(string name)
        {
            string a = Lines(Repair(name, out _, cluster: true, diag: true).Diagnostics);
            Assert.Equal(a, Lines(Repair(name, out _, cluster: true, diag: true).Diagnostics));
            Assert.Equal(a, Lines(Repair(name, out _, cluster: true, diag: true, check: true).Diagnostics));
        }

        [Theory]
        [MemberData(nameof(InputNames))]
        public void Tallies_AddUpToTheTable(string name)
        {
            MeshRoundingRepair r = Repair(name, out _, cluster: true, diag: true);
            RepairDiagnostics d = r.Diagnostics;
            long all = 0, removesSome = 0;
            for (int k = 0; k < 3; ++k) {
                var t = new long[RepairDiagnostics.RungFields];
                for (int s = 0; s < 3; ++s)
                    for (int e = 0; e < RepairDiagnostics.ClusterRungs; ++e) {
                        long n = d.ClusterRung[k, s, e, RepairDiagnostics.RungN];
                        // (the plane has no ladder: sign 0, rung 0 only; a translation never sign 0)
                        if (k == 2 && (s != 2 || e != 0) || k != 2 && s == 2)
                            Assert.Equal(0, n);
                        Assert.True(d.ClusterRung[k, s, e, RepairDiagnostics.RungRemovesSome] <= n);
                        Assert.True(d.ClusterRung[k, s, e, RepairDiagnostics.RungClean] <= d.ClusterRung[k, s, e, RepairDiagnostics.RungRemovesSome]);
                        Assert.True(d.ClusterRung[k, s, e, RepairDiagnostics.RungAccepted] <= n);
                        for (int f = 0; f < RepairDiagnostics.RungFields; ++f)
                            t[f] += d.ClusterRung[k, s, e, f];
                    }
                // the recounted candidates are those accepted or rejected for a new defect or no gain
                Assert.Equal(d.ClusterRejects[k, 0] + d.ClusterRejects[k, 1] + d.ClusterRejects[k, 2], t[RepairDiagnostics.RungN]);
                Assert.Equal(d.ClusterRejects[k, 0], t[RepairDiagnostics.RungAccepted]);
                all += t[RepairDiagnostics.RungN];
                removesSome += t[RepairDiagnostics.RungRemovesSome];
            }
            Assert.Equal(d.ClusterRecounted, all);
            Assert.Equal(d.ClusterRecountRemovesSome, removesSome);
            // the categories: each cluster in one dihedral class and one layer class
            string cls = d.ClusterClassSummary();
            Assert.StartsWith("clusters=" + d.Clusters.Count + " ", cls);
            var n2 = new long[RepairDiagnostics.ClassCount];
            foreach (RepairDiagnostics.ClusterRecord c in d.Clusters)
                foreach (int q in RepairDiagnostics.Classes(c))
                    n2[q]++;
            Assert.Equal(d.Clusters.Count, n2[0] + n2[1] + n2[2] + n2[3]);
            Assert.Equal(d.Clusters.Count, n2[7] + n2[8] + n2[9] + n2[10]);
            // (each category from its definition: flat below 1 degree, folded from 90, no shared edge -1; layers 0 where no normal)
            var want = new long[] {
                d.Clusters.Count(c => c.MaxDihedral < 0), d.Clusters.Count(c => c.MaxDihedral >= 0 && c.MaxDihedral < 1),
                d.Clusters.Count(c => c.MaxDihedral >= 1 && c.MaxDihedral < 90), d.Clusters.Count(c => c.MaxDihedral >= 90),
                d.Clusters.Count(c => c.Triangles == 1), d.Clusters.Count(c => c.Pairs == 0), d.Clusters.Count(c => c.FixedVertices > 0),
                d.Clusters.Count(c => c.Layers == 0), d.Clusters.Count(c => c.Layers == 1), d.Clusters.Count(c => c.Layers == 2),
                d.Clusters.Count(c => c.Layers >= 3), d.Clusters.Count(c => c.MaxDihedral > 170) };
            Assert.Equal(want, n2);
            Assert.Equal("clusters=" + d.Clusters.Count + string.Concat(Enumerable.Range(0, want.Length).Select(q => " " + RepairDiagnostics.ClassNames[q] + "=" + want[q])), cls);
            foreach (string line in d.ClusterRungLines()) {
                Assert.True(line.Length < 600, line);
                Assert.Matches(@"^kind=(patch|whole|plane) sign=[+\-0]( e=\d+:\d+(/\d+){6})+$", line);
            }
            foreach (string line in d.ClusterLines(int.MaxValue))
                Assert.True(line.Length < 600, line);
        }

        // the order of BestAll, written out again: fewer defects after, more removed, the smaller step (the plane last), then the sign
        static bool Better(RepairDiagnostics.CandidateRecord a, RepairDiagnostics.CandidateRecord b)
        {
            if (a.Count.After != b.Count.After) return a.Count.After < b.Count.After;
            if (a.Count.Removed != b.Count.Removed) return a.Count.Removed > b.Count.Removed;
            int ea = a.Kind == 2 ? int.MaxValue : a.Exp, eb = b.Kind == 2 ? int.MaxValue : b.Exp;
            if (ea != eb) return ea < eb;
            return a.Sign < b.Sign;
        }

        [Theory]
        [MemberData(nameof(InputNames))]
        public void Tallies_MatchTheCandidates(string name)
        {
            MeshRoundingRepair r = Repair(name, out _, cluster: true, diag: true, keep: true);
            RepairDiagnostics d = r.Diagnostics;
            Assert.Equal(d.ClusterRecounted, d.Candidates.Count);
            var t = new long[3, 3, RepairDiagnostics.ClusterRungs, RepairDiagnostics.RungFields];
            foreach (RepairDiagnostics.CandidateRecord c in d.Candidates) {
                // the split of the pairs added, by the cluster's own triangles
                var inCluster = new HashSet<int>(d.Clusters[c.Cluster].TriangleIds);
                int adj = c.AddedPairs.Count(p => !(inCluster.Contains(p.Item1) && inCluster.Contains(p.Item2)));
                int inside = c.AddedPairs.Count - adj;
                Assert.Equal(c.Count.Added, c.AddedPairs.Count);
                Assert.Equal(adj, c.Count.AddedAdjacent);
                Assert.Equal(inside, c.Count.AddedInside);
                // the rung: the ladder's step over its first rung is 2^e (exact: powers of two), and the largest displacement is of that
                // order (the moved positions are rounded: a coordinate in the top binade moves by a whole ulp or none)
                if (c.Kind != 2) {
                    Assert.True(c.Sign == 0 || c.Sign == 1);
                    Assert.Equal(Math.Pow(2, c.Exp), c.Step / c.Base);
                    Assert.True(c.Count.StepUlps > 0.25 * Math.Pow(2, c.Exp) && c.Count.StepUlps <= 2 * Math.Pow(2, c.Exp), c.Exp + " " + c.Count.StepUlps);
                } else {
                    Assert.Equal(2, c.Sign);
                    Assert.Equal(0, c.Exp);
                    Assert.Equal(-1, c.Variant);
                }
                t[c.Kind, c.Sign, c.Exp, RepairDiagnostics.RungN]++;
                if (c.Count.Removed > 0) t[c.Kind, c.Sign, c.Exp, RepairDiagnostics.RungRemovesSome]++;
                t[c.Kind, c.Sign, c.Exp, RepairDiagnostics.RungRemoved] += c.Count.Removed;
                t[c.Kind, c.Sign, c.Exp, RepairDiagnostics.RungAddedAdjacent] += adj;
                t[c.Kind, c.Sign, c.Exp, RepairDiagnostics.RungAddedInside] += inside;
                if (adj == 0 && c.Count.Removed > 0) t[c.Kind, c.Sign, c.Exp, RepairDiagnostics.RungClean]++;
                if (c.Accepted) t[c.Kind, c.Sign, c.Exp, RepairDiagnostics.RungAccepted]++;
            }
            for (int k = 0; k < 3; ++k)
                for (int s = 0; s < 3; ++s)
                    for (int e = 0; e < RepairDiagnostics.ClusterRungs; ++e)
                        for (int f = 0; f < RepairDiagnostics.RungFields; ++f)
                            Assert.True(t[k, s, e, f] == d.ClusterRung[k, s, e, f], "kind " + k + " sign " + s + " e " + e + " field " + f);
            // the sign: the moves of one variant along + all point one way, those along - the other
            foreach (var g in d.Candidates.Where(c => c.Kind != 2).GroupBy(c => (c.Cluster, c.Variant))) {
                var list = g.ToList();
                for (int i = 0; i < list.Count; ++i)
                    for (int j = i + 1; j < list.Count; ++j) {
                        double dot = list[i].Shift.Dot(list[j].Shift);
                        Assert.True(list[i].Sign == list[j].Sign ? dot > 0 : dot < 0, "cluster " + g.Key + " candidates " + i + "," + j);
                    }
            }
            // the best of each cluster
            for (int ci = 0; ci < d.Clusters.Count; ++ci) {
                RepairDiagnostics.CandidateRecord best = null;
                foreach (RepairDiagnostics.CandidateRecord c in d.Candidates.Where(c => c.Cluster == ci))
                    if (best == null || Better(c, best))
                        best = c;
                Assert.Same(best?.Count, d.Clusters[ci].BestAll);
            }
        }

        [Fact]
        public void Tallies_SeeBothSignsAndBothSplits()
        {
            // the fixtures exercise what the tallies separate: both signs of the ladder, more than one rung, pairs added with a triangle
            // outside the cluster and with both in it (else a mutant that drops one of them would survive the tests above)
            long plus = 0, minus = 0, adj = 0, inside = 0;
            var rungs = new HashSet<int>();
            foreach (object[] o in InputNames()) {
                RepairDiagnostics d = Repair((string)o[0], out _, cluster: true, diag: true).Diagnostics;
                for (int k = 0; k < 2; ++k)
                    for (int e = 0; e < RepairDiagnostics.ClusterRungs; ++e) {
                        plus += d.ClusterRung[k, 0, e, RepairDiagnostics.RungN];
                        minus += d.ClusterRung[k, 1, e, RepairDiagnostics.RungN];
                        if (d.ClusterRung[k, 0, e, RepairDiagnostics.RungN] + d.ClusterRung[k, 1, e, RepairDiagnostics.RungN] > 0)
                            rungs.Add(e);
                    }
                for (int k = 0; k < 3; ++k)
                    for (int s = 0; s < 3; ++s)
                        for (int e = 0; e < RepairDiagnostics.ClusterRungs; ++e) {
                            adj += d.ClusterRung[k, s, e, RepairDiagnostics.RungAddedAdjacent];
                            inside += d.ClusterRung[k, s, e, RepairDiagnostics.RungAddedInside];
                        }
            }
            Assert.True(plus > 0 && minus > 0, plus + " " + minus);
            Assert.True(rungs.Count > 1, string.Join(",", rungs));
            Assert.True(adj > 0 && inside > 0, adj + " " + inside);
        }
    }
}
