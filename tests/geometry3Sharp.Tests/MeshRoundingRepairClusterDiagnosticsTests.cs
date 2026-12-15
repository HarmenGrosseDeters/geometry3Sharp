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

        static MeshRoundingRepair Repair(string name, out DMesh3 mesh, bool cluster, bool diag, bool check = false)
        {
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                return ClusterMoveFixtures.Repair(name, out mesh, r => { r.ClusterMove = cluster; r.CollectDiagnostics = diag; });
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
    }
}
