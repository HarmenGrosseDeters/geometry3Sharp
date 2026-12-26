using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Xunit.Abstractions;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // The last blockers first (MeshRoundingRepair.improves_core, #3384): the pairs of triangles that refused the last edits are tested before
    // everything else. The decisions are those of the full count, so without a stop the result, the evaluations and the rejections are the same,
    // bit for bit, and only the exact tests drop. With a stop on the pair-test budget the run stops no earlier
    public class MeshRoundingRepairBlockersTests
    {
        readonly ITestOutputHelper output;
        public MeshRoundingRepairBlockersTests(ITestOutputHelper output) { this.output = output; }

        static T With<T>(bool blockers, bool check, Func<T> run)
        {
            MeshRoundingRepair.NoBlockersOnThisThread = blockers == false;
            MeshRoundingRepair.CheckOnThisThread = check;
            try { return run(); } finally { MeshRoundingRepair.NoBlockersOnThisThread = MeshRoundingRepair.CheckOnThisThread = false; }
        }

        // (rule: bit s of the table for the set s of the solids that a point is in; ~1 is the union)
        static ExactMeshBoolean Compute(IEnumerable<DMesh3> solids, bool blockers, bool check = false, ulong rule = ~1UL) => With(blockers, check, () => {
            var b = new ExactMeshBoolean(solids.Select(m => new DMesh3(m)).ToList(), w => {
                int set = 0;
                for (int i = 0; i < w.Length; ++i) if (w[i] > 0) set |= 1 << i;
                return (rule >> set & 1) != 0;
            });
            Assert.True(b.Compute(), b.Status + " " + b.Error);
            return b;
        });

        // the same result and the same decisions; an evaluation counts no more tests than without them
        static void Same(ExactMeshBoolean off, ExactMeshBoolean on, string name)
        {
            Assert.False(off.Rounding.EvaluationLimitReached && off.Rounding.ExactPairTests >= off.Rounding.MaxPairTests, name);
            Assert.Equal("", BooleanFuzzCheck.SameBits(off.Result, on.Result, 1));
            Assert.Equal(off.RoundingClean, on.RoundingClean);
            Assert.Equal(off.Rounding.Evaluations, on.Rounding.Evaluations);
            Assert.Equal(off.Rounding.CountRejections, on.Rounding.CountRejections);
            Assert.Equal(off.Rounding.TieExits, on.Rounding.TieExits);
            Assert.Equal(off.Rounding.CountRejectionFewestTests, on.Rounding.CountRejectionFewestTests);
            Assert.True(on.Rounding.ExactPairTests <= off.Rounding.ExactPairTests, $"{name}: {on.Rounding.ExactPairTests} exact tests against {off.Rounding.ExactPairTests}");
            Assert.Equal(0, off.Rounding.BlockerTests);
        }

        /// <summary> a case whose rounding searches hundreds of positions in vain, refused by the same few pairs </summary>
        [Fact]
        public void ALongSearch_MakesAFractionOfTheTests()
        {
            DMesh3[] solids = BooleanManySolidsCases.Make("near", 751, out _);
            const ulong rule = 0x6671b799c9bef156;
            ExactMeshBoolean off = Compute(solids, false, false, rule), on = Compute(solids, true, false, rule);
            Same(off, on, "near 751");
            MeshRoundingRepair r = on.Rounding;
            output.WriteLine($"{off.Rounding.ExactPairTests} exact tests without, {r.ExactPairTests} with; {r.CountRejections} rejections on the count, {r.BlockerHits} by a kept pair in {r.BlockerTests} tests");
            // (pinned: the order of the kept pairs decides how many are tested, nothing else)
            Assert.Equal((486, 442, 1116), (r.CountRejections, r.BlockerHits, r.BlockerTests));
            Assert.True(2 * r.ExactPairTests < off.Rounding.ExactPairTests);
            // (used again: nothing is left of the first run)
            long hits = r.BlockerHits, tests = r.BlockerTests, made = r.ExactPairTests;
            Assert.True(With(true, false, () => on.Compute()));
            Assert.Equal((hits, tests, made), (on.Rounding.BlockerHits, on.Rounding.BlockerTests, on.Rounding.ExactPairTests));
            Assert.Equal("", BooleanFuzzCheck.SameBits(off.Result, on.Result, 1));
        }

        /// <summary> the check mode counts in full after every refusal by a kept pair, and throws where the full count accepts </summary>
        [Fact]
        public void OtherRuns_AreTheSame_AndEveryRefusalHoldsInTheCheckMode()
        {
            long hits = 0;
            foreach (string family in new[] { "touch", "pencil", "near", "hollow" })
                for (int seed = 0; seed < 12; ++seed) {
                    DMesh3[] solids = BooleanManySolidsCases.Make(family, seed, out _);
                    if (solids.All(ConvexCellOracle.IsSolid) == false) continue;
                    ExactMeshBoolean on = Compute(solids, true);
                    Same(Compute(solids, false), on, family + " " + seed);
                    Assert.Equal("", BooleanFuzzCheck.SameBits(on.Result, Compute(solids, true, true).Result, 1));
                    hits += on.Rounding.BlockerHits;
                }
            DMesh3[] blob = MeshRoundingRepairCountRejectionTests.ShiftedBlob(16);
            ExactMeshBoolean b = Compute(blob, true);
            Same(Compute(blob, false), b, "blob");
            Assert.Equal("", BooleanFuzzCheck.SameBits(b.Result, Compute(blob, true, true).Result, 1));
            Assert.True(hits + b.Rounding.BlockerHits > 10, hits + " and " + b.Rounding.BlockerHits);
        }

        static MeshRoundingRepair Repair(DMesh3 m, long budget, bool blockers, bool check = false) => With(blockers, check, () => {
            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = budget };
            r.Apply();
            return r;
        });

        // splits count edges and puts the new vertex on another edge of one of its triangles: exactly degenerate where the sheet is flat
        static void Caps(DMesh3 m, int count)
        {
            foreach (int e in m.EdgeIndices().Where(e => m.IsBoundaryEdge(e) == false).ToArray().Where((_, i) => i % 3 == 0).Take(count)) {
                Index2i ev = m.GetEdgeV(e);
                Vector3d a = m.GetVertex(ev.a), c = m.GetVertex(m.GetEdgeOpposingV(e).a);
                Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo info));
                m.SetVertex(info.vNew, 0.5 * (a + c));
            }
        }

        /// <summary> many old intersections (oldI above 0, ties refused; with more than 128 per edit the kept pairs cannot refuse): the same run at the evaluation cap, and no earlier stop at any pair-test budget </summary>
        [Theory]
        [InlineData(2, 1e-3, 0, 2438)] [InlineData(2, 0.1, 0, 2182)] [InlineData(2, 1e-6, 0, 1980)] [InlineData(2, 1e-3, 6, 7168)] [InlineData(2, 0.1, 8, 4359)] [InlineData(2, 1e-3, -3, 3352)] [InlineData(3, 1e-3, -6, 2864)]
        public void DenseIntersections_TheSameRun_AndNoEarlierStopOnABudget(int n, double angle, int slivers, int refused)
        {
            DMesh3 m = MeshRoundingRepairTieExitTests.Sheets(n, angle);
            // (with degenerate triangles, an edit that removes one may keep as many intersections)
            if (slivers < 0) Caps(m, -slivers);
            if (slivers > 0) m = BooleanOracle.SliverSplit(m, slivers, 50, 1);
            MeshRoundingRepair off = Repair(m, long.MaxValue, false), on = Repair(m, long.MaxValue, true), check = Repair(m, long.MaxValue, true, true);
            Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(off.Mesh), MeshRoundingRepairPartnerListsTests.Hash(on.Mesh));
            Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(off.Mesh), MeshRoundingRepairPartnerListsTests.Hash(check.Mesh));
            Assert.Equal((off.Evaluations, off.CountRejections, off.TieExits), (on.Evaluations, on.CountRejections, on.TieExits));
            output.WriteLine($"{off.ExactPairTests} exact tests without, {on.ExactPairTests} with; {on.BlockerHits} of {on.CountRejections} rejections by kept pairs, {on.TieExits} tie exits");
            Assert.Equal(refused, on.BlockerHits);
            Assert.True(on.ExactPairTests < off.ExactPairTests);
            // (again on one instance: no pair is kept from the run before)
            long tests = on.BlockerTests, hits = on.BlockerHits;
            on.Mesh = new DMesh3(m);
            on.Apply();
            Assert.Equal((tests, hits), (on.BlockerTests, on.BlockerHits));
            foreach (long budget in new long[] { 2000, 10000, 50000 }) {
                MeshRoundingRepair a = Repair(m, budget, false), b = Repair(m, budget, true);
                Assert.True(b.Evaluations >= a.Evaluations, $"budget {budget}: {b.Evaluations} evaluations against {a.Evaluations}");
            }
        }

        // a few triangles between points of a small grid (some of them far away): many are collinear, lie in one plane or cross
        static DMesh3 Soup(int seed)
        {
            var r = new Random(seed);
            int nv = r.Next(6, 14), nt = r.Next(5, 16), grid = r.Next(2, 5);
            var m = new DMesh3();
            for (int i = 0; i < nv; ++i)
                m.AppendVertex(new Vector3d(r.Next(grid), r.Next(grid), r.Next(grid)) * (1.0 / 64) + (r.Next(4) == 0 ? new Vector3d(1, 0, 0) : Vector3d.Zero));
            for (int i = 0; i < nt; ++i) {
                int a = r.Next(nv), b = r.Next(nv), c = r.Next(nv);
                if (a != b && b != c && a != c) m.AppendTriangle(a, b, c);
            }
            return m;
        }

        /// <summary> in the check mode every refusal by a kept pair is compared with the full count; the first seeds are those where an edit makes a kept pair's triangle degenerate </summary>
        [Fact]
        public void SmallRandomMeshes_EveryRefusalHoldsInTheCheckMode()
        {
            long hits = 0;
            foreach (int seed in new[] { 5351, 12902, 13008, 13234, 19231, 20772 }.Concat(Enumerable.Range(0, 300))) {
                DMesh3 m = Soup(seed);
                // (the partner lists do not know a triangle that is there twice, with or without the kept pairs)
                if (m.TriangleIndices().Select(t => string.Join(" ", m.GetTriangle(t).array.OrderBy(v => v))).Distinct().Count() < m.TriangleCount) continue;
                MeshRoundingRepair Run(bool blockers, bool check) => With(blockers, check, () => {
                    var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = 100000, MaxDisplacement = 0.05 };
                    r.Apply();
                    return r;
                });
                MeshRoundingRepair checkedRun = Run(true, true), off = Run(false, false);
                Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(off.Mesh), MeshRoundingRepairPartnerListsTests.Hash(checkedRun.Mesh));
                hits += checkedRun.BlockerHits;
            }
            Assert.True(hits > 1000, hits + " refusals by kept pairs");
        }
    }
}
