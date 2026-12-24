using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // The added triangles' pairs among themselves (#1630, O3c): where at least HubDegree added triangles share a vertex, the pairs
    // among them are the candidates of the star test (#2230). The result, evaluations, pair tests (the budget) and clean flag must
    // be those without the filter, bit for bit; only the exact tests made drop. With CheckOnThisThread every pair the filter
    // takes is tested and must not intersect
    public class MeshRoundingRepairAddedPairsTests
    {
        struct Run
        {
            public string Hash;
            public long Evaluations, PairTests, Made, MadeAdded, Skipped, Enumerated, Remaining;
            public bool LimitReached, Clean;
        }

        static Run Union(DMesh3 a, DMesh3 b, bool filter, bool check = false, long maxPairTests = 5000000, Ops op = Ops.Union)
        {
            MeshRoundingRepair.NoAddedStarOnThisThread = filter == false;
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                var boolean = new ExactMeshBoolean(a, b, op) { RoundingMaxPairTests = maxPairTests };
                Assert.True(boolean.Compute(), boolean.Error);
                MeshRoundingRepair r = boolean.Rounding;
                var run = new Run {
                    Hash = MeshRoundingRepairPartnerListsTests.Hash(boolean.Result), Evaluations = r.Evaluations, PairTests = r.PairTests,
                    Made = r.ExactPairTests, MadeAdded = r.ExactPairTestsAdded, Skipped = r.StarSkippedAddedPairs,
                    LimitReached = r.EvaluationLimitReached, Clean = boolean.RoundingClean, Enumerated = r.EnumeratedNeighbours,
                    Remaining = r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts
                };
                if (run.LimitReached == false && boolean.Result.TriangleCount > 0)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(boolean.Result));
                return run;
            } finally {
                MeshRoundingRepair.NoAddedStarOnThisThread = false;
                MeshRoundingRepair.CheckOnThisThread = false;
            }
        }

        static void AssertSame(Run reference, Run filtered)
        {
            Assert.Equal(reference.Hash, filtered.Hash);
            Assert.Equal(reference.Evaluations, filtered.Evaluations);
            MeshRoundingRepairStarFilterTests.AssertSameEffort(reference.Enumerated, reference.Made, filtered.Enumerated, filtered.Made);
            Assert.Equal(reference.LimitReached, filtered.LimitReached);
            Assert.Equal(reference.Clean, filtered.Clean);
        }

        // the #1630 union: the same mesh, evaluations, counted pair tests and clean flag; the hub contraction's pairs are mostly
        // taken (the added pairs' exact tests drop about 6 times at n = 240, about 40 times at n = 1920)
        [Theory]
        [InlineData(240)]
        [InlineData(480)]
        [InlineData(960)]
        public void ShiftedCylinderUnion_IsTheUnfilteredResult_WithFewerExactTests(int n)
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
            Run reference = Union(m[0], m[1], filter: false);
            Run filtered = Union(m[0], m[1], filter: true);
            AssertSame(reference, filtered);
            Assert.Equal(0, reference.Skipped);
            Assert.True(filtered.Skipped > (long)n * n / 8, $"{filtered.Skipped} pairs taken");
            Assert.True(filtered.MadeAdded * 4 < reference.MadeAdded, $"{filtered.MadeAdded} against {reference.MadeAdded}");
            Assert.Equal(reference.Made - reference.MadeAdded, filtered.Made - filtered.MadeAdded);
        }

        // every pair the filter takes is tested (CheckOnThisThread) and does not intersect
        [Theory]
        [InlineData(130)]
        [InlineData(200)]
        public void EveryPairTheFilterTakes_DoesNotIntersect(int n)
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
            Run reference = Union(m[0], m[1], filter: false);
            Run checkedRun = Union(m[0], m[1], filter: true, check: true);
            AssertSame(reference, checkedRun);
            Assert.True(checkedRun.Skipped > 0);
        }

        // inputs without a star of added triangles: nothing taken, the same result (the bumpy blob and its 2-ulp shift; a
        // cylinder below HubDegree slices)
        [Theory]
        [InlineData("blob")]
        [InlineData("cylinder 40")]
        public void WithoutAStarOfAddedTriangles_NothingIsTaken(string shape)
        {
            DMesh3 a, b;
            if (shape == "blob") {
                a = MeshRoundingRepairPartnerListsTests.Blob(Vector3d.Zero, 12);
                b = MeshRoundingRepairPartnerListsTests.Shifted(a, 2);
            } else {
                DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(40);
                a = m[0]; b = m[1];
            }
            Run reference = Union(a, b, filter: false);
            Run filtered = Union(a, b, filter: true);
            AssertSame(reference, filtered);
            Assert.Equal(0, filtered.Skipped);
            Assert.Equal(reference.Made, filtered.Made);
            AssertSame(reference, Union(a, b, filter: true, check: true));
        }

        // a budget that stops the repair part way: the filter makes fewer exact tests, so the stop comes no earlier and leaves no
        // more defects (#2380 (b2))
        // (at n = 240 a budget of 30,000 stops both runs at evaluation 480, 14 defects left; 36,000 stops the run without the filter
        // at its last evaluation with 2 left, and the run with it finishes clean)
        [Theory]
        [InlineData(17000)]   // (#2764: was 20000 and 30000; #2478 lever 2: was 30000 and 36000. The filtered run counts about 23k now,
        [InlineData(26000)]   // the reference about 37k)
        public void ShiftedCylinderUnion_TheEffortLimitStopsNoEarlier(long budget)
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240);
            Run reference = Union(m[0], m[1], filter: false, maxPairTests: budget);
            Run filtered = Union(m[0], m[1], filter: true, maxPairTests: budget);
            Assert.True(reference.LimitReached);
            Assert.Equal(budget < 25000, filtered.LimitReached);
            if (filtered.LimitReached == false)
                Assert.True(filtered.Clean);
            // (a stop at the same evaluation: the same edits before it, so the same mesh)
            if (filtered.Evaluations == reference.Evaluations && filtered.LimitReached)
                Assert.Equal(reference.Hash, filtered.Hash);
            MeshRoundingRepairStarFilterTests.AssertStopsNoEarlier(reference.Evaluations, reference.Remaining, filtered.Evaluations, filtered.Remaining);
        }

        // in every frame the filtered result is the unfiltered one; the 2^k frames give the same bits after mapping back and take
        // the same pairs
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ShiftedCylinderUnion_EveryFrame_IsTheUnfilteredResult(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
            DMesh3 a = Invariance.Transformed(m[0], s), b = Invariance.Transformed(m[1], s);
            Run reference = Union(a, b, filter: false);
            Run filtered = Union(a, b, filter: true);
            AssertSame(reference, filtered);
            if (s.IsExact) {
                Run identity = Union(m[0], m[1], filter: true);
                Assert.True(identity.Skipped > 0);
                Assert.Equal(identity.Skipped, filtered.Skipped);
                var op = new ExactMeshBoolean(a, b, Ops.Union);
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(identity.Hash, MeshRoundingRepairPartnerListsTests.Hash(Invariance.MappedBack(op.Result, s)));
            }
        }

        // Compute twice on one instance: the same result and the same pairs taken
        [Fact]
        public void ShiftedCylinderUnion_ComputeTwice_SameResult()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union);
            Assert.True(op.Compute(), op.Error);
            string first = MeshRoundingRepairPartnerListsTests.Hash(op.Result);
            long skipped = op.Rounding.StarSkippedAddedPairs, made = op.Rounding.ExactPairTests;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(first, MeshRoundingRepairPartnerListsTests.Hash(op.Result));
            Assert.Equal(skipped, op.Rounding.StarSkippedAddedPairs);
            Assert.Equal(made, op.Rounding.ExactPairTests);
        }

        // ---- the added pairs counted against every pair, on constructed stars ----

        // the star of a hub at the origin: 80 wedges in z = 0 (link vertices on the unit circle), ids from 1 (the hub is 0)
        static void Fan(List<Index3i> tris, List<Triangle3d> T, ref int next, int count, Func<int, Vector3d> a, Func<int, Vector3d> b)
        {
            for (int k = 0; k < count; ++k) {
                tris.Add(new Index3i(0, next, next + 1));
                T.Add(new Triangle3d(Vector3d.Zero, a(k), b(k)));
                next += 2;
            }
        }

        static Vector3d Ring(double degrees, double z = 0) => new Vector3d(Math.Cos(degrees * Math.PI / 180), Math.Sin(degrees * Math.PI / 180), z);

        static void AssertCountedAsEveryPair(List<Index3i> tris, List<Triangle3d> T)
        {
            var r = new MeshRoundingRepair(new DMesh3());
            int every;
            bool ok;
            int counted = r.AddedPairIntersectionsForTests(tris, T.ToArray(), out every, out ok);
            Assert.True(every > 0, "the case has no intersecting pair");
            Assert.True(ok);
            Assert.Equal(every, counted);
        }

        // the folded star: 80 wedges in z = 0 and 10 fins over them that cross them in azimuth
        static void FoldedStar(List<Index3i> tris, List<Triangle3d> T, ref int next)
        {
            Fan(tris, T, ref next, 80, k => Ring(4.5 * k), k => Ring(4.5 * (k + 1)));
            Fan(tris, T, ref next, 10, k => Ring(36 * k + 1, 0.3), k => Ring(36 * k + 30, -0.3));
        }

        // 5 triangles that do not touch the hub and pierce the wedges
        static void Piercing(List<Index3i> tris, List<Triangle3d> T, ref int next)
        {
            for (int k = 0; k < 5; ++k) {
                Vector3d c = Ring(72 * k + 10) * 0.5;
                tris.Add(new Index3i(next, next + 1, next + 2));
                T.Add(new Triangle3d(c + new Vector3d(0, 0, -0.2), c + new Vector3d(0.05, 0, 0.2), c + new Vector3d(0, 0.05, 0.2)));
                next += 3;
            }
        }

        // a folded star: 80 wedges, and 10 more over them tilted out of the plane, crossing the wedges below in azimuth: the
        // intersecting pairs are candidates of the star test and are counted
        [Fact]
        public void FoldedStar_CountsEveryIntersectingPair()
        {
            var tris = new List<Index3i>();
            var T = new List<Triangle3d>();
            int next = 1;
            FoldedStar(tris, T, ref next);
            AssertCountedAsEveryPair(tris, T);
        }

        // the star not first in the added order: 5 piercing triangles, then the folded star. The star's triangles have local
        // indices that are not their added indices; the candidates are read in added indices, and a triangle outside the star
        // tests every star triangle (review of #2394, mutants A and I)
        [Fact]
        public void PiercingTrianglesBeforeAFoldedStar_CountsEveryIntersectingPair()
        {
            var tris = new List<Index3i>();
            var T = new List<Triangle3d>();
            int next = 1;
            Piercing(tris, T, ref next);
            FoldedStar(tris, T, ref next);
            AssertCountedAsEveryPair(tris, T);
        }

        // a degenerate added triangle at the hub (a segment from the hub in the plane of the wedges, inside one, and one below them) is
        // not a triangle of the star: its pairs are not tested, as in the loop without the filter (review of #2394, mutant H)
        [Fact]
        public void DegenerateTriangleAtTheHub_IsNotInTheStar()
        {
            var tris = new List<Index3i>();
            var T = new List<Triangle3d>();
            int next = 1;
            FoldedStar(tris, T, ref next);
            tris.Add(new Index3i(0, next, next + 1));
            T.Add(new Triangle3d(Vector3d.Zero, new Vector3d(0.3, 0.2, 0), new Vector3d(0.6, 0.4, 0)));
            next += 2;
            tris.Add(new Index3i(0, next, next + 1));
            T.Add(new Triangle3d(Vector3d.Zero, new Vector3d(0.2, 0.3, -0.1), new Vector3d(0.4, 0.6, -0.2)));
            next += 2;
            for (int q = T.Count - 2; q < T.Count; ++q) {
                Triangle3d d = T[q];
                Assert.True(ExactTriangleIntersection.IsDegenerate(ref d));
            }
            AssertCountedAsEveryPair(tris, T);
        }

        // the early exit in the candidate loop: a limit one below the count stops it, the count itself does not (the folded star's
        // intersecting pairs are all pairs of the star; review of #2394, mutant L)
        [Fact]
        public void FoldedStar_TheLimitOfTheCandidateLoop()
        {
            var tris = new List<Index3i>();
            var T = new List<Triangle3d>();
            int next = 1;
            FoldedStar(tris, T, ref next);
            var r = new MeshRoundingRepair(new DMesh3());
            int every;
            bool ok;
            r.AddedPairIntersectionsForTests(tris, T.ToArray(), out every, out ok);
            Assert.True(ok);
            Assert.True(every > 1);
            r.AddedPairIntersectionsForTests(tris, T.ToArray(), out every, out ok, every - 1);
            Assert.False(ok);
            int counted = r.AddedPairIntersectionsForTests(tris, T.ToArray(), out every, out ok, every);
            Assert.True(ok);
            Assert.Equal(every, counted);
        }

        // one instance, Apply again: the counters of the added pairs start at 0 (a fan of 70 float-exact wedges, clean: Apply
        // makes no edit; review of #2394, mutants D and E)
        [Fact]
        public void ApplyAgain_StartsTheCountersOfTheAddedPairsAtZero()
        {
            var m = new DMesh3();
            int hub = m.AppendVertex(Vector3d.Zero);
            Func<double, Vector3d> at = (deg) => new Vector3d((float)Math.Cos(deg * Math.PI / 180), (float)Math.Sin(deg * Math.PI / 180), 0);
            var rim = new int[71];
            for (int k = 0; k <= 70; ++k) rim[k] = m.AppendVertex(at(4.5 * k));
            for (int k = 0; k < 70; ++k) m.AppendTriangle(hub, rim[k], rim[k + 1]);
            var r = new MeshRoundingRepair(m);
            r.StarSkippedAddedPairs = 5;
            r.ExactPairTests = 5;
            r.ExactPairTestsAdded = 5;
            r.Apply();
            Assert.Equal(0, r.StarSkippedAddedPairs);
            Assert.Equal(0, r.ExactPairTests);
            Assert.Equal(0, r.ExactPairTestsAdded);
        }

        // a clean star of 80 wedges and 5 triangles that do not touch the hub but pierce the wedges: those pairs are not pairs of
        // the star and are counted
        [Fact]
        public void StarAndPiercingTriangles_CountsEveryIntersectingPair()
        {
            var tris = new List<Index3i>();
            var T = new List<Triangle3d>();
            int next = 1;
            Fan(tris, T, ref next, 80, k => Ring(4.5 * k), k => Ring(4.5 * (k + 1)));
            Piercing(tris, T, ref next);
            AssertCountedAsEveryPair(tris, T);
        }

        // 80 flat wedges and 72 fins in the four axis directions (their normals cancel exactly, so the star's axis is exactly z),
        // whose upper link vertex lies on the axis (WIDE in the star test: more than MaxWide, so Candidates answers "all pairs");
        // fins in one direction are distinct triangles in one place, so they overlap: every pair is tested
        [Fact]
        public void StarOfWideWedges_TestsAllPairs()
        {
            var tris = new List<Index3i>();
            var T = new List<Triangle3d>();
            int next = 1;
            Fan(tris, T, ref next, 80, k => Ring(4.5 * k), k => Ring(4.5 * (k + 1)));
            var dirs = new[] { new Vector3d(1, 0, 0.5), new Vector3d(0, 1, 0.5), new Vector3d(-1, 0, 0.5), new Vector3d(0, -1, 0.5) };
            Fan(tris, T, ref next, 72, k => new Vector3d(0, 0, 1), k => dirs[k % 4]);
            AssertCountedAsEveryPair(tris, T);
        }
    }
}
