using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // O3b step 1 (#1630): the added triangles at a hub answered by one query per evaluation. The run must be the one without the
    // batch in every count: the mesh, evaluations, exact tests made, neighbours enumerated, effort, stop and clean flag
    public class MeshRoundingRepairHubBatchTests
    {
        struct Run
        {
            public string Hash;
            public long Evaluations, PairTests, Made, Enumerated, Batches, BatchQueries, SkippedStar;
            public bool LimitReached, Clean;
        }

        static Run Union(DMesh3 a, DMesh3 b, bool batch, bool check = false, long budget = 5000000)
        {
            MeshRoundingRepair.NoHubBatchOnThisThread = batch == false;
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                var op = new ExactMeshBoolean(a, b, Ops.Union) { RoundingMaxPairTests = budget };
                Assert.True(op.Compute(), op.Error);
                MeshRoundingRepair r = op.Rounding;
                var run = new Run {
                    Hash = MeshRoundingRepairPartnerListsTests.Hash(op.Result), Evaluations = r.Evaluations, PairTests = r.PairTests,
                    Made = r.ExactPairTests, Enumerated = r.EnumeratedNeighbours, Batches = r.HubBatchEvaluations,
                    BatchQueries = r.HubBatchQueries, SkippedStar = r.HubBatchSkippedStar,
                    LimitReached = r.EvaluationLimitReached, Clean = op.RoundingClean
                };
                if (run.LimitReached == false && op.Result.TriangleCount > 0)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                return run;
            } finally {
                MeshRoundingRepair.NoHubBatchOnThisThread = false;
                MeshRoundingRepair.CheckOnThisThread = false;
            }
        }

        static void AssertIdentical(Run a, Run b)
        {
            Assert.Equal(a.Hash, b.Hash);
            Assert.Equal(a.Evaluations, b.Evaluations);
            Assert.Equal(a.Made, b.Made);
            Assert.Equal(a.Enumerated, b.Enumerated);
            Assert.Equal(a.PairTests, b.PairTests);
            Assert.Equal(a.LimitReached, b.LimitReached);
            Assert.Equal(a.Clean, b.Clean);
        }

        [Theory]
        [InlineData(240, 5000000)]
        [InlineData(480, 5000000)]
        [InlineData(960, 5000000)]
        [InlineData(240, 30000)]
        [InlineData(240, 20000)]
        public void ShiftedCylinderUnion_TheBatchIsTheRunWithoutIt(int n, long budget)
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
            Run plain = Union(m[0], m[1], batch: false, budget: budget);
            Run batched = Union(m[0], m[1], batch: true, budget: budget);
            AssertIdentical(plain, batched);
            Assert.Equal(0, plain.Batches);
            if (budget > 1000000) {
                Assert.True(batched.Batches > 0);
                Assert.True(batched.SkippedStar > (long)n * n / 4, $"{batched.SkippedStar} star triangles left out");
            }
        }

        [Theory]
        [InlineData(130)]
        [InlineData(240)]
        public void ShiftedCylinderUnion_CheckedRun(int n)
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
            AssertIdentical(Union(m[0], m[1], batch: false), Union(m[0], m[1], batch: true, check: true));
        }

        // an input without a hub (the bumpy blob and its 2-ulp shift): no batch, the run of the plain path
        [Fact]
        public void WithoutAHub_NoBatch()
        {
            DMesh3 a = MeshRoundingRepairPartnerListsTests.Blob(Vector3d.Zero, 12);
            DMesh3 b = MeshRoundingRepairPartnerListsTests.Shifted(a, 2);
            Run batched = Union(a, b, batch: true);
            Assert.True(batched.Evaluations > 0);
            Assert.Equal(0, batched.Batches);
            AssertIdentical(Union(a, b, batch: false), batched);
        }

        // every frame of Similarity.All but the rotated one (below), checked (each batched query against near and the star filter):
        // the run without the batch; the 2^k frames batch the same queries and give the same bits after mapping back (130 slices:
        // the smallest cylinder whose hub contraction adds 64 non-degenerate triangles)
        public static IEnumerable<object[]> FramesButRotated()
        {
            foreach (object[] f in Similarity.Names())
                if ((string)f[0] != "rotated")
                    yield return f;
        }

        [Theory, MemberData(nameof(FramesButRotated))]
        public void ShiftedCylinderUnion_EveryFrame_TheBatchIsTheRunWithoutIt(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
            DMesh3 a = Invariance.Transformed(m[0], s), b = Invariance.Transformed(m[1], s);
            Run batched = Union(a, b, batch: true, check: true);
            AssertIdentical(Union(a, b, batch: false), batched);
            if (s.IsExact) {
                Run identity = Union(m[0], m[1], batch: true);
                Assert.True(identity.Batches > 0);
                Assert.Equal(identity.BatchQueries, batched.BatchQueries);
                Assert.Equal(identity.SkippedStar, batched.SkippedStar);
                var op = new ExactMeshBoolean(a, b, Ops.Union);
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(identity.Hash, MeshRoundingRepairPartnerListsTests.Hash(Invariance.MappedBack(op.Result, s)));
            }
        }

        // the rotated frame, unchecked (about 27 s checked): the run without the batch
        [Fact]
        [Trait("Category", "Slow")]      // (about 4 s alone, 6 s in the full run: two 130-slice unions in the rotated frame, the smallest case with a batch)
        public void ShiftedCylinderUnion_RotatedFrame_TheBatchIsTheRunWithoutIt()
        {
            Similarity s = Similarity.ByName("rotated");
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
            DMesh3 a = Invariance.Transformed(m[0], s), b = Invariance.Transformed(m[1], s);
            AssertIdentical(Union(a, b, batch: false), Union(a, b, batch: true));
        }

        // the batch's tree is built in parallel: a serial run gives the same run
        [Fact]
        public void ShiftedCylinderUnion_SerialIsParallel()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240);
            Run parallel = Union(m[0], m[1], batch: true);
            Run serial;
            gParallel.SerialOnThisThread = true;
            try {
                serial = Union(m[0], m[1], batch: true);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            AssertIdentical(parallel, serial);
            Assert.Equal(parallel.BatchQueries, serial.BatchQueries);
            Assert.Equal(parallel.SkippedStar, serial.SkippedStar);
        }

        // Compute twice on one instance: the same result and counts
        [Fact]
        public void ShiftedCylinderUnion_ComputeTwice_SameRun()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union);
            Assert.True(op.Compute(), op.Error);
            string first = MeshRoundingRepairPartnerListsTests.Hash(op.Result);
            long queries = op.Rounding.HubBatchQueries, made = op.Rounding.ExactPairTests;
            Assert.True(queries > 0);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(first, MeshRoundingRepairPartnerListsTests.Hash(op.Result));
            Assert.Equal(queries, op.Rounding.HubBatchQueries);
            Assert.Equal(made, op.Rounding.ExactPairTests);
        }

        // two fans sharing the edge of their centres (both hubs of the Apply): a triangle at both answers its own query, one at the
        // batch hub alone is batched; the counters of the batch start at 0 with every Apply
        [Fact]
        public void ATriangleAtTwoHubs_QueriesAlone_AndTheCountersStartAtZero()
        {
            int h1, h2;
            int[] top;
            DMesh3 m = TwoFans(out h1, out h2, out top);
            var r = new MeshRoundingRepair(m);
            r.HubBatchQueries = r.HubBatchEvaluations = r.HubBatchSkippedStar = r.HubBatchTwoHubQueries = 5;
            r.Apply();
            Assert.Equal(0, r.HubBatchEvaluations);
            Assert.Equal(0, r.HubBatchQueries);
            Assert.Equal(0, r.HubBatchSkippedStar);
            Assert.Equal(0, r.HubBatchTwoHubQueries);
            Assert.True(r.IsHubOfThisApplyForTests(h1) && r.IsHubOfThisApplyForTests(h2));
            Assert.False(r.BatchQueryForTests(new Index3i(h1, h2, top[0]), h1));
            Assert.Equal(1, r.HubBatchTwoHubQueries);
            Assert.True(r.BatchQueryForTests(new Index3i(h1, top[3], top[2]), h1));
            Assert.False(r.BatchQueryForTests(new Index3i(h2, top[3], top[2]), h1));
            Assert.Equal(1, r.HubBatchTwoHubQueries);
        }

        // two fans sharing the edge of their centres h1, h2 (both hubs of the Apply), with their rims on one arc
        internal static DMesh3 TwoFansForTests(out int h1, out int h2, out int[] top) => TwoFans(out h1, out h2, out top);

        static DMesh3 TwoFans(out int h1, out int h2, out int[] top)
        {
            var m = new DMesh3();
            h1 = m.AppendVertex(new Vector3d(-1, 0, 0));
            h2 = m.AppendVertex(new Vector3d(1, 0, 0));
            top = new int[71];
            for (int k = 0; k <= 70; ++k)
                top[k] = m.AppendVertex(new Vector3d(-1 + 2 * Math.Cos(Math.PI * (k + 0.5) / 71.0), 2 * Math.Sin(Math.PI * (k + 0.5) / 71.0), 0));
            for (int k = 0; k < 70; ++k) {
                m.AppendTriangle(h1, top[k + 1], top[k]);
                m.AppendTriangle(h2, top[k], top[k + 1]);
            }
            m.AppendTriangle(h1, h2, top[0]);
            return m;
        }

        // the two fans repaired with the batch and without it: the same mesh and counts. The repair contracts a centre there, so
        // a batch at a hub the edit moves would give a wrong count (review of #2412, optional a: the moved-hub condition by
        // behaviour; without it the batched run enumerates 2298999 neighbours, not 2218539). Both runs unchecked (#2488: the
        // batch never fires here with the condition, so the check had nothing of the batch to compare; checked, the run took
        // 18 s, still 6 s with the witness check once per added triangle)
        [Fact]
        public void TwoFans_TheBatchIsTheRunWithoutIt()
        {
            int h1, h2;
            int[] top;
            var runs = new List<MeshRoundingRepair>();
            var meshes = new List<DMesh3>();
            foreach (bool batch in new[] { false, true }) {
                DMesh3 m = TwoFans(out h1, out h2, out top);
                var r = new MeshRoundingRepair(m);
                MeshRoundingRepair.NoHubBatchOnThisThread = batch == false;
                try {
                    r.Apply();
                } finally {
                    MeshRoundingRepair.NoHubBatchOnThisThread = false;
                }
                runs.Add(r);
                meshes.Add(m);
            }
            Assert.True(runs[0].Evaluations > 0);
            Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(meshes[0]), MeshRoundingRepairPartnerListsTests.Hash(meshes[1]));
            Assert.Equal(runs[0].Evaluations, runs[1].Evaluations);
            Assert.Equal(runs[0].ExactPairTests, runs[1].ExactPairTests);
            Assert.Equal(runs[0].EnumeratedNeighbours, runs[1].EnumeratedNeighbours);
            Assert.Equal(runs[0].PairTests, runs[1].PairTests);
        }

        // ---- constructed stars, checked (HubBatchCheckForTests: every batched query against near and the star filter) ----

        static Vector3d Ring(double degrees, double z = 0) => new Vector3d(Math.Cos(degrees * Math.PI / 180), Math.Sin(degrees * Math.PI / 180), z);

        // a hub at the origin with 80 flat wedges in z = 0 and, if fins, 8 fins whose upper corner lies on the z axis and 8 fins
        // that span 80 degrees of azimuth (wide ranges around the hub: listed with every query); returns the mesh and the hub
        static DMesh3 Star(bool fins, out int hub)
        {
            var m = new DMesh3();
            hub = m.AppendVertex(Vector3d.Zero);
            var rim = new int[80];
            for (int k = 0; k < 80; ++k)
                rim[k] = m.AppendVertex(Ring(4.5 * k));
            for (int k = 0; k < 80; ++k)
                m.AppendTriangle(hub, rim[k], rim[(k + 1) % 80]);
            if (fins) {
                // (own vertices per fin: an edge at three triangles is refused by AppendTriangle)
                for (int k = 0; k < 8; ++k) {
                    int t = m.AppendTriangle(hub, m.AppendVertex(Ring(45 * k + 10, 0.2)), m.AppendVertex(new Vector3d(0, 0, 1)));
                    Assert.True(t >= 0);
                }
                // (and 8 fins over 80 degrees of azimuth each, raised: a range far wider than 8 times the median, which the
                // window around a query does not reach; only the list of wide ranges holds them)
                for (int k = 0; k < 8; ++k) {
                    int t = m.AppendTriangle(hub, m.AppendVertex(Ring(45 * k + 22.5, 0.2)), m.AppendVertex(Ring(45 * k + 102.5, 0.5)));
                    Assert.True(t >= 0);
                }
            }
            return m;
        }

        // 70 added wedges at the hub, slightly above the plane (each crosses the fins near it), plus extra ones
        static void Added(int hub, List<Index3i> tris, List<Triangle3d> T, int firstId)
        {
            int id = firstId;
            for (int k = 0; k < 70; ++k) {
                tris.Add(new Index3i(hub, id, id + 1));
                T.Add(new Triangle3d(Vector3d.Zero, Ring(5.1 * k + 1, 0.01), Ring(5.1 * k + 4, 0.01)));
                id += 2;
            }
        }

        [Fact]
        public void ConstructedStar_WideStarTriangles_AreListed()
        {
            int hub;
            DMesh3 m = Star(fins: true, out hub);
            var r = new MeshRoundingRepair(m);
            var tris = new List<Index3i>();
            var T = new List<Triangle3d>();
            Added(hub, tris, T, m.MaxVertexID + 10);
            Assert.Equal(70, r.HubBatchCheckForTests(tris, T.ToArray()));
            Assert.True(r.HubBatchSkippedStar > 0);
        }

        // an added triangle whose range is wide (its far corner on the axis): it lists the whole star
        [Fact]
        public void ConstructedStar_AWideAddedTriangle_ListsTheWholeStar()
        {
            int hub;
            DMesh3 m = Star(fins: false, out hub);
            var r = new MeshRoundingRepair(m);
            var tris = new List<Index3i>();
            var T = new List<Triangle3d>();
            Added(hub, tris, T, m.MaxVertexID + 10);
            tris.Add(new Index3i(hub, m.MaxVertexID + 500, m.MaxVertexID + 501));
            T.Add(new Triangle3d(Vector3d.Zero, Ring(40, 0.01), new Vector3d(0, 0, 1)));
            Assert.Equal(71, r.HubBatchCheckForTests(tris, T.ToArray()));
        }

        // a hub of the Apply that has fewer than HubDegree edges now (the star filter does not take its star): no batch
        [Fact]
        public void ConstructedStar_AHubBelowTheDegreeNow_IsNotBatched()
        {
            int hub;
            DMesh3 m = Star(fins: false, out hub);
            var r = new MeshRoundingRepair(m);
            var tris = new List<Index3i>();
            var T = new List<Triangle3d>();
            Added(hub, tris, T, m.MaxVertexID + 10);
            Assert.Equal(70, r.HubBatchCheckForTests(tris, T.ToArray()));
            // 20 wedges gone: 60 triangles and 61 edges at the hub, below 64; the hubs stay those of the first call
            for (int k = 0; k < 20; ++k)
                m.RemoveTriangle(k, false, false);
            Assert.True(m.GetVtxEdgeCount(hub) < MeshRepairMetrics.HubDegree);
            Assert.True(r.IsHubOfThisApplyForTests(hub));
            Assert.Equal(0, r.HubBatchCheckForTests(tris, T.ToArray(), hubsFromMesh: false));
        }
    }
}
