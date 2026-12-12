using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The wrap of a cluster of the per-cluster repair (#1930) stops once its result must be above the counted work that is left
    /// (MeshRobustRepair.MaxClusterCountedWork): its Steiner points are capped at left / 18 (at least 1.8 result triangles per point, 10 units each), so
    /// a wrap that would be discarded by the bound is not run to the end and simplified first (#2427: 59323, 91 of 124 s)
    /// </summary>
    public class MeshRobustRepairClusterWrapCapTests
    {
        readonly ITestOutputHelper o;
        public MeshRobustRepairClusterWrapCapTests(ITestOutputHelper o) { this.o = o; }

        // an open plate (half thickness 0.01) whose wrap (alpha = diagonal / 30) reaches an open cube above it, and an open cube far away: 3 clusters,
        // the first (the plate) is repaired by the wrap and the attempt stops there as Overlap (ClustersThatWouldOverlap_StopThere_WholeOutcomeKept)
        static DMesh3 Scene()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 0.01)), NoSharedVertices = false }.Generate().MakeDMesh();
            m.RemoveTriangle(3, true, false);
            DMesh3 small = MeshRobustRepairCoarseWrapGuardTests.Box(new Vector3d(0, 0, 0.01 + 0.005 + 0.004), 0.004);
            small.RemoveTriangle(3, true, false);
            MeshEditor.Append(m, small);
            DMesh3 far = MeshRobustRepairCoarseWrapGuardTests.Box(new Vector3d(150, 0, 0), 0.5);
            far.RemoveTriangle(3, true, false);
            MeshEditor.Append(m, far);
            return m;
        }

        static MeshRobustRepair Repair(DMesh3 scene, long bound = MeshRobustRepair.MaxClusterCountedWork)
        {
            var r = new MeshRobustRepair(scene) { RepairF = x => new DMesh3(x), ExactResolve = false, SolidifyResolution = 16,
                WrapRelativeAlpha = 30, WrapRelativeOffset = 30 };
            r.MaxClusterCountedWorkForTests = bound;
            return r;
        }

        // the first cluster's wrap on the whole bound: its Steiner points, the solidify's nodes (which the cap subtracts), the raw result
        static (long points, long nodes, long tris, long counted, MeshRobustRepair.ClusterStops stop) Reference(DMesh3 scene)
        {
            var r = Repair(scene);
            long points = 0, nodes = 0, tris = 0, counted = 0;
            r.ClusterInstanceTestHook = c => {
                if (counted != 0) return;
                points = c.AlphaWrap.Counts["steiner_points"];
                nodes = c.Solidify != null ? c.Solidify.WindingNodes : 0;
                tris = c.AlphaWrap.Result.TriangleCount;
                counted = c.counted_work();
            };
            r.Apply();
            return (points, nodes, tris, counted, r.ClusterStop);
        }

        static readonly Lazy<(long points, long nodes, long tris, long counted, MeshRobustRepair.ClusterStops stop)> Ref =
            new Lazy<(long, long, long, long, MeshRobustRepair.ClusterStops)>(() => Reference(Scene()));

        [Fact]
        public void Reference_TheWrapIsTheFirstClusterAndAboutTwoTrianglesPerPoint()
        {
            var r = Ref.Value;
            o.WriteLine($"points={r.points} nodes={r.nodes} tris={r.tris} counted={r.counted} stop={r.stop}");
            // pinned from master (f4f1b1f, before the cap; recorded there with the same scene and settings): the wrap of the plate cluster
            // under the whole bound, and the 50 triangles of its simplified result (checked in BoundAtTheNeededPoints)
            Assert.Equal((52L, 686L, 100L, 1186L), (r.points, r.nodes, r.tris, r.counted));
            Assert.Equal(MeshRobustRepair.ClusterStops.Overlap, r.stop);
            Assert.True(r.points > 40, "points " + r.points);
            // the ratio the cap is built on: the counted work of the wrap is at most 18 units per point plus the nodes
            Assert.True(r.tris <= 2 * r.points && r.tris > 1.8 * r.points, $"tris {r.tris} points {r.points}");
            Assert.True(r.counted <= r.nodes + 18 * r.points);
            // the cap is conservative: at 18 units per point a wrap whose raw result fits the budget is never stopped
            Assert.True(18 * r.points <= 10 * r.tris);
        }

        // the bound at which the first cluster's wrap has exactly the points it needs left: it completes
        static long BoundAtThePoints(long points, long nodes) { return nodes + 18 * points; }

        [Fact]
        public void BoundAtTheNeededPoints_WrapCompletes_ResultAsWithoutTheCap()
        {
            var r = Ref.Value;
            long bound = BoundAtThePoints(r.points, r.nodes);
            var rr = Repair(Scene(), bound);
            bool wrapStopped = false;
            rr.ClusterInstanceTestHook = c => { wrapStopped |= c.WrapWorkStopped; };
            Assert.False(rr.Apply());
            Assert.False(wrapStopped);
            // the same stop and result as with the whole bound
            Assert.Equal(r.stop, rr.ClusterStop);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, rr.Clusters[0].ResultPath);
            Assert.True(rr.Clusters[0].Repaired);
            Assert.Equal(r.counted, rr.ClusterCountedWork);
            // the result mesh of the cluster is the one of the run under the whole bound
            var whole = Repair(Scene());
            DMesh3 wholeFirst = null, cappedFirst = null;
            whole.ClusterInstanceTestHook = c => { wholeFirst = wholeFirst ?? new DMesh3(c.Mesh); };
            whole.Apply();
            var capped = Repair(Scene(), bound);
            capped.ClusterInstanceTestHook = c => { cappedFirst = cappedFirst ?? new DMesh3(c.Mesh); };
            capped.Apply();
            Assert.Equal("", Invariance.Difference(wholeFirst, cappedFirst));
            // (pinned from master: the simplified wrap of the cluster)
            Assert.Equal(50, wholeFirst.TriangleCount);
        }

        [Fact]
        public void BoundOnePointBelowTheNeeded_WrapStops_WorkCap_WholeOutcomeKept()
        {
            var r = Ref.Value;
            long bound = BoundAtThePoints(r.points, r.nodes) - 18;
            var rr = Repair(Scene(), bound);
            MeshRobustRepair first = null;
            rr.ClusterInstanceTestHook = c => { if (first == null) first = c; };
            Assert.False(rr.Apply());
            Assert.Equal(MeshRobustRepair.ClusterStops.WorkCap, rr.ClusterStop);
            Assert.Single(rr.Clusters);
            Assert.False(rr.Clusters[0].Repaired);
            Assert.Equal(0, rr.ClusterCount);
            Assert.True(first.WrapWorkStopped);
            Assert.Equal(MeshRobustRepair.WrapWorkCap, first.WrapReason);
            // stopped at the cap: the points are the cap, the result was not simplified or improved
            Assert.Equal(r.points - 1, first.AlphaWrap.Counts["steiner_points"]);
            Assert.False(first.AlphaWrapSimplified);
            Assert.False(first.PhaseMilliseconds.ContainsKey("wrap.simplify"));
            // the outcome of the whole stays: as without the per-cluster repair
            var without = Repair(Scene(), bound);
            without.NoClusterRepair = true;
            without.Apply();
            Assert.Equal(without.ResultReason, rr.ResultReason);
            Assert.Equal("", Invariance.Difference(without.Mesh, rr.Mesh));
        }

        [Fact]
        public void BoundOneUnitBelowTheNeeded_WrapStops()
        {
            // (integer division: left = 18 * points - 1 gives points - 1)
            var r = Ref.Value;
            var rr = Repair(Scene(), BoundAtThePoints(r.points, r.nodes) - 1);
            rr.Apply();
            Assert.Equal(MeshRobustRepair.ClusterStops.WorkCap, rr.ClusterStop);
            Assert.Single(rr.Clusters);
        }

        [Fact]
        public void TheNodesOfTheSolidify_AreSubtractedFromTheBound()
        {
            // the bound at which the points alone fit but the points and the nodes do not: the wrap stops (a cap that ignores the nodes lets it run)
            var r = Ref.Value;
            Assert.True(r.nodes >= 18, "nodes " + r.nodes);
            var rr = Repair(Scene(), 18 * r.points + r.nodes - 18);
            rr.Apply();
            Assert.Equal(MeshRobustRepair.ClusterStops.WorkCap, rr.ClusterStop);
            Assert.Single(rr.Clusters);
        }

        [Fact]
        public void BoundTooSmallForTheWrapAtAll_Stops_NoRun()
        {
            var rr = Repair(Scene(), 1);
            bool stopped = false;
            rr.ClusterInstanceTestHook = c => { stopped |= c.WrapWorkStopped; };
            Assert.False(rr.Apply());
            Assert.Equal(MeshRobustRepair.ClusterStops.WorkCap, rr.ClusterStop);
            Assert.True(stopped);
        }

        // the same scene with the far cube first: it is repaired before the plate, and what it counts is no longer there for the plate's wrap
        static DMesh3 FarCubeFirstScene()
        {
            DMesh3 m = MeshRobustRepairCoarseWrapGuardTests.Box(new Vector3d(150, 0, 0), 0.5);
            m.RemoveTriangle(3, true, false);
            MeshEditor.Append(m, Scene());
            return m;
        }

        [Fact]
        public void TheCapIsWhatIsLeftAfterTheEarlierClusters()
        {
            // the plate's wrap is the second cluster here: its cap is the bound minus what the far cube counted. With the bound at the cube's work
            // plus the plate's need it completes (Overlap, as it does for the plate first), one point less (18 units) it stops
            var reference = Repair(FarCubeFirstScene());
            long before = 0, points = 0, nodes = 0;
            var order = new List<string>();
            reference.ClusterInstanceTestHook = c => {
                order.Add(c.UsedAlphaWrap ? "wrap" : "other");
                if (c.AlphaWrap != null && points == 0) {
                    points = c.AlphaWrap.Counts["steiner_points"];
                    nodes = c.Solidify != null ? c.Solidify.WindingNodes : 0;
                }
                else if (points == 0) before += c.counted_work();
            };
            reference.Apply();
            o.WriteLine($"order={string.Join(",", order)} before={before} points={points} nodes={nodes} stop={reference.ClusterStop}");
            Assert.True(before > 0 && points > 0);
            Assert.Equal("other", order[0]);
            var done = Repair(FarCubeFirstScene(), before + BoundAtThePoints(points, nodes));
            done.Apply();
            Assert.Equal(reference.ClusterStop, done.ClusterStop);
            Assert.Equal(reference.ClusterCountedWork, done.ClusterCountedWork);
            var stopped = Repair(FarCubeFirstScene(), before + BoundAtThePoints(points, nodes) - 18);
            stopped.Apply();
            Assert.Equal(MeshRobustRepair.ClusterStops.WorkCap, stopped.ClusterStop);
            Assert.Equal(2, stopped.Clusters.Count);
            Assert.True(stopped.Clusters[0].Repaired);
            Assert.False(stopped.Clusters[1].Repaired);
        }

        [Fact]
        public void WithoutTheBound_AWrapIsNotCapped()
        {
            // an Apply() on its own has no bound: the wrap of a scene that is not split runs as before
            var rr = new MeshRobustRepair(MeshRobustRepairCoarseWrapGuardTests.Box(Vector3d.Zero, 0.5)) { RepairF = x => new DMesh3(x), ExactResolve = false };
            rr.Apply();
            Assert.False(rr.WrapWorkStopped);
        }

        [Fact]
        public void TheWrapsOwnPointLimit_IsNotAWorkStop()
        {
            // a wrap that ends at MaxSteinerPoints with no bound (the default limit lowered by the test hook) is accepted as before: PointLimitReached
            // is a work stop only where the cap of the bound was the one that applied
            var plate = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 0.01)), NoSharedVertices = false }.Generate().MakeDMesh();
            plate.RemoveTriangle(3, true, false);
            var rr = Repair(plate);
            rr.MaxWrapSteinerPointsForTests = 20;
            rr.Apply();
            Assert.NotNull(rr.AlphaWrap);
            Assert.Equal(MeshAlphaWrap.WrapStatus.PointLimitReached, rr.AlphaWrap.Status);
            Assert.False(rr.WrapWorkStopped);
            Assert.NotEqual(MeshRobustRepair.WrapWorkCap, rr.WrapReason);
        }

        public static IEnumerable<object[]> ExactSimilarities() => Similarity.All().Where(x => x.IsExact).Select(x => new object[] { x.Name });

        [Theory]
        [MemberData(nameof(ExactSimilarities))]
        public void Stop_InvariantAt2PowKScales(string similarity)
        {
            var r = Ref.Value;
            Similarity s = Similarity.ByName(similarity);
            foreach (long bound in new[] { BoundAtThePoints(r.points, r.nodes), BoundAtThePoints(r.points, r.nodes) - 18 }) {
                var a = Repair(Scene(), bound);
                a.Apply();
                var b = Repair(Invariance.Transformed(Scene(), s), bound);
                b.Apply();
                Assert.Equal(a.ClusterStop, b.ClusterStop);
                Assert.Equal(a.ClusterCountedWork, b.ClusterCountedWork);
                Assert.Equal(a.Clusters.Count, b.Clusters.Count);
            }
        }

        [Fact]
        public void Reuse_TwiceOnOneInstance_SameStop()
        {
            var r = Ref.Value;
            var rr = Repair(Scene(), BoundAtThePoints(r.points, r.nodes) - 18);
            rr.Apply();
            var stop = rr.ClusterStop;
            long counted = rr.ClusterCountedWork;
            rr.Mesh = Scene();
            rr.Apply();
            Assert.Equal(MeshRobustRepair.ClusterStops.WorkCap, stop);
            Assert.Equal(stop, rr.ClusterStop);
            Assert.Equal(counted, rr.ClusterCountedWork);
            Assert.Single(rr.Clusters);
        }
    }
}
