using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Cluster repair in MeshRobustRepair.apply_checked_whole (#1930) runs inside its own "clusters" phase in PhaseMilliseconds
    /// (ms_clusters) instead of being folded into "rest" (ms_rest), while keeping results bit-identical.
    /// </summary>
    public class MeshRobustRepairClusterPhaseTests
    {
        readonly ITestOutputHelper o;
        public MeshRobustRepairClusterPhaseTests(ITestOutputHelper output) { o = output; }

        static MeshRobustRepair PlateRr(DMesh3 m) =>
            new MeshRobustRepair(m) { ExactResolve = false, SolidifyResolution = 16 };

        static string HashMesh(DMesh3 mesh)
        {
            var compacted = new DMesh3(mesh, true);
            using (var sha = SHA256.Create()) {
                var bytes = new List<byte>(compacted.VertexCount * 24 + compacted.TriangleCount * 12);
                foreach (int vid in compacted.VertexIndices()) {
                    Vector3d v = compacted.GetVertex(vid);
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.x)));
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.y)));
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.z)));
                }
                foreach (int tid in compacted.TriangleIndices()) {
                    Index3i t = compacted.GetTriangle(tid);
                    bytes.AddRange(BitConverter.GetBytes(t.a));
                    bytes.AddRange(BitConverter.GetBytes(t.b));
                    bytes.AddRange(BitConverter.GetBytes(t.c));
                }
                return BitConverter.ToString(sha.ComputeHash(bytes.ToArray())).Replace("-", "");
            }
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshRobustRepairClusterPhaseTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshRobustRepairClusterPhaseTests
            {
                readonly ITestOutputHelper o;
                public MeshRobustRepairClusterPhaseTests(ITestOutputHelper o) { this.o = o; }

                [Fact]
                public void ClusterRepair_RecordsClustersPhase_AndPhasesAddUp()
                {
                    DMesh3 scene = MeshRobustRepairFarPartSolidifyTests.PlateScene(2);
                    var rr = PlateRr(new DMesh3(scene));
                    var sw = Stopwatch.StartNew();
                    bool ok = rr.Apply();
                    long total = sw.ElapsedMilliseconds;

                    var ph = rr.PhaseMilliseconds;
                    string keys = string.Join(", ", ph.Keys);
                    o.WriteLine($"ok={ok} clusters={rr.ClusterCount} hash={HashMesh(rr.Mesh)} phases=[{keys}]");
                    Assert.True(ok, rr.ResultReason);
                    Assert.Equal("", rr.ResultReason);
                    ResultChecks.AssertClosed(rr.Mesh);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh));
                    Assert.Equal(2, rr.ClusterCount);
                    Assert.True(ph.TryGetValue("clusters", out long clustersMs), $"clusters missing: {keys}");
                    Assert.True(clustersMs >= 0, $"clusters={clustersMs}");
                    MeshRobustRepairFinalPhasesTests.AssertPhasesAddUp(rr, total, () => PlateRr(new DMesh3(scene)));

                    var second = PlateRr(new DMesh3(scene));
                    Assert.True(second.Apply());
                    Assert.True(second.PhaseMilliseconds.ContainsKey("clusters"));
                    Assert.Equal("", Invariance.Difference(rr.Mesh, second.Mesh));
                    Assert.Equal("070778D57DD817BB5BF990C7480880425246CDF542B38C19598077A4F980FDF9", HashMesh(rr.Mesh));
                }

                [Fact]
                public void ClusterRepair_StoppedEarly_StillRecordsClustersPhase()
                {
                    var rr = PlateRr(MeshRobustRepairFarPartSolidifyTests.PlateScene(2));
                    rr.MaxClusterCountedWorkForTests = 1;
                    var sw = Stopwatch.StartNew();
                    bool ok = rr.Apply();
                    long total = sw.ElapsedMilliseconds;

                    var ph = rr.PhaseMilliseconds;
                    string keys = string.Join(", ", ph.Keys);
                    Assert.False(ok);
                    Assert.Equal(MeshRobustRepair.ClusterStops.WorkCap, rr.ClusterStop);
                    Assert.Equal(0, rr.ClusterCount);
                    Assert.True(ph.TryGetValue("clusters", out long clustersMs), $"clusters missing: {keys}");
                    Assert.True(clustersMs >= 0, $"clusters={clustersMs}");
                    MeshRobustRepairFinalPhasesTests.AssertPhasesAddUp(rr, total, () => {
                        var again = PlateRr(MeshRobustRepairFarPartSolidifyTests.PlateScene(2));
                        again.MaxClusterCountedWorkForTests = 1;
                        return again;
                    });
                }
            }
        }

        [Fact]
        public void NoClusterRepair_OmitsClustersPhase_AndReuseClearsIt()
        {
            DMesh3 scene = MeshRobustRepairFarPartSolidifyTests.PlateScene(2);
            var rr = PlateRr(new DMesh3(scene));
            Assert.True(rr.Apply());
            Assert.True(rr.PhaseMilliseconds.ContainsKey("clusters"));

            rr.Mesh = new DMesh3(scene);
            rr.NoClusterRepair = true;
            rr.Apply();
            Assert.False(rr.PhaseMilliseconds.ContainsKey("clusters"));

            rr.NoClusterRepair = false;
            rr.Mesh = MeshRobustRepairFarPartSolidifyTests.PlatePart(100, Vector3d.Zero);
            Assert.True(rr.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh));
            Assert.Equal(0, rr.ClusterCount);
            Assert.False(rr.PhaseMilliseconds.ContainsKey("clusters"));
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // the scene and the reference run (frame identity) once for all rows (#1928: one test ran the reference and every frame, 9 s alone; a row is about 1 s)
        static readonly Lazy<(DMesh3 scene, MeshRobustRepair reference)> Reference = new Lazy<(DMesh3, MeshRobustRepair)>(() => {
            DMesh3 scene = MeshRobustRepairFarPartSolidifyTests.SphereAndCube(150);
            var refRr = new MeshRobustRepair(new DMesh3(scene)) { RepairF = x => new DMesh3(x), ExactResolve = false };
            Assert.True(refRr.Apply());
            Assert.Equal(2, refRr.ClusterCount);
            Assert.True(refRr.PhaseMilliseconds.ContainsKey("clusters"));
            return (scene, refRr);
        });

        [Theory, MemberData(nameof(Frames))]
        public void ClusterRepair_SimilarityInvariance_RecordsClustersPhase(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            var (scene, refRr) = Reference.Value;
            var rr = new MeshRobustRepair(Invariance.Transformed(scene, sim)) { RepairF = x => new DMesh3(x), ExactResolve = false };
            bool ok = rr.Apply();
            Assert.True(ok, $"{sim.Name}: {rr.ResultReason}");
            Assert.Equal(2, rr.ClusterCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh));
            Assert.True(rr.PhaseMilliseconds.ContainsKey("clusters"), sim.Name);
            if (sim.IsExact)
                Assert.Equal("", Invariance.Difference(refRr.Mesh, Invariance.MappedBack(rr.Mesh, sim)));
        }
    }
}
