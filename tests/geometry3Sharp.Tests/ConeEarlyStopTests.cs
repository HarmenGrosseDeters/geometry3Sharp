using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ConeFlattening.EarlyStopCones and UVAtlasGenerator.ConeEarlyStop: the cone attempt of Auto is abandoned at 12 cones when the largest
    /// log scale factor is still above 6 * MaxConeScaleFactor. The meshes are generated (no trigonometry: the same bits on every runtime).
    /// </summary>
    public class ConeEarlyStopTests
    {
        // a ball with six long thin spikes along the axes: a surface that needs many cones
        class Spiky : ImplicitFunction3d
        {
            public double Value(ref Vector3d p)
            {
                double best = p.Length - 0.8;
                foreach (Vector3d dir in new[] { Vector3d.AxisX, -Vector3d.AxisX, Vector3d.AxisY, -Vector3d.AxisY, Vector3d.AxisZ, -Vector3d.AxisZ }) {
                    double t = Math.Max(0, Math.Min(2.4, p.Dot(dir)));
                    double d = (p - t * dir).Length - (0.22 - 0.07 * t);
                    if (d < best) best = d;
                }
                return best;
            }
        }

        internal static DMesh3 SpikyBall(double cell = 0.2)
        {
            var mc = new MarchingCubes() {
                Implicit = new Spiky(), IsoValue = 0, CubeSize = cell, ParallelCompute = false,
                Bounds = new AxisAlignedBox3d(new Vector3d(-3, -3, -3), new Vector3d(3, 3, 3))
            };
            mc.Generate();
            return mc.Mesh;
        }

        static ulong Hash(UVAtlasGenerator g)
        {
            ulong h = 14695981039346656037UL;
            foreach (Vector2d uv in g.UV) {
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(uv.x)) * 1099511628211UL;
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(uv.y)) * 1099511628211UL;
            }
            foreach (int c in g.TriangleChart) h = (h ^ (ulong)(uint)c) * 1099511628211UL;
            return h;
        }

        [Fact]
        public void ConeFlattening_StopsAtTheGivenCount_WhenTheScaleFactorIsStillLarge()
        {
            DMesh3 mesh = SpikyBall();
            var full = new ConeFlattening(mesh);
            full.Compute();
            Assert.False(full.EarlyStopped);
            Assert.True(full.PlacementTrace.Count > 12);
            Assert.True(full.PlacementTrace[11].Value > 1.2, "test mesh: the factor at 12 cones is " + full.PlacementTrace[11].Value);

            var early = new ConeFlattening(mesh) { EarlyStopCones = 12 };
            ParameterizationResult r = early.Compute();
            Assert.True(early.EarlyStopped);
            Assert.False(r.Succeeded);
            Assert.Equal(ParameterizationStatus.InvalidConstraints, r.Status);
            Assert.Equal(12, early.PlacementTrace.Count);
            Assert.Equal(12, early.PlacementTrace.Last().Key);
            // the same solves as without the stop
            for (int i = 0; i < 12; ++i) Assert.Equal(full.PlacementTrace[i], early.PlacementTrace[i]);
            // a second Compute on the same instance gives the same
            early.Compute();
            Assert.True(early.EarlyStopped);
            Assert.Equal(12, early.PlacementTrace.Count);
            // the flag belongs to the last Compute: with the stop off it is cleared
            early.EarlyStopCones = 0;
            early.Compute();
            Assert.False(early.EarlyStopped);
            Assert.True(early.PlacementTrace.Count > 12);
        }

        [Fact]
        public void ConeFlattening_DoesNotStop_WhenTheFactorIsBelowTheBound_OrConesAreGiven_OrOff()
        {
            // a sphere is at about 0.56 after 12 cones: below 6 * 0.2
            var sphere = new ConeFlattening(UVAtlasTests.Sphere(8)) { EarlyStopCones = 12 };
            Assert.True(sphere.Compute().Succeeded);
            Assert.False(sphere.EarlyStopped);
            // a larger bound: not reached
            var loose = new ConeFlattening(SpikyBall()) { EarlyStopCones = 12, EarlyStopFactor = 1e6 };
            loose.Compute();
            Assert.False(loose.EarlyStopped);
            // MaxCones not above the stop count: the loop ends at MaxCones as before
            var capped = new ConeFlattening(SpikyBall()) { EarlyStopCones = 12, MaxCones = 12 };
            capped.Compute();
            Assert.False(capped.EarlyStopped);
        }

        [Fact]
        public void ConeFlattening_NeverStops_WhenTheConesAreGiven()
        {
            DMesh3 mesh = SpikyBall();
            // twelve given cones and a bound every factor exceeds: only the automatic placement may stop
            var given = new ConeFlattening(mesh) { Cones = Enumerable.Range(0, 12).Where(v => mesh.IsVertex(v)).Take(12).ToArray(), EarlyStopCones = 12, EarlyStopFactor = 0 };
            Assert.Equal(12, given.Cones.Count);
            given.Compute();
            Assert.False(given.EarlyStopped);
            Assert.NotEqual("cone placement stopped early", (given.Result.Error ?? "").Split(':')[0]);
        }

        [Fact]
        public void Atlas_Auto_GivesTheSameAtlas_WithAndWithoutTheEarlyStop_WhenTheConeAttemptIsDiscarded()
        {
            DMesh3 mesh = SpikyBall();
            var off = new UVAtlasGenerator(mesh) { ConeEarlyStop = false };
            var on = new UVAtlasGenerator(mesh);
            Assert.True(on.ConeEarlyStop);
            off.Compute();
            on.Compute();
            var aOff = Assert.Single(off.ConeAttempts);
            var aOn = Assert.Single(on.ConeAttempts);
            Assert.False(aOff.Accepted);
            Assert.False(aOff.StoppedEarly);
            Assert.True(aOn.StoppedEarly);
            Assert.False(aOn.Accepted);
            Assert.Equal(12, aOn.Trace.Count);
            Assert.True(aOff.Trace.Count > 12);
            Assert.Equal(off.Status, on.Status);
            Assert.Equal(off.ChartCount, on.ChartCount);
            Assert.Equal(Hash(off), Hash(on));
            // the final atlas is valid
            Assert.Equal(0, on.Overlap.OverlappingPairs);
            Assert.Equal(0, on.Overlap.InvertedTriangles);
            // reuse: compute again on the same instance
            on.Compute();
            Assert.Equal(Hash(off), Hash(on));
        }

        [Fact]
        public void Atlas_AcceptedConeAttempts_AreNotStopped_AndExplicitConesIgnoreTheStop()
        {
            DMesh3 sphere = UVAtlasTests.Sphere(8);
            var auto = new UVAtlasGenerator(sphere);
            auto.Compute();
            var a = Assert.Single(auto.ConeAttempts);
            Assert.True(a.Accepted);
            Assert.False(a.StoppedEarly);
            // Method = Cones asks for cones: no early stop, the attempt runs to its end
            var cones = new UVAtlasGenerator(SpikyBall()) { Method = UVAtlasGenerator.Methods.Cones };
            cones.Compute();
            Assert.False(Assert.Single(cones.ConeAttempts).StoppedEarly);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void EarlyStop_Decision_IsTheSameUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 mesh = SpikyBall(0.3);
            DMesh3 moved = new DMesh3(mesh);
            foreach (int vid in moved.VertexIndices()) moved.SetVertex(vid, s.Apply(mesh.GetVertex(vid)));
            var g0 = new UVAtlasGenerator(mesh);
            var g1 = new UVAtlasGenerator(moved);
            g0.Compute(); g1.Compute();
            Assert.Equal(g0.ConeAttempts[0].StoppedEarly, g1.ConeAttempts[0].StoppedEarly);
            Assert.True(g0.ConeAttempts[0].StoppedEarly);
            if (s.IsExact) {
                // 2^k scales: the same trace bit for bit and the same atlas
                Assert.Equal(g0.ConeAttempts[0].Trace, g1.ConeAttempts[0].Trace);
                Assert.Equal(Hash(g0), Hash(g1));
            }
        }
    }
}
