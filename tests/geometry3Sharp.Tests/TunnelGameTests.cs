using System;
using System.Linq;
using G3Demos.Demos;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The road tunnel demo (demos/G3Demos/Demos/TunnelGame.cs, docs/design/CIVIL_CORRIDOR_DEMO.md step 2): the ridge, the bore's exact volumes, the lining. </summary>
    public class TunnelGameTests
    {
        static void AssertAllSound(TunnelWorld w)
        {
            foreach (DMesh3 c in w.World.Chunks) Assert.True(GameWorld.IsSound(c));
        }

        [Fact]
        public void TheRidgeHasTheAnalyticVolumeAndIsSound()
        {
            var w = new TunnelWorld();
            // box 32 x 16 x 12 minus two flank wedges of 18 m^2 each (z = y + 6 up to 12 over y 0..6) over 32 m
            Assert.Equal(32 * (16 * 12 - 2 * 18.0), w.InitialVolume, 6);
            AssertAllSound(w);
        }

        [Fact]
        public void TheBoreExcavatesExactlyItsPrismAcrossAChunkPlane()
        {
            var w = new TunnelWorld();
            for (int i = 0; i < 10; ++i) {                     // 5 m: crosses the chunk plane x = 4 (segment 8 ends exactly in it)
                TunnelOutcome o = w.Advance(true);
                Assert.True(o.Ok, o.Status);
                Assert.True(o.Sound);
                Assert.True(o.VerifyResidual < 1e-9, $"segment {i}: residual {o.VerifyResidual}");
                Assert.True(o.VerifiedVolume > 0.5, $"segment {i}: verified volume {o.VerifiedVolume}");
                Assert.Equal(Math.Abs(o.Removed - o.VerifiedVolume), o.VerifyResidual, 15);
            }
            Assert.Equal(5.0, w.Progress);
            Assert.Equal(w.BoreArea * 5.0, w.BoreExcavated, 8);
            Assert.Equal(w.InitialVolume - w.BoreArea * 5.0, w.TotalVolume(), 6);
            AssertAllSound(w);
        }

        [Fact]
        public void TheLiningFollowsOneMetreBehindTheFace()
        {
            var w = new TunnelWorld();
            for (int i = 0; i < 10; ++i) Assert.True(w.Advance(false).Ok);
            Assert.Equal(8, w.Rings.Count);                    // rings 0..7 cover x 0..4; the face is at 5
            double ringVolume = w.BoreArea * (1 - (TunnelWorld.LiningInner / TunnelWorld.Radius) * (TunnelWorld.LiningInner / TunnelWorld.Radius)) * TunnelWorld.SegStep;
            foreach (DMesh3 r in w.Rings) {
                MeshCheck chk = MeshCheck.Of(r, false);
                Assert.True(chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite);
                Assert.Equal(ringVolume, Shapes.Volume(r), 9);
            }
            Assert.Equal(4.0, w.Rings[7].GetBounds().Max.x, 12);
        }

        [Fact]
        public void ACrossPassageSphereIsAccountedFor()
        {
            var w = new TunnelWorld();
            Assert.True(w.Advance(false).Ok);
            double before = w.TotalVolume();
            TunnelOutcome s = w.DigSphere(new Vector3d(2, 9.5, 7), true);   // overlaps the bore's first metre: part of its volume is already open
            Assert.True(s.Ok, s.Status);
            Assert.True(s.VerifyResidual < 1e-9, $"residual {s.VerifyResidual}");
            Assert.True(s.Removed > 0.5, $"removed {s.Removed}");
            Assert.Equal(before - s.Removed, w.TotalVolume(), 8);
            AssertAllSound(w);
        }

        [Fact]
        public void TheBreakthroughIsAtTheFarFace()
        {
            var w = new TunnelWorld();
            Assert.False(w.BrokenThrough);
            w.Segments = 63; Assert.False(w.BrokenThrough);
            w.Segments = 64; Assert.True(w.BrokenThrough);
        }

        [Fact]
        public void TheScriptIsDeterministicAndSound()
        {
            string NoTime(string r) => System.Text.RegularExpressions.Regex.Replace(r, " median=\\d+", "");
            string a = TunnelScript.Run("{\"Advance\":6,\"Verify\":false}"), b = TunnelScript.Run("{\"Advance\":6,\"Verify\":false}");
            Assert.Equal(NoTime(a), NoTime(b));
            Assert.Contains("failed=0 unsound=0", a);
        }
    }
}
