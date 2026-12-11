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
        public void BoringToTheFarFaceBreaksThroughAndLinesTheLastMetre()
        {
            var w = new TunnelWorld();
            Assert.False(w.BrokenThrough);
            int guard = 0;
            while (!w.BrokenThrough && guard++ < 70) Assert.True(w.Advance(false).Ok);
            Assert.True(w.BrokenThrough);
            Assert.Equal(64, w.Segments);
            Assert.Equal(TunnelWorld.SizeX, w.Progress);
            Assert.Equal(64, w.Rings.Count);                   // the rings cover the whole 32 m, also the last metre
            Assert.Equal(32.0, w.Rings[63].GetBounds().Max.x, 12);
            Assert.Equal(w.BoreArea * 32.0, w.BoreExcavated, 6);
            // open at both portals: the bore leaves the world at x = 0 and x = 32
            Assert.True(w.World.Chunks.Sum(c => Shapes.Volume(c)) < w.InitialVolume - w.BoreArea * 31.9);
            AssertAllSound(w);
        }

        [Fact]
        public void TheBreakthroughThresholdIsTheFarFace()
        {
            var w = new TunnelWorld();
            w.Segments = 63; Assert.False(w.BrokenThrough);
            w.Segments = 64; Assert.True(w.BrokenThrough);
        }

        [Fact]
        public void TheReportingLayerReportsWhatHappened()
        {
            var w = new TunnelWorld();
            // the soundness check decides the status of a dig
            w.SoundCheck = _ => false;
            TunnelOutcome bad = w.Advance(false);
            Assert.False(bad.Sound);
            Assert.Contains("not closed", bad.Status);
            w.SoundCheck = GameWorld.IsSound;
            // a cutter the Boolean refuses (one triangle, not a solid) is counted and reported, the world is unchanged
            var open = new DMesh3(); open.AppendVertex(new Vector3d(1, 8, 7)); open.AppendVertex(new Vector3d(2, 8, 7)); open.AppendVertex(new Vector3d(1, 9, 7)); open.AppendTriangle(0, 1, 2);
            string hash = Shapes.Hash(w.World.Chunks);
            TunnelOutcome f = w.Dig(open, false);
            Assert.False(f.Ok);
            Assert.Equal(1, w.Failed);
            Assert.NotEqual("ok", f.Status);
            Assert.Equal(hash, Shapes.Hash(w.World.Chunks));
            // the hash chain folds in the vertex bits of the touched chunks, in order
            var w2 = new TunnelWorld();
            Assert.Equal(14695981039346656037UL, w2.Chain);
            TunnelOutcome o = w2.Advance(false);
            ulong chain = 14695981039346656037UL;
            foreach (int idx in o.Touched)
                foreach (int vid in w2.World.Chunks[idx].VertexIndices()) {
                    Vector3d v = w2.World.Chunks[idx].GetVertex(vid);
                    for (int a = 0; a < 3; ++a) { chain ^= (ulong)BitConverter.DoubleToInt64Bits(v[a]); chain *= 1099511628211UL; }
                }
            Assert.Equal(chain, w2.Chain);
        }

        [Fact]
        public void SphereCentresSnapToTheGrid()
        {
            AxisAlignedBox3d b = TunnelWorld.SphereCutter(new Vector3d(2.03, 9.49, 7.01)).GetBounds();
            Vector3d c = (b.Min + b.Max) * 0.5;
            Assert.Equal(2.0, c.x, 3); Assert.Equal(9.5, c.y, 3); Assert.Equal(7.0, c.z, 3);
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
