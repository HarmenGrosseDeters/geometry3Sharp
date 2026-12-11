using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Replay by share code and the watertight STL export of the tunnel digger demo (demos/G3Demos/Demos/TunnelShare.cs). </summary>
    public class TunnelShareTests
    {
        static GameWorld Fresh() => new GameWorld(16, 16, 8, 4);

        [Fact]
        public void Code_FormatsAndParses_AndRejectsGarbage()
        {
            Assert.Equal("7-6", DigReplay.Format(7, 6));
            Assert.True(DigReplay.TryParse(" 7-6 ", out uint s, out int d)); Assert.Equal(7u, s); Assert.Equal(6, d);
            Assert.True(DigReplay.TryParse("0-0", out _, out _));
            Assert.True(DigReplay.TryParse("4294967295-" + DigReplay.MaxDigs, out _, out _));      // the longest code has 13 characters (the page field takes 13)
            Assert.Equal(13, DigReplay.Format(uint.MaxValue, DigReplay.MaxDigs).Length);
            Assert.True(DigReplay.TryParse("5-" + DigReplay.MaxDigs, out _, out _));
            foreach (string bad in new[] { null, "", "7", "7-", "-6", "7-6-1", "a-b", "7--6", "7-" + (DigReplay.MaxDigs + 1), "-7-6", "7-+6" })
                Assert.False(DigReplay.TryParse(bad, out _, out _), bad ?? "null");
        }

        [Fact]
        public void Steps_AreInsideTheWorld_OnTheGrid_AndSeedDependent()
        {
            var w = Fresh();
            var seen = new HashSet<string>();
            for (uint seed = 1; seed <= 3; ++seed)
                for (int i = 0; i < 20; ++i) {
                    DigReplay.Step(seed, i, w, out Brush b, out Vector3d p, out Vector3d dir);
                    Assert.InRange(p.x, 1, 15); Assert.InRange(p.y, 1, 15); Assert.InRange(p.z, 1, 7);
                    Assert.Equal(p.x, GameWorld.Snap(p.x)); Assert.Equal(p.y, GameWorld.Snap(p.y)); Assert.Equal(p.z, GameWorld.Snap(p.z));
                    Assert.Equal(1.0, dir.x + dir.y + dir.z);
                    seen.Add($"{b} {p.x} {p.y} {p.z}");
                    DigReplay.Step(seed, i, w, out Brush b2, out Vector3d p2, out _);
                    Assert.Equal(b, b2); Assert.Equal(p, p2);
                }
            Assert.True(seen.Count >= 55, "steps repeat: " + seen.Count);                       // 60 steps, almost all different
            Assert.Equal(3, Enum.GetValues(typeof(Brush)).Length);
            var brushes = new HashSet<Brush>();
            for (int i = 0; i < 30; ++i) { DigReplay.Step(9, i, w, out Brush b, out _, out _); brushes.Add(b); }
            Assert.Equal(3, brushes.Count);                                                      // every brush shows up
        }

        [Fact]
        public void Replay_IsDeterministic_AndDiffersBySeedAndLength()
        {
            string Hash(uint seed, int digs) { var w = Fresh(); Assert.Equal(0, DigReplay.Run(w, seed, digs)); Assert.Equal(digs, w.Digs); return w.WorldHash() + w.Chain.ToString("x"); }
            string a = Hash(7, 4);
            Assert.Equal(a, Hash(7, 4));
            Assert.NotEqual(a, Hash(8, 4));
            Assert.NotEqual(a, Hash(7, 5));
            Assert.Equal(Hash(7, 0), Hash(8, 0));                                                 // no digs: the untouched world
        }

        [Fact]
        public void Replay_OfALongerCode_ContinuesTheShorterOne()
        {
            var w1 = Fresh(); DigReplay.Run(w1, 5, 3);
            var w2 = Fresh(); DigReplay.Run(w2, 5, 5);
            for (int i = 3; i < 5; ++i) { DigReplay.Step(5, i, w1, out Brush b, out Vector3d p, out Vector3d d); Assert.True(w1.Dig(b, p, d).Ok); }
            Assert.Equal(w2.WorldHash(), w1.WorldHash());
            Assert.Equal(w2.Chain, w1.Chain);
        }

        [Fact]
        public void Export_IsOneSoundSolid_WithTheVolumeOfTheWorld_AndALegalStl()
        {
            var w = Fresh();
            DigReplay.Run(w, 7, 3);
            double volume = w.World.Chunks.Sum(Shapes.Volume);
            byte[] stl = TunnelExport.Stl(w, out DemoExport.Report r, out DMesh3 solid, out string err);
            Assert.NotNull(stl); Assert.Equal("", err);
            Assert.True(r.Ok, r.Status); Assert.True(r.Closed && r.Manifold && r.Finite);
            Assert.Equal(volume, r.Volume, 8);
            Assert.Equal(84 + 50 * solid.TriangleCount, stl.Length);
            Assert.Equal(solid.TriangleCount, BitConverter.ToInt32(stl, 80));
            Assert.True(solid.TriangleCount < w.World.TriangleCount);                           // the chunk seams are gone
        }

        [Fact]
        public void Export_OfTheUntouchedWorld_IsTheBlock()
        {
            var w = Fresh();
            DMesh3 solid = TunnelExport.Solid(w, out string err);
            Assert.NotNull(solid);
            Assert.Equal(16.0 * 16 * 8, Shapes.Volume(solid), 9);
            AxisAlignedBox3d bb = solid.GetBounds();
            Assert.Equal(new Vector3d(16, 16, 8), bb.Max - bb.Min);
        }

        [Fact]
        public void Export_RefusesAnUnsoundSolid()
        {
            var open = new DMesh3();
            open.AppendVertex(new Vector3d(0, 0, 0)); open.AppendVertex(new Vector3d(1, 0, 0)); open.AppendVertex(new Vector3d(0, 1, 0));
            open.AppendTriangle(0, 1, 2);
            Assert.Null(DemoExport.ToBinaryStl(open, out DemoExport.Report r, out string err));
            Assert.False(r.Ok);
            Assert.StartsWith("not a sound solid", err);
        }

        [Fact]
        public void Script_PinnedAndValidated()
        {
            string r = ShareScript.Run("{\"Seed\":7,\"Digs\":6}");
            Assert.Contains("code=7-6 digs=6 bad=0 removed=14.6382775376 chain=7251992c064777d3 out=b2ccdba6a9aa8477", r);
            Assert.Contains("export ok=True tris=3436 volume=2033.36172246", r);
            Assert.Contains("stlBytes=171884 solidHash=a098724fad5b5d19", r);
            Assert.DoesNotContain("FAILED", r);
            Assert.Equal(r, ShareScript.Run("{\"Seed\":7,\"Digs\":6}"));
            Assert.DoesNotContain("export", ShareScript.Run("{\"Seed\":7,\"Digs\":2,\"Export\":false}"));
            Assert.Contains("invalid parameters", ShareScript.Run("{\"Digs\":41}"));
            Assert.Contains("invalid parameters", ShareScript.Run("{\"Digs\":-1}"));
        }
    }
}
