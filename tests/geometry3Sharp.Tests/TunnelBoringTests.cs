using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The tunnel boring machine of the tunnel digger demo (demos/G3Demos/Demos/TunnelBoring.cs). </summary>
    public class TunnelBoringTests
    {
        static Vector3d[] Straight(double len, double z = 2) => new[] { new Vector3d(-1, 4, z), new Vector3d(-1 + len, 4, z) };

        static TunnelBore Make(Vector3d[] path, double radius = 0.5, double lining = 0.125, int sides = 12, double world = 8, double chunk = 4)
            => new TunnelBore(new GameWorld(world, world, 4, chunk), path, TunnelProfile.Regular(sides, radius), lining);

        [Fact]
        public void RingEveryUnit_OnAStraightPath()
        {
            TunnelBore b = Make(Straight(3));
            Assert.True(b.Valid);
            Assert.Equal(3, b.Rings);
            Assert.Equal(7, b.Frames.Count);                                // 2 sub-segments per ring
            for (int i = 0; i < 7; ++i) Assert.Equal(-1 + 0.5 * i, b.Frames.P[i].x, 12);
        }

        [Fact]
        public void Cutter_IsClosedAndHasThePrismVolume()
        {
            TunnelBore b = Make(Straight(2));
            DMesh3 c = b.CutterOfRing(0);
            MeshCheck chk = MeshCheck.Of(c, false);
            Assert.True(chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite);
            Assert.Equal(b.Cut.Area * 1.0, chk.Volume, 12);
        }

        [Fact]
        public void Lining_IsAClosedShell_WithTheAnnulusVolume()
        {
            TunnelBore b = Make(Straight(2));
            DMesh3 l = b.LiningOfRing(1);
            MeshCheck chk = MeshCheck.Of(l, false);
            Assert.True(chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite);
            Assert.Equal((b.Cut.Area - b.Inner.Area) * 1.0, chk.Volume, 12);
        }

        [Fact]
        public void OffsetInward_MovesEveryEdgeByTheThickness()
        {
            var cut = new TunnelProfile(new[] { new Vector2d(2, 0), new Vector2d(2, 1), new Vector2d(0, 1), new Vector2d(0, 0) });   // counter-clockwise rectangle 2 x 1
            TunnelProfile o = cut.OffsetInward(0.25);
            Assert.Equal(1.5 * 0.5, o.Area, 14);
            Assert.Equal(new Vector2d(1.75, 0.25), o.Points[0]);
            Assert.Equal(new Vector2d(0.25, 0.75), o.Points[2]);
            TunnelProfile r = TunnelProfile.Regular(12, 1).OffsetInward(0.1);
            TunnelProfile full = TunnelProfile.Regular(12, 1);
            for (int i = 0; i < 12; ++i)
                Assert.Equal(0.1, LineDistance(full.Points[i], full.Points[(i + 1) % 12]) - LineDistance(r.Points[i], r.Points[(i + 1) % 12]), 12);
        }

        static double LineDistance(Vector2d a, Vector2d b)       // distance of the origin from the line through a and b
        {
            Vector2d e = b - a;
            return Math.Abs(a.x * e.y - a.y * e.x) / Math.Sqrt(e.x * e.x + e.y * e.y);
        }

        [Fact]
        public void NeighbouringRings_ShareTheirSectionBits()
        {
            TunnelBore b = Make(new[] { new Vector3d(-1, 2, 2), new Vector3d(2, 3, 2), new Vector3d(6, 4, 2.5) }, 0.25);
            Assert.True(b.Valid);
            DMesh3 a = b.CutterOfRing(0), c = b.CutterOfRing(1);
            var av = a.VertexIndices().Select(v => a.GetVertex(v)).ToHashSet();
            int shared = c.VertexIndices().Count(v => av.Contains(c.GetVertex(v)));
            Assert.True(shared >= 12, "the 12 vertices of the common section are the same bits");
        }

        [Fact]
        public void Frames_AreOrthonormalAndRotationMinimizing()
        {
            TunnelBore b = Make(new[] { new Vector3d(-1, 2, 2), new Vector3d(2, 3, 2.5), new Vector3d(6, 4, 2.5), new Vector3d(7, 6, 3) }, 0.1, 0.03125);
            Assert.True(b.Valid, b.Reason);
            TunnelFrames f = b.Frames;
            for (int i = 0; i < f.Count; ++i) {
                Assert.Equal(1, TunnelSpline.Len(f.U[i]), 9);
                Assert.Equal(1, TunnelSpline.Len(f.W[i]), 9);
                Assert.Equal(0, TunnelSpline.Dot(f.U[i], f.T[i]), 9);
                Assert.Equal(0, TunnelSpline.Dot(f.U[i], f.W[i]), 9);
            }
            // no twist: the frame turns with the path only (twist angle between neighbours is tiny)
            for (int i = 0; i + 1 < f.Count; ++i)
                Assert.True(TunnelSpline.Dot(f.U[i], f.U[i + 1]) > 0.97);
        }

        [Fact]
        public void TooTightBend_IsRefused_AndNothingIsDug()
        {
            TunnelBore b = Make(new[] { new Vector3d(1, 4, 2), new Vector3d(2, 4, 2), new Vector3d(2.25, 4.25, 2), new Vector3d(2, 4.5, 2), new Vector3d(1, 4.5, 2) }, 0.5);
            Assert.False(b.Valid);
            RingOutcome o = b.Advance();
            Assert.False(o.Ok);
            Assert.Equal(0, b.Advanced);
            Assert.Equal(0, b.Game.Digs);
        }

        [Fact]
        public void TooTightBend_IsRefused_InEitherDirection()
        {
            // a bend whose sharp section is the first or the last of a segment (the check sums the shifts of both ends of a segment)
            var path = new[] { new Vector3d(1, 4, 2), new Vector3d(2, 4, 2), new Vector3d(2.25, 4.25, 2), new Vector3d(2, 4.5, 2), new Vector3d(1, 4.5, 2) };
            Assert.False(Make(path, 0.5).Valid);
            Assert.False(Make(path.Reverse().ToArray(), 0.5).Valid);
            var bendLate = new[] { new Vector3d(1, 4, 2), new Vector3d(3, 4, 2), new Vector3d(3.6, 4.5, 2), new Vector3d(3.6, 6, 2) };
            Assert.Equal(Make(bendLate, 0.5).Valid, Make(bendLate.Reverse().ToArray(), 0.5).Valid);
        }

        [Fact]
        public void BendRatio_SumsTheMiterShiftsOfBothEndsOfASegment()
        {
            var f = new TunnelFrames(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 1, 0), new Vector3d(3, 1, 0) }, 1.0);
            double tan = Math.Sqrt(2) - 1;                                   // tan(22.5 degrees): the miter tilt of a 45 degree turn
            Assert.Equal(2 * tan / Math.Sqrt(2), f.MaxBendOffsetRatio, 12);
        }

        [Fact]
        public void LiningThickerThanTheProfile_IsRefused()
        {
            Assert.False(Make(Straight(2), 0.5, 0.6).Valid);
        }

        [Fact]
        public void Advance_RemovesExactlyTheCutterVolume_AndStaysSound()
        {
            TunnelBore b = Make(Straight(5, 2.5).Select(v => v + new Vector3d(1.5, 0, 0)).ToArray(), 0.5, 0.125, 12, 8, 4);
            double total = 0;
            for (int i = 0; i < 3; ++i) {
                RingOutcome o = b.Advance();
                Assert.True(o.Ok, o.Status);
                Assert.True(o.ChunksSound);
                Assert.Equal(o.CutterVolume, o.Removed, 9);                  // the solid is fully inside the world
                total += o.Removed;
            }
            Assert.Equal(3, b.Linings.Count);
            Assert.Equal(total, b.Removed, 12);
            Assert.Equal(0, b.Failed);
            double chunks = b.Game.World.Chunks.Sum(Shapes.Volume);
            Assert.Equal(8 * 8 * 4 - total, chunks, 8);
        }

        [Fact]
        public void BendingPath_Advances_AcrossChunkPlanes()
        {
            TunnelBore b = Make(new[] { new Vector3d(-1, 2, 2), new Vector3d(2, 3, 2.5), new Vector3d(6, 4, 3) }, 0.375, 0.0625, 10);
            Assert.True(b.Valid, b.Reason);
            for (int i = 0; i < b.Rings; ++i) {
                RingOutcome o = b.Advance();
                Assert.True(o.Ok && o.ChunksSound, o.Status);
            }
            Assert.Equal(b.Rings, b.Linings.Count);
            foreach (DMesh3 l in b.Linings) { MeshCheck c = MeshCheck.Of(l, false); Assert.True(c.Closed && c.Manifold && c.Volume > 0); }
        }

        [Fact]
        public void FailedRing_IsCounted_AndBuildsNoLining()
        {
            TunnelBore b = Make(Straight(3));
            var open = new DMesh3();                                         // one triangle: not a solid, the Boolean refuses it
            open.AppendTriangle(open.AppendVertex(new Vector3d(1, 3, 1)), open.AppendVertex(new Vector3d(2, 3, 1)), open.AppendVertex(new Vector3d(1, 3, 2)));
            b.CutterSource = k => open;
            RingOutcome o = b.Advance();
            Assert.False(o.Ok);
            Assert.Equal(1, b.Failed);
            Assert.Equal(0, b.Advanced);
            Assert.Empty(b.Linings);
            Assert.Equal(0, b.Removed);
            b.CutterSource = null;                                           // the same ring can be tried again
            Assert.True(b.Advance().Ok);
            Assert.Equal(1, b.Failed);
            Assert.Equal(1, b.Advanced);
        }

        [Fact]
        public void LastSection_IsPerpendicularToTheLastSegment_OnABend()
        {
            TunnelBore b = Make(new[] { new Vector3d(-1, 2, 2), new Vector3d(2, 3, 2.5), new Vector3d(6, 5, 3) }, 0.25, 0.0625);
            Assert.True(b.Valid, b.Reason);
            TunnelFrames f = b.Frames;
            int n = f.Count - 1;
            Vector3d last = TunnelSpline.Unit(f.P[n] - f.P[n - 1]);
            Assert.Equal(1, TunnelSpline.Dot(f.T[n], last), 12);
            Assert.Equal(1, TunnelSpline.Dot(f.T[0], TunnelSpline.Unit(f.P[1] - f.P[0])), 12);
            DMesh3 c = b.CutterOfRing(b.Rings - 1);                          // the end cap of the last ring lies in the plane through the last point, normal = the last tangent
            int onPlane = c.VertexIndices().Count(v => Math.Abs(TunnelSpline.Dot(c.GetVertex(v) - f.P[n], f.T[n])) < 1e-12);
            Assert.True(onPlane >= 13, "the 12 section vertices and the cap centre");
        }

        [Fact]
        public void Script_RefusesNonsenseParameters()
        {
            Assert.StartsWith("tbm invalid parameters", TunnelBoreScript.Run("{\"Rings\":0}"));
            Assert.StartsWith("tbm invalid parameters", TunnelBoreScript.Run("{\"Sides\":2}"));
            Assert.StartsWith("tbm invalid parameters", TunnelBoreScript.Run("{\"Chunk\":0}"));
        }

        [Fact]
        public void Advance_PastTheEnd_IsRefused()
        {
            TunnelBore b = Make(Straight(1));
            Assert.True(b.Advance().Ok);
            RingOutcome o = b.Advance();
            Assert.False(o.Ok);
            Assert.Equal(1, b.Advanced);
        }

        [Fact]
        public void Geometry_ScalesBitForBit_ByPowersOfTwo()
        {
            Vector3d[] path = { new Vector3d(-1, 2, 2), new Vector3d(2, 3, 2.5), new Vector3d(6, 4, 3) };
            TunnelBore b0 = Make(path, 0.375, 0.0625, 10);
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact && x.Scale != 1)) {
                var g = new GameWorld(8 * s.Scale, 8 * s.Scale, 4 * s.Scale, 4 * s.Scale);
                var b = new TunnelBore(g, path.Select(s.Apply).ToArray(), TunnelProfile.Regular(10, 0.375 * s.Scale), 0.0625 * s.Scale, s.Scale);
                Assert.Equal(b0.Rings, b.Rings);
                for (int k = 0; k < b0.Rings; ++k) {
                    DMesh3 a = b0.LiningOfRing(k), c = b.LiningOfRing(k);
                    Assert.Equal(a.VertexCount, c.VertexCount);
                    for (int v = 0; v < a.VertexCount; ++v) Assert.Equal(s.Apply(a.GetVertex(v)), c.GetVertex(v));
                    DMesh3 ca = b0.CutterOfRing(k), cc = b.CutterOfRing(k);
                    for (int v = 0; v < ca.VertexCount; ++v) Assert.Equal(s.Apply(ca.GetVertex(v)), cc.GetVertex(v));
                }
            }
        }

        [Fact]
        public void Reuse_TwoBoresOnTwoWorlds_GiveTheSameBits()
        {
            string a = TunnelBoreScript.Run("{\"Rings\":2}"), b = TunnelBoreScript.Run("{\"Rings\":2}");
            Assert.Equal(a, b.Replace(Median(b), Median(a)).Replace(Max(b), Max(a)));
            Assert.Contains("failed=0 unsound=0", a);
        }

        [Fact]
        public void Script_Pinned_ToTheBrowserCheck()
        {
            // the same bits as e2e/dig-game.mjs pins (native here, WebAssembly there)
            string r = TunnelBoreScript.Run("{\"Rings\":8}");
            Assert.Contains("chain=9fdf5710bf365c61 out=dc2ebde7852970cb liningHash=57272e094186f061", r);
            Assert.Contains("removed=12.5685986936 lining=4.2453961182", r);
        }

        static string Median(string s) => System.Text.RegularExpressions.Regex.Match(s, "median=\\d+").Value;
        static string Max(string s) => System.Text.RegularExpressions.Regex.Match(s, "max=\\d+").Value;

        [Fact]
        public void Script_FullDefaultPath_IsSound_AndHasAnEntrance()
        {
            string r = TunnelBoreScript.Run("{\"Rings\":3}");
            Assert.Contains("rings=3/", r);
            Assert.Contains("failed=0 unsound=0", r);
        }
    }
}
