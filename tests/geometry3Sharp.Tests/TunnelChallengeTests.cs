using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Challenge mode of the tunnel digger demo: exact connectivity, exact score (demos/G3Demos/Demos/TunnelChallenge.cs). </summary>
    public class TunnelChallengeTests
    {
        static DMesh3 UnitBox(double x, double y, double z) => Shapes.Box(new Vector3d(x, y, z), new Vector3d(1, 1, 1), 2);

        [Fact]
        public void Joined_OverlapAndSharedFace_AreConnected_EdgeOnlyAndApart_AreNot()
        {
            DMesh3 a = UnitBox(0, 0, 0);
            Assert.True(Connectivity.Joined(a, UnitBox(1, 0, 0)));        // overlap
            Assert.True(Connectivity.Joined(a, UnitBox(2, 0, 0)));        // a shared face, no volume in common
            Assert.False(Connectivity.Joined(a, UnitBox(2, 2, 0)));       // an edge only
            Assert.False(Connectivity.Joined(a, UnitBox(2, 2, 2)));       // a corner only
            Assert.False(Connectivity.Joined(a, UnitBox(5, 0, 0)));       // apart
        }

        [Fact]
        public void Joined_RefusedBooleanIsNotJoined()
        {
            var open = new DMesh3();
            open.AppendVertex(new Vector3d(-0.5, 0, 0)); open.AppendVertex(new Vector3d(0.5, 0, 0)); open.AppendVertex(new Vector3d(0, 0.5, 0));
            open.AppendTriangle(0, 1, 2);
            DMesh3 box = UnitBox(0, 0, 0);
            Assert.False(Connectivity.Joined(open, box));
            Assert.False(Connectivity.Joined(box, open));
        }

        [Fact]
        public void OverlapJoined_NeedsTrianglesAndPositiveVolume()
        {
            Assert.True(Connectivity.OverlapJoined(12, 0.5));
            Assert.False(Connectivity.OverlapJoined(12, 0));       // triangles without volume: a sheet or a seam
            Assert.False(Connectivity.OverlapJoined(12, -0.5));
            Assert.False(Connectivity.OverlapJoined(0, 0.5));
            Assert.False(Connectivity.OverlapJoined(0, 0));
        }

        [Fact]
        public void SolidJoined_NeedsEveryCondition()
        {
            Assert.True(Connectivity.SolidJoined(true, true, 1, 16, 16));
            Assert.False(Connectivity.SolidJoined(false, true, 1, 16, 16));
            Assert.False(Connectivity.SolidJoined(true, false, 1, 16, 16));
            Assert.False(Connectivity.SolidJoined(true, true, 2, 16, 16));      // two shells: edge or corner contact
            Assert.False(Connectivity.SolidJoined(true, true, 0, 16, 16));
            Assert.False(Connectivity.SolidJoined(true, true, 1, 15.5, 16));    // volume lost: an overlap, not a face
            Assert.False(Connectivity.SolidJoined(true, true, 1, 16.5, 16));
            Assert.False(Connectivity.SolidJoined(true, true, 1, 16 + 1e-6, 16));   // tolerance is relative 1e-9, not looser
            Assert.True(Connectivity.SolidJoined(true, true, 1, 16 + 1e-10, 16));
            Assert.True(Connectivity.SolidJoined(true, true, 1, 1e-3 + 1e-10, 1e-3));   // small solids: absolute floor of 1e-9
            Assert.False(Connectivity.SolidJoined(true, true, 1, 1e-3 + 1e-8, 1e-3));
        }

        [Fact]
        public void Rate_HasTheBandsAtTheirEdges()
        {
            Assert.Equal("gold", Challenge.Rate(0.5));
            Assert.Equal("gold", Challenge.Rate(1.25));
            Assert.Equal("silver", Challenge.Rate(1.2500001));
            Assert.Equal("silver", Challenge.Rate(2));
            Assert.Equal("bronze", Challenge.Rate(2.0000001));
            Assert.Equal("bronze", Challenge.Rate(4));
            Assert.Equal("connected", Challenge.Rate(4.0000001));
            Assert.Equal("connected", Challenge.Rate(100));
        }

        [Fact]
        public void Components_AreTheSameForEveryExactScale()
        {
            DMesh3[] pieces = { UnitBox(0, 0, 0), UnitBox(2, 0, 0), UnitBox(4, 2, 0), UnitBox(6, 0, 0), UnitBox(4, 4, 0) };
            int[] expect = Connectivity.Components(pieces);
            Assert.Equal(expect[0], expect[1]);
            Assert.NotEqual(expect[0], expect[2]);                          // the third touches the second in an edge only
            Assert.NotEqual(expect[0], expect[3]);
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact && x.Scale != 1)) {
                var moved = pieces.Select(p => { var m = new DMesh3(p); Shapes.Transform(m, s.Apply); return m; }).ToList();
                Assert.Equal(expect, Connectivity.Components(moved));
            }
        }

        [Fact]
        public void New_IsDeterministic_AndTheChambersAreNotConnected()
        {
            var a = new Challenge(3, 3); var b = new Challenge(3, 3);
            Assert.Equal(a.Game.WorldHash(), b.Game.WorldHash());
            Assert.Equal(a.Game.Geo.Hash(), b.Game.Geo.Hash());
            Assert.NotEqual(new Challenge(5, 3).Game.WorldHash(), a.Game.WorldHash());
            Assert.Equal(2, a.Game.CutterLog.Count);
            double sphere = Shapes.Volume(Shapes.Sphere(a.Start, Challenge.Chamber, 10));
            Assert.Equal(2 * sphere, a.Baseline, 6);                         // the chambers lie inside the rock
            Assert.Equal(0, a.Excavated, 9);
            Assert.False(a.Connected());
            Assert.Equal("not connected", a.Rating(false));
        }

        [Fact]
        public void StraightBore_Connects_WithAnExactLedger_AndAScoreAbovePar()
        {
            var ch = new Challenge(3, 3);
            TunnelBore bore = ch.NewBore();
            Assert.True(bore.Valid, bore.Reason);
            while (bore.Advanced < bore.Rings) { RingOutcome o = ch.Advance(bore); Assert.True(o.Ok); Assert.True(o.ChunksSound); }
            Assert.True(ch.Connected());
            Assert.True(Math.Abs(ch.LedgerResidual) < 1e-9, "ledger residual " + ch.LedgerResidual);
            Assert.True(ch.Excavated >= ch.Par, $"excavated {ch.Excavated} par {ch.Par}");
            Assert.True(ch.Efficiency <= 1 && ch.Efficiency > 0.5);
            Assert.Equal(ch.Excavated + Challenge.PenaltyPerBreach * ch.Breaches, ch.Score);
            Assert.True(ch.Connected());                                      // asking twice gives the same answer
        }

        [Fact]
        public void PartialBore_IsNotConnected()
        {
            var ch = new Challenge(3, 3);
            TunnelBore bore = ch.NewBore();
            for (int i = 0; i < bore.Rings / 2; ++i) Assert.True(ch.Advance(bore).Ok);
            Assert.False(ch.Connected());
            Assert.True(ch.Excavated > 0);
        }

        [Fact]
        public void BrushChain_Connects_AndAGapDoesNot()
        {
            var ch = new Challenge(3, 3);
            Vector3d d = ch.Goal - ch.Start;
            int n = (int)Math.Ceiling(TunnelSpline.Len(d) / 0.5);
            var gap = new Challenge(3, 3);
            for (int i = 1; i < n; ++i) {
                Vector3d c = ch.Start + d * (i / (double)n);
                c = new Vector3d(GameWorld.Snap(c.x), GameWorld.Snap(c.y), GameWorld.Snap(c.z));
                Assert.True(ch.DigCutter(Shapes.Sphere(c, 0.75, 10)).Ok);
                if (Math.Abs(i - n / 2) > 1) Assert.True(gap.DigCutter(Shapes.Sphere(c, 0.75, 10)).Ok);
            }
            Assert.True(ch.Connected());
            Assert.False(gap.Connected());
            Assert.True(Math.Abs(ch.LedgerResidual) < 1e-9);
            Assert.True(gap.Excavated < ch.Excavated);
        }

        [Fact]
        public void WaterOnTheLine_CostsThePenaltyOnce()
        {
            var dry = new Challenge(3, 3, 0, 0);
            var wet = new Challenge(3, 3, 0, 0);
            Vector3d mid = (wet.Start + wet.Goal) * 0.5;
            wet.Game.Geo.Add(Mineral.Water, Geology.Body(new Vector3d(GameWorld.Snap(mid.x), GameWorld.Snap(mid.y), GameWorld.Snap(mid.z)), 0.5, 0.5, 0.5, 0, 6));
            Assert.Equal(0, wet.Breaches);
            foreach (Challenge ch in new[] { dry, wet }) {
                TunnelBore bore = ch.NewBore();
                while (bore.Advanced < bore.Rings) Assert.True(ch.Advance(bore).Ok);
            }
            Assert.Equal(0, dry.Breaches);
            Assert.Equal(1, wet.Breaches);
            Assert.Equal(dry.Excavated, wet.Excavated, 9);                    // the rock removed is the same, the pocket's water is not rock
            Assert.Equal(wet.Excavated + 10, wet.Score, 9);
            Assert.Equal(dry.Excavated, dry.Score);
        }

        [Fact]
        public void FailedDig_IsNotLogged_AndNotCounted()
        {
            var ch = new Challenge(3, 3);
            int logged = ch.Game.CutterLog.Count;
            double before = ch.LedgerTotal;
            var open = new DMesh3();
            open.AppendVertex(new Vector3d(2, 8, 3)); open.AppendVertex(new Vector3d(3, 8, 3)); open.AppendVertex(new Vector3d(2, 9, 3));
            open.AppendTriangle(0, 1, 2);
            DigOutcome o = ch.DigCutter(open);
            Assert.False(o.Ok);
            Assert.Equal(logged, ch.Game.CutterLog.Count);
            Assert.Equal(before, ch.LedgerTotal);
        }

        [Fact]
        public void Rating_FollowsTheScoreOverPar()
        {
            var ch = new Challenge(3, 3);
            Assert.Equal("not connected", ch.Rating(false));
            TunnelBore bore = ch.NewBore();
            while (bore.Advanced < bore.Rings) Assert.True(ch.Advance(bore).Ok);
            double r = ch.Score / ch.Par;
            string expect = r <= 1.25 ? "gold" : r <= 2 ? "silver" : r <= 4 ? "bronze" : "connected";
            Assert.Equal(expect, ch.Rating(true));
            Assert.Equal("gold", ch.Rating(true));                              // a straight bore of the profile is near par
        }

        [Fact]
        public void Script_PinnedAndValidated()
        {
            string r = ChallengeScript.Run("{\"Seed\":3}");
            Assert.Contains("rings=5/5 bad=0 connected=True", r);
            Assert.Contains("out=99ccba6f6d1a0256 geoHash=f889186586b7ce81", r);
            Assert.Contains("rating=gold", r);
            string part = ChallengeScript.Run("{\"Seed\":3,\"Stop\":3}");
            Assert.Contains("connected=False", part);
            Assert.Contains("out=e8fe879de011b373", part);
            Assert.Contains("invalid parameters", ChallengeScript.Run("{\"Length\":2}"));
            Assert.Contains("invalid parameters", ChallengeScript.Run("{\"Length\":14}"));
            Assert.Equal(r, ChallengeScript.Run("{\"Seed\":3}"));
        }
    }
}
