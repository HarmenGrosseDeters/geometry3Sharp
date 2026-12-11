using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The walkable floor and the minecart of the tunnel digger demo (demos/G3Demos/Demos/TunnelNav.cs). </summary>
    public class TunnelNavTests
    {
        static TunnelBore Bore(Vector3d[] path, double radius = 0.75, double world = 8, double chunk = 4, double worldZ = 4)
        {
            var b = new TunnelBore(new GameWorld(world, world, worldZ, chunk), path, TunnelProfile.Regular(12, radius), 0.0625);
            Assert.True(b.Valid, b.Reason);
            while (b.Advanced < b.Rings) Assert.True(b.Advance().Ok);
            return b;
        }

        static Vector3d[] Straight(double x0, double x1, double z = 2) => new[] { new Vector3d(x0, 4, z), new Vector3d(x1, 4, z) };

        /// <summary> the area of the profile edges whose face looks up within the limit, times the length </summary>
        static double ExpectedFloorArea(TunnelBore b, double length, double cosLimit)
        {
            double a = 0;
            int n = b.Cut.Points.Length;
            for (int i = 0; i < n; ++i) {
                Vector3d p = b.Frames.Place(0, b.Cut.Points[i]), q = b.Frames.Place(0, b.Cut.Points[(i + 1) % n]);
                Vector3d e = q - p;
                double len = TunnelSpline.Len(e);
                double nz = Math.Abs(e.y) / len;                                         // the facet's normal is in the (y, z) plane: its z component is |dy| / |e|
                bool bottom = (p.z + q.z) / 2 < b.Frames.P[0].z;
                if (bottom && nz >= cosLimit) a += len * length;
            }
            return a;
        }

        [Fact]
        public void FromTriangles_OfTheBuiltFloor_GivesTheSameNeighboursAndPaths()
        {
            TunnelBore b = Bore(Straight(1, 6));
            NavMesh built = NavMesh.Build(b.Game.World);
            NavMesh again = NavMesh.FromTriangles(built.Floor, NavMesh.Cos30, 1.0, 1e-5 * 8 / 16);
            Assert.Equal(built.Floor.Count, again.Floor.Count);
            Assert.Equal(built.Area, again.Area);
            for (int i = 0; i < built.Floor.Count; ++i) Assert.Equal(built.Neighbours[i], again.Neighbours[i]);
            NavPath a = built.FindPath(new Vector3d(1, 4, 1.5), new Vector3d(6, 4, 1.5), 0.5), c = again.FindPath(new Vector3d(1, 4, 1.5), new Vector3d(6, 4, 1.5), 0.5);
            Assert.True(a.Found && c.Found);
            Assert.Equal(a.Points, c.Points);
            // two separate triangles are not neighbours; a shared vertex joins them, and a vertex within the weld distance counts as shared
            var t1 = (new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            var t2 = (new Vector3d(1, 0, 1e-7), new Vector3d(2, 0, 0), new Vector3d(1, 1, 0));
            var far = (new Vector3d(9, 9, 0), new Vector3d(10, 9, 0), new Vector3d(9, 10, 0));
            NavMesh m = NavMesh.FromTriangles(new[] { t1, t2, far });
            Assert.Equal(new[] { 1 }, m.Neighbours[0]);
            Assert.Empty(m.Neighbours[2]);
            Assert.False(NavMesh.FromTriangles(new[] { t1, t2 }, weld: 1e-9).Neighbours[0].Count > 0);
            Assert.False(m.FindPath(new Vector3d(0, 0, 0), new Vector3d(9, 9, 0)).Found);
        }

        [Fact]
        public void Floor_OfAStraightTunnel_IsTheBottomFacets_WithTheirExactArea()
        {
            TunnelBore b = Bore(Straight(1, 6));
            NavMesh nav = NavMesh.Build(b.Game.World);
            double expected = ExpectedFloorArea(b, 5, NavMesh.Cos30);
            Assert.True(expected > 1.0);
            Assert.Equal(expected, nav.Area, 8);
            Assert.All(nav.Floor, t => Assert.True(t.a.z < 2.0 && t.b.z < 2.0 && t.c.z < 2.0));       // below the axis
            Assert.Single(nav.Component(0).Count == nav.Floor.Count ? new[] { 0 } : new[] { 0, 1 }); // one connected floor
        }

        [Fact]
        public void SlopeLimit_DecidesWhichFacetsAreFloor()
        {
            TunnelBore b = Bore(Straight(1, 6));
            Assert.Equal(0, NavMesh.Build(b.Game.World, 0.99999, 1.0).Floor.Count);                  // the bottom facets are not horizontal
            double wide = NavMesh.Build(b.Game.World, 0.5, 0.1).Area;                                // 60 degrees: more facets
            Assert.True(wide > NavMesh.Build(b.Game.World, NavMesh.Cos30, 0.1).Area);
            Assert.Equal(ExpectedFloorArea(b, 5, 0.5), wide, 8);
        }

        [Fact]
        public void Clearance_RemovesFloorUnderALowRoof()
        {
            TunnelBore b = Bore(Straight(1, 6), 0.5);                                                // 1.0 high at the axis
            Assert.True(NavMesh.Build(b.Game.World, NavMesh.Cos30, 0.5).Floor.Count > 0);
            Assert.Equal(0, NavMesh.Build(b.Game.World, NavMesh.Cos30, 1.5).Floor.Count);            // the head does not fit
        }

        [Fact]
        public void OuterFaces_AreNeverFloor()
        {
            Assert.Equal(0, NavMesh.Build(new ChunkedWorld(8, 8, 4, 4)).Floor.Count);                // the ground face is not part of the cut surface
        }

        [Fact]
        public void Path_FollowsTheTunnelFloor_AcrossChunkSeams()
        {
            TunnelBore b = Bore(new[] { new Vector3d(0.5, 4, 2), new Vector3d(7.5, 4, 2) });         // crosses the chunk plane x = 4
            NavMesh nav = NavMesh.Build(b.Game.World);
            NavPath p = nav.FindPath(new Vector3d(1, 4, 1.4), new Vector3d(7, 4, 1.4), 0.5);
            Assert.True(p.Found, p.Status);
            Assert.Equal(6.0, p.Length, 0);                                                          // about the straight distance
            Assert.True(p.Length < 6.5);
            Assert.True(p.Points[0].x < p.Points.Last().x);
            for (int i = 1; i < p.Points.Count; ++i) Assert.True(p.Points[i].x >= p.Points[i - 1].x - 1e-9, "forward only");
            Assert.All(p.Points, q => Assert.InRange(q.z, 1.2, 1.5));                                // on the floor, below the axis (z = 2) by about the radius
            Assert.Contains(p.Points, q => q.x > 4.5);
        }

        [Fact]
        public void Path_ThroughABend_StaysOnTheFloor()
        {
            TunnelBore b = Bore(new[] { new Vector3d(0.5, 2, 2), new Vector3d(3, 3, 2.25), new Vector3d(7, 5, 2.5) });
            NavMesh nav = NavMesh.Build(b.Game.World);
            Vector3d s = b.Frames.P[1], e = b.Frames.P[b.Rings * b.SubSegments];
            NavPath p = nav.FindPath(s - new Vector3d(0, 0, 0.6), e - new Vector3d(0, 0, 0.6));
            Assert.True(p.Found, p.Status);
            double direct = TunnelSpline.Len(e - s);
            Assert.InRange(p.Length, 0.9 * direct, 1.3 * direct);                                    // along the bend, not a shortcut through the rock and not a detour
            Assert.All(p.Points, q => Assert.InRange(q.z, 1.2, 2.5));
        }

        [Fact]
        public void TwoSeparateTunnels_AreNotConnected()
        {
            var g = new GameWorld(16, 8, 4, 4);
            foreach (var path in new[] { new[] { new Vector3d(1, 2, 2), new Vector3d(5, 2, 2) }, new[] { new Vector3d(1, 6, 2), new Vector3d(5, 6, 2) } }) {
                var b = new TunnelBore(g, path, TunnelProfile.Regular(12, 0.75), 0.0625);
                while (b.Advanced < b.Rings) Assert.True(b.Advance().Ok);
            }
            NavMesh nav = NavMesh.Build(g.World);
            NavPath p = nav.FindPath(new Vector3d(1.5, 2, 1.3), new Vector3d(4.5, 6, 1.3));
            Assert.False(p.Found);
            Assert.Equal("the floor is not connected", p.Status);
            Assert.True(nav.FindPath(new Vector3d(1.5, 2, 1.3), new Vector3d(4.5, 2, 1.3)).Found);
            Assert.False(NavMesh.Build(new ChunkedWorld(8, 8, 4, 4)).FindPath(Vector3d.Zero, Vector3d.AxisX).Found);
        }

        [Fact]
        public void Minecart_MovesAtConstantSpeed_AndTurnsAtTheEnds()
        {
            var path = new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 3, 0) };     // two segments, length 4
            var cart = new Minecart(path) { Speed = 2 };
            Assert.Equal(4, cart.Length, 12);
            Assert.Equal(new Vector3d(0, 0, 0), cart.Position);
            cart.Advance(0.25);
            Assert.Equal(new Vector3d(0.5, 0, 0), cart.Position);
            cart.Advance(1.0);                                                                       // s = 2.5: 1.5 up the second segment
            Assert.Equal(new Vector3d(1, 1.5, 0), cart.Position);
            Assert.Equal(new Vector3d(0, 1, 0), cart.Heading);
            cart.Advance(1.0);                                                                       // 4.5: turned at 4, back to 3.5
            Assert.Equal(3.5, cart.S, 12);
            Assert.Equal(new Vector3d(0, -1, 0), cart.Heading);
            cart.Advance(10);                                                                        // 20 more: ping-pong, 3.5 - 20 mod 8
            Assert.InRange(cart.S, 0, 4);
            Assert.Equal(0.5, cart.S, 12);
            Assert.Equal(new Vector3d(1, 3, 0), new Minecart(path).PositionAt(99));
            Assert.Equal(new Vector3d(0, 0, 0), new Minecart(path).PositionAt(-1));
            Assert.Equal(Vector3d.Zero, new Minecart(new List<Vector3d>()).Position);
        }

        [Fact]
        public void Nav_ScalesWithPowersOfTwo_BitForBit()
        {
            TunnelBore b0 = Bore(Straight(1, 6));
            NavPath p0 = NavMesh.Build(b0.Game.World).FindPath(new Vector3d(1.5, 4, 1.3), new Vector3d(5.5, 4, 1.3), 0.5);
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact && x.Scale != 1)) {
                var g = new GameWorld(8 * s.Scale, 8 * s.Scale, 4 * s.Scale, 4 * s.Scale);
                var b = new TunnelBore(g, Straight(1, 6).Select(s.Apply).ToArray(), TunnelProfile.Regular(12, 0.75 * s.Scale), 0.0625 * s.Scale, s.Scale);
                while (b.Advanced < b.Rings) Assert.True(b.Advance().Ok);
                NavMesh nav = NavMesh.Build(g.World, NavMesh.Cos30, 1.0 * s.Scale);
                NavPath p = nav.FindPath(s.Apply(new Vector3d(1.5, 4, 1.3)), s.Apply(new Vector3d(5.5, 4, 1.3)), 0.5 * s.Scale);
                Assert.True(p.Found);
                Assert.Equal(p0.Points.Count, p.Points.Count);
                for (int i = 0; i < p.Points.Count; ++i) Assert.Equal(s.Apply(p0.Points[i]), p.Points[i]);
            }
        }

        [Fact]
        public void Script_IsRepeatable_AndPinnedToTheBrowserCheck()
        {
            string a = NavScript.Run("{\"Rings\":8}");
            Assert.Equal(a, NavScript.Run("{\"Rings\":8}"));
            Assert.Contains("found=True", a);
            Assert.Contains("floorTris=101 area=5.61105979603 found=True nodes=19 points=16 length=7.14257275833 cart=(5.545669358,10.00471219,3.348033822) pathHash=cbc999ceb171218a out=dc2ebde7852970cb", a);
            Assert.StartsWith("nav invalid parameters", NavScript.Run("{\"Rings\":0}"));
        }
    }
}
