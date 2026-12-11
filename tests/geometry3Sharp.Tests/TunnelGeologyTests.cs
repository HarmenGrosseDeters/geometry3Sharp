using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Ore veins and water pockets of the tunnel digger demo (demos/G3Demos/Demos/TunnelGeology.cs). </summary>
    public class TunnelGeologyTests
    {
        static DMesh3 CubeAt(double x, double y, double z, double half) => Shapes.Box(new Vector3d(x, y, z), new Vector3d(half, half, half), 2);

        [Fact]
        public void Generate_IsDeterministic_Closed_Inside_AndDisjoint()
        {
            Geology a = Geology.Generate(5, 16, 16, 8, 6, 4), b = Geology.Generate(5, 16, 16, 8, 6, 4), c = Geology.Generate(6, 16, 16, 8, 6, 4);
            Assert.Equal(a.Hash(), b.Hash());
            Assert.NotEqual(a.Hash(), c.Hash());
            Assert.True(a.Items.Count >= 8);
            Assert.Equal(6, a.Items.Count(i => i.Kind == Mineral.Ore));
            foreach (Inclusion i in a.Items) {
                MeshCheck chk = MeshCheck.Of(i.Mesh, false);
                Assert.True(chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite && chk.Volume > 0.05);
                Assert.Equal(i.Initial, chk.Volume, 12);
                AxisAlignedBox3d bb = i.Mesh.GetBounds();
                Assert.True(bb.Min.x >= 0.25 && bb.Min.y >= 0.25 && bb.Min.z >= 0.25 && bb.Max.x <= 15.75 && bb.Max.y <= 15.75 && bb.Max.z <= 7.75);
            }
            for (int i = 0; i < a.Items.Count; ++i)
                for (int j = i + 1; j < a.Items.Count; ++j)
                    Assert.False(a.Items[i].Mesh.GetBounds().Intersects(a.Items[j].Mesh.GetBounds()));
        }

        [Fact]
        public void Apply_FullyContainedBody_IsMinedCompletely_AndAPocketBreaches()
        {
            var g = new Geology();
            Inclusion ore = g.Add(Mineral.Ore, CubeAt(2, 2, 2, 1));
            Inclusion water = g.Add(Mineral.Water, CubeAt(6, 2, 2, 0.5));
            GeologyOutcome o = g.Apply(CubeAt(2, 2, 2, 1.5));
            Assert.True(o.Ok);
            Assert.Equal(8, o.Ore, 12);
            Assert.True(ore.Empty);
            Assert.Equal(0, ore.Remaining);
            Assert.Equal(0, o.Water);
            Assert.False(water.Breached);
            o = g.Apply(CubeAt(6, 2, 2, 1));
            Assert.Equal(1, o.Water, 12);
            Assert.True(water.Breached);
            Assert.Equal(new[] { 1 }, o.NewlyBreached);
            Assert.Equal(1, g.Breaches);
            Assert.Equal(1, g.WaterReleased, 12);
        }

        [Fact]
        public void Apply_HalfCut_MinesExactlyHalf_AndBreachesOnce()
        {
            var g = new Geology();
            Inclusion w = g.Add(Mineral.Water, CubeAt(2, 2, 2, 1));              // [1,3]^3, volume 8
            GeologyOutcome o = g.Apply(Shapes.Box(new Vector3d(3, 2, 2), new Vector3d(1, 2, 2), 2));    // x in [2,4]: half of the body
            Assert.Equal(4, o.Water, 12);
            Assert.Equal(4, w.Remaining, 12);
            Assert.Equal(4, Shapes.Volume(w.Mesh), 12);
            Assert.True(w.Breached);
            o = g.Apply(Shapes.Box(new Vector3d(2.75, 2, 2), new Vector3d(0.25, 2, 2), 2));              // x in [2.5,3]: nothing left there
            Assert.Equal(0, o.Water);
            o = g.Apply(Shapes.Box(new Vector3d(1.5, 2, 2), new Vector3d(0.25, 2, 2), 2));               // x in [1.25,1.75]: half of what is left
            Assert.Equal(2, o.Water, 12);
            Assert.Empty(o.NewlyBreached);
            Assert.Equal(1, g.Breaches);
            Assert.Equal(6, g.WaterReleased, 12);
            Assert.Equal(2, w.Remaining, 12);
        }

        [Fact]
        public void Apply_MissAndBoundsOnlyOverlap_ChangeNothing()
        {
            var g = new Geology();
            Inclusion i = g.Add(Mineral.Ore, Geology.Body(new Vector3d(2, 2, 2), 1, 1, 1, 0, 5));
            string before = g.Hash();
            GeologyOutcome o = g.Apply(CubeAt(8, 8, 8, 1));
            Assert.True(o.Ok); Assert.Empty(o.Changed);
            o = g.Apply(CubeAt(3.25, 3.25, 3.25, 0.25));                    // inside the bounds of the sphere, outside the body (a corner region)
            Assert.True(o.Ok);
            Assert.Equal(before, g.Hash());
            Assert.Equal(i.Initial, i.Remaining);
        }

        [Fact]
        public void Ledger_RockOreWater_AddUpToTheRemovedVolume()
        {
            var game = new GameWorld(8, 8, 4, 4);
            game.Geo = new Geology();
            game.Geo.Add(Mineral.Ore, Geology.Body(new Vector3d(2, 2, 2), 1, 0.75, 0.5, 0.25, 6));
            game.Geo.Add(Mineral.Water, Geology.Body(new Vector3d(5, 2, 2), 0.5, 0.5, 0.5, 0, 5));
            double ore = 0, water = 0, rock = 0, removed = 0;
            foreach (var (x, r) in new[] { (2.0, 0.75), (5.0, 0.5), (3.5, 1.0) }) {
                DigOutcome o = game.DigCutter(Shapes.Sphere(new Vector3d(x, 2, 2), r, 6));
                Assert.True(o.Ok, o.Status);
                Assert.Equal(o.Removed, o.Ore + o.Water + o.Rock, 12);
                Assert.True(o.Rock >= -1e-12);
                ore += o.Ore; water += o.Water; rock += o.Rock; removed += o.Removed;
            }
            Assert.True(ore > 0.1 && water > 0.1 && rock > 0.1);
            Assert.Equal(ore, game.Geo.OreMined, 12);
            Assert.Equal(water, game.Geo.WaterReleased, 12);
            Assert.Equal(game.Geo.OreInitial - ore, game.Geo.OreRemaining, 9);
            double world = game.World.Chunks.Sum(Shapes.Volume);
            Assert.Equal(8 * 8 * 4 - removed, world, 9);
        }

        static DMesh3 OpenTriangle(double x, double y, double z)
        {
            var m = new DMesh3();                                            // not a solid: the Boolean refuses it
            m.AppendTriangle(m.AppendVertex(new Vector3d(x, y, z)), m.AppendVertex(new Vector3d(x + 1, y, z)), m.AppendVertex(new Vector3d(x, y + 1, z)));
            return m;
        }

        [Fact]
        public void GeologyFailure_IsAFailedDig_AndTheBodyIsUnchanged()
        {
            var game = new GameWorld(8, 8, 4, 4);
            game.Geo = new Geology();
            Inclusion bad = game.Geo.Add(Mineral.Ore, OpenTriangle(2, 2, 2));
            string before = Shapes.Hash(bad.Mesh);
            GeologyOutcome go = game.Geo.Apply(Shapes.Sphere(new Vector3d(2.25, 2.25, 2), 0.75, 6));
            Assert.False(go.Ok);
            Assert.StartsWith("geology body 0", go.Status);
            DigOutcome o = game.DigCutter(Shapes.Sphere(new Vector3d(2.25, 2.25, 2), 0.75, 6));
            Assert.False(o.Ok);
            Assert.StartsWith("geology body 0", o.Status);
            Assert.Equal(1, game.Failed);
            Assert.Equal(before, Shapes.Hash(bad.Mesh));
            Assert.Equal(0, game.Geo.OreMined);
        }

        [Fact]
        public void ChunkFailure_LeavesTheGeologyAlone()
        {
            var game = new GameWorld(8, 8, 4, 4);
            game.Geo = new Geology();
            Inclusion ore = game.Geo.Add(Mineral.Ore, CubeAt(2, 2, 2, 1));
            string before = game.Geo.Hash();
            DigOutcome o = game.DigCutter(OpenTriangle(1.5, 1.5, 2));        // the chunk Boolean refuses an open cutter
            Assert.False(o.Ok);
            Assert.DoesNotContain("geology", o.Status);                      // the chunk's failure is reported, the geology was not asked
            Assert.Equal(1, game.Failed);
            Assert.Equal(before, game.Geo.Hash());
            Assert.Equal(ore.Initial, ore.Remaining);
            Assert.Empty(o.GeoChanged);
        }

        [Fact]
        public void Ledger_RockIsIndependentlyTheCutterIntersectedWithTheSolidMinusTheBodies()
        {
            var game = new GameWorld(8, 8, 4, 4);
            game.Geo = new Geology();
            game.Geo.Add(Mineral.Ore, Geology.Body(new Vector3d(2, 2, 2), 1, 0.75, 0.5, 0.25, 6));
            game.Geo.Add(Mineral.Water, Geology.Body(new Vector3d(5, 2, 2), 0.5, 0.5, 0.5, 0, 5));
            foreach (var (x, r) in new[] { (2.0, 0.75), (5.0, 0.5), (3.5, 1.0), (2.5, 0.5) }) {
                DMesh3 cutter = Shapes.Sphere(new Vector3d(x, 2, 2), r, 6);
                double Inter(DMesh3 m) { var b = new ExactMeshBoolean(m, cutter, ExactMeshBoolean.Operations.Intersection); return b.Compute() && b.Result.TriangleCount > 0 ? Shapes.Volume(b.Result) : 0; }
                double solid = game.World.Chunks.Sum(Inter);                            // computed before the dig, by another route
                double oreIn = game.Geo.Items.Where(i => i.Kind == Mineral.Ore && !i.Empty).Sum(i => Inter(i.Mesh));
                double waterIn = game.Geo.Items.Where(i => i.Kind == Mineral.Water && !i.Empty).Sum(i => Inter(i.Mesh));
                DigOutcome o = game.DigCutter(Shapes.Sphere(new Vector3d(x, 2, 2), r, 6));
                Assert.True(o.Ok, o.Status);
                Assert.Equal(solid, o.Removed, 9);
                Assert.Equal(oreIn, o.Ore, 9);
                Assert.Equal(waterIn, o.Water, 9);
                Assert.Equal(solid - oreIn - waterIn, o.Rock, 9);
                Assert.True(o.Ore + o.Water <= o.Removed + 1e-12);
            }
        }

        [Fact]
        public void Apply_ScalesBitForBit_ByPowersOfTwo()
        {
            DMesh3 body = Geology.Body(new Vector3d(2, 2, 2), 1, 0.75, 0.5, 0.25, 6);
            DMesh3 cutter = Shapes.Sphere(new Vector3d(2.25, 2, 2), 0.75, 6);
            var g0 = new Geology(); g0.Add(Mineral.Ore, body);
            GeologyOutcome o0 = g0.Apply(cutter);
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact && x.Scale != 1)) {
                DMesh3 b = new DMesh3(body), c = new DMesh3(cutter);
                Shapes.Transform(b, s.Apply); Shapes.Transform(c, s.Apply);
                var g = new Geology(); g.Add(Mineral.Ore, b);
                GeologyOutcome o = g.Apply(c);
                Assert.Equal(o0.Ore * s.Scale * s.Scale * s.Scale, o.Ore);
                DMesh3 r0 = g0.Items[0].Mesh, r = g.Items[0].Mesh;
                Assert.Equal(r0.VertexCount, r.VertexCount);
                var expect = r0.VertexIndices().Select(v => s.Apply(r0.GetVertex(v))).OrderBy(v => v.x).ThenBy(v => v.y).ThenBy(v => v.z).ToList();
                var got = r.VertexIndices().Select(v => r.GetVertex(v)).OrderBy(v => v.x).ThenBy(v => v.y).ThenBy(v => v.z).ToList();
                Assert.Equal(expect, got);
            }
        }

        [Fact]
        public void Script_BoringThroughASeededGeology_KeepsTheLedger()
        {
            foreach (string seed in new[] { "7", "3" }) {
                string r = GeologyScript.Run("{\"Seed\":" + seed + ",\"Rings\":8}");
                Assert.Contains("rings=8 bad=0", r);
                Assert.Contains("chain=9fdf5710bf365c61 out=dc2ebde7852970cb", r);          // the world does not depend on the geology
                double Get(string key) => double.Parse(System.Text.RegularExpressions.Regex.Match(r, key + "=([0-9.E+-]+)").Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
                Assert.True(Get("ore") + Get("water") <= Get("removed") + 1e-9);
                Assert.Equal(Get("oreInitial"), Get("ore") + Get("oreLeft"), 8);              // every ore volume is mined or still in the ground
            }
        }

        [Fact]
        public void Seed3_WitnessesTheDifferenceVolumeDefect_AndTheRetryKeepsTheLedger()
        {
            // seed 3, ring 3, body 3: Difference(body, cutter) is closed and manifold but 1e-8 off in volume (reported as a library finding); the second route fixes it.
            // When the library is fixed this shows retries=0: update the pin then
            string r = GeologyScript.Run("{\"Seed\":3,\"Rings\":8}");
            Assert.Contains("rings=8 bad=0", r);
            Assert.Contains("retries=1", r);
        }

        [Fact]
        public void Script_Pinned_ToTheBrowserCheck()
        {
            string r = GeologyScript.Run("{\"Seed\":7,\"Rings\":8}");
            Assert.Contains("rock=10.5572137107 ore=0.863693037659 water=1.14769194519 breaches=1 retries=0", r);
            Assert.Contains("geoHash=47f8a0b18e31db90", r);
        }
    }

}
