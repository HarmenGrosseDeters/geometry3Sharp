using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The thickness check and the roof collapse of the tunnel digger demo (demos/G3Demos/Demos/TunnelStability.cs). </summary>
    public class TunnelStabilityTests
    {
        static GameWorld World() => new GameWorld(8, 8, 4, 4);

        static void Cavity(GameWorld g, double x0, double x1, double y0, double y1, double z0, double z1)
        {
            DigOutcome o = g.DigCutter(Shapes.Box(new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2), 2));
            Assert.True(o.Ok && o.ChunksSound, o.Status);
        }

        [Fact]
        public void ThinRoof_IsFlagged_AcrossAChunkSeam_WithItsExactThickness()
        {
            GameWorld g = World();
            Cavity(g, 2, 6, 2, 6, 2.5, 3.5);                                // the roof [3.5, 4] spans the chunk planes x = 4 and y = 4
            List<Overhang> roofs = Stability.Find(g.World, 1.0);
            Assert.Single(roofs);
            Assert.Equal(0.5, roofs[0].MinThickness, 12);
            Assert.Equal(new Vector3d(2, 2, 3.4375), roofs[0].Block.Min);   // footprint of the roof, bottom 1/16 below the ceiling
            Assert.Equal(new Vector3d(6, 6, 4), roofs[0].Block.Max);
        }

        [Fact]
        public void Limit_IsStrict_AndDeepOrFloorFacesAreNeverFlagged()
        {
            GameWorld g = World();
            Cavity(g, 2, 6, 2, 6, 2.5, 3.5);
            Assert.Empty(Stability.Find(g.World, 0.5));                     // thickness 0.5 is not below the limit 0.5
            Assert.Single(Stability.Find(g.World, 0.5625));
            GameWorld deep = World();
            Cavity(deep, 2, 6, 2, 6, 0.5, 1.5);                             // roof 2.5 thick, floor 0.5 thick: only ceilings count
            Assert.Empty(Stability.Find(deep.World, 1.0));
            Assert.Single(Stability.Find(deep.World, 3.0));
            Assert.Empty(Stability.Find(World().World, 10));                // an undisturbed block has no ceiling
        }

        [Fact]
        public void Collapse_CutsExactlyTheRoofBlock_AndTheRubbleIsWhatTheWorldLost()
        {
            GameWorld g = World();
            Cavity(g, 2, 6, 2, 6, 2.5, 3.5);
            double before = g.World.Chunks.Sum(Shapes.Volume);
            CollapseOutcome c = Stability.Collapse(g, Stability.Find(g.World, 1.0)[0]);
            Assert.True(c.Ok, c.Status);
            Assert.Equal(8, c.Volume, 9);                                   // 4 x 4 x 0.5
            Assert.Equal(c.Volume, c.RubbleVolume, 9);
            Assert.Equal(before - 8, g.World.Chunks.Sum(Shapes.Volume), 9);
            foreach (DMesh3 r in c.Rubble) { MeshCheck m = MeshCheck.Of(r, false); Assert.True(m.Closed && m.Manifold && m.Volume > 0); }
            Assert.Empty(Stability.Find(g.World, 1.0));                     // the roof is gone: the cavity is open to the sky
            Assert.True(g.World.Chunks.All(m => MeshCheck.Of(m, false).Closed));
        }

        [Fact]
        public void CurvedRoof_Collapses_WithTheLedgerBalanced()
        {
            GameWorld g = World();
            Assert.True(g.DigCutter(Shapes.Sphere(new Vector3d(3, 3, 3.1), 0.75, 8)).Ok);
            List<Overhang> roofs = Stability.Find(g.World, 0.75);
            Assert.Single(roofs);
            Assert.True(roofs[0].Triangles.Count > 4);
            double before = g.World.Chunks.Sum(Shapes.Volume);
            List<CollapseOutcome> all = Stability.CollapseAll(g, 0.75);
            Assert.NotEmpty(all);
            Assert.All(all, c => Assert.True(c.Ok, c.Status));
            Assert.Equal(before - all.Sum(c => c.Volume), g.World.Chunks.Sum(Shapes.Volume), 9);
            Assert.Empty(Stability.Find(g.World, 0.75));
        }

        [Fact]
        public void TwoRoofs_AreTwoOverhangs_AndCollapseAllClearsBoth()
        {
            GameWorld g = new GameWorld(16, 8, 4, 4);
            Cavity(g, 1, 3, 2, 4, 2.5, 3.5);
            Cavity(g, 11, 14, 2, 4, 2.5, 3.5);
            Assert.Equal(2, Stability.Find(g.World, 1.0).Count);
            List<CollapseOutcome> all = Stability.CollapseAll(g, 1.0);
            Assert.Equal(2, all.Count);
            Assert.Equal(2 * 2 * 0.5 + 3 * 2 * 0.5, all.Sum(c => c.Volume), 9);
            Assert.Empty(Stability.Find(g.World, 1.0));
        }

        [Fact]
        public void StackedRoofs_AreOneOverhang_AndFallTogether()
        {
            GameWorld g = World();
            Cavity(g, 2, 6, 2, 6, 3, 3.5);                                  // roof 0.5
            Cavity(g, 2, 6, 2, 6, 1, 2);                                    // roof 1.0 below the first cavity's floor
            Assert.Single(Stability.Find(g.World, 1.5));                    // both roofs share a footprint: one block, from the lower ceiling to the surface
            List<CollapseOutcome> all = Stability.CollapseAll(g, 1.5);
            Assert.Single(all);
            Assert.True(all[0].Ok, all[0].Status);
            Assert.Equal(16 * 1.5, all[0].Volume, 9);                       // the rock of [2,3] and [3.5,4] over the footprint
            Assert.Empty(Stability.Find(g.World, 1.5));
            Assert.Equal(8 * 8 * 4 - 16 * 0.5 - 16 * 1 - 16 * 1.5, g.World.Chunks.Sum(Shapes.Volume), 9);
        }

        [Fact]
        public void SeamFaceWithAVertexOffThePlane_IsNotARoof()
        {
            // a Boolean leaves vertices a few 1e-7 off a chunk plane; the exact seam test of the world then shows the interface face although it separates two solid chunks
            var w = new ChunkedWorld(8, 8, 8, 4);
            DMesh3 upper = w.Chunks[w.Index(0, 0, 1)];
            int tid = upper.TriangleIndices().First(t => { Index3i i = upper.GetTriangle(t); return upper.GetVertex(i.a).z == 4 && upper.GetVertex(i.b).z == 4 && upper.GetVertex(i.c).z == 4; });
            Assert.Equal(MeshResult.Ok, upper.PokeTriangle(tid, new Vector3d(1.0 / 3, 1.0 / 3, 1.0 / 3), out DMesh3.PokeTriangleInfo info));
            Vector3d p = upper.GetVertex(info.new_vid);
            upper.SetVertex(info.new_vid, new Vector3d(p.x, p.y, 4 + 3e-7));
            Assert.True(w.VisibleTriangles(w.Index(0, 0, 1)).Count > 8, "the exact test shows the poked interface face (else this test checks nothing)");
            Assert.Empty(Stability.Find(w, 5.0));
        }

        [Fact]
        public void RoofFlushWithAChunkPlane_IsFlagged()
        {
            // the roof of a cavity whose top lies exactly in the chunk plane z = 4 is the untouched bottom face of the chunk above: two big triangles whose centroids lie in the
            // lower chunk's face around the hole (the centroid rule of ChunkedWorld.VisibleTriangles hides them)
            var g = new GameWorld(8, 8, 8, 4);
            Cavity(g, 2, 5, 2, 5, 2, 4);
            List<Overhang> roofs = Stability.Find(g.World, 4.5);
            Assert.Single(roofs);
            Assert.Equal(4.0, roofs[0].MinThickness, 12);
            Assert.Empty(Stability.Find(g.World, 4.0));
            double before = g.World.Chunks.Sum(Shapes.Volume);
            CollapseOutcome c = Stability.Collapse(g, roofs[0]);
            Assert.True(c.Ok, c.Status);
            Assert.Equal(9 * 4, c.Volume, 9);                                // 3 x 3 over the footprint, 4 high
            Assert.Equal(before - 36, g.World.Chunks.Sum(Shapes.Volume), 9);
        }

        [Fact]
        public void FaceOffThePlaneByMoreThanTheTolerance_IsRealSurface()
        {
            var w = new ChunkedWorld(8, 8, 8, 4);
            DMesh3 upper = w.Chunks[w.Index(0, 0, 1)];
            int tid = upper.TriangleIndices().First(t => { Index3i i = upper.GetTriangle(t); return upper.GetVertex(i.a).z == 4 && upper.GetVertex(i.b).z == 4 && upper.GetVertex(i.c).z == 4; });
            Assert.Equal(MeshResult.Ok, upper.PokeTriangle(tid, new Vector3d(1.0 / 3, 1.0 / 3, 1.0 / 3), out DMesh3.PokeTriangleInfo info));
            Vector3d p = upper.GetVertex(info.new_vid);
            double tol = Stability.PlaneTolerance(w);
            Assert.InRange(tol, 4e-7, 2e-6);                                 // above the offsets seen (3.8e-7), far below 1e-5
            upper.SetVertex(info.new_vid, new Vector3d(p.x, p.y, 4 + 1e-4));  // a real, if small, step in the chunk's bottom face
            Assert.NotEmpty(Stability.Find(w, 5.0));
            upper.SetVertex(info.new_vid, new Vector3d(p.x, p.y, 4 + tol / 2));
            Assert.Empty(Stability.Find(w, 5.0));
        }

        [Fact]
        public void Find_IsRepeatable_AndScalesWithPowersOfTwo()
        {
            GameWorld g = World();
            Cavity(g, 2, 6, 2, 6, 2.5, 3.5);
            Overhang a = Stability.Find(g.World, 1.0)[0], b = Stability.Find(g.World, 1.0)[0];
            Assert.Equal(a.MinThickness, b.MinThickness);
            Assert.Equal(a.Triangles, b.Triangles);
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact && x.Scale != 1)) {
                var gs = new GameWorld(8 * s.Scale, 8 * s.Scale, 4 * s.Scale, 4 * s.Scale);
                gs.DigCutter(Shapes.Box(new Vector3d(4 * s.Scale, 4 * s.Scale, 3 * s.Scale), new Vector3d(2 * s.Scale, 2 * s.Scale, 0.5 * s.Scale), 2));
                List<Overhang> r = Stability.Find(gs.World, 1.0 * s.Scale);
                Assert.Single(r);
                Assert.Equal(a.MinThickness * s.Scale, r[0].MinThickness);
                Assert.Equal(a.Triangles.Count, r[0].Triangles.Count);
            }
        }

        [Fact]
        public void Script_ShallowTunnel_CollapsesAndTheLedgerBalances()
        {
            string r = StabilityScript.Run("{\"Depth\":0.5}");
            Assert.Contains("bad=0 flagged=1", r);
            Assert.Contains("notOk=0", r);
            Assert.Contains("left=0", r);
            double Get(string key) => double.Parse(System.Text.RegularExpressions.Regex.Match(r, key + "=([0-9.E+-]+)").Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
            Assert.Equal(Get("fell"), Get("worldDelta"), 8);
            Assert.True(Get("fell") > 5);
            Assert.Contains("flagged=0", StabilityScript.Run("{\"Depth\":3}"));
        }

        [Fact]
        public void Script_Pinned_ToTheBrowserCheck()
        {
            string r = StabilityScript.Run("{\"Depth\":0.5}");
            Assert.Contains("fell=25.0817334942 worldDelta=25.0817334942 left=0 chain=6e03fbec8c710e18 out=20161458088770f8", r);
        }
    }
}
