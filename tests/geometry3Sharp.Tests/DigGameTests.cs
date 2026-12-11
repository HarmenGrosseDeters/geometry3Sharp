using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The tunnel digger demo's game state (demos/G3Demos/Demos/DigGame.cs): brushes, seam hiding, the scripted sequence pinned against the browser check. </summary>
    public class DigGameTests
    {
        static int VisibleSeamTriangles(ChunkedWorld w, int idx)
        {
            DMesh3 m = w.Chunks[idx];
            int n = 0;
            foreach (int tid in w.VisibleTriangles(idx)) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                if ((a.x == b.x && b.x == c.x && a.x == 4) || (a.y == b.y && b.y == c.y && a.y == 4)) ++n;
            }
            return n;
        }

        [Fact]
        public void FreshWorld_HidesExactlyTheSharedFaces()
        {
            var w = new ChunkedWorld(8, 8, 4, 4);
            // each chunk has two faces (4 triangles) towards its neighbours: 12 - 4 drawn
            for (int i = 0; i < 4; ++i)
                Assert.Equal(8, w.VisibleTriangles(i).Count);
        }

        [Fact]
        public void DigAcrossASeam_LeavesNoDrawnFaceInTheSeamPlane()
        {
            var w = new ChunkedWorld(8, 8, 4, 4);
            var failures = new List<string>();
            w.Dig(Shapes.Sphere(new Vector3d(4, 2, 2), 0.75, 7), true, failures);
            Assert.Empty(failures);
            Assert.True(w.VisibleTriangles(0).Count > 8);              // the cavity wall is drawn
            Assert.Equal(0, VisibleSeamTriangles(w, 0));
            Assert.Equal(0, VisibleSeamTriangles(w, 1));
        }

        [Fact]
        public void FlushBox_OpensTheNeighbour_AndItsFaceBecomesAWall()
        {
            var w = new ChunkedWorld(8, 8, 4, 4);
            var failures = new List<string>();
            w.Dig(Shapes.Box(new Vector3d(4.25, 2, 2), new Vector3d(0.25, 0.5, 0.5), 2), true, failures);
            Assert.Empty(failures);
            Assert.True(VisibleSeamTriangles(w, 0) > 0, "chunk 0's face towards the opened box is drawn");
            Assert.Equal(0, VisibleSeamTriangles(w, 2));                // an untouched pair stays hidden
        }

        [Theory]
        [InlineData(1, 0, 0, 0)]
        [InlineData(0, 1, 0, 1)]
        [InlineData(0, 0, -1, 2)]
        public void PipeBrush_RunsAlongTheDominantAxis_AndIsClosed(double dx, double dy, double dz, int axis)
        {
            DMesh3 m = GameWorld.MakeCutter(Brush.Pipe, new Vector3d(2, 2, 2), new Vector3d(dx, dy, dz));
            MeshCheck chk = MeshCheck.Of(m, false);
            Assert.True(chk.Closed && chk.Manifold && chk.Volume > 0);
            AxisAlignedBox3d b = m.GetBounds();
            Assert.Equal(1.0, b.Max[axis] - b.Min[axis], 12);           // the length
            Assert.Equal(1.0, b.Max[(axis + 1) % 3] - b.Min[(axis + 1) % 3], 12);   // the diameter
        }

        [Fact]
        public void Snap_PutsPositionsOnTheSixteenthGrid()
        {
            Assert.Equal(1.0625, GameWorld.Snap(1.07));
            DMesh3 a = GameWorld.MakeCutter(Brush.SphereSmall, new Vector3d(2.01, 2.02, 2.03), Vector3d.AxisZ);
            DMesh3 b = GameWorld.MakeCutter(Brush.SphereSmall, new Vector3d(2.0, 2.0, 2.0), Vector3d.AxisZ);
            Assert.Equal(Shapes.Hash(b), Shapes.Hash(a));
        }

        [Fact]
        public void ScriptedSequence_IsSound_AndPinnedToTheBrowserCheck()
        {
            string line = DigGameScript.Run("{\"Digs\":24}");
            Assert.Contains("failed=0 unsound=0", line);
            // the same hashes are pinned in demos/G3Demos/e2e/dig-game.mjs: the browser must give the same bits
            Assert.Contains("chain=94ee8c614753e39e out=28d1cae91ef01686", line);
            string again = DigGameScript.Run("{\"Digs\":24}");
            Assert.Equal(line.Substring(line.IndexOf("tris=")), again.Substring(again.IndexOf("tris=")));
        }

        [Fact]
        public void Dig_OutsideTheWorld_TouchesNothing_AndKeepsTheWorld()
        {
            var g = new GameWorld();
            string before = g.WorldHash();
            DigOutcome o = g.Dig(Brush.SphereSmall, new Vector3d(-5, -5, 3), Vector3d.AxisZ);
            Assert.True(o.Ok);
            Assert.Empty(o.Touched);
            Assert.Equal(before, g.WorldHash());
            Assert.Equal(1, g.Digs);
        }

        [Fact]
        public void Render_DropsHiddenFaces_AndColoursByStrata()
        {
            var g = new GameWorld(8, 8, 4, 4);
            RenderMesh r = g.Render(0);
            Assert.Equal(8 * 3, r.indices.Length);
            Assert.Equal(r.positions.Length, r.colors.Length);
            Assert.NotEqual(GameWorld.Stratum(0.5), GameWorld.Stratum(1.5));
            Assert.Equal(GameWorld.Stratum(0.5), GameWorld.Stratum(4.5));
        }
    }
}
