using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The chunked dig engine of the tunnel digger game demo (demos/G3Demos/Demos/DigChunks.cs, docs/internal/design/TUNNEL_DIGGER_GAME.md section 8).
    /// The cutters sit on dyadic positions, across chunk planes and with a face exactly in one (the coplanar case).
    /// </summary>
    public class DigChunksTests
    {
        static List<DMesh3> Cutters(double s = 1)
        {
            var list = new List<DMesh3> {
                Shapes.Sphere(new Vector3d(2, 2, 2), 0.75, 6),                                   // inside one chunk
                Shapes.Sphere(new Vector3d(4, 2, 2), 0.75, 7),                                   // centred on the plane x = 4 (a ring of vertices in the plane)
                Shapes.Box(new Vector3d(4.25, 6, 2), new Vector3d(0.25, 0.5, 0.5), 2),           // face x = 4 exactly in the chunk plane
                Shapes.Sphere(new Vector3d(4, 4, 2), 0.5, 7),                                    // on the line where four chunks meet
                Shapes.Sphere(new Vector3d(6, 2, 2), 0.5, 6),                                    // overlaps the previous digs: grows the surface
                Shapes.Box(new Vector3d(2, 2, 3.75), new Vector3d(0.5, 0.5, 0.5), 2),            // cuts through the top face z = 4 of the world
            };
            if (s != 1)
                foreach (DMesh3 m in list)
                    Shapes.Transform(m, v => v * s);
            return list;
        }

        static (ChunkedWorld w, List<string> failures) DigAll(double wx, double wy, double wz, double chunk, double s = 1, bool cull = true)
        {
            var w = new ChunkedWorld(wx * s, wy * s, wz * s, chunk * s);
            var failures = new List<string>();
            foreach (DMesh3 c in Cutters(s))
                w.Dig(c, cull, failures);
            return (w, failures);
        }

        static void AssertSound(ChunkedWorld w)
        {
            foreach (DMesh3 c in w.Chunks) {
                MeshCheck chk = MeshCheck.Of(c, false);
                Assert.True(chk.Closed && chk.WindingClosed, "chunk is closed");
                Assert.True(chk.Manifold, "chunk is manifold");
                Assert.True(chk.Finite, "chunk is finite");
            }
        }

        [Fact]
        public void ChunkedDigs_AreSound_AndMatchTheMonolithVolume()
        {
            var (chunked, f1) = DigAll(8, 8, 4, 4);
            var (mono, f2) = DigAll(8, 8, 4, 8);
            Assert.Empty(f1);
            Assert.Empty(f2);
            Assert.Equal(4, chunked.Chunks.Length);
            Assert.Single(mono.Chunks);
            AssertSound(chunked);
            AssertSound(mono);
            double vc = chunked.Chunks.Sum(c => Shapes.Volume(c)), vm = Shapes.Volume(mono.Chunks[0]);
            Assert.True(vm < 8 * 8 * 4 - 1, "the cutters removed material");
            Assert.True(Math.Abs(vc - vm) <= 1e-9 * vm, $"chunked volume {vc} vs monolith {vm}");
        }

        [Fact]
        public void FlushBoxDig_OpensTheChunkFace_InTheSeamPlane()
        {
            var w = new ChunkedWorld(8, 8, 4, 4);
            var failures = new List<string>();
            var box = Shapes.Box(new Vector3d(4.25, 2, 2), new Vector3d(0.25, 0.5, 0.5), 2);
            List<int> touched = w.Dig(box, true, failures);
            Assert.Empty(failures);
            Assert.Equal(new[] { 0, 1 }, touched);               // chunk 0 only touches the box, and is imprinted
            Assert.Equal(4 * 4 * 4 - 0.5 * 1 * 1, Shapes.Volume(w.Chunks[1]), 9);
            Assert.Equal(4 * 4 * 4, Shapes.Volume(w.Chunks[0]), 9);
            AssertSound(w);
        }

        [Fact]
        public void Cull_DoesNotChangeTheResult()
        {
            var (a, fa) = DigAll(8, 8, 4, 4, 1, true);
            var (b, fb) = DigAll(8, 8, 4, 4, 1, false);
            Assert.Empty(fa);
            Assert.Empty(fb);
            // a Boolean with a cutter that only touches a chunk face may split that face, so compare the volume, not the triangulation
            for (int i = 0; i < a.Chunks.Length; ++i) {
                Assert.Equal(Shapes.Volume(b.Chunks[i]), Shapes.Volume(a.Chunks[i]), 9);
            }
        }

        [Fact]
        public void Overlapping_IncludesChunksThatOnlyTouch()
        {
            var w = new ChunkedWorld(8, 8, 4, 4);
            Assert.Equal(new[] { 0 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(3, 1, 1), new Vector3d(3.5, 2, 2))));
            Assert.Equal(new[] { 0, 1 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(3, 1, 1), new Vector3d(4, 2, 2))));     // touches chunk 1 at x = 4
            Assert.Equal(new[] { 0, 1 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(4, 1, 1), new Vector3d(5, 2, 2))));     // flush with the plane: chunk 0 is imprinted
            Assert.Equal(new[] { 1 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(4.5, 1, 1), new Vector3d(5, 2, 2))));
            Assert.Equal(new[] { 0, 1, 2, 3 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(3, 3, 1), new Vector3d(5, 5, 2))));
            Assert.Empty(w.Overlapping(new AxisAlignedBox3d(new Vector3d(9, 1, 1), new Vector3d(10, 2, 2))));
        }

        [Fact]
        public void Overlapping_IncludesChunksTouchedInYAndZ()
        {
            var w = new ChunkedWorld(8, 8, 8, 4);          // index = (k * 2 + j) * 2 + i
            Assert.Equal(new[] { 0, 2 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 3, 1), new Vector3d(2, 4, 2))));      // touches the plane y = 4
            Assert.Equal(new[] { 0, 2 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 4, 1), new Vector3d(2, 5, 2))));      // flush from the other side: the chunk below is imprinted too
            Assert.Equal(new[] { 2 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 5, 1), new Vector3d(2, 6, 2))));        // inside the second row only
            Assert.Equal(new[] { 0, 4 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 1, 3), new Vector3d(2, 2, 4))));      // touches the plane z = 4
            Assert.Equal(new[] { 0, 4 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 1, 4), new Vector3d(2, 2, 5))));      // flush from above
        }

        [Fact]
        public void Overlapping_CoversTheZBound()
        {
            var w = new ChunkedWorld(8, 8, 8, 4);          // 2 x 2 x 2: index = (k * 2 + j) * 2 + i
            Assert.Equal(new[] { 0 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 1, 1), new Vector3d(2, 2, 3.5))));
            Assert.Equal(new[] { 4 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 1, 4.5), new Vector3d(2, 2, 6))));
            Assert.Equal(new[] { 0, 4 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 1, 3), new Vector3d(2, 2, 5))));
            Assert.Equal(new[] { 0, 1, 2, 3, 4, 5, 6, 7 }, w.Overlapping(new AxisAlignedBox3d(new Vector3d(3, 3, 3), new Vector3d(5, 5, 5))));
            Assert.Empty(w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 1, 9), new Vector3d(2, 2, 10))));
            Assert.Empty(w.Overlapping(new AxisAlignedBox3d(new Vector3d(1, 1, -2), new Vector3d(2, 2, -1))));
        }

        [Fact]
        public void SeamCutters_LieExactlyOnAGridPlane()
        {
            var p = new DigChunksParams();             // 24 x 24 x 8, chunk 4, radius 0.5, seam every 4th step
            var w = new ChunkedWorld(p.WorldX, p.WorldY, p.WorldZ, p.Chunk);
            uint rng = 12345;
            int boxes = 0, spheres = 0;
            for (int step = 3; step < 80; step += 4) {          // the seam steps: step % SeamEvery == SeamEvery - 1
                DMesh3 c = DigChunks.MakeCutter(p, w, true, step, ref rng);
                AxisAlignedBox3d b = c.GetBounds();
                if ((step / p.SeamEvery) % 2 == 0) {            // flush box: its x-min face is exactly in the plane
                    ++boxes;
                    Assert.Equal(0.0, b.Min.x % w.Cx);
                    Assert.True(b.Min.x > 0 && b.Min.x < p.WorldX);
                    Assert.Equal(p.Radius, b.Max.x - b.Min.x);
                } else {                                         // sphere centred in the plane
                    ++spheres;
                    double centre = (b.Min.x + b.Max.x) / 2;
                    Assert.True(Math.Abs(centre - Math.Round(centre / w.Cx) * w.Cx) < 1e-12, $"sphere centre {centre} is not on a plane");
                }
            }
            Assert.True(boxes > 3 && spheres > 3);
        }

        [Theory]
        [InlineData(-3)]
        [InlineData(5)]
        public void PowerOfTwoScale_GivesTheSameBits(int k)
        {
            double s = Math.Pow(2, k);
            var (a, fa) = DigAll(8, 8, 4, 4);
            var (b, fb) = DigAll(8, 8, 4, 4, s);
            Assert.Empty(fa);
            Assert.Empty(fb);
            for (int i = 0; i < a.Chunks.Length; ++i) {
                DMesh3 m = new DMesh3(a.Chunks[i]);
                Shapes.Transform(m, v => v * s);
                Assert.Equal(Shapes.Hash(m), Shapes.Hash(b.Chunks[i]));
                Assert.Equal(m.TriangleCount, b.Chunks[i].TriangleCount);
            }
        }

        [Fact]
        public void SeamTriangles_AreCountedOnInnerPlanesOnly()
        {
            var w = new ChunkedWorld(8, 8, 4, 4);
            // each of the 4 chunks has 2 triangles on each inner plane it touches (x = 4 or y = 4): 2 faces per chunk
            Assert.Equal(4 * 2 * 2, w.SeamTriangles());
        }

        [Fact]
        public void Run_IsDeterministic_AndReportsASoundWorld()
        {
            string json = "{\"WorldX\":8,\"WorldY\":8,\"WorldZ\":4,\"Chunk\":4,\"TargetTris\":1200,\"Digs\":6,\"Sides\":6,\"SeamEvery\":2}";
            string a = DigChunks.Run(json), b = DigChunks.Run(json);
            Assert.Contains("failed=0", a);
            Assert.Contains("chunksNotClosed=0 nonManifold=0", a);
            string Tail(string s) { int i = s.IndexOf("chain="); return s.Substring(i, s.IndexOf(" | ms/dig=") - i); }
            Assert.Equal(Tail(a), Tail(b));
            Assert.Contains("seam n=", a);
        }

        [Fact]
        public void Run_RejectsAGridThatDoesNotDivide() => Assert.StartsWith("dig-chunks: ", DigChunks.Run("{\"Chunk\":5}"));
    }
}
