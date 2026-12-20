// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.IO;
using System.Threading;
using g3;
using g3cli.Sculptor;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class SculptRenderTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public SculptRenderTests(TestMeshes meshes) { m = meshes; }

        static void AssertOk(int exit, System.Text.Json.Nodes.JsonObject r)
        {
            Assert.True(exit == 0, $"expected exit 0, got {exit}: {r?.ToJsonString()}");
            Assert.Equal("ok", S(r["code"]));
        }

        [Fact]
        public void Show_WritesDeterministic4ViewPng_AndValidHeader()
        {
            string session = m.Path_("render_canary.json");
            string pngA = m.Path_("render_a.png");
            string pngB = m.Path_("render_b.png");

            var (e, r) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[20,14,10],\"center\":[0,0,5]}}");
            AssertOk(e, r);
            (e, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"subtract\",\"params\":{\"primitive\":\"cylinder\",\"params\":{\"radius\":3,\"height\":20,\"segments\":24,\"centered\":true},\"transform\":{\"translate\":[0,0,5]}}}");
            AssertOk(e, r);

            var (ea, ra) = Run("sculpt", "show", session, "--image", pngA, "--size", "256");
            var (eb, rb) = Run("sculpt", "show", session, "--image", pngB, "--size", "256");
            AssertOk(ea, ra);
            AssertOk(eb, rb);

            Assert.Equal(256, I(ra["image_width"]));
            Assert.Equal(256, I(ra["image_height"]));
            byte[] bytesA = File.ReadAllBytes(pngA);
            byte[] bytesB = File.ReadAllBytes(pngB);
            Assert.Equal(bytesA, bytesB);
            Assert.True(bytesA.Length > 500);

            // Verify PNG signature, IHDR width/height, and IEND trailer.
            Assert.Equal(new byte[] { 137, 80, 78, 71, 13, 10, 26, 10 }, bytesA[..8]);
            Assert.Equal((byte)'I', bytesA[12]);
            Assert.Equal((byte)'H', bytesA[13]);
            Assert.Equal((byte)'D', bytesA[14]);
            Assert.Equal((byte)'R', bytesA[15]);
            int w = (bytesA[16] << 24) | (bytesA[17] << 16) | (bytesA[18] << 8) | bytesA[19];
            int h = (bytesA[20] << 24) | (bytesA[21] << 16) | (bytesA[22] << 8) | bytesA[23];
            Assert.Equal(256, w);
            Assert.Equal(256, h);
            Assert.Equal((byte)'I', bytesA[^8]);
            Assert.Equal((byte)'E', bytesA[^7]);
            Assert.Equal((byte)'N', bytesA[^6]);
            Assert.Equal((byte)'D', bytesA[^5]);
        }

        [Fact]
        public void Show_ReportsAccurateThinWallThickness_AndRespectsCaps()
        {
            string session = m.Path_("render_plate.json");
            // 20 x 20 x 3 mm flat slab => ray wall thickness = 3.0 mm
            var (e, r) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[20,20,3]}}");
            AssertOk(e, r);

            (e, r) = Run("sculpt", "show", session);
            AssertOk(e, r);
            Assert.True(Math.Abs(D(r["min_wall_thickness"]) - 3.0) < 1e-6, $"expected 3.0, got {r["min_wall_thickness"]}");
            Assert.Null(r["wall_thickness_skipped_reason"]);
            Assert.Equal("ray", S(r["metrics"]["wall_thickness_method"]));

            // Cap skips wall thickness cleanly
            (e, r) = Run("sculpt", "show", session, "--wall-max-triangles", "4");
            AssertOk(e, r);
            Assert.Null(r["min_wall_thickness"]);
            Assert.Contains("wall_max_triangles", S(r["wall_thickness_skipped_reason"]));

            // Explicit disable skips cleanly
            (e, r) = Run("sculpt", "show", session, "--no-wall-thickness");
            AssertOk(e, r);
            Assert.Null(r["min_wall_thickness"]);
            Assert.Contains("no_wall_thickness", S(r["wall_thickness_skipped_reason"]));
        }

        [Fact]
        public void Renderer_IgnoresUnusedFarVertex_WhenFraming()
        {
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(5, 5, 5)) };
            DMesh3 clean = gen.Generate().MakeDMesh();
            DMesh3 withFar = new DMesh3(clean, true, false, false, false);
            withFar.AppendVertex(new Vector3d(1e6, 1e6, 1e6));

            byte[] pngClean = SculptRenderer.RenderQuadViewPng(clean, 256, CancellationToken.None);
            byte[] pngFar = SculptRenderer.RenderQuadViewPng(withFar, 256, CancellationToken.None);
            Assert.Equal(pngClean, pngFar);
        }

        [Fact]
        public void Show_RejectsInvalidImageFormatAndSize()
        {
            string session = m.Path_("render_bad.json");
            var (e, r) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10]}}");
            AssertOk(e, r);

            (e, r) = Run("sculpt", "show", session, "--image", m.Path_("bad.jpg"));
            Assert.NotEqual(0, e);
            Assert.Equal(ResultCodes.UnknownFormat, S(r["code"]));

            (e, r) = Run("sculpt", "show", session, "--size", "64");
            Assert.NotEqual(0, e);
            Assert.Equal(ResultCodes.InvalidArguments, S(r["code"]));
        }

        [Fact]
        public void Renderer_ProducesBitIdenticalPngAcrossExtremePow2Scales()
        {
            DMesh3 MakeBox(double scale) => new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(10 * scale, 7 * scale, 5 * scale))
            }.Generate().MakeDMesh();

            byte[] pngRef = SculptRenderer.RenderQuadViewPng(MakeBox(1.0), 256, CancellationToken.None);
            byte[] pngTiny = SculptRenderer.RenderQuadViewPng(MakeBox(Math.Pow(2.0, -160)), 256, CancellationToken.None);
            byte[] pngHuge = SculptRenderer.RenderQuadViewPng(MakeBox(Math.Pow(2.0, 125)), 256, CancellationToken.None);

            Assert.Equal(pngRef, pngTiny);
            Assert.Equal(pngRef, pngHuge);
        }
    }
}
