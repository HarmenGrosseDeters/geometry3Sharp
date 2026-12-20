using System;
using System.IO;
using System.Text.Json.Nodes;
using g3;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class MiteredOffsetTerrainCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public MiteredOffsetTerrainCliTests(TestMeshes meshes) { m = meshes; }

        [Fact]
        public void MiteredOffset_OutwardBox_MatchesAnalyticVolume()
        {
            string input = m.Path_("mo_box.obj");
            string output = m.Path_("mo_box_out.obj");
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) };
            gen.Generate();
            StandardMeshWriter.WriteMesh(input, gen.MakeDMesh(), WriteOptions.Defaults);

            var (exit, r) = Run("mitered_offset", input, output, "--distance", "0.5", "--mode", "outward");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.Equal("success", S(r["offset_status"]));
            Assert.True(B(r["rounding_clean"]));
            Assert.True(B(r["mesh"]["closed"]));
            // 2x2x2 cube offset outward by 0.5 becomes 3x3x3 cube (volume 27)
            Assert.Equal(27.0, D(r["mesh"]["volume"]), 6);
            Assert.True(File.Exists(output));
        }

        [Fact]
        public void MiteredOffset_InvalidArgs_Refused()
        {
            string input = m.Path_("mo_in.obj"), output = m.Path_("mo_out.obj");
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) };
            gen.Generate();
            StandardMeshWriter.WriteMesh(input, gen.MakeDMesh(), WriteOptions.Defaults);

            Assert.Equal(2, Run("mitered_offset", input, output, "--distance", "-1").exit);
            Assert.Equal(2, Run("mitered_offset", input, output, "--distance", "0.5", "--miter-limit", "0.5").exit);
            Assert.Equal(2, Run("mitered_offset", input, output, "--distance", "0.5", "--max-pieces", "-1").exit);
            Assert.False(File.Exists(output));
        }

        [Fact]
        public void TerrainBasins_DetectsInteriorDepressionAndVolume()
        {
            // 5x5 grid with rim at z=2 and interior pit at (2,2) with z=0
            string path = m.Path_("basin.obj");
            int n = 5;
            var grid = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    grid[i, j] = (i == 2 && j == 2) ? 0.0 : 2.0;
            DMesh3 tin = grid.BuildMesh();
            StandardMeshWriter.WriteMesh(path, tin, WriteOptions.Defaults);

            var (exit, r) = Run("terrain_basins", path, "--closed-only", "--level", "2.0");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.True(I(r["closed_basin_count"]) >= 1);
            var basins = r["basins"].AsArray();
            Assert.NotEmpty(basins);
            JsonNode leaf = basins[0];
            Assert.True(B(leaf["is_leaf"]));
            Assert.Equal(0.0, D(leaf["min_height"]), 12);
            Assert.Equal(2.0, D(leaf["spill_level"]), 12);
            Assert.True(D(leaf["capacity"]) > 0.0);
            Assert.True(D(leaf["volume_below"]) > 0.0);
        }

        [Fact]
        public void Dgm_ReadsMinimalGeoTiffAutoAndExplicitFormat()
        {
            // Build a tiny 2x2 uncompressed float64 little-endian GeoTIFF inline.
            string tifPath = m.Path_("tiny.tif");
            File.WriteAllBytes(tifPath, BuildMinimalGeoTiff2x2());

            var (exit1, r1) = Run("dgm", tifPath);
            Assert.Equal(0, exit1);
            Assert.Equal(2, I(r1["nx"]));
            Assert.Equal(2, I(r1["ny"]));
            Assert.Equal(4, I(r1["valid_nodes"]));
            Assert.Equal(1.0, D(r1["z_min"]), 12);
            Assert.Equal(4.0, D(r1["z_max"]), 12);

            var (exit2, r2) = Run("dgm", tifPath, "--format", "geotiff");
            Assert.Equal(0, exit2);
            Assert.Equal(4, I(r2["valid_nodes"]));

            // Bad output_format=geotiff rejected until GeoTiffWriter is added.
            Assert.Equal(2, Run("dgm", tifPath, m.Path_("out.tif"), "--output-format", "geotiff").exit);
        }

        [Fact]
        public void Mcp_CallsMiteredOffsetAndTerrainBasins()
        {
            string boxPath = m.Path_("mcp_mo.obj");
            string outPath = m.Path_("mcp_mo_out.obj");
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) };
            gen.Generate();
            StandardMeshWriter.WriteMesh(boxPath, gen.MakeDMesh(), WriteOptions.Defaults);

            var server = new McpServer(new StringReader(""), new StringWriter());
            JsonNode call = server.Handle(new JsonObject {
                ["jsonrpc"] = "2.0",
                ["id"] = 1,
                ["method"] = "tools/call",
                ["params"] = new JsonObject {
                    ["name"] = "mitered_offset",
                    ["arguments"] = new JsonObject { ["input"] = boxPath, ["output"] = outPath, ["distance"] = 0.25 }
                }
            }.ToJsonString());
            Assert.False(B(call["result"]["isError"]));
            Assert.Equal(15.625, D(call["result"]["structuredContent"]["mesh"]["volume"]), 6);
        }

        static byte[] BuildMinimalGeoTiff2x2()
        {
            // Minimal valid classic TIFF (II, v42) with 2x2 float64 samples, ModelPixelScale, ModelTiepoint, GTRasterType=PixelIsPoint.
            double[] scale = { 1.0, 1.0, 0.0 };
            double[] tie = { 0.0, 0.0, 0.0, 0.0, 1.0, 0.0 };
            ushort[] geoKeys = { 1, 1, 0, 1, 1025, 0, 1, 2 };
            double[] pixels = { 3.0, 4.0, 1.0, 2.0 }; // top row (y=1): 3,4; bottom row (y=0): 1,2

            int entryCount = 13;
            int ifdStart = 8;
            int payloadStart = ifdStart + 2 + 12 * entryCount + 4;
            int scaleOff = payloadStart;
            int tieOff = scaleOff + 24;
            int geoOff = tieOff + 48;
            int dataOff = geoOff + 16;
            int total = dataOff + 32;

            var buf = new byte[total];
            using (var ms = new MemoryStream(buf))
            using (var w = new BinaryWriter(ms)) {
                w.Write((byte)'I'); w.Write((byte)'I'); w.Write((ushort)42); w.Write((uint)ifdStart);
                w.Write((ushort)entryCount);
                void Entry(ushort tag, ushort type, uint count, uint val) { w.Write(tag); w.Write(type); w.Write(count); w.Write(val); }
                Entry(256, 4, 1, 2);                   // ImageWidth
                Entry(257, 4, 1, 2);                   // ImageLength
                Entry(258, 3, 1, 64);                  // BitsPerSample
                Entry(259, 3, 1, 1);                   // Compression None
                Entry(273, 4, 1, (uint)dataOff);       // StripOffsets
                Entry(274, 3, 1, 1);                   // Orientation
                Entry(277, 3, 1, 1);                   // SamplesPerPixel
                Entry(278, 4, 1, 2);                   // RowsPerStrip
                Entry(279, 4, 1, 32);                  // StripByteCounts
                Entry(339, 3, 1, 3);                   // SampleFormat IEEE float
                Entry(33550, 12, 3, (uint)scaleOff);   // ModelPixelScaleTag
                Entry(33922, 12, 6, (uint)tieOff);     // ModelTiepointTag
                Entry(34735, 3, 8, (uint)geoOff);      // GeoKeyDirectoryTag
                w.Write((uint)0);
                foreach (double d in scale) w.Write(d);
                foreach (double d in tie) w.Write(d);
                foreach (ushort s in geoKeys) w.Write(s);
                foreach (double d in pixels) w.Write(d);
            }
            return buf;
        }
    }
}
