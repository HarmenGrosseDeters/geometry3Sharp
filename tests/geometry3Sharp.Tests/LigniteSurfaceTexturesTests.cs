using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> aerial photo tiles and CC0 material maps of the lignite demo (SurfaceTextures.cs). No network, no GPU: decoder and download are fakes. </summary>
    public class LigniteSurfaceTexturesTests : IDisposable
    {
        readonly string _dir = Path.Combine(Path.GetTempPath(), "g3_tex_" + Guid.NewGuid().ToString("N"));
        public void Dispose() { try { Directory.Delete(_dir, true); } catch (Exception) { } }

        [Theory]
        [InlineData(6, 6, 0, 0, 6, 6)]
        [InlineData(10, 10, 0, 0, 10, 10)]
        [InlineData(20, 20, 4, 4, 12, 12)]
        [InlineData(14, 3, 1, 0, 12, 3)]
        public void Window_IsCentredAndCapped(int tx, int ty, int ex0, int ey0, int enx, int eny)
        {
            OrthophotoStore.Window(tx, ty, out int x0, out int y0, out int nx, out int ny);
            Assert.Equal((ex0, ey0, enx, eny), (x0, y0, nx, ny));
        }

        [Fact]
        public void ParseIndex_KeepsTheNewestYearAndIgnoresOtherNames()
        {
            string json = "{\"files\":[{\"name\":\"dop10rgbi_32_324_5642_1_nw_2023.jp2\"},{\"name\":\"dop10rgbi_32_324_5642_1_nw_2025.jp2\"},"
                        + "{\"name\":\"dop10rgbi_32_325_5642_1_nw_2024.jp2\"},{\"name\":\"dgm1_32_326_5642_1_nw_2024.tif\"},{\"name\":\"dop10rgbi_32_32_5642_1_nw_2024.jp2\"}]}";
            var map = OrthophotoStore.ParseIndex(json);
            Assert.Equal(2, map.Count);
            Assert.Equal("dop10rgbi_32_324_5642_1_nw_2025.jp2", map[(324, 5642)]);
            Assert.Equal("dop10rgbi_32_325_5642_1_nw_2024.jp2", map[(325, 5642)]);
            Assert.Empty(OrthophotoStore.ParseIndex(null));
        }

        [Fact]
        public void ToTile_KeepsColourAndOrientation_AndIsRepeatable()
        {
            // 8 x 4 image: left half red, right half blue; top row green: row 0 must stay the top (north) row of the tile
            int w = 8, h = 4;
            var rgb = new byte[w * h * 3];
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x) {
                    int o = (y * w + x) * 3;
                    if (y == 0) rgb[o + 1] = 200; else if (x < w / 2) rgb[o] = 200; else rgb[o + 2] = 200;
                }
            byte[] t = OrthophotoStore.ToTile(rgb, w, h);
            Assert.Equal(OrthophotoStore.TexSize * OrthophotoStore.TexSize * 4, t.Length);
            int S = OrthophotoStore.TexSize;
            byte[] Px(int x, int y) => new[] { t[(y * S + x) * 4], t[(y * S + x) * 4 + 1], t[(y * S + x) * 4 + 2], t[(y * S + x) * 4 + 3] };
            Assert.Equal(new byte[] { 0, 200, 0, 255 }, Px(S / 4, 2));          // top: green
            Assert.Equal(new byte[] { 200, 0, 0, 255 }, Px(S / 8, S - 10));     // bottom left: red
            Assert.Equal(new byte[] { 0, 0, 200, 255 }, Px(S - S / 8, S - 10)); // bottom right: blue
            for (int rep = 0; rep < 3; ++rep) Assert.Equal(t, OrthophotoStore.ToTile(rgb, w, h));   // the parallel rows give the same bytes every run
        }

        // a fake decoder: the "file" is the tile's own name, the image is a flat colour that encodes it
        static bool FakeDecode(byte[] data, out int w, out int h, out byte[] rgb)
        {
            string name = Encoding.ASCII.GetString(data);
            w = 4; h = 4; rgb = null;
            if (name.Contains("BAD")) return false;
            var parts = name.Split('_');
            int e = int.Parse(parts[2]), n = int.Parse(parts[3]);
            rgb = new byte[w * h * 3];
            for (int i = 0; i < w * h; ++i) { rgb[3 * i] = (byte)(e % 256); rgb[3 * i + 1] = (byte)(n % 256); rgb[3 * i + 2] = 7; }
            return true;
        }

        static Func<string, Task<byte[]>> FakeDownload(List<string> log, params (int e, int n, string flag)[] tiles)
        {
            var names = tiles.Select(t => $"dop10rgbi_32_{t.e}_{t.n}_1_nw_2025{t.flag}.jp2").ToList();
            return url => {
                lock (log) log.Add(url);
                if (url == OrthophotoStore.IndexUrl)
                    return Task.FromResult(Encoding.UTF8.GetBytes("{\"files\":[" + string.Join(",", names.Select(n => "{\"name\":\"" + n.Replace("BAD", "") + "\"}")) + "]}"));
                string file = url.Substring(OrthophotoStore.TileUrlBase.Length);
                string flagged = names.FirstOrDefault(n => n.Replace("BAD", "") == file);
                return Task.FromResult(flagged == null ? null : Encoding.ASCII.GetBytes(flagged));
            };
        }

        [Fact]
        public void LoadAsync_PlacesTilesBySouthWestCorner_CachesThem_AndLeavesFailuresTransparent() => SyncAsync.Run(LoadAsync_PlacesTilesBySouthWestCorner_CachesThem_AndLeavesFailuresTransparentAsync);   // (#2752: no test method returns a Task)

        async Task LoadAsync_PlacesTilesBySouthWestCorner_CachesThem_AndLeavesFailuresTransparentAsync()
        {
            var log = new List<string>();
            // block origin 324000 / 5642000, 2 x 2 tiles: three tiles exist, the one at (325, 5643) is not in the index
            var dl = FakeDownload(log, (324, 5642, ""), (325, 5642, ""), (324, 5643, "BAD"));
            OrthoMosaic m = await OrthophotoStore.LoadAsync(324000, 5642000, 2, 2, _dir, FakeDecode, dl);
            Assert.Equal((0, 0, 2, 2), (m.Tx0, m.Ty0, m.Nx, m.Ny));
            Assert.Equal(2, m.ValidTiles);   // (324,5643) fails to decode, (325,5643) is missing
            int S = OrthophotoStore.TexSize;
            Assert.Equal(new byte[] { (324 % 256), (5642 % 256), 7, 255 }, m.Tiles[0].Take(4).ToArray());     // slot 0 = tx 0, ty 0
            Assert.Equal(new byte[] { (325 % 256), (5642 % 256), 7, 255 }, m.Tiles[1].Take(4).ToArray());     // slot 1 = tx 1, ty 0
            Assert.All(m.Tiles[2].Take(S * 4), b => Assert.Equal(0, b));                                        // failed decode: alpha 0
            Assert.All(m.Tiles[3].Take(S * 4), b => Assert.Equal(0, b));                                        // not in the index

            // second run: the two good tiles come from the cache, only the failed ones go to the server again
            var log2 = new List<string>();
            OrthoMosaic m2 = await OrthophotoStore.LoadAsync(324000, 5642000, 2, 2, _dir, FakeDecode, FakeDownload(log2, (324, 5642, ""), (325, 5642, ""), (324, 5643, "BAD")));
            Assert.DoesNotContain(log2, u => u.Contains("_324_5642_") || u.Contains("_325_5642_"));
            Assert.Equal(m.Tiles[0], m2.Tiles[0]);
            Assert.Equal(m.Tiles[1], m2.Tiles[1]);
        }

        [Fact]
        public void LoadAsync_OfflineWithCache_NeedsNoIndex_AndSerialEqualsParallel() => SyncAsync.Run(LoadAsync_OfflineWithCache_NeedsNoIndex_AndSerialEqualsParallelAsync);   // (#2752: no test method returns a Task)

        async Task LoadAsync_OfflineWithCache_NeedsNoIndex_AndSerialEqualsParallelAsync()
        {
            var log = new List<string>();
            var all = new[] { (324, 5642, ""), (325, 5642, ""), (324, 5643, ""), (325, 5643, "") };
            OrthoMosaic a = await OrthophotoStore.LoadAsync(324000, 5642000, 2, 2, _dir, FakeDecode, FakeDownload(log, all), null, 1);
            Func<string, Task<byte[]>> offline = url => throw new InvalidOperationException("offline: " + url);
            OrthoMosaic b = await OrthophotoStore.LoadAsync(324000, 5642000, 2, 2, _dir, FakeDecode, offline, null, 3);
            Assert.Equal(4, b.ValidTiles);
            for (int i = 0; i < 4; ++i) Assert.Equal(a.Tiles[i], b.Tiles[i]);
        }

        const string ApiJson = "{\"foundAssets\":[" +
            "{\"assetId\":\"Nope001\",\"downloadFolders\":{\"default\":{\"downloadFiletypeCategories\":{\"zip\":{\"downloads\":[{\"attribute\":\"2K-JPG\",\"downloadLink\":\"https://ambientcg.com/get?file=Nope001_2K-JPG.zip\"}]}}}}}," +
            "{\"assetId\":\"Evil002\",\"downloadFolders\":{\"default\":{\"downloadFiletypeCategories\":{\"zip\":{\"downloads\":[{\"attribute\":\"1K-JPG\",\"downloadLink\":\"https://example.org/x.zip\"}]}}}}}," +
            "{\"assetId\":\"Gravel021\",\"downloadFolders\":{\"default\":{\"downloadFiletypeCategories\":{\"zip\":{\"downloads\":[{\"attribute\":\"1K-JPG\",\"downloadLink\":\"https://ambientcg.com/get?file=Gravel021_1K-JPG.zip\"}]}}}}}]}";

        [Fact]
        public void PickDownload_TakesTheFirstOneKJpgOnAmbientCg()
        {
            var p = SurfaceMaterialStore.PickDownload(ApiJson);
            Assert.Equal(("Gravel021", "https://ambientcg.com/get?file=Gravel021_1K-JPG.zip"), p.Value);
            Assert.Null(SurfaceMaterialStore.PickDownload("{\"foundAssets\":[]}"));
            Assert.Null(SurfaceMaterialStore.PickDownload("not json"));
        }

        static byte[] Zip(params (string name, byte[] data)[] entries)
        {
            var ms = new MemoryStream();
            using (var za = new ZipArchive(ms, ZipArchiveMode.Create, true))
                foreach (var (name, data) in entries) { using var s = za.CreateEntry(name).Open(); s.Write(data, 0, data.Length); }
            return ms.ToArray();
        }

        [Fact]
        public void ExtractColor_ReturnsTheColourMapOnly()
        {
            byte[] zip = Zip(("Gravel021_1K-JPG_NormalGL.jpg", new byte[] { 1 }), ("Gravel021_1K-JPG_Color.jpg", new byte[] { 9, 9, 9 }), ("Gravel021.usdc", new byte[] { 2 }));
            Assert.Equal(new byte[] { 9, 9, 9 }, SurfaceMaterialStore.ExtractColor(zip));
            Assert.Null(SurfaceMaterialStore.ExtractColor(Zip(("x_Roughness.jpg", new byte[] { 1 }))));
            Assert.Null(SurfaceMaterialStore.ExtractColor(new byte[] { 1, 2, 3 }));
        }

        [Fact]
        public void MaterialLoad_FallsBackToLaterKeywords_RecordsSources_AndReusesTheCache() => SyncAsync.Run(MaterialLoad_FallsBackToLaterKeywords_RecordsSources_AndReusesTheCacheAsync);   // (#2752: no test method returns a Task)

        async Task MaterialLoad_FallsBackToLaterKeywords_RecordsSources_AndReusesTheCacheAsync()
        {
            byte[] zip = Zip(("M_1K-JPG_Color.jpg", new byte[] { 5, 6, 7 }));
            var calls = new List<string>();
            Func<string, Task<byte[]>> dl = url => {
                lock (calls) calls.Add(url);
                if (url.EndsWith("coal") || url.EndsWith("charcoal")) return Task.FromResult(Encoding.UTF8.GetBytes("{\"foundAssets\":[]}"));   // no coal, no charcoal
                if (url.Contains("/api/")) return Task.FromResult(Encoding.UTF8.GetBytes(ApiJson));
                return Task.FromResult(zip);
            };
            SurfaceMaterialSet set = await SurfaceMaterialStore.LoadAsync(_dir, dl);
            Assert.Equal(new[] { "sand", "gravel", "soil", "clay", "coal" }, set.Names);
            Assert.All(set.Jpeg, j => Assert.Equal(new byte[] { 5, 6, 7 }, j));   // coal: "coal" and "charcoal" find nothing, "asphalt" does
            Assert.Contains(calls, u => u.EndsWith("q=charcoal"));
            Assert.All(set.Sources, src => Assert.Contains("CC0 1.0", src));
            Assert.Contains("Gravel021", set.Sources[4]);

            // second run offline: everything comes from the cache, with the same source notes
            SurfaceMaterialSet again = await SurfaceMaterialStore.LoadAsync(_dir, url => throw new InvalidOperationException("offline: " + url));
            for (int i = 0; i < set.Jpeg.Length; ++i) { Assert.Equal(set.Jpeg[i], again.Jpeg[i]); Assert.Equal(set.Sources[i], again.Sources[i]); }
        }

        [Fact]
        public void MaterialLoad_Offline_LeavesSlotsEmpty_AndNeverThrows() => SyncAsync.Run(MaterialLoad_Offline_LeavesSlotsEmpty_AndNeverThrowsAsync);   // (#2752: no test method returns a Task)

        async Task MaterialLoad_Offline_LeavesSlotsEmpty_AndNeverThrowsAsync()
        {
            Func<string, Task<byte[]>> dl = url => Task.FromResult<byte[]>(null);
            SurfaceMaterialSet set = await SurfaceMaterialStore.LoadAsync(_dir, dl);
            Assert.All(set.Jpeg, j => Assert.Null(j));
            Assert.All(set.Sources, s => Assert.Equal("", s));
        }

        // a JP2 file: some boxes, then SOC, SIZ (length 8 here), a COM segment, COD with the given number of levels
        static byte[] FakeCodestream(int levels, bool falseMarkerBeforeSoc = true)
        {
            var l = new List<byte>();
            if (falseMarkerBeforeSoc) l.AddRange(new byte[] { 0, 0, 0, 12, 0x6A, 0x50, 0xFF, 0x52, 0x00, 0x0A, 1, 2, 3, 4, 5, 6, 7, 8, 9, 99 });   // an FF52 inside a box must not count
            l.AddRange(new byte[] { 0xFF, 0x4F, 0xFF, 0x51, 0x00, 0x08, 1, 2, 3, 4, 5, 6 });
            l.AddRange(new byte[] { 0xFF, 0x64, 0x00, 0x05, 1, 2, 3 });
            l.AddRange(new byte[] { 0xFF, 0x52, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x01, 0x00, (byte)levels, 4, 4, 0, 0 });
            return l.ToArray();
        }

        [Theory]
        [InlineData(8)]
        [InlineData(5)]
        [InlineData(0)]
        public void Jp2DecompositionLevels_ReadsTheCodMarkerOfTheCodestream(int levels)
        {
            Assert.Equal(levels, OrthophotoStore.Jp2DecompositionLevels(FakeCodestream(levels)));
            Assert.Equal(levels, OrthophotoStore.Jp2DecompositionLevels(FakeCodestream(levels, false)));
        }

        [Fact]
        public void Jp2DecompositionLevels_RefusesGarbage()
        {
            Assert.Equal(-1, OrthophotoStore.Jp2DecompositionLevels(null));
            Assert.Equal(-1, OrthophotoStore.Jp2DecompositionLevels(new byte[] { 1, 2, 3 }));
            Assert.Equal(-1, OrthophotoStore.Jp2DecompositionLevels(new byte[] { 0xFF, 0x4F, 0xFF, 0x51, 0x00, 0x08, 1, 2, 3, 4, 5, 6, 0xFF, 0x90, 0, 10 }));   // header ends at SOT, no COD
            var big = FakeCodestream(8, false); big[big.Length - 5] = 200;
            Assert.Equal(-1, OrthophotoStore.Jp2DecompositionLevels(big));
        }

        [Fact]
        public void LoadAsync_InALargeBlock_UsesTheCentredWindow_WithTheRightTileNames() => SyncAsync.Run(LoadAsync_InALargeBlock_UsesTheCentredWindow_WithTheRightTileNamesAsync);   // (#2752: no test method returns a Task)

        async Task LoadAsync_InALargeBlock_UsesTheCentredWindow_WithTheRightTileNamesAsync()
        {
            // 14 x 14 km block: the window is 12 x 12 starting at tile (1, 1), so slot 0 is the tile at (e0 + 1, n0 + 1) and slot 13 at (e0 + 2, n0 + 2)
            var log = new List<string>();
            var tiles = Enumerable.Range(0, 14).SelectMany(x => Enumerable.Range(0, 14).Select(y => (320 + x, 5640 + y, ""))).ToArray();
            OrthoMosaic m = await OrthophotoStore.LoadAsync(320000, 5640000, 14, 14, _dir, FakeDecode, FakeDownload(log, tiles));
            Assert.Equal((1, 1, 12, 12), (m.Tx0, m.Ty0, m.Nx, m.Ny));
            Assert.Equal(144, m.ValidTiles);
            Assert.Equal((byte)(321 % 256), m.Tiles[0][0]); Assert.Equal((byte)(5641 % 256), m.Tiles[0][1]);
            Assert.Equal((byte)(322 % 256), m.Tiles[13][0]); Assert.Equal((byte)(5642 % 256), m.Tiles[13][1]);
            Assert.Equal((byte)(332 % 256), m.Tiles[143][0]); Assert.Equal((byte)(5652 % 256), m.Tiles[143][1]);
        }

        [Fact]
        public void LoadAsync_RefusesACorruptCacheTile_AndRemembersFailuresForADay() => SyncAsync.Run(LoadAsync_RefusesACorruptCacheTile_AndRemembersFailuresForADayAsync);   // (#2752: no test method returns a Task)

        async Task LoadAsync_RefusesACorruptCacheTile_AndRemembersFailuresForADayAsync()
        {
            var log = new List<string>();
            var dl = FakeDownload(log, (324, 5642, ""), (325, 5642, "BAD"));
            await OrthophotoStore.LoadAsync(324000, 5642000, 2, 1, _dir, FakeDecode, dl);
            string good = OrthophotoStore.CachePath(_dir, 324, 5642), bad = OrthophotoStore.CachePath(_dir, 325, 5642);
            Assert.True(File.Exists(good)); Assert.False(File.Exists(bad)); Assert.True(File.Exists(bad + ".fail"));
            Assert.Empty(Directory.GetFiles(_dir, "*.tmp"));

            // the failed tile is not fetched again within a day; a truncated cache file is dropped and fetched again
            var log2 = new List<string>();
            File.WriteAllBytes(good, File.ReadAllBytes(good).Take(40).ToArray());
            OrthoMosaic m = await OrthophotoStore.LoadAsync(324000, 5642000, 2, 1, _dir, FakeDecode, FakeDownload(log2, (324, 5642, ""), (325, 5642, "BAD")));
            Assert.DoesNotContain(log2, u => u.Contains("_325_5642_"));
            Assert.Contains(log2, u => u.Contains("_324_5642_"));
            Assert.Equal(1, m.ValidTiles);

            // after a day the failed tile is tried again
            File.SetLastWriteTimeUtc(bad + ".fail", DateTime.UtcNow - OrthophotoStore.RetryAfterFailure - TimeSpan.FromMinutes(1));
            var log3 = new List<string>();
            await OrthophotoStore.LoadAsync(324000, 5642000, 2, 1, _dir, FakeDecode, FakeDownload(log3, (324, 5642, ""), (325, 5642, "BAD")));
            Assert.Contains(log3, u => u.Contains("_325_5642_"));
        }

        [Fact]
        public void LoadAsync_RefusesACacheTileOfTheWrongSize() => SyncAsync.Run(LoadAsync_RefusesACacheTileOfTheWrongSizeAsync);   // (#2752: no test method returns a Task)

        async Task LoadAsync_RefusesACacheTileOfTheWrongSizeAsync()
        {
            Directory.CreateDirectory(_dir);
            string path = OrthophotoStore.CachePath(_dir, 324, 5642);
            using (var fs = File.Create(path))
            using (var gz = new GZipStream(fs, CompressionLevel.Fastest))
                gz.Write(new byte[OrthophotoStore.TexSize * OrthophotoStore.TexSize * 4 + 1], 0, OrthophotoStore.TexSize * OrthophotoStore.TexSize * 4 + 1);   // one byte too many
            var log = new List<string>();
            OrthoMosaic m = await OrthophotoStore.LoadAsync(324000, 5642000, 1, 1, _dir, FakeDecode, FakeDownload(log, (324, 5642, "")));
            Assert.Equal(1, m.ValidTiles);
            Assert.Contains(log, u => u.Contains("_324_5642_"));   // dropped and fetched again
        }

        [Fact]
        public void AerialMaterialExtractor_ExtractsFiveSeamlessDeterministicClasses()
        {
            int ts = 256;
            var tile = new byte[ts * ts * 4];
            // Quadrant colours:
            // - Top-left  (x < 128, y < 128 -> north-west): bright sand (195,185,165)
            // - Top-right (x >= 128, y < 128 -> north-east, deep pit floor z=-160): dark charcoal coal (42,40,38)
            // - Bot-left  (x < 128, y >= 128 -> south-west): warm spoil (145,125,98)
            // - Bot-right (x >= 128, y >= 128 -> south-east, shallow z=+40): equally dark reddish shadow (68,36,30)
            // Both right-hand quadrants are dark, so coal extraction MUST pick top-right via north-up world-Y lookup (kills M7).
            for (int y = 0; y < ts; ++y)
                for (int x = 0; x < ts; ++x) {
                    int q = (y >= 128 ? 2 : 0) + (x >= 128 ? 1 : 0);
                    int grain = ((x * 37 + y * 17) & 15) - 8;
                    (int r, int g, int b) = q switch {
                        0 => (195 + grain, 185 + grain, 165 + grain), // bright sand
                        1 => (42 + grain, 40 + grain, 38 + grain),    // deep north coal (neutral dark)
                        2 => (145 + grain, 125 + grain, 98 + grain),  // warm spoil
                        _ => (68 + grain, 36 + grain, 30 + grain),    // shallow south dark reddish patch
                    };
                    int o = (y * ts + x) * 4;
                    tile[o] = (byte)Math.Clamp(r, 0, 255);
                    tile[o + 1] = (byte)Math.Clamp(g, 0, 255);
                    tile[o + 2] = (byte)Math.Clamp(b, 0, 255);
                    tile[o + 3] = 255;
                }
            var mosaic = new OrthoMosaic { Tx0 = 0, Ty0 = 0, Nx = 1, Ny = 1, TexSize = ts, Tiles = new[] { tile }, ValidTiles = 1 };
            Func<double, double, double> h = (wx, wy) => wx > 500 && wy > 500 ? -160.0 : 40.0;
            var d1 = AerialMaterialExtractor.Extract(mosaic, h, 100.0);
            var d2 = AerialMaterialExtractor.Extract(mosaic, h, 100.0);

            Assert.Equal(5, d1.Rgba.Length);
            for (int i = 0; i < 5; ++i) {
                Assert.NotNull(d1.Rgba[i]);
                Assert.Equal(AerialMaterialExtractor.OutSize * AerialMaterialExtractor.OutSize * 4, d1.Rgba[i].Length);
                Assert.Equal(d1.Rgba[i], d2.Rgba[i]); // deterministic across runs
            }
            // Sand (slot 0) must be markedly brighter than coal (slot 4), and coal must come from the neutral deep north quadrant (not reddish south)
            double MeanLum(byte[] rgba) {
                double s = 0;
                for (int i = 0; i < rgba.Length; i += 4) s += 0.299 * rgba[i] + 0.587 * rgba[i + 1] + 0.114 * rgba[i + 2];
                return s / (rgba.Length / 4);
            }
            double MeanRedMinusBlue(byte[] rgba) {
                double s = 0;
                for (int i = 0; i < rgba.Length; i += 4) s += rgba[i] - rgba[i + 2];
                return s / (rgba.Length / 4);
            }
            Assert.True(MeanLum(d1.Rgba[0]) > MeanLum(d1.Rgba[4]) + 60.0);
            Assert.True(MeanRedMinusBlue(d1.Rgba[4]) < 12.0, $"Coal patch came from wrong Y hemisphere (R-B={MeanRedMinusBlue(d1.Rgba[4]):F1})");
        }
    }
}
