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
        [InlineData(20, 20, 6, 6, 8, 8)]
        [InlineData(10, 3, 1, 0, 8, 3)]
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
        public async Task LoadAsync_PlacesTilesBySouthWestCorner_CachesThem_AndLeavesFailuresTransparent()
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
        public async Task LoadAsync_OfflineWithCache_NeedsNoIndex_AndSerialEqualsParallel()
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
        public async Task MaterialLoad_FallsBackToLaterKeywords_RecordsSources_AndReusesTheCache()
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
        public async Task MaterialLoad_Offline_LeavesSlotsEmpty_AndNeverThrows()
        {
            Func<string, Task<byte[]>> dl = url => Task.FromResult<byte[]>(null);
            SurfaceMaterialSet set = await SurfaceMaterialStore.LoadAsync(_dir, dl);
            Assert.All(set.Jpeg, j => Assert.Null(j));
            Assert.All(set.Sources, s => Assert.Equal("", s));
        }
    }
}
