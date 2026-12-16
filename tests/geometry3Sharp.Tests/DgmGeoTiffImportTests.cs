using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The GeoTIFF import of LigniteDesktop (no WPF): NRW DGM1 tiles, built procedurally in memory (no terrain file is committed).
    /// The import is not a library operation, so there is no Similarity.All() invariance test; reuse and determinism are tested.
    /// </summary>
    public class DgmGeoTiffImportTests
    {
        const int N = DgmTileStore.TileSize;

        // north-first raster, 1000 x 1000, a slope that differs in x and y and per tile (so a flipped or swapped tile shows)
        static double[] Raster(int tileE, int tileN, Func<int, int, double> northFirst = null)
        {
            var v = new double[N * N];
            for (int r = 0; r < N; ++r)
                for (int c = 0; c < N; ++c)
                    v[r * N + c] = northFirst != null ? northFirst(r, c) : 100.0 + 5.0 * tileE + 9.0 * tileN + 0.01 * c + 0.02 * (N - 1 - r);
            return v;
        }

        static byte[] Tile(int eKm, int nKm, double[] vals = null, ushort compression = 1, int tile = 0, string gdalNoData = null, double cell = 1.0, int nx = N, int ny = N)
            => GeoTiffReaderTests.BuildGeoTiff(true, nx, ny, vals ?? Raster(eKm % 10, nKm % 10),
                compression: compression, rowsPerStrip: tile > 0 ? 0 : 100, tileW: tile, tileH: tile,
                pixelScale: new[] { cell, cell, 0.0 },
                tiepoint: new[] { 0.0, 0.0, 0.0, eKm * 1000.0, (nKm + 1) * 1000.0, 0.0 }, gdalNoData: gdalNoData);

        static DgmGeoTiffImportResult Load(params (string, byte[])[] f) => DgmGeoTiffImport.Load(f);

        [Fact]
        public void SingleTile_PlacesHeightsNorthUpAndSetsOrigin()
        {
            var res = Load(("dgm1_32_324_5642_1_nw_2021.tif", Tile(324, 5642)));
            Assert.True(res.Ok, res.Refusal);
            var s = res.Store;
            Assert.Equal(1, s.TilesX); Assert.Equal(1, s.TilesY);
            Assert.Equal(324000.0, s.OriginEasting); Assert.Equal(5642000.0, s.OriginNorthing);
            Assert.Equal(0, res.NoDataSamples);
            // world (x, y): x east, y north from the south-west corner; node (c, r) is the cell centre (c + .5, N - 1 - r + .5)
            foreach (var (c, r) in new[] { (0, 0), (999, 0), (0, 999), (999, 999), (123, 456) }) {
                double expect = 100.0 + 5.0 * 4 + 9.0 * 2 + 0.01 * c + 0.02 * (N - 1 - r);
                Assert.InRange(s.SampleHeight(c + 0.5, N - 1 - r + 0.5), expect - 0.03, expect + 0.03);
            }
            Assert.Contains("32_324_5642", s.Summary);
        }

        [Fact]
        public void TwoTiles_FormOneBlock_InAnyFileOrder()
        {
            var a = ("a.tif", Tile(324, 5642)); var b = ("b.tif", Tile(325, 5642)); var c = ("c.tif", Tile(324, 5643)); var d = ("d.tif", Tile(325, 5643));
            var r1 = Load(a, b, c, d); var r2 = Load(d, c, b, a);
            Assert.True(r1.Ok, r1.Refusal); Assert.True(r2.Ok, r2.Refusal);
            Assert.Equal(2, r1.Store.TilesX); Assert.Equal(2, r1.Store.TilesY);
            for (int i = 0; i < r1.Store.Tiles.Length; ++i)
                Assert.True(r1.Store.Tiles[i].AsSpan().SequenceEqual(r2.Store.Tiles[i]), "tile " + i);
            // tile (1, 0) is the east one: its first node is higher by 5 m (tileE differs by 1) against tile (0, 0)
            double w = r1.Store.SampleHeight(1000.5 + 0, 0.5 + 999) - r1.Store.SampleHeight(0.5, 0.5 + 999);
            Assert.InRange(w, 5.0 - 0.05, 5.0 + 0.05);
            double n = r1.Store.SampleHeight(0.5, 1000.5) - r1.Store.SampleHeight(0.5, 0.5);
            Assert.InRange(n, 9.0 + 0.0 - 0.1, 9.0 + 0.0 + 20.0);   // tile (0, 1) is 9 m higher per tileN; the y slope inside a tile adds up to 20 m
        }

        [Fact]
        public void Deflate_AndTiledLayout_GiveTheSameStoreAsUncompressed()
        {
            var plain = Load(("p.tif", Tile(324, 5642)));
            var comp = Load(("d.tif", Tile(324, 5642, compression: 8, tile: 256)));
            Assert.True(plain.Ok && comp.Ok, plain.Refusal + comp.Refusal);
            Assert.True(plain.Store.Tiles[0].AsSpan().SequenceEqual(comp.Store.Tiles[0]));
        }

        [Fact]
        public void Reuse_LoadingTwiceGivesIdenticalStores()
        {
            var bytes = Tile(324, 5642);
            var a = Load(("t.tif", bytes)); var b = Load(("t.tif", bytes));
            Assert.Equal(a.Store.ZMin, b.Store.ZMin); Assert.Equal(a.Store.ZMax, b.Store.ZMax);
            Assert.True(a.Store.Tiles[0].AsSpan().SequenceEqual(b.Store.Tiles[0]));
        }

        [Fact]
        public void NoDataSamples_AreCounted_AndFilledWithTheLowestHeight()
        {
            var v = Raster(4, 2);
            v[10 * N + 20] = -9999.0; v[11 * N + 20] = double.NaN;
            var res = Load(("nd.tif", Tile(324, 5642, v, gdalNoData: "-9999")));
            Assert.True(res.Ok, res.Refusal);
            Assert.Equal(2, res.NoDataSamples);
            // node (20, row 10) is filled with zMin + 30 = the lowest valid height of the raster
            double low = 100.0 + 5.0 * 4 + 9.0 * 2;
            Assert.InRange(res.Store.SampleHeight(20.5, N - 1 - 10 + 0.5), low - 0.05, low + 0.05);
        }

        // The rows carry names, not tiles: MemberData is evaluated at discovery (`dotnet test --list-tests` too), and seven 1000 x 1000 tiles
        // as byte[] arguments made the listing of the whole test project slow, memory hungry and cut short, so a PR's new tests went
        // missing from the `new-tests-on-base` listing (#2927)
        public static IEnumerable<object[]> Refusals()
        {
            yield return new object[] { "wrong size", "samples" };
            yield return new object[] { "2 m cells", "cell size" };
            yield return new object[] { "off the 1 km grid", "1 km grid" };
            yield return new object[] { "BigTIFF", "not supported" };
            yield return new object[] { "integer samples", "not supported" };
            yield return new object[] { "no tiff", "not a valid GeoTIFF" };
            yield return new object[] { "too short", "truncated" };
            yield return new object[] { "all no data", "no valid elevation" };
        }

        static byte[] RefusalBytes(string what)
        {
            switch (what) {
                case "wrong size": return Tile(324, 5642, new double[12 * 9], nx: 12, ny: 9);
                case "2 m cells": return Tile(324, 5642, cell: 2.0);
                case "off the 1 km grid": return GeoTiffReaderTests.BuildGeoTiff(true, N, N, Raster(4, 2), rowsPerStrip: 100,
                    pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 324250.0, 5643000.0, 0.0 });
                case "BigTIFF": return GeoTiffReaderTests.BuildGeoTiff(true, N, N, Raster(4, 2), rowsPerStrip: 100, magic: 43,
                    pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 324000.0, 5643000.0, 0.0 });
                case "integer samples": return GeoTiffReaderTests.BuildGeoTiff(true, N, N, Raster(4, 2), bitsPerSample: 16, sampleFormat: 1, rowsPerStrip: 100,
                    pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 324000.0, 5643000.0, 0.0 });
                case "no tiff": return new byte[] { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 };
                case "too short": return new byte[] { 0x49, 0x49 };
                case "all no data": return Tile(324, 5642, Raster(4, 2, (r, c) => double.NaN));
                default: throw new ArgumentException(what);
            }
        }

        [Fact]
        public void RefusalRows_AreDiscoveredAsPlainStrings()
        {
            int n = 0;
            foreach (var row in Refusals()) { ++n; Assert.All(row, a => Assert.IsType<string>(a)); Assert.Equal(2, row.Length); }
            Assert.Equal(8, n);
        }

        [Theory]
        [MemberData(nameof(Refusals))]
        public void Refusals_AreOneMessageThatNamesTheFileAndWhatIsAccepted(string what, string expected)
        {
            var res = Load(("my_tile.tif", RefusalBytes(what)));
            Assert.False(res.Ok, what);
            Assert.Null(res.Store);
            if (what != "all no data") Assert.Contains("my_tile.tif", res.Refusal);
            Assert.Contains(expected, res.Refusal, StringComparison.OrdinalIgnoreCase);
            if (what != "all no data") Assert.Contains("Accepted", res.Refusal);
        }

        [Fact]
        public void GapDuplicateAndTooManyTiles_AreRefused()
        {
            var gap = Load(("a.tif", Tile(324, 5642)), ("b.tif", Tile(326, 5642)));
            Assert.False(gap.Ok); Assert.Contains("32_325_5642", gap.Refusal);
            var dup = Load(("a.tif", Tile(324, 5642)), ("b.tif", Tile(324, 5642)));
            Assert.False(dup.Ok); Assert.Contains("same tile", dup.Refusal);
            var many = Enumerable.Range(0, DgmGeoTiffImport.MaxTiles + 1).Select(i => ("t" + i, new byte[] { 0 })).ToArray();
            var m = DgmGeoTiffImport.Load(many);
            Assert.False(m.Ok); Assert.Contains("at most", m.Refusal);
            Assert.False(Load().Ok);
            Assert.False(DgmGeoTiffImport.Load(null).Ok);
            Assert.False(DgmGeoTiffImport.LoadFiles(null).Ok);
        }

        [Fact]
        public void LoadFiles_ReadsFromDisk_AndAMissingFileIsRefusedWithoutThePath()
        {
            string dir = Path.Combine(Path.GetTempPath(), "dgmimport_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                string ok = Path.Combine(dir, "ok.tif");
                File.WriteAllBytes(ok, Tile(324, 5642));
                var res = DgmGeoTiffImport.LoadFiles(new[] { ok });
                Assert.True(res.Ok, res.Refusal);
                var missing = DgmGeoTiffImport.LoadFiles(new[] { Path.Combine(dir, "gone.tif") });
                Assert.False(missing.Ok);
                Assert.Contains("gone.tif", missing.Refusal);
                Assert.DoesNotContain(dir, missing.Refusal);
            } finally {
                Directory.Delete(dir, true);
            }
        }
    }
}
