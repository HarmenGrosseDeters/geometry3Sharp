using System;
using System.IO;
using System.IO.Compression;
using System.Linq;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> GLO-30 reader and epoch difference of the lignite demo (docs/internal/design/LIGNITE_TIME_MODEL_VALIDATION.md, V2). No network. </summary>
    public class CopernicusDemTests
    {
        // reference values computed with PROJ (EPSG:4326 -> EPSG:25832)
        [Theory]
        [InlineData(9.0, 50.0, 500000.0, 5538630.702744345)]
        [InlineData(6.5, 50.9, 324210.55312168575, 5641681.697153746)]
        [InlineData(6.1, 50.3, 293477.7971464041, 5576009.784811689)]
        [InlineData(11.9, 47.5, 718400.9121415757, 5264806.435263051)]
        public void Utm32Inverse_MatchesProj_ToAMillimetre(double lon, double lat, double e, double n)
        {
            CopernicusDem.Utm32ToLonLat(e, n, out double lo, out double la);
            // 1e-8 degrees is about 1 mm
            Assert.InRange(lo - lon, -1e-8, 1e-8);
            Assert.InRange(la - lat, -1e-8, 1e-8);
        }

        [Fact]
        public void TileUrl_NamesTheTileByItsSouthWestCorner()
        {
            Assert.Equal("https://copernicus-dem-30m.s3.amazonaws.com/Copernicus_DSM_COG_10_N50_00_E006_00_DEM/Copernicus_DSM_COG_10_N50_00_E006_00_DEM.tif", CopernicusDem.TileUrl(50, 6));
            Assert.Contains("S03_00_W012_00", CopernicusDem.TileUrl(-3, -12));
        }

        /// <summary> A minimal classic little-endian GeoTIFF: tiled, deflate (zlib), optional floating-point predictor. </summary>
        static byte[] MakeTiff(float[,] z, int tile, bool predictor3, double west, double north, double d)
        {
            int h = z.GetLength(0), w = z.GetLength(1), tx = (w + tile - 1) / tile, ty = (h + tile - 1) / tile;
            var tiles = new byte[tx * ty][];
            for (int j = 0; j < ty; ++j)
                for (int i = 0; i < tx; ++i) {
                    var raw = new byte[tile * tile * 4];
                    for (int r = 0; r < tile; ++r) {
                        var row = new byte[tile * 4];
                        for (int c = 0; c < tile; ++c) {
                            int y = j * tile + r, x = i * tile + c;
                            float v = y < h && x < w ? z[y, x] : 0f;
                            byte[] b = BitConverter.GetBytes(v);   // little-endian
                            if (predictor3) { row[c] = b[3]; row[tile + c] = b[2]; row[2 * tile + c] = b[1]; row[3 * tile + c] = b[0]; }
                            else Array.Copy(b, 0, row, c * 4, 4);
                        }
                        if (predictor3) for (int k = row.Length - 1; k > 0; --k) row[k] = unchecked((byte)(row[k] - row[k - 1]));
                        Array.Copy(row, 0, raw, r * tile * 4, row.Length);
                    }
                    using var ms = new MemoryStream();
                    ms.WriteByte(0x78); ms.WriteByte(0x9C);
                    using (var ds = new DeflateStream(ms, CompressionLevel.Optimal, true)) ds.Write(raw, 0, raw.Length);
                    ms.Write(new byte[4], 0, 4);   // adler is not checked by the reader
                    tiles[j * tx + i] = ms.ToArray();
                }
            using var o = new MemoryStream(); var bw = new BinaryWriter(o);
            bw.Write((byte)'I'); bw.Write((byte)'I'); bw.Write((ushort)42); bw.Write(8u);
            // IFD at 8: 13 entries, then data
            int n = 13, ifdSize = 2 + n * 12 + 4, dataAt = 8 + ifdSize;
            int offTable = dataAt, cntTable = offTable + 4 * tiles.Length, scaleAt = cntTable + 4 * tiles.Length, tieAt = scaleAt + 24, tileAt = tieAt + 48;
            var offs = new uint[tiles.Length]; int pos = tileAt;
            for (int k = 0; k < tiles.Length; ++k) { offs[k] = (uint)pos; pos += tiles[k].Length; }
            void Tag(ushort id, ushort type, uint count, uint val) { bw.Write(id); bw.Write(type); bw.Write(count); bw.Write(val); }
            bw.Write((ushort)n);
            Tag(256, 4, 1, (uint)w); Tag(257, 4, 1, (uint)h); Tag(258, 3, 1, 32); Tag(259, 3, 1, 8);
            Tag(277, 3, 1, 1); Tag(317, 3, 1, predictor3 ? 3u : 1u); Tag(322, 4, 1, (uint)tile); Tag(323, 4, 1, (uint)tile);
            Tag(324, 4, (uint)tiles.Length, tiles.Length == 1 ? offs[0] : (uint)offTable); Tag(325, 4, (uint)tiles.Length, tiles.Length == 1 ? (uint)tiles[0].Length : (uint)cntTable);
            Tag(339, 3, 1, 3); Tag(33550, 12, 3, (uint)scaleAt); Tag(33922, 12, 6, (uint)tieAt);
            bw.Write(0u);
            if (tiles.Length > 1) { foreach (var f in offs) bw.Write(f); foreach (var t in tiles) bw.Write((uint)t.Length); }
            else { bw.Write(new byte[8]); }   // the single tile's offset and size are inline in the tags
            bw.Write(d); bw.Write(d); bw.Write(0.0);
            bw.Write(0.0); bw.Write(0.0); bw.Write(0.0); bw.Write(west); bw.Write(north); bw.Write(0.0);
            foreach (var t in tiles) bw.Write(t);
            return o.ToArray();
        }

        static float[,] Terrain(int w, int h)
        {
            var z = new float[h, w];
            for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) z[y, x] = (float)(100.0 + 7.25 * Math.Sin(x * 0.31) + 3.5 * Math.Cos(y * 0.17) + 0.001 * x * y - 250.0 * (x == 5 && y == 6 ? 1 : 0));
            return z;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Decode_ReturnsEverySample_BitForBit_ForTiledDeflate(bool predictor3)
        {
            var z = Terrain(37, 29);   // not a multiple of the tile size: partial tiles on both edges
            var dem = CopernicusDem.Decode(MakeTiff(z, 16, predictor3, 6.0, 51.0, 1.0 / 2400.0), out string err);
            Assert.True(dem != null, err);
            Assert.Equal(37, dem.Width); Assert.Equal(29, dem.Height);
            Assert.Equal(6.0, dem.West); Assert.Equal(51.0, dem.North);
            for (int y = 0; y < 29; ++y) for (int x = 0; x < 37; ++x) Assert.Equal(z[y, x], dem[x, y]);
        }

        // byte offset of the value field of IFD entry k (entry order of MakeTiff: 0 width, 1 height, 2 bits, 3 compression, 4 samples, 5 predictor, 6 tile w, 7 tile h, ...)
        static int ValueAt(int entry) => 8 + 2 + 12 * entry + 8;

        [Fact]
        public void Decode_ReadsAOneTileFile_AndRefusesWhatItDoesNotKnow_WithTheRightMessage()
        {
            var z = Terrain(8, 8);
            var good = CopernicusDem.Decode(MakeTiff(z, 8, false, 6, 51, 0.01), out string e0);
            Assert.True(good != null, e0);
            Assert.Equal(z[3, 4], good[4, 3]);

            Assert.Null(CopernicusDem.Decode(new byte[] { 1, 2, 3 }, out string e1)); Assert.NotNull(e1);

            var lzw = MakeTiff(z, 8, false, 6, 51, 0.01); lzw[ValueAt(3)] = 5;
            Assert.Null(CopernicusDem.Decode(lzw, out string e2)); Assert.Equal("compression 5 not supported", e2);

            var pred2 = MakeTiff(z, 8, false, 6, 51, 0.01); pred2[ValueAt(5)] = 2;
            Assert.Null(CopernicusDem.Decode(pred2, out string e4)); Assert.Equal("predictor 2 not supported", e4);

            var truncated = MakeTiff(z, 8, false, 6, 51, 0.01);
            Assert.Null(CopernicusDem.Decode(truncated.Take(truncated.Length - 30).ToArray(), out string e3)); Assert.Contains("outside the file", e3);
        }

        [Theory]
        [InlineData(6, 0)]      // tile width 0
        [InlineData(7, 0)]      // tile height 0
        [InlineData(6, 100000)] // tile width far beyond the accepted range
        [InlineData(0, 0)]      // raster width 0
        [InlineData(1, 200000)] // raster height beyond the accepted range
        public void Decode_ReturnsAnError_ForHostileHeaders_NeverThrows(int entry, int value)
        {
            var bytes = MakeTiff(Terrain(8, 8), 8, false, 6, 51, 0.01);
            BitConverter.GetBytes((uint)value).CopyTo(bytes, ValueAt(entry));
            var dem = CopernicusDem.Decode(bytes, out string err);
            Assert.Null(dem);
            Assert.False(string.IsNullOrEmpty(err));
        }

        [Fact]
        public void Decode_RefusesAHugeDeclaredRaster_WithoutAllocatingIt()
        {
            var bytes = MakeTiff(Terrain(8, 8), 8, false, 6, 51, 0.01);
            BitConverter.GetBytes(60000u).CopyTo(bytes, ValueAt(0));
            BitConverter.GetBytes(60000u).CopyTo(bytes, ValueAt(1));   // 3.6e9 samples
            Assert.Null(CopernicusDem.Decode(bytes, out string err));
            Assert.Contains("outside the accepted range", err);
        }

        [Fact]
        public void Sample_IsBilinearAtCellCentres_AndNaNOutsideOrNextToAVoid()
        {
            var z = new float[4, 4];
            for (int y = 0; y < 4; ++y) for (int x = 0; x < 4; ++x) z[y, x] = 10 * y + x;
            var dem = new CopernicusDem(4, 4, 6.0, 51.0, 0.001, 0.001, Flatten(z));
            // cell centre (col 1,row 2): lon = 6 + 1.5 d, lat = 51 - 2.5 d
            Assert.Equal(21.0, dem.Sample(6.0015, 50.9975), 9);
            // halfway between col 1 and 2 at row 2: 21.5
            Assert.Equal(21.5, dem.Sample(6.002, 50.9975), 9);
            Assert.True(double.IsNaN(dem.Sample(5.9, 50.9975)));
            Assert.True(double.IsNaN(dem.Sample(6.0001, 50.9999)));   // outside the centres' hull: no extrapolation
            z[2, 2] = -32767f;
            var voided = new CopernicusDem(4, 4, 6.0, 51.0, 0.001, 0.001, Flatten(z));
            Assert.True(double.IsNaN(voided.Sample(6.0015, 50.9975)));
        }

        static float[] Flatten(float[,] z) { var f = new float[z.Length]; Buffer.BlockCopy(z, 0, f, 0, f.Length * 4); return f; }

        // heights linear in longitude and latitude, so the bilinear sample has a closed form; the positions are the PROJ pairs above
        [Theory]
        [InlineData(6.5, 50.9, 324210.55312168575, 5641681.697153746)]
        [InlineData(6.1, 50.3, 293477.7971464041, 5576009.784811689)]
        public void SampleUtm_ReadsTheHeightAtTheProjectedPosition(double lon, double lat, double e, double n)
        {
            const int size = 101; const double d = 0.01, west = 6.0, north = 51.0;
            var z = new float[size * size];
            for (int r = 0; r < size; ++r)
                for (int c = 0; c < size; ++c)
                    z[r * size + c] = (float)(100.0 * (c + 0.5) * d - 300.0 * (r + 0.5) * d);
            var dem = new CopernicusDem(size, size, west, north, d, d, z);
            double expected = 100.0 * (lon - west) - 300.0 * (north - lat);
            Assert.InRange(dem.SampleUtm(e, n) - expected, -1e-4, 1e-4);
            Assert.True(double.IsNaN(dem.SampleUtm(e + 200000.0, n)));
            Assert.True(double.IsNaN(dem.SampleUtm(n, e)));
        }

        [Fact]
        public void EpochDifference_FindsAKnownCutVolume_AndNothingWhereTheSurfacesAgree()
        {
            // flat 100 m "2022" store with a carved pit; the old surface is a flat 100 m plane (GLO-30 style raster)
            var store = DgmTileStore.CreateFlatForTest(flatZ: 100.0);
            Assert.True(store.WidthMetres >= 600);
            store.CarveSector(300.0, 300.0, 0.0, Math.PI, Math.PI, 0.0, 120.0, -40.0, 60.0, 0.8, out _);
            double zdrop = double.MaxValue;
            for (float y = 0; y < 600; y += 5) for (float x = 0; x < 600; x += 5) zdrop = Math.Min(zdrop, store.SampleHeight(x, y));
            Assert.True(zdrop < 100.0 - 8.0, "the hole must be deeper than the threshold: " + zdrop);
            // old raster covering the store's UTM window: build it in UTM-consistent lon/lat by sampling; the store origin is 0/0 for tests, so shift to a real UTM position
            double e0 = 324000.0, n0 = 5640000.0;
            var shifted = ShiftOrigin(store, e0, n0);
            CopernicusDem.Utm32ToLonLat(e0, n0, out double lonW, out double latS);
            CopernicusDem.Utm32ToLonLat(e0 + 1000, n0 + 1000, out double lonE, out double latN);
            double pad = 0.01; int nx = 400, ny = 400;
            double west = lonW - pad, north = latN + pad, dLon = (lonE - lonW + 2 * pad) / nx, dLat = (latN - latS + 2 * pad) / ny;
            var flat = new float[nx * ny]; Array.Fill(flat, 100f);
            var old = new CopernicusDem(nx, ny, west, north, dLon, dLat, flat);
            var diff = EpochDifference.Compute(shifted, old, 0, 0, 600, 600, cellM: 10.0, thresholdM: 8.0);
            Assert.True(diff.ValidCells == diff.Cells, $"{diff.ValidCells} of {diff.Cells}");
            Assert.True(diff.CutCells > 0);
            Assert.Equal(0, diff.FillCells);
            Assert.InRange(diff.MedianDiffM, -0.01, 0.01);   // the surfaces agree away from the hole
            // the cut volume is within 15 % of the exact integral of the carved cells counted by the same rule (cells deeper than 8 m)
            double expected = 0; double a = 100.0;
            for (double y = 5; y < 600; y += 10) for (double x = 5; x < 600; x += 10) { double d = shifted.SampleHeight((float)x, (float)y) - 100.0; if (d < -8.0) expected += -d * a; }
            Assert.Equal(expected, diff.CutVolumeM3, 3);
            Assert.True(diff.CutVolumeM3 > 1000.0);
        }

        static DgmTileStore ShiftOrigin(DgmTileStore s, double e, double n)
        {
            var c = s.Clone();
            typeof(DgmTileStore).GetProperty("OriginEasting").SetValue(c, e);
            typeof(DgmTileStore).GetProperty("OriginNorthing").SetValue(c, n);
            return c;
        }

        [Fact]
        public void Credit_NamesTheProviders_TheDisclaimerAndTheModifiedNotice()
        {
            Assert.Contains("DLR e.V.", CopernicusDem.Credit);
            Assert.Contains("Airbus Defence and Space GmbH", CopernicusDem.Credit);
            Assert.Contains("Produced using Copernicus WorldDEM-30", CopernicusDem.Credit);
            Assert.Contains("do not incur any liability", CopernicusDem.Credit);
            Assert.Contains("not endorsed", CopernicusDem.Credit);
        }
    }
}
