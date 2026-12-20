using System;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class GeoTiffWriterTests
    {
        public static HeightGrid MakeSampleGrid(int nx = 23, int ny = 19, double x0 = 100.5, double y0 = 200.25, double cellSize = 0.5, bool withGaps = true)
        {
            var z = new double[nx * ny];
            var g = new HeightGrid(z, nx, ny, x0, y0, cellSize);
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    if (withGaps && ((i == 0 && j == 0) || (i == nx / 2 && j == ny / 2) || (i == nx - 1 && j == ny - 1)))
                        g[i, j] = double.NaN;
                    else
                        g[i, j] = 10.0 + 0.25 * i - 0.5 * j + Math.Sin(i * 0.3) * Math.Cos(j * 0.2);
                }
            }
            return g;
        }

        [Theory]
        [InlineData(GeoTiffSampleType.Float64, GeoTiffCompression.None, false, true)]
        [InlineData(GeoTiffSampleType.Float64, GeoTiffCompression.Deflate, false, true)]
        [InlineData(GeoTiffSampleType.Float64, GeoTiffCompression.None, true, true)]
        [InlineData(GeoTiffSampleType.Float64, GeoTiffCompression.Deflate, true, false)]
        [InlineData(GeoTiffSampleType.Float32, GeoTiffCompression.None, false, false)]
        [InlineData(GeoTiffSampleType.Float32, GeoTiffCompression.Deflate, true, true)]
        public void RoundTrip_PreservesGridAndMetadata(GeoTiffSampleType sampleType, GeoTiffCompression compression, bool tiled, bool littleEndian)
        {
            HeightGrid src = MakeSampleGrid();
            var opts = new GeoTiffWriteOptions {
                SampleType = sampleType,
                Compression = compression,
                Tiled = tiled,
                TileSize = 16,
                RowsPerStrip = 5,
                NoDataValue = -9999.0,
                LittleEndian = littleEndian
            };

            GeoTiffWriteResult wr = GeoTiffWriter.ToBytes(src, opts, out byte[] bytes);
            Assert.True(wr.Ok, wr.Message);
            Assert.NotNull(bytes);
            Assert.Equal(littleEndian ? (byte)'I' : (byte)'M', bytes[0]);
            Assert.Equal(littleEndian ? (byte)'I' : (byte)'M', bytes[1]);

            // Determinism: encoding twice produces identical bytes.
            GeoTiffWriteResult wr2 = GeoTiffWriter.ToBytes(src, opts, out byte[] bytes2);
            Assert.True(wr2.Ok, wr2.Message);
            Assert.Equal(bytes, bytes2);

            HeightGridReadResult rr = GeoTiffReader.Read(bytes);
            Assert.True(rr.Ok, rr.Status + ": " + rr.Message);
            HeightGrid dst = rr.Grid;
            Assert.Equal(src.NX, dst.NX);
            Assert.Equal(src.NY, dst.NY);
            Assert.Equal(src.X0, dst.X0, 12);
            Assert.Equal(src.Y0, dst.Y0, 12);
            Assert.Equal(src.CellSize, dst.CellSize, 12);

            for (int j = 0; j < src.NY; ++j) {
                for (int i = 0; i < src.NX; ++i) {
                    double a = src[i, j];
                    double b = dst[i, j];
                    if (double.IsNaN(a)) {
                        Assert.True(double.IsNaN(b));
                    } else if (sampleType == GeoTiffSampleType.Float64) {
                        Assert.Equal(BitConverter.DoubleToInt64Bits(a), BitConverter.DoubleToInt64Bits(b));
                    } else {
                        Assert.Equal((double)(float)a, b);
                    }
                }
            }
        }

        [Fact]
        public void RoundTrip_NullNoData_PreservesRawNaN()
        {
            HeightGrid src = MakeSampleGrid(10, 8, 0, 0, 1.0, true);
            var opts = new GeoTiffWriteOptions { NoDataValue = null, SampleType = GeoTiffSampleType.Float64 };
            Assert.True(GeoTiffWriter.ToBytes(src, opts, out byte[] bytes).Ok);

            HeightGridReadResult rr = GeoTiffReader.Read(bytes);
            Assert.True(rr.Ok, rr.Message);
            for (int k = 0; k < src.Z.Length; ++k) {
                if (double.IsNaN(src.Z[k]))
                    Assert.True(double.IsNaN(rr.Grid.Z[k]));
                else
                    Assert.Equal(src.Z[k], rr.Grid.Z[k]);
            }
        }

        [Fact]
        public void RoundTrip_SingleCellAndUtmCoordinates()
        {
            // 1x1 raster at UTM coordinates
            var single = new HeightGrid(new[] { 123.4567890123 }, 1, 1, 325000.0, 5642000.0, 1.0);
            Assert.True(GeoTiffWriter.ToBytes(single, null, out byte[] bytes).Ok);
            HeightGridReadResult rr = GeoTiffReader.Read(bytes);
            Assert.True(rr.Ok, rr.Message);
            Assert.Equal(1, rr.Grid.NX);
            Assert.Equal(1, rr.Grid.NY);
            Assert.Equal(325000.0, rr.Grid.X0);
            Assert.Equal(5642000.0, rr.Grid.Y0);
            Assert.Equal(123.4567890123, rr.Grid.Z[0]);

            // Larger grid at UTM coordinates
            HeightGrid utm = MakeSampleGrid(17, 13, 325000.0, 5642000.0, 2.0, true);
            Assert.True(GeoTiffWriter.ToBytes(utm, new GeoTiffWriteOptions { Compression = GeoTiffCompression.Deflate }, out byte[] utmBytes).Ok);
            HeightGridReadResult rr2 = GeoTiffReader.Read(utmBytes);
            Assert.True(rr2.Ok, rr2.Message);
            Assert.Equal(utm.X0, rr2.Grid.X0);
            Assert.Equal(utm.Y0, rr2.Grid.Y0);
            Assert.Equal(utm.CellSize, rr2.Grid.CellSize);
        }

        [Fact]
        public void WriteFileAndStreamWrapper_RoundTripViaHeightGridReader()
        {
            HeightGrid src = MakeSampleGrid(12, 10, 5, -3, 0.25, true);
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string path = Path.Combine(dir, "sample.tif");
                GeoTiffWriteResult wr = HeightGridWriter.WriteGeoTiffFile(path, src, new GeoTiffWriteOptions { Compression = GeoTiffCompression.Deflate });
                Assert.True(wr.Ok, wr.Message);

                HeightGridReadResult rr = HeightGridReader.ReadGeoTiffFile(path);
                Assert.True(rr.Ok, rr.Message);
                Assert.Equal(src.NX, rr.Grid.NX);
                Assert.Equal(src.NY, rr.Grid.NY);

                using (var ms = new MemoryStream()) {
                    Assert.True(HeightGridWriter.WriteGeoTiff(ms, src).Ok);
                    ms.Position = 0;
                    HeightGridReadResult rrStream = HeightGridReader.ReadGeoTiff(ms);
                    Assert.True(rrStream.Ok, rrStream.Message);
                    Assert.Equal(src.Z.Length, rrStream.Grid.Z.Length);
                }
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void MatchesEsriAsciiRoundTripValues()
        {
            HeightGrid src = MakeSampleGrid(9, 7, 10, 20, 2.0, true);
            Assert.True(GeoTiffWriter.ToBytes(src, null, out byte[] tifBytes).Ok);
            HeightGridReadResult fromTif = GeoTiffReader.Read(tifBytes);
            Assert.True(fromTif.Ok, fromTif.Message);

            var sw = new StringWriter();
            HeightGridWriter.WriteEsriAscii(sw, src, -9999);
            HeightGridReadResult fromAsc = HeightGridReader.ReadEsriAscii(new StringReader(sw.ToString()));
            Assert.True(fromAsc.Ok, fromAsc.Message);

            Assert.Equal(fromAsc.Grid.NX, fromTif.Grid.NX);
            Assert.Equal(fromAsc.Grid.NY, fromTif.Grid.NY);
            Assert.Equal(fromAsc.Grid.X0, fromTif.Grid.X0);
            Assert.Equal(fromAsc.Grid.Y0, fromTif.Grid.Y0);
            Assert.Equal(fromAsc.Grid.CellSize, fromTif.Grid.CellSize);
            for (int k = 0; k < fromAsc.Grid.Z.Length; ++k) {
                if (double.IsNaN(fromAsc.Grid.Z[k]))
                    Assert.True(double.IsNaN(fromTif.Grid.Z[k]));
                else
                    Assert.Equal(fromAsc.Grid.Z[k], fromTif.Grid.Z[k]);
            }
        }

        [Fact]
        public void InvalidInputs_ReturnStructuredErrors()
        {
            Assert.Equal(GeoTiffWriteStatus.InvalidGrid, GeoTiffWriter.ToBytes(null, null, out _).Status);

            var inf = new HeightGrid(new[] { 1.0, double.PositiveInfinity }, 2, 1, 0, 0, 1);
            Assert.Equal(GeoTiffWriteStatus.InvalidGrid, GeoTiffWriter.ToBytes(inf, null, out _).Status);

            var overflowF32 = new HeightGrid(new[] { 1e300 }, 1, 1, 0, 0, 1);
            Assert.Equal(GeoTiffWriteStatus.InvalidGrid, GeoTiffWriter.ToBytes(overflowF32, new GeoTiffWriteOptions { SampleType = GeoTiffSampleType.Float32 }, out _).Status);

            var collide = new HeightGrid(new[] { -9999.0, 1.0 }, 2, 1, 0, 0, 1);
            Assert.Equal(GeoTiffWriteStatus.NoDataCollision, GeoTiffWriter.ToBytes(collide, null, out _).Status);

            var good = MakeSampleGrid(4, 4, 0, 0, 1, false);
            Assert.Equal(GeoTiffWriteStatus.InvalidOptions, GeoTiffWriter.ToBytes(good, new GeoTiffWriteOptions { Tiled = true, TileSize = 15 }, out _).Status);
            Assert.Equal(GeoTiffWriteStatus.InvalidOptions, GeoTiffWriter.ToBytes(good, new GeoTiffWriteOptions { RowsPerStrip = -1 }, out _).Status);
            Assert.Equal(GeoTiffWriteStatus.InvalidOptions, GeoTiffWriter.ToBytes(good, new GeoTiffWriteOptions { NoDataValue = double.NaN }, out _).Status);

            Assert.Equal(GeoTiffWriteStatus.IoError, GeoTiffWriter.WriteFile("", good).Status);
            Assert.Equal(GeoTiffWriteStatus.IoError, GeoTiffWriter.Write(null, good).Status);
        }

        [Theory]
        [InlineData(16384, GeoTiffSampleType.Float64, GeoTiffCompression.None)]
        [InlineData(16384, GeoTiffSampleType.Float64, GeoTiffCompression.Deflate)]
        [InlineData(32768, GeoTiffSampleType.Float32, GeoTiffCompression.None)]
        [InlineData(32768, GeoTiffSampleType.Float32, GeoTiffCompression.Deflate)]
        [InlineData(65536, GeoTiffSampleType.Float32, GeoTiffCompression.None)]
        [InlineData(65536, GeoTiffSampleType.Float32, GeoTiffCompression.Deflate)]
        [InlineData(65536, GeoTiffSampleType.Float64, GeoTiffCompression.None)]
        [InlineData(65536, GeoTiffSampleType.Float64, GeoTiffCompression.Deflate)]
        public void HugeTileSize_ReturnsTooLargeWithoutThrowing(int tileSize, GeoTiffSampleType sampleType, GeoTiffCompression compression)
        {
            var grid = MakeSampleGrid(4, 4, 0, 0, 1, false);
            GeoTiffWriteResult res = GeoTiffWriter.ToBytes(grid, new GeoTiffWriteOptions {
                Tiled = true,
                TileSize = tileSize,
                SampleType = sampleType,
                Compression = compression
            }, out byte[] bytes);
            Assert.Equal(GeoTiffWriteStatus.TooLarge, res.Status);
            Assert.Null(bytes);
            Assert.False(string.IsNullOrEmpty(res.Message));
        }

        [Fact]
        public void Float32_NoDataCollisionAfterRounding_ReturnsNoDataCollision()
        {
            // 16777217.0 rounds to 16777216.0f in IEEE float32, colliding with the finite cell value 16777216.0.
            var grid = new HeightGrid(new[] { 16777216.0, 1.0 }, 2, 1, 0, 0, 1);

            GeoTiffWriteResult f32 = GeoTiffWriter.ToBytes(grid, new GeoTiffWriteOptions {
                SampleType = GeoTiffSampleType.Float32,
                NoDataValue = 16777217.0
            }, out byte[] f32Bytes);
            Assert.Equal(GeoTiffWriteStatus.NoDataCollision, f32.Status);
            Assert.Null(f32Bytes);

            GeoTiffWriteResult f64 = GeoTiffWriter.ToBytes(grid, new GeoTiffWriteOptions {
                SampleType = GeoTiffSampleType.Float64,
                NoDataValue = 16777217.0
            }, out byte[] f64Bytes);
            Assert.True(f64.Ok, f64.Message);
            Assert.NotNull(f64Bytes);
        }

        [Fact]
        public void BufferLimitChecks_RejectOversizedLayouts()
        {
            // Tiled: tile buffer > MaxChunkBytes
            Assert.Equal(GeoTiffWriteStatus.TooLarge, GeoTiffWriter.CheckTiledLimits(4, 4, 16384, 8, true, out _, out _, out _, out _).Status);
            // Tiled: chunk count > int.MaxValue (16x16 tiles over 1,000,000 x 1,000,000 = 3.9e9 chunks)
            Assert.Equal(GeoTiffWriteStatus.TooLarge, GeoTiffWriter.CheckTiledLimits(1000000, 1000000, 16, 4, true, out _, out _, out _, out _).Status);
            // Tiled: uncompressed payload > Classic TIFF 4 GiB limit (10000 x 10000 x 8 -> ok under Deflate, TooLarge uncompressed)
            Assert.Equal(GeoTiffWriteStatus.TooLarge, GeoTiffWriter.CheckTiledLimits(25600, 25600, 256, 8, false, out _, out _, out _, out _).Status);
            Assert.True(GeoTiffWriter.CheckTiledLimits(25600, 25600, 256, 8, true, out _, out _, out _, out _).Ok);

            // Stripped: strip buffer > MaxChunkBytes (300,000,000 x 8 = 2.4 GB per single row)
            Assert.Equal(GeoTiffWriteStatus.TooLarge, GeoTiffWriter.CheckStrippedLimits(300000000, 2, 1, 8, true, out _, out _, out _).Status);
            // Stripped: uncompressed payload > Classic TIFF 4 GiB limit (30000 x 30000 x 8 = 7.2 GB)
            Assert.Equal(GeoTiffWriteStatus.TooLarge, GeoTiffWriter.CheckStrippedLimits(30000, 30000, 1, 8, false, out _, out _, out _).Status);
            Assert.True(GeoTiffWriter.CheckStrippedLimits(30000, 30000, 1, 8, true, out _, out _, out _).Ok);
        }

        [Fact]
        public void InteropEdgeCases_RoundTripExact()
        {
            // 1. Float32 with float.MinValue nodata (common DEM/QGIS sentinel; matches GDAL_NODATA formatting).
            var small = MakeSampleGrid(19, 13, 325000.0, 5641887.0, 2.5, true);
            for (int k = 0; k < small.Z.Length; ++k)
                if (!double.IsNaN(small.Z[k])) small.Z[k] = (float)(100.25 + k * 0.25);

            Assert.True(GeoTiffWriter.ToBytes(small, new GeoTiffWriteOptions {
                SampleType = GeoTiffSampleType.Float32,
                Compression = GeoTiffCompression.Deflate,
                NoDataValue = float.MinValue,
                LittleEndian = true
            }, out byte[] f32Min).Ok);
            HeightGridReadResult rMin = GeoTiffReader.Read(f32Min);
            Assert.True(rMin.Ok, rMin.Message);
            AssertGridEqual(small, rMin.Grid);

            // 2. Float64 big-endian deflate multi-strip.
            Assert.True(GeoTiffWriter.ToBytes(small, new GeoTiffWriteOptions {
                SampleType = GeoTiffSampleType.Float64,
                Compression = GeoTiffCompression.Deflate,
                RowsPerStrip = 3,
                NoDataValue = -32768.0,
                LittleEndian = false
            }, out byte[] f64BeStrip).Ok);
            HeightGridReadResult rBe = GeoTiffReader.Read(f64BeStrip);
            Assert.True(rBe.Ok, rBe.Message);
            AssertGridEqual(small, rBe.Grid);

            // 3. Odd-prime 257x259 crossing 128x128 tile boundaries and multi-strip BE boundaries.
            var big = new HeightGrid(new double[257 * 259], 257, 259, 450000.0, 5500000.0, 1.0);
            for (int iy = 0; iy < big.NY; ++iy)
                for (int ix = 0; ix < big.NX; ++ix)
                    big.Z[ix + iy * big.NX] = (ix == 128 && iy == 128) || ((ix * 3 + iy * 5) % 97 == 0)
                        ? double.NaN
                        : (float)(Math.Sin(ix * 0.05) * 20.0 + Math.Cos(iy * 0.04) * 15.0 + 300.0);

            Assert.True(GeoTiffWriter.ToBytes(big, new GeoTiffWriteOptions {
                SampleType = GeoTiffSampleType.Float64,
                Compression = GeoTiffCompression.Deflate,
                Tiled = true,
                TileSize = 128,
                NoDataValue = -9999.0,
                LittleEndian = true
            }, out byte[] bigTiled).Ok);
            HeightGridReadResult rBigTiled = GeoTiffReader.Read(bigTiled);
            Assert.True(rBigTiled.Ok, rBigTiled.Message);
            AssertGridEqual(big, rBigTiled.Grid);

            Assert.True(GeoTiffWriter.ToBytes(big, new GeoTiffWriteOptions {
                SampleType = GeoTiffSampleType.Float32,
                Compression = GeoTiffCompression.Deflate,
                RowsPerStrip = 32,
                NoDataValue = -9999.5,
                LittleEndian = false
            }, out byte[] bigStripBe).Ok);
            HeightGridReadResult rBigBe = GeoTiffReader.Read(bigStripBe);
            Assert.True(rBigBe.Ok, rBigBe.Message);
            AssertGridEqual(big, rBigBe.Grid);

            // 4. Negative origin and fractional cellSize.
            var neg = new HeightGrid(new double[7 * 5], 7, 5, -12.345, -67.89, 0.125);
            for (int i = 0; i < neg.Z.Length; ++i) neg.Z[i] = i == 0 ? double.NaN : -50.0 + i * 0.25;
            Assert.True(GeoTiffWriter.ToBytes(neg, new GeoTiffWriteOptions {
                SampleType = GeoTiffSampleType.Float64,
                Compression = GeoTiffCompression.None,
                NoDataValue = -1e12,
                LittleEndian = true
            }, out byte[] negBytes).Ok);
            HeightGridReadResult rNeg = GeoTiffReader.Read(negBytes);
            Assert.True(rNeg.Ok, rNeg.Message);
            AssertGridEqual(neg, rNeg.Grid);
        }

        static void AssertGridEqual(HeightGrid expected, HeightGrid actual)
        {
            Assert.Equal(expected.NX, actual.NX);
            Assert.Equal(expected.NY, actual.NY);
            Assert.Equal(expected.X0, actual.X0);
            Assert.Equal(expected.Y0, actual.Y0);
            Assert.Equal(expected.CellSize, actual.CellSize);
            for (int k = 0; k < expected.Z.Length; ++k) {
                if (double.IsNaN(expected.Z[k]))
                    Assert.True(double.IsNaN(actual.Z[k]));
                else
                    Assert.Equal(expected.Z[k], actual.Z[k]);
            }
        }
    }
}
