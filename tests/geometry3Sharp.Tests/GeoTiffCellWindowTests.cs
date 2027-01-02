using System;
using System.Collections.Generic;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class GeoTiffCellWindowTests
    {
        sealed class CountingSeekStream : Stream
        {
            readonly byte[] _data;
            long _pos;
            public long TotalBytesRead { get; private set; }
            public readonly List<(long Start, long End)> ReadRanges = new List<(long, long)>();

            public CountingSeekStream(byte[] data) { _data = data; }

            public override bool CanRead => true;
            public override bool CanSeek => true;
            public override bool CanWrite => false;
            public override long Length => _data.Length;
            public override long Position { get => _pos; set => _pos = value; }
            public override void Flush() { }
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();

            public override long Seek(long offset, SeekOrigin origin)
            {
                long target = origin == SeekOrigin.Begin ? offset
                    : origin == SeekOrigin.Current ? _pos + offset
                    : _data.Length + offset;
                if (target < 0) throw new IOException("negative seek");
                _pos = target;
                return _pos;
            }

            public override int Read(byte[] buffer, int offset, int count)
            {
                if (_pos >= _data.Length) return 0;
                int n = (int)Math.Min(count, _data.Length - _pos);
                Buffer.BlockCopy(_data, (int)_pos, buffer, offset, n);
                ReadRanges.Add((_pos, _pos + n));
                _pos += n;
                TotalBytesRead += n;
                return n;
            }
        }

        sealed class NonSeekableStream : Stream
        {
            readonly MemoryStream _inner;
            public NonSeekableStream(byte[] data) { _inner = new MemoryStream(data, false); }
            public override bool CanRead => true;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => throw new NotSupportedException();
            public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }
            public override void Flush() { }
            public override int Read(byte[] buffer, int offset, int count) => _inner.Read(buffer, offset, count);
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();
            protected override void Dispose(bool disposing) { if (disposing) _inner.Dispose(); base.Dispose(disposing); }
        }

        static void AssertWindowMatchesFull(HeightGrid full, HeightGrid win, HeightGridCellWindow w)
        {
            Assert.NotNull(win);
            Assert.Equal(w.CountX, win.NX);
            Assert.Equal(w.CountY, win.NY);
            Assert.Equal(full.CellSize, win.CellSize);
            Assert.Equal(full.X(w.StartX), win.X0, 12);
            Assert.Equal(full.Y(w.StartY), win.Y0, 12);
            for (int j = 0; j < w.CountY; ++j) {
                for (int i = 0; i < w.CountX; ++i) {
                    double expected = full[w.StartX + i, w.StartY + j];
                    double actual = win[i, j];
                    if (double.IsNaN(expected))
                        Assert.True(double.IsNaN(actual), $"expected NaN at local ({i},{j}) / full ({w.StartX + i},{w.StartY + j})");
                    else
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected), BitConverter.DoubleToInt64Bits(actual));
                }
            }
        }

        [Theory]
        [InlineData(true, 32, 1, 1, false, false)]
        [InlineData(false, 64, 1, 3, false, true)]
        [InlineData(true, 32, 5, 3, false, false)]
        [InlineData(false, 64, 8, 3, false, false)]
        [InlineData(true, 32, 1, 1, true, false)]
        [InlineData(false, 64, 1, 3, true, true)]
        [InlineData(true, 32, 5, 3, true, false)]
        [InlineData(false, 32, 8, 3, true, true)]
        [InlineData(true, 64, 32946, 3, true, false)]
        public void CellWindow_MatchesFullRead_AcrossBordersEdgesAndSingleCell(
            bool littleEndian, int bits, ushort compression, ushort predictor, bool tiled, bool pixelIsPoint)
        {
            int nx = 13, ny = 11;
            double[] northFirst = GeoTiffReaderTests.NorthFirstGrid(nx, ny, (r, c) =>
                (r == 0 && c == 0) ? -9999.0 :
                (r == 5 && c == 6) ? double.NaN :
                (r == ny - 1 && c == nx - 1) ? -9999.0 :
                250.0 + 1.75 * c - 2.25 * r + 0.125 * ((r * 7 + c * 3) % 11));

            ushort[] geoKeys = pixelIsPoint
                ? new ushort[] { 1, 1, 0, 1, 1025, 0, 1, 2 }
                : new ushort[] { 1, 1, 0, 1, 1025, 0, 1, 1 };

            byte[] tiff = GeoTiffReaderTests.BuildGeoTiff(
                littleEndian: littleEndian, nx: nx, ny: ny, northFirstValues: northFirst,
                bitsPerSample: bits, sampleFormat: 3, compression: compression, predictor: predictor,
                rowsPerStrip: tiled ? 0 : 3, tileW: tiled ? 4 : 0, tileH: tiled ? 3 : 0,
                pixelScale: new[] { 2.0, 2.0, 0.0 },
                tiepoint: new[] { 0.0, 0.0, 0.0, 320000.0, 5650000.0, 0.0 },
                geoKeys: geoKeys,
                gdalNoData: "-9999");

            HeightGridReadResult fullRes = GeoTiffReader.Read(tiff);
            Assert.Equal(HeightGridStatus.Ok, fullRes.Status);
            HeightGrid full = fullRes.Grid;

            var windows = new[] {
                new HeightGridCellWindow(0, 0, nx, ny),           // entire raster
                new HeightGridCellWindow(3, 2, 7, 6),             // interior crossing strip/tile boundaries
                new HeightGridCellWindow(0, 0, 4, 3),             // SW corner
                new HeightGridCellWindow(nx - 4, 0, 4, 3),        // SE corner (includes NoData)
                new HeightGridCellWindow(0, ny - 3, 4, 3),        // NW corner (includes NoData)
                new HeightGridCellWindow(nx - 4, ny - 3, 4, 3),   // NE corner
                new HeightGridCellWindow(0, 0, 1, 1),             // single cell at SW corner
                new HeightGridCellWindow(nx - 1, ny - 1, 1, 1),   // single cell at NE corner
                new HeightGridCellWindow(6, 5, 1, 1),             // single interior cell (NaN)
                new HeightGridCellWindow(0, ny - 1, 1, 1),        // single cell at NW corner (-9999 -> NaN)
                new HeightGridCellWindow(5, 4, 2, 2),             // 2x2 (1 grid TIN cell) crossing tile edge
            };

            foreach (var w in windows) {
                var opts = new HeightGridReadOptions { CellWindow = w };
                HeightGridReadResult rBytes = GeoTiffReader.Read(tiff, opts);
                Assert.Equal(HeightGridStatus.Ok, rBytes.Status);
                AssertWindowMatchesFull(full, rBytes.Grid, w);

                // Seekable stream path must match byte[] path bit for bit
                using (var ms = new MemoryStream(tiff, false)) {
                    HeightGridReadResult rStream = GeoTiffReader.Read(ms, opts);
                    Assert.Equal(HeightGridStatus.Ok, rStream.Status);
                    AssertWindowMatchesFull(full, rStream.Grid, w);
                }
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CellWindow_OnlyDecodesTouchedChunks_AndAppliesMaxNodesToWindow(bool tiled)
        {
            // 16 x 16 raster split into 4x4 tiles (16 tiles) or 4 strips of 4 rows each.
            // Corrupt all chunks EXCEPT the ones touched by window [4..7, 4..7] (j in [4..7] -> TIFF rows r in [8..11]).
            int nx = 16, ny = 16;
            double[] vals = GeoTiffReaderTests.NorthFirstGrid(nx, ny, (r, c) => 100.0 + c * 2.0 + r * 0.5);
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 1000.0, 2000.0, 0.0 };

            byte[][] chunks;
            if (tiled) {
                // 4x4 tiles of 4x4 float32 (64 bytes raw per tile).
                // Window StartX=4, StartY=4, CountX=4, CountY=4 -> TIFF cols [4..7] (tx=1), TIFF rows [8..11] (ty=2) -> ONLY tile (tx=1, ty=2) = index 9!
                chunks = new byte[16][];
                for (int ty = 0; ty < 4; ++ty) {
                    for (int tx = 0; tx < 4; ++tx) {
                        int idx = ty * 4 + tx;
                        if (tx == 1 && ty == 2) {
                            byte[] raw = new byte[4 * 4 * 4];
                            for (int rl = 0; rl < 4; ++rl)
                                for (int cl = 0; cl < 4; ++cl) {
                                    float v = (float)vals[(ty * 4 + rl) * nx + (tx * 4 + cl)];
                                    Buffer.BlockCopy(BitConverter.GetBytes(v), 0, raw, (rl * 4 + cl) * 4, 4);
                                }
                            byte[] pred = GeoTiffReaderTests.EncodeFloatingPointPredictor3(raw, 4, 4, 4, true);
                            chunks[idx] = GeoTiffReaderTests.MaybeCompress(pred, 5);
                        } else if (idx == 0) {
                            // 1-byte truncated LZW payload: fails ValidateChunkRange if untouched tiles are validated!
                            chunks[idx] = new byte[] { 0xFF };
                        } else {
                            // Large corrupt LZW payload: proves untouched tiles are neither decoded nor read from disk.
                            chunks[idx] = new byte[256];
                            for (int b = 0; b < chunks[idx].Length; ++b) chunks[idx][b] = 0xFF;
                        }
                    }
                }
            } else {
                // 4 strips of 4 rows x 16 cols float32 (256 bytes raw per strip).
                // Window StartY=4, CountY=4 -> TIFF rows [8..11] -> ONLY strip 2!
                chunks = new byte[4][];
                for (int st = 0; st < 4; ++st) {
                    if (st == 2) {
                        byte[] raw = new byte[4 * nx * 4];
                        for (int rl = 0; rl < 4; ++rl)
                            for (int c = 0; c < nx; ++c) {
                                float v = (float)vals[(st * 4 + rl) * nx + c];
                                Buffer.BlockCopy(BitConverter.GetBytes(v), 0, raw, (rl * nx + c) * 4, 4);
                            }
                        byte[] pred = GeoTiffReaderTests.EncodeFloatingPointPredictor3(raw, nx, 4, 4, true);
                        chunks[st] = GeoTiffReaderTests.MaybeCompress(pred, 5);
                    } else if (st == 0) {
                        chunks[st] = new byte[] { 0xFF };
                    } else {
                        chunks[st] = new byte[256];
                        for (int b = 0; b < chunks[st].Length; ++b) chunks[st][b] = 0xFF;
                    }
                }
            }

            byte[] tiff = GeoTiffReaderTests.BuildGeoTiff(
                littleEndian: true, nx: nx, ny: ny, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 5, predictor: 3,
                rowsPerStrip: tiled ? 0 : 4, tileW: tiled ? 4 : 0, tileH: tiled ? 4 : 0,
                pixelScale: scale, tiepoint: tie, overrideChunks: chunks);

            // Full read fails on corrupt untouched chunks AND fails MaxNodes = 16
            Assert.Equal(HeightGridStatus.TooLarge, GeoTiffReader.Read(tiff, new HeightGridReadOptions { MaxNodes = 16 }).Status);
            Assert.NotEqual(HeightGridStatus.Ok, GeoTiffReader.Read(tiff).Status);

            // Window touching only the single valid chunk succeeds with MaxNodes == 16 (window node count, not 256 file nodes!)
            var win = new HeightGridCellWindow(4, 4, 4, 4);
            HeightGridReadResult rOk = GeoTiffReader.Read(tiff, new HeightGridReadOptions { CellWindow = win, MaxNodes = 16 });
            Assert.Equal(HeightGridStatus.Ok, rOk.Status);
            Assert.Equal(4, rOk.Grid.NX);
            Assert.Equal(4, rOk.Grid.NY);
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 4; ++i)
                    Assert.Equal(vals[(11 - j) * nx + (4 + i)], rOk.Grid[i, j], 5);

            // MaxNodes = 15 (< 16 window nodes) returns TooLarge naming window size, limit, and CellWindow
            HeightGridReadResult rTooBig = GeoTiffReader.Read(tiff, new HeightGridReadOptions { CellWindow = win, MaxNodes = 15 });
            Assert.Equal(HeightGridStatus.TooLarge, rTooBig.Status);
            Assert.Contains("4x4", rTooBig.Message);
            Assert.Contains("15", rTooBig.Message);
            Assert.Contains("CellWindow", rTooBig.Message);

            // CountingSeekStream verifies seekable stream path reads only metadata + touched chunk
            using (var cs = new CountingSeekStream(tiff)) {
                HeightGridReadResult rStream = GeoTiffReader.Read(cs, new HeightGridReadOptions { CellWindow = win, MaxNodes = 16 });
                Assert.Equal(HeightGridStatus.Ok, rStream.Status);
                Assert.Equal(rOk.Grid.Z, rStream.Grid.Z);
                Assert.True(cs.TotalBytesRead < tiff.Length, $"expected partial read, read {cs.TotalBytesRead} of {tiff.Length} bytes");
            }
        }

        [Fact]
        public void CellWindow_SeekableStream_WorksWithOffsetPositionAndLargeFileExceedingStreamCap()
        {
            // Embed a valid 16x16 tiled GeoTIFF at byte offset 128 inside a buffer padded beyond the 16 MiB whole-stream cap
            int nx = 16, ny = 16;
            double[] vals = GeoTiffReaderTests.NorthFirstGrid(nx, ny, (r, c) => 50.0 + c - 0.5 * r);
            byte[] tiff = GeoTiffReaderTests.BuildGeoTiff(
                littleEndian: true, nx: nx, ny: ny, northFirstValues: vals,
                bitsPerSample: 32, compression: 8, predictor: 3, tileW: 8, tileH: 8,
                pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 100.0, 200.0, 0.0 });

            byte[] padded = new byte[128 + 17 * 1024 * 1024];
            Buffer.BlockCopy(tiff, 0, padded, 128, tiff.Length);

            var win = new HeightGridCellWindow(6, 5, 4, 4);
            using (var ms = new MemoryStream(padded, false)) {
                ms.Position = 128;
                HeightGridReadResult r = GeoTiffReader.Read(ms, new HeightGridReadOptions { CellWindow = win, MaxNodes = 16 });
                Assert.Equal(HeightGridStatus.Ok, r.Status);
                Assert.Equal(4, r.Grid.NX);
                Assert.Equal(4, r.Grid.NY);
                Assert.Equal(106.5, r.Grid.X0, 12);
                Assert.Equal(189.5, r.Grid.Y0, 12);
                for (int j = 0; j < 4; ++j)
                    for (int i = 0; i < 4; ++i)
                        Assert.Equal(vals[(10 - j) * nx + (6 + i)], r.Grid[i, j], 5);
            }

            // Non-seekable stream with small valid file + CellWindow also succeeds
            using (var ns = new NonSeekableStream(tiff)) {
                HeightGridReadResult rNs = GeoTiffReader.Read(ns, new HeightGridReadOptions { CellWindow = win, MaxNodes = 16 });
                Assert.Equal(HeightGridStatus.Ok, rNs.Status);
                Assert.Equal(4, rNs.Grid.NX);
            }

            // ReadFile with CellWindow on disk
            string tmp = Path.Combine(Path.GetTempPath(), "g3_geotiff_win_" + Guid.NewGuid().ToString("N") + ".tif");
            try {
                File.WriteAllBytes(tmp, tiff);
                HeightGridReadResult rFile = HeightGridReader.ReadGeoTiffFile(tmp, new HeightGridReadOptions { CellWindow = win, MaxNodes = 16 });
                Assert.Equal(HeightGridStatus.Ok, rFile.Status);
                Assert.Equal(4, rFile.Grid.NX);
                Assert.Equal(4, rFile.Grid.NY);
            } finally {
                if (File.Exists(tmp)) File.Delete(tmp);
            }
        }

        [Fact]
        public void CellWindow_OutOfBoundsOrInvalid_RefusedWithClearError()
        {
            byte[] tiff = GeoTiffReaderTests.BuildGeoTiff(
                littleEndian: true, nx: 8, ny: 6,
                northFirstValues: GeoTiffReaderTests.NorthFirstGrid(8, 6, (r, c) => r + c),
                bitsPerSample: 32, compression: 1,
                pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 0.0, 6.0, 0.0 });

            var invalidWindows = new[] {
                new HeightGridCellWindow(0, 0, 0, 2),
                new HeightGridCellWindow(0, 0, 2, 0),
                new HeightGridCellWindow(0, 0, -1, 2),
                new HeightGridCellWindow(0, 0, 2, -3),
                new HeightGridCellWindow(-1, 0, 2, 2),
                new HeightGridCellWindow(0, -1, 2, 2),
                new HeightGridCellWindow(7, 0, 2, 2),          // extends past nx=8
                new HeightGridCellWindow(0, 5, 2, 2),          // extends past ny=6
                new HeightGridCellWindow(8, 0, 1, 1),          // starts at nx
                new HeightGridCellWindow(0, 6, 1, 1),          // starts at ny
                new HeightGridCellWindow(int.MaxValue, 0, 2, 1) // integer overflow guard
            };

            foreach (var w in invalidWindows) {
                HeightGridReadResult r = GeoTiffReader.Read(tiff, new HeightGridReadOptions { CellWindow = w });
                Assert.Equal(HeightGridStatus.InvalidWindow, r.Status);
                Assert.Null(r.Grid);
                Assert.False(string.IsNullOrEmpty(r.Message));

                using (var ms = new MemoryStream(tiff, false)) {
                    HeightGridReadResult rs = GeoTiffReader.Read(ms, new HeightGridReadOptions { CellWindow = w });
                    Assert.Equal(HeightGridStatus.InvalidWindow, rs.Status);
                }
            }
        }

        [Fact]
        public void CellWindow_BrokenAndTruncatedFiles_ReturnErrorsNotExceptions()
        {
            byte[] tiff = GeoTiffReaderTests.BuildGeoTiff(
                littleEndian: true, nx: 8, ny: 8,
                northFirstValues: GeoTiffReaderTests.NorthFirstGrid(8, 8, (r, c) => 10.0 + r + c),
                bitsPerSample: 32, compression: 8, predictor: 3, tileW: 4, tileH: 4,
                pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 0.0, 8.0, 0.0 });

            var opts = new HeightGridReadOptions { CellWindow = new HeightGridCellWindow(2, 2, 4, 4) };

            // Truncated at every prefix length must return structured error, never throw
            int[] cutPoints = { 0, 3, 7, 8, 12, 50, tiff.Length / 2, tiff.Length - 1 };
            foreach (int len in cutPoints) {
                byte[] cut = new byte[len];
                Buffer.BlockCopy(tiff, 0, cut, 0, len);
                HeightGridReadResult rb = GeoTiffReader.Read(cut, opts);
                Assert.NotEqual(HeightGridStatus.Ok, rb.Status);
                using (var ms = new MemoryStream(cut, false)) {
                    HeightGridReadResult rs = GeoTiffReader.Read(ms, opts);
                    Assert.NotEqual(HeightGridStatus.Ok, rs.Status);
                }
            }

            // Uncompressed single-strip seekable stream truncated mid-row -> Truncated
            byte[] uncomp = GeoTiffReaderTests.BuildGeoTiff(
                littleEndian: true, nx: 8, ny: 8,
                northFirstValues: GeoTiffReaderTests.NorthFirstGrid(8, 8, (r, c) => r + c),
                bitsPerSample: 32, compression: 1, predictor: 3, rowsPerStrip: 8,
                pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 0.0, 8.0, 0.0 });
            byte[] cutUncomp = new byte[uncomp.Length - 4];
            Buffer.BlockCopy(uncomp, 0, cutUncomp, 0, cutUncomp.Length);
            using (var ms = new MemoryStream(cutUncomp, false)) {
                HeightGridReadResult rs = GeoTiffReader.Read(ms, new HeightGridReadOptions { CellWindow = new HeightGridCellWindow(0, 0, 2, 2) });
                Assert.Equal(HeightGridStatus.Truncated, rs.Status);
            }

            // Byte-mutated Predictor 3 tiled GeoTIFF read with CellWindow (byte[] and seekable stream) never throws
            var rng = new Random(20270102);
            for (int trial = 0; trial < 128; ++trial) {
                byte[] mutated = (byte[])tiff.Clone();
                int flips = 1 + (trial % 4);
                for (int k = 0; k < flips; ++k)
                    mutated[rng.Next(mutated.Length)] ^= (byte)(1 << rng.Next(8));
                HeightGridReadResult rb = GeoTiffReader.Read(mutated, opts);
                if (!rb.Ok) {
                    Assert.Null(rb.Grid);
                    Assert.False(string.IsNullOrEmpty(rb.Message));
                }
                using (var ms = new MemoryStream(mutated, false)) {
                    HeightGridReadResult rs = GeoTiffReader.Read(ms, opts);
                    Assert.Equal(rb.Status, rs.Status);
                }
            }
        }

        [Fact]
        public void CellWindow_RefusedByXyzAndEsriAscii_AndValueSemanticsHold()
        {
            var a = new HeightGridCellWindow(2, 3, 4, 5);
            var b = new HeightGridCellWindow(2, 3, 4, 5);
            var c = new HeightGridCellWindow(2, 3, 4, 6);
            Assert.True(a == b);
            Assert.False(a != b);
            Assert.True(a != c);
            Assert.True(a.Equals((object)b));
            Assert.Equal(a.GetHashCode(), b.GetHashCode());
            Assert.Contains("4x5", a.ToString());

            var opts = new HeightGridReadOptions { CellWindow = a };
            HeightGridReadResult rXyz = HeightGridReader.ReadXyz(new StringReader("0 0 1\n1 0 2\n0 1 3\n1 1 4\n"), opts);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, rXyz.Status);
            Assert.Contains("CellWindow", rXyz.Message);

            HeightGridReadResult rAsc = HeightGridReader.ReadEsriAscii(
                new StringReader("ncols 2\nnrows 2\nxllcenter 0\nyllcenter 0\ncellsize 1\n1 2\n3 4\n"), opts);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, rAsc.Status);
            Assert.Contains("CellWindow", rAsc.Message);
        }
    }
}
