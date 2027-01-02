using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class GeoTiffReaderTests
    {
        internal static double[] NorthFirstGrid(int nx, int ny, Func<int, int, double> evalRowCol)
        {
            double[] vals = new double[nx * ny];
            for (int r = 0; r < ny; ++r)
                for (int c = 0; c < nx; ++c)
                    vals[r * nx + c] = evalRowCol(r, c);
            return vals;
        }

        internal static byte[] BuildGeoTiff(
            bool littleEndian,
            int nx,
            int ny,
            double[] northFirstValues,
            int bitsPerSample = 32,
            ushort? sampleFormat = 3,
            ushort? samplesPerPixel = null,
            ushort compression = 1,
            ushort? predictor = null,
            int rowsPerStrip = 0,
            int tileW = 0,
            int tileH = 0,
            double[] pixelScale = null,
            double[] tiepoint = null,
            double[] transformation = null,
            ushort[] geoKeys = null,
            string gdalNoData = null,
            ushort magic = 42,
            byte[][] overrideChunks = null)
        {
            var ms = new MemoryStream();
            bool le = littleEndian;
            ms.WriteByte(le ? (byte)'I' : (byte)'M');
            ms.WriteByte(le ? (byte)'I' : (byte)'M');
            WriteU16(ms, magic, le);
            WriteU32(ms, 8, le);

            var tags = new List<(ushort Tag, ushort Type, uint Count, byte[] Payload)>();
            tags.Add((256, 4, 1, EncodeU32((uint)nx, le)));
            tags.Add((257, 4, 1, EncodeU32((uint)ny, le)));
            tags.Add((258, 3, 1, EncodeU16((ushort)bitsPerSample, le)));
            tags.Add((259, 3, 1, EncodeU16(compression, le)));
            if (samplesPerPixel.HasValue)
                tags.Add((277, 3, 1, EncodeU16(samplesPerPixel.Value, le)));
            if (predictor.HasValue)
                tags.Add((317, 3, 1, EncodeU16(predictor.Value, le)));
            if (sampleFormat.HasValue)
                tags.Add((339, 3, 1, EncodeU16(sampleFormat.Value, le)));

            int bytesPerSample = Math.Max(1, bitsPerSample / 8);
            bool tiled = tileW > 0 && tileH > 0;
            byte[][] chunks;

            if (overrideChunks != null) {
                chunks = overrideChunks;
                if (tiled) {
                    tags.Add((322, 4, 1, EncodeU32((uint)tileW, le)));
                    tags.Add((323, 4, 1, EncodeU32((uint)tileH, le)));
                } else {
                    int rps = rowsPerStrip > 0 ? rowsPerStrip : ny;
                    tags.Add((278, 4, 1, EncodeU32((uint)rps, le)));
                }
            } else if (tiled) {
                int tilesX = (nx + tileW - 1) / tileW;
                int tilesY = (ny + tileH - 1) / tileH;
                chunks = new byte[tilesX * tilesY][];
                for (int ty = 0; ty < tilesY; ++ty) {
                    for (int tx = 0; tx < tilesX; ++tx) {
                        var raw = new MemoryStream(tileW * tileH * bytesPerSample);
                        for (int rl = 0; rl < tileH; ++rl) {
                            int r = ty * tileH + rl;
                            for (int cl = 0; cl < tileW; ++cl) {
                                int c = tx * tileW + cl;
                                double v = (r < ny && c < nx) ? northFirstValues[r * nx + c] : 0.0;
                                WriteSample(raw, v, bitsPerSample, le);
                            }
                        }
                        byte[] rawBytes = raw.ToArray();
                        if (predictor == 3)
                            rawBytes = EncodeFloatingPointPredictor3(rawBytes, tileW, tileH, bytesPerSample, le);
                        chunks[ty * tilesX + tx] = MaybeCompress(rawBytes, compression);
                    }
                }
                tags.Add((322, 4, 1, EncodeU32((uint)tileW, le)));
                tags.Add((323, 4, 1, EncodeU32((uint)tileH, le)));
            } else {
                int rps = rowsPerStrip > 0 ? rowsPerStrip : ny;
                int strips = (ny + rps - 1) / rps;
                chunks = new byte[strips][];
                for (int st = 0; st < strips; ++st) {
                    int rStart = st * rps;
                    int rCount = Math.Min(rps, ny - rStart);
                    var raw = new MemoryStream(rCount * nx * bytesPerSample);
                    for (int rl = 0; rl < rCount; ++rl) {
                        int r = rStart + rl;
                        for (int c = 0; c < nx; ++c)
                            WriteSample(raw, northFirstValues[r * nx + c], bitsPerSample, le);
                    }
                    byte[] rawBytes = raw.ToArray();
                    if (predictor == 3)
                        rawBytes = EncodeFloatingPointPredictor3(rawBytes, nx, rCount, bytesPerSample, le);
                    chunks[st] = MaybeCompress(rawBytes, compression);
                }
                tags.Add((278, 4, 1, EncodeU32((uint)rps, le)));
            }

            if (pixelScale != null)
                tags.Add((33550, 12, (uint)pixelScale.Length, EncodeDoubles(pixelScale, le)));
            if (tiepoint != null)
                tags.Add((33922, 12, (uint)tiepoint.Length, EncodeDoubles(tiepoint, le)));
            if (transformation != null)
                tags.Add((34264, 12, (uint)transformation.Length, EncodeDoubles(transformation, le)));
            if (geoKeys != null)
                tags.Add((34735, 3, (uint)geoKeys.Length, EncodeU16Array(geoKeys, le)));
            if (gdalNoData != null) {
                byte[] ascii = Encoding.ASCII.GetBytes(gdalNoData + "\0");
                tags.Add((42113, 2, (uint)ascii.Length, ascii));
            }

            int chunkTagOffIdx = tags.Count;
            tags.Add((tiled ? (ushort)324 : (ushort)273, 4, (uint)chunks.Length, new byte[chunks.Length * 4]));
            int chunkTagBcIdx = tags.Count;
            tags.Add((tiled ? (ushort)325 : (ushort)279, 4, (uint)chunks.Length, new byte[chunks.Length * 4]));

            tags.Sort((a, b) => a.Tag.CompareTo(b.Tag));

            int ifdSize = 2 + tags.Count * 12 + 4;
            int cursor = 8 + ifdSize;
            var extOffsets = new int[tags.Count];
            for (int i = 0; i < tags.Count; ++i) {
                if (tags[i].Payload.Length > 4) {
                    extOffsets[i] = cursor;
                    cursor += tags[i].Payload.Length;
                }
            }

            uint[] offArr = new uint[chunks.Length];
            uint[] bcArr = new uint[chunks.Length];
            for (int i = 0; i < chunks.Length; ++i) {
                offArr[i] = (uint)cursor;
                bcArr[i] = (uint)chunks[i].Length;
                cursor += chunks[i].Length;
            }

            ushort offTagId = tiled ? (ushort)324 : (ushort)273;
            ushort bcTagId = tiled ? (ushort)325 : (ushort)279;
            for (int i = 0; i < tags.Count; ++i) {
                if (tags[i].Tag == offTagId)
                    tags[i] = (offTagId, 4, (uint)chunks.Length, EncodeU32Array(offArr, le));
                else if (tags[i].Tag == bcTagId)
                    tags[i] = (bcTagId, 4, (uint)chunks.Length, EncodeU32Array(bcArr, le));
            }

            WriteU16(ms, (ushort)tags.Count, le);
            for (int i = 0; i < tags.Count; ++i) {
                var t = tags[i];
                WriteU16(ms, t.Tag, le);
                WriteU16(ms, t.Type, le);
                WriteU32(ms, t.Count, le);
                if (t.Payload.Length <= 4) {
                    ms.Write(t.Payload, 0, t.Payload.Length);
                    for (int p = t.Payload.Length; p < 4; ++p)
                        ms.WriteByte(0);
                } else {
                    WriteU32(ms, (uint)extOffsets[i], le);
                }
            }
            WriteU32(ms, 0, le);

            for (int i = 0; i < tags.Count; ++i) {
                if (tags[i].Payload.Length > 4)
                    ms.Write(tags[i].Payload, 0, tags[i].Payload.Length);
            }
            for (int i = 0; i < chunks.Length; ++i)
                ms.Write(chunks[i], 0, chunks[i].Length);

            return ms.ToArray();
        }

        internal static byte[] BuildSampleGeoTiff(bool compressed, bool tiled, ushort compression = 8)
        {
            int nx = 12, ny = 9;
            double[] vals = NorthFirstGrid(nx, ny, (r, c) => 100.0 + 0.5 * c - 0.25 * r);
            vals[3 * nx + 5] = double.NaN;
            return BuildGeoTiff(
                littleEndian: true,
                nx: nx,
                ny: ny,
                northFirstValues: vals,
                bitsPerSample: 32,
                sampleFormat: 3,
                compression: compressed ? compression : (ushort)1,
                rowsPerStrip: tiled ? 0 : 4,
                tileW: tiled ? 5 : 0,
                tileH: tiled ? 4 : 0,
                pixelScale: new[] { 2.0, 2.0, 0.0 },
                tiepoint: new[] { 0.0, 0.0, 0.0, 325000.0, 5642000.0, 0.0 });
        }

        // Adobe TIFF Technical Note 3 floating-point horizontal differencing encoder for test fixtures:
        // converts each row's samples to MSB-first byte planes and applies horizontal byte differencing.
        internal static byte[] EncodeFloatingPointPredictor3(byte[] raw, int rowWidth, int rowCount, int bytesPerSample, bool srcLittleEndian)
        {
            int rowBytes = rowWidth * bytesPerSample;
            byte[] encoded = new byte[rowCount * rowBytes];
            byte[] planar = new byte[rowBytes];
            for (int r = 0; r < rowCount; ++r) {
                int rowOff = r * rowBytes;
                for (int c = 0; c < rowWidth; ++c) {
                    int sampleOff = rowOff + c * bytesPerSample;
                    for (int p = 0; p < bytesPerSample; ++p) {
                        // plane 0 = MSB, plane bytesPerSample-1 = LSB
                        int srcByteIdx = srcLittleEndian ? (bytesPerSample - 1 - p) : p;
                        planar[p * rowWidth + c] = raw[sampleOff + srcByteIdx];
                    }
                }
                encoded[rowOff] = planar[0];
                for (int k = 1; k < rowBytes; ++k)
                    encoded[rowOff + k] = unchecked((byte)(planar[k] - planar[k - 1]));
            }
            return encoded;
        }

        internal static byte[] MaybeCompress(byte[] raw, ushort compression)
        {
            if (compression == 5)
                return EncodeTiffLzw(raw);
            if (compression != 8 && compression != 32946)
                return raw;
            var ms = new MemoryStream();
            ms.WriteByte(0x78);
            ms.WriteByte(0x9C);
            using (var ds = new DeflateStream(ms, CompressionLevel.Optimal, true))
                ds.Write(raw, 0, raw.Length);
            const uint mod = 65521;
            uint s1 = 1, s2 = 0;
            foreach (byte b in raw) {
                s1 = (s1 + b) % mod;
                s2 = (s2 + s1) % mod;
            }
            uint adler = (s2 << 16) | s1;
            ms.WriteByte((byte)(adler >> 24));
            ms.WriteByte((byte)(adler >> 16));
            ms.WriteByte((byte)(adler >> 8));
            ms.WriteByte((byte)adler);
            return ms.ToArray();
        }

        internal static byte[] EncodeTiffLzw(byte[] raw)
        {
            var outBytes = new List<byte>();
            int bitBuf = 0, bitCount = 0;
            void WriteCode(int code, int width)
            {
                bitBuf = (bitBuf << width) | code;
                bitCount += width;
                while (bitCount >= 8) {
                    bitCount -= 8;
                    outBytes.Add((byte)((bitBuf >> bitCount) & 0xFF));
                }
            }

            int codeSize = 9;
            int nextCode = 258;
            var table = new Dictionary<(int, byte), int>();
            WriteCode(256, codeSize);
            if (raw != null && raw.Length > 0) {
                int w = raw[0];
                for (int i = 1; i < raw.Length; ++i) {
                    byte k = raw[i];
                    var key = (w, k);
                    if (table.TryGetValue(key, out int existing)) {
                        w = existing;
                    } else {
                        WriteCode(w, codeSize);
                        table[key] = nextCode++;
                        if (nextCode == 512) codeSize = 10;
                        else if (nextCode == 1024) codeSize = 11;
                        else if (nextCode == 2048) codeSize = 12;
                        if (nextCode >= 4094) {
                            WriteCode(256, codeSize);
                            table.Clear();
                            codeSize = 9;
                            nextCode = 258;
                        }
                        w = k;
                    }
                }
                WriteCode(w, codeSize);
                // the last data code still defines a table entry on the decoder side, which can widen the code of EndOfInformation (TIFF 6.0 section 13: the width follows the decoder's table)
                ++nextCode;
                if (nextCode == 512) codeSize = 10;
                else if (nextCode == 1024) codeSize = 11;
                else if (nextCode == 2048) codeSize = 12;
            }
            WriteCode(257, codeSize);
            if (bitCount > 0)
                outBytes.Add((byte)((bitBuf << (8 - bitCount)) & 0xFF));
            return outBytes.ToArray();
        }

        static byte[] EncodeU16(ushort v, bool le)
        {
            var ms = new MemoryStream(2);
            WriteU16(ms, v, le);
            return ms.ToArray();
        }

        static byte[] EncodeU16Array(ushort[] vals, bool le)
        {
            var ms = new MemoryStream(vals.Length * 2);
            foreach (ushort v in vals)
                WriteU16(ms, v, le);
            return ms.ToArray();
        }

        static byte[] EncodeU32(uint v, bool le)
        {
            var ms = new MemoryStream(4);
            WriteU32(ms, v, le);
            return ms.ToArray();
        }

        static byte[] EncodeU32Array(uint[] vals, bool le)
        {
            var ms = new MemoryStream(vals.Length * 4);
            foreach (uint v in vals)
                WriteU32(ms, v, le);
            return ms.ToArray();
        }

        static byte[] EncodeDoubles(double[] vals, bool le)
        {
            var ms = new MemoryStream(vals.Length * 8);
            foreach (double v in vals) {
                byte[] b = BitConverter.GetBytes(v);
                if (BitConverter.IsLittleEndian != le)
                    Array.Reverse(b);
                ms.Write(b, 0, 8);
            }
            return ms.ToArray();
        }

        static void WriteSample(Stream s, double v, int bits, bool le)
        {
            byte[] b = bits == 64 ? BitConverter.GetBytes(v) : BitConverter.GetBytes((float)v);
            if (BitConverter.IsLittleEndian != le)
                Array.Reverse(b);
            s.Write(b, 0, b.Length);
        }

        static void WriteU16(Stream s, ushort v, bool le)
        {
            if (le) { s.WriteByte((byte)v); s.WriteByte((byte)(v >> 8)); }
            else { s.WriteByte((byte)(v >> 8)); s.WriteByte((byte)v); }
        }

        static void WriteU32(Stream s, uint v, bool le)
        {
            if (le) {
                s.WriteByte((byte)v); s.WriteByte((byte)(v >> 8));
                s.WriteByte((byte)(v >> 16)); s.WriteByte((byte)(v >> 24));
            } else {
                s.WriteByte((byte)(v >> 24)); s.WriteByte((byte)(v >> 16));
                s.WriteByte((byte)(v >> 8)); s.WriteByte((byte)v);
            }
        }

        [Theory]
        [InlineData(true, 32, 1, false)]
        [InlineData(false, 32, 1, false)]
        [InlineData(true, 64, 1, false)]
        [InlineData(false, 64, 1, false)]
        [InlineData(true, 32, 8, false)]
        [InlineData(false, 64, 32946, false)]
        [InlineData(true, 32, 1, true)]
        [InlineData(false, 64, 8, true)]
        public void GeoTiff_RoundtripsVariants(bool littleEndian, int bits, ushort compression, bool tiled)
        {
            int nx = 7, ny = 5;
            double[] northFirst = NorthFirstGrid(nx, ny, (r, c) => 42.5 + 1.25 * c - 0.75 * r);
            northFirst[2 * nx + 4] = -9999.0; // nodata in row 2, col 4 -> j = ny - 1 - 2 = 2

            byte[] tiff = BuildGeoTiff(
                littleEndian: littleEndian,
                nx: nx,
                ny: ny,
                northFirstValues: northFirst,
                bitsPerSample: bits,
                sampleFormat: 3,
                compression: compression,
                rowsPerStrip: tiled ? 0 : 2,
                tileW: tiled ? 3 : 0,
                tileH: tiled ? 2 : 0,
                pixelScale: new[] { 2.0, 2.0, 0.0 },
                tiepoint: new[] { 0.0, 0.0, 0.0, 1000.0, 2000.0, 0.0 },
                gdalNoData: "-9999");

            HeightGridReadResult res = HeightGridReader.ReadGeoTiff(tiff);
            Assert.Equal(HeightGridStatus.Ok, res.Status);
            HeightGrid g = res.Grid;
            Assert.NotNull(g);
            Assert.Equal(nx, g.NX);
            Assert.Equal(ny, g.NY);
            Assert.Equal(2.0, g.CellSize, 12);
            // PixelIsArea (default): TL corner (1000, 2000) -> SW node center (1001, 2000 - (5 - 0.5)*2 = 1991)
            Assert.Equal(1001.0, g.X0, 12);
            Assert.Equal(1991.0, g.Y0, 12);

            for (int j = 0; j < ny; ++j) {
                int r = ny - 1 - j;
                for (int i = 0; i < nx; ++i) {
                    if (r == 2 && i == 4) {
                        Assert.False(HeightGrid.IsData(g[i, j]));
                    } else {
                        double expected = 42.5 + 1.25 * i - 0.75 * r;
                        Assert.Equal(expected, g[i, j], bits == 32 ? 5 : 12);
                    }
                }
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void GeoTiff_MatchesEsriAsciiForAreaAndPointRasterTypes(bool pixelIsPoint)
        {
            int nx = 4, ny = 3;
            double cell = 5.0;
            double[] northFirst = NorthFirstGrid(nx, ny, (r, c) => 10.0 + c * 2.0 - r * 3.0);
            ushort[] geoKeys = pixelIsPoint
                ? new ushort[] { 1, 1, 0, 1, 1025, 0, 1, 2 }
                : new ushort[] { 1, 1, 0, 1, 1025, 0, 1, 1 };

            // Tiepoint maps (iTie=0, jTie=0) -> (xTie=500, yTie=1000)
            byte[] tiff = BuildGeoTiff(
                littleEndian: true,
                nx: nx,
                ny: ny,
                northFirstValues: northFirst,
                bitsPerSample: 64,
                pixelScale: new[] { cell, cell, 0.0 },
                tiepoint: new[] { 0.0, 0.0, 0.0, 500.0, 1000.0, 0.0 },
                geoKeys: geoKeys);

            double ascX = 500.0;
            double ascY = pixelIsPoint ? (1000.0 - (ny - 1) * cell) : (1000.0 - ny * cell);
            string cornerKeyword = pixelIsPoint ? "center" : "corner";
            var sb = new StringBuilder();
            sb.AppendLine("ncols " + nx);
            sb.AppendLine("nrows " + ny);
            sb.AppendLine("xll" + cornerKeyword + " " + ascX.ToString(CultureInfo.InvariantCulture));
            sb.AppendLine("yll" + cornerKeyword + " " + ascY.ToString(CultureInfo.InvariantCulture));
            sb.AppendLine("cellsize " + cell.ToString(CultureInfo.InvariantCulture));
            for (int r = 0; r < ny; ++r) {
                for (int c = 0; c < nx; ++c) {
                    if (c > 0) sb.Append(' ');
                    sb.Append(northFirst[r * nx + c].ToString(CultureInfo.InvariantCulture));
                }
                sb.AppendLine();
            }

            HeightGridReadResult gt = GeoTiffReader.Read(tiff);
            HeightGridReadResult asc = HeightGridReader.ReadEsriAscii(new StringReader(sb.ToString()));

            Assert.Equal(HeightGridStatus.Ok, gt.Status);
            Assert.Equal(HeightGridStatus.Ok, asc.Status);
            Assert.Equal(asc.Grid.X0, gt.Grid.X0, 12);
            Assert.Equal(asc.Grid.Y0, gt.Grid.Y0, 12);
            Assert.Equal(asc.Grid.CellSize, gt.Grid.CellSize, 12);
            Assert.Equal(asc.Grid.Z, gt.Grid.Z);
        }

        [Theory]
        [InlineData(2, true)]      // geographic
        [InlineData(1, false)]     // projected
        [InlineData(3, false)]     // geocentric
        [InlineData(0, false)]     // no model type key
        public void GeoTiff_ReportsGeographicPositions(int modelType, bool geographic)
        {
            ushort[] geoKeys = modelType == 0 ? new ushort[] { 1, 1, 0, 1, 1025, 0, 1, 1 }
                : new ushort[] { 1, 1, 0, 2, 1024, 0, 1, (ushort)modelType, 1025, 0, 1, 1 };
            byte[] tiff = BuildGeoTiff(true, 2, 2, new double[] { 3, 4, 1, 2 },
                pixelScale: new double[] { 0.001, 0.001, 0 }, tiepoint: new double[] { 0, 0, 0, 7.5, 51.2, 0 }, geoKeys: geoKeys);

            HeightGridReadResult res = HeightGridReader.ReadGeoTiff(tiff);

            Assert.True(res.Ok, res.Message);
            Assert.Equal(geographic, res.GeographicPositions);
            Assert.Equal(geographic, res.Message.Contains("geographic"));
            if (!geographic)
                Assert.Equal("", res.Message);
            // reported only: the grid is what the file says
            Assert.Equal(0.001, res.Grid.CellSize);
            Assert.Equal(7.5 + 0.0005, res.Grid.X0, 12);
            Assert.Equal(new double[] { 1, 2, 3, 4 }, res.Grid.Z);
        }

        [Fact]
        public void GeoTiff_ModelTransformationAndTiepointOffset()
        {
            int nx = 4, ny = 3;
            double[] northFirst = NorthFirstGrid(nx, ny, (r, c) => 50.0 + r + c);
            double[] xform = new double[] {
                4.0, 0.0, 0.0, 320000.0,
                0.0, -4.0, 0.0, 5650000.0,
                0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 1.0
            };

            byte[] tiffXform = BuildGeoTiff(
                littleEndian: true, nx: nx, ny: ny, northFirstValues: northFirst,
                bitsPerSample: 64, pixelScale: null, tiepoint: null, transformation: xform);

            // Equivalent non-zero tiepoint at pixel (1, 1) -> (320004, 5649996)
            byte[] tiffTie = BuildGeoTiff(
                littleEndian: false, nx: nx, ny: ny, northFirstValues: northFirst,
                bitsPerSample: 64,
                pixelScale: new[] { 4.0, 4.0, 0.0 },
                tiepoint: new[] { 1.0, 1.0, 0.0, 320004.0, 5649996.0, 0.0 });

            HeightGridReadResult r1 = GeoTiffReader.Read(tiffXform);
            HeightGridReadResult r2 = GeoTiffReader.Read(tiffTie);
            Assert.Equal(HeightGridStatus.Ok, r1.Status);
            Assert.Equal(HeightGridStatus.Ok, r2.Status);
            Assert.Equal(r1.Grid.X0, r2.Grid.X0, 12);
            Assert.Equal(r1.Grid.Y0, r2.Grid.Y0, 12);
            Assert.Equal(r1.Grid.Z, r2.Grid.Z);
        }

        [Fact]
        public void GeoTiff_RejectsUnsupportedAndMalformedInputs()
        {
            double[] vals = new[] { 1.0, 2.0, 3.0, 4.0 };

            Assert.Equal(HeightGridStatus.Truncated, GeoTiffReader.Read(new byte[] { 0x49, 0x49, 42 }).Status);
            Assert.Equal(HeightGridStatus.BadHeader, GeoTiffReader.Read(new byte[] { 0, 1, 2, 3, 4, 5, 6, 7 }).Status);

            byte[] bigTiff = BuildGeoTiff(true, 2, 2, vals, magic: 43);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(bigTiff).Status);

            byte[] intSample = BuildGeoTiff(true, 2, 2, vals, sampleFormat: 1);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(intSample).Status);

            byte[] missingSampleFormat = BuildGeoTiff(true, 2, 2, vals, sampleFormat: null);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(missingSampleFormat).Status);

            byte[] bits16 = BuildGeoTiff(true, 2, 2, vals, bitsPerSample: 16);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(bits16).Status);

            byte[] multiBand = BuildGeoTiff(true, 2, 2, vals, samplesPerPixel: 3);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(multiBand).Status);

            byte[] packBits = BuildGeoTiff(true, 2, 2, vals, compression: 32773);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(packBits).Status);

            byte[] pred2 = BuildGeoTiff(true, 2, 2, vals, predictor: 2);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(pred2).Status);

            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 };

            byte[] nonSquare = BuildGeoTiff(true, 2, 2, vals, pixelScale: new[] { 1.0, 2.0, 0.0 }, tiepoint: tie);
            Assert.Equal(HeightGridStatus.NonSquareCells, GeoTiffReader.Read(nonSquare).Status);

            byte[] rotated = BuildGeoTiff(
                true, 2, 2, vals, pixelScale: null, tiepoint: null,
                transformation: new double[] { 1, 0.2, 0, 0, -0.2, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 });
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(rotated).Status);

            byte[] noGeo = BuildGeoTiff(true, 2, 2, vals, pixelScale: null, tiepoint: null);
            Assert.Equal(HeightGridStatus.BadHeader, GeoTiffReader.Read(noGeo).Status);

            byte[] infData = BuildGeoTiff(true, 2, 2, new[] { 1.0, double.PositiveInfinity, 3.0, 4.0 }, pixelScale: scale, tiepoint: tie);
            Assert.Equal(HeightGridStatus.BadValue, GeoTiffReader.Read(infData).Status);

            byte[] valid = BuildGeoTiff(true, 2, 2, vals, pixelScale: scale, tiepoint: tie);
            Assert.Equal(HeightGridStatus.TooLarge, GeoTiffReader.Read(valid, new HeightGridReadOptions { MaxNodes = 2 }).Status);

            byte[] compressedValid = BuildGeoTiff(true, 2, 2, vals, compression: 8, pixelScale: scale, tiepoint: tie);
            Assert.Equal(HeightGridStatus.Ok, GeoTiffReader.Read(compressedValid).Status);

            // Locate the zlib header (0x78, 0x9C) near the end of compressedValid and test both header and deflate corruption
            int zlibPos = -1;
            for (int k = compressedValid.Length - 2; k >= 8; --k) {
                if (compressedValid[k] == 0x78 && compressedValid[k + 1] == 0x9C) {
                    zlibPos = k;
                    break;
                }
            }
            Assert.True(zlibPos > 8);

            byte[] badZlibHeader = (byte[])compressedValid.Clone();
            badZlibHeader[zlibPos] = 0x00;
            Assert.Equal(HeightGridStatus.BadValue, GeoTiffReader.Read(badZlibHeader).Status);

            byte[] badDeflateBody = (byte[])compressedValid.Clone();
            badDeflateBody[zlibPos + 2] ^= 0xFF;
            Assert.NotEqual(HeightGridStatus.Ok, GeoTiffReader.Read(badDeflateBody).Status);

            // Truncated compressed strip payload
            byte[] truncDeflate = new byte[compressedValid.Length - 2];
            Buffer.BlockCopy(compressedValid, 0, truncDeflate, 0, truncDeflate.Length);
            Assert.Equal(HeightGridStatus.Truncated, GeoTiffReader.Read(truncDeflate).Status);

            string missingPath = Path.Combine(Path.GetTempPath(), "missing_geotiff_" + Guid.NewGuid().ToString("N") + ".tif");
            Assert.Equal(HeightGridStatus.IoError, HeightGridReader.ReadGeoTiffFile(missingPath).Status);
        }

        [Fact]
        public void GeoTiff_BuildsCertifiedTinAndIsDeterministic()
        {
            int nx = 16, ny = 16;
            double[] northFirst = NorthFirstGrid(nx, ny, (r, c) =>
                110.0 + 0.4 * c - 0.3 * r + 2.0 * Math.Sin(c * 0.5) * Math.Cos(r * 0.5));
            byte[] tiff = BuildGeoTiff(
                littleEndian: true,
                nx: nx,
                ny: ny,
                northFirstValues: northFirst,
                bitsPerSample: 64,
                compression: 8,
                tileW: 8,
                tileH: 8,
                pixelScale: new[] { 5.0, 5.0, 0.0 },
                tiepoint: new[] { 0.0, 0.0, 0.0, 325000.0, 5642000.0, 0.0 });

            HeightGridReadResult a = HeightGridReader.ReadGeoTiff(tiff);
            HeightGridReadResult b;
            using (var ms = new MemoryStream(tiff))
                b = HeightGridReader.ReadGeoTiff(ms);

            Assert.Equal(HeightGridStatus.Ok, a.Status);
            Assert.Equal(HeightGridStatus.Ok, b.Status);
            Assert.Equal(a.Grid.Z, b.Grid.Z);
            Assert.Equal(a.Grid.X0, b.Grid.X0);
            Assert.Equal(a.Grid.Y0, b.Grid.Y0);

            var tin = new TerrainGridTin { Grid = a.Grid, Epsilon = 0.05 };
            Assert.True(tin.Compute());
            Assert.Equal(TerrainGridTinStatus.Ok, tin.Status);
            Assert.NotNull(tin.Result);
            Assert.True(tin.Result.TriangleCount > 0);
            Assert.True(tin.SurfaceError <= 0.05 + 1e-9);
            Assert.True(tin.Result.Vertices().All(v => v.IsFinite));
            Assert.True(tin.Result.CheckValidity(eFailMode: FailMode.ReturnOnly));

            string tmp = Path.Combine(Path.GetTempPath(), "g3_geotiff_test_" + Guid.NewGuid().ToString("N") + ".tif");
            try {
                File.WriteAllBytes(tmp, tiff);
                HeightGridReadResult c = HeightGridReader.ReadGeoTiffFile(tmp);
                Assert.Equal(HeightGridStatus.Ok, c.Status);
                Assert.Equal(a.Grid.Z, c.Grid.Z);
            } finally {
                if (File.Exists(tmp)) File.Delete(tmp);
            }
        }

        [Fact]
        public void GeoTiff_RejectsDeflateBombsAndOversizedTilesWithoutLargeAllocation()
        {
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 };
            byte[] smallZlib = MaybeCompress(new byte[32], 8);

            // 4096 x 4096 float64 = 134 MB expected, backed by a tiny 1-strip zlib chunk (> 1032x ratio)
            byte[] stripBomb = BuildGeoTiff(
                littleEndian: true, nx: 4096, ny: 4096, northFirstValues: null,
                bitsPerSample: 64, sampleFormat: 3, compression: 8,
                rowsPerStrip: 4096, pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { smallZlib });
#if NETCOREAPP
            long beforeStrip = GC.GetAllocatedBytesForCurrentThread();
#endif
            HeightGridReadResult stripRes = GeoTiffReader.Read(stripBomb);
#if NETCOREAPP
            long allocStrip = GC.GetAllocatedBytesForCurrentThread() - beforeStrip;
            Assert.True(allocStrip < 1024 * 1024, $"allocated {allocStrip} bytes rejecting strip bomb");
#endif
            Assert.Equal(HeightGridStatus.TooLarge, stripRes.Status);

            // Tiny 4 x 4 image claiming 4096 x 4096 tile extent
            byte[] tileBomb = BuildGeoTiff(
                littleEndian: true, nx: 4, ny: 4, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 8,
                tileW: 4096, tileH: 4096, pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { smallZlib });
            Assert.Equal(HeightGridStatus.TooLarge, GeoTiffReader.Read(tileBomb).Status);

            // Multi-strip valid Deflate bomb (512 strips of 1x2048 float64 compressed into small strips; still stays within per-strip ratio if small, OR huge per-file alias check)
            // Build a 1024-row x 256-col float64 compressed with 256 strips of 4 rows each = 8192 bytes raw per strip compressed to ~30 bytes each (<1032x per strip? 8192/30 = 273x -> valid! Wait: what about 64 strips of 32768 raw bytes vs huge total aliasing?):
            // 1 strip per row for nx=1024, ny=200 (8192 bytes raw/strip) with 12-byte compressed zero chunk (~682:1 per strip, <1032:1 per strip), but if aliased below:
            // Here test 1-strip 4096x64 float64 = 2.09 MB raw from 1 KB zlib (>1032x per strip AND file)
            byte[] mediumZlib = MaybeCompress(new byte[1024], 8);
            byte[] mediumBomb = BuildGeoTiff(
                littleEndian: true, nx: 4096, ny: 64, northFirstValues: null,
                bitsPerSample: 64, sampleFormat: 3, compression: 8,
                rowsPerStrip: 64, pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { mediumZlib });
            Assert.Equal(HeightGridStatus.TooLarge, GeoTiffReader.Read(mediumBomb).Status);

            // Valid high-ratio all-zero 512x512 float32 compressed raster (~950:1 < 1032:1) succeeds cleanly
            int zeroN = 512;
            byte[] zeroTiff = BuildGeoTiff(
                littleEndian: true, nx: zeroN, ny: zeroN, northFirstValues: new double[zeroN * zeroN],
                bitsPerSample: 32, sampleFormat: 3, compression: 8,
                rowsPerStrip: zeroN, pixelScale: scale, tiepoint: tie);
            HeightGridReadResult zeroRes = GeoTiffReader.Read(zeroTiff);
            Assert.Equal(HeightGridStatus.Ok, zeroRes.Status);
            Assert.Equal(0.0, zeroRes.Grid[250, 250]);

            // Stream byte cap: non-seekable-compatible check with small MaxNodes (limit ~16 MB)
            byte[] bigPayload = new byte[17 * 1024 * 1024];
            Buffer.BlockCopy(stripBomb, 0, bigPayload, 0, stripBomb.Length);
            using (var bigStream = new MemoryStream(bigPayload)) {
                HeightGridReadResult streamRes = GeoTiffReader.Read(bigStream, new HeightGridReadOptions { MaxNodes = 4 });
                Assert.Equal(HeightGridStatus.TooLarge, streamRes.Status);
            }
        }

        // hard cap of the decoded bytes of one compressed chunk (64 MiB): inside the Deflate ratio (a zero chunk compresses about 1000:1), but above the cap, so it is
        // refused before the decode buffer exists; exactly at the cap it reads
        [Fact]
        public void GeoTiff_CompressedChunkAboveTheDecodedCap_IsRefusedBeforeAllocation_AtTheCapItReads()
        {
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 };
            const int nx = 4096;
            byte[] over = BuildGeoTiff(
                littleEndian: true, nx: nx, ny: 2049, northFirstValues: null,
                bitsPerSample: 64, sampleFormat: 3, compression: 8,
                rowsPerStrip: 2049, pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { MaybeCompress(new byte[nx * 2049 * 8], 8) });
            Assert.True(over.Length < 200 * 1024);   // a small file for 64 MiB + 32 KiB of zeros
#if NETCOREAPP
            long before = GC.GetAllocatedBytesForCurrentThread();
#endif
            HeightGridReadResult overRes = GeoTiffReader.Read(over);
#if NETCOREAPP
            long alloc = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.True(alloc < 1024 * 1024, $"allocated {alloc} bytes refusing a chunk above the cap");
#endif
            Assert.Equal(HeightGridStatus.TooLarge, overRes.Status);

            byte[] atCap = BuildGeoTiff(
                littleEndian: true, nx: nx, ny: 2048, northFirstValues: null,
                bitsPerSample: 64, sampleFormat: 3, compression: 8,
                rowsPerStrip: 2048, pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { MaybeCompress(new byte[nx * 2048 * 8], 8) });
            HeightGridReadResult atRes = GeoTiffReader.Read(atCap);
            Assert.Equal(HeightGridStatus.Ok, atRes.Status);
            Assert.Equal(0.0, atRes.Grid[17, 2000]);
        }

        // the Adler-32 of a stream that decodes 20 bytes, computed over the first 16 only: the "decoded more bytes than expected" check is the only one that refuses it
        [Fact]
        public void GeoTiff_DeflateWithExtraBytesAndAMatchingAdlerOfTheFirstOnes_IsRefused()
        {
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 };
            byte[] chunk = MaybeCompress(new byte[20], 8);
            uint adler16 = (16u << 16) | 1u;   // 16 zero bytes: s1 = 1, s2 = 16
            chunk[chunk.Length - 4] = (byte)(adler16 >> 24); chunk[chunk.Length - 3] = (byte)(adler16 >> 16);
            chunk[chunk.Length - 2] = (byte)(adler16 >> 8); chunk[chunk.Length - 1] = (byte)adler16;
            HeightGridReadResult r = GeoTiffReader.Read(BuildGeoTiff(
                littleEndian: true, nx: 2, ny: 2, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 8,
                rowsPerStrip: 2, pixelScale: scale, tiepoint: tie, overrideChunks: new[] { chunk }));
            Assert.Equal(HeightGridStatus.BadValue, r.Status);
            Assert.Contains("more bytes", r.Message);
        }

        // an uncompressed strip or tile of 8 bytes for 16 expected, with padding after it inside the file: refused as truncated, the padding is not read as data
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void GeoTiff_UncompressedChunkShorterThanExpected_IsTruncatedEvenWithPaddingAfterIt(bool tiled)
        {
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 };
            byte[] file = BuildGeoTiff(
                littleEndian: true, nx: 2, ny: 2, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 1,
                rowsPerStrip: tiled ? 0 : 2, tileW: tiled ? 2 : 0, tileH: tiled ? 2 : 0, pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { new byte[8] });
            var padded = new byte[file.Length + 64];
            Array.Copy(file, padded, file.Length);
            HeightGridReadResult r = GeoTiffReader.Read(padded);
            Assert.Equal(HeightGridStatus.Truncated, r.Status);
            Assert.Contains("shorter", r.Message);
        }

        [Fact]
        public void GeoTiff_KillsDeflateTruncatedTrailingAdler32AndZeroScaleMutants()
        {
            double[] vals = new[] { 1.0, 2.0, 3.0, 4.0 };
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 };

            // Complete valid zlib stream that decodes 12 bytes instead of expected 16 -> Truncated
            byte[] shortZlib = BuildGeoTiff(
                littleEndian: true, nx: 2, ny: 2, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 8,
                rowsPerStrip: 2, pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { MaybeCompress(new byte[12], 8) });
            Assert.Equal(HeightGridStatus.Truncated, GeoTiffReader.Read(shortZlib).Status);

            // Complete valid zlib stream that decodes 20 bytes instead of expected 16 -> BadValue
            byte[] longZlib = BuildGeoTiff(
                littleEndian: true, nx: 2, ny: 2, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 8,
                rowsPerStrip: 2, pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { MaybeCompress(new byte[20], 8) });
            Assert.Equal(HeightGridStatus.BadValue, GeoTiffReader.Read(longZlib).Status);

            // Flip last byte (Adler-32 trailer) of a valid compressed GeoTIFF -> BadValue
            byte[] badAdler = BuildGeoTiff(true, 2, 2, vals, compression: 8, pixelScale: scale, tiepoint: tie);
            badAdler[badAdler.Length - 1] ^= 0x01;
            Assert.Equal(HeightGridStatus.BadValue, GeoTiffReader.Read(badAdler).Status);

            // Zero and negative pixel scales
            Assert.Equal(HeightGridStatus.BadHeader,
                GeoTiffReader.Read(BuildGeoTiff(true, 2, 2, vals, pixelScale: new[] { 0.0, 1.0, 0.0 }, tiepoint: tie)).Status);
            Assert.Equal(HeightGridStatus.BadHeader,
                GeoTiffReader.Read(BuildGeoTiff(true, 2, 2, vals, pixelScale: new[] { 1.0, 0.0, 0.0 }, tiepoint: tie)).Status);
            Assert.Equal(HeightGridStatus.UnsupportedFormat,
                GeoTiffReader.Read(BuildGeoTiff(true, 2, 2, vals, pixelScale: new[] { -1.0, 1.0, 0.0 }, tiepoint: tie)).Status);

            Assert.Equal(HeightGridStatus.BadHeader,
                GeoTiffReader.Read(BuildGeoTiff(true, 2, 2, vals, pixelScale: null, tiepoint: null,
                    transformation: new double[] { 0, 0, 0, 0, 0, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 })).Status);
            Assert.Equal(HeightGridStatus.BadHeader,
                GeoTiffReader.Read(BuildGeoTiff(true, 2, 2, vals, pixelScale: null, tiepoint: null,
                    transformation: new double[] { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 })).Status);
        }

        [Fact]
        public void GeoTiff_ReadsLzwStrippedAndTiledFloat32AndFloat64()
        {
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 320000.0, 5650000.0, 0.0 };
            // 32x16 float32 multi-strip (RowsPerStrip = 2 matches NRW DGM1 layout) including KwKwK repeated patterns
            int nx = 32, ny = 16;
            double[] vals = NorthFirstGrid(nx, ny, (r, c) => (r < 4 && c < 8) ? 100.0 : (100.0 + 0.5 * c - 0.25 * r));
            vals[5 * nx + 7] = -9999.0;

            byte[] lzwStripped = BuildGeoTiff(
                littleEndian: true, nx: nx, ny: ny, northFirstValues: vals,
                bitsPerSample: 32, sampleFormat: 3, compression: 5, rowsPerStrip: 2,
                pixelScale: scale, tiepoint: tie, gdalNoData: "-9999");
            HeightGridReadResult rStrip = GeoTiffReader.Read(lzwStripped);
            HeightGridReadResult rStripRepeat = GeoTiffReader.Read(lzwStripped);
            Assert.Equal(HeightGridStatus.Ok, rStrip.Status);
            Assert.Equal(rStrip.Grid.Z, rStripRepeat.Grid.Z);
            Assert.True(double.IsNaN(rStrip.Grid[7, ny - 1 - 5]));
            Assert.Equal(100.0, rStrip.Grid[0, ny - 1], 4);
            Assert.Equal(100.0 + 0.5 * 31 - 0.25 * 15, rStrip.Grid[31, 0], 4);

            // Big-endian tiled float64 LZW crossing tile edge
            byte[] lzwTiled = BuildGeoTiff(
                littleEndian: false, nx: nx, ny: ny, northFirstValues: vals,
                bitsPerSample: 64, sampleFormat: 3, compression: 5, rowsPerStrip: 0, tileW: 16, tileH: 16,
                pixelScale: scale, tiepoint: tie, gdalNoData: "-9999");
            HeightGridReadResult rTile = GeoTiffReader.Read(lzwTiled);
            Assert.Equal(HeightGridStatus.Ok, rTile.Status);
            Assert.True(double.IsNaN(rTile.Grid[7, ny - 1 - 5]));
            Assert.Equal(100.0 + 0.5 * 31 - 0.25 * 15, rTile.Grid[31, 0], 10);
        }

        // MSB-first bit packer of 9-bit codes: independent of EncodeTiffLzw, for hand-derived code sequences
        static byte[] Pack9(params int[] codes)
        {
            var o = new List<byte>(); int buf = 0, n = 0;
            foreach (int c in codes) {
                buf = (buf << 9) | c; n += 9;
                while (n >= 8) { n -= 8; o.Add((byte)((buf >> n) & 0xFF)); }
            }
            if (n > 0) o.Add((byte)((buf << (8 - n)) & 0xFF));
            return o.ToArray();
        }

        static HeightGridReadResult ReadLzwChunk(byte[] chunk, int nx = 2, int ny = 2)
            => GeoTiffReader.Read(BuildGeoTiff(true, nx, ny, null, bitsPerSample: 32, sampleFormat: 3, compression: 5, rowsPerStrip: ny,
                pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 }, overrideChunks: new[] { chunk }));

        [Fact]
        public void GeoTiff_LzwHandDerivedCodeSequences_DecodeAsTheSpecSays()
        {
            // Sixteen zero bytes as the codes a TIFF 6.0 LZW encoder emits: Clear, 0, then 258..261 are each the entry being defined
            // (the KwKwK case), 0, EndOfInformation. 1+2+3+4+5+1 = 16 bytes. Derived by hand from the TIFF 6.0 specification, section 13.
            HeightGridReadResult r = ReadLzwChunk(Pack9(256, 0, 258, 259, 260, 261, 0, 257));
            Assert.Equal(HeightGridStatus.Ok, r.Status);
            for (int i = 0; i < 4; ++i) Assert.Equal(0.0, r.Grid.Z[i]);

            // Four float32 1.0f (bytes 00 00 80 3F, little endian), 16 bytes. Codes derived by hand from the same specification section:
            // 256 | 0, 0, 128, 63 (literals; entries 258="00", 259="00 80", 260="80 3F" are defined) | 258 "00 00" (defines 261) |
            // 260 "80 3F" (defines 262="00 00 80") | 262 "00 00 80" (defines 263) | 63 (defines 264="00 00 80 3F") | 264 "00 00 80 3F" | 257.
            // 4 + 2 + 2 + 3 + 1 + 4 = 16 bytes.
            HeightGridReadResult r2 = ReadLzwChunk(Pack9(256, 0, 0, 128, 63, 258, 260, 262, 63, 264, 257));
            Assert.Equal(HeightGridStatus.Ok, r2.Status);
            for (int i = 0; i < 4; ++i) Assert.Equal(1.0, r2.Grid.Z[i]);
        }

        [Fact]
        public void GeoTiff_LzwCodeWidthSwitchesAndTableResets_RoundTripOnLargeNoisyStrips()
        {
            // 128 x 128 float32 = 64 KiB in one strip: more than 4094 table entries, so the 10/11/12-bit width switches and a Clear reset happen
            int nx = 128, ny = 128;
            uint lcg = 12345u;
            double[] vals = NorthFirstGrid(nx, ny, (r, c) => {
                lcg = lcg * 1664525u + 1013904223u;
                return 100.0 + 0.01 * c - 0.02 * r + ((lcg >> 20) & 0xFF) * 0.125;   // noise with a few mantissa bits: poorly compressible
            });
            foreach (bool le in new[] { true, false }) {
                byte[] lzw = BuildGeoTiff(le, nx, ny, vals, bitsPerSample: 32, sampleFormat: 3, compression: 5, rowsPerStrip: ny,
                    pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 0.0, 128.0, 0.0 });
                byte[] plain = BuildGeoTiff(le, nx, ny, vals, bitsPerSample: 32, sampleFormat: 3, compression: 1, rowsPerStrip: ny,
                    pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 0.0, 128.0, 0.0 });
                HeightGridReadResult a = GeoTiffReader.Read(lzw), b = GeoTiffReader.Read(plain);
                Assert.Equal(HeightGridStatus.Ok, a.Status);
                Assert.Equal(b.Grid.Z, a.Grid.Z);
            }
        }

        [Fact]
        public void GeoTiff_LzwLengthBoundaries_OffByOneByteIsRefused_AndEndOfInformationStopsDecoding()
        {
            // 1 + 2 + 3 + 4 + 5 = 15 bytes: one short of 2 x 2 float32
            Assert.Equal(HeightGridStatus.Truncated, ReadLzwChunk(Pack9(256, 0, 258, 259, 260, 261, 257)).Status);
            // 16 bytes: exactly right
            Assert.Equal(HeightGridStatus.Ok, ReadLzwChunk(Pack9(256, 0, 258, 259, 260, 261, 0, 257)).Status);
            // 17 bytes: one too many
            Assert.Equal(HeightGridStatus.BadValue, ReadLzwChunk(Pack9(256, 0, 258, 259, 260, 261, 0, 0, 257)).Status);
            // EndOfInformation after 8 bytes, then codes that would fill the rest: the stream is 8 bytes long, not 16
            Assert.Equal(HeightGridStatus.Truncated, ReadLzwChunk(Pack9(256, 0, 0, 0, 0, 0, 0, 0, 0, 257, 0, 0, 0, 0, 0, 0, 0, 0)).Status);
        }

        [Fact]
        public void GeoTiff_LzwStreamWithoutEndOfInformation_AndCodeRightAfterClear()
        {
            // Clear plus seven data codes = 72 bits = 9 bytes, no EndOfInformation: the last code ends exactly on the byte boundary and still counts.
            // Codes 0,0,0,0,0,1,258 decode to 0 0 0 0 0 1 0 0 (258 is the entry "00"): eight bytes = 1 x 2 float32
            Assert.Equal(HeightGridStatus.Ok, ReadLzwChunk(Pack9(256, 0, 0, 0, 0, 0, 1, 258), 1, 2).Status);
            // code 258 as the very first code after Clear refers to an entry that does not exist (and is not a KwKwK repeat)
            Assert.Equal(HeightGridStatus.BadValue, ReadLzwChunk(Pack9(256, 258, 0, 0, 0, 0, 0, 257)).Status);
        }

        [Fact]
        public void GeoTiff_LzwNoisyChunksOfManyLengths_DecodeAcrossTheCodeWidthBoundaries()
        {
            // chunk lengths sweep through the points where the code width changes (including the width of EndOfInformation after the last data code)
            uint lcg = 99u;
            for (int n = 60; n <= 1400; n += 3) {
                var raw = new byte[n * 4];
                for (int i = 0; i < raw.Length; ++i) { lcg = lcg * 1664525u + 1013904223u; raw[i] = (byte)(lcg >> 24); }
                HeightGridReadResult r = ReadLzwChunk(EncodeTiffLzw(raw), n, 1);
                // random bytes make random floats, some of them NaN: only the status is the point here (decoding succeeded for the exact length)
                Assert.True(r.Status == HeightGridStatus.Ok, $"n={n}: {r.Status} {r.Message}");
            }
        }

        // MSB-first packer whose code width follows the decoder's table, as the specification defines it: 9 bits, then 10, 11 and 12 once the
        // table holds 511, 1023 and 2047 entries; every code after the first one following a Clear defines an entry
        static byte[] PackWithTableWidths(IEnumerable<int> codes)
        {
            var o = new List<byte>(); long buf = 0; int n = 0, width = 9, next = 258; bool first = true;
            foreach (int c in codes) {
                buf = (buf << width) | (uint)c; n += width;
                while (n >= 8) { n -= 8; o.Add((byte)((buf >> n) & 0xFF)); }
                if (c == 256) { width = 9; next = 258; first = true; continue; }
                if (c == 257) continue;
                if (!first && next < 4096) {
                    ++next;
                    if (next == 511) width = 10; else if (next == 1023) width = 11; else if (next == 2047) width = 12;
                }
                first = false;
            }
            if (n > 0) o.Add((byte)((buf << (8 - n)) & 0xFF));
            return o.ToArray();
        }

        [Fact]
        public void GeoTiff_LzwFullTable_EveryEntryUpTo4095IsDefinedAndUsable()
        {
            // Clear, 0, then each code equal to the next free code (a run of zeros that grows by one byte per code) up to 4095, then 4095 once more, which is
            // the only way to use entry 4095 after it was defined, then one literal 0 and EndOfInformation. Zero bytes: 1 + (2 + ... + 3839) + 3839 + 1.
            var codes = new List<int> { 256, 0 };
            for (int c = 258; c <= 4095; ++c) codes.Add(c);
            codes.Add(4095); codes.Add(0); codes.Add(257);
            long bytes = 1 + (3839L * 3840L / 2 - 1) + 3839 + 1;
            Assert.Equal(0, bytes % 4);
            HeightGridReadResult r = ReadLzwChunk(PackWithTableWidths(codes), (int)(bytes / 4), 1);
            Assert.Equal(HeightGridStatus.Ok, r.Status);
            Assert.Equal(0.0, r.Grid.Z[0]);
            // one byte more or fewer is refused: the decoder produced exactly the expected run lengths
            Assert.NotEqual(HeightGridStatus.Ok, ReadLzwChunk(PackWithTableWidths(codes), (int)(bytes / 4) + 1, 1).Status);
            Assert.NotEqual(HeightGridStatus.Ok, ReadLzwChunk(PackWithTableWidths(codes), (int)(bytes / 4) - 1, 1).Status);
        }

        [Fact]
        public void GeoTiff_LzwExpansionRatioBounds_AtTheChunkAndAtTheWholeImage()
        {
            // one strip of 64 bytes: the guard refuses more than 1500 * 64 + 1024 = 97024 decoded bytes, i.e. 24256 float32 values are let through and 24257 are not
            byte[] junk = new byte[64];
            Assert.NotEqual(HeightGridStatus.TooLarge, ReadLzwChunk(junk, 24256, 1).Status);
            Assert.Equal(HeightGridStatus.TooLarge, ReadLzwChunk(junk, 24257, 1).Status);
            // strips of 1 row x 24256 values, 64 bytes each: each strip is at its own bound; the whole image may exceed the sum of the bounds by 4096 bytes in all
            // (1500 * total + 4096): four strips pass (4 * 1024 = 4096 of slack), five do not
            HeightGridReadResult Strips(int count)
                => GeoTiffReader.Read(BuildGeoTiff(true, 24256, count, null, bitsPerSample: 32, sampleFormat: 3, compression: 5, rowsPerStrip: 1,
                    pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 },
                    overrideChunks: Enumerable.Range(0, count).Select(_ => new byte[64]).ToArray()));
            Assert.NotEqual(HeightGridStatus.TooLarge, Strips(4).Status);
            Assert.Equal(HeightGridStatus.TooLarge, Strips(5).Status);
        }

        [Fact]
        public void GeoTiff_LzwExpansionRatioGuard_RefusesImplausibleChunks_AndAcceptsLongZeroRuns()
        {
            // 1024 x 1024 float32 (4 MiB) from a 20-byte chunk: far beyond what 12-bit LZW can expand, refused before any decoding
            HeightGridReadResult bomb = ReadLzwChunk(EncodeTiffLzw(new byte[20]), 1024, 1024);
            Assert.Equal(HeightGridStatus.TooLarge, bomb.Status);
            // a genuine all-zero 256 x 256 float32 chunk (256 KiB) is a long zero run that LZW really compresses by a few hundred times
            byte[] zeros = EncodeTiffLzw(new byte[256 * 256 * 4]);
            Assert.True(zeros.Length * 1500L + 4096L >= 256 * 256 * 4);
            Assert.Equal(HeightGridStatus.Ok, ReadLzwChunk(zeros, 256, 256).Status);
        }

        [Fact]
        public void GeoTiff_RejectsLzwBombsAndCorruptStreams()
        {
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 };

            // 64 MiB per-chunk decode cap refused without large allocation
            int nxBomb = 4096, nyBomb = 2049; // 4096 * 2049 * 8 = 64 MiB + 32 KiB
            byte[] bomb = BuildGeoTiff(
                littleEndian: true, nx: nxBomb, ny: nyBomb, northFirstValues: null,
                bitsPerSample: 64, sampleFormat: 3, compression: 5, rowsPerStrip: nyBomb,
                pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { EncodeTiffLzw(new byte[64]) });
#if NETCOREAPP
            long allocBefore = GC.GetAllocatedBytesForCurrentThread();
#endif
            HeightGridReadResult bombRes = GeoTiffReader.Read(bomb);
#if NETCOREAPP
            long allocated = GC.GetAllocatedBytesForCurrentThread() - allocBefore;
            Assert.True(allocated < 1024L * 1024L, $"Allocated {allocated} bytes for LZW bomb");
#endif
            Assert.Equal(HeightGridStatus.TooLarge, bombRes.Status);

            // Truncated LZW stream (12 bytes instead of expected 16) -> Truncated
            byte[] shortLzw = BuildGeoTiff(
                littleEndian: true, nx: 2, ny: 2, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 5, rowsPerStrip: 2,
                pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { EncodeTiffLzw(new byte[12]) });
            Assert.Equal(HeightGridStatus.Truncated, GeoTiffReader.Read(shortLzw).Status);

            // Extra bytes in LZW stream (20 bytes instead of expected 16) -> BadValue
            byte[] longLzw = BuildGeoTiff(
                littleEndian: true, nx: 2, ny: 2, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 5, rowsPerStrip: 2,
                pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { EncodeTiffLzw(new byte[20]) });
            Assert.Equal(HeightGridStatus.BadValue, GeoTiffReader.Read(longLzw).Status);

            // Invalid first dictionary code (>= 258 before table entry) -> BadValue
            byte[] invalidCode = new byte[] { 0x80, 0x41, 0x00, 0x00 }; // ClearCode (256), then code 260
            byte[] badCodeTiff = BuildGeoTiff(
                littleEndian: true, nx: 2, ny: 2, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 5, rowsPerStrip: 2,
                pixelScale: scale, tiepoint: tie,
                overrideChunks: new[] { invalidCode });
            Assert.Equal(HeightGridStatus.BadValue, GeoTiffReader.Read(badCodeTiff).Status);
        }

        [Theory]
        [InlineData(true, 32, 1, false)]
        [InlineData(false, 32, 1, false)]
        [InlineData(true, 64, 1, false)]
        [InlineData(false, 64, 1, false)]
        [InlineData(true, 32, 5, false)]
        [InlineData(false, 32, 5, false)]
        [InlineData(true, 64, 5, false)]
        [InlineData(false, 64, 5, false)]
        [InlineData(true, 32, 8, false)]
        [InlineData(false, 64, 32946, false)]
        [InlineData(true, 32, 1, true)]
        [InlineData(false, 64, 1, true)]
        [InlineData(true, 32, 5, true)]
        [InlineData(false, 32, 5, true)]
        [InlineData(true, 64, 8, true)]
        [InlineData(false, 64, 5, true)]
        public void GeoTiff_Predictor3_MatchesUnpredictedAcrossAllVariants(bool littleEndian, int bits, ushort compression, bool tiled)
        {
            int nx = 11, ny = 9;
            double[] vals = NorthFirstGrid(nx, ny, (r, c) =>
                (r == 3 && c == 4) ? -9999.0 :
                (r == 6 && c == 2) ? double.NaN :
                (r == 0 && c == 0) ? 0.0 :
                -12.375 + 17.125 * c - 3.625 * r + 0.03125 * c * r);

            double[] scale = new[] { 2.5, 2.5, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 540000.0, 4150000.0, 0.0 };

            byte[] plain = BuildGeoTiff(
                littleEndian: littleEndian, nx: nx, ny: ny, northFirstValues: vals,
                bitsPerSample: bits, sampleFormat: 3, compression: compression, predictor: 1,
                rowsPerStrip: tiled ? 0 : 4, tileW: tiled ? 4 : 0, tileH: tiled ? 4 : 0,
                pixelScale: scale, tiepoint: tie, gdalNoData: "-9999");

            byte[] pred3 = BuildGeoTiff(
                littleEndian: littleEndian, nx: nx, ny: ny, northFirstValues: vals,
                bitsPerSample: bits, sampleFormat: 3, compression: compression, predictor: 3,
                rowsPerStrip: tiled ? 0 : 4, tileW: tiled ? 4 : 0, tileH: tiled ? 4 : 0,
                pixelScale: scale, tiepoint: tie, gdalNoData: "-9999");

            byte[] pred3Snapshot = (byte[])pred3.Clone();

            HeightGridReadResult rPlain = GeoTiffReader.Read(plain);
            HeightGridReadResult rPred3 = GeoTiffReader.Read(pred3);
            HeightGridReadResult rPred3Repeat = GeoTiffReader.Read(pred3);

            Assert.Equal(HeightGridStatus.Ok, rPlain.Status);
            Assert.Equal(HeightGridStatus.Ok, rPred3.Status);
            Assert.Equal(pred3Snapshot, pred3); // input buffer must never be mutated in place
            Assert.Equal(rPlain.Grid.NX, rPred3.Grid.NX);
            Assert.Equal(rPlain.Grid.NY, rPred3.Grid.NY);
            Assert.Equal(rPlain.Grid.X0, rPred3.Grid.X0);
            Assert.Equal(rPlain.Grid.Y0, rPred3.Grid.Y0);
            Assert.Equal(rPlain.Grid.CellSize, rPred3.Grid.CellSize);
            Assert.Equal(rPlain.Grid.Z.Length, rPred3.Grid.Z.Length);
            for (int k = 0; k < rPlain.Grid.Z.Length; ++k) {
                if (double.IsNaN(rPlain.Grid.Z[k])) {
                    Assert.True(double.IsNaN(rPred3.Grid.Z[k]), $"expected NaN at {k}");
                } else {
                    Assert.Equal(
                        BitConverter.DoubleToInt64Bits(rPlain.Grid.Z[k]),
                        BitConverter.DoubleToInt64Bits(rPred3.Grid.Z[k]));
                }
            }
            Assert.Equal(rPred3.Grid.Z, rPred3Repeat.Grid.Z);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void GeoTiff_Predictor3_HandDerivedBytesFromAdobeTechNote3(bool littleEndian)
        {
            // Hand-derived from Adobe Photoshop TIFF Technical Note 3 (section 3):
            // 2 columns x 1 row of float32: [1.0f (3F 80 00 00), 2.0f (40 00 00 00)].
            // MSB-first planes: [3F, 40 | 80, 00 | 00, 00 | 00, 00].
            // Horizontal byte differences (mod 256): [3F, 01, 40, 80, 00, 00, 00, 00].
            // Identical byte payload for both II (little-endian) and MM (big-endian) TIFF headers.
            byte[] handF32 = new byte[] { 0x3F, 0x01, 0x40, 0x80, 0x00, 0x00, 0x00, 0x00 };
            byte[] tiffF32 = BuildGeoTiff(
                littleEndian: littleEndian, nx: 2, ny: 1, northFirstValues: null,
                bitsPerSample: 32, sampleFormat: 3, compression: 8, predictor: 3, rowsPerStrip: 1,
                pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 0.0, 1.0, 0.0 },
                overrideChunks: new[] { MaybeCompress(handF32, 8) });

            HeightGridReadResult r32 = GeoTiffReader.Read(tiffF32);
            Assert.Equal(HeightGridStatus.Ok, r32.Status);
            Assert.Equal(1.0, r32.Grid[0, 0]);
            Assert.Equal(2.0, r32.Grid[1, 0]);

            // 2 columns x 1 row of float64: [-0.5 (BF E0 00 ... 00), 1.5 (3F F8 00 ... 00)].
            // MSB-first planes (16 bytes): [BF, 3F | E0, F8 | 00..00].
            // Horizontal differences: [BF, 80, A1, 18, 08, 00, ..., 00].
            byte[] handF64 = new byte[16];
            handF64[0] = 0xBF;
            handF64[1] = 0x80; // (0x3F - 0xBF) & 0xFF
            handF64[2] = 0xA1; // (0xE0 - 0x3F) & 0xFF
            handF64[3] = 0x18; // (0xF8 - 0xE0) & 0xFF
            handF64[4] = 0x08; // (0x00 - 0xF8) & 0xFF
            byte[] tiffF64 = BuildGeoTiff(
                littleEndian: littleEndian, nx: 2, ny: 1, northFirstValues: null,
                bitsPerSample: 64, sampleFormat: 3, compression: 5, predictor: 3, rowsPerStrip: 1,
                pixelScale: new[] { 1.0, 1.0, 0.0 }, tiepoint: new[] { 0.0, 0.0, 0.0, 0.0, 1.0, 0.0 },
                overrideChunks: new[] { MaybeCompress(handF64, 5) });

            HeightGridReadResult r64 = GeoTiffReader.Read(tiffF64);
            Assert.Equal(HeightGridStatus.Ok, r64.Status);
            Assert.Equal(-0.5, r64.Grid[0, 0]);
            Assert.Equal(1.5, r64.Grid[1, 0]);
        }

        [Fact]
        public void GeoTiff_Predictor3_BrokenTruncatedAndInfiniteInputsReturnErrors()
        {
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 0.0, 4.0, 0.0 };
            double[] vals = new[] { 1.0, 2.0, 3.0, 4.0 };

            // Predictor 4 stays unsupported
            byte[] pred4 = BuildGeoTiff(true, 2, 2, vals, compression: 8, predictor: 4, pixelScale: scale, tiepoint: tie);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(pred4).Status);

            // Infinite float encoded via Predictor 3 -> BadValue
            byte[] infPred3 = BuildGeoTiff(true, 2, 2, new[] { 1.0, double.NegativeInfinity, 3.0, 4.0 },
                bitsPerSample: 32, compression: 5, predictor: 3, pixelScale: scale, tiepoint: tie);
            Assert.Equal(HeightGridStatus.BadValue, GeoTiffReader.Read(infPred3).Status);

            // Truncated Predictor 3 LZW file -> Truncated (no exception)
            byte[] validPred3 = BuildGeoTiff(true, 4, 4, NorthFirstGrid(4, 4, (r, c) => 10.0 + r + c),
                bitsPerSample: 32, compression: 5, predictor: 3, rowsPerStrip: 2, pixelScale: scale, tiepoint: tie);
            byte[] trunc = new byte[validPred3.Length - 5];
            Buffer.BlockCopy(validPred3, 0, trunc, 0, trunc.Length);
            Assert.Equal(HeightGridStatus.Truncated, GeoTiffReader.Read(trunc).Status);

            // Short uncompressed Predictor 3 chunk -> Truncated
            byte[] shortUncomp = BuildGeoTiff(true, 2, 2, null, bitsPerSample: 32, compression: 1, predictor: 3,
                rowsPerStrip: 2, pixelScale: scale, tiepoint: tie, overrideChunks: new[] { new byte[12] });
            Assert.Equal(HeightGridStatus.Truncated, GeoTiffReader.Read(shortUncomp).Status);
        }

        [Fact]
        public void GeoTiff_TooLargeMessageNamesSizeLimitAndWindowOption()
        {
            double[] scale = new[] { 1.0, 1.0, 0.0 };
            double[] tie = new[] { 0.0, 0.0, 0.0, 0.0, 10.0, 0.0 };
            byte[] tiff = BuildGeoTiff(true, 6, 5, NorthFirstGrid(6, 5, (r, c) => r + c),
                bitsPerSample: 32, pixelScale: scale, tiepoint: tie);

            HeightGridReadResult r = GeoTiffReader.Read(tiff, new HeightGridReadOptions { MaxNodes = 20 });
            Assert.Equal(HeightGridStatus.TooLarge, r.Status);
            Assert.Contains("6x5", r.Message);
            Assert.Contains("30", r.Message);
            Assert.Contains("20", r.Message);
            Assert.Contains("CellWindow", r.Message);

            // Stream byte-limit error also names size, limit, and CellWindow
            byte[] oversized = new byte[17 * 1024 * 1024];
            Buffer.BlockCopy(tiff, 0, oversized, 0, tiff.Length);
            using (var ms = new MemoryStream(oversized)) {
                HeightGridReadResult sr = GeoTiffReader.Read(ms, new HeightGridReadOptions { MaxNodes = 4 });
                Assert.Equal(HeightGridStatus.TooLarge, sr.Status);
                Assert.Contains("4", sr.Message);
                Assert.Contains("CellWindow", sr.Message);
            }
        }
    }
}
