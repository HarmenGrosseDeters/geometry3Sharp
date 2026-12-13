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
        static double[] NorthFirstGrid(int nx, int ny, Func<int, int, double> evalRowCol)
        {
            double[] vals = new double[nx * ny];
            for (int r = 0; r < ny; ++r)
                for (int c = 0; c < nx; ++c)
                    vals[r * nx + c] = evalRowCol(r, c);
            return vals;
        }

        static byte[] BuildGeoTiff(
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
            ushort magic = 42)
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

            if (tiled) {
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
                        chunks[ty * tilesX + tx] = MaybeCompress(raw.ToArray(), compression);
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
                    chunks[st] = MaybeCompress(raw.ToArray(), compression);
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

        internal static byte[] BuildSampleGeoTiff(bool compressed, bool tiled)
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
                compression: compressed ? (ushort)8 : (ushort)1,
                rowsPerStrip: tiled ? 0 : 4,
                tileW: tiled ? 5 : 0,
                tileH: tiled ? 4 : 0,
                pixelScale: new[] { 2.0, 2.0, 0.0 },
                tiepoint: new[] { 0.0, 0.0, 0.0, 325000.0, 5642000.0, 0.0 });
        }

        static byte[] MaybeCompress(byte[] raw, ushort compression)
        {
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

            byte[] lzw = BuildGeoTiff(true, 2, 2, vals, compression: 5);
            Assert.Equal(HeightGridStatus.UnsupportedFormat, GeoTiffReader.Read(lzw).Status);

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
    }
}
