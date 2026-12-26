// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Text;

namespace g3
{
    /// <summary>Outcome of writing a GeoTIFF height raster (<see cref="GeoTiffWriter"/>).</summary>
    public enum GeoTiffWriteStatus
    {
        Ok = 0,
        /// <summary>The destination file or stream could not be written.</summary>
        IoError,
        /// <summary>The input grid is null, empty, or contains non-finite origin/cell size or infinite heights.</summary>
        InvalidGrid,
        /// <summary>One or more writer options are invalid (for example, non-finite NoDataValue or bad tile/strip dimensions).</summary>
        InvalidOptions,
        /// <summary>A finite grid height equals the configured NoDataValue.</summary>
        NoDataCollision,
        /// <summary>The encoded file would exceed the 4 GiB Classic TIFF offset limit.</summary>
        TooLarge
    }

    /// <summary>Compression scheme written by <see cref="GeoTiffWriter"/>.</summary>
    public enum GeoTiffCompression : ushort
    {
        /// <summary>Uncompressed IEEE floating-point samples (TIFF compression 1).</summary>
        None = 1,
        /// <summary>zlib/Deflate compressed samples (Adobe Deflate, TIFF compression 8).</summary>
        Deflate = 8
    }

    /// <summary>Floating-point sample width written by <see cref="GeoTiffWriter"/>.</summary>
    public enum GeoTiffSampleType : ushort
    {
        /// <summary>32-bit IEEE single-precision float (compact; may round double heights).</summary>
        Float32 = 32,
        /// <summary>64-bit IEEE double-precision float (lossless round-trip for <see cref="HeightGrid"/>).</summary>
        Float64 = 64
    }

    /// <summary>Options controlling <see cref="GeoTiffWriter"/> output layout and encoding.</summary>
    public class GeoTiffWriteOptions
    {
        /// <summary>Sample bit width (default <see cref="GeoTiffSampleType.Float64"/> for lossless round-trip).</summary>
        public GeoTiffSampleType SampleType = GeoTiffSampleType.Float64;
        /// <summary>Payload compression (default <see cref="GeoTiffCompression.None"/>).</summary>
        public GeoTiffCompression Compression = GeoTiffCompression.None;
        /// <summary>Write tiled layout instead of strips (default false).</summary>
        public bool Tiled = false;
        /// <summary>Tile width and height in pixels when <see cref="Tiled"/> is true (must be a positive multiple of 16; default 256). <see cref="GeoTiffReader"/> refuses a compressed tile of more than 64 MB.</summary>
        public int TileSize = 256;
        /// <summary>Rows per strip when <see cref="Tiled"/> is false (0 selects an automatic ~64 KiB strip height).</summary>
        public int RowsPerStrip = 0;
        /// <summary>Optional finite sentinel written for NaN cells and stored in <c>GDAL_NODATA</c>. Set null to write raw IEEE NaN.</summary>
        public double? NoDataValue = -9999.0;
        /// <summary>Write little-endian (<c>II</c>) byte order when true (default), or big-endian (<c>MM</c>) when false.</summary>
        public bool LittleEndian = true;
    }

    /// <summary>Structured result returned by <see cref="GeoTiffWriter"/> without throwing on invalid input or I/O errors.</summary>
    public struct GeoTiffWriteResult
    {
        public GeoTiffWriteStatus Status;
        /// <summary>Diagnostic message on failure; empty string on <see cref="GeoTiffWriteStatus.Ok"/>.</summary>
        public string Message;
        public bool Ok { get { return Status == GeoTiffWriteStatus.Ok; } }

        public static GeoTiffWriteResult Success()
        {
            return new GeoTiffWriteResult { Status = GeoTiffWriteStatus.Ok, Message = "" };
        }

        public static GeoTiffWriteResult Fail(GeoTiffWriteStatus status, string message)
        {
            return new GeoTiffWriteResult { Status = status, Message = message ?? "" };
        }
    }

    /// <summary>
    /// Clean-room Baseline TIFF 6.0 / OGC GeoTIFF 1.1 writer for single-band IEEE floating-point height rasters.
    /// Inverse of <see cref="GeoTiffReader"/>: writes classic TIFFs (<c>II</c> or <c>MM</c>), 32-bit or 64-bit IEEE float
    /// samples, uncompressed or Adobe Deflate (RFC 1950 zlib stream with Adler-32), stripped or tiled layouts, top-down
    /// row order (<c>Orientation = 1</c>), <c>ModelPixelScaleTag</c> + <c>ModelTiepointTag</c>, <c>GTRasterTypeGeoKey = 2</c>
    /// (<c>RasterPixelIsPoint</c>), and optional <c>GDAL_NODATA</c>. Output bytes are deterministic.
    /// </summary>
    public static class GeoTiffWriter
    {
        const ushort TagImageWidth = 256;
        const ushort TagImageLength = 257;
        const ushort TagBitsPerSample = 258;
        const ushort TagCompression = 259;
        const ushort TagPhotometricInterpretation = 262;
        const ushort TagStripOffsets = 273;
        const ushort TagOrientation = 274;
        const ushort TagSamplesPerPixel = 277;
        const ushort TagRowsPerStrip = 278;
        const ushort TagStripByteCounts = 279;
        const ushort TagPlanarConfiguration = 284;
        const ushort TagTileWidth = 322;
        const ushort TagTileLength = 323;
        const ushort TagTileOffsets = 324;
        const ushort TagTileByteCounts = 325;
        const ushort TagSampleFormat = 339;
        const ushort TagModelPixelScale = 33550;
        const ushort TagModelTiepoint = 33922;
        const ushort TagGeoKeyDirectory = 34735;
        const ushort TagGdalNoData = 42113;

        const ushort TypeAscii = 2;
        const ushort TypeShort = 3;
        const ushort TypeLong = 4;
        const ushort TypeDouble = 12;

        const ushort GeoKeyRasterType = 1025;
        const ushort RasterPixelIsPoint = 2;

        struct IfdEntry
        {
            public ushort Tag;
            public ushort Type;
            public uint Count;
            public byte[] InlineOrPayload;
            public bool IsInline;
            public uint PayloadOffset;
        }

        /// <summary>Writes <paramref name="grid"/> to a GeoTIFF file at <paramref name="path"/>.</summary>
        public static GeoTiffWriteResult WriteFile(string path, HeightGrid grid, GeoTiffWriteOptions options = null)
        {
            if (string.IsNullOrEmpty(path))
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.IoError, "path is null or empty");
            GeoTiffWriteResult res = ToBytes(grid, options, out byte[] bytes);
            if (!res.Ok)
                return res;
            try {
                File.WriteAllBytes(path, bytes);
                return GeoTiffWriteResult.Success();
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException) {
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.IoError, e.Message);
            }
        }

        /// <summary>Writes <paramref name="grid"/> as a GeoTIFF stream to <paramref name="stream"/>.</summary>
        public static GeoTiffWriteResult Write(Stream stream, HeightGrid grid, GeoTiffWriteOptions options = null)
        {
            if (stream == null)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.IoError, "stream is null");
            GeoTiffWriteResult res = ToBytes(grid, options, out byte[] bytes);
            if (!res.Ok)
                return res;
            try {
                stream.Write(bytes, 0, bytes.Length);
                return GeoTiffWriteResult.Success();
            } catch (Exception e) when (e is IOException || e is NotSupportedException || e is ObjectDisposedException) {
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.IoError, e.Message);
            }
        }

        /// <summary>Encodes <paramref name="grid"/> into a deterministic Classic GeoTIFF byte array.</summary>
        public static GeoTiffWriteResult ToBytes(HeightGrid grid, GeoTiffWriteOptions options, out byte[] bytes)
        {
            bytes = null;
            if (options == null)
                options = new GeoTiffWriteOptions();

            GeoTiffWriteResult valid = Validate(grid, options);
            if (!valid.Ok)
                return valid;

            int nx = grid.NX;
            int ny = grid.NY;
            bool le = options.LittleEndian;
            bool isFloat64 = options.SampleType == GeoTiffSampleType.Float64;
            int bps = (int)options.SampleType;
            int sampleBytes = bps / 8;
            bool deflate = options.Compression == GeoTiffCompression.Deflate;
            bool useNoData = options.NoDataValue.HasValue;
            double noData = useNoData ? options.NoDataValue.Value : double.NaN;
            float noDataF = (float)noData;

            double xTie = grid.X0;
            double yTop = grid.Y0 + (ny - 1) * grid.CellSize;
            if (!IsFinite(xTie) || !IsFinite(yTop))
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidGrid, "top-left tiepoint coordinates overflow double");

            // Check chunk count and upper-bound payload size before allocating chunk buffers.
            List<byte[]> chunks;
            int rowsPerStrip = 0;
            int tileSize = 0;
            if (options.Tiled) {
                tileSize = options.TileSize;
                GeoTiffWriteResult lim = CheckTiledLimits(nx, ny, tileSize, sampleBytes, deflate, out long tx, out long ty, out long rawChunkBytes, out long chunkCount);
                if (!lim.Ok) return lim;
                chunks = new List<byte[]>((int)chunkCount);
                byte[] rawTile = new byte[(int)rawChunkBytes];
                for (int tRow = 0; tRow < ty; ++tRow) {
                    int yStart = tRow * tileSize;
                    for (int tCol = 0; tCol < tx; ++tCol) {
                        int xStart = tCol * tileSize;
                        FillTile(grid, xStart, yStart, tileSize, isFloat64, le, noData, noDataF, rawTile);
                        chunks.Add(deflate ? CompressZlib(rawTile) : (byte[])rawTile.Clone());
                    }
                }
            } else {
                GeoTiffWriteResult lim = CheckStrippedLimits(nx, ny, options.RowsPerStrip, sampleBytes, deflate, out rowsPerStrip, out long rowBytes, out long stripCount);
                if (!lim.Ok) return lim;
                chunks = new List<byte[]>((int)stripCount);
                for (int yStart = 0; yStart < ny; yStart += rowsPerStrip) {
                    int rows = Math.Min(rowsPerStrip, ny - yStart);
                    byte[] rawStrip = new byte[(int)((long)rows * rowBytes)];
                    FillStrip(grid, yStart, rows, isFloat64, le, noData, noDataF, rawStrip);
                    chunks.Add(deflate ? CompressZlib(rawStrip) : rawStrip);
                }
            }

            // Build sorted IFD entries.
            var entries = new List<IfdEntry>();
            entries.Add(MakeLong(TagImageWidth, (uint)nx, le));
            entries.Add(MakeLong(TagImageLength, (uint)ny, le));
            entries.Add(MakeShort(TagBitsPerSample, (ushort)bps, le));
            entries.Add(MakeShort(TagCompression, (ushort)options.Compression, le));
            entries.Add(MakeShort(TagPhotometricInterpretation, 1, le));      // BlackIsZero; TIFF 6.0 requires the tag
            entries.Add(MakeShort(TagOrientation, 1, le));
            entries.Add(MakeShort(TagSamplesPerPixel, 1, le));
            entries.Add(MakeShort(TagPlanarConfiguration, 1, le));

            var offsets = new uint[chunks.Count];
            var byteCounts = new uint[chunks.Count];
            for (int i = 0; i < chunks.Count; ++i)
                byteCounts[i] = (uint)chunks[i].Length;

            int offsetsEntryIndex;
            if (options.Tiled) {
                entries.Add(MakeLong(TagTileWidth, (uint)tileSize, le));
                entries.Add(MakeLong(TagTileLength, (uint)tileSize, le));
                offsetsEntryIndex = entries.Count;
                entries.Add(MakeLongArray(TagTileOffsets, offsets, le));
                entries.Add(MakeLongArray(TagTileByteCounts, byteCounts, le));
            } else {
                entries.Add(MakeLong(TagRowsPerStrip, (uint)rowsPerStrip, le));
                offsetsEntryIndex = entries.Count;
                entries.Add(MakeLongArray(TagStripOffsets, offsets, le));
                entries.Add(MakeLongArray(TagStripByteCounts, byteCounts, le));
            }

            entries.Add(MakeShort(TagSampleFormat, 3, le)); // IEEE floating point
            entries.Add(MakeDoubleArray(TagModelPixelScale, new[] { grid.CellSize, grid.CellSize, 0.0 }, le));
            entries.Add(MakeDoubleArray(TagModelTiepoint, new[] { 0.0, 0.0, 0.0, xTie, yTop, 0.0 }, le));
            entries.Add(MakeShortArray(TagGeoKeyDirectory, new ushort[] {
                1, 1, 0, 1,
                GeoKeyRasterType, 0, 1, RasterPixelIsPoint
            }, le));

            if (useNoData) {
                string ndText = MeshIOUtil.FormatDouble(isFloat64 ? noData : (double)noDataF) + "\0";
                byte[] ndBytes = Encoding.ASCII.GetBytes(ndText);
                entries.Add(new IfdEntry {
                    Tag = TagGdalNoData,
                    Type = TypeAscii,
                    Count = (uint)ndBytes.Length,
                    InlineOrPayload = ndBytes,
                    IsInline = ndBytes.Length <= 4
                });
            }

            entries.Sort((a, b) => a.Tag.CompareTo(b.Tag));

            // Layout: 8-byte TIFF header, IFD (2 + 12*N + 4), external tag payloads (word-aligned), chunk payloads.
            long pos = 8L + 2L + 12L * entries.Count + 4L;
            for (int i = 0; i < entries.Count; ++i) {
                IfdEntry e = entries[i];
                if (!e.IsInline) {
                    if ((pos & 1L) != 0) pos++;
                    if (pos > uint.MaxValue)
                        return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.TooLarge, "IFD payload exceeds Classic TIFF 4 GiB limit");
                    e.PayloadOffset = (uint)pos;
                    pos += e.InlineOrPayload.Length;
                    entries[i] = e;
                }
            }

            // Locate the offsets tag entry after sorting.
            ushort offsetsTag = options.Tiled ? TagTileOffsets : TagStripOffsets;
            offsetsEntryIndex = -1;
            for (int i = 0; i < entries.Count; ++i) {
                if (entries[i].Tag == offsetsTag) { offsetsEntryIndex = i; break; }
            }

            for (int i = 0; i < chunks.Count; ++i) {
                if ((pos & 1L) != 0) pos++;
                if (pos + chunks[i].Length > uint.MaxValue)
                    return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.TooLarge, "GeoTIFF file exceeds Classic TIFF 4 GiB limit");
                offsets[i] = (uint)pos;
                pos += chunks[i].Length;
            }

            if (pos > int.MaxValue - 1024L)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.TooLarge, "GeoTIFF byte array exceeds managed array limit");

            // Encode final offsets back into the offsets IFD entry.
            IfdEntry oe = entries[offsetsEntryIndex];
            oe.InlineOrPayload = EncodeLongArray(offsets, le);
            entries[offsetsEntryIndex] = oe;

            byte[] outBuf = new byte[(int)pos];
            // TIFF header
            outBuf[0] = le ? (byte)'I' : (byte)'M';
            outBuf[1] = le ? (byte)'I' : (byte)'M';
            WriteUInt16(outBuf, 2, 42, le);
            WriteUInt32(outBuf, 4, 8, le);

            // IFD
            int ifdPos = 8;
            WriteUInt16(outBuf, ifdPos, (ushort)entries.Count, le);
            ifdPos += 2;
            for (int i = 0; i < entries.Count; ++i) {
                IfdEntry e = entries[i];
                WriteUInt16(outBuf, ifdPos, e.Tag, le);
                WriteUInt16(outBuf, ifdPos + 2, e.Type, le);
                WriteUInt32(outBuf, ifdPos + 4, e.Count, le);
                if (e.IsInline) {
                    Array.Copy(e.InlineOrPayload, 0, outBuf, ifdPos + 8, e.InlineOrPayload.Length);
                } else {
                    WriteUInt32(outBuf, ifdPos + 8, e.PayloadOffset, le);
                }
                ifdPos += 12;
            }
            WriteUInt32(outBuf, ifdPos, 0, le); // next IFD = 0

            // External tag payloads
            for (int i = 0; i < entries.Count; ++i) {
                IfdEntry e = entries[i];
                if (!e.IsInline)
                    Array.Copy(e.InlineOrPayload, 0, outBuf, (int)e.PayloadOffset, e.InlineOrPayload.Length);
            }

            // Chunk payloads
            for (int i = 0; i < chunks.Count; ++i)
                Array.Copy(chunks[i], 0, outBuf, (int)offsets[i], chunks[i].Length);

            bytes = outBuf;
            return GeoTiffWriteResult.Success();
        }

        internal const long MaxChunkBytes = int.MaxValue - 1024L;
        internal const long MaxClassicPayload = uint.MaxValue - 4096L;

        internal static GeoTiffWriteResult CheckTiledLimits(
            int nx, int ny, int tileSize, int sampleBytes, bool deflate,
            out long tx, out long ty, out long rawChunkBytes, out long chunkCount)
        {
            tx = ((long)nx + tileSize - 1) / tileSize;
            ty = ((long)ny + tileSize - 1) / tileSize;
            rawChunkBytes = (long)tileSize * tileSize * sampleBytes;
            chunkCount = tx * ty;
            if (rawChunkBytes <= 0 || rawChunkBytes > MaxChunkBytes)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.TooLarge, "tile buffer exceeds managed array limit");
            if (chunkCount > int.MaxValue || (!deflate && chunkCount > MaxClassicPayload / rawChunkBytes))
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.TooLarge, "tiled GeoTIFF exceeds Classic TIFF 4 GiB limit");
            return GeoTiffWriteResult.Success();
        }

        internal static GeoTiffWriteResult CheckStrippedLimits(
            int nx, int ny, int requestedRowsPerStrip, int sampleBytes, bool deflate,
            out int rowsPerStrip, out long rowBytes, out long stripCount)
        {
            rowBytes = (long)nx * sampleBytes;
            rowsPerStrip = requestedRowsPerStrip > 0
                ? Math.Min(requestedRowsPerStrip, ny)
                : (int)Math.Max(1L, Math.Min(ny, 65536L / Math.Max(1L, rowBytes)));
            stripCount = ((long)ny + rowsPerStrip - 1) / rowsPerStrip;
            if (stripCount > int.MaxValue)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.TooLarge, "strip count exceeds limit");
            long maxStripBytes = (long)rowsPerStrip * rowBytes;
            if (maxStripBytes <= 0 || maxStripBytes > MaxChunkBytes)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.TooLarge, "strip buffer exceeds managed array limit");
            if (!deflate && rowBytes > MaxClassicPayload / ny)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.TooLarge, "stripped GeoTIFF exceeds Classic TIFF 4 GiB limit");
            return GeoTiffWriteResult.Success();
        }

        static GeoTiffWriteResult Validate(HeightGrid grid, GeoTiffWriteOptions options)
        {
            if (grid == null || grid.Z == null || grid.NX < 1 || grid.NY < 1)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidGrid, "grid is null or empty");
            if ((long)grid.NX * grid.NY != grid.Z.Length)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidGrid, "grid Z buffer length does not match NX * NY");
            if (!IsFinite(grid.X0) || !IsFinite(grid.Y0) || !IsFinite(grid.CellSize) || grid.CellSize <= 0)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidGrid, "grid origin and cell size must be finite with positive cell size");

            if (options.SampleType != GeoTiffSampleType.Float32 && options.SampleType != GeoTiffSampleType.Float64)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidOptions, "unsupported SampleType " + (int)options.SampleType);
            if (options.Compression != GeoTiffCompression.None && options.Compression != GeoTiffCompression.Deflate)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidOptions, "unsupported Compression " + (int)options.Compression);
            if (options.Tiled && (options.TileSize <= 0 || (options.TileSize & 15) != 0 || options.TileSize > 65536))
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidOptions, "TileSize must be a positive multiple of 16 (<= 65536)");
            if (!options.Tiled && options.RowsPerStrip < 0)
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidOptions, "RowsPerStrip must be >= 0");

            bool isFloat64 = options.SampleType == GeoTiffSampleType.Float64;
            bool useNoData = options.NoDataValue.HasValue;
            double noData = useNoData ? options.NoDataValue.Value : 0.0;
            if (useNoData && !IsFinite(noData))
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidOptions, "NoDataValue must be finite (or null to emit IEEE NaN)");
            if (useNoData && !isFloat64 && float.IsInfinity((float)noData))
                return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidOptions, "NoDataValue overflows Float32");

            float noDataF = (float)noData;
            for (int k = 0; k < grid.Z.Length; ++k) {
                double z = grid.Z[k];
                if (double.IsInfinity(z))
                    return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidGrid, "grid holds an infinite height");
                if (!double.IsNaN(z)) {
                    if (isFloat64) {
                        if (useNoData && z == noData)
                            return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.NoDataCollision, "a grid height equals NoDataValue " + MeshIOUtil.FormatDouble(noData));
                    } else {
                        float zf = (float)z;
                        if (float.IsInfinity(zf))
                            return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.InvalidGrid, "a grid height overflows Float32");
                        if (useNoData && zf == noDataF)
                            return GeoTiffWriteResult.Fail(GeoTiffWriteStatus.NoDataCollision, "a Float32-rounded grid height equals NoDataValue " + MeshIOUtil.FormatDouble(noDataF));
                    }
                }
            }
            return GeoTiffWriteResult.Success();
        }

        static void FillStrip(HeightGrid grid, int yTopRow, int rows, bool isFloat64, bool le, double noData, float noDataF, byte[] dst)
        {
            int nx = grid.NX;
            int ny = grid.NY;
            int step = isFloat64 ? 8 : 4;
            int pos = 0;
            for (int r = 0; r < rows; ++r) {
                int j = ny - 1 - (yTopRow + r); // TIFF row 0 is northmost (j = ny - 1)
                for (int i = 0; i < nx; ++i) {
                    double z = grid[i, j];
                    if (isFloat64)
                        WriteDouble(dst, pos, double.IsNaN(z) ? noData : z, le);
                    else
                        WriteFloat(dst, pos, double.IsNaN(z) ? noDataF : (float)z, le);
                    pos += step;
                }
            }
        }

        static void FillTile(HeightGrid grid, int xStart, int yTopStart, int tileSize, bool isFloat64, bool le, double noData, float noDataF, byte[] dst)
        {
            int nx = grid.NX;
            int ny = grid.NY;
            int step = isFloat64 ? 8 : 4;
            int pos = 0;
            for (int r = 0; r < tileSize; ++r) {
                int row = yTopStart + r;
                int j = ny - 1 - row;
                bool validRow = row < ny;
                for (int c = 0; c < tileSize; ++c) {
                    int i = xStart + c;
                    if (validRow && i < nx) {
                        double z = grid[i, j];
                        if (isFloat64)
                            WriteDouble(dst, pos, double.IsNaN(z) ? noData : z, le);
                        else
                            WriteFloat(dst, pos, double.IsNaN(z) ? noDataF : (float)z, le);
                    } else {
                        // Pad partial edge tiles with noData (or NaN when unset).
                        if (isFloat64)
                            WriteDouble(dst, pos, noData, le);
                        else
                            WriteFloat(dst, pos, noDataF, le);
                    }
                    pos += step;
                }
            }
        }

        // RFC 1950 zlib wrapper around System.IO.Compression.DeflateStream (works on netstandard2.0 without ZLibStream).
        static byte[] CompressZlib(byte[] raw)
        {
            using (var ms = new MemoryStream()) {
                // Header: CMF = 0x78 (deflate, 32K window), FLG = 0x9C (default compression, FCHECK valid).
                ms.WriteByte(0x78);
                ms.WriteByte(0x9C);
                using (var ds = new DeflateStream(ms, CompressionLevel.Optimal, true)) {
                    ds.Write(raw, 0, raw.Length);
                }
                uint adler = ComputeAdler32(raw);
                ms.WriteByte((byte)(adler >> 24));
                ms.WriteByte((byte)(adler >> 16));
                ms.WriteByte((byte)(adler >> 8));
                ms.WriteByte((byte)adler);
                return ms.ToArray();
            }
        }

        static uint ComputeAdler32(byte[] data)
        {
            const uint Mod = 65521;
            uint s1 = 1, s2 = 0;
            int i = 0;
            int len = data.Length;
            while (i < len) {
                int end = Math.Min(len, i + 5552);
                for (; i < end; ++i) {
                    s1 += data[i];
                    s2 += s1;
                }
                s1 %= Mod;
                s2 %= Mod;
            }
            return (s2 << 16) | s1;
        }

        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        static IfdEntry MakeShort(ushort tag, ushort val, bool le)
        {
            byte[] b = new byte[2];
            WriteUInt16(b, 0, val, le);
            return new IfdEntry { Tag = tag, Type = TypeShort, Count = 1, InlineOrPayload = b, IsInline = true };
        }

        static IfdEntry MakeLong(ushort tag, uint val, bool le)
        {
            byte[] b = new byte[4];
            WriteUInt32(b, 0, val, le);
            return new IfdEntry { Tag = tag, Type = TypeLong, Count = 1, InlineOrPayload = b, IsInline = true };
        }

        static IfdEntry MakeLongArray(ushort tag, uint[] vals, bool le)
        {
            byte[] b = EncodeLongArray(vals, le);
            return new IfdEntry { Tag = tag, Type = TypeLong, Count = (uint)vals.Length, InlineOrPayload = b, IsInline = b.Length <= 4 };
        }

        static byte[] EncodeLongArray(uint[] vals, bool le)
        {
            byte[] b = new byte[vals.Length * 4];
            for (int i = 0; i < vals.Length; ++i)
                WriteUInt32(b, i * 4, vals[i], le);
            return b;
        }

        static IfdEntry MakeShortArray(ushort tag, ushort[] vals, bool le)
        {
            byte[] b = new byte[vals.Length * 2];
            for (int i = 0; i < vals.Length; ++i)
                WriteUInt16(b, i * 2, vals[i], le);
            return new IfdEntry { Tag = tag, Type = TypeShort, Count = (uint)vals.Length, InlineOrPayload = b, IsInline = b.Length <= 4 };
        }

        static IfdEntry MakeDoubleArray(ushort tag, double[] vals, bool le)
        {
            byte[] b = new byte[vals.Length * 8];
            for (int i = 0; i < vals.Length; ++i)
                WriteDouble(b, i * 8, vals[i], le);
            return new IfdEntry { Tag = tag, Type = TypeDouble, Count = (uint)vals.Length, InlineOrPayload = b, IsInline = false };
        }

        static void WriteUInt16(byte[] buf, int offset, ushort val, bool le)
        {
            if (le) {
                buf[offset] = (byte)val;
                buf[offset + 1] = (byte)(val >> 8);
            } else {
                buf[offset] = (byte)(val >> 8);
                buf[offset + 1] = (byte)val;
            }
        }

        static void WriteUInt32(byte[] buf, int offset, uint val, bool le)
        {
            if (le) {
                buf[offset] = (byte)val;
                buf[offset + 1] = (byte)(val >> 8);
                buf[offset + 2] = (byte)(val >> 16);
                buf[offset + 3] = (byte)(val >> 24);
            } else {
                buf[offset] = (byte)(val >> 24);
                buf[offset + 1] = (byte)(val >> 16);
                buf[offset + 2] = (byte)(val >> 8);
                buf[offset + 3] = (byte)val;
            }
        }

        static void WriteFloat(byte[] buf, int offset, float val, bool le)
        {
            byte[] raw = BitConverter.GetBytes(val);
            if (BitConverter.IsLittleEndian == le) {
                buf[offset] = raw[0];
                buf[offset + 1] = raw[1];
                buf[offset + 2] = raw[2];
                buf[offset + 3] = raw[3];
            } else {
                buf[offset] = raw[3];
                buf[offset + 1] = raw[2];
                buf[offset + 2] = raw[1];
                buf[offset + 3] = raw[0];
            }
        }

        static void WriteDouble(byte[] buf, int offset, double val, bool le)
        {
            ulong bits = (ulong)BitConverter.DoubleToInt64Bits(val);
            if (le) {
                WriteUInt32(buf, offset, (uint)bits, true);
                WriteUInt32(buf, offset + 4, (uint)(bits >> 32), true);
            } else {
                WriteUInt32(buf, offset, (uint)(bits >> 32), false);
                WriteUInt32(buf, offset + 4, (uint)bits, false);
            }
        }
    }
}
