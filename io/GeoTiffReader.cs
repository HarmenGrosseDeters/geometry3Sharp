using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Text;

namespace g3
{
    /// <summary>
    /// Clean-room Baseline TIFF 6.0 / OGC GeoTIFF 1.1 reader for single-band IEEE floating-point height rasters.
    /// Supports little-endian (<c>II</c>) and big-endian (<c>MM</c>) classic TIFFs, 32-bit and 64-bit floats,
    /// uncompressed, LZW (TIFF 6.0), and zlib/Deflate payloads, stripped and tiled layouts, <c>ModelPixelScaleTag</c> +
    /// <c>ModelTiepointTag</c> or axis-aligned <c>ModelTransformationTag</c>, <c>GTRasterTypeGeoKey</c>, and
    /// <c>GDAL_NODATA</c>. Returns a structured <see cref="HeightGridReadResult"/> without throwing on malformed input.
    /// </summary>
    public static class GeoTiffReader
    {
        const ushort TagImageWidth = 256;
        const ushort TagImageLength = 257;
        const ushort TagBitsPerSample = 258;
        const ushort TagCompression = 259;
        const ushort TagStripOffsets = 273;
        const ushort TagOrientation = 274;
        const ushort TagSamplesPerPixel = 277;
        const ushort TagRowsPerStrip = 278;
        const ushort TagStripByteCounts = 279;
        const ushort TagPlanarConfiguration = 284;
        const ushort TagPredictor = 317;
        const ushort TagTileWidth = 322;
        const ushort TagTileLength = 323;
        const ushort TagTileOffsets = 324;
        const ushort TagTileByteCounts = 325;
        const ushort TagSampleFormat = 339;
        const ushort TagModelPixelScale = 33550;
        const ushort TagModelTiepoint = 33922;
        const ushort TagModelTransformation = 34264;
        const ushort TagGeoKeyDirectory = 34735;
        const ushort TagGdalNoData = 42113;
        const ushort TagGdalMetadata = 42112;
        const ushort TagNewSubfileType = 254;
        const ushort TagSubfileType = 255;
        const int MaxImagesLooked = 1024;

        const ushort GeoKeyModelType = 1024;
        const ushort ModelTypeGeographic = 2;
        const ushort GeoKeyRasterType = 1025;

        const ushort TypeByte = 1;
        const ushort TypeAscii = 2;
        const ushort TypeShort = 3;
        const ushort TypeLong = 4;
        const ushort TypeRational = 5;
        const ushort TypeSByte = 6;
        const ushort TypeUndefined = 7;
        const ushort TypeSShort = 8;
        const ushort TypeSLong = 9;
        const ushort TypeSRational = 10;
        const ushort TypeFloat = 11;
        const ushort TypeDouble = 12;

        const ushort CompressionNone = 1;
        const ushort CompressionLzw = 5;
        const ushort CompressionAdobeDeflate = 8;
        const ushort CompressionDeflate = 32946;
        // RFC 1951 theoretical maximum compression ratio (~1032:1 for all-zero blocks).
        const long MaxDeflateExpansionRatio = 1032;
        // Bounded worst-case TIFF 6.0 12-bit LZW table expansion ratio before ClearCode reset.
        const long MaxLzwExpansionRatio = 1500;
        // hard cap of the decoded bytes of one compressed strip or tile (the decode buffer is allocated once at this size before a byte is inflated): the
        // ratio above alone lets a 65 KB file ask for 64 MB and a 520 KB file for 512 MB; GDAL writes strips of a few KB and tiles of 256 x 256 to 512 x 512
        const long MaxDecodedChunkBytes = 64L * 1024 * 1024;

        struct TagEntry
        {
            public ushort Type;
            public uint Count;
            public int PayloadOffset;
        }

        /// <summary>
        /// Reads a GeoTIFF file from <paramref name="path"/> into a <see cref="HeightGrid"/>.
        /// </summary>
        public static HeightGridReadResult ReadFile(string path, HeightGridReadOptions options = null)
        {
            if (path == null)
                return HeightGridReadResult.Fail(HeightGridStatus.IoError, "path is null");
            try {
                using (var fs = File.OpenRead(path))
                    return Read(fs, options);
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException) {
                return HeightGridReadResult.Fail(HeightGridStatus.IoError, e.Message);
            }
        }

        /// <summary>
        /// Reads a GeoTIFF raster from <paramref name="stream"/> into a <see cref="HeightGrid"/>.
        /// </summary>
        public static HeightGridReadResult Read(Stream stream, HeightGridReadOptions options = null)
        {
            if (stream == null) throw new ArgumentNullException(nameof(stream));
            if (options == null) options = new HeightGridReadOptions();
            long maxNodes = Math.Min(Math.Max(1L, options.MaxNodes), 1L << 27);
            long maxStreamBytes = Math.Min(16L * 1024 * 1024 + maxNodes * 8L, (long)int.MaxValue - 1024);
            try {
                if (!TryReadBoundedBytes(stream, maxStreamBytes, out byte[] bytes))
                    return HeightGridReadResult.Fail(HeightGridStatus.TooLarge, "GeoTIFF stream exceeds maximum allowed size");
                return Read(bytes, options);
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is NotSupportedException) {
                return HeightGridReadResult.Fail(HeightGridStatus.IoError, e.Message);
            }
        }

        /// <summary>
        /// Reads a GeoTIFF raster from the in-memory byte array <paramref name="bytes"/>.
        /// </summary>
        public static HeightGridReadResult Read(byte[] bytes, HeightGridReadOptions options = null)
        {
            if (bytes == null) throw new ArgumentNullException(nameof(bytes));
            if (options == null) options = new HeightGridReadOptions();

            if (bytes.Length < 8)
                return HeightGridReadResult.Fail(HeightGridStatus.Truncated, "GeoTIFF header is shorter than 8 bytes");

            bool le;
            if (bytes[0] == (byte)'I' && bytes[1] == (byte)'I')
                le = true;
            else if (bytes[0] == (byte)'M' && bytes[1] == (byte)'M')
                le = false;
            else
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "invalid TIFF byte-order marker");

            ushort version = ReadUInt16(bytes, 2, le);
            if (version == 43)
                return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "BigTIFF is not supported");
            if (version != 42)
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "unsupported TIFF version " + version);

            uint ifdOffset = ReadUInt32(bytes, 4, le);
            if (ifdOffset < 8)
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "IFD offset points inside TIFF header");
            if ((long)ifdOffset + 2L > bytes.Length)
                return HeightGridReadResult.Fail(HeightGridStatus.Truncated, "IFD offset exceeds file length");

            ushort entryCount = ReadUInt16(bytes, (int)ifdOffset, le);
            long ifdEnd = (long)ifdOffset + 2L + 12L * entryCount;
            if (ifdEnd > bytes.Length)
                return HeightGridReadResult.Fail(HeightGridStatus.Truncated, "IFD entries extend past end of file");

            var tags = new Dictionary<ushort, TagEntry>();
            for (int i = 0; i < entryCount; ++i) {
                int entryPos = (int)ifdOffset + 2 + i * 12;
                ushort tagId = ReadUInt16(bytes, entryPos, le);
                if (!IsRelevantTag(tagId) || tags.ContainsKey(tagId))
                    continue;

                ushort fieldType = ReadUInt16(bytes, entryPos + 2, le);
                uint count = ReadUInt32(bytes, entryPos + 4, le);
                int elemSize = FieldTypeSize(fieldType);
                // the GDAL metadata only feeds a note: a damaged entry is left out and does not fail the read
                if (tagId == TagGdalMetadata && (elemSize <= 0 || count == 0 || ((long)elemSize * count > 4
                    && (ReadUInt32(bytes, entryPos + 8, le) < 8 || ReadUInt32(bytes, entryPos + 8, le) + (long)elemSize * count > bytes.Length))))
                    continue;
                if (elemSize <= 0)
                    return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "tag " + tagId + " has invalid TIFF type " + fieldType);
                if (count == 0)
                    return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "tag " + tagId + " has zero count");

                long totalBytes = (long)elemSize * count;
                int payloadOffset;
                if (totalBytes <= 4) {
                    payloadOffset = entryPos + 8;
                } else {
                    uint offset = ReadUInt32(bytes, entryPos + 8, le);
                    if (offset < 8)
                        return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "tag " + tagId + " offset points inside header");
                    if ((long)offset + totalBytes > bytes.Length)
                        return HeightGridReadResult.Fail(HeightGridStatus.Truncated, "tag " + tagId + " payload extends past end of file");
                    payloadOffset = (int)offset;
                }

                tags[tagId] = new TagEntry { Type = fieldType, Count = count, PayloadOffset = payloadOffset };
            }

            if (!TryGetUInt32Scalar(tags, TagImageWidth, bytes, le, out uint widthU, out HeightGridStatus status, out string msg))
                return HeightGridReadResult.Fail(status, msg ?? "missing ImageWidth tag");
            if (!TryGetUInt32Scalar(tags, TagImageLength, bytes, le, out uint heightU, out status, out msg))
                return HeightGridReadResult.Fail(status, msg ?? "missing ImageLength tag");

            if (widthU == 0 || heightU == 0)
                return HeightGridReadResult.Fail(HeightGridStatus.TooSmall, "raster width and height must be positive");

            long maxNodes = Math.Min(options.MaxNodes, 1L << 27);
            long nodesLong = (long)widthU * heightU;
            if (nodesLong > maxNodes || widthU > int.MaxValue || heightU > int.MaxValue)
                return HeightGridReadResult.Fail(HeightGridStatus.TooLarge, widthU + "x" + heightU + " exceeds MaxNodes");
            int nx = (int)widthU;
            int ny = (int)heightU;

            if (tags.ContainsKey(TagSamplesPerPixel)) {
                if (!TryGetUInt32Scalar(tags, TagSamplesPerPixel, bytes, le, out uint spp, out status, out msg))
                    return HeightGridReadResult.Fail(status, msg);
                if (spp != 1)
                    return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "only single-band rasters are supported (SamplesPerPixel=" + spp + ")");
            }

            if (!TryGetUInt32Scalar(tags, TagBitsPerSample, bytes, le, out uint bitsPerSample, out status, out msg))
                return HeightGridReadResult.Fail(status == HeightGridStatus.Ok ? HeightGridStatus.BadHeader : status, msg ?? "missing BitsPerSample tag");
            if (bitsPerSample != 32 && bitsPerSample != 64)
                return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "only 32-bit or 64-bit samples are supported (BitsPerSample=" + bitsPerSample + ")");
            int bytesPerSample = (int)(bitsPerSample / 8);

            if (!tags.ContainsKey(TagSampleFormat))
                return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "only IEEE floating-point SampleFormat=3 is supported (default unsigned integer SampleFormat=1)");
            if (!TryGetUInt32Scalar(tags, TagSampleFormat, bytes, le, out uint sampleFormat, out status, out msg))
                return HeightGridReadResult.Fail(status, msg ?? "invalid SampleFormat tag");
            if (sampleFormat != 3)
                return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "only IEEE floating-point SampleFormat=3 is supported (got " + sampleFormat + ")");

            ushort compression = CompressionNone;
            if (tags.ContainsKey(TagCompression)) {
                if (!TryGetUInt32Scalar(tags, TagCompression, bytes, le, out uint compU, out status, out msg))
                    return HeightGridReadResult.Fail(status, msg);
                if (compU != CompressionNone && compU != CompressionLzw && compU != CompressionAdobeDeflate && compU != CompressionDeflate)
                    return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "unsupported TIFF compression " + compU);
                compression = (ushort)compU;
            }

            if (tags.ContainsKey(TagPredictor)) {
                if (!TryGetUInt32Scalar(tags, TagPredictor, bytes, le, out uint predictor, out status, out msg))
                    return HeightGridReadResult.Fail(status, msg);
                if (predictor != 1)
                    return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "unsupported TIFF predictor " + predictor);
            }

            if (tags.ContainsKey(TagPlanarConfiguration)) {
                if (!TryGetUInt32Scalar(tags, TagPlanarConfiguration, bytes, le, out uint planar, out status, out msg))
                    return HeightGridReadResult.Fail(status, msg);
                if (planar != 1)
                    return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "unsupported PlanarConfiguration " + planar);
            }

            if (tags.ContainsKey(TagOrientation)) {
                if (!TryGetUInt32Scalar(tags, TagOrientation, bytes, le, out uint orient, out status, out msg))
                    return HeightGridReadResult.Fail(status, msg);
                if (orient != 1)
                    return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "unsupported TIFF Orientation " + orient);
            }

            if (!TryResolvePlacement(tags, bytes, le, nx, ny, options, out double x0, out double y0, out double cellSize, out bool geographic, out status, out msg))
                return HeightGridReadResult.Fail(status, msg);

            double? noData = options.NoDataValue;
            if (tags.TryGetValue(TagGdalNoData, out TagEntry noDataTag)) {
                if (noDataTag.Type != TypeAscii)
                    return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "GDAL_NODATA tag must be ASCII");
                string rawNoData = Encoding.ASCII.GetString(bytes, noDataTag.PayloadOffset, (int)noDataTag.Count).Trim('\0', ' ', '\t', '\r', '\n');
                if (rawNoData.Length > 0) {
                    if (!MeshIOUtil.TryParseDouble(rawNoData, out double parsedNd) || double.IsInfinity(parsedNd))
                        return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "invalid GDAL_NODATA value '" + rawNoData + "'");
                    if (!double.IsNaN(parsedNd))
                        noData = parsedNd;
                }
            }

            bool hasStrips = tags.ContainsKey(TagStripOffsets) || tags.ContainsKey(TagStripByteCounts) || tags.ContainsKey(TagRowsPerStrip);
            bool hasTiles = tags.ContainsKey(TagTileWidth) || tags.ContainsKey(TagTileLength) || tags.ContainsKey(TagTileOffsets) || tags.ContainsKey(TagTileByteCounts);
            if (hasStrips && hasTiles)
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "TIFF cannot mix strip and tile layout tags");
            if (!hasStrips && !hasTiles)
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "missing strip or tile raster layout tags");

            HeightGridReadResult result;
            if (hasStrips) {
                result = DecodeStrips(
                    tags, bytes, le, nx, ny, bytesPerSample, compression, noData, x0, y0, cellSize);
            } else {
                result = DecodeTiles(
                    tags, bytes, le, nx, ny, bytesPerSample, compression, noData, x0, y0, cellSize);
            }
            if (result.Ok) {
                result.GeographicPositions = geographic;
                if (geographic) {
                    const string note = "the positions are geographic (longitude and latitude, normally degrees), the heights are lengths: reproject before terrain work";
                    result.Message = result.Message.Length == 0 ? note : result.Message + "; " + note;
                }
                string notes = UnusedContent(tags, bytes, le, ifdOffset, ifdEnd);
                if (notes.Length > 0)
                    result.Message = result.Message.Length == 0 ? notes : notes + "; " + result.Message;
            }
            return result;
        }

        // what the file holds beyond the grid that was read: the values are right only if the caller does not need it
        static string UnusedContent(Dictionary<ushort, TagEntry> tags, byte[] bytes, bool le, uint ifdOffset, long ifdEnd)
        {
            var notes = new List<string>();
            if (tags.TryGetValue(TagGdalMetadata, out TagEntry meta) && meta.Type == TypeAscii) {
                string xml = Encoding.ASCII.GetString(bytes, meta.PayloadOffset, (int)meta.Count);
                if (!IsNeutral(xml, "role=\"scale\"", 1) || !IsNeutral(xml, "role=\"offset\"", 0))
                    notes.Add("the GDAL scale / offset of the file is not applied: the heights are the stored values");
            }
            // further images of full resolution (pages); reduced resolution overviews and masks repeat the first image
            var seen = new HashSet<uint> { ifdOffset };
            int pages = 0;
            long end = ifdEnd;
            while (end + 4 <= bytes.Length) {
                uint next = ReadUInt32(bytes, (int)end, le);
                if (next < 8 || (long)next + 2 > bytes.Length || !seen.Add(next) || seen.Count > MaxImagesLooked)
                    break;
                int count = ReadUInt16(bytes, (int)next, le);
                end = (long)next + 2 + 12L * count;
                if (end > bytes.Length)
                    break;
                uint subfileType = 0;
                bool hasNewType = false, oldTypeReduced = false;
                for (int i = 0; i < count; ++i) {
                    int pos = (int)next + 2 + 12 * i;
                    ushort tagId = ReadUInt16(bytes, pos, le);
                    if (tagId != TagNewSubfileType && tagId != TagSubfileType)
                        continue;
                    ushort type = ReadUInt16(bytes, pos + 2, le);
                    uint value = type == TypeShort ? ReadUInt16(bytes, pos + 8, le) : ReadUInt32(bytes, pos + 8, le);
                    if (tagId == TagNewSubfileType) {
                        hasNewType = true;
                        subfileType = value;
                    } else
                        oldTypeReduced = value == 2;
                }
                // the deprecated SubfileType 2 (reduced resolution) counts only without NewSubfileType
                if (!hasNewType && oldTypeReduced)
                    subfileType = 1;
                if ((subfileType & 5) == 0)
                    ++pages;
            }
            if (pages > 0)
                notes.Add("the file holds " + pages + (seen.Count > MaxImagesLooked ? " or more" : "") + " further image(s), only the first is read");
            return string.Join("; ", notes);
        }

        // true if every GDAL metadata item of the role has the value that changes nothing; an unreadable value is not neutral
        static bool IsNeutral(string xml, string role, double neutral)
        {
            int at = 0;
            while ((at = xml.IndexOf(role, at, StringComparison.Ordinal)) >= 0) {
                int from = xml.IndexOf('>', at);
                int to = from < 0 ? -1 : xml.IndexOf('<', from);
                if (to < 0 || xml[from - 1] == '/'
                    || !MeshIOUtil.TryParseDouble(xml.Substring(from + 1, to - from - 1).Trim(), out double value) || value != neutral)
                    return false;
                at = to;
            }
            return true;
        }

        static HeightGridReadResult DecodeStrips(
            Dictionary<ushort, TagEntry> tags,
            byte[] bytes,
            bool le,
            int nx,
            int ny,
            int bytesPerSample,
            ushort compression,
            double? noData,
            double x0,
            double y0,
            double cellSize)
        {
            if (!TryGetUInt32Array(tags, TagStripOffsets, bytes, le, out uint[] offsets, out HeightGridStatus status, out string msg))
                return HeightGridReadResult.Fail(status, msg ?? "missing StripOffsets tag");
            if (!TryGetUInt32Array(tags, TagStripByteCounts, bytes, le, out uint[] byteCounts, out status, out msg))
                return HeightGridReadResult.Fail(status, msg ?? "missing StripByteCounts tag");

            uint rowsPerStrip = (uint)ny;
            if (tags.ContainsKey(TagRowsPerStrip)) {
                if (!TryGetUInt32Scalar(tags, TagRowsPerStrip, bytes, le, out uint rps, out status, out msg))
                    return HeightGridReadResult.Fail(status, msg);
                if (rps == 0)
                    return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "RowsPerStrip must be positive");
                rowsPerStrip = Math.Min(rps, (uint)ny);
            }

            long expectedStrips = ((long)ny + rowsPerStrip - 1) / rowsPerStrip;
            if (offsets.Length != expectedStrips || byteCounts.Length != expectedStrips)
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "strip offset/byteCount array length mismatch");

            long totalCompressedBytes = 0;
            for (int s = 0; s < offsets.Length; ++s) {
                int rowsInStrip = (int)Math.Min(rowsPerStrip, ny - (long)s * rowsPerStrip);
                long expectedRawBytes = (long)rowsInStrip * nx * bytesPerSample;
                if (!ValidateChunkRange(bytes, offsets[s], byteCounts[s], compression, expectedRawBytes, out status, out msg))
                    return HeightGridReadResult.Fail(status, msg);
                totalCompressedBytes += byteCounts[s];
            }
            long effectiveCompressedBytes = Math.Min(totalCompressedBytes, (long)bytes.Length);
            long maxRatio = compression == CompressionLzw ? MaxLzwExpansionRatio : MaxDeflateExpansionRatio;
            if (compression != CompressionNone && (long)nx * ny * bytesPerSample > maxRatio * effectiveCompressedBytes + 4096L)
                return HeightGridReadResult.Fail(HeightGridStatus.TooLarge, "compressed strips exceed maximum compression expansion ratio");

            double[] z = null;
            byte[] scratch = new byte[8];
            byte[] decodedReuse = null;
            short[] lzwPrefix = null;
            byte[] lzwSuffix = null;
            byte[] lzwStack = null;

            for (int s = 0; s < offsets.Length; ++s) {
                int rowStart = (int)((long)s * rowsPerStrip);
                int rowsInStrip = Math.Min((int)rowsPerStrip, ny - rowStart);
                int expectedRawBytes = checked(rowsInStrip * nx * bytesPerSample);

                if (!DecodeChunkPayload(bytes, offsets[s], byteCounts[s], compression, expectedRawBytes,
                    ref decodedReuse, ref lzwPrefix, ref lzwSuffix, ref lzwStack,
                    out byte[] srcBuf, out int srcOffset, out status, out msg))
                    return HeightGridReadResult.Fail(status, msg);

                if (z == null)
                    z = new double[nx * ny];

                for (int rLocal = 0; rLocal < rowsInStrip; ++rLocal) {
                    int r = rowStart + rLocal;
                    int dstRow = nx * (ny - 1 - r);
                    int srcRow = srcOffset + rLocal * nx * bytesPerSample;
                    for (int c = 0; c < nx; ++c) {
                        double val = ReadSample(srcBuf, srcRow + c * bytesPerSample, bytesPerSample, le, scratch);
                        if (double.IsInfinity(val))
                            return HeightGridReadResult.Fail(HeightGridStatus.BadValue, "non-finite infinite elevation in GeoTIFF");
                        z[dstRow + c] = IsNoData(val, noData, bytesPerSample) ? double.NaN : val;
                    }
                }
            }

            return HeightGridReadResult.Success(new HeightGrid(z, nx, ny, x0, y0, cellSize), z);
        }

        static HeightGridReadResult DecodeTiles(
            Dictionary<ushort, TagEntry> tags,
            byte[] bytes,
            bool le,
            int nx,
            int ny,
            int bytesPerSample,
            ushort compression,
            double? noData,
            double x0,
            double y0,
            double cellSize)
        {
            if (!TryGetUInt32Scalar(tags, TagTileWidth, bytes, le, out uint tileWU, out HeightGridStatus status, out string msg))
                return HeightGridReadResult.Fail(status, msg ?? "missing TileWidth tag");
            if (!TryGetUInt32Scalar(tags, TagTileLength, bytes, le, out uint tileLU, out status, out msg))
                return HeightGridReadResult.Fail(status, msg ?? "missing TileLength tag");
            if (tileWU == 0 || tileLU == 0)
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "tile dimensions must be positive");
            // a tile may be larger than the image (its rest is padding), and MaxNodes does not limit it. What it can cost is bounded below: an uncompressed one has to be in
            // the file, a compressed one is limited by the expansion ratio and by MaxDecodedChunkBytes (64 MB)
            if ((ulong)tileWU * tileLU > (ulong)(int.MaxValue / bytesPerSample))
                return HeightGridReadResult.Fail(HeightGridStatus.TooLarge, "tile byte size exceeds integer limit");
            int tileW = (int)tileWU;
            int tileH = (int)tileLU;

            if (!TryGetUInt32Array(tags, TagTileOffsets, bytes, le, out uint[] offsets, out status, out msg))
                return HeightGridReadResult.Fail(status, msg ?? "missing TileOffsets tag");
            if (!TryGetUInt32Array(tags, TagTileByteCounts, bytes, le, out uint[] byteCounts, out status, out msg))
                return HeightGridReadResult.Fail(status, msg ?? "missing TileByteCounts tag");

            long tilesX = ((long)nx + tileW - 1) / tileW;
            long tilesY = ((long)ny + tileH - 1) / tileH;
            long expectedTiles = tilesX * tilesY;
            if (offsets.Length != expectedTiles || byteCounts.Length != expectedTiles)
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "tile offset/byteCount array length mismatch");

            int expectedRawBytes = tileW * tileH * bytesPerSample;

            long totalCompressedBytes = 0;
            for (int t = 0; t < offsets.Length; ++t) {
                if (!ValidateChunkRange(bytes, offsets[t], byteCounts[t], compression, expectedRawBytes, out status, out msg))
                    return HeightGridReadResult.Fail(status, msg);
                totalCompressedBytes += byteCounts[t];
            }
            long effectiveCompressedBytes = Math.Min(totalCompressedBytes, (long)bytes.Length);
            long maxRatio = compression == CompressionLzw ? MaxLzwExpansionRatio : MaxDeflateExpansionRatio;
            if (compression != CompressionNone && expectedTiles * expectedRawBytes > maxRatio * effectiveCompressedBytes + 4096L)
                return HeightGridReadResult.Fail(HeightGridStatus.TooLarge, "compressed tiles exceed maximum compression expansion ratio");

            double[] z = null;
            byte[] scratch = new byte[8];
            byte[] decodedReuse = null;
            short[] lzwPrefix = null;
            byte[] lzwSuffix = null;
            byte[] lzwStack = null;

            for (int ty = 0; ty < tilesY; ++ty) {
                int yStart = ty * tileH;
                int yCount = Math.Min(tileH, ny - yStart);
                for (int tx = 0; tx < tilesX; ++tx) {
                    int tIndex = ty * (int)tilesX + tx;
                    int xStart = tx * tileW;
                    int xCount = Math.Min(tileW, nx - xStart);

                    if (!DecodeChunkPayload(bytes, offsets[tIndex], byteCounts[tIndex], compression, expectedRawBytes,
                        ref decodedReuse, ref lzwPrefix, ref lzwSuffix, ref lzwStack,
                        out byte[] srcBuf, out int srcOffset, out status, out msg))
                        return HeightGridReadResult.Fail(status, msg);

                    if (z == null)
                        z = new double[nx * ny];

                    for (int rLocal = 0; rLocal < yCount; ++rLocal) {
                        int r = yStart + rLocal;
                        int dstRow = nx * (ny - 1 - r) + xStart;
                        int srcRow = srcOffset + rLocal * tileW * bytesPerSample;
                        for (int cLocal = 0; cLocal < xCount; ++cLocal) {
                            double val = ReadSample(srcBuf, srcRow + cLocal * bytesPerSample, bytesPerSample, le, scratch);
                            if (double.IsInfinity(val))
                                return HeightGridReadResult.Fail(HeightGridStatus.BadValue, "non-finite infinite elevation in GeoTIFF");
                            z[dstRow + cLocal] = IsNoData(val, noData, bytesPerSample) ? double.NaN : val;
                        }
                    }
                }
            }

            return HeightGridReadResult.Success(new HeightGrid(z, nx, ny, x0, y0, cellSize), z);
        }

        static bool ValidateChunkRange(
            byte[] bytes, uint offset, uint byteCount, ushort compression, long expectedRawBytes,
            out HeightGridStatus status, out string msg)
        {
            status = HeightGridStatus.Ok;
            msg = null;
            if (offset < 8) {
                status = HeightGridStatus.BadHeader;
                msg = "raster payload offset points inside TIFF header";
                return false;
            }
            if ((long)offset + byteCount > bytes.Length) {
                status = HeightGridStatus.Truncated;
                msg = "raster payload extends past end of file";
                return false;
            }
            if (compression == CompressionNone) {
                if (byteCount < expectedRawBytes) {
                    status = HeightGridStatus.Truncated;
                    msg = "uncompressed strip/tile is shorter than expected";
                    return false;
                }
            } else {
                int minBytes = compression == CompressionLzw ? 2 : 6;
                if (byteCount < minBytes) {
                    status = HeightGridStatus.Truncated;
                    msg = compression == CompressionLzw
                        ? "LZW strip/tile is shorter than minimum compressed payload"
                        : "compressed strip/tile is shorter than zlib header + trailer";
                    return false;
                }
                if (expectedRawBytes > MaxDecodedChunkBytes) {
                    status = HeightGridStatus.TooLarge;
                    msg = "compressed strip/tile decodes to more than " + MaxDecodedChunkBytes + " bytes";
                    return false;
                }
                long maxRatio = compression == CompressionLzw ? MaxLzwExpansionRatio : MaxDeflateExpansionRatio;
                if (expectedRawBytes > maxRatio * byteCount + 1024L) {
                    status = HeightGridStatus.TooLarge;
                    msg = "compressed strip/tile exceeds maximum compression expansion ratio";
                    return false;
                }
                if (compression != CompressionLzw) {
                    byte cmf = bytes[offset];
                    byte flg = bytes[offset + 1];
                    if ((cmf & 0x0F) != 8 || (((cmf << 8) | flg) % 31) != 0) {
                        status = HeightGridStatus.BadValue;
                        msg = "invalid zlib header in compressed strip/tile";
                        return false;
                    }
                    if ((flg & 0x20) != 0) {
                        status = HeightGridStatus.UnsupportedFormat;
                        msg = "preset zlib dictionary is not supported";
                        return false;
                    }
                }
            }
            return true;
        }

        static bool DecodeChunkPayload(
            byte[] bytes,
            uint offset,
            uint byteCount,
            ushort compression,
            int expectedRawBytes,
            ref byte[] decodedReuse,
            ref short[] lzwPrefix,
            ref byte[] lzwSuffix,
            ref byte[] lzwStack,
            out byte[] srcBuf,
            out int srcOffset,
            out HeightGridStatus status,
            out string msg)
        {
            status = HeightGridStatus.Ok;
            msg = null;
            if (compression == CompressionNone) {
                srcBuf = bytes;
                srcOffset = (int)offset;
                return true;
            }
            if (compression == CompressionLzw) {
                if (!DecompressTiffLzwExact(bytes, (int)offset, (int)byteCount, expectedRawBytes,
                    ref decodedReuse, ref lzwPrefix, ref lzwSuffix, ref lzwStack, out status, out msg)) {
                    srcBuf = null;
                    srcOffset = 0;
                    return false;
                }
            } else {
                if (!DecompressZlibExact(bytes, (int)offset, (int)byteCount, expectedRawBytes, ref decodedReuse, out status, out msg)) {
                    srcBuf = null;
                    srcOffset = 0;
                    return false;
                }
            }
            srcBuf = decodedReuse;
            srcOffset = 0;
            return true;
        }

        static bool DecompressTiffLzwExact(
            byte[] src,
            int offset,
            int byteCount,
            int expectedRawBytes,
            ref byte[] reuseBuffer,
            ref short[] prefix,
            ref byte[] suffix,
            ref byte[] stack,
            out HeightGridStatus status,
            out string msg)
        {
            status = HeightGridStatus.Ok;
            msg = null;
            if (expectedRawBytes == 0)
                return true;

            if (reuseBuffer == null || reuseBuffer.Length < expectedRawBytes)
                reuseBuffer = new byte[expectedRawBytes];
            if (prefix == null) prefix = new short[4096];
            if (suffix == null) suffix = new byte[4096];
            if (stack == null) stack = new byte[4096];

            int dstPos = 0;
            long bitPos = 0;
            long endBit = (long)byteCount * 8L;   // long: a chunk of more than 256 MiB must not overflow
            int codeSize = 9;
            int nextCode = 258;
            int prevCode = -1;
            byte firstChar = 0;

            while (bitPos + codeSize <= endBit) {
                int code = 0;
                for (int k = 0; k < codeSize; ++k) {
                    int b = (src[offset + (int)(bitPos >> 3)] >> (7 - (int)(bitPos & 7))) & 1;
                    code = (code << 1) | b;
                    ++bitPos;
                }

                if (code == 257)
                    break;
                if (code == 256) {
                    codeSize = 9;
                    nextCode = 258;
                    prevCode = -1;
                    firstChar = 0;
                    continue;
                }

                int len = 0;
                if (code < 256) {
                    firstChar = (byte)code;
                    stack[len++] = firstChar;
                } else if (code < nextCode) {
                    int c = code;
                    while (c >= 256) {
                        if (len >= stack.Length) {
                            status = HeightGridStatus.BadValue;
                            msg = "corrupt LZW dictionary cycle in compressed strip/tile";
                            return false;
                        }
                        stack[len++] = suffix[c];
                        c = prefix[c];
                    }
                    firstChar = (byte)c;
                    stack[len++] = firstChar;
                } else if (code == nextCode && prevCode >= 0) {
                    stack[len++] = firstChar;
                    int c = prevCode;
                    while (c >= 256) {
                        if (len >= stack.Length) {
                            status = HeightGridStatus.BadValue;
                            msg = "corrupt LZW dictionary cycle in compressed strip/tile";
                            return false;
                        }
                        stack[len++] = suffix[c];
                        c = prefix[c];
                    }
                    firstChar = (byte)c;
                    stack[len++] = firstChar;
                } else {
                    status = HeightGridStatus.BadValue;
                    msg = "invalid LZW code in compressed strip/tile";
                    return false;
                }

                if (dstPos + len > expectedRawBytes) {
                    status = HeightGridStatus.BadValue;
                    msg = "compressed strip/tile decoded more bytes than expected";
                    return false;
                }

                for (int i = len - 1; i >= 0; --i)
                    reuseBuffer[dstPos++] = stack[i];

                if (prevCode >= 0 && nextCode < 4096) {
                    prefix[nextCode] = (short)prevCode;
                    suffix[nextCode] = firstChar;
                    ++nextCode;
                    if (nextCode == 511) codeSize = 10;
                    else if (nextCode == 1023) codeSize = 11;
                    else if (nextCode == 2047) codeSize = 12;
                }
                prevCode = code;
            }

            if (dstPos < expectedRawBytes) {
                status = HeightGridStatus.Truncated;
                msg = "compressed strip/tile decoded fewer bytes than expected";
                return false;
            }
            return true;
        }

        static bool DecompressZlibExact(
            byte[] src, int offset, int byteCount, int expectedRawBytes, ref byte[] reuseBuffer,
            out HeightGridStatus status, out string msg)
        {
            status = HeightGridStatus.Ok;
            msg = null;
            if (expectedRawBytes == 0)
                return true;

            try {
                if (reuseBuffer == null || reuseBuffer.Length < expectedRawBytes)
                    reuseBuffer = new byte[expectedRawBytes];

                using (var ms = new MemoryStream(src, offset + 2, byteCount - 2, false))
                using (var ds = new DeflateStream(ms, CompressionMode.Decompress, false)) {
                    int totalRead = 0;
                    while (totalRead < expectedRawBytes) {
                        int n = ds.Read(reuseBuffer, totalRead, expectedRawBytes - totalRead);
                        if (n == 0) {
                            status = HeightGridStatus.Truncated;
                            msg = "compressed strip/tile decoded fewer bytes than expected";
                            return false;
                        }
                        totalRead += n;
                    }

                    int extra = ds.ReadByte();
                    if (extra >= 0) {
                        status = HeightGridStatus.BadValue;
                        msg = "compressed strip/tile decoded more bytes than expected";
                        return false;
                    }
                }

                uint expectedAdler = ReadUInt32(src, offset + byteCount - 4, false);
                uint actualAdler = ComputeAdler32(reuseBuffer, 0, expectedRawBytes);
                if (actualAdler != expectedAdler) {
                    status = HeightGridStatus.BadValue;
                    msg = "zlib Adler-32 checksum mismatch in compressed strip/tile";
                    return false;
                }
                return true;
            } catch (InvalidDataException e) {
                status = HeightGridStatus.BadValue;
                msg = "corrupt Deflate stream: " + e.Message;
                return false;
            }
        }

        static uint ComputeAdler32(byte[] buf, int offset, int count)
        {
            const uint mod = 65521;
            uint s1 = 1, s2 = 0;
            for (int i = 0; i < count; ++i) {
                s1 += buf[offset + i];
                if (s1 >= mod) s1 -= mod;
                s2 += s1;
                if (s2 >= mod) s2 -= mod;
            }
            return (s2 << 16) | s1;
        }

        static bool TryResolvePlacement(
            Dictionary<ushort, TagEntry> tags,
            byte[] bytes,
            bool le,
            int nx,
            int ny,
            HeightGridReadOptions options,
            out double x0,
            out double y0,
            out double cellSize,
            out bool geographic,
            out HeightGridStatus status,
            out string msg)
        {
            geographic = false;
            x0 = 0;
            y0 = 0;
            cellSize = 0;
            status = HeightGridStatus.BadHeader;
            msg = null;

            double sx, sy, xTL, yTL;

            if (tags.TryGetValue(TagModelPixelScale, out TagEntry scaleTag) && tags.TryGetValue(TagModelTiepoint, out TagEntry tieTag)) {
                if (!TryReadDoubleArray(scaleTag, bytes, le, 2, out double[] scale, out status, out msg))
                    return false;
                if (!TryReadDoubleArray(tieTag, bytes, le, 6, out double[] tie, out status, out msg))
                    return false;

                sx = scale[0];
                sy = scale[1];
                if (!IsFinite(sx) || !IsFinite(sy) || sx <= 0 || sy <= 0) {
                    status = sx < 0 || sy < 0 ? HeightGridStatus.UnsupportedFormat : HeightGridStatus.BadHeader;
                    msg = "ModelPixelScaleTag must have positive finite X and Y scales";
                    return false;
                }

                double iTie = tie[0], jTie = tie[1], xTie = tie[3], yTie = tie[4];
                if (!IsFinite(iTie) || !IsFinite(jTie) || !IsFinite(xTie) || !IsFinite(yTie)) {
                    status = HeightGridStatus.BadHeader;
                    msg = "ModelTiepointTag contains non-finite coordinates";
                    return false;
                }

                xTL = xTie - iTie * sx;
                yTL = yTie + jTie * sy;
            } else if (tags.TryGetValue(TagModelTransformation, out TagEntry xformTag)) {
                if (xformTag.Count != 16) {
                    status = HeightGridStatus.BadHeader;
                    msg = "ModelTransformationTag must contain 16 values";
                    return false;
                }
                if (!TryReadDoubleArray(xformTag, bytes, le, 16, out double[] m, out status, out msg))
                    return false;
                for (int k = 0; k < 12; ++k) {
                    if (!IsFinite(m[k])) {
                        status = HeightGridStatus.BadHeader;
                        msg = "ModelTransformationTag contains non-finite entries";
                        return false;
                    }
                }
                if (Math.Abs(m[1]) > 1e-9 || Math.Abs(m[4]) > 1e-9 || Math.Abs(m[2]) > 1e-9 ||
                    Math.Abs(m[6]) > 1e-9 || Math.Abs(m[8]) > 1e-9 || Math.Abs(m[9]) > 1e-9) {
                    status = HeightGridStatus.UnsupportedFormat;
                    msg = "rotated or sheared ModelTransformationTag is not supported";
                    return false;
                }
                sx = m[0];
                sy = -m[5];
                if (sx == 0 || sy == 0) {
                    status = HeightGridStatus.BadHeader;
                    msg = "ModelTransformationTag has zero scale";
                    return false;
                }
                if (sx < 0 || sy < 0) {
                    status = HeightGridStatus.UnsupportedFormat;
                    msg = "negative or inverted axis in ModelTransformationTag is not supported";
                    return false;
                }
                xTL = m[3];
                yTL = m[7];
            } else {
                status = HeightGridStatus.BadHeader;
                msg = "missing GeoTIFF placement tags (ModelPixelScaleTag+ModelTiepointTag or ModelTransformationTag)";
                return false;
            }

            if (Math.Abs(sx - sy) > options.GridTolerance * Math.Max(sx, sy)) {
                status = HeightGridStatus.NonSquareCells;
                msg = "non-square GeoTIFF pixels: dx=" + sx + ", dy=" + sy;
                return false;
            }
            cellSize = sx == sy ? sx : 0.5 * (sx + sy);
            // the difference adds up from the top left corner to the far end of the grid
            double farthest = 0.5 * Math.Abs(sx - sy) * (Math.Max(nx, ny) - 0.5);
            if (farthest > options.GridTolerance * cellSize) {
                status = HeightGridStatus.NonSquareCells;
                msg = "non-square GeoTIFF pixels: dx=" + sx.ToString("R", CultureInfo.InvariantCulture) + ", dy=" + sy.ToString("R", CultureInfo.InvariantCulture)
                    + ", which over " + nx + " x " + ny + " nodes is more than GridTolerance";
                return false;
            }

            bool pixelIsPoint = false;
            if (tags.TryGetValue(TagGeoKeyDirectory, out TagEntry geoKeysTag)) {
                if (geoKeysTag.Type != TypeShort || geoKeysTag.Count < 4) {
                    status = HeightGridStatus.BadHeader;
                    msg = "GeoKeyDirectoryTag must be a SHORT array with at least 4 entries";
                    return false;
                }
                ushort numberOfKeys = ReadUInt16(bytes, geoKeysTag.PayloadOffset + 6, le);
                if ((long)geoKeysTag.Count < 4L + 4L * numberOfKeys) {
                    status = HeightGridStatus.BadHeader;
                    msg = "GeoKeyDirectoryTag length is smaller than key count declares";
                    return false;
                }
                for (int k = 0; k < numberOfKeys; ++k) {
                    int pos = geoKeysTag.PayloadOffset + (4 + 4 * k) * 2;
                    ushort keyId = ReadUInt16(bytes, pos, le);
                    ushort tiffLoc = ReadUInt16(bytes, pos + 2, le);
                    ushort count = ReadUInt16(bytes, pos + 4, le);
                    ushort valOff = ReadUInt16(bytes, pos + 6, le);
                    // only reported: a malformed model type changes nothing
                    if (keyId == GeoKeyModelType && tiffLoc == 0 && count == 1)
                        geographic = valOff == ModelTypeGeographic;
                    if (keyId == GeoKeyRasterType) {
                        if (tiffLoc != 0 || count != 1) {
                            status = HeightGridStatus.UnsupportedFormat;
                            msg = "GTRasterTypeGeoKey must be an inline single SHORT value";
                            return false;
                        }
                        if (valOff == 1)
                            pixelIsPoint = false;
                        else if (valOff == 2)
                            pixelIsPoint = true;
                        else {
                            status = HeightGridStatus.UnsupportedFormat;
                            msg = "unsupported GTRasterTypeGeoKey value " + valOff;
                            return false;
                        }
                    }
                }
            }

            if (pixelIsPoint) {
                x0 = xTL;
                y0 = yTL - (ny - 1) * cellSize;
            } else {
                x0 = xTL + 0.5 * cellSize;
                y0 = yTL - (ny - 0.5) * cellSize;
            }

            if (!IsFinite(x0) || !IsFinite(y0) || !IsFinite(cellSize) || cellSize <= 0) {
                status = HeightGridStatus.BadHeader;
                msg = "non-finite grid origin computed from GeoTIFF metadata";
                return false;
            }

            status = HeightGridStatus.Ok;
            return true;
        }

        static bool IsRelevantTag(ushort tagId)
        {
            switch (tagId) {
                case TagImageWidth:
                case TagImageLength:
                case TagBitsPerSample:
                case TagCompression:
                case TagStripOffsets:
                case TagOrientation:
                case TagSamplesPerPixel:
                case TagRowsPerStrip:
                case TagStripByteCounts:
                case TagPlanarConfiguration:
                case TagPredictor:
                case TagTileWidth:
                case TagTileLength:
                case TagTileOffsets:
                case TagTileByteCounts:
                case TagSampleFormat:
                case TagModelPixelScale:
                case TagModelTiepoint:
                case TagModelTransformation:
                case TagGeoKeyDirectory:
                case TagGdalNoData:
                case TagGdalMetadata:
                    return true;
                default:
                    return false;
            }
        }

        static int FieldTypeSize(ushort fieldType)
        {
            switch (fieldType) {
                case TypeByte:
                case TypeAscii:
                case TypeSByte:
                case TypeUndefined:
                    return 1;
                case TypeShort:
                case TypeSShort:
                    return 2;
                case TypeLong:
                case TypeSLong:
                case TypeFloat:
                    return 4;
                case TypeRational:
                case TypeSRational:
                case TypeDouble:
                    return 8;
                default:
                    return 0;
            }
        }

        static bool TryGetUInt32Scalar(
            Dictionary<ushort, TagEntry> tags, ushort tagId, byte[] bytes, bool le,
            out uint value, out HeightGridStatus status, out string msg)
        {
            value = 0;
            if (!tags.TryGetValue(tagId, out TagEntry tag)) {
                status = HeightGridStatus.BadHeader;
                msg = null;
                return false;
            }
            if (tag.Count != 1) {
                status = HeightGridStatus.UnsupportedFormat;
                msg = "tag " + tagId + " expected scalar count=1 but got " + tag.Count;
                return false;
            }
            if (tag.Type == TypeShort) {
                value = ReadUInt16(bytes, tag.PayloadOffset, le);
                status = HeightGridStatus.Ok;
                msg = null;
                return true;
            }
            if (tag.Type == TypeLong) {
                value = ReadUInt32(bytes, tag.PayloadOffset, le);
                status = HeightGridStatus.Ok;
                msg = null;
                return true;
            }
            status = HeightGridStatus.BadHeader;
            msg = "tag " + tagId + " has unexpected integer field type " + tag.Type;
            return false;
        }

        static bool TryGetUInt32Array(
            Dictionary<ushort, TagEntry> tags, ushort tagId, byte[] bytes, bool le,
            out uint[] values, out HeightGridStatus status, out string msg)
        {
            values = null;
            if (!tags.TryGetValue(tagId, out TagEntry tag)) {
                status = HeightGridStatus.BadHeader;
                msg = null;
                return false;
            }
            if (tag.Type != TypeShort && tag.Type != TypeLong) {
                status = HeightGridStatus.BadHeader;
                msg = "tag " + tagId + " must be SHORT or LONG array";
                return false;
            }
            if (tag.Count > int.MaxValue) {
                status = HeightGridStatus.TooLarge;
                msg = "tag " + tagId + " array count exceeds limit";
                return false;
            }
            int n = (int)tag.Count;
            values = new uint[n];
            int step = tag.Type == TypeShort ? 2 : 4;
            for (int i = 0; i < n; ++i) {
                int p = tag.PayloadOffset + i * step;
                values[i] = step == 2 ? ReadUInt16(bytes, p, le) : ReadUInt32(bytes, p, le);
            }
            status = HeightGridStatus.Ok;
            msg = null;
            return true;
        }

        static bool TryReadDoubleArray(
            TagEntry tag, byte[] bytes, bool le, int minCount,
            out double[] values, out HeightGridStatus status, out string msg)
        {
            values = null;
            if (tag.Type != TypeDouble || tag.Count < minCount || tag.Count > int.MaxValue) {
                status = HeightGridStatus.BadHeader;
                msg = "expected DOUBLE array with at least " + minCount + " elements";
                return false;
            }
            int n = (int)tag.Count;
            values = new double[n];
            byte[] scratch = new byte[8];
            for (int i = 0; i < n; ++i)
                values[i] = ReadDouble(bytes, tag.PayloadOffset + i * 8, le, scratch);
            status = HeightGridStatus.Ok;
            msg = null;
            return true;
        }

        static double ReadSample(byte[] buf, int pos, int bytesPerSample, bool le, byte[] scratch)
        {
            return bytesPerSample == 4 ? ReadSingle(buf, pos, le, scratch) : ReadDouble(buf, pos, le, scratch);
        }

        static float ReadSingle(byte[] buf, int pos, bool le, byte[] scratch)
        {
            if (BitConverter.IsLittleEndian == le)
                return BitConverter.ToSingle(buf, pos);
            scratch[0] = buf[pos + 3];
            scratch[1] = buf[pos + 2];
            scratch[2] = buf[pos + 1];
            scratch[3] = buf[pos];
            return BitConverter.ToSingle(scratch, 0);
        }

        static double ReadDouble(byte[] buf, int pos, bool le, byte[] scratch)
        {
            if (BitConverter.IsLittleEndian == le)
                return BitConverter.ToDouble(buf, pos);
            for (int i = 0; i < 8; ++i)
                scratch[i] = buf[pos + 7 - i];
            return BitConverter.ToDouble(scratch, 0);
        }

        static ushort ReadUInt16(byte[] buf, int pos, bool le)
        {
            return le
                ? (ushort)(buf[pos] | (buf[pos + 1] << 8))
                : (ushort)((buf[pos] << 8) | buf[pos + 1]);
        }

        static uint ReadUInt32(byte[] buf, int pos, bool le)
        {
            return le
                ? (uint)(buf[pos] | (buf[pos + 1] << 8) | (buf[pos + 2] << 16) | (buf[pos + 3] << 24))
                : (uint)((buf[pos] << 24) | (buf[pos + 1] << 16) | (buf[pos + 2] << 8) | buf[pos + 3]);
        }

        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        static bool IsNoData(double v, double? noData, int bytesPerSample)
        {
            if (double.IsNaN(v))
                return true;
            if (!noData.HasValue)
                return false;
            if (v == noData.Value)
                return true;
            return bytesPerSample == 4 && v == (double)(float)noData.Value;
        }

        static bool TryReadBoundedBytes(Stream stream, long maxBytes, out byte[] bytes)
        {
            if (stream.CanSeek) {
                long remaining = stream.Length - stream.Position;
                if (remaining > maxBytes) {
                    bytes = null;
                    return false;
                }
            }
            if (stream is MemoryStream ms && ms.TryGetBuffer(out ArraySegment<byte> seg)) {
                int remaining = seg.Count - (int)ms.Position;
                if (remaining <= 0) {
                    bytes = new byte[0];
                    return true;
                }
                if (remaining > maxBytes) {
                    bytes = null;
                    return false;
                }
                bytes = new byte[remaining];
                Buffer.BlockCopy(seg.Array, seg.Offset + (int)ms.Position, bytes, 0, remaining);
                return true;
            }
            using (var copy = new MemoryStream()) {
                byte[] chunk = new byte[81920];
                long total = 0;
                int n;
                while ((n = stream.Read(chunk, 0, chunk.Length)) > 0) {
                    total += n;
                    if (total > maxBytes) {
                        bytes = null;
                        return false;
                    }
                    copy.Write(chunk, 0, n);
                }
                bytes = copy.ToArray();
                return true;
            }
        }
    }
}
