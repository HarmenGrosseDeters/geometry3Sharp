using System;
using System.Collections.Generic;
using System.IO;
using System.Security;
using System.Text;
using System.Threading;
using System.Diagnostics.CodeAnalysis;

namespace g3
{
    /// <summary>
    /// Outcome of reading an uncompressed LAS point cloud (<see cref="LasReader"/>).
    /// Experimental additive API.
    /// </summary>
    public enum LasStatus
    {
        /// <summary>The LAS input was read and validated without error.</summary>
        Ok = 0,
        /// <summary>The file or stream could not be opened or read.</summary>
        IoError,
        /// <summary>The input does not start with the four-byte <c>LASF</c> file signature.</summary>
        NotLas,
        /// <summary>A public header field or variable length record framing is invalid or inconsistent.</summary>
        BadHeader,
        /// <summary>The LAS version is outside the supported range 1.0 through 1.5.</summary>
        UnsupportedVersion,
        /// <summary>The point data record format is outside 0..10 or not permitted by the file's LAS version.</summary>
        UnsupportedPointFormat,
        /// <summary>The file is LAZ-compressed (LASzip high bit on point format or <c>laszip encoded</c> VLR).</summary>
        Compressed,
        /// <summary>The input ended before the public header, VLRs, point offset, or point records were complete.</summary>
        Truncated,
        /// <summary>The point count exceeds <see cref="LasReadOptions.MaxPoints"/> or the internal allocation cap.</summary>
        TooLarge
    }

    /// <summary>
    /// Per-point ASPRS classification flags normalized across point data record formats 0 through 10.
    /// Formats 0..5 store Synthetic, Key-Point, and Withheld in bits 5..7 of the classification byte;
    /// formats 6..10 store Synthetic, Key-Point, Withheld, and Overlap in bits 0..3 of the flags byte.
    /// </summary>
    [Flags]
    public enum LasClassificationFlags : byte
    {
        /// <summary>No classification flags set.</summary>
        None = 0,
        /// <summary>Point was created by a technique other than direct observation.</summary>
        Synthetic = 1 << 0,
        /// <summary>Point is a model key-point.</summary>
        KeyPoint = 1 << 1,
        /// <summary>Point should not be included in processing (withheld / deleted).</summary>
        Withheld = 1 << 2,
        /// <summary>Point lies in the overlap region of two or more swaths (formats 6..10 only).</summary>
        Overlap = 1 << 3
    }

    /// <summary>
    /// 16-bit per-channel RGB color carried by LAS point data record formats 2, 3, 5, 7, 8, and 10.
    /// </summary>
    public struct LasColor16 : IEquatable<LasColor16>
    {
        /// <summary>Red channel (0..65535).</summary>
        public ushort R;
        /// <summary>Green channel (0..65535).</summary>
        public ushort G;
        /// <summary>Blue channel (0..65535).</summary>
        public ushort B;

        /// <summary>Creates an RGB color with 16-bit channels.</summary>
        public LasColor16(ushort r, ushort g, ushort b)
        {
            R = r;
            G = g;
            B = b;
        }

        /// <inheritdoc/>
        public bool Equals(LasColor16 other)
        {
            return R == other.R && G == other.G && B == other.B;
        }

        /// <inheritdoc/>
        public override bool Equals(object obj)
        {
            return obj is LasColor16 other && Equals(other);
        }

        /// <inheritdoc/>
        public override int GetHashCode()
        {
            unchecked {
                int h = R;
                h = (h * 397) ^ G;
                h = (h * 397) ^ B;
                return h;
            }
        }

        /// <summary>Equality operator.</summary>
        public static bool operator ==(LasColor16 a, LasColor16 b) => a.Equals(b);

        /// <summary>Inequality operator.</summary>
        public static bool operator !=(LasColor16 a, LasColor16 b) => !a.Equals(b);

        /// <inheritdoc/>
        public override string ToString() => "(" + R + ", " + G + ", " + B + ")";
    }

    /// <summary>
    /// Options controlling <see cref="LasReader"/> memory limits and optional classification filtering.
    /// </summary>
    [Experimental("G3EXP002")]
    public class LasReadOptions
    {
        /// <summary>
        /// Maximum number of points to load into memory (default 50,000,000; internally capped at 80,000,000
        /// so single arrays stay below the 2 GB limit on .NET Framework). When <see cref="Classes"/> is null,
        /// files whose header declares more points than this limit are rejected with <see cref="LasStatus.TooLarge"/>
        /// before allocating point arrays; when <see cref="Classes"/> is set, the limit applies to the kept points.
        /// </summary>
        public long MaxPoints = 50_000_000;

        /// <summary>
        /// Optional set of ASPRS classification codes to keep (for example, <c>new byte[] { 2 }</c> for ground).
        /// When <c>null</c> (default), all points are loaded. An empty collection keeps zero points.
        /// </summary>
        public IEnumerable<byte> Classes = null;

        /// <summary>
        /// Optional pluggable LAZ decompressor invoked when <see cref="LasReader"/> detects LAZ-compressed data
        /// (point format high bit <c>0x80</c> or a <c>laszip encoded</c> VLR/EVLR with record ID 22204).
        /// When <c>null</c> (default), LAZ inputs continue to return <see cref="LasStatus.Compressed"/> unchanged.
        /// </summary>
        public ILazDecompressor LazDecompressor = null;

        /// <summary>
        /// Optional cancellation token forwarded to <see cref="LazDecompressor"/>.
        /// Defaults to <see cref="CancellationToken.None"/>.
        /// </summary>
        public CancellationToken Cancel = default(CancellationToken);
    }

    /// <summary>
    /// Uncompressed LAS point cloud loaded by <see cref="LasReader"/> or constructed directly for <see cref="LasWriter"/>.
    /// Experimental additive API.
    /// </summary>
    [Experimental("G3EXP002")]
    public class LasPointCloud
    {
        /// <summary>
        /// World-space point coordinates (<c>raw * Scale + Offset</c>) in double precision.
        /// Directly usable as <c>IList&lt;Vector3d&gt;</c> (for example with <c>ClothSimulationFilter</c>).
        /// </summary>
        public Vector3d[] Points { get; }

        /// <summary>
        /// ASPRS classification code per point (0..31 for formats 0..5, 0..255 for formats 6..10).
        /// </summary>
        public byte[] Classification { get; }

        /// <summary>Pulse return intensity per point (0..65535).</summary>
        public ushort[] Intensity { get; }

        /// <summary>Return number within the pulse per point (0..7 for formats 0..5, 0..15 for formats 6..10).</summary>
        public byte[] ReturnNumber { get; }

        /// <summary>Total number of returns for the pulse per point (0..7 for formats 0..5, 0..15 for formats 6..10).</summary>
        public byte[] NumberOfReturns { get; }

        /// <summary>Normalized classification flags (Synthetic, KeyPoint, Withheld, Overlap) per point.</summary>
        public LasClassificationFlags[] ClassificationFlags { get; }

        /// <summary>
        /// 16-bit per-channel RGB color per point when the file's point format includes RGB
        /// (formats 2, 3, 5, 7, 8, and 10), or <c>null</c> otherwise.
        /// </summary>
        public LasColor16[] Rgb { get; }

        /// <summary>True when the cloud carries RGB channels.</summary>
        public bool HasRgb => Rgb != null;

        /// <summary>
        /// Per-point GPS timestamp when the file's point format includes GPS time
        /// (formats 1, 3, 4, 5, 6, 7, 8, 9, and 10), or <c>null</c> otherwise.
        /// </summary>
        public double[] GpsTime { get; }

        /// <summary>
        /// True when <see cref="GpsTime"/> is Adjusted Standard GPS Time (seconds since the GPS epoch minus 1e9; Global Encoding bit 0),
        /// false when it is GPS Week Time (seconds of the week). <see cref="LasWriter"/> writes it back.
        /// </summary>
        public bool GpsTimeIsAdjustedStandard { get; internal set; }

        /// <summary>True when the cloud carries GPS timestamps.</summary>
        public bool HasGpsTime => GpsTime != null;

        /// <summary>
        /// 16-bit near-infrared (NIR) channel per point when the file's point format includes NIR
        /// (formats 8 and 10), or <c>null</c> otherwise.
        /// </summary>
        public ushort[] Nir { get; }

        /// <summary>True when the cloud carries NIR values.</summary>
        public bool HasNir => Nir != null;

        /// <summary>Number of points loaded into this cloud (after any <see cref="LasReadOptions.Classes"/> filter).</summary>
        public int Count => Points.Length;

        /// <summary>Total number of point records declared in the LAS header (before filtering).</summary>
        public ulong TotalPointCount { get; }

        /// <summary>LAS version major component (always 1 for supported files).</summary>
        public byte VersionMajor { get; }

        /// <summary>LAS version minor component (0 through 5).</summary>
        public byte VersionMinor { get; }

        /// <summary>LAS specification version as <see cref="System.Version"/>.</summary>
        public Version Version { get; }

        /// <summary>Point data record format (0 through 10).</summary>
        public byte PointFormat { get; }

        /// <summary>Byte length of each point record in the file (including any extra bytes).</summary>
        public ushort PointRecordLength { get; }

        /// <summary>Coordinate scale factors from the public header block.</summary>
        public Vector3d Scale { get; }

        /// <summary>Coordinate offsets from the public header block.</summary>
        public Vector3d Offset { get; }

        /// <summary>True when <see cref="Scale"/> and <see cref="Offset"/> originated from a LAS header rather than public-constructor defaults.</summary>
        internal bool HasOriginScaleOffset { get; set; }

        /// <summary>
        /// Tight axis-aligned bounding box of the loaded <see cref="Points"/>,
        /// or <see cref="AxisAlignedBox3d.Empty"/> when <see cref="Count"/> is zero.
        /// </summary>
        public AxisAlignedBox3d Bounds { get; }

        /// <summary>Axis-aligned bounding box recorded in the public header block.</summary>
        public AxisAlignedBox3d HeaderBounds { get; }

        /// <summary>
        /// Raw UTF-8 OGC Coordinate System WKT string from VLR or EVLR (<c>LASF_Projection</c>, record ID 2112)
        /// with trailing null terminators removed, or <c>null</c> if none is present.
        /// </summary>
        public string CrsWkt { get; }

        /// <summary>Returns true if the <see cref="LasClassificationFlags.Withheld"/> flag is set on point <paramref name="index"/>.</summary>
        public bool IsWithheld(int index) => (ClassificationFlags[index] & LasClassificationFlags.Withheld) != 0;

        /// <summary>Returns true if the <see cref="LasClassificationFlags.Synthetic"/> flag is set on point <paramref name="index"/>.</summary>
        public bool IsSynthetic(int index) => (ClassificationFlags[index] & LasClassificationFlags.Synthetic) != 0;

        /// <summary>Returns true if the <see cref="LasClassificationFlags.KeyPoint"/> flag is set on point <paramref name="index"/>.</summary>
        public bool IsKeyPoint(int index) => (ClassificationFlags[index] & LasClassificationFlags.KeyPoint) != 0;

        /// <summary>Returns true if the <see cref="LasClassificationFlags.Overlap"/> flag is set on point <paramref name="index"/>.</summary>
        public bool IsOverlap(int index) => (ClassificationFlags[index] & LasClassificationFlags.Overlap) != 0;

        /// <summary>
        /// Constructs an in-memory <see cref="LasPointCloud"/> suitable for writing with <see cref="LasWriter"/>
        /// or passing to point-cloud algorithms. Any omitted optional per-point array defaults to zero values
        /// (except <paramref name="returnNumber"/> and <paramref name="numberOfReturns"/>, which default to <c>1</c>),
        /// while <paramref name="rgb"/>, <paramref name="gpsTime"/>, and <paramref name="nir"/> remain <c>null</c> if omitted.
        /// </summary>
        public LasPointCloud(
            Vector3d[] points,
            byte[] classification = null,
            ushort[] intensity = null,
            byte[] returnNumber = null,
            byte[] numberOfReturns = null,
            LasClassificationFlags[] classificationFlags = null,
            LasColor16[] rgb = null,
            double[] gpsTime = null,
            ushort[] nir = null,
            string crsWkt = null,
            bool gpsTimeIsAdjustedStandard = false)
        {
            if (points == null)
                throw new ArgumentNullException(nameof(points));
            int n = points.Length;
            if (classification != null && classification.Length != n)
                throw new ArgumentException("classification length must match points length", nameof(classification));
            if (intensity != null && intensity.Length != n)
                throw new ArgumentException("intensity length must match points length", nameof(intensity));
            if (returnNumber != null && returnNumber.Length != n)
                throw new ArgumentException("returnNumber length must match points length", nameof(returnNumber));
            if (numberOfReturns != null && numberOfReturns.Length != n)
                throw new ArgumentException("numberOfReturns length must match points length", nameof(numberOfReturns));
            if (classificationFlags != null && classificationFlags.Length != n)
                throw new ArgumentException("classificationFlags length must match points length", nameof(classificationFlags));
            if (rgb != null && rgb.Length != n)
                throw new ArgumentException("rgb length must match points length", nameof(rgb));
            if (gpsTime != null && gpsTime.Length != n)
                throw new ArgumentException("gpsTime length must match points length", nameof(gpsTime));
            if (nir != null && nir.Length != n)
                throw new ArgumentException("nir length must match points length", nameof(nir));

            Points = points;
            Classification = classification ?? (n == 0 ? Array.Empty<byte>() : new byte[n]);
            Intensity = intensity ?? (n == 0 ? Array.Empty<ushort>() : new ushort[n]);
            if (returnNumber != null) {
                ReturnNumber = returnNumber;
            } else if (n == 0) {
                ReturnNumber = Array.Empty<byte>();
            } else {
                ReturnNumber = new byte[n];
                for (int i = 0; i < n; ++i)
                    ReturnNumber[i] = 1;
            }
            if (numberOfReturns != null) {
                NumberOfReturns = numberOfReturns;
            } else if (n == 0) {
                NumberOfReturns = Array.Empty<byte>();
            } else {
                NumberOfReturns = new byte[n];
                for (int i = 0; i < n; ++i)
                    NumberOfReturns[i] = 1;
            }
            ClassificationFlags = classificationFlags ?? (n == 0 ? Array.Empty<LasClassificationFlags>() : new LasClassificationFlags[n]);
            Rgb = rgb;
            GpsTime = gpsTime;
            Nir = nir;

            double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
            double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
            double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
            bool anyFinite = false;
            for (int i = 0; i < n; ++i) {
                Vector3d p = points[i];
                if (MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z)) {
                    anyFinite = true;
                    if (p.x < minX) minX = p.x;
                    if (p.x > maxX) maxX = p.x;
                    if (p.y < minY) minY = p.y;
                    if (p.y > maxY) maxY = p.y;
                    if (p.z < minZ) minZ = p.z;
                    if (p.z > maxZ) maxZ = p.z;
                }
            }
            Bounds = anyFinite ? new AxisAlignedBox3d(minX, minY, minZ, maxX, maxY, maxZ) : AxisAlignedBox3d.Empty;
            HeaderBounds = Bounds;
            TotalPointCount = (ulong)n;
            VersionMajor = 1;
            VersionMinor = 4;
            Version = new Version(1, 4);
            if (nir != null) {
                PointFormat = 8;
                PointRecordLength = 38;
            } else if (rgb != null) {
                PointFormat = 7;
                PointRecordLength = 36;
            } else {
                PointFormat = 6;
                PointRecordLength = 30;
            }
            Scale = Vector3d.One;
            Offset = Vector3d.Zero;
            CrsWkt = crsWkt;
            GpsTimeIsAdjustedStandard = gpsTimeIsAdjustedStandard && gpsTime != null;
        }

        internal LasPointCloud(
            Vector3d[] points,
            byte[] classification,
            ushort[] intensity,
            byte[] returnNumber,
            byte[] numberOfReturns,
            LasClassificationFlags[] classificationFlags,
            LasColor16[] rgb,
            ulong totalPointCount,
            byte versionMajor,
            byte versionMinor,
            byte pointFormat,
            ushort pointRecordLength,
            Vector3d scale,
            Vector3d offset,
            AxisAlignedBox3d bounds,
            AxisAlignedBox3d headerBounds,
            string crsWkt)
            : this(
                points, classification, intensity, returnNumber, numberOfReturns, classificationFlags,
                rgb, null, null, totalPointCount, versionMajor, versionMinor, pointFormat, pointRecordLength,
                scale, offset, bounds, headerBounds, crsWkt)
        {
        }

        internal LasPointCloud(
            Vector3d[] points,
            byte[] classification,
            ushort[] intensity,
            byte[] returnNumber,
            byte[] numberOfReturns,
            LasClassificationFlags[] classificationFlags,
            LasColor16[] rgb,
            double[] gpsTime,
            ushort[] nir,
            ulong totalPointCount,
            byte versionMajor,
            byte versionMinor,
            byte pointFormat,
            ushort pointRecordLength,
            Vector3d scale,
            Vector3d offset,
            AxisAlignedBox3d bounds,
            AxisAlignedBox3d headerBounds,
            string crsWkt)
        {
            Points = points;
            Classification = classification;
            Intensity = intensity;
            ReturnNumber = returnNumber;
            NumberOfReturns = numberOfReturns;
            ClassificationFlags = classificationFlags;
            Rgb = rgb;
            GpsTime = gpsTime;
            Nir = nir;
            TotalPointCount = totalPointCount;
            VersionMajor = versionMajor;
            VersionMinor = versionMinor;
            Version = new Version(versionMajor, versionMinor);
            PointFormat = pointFormat;
            PointRecordLength = pointRecordLength;
            Scale = scale;
            Offset = offset;
            Bounds = bounds;
            HeaderBounds = headerBounds;
            CrsWkt = crsWkt;
        }
    }

    /// <summary>
    /// Structured result returned by <see cref="LasReader"/>. Never returns a partial cloud with <see cref="LasStatus.Ok"/>.
    /// </summary>
    public struct LasReadResult
    {
        /// <summary>Status of the read operation.</summary>
        public LasStatus Status;

        /// <summary>
        /// Diagnostic message explaining a failure, or a warning note when <see cref="Ok"/> is true
        /// (for example, unexplained bytes remaining after the declared points); empty string otherwise.
        /// </summary>
        public string Message;

#pragma warning disable G3EXP002
        /// <summary>The loaded point cloud when <see cref="Ok"/> is true; otherwise <c>null</c>.</summary>
        public LasPointCloud Cloud;
#pragma warning restore G3EXP002

        /// <summary>
        /// Number of unexplained bytes remaining after the declared point data (excluding EVLRs and
        /// waveform packet data) when at least one full point record's worth of unexplained bytes is
        /// present; otherwise 0. On non-seekable streams this is a lower bound (at least one point
        /// record length when trailing bytes are detected).
        /// </summary>
        public long UnexplainedBytes { get; set; }

        /// <summary>True when <see cref="Status"/> is <see cref="LasStatus.Ok"/> and <see cref="Cloud"/> is non-null.</summary>
        public bool Ok => Status == LasStatus.Ok && Cloud != null;

        /// <summary>Creates a failed read result with <see cref="Cloud"/> set to <c>null</c>.</summary>
        public static LasReadResult Fail(LasStatus status, string message)
        {
            return new LasReadResult { Status = status, Message = message ?? "", Cloud = null, UnexplainedBytes = 0L };
        }

        internal static LasReadResult Fail(LasStatus status, string message, long unexplainedBytes)
        {
            return new LasReadResult { Status = status, Message = message ?? "", Cloud = null, UnexplainedBytes = unexplainedBytes };
        }

#pragma warning disable G3EXP002
        internal static LasReadResult Success(LasPointCloud cloud, string message = "", long unexplainedBytes = 0L)
        {
            return new LasReadResult { Status = LasStatus.Ok, Message = message ?? "", Cloud = cloud, UnexplainedBytes = unexplainedBytes };
        }
#pragma warning restore G3EXP002
    }

    /// <summary>
    /// Clean-room reader for uncompressed ASPRS LAS point cloud files (versions 1.0 through 1.5,
    /// point data record formats 0 through 10). Supports seekable and non-seekable streams, extra bytes,
    /// 64-bit point counts, OGC WKT CRS extraction from VLRs and EVLRs, optional classification filtering,
    /// and LAZ detection (returning <see cref="LasStatus.Compressed"/> unless <see cref="LasReadOptions.LazDecompressor"/>
    /// is provided). Returns a structured
    /// <see cref="LasReadResult"/> without throwing on malformed input.
    /// Experimental additive API.
    /// </summary>
    [Experimental("G3EXP002")]
    public static class LasReader
    {
        const int BaseHeaderSize = 227;
        const int Las13HeaderSize = 235;
        const int Las14HeaderSize = 375;
        const int Las15HeaderSize = 393;
        const int VlrHeaderSize = 54;
        const int EvlrHeaderSize = 60;

        // Keeps Vector3d[] (24 bytes/elem) under 1.92 GB so even .NET Framework stays below its 2 GB single-object limit.
        const long MaxHardPoints = 80_000_000L;
        // Upper bound on a WKT CRS string read from an EVLR (guards against hostile 64-bit EVLR lengths).
        const ulong MaxWktBytes = 1024UL * 1024UL;
        const int ReadBufferBytes = 256 * 1024;
        const int SkipBufferBytes = 64 * 1024;

        const ushort LaszipRecordId = 22204;
        const ushort WktCrsRecordId = 2112;

        static readonly int[] MinPointRecordLengths = {
            20, // 0
            28, // 1
            26, // 2
            34, // 3
            57, // 4
            63, // 5
            30, // 6
            36, // 7
            38, // 8
            59, // 9
            67  // 10
        };

        /// <summary>
        /// Reads an uncompressed LAS point cloud from the file at <paramref name="path"/>.
        /// </summary>
        public static LasReadResult ReadFile(string path, LasReadOptions options = null)
        {
            if (path == null)
                return LasReadResult.Fail(LasStatus.IoError, "path is null");
            try {
                using (var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, ReadBufferBytes, FileOptions.SequentialScan))
                    return Read(fs, options);
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException || e is SecurityException) {
                return LasReadResult.Fail(LasStatus.IoError, e.Message);
            }
        }

        /// <summary>
        /// Reads an uncompressed LAS point cloud from the in-memory byte array <paramref name="bytes"/>.
        /// </summary>
        public static LasReadResult Read(byte[] bytes, LasReadOptions options = null)
        {
            if (bytes == null)
                throw new ArgumentNullException(nameof(bytes));
            using (var ms = new MemoryStream(bytes, writable: false))
                return Read(ms, options);
        }

        /// <summary>
        /// Reads an uncompressed LAS point cloud sequentially from <paramref name="stream"/>.
        /// Both seekable and non-seekable streams are supported.
        /// </summary>
        public static LasReadResult Read(Stream stream, LasReadOptions options = null)
        {
            if (stream == null)
                throw new ArgumentNullException(nameof(stream));
            if (!stream.CanRead)
                return LasReadResult.Fail(LasStatus.IoError, "stream is not readable");
            if (options == null)
                options = new LasReadOptions();

            try {
                return ReadCore(stream, options);
            } catch (Exception e) when (e is IOException || e is InvalidDataException || e is UnauthorizedAccessException || e is NotSupportedException || e is ObjectDisposedException) {
                return LasReadResult.Fail(LasStatus.IoError, e.Message);
            }
        }

        static LasReadResult ReadCore(Stream stream, LasReadOptions options)
        {
            bool canSeek = stream.CanSeek;
            long initialPos = canSeek ? stream.Position : 0L;
            long availableBytes = canSeek ? Math.Max(0L, stream.Length - initialPos) : -1L;

            byte[] header = new byte[Las15HeaderSize];

            // 1. Check 4-byte "LASF" signature first so non-LAS files return NotLas even when shorter than 227 bytes.
            int sigRead = ReadAtMost(stream, header, 0, 4);
            if (sigRead == 0)
                return LasReadResult.Fail(LasStatus.NotLas, "input is empty");
            if ((sigRead >= 1 && header[0] != (byte)'L') ||
                (sigRead >= 2 && header[1] != (byte)'A') ||
                (sigRead >= 3 && header[2] != (byte)'S') ||
                (sigRead >= 4 && header[3] != (byte)'F'))
                return LasReadResult.Fail(LasStatus.NotLas, "missing LASF file signature");
            if (sigRead < 4)
                return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside LASF file signature");

            // 2. Read the common 227-byte base public header block (offsets 4..226).
            if (!ReadExact(stream, header, 4, BaseHeaderSize - 4))
                return LasReadResult.Fail(LasStatus.Truncated, "public header block is shorter than 227 bytes");

            byte versionMajor = header[24];
            byte versionMinor = header[25];
            if (versionMajor != 1 || versionMinor > 5)
                return LasReadResult.Fail(LasStatus.UnsupportedVersion, "unsupported LAS version " + versionMajor + "." + versionMinor);

            int expectedHeaderSize = ExpectedHeaderSize(versionMinor);
            ushort headerSize = ReadUInt16LE(header, 94);
            uint offsetToPointData = ReadUInt32LE(header, 96);
            uint numVlrs = ReadUInt32LE(header, 100);
            byte rawPointFormat = header[104];
            ushort pointRecordLength = ReadUInt16LE(header, 105);
            uint legacyPointCount = ReadUInt32LE(header, 107);

            // LAZ convention: LASzip sets the high bit (bit 7) of the point data record format byte.
            if ((rawPointFormat & 0x80) != 0) {
                string lazMsg = "compressed LAZ point data is not supported (point format byte " + rawPointFormat + ")";
                if (options.LazDecompressor != null)
                    return DelegateToLazDecompressor(stream, initialPos, options, lazMsg);
                return LasReadResult.Fail(LasStatus.Compressed, lazMsg);
            }

            if (rawPointFormat > 10 || !IsPointFormatAllowedForVersion(versionMinor, rawPointFormat))
                return LasReadResult.Fail(LasStatus.UnsupportedPointFormat, "LAS 1." + versionMinor + " does not support point data record format " + rawPointFormat);

            if (headerSize < expectedHeaderSize)
                return LasReadResult.Fail(LasStatus.BadHeader, "header size " + headerSize + " is smaller than the LAS 1." + versionMinor + " minimum of " + expectedHeaderSize + " bytes");
            if (offsetToPointData < headerSize)
                return LasReadResult.Fail(LasStatus.BadHeader, "offset to point data (" + offsetToPointData + ") is smaller than header size (" + headerSize + ")");

            int minRecordLen = MinPointRecordLengths[rawPointFormat];
            if (pointRecordLength < minRecordLen)
                return LasReadResult.Fail(LasStatus.BadHeader, "point data record length " + pointRecordLength + " is smaller than format " + rawPointFormat + " minimum of " + minRecordLen + " bytes");

            double scaleX = ReadDoubleLE(header, 131);
            double scaleY = ReadDoubleLE(header, 139);
            double scaleZ = ReadDoubleLE(header, 147);
            if (!IsFinite(scaleX) || !IsFinite(scaleY) || !IsFinite(scaleZ) || scaleX == 0.0 || scaleY == 0.0 || scaleZ == 0.0)
                return LasReadResult.Fail(LasStatus.BadHeader, "coordinate scale factors must be finite and non-zero");

            double offsetX = ReadDoubleLE(header, 155);
            double offsetY = ReadDoubleLE(header, 163);
            double offsetZ = ReadDoubleLE(header, 171);
            if (!IsFinite(offsetX) || !IsFinite(offsetY) || !IsFinite(offsetZ))
                return LasReadResult.Fail(LasStatus.BadHeader, "coordinate offsets must be finite");

            // Note ASPRS header order: MaxX, MinX, MaxY, MinY, MaxZ, MinZ.
            double maxX = ReadDoubleLE(header, 179);
            double minX = ReadDoubleLE(header, 187);
            double maxY = ReadDoubleLE(header, 195);
            double minY = ReadDoubleLE(header, 203);
            double maxZ = ReadDoubleLE(header, 211);
            double minZ = ReadDoubleLE(header, 219);
            if (!IsFinite(minX) || !IsFinite(maxX) || !IsFinite(minY) || !IsFinite(maxY) || !IsFinite(minZ) || !IsFinite(maxZ))
                return LasReadResult.Fail(LasStatus.BadHeader, "header bounding box contains non-finite values");

            // 3. Read the remainder of the version-specific header (1.3: 235, 1.4: 375, 1.5: 393).
            if (expectedHeaderSize > BaseHeaderSize) {
                if (!ReadExact(stream, header, BaseHeaderSize, expectedHeaderSize - BaseHeaderSize))
                    return LasReadResult.Fail(LasStatus.Truncated, "public header block is shorter than " + expectedHeaderSize + " bytes for LAS 1." + versionMinor);
            }

            long streamPos = expectedHeaderSize;
            byte[] skipBuf = null;
            if (headerSize > expectedHeaderSize) {
                if (!SkipExact(stream, (ulong)(headerSize - expectedHeaderSize), ref skipBuf))
                    return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside extended public header");
                streamPos = headerSize;
            }

            ulong totalPointCount;
            ulong startOfWaveformData = versionMinor >= 3 ? ReadUInt64LE(header, 227) : 0UL;
            ulong startOfFirstEvlr = 0;
            uint numEvlrs = 0;
            if (versionMinor < 4) {
                totalPointCount = legacyPointCount;
            } else {
                startOfFirstEvlr = ReadUInt64LE(header, 235);
                numEvlrs = ReadUInt32LE(header, 243);
                ulong extendedPointCount = ReadUInt64LE(header, 247);
                if (legacyPointCount != 0 && (ulong)legacyPointCount != extendedPointCount)
                    return LasReadResult.Fail(LasStatus.BadHeader, "legacy point count (" + legacyPointCount + ") contradicts 64-bit point count (" + extendedPointCount + ")");
                totalPointCount = extendedPointCount;
            }

            // 4. Read Variable Length Records sequentially up to Offset to Point Data.
            string crsWkt = null;
            byte[] vlrHeader = new byte[VlrHeaderSize];
            for (uint v = 0; v < numVlrs; ++v) {
                if (streamPos + VlrHeaderSize > offsetToPointData)
                    return LasReadResult.Fail(LasStatus.BadHeader, "VLR " + v + " header extends past Offset to Point Data");
                if (!ReadExact(stream, vlrHeader, 0, VlrHeaderSize))
                    return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside VLR " + v + " header");
                streamPos += VlrHeaderSize;

                ushort vlrRecordId = ReadUInt16LE(vlrHeader, 18);
                ushort vlrPayloadLen = ReadUInt16LE(vlrHeader, 20);
                if (streamPos + vlrPayloadLen > offsetToPointData)
                    return LasReadResult.Fail(LasStatus.BadHeader, "VLR " + v + " payload extends past Offset to Point Data");

                string userId = ReadAsciiNullTerminated(vlrHeader, 2, 16);
                if (vlrRecordId == LaszipRecordId && string.Equals(userId, "laszip encoded", StringComparison.Ordinal)) {
                    const string lazMsg = "compressed LAZ file (laszip encoded VLR)";
                    if (options.LazDecompressor != null)
                        return DelegateToLazDecompressor(stream, initialPos, options, lazMsg);
                    return LasReadResult.Fail(LasStatus.Compressed, lazMsg);
                }

                if (vlrRecordId == WktCrsRecordId && string.Equals(userId, "LASF_Projection", StringComparison.Ordinal)) {
                    if (canSeek && (long)vlrPayloadLen > availableBytes - streamPos)
                        return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside WKT CRS VLR");
                    byte[] payload = vlrPayloadLen > 0 ? new byte[vlrPayloadLen] : Array.Empty<byte>();
                    if (vlrPayloadLen > 0 && !ReadExact(stream, payload, 0, vlrPayloadLen))
                        return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside WKT CRS VLR");
                    string decoded = DecodeUtf8NullTerminated(payload, vlrPayloadLen);
                    if (decoded != null)
                        crsWkt = decoded;
                } else if (vlrPayloadLen > 0) {
                    if (!SkipExact(stream, vlrPayloadLen, ref skipBuf))
                        return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside VLR " + v + " payload");
                }
                streamPos += vlrPayloadLen;
            }

            // Skip any padding between the end of VLRs and Offset to Point Data (including LAS 1.0's 2-byte signature).
            if (streamPos < offsetToPointData) {
                ulong gap = (ulong)(offsetToPointData - streamPos);
                if (!SkipExact(stream, gap, ref skipBuf))
                    return LasReadResult.Fail(LasStatus.Truncated, "input truncated before Offset to Point Data");
                streamPos = offsetToPointData;
            }

            // 4b. On seekable streams with a pluggable LAZ decompressor, pre-scan EVLR headers before MaxPoints checks
            // or raw point decoding so EVLR-only LAZ files delegate even if raw bytes appear oversized or corrupt.
            if (canSeek && versionMinor >= 4 && numEvlrs > 0 && options.LazDecompressor != null) {
                if (HasLazEvlr(stream, initialPos, availableBytes, (ulong)streamPos, startOfFirstEvlr, numEvlrs))
                    return DelegateToLazDecompressor(stream, initialPos, options, "compressed LAZ file (laszip encoded EVLR)");
            }

            // 5. Build optional class filter lookup and validate point count / file length before allocating.
            bool[] classFilter = null;
            if (options.Classes != null) {
                classFilter = new bool[256];
                foreach (byte c in options.Classes)
                    classFilter[c] = true;
            }

            long effectiveMaxPoints = Math.Min(Math.Max(0L, options.MaxPoints), MaxHardPoints);
            if (classFilter == null && totalPointCount > (ulong)effectiveMaxPoints)
                return LasReadResult.Fail(LasStatus.TooLarge, "point count " + totalPointCount + " exceeds MaxPoints (" + effectiveMaxPoints + ")");

            bool pointBytesOverflow = totalPointCount > 0 && (ulong)pointRecordLength > ulong.MaxValue / totalPointCount;
            ulong totalPointBytes = pointBytesOverflow ? ulong.MaxValue : totalPointCount * (ulong)pointRecordLength;
            bool pointEndOverflow = pointBytesOverflow || totalPointBytes > ulong.MaxValue - offsetToPointData;
            ulong pointDataEnd = pointEndOverflow ? ulong.MaxValue : (ulong)offsetToPointData + totalPointBytes;

            if (versionMinor >= 4 && numEvlrs > 0) {
                if (startOfFirstEvlr == 0 || pointEndOverflow || startOfFirstEvlr < pointDataEnd)
                    return LasReadResult.Fail(LasStatus.BadHeader, "EVLR offset (" + startOfFirstEvlr + ") is missing or overlaps point data");
            }

            if (canSeek) {
                long remaining = availableBytes - streamPos;
                if (pointBytesOverflow || remaining < 0 || (ulong)remaining < totalPointBytes)
                    return LasReadResult.Fail(LasStatus.Truncated, "input is shorter than Offset to Point Data + point count * record length");
            }

            // 6. Stream and decode point records.
            int gpsOffset = GetGpsTimeOffset(rawPointFormat);
            int rgbOffset = GetRgbOffset(rawPointFormat);
            int nirOffset = GetNirOffset(rawPointFormat);
            bool hasGpsTime = gpsOffset >= 0;
            bool hasRgb = rgbOffset >= 0;
            bool hasNir = nirOffset >= 0;
            bool isExtended = rawPointFormat >= 6;

            Vector3d[] points;
            byte[] classification;
            ushort[] intensity;
            byte[] returnNumber;
            byte[] numberOfReturns;
            LasClassificationFlags[] classificationFlags;
            LasColor16[] rgb;
            double[] gpsTime;
            ushort[] nir;
            int keptCount;
            double bMinX = double.PositiveInfinity, bMaxX = double.NegativeInfinity;
            double bMinY = double.PositiveInfinity, bMaxY = double.NegativeInfinity;
            double bMinZ = double.PositiveInfinity, bMaxZ = double.NegativeInfinity;

            if (totalPointCount == 0) {
                points = Array.Empty<Vector3d>();
                classification = Array.Empty<byte>();
                intensity = Array.Empty<ushort>();
                returnNumber = Array.Empty<byte>();
                numberOfReturns = Array.Empty<byte>();
                classificationFlags = Array.Empty<LasClassificationFlags>();
                rgb = hasRgb ? Array.Empty<LasColor16>() : null;
                gpsTime = hasGpsTime ? Array.Empty<double>() : null;
                nir = hasNir ? Array.Empty<ushort>() : null;
                keptCount = 0;
            } else {
                // On seekable unfiltered reads we verified the file has all bytes, so pre-allocate exact arrays.
                // On non-seekable or filtered reads we start small and grow as real bytes arrive to prevent hostile pre-allocation.
                int initialCap;
                if (classFilter == null && canSeek)
                    initialCap = (int)totalPointCount;
                else
                    initialCap = (int)Math.Min(totalPointCount, Math.Min((ulong)effectiveMaxPoints, 4096UL));

                var store = new PointStore(initialCap, hasRgb, hasGpsTime, hasNir, (int)effectiveMaxPoints);
                int recordsPerChunk = Math.Max(1, ReadBufferBytes / pointRecordLength);
                int chunkBufSize = recordsPerChunk * pointRecordLength;
                byte[] chunkBuf = new byte[chunkBufSize];

                ulong remainingPoints = totalPointCount;
                while (remainingPoints > 0) {
                    int batch = remainingPoints > (ulong)recordsPerChunk ? recordsPerChunk : (int)remainingPoints;
                    int bytesNeeded = batch * pointRecordLength;
                    if (!ReadExact(stream, chunkBuf, 0, bytesNeeded))
                        return LasReadResult.Fail(LasStatus.Truncated, "unexpected end of input while reading point data records");

                    if (classFilter == null) {
                        if (!store.EnsureCapacity(store.Count + batch))
                            return LasReadResult.Fail(LasStatus.TooLarge, "point count exceeds MaxPoints (" + effectiveMaxPoints + ")");

                        DecodeBatchUnfiltered(
                            chunkBuf, batch, pointRecordLength, isExtended, gpsOffset, rgbOffset, nirOffset,
                            scaleX, scaleY, scaleZ, offsetX, offsetY, offsetZ,
                            store, ref bMinX, ref bMaxX, ref bMinY, ref bMaxY, ref bMinZ, ref bMaxZ);
                    } else {
                        if (!DecodeBatchFiltered(
                            chunkBuf, batch, pointRecordLength, isExtended, gpsOffset, rgbOffset, nirOffset,
                            scaleX, scaleY, scaleZ, offsetX, offsetY, offsetZ,
                            classFilter, store,
                            ref bMinX, ref bMaxX, ref bMinY, ref bMaxY, ref bMinZ, ref bMaxZ))
                            return LasReadResult.Fail(LasStatus.TooLarge, "filtered point count exceeds MaxPoints (" + effectiveMaxPoints + ")");
                    }

                    remainingPoints -= (ulong)batch;
                }

                store.Finish(out points, out classification, out intensity, out returnNumber, out numberOfReturns, out classificationFlags, out rgb, out gpsTime, out nir);
                keptCount = points.Length;

                if (keptCount > 0 && (!IsFinite(bMinX) || !IsFinite(bMaxX) || !IsFinite(bMinY) || !IsFinite(bMaxY) || !IsFinite(bMinZ) || !IsFinite(bMaxZ)))
                    return LasReadResult.Fail(LasStatus.BadHeader, "scaled point coordinates overflow finite double precision");
            }

            // 7. Scan Extended Variable Length Records (LAS 1.4+) after point data for WKT CRS or LAZ markers.
            bool hasEvlrs = versionMinor >= 4 && numEvlrs > 0;
            ulong evlrEnd = pointDataEnd;
            if (hasEvlrs) {
                LasReadResult? evlrError = ReadEvlrs(
                    stream, canSeek, initialPos, availableBytes, pointDataEnd, startOfFirstEvlr, numEvlrs, options,
                    ref crsWkt, ref skipBuf, out evlrEnd);
                if (evlrError.HasValue)
                    return evlrError.Value;
            }

            // 8. Account for unexplained bytes after point data (EVLRs and LAS 1.3+ waveform packet data explain theirs).
            bool hasWaveform = versionMinor >= 3 && startOfWaveformData >= pointDataEnd;
            ulong afterPos = hasEvlrs ? evlrEnd : pointDataEnd;

            ulong gapBefore = 0UL;
            if (hasEvlrs) {
                if (hasWaveform && startOfWaveformData < startOfFirstEvlr)
                    gapBefore = startOfWaveformData - pointDataEnd;
                else
                    gapBefore = startOfFirstEvlr - pointDataEnd;
            }

            bool trailingWaveform = hasWaveform && startOfWaveformData >= afterPos;
            ulong maxUnexplainedAfter = trailingWaveform ? (startOfWaveformData - afterPos) : ulong.MaxValue;
            ulong recLen = (ulong)pointRecordLength;

            ulong gapAfter;
            bool isLowerBound = false;
            if (canSeek) {
                ulong availU = (ulong)availableBytes;
                ulong actualAfter = availU > afterPos ? availU - afterPos : 0UL;
                gapAfter = actualAfter < maxUnexplainedAfter ? actualAfter : maxUnexplainedAfter;
            } else {
                int toProbe = maxUnexplainedAfter < recLen ? (int)maxUnexplainedAfter : (int)recLen;
                if (toProbe > 0) {
                    byte[] probeBuf = (skipBuf != null && skipBuf.Length >= toProbe) ? skipBuf : new byte[toProbe];
                    gapAfter = (ulong)ReadAtMost(stream, probeBuf, 0, toProbe);
                    if (gapAfter == recLen && maxUnexplainedAfter > recLen)
                        isLowerBound = true;
                } else {
                    gapAfter = 0UL;
                }
            }

            ulong unexplainedBytes = gapBefore > ulong.MaxValue - gapAfter ? ulong.MaxValue : gapBefore + gapAfter;
            long reportedUnexplained = 0L;
            string warningMessage = "";
            if (unexplainedBytes >= recLen) {
                reportedUnexplained = unexplainedBytes > (ulong)long.MaxValue ? long.MaxValue : (long)unexplainedBytes;
                ulong approxRecords = unexplainedBytes / recLen;
                string recWord = isLowerBound
                    ? approxRecords + " or more point record" + (approxRecords == 1UL ? "" : "s")
                    : approxRecords + " point record" + (approxRecords == 1UL ? "" : "s");
                string bytePrefix = isLowerBound ? "at least " : "";
                if (totalPointCount == 0) {
                    string msg = "header declares 0 points, but " + bytePrefix + reportedUnexplained
                        + " unexplained bytes (" + recWord + ") remain after the point data offset";
                    return LasReadResult.Fail(LasStatus.BadHeader, msg, reportedUnexplained);
                }
                warningMessage = bytePrefix + reportedUnexplained + " unexplained bytes (" + recWord
                    + ") remain after the declared " + totalPointCount + " points";
            }

            AxisAlignedBox3d bounds = keptCount > 0
                ? new AxisAlignedBox3d(bMinX, bMinY, bMinZ, bMaxX, bMaxY, bMaxZ)
                : AxisAlignedBox3d.Empty;
            AxisAlignedBox3d headerBounds = new AxisAlignedBox3d(minX, minY, minZ, maxX, maxY, maxZ);

            var cloud = new LasPointCloud(
                points,
                classification,
                intensity,
                returnNumber,
                numberOfReturns,
                classificationFlags,
                rgb,
                gpsTime,
                nir,
                totalPointCount,
                versionMajor,
                versionMinor,
                rawPointFormat,
                pointRecordLength,
                new Vector3d(scaleX, scaleY, scaleZ),
                new Vector3d(offsetX, offsetY, offsetZ),
                bounds,
                headerBounds,
                crsWkt) {
                GpsTimeIsAdjustedStandard = hasGpsTime && (ReadUInt16LE(header, 6) & 1) != 0,
                HasOriginScaleOffset = true
            };

            return LasReadResult.Success(cloud, warningMessage, reportedUnexplained);
        }

        static bool HasLazEvlr(Stream stream, long initialPos, long availableBytes, ulong minOffset, ulong startOfFirstEvlr, uint numEvlrs)
        {
            ulong availU = (ulong)availableBytes;
            if (startOfFirstEvlr == 0UL || startOfFirstEvlr < minOffset || startOfFirstEvlr > availU)
                return false;

            long savedPos = stream.Position;
            try {
                stream.Position = initialPos + (long)startOfFirstEvlr;
                ulong pos = startOfFirstEvlr;
                byte[] evlrHeader = new byte[EvlrHeaderSize];
                for (uint e = 0; e < numEvlrs; ++e) {
                    if (pos > ulong.MaxValue - EvlrHeaderSize || pos + EvlrHeaderSize > availU)
                        return false;
                    if (!ReadExact(stream, evlrHeader, 0, EvlrHeaderSize))
                        return false;
                    pos += EvlrHeaderSize;

                    ushort recordId = ReadUInt16LE(evlrHeader, 18);
                    ulong payloadLen = ReadUInt64LE(evlrHeader, 20);
                    string userId = ReadAsciiNullTerminated(evlrHeader, 2, 16);
                    if (recordId == LaszipRecordId && string.Equals(userId, "laszip encoded", StringComparison.Ordinal))
                        return true;

                    if (payloadLen > availU - pos)
                        return false;
                    pos += payloadLen;
                    if (e + 1u < numEvlrs)
                        stream.Position = initialPos + (long)pos;
                }
                return false;
            } finally {
                stream.Position = savedPos;
            }
        }

        static LasReadResult DelegateToLazDecompressor(Stream stream, long initialPos, LasReadOptions options, string detectionMessage)
        {
            if (!stream.CanSeek)
                return LasReadResult.Fail(LasStatus.Compressed, detectionMessage + " (stream must be seekable for LazDecompressor)");
            stream.Position = initialPos;
            LasReadResult res = options.LazDecompressor.Decompress(stream, options);
            if (!Enum.IsDefined(typeof(LasStatus), res.Status))
                return LasReadResult.Fail(LasStatus.IoError, "LazDecompressor returned undefined LasStatus value " + (int)res.Status);
            if (res.Status == LasStatus.Ok) {
                if (res.Cloud == null || res.Cloud.Points == null)
                    return LasReadResult.Fail(LasStatus.IoError, "LazDecompressor returned Ok with a null point cloud");
                long effectiveMaxPoints = Math.Min(Math.Max(0L, options.MaxPoints), MaxHardPoints);
                if (res.Cloud.Count > effectiveMaxPoints)
                    return LasReadResult.Fail(LasStatus.TooLarge, "LazDecompressor returned " + res.Cloud.Count + " points exceeding MaxPoints (" + effectiveMaxPoints + ")");
            } else if (res.Cloud != null) {
                res.Cloud = null;
            }
            if (res.Message == null)
                res.Message = "";
            return res;
        }

        static LasReadResult? ReadEvlrs(
            Stream stream,
            bool canSeek,
            long initialPos,
            long availableBytes,
            ulong currentPos,
            ulong startOfFirstEvlr,
            uint numEvlrs,
            LasReadOptions options,
            ref string crsWkt,
            ref byte[] skipBuf,
            out ulong endPos)
        {
            endPos = currentPos;
            if (canSeek) {
                if (startOfFirstEvlr > (ulong)availableBytes)
                    return LasReadResult.Fail(LasStatus.Truncated, "Start of First EVLR (" + startOfFirstEvlr + ") exceeds input length");
                stream.Position = initialPos + (long)startOfFirstEvlr;
                currentPos = startOfFirstEvlr;
            } else if (startOfFirstEvlr > currentPos) {
                if (!SkipExact(stream, startOfFirstEvlr - currentPos, ref skipBuf))
                    return LasReadResult.Fail(LasStatus.Truncated, "input truncated before Start of First EVLR");
                currentPos = startOfFirstEvlr;
            }

            byte[] evlrHeader = new byte[EvlrHeaderSize];
            for (uint e = 0; e < numEvlrs; ++e) {
                if (!ReadExact(stream, evlrHeader, 0, EvlrHeaderSize))
                    return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside EVLR " + e + " header");
                if (currentPos > ulong.MaxValue - EvlrHeaderSize)
                    return LasReadResult.Fail(LasStatus.BadHeader, "EVLR " + e + " offset overflow");
                currentPos += EvlrHeaderSize;

                ushort recordId = ReadUInt16LE(evlrHeader, 18);
                ulong payloadLen = ReadUInt64LE(evlrHeader, 20);
                string userId = ReadAsciiNullTerminated(evlrHeader, 2, 16);

                if (recordId == LaszipRecordId && string.Equals(userId, "laszip encoded", StringComparison.Ordinal)) {
                    const string lazMsg = "compressed LAZ file (laszip encoded EVLR)";
                    if (options.LazDecompressor != null)
                        return DelegateToLazDecompressor(stream, initialPos, options, lazMsg);
                    return LasReadResult.Fail(LasStatus.Compressed, lazMsg);
                }

                if (recordId == WktCrsRecordId && string.Equals(userId, "LASF_Projection", StringComparison.Ordinal) && payloadLen > MaxWktBytes)
                    return LasReadResult.Fail(LasStatus.TooLarge, "WKT CRS EVLR payload (" + payloadLen + " bytes) exceeds maximum allowed size (" + MaxWktBytes + " bytes)");

                if (canSeek && (payloadLen > (ulong)availableBytes || currentPos > (ulong)availableBytes - payloadLen))
                    return LasReadResult.Fail(LasStatus.Truncated, "EVLR " + e + " payload extends past end of input");

                if (recordId == WktCrsRecordId && string.Equals(userId, "LASF_Projection", StringComparison.Ordinal)) {
                    int len = (int)payloadLen;
                    byte[] payload;
                    if (len == 0) {
                        payload = Array.Empty<byte>();
                    } else if (canSeek) {
                        payload = new byte[len];
                        if (!ReadExact(stream, payload, 0, len))
                            return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside WKT CRS EVLR");
                    } else if (!ReadExactBounded(stream, len, out payload)) {
                        return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside WKT CRS EVLR");
                    }
                    string decoded = DecodeUtf8NullTerminated(payload, len);
                    if (decoded != null)
                        crsWkt = decoded;
                    if (payloadLen > ulong.MaxValue - currentPos)
                        return LasReadResult.Fail(LasStatus.BadHeader, "EVLR " + e + " offset overflow");
                    currentPos += payloadLen;
                } else if (payloadLen > 0) {
                    if (canSeek) {
                        currentPos += payloadLen;
                        stream.Position = initialPos + (long)currentPos;
                    } else {
                        if (!SkipExact(stream, payloadLen, ref skipBuf))
                            return LasReadResult.Fail(LasStatus.Truncated, "input truncated inside EVLR " + e + " payload");
                        if (payloadLen > ulong.MaxValue - currentPos)
                            return LasReadResult.Fail(LasStatus.BadHeader, "EVLR " + e + " offset overflow");
                        currentPos += payloadLen;
                    }
                }
            }
            endPos = currentPos;
            return null;
        }

        static bool ReadExactBounded(Stream stream, int exactBytes, out byte[] result)
        {
            // Grow incrementally so a tiny non-seekable stream claiming a 1 MiB EVLR never allocates 1 MiB before hitting EOF.
            int cap = Math.Min(exactBytes, 4096);
            byte[] buf = new byte[cap];
            int total = 0;
            while (total < exactBytes) {
                if (total == buf.Length) {
                    int next = (int)Math.Min((long)exactBytes, (long)buf.Length * 2L);
                    Array.Resize(ref buf, next);
                }
                int n = stream.Read(buf, total, buf.Length - total);
                if (n <= 0) {
                    result = null;
                    return false;
                }
                total += n;
            }
            result = buf;
            return true;
        }

        static unsafe void DecodeBatchUnfiltered(
            byte[] buf,
            int batch,
            int recordLen,
            bool isExtended,
            int gpsOffset,
            int rgbOffset,
            int nirOffset,
            double scaleX, double scaleY, double scaleZ,
            double offsetX, double offsetY, double offsetZ,
            PointStore store,
            ref double minX, ref double maxX,
            ref double minY, ref double maxY,
            ref double minZ, ref double maxZ)
        {
            if (batch <= 0)
                return;
            int dst = store.Count;
            long endIdx = (long)dst + batch;
            int minReq = isExtended ? 17 : 16;
            if (recordLen < minReq || (long)batch * recordLen > buf.Length || dst < 0
                || endIdx > store.Points.Length
                || endIdx > store.Classification.Length
                || endIdx > store.Intensity.Length
                || endIdx > store.ReturnNumber.Length
                || endIdx > store.NumberOfReturns.Length
                || endIdx > store.ClassificationFlags.Length
                || (store.GpsTime != null && (gpsOffset < 0 || gpsOffset + 8 > recordLen || endIdx > store.GpsTime.Length))
                || (store.Rgb != null && (rgbOffset < 0 || rgbOffset + 6 > recordLen || endIdx > store.Rgb.Length))
                || (store.Nir != null && (nirOffset < 0 || nirOffset + 2 > recordLen || endIdx > store.Nir.Length)))
                throw new InvalidOperationException("internal LAS batch buffer bounds mismatch");

            double bMinX = minX, bMaxX = maxX;
            double bMinY = minY, bMaxY = maxY;
            double bMinZ = minZ, bMaxZ = maxZ;

            fixed (byte* srcBase = buf)
            fixed (Vector3d* ptsBase = store.Points)
            fixed (byte* clsBase = store.Classification)
            fixed (ushort* intenBase = store.Intensity)
            fixed (byte* retBase = store.ReturnNumber)
            fixed (byte* nretBase = store.NumberOfReturns)
            fixed (LasClassificationFlags* flagsBase = store.ClassificationFlags)
            fixed (double* gpsBase = store.GpsTime)
            fixed (ushort* nirBase = store.Nir) {
                byte* p = srcBase;
                Vector3d* pPts = ptsBase + dst;
                byte* pCls = clsBase + dst;
                ushort* pInt = intenBase + dst;
                byte* pRet = retBase + dst;
                byte* pNRet = nretBase + dst;
                LasClassificationFlags* pFl = flagsBase + dst;
                double* pGps = gpsBase != null ? gpsBase + dst : null;
                ushort* pNir = nirBase != null ? nirBase + dst : null;

                if (store.Rgb == null) {
                    if (!isExtended) {
                        for (int i = 0; i < batch; ++i, p += recordLen) {
                            double x = ReadInt32LEPtr(p) * scaleX + offsetX;
                            double y = ReadInt32LEPtr(p + 4) * scaleY + offsetY;
                            double z = ReadInt32LEPtr(p + 8) * scaleZ + offsetZ;
                            pPts[i] = new Vector3d(x, y, z);
                            if (x < bMinX) bMinX = x;
                            if (x > bMaxX) bMaxX = x;
                            if (y < bMinY) bMinY = y;
                            if (y > bMaxY) bMaxY = y;
                            if (z < bMinZ) bMinZ = z;
                            if (z > bMaxZ) bMaxZ = z;

                            pInt[i] = ReadUInt16LEPtr(p + 12);
                            byte b14 = p[14];
                            pRet[i] = (byte)(b14 & 0x07);
                            pNRet[i] = (byte)((b14 >> 3) & 0x07);
                            byte b15 = p[15];
                            pCls[i] = (byte)(b15 & 0x1F);
                            pFl[i] = (LasClassificationFlags)((b15 >> 5) & 0x07);
                            if (pGps != null)
                                pGps[i] = ReadDoubleLEPtr(p + gpsOffset);
                        }
                    } else {
                        for (int i = 0; i < batch; ++i, p += recordLen) {
                            double x = ReadInt32LEPtr(p) * scaleX + offsetX;
                            double y = ReadInt32LEPtr(p + 4) * scaleY + offsetY;
                            double z = ReadInt32LEPtr(p + 8) * scaleZ + offsetZ;
                            pPts[i] = new Vector3d(x, y, z);
                            if (x < bMinX) bMinX = x;
                            if (x > bMaxX) bMaxX = x;
                            if (y < bMinY) bMinY = y;
                            if (y > bMaxY) bMaxY = y;
                            if (z < bMinZ) bMinZ = z;
                            if (z > bMaxZ) bMaxZ = z;

                            pInt[i] = ReadUInt16LEPtr(p + 12);
                            byte b14 = p[14];
                            pRet[i] = (byte)(b14 & 0x0F);
                            pNRet[i] = (byte)((b14 >> 4) & 0x0F);
                            pFl[i] = (LasClassificationFlags)(p[15] & 0x0F);
                            pCls[i] = p[16];
                            if (pGps != null)
                                pGps[i] = ReadDoubleLEPtr(p + gpsOffset);
                        }
                    }
                } else {
                    fixed (LasColor16* rgbBase = store.Rgb) {
                        LasColor16* pRgb = rgbBase + dst;
                        if (!isExtended) {
                            for (int i = 0; i < batch; ++i, p += recordLen) {
                                double x = ReadInt32LEPtr(p) * scaleX + offsetX;
                                double y = ReadInt32LEPtr(p + 4) * scaleY + offsetY;
                                double z = ReadInt32LEPtr(p + 8) * scaleZ + offsetZ;
                                pPts[i] = new Vector3d(x, y, z);
                                if (x < bMinX) bMinX = x;
                                if (x > bMaxX) bMaxX = x;
                                if (y < bMinY) bMinY = y;
                                if (y > bMaxY) bMaxY = y;
                                if (z < bMinZ) bMinZ = z;
                                if (z > bMaxZ) bMaxZ = z;

                                pInt[i] = ReadUInt16LEPtr(p + 12);
                                byte b14 = p[14];
                                pRet[i] = (byte)(b14 & 0x07);
                                pNRet[i] = (byte)((b14 >> 3) & 0x07);
                                byte b15 = p[15];
                                pCls[i] = (byte)(b15 & 0x1F);
                                pFl[i] = (LasClassificationFlags)((b15 >> 5) & 0x07);
                                if (pGps != null)
                                    pGps[i] = ReadDoubleLEPtr(p + gpsOffset);

                                byte* pr = p + rgbOffset;
                                pRgb[i] = new LasColor16(ReadUInt16LEPtr(pr), ReadUInt16LEPtr(pr + 2), ReadUInt16LEPtr(pr + 4));
                            }
                        } else {
                            for (int i = 0; i < batch; ++i, p += recordLen) {
                                double x = ReadInt32LEPtr(p) * scaleX + offsetX;
                                double y = ReadInt32LEPtr(p + 4) * scaleY + offsetY;
                                double z = ReadInt32LEPtr(p + 8) * scaleZ + offsetZ;
                                pPts[i] = new Vector3d(x, y, z);
                                if (x < bMinX) bMinX = x;
                                if (x > bMaxX) bMaxX = x;
                                if (y < bMinY) bMinY = y;
                                if (y > bMaxY) bMaxY = y;
                                if (z < bMinZ) bMinZ = z;
                                if (z > bMaxZ) bMaxZ = z;

                                pInt[i] = ReadUInt16LEPtr(p + 12);
                                byte b14 = p[14];
                                pRet[i] = (byte)(b14 & 0x0F);
                                pNRet[i] = (byte)((b14 >> 4) & 0x0F);
                                pFl[i] = (LasClassificationFlags)(p[15] & 0x0F);
                                pCls[i] = p[16];
                                if (pGps != null)
                                    pGps[i] = ReadDoubleLEPtr(p + gpsOffset);

                                byte* pr = p + rgbOffset;
                                pRgb[i] = new LasColor16(ReadUInt16LEPtr(pr), ReadUInt16LEPtr(pr + 2), ReadUInt16LEPtr(pr + 4));
                                if (pNir != null)
                                    pNir[i] = ReadUInt16LEPtr(p + nirOffset);
                            }
                        }
                    }
                }
            }

            minX = bMinX; maxX = bMaxX;
            minY = bMinY; maxY = bMaxY;
            minZ = bMinZ; maxZ = bMaxZ;
            store.Count = dst + batch;
        }

        static unsafe int ReadInt32LEPtr(byte* p)
        {
#if NET5_0_OR_GREATER
            if (BitConverter.IsLittleEndian)
                return System.Runtime.CompilerServices.Unsafe.ReadUnaligned<int>(p);
#endif
            return p[0] | (p[1] << 8) | (p[2] << 16) | (p[3] << 24);
        }

        static unsafe ushort ReadUInt16LEPtr(byte* p)
        {
#if NET5_0_OR_GREATER
            if (BitConverter.IsLittleEndian)
                return System.Runtime.CompilerServices.Unsafe.ReadUnaligned<ushort>(p);
#endif
            return (ushort)(p[0] | (p[1] << 8));
        }

        static unsafe double ReadDoubleLEPtr(byte* p)
        {
            uint lo = (uint)(p[0] | (p[1] << 8) | (p[2] << 16) | (p[3] << 24));
            uint hi = (uint)(p[4] | (p[5] << 8) | (p[6] << 16) | (p[7] << 24));
            long bits = (long)(((ulong)hi << 32) | lo);
            return BitConverter.Int64BitsToDouble(bits);
        }

        static bool DecodeBatchFiltered(
            byte[] buf,
            int batch,
            int recordLen,
            bool isExtended,
            int gpsOffset,
            int rgbOffset,
            int nirOffset,
            double scaleX, double scaleY, double scaleZ,
            double offsetX, double offsetY, double offsetZ,
            bool[] classFilter,
            PointStore store,
            ref double minX, ref double maxX,
            ref double minY, ref double maxY,
            ref double minZ, ref double maxZ)
        {
            int pos = 0;
            for (int i = 0; i < batch; ++i, pos += recordLen) {
                byte c = isExtended ? buf[pos + 16] : (byte)(buf[pos + 15] & 0x1F);
                if (!classFilter[c])
                    continue;

                int dst = store.Count;
                if (!store.EnsureCapacity(dst + 1))
                    return false;

                double x = ReadInt32LE(buf, pos) * scaleX + offsetX;
                double y = ReadInt32LE(buf, pos + 4) * scaleY + offsetY;
                double z = ReadInt32LE(buf, pos + 8) * scaleZ + offsetZ;
                store.Points[dst] = new Vector3d(x, y, z);
                if (x < minX) minX = x;
                if (x > maxX) maxX = x;
                if (y < minY) minY = y;
                if (y > maxY) maxY = y;
                if (z < minZ) minZ = z;
                if (z > maxZ) maxZ = z;

                store.Intensity[dst] = (ushort)(buf[pos + 12] | (buf[pos + 13] << 8));
                byte b14 = buf[pos + 14];
                if (!isExtended) {
                    store.ReturnNumber[dst] = (byte)(b14 & 0x07);
                    store.NumberOfReturns[dst] = (byte)((b14 >> 3) & 0x07);
                    store.Classification[dst] = c;
                    store.ClassificationFlags[dst] = (LasClassificationFlags)((buf[pos + 15] >> 5) & 0x07);
                } else {
                    store.ReturnNumber[dst] = (byte)(b14 & 0x0F);
                    store.NumberOfReturns[dst] = (byte)((b14 >> 4) & 0x0F);
                    store.Classification[dst] = c;
                    store.ClassificationFlags[dst] = (LasClassificationFlags)(buf[pos + 15] & 0x0F);
                }

                if (store.GpsTime != null)
                    store.GpsTime[dst] = ReadDoubleLE(buf, pos + gpsOffset);

                if (store.Rgb != null) {
                    int ro = pos + rgbOffset;
                    store.Rgb[dst] = new LasColor16(
                        (ushort)(buf[ro] | (buf[ro + 1] << 8)),
                        (ushort)(buf[ro + 2] | (buf[ro + 3] << 8)),
                        (ushort)(buf[ro + 4] | (buf[ro + 5] << 8)));
                }

                if (store.Nir != null)
                    store.Nir[dst] = ReadUInt16LE(buf, pos + nirOffset);

                store.Count = dst + 1;
            }
            return true;
        }

        sealed class PointStore
        {
            public Vector3d[] Points;
            public byte[] Classification;
            public ushort[] Intensity;
            public byte[] ReturnNumber;
            public byte[] NumberOfReturns;
            public LasClassificationFlags[] ClassificationFlags;
            public LasColor16[] Rgb;
            public double[] GpsTime;
            public ushort[] Nir;
            public int Count;
            readonly int maxPoints;

            public PointStore(int initialCapacity, bool hasRgb, bool hasGpsTime, bool hasNir, int maxPoints)
            {
                this.maxPoints = maxPoints;
                int cap = Math.Max(0, Math.Min(initialCapacity, maxPoints));
                Points = Alloc<Vector3d>(cap);
                Classification = Alloc<byte>(cap);
                Intensity = Alloc<ushort>(cap);
                ReturnNumber = Alloc<byte>(cap);
                NumberOfReturns = Alloc<byte>(cap);
                ClassificationFlags = Alloc<LasClassificationFlags>(cap);
                Rgb = hasRgb ? Alloc<LasColor16>(cap) : null;
                GpsTime = hasGpsTime ? Alloc<double>(cap) : null;
                Nir = hasNir ? Alloc<ushort>(cap) : null;
            }

            static T[] Alloc<T>(int len) where T : struct
            {
                if (len <= 0)
                    return Array.Empty<T>();
#if NET5_0_OR_GREATER
                return GC.AllocateUninitializedArray<T>(len);
#else
                return new T[len];
#endif
            }

            static void ResizeArray<T>(ref T[] array, int countToCopy, int newLen) where T : struct
            {
                if (newLen == array.Length)
                    return;
                T[] next = Alloc<T>(newLen);
                int copy = Math.Min(countToCopy, newLen);
                if (copy > 0)
                    Array.Copy(array, 0, next, 0, copy);
                array = next;
            }

            public bool EnsureCapacity(int needed)
            {
                if (needed < 0 || needed > maxPoints)
                    return false;
                if (needed <= Points.Length)
                    return true;
                long next = Points.Length == 0 ? 1024L : (long)Points.Length * 2L;
                if (next < needed)
                    next = needed;
                if (next > maxPoints)
                    next = maxPoints;
                Resize((int)next);
                return true;
            }

            public void Finish(
                out Vector3d[] points,
                out byte[] classification,
                out ushort[] intensity,
                out byte[] returnNumber,
                out byte[] numberOfReturns,
                out LasClassificationFlags[] classificationFlags,
                out LasColor16[] rgb,
                out double[] gpsTime,
                out ushort[] nir)
            {
                if (Count != Points.Length)
                    Resize(Count);
                points = Points;
                classification = Classification;
                intensity = Intensity;
                returnNumber = ReturnNumber;
                numberOfReturns = NumberOfReturns;
                classificationFlags = ClassificationFlags;
                rgb = Rgb;
                gpsTime = GpsTime;
                nir = Nir;
            }

            void Resize(int newLen)
            {
                ResizeArray(ref Points, Count, newLen);
                ResizeArray(ref Classification, Count, newLen);
                ResizeArray(ref Intensity, Count, newLen);
                ResizeArray(ref ReturnNumber, Count, newLen);
                ResizeArray(ref NumberOfReturns, Count, newLen);
                ResizeArray(ref ClassificationFlags, Count, newLen);
                if (Rgb != null)
                    ResizeArray(ref Rgb, Count, newLen);
                if (GpsTime != null)
                    ResizeArray(ref GpsTime, Count, newLen);
                if (Nir != null)
                    ResizeArray(ref Nir, Count, newLen);
            }
        }

        static int ExpectedHeaderSize(byte minor)
        {
            if (minor <= 2) return BaseHeaderSize;
            if (minor == 3) return Las13HeaderSize;
            if (minor == 4) return Las14HeaderSize;
            return Las15HeaderSize;
        }

        static bool IsPointFormatAllowedForVersion(byte minor, byte pointFormat)
        {
            switch (minor) {
                case 0:
                case 1: return pointFormat <= 1;
                case 2: return pointFormat <= 3;
                case 3: return pointFormat <= 5;
                case 4: return pointFormat <= 10;
                case 5: return pointFormat >= 6 && pointFormat <= 10;
                default: return false;
            }
        }

        static int GetGpsTimeOffset(byte pointFormat)
        {
            switch (pointFormat) {
                case 1:
                case 3:
                case 4:
                case 5: return 20;
                case 6:
                case 7:
                case 8:
                case 9:
                case 10: return 22;
                default: return -1;
            }
        }

        static int GetRgbOffset(byte pointFormat)
        {
            switch (pointFormat) {
                case 2: return 20;
                case 3:
                case 5: return 28;
                case 7:
                case 8:
                case 10: return 30;
                default: return -1;
            }
        }

        static int GetNirOffset(byte pointFormat)
        {
            return (pointFormat == 8 || pointFormat == 10) ? 36 : -1;
        }

        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        static int ReadAtMost(Stream stream, byte[] buffer, int offset, int count)
        {
            int total = 0;
            while (total < count) {
                int n = stream.Read(buffer, offset + total, count - total);
                if (n <= 0)
                    break;
                total += n;
            }
            return total;
        }

        static bool ReadExact(Stream stream, byte[] buffer, int offset, int count)
        {
            return ReadAtMost(stream, buffer, offset, count) == count;
        }

        static bool SkipExact(Stream stream, ulong byteCount, ref byte[] skipBuf)
        {
            if (byteCount == 0)
                return true;
            if (stream.CanSeek) {
                long remaining = stream.Length - stream.Position;
                if (remaining < 0 || byteCount > (ulong)remaining)
                    return false;
                stream.Seek((long)byteCount, SeekOrigin.Current);
                return true;
            }
            if (skipBuf == null)
                skipBuf = new byte[SkipBufferBytes];
            ulong left = byteCount;
            while (left > 0) {
                int toRead = left > (ulong)skipBuf.Length ? skipBuf.Length : (int)left;
                int n = stream.Read(skipBuf, 0, toRead);
                if (n <= 0)
                    return false;
                left -= (ulong)n;
            }
            return true;
        }

        static ushort ReadUInt16LE(byte[] b, int o)
        {
            return (ushort)(b[o] | (b[o + 1] << 8));
        }

        static int ReadInt32LE(byte[] b, int o)
        {
            return b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24);
        }

        static uint ReadUInt32LE(byte[] b, int o)
        {
            return (uint)(b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24));
        }

        static ulong ReadUInt64LE(byte[] b, int o)
        {
            uint lo = ReadUInt32LE(b, o);
            uint hi = ReadUInt32LE(b, o + 4);
            return ((ulong)hi << 32) | lo;
        }

        static double ReadDoubleLE(byte[] b, int o)
        {
            long bits = (long)ReadUInt64LE(b, o);
            return BitConverter.Int64BitsToDouble(bits);
        }

        static string ReadAsciiNullTerminated(byte[] b, int offset, int maxLen)
        {
            int len = 0;
            while (len < maxLen && b[offset + len] != 0)
                ++len;
            return Encoding.ASCII.GetString(b, offset, len);
        }

        static string DecodeUtf8NullTerminated(byte[] b, int length)
        {
            int len = 0;
            while (len < length && b[len] != 0)
                ++len;
            if (len == 0)
                return null;
            return Encoding.UTF8.GetString(b, 0, len);
        }
    }
}
