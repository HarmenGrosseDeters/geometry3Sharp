#nullable enable
using System;
using System.IO;
using System.Security;
using System.Text;
using System.Threading;
using System.Diagnostics.CodeAnalysis;

namespace g3
{
    /// <summary>
    /// Outcome of writing an uncompressed ASPRS LAS 1.2 or 1.4 point cloud (<see cref="LasWriter"/>).
    /// Experimental additive API.
    /// </summary>
    public enum LasWriteStatus
    {
        /// <summary>All point records and headers were written without error.</summary>
        Success = 0,
        /// <summary>The cloud, path, stream, options, WKT CRS, coordinates, or attribute values failed validation.</summary>
        InvalidInput = 1,
        /// <summary>One or more quantized coordinates exceed the safe <c>int32</c> range <c>[int.MinValue + 1, int.MaxValue]</c> (<c>[-2147483647, 2147483647]</c>).</summary>
        CoordinateRangeOverflow = 2,
        /// <summary>The target file or stream could not be opened, written, or does not support writing.</summary>
        IOError = 3,
        /// <summary>Writing was cancelled via <see cref="LasWriteOptions.Cancel"/>.</summary>
        Cancelled = 4
    }

    /// <summary>
    /// Options controlling <see cref="LasWriter"/> header version, point format, quantization, CRS metadata,
    /// deterministic timestamps, validation, and cancellation.
    /// </summary>
    [Experimental("G3EXP002")]
    public sealed class LasWriteOptions
    {
        /// <summary>LAS major version number (only <c>1</c> is supported).</summary>
        public byte VersionMajor { get; set; } = 1;

        /// <summary>LAS minor version number (supports <c>2</c> for LAS 1.2 and <c>4</c> for LAS 1.4).</summary>
        public byte VersionMinor { get; set; } = 4;

        /// <summary>
        /// ASPRS point data record format. Formats <c>0, 1, 2, 3</c> are supported on LAS 1.2 and 1.4;
        /// formats <c>6, 7, 8</c> require LAS 1.4. When <c>null</c> (default), the smallest format that holds the cloud's
        /// colours, near-infrared and GPS times: 6, 7 or 8 on LAS 1.4, 0 to 3 on LAS 1.2 (which has no near-infrared).
        /// Data that a chosen format cannot hold is left out and named in <see cref="LasWriteResult.Omitted"/>.
        /// </summary>
        public byte? PointDataRecordFormat { get; set; } = null;

        /// <summary>
        /// Optional explicit coordinate scale factors (must be finite and strictly positive).
        /// When both <see cref="ScaleFactor"/> and <see cref="Offset"/> are <c>null</c>, a cloud read by <see cref="LasReader"/>
        /// keeps its file scale and offset when they reproduce every point exactly within <c>[int.MinValue + 1, int.MaxValue]</c>.
        /// Otherwise, an automatic power-of-two scale is selected per axis so every point fits safely inside
        /// <c>[int.MinValue + 1, int.MaxValue]</c> (<c>[-2147483647, 2147483647]</c>) while keeping step size at or below
        /// <c>0.001</c> units for extents up to about <c>2,097,152</c> units (preserving exact <c>2^k</c> scaling invariance).
        /// </summary>
        public Vector3d? ScaleFactor { get; set; }

        /// <summary>
        /// Optional explicit coordinate offsets in double precision (must be finite).
        /// When both <see cref="ScaleFactor"/> and <see cref="Offset"/> are <c>null</c>, a cloud read by <see cref="LasReader"/>
        /// keeps its file scale and offset when they reproduce every point exactly. Otherwise, each axis is centered at its
        /// bounding-box midpoint so large UTM-scale coordinates (for example <c>1e8</c>) retain full precision.
        /// </summary>
        public Vector3d? Offset { get; set; }

        /// <summary>
        /// Optional OGC Coordinate System WKT string. When <c>null</c>, <see cref="LasPointCloud.CrsWkt"/> is written
        /// if present; set to <see cref="string.Empty"/> to omit CRS metadata even if the cloud carries one.
        /// LAS 1.4 writes a <c>LASF_Projection</c> record ID <c>2112</c> EVLR and sets Global Encoding bit 4;
        /// LAS 1.2 writes a <c>LASF_Projection</c> record ID <c>2112</c> VLR (maximum 65,535 UTF-8 bytes including NUL).
        /// </summary>
        public string? WktCoordinateSystem { get; set; }

        /// <summary>ASCII system identifier written into header bytes 26..57 (truncated/zero-padded to 32 bytes; non-ASCII replaced with <c>?</c>).</summary>
        public string SystemIdentifier { get; set; } = "geometry3Sharp";

        /// <summary>ASCII generating software string written into header bytes 58..89 (truncated/zero-padded to 32 bytes; non-ASCII replaced with <c>?</c>).</summary>
        public string GeneratingSoftware { get; set; } = "geometry3Sharp LasWriter";

        /// <summary>Deterministic file creation day of year (must be in <c>1..366</c>; default <c>1</c>).</summary>
        public ushort CreationDayOfYear { get; set; } = 1;

        /// <summary>Deterministic file creation year (default <c>2026</c>).</summary>
        public ushort CreationYear { get; set; } = 2026;

        /// <summary>
        /// When <c>true</c> (default), <c>NaN</c> and infinite point coordinates (and non-finite GPS times when the
        /// target format carries GPS time) fail with <see cref="LasWriteStatus.InvalidInput"/>.
        /// When <c>false</c>, non-finite coordinates still cannot be quantized and fail with
        /// <see cref="LasWriteStatus.CoordinateRangeOverflow"/> (non-finite GPS times are written verbatim).
        /// </summary>
        public bool RejectNonFinite { get; set; } = true;

        /// <summary>Optional cancellation token checked during validation and chunked output.</summary>
        public CancellationToken Cancel { get; set; } = default;
    }

    /// <summary>
    /// Structured result returned by <see cref="LasWriter"/> without throwing on invalid input, overflow, or I/O errors.
    /// </summary>
    public sealed class LasWriteResult
    {
        /// <summary>Outcome of the write operation.</summary>
        public LasWriteStatus Status { get; }

        /// <summary>Number of point records written (0 on failure).</summary>
        public long PointsWritten { get; }

        /// <summary>Total number of bytes written to the destination stream or file (0 on validation failure; may be non-zero on mid-write cancellation or overflow).</summary>
        public long BytesWritten { get; }

        /// <summary>Coordinate scale factor recorded in the public header block.</summary>
        public Vector3d AppliedScale { get; }

        /// <summary>Coordinate offset recorded in the public header block.</summary>
        public Vector3d AppliedOffset { get; }

        /// <summary>The data of the cloud that the written point format cannot hold, eg <c>"Rgb, Nir"</c>; empty if all of it is in the file.</summary>
        public string Omitted { get; internal set; } = "";

        /// <summary>Diagnostic message explaining a failure; empty string on <see cref="LasWriteStatus.Success"/>.</summary>
        public string Error { get; }

        /// <summary>True when <see cref="Status"/> is <see cref="LasWriteStatus.Success"/>.</summary>
        public bool Ok => Status == LasWriteStatus.Success;

        internal LasWriteResult(
            LasWriteStatus status,
            long pointsWritten,
            long bytesWritten,
            Vector3d appliedScale,
            Vector3d appliedOffset,
            string error)
        {
            Status = status;
            PointsWritten = pointsWritten;
            BytesWritten = bytesWritten;
            AppliedScale = appliedScale;
            AppliedOffset = appliedOffset;
            Error = error ?? "";
        }

        internal static LasWriteResult Fail(LasWriteStatus status, string error, long bytesWritten = 0L)
        {
            return new LasWriteResult(status, 0L, bytesWritten, Vector3d.Zero, Vector3d.Zero, error);
        }
    }

    /// <summary>
    /// Clean-room writer for uncompressed ASPRS LAS 1.2 (formats 0–3) and LAS 1.4 R15 (formats 0–3 and 6–8)
    /// point cloud files. Writes deterministic little-endian binary output, preserves all attributes stored on
    /// <see cref="LasPointCloud"/> (positions, intensity, return numbers, classification, flags, GPS time and its kind,
    /// RGB, NIR, and OGC WKT CRS), reuses a loaded cloud's file scale/offset when exact, validates header and
    /// <c>int32</c> quantization bounds before emitting bytes, and leaves caller-supplied streams open.
    /// Experimental additive API.
    /// </summary>
    [Experimental("G3EXP002")]
    public static class LasWriter
    {
        const int Las12HeaderSize = 227;
        const int Las14HeaderSize = 375;
        const int VlrHeaderSize = 54;
        const int EvlrHeaderSize = 60;
        const int WriteBufferBytes = 64 * 1024;

        const ushort WktCrsRecordId = 2112;
        const ushort GlobalEncodingGpsStandardBit = 1;
        const ushort GlobalEncodingWktBit = 1 << 4;
        const string ProjectionUserId = "LASF_Projection";
        const string WktDescription = "OGC Coordinate System WKT";

        const double IntMinSafe = -2147483647.0; // int.MinValue + 1
        const double IntMaxSafe = 2147483647.0;  // int.MaxValue
        const double DefaultEmptyScale = 0.001;

        /// <summary>
        /// Writes <paramref name="cloud"/> as an uncompressed LAS 1.2 or 1.4 file at <paramref name="path"/>.
        /// Input validation runs before creating or truncating the destination file. If writing fails mid-stream
        /// (<see cref="LasWriteStatus.Cancelled"/>, <see cref="LasWriteStatus.IOError"/>, or
        /// <see cref="LasWriteStatus.CoordinateRangeOverflow"/> due to concurrent mutation), a partial file may remain on disk.
        /// </summary>
        public static LasWriteResult Write(string path, LasPointCloud cloud, LasWriteOptions? options = null)
        {
            if (string.IsNullOrEmpty(path))
                return LasWriteResult.Fail(LasWriteStatus.InvalidInput, "path is null or empty");

            LasWriteOptions opts = options ?? new LasWriteOptions();
            LasWriteResult? prepError = PrepareWrite(cloud, opts, out WritePlan plan);
            if (prepError != null)
                return prepError;

            try {
                using (var fs = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.None, WriteBufferBytes))
                    return WritePrepared(fs, cloud, opts, plan);
            } catch (Exception e) when (
                e is IOException ||
                e is UnauthorizedAccessException ||
                e is ArgumentException ||
                e is NotSupportedException ||
                e is SecurityException) {
                return LasWriteResult.Fail(LasWriteStatus.IOError, e.Message);
            }
        }

        /// <summary>
        /// Writes <paramref name="cloud"/> as an uncompressed LAS 1.2 or 1.4 payload to <paramref name="stream"/>.
        /// The caller's stream is always left open on return. All validation completes before any bytes are written.
        /// If writing fails mid-stream (<see cref="LasWriteStatus.Cancelled"/>, <see cref="LasWriteStatus.IOError"/>, or
        /// <see cref="LasWriteStatus.CoordinateRangeOverflow"/> due to concurrent mutation), partial bytes may have been
        /// written; check <see cref="LasWriteResult.BytesWritten"/>.
        /// </summary>
        public static LasWriteResult Write(Stream stream, LasPointCloud cloud, LasWriteOptions? options = null)
        {
            if (stream == null)
                return LasWriteResult.Fail(LasWriteStatus.InvalidInput, "stream is null");
            if (!stream.CanWrite)
                return LasWriteResult.Fail(LasWriteStatus.IOError, "stream is not writable");

            LasWriteOptions opts = options ?? new LasWriteOptions();
            LasWriteResult? prepError = PrepareWrite(cloud, opts, out WritePlan plan);
            if (prepError != null)
                return prepError;

            try {
                return WritePrepared(stream, cloud, opts, plan);
            } catch (Exception e) when (
                e is IOException ||
                e is UnauthorizedAccessException ||
                e is NotSupportedException ||
                e is ObjectDisposedException) {
                return LasWriteResult.Fail(LasWriteStatus.IOError, e.Message);
            }
        }

        struct WritePlan
        {
            public byte VersionMajor;
            public byte VersionMinor;
            public byte Format;
            public int HeaderSize;
            public ushort RecordLength;
            public bool IsExtended;
            public bool HasGpsTime;
            public bool HasRgb;
            public bool HasNir;
            public ushort GlobalEncoding;
            public string Omitted;
            public int GpsOffset;
            public int RgbOffset;
            public int NirOffset;
            public byte[]? WktBytes;
            public bool WktAsVlr;
            public bool WktAsEvlr;
            public uint OffsetToPointData;
            public ulong StartOfFirstEvlr;
            public Vector3d Scale;
            public Vector3d Offset;
            public Vector3d HeaderMin;
            public Vector3d HeaderMax;
            public ulong[] PointsByReturn;
            public uint[] LegacyPointsByReturn;
            public int Count;
        }

        static LasWriteResult? PrepareWrite(LasPointCloud cloud, LasWriteOptions opts, out WritePlan plan)
        {
            plan = default;

            if (opts.Cancel.IsCancellationRequested)
                return LasWriteResult.Fail(LasWriteStatus.Cancelled, "operation cancelled before writing started");
            if (cloud == null)
                return LasWriteResult.Fail(LasWriteStatus.InvalidInput, "cloud is null");
            if (cloud.Points == null)
                return LasWriteResult.Fail(LasWriteStatus.InvalidInput, "cloud.Points is null");

            if (opts.VersionMajor != 1 || (opts.VersionMinor != 2 && opts.VersionMinor != 4))
                return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                    "unsupported LAS version " + opts.VersionMajor + "." + opts.VersionMinor + " (only 1.2 and 1.4 are supported)");

            byte fmt = opts.PointDataRecordFormat ?? SmallestFormat(cloud, opts.VersionMinor);
            bool isLegacyFmt = fmt <= 3;
            bool isExtendedFmt = fmt >= 6 && fmt <= 8;
            if (!isLegacyFmt && !isExtendedFmt)
                return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                    "unsupported point data record format " + fmt + " (supported: 0-3 on LAS 1.2/1.4, 6-8 on LAS 1.4)");
            if (opts.VersionMinor == 2 && isExtendedFmt)
                return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                    "point data record format " + fmt + " requires LAS 1.4 (not supported in LAS 1.2)");
            if (opts.CreationDayOfYear < 1 || opts.CreationDayOfYear > 366)
                return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                    "CreationDayOfYear must be in 1..366 (got " + opts.CreationDayOfYear + ")");

            int n = cloud.Points.Length;
            if ((cloud.Classification != null && cloud.Classification.Length != n) ||
                (cloud.Intensity != null && cloud.Intensity.Length != n) ||
                (cloud.ReturnNumber != null && cloud.ReturnNumber.Length != n) ||
                (cloud.NumberOfReturns != null && cloud.NumberOfReturns.Length != n) ||
                (cloud.ClassificationFlags != null && cloud.ClassificationFlags.Length != n) ||
                (cloud.Rgb != null && cloud.Rgb.Length != n) ||
                (cloud.GpsTime != null && cloud.GpsTime.Length != n) ||
                (cloud.Nir != null && cloud.Nir.Length != n)) {
                return LasWriteResult.Fail(LasWriteStatus.InvalidInput, "one or more attribute arrays do not match cloud.Points.Length");
            }

            if (opts.ScaleFactor.HasValue) {
                Vector3d s = opts.ScaleFactor.Value;
                if (!MathUtil.IsFinite(s.x) || !MathUtil.IsFinite(s.y) || !MathUtil.IsFinite(s.z) ||
                    s.x <= 0.0 || s.y <= 0.0 || s.z <= 0.0) {
                    return LasWriteResult.Fail(LasWriteStatus.InvalidInput, "explicit ScaleFactor components must be finite and strictly positive");
                }
            }

            if (opts.Offset.HasValue) {
                Vector3d o = opts.Offset.Value;
                if (!MathUtil.IsFinite(o.x) || !MathUtil.IsFinite(o.y) || !MathUtil.IsFinite(o.z))
                    return LasWriteResult.Fail(LasWriteStatus.InvalidInput, "explicit Offset components must be finite");
            }

            byte[]? wktBytes = null;
            string? rawWkt = opts.WktCoordinateSystem != null ? opts.WktCoordinateSystem : cloud.CrsWkt;
            if (!string.IsNullOrEmpty(rawWkt)) {
                string trimmedWkt = rawWkt!.TrimEnd('\0');
                if (trimmedWkt.Length > 0) {
                    if (trimmedWkt.IndexOf('\0') >= 0)
                        return LasWriteResult.Fail(LasWriteStatus.InvalidInput, "WKT coordinate system string must not contain embedded null characters");
                    int byteCount = Encoding.UTF8.GetByteCount(trimmedWkt);
                    if (opts.VersionMinor == 2 && (long)byteCount + 1L > ushort.MaxValue)
                        return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                            "WKT coordinate system exceeds the 65,535-byte LAS 1.2 VLR payload limit; use LAS 1.4 for an EVLR");
                    wktBytes = new byte[byteCount + 1];
                    Encoding.UTF8.GetBytes(trimmedWkt, 0, trimmedWkt.Length, wktBytes, 0);
                    wktBytes[byteCount] = 0;
                }
            }

            bool hasGps = fmt == 1 || fmt == 3 || isExtendedFmt;
            bool hasRgb = fmt == 2 || fmt == 3 || fmt == 7 || fmt == 8;
            bool hasNir = fmt == 8;
            ushort recordLength = GetPointRecordLength(fmt);

            int headerSize = opts.VersionMinor == 2 ? Las12HeaderSize : Las14HeaderSize;
            bool wktAsVlr = opts.VersionMinor == 2 && wktBytes != null;
            bool wktAsEvlr = opts.VersionMinor == 4 && wktBytes != null;
            uint offsetToPointData = (uint)(headerSize + (wktAsVlr ? VlrHeaderSize + wktBytes!.Length : 0));
            ulong pointDataBytes = (ulong)n * (ulong)recordLength;
            ulong startOfFirstEvlr = wktAsEvlr ? (ulong)offsetToPointData + pointDataBytes : 0UL;

            // Pass 1: validate finiteness, attribute domain limits, coordinate extents, and return-number histograms.
            Vector3d[] pts = cloud.Points;
            byte[]? cls = cloud.Classification;
            byte[]? ret = cloud.ReturnNumber;
            byte[]? nret = cloud.NumberOfReturns;
            LasClassificationFlags[]? flags = cloud.ClassificationFlags;
            double[]? gps = cloud.GpsTime;

            ulong[] pointsByReturn = new ulong[15];
            uint[] legacyPointsByReturn = new uint[5];

            double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
            double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
            double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;

            for (int i = 0; i < n; ++i) {
                if (opts.Cancel.IsCancellationRequested)
                    return LasWriteResult.Fail(LasWriteStatus.Cancelled, "operation cancelled during validation");

                Vector3d p = pts[i];
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z)) {
                    return LasWriteResult.Fail(
                        opts.RejectNonFinite ? LasWriteStatus.InvalidInput : LasWriteStatus.CoordinateRangeOverflow,
                        "point " + i + " contains non-finite coordinates");
                }

                if (hasGps && gps != null && !MathUtil.IsFinite(gps[i]) && opts.RejectNonFinite)
                    return LasWriteResult.Fail(LasWriteStatus.InvalidInput, "point " + i + " contains a non-finite GPS time");

                byte rn = ret != null ? ret[i] : (byte)1;
                byte nr = nret != null ? nret[i] : (byte)1;
                if (isLegacyFmt) {
                    if (rn > 7 || nr > 7)
                        return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                            "point " + i + " return fields (" + rn + "/" + nr + ") exceed the 3-bit limit (0..7) for format " + fmt);
                    if (cls != null && cls[i] > 31)
                        return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                            "point " + i + " classification " + cls[i] + " exceeds the 5-bit limit (0..31) for format " + fmt);
                    if (flags != null) {
                        byte fb = (byte)flags[i];
                        if ((flags[i] & LasClassificationFlags.Overlap) != 0)
                            return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                                "point " + i + " has Overlap flag which is only supported in formats 6-8");
                        if ((fb & ~0x07) != 0)
                            return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                                "point " + i + " classification flags (0x" + fb.ToString("X2") + ") contain undefined bits for format " + fmt);
                    }
                    if (rn >= 1 && rn <= 5)
                        legacyPointsByReturn[rn - 1]++;
                } else {
                    if (rn > 15 || nr > 15)
                        return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                            "point " + i + " return fields (" + rn + "/" + nr + ") exceed the 4-bit limit (0..15) for format " + fmt);
                    if (flags != null && ((byte)flags[i] & ~0x0F) != 0)
                        return LasWriteResult.Fail(LasWriteStatus.InvalidInput,
                            "point " + i + " classification flags (0x" + ((byte)flags[i]).ToString("X2") + ") contain undefined bits for format " + fmt);
                }

                if (rn >= 1 && rn <= 15)
                    pointsByReturn[rn - 1]++;

                if (p.x < minX) minX = p.x;
                if (p.x > maxX) maxX = p.x;
                if (p.y < minY) minY = p.y;
                if (p.y > maxY) maxY = p.y;
                if (p.z < minZ) minZ = p.z;
                if (p.z > maxZ) maxZ = p.z;
            }

            Vector3d offset = default;
            Vector3d scale = default;
            Vector3d headerMin = default;
            Vector3d headerMax = default;

            if (n == 0) {
                offset = opts.Offset ?? Vector3d.Zero;
                scale = opts.ScaleFactor ?? new Vector3d(DefaultEmptyScale, DefaultEmptyScale, DefaultEmptyScale);
                headerMin = Vector3d.Zero;
                headerMax = Vector3d.Zero;
            } else {
                bool reused = false;
                if (!opts.ScaleFactor.HasValue && !opts.Offset.HasValue) {
                    reused = TryReuseCloudGrid(cloud, pts, n, opts.Cancel, out scale, out offset, out headerMin, out headerMax, out bool cancelled);
                    if (cancelled)
                        return LasWriteResult.Fail(LasWriteStatus.Cancelled, "operation cancelled during quantization check");
                }

                if (!reused) {
                    double ox, oy, oz;
                    if (opts.Offset.HasValue) {
                        ox = opts.Offset.Value.x;
                        oy = opts.Offset.Value.y;
                        oz = opts.Offset.Value.z;
                    } else {
                        ox = SafeMidpoint(minX, maxX);
                        oy = SafeMidpoint(minY, maxY);
                        oz = SafeMidpoint(minZ, maxZ);
                    }

                    double sx, sy, sz;
                    if (opts.ScaleFactor.HasValue) {
                        sx = opts.ScaleFactor.Value.x;
                        sy = opts.ScaleFactor.Value.y;
                        sz = opts.ScaleFactor.Value.z;
                    } else {
                        if (!TryComputeHalfSpan(minX, maxX, ox, out double hx) ||
                            !TryComputeHalfSpan(minY, maxY, oy, out double hy) ||
                            !TryComputeHalfSpan(minZ, maxZ, oz, out double hz)) {
                            return LasWriteResult.Fail(LasWriteStatus.CoordinateRangeOverflow,
                                "coordinate span relative to offset overflows double precision");
                        }
                        sx = AutoScaleForHalfSpan(hx);
                        sy = AutoScaleForHalfSpan(hy);
                        sz = AutoScaleForHalfSpan(hz);
                    }

                    offset = new Vector3d(ox, oy, oz);
                    scale = new Vector3d(sx, sy, sz);

                    // Validate exact int32 quantization on every point and record the quantized header bounds
                    // so LasReader.Bounds matches LasReader.HeaderBounds bit-for-bit on round-trip.
                    double qMinX = double.PositiveInfinity, qMaxX = double.NegativeInfinity;
                    double qMinY = double.PositiveInfinity, qMaxY = double.NegativeInfinity;
                    double qMinZ = double.PositiveInfinity, qMaxZ = double.NegativeInfinity;

                    for (int i = 0; i < n; ++i) {
                        if (opts.Cancel.IsCancellationRequested)
                            return LasWriteResult.Fail(LasWriteStatus.Cancelled, "operation cancelled during quantization check");

                        Vector3d p = pts[i];
                        if (!TryQuantize(p.x, ox, sx, out int qx) ||
                            !TryQuantize(p.y, oy, sy, out int qy) ||
                            !TryQuantize(p.z, oz, sz, out int qz)) {
                            return LasWriteResult.Fail(LasWriteStatus.CoordinateRangeOverflow,
                                "point " + i + " overflows safe int32 range under applied scale/offset");
                        }

                        double rx = qx * sx + ox;
                        double ry = qy * sy + oy;
                        double rz = qz * sz + oz;
                        if (!MathUtil.IsFinite(rx) || !MathUtil.IsFinite(ry) || !MathUtil.IsFinite(rz)) {
                            return LasWriteResult.Fail(LasWriteStatus.CoordinateRangeOverflow,
                                "reconstructed coordinate for point " + i + " overflows finite double precision");
                        }

                        if (rx < qMinX) qMinX = rx;
                        if (rx > qMaxX) qMaxX = rx;
                        if (ry < qMinY) qMinY = ry;
                        if (ry > qMaxY) qMaxY = ry;
                        if (rz < qMinZ) qMinZ = rz;
                        if (rz > qMaxZ) qMaxZ = rz;
                    }

                    headerMin = new Vector3d(qMinX, qMinY, qMinZ);
                    headerMax = new Vector3d(qMaxX, qMaxY, qMaxZ);
                }
            }

            // GPS times keep their kind (bit 0). Bit 4: formats 6-10 must have it, also without a CRS (LAS 1.4, Table 2 "CRS representation").
            ushort globalEncoding = 0;
            if (hasGps && gps != null && cloud.GpsTimeIsAdjustedStandard)
                globalEncoding |= GlobalEncodingGpsStandardBit;
            if (wktAsEvlr || isExtendedFmt)
                globalEncoding |= GlobalEncodingWktBit;

            var omitted = new System.Collections.Generic.List<string>();
            if (gps != null && !hasGps) omitted.Add("GpsTime");
            if (cloud.Rgb != null && !hasRgb) omitted.Add("Rgb");
            if (cloud.Nir != null && !hasNir) omitted.Add("Nir");

            plan = new WritePlan {
                GlobalEncoding = globalEncoding,
                Omitted = string.Join(", ", omitted),
                VersionMajor = opts.VersionMajor,
                VersionMinor = opts.VersionMinor,
                Format = fmt,
                HeaderSize = headerSize,
                RecordLength = recordLength,
                IsExtended = isExtendedFmt,
                HasGpsTime = hasGps,
                HasRgb = hasRgb,
                HasNir = hasNir,
                GpsOffset = isExtendedFmt ? 22 : (hasGps ? 20 : -1),
                RgbOffset = fmt == 2 ? 20 : (fmt == 3 ? 28 : ((fmt == 7 || fmt == 8) ? 30 : -1)),
                NirOffset = hasNir ? 36 : -1,
                WktBytes = wktBytes,
                WktAsVlr = wktAsVlr,
                WktAsEvlr = wktAsEvlr,
                OffsetToPointData = offsetToPointData,
                StartOfFirstEvlr = startOfFirstEvlr,
                Scale = scale,
                Offset = offset,
                HeaderMin = headerMin,
                HeaderMax = headerMax,
                PointsByReturn = pointsByReturn,
                LegacyPointsByReturn = legacyPointsByReturn,
                Count = n
            };
            return null;
        }

        static LasWriteResult WritePrepared(Stream stream, LasPointCloud cloud, LasWriteOptions opts, in WritePlan plan)
        {
            long bytesWritten = 0L;

            // 1. Public Header Block.
            byte[] header = BuildHeader(opts, plan);
            stream.Write(header, 0, header.Length);
            bytesWritten += header.Length;

            // 2. Optional WKT CRS VLR (LAS 1.2 only; LAS 1.4 uses an EVLR after point data).
            if (plan.WktAsVlr && plan.WktBytes != null) {
                byte[] vlrHeader = new byte[VlrHeaderSize];
                WriteFixedAscii(vlrHeader, 2, 16, ProjectionUserId);
                WriteUInt16LE(vlrHeader, 18, WktCrsRecordId);
                WriteUInt16LE(vlrHeader, 20, (ushort)plan.WktBytes.Length);
                WriteFixedAscii(vlrHeader, 22, 32, WktDescription);
                stream.Write(vlrHeader, 0, vlrHeader.Length);
                stream.Write(plan.WktBytes, 0, plan.WktBytes.Length);
                bytesWritten += vlrHeader.Length + plan.WktBytes.Length;
            }

            // 3. Point Data Records in bounded buffered chunks.
            int n = plan.Count;
            if (n > 0) {
                int recLen = plan.RecordLength;
                int recordsPerChunk = Math.Max(1, WriteBufferBytes / recLen);
                byte[] chunkBuf = new byte[recordsPerChunk * recLen];

                Vector3d[] pts = cloud.Points;
                ushort[]? intensity = cloud.Intensity;
                byte[]? ret = cloud.ReturnNumber;
                byte[]? nret = cloud.NumberOfReturns;
                byte[]? cls = cloud.Classification;
                LasClassificationFlags[]? flags = cloud.ClassificationFlags;
                double[]? gps = cloud.GpsTime;
                LasColor16[]? rgb = cloud.Rgb;
                ushort[]? nir = cloud.Nir;

                double ox = plan.Offset.x, oy = plan.Offset.y, oz = plan.Offset.z;
                double sx = plan.Scale.x, sy = plan.Scale.y, sz = plan.Scale.z;

                int idx = 0;
                while (idx < n) {
                    if (opts.Cancel.IsCancellationRequested)
                        return LasWriteResult.Fail(LasWriteStatus.Cancelled, "operation cancelled while writing point records", bytesWritten);

                    int batch = Math.Min(recordsPerChunk, n - idx);
                    int bufBytes = batch * recLen;
                    Array.Clear(chunkBuf, 0, bufBytes);

                    int o = 0;
                    for (int k = 0; k < batch; ++k, ++idx, o += recLen) {
                        Vector3d p = pts[idx];
                        if (!TryQuantize(p.x, ox, sx, out int qx) ||
                            !TryQuantize(p.y, oy, sy, out int qy) ||
                            !TryQuantize(p.z, oz, sz, out int qz)) {
                            return LasWriteResult.Fail(
                                LasWriteStatus.CoordinateRangeOverflow,
                                "point " + idx + " overflows safe int32 range under applied scale/offset",
                                bytesWritten);
                        }

                        WriteInt32LE(chunkBuf, o, qx);
                        WriteInt32LE(chunkBuf, o + 4, qy);
                        WriteInt32LE(chunkBuf, o + 8, qz);
                        WriteUInt16LE(chunkBuf, o + 12, intensity != null ? intensity[idx] : (ushort)0);

                        byte rn = ret != null ? ret[idx] : (byte)1;
                        byte nr = nret != null ? nret[idx] : (byte)1;
                        byte c = cls != null ? cls[idx] : (byte)0;
                        byte fl = flags != null ? (byte)flags[idx] : (byte)0;

                        if (!plan.IsExtended) {
                            chunkBuf[o + 14] = (byte)((rn & 0x07) | ((nr & 0x07) << 3));
                            chunkBuf[o + 15] = (byte)((c & 0x1F) | ((fl & 0x07) << 5));
                        } else {
                            chunkBuf[o + 14] = (byte)((rn & 0x0F) | ((nr & 0x0F) << 4));
                            chunkBuf[o + 15] = (byte)(fl & 0x0F);
                            chunkBuf[o + 16] = c;
                        }

                        if (plan.HasGpsTime && gps != null)
                            WriteDoubleLE(chunkBuf, o + plan.GpsOffset, gps[idx]);

                        if (plan.HasRgb && rgb != null) {
                            LasColor16 col = rgb[idx];
                            int ro = o + plan.RgbOffset;
                            WriteUInt16LE(chunkBuf, ro, col.R);
                            WriteUInt16LE(chunkBuf, ro + 2, col.G);
                            WriteUInt16LE(chunkBuf, ro + 4, col.B);
                        }

                        if (plan.HasNir && nir != null)
                            WriteUInt16LE(chunkBuf, o + plan.NirOffset, nir[idx]);
                    }

                    stream.Write(chunkBuf, 0, bufBytes);
                    bytesWritten += bufBytes;
                }
            }

            // 4. Optional WKT CRS EVLR (LAS 1.4).
            if (plan.WktAsEvlr && plan.WktBytes != null) {
                if (opts.Cancel.IsCancellationRequested)
                    return LasWriteResult.Fail(LasWriteStatus.Cancelled, "operation cancelled before writing WKT EVLR", bytesWritten);

                byte[] evlrHeader = new byte[EvlrHeaderSize];
                WriteFixedAscii(evlrHeader, 2, 16, ProjectionUserId);
                WriteUInt16LE(evlrHeader, 18, WktCrsRecordId);
                WriteUInt64LE(evlrHeader, 20, (ulong)plan.WktBytes.Length);
                WriteFixedAscii(evlrHeader, 28, 32, WktDescription);
                stream.Write(evlrHeader, 0, evlrHeader.Length);
                stream.Write(plan.WktBytes, 0, plan.WktBytes.Length);
                bytesWritten += evlrHeader.Length + plan.WktBytes.Length;
            }

            stream.Flush();
            return new LasWriteResult(LasWriteStatus.Success, n, bytesWritten, plan.Scale, plan.Offset, "") { Omitted = plan.Omitted };
        }

        static byte[] BuildHeader(LasWriteOptions opts, in WritePlan plan)
        {
            byte[] h = new byte[plan.HeaderSize];
            h[0] = (byte)'L';
            h[1] = (byte)'A';
            h[2] = (byte)'S';
            h[3] = (byte)'F';

            WriteUInt16LE(h, 6, plan.GlobalEncoding);

            h[24] = plan.VersionMajor;
            h[25] = plan.VersionMinor;
            WriteFixedAscii(h, 26, 32, opts.SystemIdentifier ?? "");
            WriteFixedAscii(h, 58, 32, opts.GeneratingSoftware ?? "");
            WriteUInt16LE(h, 90, opts.CreationDayOfYear);
            WriteUInt16LE(h, 92, opts.CreationYear);
            WriteUInt16LE(h, 94, (ushort)plan.HeaderSize);
            WriteUInt32LE(h, 96, plan.OffsetToPointData);
            WriteUInt32LE(h, 100, plan.WktAsVlr ? 1u : 0u);
            h[104] = plan.Format;
            WriteUInt16LE(h, 105, plan.RecordLength);

            // ASPRS LAS 1.4 R15 §2.1: populate legacy count fields for formats 0-5 (and LAS 1.2);
            // leave legacy count fields zero for extended formats 6-10.
            bool populateLegacyCounts = plan.VersionMinor == 2 || !plan.IsExtended;
            if (populateLegacyCounts) {
                WriteUInt32LE(h, 107, (uint)plan.Count);
                for (int r = 0; r < 5; ++r)
                    WriteUInt32LE(h, 111 + r * 4, plan.LegacyPointsByReturn[r]);
            }

            WriteDoubleLE(h, 131, plan.Scale.x);
            WriteDoubleLE(h, 139, plan.Scale.y);
            WriteDoubleLE(h, 147, plan.Scale.z);
            WriteDoubleLE(h, 155, plan.Offset.x);
            WriteDoubleLE(h, 163, plan.Offset.y);
            WriteDoubleLE(h, 171, plan.Offset.z);

            // ASPRS header bounds order: MaxX, MinX, MaxY, MinY, MaxZ, MinZ.
            WriteDoubleLE(h, 179, plan.HeaderMax.x);
            WriteDoubleLE(h, 187, plan.HeaderMin.x);
            WriteDoubleLE(h, 195, plan.HeaderMax.y);
            WriteDoubleLE(h, 203, plan.HeaderMin.y);
            WriteDoubleLE(h, 211, plan.HeaderMax.z);
            WriteDoubleLE(h, 219, plan.HeaderMin.z);

            if (plan.VersionMinor == 4) {
                // Start of Waveform Data Packet Record (227..234) remains 0.
                WriteUInt64LE(h, 235, plan.StartOfFirstEvlr);
                WriteUInt32LE(h, 243, plan.WktAsEvlr ? 1u : 0u);
                WriteUInt64LE(h, 247, (ulong)plan.Count);
                for (int r = 0; r < 15; ++r)
                    WriteUInt64LE(h, 255 + r * 8, plan.PointsByReturn[r]);
            }

            return h;
        }

        static byte SmallestFormat(LasPointCloud cloud, byte versionMinor)
        {
            if (versionMinor == 2)
                return (byte)((cloud.GpsTime != null ? 1 : 0) + (cloud.Rgb != null ? 2 : 0));
            return cloud.Nir != null ? (byte)8 : cloud.Rgb != null ? (byte)7 : (byte)6;
        }

        static bool TryReuseCloudGrid(
            LasPointCloud cloud,
            Vector3d[] pts,
            int n,
            CancellationToken cancel,
            out Vector3d scale,
            out Vector3d offset,
            out Vector3d headerMin,
            out Vector3d headerMax,
            out bool cancelled)
        {
            scale = Vector3d.Zero;
            offset = Vector3d.Zero;
            headerMin = Vector3d.Zero;
            headerMax = Vector3d.Zero;
            cancelled = false;

            if (!cloud.HasOriginScaleOffset)
                return false;

            Vector3d cs = cloud.Scale;
            Vector3d co = cloud.Offset;
            if (!MathUtil.IsFinite(cs.x) || !MathUtil.IsFinite(cs.y) || !MathUtil.IsFinite(cs.z) ||
                cs.x <= 0.0 || cs.y <= 0.0 || cs.z <= 0.0 ||
                !MathUtil.IsFinite(co.x) || !MathUtil.IsFinite(co.y) || !MathUtil.IsFinite(co.z)) {
                return false;
            }

            double qMinX = double.PositiveInfinity, qMaxX = double.NegativeInfinity;
            double qMinY = double.PositiveInfinity, qMaxY = double.NegativeInfinity;
            double qMinZ = double.PositiveInfinity, qMaxZ = double.NegativeInfinity;

            for (int i = 0; i < n; ++i) {
                if (cancel.IsCancellationRequested) {
                    cancelled = true;
                    return false;
                }

                Vector3d p = pts[i];
                if (!TryQuantize(p.x, co.x, cs.x, out int qx) ||
                    !TryQuantize(p.y, co.y, cs.y, out int qy) ||
                    !TryQuantize(p.z, co.z, cs.z, out int qz)) {
                    return false;
                }

                double rx = qx * cs.x + co.x;
                double ry = qy * cs.y + co.y;
                double rz = qz * cs.z + co.z;
                if (!MathUtil.IsFinite(rx) || !MathUtil.IsFinite(ry) || !MathUtil.IsFinite(rz) ||
                    rx != p.x || ry != p.y || rz != p.z) {
                    return false;
                }

                if (rx < qMinX) qMinX = rx;
                if (rx > qMaxX) qMaxX = rx;
                if (ry < qMinY) qMinY = ry;
                if (ry > qMaxY) qMaxY = ry;
                if (rz < qMinZ) qMinZ = rz;
                if (rz > qMaxZ) qMaxZ = rz;
            }

            scale = cs;
            offset = co;
            headerMin = new Vector3d(qMinX, qMinY, qMinZ);
            headerMax = new Vector3d(qMaxX, qMaxY, qMaxZ);
            return true;
        }

        static ushort GetPointRecordLength(byte format)
        {
            switch (format) {
                case 0: return 20;
                case 1: return 28;
                case 2: return 26;
                case 3: return 34;
                case 6: return 30;
                case 7: return 36;
                case 8: return 38;
                default: throw new ArgumentOutOfRangeException(nameof(format));
            }
        }

        static double SafeMidpoint(double minV, double maxV)
        {
            double span = maxV - minV;
            if (MathUtil.IsFinite(span))
                return minV + 0.5 * span;
            return 0.5 * minV + 0.5 * maxV;
        }

        static bool TryComputeHalfSpan(double minV, double maxV, double offset, out double halfSpan)
        {
            double dMin = minV - offset;
            double dMax = maxV - offset;
            if (!MathUtil.IsFinite(dMin) || !MathUtil.IsFinite(dMax)) {
                halfSpan = 0.0;
                return false;
            }
            double aMin = Math.Abs(dMin);
            double aMax = Math.Abs(dMax);
            halfSpan = aMin > aMax ? aMin : aMax;
            return MathUtil.IsFinite(halfSpan);
        }

        // Exact power-of-two scale via IEEE 754 exponent extraction (zero libm calls):
        // guarantees halfSpan / scale < 2^30 < int.MaxValue and preserves exact 2^k scaling invariance.
        static double AutoScaleForHalfSpan(double halfSpan)
        {
            if (halfSpan <= 0.0)
                return DefaultEmptyScale;
            long bits = BitConverter.DoubleToInt64Bits(halfSpan);
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            int exp;
            if (rawExp == 0) {
                long mant = bits & ((1L << 52) - 1L);
                exp = -1022;
                while ((mant & (1L << 52)) == 0 && mant != 0L) {
                    mant <<= 1;
                    exp--;
                }
            } else {
                exp = rawExp - 1023;
            }
            int scaleExp = exp - 29;
            if (scaleExp < -1022)
                scaleExp = -1022;
            long scaleBits = (long)(scaleExp + 1023) << 52;
            return BitConverter.Int64BitsToDouble(scaleBits);
        }

        static bool TryQuantize(double value, double offset, double scale, out int quantized)
        {
            double delta = value - offset;
            if (!MathUtil.IsFinite(delta)) {
                quantized = 0;
                return false;
            }
            double scaled = delta / scale;
            if (!MathUtil.IsFinite(scaled)) {
                quantized = 0;
                return false;
            }
            double rounded = Math.Round(scaled, MidpointRounding.ToEven);
            if (!MathUtil.IsFinite(rounded) || rounded < IntMinSafe || rounded > IntMaxSafe) {
                quantized = 0;
                return false;
            }
            quantized = (int)rounded;
            return true;
        }

        static void WriteFixedAscii(byte[] dst, int offset, int length, string text)
        {
            if (string.IsNullOrEmpty(text))
                return;
            int charCount = Math.Min(text.Length, length);
            for (int i = 0; i < charCount; ++i) {
                char ch = text[i];
                dst[offset + i] = ch <= 0x7F ? (byte)ch : (byte)'?';
            }
        }

        static void WriteUInt16LE(byte[] b, int o, ushort v)
        {
            b[o] = (byte)v;
            b[o + 1] = (byte)(v >> 8);
        }

        static void WriteInt32LE(byte[] b, int o, int v)
        {
            WriteUInt32LE(b, o, unchecked((uint)v));
        }

        static void WriteUInt32LE(byte[] b, int o, uint v)
        {
            b[o] = (byte)v;
            b[o + 1] = (byte)(v >> 8);
            b[o + 2] = (byte)(v >> 16);
            b[o + 3] = (byte)(v >> 24);
        }

        static void WriteUInt64LE(byte[] b, int o, ulong v)
        {
            WriteUInt32LE(b, o, (uint)v);
            WriteUInt32LE(b, o + 4, (uint)(v >> 32));
        }

        static void WriteDoubleLE(byte[] b, int o, double v)
        {
            WriteUInt64LE(b, o, unchecked((ulong)BitConverter.DoubleToInt64Bits(v)));
        }
    }
}
