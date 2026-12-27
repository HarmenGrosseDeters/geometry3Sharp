// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Threading;

namespace g3
{
    /// <summary>Outcome status of reading or writing a DXF document.</summary>
    public enum DxfStatus
    {
        /// <summary>The operation completed without error.</summary>
        Ok = 0,
        /// <summary>The file or stream could not be opened, read, or written.</summary>
        IoError,
        /// <summary>The DXF syntax or structure is invalid or truncated.</summary>
        InvalidFormat,
        /// <summary>A coordinate or numeric field was non-finite (<c>NaN</c>, <c>Infinity</c>, or overflow).</summary>
        NonFiniteValue,
        /// <summary>A configured safety limit (<see cref="DxfReadOptions"/>) was exceeded.</summary>
        LimitExceeded,
        /// <summary>The operation was cancelled through the provided <see cref="CancellationToken"/>.</summary>
        Cancelled,
        /// <summary>Returned when binary DXF bytes are passed to <see cref="DxfReader.ReadString"/> instead of <see cref="DxfReader.Read(Stream, DxfReadOptions?, CancellationToken)"/> or <see cref="DxfReader.ReadFile"/>.</summary>
        BinaryDxfUnsupported
    }

    /// <summary>Resource limits and validation options for <see cref="DxfReader"/>.</summary>
    public sealed class DxfReadOptions
    {
        /// <summary>Maximum total entities allowed across <c>BLOCKS</c> and <c>ENTITIES</c>. Default is 1,000,000.</summary>
        public int MaxEntities { get; set; } = 1_000_000;

        /// <summary>Maximum input stream size in bytes. Default is 256 MiB.</summary>
        public long MaxFileBytes { get; set; } = 256L * 1024 * 1024;

        /// <summary>Maximum block nesting depth recorded for downstream conversion. Default is 32.</summary>
        public int MaxBlockNestingDepth { get; set; } = 32;

        /// <summary>Maximum vertices/knots/control points allowed inside a single entity. Default is 1,000,000.</summary>
        public int MaxVerticesPerEntity { get; set; } = 1_000_000;

        /// <summary>Maximum block definitions allowed. Default is 100,000.</summary>
        public int MaxBlocks { get; set; } = 100_000;

        /// <summary>Maximum layer table entries allowed. Default is 100,000.</summary>
        public int MaxLayers { get; set; } = 100_000;

        /// <summary>Maximum warning messages retained in <see cref="DxfReadResult.Warnings"/>. Default is 1,000.</summary>
        public int MaxWarnings { get; set; } = 1_000;

        /// <summary>When true (default), reject <c>NaN</c>, <c>Infinity</c>, and overflowing numeric tokens or IEEE-754 values.</summary>
        public bool RejectNonFinite { get; set; } = true;
    }

    /// <summary>Structured result returned by <see cref="DxfReader"/>.</summary>
    public sealed class DxfReadResult
    {
        /// <summary>Result status code.</summary>
        public DxfStatus Status { get; }

        /// <summary>True when <see cref="Status"/> is <see cref="DxfStatus.Ok"/>.</summary>
        public bool Ok => Status == DxfStatus.Ok;

        /// <summary>Parsed document when <see cref="Ok"/> is true; otherwise null.</summary>
        public DxfDocument? Document { get; }

        /// <summary>Non-fatal diagnostic warnings collected during reading.</summary>
        public IReadOnlyList<string> Warnings { get; }

        /// <summary>Error description when <see cref="Ok"/> is false; otherwise null.</summary>
        public string? Error { get; }

        internal DxfReadResult(DxfStatus status, DxfDocument? document, List<string> warnings, string? error)
        {
            Status = status;
            Document = document;
            Warnings = warnings;
            Error = error;
        }

        internal static DxfReadResult Fail(DxfStatus status, string error, List<string>? warnings = null)
        {
            return new DxfReadResult(status, null, warnings ?? new List<string>(), error);
        }
    }

    /// <summary>
    /// Clean-room ASCII and Binary (R12–R2000) DXF reader implemented from the published Autodesk DXF group-code specification.
    /// Supports <c>HEADER</c>, <c>TABLES/LAYER</c>, <c>BLOCKS</c>, and <c>ENTITIES</c> with strict resource caps,
    /// cooperative cancellation, and leave-open <see cref="Stream"/> overloads.
    /// </summary>
    public static class DxfReader
    {
        private static readonly byte[] BinaryMagic = Encoding.ASCII.GetBytes("AutoCAD Binary DXF\r\n\x1a\0");

        /// <summary>Reads an ASCII or Binary DXF file from <paramref name="path"/>.</summary>
        public static DxfReadResult ReadFile(string path, DxfReadOptions? options = null, CancellationToken cancellationToken = default)
        {
            if (path == null)
                return DxfReadResult.Fail(DxfStatus.IoError, "Path is null.");
            try {
                using (var fs = File.OpenRead(path))
                    return Read(fs, options, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfReadResult.Fail(DxfStatus.Cancelled, "DXF reading was cancelled.");
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException) {
                return DxfReadResult.Fail(DxfStatus.IoError, e.Message);
            }
        }

        /// <summary>Reads an ASCII DXF document from an in-memory string.</summary>
        public static DxfReadResult ReadString(string dxfText, DxfReadOptions? options = null, CancellationToken cancellationToken = default)
        {
            if (dxfText == null)
                return DxfReadResult.Fail(DxfStatus.InvalidFormat, "DXF input string is null.");
            DxfReadOptions opts = options ?? new DxfReadOptions();
            if (!ValidateOptions(opts, out string? optError))
                return DxfReadResult.Fail(DxfStatus.InvalidFormat, optError!);

            if (dxfText.Length > opts.MaxFileBytes)
                return DxfReadResult.Fail(DxfStatus.LimitExceeded, "DXF input exceeds MaxFileBytes (" + opts.MaxFileBytes + ").");
            long byteCount = Encoding.UTF8.GetByteCount(dxfText);
            if (byteCount > opts.MaxFileBytes)
                return DxfReadResult.Fail(DxfStatus.LimitExceeded, "DXF input exceeds MaxFileBytes (" + opts.MaxFileBytes + ").");

            if (dxfText.Length > 0 && dxfText[0] == '\uFEFF')
                dxfText = dxfText.Substring(1);

            if (dxfText.StartsWith("AutoCAD Binary DXF\r\n\x1a", StringComparison.Ordinal))
                return DxfReadResult.Fail(DxfStatus.BinaryDxfUnsupported, "Use DxfReader.Read(Stream) or DxfReader.ReadFile(string) for binary DXF inputs.");

            try {
                using (var reader = new StringReader(dxfText))
                    return new Parser(new AsciiPairReader(reader, cancellationToken), opts).Parse();
            } catch (OperationCanceledException) {
                return DxfReadResult.Fail(DxfStatus.Cancelled, "DXF reading was cancelled.");
            } catch (CadLimitExceededException ex) {
                return DxfReadResult.Fail(DxfStatus.LimitExceeded, ex.Message);
            }
        }

        /// <summary>Reads an ASCII or Binary DXF document from <paramref name="stream"/> without closing or disposing it.</summary>
        public static DxfReadResult Read(Stream stream, DxfReadOptions? options = null, CancellationToken cancellationToken = default)
        {
            if (stream == null)
                return DxfReadResult.Fail(DxfStatus.IoError, "Stream is null.");
            if (!stream.CanRead)
                return DxfReadResult.Fail(DxfStatus.IoError, "Stream is not readable.");

            DxfReadOptions opts = options ?? new DxfReadOptions();
            if (!ValidateOptions(opts, out string? optError))
                return DxfReadResult.Fail(DxfStatus.InvalidFormat, optError!);

            try {
                var limited = new ByteLimitedStream(stream, opts.MaxFileBytes, cancellationToken);
                byte[] prefix = new byte[BinaryMagic.Length];
                int prefixRead = 0;
                while (prefixRead < prefix.Length) {
                    int n = limited.Read(prefix, prefixRead, prefix.Length - prefixRead);
                    if (n <= 0) break;
                    prefixRead += n;
                }
                if (IsBinaryHeader(prefix, prefixRead)) {
                    var binReader = new BinaryPairReader(limited, opts.MaxFileBytes, BinaryMagic.Length, cancellationToken);
                    return new Parser(binReader, opts).Parse();
                }

                using (var prefixed = new PrefixStream(prefix, prefixRead, limited))
                using (var reader = new StreamReader(prefixed, Encoding.UTF8, true, 4096, leaveOpen: true)) {
                    return new Parser(new AsciiPairReader(reader, cancellationToken), opts).Parse();
                }
            } catch (OperationCanceledException) {
                return DxfReadResult.Fail(DxfStatus.Cancelled, "DXF reading was cancelled.");
            } catch (CadLimitExceededException ex) {
                return DxfReadResult.Fail(DxfStatus.LimitExceeded, ex.Message);
            } catch (IOException ex) {
                return DxfReadResult.Fail(DxfStatus.IoError, ex.Message);
            }
        }

        private static bool ValidateOptions(DxfReadOptions opts, out string? error)
        {
            if (opts.MaxEntities < 0) { error = "MaxEntities must be non-negative."; return false; }
            if (opts.MaxFileBytes < 0) { error = "MaxFileBytes must be non-negative."; return false; }
            if (opts.MaxBlockNestingDepth < 0) { error = "MaxBlockNestingDepth must be non-negative."; return false; }
            if (opts.MaxVerticesPerEntity < 0) { error = "MaxVerticesPerEntity must be non-negative."; return false; }
            if (opts.MaxBlocks < 0) { error = "MaxBlocks must be non-negative."; return false; }
            if (opts.MaxLayers < 0) { error = "MaxLayers must be non-negative."; return false; }
            if (opts.MaxWarnings < 0) { error = "MaxWarnings must be non-negative."; return false; }
            error = null;
            return true;
        }

        private static bool IsBinaryHeader(byte[] prefix, int count)
        {
            if (count < BinaryMagic.Length) return false;
            for (int i = 0; i < BinaryMagic.Length; ++i) {
                if (prefix[i] != BinaryMagic[i]) return false;
            }
            return true;
        }

        private enum PairValueKind
        {
            String = 0,
            Double,
            Int,
            Binary
        }

        private readonly struct DxfPair
        {
            public readonly int Code;
            public readonly PairValueKind Kind;
            public readonly string StringValue;
            public readonly double DoubleValue;
            public readonly int IntValue;

            public DxfPair(int code, string value)
            {
                Code = code;
                Kind = PairValueKind.String;
                StringValue = value;
                DoubleValue = 0.0;
                IntValue = 0;
            }

            public DxfPair(int code, double value)
            {
                Code = code;
                Kind = PairValueKind.Double;
                StringValue = string.Empty;
                DoubleValue = value;
                IntValue = 0;
            }

            public DxfPair(int code, int value)
            {
                Code = code;
                Kind = PairValueKind.Int;
                StringValue = string.Empty;
                DoubleValue = 0.0;
                IntValue = value;
            }

            public static DxfPair BinaryChunk(int code) => new DxfPair(code, PairValueKind.Binary);

            private DxfPair(int code, PairValueKind kind)
            {
                Code = code;
                Kind = kind;
                StringValue = string.Empty;
                DoubleValue = 0.0;
                IntValue = 0;
            }
        }

        private interface IPairReader
        {
            string Location { get; }
            bool IsBinary { get; }
            bool TryReadPair(out DxfPair pair);
        }

        private sealed class AsciiPairReader : IPairReader
        {
            private readonly TextReader reader;
            private readonly CancellationToken cancellationToken;
            private int lineNumber;

            public AsciiPairReader(TextReader reader, CancellationToken cancellationToken)
            {
                this.reader = reader;
                this.cancellationToken = cancellationToken;
            }

            public string Location => "line " + lineNumber;
            public bool IsBinary => false;

            public bool TryReadPair(out DxfPair pair)
            {
                while (true) {
                    cancellationToken.ThrowIfCancellationRequested();
                    string? codeLine = reader.ReadLine();
                    if (codeLine == null) {
                        pair = default;
                        return false;
                    }
                    ++lineNumber;

                    if (!CadInternalMath.TryParseStrictInt(codeLine, out int parsedCode))
                        throw Abort(DxfStatus.InvalidFormat, "Invalid DXF group code '" + codeLine + "' at " + Location + ".");

                    string? valLine = reader.ReadLine();
                    if (valLine == null)
                        throw Abort(DxfStatus.InvalidFormat, "Truncated DXF group pair (missing value for code " + parsedCode + ") at " + Location + ".");
                    ++lineNumber;

                    // Group code 999 denotes comment lines anywhere in the file.
                    if (parsedCode == 999)
                        continue;

                    pair = new DxfPair(parsedCode, valLine);
                    return true;
                }
            }
        }

        /// <summary>
        /// Clean-room binary DXF pair decoder supporting pre-R13 (1-byte group code with 0xFF 16-bit escape)
        /// and R13–R2000 (2-byte little-endian group code) per the Autodesk DXF Reference.
        /// </summary>
        private sealed class BinaryPairReader : IPairReader
        {
            private const int MaxStringLength = 1_048_576;

            private readonly Stream stream;
            private readonly long maxFileBytes;
            private readonly long maxStringBytes;
            private readonly CancellationToken cancellationToken;
            private readonly byte[] readBuf = new byte[4096];
            private readonly byte[] scratch = new byte[8];
            private readonly List<byte> stringBuf = new List<byte>(128);
            private int bufPos;
            private int bufLen;
            private long streamOffset;
            private bool modeDetected;
            private bool isTwoByteCode;
            private bool hasPushbackByte;
            private byte pushbackByte;
            private int pairCounter;

            public BinaryPairReader(Stream stream, long maxFileBytes, long initialOffset, CancellationToken cancellationToken)
            {
                this.stream = stream;
                this.maxFileBytes = maxFileBytes;
                this.maxStringBytes = Math.Min(maxFileBytes, MaxStringLength);
                this.streamOffset = initialOffset;
                this.cancellationToken = cancellationToken;
            }

            public string Location => "offset " + streamOffset;
            public bool IsBinary => true;

            public bool TryReadPair(out DxfPair pair)
            {
                while (true) {
                    if ((++pairCounter & 255) == 0)
                        cancellationToken.ThrowIfCancellationRequested();

                    if (!TryReadGroupCode(out int code)) {
                        pair = default;
                        return false;
                    }

                    if (code == 999) {
                        SkipNullTerminatedString(code);
                        continue;
                    }
                    pair = ReadValue(code);
                    return true;
                }
            }

            private bool TryReadGroupCode(out int code)
            {
                if (!modeDetected) {
                    if (!TryReadByte(out byte b0)) {
                        code = 0;
                        return false;
                    }
                    if (!TryReadByte(out byte b1))
                        throw Abort(DxfStatus.InvalidFormat, "Truncated binary DXF header at " + Location + ".");

                    modeDetected = true;
                    if ((b0 == 0 && b1 == 0) || (b0 == 0xE7 && b1 == 0x03)) {
                        // R13+ binary DXF always encodes group codes as 2-byte little-endian Int16
                        // (top of file starts with 0/SECTION or 999/comment).
                        isTwoByteCode = true;
                        code = unchecked((short)(b0 | (b1 << 8)));
                        return true;
                    }
                    isTwoByteCode = false;
                    if (b0 == 0xFF) {
                        if (!TryReadByte(out byte b2))
                            throw Abort(DxfStatus.InvalidFormat, "Truncated binary DXF extended group code at " + Location + ".");
                        code = unchecked((short)(b1 | (b2 << 8)));
                        return true;
                    }
                    hasPushbackByte = true;
                    pushbackByte = b1;
                    code = b0;
                    return true;
                }

                if (isTwoByteCode) {
                    if (!TryReadByte(out byte lo)) {
                        code = 0;
                        return false;
                    }
                    if (!TryReadByte(out byte hi))
                        throw Abort(DxfStatus.InvalidFormat, "Truncated binary DXF group code at " + Location + ".");
                    code = unchecked((short)(lo | (hi << 8)));
                    return true;
                }

                if (!TryReadByte(out byte b)) {
                    code = 0;
                    return false;
                }
                if (b == 0xFF) {
                    ReadExact(scratch, 2, "extended group code");
                    code = unchecked((short)(scratch[0] | (scratch[1] << 8)));
                    return true;
                }
                code = b;
                return true;
            }

            private DxfPair ReadValue(int code)
            {
                if (IsStringCode(code))
                    return new DxfPair(code, ReadNullTerminatedString(code));

                if (IsDoubleCode(code)) {
                    ReadExact(scratch, 8, "double for code " + code);
                    long bits = ReadInt64LE(scratch);
                    return new DxfPair(code, BitConverter.Int64BitsToDouble(bits));
                }

                if (IsInt16Code(code)) {
                    ReadExact(scratch, 2, "int16 for code " + code);
                    short v = unchecked((short)(scratch[0] | (scratch[1] << 8)));
                    return new DxfPair(code, v);
                }

                if (IsInt32Code(code)) {
                    ReadExact(scratch, 4, "int32 for code " + code);
                    int v = scratch[0] | (scratch[1] << 8) | (scratch[2] << 16) | (scratch[3] << 24);
                    return new DxfPair(code, v);
                }

                if (code >= 160 && code <= 169) {
                    ReadExact(scratch, 8, "int64 for code " + code);
                    long v64 = ReadInt64LE(scratch);
                    // Retain as string if outside Int32 so uncommon 64-bit metadata codes do not overflow or fail.
                    return new DxfPair(code, v64.ToString(System.Globalization.CultureInfo.InvariantCulture));
                }

                if (code >= 290 && code <= 299) {
                    if (!TryReadByte(out byte flag))
                        throw Abort(DxfStatus.InvalidFormat, "Truncated binary DXF byte value for code " + code + " at " + Location + ".");
                    return new DxfPair(code, (int)flag);
                }

                if ((code >= 310 && code <= 319) || code == 1004) {
                    if (!TryReadByte(out byte chunkLen))
                        throw Abort(DxfStatus.InvalidFormat, "Truncated binary DXF chunk length for code " + code + " at " + Location + ".");
                    for (int i = 0; i < chunkLen; ++i) {
                        if (!TryReadByte(out _))
                            throw Abort(DxfStatus.InvalidFormat, "Truncated binary DXF chunk payload for code " + code + " at " + Location + ".");
                    }
                    return DxfPair.BinaryChunk(code);
                }

                throw Abort(DxfStatus.InvalidFormat, "Unsupported binary DXF group code " + code + " at " + Location + ".");
            }

            private static bool IsStringCode(int c) =>
                (c >= 0 && c <= 9) ||
                (c >= 100 && c <= 105) ||
                (c >= 300 && c <= 309) ||
                (c >= 320 && c <= 369) ||
                (c >= 390 && c <= 399) ||
                (c >= 410 && c <= 419) ||
                (c >= 430 && c <= 439) ||
                (c >= 470 && c <= 479) ||
                (c >= 480 && c <= 481) ||
                (c >= 999 && c <= 1003) ||
                (c >= 1005 && c <= 1009);

            private static bool IsDoubleCode(int c) =>
                (c >= 10 && c <= 59) ||
                (c >= 110 && c <= 149) ||
                (c >= 210 && c <= 239) ||
                (c >= 460 && c <= 469) ||
                (c >= 1010 && c <= 1059);

            private static bool IsInt16Code(int c) =>
                (c >= 60 && c <= 79) ||
                (c >= 170 && c <= 179) ||
                (c >= 270 && c <= 289) ||
                (c >= 370 && c <= 389) ||
                (c >= 400 && c <= 409) ||
                (c >= 1060 && c <= 1070);

            private static bool IsInt32Code(int c) =>
                (c >= 90 && c <= 99) ||
                (c >= 420 && c <= 429) ||
                (c >= 440 && c <= 459) ||
                c == 1071;

            private static long ReadInt64LE(byte[] b)
            {
                unchecked {
                    uint lo = (uint)(b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24));
                    uint hi = (uint)(b[4] | (b[5] << 8) | (b[6] << 16) | (b[7] << 24));
                    return (long)(((ulong)hi << 32) | lo);
                }
            }

            private void SkipNullTerminatedString(int code)
            {
                long count = 0;
                while (true) {
                    if ((++count & 255) == 0)
                        cancellationToken.ThrowIfCancellationRequested();
                    if (!TryReadByte(out byte b))
                        throw Abort(DxfStatus.InvalidFormat, "Unterminated binary DXF comment string for code " + code + " at " + Location + ".");
                    if (b == 0)
                        return;
                    if (count > maxFileBytes)
                        throw Abort(DxfStatus.LimitExceeded, "Binary DXF comment string exceeds MaxFileBytes (" + maxFileBytes + ").");
                }
            }

            private string ReadNullTerminatedString(int code)
            {
                stringBuf.Clear();
                while (true) {
                    if (!TryReadByte(out byte b))
                        throw Abort(DxfStatus.InvalidFormat, "Unterminated binary DXF string for code " + code + " at " + Location + ".");
                    if (b == 0)
                        break;
                    if (stringBuf.Count >= maxStringBytes)
                        throw Abort(DxfStatus.LimitExceeded, "Binary DXF string exceeds maximum length (" + maxStringBytes + ").");
                    stringBuf.Add(b);
                }
                if (stringBuf.Count == 0)
                    return string.Empty;
                return Encoding.UTF8.GetString(stringBuf.ToArray());
            }

            private void ReadExact(byte[] dst, int count, string what)
            {
                for (int i = 0; i < count; ++i) {
                    if (!TryReadByte(out dst[i]))
                        throw Abort(DxfStatus.InvalidFormat, "Truncated binary DXF " + what + " at " + Location + ".");
                }
            }

            private bool TryReadByte(out byte value)
            {
                if (hasPushbackByte) {
                    hasPushbackByte = false;
                    value = pushbackByte;
                    return true;
                }
                if (bufPos >= bufLen) {
                    bufLen = stream.Read(readBuf, 0, readBuf.Length);
                    bufPos = 0;
                    if (bufLen <= 0) {
                        value = 0;
                        return false;
                    }
                }
                value = readBuf[bufPos++];
                ++streamOffset;
                return true;
            }
        }

        private sealed class PrefixStream : Stream
        {
            private readonly byte[] prefix;
            private readonly int prefixLen;
            private int prefixPos;
            private readonly Stream rest;

            public PrefixStream(byte[] prefix, int prefixLen, Stream rest)
            {
                this.prefix = prefix;
                this.prefixLen = prefixLen;
                this.rest = rest;
            }

            public override bool CanRead => true;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => throw new NotSupportedException();
            public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }
            public override void Flush() { }

            public override int Read(byte[] buffer, int offset, int count)
            {
                if (count <= 0) return 0;
                int copied = 0;
                if (prefixPos < prefixLen) {
                    copied = Math.Min(count, prefixLen - prefixPos);
                    Buffer.BlockCopy(prefix, prefixPos, buffer, offset, copied);
                    prefixPos += copied;
                    if (copied == count) return copied;
                }
                int more = rest.Read(buffer, offset + copied, count - copied);
                return copied + (more > 0 ? more : 0);
            }

            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();
        }

        private sealed class ParseAbortException : Exception
        {
            public readonly DxfStatus Status;
            public ParseAbortException(DxfStatus status, string message) : base(message)
            {
                Status = status;
            }
        }

        private static ParseAbortException Abort(DxfStatus status, string message) => new ParseAbortException(status, message);

        private sealed class Parser
        {
            private const int MaxDistinctSkippedTypes = 256;

            private readonly IPairReader reader;
            private readonly DxfReadOptions options;
            private readonly DxfDocument doc = new DxfDocument();
            private readonly List<string> warnings = new List<string>();
            private readonly Dictionary<string, int> skippedEntityCounts = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
            private int entityCount;
            private bool hasPushback;
            private DxfPair pushPair;

            public Parser(IPairReader reader, DxfReadOptions options)
            {
                this.reader = reader;
                this.options = options;
            }

            public DxfReadResult Parse()
            {
                try {
                    bool sawEof = false;
                    bool sawAnyPair = false;
                    while (TryReadPair(out DxfPair pair)) {
                        sawAnyPair = true;
                        if (pair.Code != 0)
                            throw Abort(DxfStatus.InvalidFormat, "Expected group code 0 at top level (got " + pair.Code + ") at " + reader.Location + ".");

                        string tag = pair.StringValue.Trim();
                        if (string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase)) {
                            sawEof = true;
                            break;
                        }
                        if (string.Equals(tag, "SECTION", StringComparison.OrdinalIgnoreCase)) {
                            ParseSection();
                        } else {
                            throw Abort(DxfStatus.InvalidFormat, "Unexpected top-level tag '" + tag + "' at " + reader.Location + ".");
                        }
                    }

                    if (!sawAnyPair)
                        return DxfReadResult.Fail(DxfStatus.InvalidFormat, "DXF input is empty.");
                    if (!sawEof)
                        return DxfReadResult.Fail(DxfStatus.InvalidFormat, "Unexpected end of DXF stream before EOF.");

                    if (skippedEntityCounts.Count > 0) {
                        var skippedKeys = new List<string>(skippedEntityCounts.Keys);
                        skippedKeys.Sort(StringComparer.OrdinalIgnoreCase);
                        for (int i = 0; i < skippedKeys.Count; ++i) {
                            string k = skippedKeys[i];
                            AddWarning("Skipped " + skippedEntityCounts[k] + " unsupported DXF entity/entities of type '" + k + "'.");
                        }
                    }

                    return new DxfReadResult(DxfStatus.Ok, doc, warnings, null);
                } catch (ParseAbortException ex) {
                    return DxfReadResult.Fail(ex.Status, ex.Message, warnings);
                }
            }

            private void ParseSection()
            {
                if (!TryReadPair(out DxfPair namePair) || namePair.Code != 2)
                    throw Abort(DxfStatus.InvalidFormat, "Expected section name (group code 2) after SECTION at " + reader.Location + ".");

                string sectionName = namePair.StringValue.Trim();
                if (string.Equals(sectionName, "HEADER", StringComparison.OrdinalIgnoreCase)) {
                    ParseHeaderSection();
                } else if (string.Equals(sectionName, "TABLES", StringComparison.OrdinalIgnoreCase)) {
                    ParseTablesSection();
                } else if (string.Equals(sectionName, "BLOCKS", StringComparison.OrdinalIgnoreCase)) {
                    ParseBlocksSection();
                } else if (string.Equals(sectionName, "ENTITIES", StringComparison.OrdinalIgnoreCase)) {
                    ParseEntitiesSection();
                } else {
                    SkipUntilEndSec();
                }
            }

            private void SkipUntilEndSec()
            {
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) {
                        string tag = pair.StringValue.Trim();
                        if (string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase))
                            return;
                        if (string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase))
                            throw Abort(DxfStatus.InvalidFormat, "Unclosed SECTION before EOF at " + reader.Location + ".");
                    }
                }
                throw Abort(DxfStatus.InvalidFormat, "Unclosed SECTION before end of stream.");
            }

            private static bool IsUnsupportedBinaryAcadVersion(string ver)
            {
                if (ver.Length >= 6 &&
                    (ver[0] == 'A' || ver[0] == 'a') &&
                    (ver[1] == 'C' || ver[1] == 'c')) {
                    int num = 0;
                    for (int i = 2; i < ver.Length; ++i) {
                        char c = ver[i];
                        if (c < '0' || c > '9')
                            return false;
                        if (num < 1000000)
                            num = num * 10 + (c - '0');
                    }
                    return num >= 1021;
                }
                return false;
            }

            private void ParseHeaderSection()
            {
                string? currentVar = null;
                Vector3d extMin = Vector3d.Zero;
                bool hasExtMin = false;
                Vector3d extMax = Vector3d.Zero;
                bool hasExtMax = false;

                while (TryReadPair(out DxfPair pair)) {
                    int code = pair.Code;
                    if (code == 0) {
                        string tag = pair.StringValue.Trim();
                        if (string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase)) {
                            if (hasExtMin) doc.Header.ExtMin = extMin;
                            if (hasExtMax) doc.Header.ExtMax = extMax;
                            return;
                        }
                        throw Abort(DxfStatus.InvalidFormat, "Unexpected tag '" + tag + "' in HEADER at " + reader.Location + ".");
                    }

                    if (code == 9) {
                        currentVar = pair.StringValue.Trim();
                        continue;
                    }
                    if (currentVar == null)
                        continue;

                    if (string.Equals(currentVar, "$ACADVER", StringComparison.OrdinalIgnoreCase) && code == 1) {
                        string ver = pair.StringValue.Trim();
                        if (reader.IsBinary && IsUnsupportedBinaryAcadVersion(ver))
                            throw Abort(DxfStatus.BinaryDxfUnsupported, "Binary DXF version '" + ver + "' (R2007+) is not supported; supported binary DXF versions are R12-R2000 (up to AC1015).");
                        doc.Header.AcadVersion = ver;
                    } else if (string.Equals(currentVar, "$INSUNITS", StringComparison.OrdinalIgnoreCase) && code == 70) {
                        doc.Header.InsUnits = ParseInt(pair);
                    } else if (string.Equals(currentVar, "$EXTMIN", StringComparison.OrdinalIgnoreCase)) {
                        if (code == 10) { extMin.x = ParseDouble(pair); hasExtMin = true; }
                        else if (code == 20) { extMin.y = ParseDouble(pair); hasExtMin = true; }
                        else if (code == 30) { extMin.z = ParseDouble(pair); hasExtMin = true; }
                    } else if (string.Equals(currentVar, "$EXTMAX", StringComparison.OrdinalIgnoreCase)) {
                        if (code == 10) { extMax.x = ParseDouble(pair); hasExtMax = true; }
                        else if (code == 20) { extMax.y = ParseDouble(pair); hasExtMax = true; }
                        else if (code == 30) { extMax.z = ParseDouble(pair); hasExtMax = true; }
                    }
                }
                throw Abort(DxfStatus.InvalidFormat, "Unclosed HEADER section before end of stream.");
            }

            private void ParseTablesSection()
            {
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code != 0)
                        continue;
                    string tag = pair.StringValue.Trim();
                    if (string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase))
                        return;
                    if (string.Equals(tag, "TABLE", StringComparison.OrdinalIgnoreCase)) {
                        ParseTable();
                    } else if (string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase)) {
                        throw Abort(DxfStatus.InvalidFormat, "Unclosed TABLES section before EOF.");
                    }
                }
                throw Abort(DxfStatus.InvalidFormat, "Unclosed TABLES section before end of stream.");
            }

            private void ParseTable()
            {
                string tableName = string.Empty;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) {
                        PushBack(pair);
                        break;
                    }
                    if (pair.Code == 2)
                        tableName = pair.StringValue.Trim();
                }

                bool isLayer = string.Equals(tableName, "LAYER", StringComparison.OrdinalIgnoreCase);
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code != 0)
                        continue;
                    string tag = pair.StringValue.Trim();
                    if (string.Equals(tag, "ENDTAB", StringComparison.OrdinalIgnoreCase))
                        return;
                    if (string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase) ||
                        string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase)) {
                        throw Abort(DxfStatus.InvalidFormat, "Unclosed TABLE '" + tableName + "' at " + reader.Location + ".");
                    }
                    if (isLayer && string.Equals(tag, "LAYER", StringComparison.OrdinalIgnoreCase)) {
                        if (doc.Layers.Count >= options.MaxLayers)
                            throw Abort(DxfStatus.LimitExceeded, "DXF layer count exceeds MaxLayers (" + options.MaxLayers + ").");
                        ParseLayerEntry();
                    } else {
                        SkipEntityBody();
                    }
                }
                throw Abort(DxfStatus.InvalidFormat, "Unclosed TABLE '" + tableName + "' before end of stream.");
            }

            private void ParseLayerEntry()
            {
                string name = string.Empty;
                int color = 7;
                bool isOff = false;
                int flags = 0;
                string lineType = "CONTINUOUS";

                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) {
                        PushBack(pair);
                        break;
                    }
                    switch (pair.Code) {
                        case 2: name = pair.StringValue.Trim(); break;
                        case 6: lineType = pair.StringValue.Trim(); break;
                        case 62:
                            int raw = ParseInt(pair);
                            if (raw == int.MinValue)
                                throw Abort(DxfStatus.InvalidFormat, "Invalid DXF layer color index (int.MinValue) at " + reader.Location + ".");
                            if (raw < 0) { isOff = true; color = -raw; }
                            else { isOff = false; color = raw; }
                            break;
                        case 70: flags = ParseInt(pair); break;
                    }
                }

                if (name.Length > 0) {
                    doc.Layers.Add(new DxfLayer(name) {
                        ColorIndex = color,
                        IsOff = isOff,
                        LineType = lineType,
                        IsFrozen = (flags & 1) != 0,
                        IsLocked = (flags & 4) != 0
                    });
                }
            }

            private void ParseBlocksSection()
            {
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code != 0)
                        continue;
                    string tag = pair.StringValue.Trim();
                    if (string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase))
                        return;
                    if (string.Equals(tag, "BLOCK", StringComparison.OrdinalIgnoreCase)) {
                        if (doc.Blocks.Count >= options.MaxBlocks)
                            throw Abort(DxfStatus.LimitExceeded, "DXF block count exceeds MaxBlocks (" + options.MaxBlocks + ").");
                        ParseBlock();
                    } else if (string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase)) {
                        throw Abort(DxfStatus.InvalidFormat, "Unclosed BLOCKS section before EOF.");
                    } else {
                        SkipEntityBody();
                    }
                }
                throw Abort(DxfStatus.InvalidFormat, "Unclosed BLOCKS section before end of stream.");
            }

            private void ParseBlock()
            {
                string name = string.Empty;
                Vector3d basePoint = Vector3d.Zero;

                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) {
                        PushBack(pair);
                        break;
                    }
                    switch (pair.Code) {
                        case 2: name = pair.StringValue.Trim(); break;
                        case 10: basePoint.x = ParseDouble(pair); break;
                        case 20: basePoint.y = ParseDouble(pair); break;
                        case 30: basePoint.z = ParseDouble(pair); break;
                    }
                }

                if (name.Length == 0)
                    throw Abort(DxfStatus.InvalidFormat, "BLOCK missing name (group code 2) at " + reader.Location + ".");

                var block = new DxfBlock(name) { BasePoint = basePoint };
                bool closed = false;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code != 0)
                        continue;
                    string tag = pair.StringValue.Trim();
                    if (string.Equals(tag, "ENDBLK", StringComparison.OrdinalIgnoreCase)) {
                        SkipEntityBody();
                        closed = true;
                        break;
                    }
                    if (string.Equals(tag, "BLOCK", StringComparison.OrdinalIgnoreCase))
                        throw Abort(DxfStatus.InvalidFormat, "Nested BLOCK definition inside '" + name + "' at " + reader.Location + ".");
                    if (string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase) ||
                        string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase)) {
                        throw Abort(DxfStatus.InvalidFormat, "Unclosed BLOCK '" + name + "' at " + reader.Location + ".");
                    }

                    DxfEntity? entity = ParseEntity(tag);
                    if (entity != null)
                        block.Entities.Add(entity);
                }

                if (!closed)
                    throw Abort(DxfStatus.InvalidFormat, "Unclosed BLOCK '" + name + "' before end of stream.");

                if (doc.Blocks.ContainsKey(name))
                    AddWarning("Duplicate block definition '" + name + "'; keeping last definition.");
                doc.Blocks[name] = block;
            }

            private void ParseEntitiesSection()
            {
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code != 0)
                        continue;
                    string tag = pair.StringValue.Trim();
                    if (string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase))
                        return;
                    if (string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase))
                        throw Abort(DxfStatus.InvalidFormat, "Unclosed ENTITIES section before EOF.");

                    DxfEntity? entity = ParseEntity(tag);
                    if (entity != null)
                        doc.Entities.Add(entity);
                }
                throw Abort(DxfStatus.InvalidFormat, "Unclosed ENTITIES section before end of stream.");
            }

            private void CountEntity()
            {
                ++entityCount;
                if (entityCount > options.MaxEntities)
                    throw Abort(DxfStatus.LimitExceeded, "DXF entity count exceeds MaxEntities (" + options.MaxEntities + ").");
            }

            private void IncrementSkipped(string key)
            {
                if (skippedEntityCounts.TryGetValue(key, out int c)) {
                    skippedEntityCounts[key] = c + 1;
                    return;
                }
                string bucket = skippedEntityCounts.Count >= MaxDistinctSkippedTypes - 1 ? "<other>" : key;
                if (skippedEntityCounts.TryGetValue(bucket, out int bc))
                    skippedEntityCounts[bucket] = bc + 1;
                else
                    skippedEntityCounts[bucket] = 1;
            }

            private DxfEntity? ParseEntity(string entityType)
            {
                CountEntity();

                if (string.Equals(entityType, "LINE", StringComparison.OrdinalIgnoreCase))
                    return ParseLine();
                if (string.Equals(entityType, "LWPOLYLINE", StringComparison.OrdinalIgnoreCase))
                    return ParseLwPolyline();
                if (string.Equals(entityType, "POLYLINE", StringComparison.OrdinalIgnoreCase))
                    return ParsePolyline();
                if (string.Equals(entityType, "ARC", StringComparison.OrdinalIgnoreCase))
                    return ParseArc();
                if (string.Equals(entityType, "CIRCLE", StringComparison.OrdinalIgnoreCase))
                    return ParseCircle();
                if (string.Equals(entityType, "ELLIPSE", StringComparison.OrdinalIgnoreCase))
                    return ParseEllipse();
                if (string.Equals(entityType, "SPLINE", StringComparison.OrdinalIgnoreCase))
                    return ParseSpline();
                if (string.Equals(entityType, "3DFACE", StringComparison.OrdinalIgnoreCase))
                    return Parse3DFace();
                if (string.Equals(entityType, "SOLID", StringComparison.OrdinalIgnoreCase))
                    return ParseSolid();
                if (string.Equals(entityType, "INSERT", StringComparison.OrdinalIgnoreCase))
                    return ParseInsert();

                IncrementSkipped(entityType);
                SkipEntityBody();
                return null;
            }

            private void SkipEntityBody()
            {
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) {
                        PushBack(pair);
                        return;
                    }
                }
            }

            private static bool TryParseCommonEntityCode(DxfEntity entity, in DxfPair pair, Parser parser)
            {
                switch (pair.Code) {
                    case 5: entity.Handle = pair.StringValue.Trim(); return true;
                    case 6: entity.LineType = pair.StringValue.Trim(); return true;
                    case 8: entity.Layer = pair.StringValue.Trim(); return true;
                    case 62: entity.ColorIndex = parser.ParseInt(pair); return true;
                    case 210: { var e = entity.Extrusion; e.x = parser.ParseDouble(pair); entity.Extrusion = e; return true; }
                    case 220: { var e = entity.Extrusion; e.y = parser.ParseDouble(pair); entity.Extrusion = e; return true; }
                    case 230: { var e = entity.Extrusion; e.z = parser.ParseDouble(pair); entity.Extrusion = e; return true; }
                    default: return false;
                }
            }

            private DxfLine ParseLine()
            {
                var line = new DxfLine();
                Vector3d s = Vector3d.Zero;
                Vector3d e = Vector3d.Zero;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(line, pair, this)) continue;
                    switch (pair.Code) {
                        case 10: s.x = ParseDouble(pair); break;
                        case 20: s.y = ParseDouble(pair); break;
                        case 30: s.z = ParseDouble(pair); break;
                        case 11: e.x = ParseDouble(pair); break;
                        case 21: e.y = ParseDouble(pair); break;
                        case 31: e.z = ParseDouble(pair); break;
                    }
                }
                line.Start = s;
                line.End = e;
                return line;
            }

            private DxfLwPolyline ParseLwPolyline()
            {
                var poly = new DxfLwPolyline();
                bool hasVertex = false;
                DxfLwPolylineVertex cur = default;

                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(poly, pair, this)) continue;
                    switch (pair.Code) {
                        case 90:
                            int hint = ParseInt(pair);
                            if (hint < 0 || hint > options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "LWPOLYLINE vertex count hint (" + hint + ") exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            break;
                        case 70:
                            poly.IsClosed = (ParseInt(pair) & 1) != 0;
                            break;
                        case 38:
                            poly.Elevation = ParseDouble(pair);
                            break;
                        case 10:
                            if (hasVertex) poly.Vertices.Add(cur);
                            if (poly.Vertices.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "LWPOLYLINE exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            cur = default;
                            cur.Position.x = ParseDouble(pair);
                            hasVertex = true;
                            break;
                        case 20: {
                            double y = ParseDouble(pair);
                            if (!hasVertex)
                                throw Abort(DxfStatus.InvalidFormat, "LWPOLYLINE group code 20 before 10 at " + reader.Location + ".");
                            cur.Position.y = y;
                            break;
                        }
                        case 40: {
                            double sw = ParseDouble(pair);
                            if (hasVertex) cur.StartWidth = sw;
                            break;
                        }
                        case 41: {
                            double ew = ParseDouble(pair);
                            if (hasVertex) cur.EndWidth = ew;
                            break;
                        }
                        case 42: {
                            double bulge = ParseDouble(pair);
                            if (!hasVertex)
                                throw Abort(DxfStatus.InvalidFormat, "LWPOLYLINE group code 42 before 10 at " + reader.Location + ".");
                            cur.Bulge = bulge;
                            break;
                        }
                    }
                }
                if (hasVertex) poly.Vertices.Add(cur);
                return poly;
            }

            private DxfPolyline? ParsePolyline()
            {
                var poly = new DxfPolyline();
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(poly, pair, this)) continue;
                    switch (pair.Code) {
                        case 70:
                            int flags = ParseInt(pair);
                            poly.Flags = flags;
                            poly.IsClosed = (flags & 1) != 0;
                            poly.Is3D = (flags & 8) != 0;
                            break;
                        case 30:
                            poly.Elevation = ParseDouble(pair);
                            break;
                    }
                }

                // Polyface meshes (flag 64) and 3D polygon meshes (flag 16) are not curves; skip their sequence with a warning
                // instead of corrupting face-index records into (0, 0, 0) polyline vertices.
                bool isPolyfaceMesh = (poly.Flags & 64) != 0;
                bool isPolygonMesh = !isPolyfaceMesh && (poly.Flags & 16) != 0;
                bool skipSequence = isPolyfaceMesh || isPolygonMesh;

                bool closedSeq = false;
                int seenVertices = 0;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code != 0)
                        continue;
                    string tag = pair.StringValue.Trim();
                    if (string.Equals(tag, "SEQEND", StringComparison.OrdinalIgnoreCase)) {
                        SkipEntityBody();
                        closedSeq = true;
                        break;
                    }
                    if (!string.Equals(tag, "VERTEX", StringComparison.OrdinalIgnoreCase))
                        throw Abort(DxfStatus.InvalidFormat, "Expected VERTEX or SEQEND inside POLYLINE, got '" + tag + "' at " + reader.Location + ".");

                    if (++seenVertices > options.MaxVerticesPerEntity)
                        throw Abort(DxfStatus.LimitExceeded, "POLYLINE exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");

                    if (skipSequence) {
                        SkipEntityBody();
                        continue;
                    }

                    Vector3d v = new Vector3d(0.0, 0.0, poly.Elevation);
                    double bulge = 0.0;
                    int vFlags = 0;
                    while (TryReadPair(out DxfPair vp)) {
                        if (vp.Code == 0) { PushBack(vp); break; }
                        switch (vp.Code) {
                            case 10: v.x = ParseDouble(vp); break;
                            case 20: v.y = ParseDouble(vp); break;
                            case 30: v.z = ParseDouble(vp); break;
                            case 42: bulge = ParseDouble(vp); break;
                            case 70: vFlags = ParseInt(vp); break;
                        }
                    }

                    // Skip spline-frame control vertices (flag 16) that do not lie on the fitted curve.
                    if ((vFlags & 16) != 0 && (vFlags & 8) == 0)
                        continue;

                    if (!poly.Is3D)
                        v.z = poly.Elevation;
                    poly.Vertices.Add(v);
                    poly.Bulges.Add(bulge);
                }

                if (!closedSeq)
                    throw Abort(DxfStatus.InvalidFormat, "Unclosed POLYLINE missing SEQEND before end of stream.");

                if (skipSequence) {
                    IncrementSkipped(isPolyfaceMesh ? "POLYLINE (polyface mesh)" : "POLYLINE (polygon mesh)");
                    return null;
                }

                return poly;
            }

            private DxfArc ParseArc()
            {
                var arc = new DxfArc();
                Vector3d c = Vector3d.Zero;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(arc, pair, this)) continue;
                    switch (pair.Code) {
                        case 10: c.x = ParseDouble(pair); break;
                        case 20: c.y = ParseDouble(pair); break;
                        case 30: c.z = ParseDouble(pair); break;
                        case 40: arc.Radius = ParseDouble(pair); break;
                        case 50: arc.StartAngleDeg = ParseDouble(pair); break;
                        case 51: arc.EndAngleDeg = ParseDouble(pair); break;
                    }
                }
                arc.Center = c;
                return arc;
            }

            private DxfCircle ParseCircle()
            {
                var circle = new DxfCircle();
                Vector3d c = Vector3d.Zero;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(circle, pair, this)) continue;
                    switch (pair.Code) {
                        case 10: c.x = ParseDouble(pair); break;
                        case 20: c.y = ParseDouble(pair); break;
                        case 30: c.z = ParseDouble(pair); break;
                        case 40: circle.Radius = ParseDouble(pair); break;
                    }
                }
                circle.Center = c;
                return circle;
            }

            private DxfEllipse ParseEllipse()
            {
                var ellipse = new DxfEllipse();
                Vector3d c = Vector3d.Zero;
                Vector3d major = Vector3d.AxisX;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(ellipse, pair, this)) continue;
                    switch (pair.Code) {
                        case 10: c.x = ParseDouble(pair); break;
                        case 20: c.y = ParseDouble(pair); break;
                        case 30: c.z = ParseDouble(pair); break;
                        case 11: major.x = ParseDouble(pair); break;
                        case 21: major.y = ParseDouble(pair); break;
                        case 31: major.z = ParseDouble(pair); break;
                        case 40: ellipse.MinorToMajorRatio = ParseDouble(pair); break;
                        case 41: ellipse.StartParameter = ParseDouble(pair); break;
                        case 42: ellipse.EndParameter = ParseDouble(pair); break;
                    }
                }
                ellipse.Center = c;
                ellipse.MajorAxisEndpoint = major;
                return ellipse;
            }

            private DxfSpline ParseSpline()
            {
                var spline = new DxfSpline();
                bool hasPendingCtrl = false;
                Vector3d pendingCtrl = Vector3d.Zero;
                bool hasPendingFit = false;
                Vector3d pendingFit = Vector3d.Zero;

                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(spline, pair, this)) continue;
                    switch (pair.Code) {
                        case 70: spline.Flags = ParseInt(pair); break;
                        case 71: spline.Degree = ParseInt(pair); break;
                        case 72: ValidateHint(ParseInt(pair), "SPLINE knot count"); break;
                        case 73: ValidateHint(ParseInt(pair), "SPLINE control point count"); break;
                        case 74: ValidateHint(ParseInt(pair), "SPLINE fit point count"); break;
                        case 40:
                            if (spline.Knots.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "SPLINE knot count exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            spline.Knots.Add(ParseDouble(pair));
                            break;
                        case 41:
                            if (spline.Weights.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "SPLINE weight count exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            spline.Weights.Add(ParseDouble(pair));
                            break;
                        case 42: spline.KnotTolerance = ParseDouble(pair); break;
                        case 43: spline.ControlPointTolerance = ParseDouble(pair); break;
                        case 44: spline.FitTolerance = ParseDouble(pair); break;
                        case 10:
                            if (hasPendingCtrl) spline.ControlPoints.Add(pendingCtrl);
                            if (spline.ControlPoints.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "SPLINE control point count exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            pendingCtrl = new Vector3d(ParseDouble(pair), 0.0, 0.0);
                            hasPendingCtrl = true;
                            break;
                        case 20: {
                            double cy = ParseDouble(pair);
                            if (hasPendingCtrl) pendingCtrl.y = cy;
                            break;
                        }
                        case 30: {
                            double cz = ParseDouble(pair);
                            if (hasPendingCtrl) pendingCtrl.z = cz;
                            break;
                        }
                        case 11:
                            if (hasPendingFit) spline.FitPoints.Add(pendingFit);
                            if (spline.FitPoints.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "SPLINE fit point count exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            pendingFit = new Vector3d(ParseDouble(pair), 0.0, 0.0);
                            hasPendingFit = true;
                            break;
                        case 21: {
                            double fy = ParseDouble(pair);
                            if (hasPendingFit) pendingFit.y = fy;
                            break;
                        }
                        case 31: {
                            double fz = ParseDouble(pair);
                            if (hasPendingFit) pendingFit.z = fz;
                            break;
                        }
                    }
                }
                if (hasPendingCtrl) spline.ControlPoints.Add(pendingCtrl);
                if (hasPendingFit) spline.FitPoints.Add(pendingFit);
                return spline;
            }

            private void ValidateHint(int hint, string label)
            {
                if (hint < 0 || hint > options.MaxVerticesPerEntity)
                    throw Abort(DxfStatus.LimitExceeded, label + " hint (" + hint + ") exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
            }

            private Dxf3DFace Parse3DFace()
            {
                var face = new Dxf3DFace();
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero, v3 = Vector3d.Zero;
                bool hasV3 = false;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(face, pair, this)) continue;
                    switch (pair.Code) {
                        case 10: v0.x = ParseDouble(pair); break;
                        case 20: v0.y = ParseDouble(pair); break;
                        case 30: v0.z = ParseDouble(pair); break;
                        case 11: v1.x = ParseDouble(pair); break;
                        case 21: v1.y = ParseDouble(pair); break;
                        case 31: v1.z = ParseDouble(pair); break;
                        case 12: v2.x = ParseDouble(pair); break;
                        case 22: v2.y = ParseDouble(pair); break;
                        case 32: v2.z = ParseDouble(pair); break;
                        case 13: v3.x = ParseDouble(pair); hasV3 = true; break;
                        case 23: v3.y = ParseDouble(pair); hasV3 = true; break;
                        case 33: v3.z = ParseDouble(pair); hasV3 = true; break;
                        case 70: face.InvisibleEdgeFlags = ParseInt(pair); break;
                    }
                }
                if (!hasV3) v3 = v2;
                face.V0 = v0;
                face.V1 = v1;
                face.V2 = v2;
                face.V3 = v3;
                face.IsQuad = !(v3.x == v2.x && v3.y == v2.y && v3.z == v2.z);
                return face;
            }

            private DxfSolid ParseSolid()
            {
                var solid = new DxfSolid();
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero, v3 = Vector3d.Zero;
                bool hasV3 = false;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(solid, pair, this)) continue;
                    switch (pair.Code) {
                        case 10: v0.x = ParseDouble(pair); break;
                        case 20: v0.y = ParseDouble(pair); break;
                        case 30: v0.z = ParseDouble(pair); break;
                        case 11: v1.x = ParseDouble(pair); break;
                        case 21: v1.y = ParseDouble(pair); break;
                        case 31: v1.z = ParseDouble(pair); break;
                        case 12: v2.x = ParseDouble(pair); break;
                        case 22: v2.y = ParseDouble(pair); break;
                        case 32: v2.z = ParseDouble(pair); break;
                        case 13: v3.x = ParseDouble(pair); hasV3 = true; break;
                        case 23: v3.y = ParseDouble(pair); hasV3 = true; break;
                        case 33: v3.z = ParseDouble(pair); hasV3 = true; break;
                    }
                }
                if (!hasV3) v3 = v2;
                solid.V0 = v0;
                solid.V1 = v1;
                solid.V2 = v2;
                solid.V3 = v3;
                solid.IsQuad = !(v3.x == v2.x && v3.y == v2.y && v3.z == v2.z);
                return solid;
            }

            private DxfInsert ParseInsert()
            {
                var ins = new DxfInsert();
                Vector3d pos = Vector3d.Zero;
                Vector3d scale = Vector3d.One;
                while (TryReadPair(out DxfPair pair)) {
                    if (pair.Code == 0) { PushBack(pair); break; }
                    if (TryParseCommonEntityCode(ins, pair, this)) continue;
                    switch (pair.Code) {
                        case 2: ins.BlockName = pair.StringValue.Trim(); break;
                        case 10: pos.x = ParseDouble(pair); break;
                        case 20: pos.y = ParseDouble(pair); break;
                        case 30: pos.z = ParseDouble(pair); break;
                        case 41: scale.x = ParseDouble(pair); break;
                        case 42: scale.y = ParseDouble(pair); break;
                        case 43: scale.z = ParseDouble(pair); break;
                        case 44: ins.ColumnSpacing = ParseDouble(pair); break;
                        case 45: ins.RowSpacing = ParseDouble(pair); break;
                        case 50: ins.RotationDeg = ParseDouble(pair); break;
                        case 70: ins.ColumnCount = ParseInt(pair); break;
                        case 71: ins.RowCount = ParseInt(pair); break;
                    }
                }
                ins.Position = pos;
                ins.Scale = scale;
                if (ins.ColumnCount < 1) ins.ColumnCount = 1;
                if (ins.RowCount < 1) ins.RowCount = 1;
                if ((long)ins.ColumnCount * ins.RowCount > Math.Max(1, options.MaxEntities))
                    throw Abort(DxfStatus.LimitExceeded, "INSERT array count exceeds MaxEntities (" + options.MaxEntities + ").");
                return ins;
            }

            private void PushBack(in DxfPair pair)
            {
                hasPushback = true;
                pushPair = pair;
            }

            private bool TryReadPair(out DxfPair pair)
            {
                if (hasPushback) {
                    hasPushback = false;
                    pair = pushPair;
                    return true;
                }
                return reader.TryReadPair(out pair);
            }

            private int ParseInt(in DxfPair pair)
            {
                if (pair.Kind == PairValueKind.Int)
                    return pair.IntValue;
                if (pair.Kind == PairValueKind.String && CadInternalMath.TryParseStrictInt(pair.StringValue, out int val))
                    return val;
                throw Abort(DxfStatus.InvalidFormat, "Invalid DXF integer '" + pair.StringValue + "' at " + reader.Location + ".");
            }

            private double ParseDouble(in DxfPair pair)
            {
                if (pair.Kind == PairValueKind.Double) {
                    double dv = pair.DoubleValue;
                    if (CadInternalMath.IsFinite(dv))
                        return CadInternalMath.NormalizeZero(dv);
                    if (options.RejectNonFinite)
                        throw Abort(DxfStatus.NonFiniteValue, "Non-finite binary DXF numeric value at " + reader.Location + ".");
                    AddWarning("Accepted non-finite binary DXF value at " + reader.Location + ".");
                    return dv;
                }
                if (pair.Kind != PairValueKind.String)
                    throw Abort(DxfStatus.InvalidFormat, "Expected numeric value for DXF group code " + pair.Code + " at " + reader.Location + ".");

                CadNumberParseResult status = CadInternalMath.TryParseStrictDouble(pair.StringValue, out double val);
                if (status == CadNumberParseResult.Ok)
                    return val;
                if (status == CadNumberParseResult.NonFinite) {
                    if (options.RejectNonFinite)
                        throw Abort(DxfStatus.NonFiniteValue, "Non-finite DXF numeric value '" + pair.StringValue + "' at " + reader.Location + ".");
                    AddWarning("Accepted non-finite DXF value '" + pair.StringValue + "' at " + reader.Location + ".");
                    return val;
                }
                throw Abort(DxfStatus.InvalidFormat, "Invalid DXF numeric value '" + pair.StringValue + "' at " + reader.Location + ".");
            }

            private void AddWarning(string message)
            {
                if (warnings.Count < options.MaxWarnings)
                    warnings.Add(message);
            }
        }
    }
}
