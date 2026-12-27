// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Threading;

namespace g3
{
    /// <summary>Outcome status of reading or writing an ASCII DXF document.</summary>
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
        /// <summary>The input carries the <c>AutoCAD Binary DXF</c> signature, which is not supported.</summary>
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

        /// <summary>When true (default), reject <c>NaN</c>, <c>Infinity</c>, and overflowing numeric tokens.</summary>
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
    /// Clean-room ASCII DXF reader implemented from the published Autodesk DXF group-code specification.
    /// Supports <c>HEADER</c>, <c>TABLES/LAYER</c>, <c>BLOCKS</c>, and <c>ENTITIES</c> with strict resource caps,
    /// cooperative cancellation, and leave-open <see cref="Stream"/> overloads.
    /// </summary>
    public static class DxfReader
    {
        private static readonly byte[] BinaryMagic = Encoding.ASCII.GetBytes("AutoCAD Binary DXF\r\n\x1a\0");

        /// <summary>Reads an ASCII DXF file from <paramref name="path"/>.</summary>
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
                return DxfReadResult.Fail(DxfStatus.BinaryDxfUnsupported, "Binary DXF files are not supported.");

            try {
                using (var reader = new StringReader(dxfText))
                    return new Parser(reader, opts, cancellationToken).Parse();
            } catch (OperationCanceledException) {
                return DxfReadResult.Fail(DxfStatus.Cancelled, "DXF reading was cancelled.");
            } catch (CadLimitExceededException ex) {
                return DxfReadResult.Fail(DxfStatus.LimitExceeded, ex.Message);
            }
        }

        /// <summary>Reads an ASCII DXF document from <paramref name="stream"/> without closing or disposing it.</summary>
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
                if (IsBinaryHeader(prefix, prefixRead))
                    return DxfReadResult.Fail(DxfStatus.BinaryDxfUnsupported, "Binary DXF files are not supported.");

                using (var prefixed = new PrefixStream(prefix, prefixRead, limited))
                using (var reader = new StreamReader(prefixed, Encoding.UTF8, true, 4096, leaveOpen: true)) {
                    return new Parser(reader, opts, cancellationToken).Parse();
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

        private sealed class Parser
        {
            private readonly TextReader reader;
            private readonly DxfReadOptions options;
            private readonly CancellationToken cancellationToken;
            private readonly DxfDocument doc = new DxfDocument();
            private readonly List<string> warnings = new List<string>();
            private readonly Dictionary<string, int> skippedEntityCounts = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
            private int lineNumber;
            private int entityCount;
            private bool hasPushback;
            private int pushCode;
            private string pushValue = string.Empty;

            public Parser(TextReader reader, DxfReadOptions options, CancellationToken cancellationToken)
            {
                this.reader = reader;
                this.options = options;
                this.cancellationToken = cancellationToken;
            }

            public DxfReadResult Parse()
            {
                try {
                    bool sawEof = false;
                    bool sawAnyPair = false;
                    while (TryReadPair(out int code, out string value)) {
                        sawAnyPair = true;
                        if (code != 0)
                            throw Abort(DxfStatus.InvalidFormat, "Expected group code 0 at top level (got " + code + ") at line " + lineNumber + ".");

                        string tag = value.Trim();
                        if (string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase)) {
                            sawEof = true;
                            break;
                        }
                        if (string.Equals(tag, "SECTION", StringComparison.OrdinalIgnoreCase)) {
                            ParseSection();
                        } else {
                            throw Abort(DxfStatus.InvalidFormat, "Unexpected top-level tag '" + tag + "' at line " + lineNumber + ".");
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
                if (!TryReadPair(out int nameCode, out string nameVal) || nameCode != 2)
                    throw Abort(DxfStatus.InvalidFormat, "Expected section name (group code 2) after SECTION at line " + lineNumber + ".");

                string sectionName = nameVal.Trim();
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
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) {
                        string tag = value.Trim();
                        if (string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase))
                            return;
                        if (string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase))
                            throw Abort(DxfStatus.InvalidFormat, "Unclosed SECTION before EOF at line " + lineNumber + ".");
                    }
                }
                throw Abort(DxfStatus.InvalidFormat, "Unclosed SECTION before end of stream.");
            }

            private void ParseHeaderSection()
            {
                string? currentVar = null;
                Vector3d extMin = Vector3d.Zero;
                bool hasExtMin = false;
                Vector3d extMax = Vector3d.Zero;
                bool hasExtMax = false;

                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) {
                        string tag = value.Trim();
                        if (string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase)) {
                            if (hasExtMin) doc.Header.ExtMin = extMin;
                            if (hasExtMax) doc.Header.ExtMax = extMax;
                            return;
                        }
                        throw Abort(DxfStatus.InvalidFormat, "Unexpected tag '" + tag + "' in HEADER at line " + lineNumber + ".");
                    }

                    if (code == 9) {
                        currentVar = value.Trim();
                        continue;
                    }
                    if (currentVar == null)
                        continue;

                    if (string.Equals(currentVar, "$ACADVER", StringComparison.OrdinalIgnoreCase) && code == 1) {
                        doc.Header.AcadVersion = value.Trim();
                    } else if (string.Equals(currentVar, "$INSUNITS", StringComparison.OrdinalIgnoreCase) && code == 70) {
                        doc.Header.InsUnits = ParseInt(value);
                    } else if (string.Equals(currentVar, "$EXTMIN", StringComparison.OrdinalIgnoreCase)) {
                        if (code == 10) { extMin.x = ParseDouble(value); hasExtMin = true; }
                        else if (code == 20) { extMin.y = ParseDouble(value); hasExtMin = true; }
                        else if (code == 30) { extMin.z = ParseDouble(value); hasExtMin = true; }
                    } else if (string.Equals(currentVar, "$EXTMAX", StringComparison.OrdinalIgnoreCase)) {
                        if (code == 10) { extMax.x = ParseDouble(value); hasExtMax = true; }
                        else if (code == 20) { extMax.y = ParseDouble(value); hasExtMax = true; }
                        else if (code == 30) { extMax.z = ParseDouble(value); hasExtMax = true; }
                    }
                }
                throw Abort(DxfStatus.InvalidFormat, "Unclosed HEADER section before end of stream.");
            }

            private void ParseTablesSection()
            {
                while (TryReadPair(out int code, out string value)) {
                    if (code != 0)
                        continue;
                    string tag = value.Trim();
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
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) {
                        PushBack(code, value);
                        break;
                    }
                    if (code == 2)
                        tableName = value.Trim();
                }

                bool isLayer = string.Equals(tableName, "LAYER", StringComparison.OrdinalIgnoreCase);
                while (TryReadPair(out int code, out string value)) {
                    if (code != 0)
                        continue;
                    string tag = value.Trim();
                    if (string.Equals(tag, "ENDTAB", StringComparison.OrdinalIgnoreCase))
                        return;
                    if (string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase) ||
                        string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase)) {
                        throw Abort(DxfStatus.InvalidFormat, "Unclosed TABLE '" + tableName + "' at line " + lineNumber + ".");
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

                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) {
                        PushBack(code, value);
                        break;
                    }
                    switch (code) {
                        case 2: name = value.Trim(); break;
                        case 6: lineType = value.Trim(); break;
                        case 62:
                            int raw = ParseInt(value);
                            if (raw == int.MinValue)
                                throw Abort(DxfStatus.InvalidFormat, "Invalid DXF layer color index (int.MinValue) at line " + lineNumber + ".");
                            if (raw < 0) { isOff = true; color = -raw; }
                            else { isOff = false; color = raw; }
                            break;
                        case 70: flags = ParseInt(value); break;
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
                while (TryReadPair(out int code, out string value)) {
                    if (code != 0)
                        continue;
                    string tag = value.Trim();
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

                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) {
                        PushBack(code, value);
                        break;
                    }
                    switch (code) {
                        case 2: name = value.Trim(); break;
                        case 10: basePoint.x = ParseDouble(value); break;
                        case 20: basePoint.y = ParseDouble(value); break;
                        case 30: basePoint.z = ParseDouble(value); break;
                    }
                }

                if (name.Length == 0)
                    throw Abort(DxfStatus.InvalidFormat, "BLOCK missing name (group code 2) at line " + lineNumber + ".");

                var block = new DxfBlock(name) { BasePoint = basePoint };
                bool closed = false;
                while (TryReadPair(out int code, out string value)) {
                    if (code != 0)
                        continue;
                    string tag = value.Trim();
                    if (string.Equals(tag, "ENDBLK", StringComparison.OrdinalIgnoreCase)) {
                        SkipEntityBody();
                        closed = true;
                        break;
                    }
                    if (string.Equals(tag, "BLOCK", StringComparison.OrdinalIgnoreCase))
                        throw Abort(DxfStatus.InvalidFormat, "Nested BLOCK definition inside '" + name + "' at line " + lineNumber + ".");
                    if (string.Equals(tag, "ENDSEC", StringComparison.OrdinalIgnoreCase) ||
                        string.Equals(tag, "EOF", StringComparison.OrdinalIgnoreCase)) {
                        throw Abort(DxfStatus.InvalidFormat, "Unclosed BLOCK '" + name + "' at line " + lineNumber + ".");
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
                while (TryReadPair(out int code, out string value)) {
                    if (code != 0)
                        continue;
                    string tag = value.Trim();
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

                if (skippedEntityCounts.TryGetValue(entityType, out int c))
                    skippedEntityCounts[entityType] = c + 1;
                else
                    skippedEntityCounts[entityType] = 1;
                SkipEntityBody();
                return null;
            }

            private void SkipEntityBody()
            {
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) {
                        PushBack(code, value);
                        return;
                    }
                }
            }

            private static bool TryParseCommonEntityCode(DxfEntity entity, int code, string value, Parser parser)
            {
                switch (code) {
                    case 5: entity.Handle = value.Trim(); return true;
                    case 6: entity.LineType = value.Trim(); return true;
                    case 8: entity.Layer = value.Trim(); return true;
                    case 62: entity.ColorIndex = parser.ParseInt(value); return true;
                    case 210: { var e = entity.Extrusion; e.x = parser.ParseDouble(value); entity.Extrusion = e; return true; }
                    case 220: { var e = entity.Extrusion; e.y = parser.ParseDouble(value); entity.Extrusion = e; return true; }
                    case 230: { var e = entity.Extrusion; e.z = parser.ParseDouble(value); entity.Extrusion = e; return true; }
                    default: return false;
                }
            }

            private DxfLine ParseLine()
            {
                var line = new DxfLine();
                Vector3d s = Vector3d.Zero;
                Vector3d e = Vector3d.Zero;
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(line, code, value, this)) continue;
                    switch (code) {
                        case 10: s.x = ParseDouble(value); break;
                        case 20: s.y = ParseDouble(value); break;
                        case 30: s.z = ParseDouble(value); break;
                        case 11: e.x = ParseDouble(value); break;
                        case 21: e.y = ParseDouble(value); break;
                        case 31: e.z = ParseDouble(value); break;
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

                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(poly, code, value, this)) continue;
                    switch (code) {
                        case 90:
                            int hint = ParseInt(value);
                            if (hint < 0 || hint > options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "LWPOLYLINE vertex count hint (" + hint + ") exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            break;
                        case 70:
                            poly.IsClosed = (ParseInt(value) & 1) != 0;
                            break;
                        case 38:
                            poly.Elevation = ParseDouble(value);
                            break;
                        case 10:
                            if (hasVertex) poly.Vertices.Add(cur);
                            if (poly.Vertices.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "LWPOLYLINE exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            cur = default;
                            cur.Position.x = ParseDouble(value);
                            hasVertex = true;
                            break;
                        case 20:
                            if (!hasVertex)
                                throw Abort(DxfStatus.InvalidFormat, "LWPOLYLINE group code 20 before 10 at line " + lineNumber + ".");
                            cur.Position.y = ParseDouble(value);
                            break;
                        case 40:
                            if (hasVertex) cur.StartWidth = ParseDouble(value);
                            break;
                        case 41:
                            if (hasVertex) cur.EndWidth = ParseDouble(value);
                            break;
                        case 42:
                            if (!hasVertex)
                                throw Abort(DxfStatus.InvalidFormat, "LWPOLYLINE group code 42 before 10 at line " + lineNumber + ".");
                            cur.Bulge = ParseDouble(value);
                            break;
                    }
                }
                if (hasVertex) poly.Vertices.Add(cur);
                return poly;
            }

            private DxfPolyline ParsePolyline()
            {
                var poly = new DxfPolyline();
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(poly, code, value, this)) continue;
                    switch (code) {
                        case 70:
                            int flags = ParseInt(value);
                            poly.Flags = flags;
                            poly.IsClosed = (flags & 1) != 0;
                            poly.Is3D = (flags & 8) != 0;
                            break;
                        case 30:
                            poly.Elevation = ParseDouble(value);
                            break;
                    }
                }

                bool closedSeq = false;
                int seenVertices = 0;
                while (TryReadPair(out int code, out string value)) {
                    if (code != 0)
                        continue;
                    string tag = value.Trim();
                    if (string.Equals(tag, "SEQEND", StringComparison.OrdinalIgnoreCase)) {
                        SkipEntityBody();
                        closedSeq = true;
                        break;
                    }
                    if (!string.Equals(tag, "VERTEX", StringComparison.OrdinalIgnoreCase))
                        throw Abort(DxfStatus.InvalidFormat, "Expected VERTEX or SEQEND inside POLYLINE, got '" + tag + "' at line " + lineNumber + ".");

                    if (++seenVertices > options.MaxVerticesPerEntity)
                        throw Abort(DxfStatus.LimitExceeded, "POLYLINE exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");

                    Vector3d v = new Vector3d(0.0, 0.0, poly.Elevation);
                    double bulge = 0.0;
                    int vFlags = 0;
                    while (TryReadPair(out int vc, out string vv)) {
                        if (vc == 0) { PushBack(vc, vv); break; }
                        switch (vc) {
                            case 10: v.x = ParseDouble(vv); break;
                            case 20: v.y = ParseDouble(vv); break;
                            case 30: v.z = ParseDouble(vv); break;
                            case 42: bulge = ParseDouble(vv); break;
                            case 70: vFlags = ParseInt(vv); break;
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

                return poly;
            }

            private DxfArc ParseArc()
            {
                var arc = new DxfArc();
                Vector3d c = Vector3d.Zero;
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(arc, code, value, this)) continue;
                    switch (code) {
                        case 10: c.x = ParseDouble(value); break;
                        case 20: c.y = ParseDouble(value); break;
                        case 30: c.z = ParseDouble(value); break;
                        case 40: arc.Radius = ParseDouble(value); break;
                        case 50: arc.StartAngleDeg = ParseDouble(value); break;
                        case 51: arc.EndAngleDeg = ParseDouble(value); break;
                    }
                }
                arc.Center = c;
                return arc;
            }

            private DxfCircle ParseCircle()
            {
                var circle = new DxfCircle();
                Vector3d c = Vector3d.Zero;
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(circle, code, value, this)) continue;
                    switch (code) {
                        case 10: c.x = ParseDouble(value); break;
                        case 20: c.y = ParseDouble(value); break;
                        case 30: c.z = ParseDouble(value); break;
                        case 40: circle.Radius = ParseDouble(value); break;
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
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(ellipse, code, value, this)) continue;
                    switch (code) {
                        case 10: c.x = ParseDouble(value); break;
                        case 20: c.y = ParseDouble(value); break;
                        case 30: c.z = ParseDouble(value); break;
                        case 11: major.x = ParseDouble(value); break;
                        case 21: major.y = ParseDouble(value); break;
                        case 31: major.z = ParseDouble(value); break;
                        case 40: ellipse.MinorToMajorRatio = ParseDouble(value); break;
                        case 41: ellipse.StartParameter = ParseDouble(value); break;
                        case 42: ellipse.EndParameter = ParseDouble(value); break;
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

                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(spline, code, value, this)) continue;
                    switch (code) {
                        case 70: spline.Flags = ParseInt(value); break;
                        case 71: spline.Degree = ParseInt(value); break;
                        case 72: ValidateHint(ParseInt(value), "SPLINE knot count"); break;
                        case 73: ValidateHint(ParseInt(value), "SPLINE control point count"); break;
                        case 74: ValidateHint(ParseInt(value), "SPLINE fit point count"); break;
                        case 40:
                            if (spline.Knots.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "SPLINE knot count exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            spline.Knots.Add(ParseDouble(value));
                            break;
                        case 41:
                            if (spline.Weights.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "SPLINE weight count exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            spline.Weights.Add(ParseDouble(value));
                            break;
                        case 42: spline.KnotTolerance = ParseDouble(value); break;
                        case 43: spline.ControlPointTolerance = ParseDouble(value); break;
                        case 44: spline.FitTolerance = ParseDouble(value); break;
                        case 10:
                            if (hasPendingCtrl) spline.ControlPoints.Add(pendingCtrl);
                            if (spline.ControlPoints.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "SPLINE control point count exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            pendingCtrl = new Vector3d(ParseDouble(value), 0.0, 0.0);
                            hasPendingCtrl = true;
                            break;
                        case 20:
                            if (hasPendingCtrl) pendingCtrl.y = ParseDouble(value);
                            break;
                        case 30:
                            if (hasPendingCtrl) pendingCtrl.z = ParseDouble(value);
                            break;
                        case 11:
                            if (hasPendingFit) spline.FitPoints.Add(pendingFit);
                            if (spline.FitPoints.Count >= options.MaxVerticesPerEntity)
                                throw Abort(DxfStatus.LimitExceeded, "SPLINE fit point count exceeds MaxVerticesPerEntity (" + options.MaxVerticesPerEntity + ").");
                            pendingFit = new Vector3d(ParseDouble(value), 0.0, 0.0);
                            hasPendingFit = true;
                            break;
                        case 21:
                            if (hasPendingFit) pendingFit.y = ParseDouble(value);
                            break;
                        case 31:
                            if (hasPendingFit) pendingFit.z = ParseDouble(value);
                            break;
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
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(face, code, value, this)) continue;
                    switch (code) {
                        case 10: v0.x = ParseDouble(value); break;
                        case 20: v0.y = ParseDouble(value); break;
                        case 30: v0.z = ParseDouble(value); break;
                        case 11: v1.x = ParseDouble(value); break;
                        case 21: v1.y = ParseDouble(value); break;
                        case 31: v1.z = ParseDouble(value); break;
                        case 12: v2.x = ParseDouble(value); break;
                        case 22: v2.y = ParseDouble(value); break;
                        case 32: v2.z = ParseDouble(value); break;
                        case 13: v3.x = ParseDouble(value); hasV3 = true; break;
                        case 23: v3.y = ParseDouble(value); hasV3 = true; break;
                        case 33: v3.z = ParseDouble(value); hasV3 = true; break;
                        case 70: face.InvisibleEdgeFlags = ParseInt(value); break;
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
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(solid, code, value, this)) continue;
                    switch (code) {
                        case 10: v0.x = ParseDouble(value); break;
                        case 20: v0.y = ParseDouble(value); break;
                        case 30: v0.z = ParseDouble(value); break;
                        case 11: v1.x = ParseDouble(value); break;
                        case 21: v1.y = ParseDouble(value); break;
                        case 31: v1.z = ParseDouble(value); break;
                        case 12: v2.x = ParseDouble(value); break;
                        case 22: v2.y = ParseDouble(value); break;
                        case 32: v2.z = ParseDouble(value); break;
                        case 13: v3.x = ParseDouble(value); hasV3 = true; break;
                        case 23: v3.y = ParseDouble(value); hasV3 = true; break;
                        case 33: v3.z = ParseDouble(value); hasV3 = true; break;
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
                while (TryReadPair(out int code, out string value)) {
                    if (code == 0) { PushBack(code, value); break; }
                    if (TryParseCommonEntityCode(ins, code, value, this)) continue;
                    switch (code) {
                        case 2: ins.BlockName = value.Trim(); break;
                        case 10: pos.x = ParseDouble(value); break;
                        case 20: pos.y = ParseDouble(value); break;
                        case 30: pos.z = ParseDouble(value); break;
                        case 41: scale.x = ParseDouble(value); break;
                        case 42: scale.y = ParseDouble(value); break;
                        case 43: scale.z = ParseDouble(value); break;
                        case 44: ins.ColumnSpacing = ParseDouble(value); break;
                        case 45: ins.RowSpacing = ParseDouble(value); break;
                        case 50: ins.RotationDeg = ParseDouble(value); break;
                        case 70: ins.ColumnCount = ParseInt(value); break;
                        case 71: ins.RowCount = ParseInt(value); break;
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

            private void PushBack(int code, string value)
            {
                hasPushback = true;
                pushCode = code;
                pushValue = value;
            }

            private bool TryReadPair(out int code, out string value)
            {
                if (hasPushback) {
                    hasPushback = false;
                    code = pushCode;
                    value = pushValue;
                    return true;
                }

                while (true) {
                    cancellationToken.ThrowIfCancellationRequested();
                    string? codeLine = reader.ReadLine();
                    if (codeLine == null) {
                        code = 0;
                        value = string.Empty;
                        return false;
                    }
                    ++lineNumber;

                    if (!CadInternalMath.TryParseStrictInt(codeLine, out int parsedCode))
                        throw Abort(DxfStatus.InvalidFormat, "Invalid DXF group code '" + codeLine + "' at line " + lineNumber + ".");

                    string? valLine = reader.ReadLine();
                    if (valLine == null)
                        throw Abort(DxfStatus.InvalidFormat, "Truncated DXF group pair (missing value for code " + parsedCode + ") at line " + lineNumber + ".");
                    ++lineNumber;

                    // Group code 999 denotes comment lines anywhere in the file.
                    if (parsedCode == 999)
                        continue;

                    code = parsedCode;
                    value = valLine;
                    return true;
                }
            }

            private int ParseInt(string raw)
            {
                if (!CadInternalMath.TryParseStrictInt(raw, out int val))
                    throw Abort(DxfStatus.InvalidFormat, "Invalid DXF integer '" + raw + "' at line " + lineNumber + ".");
                return val;
            }

            private double ParseDouble(string raw)
            {
                CadNumberParseResult status = CadInternalMath.TryParseStrictDouble(raw, out double val);
                if (status == CadNumberParseResult.Ok)
                    return val;
                if (status == CadNumberParseResult.NonFinite) {
                    if (options.RejectNonFinite)
                        throw Abort(DxfStatus.NonFiniteValue, "Non-finite DXF numeric value '" + raw + "' at line " + lineNumber + ".");
                    AddWarning("Accepted non-finite DXF value '" + raw + "' at line " + lineNumber + ".");
                    return val;
                }
                throw Abort(DxfStatus.InvalidFormat, "Invalid DXF numeric value '" + raw + "' at line " + lineNumber + ".");
            }

            private void AddWarning(string message)
            {
                if (warnings.Count < options.MaxWarnings)
                    warnings.Add(message);
            }

            private static ParseAbortException Abort(DxfStatus status, string message) => new ParseAbortException(status, message);
        }
    }
}
