#nullable enable

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Resource limits, cancellation, and format options for <see cref="StreamingMeshIO"/>.
    /// </summary>
    public sealed class StreamingIOOptions
    {
        /// <summary>Maximum number of input bytes allowed during a read (default 256 MiB).</summary>
        public long MaxFileBytes { get; set; } = 256L * 1024 * 1024;

        /// <summary>Maximum total number of vertices allowed across all meshes read (default 50,000,000).</summary>
        public int MaxVertices { get; set; } = 50_000_000;

        /// <summary>Maximum total number of triangles allowed across all meshes read (default 100,000,000).</summary>
        public int MaxTriangles { get; set; } = 100_000_000;

        /// <summary>Cancellation token checked during streaming I/O and mesh construction.</summary>
        public CancellationToken Cancel { get; set; } = default(CancellationToken);

        /// <summary>Format-specific read options forwarded to the underlying mesh reader.</summary>
        public ReadOptions ReadOptions { get; set; } = ReadOptions.Defaults;

        /// <summary>Format-specific write options (available when pairing read/write configuration).</summary>
        public WriteOptions WriteOptions { get; set; } = WriteOptions.Defaults;
    }

    /// <summary>
    /// Structured result and diagnostics returned by <see cref="StreamingMeshIO"/> read operations.
    /// </summary>
    public sealed class MeshReadDiagnostics
    {
        /// <summary>Underlying status code and message (<see cref="IOCode.Ok"/> on success).</summary>
        public IOReadResult Result { get; }

        /// <summary>Meshes produced by the read (empty on failure, cancellation, or limit exceedance).</summary>
        public IReadOnlyList<DMesh3> Meshes { get; }

        /// <summary>Non-fatal parser and builder warnings captured during the read (capped at <see cref="StreamingMeshIO.MaxWarnings"/>).</summary>
        public IReadOnlyList<string> Warnings { get; }

        /// <summary>True when the operation was cancelled via <see cref="StreamingIOOptions.Cancel"/>.</summary>
        public bool Cancelled { get; }

        /// <summary>True when <see cref="StreamingIOOptions.MaxFileBytes"/>, <see cref="StreamingIOOptions.MaxVertices"/>, or <see cref="StreamingIOOptions.MaxTriangles"/> was exceeded.</summary>
        public bool LimitExceeded { get; }

        /// <summary>Total unique bytes read from the input stream or file.</summary>
        public long BytesRead { get; }

        /// <summary>Human-readable error description, or <c>""</c> when <see cref="Ok"/> is true.</summary>
        public string Error { get; }

        /// <summary>True when the read succeeded without cancellation or limit exceedance.</summary>
        public bool Ok => Result.code == IOCode.Ok && !Cancelled && !LimitExceeded;

        internal MeshReadDiagnostics(
            IOReadResult result,
            IReadOnlyList<DMesh3> meshes,
            IReadOnlyList<string> warnings,
            bool cancelled,
            bool limitExceeded,
            long bytesRead,
            string error)
        {
            Result = result;
            Meshes = meshes;
            Warnings = warnings;
            Cancelled = cancelled;
            LimitExceeded = limitExceeded;
            BytesRead = bytesRead;
            Error = error;
        }
    }

    /// <summary>
    /// Stream-hygienic mesh I/O with non-closing bounded streams, vertex/triangle/byte caps,
    /// cancellation, and structured warning/error diagnostics across all supported formats.
    /// </summary>
    public static class StreamingMeshIO
    {
        /// <summary>Maximum number of warnings recorded per read so malformed inputs cannot exhaust memory.</summary>
        public const int MaxWarnings = 1000;

        /// <summary>
        /// Read all meshes from <paramref name="path"/> with bounded file size, vertex/triangle caps,
        /// cancellation, and structured diagnostics. Never throws on corrupt or truncated input.
        /// </summary>
        public static MeshReadDiagnostics ReadMeshesWithDiagnostics(string path, StreamingIOOptions? options = null)
        {
            if (path == null)
                throw new ArgumentNullException(nameof(path));
            if (string.IsNullOrWhiteSpace(path))
                throw new ArgumentException("File path must not be empty.", nameof(path));

            StreamingIOOptions effectiveOptions = ValidateOptions(options);
            if (effectiveOptions.Cancel.IsCancellationRequested)
                return CancelledDiagnostics(Array.Empty<string>(), 0);

            string rawExtension;
            try {
                rawExtension = Path.GetExtension(path);
            } catch (Exception e) {
                return FailureDiagnostics(
                    new IOReadResult(IOCode.InvalidFilenameError, "Invalid filename " + path + ": " + e.Message),
                    Array.Empty<string>(), false, false, 0);
            }

            if (string.IsNullOrEmpty(rawExtension) || rawExtension.Length < 2) {
                return FailureDiagnostics(
                    new IOReadResult(IOCode.InvalidFilenameError, "filename " + path + " does not contain valid extension"),
                    Array.Empty<string>(), false, false, 0);
            }

            string ext = rawExtension.Substring(1);
            if (!IsSupportedReadFormat(ext)) {
                return FailureDiagnostics(
                    new IOReadResult(IOCode.UnknownFormatError, "format " + ext + " is not supported"),
                    Array.Empty<string>(), false, false, 0);
            }

            string fullPath;
            long fileLength;
            try {
                fullPath = Path.GetFullPath(path);
                FileInfo fi = new FileInfo(fullPath);
                if (!fi.Exists) {
                    return FailureDiagnostics(
                        new IOReadResult(IOCode.FileAccessError, "Could not open file " + path + " for reading : file does not exist"),
                        Array.Empty<string>(), false, false, 0);
                }
                fileLength = fi.Length;
            } catch (Exception e) {
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileAccessError, "Could not open file " + path + " for reading : " + e.Message),
                    Array.Empty<string>(), false, false, 0);
            }

            if (fileLength > effectiveOptions.MaxFileBytes) {
                string msg = string.Format(
                    CultureInfo.InvariantCulture,
                    "File size ({0} bytes) exceeds MaxFileBytes ({1} bytes).",
                    fileLength,
                    effectiveOptions.MaxFileBytes);
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileParsingError, msg),
                    Array.Empty<string>(), false, true, 0);
            }

            FileStream fs;
            try {
                FileShare share = ext.Equals("g3mesh", StringComparison.OrdinalIgnoreCase) ? FileShare.None : FileShare.Read;
                fs = File.Open(fullPath, FileMode.Open, FileAccess.Read, share);
            } catch (Exception e) {
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileAccessError, "Could not open file " + path + " for reading : " + e.Message),
                    Array.Empty<string>(), false, false, 0);
            }

            using (fs) {
                string? sourceDir = Path.GetDirectoryName(fullPath);
                return ReadFromStreamCore(fs, ext, effectiveOptions, sourceDir);
            }
        }

        /// <summary>
        /// Read all meshes from <paramref name="stream"/> in format <paramref name="formatExtension"/>
        /// (with or without leading dot) while strictly leaving <paramref name="stream"/> open.
        /// </summary>
        public static MeshReadDiagnostics ReadMeshesWithDiagnostics(
            Stream stream,
            string formatExtension,
            StreamingIOOptions? options = null)
        {
            if (stream == null)
                throw new ArgumentNullException(nameof(stream));
            string ext = NormalizeExtension(formatExtension, nameof(formatExtension));
            StreamingIOOptions effectiveOptions = ValidateOptions(options);

            if (effectiveOptions.Cancel.IsCancellationRequested)
                return CancelledDiagnostics(Array.Empty<string>(), 0);

            if (!IsSupportedReadFormat(ext)) {
                return FailureDiagnostics(
                    new IOReadResult(IOCode.UnknownFormatError, "format " + ext + " is not supported"),
                    Array.Empty<string>(), false, false, 0);
            }

            if (!stream.CanRead) {
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileAccessError, "Stream is not readable."),
                    Array.Empty<string>(), false, false, 0);
            }

            return ReadFromStreamCore(stream, ext, effectiveOptions, sourceDir: null);
        }

        /// <summary>
        /// Read all meshes from <paramref name="path"/> and deterministically merge them into at most
        /// one mesh in <see cref="MeshReadDiagnostics.Meshes"/> with structured diagnostics.
        /// </summary>
        public static MeshReadDiagnostics ReadMergedMeshWithDiagnostics(string path, StreamingIOOptions? options = null)
        {
            StreamingIOOptions effectiveOptions = ValidateOptions(options);
            MeshReadDiagnostics diag = ReadMeshesWithDiagnostics(path, effectiveOptions);
            return MergeDiagnostics(diag, effectiveOptions.Cancel);
        }

        /// <summary>
        /// Read all meshes from <paramref name="stream"/> in format <paramref name="formatExtension"/>,
        /// deterministically merge them into at most one mesh, and strictly leave <paramref name="stream"/> open.
        /// </summary>
        public static MeshReadDiagnostics ReadMergedMeshWithDiagnostics(
            Stream stream,
            string formatExtension,
            StreamingIOOptions? options = null)
        {
            StreamingIOOptions effectiveOptions = ValidateOptions(options);
            MeshReadDiagnostics diag = ReadMeshesWithDiagnostics(stream, formatExtension, effectiveOptions);
            return MergeDiagnostics(diag, effectiveOptions.Cancel);
        }

        /// <summary>
        /// Write <paramref name="mesh"/> to <paramref name="stream"/> in format <paramref name="formatExtension"/>
        /// (such as <c>.obj</c>, <c>.stl</c>, <c>.off</c>, <c>.ply</c>, <c>.g3mesh</c>, <c>.3mf</c>, <c>.glb</c>,
        /// <c>.gltf</c>, or <c>.xyz</c>), strictly leaving <paramref name="stream"/> open.
        /// </summary>
        public static IOWriteResult WriteMeshToStream(
            Stream stream,
            string formatExtension,
            DMesh3 mesh,
            WriteOptions? options = null,
            CancellationToken cancel = default(CancellationToken))
        {
            if (stream == null)
                throw new ArgumentNullException(nameof(stream));
            string ext = NormalizeExtension(formatExtension, nameof(formatExtension));
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));

            if (cancel.IsCancellationRequested)
                return new IOWriteResult(IOCode.WriterError, "Write cancelled.");
            if (!stream.CanWrite)
                return new IOWriteResult(IOCode.WriterError, "Target stream is not writable.");

            WriteOptions effectiveOptions = options ?? WriteOptions.Defaults;
            Action<int, int>? callerProgress = effectiveOptions.ProgressFunc;
            if (cancel.CanBeCanceled) {
                effectiveOptions.ProgressFunc = (cur, total) => {
                    cancel.ThrowIfCancellationRequested();
                    if (callerProgress != null)
                        callerProgress(cur, total);
                };
            }

            string dummyFilename = "stream." + ext;
            var nonClosing = new NonClosingWriteStream(stream, cancel);
            var writer = new StandardMeshWriter();
            writer.OpenStreamF = (name) => {
                if (string.Equals(name, dummyFilename, StringComparison.Ordinal))
                    return nonClosing;
                return File.Open(name, FileMode.Create);
            };
            writer.CloseStreamF = (s) => {
                if (!ReferenceEquals(s, nonClosing)) {
                    s.Close();
                    s.Dispose();
                }
            };

            try {
                IOWriteResult res = writer.Write(dummyFilename, new List<WriteMesh> { new WriteMesh(mesh) }, effectiveOptions);
                if (nonClosing.Cancelled || cancel.IsCancellationRequested)
                    return new IOWriteResult(IOCode.WriterError, "Write cancelled.");
                return res;
            } catch (OperationCanceledException) {
                return new IOWriteResult(IOCode.WriterError, "Write cancelled.");
            } catch (Exception e) {
                if (nonClosing.Cancelled || cancel.IsCancellationRequested)
                    return new IOWriteResult(IOCode.WriterError, "Write cancelled.");
                return new IOWriteResult(IOCode.WriterError, "Write failed: " + e.Message);
            }
        }

        static StreamingIOOptions ValidateOptions(StreamingIOOptions? options)
        {
            if (options == null)
                return new StreamingIOOptions();
            if (options.MaxFileBytes < 0)
                throw new ArgumentOutOfRangeException(nameof(options), options.MaxFileBytes, "MaxFileBytes must be non-negative.");
            if (options.MaxVertices < 0)
                throw new ArgumentOutOfRangeException(nameof(options), options.MaxVertices, "MaxVertices must be non-negative.");
            if (options.MaxTriangles < 0)
                throw new ArgumentOutOfRangeException(nameof(options), options.MaxTriangles, "MaxTriangles must be non-negative.");
            return options;
        }

        static string NormalizeExtension(string formatExtension, string paramName)
        {
            if (formatExtension == null)
                throw new ArgumentNullException(paramName);
            if (string.IsNullOrWhiteSpace(formatExtension))
                throw new ArgumentException("Format extension must not be empty.", paramName);
            string ext = formatExtension.Trim();
            if (ext.StartsWith(".", StringComparison.Ordinal))
                ext = ext.Substring(1);
            return ext;
        }

        static bool IsSupportedReadFormat(string ext)
        {
            var reader = new StandardMeshReader(bIncludeDefaultReaders: true);
            return !string.IsNullOrEmpty(ext) && reader.SupportsFormat(ext);
        }

        static MeshReadDiagnostics ReadFromStreamCore(
            Stream stream,
            string ext,
            StreamingIOOptions options,
            string? sourceDir)
        {
            if (options.Cancel.IsCancellationRequested)
                return CancelledDiagnostics(Array.Empty<string>(), 0);

            if (stream.CanSeek) {
                long remainingLength;
                try {
                    remainingLength = stream.Length - stream.Position;
                } catch (Exception e) {
                    return FailureDiagnostics(
                        new IOReadResult(IOCode.FileAccessError, "Could not inspect stream length: " + e.Message),
                        Array.Empty<string>(), false, false, 0);
                }
                if (remainingLength > options.MaxFileBytes) {
                    string msg = string.Format(
                        CultureInfo.InvariantCulture,
                        "Stream size ({0} bytes) exceeds MaxFileBytes ({1} bytes).",
                        remainingLength,
                        options.MaxFileBytes);
                    return FailureDiagnostics(
                        new IOReadResult(IOCode.FileParsingError, msg),
                        Array.Empty<string>(), false, true, 0);
                }
            }

            var warnings = new List<string>();
            var boundedStream = new NonClosingBoundedStream(stream, options.MaxFileBytes, options.Cancel);
            var boundedBuilder = new BoundedDMesh3Builder(options.MaxVertices, options.MaxTriangles, options.Cancel);
            ReadOptions readOptions = options.ReadOptions ?? ReadOptions.Defaults;

            var meshReader = new StandardMeshReader(bIncludeDefaultReaders: false) {
                MeshBuilder = boundedBuilder
            };
            meshReader.warningEvent += (msg, _) => {
                if (!string.IsNullOrEmpty(msg) && warnings.Count < MaxWarnings)
                    warnings.Add(msg);
            };

            PathOBJFormatReader? pathObjReader = null;
            PathGLTFFormatReader? pathGltfReader = null;
            if (sourceDir != null && readOptions.ReadMaterials && ext.Equals("obj", StringComparison.OrdinalIgnoreCase)) {
                pathObjReader = new PathOBJFormatReader(sourceDir);
                meshReader.AddFormatHandler(pathObjReader);
            } else {
                meshReader.AddFormatHandler(new OBJFormatReader());
            }

            meshReader.AddFormatHandler(new STLFormatReader());
            meshReader.AddFormatHandler(new OFFFormatReader());
            meshReader.AddFormatHandler(new BinaryG3FormatReader());
            meshReader.AddFormatHandler(new PLYFormatReader());
            meshReader.AddFormatHandler(new XYZFormatReader());

            long threeMfMaxElements = Math.Max(50_000_000L, (long)options.MaxVertices + (long)options.MaxTriangles + 1024L);
            meshReader.AddFormatHandler(new BoundedThreeMFFormatReader(threeMfMaxElements));

            if (sourceDir != null && (ext.Equals("gltf", StringComparison.OrdinalIgnoreCase) || ext.Equals("glb", StringComparison.OrdinalIgnoreCase))) {
                pathGltfReader = new PathGLTFFormatReader(sourceDir, boundedStream, options.MaxFileBytes, options.Cancel);
                meshReader.AddFormatHandler(pathGltfReader);
            } else {
                meshReader.AddFormatHandler(new GLTFFormatReader());
            }

            IOReadResult readResult;
            try {
                if (ext.Equals("stl", StringComparison.OrdinalIgnoreCase) && !boundedStream.CanSeek) {
                    using (var buffered = new MemoryStream()) {
                        boundedStream.CopyTo(buffered);
                        buffered.Position = 0;
                        readResult = meshReader.Read(buffered, ext, readOptions);
                    }
                } else {
                    readResult = meshReader.Read(boundedStream, ext, readOptions);
                }
            } catch (OperationCanceledException) {
                long totalBytes = boundedStream.BytesRead + (pathGltfReader?.ExtraBytesRead ?? 0);
                return CancelledDiagnostics(warnings.AsReadOnly(), totalBytes);
            } catch (IOByteLimitException e) {
                long totalBytes = boundedStream.BytesRead + (pathGltfReader?.ExtraBytesRead ?? 0);
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileParsingError, e.Message),
                    warnings.AsReadOnly(), false, true, totalBytes);
            } catch (IOElementLimitException e) {
                long totalBytes = boundedStream.BytesRead + (pathGltfReader?.ExtraBytesRead ?? 0);
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileParsingError, e.Message),
                    warnings.AsReadOnly(), false, true, totalBytes);
            } catch (Exception e) {
                long totalBytes = boundedStream.BytesRead + (pathGltfReader?.ExtraBytesRead ?? 0);
                if (boundedStream.Cancelled || boundedBuilder.Cancelled || (pathGltfReader != null && pathGltfReader.Cancelled) || options.Cancel.IsCancellationRequested)
                    return CancelledDiagnostics(warnings.AsReadOnly(), totalBytes);
                if (boundedStream.ByteLimitExceeded || boundedBuilder.ElementLimitExceeded || (pathGltfReader != null && pathGltfReader.ByteLimitExceeded)) {
                    string limitMsg = boundedStream.LimitMessage
                        ?? boundedBuilder.LimitMessage
                        ?? pathGltfReader?.ErrorMessage
                        ?? "Configured I/O limit exceeded.";
                    return FailureDiagnostics(
                        new IOReadResult(IOCode.FileParsingError, limitMsg),
                        warnings.AsReadOnly(), false, true, totalBytes);
                }
                return FailureDiagnostics(
                    new IOReadResult(IOCode.GenericReaderError, "Unknown error : exception : " + e.Message),
                    warnings.AsReadOnly(), false, false, totalBytes);
            }

            long bytesRead = boundedStream.BytesRead + (pathGltfReader?.ExtraBytesRead ?? 0);

            if (boundedStream.Cancelled || boundedBuilder.Cancelled || (pathGltfReader != null && pathGltfReader.Cancelled) || options.Cancel.IsCancellationRequested)
                return CancelledDiagnostics(warnings.AsReadOnly(), bytesRead);

            if (boundedStream.ByteLimitExceeded || boundedBuilder.ElementLimitExceeded || (pathGltfReader != null && pathGltfReader.ByteLimitExceeded)) {
                string limitMsg = boundedStream.LimitMessage
                    ?? boundedBuilder.LimitMessage
                    ?? pathGltfReader?.ErrorMessage
                    ?? "Configured I/O limit exceeded.";
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileParsingError, limitMsg),
                    warnings.AsReadOnly(), false, true, bytesRead);
            }

            if (readResult.code != IOCode.Ok) {
                bool threeMfLimit = ext.Equals("3mf", StringComparison.OrdinalIgnoreCase)
                    && readResult.code == IOCode.FileParsingError
                    && readResult.message != null
                    && readResult.message.IndexOf("MaxElements", StringComparison.Ordinal) >= 0;
                return FailureDiagnostics(readResult, warnings.AsReadOnly(), false, threeMfLimit, bytesRead);
            }

            DMesh3[] meshes = boundedBuilder.Meshes.ToArray();
            return new MeshReadDiagnostics(
                readResult,
                Array.AsReadOnly(meshes),
                warnings.AsReadOnly(),
                cancelled: false,
                limitExceeded: false,
                bytesRead: bytesRead,
                error: string.Empty);
        }

        static MeshReadDiagnostics MergeDiagnostics(MeshReadDiagnostics diag, CancellationToken cancel)
        {
            if (cancel.IsCancellationRequested)
                return CancelledDiagnostics(diag.Warnings, diag.BytesRead);

            if (!diag.Ok || diag.Meshes.Count <= 1)
                return diag;

            DMesh3? merged = MergeDeterministic(diag.Meshes, cancel);
            if (merged == null || cancel.IsCancellationRequested)
                return CancelledDiagnostics(diag.Warnings, diag.BytesRead);

            return new MeshReadDiagnostics(
                diag.Result,
                Array.AsReadOnly(new[] { merged }),
                diag.Warnings,
                cancelled: false,
                limitExceeded: false,
                bytesRead: diag.BytesRead,
                error: diag.Error);
        }

        static DMesh3? MergeDeterministic(IReadOnlyList<DMesh3> parts, CancellationToken cancel)
        {
            bool normals = false, colors = false, uvs = false;
            for (int pi = 0; pi < parts.Count; ++pi) {
                DMesh3 part = parts[pi];
                normals |= part.HasVertexNormals;
                colors |= part.HasVertexColors;
                uvs |= part.HasVertexUVs;
            }

            DMesh3 merged = new DMesh3(normals, colors, uvs, true);
            int nextGroup = 0;
            for (int pi = 0; pi < parts.Count; ++pi) {
                if (cancel.IsCancellationRequested)
                    return null;
                DMesh3 part = parts[pi];
                var groups = new Dictionary<int, int>();
                int[] map = new int[part.MaxVertexID];
                int step = 0;
                foreach (int vid in part.VertexIndices()) {
                    if ((++step & 4095) == 0 && cancel.IsCancellationRequested)
                        return null;
                    map[vid] = merged.AppendVertex(part.GetVertexAll(vid));
                }
                foreach (int tid in part.TriangleIndices()) {
                    if ((++step & 4095) == 0 && cancel.IsCancellationRequested)
                        return null;
                    Index3i t = part.GetTriangle(tid);
                    int gid = part.HasTriangleGroups ? part.GetTriangleGroup(tid) : 0;
                    int newId = DMesh3.InvalidID;
                    if (gid >= 0 && !groups.TryGetValue(gid, out newId))
                        groups.Add(gid, newId = nextGroup++);
                    merged.AppendTriangle(new Index3i(map[t.a], map[t.b], map[t.c]), newId);
                }
            }
            return merged;
        }

        static MeshReadDiagnostics CancelledDiagnostics(IReadOnlyList<string> warnings, long bytesRead)
        {
            var res = new IOReadResult(IOCode.GenericReaderError, "Read cancelled.");
            return new MeshReadDiagnostics(
                res,
                Array.Empty<DMesh3>(),
                warnings,
                cancelled: true,
                limitExceeded: false,
                bytesRead: bytesRead,
                error: res.message);
        }

        static MeshReadDiagnostics FailureDiagnostics(
            IOReadResult result,
            IReadOnlyList<string> warnings,
            bool cancelled,
            bool limitExceeded,
            long bytesRead)
        {
            string error = result.message ?? string.Empty;
            return new MeshReadDiagnostics(
                result,
                Array.Empty<DMesh3>(),
                warnings,
                cancelled: cancelled,
                limitExceeded: limitExceeded,
                bytesRead: bytesRead,
                error: error);
        }

        sealed class IOByteLimitException : IOException
        {
            public IOByteLimitException(string message) : base(message) { }
        }

        sealed class IOElementLimitException : InvalidOperationException
        {
            public IOElementLimitException(string message) : base(message) { }
        }

        sealed class NonClosingBoundedStream : Stream
        {
            readonly Stream _inner;
            readonly long _maxFileBytes;
            readonly CancellationToken _cancel;
            readonly long _startPosition;
            readonly byte[] _oneByte = new byte[1];
            long _bytesRead;
            long _maxPosReached;
            long _rawBytesRead;

            public bool ByteLimitExceeded { get; private set; }
            public bool Cancelled { get; private set; }
            public string? LimitMessage { get; private set; }

            public long BytesRead => _inner.CanSeek ? _maxPosReached : _bytesRead;

            public NonClosingBoundedStream(Stream inner, long maxFileBytes, CancellationToken cancel)
            {
                _inner = inner;
                _maxFileBytes = maxFileBytes;
                _cancel = cancel;
                _startPosition = inner.CanSeek ? inner.Position : 0L;
            }

            public override bool CanRead => _inner.CanRead;
            public override bool CanSeek => _inner.CanSeek;
            public override bool CanWrite => false;

            public override long Length
            {
                get {
                    if (!_inner.CanSeek)
                        throw new NotSupportedException();
                    return _inner.Length - _startPosition;
                }
            }

            public override long Position
            {
                get {
                    if (!_inner.CanSeek)
                        throw new NotSupportedException();
                    return _inner.Position - _startPosition;
                }
                set {
                    if (!_inner.CanSeek)
                        throw new NotSupportedException();
                    CheckCancel();
                    _inner.Position = _startPosition + value;
                }
            }

            public override int Read(byte[] buffer, int offset, int count)
            {
                if (buffer == null)
                    throw new ArgumentNullException(nameof(buffer));
                if (offset < 0 || count < 0 || offset + count > buffer.Length)
                    throw new ArgumentOutOfRangeException();

                CheckCancel();
                if (count == 0)
                    return 0;

                if (_inner.CanSeek) {
                    long curOffset = _inner.Position - _startPosition;
                    if (curOffset < 0)
                        curOffset = 0;
                    long remaining = _maxFileBytes - curOffset;
                    if (remaining < 0) {
                        ThrowByteLimit(curOffset);
                    }
                    int toRead = remaining >= count ? count : (int)(remaining + 1L);
                    int n = _inner.Read(buffer, offset, toRead);
                    if (n > 0) {
                        long endOffset = _inner.Position - _startPosition;
                        if (endOffset > _maxPosReached)
                            _maxPosReached = endOffset;
                        _rawBytesRead += n;
                        if (_maxPosReached > _maxFileBytes)
                            ThrowByteLimit(_maxPosReached);
                        long rawCap = _maxFileBytes <= (long.MaxValue - 65536L) / 4L
                            ? Math.Max(_maxFileBytes * 4L, _maxFileBytes + 65536L)
                            : long.MaxValue;
                        if (_rawBytesRead > rawCap)
                            ThrowByteLimit(_rawBytesRead);
                    }
                    return n;
                } else {
                    long remaining = _maxFileBytes - _bytesRead;
                    if (remaining < 0)
                        ThrowByteLimit(_bytesRead);
                    int toRead = remaining >= count ? count : (int)(remaining + 1L);
                    int n = _inner.Read(buffer, offset, toRead);
                    if (n > 0) {
                        _bytesRead += n;
                        if (_bytesRead > _maxFileBytes)
                            ThrowByteLimit(_bytesRead);
                    }
                    return n;
                }
            }

            public override int ReadByte()
            {
                int n = Read(_oneByte, 0, 1);
                return n == 0 ? -1 : _oneByte[0];
            }

            public override long Seek(long offset, SeekOrigin origin)
            {
                if (!_inner.CanSeek)
                    throw new NotSupportedException();
                CheckCancel();
                long target;
                switch (origin) {
                    case SeekOrigin.Begin:
                        target = _inner.Seek(_startPosition + offset, SeekOrigin.Begin);
                        break;
                    case SeekOrigin.Current:
                        target = _inner.Seek(offset, SeekOrigin.Current);
                        break;
                    case SeekOrigin.End:
                        target = _inner.Seek(offset, SeekOrigin.End);
                        break;
                    default:
                        throw new ArgumentOutOfRangeException(nameof(origin));
                }
                return target - _startPosition;
            }

            public override void Flush() { }
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();

            public override void Close()
            {
                // Intentionally leave _inner open.
            }

            protected override void Dispose(bool disposing)
            {
                // Intentionally leave _inner open and undisposed.
            }

            void CheckCancel()
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }
            }

            void ThrowByteLimit(long observedBytes)
            {
                ByteLimitExceeded = true;
                LimitMessage = string.Format(
                    CultureInfo.InvariantCulture,
                    "Input stream exceeded MaxFileBytes ({0} bytes > {1} bytes).",
                    observedBytes,
                    _maxFileBytes);
                throw new IOByteLimitException(LimitMessage);
            }
        }

        sealed class NonClosingWriteStream : Stream
        {
            readonly Stream _inner;
            readonly CancellationToken _cancel;
            readonly byte[] _oneByte = new byte[1];

            public bool Cancelled { get; private set; }

            public NonClosingWriteStream(Stream inner, CancellationToken cancel)
            {
                _inner = inner;
                _cancel = cancel;
            }

            public override bool CanRead => false;
            public override bool CanSeek => _inner.CanSeek;
            public override bool CanWrite => _inner.CanWrite;
            public override long Length => _inner.Length;

            public override long Position
            {
                get => _inner.Position;
                set {
                    CheckCancel();
                    _inner.Position = value;
                }
            }

            public override void Flush()
            {
                CheckCancel();
                _inner.Flush();
            }

            public override int Read(byte[] buffer, int offset, int count) => throw new NotSupportedException();

            public override long Seek(long offset, SeekOrigin origin)
            {
                CheckCancel();
                return _inner.Seek(offset, origin);
            }

            public override void SetLength(long value)
            {
                CheckCancel();
                _inner.SetLength(value);
            }

            public override void Write(byte[] buffer, int offset, int count)
            {
                CheckCancel();
                _inner.Write(buffer, offset, count);
            }

            public override void WriteByte(byte value)
            {
                _oneByte[0] = value;
                Write(_oneByte, 0, 1);
            }

            public override void Close()
            {
                // Intentionally leave _inner open.
            }

            protected override void Dispose(bool disposing)
            {
                // Intentionally leave _inner open and undisposed.
            }

            void CheckCancel()
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }
            }
        }

        sealed class BoundedDMesh3Builder : DMesh3Builder, IMeshBuilder
        {
            readonly long _maxVertices;
            readonly long _maxTriangles;
            readonly CancellationToken _cancel;
            long _vertexCount;
            long _triangleCount;
            int _activeIndex = -1;

            public bool ElementLimitExceeded { get; private set; }
            public bool Cancelled { get; private set; }
            public string? LimitMessage { get; private set; }

            public BoundedDMesh3Builder(int maxVertices, int maxTriangles, CancellationToken cancel)
            {
                _maxVertices = maxVertices;
                _maxTriangles = maxTriangles;
                _cancel = cancel;
            }

            int IMeshBuilder.AppendNewMesh(bool bHaveVtxNormals, bool bHaveVtxColors, bool bHaveVtxUVs, bool bHaveFaceGroups)
            {
                CheckCancel();
                int idx = base.AppendNewMesh(bHaveVtxNormals, bHaveVtxColors, bHaveVtxUVs, bHaveFaceGroups);
                _activeIndex = idx;
                return idx;
            }

            int IMeshBuilder.AppendNewMesh(DMesh3 existingMesh)
            {
                CheckCancel();
                if (existingMesh != null) {
                    AddAndCheckVertices(existingMesh.VertexCount);
                    AddAndCheckTriangles(existingMesh.TriangleCount);
                }
                int idx = base.AppendNewMesh(existingMesh);
                _activeIndex = idx;
                return idx;
            }

            void IMeshBuilder.SetActiveMesh(int id)
            {
                base.SetActiveMesh(id);
                _activeIndex = id;
            }

            int IMeshBuilder.AppendVertex(double x, double y, double z)
            {
                CheckCancel();
                AddAndCheckVertices(1);
                return base.AppendVertex(x, y, z);
            }

            int IMeshBuilder.AppendVertex(NewVertexInfo info)
            {
                CheckCancel();
                AddAndCheckVertices(1);
                return base.AppendVertex(info);
            }

            int IMeshBuilder.AppendTriangle(int i, int j, int k)
            {
                return AppendTriangleChecked(i, j, k, -1);
            }

            int IMeshBuilder.AppendTriangle(int i, int j, int k, int g)
            {
                return AppendTriangleChecked(i, j, k, g);
            }

            int AppendTriangleChecked(int i, int j, int k, int g)
            {
                CheckCancel();
                AddAndCheckTriangles(1);
                int vBefore = (_activeIndex >= 0 && _activeIndex < Meshes.Count) ? Meshes[_activeIndex].VertexCount : 0;
                int tid = base.AppendTriangle(i, j, k, g);
                int vAfter = (_activeIndex >= 0 && _activeIndex < Meshes.Count) ? Meshes[_activeIndex].VertexCount : 0;
                if (vAfter > vBefore)
                    AddAndCheckVertices(vAfter - vBefore);
                return tid;
            }

            void CheckCancel()
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }
            }

            void AddAndCheckVertices(long delta)
            {
                _vertexCount += delta;
                if (_vertexCount > _maxVertices) {
                    ElementLimitExceeded = true;
                    LimitMessage = string.Format(
                        CultureInfo.InvariantCulture,
                        "Mesh vertex count ({0}) exceeded MaxVertices ({1}).",
                        _vertexCount,
                        _maxVertices);
                    throw new IOElementLimitException(LimitMessage);
                }
            }

            void AddAndCheckTriangles(long delta)
            {
                _triangleCount += delta;
                if (_triangleCount > _maxTriangles) {
                    ElementLimitExceeded = true;
                    LimitMessage = string.Format(
                        CultureInfo.InvariantCulture,
                        "Mesh triangle count ({0}) exceeded MaxTriangles ({1}).",
                        _triangleCount,
                        _maxTriangles);
                    throw new IOElementLimitException(LimitMessage);
                }
            }
        }

        sealed class PathOBJFormatReader : MeshFormatReader
        {
            readonly string _dir;

            public PathOBJFormatReader(string dir)
            {
                _dir = dir;
            }

            public List<string> SupportedExtensions => new List<string> { "obj" };

            public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                throw new NotSupportedException();
            }

            public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                var reader = new OBJReader();
                if (options.ReadMaterials && !string.IsNullOrEmpty(_dir))
                    reader.MTLFileSearchPaths.Add(_dir);
                reader.warningEvent += messages;
                return reader.Read(new StreamReader(stream), options, builder);
            }
        }

        sealed class BoundedThreeMFFormatReader : MeshFormatReader
        {
            readonly long _maxElements;

            public BoundedThreeMFFormatReader(long maxElements)
            {
                _maxElements = maxElements;
            }

            public List<string> SupportedExtensions => new List<string> { "3mf" };

            public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                throw new NotSupportedException();
            }

            public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                var reader = new ThreeMFReader { MaxElements = _maxElements };
                reader.warningEvent += messages;
                return reader.Read(stream, options, builder);
            }
        }

        sealed class PathGLTFFormatReader : MeshFormatReader
        {
            readonly string _dir;
            readonly NonClosingBoundedStream _primaryStream;
            readonly long _maxTotalBytes;
            readonly CancellationToken _cancel;

            public long ExtraBytesRead { get; private set; }
            public bool ByteLimitExceeded { get; private set; }
            public bool Cancelled { get; private set; }
            public string? ErrorMessage { get; private set; }

            public PathGLTFFormatReader(
                string dir,
                NonClosingBoundedStream primaryStream,
                long maxTotalBytes,
                CancellationToken cancel)
            {
                _dir = dir;
                _primaryStream = primaryStream;
                _maxTotalBytes = maxTotalBytes;
                _cancel = cancel;
            }

            public List<string> SupportedExtensions => new List<string> { "gltf", "glb" };

            public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                throw new NotSupportedException();
            }

            public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                var reader = new GLTFReader { ResolveUri = ResolveRelative };
                reader.warningEvent += messages;
                return reader.Read(stream, options ?? ReadOptions.Defaults, builder);
            }

            byte[] ResolveRelative(string uri)
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }
                if (Path.IsPathRooted(uri) || uri.IndexOf(':') >= 0)
                    throw new IOException("only relative buffer paths are supported: " + uri);
                string root = _dir.EndsWith(Path.DirectorySeparatorChar.ToString(), StringComparison.Ordinal)
                    ? _dir
                    : _dir + Path.DirectorySeparatorChar;
                string path = Path.GetFullPath(Path.Combine(root, uri));
                StringComparison cmp = Path.DirectorySeparatorChar == '\\'
                    ? StringComparison.OrdinalIgnoreCase
                    : StringComparison.Ordinal;
                if (!path.StartsWith(root, cmp))
                    throw new IOException("buffer paths outside the directory of the glTF file are not read: " + uri);

                FileInfo fi = new FileInfo(path);
                long remaining = _maxTotalBytes - (_primaryStream.BytesRead + ExtraBytesRead);
                if (fi.Exists && fi.Length > remaining) {
                    ByteLimitExceeded = true;
                    ErrorMessage = string.Format(
                        CultureInfo.InvariantCulture,
                        "glTF external buffer '{0}' ({1} bytes) exceeds remaining MaxFileBytes budget ({2} bytes).",
                        uri,
                        fi.Length,
                        remaining);
                    throw new IOByteLimitException(ErrorMessage);
                }

                byte[] data = File.ReadAllBytes(path);
                if (data.Length > remaining) {
                    ByteLimitExceeded = true;
                    ErrorMessage = string.Format(
                        CultureInfo.InvariantCulture,
                        "glTF external buffer '{0}' ({1} bytes) exceeds remaining MaxFileBytes budget ({2} bytes).",
                        uri,
                        data.Length,
                        remaining);
                    throw new IOByteLimitException(ErrorMessage);
                }
                ExtraBytesRead += data.Length;
                return data;
            }
        }
    }
}
