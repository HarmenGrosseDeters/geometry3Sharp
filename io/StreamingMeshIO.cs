#nullable enable

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Text;
using System.Threading;
using System.Xml;

namespace g3
{
    /// <summary>
    /// Resource limits, cancellation, and format options for <see cref="StreamingMeshIO"/>.
    /// </summary>
    public sealed class StreamingIOOptions
    {
        /// <summary>
        /// Maximum number of compressed/raw input bytes allowed during a read (default 256 MiB).
        /// For path reads of <c>.gltf</c> and <c>.obj</c> (with <see cref="g3.ReadOptions.ReadMaterials"/>),
        /// external <c>.bin</c> buffers and <c>.mtl</c> libraries also count against this budget.
        /// </summary>
        public long MaxFileBytes { get; set; } = 256L * 1024 * 1024;

        /// <summary>
        /// Maximum total decompressed bytes allowed across ZIP-based formats such as <c>.3mf</c> (default 256 MiB).
        /// </summary>
        public long MaxDecompressedBytes { get; set; } = 256L * 1024 * 1024;

        /// <summary>Maximum total number of vertices allowed across all meshes read (default 50,000,000).</summary>
        public int MaxVertices { get; set; } = 50_000_000;

        /// <summary>
        /// Maximum total number of triangles allowed across all meshes read (default 100,000,000).
        /// Counts declared triangles in pre-flight headers/containers and appended triangle attempts in the builder.
        /// </summary>
        public int MaxTriangles { get; set; } = 100_000_000;

        /// <summary>Cancellation token checked during streaming I/O, pre-flight validation, and mesh construction.</summary>
        public CancellationToken Cancel { get; set; } = default(CancellationToken);

        /// <summary>Format-specific read options forwarded to the underlying mesh reader.</summary>
        public ReadOptions ReadOptions { get; set; } = ReadOptions.Defaults;

        /// <summary>Format-specific write options used by <see cref="StreamingMeshIO.WriteMeshToStream(Stream, string, DMesh3, StreamingIOOptions)"/>.</summary>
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

        /// <summary>
        /// True when <see cref="StreamingIOOptions.MaxFileBytes"/>, <see cref="StreamingIOOptions.MaxDecompressedBytes"/>,
        /// <see cref="StreamingIOOptions.MaxVertices"/>, or <see cref="StreamingIOOptions.MaxTriangles"/> was exceeded.
        /// </summary>
        public bool LimitExceeded { get; }

        /// <summary>
        /// Total unique bytes read from the primary input stream or file, plus every external resource fetch
        /// (such as glTF <c>.bin</c> buffers or OBJ <c>mtllib</c> material files) charged against <see cref="StreamingIOOptions.MaxFileBytes"/>.
        /// </summary>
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
    /// Stream-hygienic mesh I/O with non-closing bounded streams, pre-flight and builder-stage
    /// vertex/triangle/byte/decompression caps, cancellation, and structured warning/error diagnostics
    /// across all supported formats (<c>.obj</c>, <c>.stl</c>, <c>.off</c>, <c>.ply</c>, <c>.g3mesh</c>,
    /// <c>.3mf</c>, <c>.glb</c>, <c>.gltf</c>, and <c>.xyz</c>).
    /// </summary>
    public static class StreamingMeshIO
    {
        /// <summary>Maximum number of warnings recorded per read so malformed inputs cannot exhaust memory.</summary>
        public const int MaxWarnings = 1000;

        static readonly HashSet<string> SupportedFormats = new HashSet<string>(StringComparer.OrdinalIgnoreCase) {
            "obj", "stl", "off", "g3mesh", "ply", "xyz", "3mf", "gltf", "glb"
        };

        /// <summary>
        /// Read all meshes from <paramref name="path"/> with bounded file size, pre-flight header/archive checks,
        /// vertex/triangle caps, cancellation, and structured diagnostics. Never throws on corrupt or truncated input.
        /// Relative external references (glTF <c>.bin</c> and OBJ <c>mtllib</c>) are restricted to the file's directory
        /// and charged against <see cref="StreamingIOOptions.MaxFileBytes"/>; symbolic links inside that directory are not resolved.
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
            FileStream fs;
            try {
                fullPath = Path.GetFullPath(path);
                FileShare share = ext.Equals("g3mesh", StringComparison.OrdinalIgnoreCase) ? FileShare.None : FileShare.Read;
                fs = File.Open(fullPath, FileMode.Open, FileAccess.Read, share);
            } catch (Exception e) {
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileAccessError, "Could not open file " + path + " for reading : " + e.Message),
                    Array.Empty<string>(), false, false, 0);
            }

            using (fs) {
                long fileLength;
                try {
                    fileLength = fs.Length;
                } catch (Exception e) {
                    return FailureDiagnostics(
                        new IOReadResult(IOCode.FileAccessError, "Could not inspect file " + path + " : " + e.Message),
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

                string? sourceDir = Path.GetDirectoryName(fullPath);
                return ReadFromStreamCore(fs, ext, effectiveOptions, sourceDir);
            }
        }

        /// <summary>
        /// Read all meshes from <paramref name="stream"/> in format <paramref name="formatExtension"/>
        /// (with or without a single leading dot) while strictly leaving <paramref name="stream"/> open.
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
        /// Write <paramref name="mesh"/> to <paramref name="stream"/> using <see cref="StreamingIOOptions.WriteOptions"/>
        /// and <see cref="StreamingIOOptions.Cancel"/>, strictly leaving <paramref name="stream"/> open.
        /// </summary>
        public static IOWriteResult WriteMeshToStream(
            Stream stream,
            string formatExtension,
            DMesh3 mesh,
            StreamingIOOptions options)
        {
            if (options == null)
                throw new ArgumentNullException(nameof(options));
            ValidateOptions(options);
            return WriteMeshToStream(stream, formatExtension, mesh, options.WriteOptions, options.Cancel);
        }

        /// <summary>
        /// Write <paramref name="mesh"/> to <paramref name="stream"/> in format <paramref name="formatExtension"/>
        /// (such as <c>.obj</c>, <c>.stl</c>, <c>.off</c>, <c>.ply</c>, <c>.g3mesh</c>, <c>.3mf</c>, <c>.glb</c>,
        /// <c>.gltf</c>, or <c>.xyz</c>), strictly leaving <paramref name="stream"/> open.
        /// Secondary file output (such as <see cref="WriteOptions.bWriteMaterials"/>) is refused with <see cref="IOCode.WriterError"/>.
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

            if (!IsSupportedReadFormat(ext))
                return new IOWriteResult(IOCode.UnknownFormatError, "format ." + ext + " is not supported");
            if (cancel.IsCancellationRequested)
                return new IOWriteResult(IOCode.WriterError, "Write cancelled.");
            if (!stream.CanWrite)
                return new IOWriteResult(IOCode.WriterError, "Target stream is not writable.");

            WriteOptions effectiveOptions = options ?? WriteOptions.Defaults;
            if (effectiveOptions.bWriteMaterials) {
                return new IOWriteResult(
                    IOCode.WriterError,
                    "WriteMeshToStream cannot write external material files (WriteOptions.bWriteMaterials is not supported when writing to a stream).");
            }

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
            bool secondaryRefused = false;
            var writer = new StandardMeshWriter();
            writer.OpenStreamF = (name) => {
                if (string.Equals(name, dummyFilename, StringComparison.Ordinal))
                    return nonClosing;
                secondaryRefused = true;
                return null!;
            };
            writer.CloseStreamF = (s) => {
                // Intentionally never close or dispose caller streams.
            };

            try {
                IOWriteResult res = writer.Write(dummyFilename, new List<WriteMesh> { new WriteMesh(mesh) }, effectiveOptions);
                if (nonClosing.Cancelled || cancel.IsCancellationRequested)
                    return new IOWriteResult(IOCode.WriterError, "Write cancelled.");
                if (secondaryRefused)
                    return new IOWriteResult(IOCode.WriterError, "WriteMeshToStream does not permit writing secondary files.");
                return res;
            } catch (OperationCanceledException) when (nonClosing.Cancelled || cancel.IsCancellationRequested) {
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
            if (options.MaxDecompressedBytes < 0)
                throw new ArgumentOutOfRangeException(nameof(options), options.MaxDecompressedBytes, "MaxDecompressedBytes must be non-negative.");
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
            if (ext.Length == 0 ||
                ext.IndexOf('.') >= 0 ||
                ext.IndexOf('/') >= 0 ||
                ext.IndexOf('\\') >= 0 ||
                ext.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0) {
                throw new ArgumentException("Format extension contains invalid characters: " + formatExtension, paramName);
            }
            return ext;
        }

        static bool IsSupportedReadFormat(string ext)
        {
            return !string.IsNullOrEmpty(ext) && SupportedFormats.Contains(ext);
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

            BoundedFormatReaderBase? activeBoundedReader = null;
            if (ext.Equals("obj", StringComparison.OrdinalIgnoreCase)) {
                var r = new PathOBJFormatReader(sourceDir, boundedStream, options.MaxFileBytes, options.Cancel);
                activeBoundedReader = r;
                meshReader.AddFormatHandler(r);
            } else if (ext.Equals("stl", StringComparison.OrdinalIgnoreCase)) {
                var r = new BoundedSTLFormatReader(options.MaxTriangles, options.Cancel);
                activeBoundedReader = r;
                meshReader.AddFormatHandler(r);
            } else if (ext.Equals("off", StringComparison.OrdinalIgnoreCase)) {
                var r = new BoundedOFFFormatReader(options.MaxVertices, options.MaxTriangles, options.Cancel);
                activeBoundedReader = r;
                meshReader.AddFormatHandler(r);
            } else if (ext.Equals("ply", StringComparison.OrdinalIgnoreCase)) {
                var r = new BoundedPLYFormatReader(options.MaxVertices, options.MaxTriangles, options.Cancel);
                activeBoundedReader = r;
                meshReader.AddFormatHandler(r);
            } else if (ext.Equals("3mf", StringComparison.OrdinalIgnoreCase)) {
                var r = new BoundedThreeMFFormatReader(options.MaxDecompressedBytes, options.MaxVertices, options.MaxTriangles, options.Cancel);
                activeBoundedReader = r;
                meshReader.AddFormatHandler(r);
            } else if (ext.Equals("gltf", StringComparison.OrdinalIgnoreCase) || ext.Equals("glb", StringComparison.OrdinalIgnoreCase)) {
                var r = new BoundedGLTFFormatReader(sourceDir, boundedStream, options.MaxFileBytes, options.MaxVertices, options.MaxTriangles, options.Cancel);
                activeBoundedReader = r;
                meshReader.AddFormatHandler(r);
            } else {
                meshReader.AddFormatHandler(new BinaryG3FormatReader());
                meshReader.AddFormatHandler(new XYZFormatReader());
            }

            IOReadResult readResult;
            try {
                readResult = meshReader.Read(boundedStream, ext, readOptions);
            } catch (OperationCanceledException) when (
                boundedStream.Cancelled ||
                boundedBuilder.Cancelled ||
                (activeBoundedReader != null && activeBoundedReader.Cancelled) ||
                options.Cancel.IsCancellationRequested) {
                long totalBytes = boundedStream.BytesRead + (activeBoundedReader?.ExtraBytesRead ?? 0);
                return CancelledDiagnostics(warnings.AsReadOnly(), totalBytes);
            } catch (IOByteLimitException e) {
                long totalBytes = boundedStream.BytesRead + (activeBoundedReader?.ExtraBytesRead ?? 0);
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileParsingError, e.Message),
                    warnings.AsReadOnly(), false, true, totalBytes);
            } catch (IOElementLimitException e) {
                long totalBytes = boundedStream.BytesRead + (activeBoundedReader?.ExtraBytesRead ?? 0);
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileParsingError, e.Message),
                    warnings.AsReadOnly(), false, true, totalBytes);
            } catch (Exception e) {
                long totalBytes = boundedStream.BytesRead + (activeBoundedReader?.ExtraBytesRead ?? 0);
                if (boundedStream.Cancelled || boundedBuilder.Cancelled || (activeBoundedReader != null && activeBoundedReader.Cancelled) || options.Cancel.IsCancellationRequested)
                    return CancelledDiagnostics(warnings.AsReadOnly(), totalBytes);
                if (boundedStream.ByteLimitExceeded || boundedBuilder.ElementLimitExceeded || (activeBoundedReader != null && activeBoundedReader.LimitExceeded)) {
                    string limitMsg = boundedStream.LimitMessage
                        ?? boundedBuilder.LimitMessage
                        ?? activeBoundedReader?.LimitMessage
                        ?? "Configured I/O limit exceeded.";
                    return FailureDiagnostics(
                        new IOReadResult(IOCode.FileParsingError, limitMsg),
                        warnings.AsReadOnly(), false, true, totalBytes);
                }
                return FailureDiagnostics(
                    new IOReadResult(IOCode.GenericReaderError, "Unknown error : exception : " + e.Message),
                    warnings.AsReadOnly(), false, false, totalBytes);
            }

            long bytesRead = boundedStream.BytesRead + (activeBoundedReader?.ExtraBytesRead ?? 0);

            if (boundedStream.Cancelled || boundedBuilder.Cancelled || (activeBoundedReader != null && activeBoundedReader.Cancelled) || options.Cancel.IsCancellationRequested)
                return CancelledDiagnostics(warnings.AsReadOnly(), bytesRead);

            if (boundedStream.ByteLimitExceeded || boundedBuilder.ElementLimitExceeded || (activeBoundedReader != null && activeBoundedReader.LimitExceeded)) {
                string limitMsg = boundedStream.LimitMessage
                    ?? boundedBuilder.LimitMessage
                    ?? activeBoundedReader?.LimitMessage
                    ?? "Configured I/O limit exceeded.";
                return FailureDiagnostics(
                    new IOReadResult(IOCode.FileParsingError, limitMsg),
                    warnings.AsReadOnly(), false, true, bytesRead);
            }

            if (readResult.code != IOCode.Ok)
                return FailureDiagnostics(readResult, warnings.AsReadOnly(), false, false, bytesRead);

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

        abstract class BoundedFormatReaderBase : MeshFormatReader
        {
            public long ExtraBytesRead { get; protected set; }
            public bool LimitExceeded { get; protected set; }
            public bool Cancelled { get; protected set; }
            public string? LimitMessage { get; protected set; }

            public abstract List<string> SupportedExtensions { get; }

            public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                throw new NotSupportedException();
            }

            public abstract IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages);
        }

        /// <summary>
        /// Non-closing bounded stream wrapper. Enforces <c>MaxFileBytes</c> on reads and caps cumulative
        /// re-reads on seekable streams at <c>max(4 * MaxFileBytes, MaxFileBytes + 65536)</c> bytes to guard
        /// against pathological seek loops (formats such as STL seek once after header sniffing).
        /// </summary>
        internal sealed class NonClosingBoundedStream : Stream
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
                    if (value < 0)
                        throw new ArgumentOutOfRangeException(nameof(value), value, "Stream position cannot be negative.");
                    CheckCancel();
                    _inner.Position = _startPosition + value;
                }
            }

            public override int Read(byte[] buffer, int offset, int count)
            {
                if (buffer == null)
                    throw new ArgumentNullException(nameof(buffer));
                if (offset < 0)
                    throw new ArgumentOutOfRangeException(nameof(offset));
                if (count < 0)
                    throw new ArgumentOutOfRangeException(nameof(count));
                if (count > buffer.Length - offset)
                    throw new ArgumentException("Offset and length were out of bounds for the array.");

                CheckCancel();
                if (count == 0)
                    return 0;

                if (_inner.CanSeek) {
                    long curOffset = _inner.Position - _startPosition;
                    if (curOffset < 0)
                        curOffset = 0;
                    long remaining = _maxFileBytes - curOffset;
                    if (remaining < 0)
                        ThrowByteLimit(curOffset);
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
                            ThrowRawReadLimit(_rawBytesRead, rawCap);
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
                        if (offset < 0)
                            throw new IOException("Attempted to seek before the beginning of the stream.");
                        target = _inner.Seek(_startPosition + offset, SeekOrigin.Begin);
                        break;
                    case SeekOrigin.Current: {
                        long cur = _inner.Position - _startPosition;
                        if (cur + offset < 0)
                            throw new IOException("Attempted to seek before the beginning of the stream.");
                        target = _inner.Seek(offset, SeekOrigin.Current);
                        break;
                    }
                    case SeekOrigin.End: {
                        long len = _inner.Length - _startPosition;
                        if (len + offset < 0)
                            throw new IOException("Attempted to seek before the beginning of the stream.");
                        target = _inner.Seek(_startPosition + len + offset, SeekOrigin.Begin);
                        break;
                    }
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

            void ThrowRawReadLimit(long observedRawBytes, long rawCap)
            {
                ByteLimitExceeded = true;
                LimitMessage = string.Format(
                    CultureInfo.InvariantCulture,
                    "Input stream re-read bytes ({0}) exceeded seekable read limit ({1} bytes).",
                    observedRawBytes,
                    rawCap);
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

        /// <summary>
        /// Replays an already-read prefix byte array followed seamlessly by the remaining bytes of an inner stream.
        /// Used for non-seekable header inspection without buffering the entire stream.
        /// </summary>
        sealed class PrefixReplayStream : Stream
        {
            readonly byte[] _prefix;
            readonly int _prefixLength;
            readonly Stream _rest;
            int _prefixPos;

            public PrefixReplayStream(byte[] prefix, int prefixLength, Stream rest)
            {
                _prefix = prefix;
                _prefixLength = prefixLength;
                _rest = rest;
            }

            public override bool CanRead => true;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => throw new NotSupportedException();
            public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }

            public override int Read(byte[] buffer, int offset, int count)
            {
                if (_prefixPos < _prefixLength) {
                    int take = Math.Min(count, _prefixLength - _prefixPos);
                    Buffer.BlockCopy(_prefix, _prefixPos, buffer, offset, take);
                    _prefixPos += take;
                    return take;
                }
                return _rest.Read(buffer, offset, count);
            }

            public override void Flush() { }
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();

            protected override void Dispose(bool disposing)
            {
                // Do not dispose _rest (managed by caller / NonClosingBoundedStream).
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
                        "Attempted triangle count ({0}) exceeded MaxTriangles ({1}).",
                        _triangleCount,
                        _maxTriangles);
                    throw new IOElementLimitException(LimitMessage);
                }
            }
        }

        sealed class PathOBJFormatReader : BoundedFormatReaderBase
        {
            readonly string? _dir;
            readonly NonClosingBoundedStream _primaryStream;
            readonly long _maxTotalBytes;
            readonly CancellationToken _cancel;

            public PathOBJFormatReader(
                string? dir,
                NonClosingBoundedStream primaryStream,
                long maxTotalBytes,
                CancellationToken cancel)
            {
                _dir = dir;
                _primaryStream = primaryStream;
                _maxTotalBytes = maxTotalBytes;
                _cancel = cancel;
            }

            public override List<string> SupportedExtensions => new List<string> { "obj" };

            public override IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                Stream readStream = stream;
                MemoryStream? bufferedCopy = null;
                if (options.ReadMaterials && !string.IsNullOrEmpty(_dir)) {
                    if (!stream.CanSeek) {
                        bufferedCopy = CopyBoundedToMemory(stream, _cancel);
                        readStream = bufferedCopy;
                    }
                    IOReadResult preCheck = ValidateAndChargeMaterials(readStream);
                    if (preCheck.code != IOCode.Ok) {
                        bufferedCopy?.Dispose();
                        return preCheck;
                    }
                }

                try {
                    var reader = new OBJReader();
                    if (options.ReadMaterials && !string.IsNullOrEmpty(_dir))
                        reader.MTLFileSearchPaths.Add(_dir);
                    reader.warningEvent += messages;
                    return reader.Read(new StreamReader(readStream), options, builder);
                } finally {
                    bufferedCopy?.Dispose();
                }
            }

            IOReadResult ValidateAndChargeMaterials(Stream stream)
            {
                long startPos = stream.Position;
                using (var sr = new StreamReader(stream, Encoding.UTF8, detectEncodingFromByteOrderMarks: true, bufferSize: 4096, leaveOpen: true)) {
                    string? line;
                    while ((line = ReadContinuedObjLine(sr)) != null) {
                        if (_cancel.IsCancellationRequested) {
                            Cancelled = true;
                            throw new OperationCanceledException(_cancel);
                        }

                        string trimmed = line.TrimStart();
                        if (trimmed.Length == 0 || trimmed[0] == '#')
                            continue;

                        string[] tokens = trimmed.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                        if (tokens.Length < 2 || !string.Equals(tokens[0], "mtllib", StringComparison.Ordinal))
                            continue;

                        string afterKeyword = trimmed.Substring(tokens[0].Length).Trim();
                        string? singleFull = ResolveMtlPath(afterKeyword, out bool singleRefused);
                        if (singleRefused) {
                            return new IOReadResult(
                                IOCode.FileAccessError,
                                "OBJ mtllib path outside the directory of the OBJ file is not allowed: " + afterKeyword);
                        }

                        if (singleFull != null && File.Exists(singleFull)) {
                            ChargeMaterialFile(singleFull, afterKeyword);
                        } else if (tokens.Length > 2) {
                            for (int k = tokens.Length - 1; k >= 1; --k) {
                                string tok = tokens[k];
                                string? tokFull = ResolveMtlPath(tok, out bool tokRefused);
                                if (tokRefused) {
                                    return new IOReadResult(
                                        IOCode.FileAccessError,
                                        "OBJ mtllib path outside the directory of the OBJ file is not allowed: " + tok);
                                }
                                if (tokFull != null && File.Exists(tokFull))
                                    ChargeMaterialFile(tokFull, tok);
                            }
                        }
                    }
                }

                stream.Position = startPos;
                return IOReadResult.Ok;
            }

            string? ReadContinuedObjLine(StreamReader sr)
            {
                string? line = sr.ReadLine();
                if (line == null)
                    return null;
                while (line.EndsWith("\\", StringComparison.Ordinal)) {
                    if (_cancel.IsCancellationRequested) {
                        Cancelled = true;
                        throw new OperationCanceledException(_cancel);
                    }
                    string? next = sr.ReadLine();
                    if (next == null)
                        break;
                    line = line.Substring(0, line.Length - 1) + next;
                }
                return line;
            }

            string? ResolveMtlPath(string mtlPath, out bool refused)
            {
                refused = false;
                if (string.IsNullOrEmpty(mtlPath) || mtlPath.IndexOf('\0') >= 0 || Path.IsPathRooted(mtlPath)) {
                    refused = true;
                    return null;
                }
                try {
                    string sRoot = Path.GetFullPath(_dir!);
                    if (!sRoot.EndsWith(Path.DirectorySeparatorChar.ToString(), StringComparison.Ordinal))
                        sRoot += Path.DirectorySeparatorChar;
                    string sFull = Path.GetFullPath(Path.Combine(sRoot, mtlPath));
                    StringComparison cmp = Path.DirectorySeparatorChar == '\\'
                        ? StringComparison.OrdinalIgnoreCase
                        : StringComparison.Ordinal;
                    if (!sFull.StartsWith(sRoot, cmp)) {
                        refused = true;
                        return null;
                    }
                    return sFull;
                } catch (Exception) {
                    refused = true;
                    return null;
                }
            }

            void ChargeMaterialFile(string fullMtlPath, string displayName)
            {
                long remaining = _maxTotalBytes - (_primaryStream.BytesRead + ExtraBytesRead);
                if (remaining < 0)
                    remaining = 0;

                using (FileStream fs = File.Open(fullMtlPath, FileMode.Open, FileAccess.Read, FileShare.Read)) {
                    if (fs.Length > remaining) {
                        LimitExceeded = true;
                        LimitMessage = string.Format(
                            CultureInfo.InvariantCulture,
                            "OBJ material library '{0}' ({1} bytes) exceeds remaining MaxFileBytes budget ({2} bytes).",
                            displayName,
                            fs.Length,
                            remaining);
                        throw new IOByteLimitException(LimitMessage);
                    }

                    var boundedMtl = new NonClosingBoundedStream(fs, remaining, _cancel);
                    try {
                        byte[] buf = new byte[16384];
                        while (boundedMtl.Read(buf, 0, buf.Length) > 0) { }
                    } catch (OperationCanceledException) {
                        Cancelled = true;
                        throw;
                    } catch (IOByteLimitException e) {
                        LimitExceeded = true;
                        LimitMessage = e.Message;
                        throw;
                    }
                    ExtraBytesRead += boundedMtl.BytesRead;
                }
            }
        }

        sealed class BoundedSTLFormatReader : BoundedFormatReaderBase
        {
            readonly int _maxTriangles;
            readonly CancellationToken _cancel;

            public BoundedSTLFormatReader(int maxTriangles, CancellationToken cancel)
            {
                _maxTriangles = maxTriangles;
                _cancel = cancel;
            }

            public override List<string> SupportedExtensions => new List<string> { "stl" };

            public override IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }

                if (!stream.CanSeek) {
                    byte[] headBuf = new byte[500];
                    int headLen = ReadUpTo(stream, headBuf, headBuf.Length, _cancel);
                    bool headBinary = IsBinaryPrefix(headBuf, headLen);
                    if (headBinary && headLen >= 84 && headBuf[83] < 0x80) {
                        uint triCount = (uint)(headBuf[80] | (headBuf[81] << 8) | (headBuf[82] << 16) | (headBuf[83] << 24));
                        if (triCount > (uint)_maxTriangles)
                            ThrowTriLimit(triCount);
                    }

                    using (var buffered = new MemoryStream()) {
                        buffered.Write(headBuf, 0, headLen);
                        CopyToWithCancel(stream, buffered, _cancel);
                        buffered.Position = 0;
                        var cancelStream = new NonClosingBoundedStream(buffered, long.MaxValue, _cancel);
                        try {
                            return ReadSeekableStl(cancelStream, builder, options, messages);
                        } finally {
                            if (cancelStream.Cancelled)
                                Cancelled = true;
                        }
                    }
                }

                return ReadSeekableStl(stream, builder, options, messages);
            }

            IOReadResult ReadSeekableStl(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                long startPos = stream.Position;
                bool isBinary = Util.IsBinaryStream(stream, 500);
                if (!isBinary && stream.Length - startPos >= 84) {
                    stream.Position = startPos + 80;
                    byte[] countBytes = new byte[4];
                    if (ReadExactOrLess(stream, countBytes, 4) == 4) {
                        uint triCount = (uint)(countBytes[0] | (countBytes[1] << 8) | (countBytes[2] << 16) | (countBytes[3] << 24));
                        if (stream.Length - startPos == 84L + 50L * triCount)
                            isBinary = true;
                    }
                }

                if (isBinary) {
                    if (stream.Length - startPos >= 84) {
                        stream.Position = startPos + 80;
                        byte[] countBytes = new byte[4];
                        if (ReadExactOrLess(stream, countBytes, 4) == 4) {
                            uint triCount = (uint)(countBytes[0] | (countBytes[1] << 8) | (countBytes[2] << 16) | (countBytes[3] << 24));
                            // Negative int32 counts (> int.MaxValue) exceed any valid int MaxTriangles too, unless they're meant to fail as negative header.
                            if (countBytes[3] < 0x80 && triCount > (uint)_maxTriangles)
                                ThrowTriLimit(triCount);
                        }
                    }
                } else {
                    stream.Position = startPos;
                    long facets = 0;
                    long vertexLines = 0;
                    using (var sr = new StreamReader(stream, Encoding.UTF8, detectEncodingFromByteOrderMarks: true, bufferSize: 4096, leaveOpen: true)) {
                        string? line;
                        while ((line = sr.ReadLine()) != null) {
                            if (_cancel.IsCancellationRequested) {
                                Cancelled = true;
                                throw new OperationCanceledException(_cancel);
                            }
                            string trimmed = line.TrimStart();
                            if (trimmed.Length == 0)
                                continue;
                            if (StartsWithKeyword(trimmed, "facet")) {
                                facets++;
                                if (facets > _maxTriangles)
                                    ThrowTriLimit(facets);
                            } else if (StartsWithKeyword(trimmed, "vertex")) {
                                vertexLines++;
                                if (vertexLines / 3 > _maxTriangles)
                                    ThrowTriLimit(vertexLines / 3);
                            }
                        }
                    }
                }

                stream.Position = startPos;
                var formatReader = new STLFormatReader();
                return formatReader.ReadFile(stream, builder, options, messages);
            }

            static bool StartsWithKeyword(string trimmed, string keyword)
            {
                if (trimmed.Length < keyword.Length)
                    return false;
                if (!trimmed.StartsWith(keyword, StringComparison.OrdinalIgnoreCase))
                    return false;
                if (trimmed.Length == keyword.Length)
                    return true;
                char next = trimmed[keyword.Length];
                return next == ' ' || next == '\t' || next == '\r' || next == '\n';
            }

            static bool IsBinaryPrefix(byte[] bytes, int len)
            {
                int sequentialNull = 0;
                for (int i = 0; i < len; ++i) {
                    byte b = bytes[i];
                    if ((b < 32 && b != '\t' && b != '\r' && b != '\n' && b != 0) || b > 127)
                        return true;
                    if (b == 0) {
                        if (++sequentialNull >= 2)
                            return true;
                    } else {
                        sequentialNull = 0;
                    }
                }
                return false;
            }

            static int ReadExactOrLess(Stream s, byte[] buf, int count)
            {
                int read = 0;
                while (read < count) {
                    int n = s.Read(buf, read, count - read);
                    if (n <= 0)
                        break;
                    read += n;
                }
                return read;
            }

            void ThrowTriLimit(long declaredTris)
            {
                LimitExceeded = true;
                LimitMessage = string.Format(
                    CultureInfo.InvariantCulture,
                    "STL declared triangle count ({0}) exceeds MaxTriangles ({1}).",
                    declaredTris,
                    _maxTriangles);
                throw new IOElementLimitException(LimitMessage);
            }
        }

        sealed class BoundedOFFFormatReader : BoundedFormatReaderBase
        {
            readonly int _maxVertices;
            readonly int _maxTriangles;
            readonly CancellationToken _cancel;

            public BoundedOFFFormatReader(int maxVertices, int maxTriangles, CancellationToken cancel)
            {
                _maxVertices = maxVertices;
                _maxTriangles = maxTriangles;
                _cancel = cancel;
            }

            public override List<string> SupportedExtensions => new List<string> { "off" };

            public override IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }

                // Buffer header lines up to the counts line so both seekable and non-seekable streams can be pre-checked.
                var headerBytes = new MemoryStream();
                bool sawOffHeader = false;
                string[]? counts = null;
                while (counts == null) {
                    if (_cancel.IsCancellationRequested) {
                        Cancelled = true;
                        throw new OperationCanceledException(_cancel);
                    }
                    string? line = ReadLineCapturingBytes(stream, headerBytes);
                    if (line == null)
                        break;
                    string[] tokens = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                    if (tokens.Length == 0 || tokens[0].StartsWith("#", StringComparison.Ordinal))
                        continue;
                    if (!sawOffHeader) {
                        sawOffHeader = true;
                        if (!tokens[0].EndsWith("OFF", StringComparison.Ordinal))
                            break;
                        if (tokens.Length >= 3) {
                            counts = new string[tokens.Length - 1];
                            Array.Copy(tokens, 1, counts, 0, counts.Length);
                        }
                    } else {
                        counts = tokens;
                    }
                }

                if (counts != null && counts.Length >= 2) {
                    if (long.TryParse(counts[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out long vCount) && vCount > _maxVertices) {
                        LimitExceeded = true;
                        LimitMessage = string.Format(
                            CultureInfo.InvariantCulture,
                            "OFF header vertex count ({0}) exceeds MaxVertices ({1}).",
                            vCount,
                            _maxVertices);
                        throw new IOElementLimitException(LimitMessage);
                    }
                    if (long.TryParse(counts[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out long fCount) && fCount > _maxTriangles) {
                        LimitExceeded = true;
                        LimitMessage = string.Format(
                            CultureInfo.InvariantCulture,
                            "OFF header face count ({0}) exceeds MaxTriangles ({1}).",
                            fCount,
                            _maxTriangles);
                        throw new IOElementLimitException(LimitMessage);
                    }
                }

                byte[] prefix = headerBytes.ToArray();
                using (var replay = new PrefixReplayStream(prefix, prefix.Length, stream)) {
                    var formatReader = new OFFFormatReader();
                    return formatReader.ReadFile(replay, builder, options, messages);
                }
            }
        }

        sealed class BoundedPLYFormatReader : BoundedFormatReaderBase
        {
            readonly int _maxVertices;
            readonly int _maxTriangles;
            readonly CancellationToken _cancel;

            public BoundedPLYFormatReader(int maxVertices, int maxTriangles, CancellationToken cancel)
            {
                _maxVertices = maxVertices;
                _maxTriangles = maxTriangles;
                _cancel = cancel;
            }

            public override List<string> SupportedExtensions => new List<string> { "ply" };

            public override IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }

                var headerBytes = new MemoryStream();
                while (true) {
                    if (_cancel.IsCancellationRequested) {
                        Cancelled = true;
                        throw new OperationCanceledException(_cancel);
                    }
                    string? line = ReadLineCapturingBytes(stream, headerBytes);
                    if (line == null)
                        break;
                    string trimmed = line.Trim();
                    string[] tokens = trimmed.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                    if (tokens.Length >= 3 && string.Equals(tokens[0], "element", StringComparison.Ordinal)) {
                        if (long.TryParse(tokens[2], NumberStyles.Integer, CultureInfo.InvariantCulture, out long elemCount) && elemCount >= 0) {
                            if (string.Equals(tokens[1], "vertex", StringComparison.Ordinal) && elemCount > _maxVertices) {
                                LimitExceeded = true;
                                LimitMessage = string.Format(
                                    CultureInfo.InvariantCulture,
                                    "PLY header vertex count ({0}) exceeds MaxVertices ({1}).",
                                    elemCount,
                                    _maxVertices);
                                throw new IOElementLimitException(LimitMessage);
                            }
                            if (string.Equals(tokens[1], "face", StringComparison.Ordinal) && elemCount > _maxTriangles) {
                                LimitExceeded = true;
                                LimitMessage = string.Format(
                                    CultureInfo.InvariantCulture,
                                    "PLY header face count ({0}) exceeds MaxTriangles ({1}).",
                                    elemCount,
                                    _maxTriangles);
                                throw new IOElementLimitException(LimitMessage);
                            }
                        }
                    }
                    if (trimmed == "end_header")
                        break;
                    if (headerBytes.Length > 100000)
                        break;
                }

                byte[] prefix = headerBytes.ToArray();
                using (var replay = new PrefixReplayStream(prefix, prefix.Length, stream)) {
                    var formatReader = new PLYFormatReader();
                    return formatReader.ReadFile(replay, builder, options, messages);
                }
            }
        }

        sealed class BoundedThreeMFFormatReader : BoundedFormatReaderBase
        {
            const int MaxZipEntries = 4096;
            const long MaxRelsBytes = 4L * 1024 * 1024;
            const int MaxRelsNodes = 10_000;

            readonly long _maxDecompressedBytes;
            readonly int _maxVertices;
            readonly int _maxTriangles;
            readonly CancellationToken _cancel;

            public BoundedThreeMFFormatReader(long maxDecompressedBytes, int maxVertices, int maxTriangles, CancellationToken cancel)
            {
                _maxDecompressedBytes = maxDecompressedBytes;
                _maxVertices = maxVertices;
                _maxTriangles = maxTriangles;
                _cancel = cancel;
            }

            public override List<string> SupportedExtensions => new List<string> { "3mf" };

            sealed class ModelObjectInfo
            {
                public long Vertices;
                public long Triangles;
                public readonly List<ComponentRef> Components = new List<ComponentRef>();
            }

            struct ComponentRef
            {
                public string PartPath;
                public int ObjectId;
            }

            public override IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }

                MemoryStream? buffered = null;
                Stream seekable = stream;
                if (!stream.CanSeek) {
                    buffered = CopyBoundedToMemory(stream, _cancel);
                    seekable = buffered;
                }

                try {
                    long startPos = seekable.Position;
                    IOReadResult preflight = PrevalidatePackage(seekable, out long expandedInstances);
                    if (preflight.code != IOCode.Ok)
                        return preflight;

                    seekable.Position = startPos;
                    long saturatedElemCap = SaturateAdd((long)_maxVertices, (long)_maxTriangles);
                    saturatedElemCap = SaturateAdd(saturatedElemCap, expandedInstances);

                    var reader = new ThreeMFReader { MaxElements = saturatedElemCap };
                    reader.warningEvent += messages;
                    return reader.Read(seekable, options, builder);
                } finally {
                    buffered?.Dispose();
                }
            }

            IOReadResult PrevalidatePackage(Stream seekable, out long totalExpandedInstances)
            {
                totalExpandedInstances = 0;
                long totalDecompressed = 0;
                long maxObjectsCap = Math.Min(65_536L, Math.Max(1024L, SaturateAdd(_maxVertices, _maxTriangles)));
                long maxOverheadCap = Math.Min(100_000L, Math.Max(4096L, SaturateAdd(_maxVertices, _maxTriangles)));

                long totalRawVertices = 0;
                long totalRawTriangles = 0;
                long totalObjects = 0;
                long totalOverheadNodes = 0;

                string? startPartPath = null;
                var modelParts = new Dictionary<string, Dictionary<int, ModelObjectInfo>>(StringComparer.Ordinal);
                var buildItems = new List<ComponentRef>();

                using (var zip = new ZipArchive(seekable, ZipArchiveMode.Read, leaveOpen: true)) {
                    if (zip.Entries.Count > MaxZipEntries) {
                        LimitExceeded = true;
                        LimitMessage = string.Format(
                            CultureInfo.InvariantCulture,
                            "3MF package entry count ({0}) exceeds maximum ({1}).",
                            zip.Entries.Count,
                            MaxZipEntries);
                        throw new IOElementLimitException(LimitMessage);
                    }

                    // First locate _rels/.rels and validate all .rels entries tightly.
                    foreach (ZipArchiveEntry entry in zip.Entries) {
                        if (_cancel.IsCancellationRequested) {
                            Cancelled = true;
                            throw new OperationCanceledException(_cancel);
                        }
                        if (!entry.FullName.EndsWith(".rels", StringComparison.OrdinalIgnoreCase))
                            continue;

                        long remaining = _maxDecompressedBytes - totalDecompressed;
                        long relsCap = Math.Min(remaining, MaxRelsBytes);
                        using (Stream raw = entry.Open())
                        using (var bounded = new BoundedDecompressStream(raw, relsCap, _cancel)) {
                            try {
                                string? target = ValidateRelsXml(bounded, relsCap, entry.FullName);
                                if (string.Equals(entry.FullName.TrimStart('/'), "_rels/.rels", StringComparison.OrdinalIgnoreCase) && target != null)
                                    startPartPath = target;
                                DrainRemaining(bounded);
                            } catch (OperationCanceledException) {
                                Cancelled = true;
                                throw;
                            } catch (IOByteLimitException e) {
                                LimitExceeded = true;
                                LimitMessage = e.Message;
                                throw;
                            } catch (IOElementLimitException e) {
                                LimitExceeded = true;
                                LimitMessage = e.Message;
                                throw;
                            } catch (XmlException e) {
                                return new IOReadResult(IOCode.FileParsingError, "error reading 3MF relationships XML: " + e.Message);
                            } finally {
                                totalDecompressed += bounded.BytesRead;
                            }
                        }
                    }

                    if (startPartPath == null && zip.GetEntry("3D/3dmodel.model") != null)
                        startPartPath = "3D/3dmodel.model";

                    // Validate all non-.rels entries (model parts via streaming XmlReader; all others via bounded drain).
                    foreach (ZipArchiveEntry entry in zip.Entries) {
                        if (_cancel.IsCancellationRequested) {
                            Cancelled = true;
                            throw new OperationCanceledException(_cancel);
                        }
                        if (entry.FullName.EndsWith(".rels", StringComparison.OrdinalIgnoreCase))
                            continue;

                        string normalizedName = entry.FullName.TrimStart('/');
                        bool isModelPart = entry.FullName.EndsWith(".model", StringComparison.OrdinalIgnoreCase)
                            || (startPartPath != null && string.Equals(normalizedName, startPartPath, StringComparison.OrdinalIgnoreCase));

                        long remaining = _maxDecompressedBytes - totalDecompressed;
                        using (Stream raw = entry.Open())
                        using (var bounded = new BoundedDecompressStream(raw, remaining, _cancel)) {
                            try {
                                if (isModelPart) {
                                    bool isStartPart = startPartPath != null && string.Equals(normalizedName, startPartPath, StringComparison.OrdinalIgnoreCase);
                                    var partObjects = new Dictionary<int, ModelObjectInfo>();
                                    modelParts[normalizedName] = partObjects;
                                    IOReadResult modelRes = ValidateModelXml(
                                        bounded,
                                        remaining,
                                        normalizedName,
                                        isStartPart,
                                        partObjects,
                                        buildItems,
                                        ref totalRawVertices,
                                        ref totalRawTriangles,
                                        ref totalObjects,
                                        ref totalOverheadNodes,
                                        maxObjectsCap,
                                        maxOverheadCap);
                                    if (modelRes.code != IOCode.Ok)
                                        return modelRes;
                                }
                                DrainRemaining(bounded);
                            } catch (OperationCanceledException) {
                                Cancelled = true;
                                throw;
                            } catch (IOByteLimitException e) {
                                LimitExceeded = true;
                                LimitMessage = e.Message;
                                throw;
                            } catch (IOElementLimitException e) {
                                LimitExceeded = true;
                                LimitMessage = e.Message;
                                throw;
                            } catch (XmlException e) {
                                return new IOReadResult(IOCode.FileParsingError, "error reading 3MF XML: " + e.Message);
                            } finally {
                                totalDecompressed += bounded.BytesRead;
                            }
                        }
                    }
                }

                // Expand build items & components DAG to enforce MaxVertices / MaxTriangles after instancing.
                long expandedVertices = 0;
                long expandedTriangles = 0;
                for (int i = 0; i < buildItems.Count; ++i) {
                    if (_cancel.IsCancellationRequested) {
                        Cancelled = true;
                        throw new OperationCanceledException(_cancel);
                    }
                    Expand3mfObject(
                        modelParts,
                        buildItems[i].PartPath,
                        buildItems[i].ObjectId,
                        depth: 0,
                        ref expandedVertices,
                        ref expandedTriangles,
                        ref totalExpandedInstances);
                }

                return IOReadResult.Ok;
            }

            string? ValidateRelsXml(BoundedDecompressStream bounded, long relsCap, string entryName)
            {
                string? target = null;
                var settings = new XmlReaderSettings {
                    DtdProcessing = DtdProcessing.Prohibit,
                    XmlResolver = null,
                    IgnoreComments = false,
                    IgnoreWhitespace = false,
                    MaxCharactersInDocument = SaturateAdd(Math.Max(1L, relsCap), 1024L)
                };
                int nodes = 0;
                using (XmlReader xml = XmlReader.Create(bounded, settings)) {
                    while (xml.Read()) {
                        if (++nodes > MaxRelsNodes) {
                            throw new IOElementLimitException(string.Format(
                                CultureInfo.InvariantCulture,
                                "3MF relationships part '{0}' exceeded maximum XML node count ({1}).",
                                entryName,
                                MaxRelsNodes));
                        }
                        if ((nodes & 63) == 0 && _cancel.IsCancellationRequested)
                            throw new OperationCanceledException(_cancel);
                        if (xml.NodeType == XmlNodeType.Element &&
                            xml.LocalName == "Relationship" &&
                            xml.NamespaceURI == "http://schemas.openxmlformats.org/package/2006/relationships") {
                            if (xml.GetAttribute("Type") == "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel") {
                                string? t = xml.GetAttribute("Target");
                                if (!string.IsNullOrEmpty(t))
                                    target = t.TrimStart('/');
                            }
                        }
                    }
                }
                return target;
            }

            IOReadResult ValidateModelXml(
                BoundedDecompressStream bounded,
                long byteCap,
                string partPath,
                bool collectBuildItems,
                Dictionary<int, ModelObjectInfo> partObjects,
                List<ComponentRef> buildItems,
                ref long totalRawVertices,
                ref long totalRawTriangles,
                ref long totalObjects,
                ref long totalOverheadNodes,
                long maxObjectsCap,
                long maxOverheadCap)
            {
                var settings = new XmlReaderSettings {
                    DtdProcessing = DtdProcessing.Prohibit,
                    XmlResolver = null,
                    IgnoreComments = false,
                    IgnoreWhitespace = false,
                    MaxCharactersInDocument = SaturateAdd(Math.Max(1L, byteCap), 1024L)
                };
                ModelObjectInfo? curObject = null;
                bool inMesh = false;
                long step = 0;
                using (XmlReader xml = XmlReader.Create(bounded, settings)) {
                    while (xml.Read()) {
                        if ((++step & 63) == 0 && _cancel.IsCancellationRequested)
                            throw new OperationCanceledException(_cancel);

                        if (xml.NodeType == XmlNodeType.Comment || xml.NodeType == XmlNodeType.ProcessingInstruction) {
                            if (++totalOverheadNodes > maxOverheadCap)
                                throw new IOElementLimitException("3MF XML exceeded non-geometry node limit.");
                            continue;
                        }

                        if (xml.NodeType == XmlNodeType.EndElement) {
                            if (xml.LocalName == "mesh" && Is3mfCore(xml.NamespaceURI))
                                inMesh = false;
                            else if (xml.LocalName == "object" && Is3mfCore(xml.NamespaceURI)) {
                                curObject = null;
                                inMesh = false;
                            }
                            continue;
                        }

                        if (xml.NodeType != XmlNodeType.Element)
                            continue;

                        if (!Is3mfCore(xml.NamespaceURI)) {
                            if (++totalOverheadNodes > maxOverheadCap)
                                throw new IOElementLimitException("3MF XML exceeded unknown-namespace element limit.");
                            continue;
                        }

                        switch (xml.LocalName) {
                            case "object":
                                if (++totalObjects > maxObjectsCap) {
                                    throw new IOElementLimitException(string.Format(
                                        CultureInfo.InvariantCulture,
                                        "3MF object count ({0}) exceeded limit ({1}).",
                                        totalObjects,
                                        maxObjectsCap));
                                }
                                if (!int.TryParse(xml.GetAttribute("id"), NumberStyles.Integer, CultureInfo.InvariantCulture, out int objId))
                                    return new IOReadResult(IOCode.FileParsingError, "3MF object without valid id");
                                curObject = new ModelObjectInfo();
                                partObjects[objId] = curObject;
                                inMesh = false;
                                break;

                            case "mesh":
                                if (curObject != null)
                                    inMesh = true;
                                break;

                            case "vertex":
                                if (curObject != null && inMesh) {
                                    curObject.Vertices++;
                                    if (++totalRawVertices > _maxVertices) {
                                        throw new IOElementLimitException(string.Format(
                                            CultureInfo.InvariantCulture,
                                            "3MF vertex count ({0}) exceeded MaxVertices ({1}).",
                                            totalRawVertices,
                                            _maxVertices));
                                    }
                                }
                                break;

                            case "triangle":
                                if (curObject != null && inMesh) {
                                    curObject.Triangles++;
                                    if (++totalRawTriangles > _maxTriangles) {
                                        throw new IOElementLimitException(string.Format(
                                            CultureInfo.InvariantCulture,
                                            "3MF triangle count ({0}) exceeded MaxTriangles ({1}).",
                                            totalRawTriangles,
                                            _maxTriangles));
                                    }
                                }
                                break;

                            case "component":
                                if (++totalOverheadNodes > maxOverheadCap)
                                    throw new IOElementLimitException("3MF XML exceeded component limit.");
                                if (curObject != null && TryParseRef(xml, partPath, out ComponentRef compRef))
                                    curObject.Components.Add(compRef);
                                break;

                            case "item":
                                if (++totalOverheadNodes > maxOverheadCap)
                                    throw new IOElementLimitException("3MF XML exceeded build-item limit.");
                                if (collectBuildItems && TryParseRef(xml, partPath, out ComponentRef itemRef))
                                    buildItems.Add(itemRef);
                                break;
                        }
                    }
                }
                return IOReadResult.Ok;
            }

            void Expand3mfObject(
                Dictionary<string, Dictionary<int, ModelObjectInfo>> parts,
                string partPath,
                int objId,
                int depth,
                ref long expandedVertices,
                ref long expandedTriangles,
                ref long expandedInstances)
            {
                if (depth > 64)
                    return; // Let ThreeMFReader return its exact cyclic-reference error.
                if (!parts.TryGetValue(partPath, out Dictionary<int, ModelObjectInfo>? objs) ||
                    !objs.TryGetValue(objId, out ModelObjectInfo? obj)) {
                    return; // Let ThreeMFReader return its missing-object error.
                }

                expandedInstances++;
                expandedVertices = SaturateAdd(expandedVertices, obj.Vertices);
                if (expandedVertices > _maxVertices) {
                    string msg = string.Format(
                        CultureInfo.InvariantCulture,
                        "3MF expanded vertex count ({0}) exceeded MaxVertices ({1}).",
                        expandedVertices,
                        _maxVertices);
                    LimitExceeded = true;
                    LimitMessage = msg;
                    throw new IOElementLimitException(msg);
                }

                expandedTriangles = SaturateAdd(expandedTriangles, obj.Triangles);
                if (expandedTriangles > _maxTriangles) {
                    string msg = string.Format(
                        CultureInfo.InvariantCulture,
                        "3MF expanded triangle count ({0}) exceeded MaxTriangles ({1}).",
                        expandedTriangles,
                        _maxTriangles);
                    LimitExceeded = true;
                    LimitMessage = msg;
                    throw new IOElementLimitException(msg);
                }

                for (int i = 0; i < obj.Components.Count; ++i) {
                    if (_cancel.IsCancellationRequested) {
                        Cancelled = true;
                        throw new OperationCanceledException(_cancel);
                    }
                    Expand3mfObject(
                        parts,
                        obj.Components[i].PartPath,
                        obj.Components[i].ObjectId,
                        depth + 1,
                        ref expandedVertices,
                        ref expandedTriangles,
                        ref expandedInstances);
                }
            }

            static bool TryParseRef(XmlReader xml, string currentPartPath, out ComponentRef compRef)
            {
                compRef = default(ComponentRef);
                string? idStr = xml.GetAttribute("objectid");
                if (idStr == null || !int.TryParse(idStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out int id))
                    return false;

                string path = currentPartPath;
                for (int i = 0; i < xml.AttributeCount; ++i) {
                    xml.MoveToAttribute(i);
                    if (xml.LocalName == "path" && !Is3mfCore(xml.NamespaceURI) && xml.NamespaceURI.Length > 0)
                        path = xml.Value.TrimStart('/');
                }
                xml.MoveToElement();
                compRef = new ComponentRef { PartPath = path, ObjectId = id };
                return true;
            }

            static bool Is3mfCore(string ns)
            {
                return ns == ThreeMFReader.CoreNamespace || ns == ThreeMFReader.LegacyNamespace;
            }

            static void DrainRemaining(BoundedDecompressStream bounded)
            {
                byte[] scratch = new byte[16384];
                while (bounded.Read(scratch, 0, scratch.Length) > 0) { }
            }

            sealed class BoundedDecompressStream : Stream
            {
                readonly Stream _inner;
                readonly long _maxBytes;
                readonly CancellationToken _cancel;
                readonly byte[] _oneByte = new byte[1];
                public long BytesRead { get; private set; }

                public BoundedDecompressStream(Stream inner, long maxBytes, CancellationToken cancel)
                {
                    _inner = inner;
                    _maxBytes = maxBytes;
                    _cancel = cancel;
                }

                public override bool CanRead => _inner.CanRead;
                public override bool CanSeek => false;
                public override bool CanWrite => false;
                public override long Length => throw new NotSupportedException();
                public override long Position { get => BytesRead; set => throw new NotSupportedException(); }

                public override int Read(byte[] buffer, int offset, int count)
                {
                    if (_cancel.IsCancellationRequested)
                        throw new OperationCanceledException(_cancel);
                    if (count == 0)
                        return 0;

                    long remaining = _maxBytes - BytesRead;
                    if (remaining < 0)
                        ThrowLimit(BytesRead);
                    int toRead = remaining >= count ? count : (int)(remaining + 1L);
                    int n = _inner.Read(buffer, offset, toRead);
                    if (n > 0) {
                        BytesRead += n;
                        if (BytesRead > _maxBytes)
                            ThrowLimit(BytesRead);
                    }
                    return n;
                }

                public override int ReadByte()
                {
                    int n = Read(_oneByte, 0, 1);
                    return n == 0 ? -1 : _oneByte[0];
                }

                public override void Flush() { }
                public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
                public override void SetLength(long value) => throw new NotSupportedException();
                public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();

                void ThrowLimit(long observed)
                {
                    throw new IOByteLimitException(string.Format(
                        CultureInfo.InvariantCulture,
                        "3MF decompressed payload ({0} bytes) exceeded MaxDecompressedBytes ({1} bytes).",
                        observed,
                        _maxBytes));
                }
            }
        }

        sealed class BoundedGLTFFormatReader : BoundedFormatReaderBase
        {
            const uint GlbMagic = 0x46546C67u;
            const uint ChunkJson = 0x4E4F534Au;
            const long GlbViewlessTotalCap = 50_000_000L;

            readonly string? _dir;
            readonly NonClosingBoundedStream _primaryStream;
            readonly long _maxTotalBytes;
            readonly int _maxVertices;
            readonly int _maxTriangles;
            readonly CancellationToken _cancel;

            public BoundedGLTFFormatReader(
                string? dir,
                NonClosingBoundedStream primaryStream,
                long maxTotalBytes,
                int maxVertices,
                int maxTriangles,
                CancellationToken cancel)
            {
                _dir = dir;
                _primaryStream = primaryStream;
                _maxTotalBytes = maxTotalBytes;
                _maxVertices = maxVertices;
                _maxTriangles = maxTriangles;
                _cancel = cancel;
            }

            public override List<string> SupportedExtensions => new List<string> { "gltf", "glb" };

            public override IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }

                byte[] data;
                using (var ms = new MemoryStream()) {
                    CopyToWithCancel(stream, ms, _cancel);
                    data = ms.ToArray();
                }

                IOReadResult preflight = PrevalidateGltf(data);
                if (preflight.code != IOCode.Ok)
                    return preflight;

                using (var mem = new MemoryStream(data, writable: false)) {
                    var reader = new GLTFReader {
                        ResolveUri = _dir != null ? (Func<string, byte[]>)ResolveRelative : null
                    };
                    reader.warningEvent += messages;
                    return reader.Read(mem, options ?? ReadOptions.Defaults, builder);
                }
            }

            IOReadResult PrevalidateGltf(byte[] data)
            {
                string? json = null;
                if (data.Length >= 12 && BitConverter.ToUInt32(data, 0) == GlbMagic) {
                    uint version = BitConverter.ToUInt32(data, 4);
                    if (version != 2)
                        return IOReadResult.Ok; // Let GLTFReader report FormatNotSupportedError.
                    long length = Math.Min(BitConverter.ToUInt32(data, 8), data.Length);
                    long pos = 12;
                    while (pos + 8 <= length) {
                        if (_cancel.IsCancellationRequested) {
                            Cancelled = true;
                            throw new OperationCanceledException(_cancel);
                        }
                        uint chunkLen = BitConverter.ToUInt32(data, (int)pos);
                        uint chunkType = BitConverter.ToUInt32(data, (int)pos + 4);
                        pos += 8;
                        if (pos + chunkLen > length)
                            return IOReadResult.Ok; // Let GLTFReader report truncated chunk.
                        if (chunkType == ChunkJson && json == null) {
                            json = Encoding.UTF8.GetString(data, (int)pos, (int)chunkLen);
                            break;
                        }
                        pos += chunkLen;
                    }
                    if (json == null)
                        return IOReadResult.Ok;
                } else {
                    json = Encoding.UTF8.GetString(data);
                    if (json.Length > 0 && json[0] == '\uFEFF')
                        json = json.Substring(1);
                }

                Dictionary<string, object>? root;
                try {
                    root = MiniJson.Parse(json) as Dictionary<string, object>;
                } catch (FormatException) {
                    return IOReadResult.Ok; // Let GLTFReader report invalid glTF JSON.
                }
                if (root == null)
                    return IOReadResult.Ok;

                List<object> accessors = GetList(root, "accessors");
                List<object> meshes = GetList(root, "meshes");
                List<object> nodes = GetList(root, "nodes");
                List<object> scenes = GetList(root, "scenes");

                // 1. Validate accessor counts and block viewless accessor allocation bombs before GLTFReader runs.
                long[] accessorCounts = new long[accessors.Count];
                int[] accessorComps = new int[accessors.Count];
                bool[] accessorHasView = new bool[accessors.Count];
                long[] accessorSparseCounts = new long[accessors.Count];

                long viewlessLimit = Math.Min(
                    GlbViewlessTotalCap,
                    Math.Max(4096L, SaturateMultiply(Math.Max((long)_maxVertices, (long)_maxTriangles), 16L)));

                for (int i = 0; i < accessors.Count; ++i) {
                    if ((i & 255) == 0 && _cancel.IsCancellationRequested) {
                        Cancelled = true;
                        throw new OperationCanceledException(_cancel);
                    }
                    var acc = accessors[i] as Dictionary<string, object>;
                    if (acc == null)
                        continue;

                    long count = GetLong(acc, "count", 0);
                    string type = GetString(acc, "type", "");
                    int nComps = TypeComponents(type);
                    bool hasView = acc.ContainsKey("bufferView");

                    accessorCounts[i] = count;
                    accessorComps[i] = nComps;
                    accessorHasView[i] = hasView;

                    if (!hasView && count > 0) {
                        long nValues = SaturateMultiply(count, nComps);
                        if (nValues > viewlessLimit) {
                            LimitExceeded = true;
                            LimitMessage = string.Format(
                                CultureInfo.InvariantCulture,
                                "glTF viewless accessor {0} value count ({1}) exceeds limit ({2}).",
                                i,
                                nValues,
                                viewlessLimit);
                            throw new IOElementLimitException(LimitMessage);
                        }
                    }

                    var sparse = GetObj(acc, "sparse");
                    if (sparse != null)
                        accessorSparseCounts[i] = GetLong(sparse, "count", 0);
                }

                // 2. Compute per-mesh vertex & triangle counts and check viewless attribute accessors.
                long[] meshVerts = new long[meshes.Count];
                long[] meshTris = new long[meshes.Count];
                for (int mi = 0; mi < meshes.Count; ++mi) {
                    if ((mi & 63) == 0 && _cancel.IsCancellationRequested) {
                        Cancelled = true;
                        throw new OperationCanceledException(_cancel);
                    }
                    var meshObj = meshes[mi] as Dictionary<string, object>;
                    if (meshObj == null)
                        continue;
                    foreach (object po in GetList(meshObj, "primitives")) {
                        var prim = po as Dictionary<string, object>;
                        if (prim == null)
                            continue;
                        long mode = GetLong(prim, "mode", 4);
                        if (mode < 4 || mode > 6)
                            continue;
                        var attribs = GetObj(prim, "attributes");
                        if (attribs == null || !attribs.ContainsKey("POSITION"))
                            continue;

                        long posIdxLong = ToLong(attribs["POSITION"], -1);
                        if (posIdxLong < 0 || posIdxLong >= accessors.Count)
                            continue;
                        int posIdx = (int)posIdxLong;
                        long pv = accessorCounts[posIdx];
                        if (pv < 0)
                            pv = 0;

                        if (!accessorHasView[posIdx] && pv > _maxVertices) {
                            LimitExceeded = true;
                            LimitMessage = string.Format(
                                CultureInfo.InvariantCulture,
                                "glTF viewless POSITION accessor {0} count ({1}) exceeds MaxVertices ({2}).",
                                posIdx,
                                pv,
                                _maxVertices);
                            throw new IOElementLimitException(LimitMessage);
                        }
                        if (accessorSparseCounts[posIdx] > _maxVertices) {
                            LimitExceeded = true;
                            LimitMessage = string.Format(
                                CultureInfo.InvariantCulture,
                                "glTF sparse POSITION accessor {0} count ({1}) exceeds MaxVertices ({2}).",
                                posIdx,
                                accessorSparseCounts[posIdx],
                                _maxVertices);
                            throw new IOElementLimitException(LimitMessage);
                        }

                        // Also guard viewless attribute accessors (NORMAL, COLOR_0, TEXCOORD_0, JOINTS_*, WEIGHTS_*).
                        foreach (KeyValuePair<string, object> kv in attribs) {
                            long aiLong = ToLong(kv.Value, -1);
                            if (aiLong < 0 || aiLong >= accessors.Count)
                                continue;
                            int ai = (int)aiLong;
                            if (!accessorHasView[ai] && accessorCounts[ai] > _maxVertices) {
                                LimitExceeded = true;
                                LimitMessage = string.Format(
                                    CultureInfo.InvariantCulture,
                                    "glTF viewless attribute '{0}' accessor {1} count ({2}) exceeds MaxVertices ({3}).",
                                    kv.Key,
                                    ai,
                                    accessorCounts[ai],
                                    _maxVertices);
                                throw new IOElementLimitException(LimitMessage);
                            }
                        }

                        long idxCount = pv;
                        if (prim.ContainsKey("indices")) {
                            long idxAccLong = ToLong(prim["indices"], -1);
                            if (idxAccLong >= 0 && idxAccLong < accessors.Count) {
                                int idxAcc = (int)idxAccLong;
                                idxCount = Math.Max(0L, accessorCounts[idxAcc]);
                                if (!accessorHasView[idxAcc] && idxCount > SaturateMultiply(_maxTriangles, 3L)) {
                                    LimitExceeded = true;
                                    LimitMessage = string.Format(
                                        CultureInfo.InvariantCulture,
                                        "glTF viewless index accessor {0} count ({1}) exceeds MaxTriangles * 3.",
                                        idxAcc,
                                        idxCount);
                                    throw new IOElementLimitException(LimitMessage);
                                }
                            }
                        }

                        long pt = (mode == 4) ? (idxCount / 3L) : (idxCount >= 3 ? idxCount - 2L : 0L);
                        meshVerts[mi] = SaturateAdd(meshVerts[mi], pv);
                        meshTris[mi] = SaturateAdd(meshTris[mi], pt);
                    }
                }

                // 3. Traverse active scene/node hierarchy (exact GLTFReader rules) and check instanced sums.
                long totalVertices = 0;
                long totalTriangles = 0;
                bool[] visited = new bool[nodes.Count];

                if (scenes.Count > 0) {
                    long sceneIndexLong = GetLong(root, "scene", 0);
                    if (sceneIndexLong < 0 || sceneIndexLong >= scenes.Count)
                        return IOReadResult.Ok; // Let GLTFReader report invalid default scene index.
                    var scene = scenes[(int)sceneIndexLong] as Dictionary<string, object>;
                    foreach (object n in GetList(scene, "nodes")) {
                        TraverseGltfNode(
                            nodes,
                            (int)ToLong(n, -1),
                            visited,
                            depth: 0,
                            meshVerts,
                            meshTris,
                            ref totalVertices,
                            ref totalTriangles);
                    }
                } else if (nodes.Count > 0) {
                    bool[] isChild = new bool[nodes.Count];
                    for (int i = 0; i < nodes.Count; ++i) {
                        foreach (object c in GetList(nodes[i] as Dictionary<string, object>, "children")) {
                            long ci = ToLong(c, -1);
                            if (ci >= 0 && ci < nodes.Count)
                                isChild[(int)ci] = true;
                        }
                    }
                    for (int i = 0; i < nodes.Count; ++i) {
                        if (!isChild[i]) {
                            TraverseGltfNode(
                                nodes,
                                i,
                                visited,
                                depth: 0,
                                meshVerts,
                                meshTris,
                                ref totalVertices,
                                ref totalTriangles);
                        }
                    }
                } else {
                    for (int mi = 0; mi < meshes.Count; ++mi) {
                        AddInstancedMeshCounts(meshVerts[mi], meshTris[mi], ref totalVertices, ref totalTriangles);
                    }
                }

                return IOReadResult.Ok;
            }

            void TraverseGltfNode(
                List<object> nodes,
                int ni,
                bool[] visited,
                int depth,
                long[] meshVerts,
                long[] meshTris,
                ref long totalVertices,
                ref long totalTriangles)
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }
                if (ni < 0 || ni >= nodes.Count || depth > 256 || visited[ni])
                    return; // Let GLTFReader report invalid node / cycle error.
                visited[ni] = true;

                var node = nodes[ni] as Dictionary<string, object>;
                long mi = GetLong(node, "mesh", -1);
                if (mi >= 0 && mi < meshVerts.Length)
                    AddInstancedMeshCounts(meshVerts[(int)mi], meshTris[(int)mi], ref totalVertices, ref totalTriangles);

                foreach (object c in GetList(node, "children")) {
                    long ci = ToLong(c, -1);
                    if (ci >= 0 && ci < int.MaxValue)
                        TraverseGltfNode(nodes, (int)ci, visited, depth + 1, meshVerts, meshTris, ref totalVertices, ref totalTriangles);
                }
            }

            void AddInstancedMeshCounts(long mv, long mt, ref long totalVertices, ref long totalTriangles)
            {
                totalVertices = SaturateAdd(totalVertices, mv);
                if (totalVertices > _maxVertices) {
                    LimitExceeded = true;
                    LimitMessage = string.Format(
                        CultureInfo.InvariantCulture,
                        "glTF instanced vertex count ({0}) exceeds MaxVertices ({1}).",
                        totalVertices,
                        _maxVertices);
                    throw new IOElementLimitException(LimitMessage);
                }
                totalTriangles = SaturateAdd(totalTriangles, mt);
                if (totalTriangles > _maxTriangles) {
                    LimitExceeded = true;
                    LimitMessage = string.Format(
                        CultureInfo.InvariantCulture,
                        "glTF instanced triangle count ({0}) exceeds MaxTriangles ({1}).",
                        totalTriangles,
                        _maxTriangles);
                    throw new IOElementLimitException(LimitMessage);
                }
            }

            byte[] ResolveRelative(string uri)
            {
                if (_cancel.IsCancellationRequested) {
                    Cancelled = true;
                    throw new OperationCanceledException(_cancel);
                }
                if (string.IsNullOrEmpty(uri) || uri.IndexOf('\0') >= 0 || Path.IsPathRooted(uri) || uri.IndexOf(':') >= 0)
                    throw new IOException("only relative buffer paths are supported: " + uri);
                string root = _dir!.EndsWith(Path.DirectorySeparatorChar.ToString(), StringComparison.Ordinal)
                    ? _dir
                    : _dir + Path.DirectorySeparatorChar;
                string path = Path.GetFullPath(Path.Combine(root, uri));
                StringComparison cmp = Path.DirectorySeparatorChar == '\\'
                    ? StringComparison.OrdinalIgnoreCase
                    : StringComparison.Ordinal;
                if (!path.StartsWith(root, cmp))
                    throw new IOException("buffer paths outside the directory of the glTF file are not read: " + uri);

                long remaining = _maxTotalBytes - (_primaryStream.BytesRead + ExtraBytesRead);
                if (remaining < 0)
                    remaining = 0;

                using (FileStream fs = File.Open(path, FileMode.Open, FileAccess.Read, FileShare.Read)) {
                    if (fs.Length > remaining) {
                        LimitExceeded = true;
                        LimitMessage = string.Format(
                            CultureInfo.InvariantCulture,
                            "glTF external buffer '{0}' ({1} bytes) exceeds remaining MaxFileBytes budget ({2} bytes).",
                            uri,
                            fs.Length,
                            remaining);
                        throw new IOByteLimitException(LimitMessage);
                    }

                    var bounded = new NonClosingBoundedStream(fs, remaining, _cancel);
                    using (var ms = new MemoryStream()) {
                        byte[] chunk = new byte[16384];
                        try {
                            while (true) {
                                int n = bounded.Read(chunk, 0, chunk.Length);
                                if (n == 0)
                                    break;
                                ms.Write(chunk, 0, n);
                            }
                        } catch (OperationCanceledException) {
                            Cancelled = true;
                            throw;
                        } catch (IOByteLimitException e) {
                            LimitExceeded = true;
                            LimitMessage = e.Message;
                            throw;
                        }
                        ExtraBytesRead += bounded.BytesRead;
                        return ms.ToArray();
                    }
                }
            }

            static int TypeComponents(string type)
            {
                switch (type) {
                    case "SCALAR": return 1;
                    case "VEC2": return 2;
                    case "VEC3": return 3;
                    case "VEC4":
                    case "MAT2": return 4;
                    case "MAT3": return 9;
                    case "MAT4": return 16;
                    default: return 0;
                }
            }

            static Dictionary<string, object>? GetObj(Dictionary<string, object>? obj, string key)
            {
                if (obj == null || !obj.TryGetValue(key, out object? v))
                    return null;
                return v as Dictionary<string, object>;
            }

            static List<object> GetList(Dictionary<string, object>? obj, string key)
            {
                if (obj == null || !obj.TryGetValue(key, out object? v))
                    return EmptyList;
                return (v as List<object>) ?? EmptyList;
            }

            static readonly List<object> EmptyList = new List<object>(0);

            static string GetString(Dictionary<string, object>? obj, string key, string fallback)
            {
                if (obj == null || !obj.TryGetValue(key, out object? v))
                    return fallback;
                return (v as string) ?? fallback;
            }

            static long GetLong(Dictionary<string, object>? obj, string key, long fallback)
            {
                if (obj == null || !obj.TryGetValue(key, out object? v))
                    return fallback;
                return ToLong(v, fallback);
            }

            static long ToLong(object? v, long fallback)
            {
                if (v is double d && MathUtil.IsFinite(d)) {
                    if (d >= long.MaxValue) return long.MaxValue;
                    if (d <= long.MinValue) return long.MinValue;
                    return (long)d;
                }
                if (v is int i) return i;
                if (v is long l) return l;
                return fallback;
            }
        }

        static int ReadUpTo(Stream stream, byte[] buffer, int maxBytes, CancellationToken cancel)
        {
            int total = 0;
            while (total < maxBytes) {
                if (cancel.IsCancellationRequested)
                    throw new OperationCanceledException(cancel);
                int n = stream.Read(buffer, total, maxBytes - total);
                if (n <= 0)
                    break;
                total += n;
            }
            return total;
        }

        static void CopyToWithCancel(Stream source, Stream destination, CancellationToken cancel)
        {
            byte[] buf = new byte[16384];
            while (true) {
                if (cancel.IsCancellationRequested)
                    throw new OperationCanceledException(cancel);
                int n = source.Read(buf, 0, buf.Length);
                if (n <= 0)
                    break;
                destination.Write(buf, 0, n);
            }
        }

        static MemoryStream CopyBoundedToMemory(Stream source, CancellationToken cancel)
        {
            var ms = new MemoryStream();
            CopyToWithCancel(source, ms, cancel);
            ms.Position = 0;
            return ms;
        }

        static string? ReadLineCapturingBytes(Stream stream, MemoryStream captured)
        {
            var lineBytes = new List<byte>(64);
            while (true) {
                int b = stream.ReadByte();
                if (b < 0) {
                    if (lineBytes.Count == 0)
                        return null;
                    break;
                }
                captured.WriteByte((byte)b);
                if (b == '\n')
                    break;
                if (b != '\r')
                    lineBytes.Add((byte)b);
            }
            return Encoding.UTF8.GetString(lineBytes.ToArray());
        }

        static long SaturateAdd(long a, long b)
        {
            if (a > long.MaxValue - b)
                return long.MaxValue;
            return a + b;
        }

        static long SaturateMultiply(long a, long b)
        {
            if (a <= 0 || b <= 0)
                return 0;
            if (a > long.MaxValue / b)
                return long.MaxValue;
            return a * b;
        }
    }
}
