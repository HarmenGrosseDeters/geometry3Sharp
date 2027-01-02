#nullable enable

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Resource limits, cancellation, and format options for <see cref="BoundedMeshIO"/>.
    /// Caps are strict upper bounds (&gt;= 0); setting a cap to 0 allows zero bytes, entries, vertices, or triangles.
    /// (By contrast, <see cref="MeshReadLimits"/> on <see cref="ReadOptions.Limits"/> treats &lt;= 0 as unlimited.)
    /// When <see cref="ReadOptions.Limits"/> also sets a positive cap, the stricter of the two caps applies everywhere
    /// (early size check, stream, builder, and format readers), and either cancellation token cancels the read.
    /// </summary>
    public sealed class BoundedIOOptions
    {
        /// <summary>
        /// Maximum number of raw/compressed input bytes allowed during a read (default 256 MiB).
        /// For path reads of <c>.gltf</c> and <c>.obj</c> (with <see cref="g3.ReadOptions.ReadMaterials"/>),
        /// external <c>.bin</c> buffers and <c>.mtl</c> libraries also count against this budget.
        /// </summary>
        public long MaxFileBytes { get; set; } = 256L * 1024 * 1024;

        /// <summary>
        /// Maximum total decompressed bytes allowed across ZIP-based formats such as <c>.3mf</c> (default 256 MiB).
        /// </summary>
        public long MaxDecompressedBytes { get; set; } = 256L * 1024 * 1024;

        /// <summary>
        /// Maximum number of ZIP archive entries allowed in ZIP-based formats such as <c>.3mf</c> (default 10,000).
        /// </summary>
        public int MaxEntries { get; set; } = 10_000;

        /// <summary>
        /// Maximum total number of vertices allowed across all meshes read (default 50,000,000).
        /// For <c>.g3mesh</c> files this counts stored vertex buffer slots (including gaps left by deleted vertices).
        /// </summary>
        public long MaxVertices { get; set; } = 50_000_000L;

        /// <summary>
        /// Maximum total number of triangles allowed across all meshes read (default 100,000,000).
        /// Counts declared triangles in headers/containers and appended triangles in the builder;
        /// for <c>.g3mesh</c> files this counts stored triangle buffer slots (including gaps left by deleted triangles).
        /// </summary>
        public long MaxTriangles { get; set; } = 100_000_000L;

        /// <summary>Cancellation token checked during bounded I/O, parsing, and mesh construction.</summary>
        public CancellationToken Cancel { get; set; } = CancellationToken.None;

        /// <summary>Format-specific read options forwarded to the underlying mesh reader.</summary>
        public ReadOptions ReadOptions { get; set; } = ReadOptions.Defaults;

        /// <summary>Format-specific write options used by <see cref="BoundedMeshIO.WriteMeshToStream(Stream, string, DMesh3, BoundedIOOptions)"/>.</summary>
        public WriteOptions WriteOptions { get; set; } = WriteOptions.Defaults;
    }

    /// <summary>
    /// Structured result and diagnostics returned by <see cref="BoundedMeshIO"/> read operations.
    /// </summary>
    public sealed class MeshReadDiagnostics
    {
        /// <summary>Underlying status code and message (<see cref="IOCode.Ok"/> on success).</summary>
        public IOReadResult Result { get; }

        /// <summary>Meshes produced by the read (empty on failure, cancellation, or limit exceedance).</summary>
        public IReadOnlyList<DMesh3> Meshes { get; }

        /// <summary>Non-fatal parser and builder warnings captured during the read (capped at <see cref="BoundedMeshIO.MaxWarnings"/>).</summary>
        public IReadOnlyList<string> Warnings { get; }

        /// <summary>True when the operation was cancelled via <see cref="BoundedIOOptions.Cancel"/>.</summary>
        public bool Cancelled { get; }

        /// <summary>
        /// True when <see cref="BoundedIOOptions.MaxFileBytes"/>, <see cref="BoundedIOOptions.MaxDecompressedBytes"/>,
        /// <see cref="BoundedIOOptions.MaxEntries"/>, <see cref="BoundedIOOptions.MaxVertices"/>,
        /// <see cref="BoundedIOOptions.MaxTriangles"/>, or <see cref="MeshReadLimits.MaxElements"/> was exceeded.
        /// </summary>
        public bool LimitExceeded { get; }

        /// <summary>
        /// Total unique bytes read from the primary input stream or file, plus every external resource fetch
        /// (such as glTF <c>.bin</c> buffers or OBJ <c>mtllib</c> material files) charged against <see cref="BoundedIOOptions.MaxFileBytes"/>.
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
    /// Thin stream-hygienic wrapper around <see cref="StandardMeshReader"/> and <see cref="StandardMeshWriter"/>:
    /// leaves caller streams open, populates <see cref="ReadOptions.Limits"/>, enforces strict zero-capable caps
    /// (including <see cref="BoundedIOOptions.MaxFileBytes"/>, <see cref="BoundedIOOptions.MaxDecompressedBytes"/>,
    /// <see cref="BoundedIOOptions.MaxEntries"/>, <see cref="BoundedIOOptions.MaxVertices"/>,
    /// <see cref="BoundedIOOptions.MaxTriangles"/>, and <see cref="BoundedIOOptions.Cancel"/>),
    /// and returns structured <see cref="MeshReadDiagnostics"/> across <c>.obj</c>, <c>.stl</c>, <c>.off</c>,
    /// <c>.ply</c>, <c>.g3mesh</c>, <c>.3mf</c>, <c>.glb</c>, <c>.gltf</c>, and <c>.xyz</c>.
    /// </summary>
    public static class BoundedMeshIO
    {
        /// <summary>Maximum number of warnings recorded per read so malformed inputs cannot exhaust memory.</summary>
        public const int MaxWarnings = 1000;

        static readonly HashSet<string> SupportedFormats = new HashSet<string>(StringComparer.OrdinalIgnoreCase) {
            "obj", "stl", "off", "g3mesh", "ply", "xyz", "3mf", "gltf", "glb"
        };

        /// <summary>
        /// Read all meshes from <paramref name="path"/> via <see cref="StandardMeshReader"/> with bounded file size,
        /// archive/element caps, cancellation, and structured diagnostics. Never throws on corrupt or truncated input.
        /// Relative external references (glTF <c>.bin</c> and OBJ <c>mtllib</c>) are restricted to the file's directory
        /// and charged against <see cref="BoundedIOOptions.MaxFileBytes"/>; symbolic links inside that directory are not resolved.
        /// </summary>
        public static MeshReadDiagnostics ReadMeshesWithDiagnostics(string path, BoundedIOOptions? options = null)
        {
            if (path == null)
                throw new ArgumentNullException(nameof(path));
            if (string.IsNullOrWhiteSpace(path))
                throw new ArgumentException("File path must not be empty.", nameof(path));

            BoundedIOOptions effectiveOptions = ValidateOptions(options);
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
            try {
                fullPath = Path.GetFullPath(path);
            } catch (Exception e) {
                return FailureDiagnostics(
                    new IOReadResult(IOCode.InvalidFilenameError, "Invalid filename " + path + ": " + e.Message),
                    Array.Empty<string>(), false, false, 0);
            }

            return ReadCore(fullPath, stream: null, ext, effectiveOptions);
        }

        /// <summary>
        /// Read all meshes from <paramref name="stream"/> in format <paramref name="formatExtension"/>
        /// (with or without a single leading dot) while strictly leaving <paramref name="stream"/> open.
        /// </summary>
        public static MeshReadDiagnostics ReadMeshesWithDiagnostics(
            Stream stream,
            string formatExtension,
            BoundedIOOptions? options = null)
        {
            if (stream == null)
                throw new ArgumentNullException(nameof(stream));
            string ext = NormalizeExtension(formatExtension, nameof(formatExtension));
            BoundedIOOptions effectiveOptions = ValidateOptions(options);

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

            return ReadCore(path: null, stream, ext, effectiveOptions);
        }

        /// <summary>
        /// Read all meshes from <paramref name="path"/> and deterministically merge them into at most
        /// one mesh in <see cref="MeshReadDiagnostics.Meshes"/> with structured diagnostics.
        /// </summary>
        public static MeshReadDiagnostics ReadMergedMeshWithDiagnostics(string path, BoundedIOOptions? options = null)
        {
            BoundedIOOptions effectiveOptions = ValidateOptions(options);
            MeshReadDiagnostics diag = ReadMeshesWithDiagnostics(path, effectiveOptions);
            return MergeDiagnostics(diag, effectiveOptions);
        }

        /// <summary>
        /// Read all meshes from <paramref name="stream"/> in format <paramref name="formatExtension"/>,
        /// deterministically merge them into at most one mesh, and strictly leave <paramref name="stream"/> open.
        /// </summary>
        public static MeshReadDiagnostics ReadMergedMeshWithDiagnostics(
            Stream stream,
            string formatExtension,
            BoundedIOOptions? options = null)
        {
            BoundedIOOptions effectiveOptions = ValidateOptions(options);
            MeshReadDiagnostics diag = ReadMeshesWithDiagnostics(stream, formatExtension, effectiveOptions);
            return MergeDiagnostics(diag, effectiveOptions);
        }

        /// <summary>
        /// Write <paramref name="mesh"/> to <paramref name="stream"/> using <see cref="BoundedIOOptions.WriteOptions"/>
        /// and <see cref="BoundedIOOptions.Cancel"/>, strictly leaving <paramref name="stream"/> open.
        /// </summary>
        public static IOWriteResult WriteMeshToStream(
            Stream stream,
            string formatExtension,
            DMesh3 mesh,
            BoundedIOOptions options)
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

        static BoundedIOOptions ValidateOptions(BoundedIOOptions? options)
        {
            if (options == null)
                return new BoundedIOOptions();
            if (options.MaxFileBytes < 0)
                throw new ArgumentOutOfRangeException(nameof(options), options.MaxFileBytes, "MaxFileBytes must be non-negative.");
            if (options.MaxDecompressedBytes < 0)
                throw new ArgumentOutOfRangeException(nameof(options), options.MaxDecompressedBytes, "MaxDecompressedBytes must be non-negative.");
            if (options.MaxEntries < 0)
                throw new ArgumentOutOfRangeException(nameof(options), options.MaxEntries, "MaxEntries must be non-negative.");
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

        static MeshReadDiagnostics ReadCore(
            string? path,
            Stream? stream,
            string ext,
            BoundedIOOptions options)
        {
            ReadOptions srcRead = options.ReadOptions ?? ReadOptions.Defaults;
            MeshReadLimits? srcLimits = srcRead.Limits;
            CancellationTokenSource? linkedCts = null;
            CancellationToken cancel = options.Cancel;
            if (srcLimits != null && srcLimits.Cancel.CanBeCanceled) {
                if (cancel.CanBeCanceled) {
                    linkedCts = CancellationTokenSource.CreateLinkedTokenSource(cancel, srcLimits.Cancel);
                    cancel = linkedCts.Token;
                } else {
                    cancel = srcLimits.Cancel;
                }
            }

            FileStream? openedFile = null;
            try {
                if (cancel.IsCancellationRequested)
                    return CancelledDiagnostics(Array.Empty<string>(), 0);

                long limFile = options.MaxFileBytes == 0 ? 0L : StricterPositiveCap(options.MaxFileBytes, srcLimits != null ? srcLimits.MaxFileBytes : 0);
                long limDecomp = options.MaxDecompressedBytes == 0 ? 0L : StricterPositiveCap(options.MaxDecompressedBytes, srcLimits != null ? srcLimits.MaxDecompressedBytes : 0);
                int limEntries = options.MaxEntries == 0 ? 0 : StricterPositiveCap(options.MaxEntries, srcLimits != null ? srcLimits.MaxEntries : 0);
                long limVerts = options.MaxVertices == 0 ? 0L : StricterPositiveCap(options.MaxVertices, srcLimits != null ? srcLimits.MaxVertices : 0);
                long limTris = options.MaxTriangles == 0 ? 0L : StricterPositiveCap(options.MaxTriangles, srcLimits != null ? srcLimits.MaxTriangles : 0);
                long limElems = srcLimits != null ? srcLimits.MaxElements : 0;

                Stream inputStream;
                if (stream != null) {
                    inputStream = stream;
                } else {
                    FileShare share = ext.Equals("g3mesh", StringComparison.OrdinalIgnoreCase) ? FileShare.None : FileShare.Read;
                    try {
                        openedFile = File.Open(path!, FileMode.Open, FileAccess.Read, share);
                    } catch (Exception e) {
                        return FailureDiagnostics(
                            new IOReadResult(IOCode.FileAccessError, "Could not open file " + path + " for reading : " + e.Message),
                            Array.Empty<string>(), false, false, 0);
                    }
                    inputStream = openedFile;
                }

                if (inputStream.CanSeek) {
                    long remainingLength;
                    try {
                        remainingLength = inputStream.Length - inputStream.Position;
                    } catch (Exception e) {
                        return FailureDiagnostics(
                            new IOReadResult(IOCode.FileAccessError, "Could not inspect stream length: " + e.Message),
                            Array.Empty<string>(), false, false, 0);
                    }
                    if (remainingLength > limFile) {
                        string label = stream != null ? "Stream size" : "File size";
                        string msg = string.Format(
                            CultureInfo.InvariantCulture,
                            "{0} ({1} bytes) exceeds MaxFileBytes ({2} bytes).",
                            label,
                            remainingLength,
                            limFile);
                        return FailureDiagnostics(
                            new IOReadResult(IOCode.FileParsingError, msg),
                            Array.Empty<string>(), false, true, 0);
                    }
                }

                var limits = new MeshReadLimits {
                    MaxFileBytes = limFile,
                    MaxDecompressedBytes = limDecomp,
                    MaxEntries = limEntries,
                    MaxVertices = limVerts,
                    MaxTriangles = limTris,
                    MaxElements = limElems,
                    StrictZeroFileBytes = options.MaxFileBytes == 0,
                    StrictZeroDecompressedBytes = options.MaxDecompressedBytes == 0,
                    StrictZeroEntries = options.MaxEntries == 0,
                    StrictZeroVertices = options.MaxVertices == 0,
                    StrictZeroTriangles = options.MaxTriangles == 0,
                    Cancel = cancel
                };

                var readOptions = new ReadOptions {
                    ReadMaterials = srcRead.ReadMaterials,
                    CustomFlags = srcRead.CustomFlags,
                    AllowNonFiniteCoordinates = srcRead.AllowNonFiniteCoordinates,
                    Limits = limits
                };

                var warnings = new List<string>();
                var boundedBuilder = new BoundedDMesh3Builder(limVerts, limTris, cancel);
                var meshReader = new StandardMeshReader {
                    MeshBuilder = boundedBuilder
                };
                meshReader.warningEvent += (msg, _) => {
                    if (!string.IsNullOrEmpty(msg) && warnings.Count < MaxWarnings)
                        warnings.Add(msg);
                };

                var boundedStream = new NonClosingBoundedStream(inputStream, limFile, cancel, limits, unlimitedWhenZero: false);
                IOReadResult readResult;
                try {
                    if (stream != null) {
                        readResult = meshReader.Read(boundedStream, ext, readOptions);
                    } else {
                        readResult = meshReader.ReadPreOpened(path!, boundedStream, ext, readOptions);
                    }
                } catch (OperationCanceledException) when (
                    limits.Cancelled ||
                    boundedBuilder.Cancelled ||
                    boundedStream.Cancelled ||
                    cancel.IsCancellationRequested) {
                    return CancelledDiagnostics(warnings.AsReadOnly(), limits.BytesRead);
                } catch (IOByteLimitException e) {
                    return FailureDiagnostics(
                        new IOReadResult(IOCode.FileParsingError, e.Message),
                        warnings.AsReadOnly(), false, true, limits.BytesRead);
                } catch (IOElementLimitException e) {
                    return FailureDiagnostics(
                        new IOReadResult(IOCode.FileParsingError, e.Message),
                        warnings.AsReadOnly(), false, true, limits.BytesRead);
                } catch (Exception e) {
                    if (limits.Cancelled || boundedBuilder.Cancelled || boundedStream.Cancelled || cancel.IsCancellationRequested)
                        return CancelledDiagnostics(warnings.AsReadOnly(), limits.BytesRead);
                    if (limits.LimitExceeded || boundedBuilder.ElementLimitExceeded || boundedStream.ByteLimitExceeded) {
                        string msg = boundedBuilder.LimitMessage ?? boundedStream.LimitMessage ?? limits.LimitMessage ?? e.Message;
                        return FailureDiagnostics(
                            new IOReadResult(IOCode.FileParsingError, msg),
                            warnings.AsReadOnly(), false, true, limits.BytesRead);
                    }
                    return FailureDiagnostics(
                        new IOReadResult(IOCode.GenericReaderError, "Unknown error : exception : " + e.Message),
                        warnings.AsReadOnly(), false, false, limits.BytesRead);
                }

                long bytesRead = limits.BytesRead;
                if (limits.Cancelled || boundedBuilder.Cancelled || boundedStream.Cancelled || cancel.IsCancellationRequested)
                    return CancelledDiagnostics(warnings.AsReadOnly(), bytesRead);

                if (limits.LimitExceeded || boundedBuilder.ElementLimitExceeded || boundedStream.ByteLimitExceeded) {
                    string msg = boundedBuilder.LimitMessage ?? boundedStream.LimitMessage ?? limits.LimitMessage ?? readResult.message;
                    IOCode code = readResult.code == IOCode.Ok || readResult.code == IOCode.GenericReaderError
                        ? IOCode.FileParsingError
                        : readResult.code;
                    return FailureDiagnostics(
                        new IOReadResult(code, msg),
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
            } finally {
                openedFile?.Dispose();
                linkedCts?.Dispose();
            }
        }

        static long StricterPositiveCap(long a, long b)
        {
            if (a <= 0) return b > 0 ? b : 0;
            if (b <= 0) return a;
            return Math.Min(a, b);
        }

        static int StricterPositiveCap(int a, int b)
        {
            if (a <= 0) return b > 0 ? b : 0;
            if (b <= 0) return a;
            return Math.Min(a, b);
        }

        static MeshReadDiagnostics MergeDiagnostics(MeshReadDiagnostics diag, BoundedIOOptions options)
        {
            MeshReadLimits? srcLimits = options.ReadOptions?.Limits;
            CancellationTokenSource? linkedCts = null;
            CancellationToken cancel = options.Cancel;
            if (srcLimits != null && srcLimits.Cancel.CanBeCanceled) {
                if (cancel.CanBeCanceled) {
                    linkedCts = CancellationTokenSource.CreateLinkedTokenSource(cancel, srcLimits.Cancel);
                    cancel = linkedCts.Token;
                } else {
                    cancel = srcLimits.Cancel;
                }
            }
            try {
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
            } finally {
                linkedCts?.Dispose();
            }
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
                // else its vertices would get the (0,1,0) of a new vertex as their normal (#4438)
                if (normals && !part.HasVertexNormals) {
                    part = new DMesh3(part);
                    MeshNormals.QuickCompute(part);
                }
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

        internal sealed class IOByteLimitException : IOException
        {
            public IOByteLimitException(string message) : base(message) { }
        }

        sealed class IOElementLimitException : InvalidOperationException
        {
            public IOElementLimitException(string message) : base(message) { }
        }

        /// <summary>
        /// Non-closing bounded stream wrapper. Enforces <c>MaxFileBytes</c> on reads (optionally shared via
        /// <see cref="MeshReadLimits"/>) and caps cumulative re-reads on seekable streams at
        /// <c>max(4 * MaxFileBytes, MaxFileBytes + 65536)</c> bytes to guard against pathological seek loops.
        /// </summary>
        internal sealed class NonClosingBoundedStream : Stream
        {
            readonly Stream _inner;
            readonly long _maxFileBytes;
            readonly bool _hasByteLimit;
            readonly CancellationToken _cancel;
            readonly MeshReadLimits? _limits;
            readonly long _startPosition;
            readonly byte[] _oneByte = new byte[1];
            long _bytesRead;
            long _maxPosReached;
            long _rawBytesRead;

            public bool ByteLimitExceeded { get; private set; }
            public bool Cancelled { get; private set; }
            public string? LimitMessage { get; private set; }

            public long BytesRead => _inner.CanSeek ? _maxPosReached : _bytesRead;

            public NonClosingBoundedStream(
                Stream inner,
                long maxFileBytes,
                CancellationToken cancel,
                MeshReadLimits? limits = null,
                bool unlimitedWhenZero = false)
            {
                _inner = inner;
                _maxFileBytes = maxFileBytes;
                _hasByteLimit = !unlimitedWhenZero || maxFileBytes > 0;
                _cancel = cancel;
                _limits = limits;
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
                    if (value > long.MaxValue - _startPosition)
                        throw new IOException("Attempted to seek past Int64.MaxValue.");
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
                    int toRead = count;
                    if (_hasByteLimit) {
                        long used = _limits != null ? _limits.BytesRead : _maxPosReached;
                        long remaining = _maxFileBytes - used;
                        if (remaining < 0)
                            ThrowByteLimit(used);
                        long alreadyAhead = _maxPosReached > curOffset ? _maxPosReached - curOffset : 0;
                        if (count > alreadyAhead && remaining < count - alreadyAhead) {
                            long maxTake = alreadyAhead + remaining + 1L;
                            toRead = maxTake < count ? (int)maxTake : count;
                        }
                    }

                    int n = _inner.Read(buffer, offset, toRead);
                    if (n > 0) {
                        long endOffset = _inner.Position - _startPosition;
                        long delta = endOffset > _maxPosReached ? endOffset - _maxPosReached : 0;
                        if (endOffset > _maxPosReached)
                            _maxPosReached = endOffset;
                        _rawBytesRead += n;
                        if (_limits != null && delta > 0)
                            _limits.AddBytes(delta);
                        if (_hasByteLimit) {
                            long usedAfter = _limits != null ? _limits.BytesRead : _maxPosReached;
                            if (usedAfter > _maxFileBytes)
                                ThrowByteLimit(usedAfter);
                            long rawCap = _maxFileBytes <= (long.MaxValue - 65536L) / 4L
                                ? Math.Max(_maxFileBytes * 4L, _maxFileBytes + 65536L)
                                : long.MaxValue;
                            if (_rawBytesRead > rawCap)
                                ThrowRawReadLimit(_rawBytesRead, rawCap);
                        }
                    }
                    return n;
                } else {
                    int toRead = count;
                    if (_hasByteLimit) {
                        long used = _limits != null ? _limits.BytesRead : _bytesRead;
                        long remaining = _maxFileBytes - used;
                        if (remaining < 0)
                            ThrowByteLimit(used);
                        toRead = remaining >= count ? count : (int)(remaining + 1L);
                    }

                    int n = _inner.Read(buffer, offset, toRead);
                    if (n > 0) {
                        _bytesRead += n;
                        if (_limits != null)
                            _limits.AddBytes(n);
                        if (_hasByteLimit) {
                            long usedAfter = _limits != null ? _limits.BytesRead : _bytesRead;
                            if (usedAfter > _maxFileBytes)
                                ThrowByteLimit(usedAfter);
                        }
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
                        if (offset > long.MaxValue - _startPosition)
                            throw new IOException("Attempted to seek past Int64.MaxValue.");
                        target = _inner.Seek(_startPosition + offset, SeekOrigin.Begin);
                        break;
                    case SeekOrigin.Current: {
                        long curPos = _inner.Position;
                        long cur = curPos - _startPosition;
                        if (offset < 0 && (cur < 0 || offset < -cur))
                            throw new IOException("Attempted to seek before the beginning of the stream.");
                        if (offset > 0 && offset > long.MaxValue - curPos)
                            throw new IOException("Attempted to seek past Int64.MaxValue.");
                        target = _inner.Seek(offset, SeekOrigin.Current);
                        break;
                    }
                    case SeekOrigin.End: {
                        long innerLen = _inner.Length;
                        long len = innerLen - _startPosition;
                        if (offset < 0 && (len < 0 || offset < -len))
                            throw new IOException("Attempted to seek before the beginning of the stream.");
                        if (offset > 0 && offset > long.MaxValue - innerLen)
                            throw new IOException("Attempted to seek past Int64.MaxValue.");
                        target = _inner.Seek(innerLen + offset, SeekOrigin.Begin);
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
                if (_cancel.IsCancellationRequested || (_limits != null && _limits.Cancel.IsCancellationRequested)) {
                    Cancelled = true;
                    if (_limits != null)
                        _limits.Cancelled = true;
                    throw new OperationCanceledException(_cancel.IsCancellationRequested ? _cancel : (_limits != null ? _limits.Cancel : CancellationToken.None));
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
                if (_limits != null) {
                    _limits.LimitExceeded = true;
                    _limits.LimitMessage = LimitMessage;
                }
                throw new IOByteLimitException(LimitMessage);
            }

            void ThrowRawReadLimit(long observedRawBytes, long rawCap)
            {
                ByteLimitExceeded = true;
                LimitMessage = string.Format(
                    CultureInfo.InvariantCulture,
                    "Input stream re-read bytes ({0}) exceeded seekable read limit for MaxFileBytes ({1} bytes).",
                    observedRawBytes,
                    rawCap);
                if (_limits != null) {
                    _limits.LimitExceeded = true;
                    _limits.LimitMessage = LimitMessage;
                }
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

            public BoundedDMesh3Builder(long maxVertices, long maxTriangles, CancellationToken cancel)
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
                if (delta > _maxVertices - _vertexCount) {
                    ElementLimitExceeded = true;
                    LimitMessage = string.Format(
                        CultureInfo.InvariantCulture,
                        "Mesh vertex count exceeded MaxVertices ({0}).",
                        _maxVertices);
                    throw new IOElementLimitException(LimitMessage);
                }
                _vertexCount += delta;
            }

            void AddAndCheckTriangles(long delta)
            {
                if (delta > _maxTriangles - _triangleCount) {
                    ElementLimitExceeded = true;
                    LimitMessage = string.Format(
                        CultureInfo.InvariantCulture,
                        "Attempted triangle count exceeded MaxTriangles ({0}).",
                        _maxTriangles);
                    throw new IOElementLimitException(LimitMessage);
                }
                _triangleCount += delta;
            }
        }
    }
}
