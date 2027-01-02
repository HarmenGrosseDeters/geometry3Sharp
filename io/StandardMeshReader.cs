using System;
using System.Collections.Generic;
using System.IO;
using System.Threading;
using System.Globalization;

namespace g3
{

    /// <summary>
    /// Callback for non-fatal warnings emitted while parsing a mesh file (eg skipped faces).
    /// extra_data is currently always null in the built-in readers.
    /// </summary>
    public delegate void ParsingMessagesHandler(string message, object extra_data);


    /// <summary>
    /// A format handler registered with <see cref="StandardMeshReader"/>: reads one or more file
    /// extensions from a filename or a Stream into an <see cref="IMeshBuilder"/>.
    /// Implement this and call <see cref="StandardMeshReader.AddFormatHandler"/> to add a custom format.
    /// </summary>
    public interface MeshFormatReader
    {
        /// <summary> File extensions handled by this reader, lowercase and without the dot (eg "obj") </summary>
        List<string> SupportedExtensions { get; }
        IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler warnings);
        IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler warnings);
    }


    /// <summary>
    /// Reads mesh files, choosing the format reader from the file extension (case-insensitive). Supports:
    ///   * .obj : Wavefront OBJ (optionally with .mtl materials, see <see cref="ReadOptions.ReadMaterials"/>)
    ///   * .stl : ascii and binary STL (vertices are welded, see <see cref="STLReader"/>)
    ///   * .off : ascii OFF
    ///   * .g3mesh : internal binary format for DMesh3
    ///   * .ply : ascii and binary PLY (a file without faces is read as a point cloud: a mesh with only vertices)
    ///   * .xyz : ascii point cloud, "x y z" or "x y z nx ny nz" per line (a mesh with only vertices, see <see cref="XYZWriter"/>)
    ///   * .3mf : 3D Manufacturing Format (core spec), converted to millimeters
    ///   * .gltf / .glb : glTF 2.0
    /// 
    /// Easiest use is the static <see cref="ReadMeshes(string)"/>, which returns one mesh per object of the file, or
    /// <see cref="ReadMergedMesh(string)"/>, which returns everything as one mesh. <see cref="ReadMesh(string)"/> is for files
    /// that hold one mesh and refuses the others.
    /// To get all meshes and error details, use <see cref="ReadFile(string, ReadOptions, IMeshBuilder)"/> with a
    /// <see cref="DMesh3Builder"/> and read builder.Meshes afterwards.
    /// Read errors are returned as an <see cref="IOReadResult"/> code, exceptions thrown by format readers are
    /// caught and returned as <see cref="IOCode.GenericReaderError"/>. Coordinates are not converted
    /// (except 3MF units to millimeters).
    /// </summary>
    public class StandardMeshReader
    {
        /// <summary>
        /// If true (default), the current thread culture is set to the invariant culture while reading,
        /// so text formats parse numbers as 1.00 regardless of the OS language (eg not 1,00 in Germany).
        /// </summary>
        public bool ReadInvariantCulture = true;


        /// <summary>
        /// Connect to this to get warning messages from the format readers (eg skipped invalid faces).
        /// Warnings do not change the result code.
        /// </summary>
        public event ParsingMessagesHandler warningEvent;

        /// <summary>
        /// The various format handlers will use this IMeshBuilder to construct meshes
        /// based on the file data and read options.
        /// Default is initialized to DMesh3Builder. Meshes are appended, so after Read() the
        /// result is in eg (MeshBuilder as DMesh3Builder).Meshes.
        /// </summary>
        public IMeshBuilder MeshBuilder { get; set; }

        /// <summary>
        /// Set of format handlers
        /// </summary>
        List<MeshFormatReader> Readers = new List<MeshFormatReader>();


        /// <summary>
        /// Construct a MeshReader, optionally with default format handlers
        /// Initializes MeshBuilder to a DMesh3Builder
        /// </summary>
        public StandardMeshReader(bool bIncludeDefaultReaders = true)
        {
            Readers = new List<MeshFormatReader>();
            MeshBuilder = new DMesh3Builder();

            if ( bIncludeDefaultReaders ) {
                Readers.Add(new OBJFormatReader());
                Readers.Add(new STLFormatReader());
                Readers.Add(new OFFFormatReader());
                Readers.Add(new BinaryG3FormatReader());
                Readers.Add(new PLYFormatReader());
                Readers.Add(new XYZFormatReader());
                Readers.Add(new ThreeMFFormatReader());
                Readers.Add(new GLTFFormatReader());
            }
        }


        /// <summary>
        /// Check if extension type is supported. sExtension is without the dot (eg "ply"), case-insensitive.
        /// </summary>
        public bool SupportsFormat(string sExtension)
        {
            foreach (var reader in Readers)
                foreach (string ext in reader.SupportedExtensions)
                    if (ext.Equals(sExtension, StringComparison.OrdinalIgnoreCase))
                        return true;
            return false;
        }


        /// <summary>
        /// Add a handler for a new format. Throws an Exception if one of its extensions is already registered.
        /// </summary>
        public void AddFormatHandler(MeshFormatReader reader)
        {
            List<string> formats = reader.SupportedExtensions;
            foreach (string s in formats)
                if (SupportsFormat(s))
                    throw new Exception("StandardMeshReader.AddFormatHandler: format " + s + " is already registered!");

            Readers.Add(reader);
        }


        /// <summary>
        /// Read mesh file at path, with given Options. Result meshes are appended to the <see cref="MeshBuilder"/> property.
        /// Returns <see cref="IOCode.InvalidFilenameError"/> if the filename has no extension, <see cref="IOCode.UnknownFormatError"/>
        /// if no reader handles it, <see cref="IOCode.FileAccessError"/> if the file cannot be opened, otherwise the format reader's result.
        /// Does not throw: exceptions are returned as <see cref="IOCode.GenericReaderError"/>.
        /// </summary>
        public IOReadResult Read(string sFilename, ReadOptions options)
        {
            if (MeshBuilder == null)
                return new IOReadResult(IOCode.GenericReaderError, "MeshBuilder is null!");

            string sExtension = Path.GetExtension(sFilename);
            if ( sExtension.Length < 2 ) {
                return new IOReadResult(IOCode.InvalidFilenameError, "filename " + sFilename + " does not contain valid extension");
            }
            sExtension = sExtension.Substring(1);

            MeshFormatReader useReader = null;
            foreach (var reader in Readers) {
                foreach (string ext in reader.SupportedExtensions) {
                    if (ext.Equals(sExtension, StringComparison.OrdinalIgnoreCase))
                        useReader = reader;
                }
                if (useReader != null)
                    break;
            }
            if ( useReader == null ) 
                return new IOReadResult(IOCode.UnknownFormatError, "format " + sExtension + " is not supported");

            MeshReadLimits limits = options != null ? options.Limits : null;
            if (limits != null)
                limits.BeginRead();

            // save current culture
            var current_culture = Thread.CurrentThread.CurrentCulture;

            try {
                if (limits != null && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();

                // push invariant culture for write
                if (ReadInvariantCulture)
                    Thread.CurrentThread.CurrentCulture = CultureInfo.InvariantCulture;

                Index3i counts = builder_counts();
                var result = useReader.ReadFile(sFilename, MeshBuilder, options, on_warning);
                normalize_limit_result(ref result, limits);
                report_builder_changes(ref result, counts);

                return result;

            } catch (Exception e) {
                if (limits != null) {
                    if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    if (limits.LimitExceeded)
                        return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                }
                return new IOReadResult(IOCode.GenericReaderError, "Unknown error : exception : " + e.Message);
            } finally {
                // restore culture
                if (ReadInvariantCulture)
                    Thread.CurrentThread.CurrentCulture = current_culture;
                if (limits != null)
                    limits.EndRead();
            }
        }


        /// <summary>
        /// Read mesh from an already-opened stream while retaining <paramref name="sFilename"/> for resolving relative
        /// external files (OBJ .mtl, glTF .bin) without reopening the primary file on disk.
        /// </summary>
        internal IOReadResult ReadPreOpened(string sFilename, Stream stream, string sExtension, ReadOptions options)
        {
            if (MeshBuilder == null)
                return new IOReadResult(IOCode.GenericReaderError, "MeshBuilder is null!");
            MeshFormatReader useReader = find_reader(sExtension);
            if (useReader == null)
                return new IOReadResult(IOCode.UnknownFormatError, "format " + sExtension + " is not supported");

            MeshReadLimits limits = options != null ? options.Limits : null;
            if (limits != null)
                limits.BeginRead();

            var current_culture = Thread.CurrentThread.CurrentCulture;
            try {
                if (limits != null && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();

                if (ReadInvariantCulture)
                    Thread.CurrentThread.CurrentCulture = CultureInfo.InvariantCulture;

                Index3i counts = builder_counts();
                IOReadResult result;
                if (useReader is OBJFormatReader objReader)
                    result = objReader.ReadFromStreamWithPath(stream, sFilename, MeshBuilder, options, on_warning);
                else if (useReader is GLTFFormatReader gltfReader)
                    result = gltfReader.ReadFromStreamWithPath(stream, sFilename, MeshBuilder, options, on_warning);
                else
                    result = useReader.ReadFile(stream, MeshBuilder, options, on_warning);
                normalize_limit_result(ref result, limits);
                report_builder_changes(ref result, counts);
                return result;
            } catch (Exception e) {
                if (limits != null) {
                    if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    if (limits.LimitExceeded)
                        return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                }
                return new IOReadResult(IOCode.GenericReaderError, "Unknown error : exception : " + e.Message);
            } finally {
                if (ReadInvariantCulture)
                    Thread.CurrentThread.CurrentCulture = current_culture;
                if (limits != null)
                    limits.EndRead();
            }
        }

        MeshFormatReader find_reader(string sExtension)
        {
            MeshFormatReader useReader = null;
            foreach (var reader in Readers) {
                foreach (string ext in reader.SupportedExtensions) {
                    if (ext.Equals(sExtension, StringComparison.OrdinalIgnoreCase))
                        useReader = reader;
                }
                if (useReader != null)
                    break;
            }
            return useReader;
        }


        /// <summary>
        /// Read mesh from a Stream, in the format given by sExtension (without the dot, eg "glb").
        /// Result meshes are appended to the <see cref="MeshBuilder"/> property. The STL reader seeks in the stream,
        /// so use a seekable stream there. External files (OBJ .mtl, glTF .bin buffers) cannot be loaded from a stream.
        /// Does not throw: exceptions are returned as <see cref="IOCode.GenericReaderError"/>.
        /// </summary>
        public IOReadResult Read(Stream stream, string sExtension, ReadOptions options)
        {
            if (MeshBuilder == null)
                return new IOReadResult(IOCode.GenericReaderError, "MeshBuilder is null!");
            MeshFormatReader useReader = find_reader(sExtension);
            if (useReader == null)
                return new IOReadResult(IOCode.UnknownFormatError, "format " + sExtension + " is not supported");

            MeshReadLimits limits = options != null ? options.Limits : null;
            bool callerBounded = stream is BoundedMeshIO.NonClosingBoundedStream;
            if (limits != null)
                limits.BeginRead();

            // save current culture
            var current_culture = Thread.CurrentThread.CurrentCulture;

            try {
                bool wrapStream = false;
                if (limits != null && !callerBounded) {
                    if (limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    if (limits.HasFileBytesLimit && stream != null && stream.CanSeek) {
                        long remaining = stream.Length - stream.Position;
                        if (remaining > limits.EffectiveFileBytesCap)
                            return limits.Exceed("Stream size ({0} bytes) exceeds MaxFileBytes ({1} bytes).", remaining, limits.EffectiveFileBytesCap);
                    }
                    wrapStream = stream != null;
                }

                // push invariant culture for write
                if (ReadInvariantCulture)
                    Thread.CurrentThread.CurrentCulture = CultureInfo.InvariantCulture;

                Index3i counts = builder_counts();
                IOReadResult result;
                if (wrapStream) {
                    using (var bounded = new BoundedMeshIO.NonClosingBoundedStream(stream, limits.EffectiveFileBytesCap, limits.Cancel, limits, unlimitedWhenZero: !limits.StrictZeroFileBytes))
                        result = useReader.ReadFile(bounded, MeshBuilder, options, on_warning);
                } else {
                    result = useReader.ReadFile(stream, MeshBuilder, options, on_warning);
                }
                normalize_limit_result(ref result, limits);
                report_builder_changes(ref result, counts);

                return result;

            } catch (Exception e) {
                if (limits != null) {
                    if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    if (limits.LimitExceeded)
                        return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                }
                return new IOReadResult(IOCode.GenericReaderError, "Unknown error : exception : " + e.Message);
            } finally {
                // restore culture
                if (ReadInvariantCulture)
                    Thread.CurrentThread.CurrentCulture = current_culture;
                if (limits != null)
                    limits.EndRead();
            }
        }





        // what the builder has counted so far: (triangles it left out, vertices it doubled, repeated triangles it kept once)
        Index3i builder_counts()
        {
            return (MeshBuilder is DMesh3Builder b) ? new Index3i(b.RefusedTriangles, b.DoubledVertices, b.DiscardedDuplicates) : Index3i.Zero;
        }

        // a read whose mesh is not what the file says must not look like it: warning and result message say what differs
        void report_builder_changes(ref IOReadResult result, Index3i before)
        {
            if (result.code != IOCode.Ok)
                return;
            Index3i n = builder_counts();
            if (n.a > before.a)
                report(ref result, (n.a - before.a) + " triangles are missing from the mesh: they name a vertex that does not exist");
            if (n.b > before.b)
                report(ref result, (n.b - before.b) + " vertices were doubled: a vertex can have at most 32766 triangles, so the mesh has an open seam there");
            if (n.c > before.c)
                report(ref result, (n.c - before.c) + " triangles repeat an earlier one (same corners, same direction) and are in the mesh once");
        }

        void report(ref IOReadResult result, string message)
        {
            on_warning(message, null);
            result.message = (result.message == "(no message)") ? message : result.message + "; " + message;
        }


        static void normalize_limit_result(ref IOReadResult result, MeshReadLimits limits)
        {
            if (limits == null)
                return;
            if (limits.Cancelled || limits.Cancel.IsCancellationRequested) {
                result = limits.CancelRead();
                return;
            }
            if (limits.LimitExceeded && (result.code == IOCode.Ok || result.code == IOCode.GenericReaderError)) {
                result = new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? result.message);
            }
        }

        /// <summary>
        /// Open file and call readF on the stream. Only a failure to open the file is reported
        /// as FileAccessError, exceptions thrown by readF are reported as GenericReaderError.
        /// </summary>
        internal static IOReadResult ReadFileStream(string sFilename, FileShare share, Func<Stream, IOReadResult> readF)
        {
            return ReadFileStream(sFilename, share, null, readF);
        }

        internal static IOReadResult ReadFileStream(string sFilename, FileShare share, ReadOptions options, Func<Stream, IOReadResult> readF)
        {
            MeshReadLimits limits = options != null ? options.Limits : null;
            if (limits != null && limits.Cancel.IsCancellationRequested)
                return limits.CancelRead();

            FileStream stream;
            try {
                stream = File.Open(sFilename, FileMode.Open, FileAccess.Read, share);
            } catch (Exception e) {
                return new IOReadResult(IOCode.FileAccessError, "Could not open file " + sFilename + " for reading : " + e.Message);
            }
            using (stream) {
                try {
                    if (limits != null) {
                        if (limits.HasFileBytesLimit && stream.CanSeek && stream.Length > limits.EffectiveFileBytesCap)
                            return limits.Exceed("File size ({0} bytes) exceeds MaxFileBytes ({1} bytes).", stream.Length, limits.EffectiveFileBytesCap);
                        using (var bounded = new BoundedMeshIO.NonClosingBoundedStream(stream, limits.EffectiveFileBytesCap, limits.Cancel, limits, unlimitedWhenZero: !limits.StrictZeroFileBytes)) {
                            IOReadResult res = readF(bounded);
                            normalize_limit_result(ref res, limits);
                            return res;
                        }
                    }
                    return readF(stream);
                } catch (Exception e) {
                    if (limits != null) {
                        if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                            return limits.CancelRead();
                        if (limits.LimitExceeded)
                            return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                    }
                    return new IOReadResult(IOCode.GenericReaderError, "Error reading file " + sFilename + " : " + e.Message);
                }
            }
        }


        /// <summary>
        /// Read mesh file using options and builder, with the default format readers. You must provide your own Builder
        /// here because the reader is not returned. Use a <see cref="DMesh3Builder"/> to get all meshes in the file
        /// (builder.Meshes). See <see cref="Read(string, ReadOptions)"/> for the result codes.
        /// </summary>
        static public IOReadResult ReadFile(string sFilename, ReadOptions options, IMeshBuilder builder)
        {
            StandardMeshReader reader = new StandardMeshReader();
            reader.MeshBuilder = builder;
            return reader.Read(sFilename, options);
        }

        /// <summary>
        /// Read mesh from a Stream using options and builder, in the format given by sExtension (without the dot).
        /// You must provide your own Builder here because the reader is not returned.
        /// See <see cref="Read(Stream, string, ReadOptions)"/>.
        /// </summary>
        static public IOReadResult ReadFile(Stream stream, string sExtension, ReadOptions options, IMeshBuilder builder)
        {
            StandardMeshReader reader = new StandardMeshReader();
            reader.MeshBuilder = builder;
            return reader.Read(stream, sExtension, options);
        }




        /// <summary>
        /// The mesh of a file that holds one mesh, with default options. It refuses with a <see cref="NotSupportedException"/>:
        /// .3mf, .gltf and .glb files, which are made to hold several objects (also a file that holds one), and any other file
        /// that holds several meshes with vertices (eg ASCII STL with several solids, or a .g3mesh written with several meshes).
        /// Use <see cref="ReadMeshes(string)"/> (one mesh per object) or <see cref="ReadMergedMesh(string)"/> (all as one) for these.
        /// Returns null if the read failed (the error code is discarded; use <see cref="ReadFile(string, ReadOptions, IMeshBuilder)"/>
        /// to get it). Throws ArgumentOutOfRangeException if the file was read successfully but contains no mesh.
        /// Content that is not read gives a warning, which this overload discards: see <see cref="ReadMesh(string, ParsingMessagesHandler)"/>.
        /// Up to 1.0.324 this returned the first mesh of any file and dropped the others without a message.
        /// </summary>
        static public DMesh3 ReadMesh(string sFilename)
        {
            return ReadMesh(sFilename, (ParsingMessagesHandler)null);
        }

        /// <summary>
        /// As <see cref="ReadMesh(string)"/>. warnings (may be null) is called with each reader warning, eg that bytes after the declared triangles
        /// of a binary STL are ignored; see <see cref="warningEvent"/>.
        /// </summary>
        static public DMesh3 ReadMesh(string sFilename, ParsingMessagesHandler warnings)
        {
            refuse_object_formats(Path.GetExtension(sFilename).TrimStart('.'));
            return the_one_mesh(ReadMeshes(sFilename, warnings));
        }

        /// <summary>
        /// As <see cref="ReadMesh(string)"/>, from a stream in the format sExtension (without the dot, eg "ply").
        /// </summary>
        static public DMesh3 ReadMesh(Stream stream, string sExtension)
        {
            return ReadMesh(stream, sExtension, null);
        }

        /// <summary> As <see cref="ReadMesh(string, ParsingMessagesHandler)"/>, from a stream in the format sExtension. </summary>
        static public DMesh3 ReadMesh(Stream stream, string sExtension, ParsingMessagesHandler warnings)
        {
            refuse_object_formats(sExtension);
            return the_one_mesh(ReadMeshes(stream, sExtension, warnings));
        }

        const string UseInstead = " Use StandardMeshReader.ReadMeshes (one mesh per object) or ReadMergedMesh (all objects as one mesh).";

        static void refuse_object_formats(string sExtension)
        {
            foreach (string format in new[] { "3mf", "gltf", "glb" })
                if (format.Equals(sExtension, StringComparison.OrdinalIgnoreCase))
                    throw new NotSupportedException("StandardMeshReader.ReadMesh does not read ." + format + " files, which can hold several objects." + UseInstead);
        }

        // ReadMesh: a file without a mesh throws ArgumentOutOfRangeException, as in 1.0.324
        static DMesh3 the_one_mesh(List<DMesh3> meshes)
        {
            if (meshes == null)
                return null;
            DMesh3 found = null;
            int n = 0;
            foreach (DMesh3 mesh in meshes) {
                if (mesh.VertexCount > 0) {
                    found = mesh;
                    ++n;
                }
            }
            if (n > 1)
                throw new NotSupportedException("StandardMeshReader.ReadMesh: the file holds " + n + " meshes." + UseInstead);
            return found ?? meshes[0];
        }


        /// <summary>
        /// All meshes of the file, in file order, with default options (eg one per 3MF build item, glTF node with a mesh or STL solid).
        /// Returns null if the read failed (use <see cref="ReadFile(string, ReadOptions, IMeshBuilder)"/> to get the error code).
        /// </summary>
        static public List<DMesh3> ReadMeshes(string sFilename)
        {
            return ReadMeshes(sFilename, (ParsingMessagesHandler)null);
        }

        /// <summary> As <see cref="ReadMeshes(string)"/>; warnings (may be null) is called with each reader warning. </summary>
        static public List<DMesh3> ReadMeshes(string sFilename, ParsingMessagesHandler warnings)
        {
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader() { MeshBuilder = builder };
            reader.warningEvent += warnings;
            return (reader.Read(sFilename, ReadOptions.Defaults).code == IOCode.Ok) ? builder.Meshes : null;
        }

        /// <summary> As <see cref="ReadMeshes(string)"/>, from a stream in the format sExtension (without the dot). </summary>
        static public List<DMesh3> ReadMeshes(Stream stream, string sExtension)
        {
            return ReadMeshes(stream, sExtension, null);
        }

        /// <summary> As <see cref="ReadMeshes(string, ParsingMessagesHandler)"/>, from a stream in the format sExtension. </summary>
        static public List<DMesh3> ReadMeshes(Stream stream, string sExtension, ParsingMessagesHandler warnings)
        {
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader() { MeshBuilder = builder };
            reader.warningEvent += warnings;
            return (reader.Read(stream, sExtension, ReadOptions.Defaults).code == IOCode.Ok) ? builder.Meshes : null;
        }

        /// <summary>
        /// Everything in the file as one mesh, with default options. A file with one mesh gives that mesh, unchanged. Several
        /// meshes are appended in file order without welding; the triangle groups are renumbered from 0 so that no two parts
        /// share one (a part without groups becomes one group, a triangle without a group stays without). Vertex normals, colors
        /// and UVs are kept where any part has them: the vertices of a part without normals get normals computed from its
        /// triangles (zero for a vertex without one), those of a part without colors or UVs get white or UV (0,0); materials and
        /// metadata of the parts are not kept.
        /// Returns null if the read failed or the file holds no mesh.
        /// </summary>
        static public DMesh3 ReadMergedMesh(string sFilename)
        {
            return ReadMergedMesh(sFilename, (ParsingMessagesHandler)null);
        }

        /// <summary> As <see cref="ReadMergedMesh(string)"/>; warnings (may be null) is called with each reader warning. </summary>
        static public DMesh3 ReadMergedMesh(string sFilename, ParsingMessagesHandler warnings)
        {
            return merge(ReadMeshes(sFilename, warnings));
        }

        /// <summary> As <see cref="ReadMergedMesh(string)"/>, from a stream in the format sExtension (without the dot). </summary>
        static public DMesh3 ReadMergedMesh(Stream stream, string sExtension)
        {
            return ReadMergedMesh(stream, sExtension, null);
        }

        /// <summary> As <see cref="ReadMergedMesh(string, ParsingMessagesHandler)"/>, from a stream in the format sExtension. </summary>
        static public DMesh3 ReadMergedMesh(Stream stream, string sExtension, ParsingMessagesHandler warnings)
        {
            return merge(ReadMeshes(stream, sExtension, warnings));
        }

        static DMesh3 merge(List<DMesh3> parts)
        {
            if (parts == null || parts.Count == 0)
                return null;
            if (parts.Count == 1)
                return parts[0];
            bool normals = false, colors = false, uvs = false;
            foreach (DMesh3 part in parts) {
                normals |= part.HasVertexNormals;
                colors |= part.HasVertexColors;
                uvs |= part.HasVertexUVs;
            }
            DMesh3 merged = new DMesh3(normals, colors, uvs, true);
            int nextGroup = 0;
            for (int pi = 0; pi < parts.Count; ++pi) {
                DMesh3 part = parts[pi];
                // else its vertices would get the (0,1,0) of a new vertex as their normal (#4438)
                if (normals && !part.HasVertexNormals) {
                    part = new DMesh3(part);
                    MeshNormals.QuickCompute(part);
                }
                var groups = new Dictionary<int, int>();
                int[] map = new int[part.MaxVertexID];
                foreach (int vid in part.VertexIndices())
                    map[vid] = merged.AppendVertex(part.GetVertexAll(vid));
                foreach (int tid in part.TriangleIndices()) {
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


        private void on_warning(string message, object extra_data)
        {
            if (warningEvent != null)
                warningEvent(message, extra_data);
        }
    }



    /// <summary>
    /// MeshFormatReader impl for OBJ, using <see cref="OBJReader"/>. When reading by filename with
    /// ReadOptions.ReadMaterials, .mtl files are searched in the directory of the .obj file.
    /// </summary>
    public class OBJFormatReader : MeshFormatReader
    {
        public List<string> SupportedExtensions { get {
                return new List<string>() { "obj" };
            }
        }


        public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            return StandardMeshReader.ReadFileStream(sFilename, FileShare.Read, options, (stream) => ReadFromStreamWithPath(stream, sFilename, builder, options, messages));
        }

        internal IOReadResult ReadFromStreamWithPath(Stream stream, string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            OBJReader reader = new OBJReader();
            if (options != null && options.ReadMaterials)
                reader.MTLFileSearchPaths.Add(Path.GetDirectoryName(sFilename));
            reader.warningEvent += messages;
            return reader.Read(new StreamReader(stream), options, builder);
        }

        public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            OBJReader reader = new OBJReader();
            reader.warningEvent += messages;
            var result = reader.Read(new StreamReader(stream), options, builder);
            return result;
        }
    }



    /// <summary>
    /// MeshFormatReader impl for STL, using <see cref="STLReader"/>. Ascii or binary is detected from the
    /// first bytes of the stream (the stream must be seekable unless <see cref="ReadOptions.Limits"/> is set).
    /// </summary>
    public class STLFormatReader : MeshFormatReader
    {
        public List<string> SupportedExtensions { get {
                return new List<string>() { "stl" };
            }
        }


        public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            return StandardMeshReader.ReadFileStream(sFilename, FileShare.Read, options, (stream) => ReadFile(stream, builder, options, messages));
        }

        // Is position start inside an STL file that begins at position 0? A binary one that reaches past start, or a text one with a
        // corner of a facet before start and no "solid" at start (so not a second file behind the first). Leaves the stream at start
        static bool stands_inside_stl(Stream stream, long start)
        {
            try {
                // (a whole binary file from start to the end: eg behind another file, where a binary header seldom says "solid")
                if (binary_length(stream, start) == stream.Length - start)
                    return false;
                long first = binary_length(stream, 0);
                if (start < first && first <= stream.Length)
                    return true;
                stream.Seek(start, SeekOrigin.Begin);
                if (next_word_is(stream, "solid"))
                    return false;
                stream.Seek(0, SeekOrigin.Begin);
                if (next_word_is(stream, "solid") == false)
                    return false;
                // (the first line names the solid and may hold any word)
                const string corner = "vertex";
                int matched = 0;
                bool pastFirstLine = false;
                while (stream.Position < start) {
                    int c = stream.ReadByte();
                    if (c <= 0)
                        return false;       // (the end, or binary data: not one text file up to start)
                    pastFirstLine |= c == '\n' || c == '\r';
                    matched = pastFirstLine && char.ToLowerInvariant((char)c) == corner[matched] ? matched + 1 : 0;
                    if (matched == corner.Length)
                        return true;
                }
                return false;
            } finally {
                stream.Seek(start, SeekOrigin.Begin);
            }
        }

        // the length of a binary STL that begins at position at, by its triangle count; -1 if no header fits there
        static long binary_length(Stream stream, long at)
        {
            if (stream.Length - at < 84)
                return -1;
            byte[] count = new byte[4];
            stream.Seek(at + 80, SeekOrigin.Begin);
            if (stream.Read(count, 0, 4) != 4)
                return -1;
            return 84 + 50L * (uint)(count[0] | (count[1] << 8) | (count[2] << 16) | (count[3] << 24));
        }

        // after white space and a byte order mark
        static bool next_word_is(Stream stream, string word)
        {
            int c = stream.ReadByte();
            while (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == 0xEF || c == 0xBB || c == 0xBF)
                c = stream.ReadByte();
            for (int i = 0; i < word.Length; ++i, c = stream.ReadByte())
                if (c < 0 || char.ToLowerInvariant((char)c) != word[i])
                    return false;
            return true;
        }

        public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            MeshReadLimits limits = options != null ? options.Limits : null;
            if (limits != null)
                limits.BeginRead();
            MemoryStream bufferedCopy = null;
            try {
                bool alreadyBounded = stream is BoundedMeshIO.NonClosingBoundedStream;
                if (limits != null && !alreadyBounded && stream.CanSeek && limits.HasFileBytesLimit) {
                    long remaining = stream.Length - stream.Position;
                    if (remaining > limits.EffectiveFileBytesCap)
                        return limits.Exceed("Stream size ({0} bytes) exceeds MaxFileBytes ({1} bytes).", remaining, limits.EffectiveFileBytesCap);
                }
                if (limits != null && !stream.CanSeek) {
                    if (limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    bufferedCopy = new MemoryStream();
                    byte[] buf = new byte[65536];
                    while (true) {
                        if (limits.Cancel.IsCancellationRequested)
                            return limits.CancelRead();
                        int toRead = buf.Length;
                        if (!alreadyBounded && limits.HasFileBytesLimit) {
                            long remaining = limits.EffectiveFileBytesCap - limits.BytesRead;
                            if (remaining < 0)
                                return limits.Exceed("Stream size exceeded MaxFileBytes ({0} bytes).", limits.EffectiveFileBytesCap);
                            toRead = remaining >= buf.Length ? buf.Length : (int)(remaining + 1L);
                        }
                        int n = stream.Read(buf, 0, toRead);
                        if (n <= 0)
                            break;
                        if (!alreadyBounded) {
                            limits.AddBytes(n);
                            if (limits.HasFileBytesLimit && limits.BytesRead > limits.EffectiveFileBytesCap)
                                return limits.Exceed("Stream size ({0} bytes) exceeded MaxFileBytes ({1} bytes).", limits.BytesRead, limits.EffectiveFileBytesCap);
                        }
                        bufferedCopy.Write(buf, 0, n);
                    }
                    bufferedCopy.Position = 0;
                    stream = bufferedCopy;
                }

                if (limits != null && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();

                // detect binary STL
                //BinaryReader binReader = new BinaryReader(stream);
                //byte[] header = binReader.ReadBytes(80);
                // (the file need not begin where the stream does. A stream at its end, eg written and not rewound, is read as a whole)
                if (stream.CanSeek && stream.Position >= stream.Length)
                    stream.Position = 0;
                long start = stream.Position;
                // (what is left of a file that was partly read can read as a smaller mesh, without a mark)
                if (start > 0 && stream.CanSeek && stands_inside_stl(stream, start))
                    return new IOReadResult(IOCode.FileParsingError, "the stream does not stand at the start of an STL file but inside the one "
                        + "that begins at position 0; set Position to where the file begins");
                bool bIsBinary = Util.IsBinaryStream(stream, 500);

                // [RMS] Thingi10k includes some files w/ unicode string in ascii header...
                //   How can we detect this? can we check that each character is a character?
                //string sUTF8 = System.Text.Encoding.UTF8.GetString(header);
                //string sAscii = System.Text.Encoding.ASCII.GetString(header);
                //if (sUTF8.Contains("solid") == false && sAscii.Contains("solid") == false)
                //    bIsBinary = true;

                // if first 80 bytes contain non-text chars, probably a binary file
                //if (Util.IsTextString(header) == false)
                //    bIsBinary = true;
                //// if we don't see "solid" string in first 80 chars, probably binary
                //if (bIsBinary == false) {
                //    string sText = System.Text.Encoding.ASCII.GetString(header);
                //    if (sText.Contains("solid") == false)
                //        bIsBinary = true;
                //}

                // a file whose length is exactly 84 + 50 x the triangle count of bytes 80..83 is binary, whatever its first 500 bytes hold
                // (a text header "solid ..." and bytes that are all printable: #1897)
                if (bIsBinary == false && stream.CanSeek && stream.Length - start >= 84) {
                    stream.Seek(start + 80, SeekOrigin.Begin);
                    byte[] countBytes = new byte[4];
                    if (stream.Read(countBytes, 0, 4) == 4 && stream.Length - start == 84 + 50L * (uint)(countBytes[0] | (countBytes[1] << 8) | (countBytes[2] << 16) | (countBytes[3] << 24)))
                        bIsBinary = true;
                }

                stream.Seek(start, SeekOrigin.Begin); // reset stream

                STLReader reader = new STLReader();
                reader.warningEvent += messages;
                IOReadResult result = (bIsBinary) ?
                    reader.Read(new BinaryReader(stream), options, builder) :
                    reader.Read(new StreamReader(stream), options, builder);

                return result;
            } finally {
                if (bufferedCopy != null)
                    bufferedCopy.Dispose();
                if (limits != null)
                    limits.EndRead();
            }
        }

    }




    /// <summary>
    /// MeshFormatReader impl for ascii OFF
    /// </summary>
    public class OFFFormatReader : MeshFormatReader
    {
        public List<string> SupportedExtensions { get {
                return new List<string>() { "off" };
            }
        }


        public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            return StandardMeshReader.ReadFileStream(sFilename, FileShare.Read, options, (stream) => ReadFile(stream, builder, options, messages));
        }

        public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            OFFReader reader = new OFFReader();
            reader.warningEvent += messages;
            var result = reader.Read(new StreamReader(stream), options, builder);
            return result;
        }
    }



    /// <summary>
    /// MeshFormatReader impl for ascii XYZ point clouds (a mesh without triangles)
    /// </summary>
    public class XYZFormatReader : MeshFormatReader
    {
        public List<string> SupportedExtensions { get {
                return new List<string>() { "xyz" };
            }
        }

        public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            return StandardMeshReader.ReadFileStream(sFilename, FileShare.Read, options, (stream) => ReadFile(stream, builder, options, messages));
        }

        public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            XYZReader reader = new XYZReader();
            reader.warningEvent += messages;
            return reader.Read(new StreamReader(stream), options, builder);
        }
    }



    /// <summary>
    /// MeshFormatReader impl for g3mesh, using <see cref="BinaryG3Reader"/>
    /// </summary>
    public class BinaryG3FormatReader : MeshFormatReader
    {
        public List<string> SupportedExtensions {
            get {
                return new List<string>() { "g3mesh" };
            }
        }

        public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            return StandardMeshReader.ReadFileStream(sFilename, FileShare.None, options, (stream) => ReadFile(stream, builder, options, messages));
        }

        public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            BinaryG3Reader reader = new BinaryG3Reader();
            //reader.warningEvent += messages;
            IOReadResult result = reader.Read(new BinaryReader(stream), options, builder);
            return result;
        }

    }



    /// <summary>
    /// MeshFormatReader impl for PLY (ascii and binary), using <see cref="PLYReader"/>
    /// </summary>
    public class PLYFormatReader : MeshFormatReader
    {
        public List<string> SupportedExtensions { get {
                return new List<string>() { "ply" };
            }
        }

        public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            return StandardMeshReader.ReadFileStream(sFilename, FileShare.Read, options, (stream) => ReadFile(stream, builder, options, messages));
        }

        public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            PLYReader reader = new PLYReader();
            reader.warningEvent += messages;
            return reader.Read(new BinaryReader(new BufferedStream(stream)), options, builder);
        }
    }



    /// <summary>
    /// MeshFormatReader impl for 3MF, using <see cref="ThreeMFReader"/> with its defaults
    /// (one mesh per build item, converted to millimeters)
    /// </summary>
    public class ThreeMFFormatReader : MeshFormatReader
    {
        public List<string> SupportedExtensions { get {
                return new List<string>() { "3mf" };
            }
        }

        public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            return StandardMeshReader.ReadFileStream(sFilename, FileShare.Read, options, (stream) => ReadFile(stream, builder, options, messages));
        }

        public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            ThreeMFReader reader = new ThreeMFReader();
            reader.warningEvent += messages;
            IOReadResult result = reader.Read(stream, options, builder);
            if (result.code == IOCode.Ok) {
                if (reader.Extensions.PropertyGroups.Count > 0) {
                    messages?.Invoke("3MF: colours and base materials are not in the meshes read this way; "
                        + "ThreeMFReader gives them in Extensions", null);
                }
                bool hasTriangleSets = false;
                for (int i = 0; i < reader.Extensions.Meshes.Count; ++i) {
                    if (reader.Extensions.Meshes[i].TriangleSets.Count > 0) {
                        hasTriangleSets = true;
                        break;
                    }
                }
                if (hasTriangleSets) {
                    messages?.Invoke("3MF: triangle sets are not in the meshes read this way; "
                        + "ThreeMFReader gives them in Extensions", null);
                }
            }
            return result;
        }
    }



    /// <summary>
    /// MeshFormatReader impl for glTF 2.0 (.gltf and .glb), using <see cref="GLTFReader"/> with its defaults
    /// (one mesh per scene node that references a mesh, node transforms applied). When reading by filename,
    /// external buffers are loaded from relative paths in the directory of the .gltf file or below it (not ../).
    /// ReadOptions.AllowNonFiniteCoordinates and ReadOptions.Limits are honored.
    /// </summary>
    public class GLTFFormatReader : MeshFormatReader
    {
        public List<string> SupportedExtensions { get {
                return new List<string>() { "gltf", "glb" };
            }
        }

        public IOReadResult ReadFile(string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            return StandardMeshReader.ReadFileStream(sFilename, FileShare.Read, options, (stream) => ReadFromStreamWithPath(stream, sFilename, builder, options, messages));
        }

        internal IOReadResult ReadFromStreamWithPath(Stream stream, string sFilename, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            string dir = Path.GetDirectoryName(Path.GetFullPath(sFilename));
            MeshReadLimits limits = options != null ? options.Limits : null;
            return read(stream, builder, options, messages, (uri) => read_relative(dir, uri, limits), limits != null);
        }

        // external buffers (.bin files) cannot be resolved when reading from a stream
        public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
        {
            return read(stream, builder, options, messages, null, false);
        }

        // buffers must be relative paths to files in the directory of the .gltf file or below it; absolute paths,
        // other URI schemes (http:, file:) and paths that leave the directory (../) are not read, so a file cannot pull
        // in arbitrary local files (eg ../../home/user/.ssh/id_rsa or ../../dev/zero) as buffer data. Symbolic links
        // are not resolved: a linked subdirectory is trusted.
        static byte[] read_relative(string dir, string uri, MeshReadLimits limits)
        {
            if (limits != null && limits.Cancel.IsCancellationRequested) {
                limits.Cancelled = true;
                throw new OperationCanceledException(limits.Cancel);
            }
            if (Path.IsPathRooted(uri) || uri.Contains(":"))
                throw new IOException("only relative buffer paths are supported: " + uri);
            string root = dir.EndsWith(Path.DirectorySeparatorChar.ToString()) ? dir : dir + Path.DirectorySeparatorChar;
            string path = Path.GetFullPath(Path.Combine(root, uri));
            // Windows paths are case-insensitive (../Model/x.bin from inside model stays inside)
            StringComparison cmp = (Path.DirectorySeparatorChar == '\\') ? StringComparison.OrdinalIgnoreCase : StringComparison.Ordinal;
            if (path.StartsWith(root, cmp) == false)
                throw new IOException("buffer paths outside the directory of the glTF file are not read: " + uri);
            if (limits == null)
                return File.ReadAllBytes(path);

            using (FileStream fs = File.Open(path, FileMode.Open, FileAccess.Read, FileShare.Read))
            using (var ms = new MemoryStream()) {
                byte[] buf = new byte[65536];
                while (true) {
                    if (limits.Cancel.IsCancellationRequested) {
                        limits.Cancelled = true;
                        throw new OperationCanceledException(limits.Cancel);
                    }
                    int toRead = buf.Length;
                    if (limits.HasFileBytesLimit) {
                        long remaining = limits.EffectiveFileBytesCap - limits.BytesRead;
                        if (remaining < 0) {
                            limits.LimitExceeded = true;
                            limits.LimitMessage = string.Format(CultureInfo.InvariantCulture,
                                "External glTF buffer '{0}' exceeded MaxFileBytes ({1} bytes).", uri, limits.EffectiveFileBytesCap);
                            throw new BoundedMeshIO.IOByteLimitException(limits.LimitMessage);
                        }
                        toRead = remaining >= buf.Length ? buf.Length : (int)(remaining + 1L);
                    }
                    int n = fs.Read(buf, 0, toRead);
                    if (n <= 0)
                        break;
                    limits.AddBytes(n);
                    if (limits.HasFileBytesLimit && limits.BytesRead > limits.EffectiveFileBytesCap) {
                        limits.LimitExceeded = true;
                        limits.LimitMessage = string.Format(CultureInfo.InvariantCulture,
                            "External glTF buffer '{0}' exceeded MaxFileBytes ({1} bytes > {2} bytes).", uri, limits.BytesRead, limits.EffectiveFileBytesCap);
                        throw new BoundedMeshIO.IOByteLimitException(limits.LimitMessage);
                    }
                    ms.Write(buf, 0, n);
                }
                return ms.ToArray();
            }
        }

        IOReadResult read(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages, Func<string, byte[]> resolve, bool resolveChargesLimits)
        {
            GLTFReader reader = new GLTFReader() { ResolveUri = resolve, ResolveUriChargesLimits = resolveChargesLimits };
            reader.warningEvent += messages;
            return reader.Read(stream, options ?? ReadOptions.Defaults, builder);
        }
    }


}
