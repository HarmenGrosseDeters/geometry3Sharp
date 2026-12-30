using System;
using System.Globalization;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.IO;
using System.Threading;

namespace g3
{

    /// <summary>
    /// Status code returned by mesh readers and writers in <see cref="IOReadResult"/> and <see cref="IOWriteResult"/>.
    /// The mesh I/O classes report most failures through these codes instead of throwing,
    /// so always check that the code is <see cref="Ok"/>.
    /// </summary>
    public enum IOCode
    {
        /// <summary> Success </summary>
        Ok = 0,

        /// <summary> File could not be opened (or a referenced file, eg a glTF .bin buffer, could not be read) </summary>
        FileAccessError = 1,
        /// <summary> No reader/writer is registered for the file extension </summary>
        UnknownFormatError = 2,
        /// <summary> Format is recognized but this variant or feature is not supported (eg glTF 1.0, Draco compression, binary OFF) </summary>
        FormatNotSupportedError = 3,
        /// <summary> Filename has no usable extension </summary>
        InvalidFilenameError = 4,

        // read errors
        /// <summary> File content is malformed or could not be parsed </summary>
        FileParsingError = 100,
        /// <summary> File parsed but contains no usable data (eg OBJ without vertices or triangles) </summary>
        GarbageDataError = 101,
        /// <summary> Other read failure, including exceptions caught by <see cref="StandardMeshReader"/> </summary>
        GenericReaderError = 102,
        /// <summary> Not currently returned by the built-in readers (warnings go to the warningEvent handlers) </summary>
        GenericReaderWarning = 103,

        // write errors
        /// <summary> Write failed, including exceptions caught by <see cref="StandardMeshWriter"/> </summary>
        WriterError = 200,


        // other status
        /// <summary> Not used by the built-in readers/writers </summary>
        ComputingInWorkerThread = 1000
    }



    /// <summary>
    /// Optional resource limits, cancellation token, and read counters attached to <see cref="ReadOptions.Limits"/>.
    /// Limits of 0 or less mean unlimited. When <see cref="ReadOptions.Limits"/> is null (the default), readers
    /// perform no extra checks.
    /// </summary>
    public sealed class MeshReadLimits
    {
        /// <summary> Maximum raw/compressed input bytes allowed (0 or less means unlimited). </summary>
        public long MaxFileBytes = 0;          // <= 0 unlimited
        /// <summary> Maximum total decompressed bytes allowed across ZIP entries such as 3MF (0 or less means unlimited). </summary>
        public long MaxDecompressedBytes = 0;  // <= 0 unlimited (3MF ZIP entries)
        /// <summary> Maximum ZIP entry count allowed, eg in 3MF packages (0 or less means unlimited). </summary>
        public int MaxEntries = 0;             // <= 0 unlimited (3MF ZIP entry count)
        /// <summary>
        /// Maximum total vertices allowed (0 or less means unlimited).
        /// For <c>.g3mesh</c> files this counts stored vertex buffer slots (including gaps left by deleted vertices).
        /// </summary>
        public long MaxVertices = 0;           // <= 0 unlimited
        /// <summary>
        /// Maximum total triangles allowed (0 or less means unlimited).
        /// For <c>.g3mesh</c> files this counts stored triangle buffer slots (including gaps left by deleted triangles).
        /// </summary>
        public long MaxTriangles = 0;          // <= 0 unlimited
        /// <summary> Maximum total elements allowed (0 or less means unlimited). </summary>
        public long MaxElements = 0;           // <= 0 unlimited
        /// <summary> Cancellation token checked during reading. </summary>
        public CancellationToken Cancel = CancellationToken.None;
        /// <summary> Input bytes read and charged against <see cref="MaxFileBytes"/>. </summary>
        public long BytesRead { get; internal set; }
        /// <summary> True when any configured cap was exceeded during the read. </summary>
        public bool LimitExceeded { get; internal set; }
        /// <summary> True when the read was cancelled via <see cref="Cancel"/>. </summary>
        public bool Cancelled { get; internal set; }

        internal string LimitMessage;
        internal bool StrictZeroFileBytes;
        internal bool StrictZeroDecompressedBytes;
        internal bool StrictZeroEntries;
        internal bool StrictZeroVertices;
        internal bool StrictZeroTriangles;
        internal int ActiveDepth;

        internal bool HasFileBytesLimit => StrictZeroFileBytes || MaxFileBytes > 0;
        internal long EffectiveFileBytesCap => StrictZeroFileBytes ? 0 : MaxFileBytes;
        internal bool HasDecompressedBytesLimit => StrictZeroDecompressedBytes || MaxDecompressedBytes > 0;
        internal long EffectiveDecompressedBytesCap => StrictZeroDecompressedBytes ? 0 : MaxDecompressedBytes;
        internal bool HasEntriesLimit => StrictZeroEntries || MaxEntries > 0;
        internal int EffectiveEntriesCap => StrictZeroEntries ? 0 : MaxEntries;
        internal bool HasVerticesLimit => StrictZeroVertices || MaxVertices > 0;
        internal long EffectiveVerticesCap => StrictZeroVertices ? 0 : MaxVertices;
        internal bool HasTrianglesLimit => StrictZeroTriangles || MaxTriangles > 0;
        internal long EffectiveTrianglesCap => StrictZeroTriangles ? 0 : MaxTriangles;

        internal void BeginRead()
        {
            if (ActiveDepth++ == 0)
                Reset();
        }

        internal void EndRead()
        {
            if (ActiveDepth > 0)
                ActiveDepth--;
        }

        internal void Reset()
        {
            BytesRead = 0;
            LimitExceeded = false;
            Cancelled = false;
            LimitMessage = null;
        }

        internal void AddBytes(long delta)
        {
            if (delta <= 0)
                return;
            BytesRead = (BytesRead > long.MaxValue - delta) ? long.MaxValue : BytesRead + delta;
        }

        internal IOReadResult Exceed(string format, params object[] args)
        {
            LimitExceeded = true;
            LimitMessage = string.Format(CultureInfo.InvariantCulture, format, args);
            return new IOReadResult(IOCode.FileParsingError, LimitMessage);
        }

        internal IOReadResult CancelRead()
        {
            Cancelled = true;
            return new IOReadResult(IOCode.GenericReaderError, "Read cancelled.");
        }
    }



    /// <summary>
    /// Options passed to mesh readers. Use <see cref="Defaults"/> or a new instance.
    /// Most readers ignore these options; format-specific settings are fields on the
    /// format reader classes (eg <see cref="ThreeMFReader.ConvertToMillimeters"/>, <see cref="STLReader.RebuildStrategy"/>).
    /// </summary>
    public class ReadOptions
    {
        /// <summary>
        /// If true, OBJ files load their .mtl material libraries (searched in the directory of the
        /// .obj file when reading by filename). Ignored by the other formats. Default false.
        /// </summary>
		public bool ReadMaterials;

        /// <summary>
        /// Format-specific arguments for readers that have their own settings.
        /// Currently only <see cref="STLReader"/> reads these (<see cref="STLReader.StrategyFlag"/>, <see cref="STLReader.PerTriAttribFlag"/>).
        /// </summary>
        public CommandArgumentSet CustomFlags = new CommandArgumentSet();

        /// <summary>
        /// If false (the default), a vertex position with a NaN or infinite coordinate (eg "1e400" or "nan" in a text
        /// format, or such a value in a binary one) fails the read with <see cref="IOCode.FileParsingError"/>. True
        /// keeps such vertices, as geometry3Sharp 1.0.324 did. Normals, colors and UVs are not checked.
        /// </summary>
        public bool AllowNonFiniteCoordinates = false;

        /// <summary>
        /// Optional resource limits and cancellation for mesh reads. Default null (no extra checks or overhead).
        /// </summary>
        public MeshReadLimits Limits = null;

        /// <summary> true if options reject the position (x, y, z): a coordinate is NaN or infinite and options (or the defaults) do not allow it </summary>
        internal static bool RejectsPosition(ReadOptions options, double x, double y, double z)
        {
            if (options != null && options.AllowNonFiniteCoordinates)
                return false;
            return double.IsNaN(x) || double.IsInfinity(x) || double.IsNaN(y) || double.IsInfinity(y) || double.IsNaN(z) || double.IsInfinity(z);
        }

        internal static IOReadResult NonFinitePosition(double x, double y, double z)
        {
            return new IOReadResult(IOCode.FileParsingError, string.Format(CultureInfo.InvariantCulture,
                "non-finite vertex coordinate ({0}, {1}, {2}); set ReadOptions.AllowNonFiniteCoordinates to keep it", x, y, z));
        }

        public ReadOptions()
        {
			ReadMaterials = false;
        }

        /// <summary>
        /// A new instance with the default settings on every access. (This was one shared instance,
        /// so setting a field on it changed the defaults for every later read, in all threads.)
        /// </summary>
        public static ReadOptions Defaults {
            get { return new ReadOptions() { ReadMaterials = false }; }
        }
    }

    /// <summary>
    /// Result of a mesh read: a status <see cref="code"/> and a human-readable <see cref="message"/>.
    /// Check code == IOCode.Ok; on failure the message describes the error.
    /// </summary>
    public struct IOReadResult
    {
        /// <summary> Status code, <see cref="IOCode.Ok"/> on success </summary>
        public IOCode code { get; set; }
        /// <summary> Description of the error (or "(no message)") </summary>
        public string message { get; set; }
        public IOReadResult(IOCode r, string s) : this()
        {
            code = r;
            message = s;
            if (message == "")
                message = "(no message)";
        }

        /// <summary> Successful result </summary>
		public static readonly IOReadResult Ok = new IOReadResult(IOCode.Ok, "");	
	}



    /// <summary>
    /// Low-level interface for format readers that parse from a TextReader or BinaryReader
    /// and emit meshes into an <see cref="IMeshBuilder"/> (usually a <see cref="DMesh3Builder"/>).
    /// Some readers support only one of the two methods and return an error code or throw for the other.
    /// </summary>
    public interface IMeshReader
    {
        IOReadResult Read(TextReader reader, ReadOptions options, IMeshBuilder builder);
        IOReadResult Read(BinaryReader reader, ReadOptions options, IMeshBuilder builder);
    }



    /// <summary>
    /// Result of a mesh write: a status <see cref="code"/> and a human-readable <see cref="message"/>.
    /// Check code == IOCode.Ok; on failure the message describes the error.
    /// </summary>
    public struct IOWriteResult
    {
        /// <summary> Status code, <see cref="IOCode.Ok"/> on success </summary>
        public IOCode code { get; set; }
        /// <summary> Description of the error (or "(no message)") </summary>
        public string message { get; set; }
        public IOWriteResult( IOCode r, string s ) : this()
        {
            code = r;
            message = s;
            if (message == "")
                message = "(no message)";
        }

        /// <summary> Successful result </summary>
		public static readonly IOWriteResult Ok = new IOWriteResult(IOCode.Ok, "");
    }

    /// <summary>
    /// Options passed to mesh writers. Start from <see cref="Defaults"/> and change fields as needed:
    /// this is a struct, so new WriteOptions() leaves RealPrecisionDigits at 0, which writes
    /// ascii STL/OFF coordinates with no decimals and makes PLY use float.
    /// Each writer uses only the fields that apply to its format; the others are ignored.
    /// </summary>
    public struct WriteOptions
    {
        /// <summary> Write the binary variant of the format: STL (binary STL) and PLY (binary_little_endian). Ignored by other formats. </summary>
		public bool bWriteBinary;

        /// <summary> Write per-vertex normals, if the mesh has them (OBJ, PLY, glTF) </summary>
		public bool bPerVertexNormals;
        /// <summary> Write per-vertex colors, if the mesh has them (OBJ, PLY, glTF) </summary>
		public bool bPerVertexColors;
        /// <summary> Write per-vertex UVs, if the mesh has them (OBJ, PLY, glTF). For OBJ, a separate UV layer in <see cref="WriteMesh.UVs"/> takes precedence. </summary>
		public bool bPerVertexUVs;
        /// <summary> Write triangle groups as OBJ "g" groups (OBJ only) </summary>
		public bool bWriteGroups;

        /// <summary>
        /// Combine all input meshes into a single output object: one solid in ascii STL, one object in 3MF.
        /// Ignored by other formats (OFF, PLY and binary STL always write a single object; OBJ and glTF ignore it).
        /// </summary>
        public bool bCombineMeshes;

        /// <summary>
        /// For ascii STL and OFF coordinates: 15 or more writes the shortest text that reads back exactly (with an exponent
        /// for very small or large values), less writes that many digits after the decimal point. For PLY, values above 7 write
        /// positions as double, otherwise float. Ignored by other formats. Defaults uses 15.
        /// </summary>
		public int RealPrecisionDigits;

        /// <summary> For OBJ, write the materials in <see cref="WriteMesh.Materials"/> to a .mtl file at <see cref="MaterialFilePath"/> </summary>
		public bool bWriteMaterials;
        /// <summary> Path of the .mtl file to write. Only used if bWriteMaterials = true, and must then be non-null. </summary>
		public string MaterialFilePath;

        /// <summary> Prefix for OBJ group names, followed by the group ID. If null, OBJWriter uses "mmGroup". </summary>
        public string groupNamePrefix;
        /// <summary> If non-null, generates the OBJ group name for a group ID (replaces groupNamePrefix) </summary>
        public Func<int, string> GroupNameF;


        /// <summary> Progress callback, called with (current, total). The meaning of the counts differs per writer. </summary>
        public Action<int, int> ProgressFunc;

        /// <summary>
        /// If set, the returned string is written at the start of the file: as-is as the first line of OBJ files
        /// (so include a leading "#" for a comment), and as comment lines in the PLY header. Ignored by other formats.
        /// </summary>
        public Func<string> AsciiHeaderFunc;

        /// <summary>
        /// Default options: ascii, no normals/colors/UVs/groups/materials, meshes not combined, RealPrecisionDigits = 15.
        /// </summary>
        public static readonly WriteOptions Defaults = new WriteOptions() {
            bWriteBinary = false,
            bPerVertexNormals = false,
            bPerVertexColors = false,
            bWriteGroups = false,
            bPerVertexUVs = false,
            bCombineMeshes = false,
			bWriteMaterials = false,
            ProgressFunc = null,

            RealPrecisionDigits = 15       // double
            //RealPrecisionDigits = 7        // float
        };
    }


    /// <summary>
    /// A mesh to write, plus optional per-mesh data used by some formats.
    /// Writers take a List&lt;WriteMesh&gt;; <see cref="StandardMeshWriter.WriteMesh"/> wraps a single mesh for you.
    /// </summary>
    public struct WriteMesh
    {
        /// <summary> The mesh to write </summary>
        public IMesh Mesh;
        /// <summary> Mesh name, written by ascii STL (solid name), 3MF (object name) and glTF (mesh/node name) </summary>
        public string Name;

        /// <summary> Set of materials (possibly) used in this mesh. Only written by OBJ, see <see cref="WriteOptions.bWriteMaterials"/>. </summary>
		public List<GenericMaterial> Materials;
        /// <summary> Maps triangle index to an index in <see cref="Materials"/> (OBJ only) </summary>
		public IIndexMap TriToMaterialMap;

        /// <summary>
        /// Separate UV layer (just one for now), only written by OBJ. TriangleUVs has one entry per triangle id of Mesh (up to
        /// MaxTriangleID), or one per triangle in the order of Mesh.TriangleIndices(); another count is a WriterError.
        /// </summary>
		public DenseUVMesh UVs;

        public WriteMesh(IMesh mesh, string name = "") {
            Mesh = mesh;
            Name = name;
            UVs = null;
			Materials = null;
			TriToMaterialMap = null;
        }
    }

    
    /// <summary>
    /// Low-level interface for format writers that write a list of meshes to a TextWriter or BinaryWriter.
    /// Some writers support only one of the two methods and return an error code or throw for the other.
    /// Use <see cref="StandardMeshWriter"/> to pick the writer from a file extension.
    /// </summary>
    public interface IMeshWriter
    {
        IOWriteResult Write(TextWriter writer, List<WriteMesh> vMeshes, WriteOptions options);
        IOWriteResult Write(BinaryWriter writer, List<WriteMesh> vMeshes, WriteOptions options);
    }


}
