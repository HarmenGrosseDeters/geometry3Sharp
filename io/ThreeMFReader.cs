using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Threading;
using System.Xml;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Read 3MF (3D Manufacturing Format) files, core specification
    /// https://github.com/3MFConsortium/spec_core
    ///
    /// Each build item becomes one mesh (with the object name as "name" metadata, if the builder supports it).
    /// Components and item/component transforms are applied to the vertices (where the combined transform mirrors, the triangles
    /// are turned, so that the volume keeps its sign), and objects in other model
    /// parts (production extension "path" attribute) are followed. Vertices are converted to millimeters unless
    /// ConvertToMillimeters is false. Invalid triangles are skipped with a warning.
    /// Manufacturing extensions are parsed into <see cref="Extensions"/>: core <c>basematerials</c>,
    /// <c>m:colorgroup</c>, <c>t:trianglesets</c> (mapped onto <see cref="DMesh3"/> triangle groups only when
    /// <see cref="ApplyTriangleSetsToGroups"/> is true), and <c>b:beamlattice</c> (into <see cref="BeamLattice3"/>;
    /// optionally tessellated when <see cref="TessellateBeamLattices"/> is true). Per-vertex color transfer is opt-in
    /// via <see cref="TransferColorsToVertices"/>. Damaged extra data (colors, properties, duplicate resource ids,
    /// invalid triangle-set refs/ranges, and beam-lattice metadata/beams) emits a warning and drops only the damaged
    /// item while keeping the mesh; on objects with triangles, non-budget beam-lattice transform/scaling/tessellation
    /// failures also warn and drop only the beam lattice (or offending beam), whereas standalone beam-lattice-only
    /// objects return <see cref="IOCode.FileParsingError"/> on singular or invalid transforms. Other extensions
    /// (slices, textures, ...) are skipped with a warning if listed in <c>requiredextensions</c>.
    /// ReadOptions.AllowNonFiniteCoordinates is honored.
    /// The namespace of the 3MF 0.93 drafts (<see cref="LegacyNamespace"/>) is read like the core namespace. A model part
    /// whose root is not a model of one of the two is an error; an unknown unit, an object without triangles or beams, a repeated
    /// object id and a required extension that may carry geometry give a warning.
    /// Errors (not a zip package, missing model part, data that does not match its checksum, bad XML, bad geometry indices
    /// or numbers, or input/result exceeding <see cref="MaxElements"/>, <see cref="MaxVertices"/>, <see cref="MaxTriangles"/>,
    /// <see cref="MaxBeams"/>, <see cref="MaxDecompressedBytes"/>, or <see cref="MaxEntries"/>) are returned as
    /// <see cref="IOCode.FileParsingError"/>, cancellation via <see cref="Cancel"/> returns
    /// <see cref="IOCode.GenericReaderError"/>, and exceptions are caught. A file without build items reads Ok with no meshes.
    /// The stream is left open.
    /// </summary>
    public class ThreeMFReader
    {
        /// <summary> XML namespace of the 3MF core specification </summary>
        public const string CoreNamespace = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02";
        /// <summary> XML namespace of the 3MF 0.93 drafts, with the same mesh, component and build elements </summary>
        public const string LegacyNamespace = "http://schemas.microsoft.com/3dmanufacturing/2013/01";
        // extensions supported here or harmless to mesh triangles: materials, production, triangle sets, beam lattice
        static readonly string[] HarmlessExtensions = new string[] {
            ThreeMFExtensions.MaterialNamespace,
            "http://schemas.microsoft.com/3dmanufacturing/production/2015/06",
            ThreeMFExtensions.TriangleSetsNamespace,
            ThreeMFExtensions.BeamLatticeNamespace
        };
        const string RelsNamespace = "http://schemas.openxmlformats.org/package/2006/relationships";
        const string StartPartType = "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel";

        /// <summary> connect to this to get warning messages </summary>
        public event ParsingMessagesHandler warningEvent;

        /// <summary>
        /// If true (default), vertices are scaled from the file unit to millimeters
        /// </summary>
        public bool ConvertToMillimeters = true;

        /// <summary>
        /// The unit attribute of the last model that was read (3MF default is millimeter): micron, millimeter,
        /// centimeter, inch, foot or meter. Unknown units are not scaled.
        /// </summary>
        public string FileUnit = "millimeter";

        /// <summary>
        /// Limit on the size of the file and of the result (default 50 million): counts parsed vertices, triangles, beams,
        /// material/color entries, triangle-set elements and ref spans; and expanded object instances, vertices, triangles,
        /// beams, triangle-set elements and coalesced triangle-set refs.
        /// Components may reference the same object several times, so a small file can describe an exponentially
        /// large mesh, and a zip bomb can hold gigabytes of XML. If the limit is exceeded by geometry or object instances,
        /// Read returns <see cref="IOCode.FileParsingError"/>; if exceeded only by triangle sets, the triangle sets are
        /// dropped with a warning and the mesh geometry is kept.
        /// </summary>
        /// <remarks>
        /// Omitted <c>b:beamlattice/@minlength</c> defaults to 0.0; beam-level <c>pid</c>/<c>p1</c>/<c>p2</c>
        /// attributes are ignored.
        /// </remarks>
        public long MaxElements = 50000000;

        /// <summary>Maximum number of vertices parsed or appended; <c>&lt;= 0</c> means no separate vertex cap beyond <see cref="MaxElements"/> (default 0).</summary>
        public long MaxVertices = 0;

        /// <summary>Maximum number of triangles parsed or appended; <c>&lt;= 0</c> means no separate triangle cap beyond <see cref="MaxElements"/> (default 0).</summary>
        public long MaxTriangles = 0;

        /// <summary>Maximum number of beam lattice beams parsed or appended; <c>&lt;= 0</c> means no separate beam cap beyond <see cref="MaxElements"/> (default 0).</summary>
        public long MaxBeams = 0;

        /// <summary>Maximum total decompressed bytes across all ZIP entries read (<c>_rels/.rels</c>, <c>*.rels</c>, and <c>*.model</c>); <c>&lt;= 0</c> means unlimited (default 0).</summary>
        public long MaxDecompressedBytes = 0;

        /// <summary>Maximum number of ZIP archive entries allowed; <c>&lt;= 0</c> means unlimited (default 0).</summary>
        public int MaxEntries = 0;

        /// <summary>Optional cancellation token polled during ZIP reading, XML parsing, and build-item expansion.</summary>
        public CancellationToken Cancel = CancellationToken.None;

        /// <summary>
        /// If true, resolved <c>basematerials</c>/<c>m:colorgroup</c> colors are averaged per vertex (in double precision)
        /// and written as RGB <see cref="Vector3f"/> vertex colors on the built mesh (alpha is discarded because
        /// <see cref="DMesh3"/> vertex colors are RGB only). Default false preserves upstream behavior.
        /// </summary>
        public bool TransferColorsToVertices = false;

        /// <summary>
        /// If true, <c>t:trianglesets</c> are mapped onto <see cref="DMesh3"/> triangle groups
        /// (1-based IDs matching <see cref="ThreeMFTriangleSet.GroupId"/>). Default false preserves upstream mesh output.
        /// </summary>
        public bool ApplyTriangleSetsToGroups = false;

        /// <summary>
        /// If true, <c>b:beamlattice</c> objects are also tessellated into the builder via
        /// <see cref="BeamLattice3.ToDMesh3"/> (bounded by remaining <see cref="MaxTriangles"/>,
        /// <see cref="MaxVertices"/>, and <see cref="MaxElements"/> headroom). Default false keeps beam lattices
        /// and their beam-only nodes only in <see cref="Extensions"/> without adding isolated vertices to the built mesh.
        /// </summary>
        public bool TessellateBeamLattices = false;

        /// <summary>Radial segment count used when <see cref="TessellateBeamLattices"/> is true (clamped to [3, 128]).</summary>
        public int BeamLatticeRadialSegments = 12;

        /// <summary>
        /// Extension data (property groups, per-triangle properties/colors, triangle sets, and transformed beam lattices)
        /// parsed during the most recent successful <see cref="Read"/> call. Reset to empty at the start of every call
        /// and committed only on <see cref="IOCode.Ok"/>.
        /// </summary>
        public ThreeMFExtensionData Extensions { get; private set; } = new ThreeMFExtensionData();

        long nParsed, nAppended, nParsedRefs;
        long nParsedVertices, nParsedTriangles, nParsedBeams, nTriSetRefs, nValidatedSetSpan, nParsedProps;
        long nAppendedVertices, nAppendedTriangles, nAppendedBeams;
        long nDecompressedBytes, nParsedObjects, nUnknownElements;
        int nextFreePropertyGroupId;
        int expandWarned, expandSuppressed;
        bool warnedTriSetsLimit;
        ZipChecksums checksums;
        MeshReadLimits limits;
        long effMaxElements;
        long effMaxVertices, effMaxTriangles;
        bool effHasMaxVertices, effHasMaxTriangles;
        long effMaxDecompressedBytes;
        bool effHasMaxDecompressedBytes;
        int effMaxEntries;
        bool effHasMaxEntries;
        long effMaxObjects, effMaxUnknownElements;
        CancellationToken effCancelA, effCancelB;
        const long MaxRelsDecompressedBytes = 4L * 1024 * 1024;
        const int MaxDetailedWarningsPerPart = 25;


        struct RawTriangleProp
        {
            public bool Dropped;
            public bool HasPid;
            public int Pid;
            public bool HasP1;
            public int P1;
            public bool HasP2;
            public int P2;
            public bool HasP3;
            public int P3;
        }

        struct RawRefRange
        {
            public int Start;
            public int End;
        }

        class RawTriangleSet
        {
            public string Name;
            public string Identifier;
            public bool HadInvalidRange;
            public List<RawRefRange> Ranges = new List<RawRefRange>();
        }

        class Mesh3MF
        {
            public List<Vector3d> Vertices = new List<Vector3d>();
            public List<Index3i> Triangles = new List<Index3i>();
            public List<RawTriangleProp> TriangleProps;
            public List<RawTriangleSet> TriangleSets;
            public BeamLattice3 BeamLattice;
            public bool[] BeamOnlyVertex;
        }

        class Component3MF
        {
            public string Path;     // model part that holds the object
            public int ObjectID;
            public Matrix4x3 Transform;
        }

        class Object3MF
        {
            public string Name;
            public int? PropertyGroupId;
            public int? PropertyIndex;
            public Mesh3MF Mesh;
            public List<Component3MF> Components = new List<Component3MF>();
        }

        class ModelPart3MF
        {
            public Dictionary<int, Object3MF> Objects = new Dictionary<int, Object3MF>();
            public SortedDictionary<int, ThreeMFPropertyGroup> PropertyGroups = new SortedDictionary<int, ThreeMFPropertyGroup>();
            public Dictionary<int, List<int>> PropertyIndexMaps;
            public HashSet<int> UnsupportedPropertyGroupIds = new HashSet<int>();
            public Dictionary<int, int> ExposedPropertyGroupIds = new Dictionary<int, int>();
        }

        // affine transform x' = R*x + T, converted from the 3MF row-vector form
        struct Matrix4x3
        {
            public Matrix3d R;
            public Vector3d T;
            public static readonly Matrix4x3 Identity = new Matrix4x3() { R = Matrix3d.Identity, T = Vector3d.Zero };

            public Vector3d Apply(Vector3d v)
            {
                return R * v + T;
            }

            // negative determinant; each row is divided by its own largest entry (a positive factor, the sign is kept), so that a tiny,
            // huge or strongly anisotropic scale does not under- or overflow
            public bool IsMirroring()
            {
                double a = R.Row0.MaxAbs, b = R.Row1.MaxAbs, c = R.Row2.MaxAbs;
                if (!(a > 0 && b > 0 && c > 0))
                    return false;
                return (R.Row0 / a).Dot((R.Row1 / b).Cross(R.Row2 / c)) < 0;
            }

            // this applied first, then other
            public Matrix4x3 Then(Matrix4x3 other)
            {
                return new Matrix4x3() { R = other.R * R, T = other.R * T + other.T };
            }
        }


        /// <summary>
        /// Read a 3MF package from stream and append one mesh per build item to builder. Does not throw.
        /// </summary>
        public IOReadResult Read(Stream stream, ReadOptions options, IMeshBuilder builder)
        {
            readOptions = options;
            limits = options != null ? options.Limits : null;
            if (limits != null)
                limits.BeginRead();
            Extensions = new ThreeMFExtensionData();
            effCancelA = Cancel;
            effCancelB = limits != null ? limits.Cancel : CancellationToken.None;
            long limElems = limits != null ? limits.MaxElements : 0;
            effMaxElements = limElems > 0 ? Math.Min(MaxElements, limElems) : MaxElements;
            effMaxVertices = effective_cap(MaxVertices, limits != null ? limits.MaxVertices : 0, limits != null && limits.StrictZeroVertices, out effHasMaxVertices);
            effMaxTriangles = effective_cap(MaxTriangles, limits != null ? limits.MaxTriangles : 0, limits != null && limits.StrictZeroTriangles, out effHasMaxTriangles);
            effMaxDecompressedBytes = effective_cap(MaxDecompressedBytes, limits != null ? limits.MaxDecompressedBytes : 0, limits != null && limits.StrictZeroDecompressedBytes, out effHasMaxDecompressedBytes);
            effMaxEntries = effective_cap(MaxEntries, limits != null ? limits.MaxEntries : 0, limits != null && limits.StrictZeroEntries, out effHasMaxEntries);
            bool enforceXmlGuards = limits != null || MaxVertices > 0 || MaxTriangles > 0 || MaxDecompressedBytes > 0 || MaxEntries > 0;
            if (enforceXmlGuards && (effHasMaxVertices || effHasMaxTriangles)) {
                long maxVT = Math.Max(effHasMaxVertices ? effMaxVertices : 0L, effHasMaxTriangles ? effMaxTriangles : 0L);
                effMaxObjects = Math.Max(1024L, saturate_mul(maxVT, 2L));
                effMaxUnknownElements = Math.Max(4096L, saturate_mul(maxVT, 4L));
            } else {
                effMaxObjects = 0;
                effMaxUnknownElements = 0;
            }

            try {
                if (MaxElements < 0)
                    return new IOReadResult(IOCode.FileParsingError, "3MF reader limit MaxElements must be non-negative");
                if (is_cancelled())
                    return cancelled_result();
                return read(stream, builder);
            } catch (ThreeMFLimitException e) {
                return fail_limit(e.Message);
            } catch (OperationCanceledException) when (is_cancelled()) {
                return cancelled_result();
            } catch (Exception e) {
                if (is_cancelled())
                    return cancelled_result();
                if (limits != null && limits.LimitExceeded)
                    return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                return new IOReadResult(IOCode.FileParsingError, "error reading 3MF: " + e.Message);
            } finally {
                if (limits != null)
                    limits.EndRead();
            }
        }


        ReadOptions readOptions;

        void throw_if_cancelled()
        {
            if (is_cancelled()) {
                if (limits != null)
                    limits.Cancelled = true;
                throw new OperationCanceledException("3MF read cancelled");
            }
        }

        void emit_expand_warning(string message)
        {
            emit_part_warning(ref expandWarned, ref expandSuppressed, message);
        }

        void emit_trisets_limit_warning(string context)
        {
            if (!warnedTriSetsLimit) {
                warnedTriSetsLimit = true;
                emit_warning("3MF triangle sets in " + context + " exceed MaxElements (" + effMaxElements + "); dropping triangle sets and keeping mesh geometry");
            }
        }

        // the signature of a zip local file header at the position of the stream, which is left there
        static bool package_begins_here(Stream stream)
        {
            long position = stream.Position;
            bool found = stream.ReadByte() == 'P' && stream.ReadByte() == 'K' && stream.ReadByte() == 3 && stream.ReadByte() == 4;
            stream.Position = position;
            return found;
        }

        IOReadResult read(Stream stream, IMeshBuilder builder)
        {
            nParsed = nAppended = nParsedRefs = 0;
            nParsedVertices = nParsedTriangles = nParsedBeams = nTriSetRefs = nValidatedSetSpan = nParsedProps = 0;
            nAppendedVertices = nAppendedTriangles = nAppendedBeams = 0;
            nDecompressedBytes = nParsedObjects = nUnknownElements = 0;
            nextFreePropertyGroupId = 1;
            expandWarned = expandSuppressed = 0;
            warnedTriSetsLimit = false;
            ThreeMFExtensionData pendingExtensions = new ThreeMFExtensionData();

            bool alreadyBounded = stream is BoundedMeshIO.NonClosingBoundedStream;
            if (limits != null && !alreadyBounded && limits.HasFileBytesLimit && stream.CanSeek) {
                long remaining = stream.Length - stream.Position;
                if (remaining > limits.EffectiveFileBytesCap) {
                    return fail_limit(string.Format(CultureInfo.InvariantCulture,
                        "3MF stream size ({0} bytes) exceeds MaxFileBytes ({1} bytes)", remaining, limits.EffectiveFileBytesCap));
                }
            }

            MemoryStream copy = null;
            try {
                // (ZipArchive would copy a stream that cannot seek, but the checksums need that copy too; and zip offsets count
                // from the start of the file, so a package that begins at the current position further on is copied as well.
                // Otherwise the position does not matter and the package is the whole stream)
                if (stream.CanSeek == false || (stream.Position != 0 && package_begins_here(stream))) {
                    copy = new MemoryStream();
                    bool enforceFileCap = limits != null && !alreadyBounded && limits.HasFileBytesLimit;
                    if (effCancelA.CanBeCanceled || effCancelB.CanBeCanceled || enforceFileCap) {
                        byte[] buf = new byte[65536];
                        while (true) {
                            if (is_cancelled())
                                return cancelled_result();
                            int toRead = buf.Length;
                            if (enforceFileCap) {
                                long remaining = limits.EffectiveFileBytesCap - limits.BytesRead;
                                if (remaining < 0)
                                    return fail_limit(string.Format(CultureInfo.InvariantCulture,
                                        "3MF stream size exceeded MaxFileBytes ({0} bytes)", limits.EffectiveFileBytesCap));
                                toRead = remaining >= buf.Length ? buf.Length : (int)(remaining + 1L);
                            }
                            int n = stream.Read(buf, 0, toRead);
                            if (n <= 0)
                                break;
                            if (enforceFileCap) {
                                limits.AddBytes(n);
                                if (limits.BytesRead > limits.EffectiveFileBytesCap)
                                    return fail_limit(string.Format(CultureInfo.InvariantCulture,
                                        "3MF stream size ({0} bytes) exceeds MaxFileBytes ({1} bytes)", limits.BytesRead, limits.EffectiveFileBytesCap));
                            }
                            copy.Write(buf, 0, n);
                        }
                    } else {
                        stream.CopyTo(copy);
                    }
                    copy.Position = 0;
                    stream = copy;
                }
                if (is_cancelled())
                    return cancelled_result();

                ZipArchive zip = null;
                try {
                    zip = new ZipArchive(stream, ZipArchiveMode.Read, true);
                    if (effHasMaxEntries && zip.Entries.Count > effMaxEntries) {
                        int count = zip.Entries.Count;
                        zip.Dispose();
                        zip = null;
                        return fail_limit(string.Format(CultureInfo.InvariantCulture,
                            "3MF package has {0} entries, exceeding MaxEntries ({1})", count, effMaxEntries));
                    }
                    checksums = new ZipChecksums(stream, zip);
                } catch (Exception e) {
                    if (zip != null)
                        zip.Dispose();
                    if (is_cancelled())
                        return cancelled_result();
                    if (limits != null && limits.LimitExceeded)
                        return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                    return new IOReadResult(IOCode.FileParsingError, "3MF file is not a valid zip package: " + e.Message);
                }

                using (zip) {
                    if (checksums.Known == false)
                        emit_warning("the checksums of the 3MF package are not readable: damaged data is not noticed");
                    if (is_cancelled())
                        return cancelled_result();
                    string startPart = find_start_part(zip);
                    if (startPart == null)
                        return new IOReadResult(IOCode.FileParsingError, "3MF package has no 3D model part");

                    Dictionary<string, ModelPart3MF> parts = new Dictionary<string, ModelPart3MF>();
                    List<Component3MF> buildItems = new List<Component3MF>();
                    string unit;
                    IOReadResult result = read_model_part(zip, startPart, parts, buildItems, pendingExtensions, out unit);
                    if (result.code != IOCode.Ok)
                        return result;
                    FileUnit = unit;
                    if (unit != "millimeter" && unit_to_mm(unit) == 1.0)
                        emit_warning("unknown 3MF unit '" + unit + "', the vertices are not scaled");
                    double scale = ConvertToMillimeters ? unit_to_mm(unit) : 1.0;

                    int nMeshes = 0;
                    foreach (Component3MF item in buildItems) {
                        if (is_cancelled())
                            return cancelled_result();
                        ModelPart3MF itemPart;
                        Object3MF obj = find_object(zip, parts, item.Path, item.ObjectID, pendingExtensions, out itemPart, out result);
                        if (obj == null)
                            return result;

                        bool hasTriangleSets = false;
                        bool hasProperties = false;
                        HashSet<Object3MF> visited = new HashSet<Object3MF>();
                        result = inspect_item_features(zip, parts, obj, item.Path, itemPart, pendingExtensions, 0, visited, ref hasTriangleSets, ref hasProperties);
                        if (result.code != IOCode.Ok)
                            return result;

                        bool wantColors = TransferColorsToVertices && hasProperties;
                        bool wantGroups = ApplyTriangleSetsToGroups && hasTriangleSets;
                        builder.AppendNewMesh(false, wantColors, false, wantGroups);
                        if (obj.Name != null && builder.SupportsMetaData)
                            builder.AppendMetaData("name", obj.Name);

                        ThreeMFMeshExtensions meshExt = new ThreeMFMeshExtensions() {
                            ObjectName = obj.Name,
                            ObjectPropertyIndex = obj.PropertyIndex
                        };
                        if (obj.PropertyGroupId.HasValue) {
                            int mappedPid;
                            if (itemPart.ExposedPropertyGroupIds.TryGetValue(obj.PropertyGroupId.Value, out mappedPid))
                                meshExt.ObjectPropertyGroupId = mappedPid;
                        }
                        int nextGroupId = 1;
                        result = append_object(zip, parts, obj, item.Path, itemPart, item.Transform, scale, builder, pendingExtensions, meshExt, hasProperties, wantColors, wantGroups, ref nextGroupId, 0);
                        if (result.code != IOCode.Ok)
                            return result;
                        pendingExtensions.Meshes.Add(meshExt);
                        nMeshes++;
                    }
                    if (nMeshes == 0)
                        emit_warning("3MF file has no build items");
                    if (expandSuppressed > 0)
                        emit_warning("3MF expansion had " + expandSuppressed + " additional warnings (suppressed)");
                }
                Extensions = pendingExtensions;
                return IOReadResult.Ok;
            } finally {
                if (copy != null)
                    copy.Dispose();
            }
        }


        static double unit_to_mm(string unit)
        {
            switch (unit) {
                case "micron": return 0.001;
                case "centimeter": return 10.0;
                case "inch": return 25.4;
                case "foot": return 304.8;
                case "meter": return 1000.0;
                default: return 1.0;
            }
        }


        static string normalize_path(string path)
        {
            return path.TrimStart('/');
        }


        Stream open_checked_xml(ZipArchiveEntry entry, bool isRels)
        {
            Stream raw = checksums.Open(entry);
            if (!effHasMaxDecompressedBytes && !effCancelA.CanBeCanceled && !effCancelB.CanBeCanceled)
                return raw;
            long entryCap = (isRels && effHasMaxDecompressedBytes)
                ? Math.Min(effMaxDecompressedBytes, MaxRelsDecompressedBytes)
                : effMaxDecompressedBytes;
            return new BoundedReadStream(this, raw, entryCap, entry.FullName);
        }


        string find_start_part(ZipArchive zip)
        {
            ZipArchiveEntry rels = zip.GetEntry("_rels/.rels");
            if (rels != null) {
                throw_if_cancelled();
                // Stream _rels/.rels with DTDs prohibited so MaxDecompressedBytes (when > 0) and Cancel apply uniformly without a DOM cap.
                XmlReaderSettings settings = new XmlReaderSettings() {
                    IgnoreComments = true,
                    IgnoreWhitespace = true,
                    DtdProcessing = DtdProcessing.Prohibit,
                    XmlResolver = null,
                    MaxCharactersInDocument = 0
                };
                string startTarget = null;
                using (Stream s = open_checked_xml(rels, isRels: true))
                using (XmlReader xml = XmlReader.Create(s, settings)) {
                    while (xml.Read()) {
                        throw_if_cancelled();
                        if (startTarget == null
                            && xml.NodeType == XmlNodeType.Element
                            && xml.LocalName == "Relationship"
                            && xml.NamespaceURI == RelsNamespace
                            && xml.GetAttribute("Type") == StartPartType) {
                            string target = xml.GetAttribute("Target");
                            if (!string.IsNullOrEmpty(target))
                                startTarget = normalize_path(target);
                        }
                    }
                }
                if (startTarget != null)
                    return startTarget;
            }
            // fallback for packages without relationships
            if (zip.GetEntry("3D/3dmodel.model") != null)
                return "3D/3dmodel.model";
            return null;
        }


        void emit_part_warning(ref int warned, ref int suppressed, string message)
        {
            if (warned < MaxDetailedWarningsPerPart) {
                warned++;
                emit_warning(message);
            } else {
                suppressed++;
            }
        }

        static void record_valid_prop_entry(ModelPart3MF part, int pid, int validIdx)
        {
            if (part.PropertyIndexMaps == null)
                return;
            List<int> map;
            if (part.PropertyIndexMaps.TryGetValue(pid, out map))
                map.Add(validIdx);
        }

        static void record_invalid_prop_entry(ModelPart3MF part, int pid, int rawIdx)
        {
            if (part.PropertyIndexMaps == null)
                part.PropertyIndexMaps = new Dictionary<int, List<int>>();
            List<int> map;
            if (!part.PropertyIndexMaps.TryGetValue(pid, out map)) {
                map = new List<int>(rawIdx + 1);
                for (int i = 0; i < rawIdx; ++i)
                    map.Add(i);
                part.PropertyIndexMaps[pid] = map;
            }
            map.Add(-1);
        }

        static int map_prop_index(ModelPart3MF part, int pid, int rawIdx, int grpCount)
        {
            if (rawIdx < 0)
                return -1;
            List<int> map;
            if (part.PropertyIndexMaps != null && part.PropertyIndexMaps.TryGetValue(pid, out map))
                return rawIdx < map.Count ? map[rawIdx] : -1;
            return rawIdx < grpCount ? rawIdx : -1;
        }


        IOReadResult read_model_part(ZipArchive zip, string path, Dictionary<string, ModelPart3MF> parts,
            List<Component3MF> buildItems, ThreeMFExtensionData pendingExtensions, out string unit)
        {
            unit = "millimeter";
            ZipArchiveEntry entry = zip.GetEntry(path);
            if (entry == null)
                return new IOReadResult(IOCode.FileParsingError, "3MF package has no part " + path);

            ModelPart3MF part = new ModelPart3MF();
            parts[path] = part;
            int partWarned = 0;
            int partSuppressed = 0;

            bool isRels = path.EndsWith(".rels", StringComparison.OrdinalIgnoreCase);
            XmlReaderSettings settings = new XmlReaderSettings() {
                IgnoreComments = true,
                IgnoreWhitespace = true,
                DtdProcessing = DtdProcessing.Prohibit,
                XmlResolver = null,
                MaxCharactersInDocument = 0
            };
            using (Stream s = open_checked_xml(entry, isRels))
            using (XmlReader xml = XmlReader.Create(s, settings)) {
                Object3MF cur = null;
                ThreeMFPropertyGroup curPropGroup = null;
                int curPropGroupRawCount = 0;
                RawTriangleSet curTriSet = null;
                BeamLattice3 curBeamLattice = null;
                int resourcesDepth = -1;
                int curObjectDepth = -1;
                int curMeshDepth = -1;
                int curPropGroupDepth = -1;
                int curTriSetsDepth = -1;
                int curTriSetDepth = -1;
                int curBeamLatticeDepth = -1;
                int curBeamsDepth = -1;
                bool curMeshTriSetsDropped = false;
                bool warnedBeamExtras = false;
                bool haveRoot = false;

                while (xml.Read()) {
                    throw_if_cancelled();
                    if (xml.NodeType == XmlNodeType.EndElement) {
                        int d = xml.Depth;
                        if (d == curBeamsDepth)
                            curBeamsDepth = -1;
                        if (d == curBeamLatticeDepth) {
                            curBeamLattice = null;
                            curBeamLatticeDepth = -1;
                            curBeamsDepth = -1;
                        }
                        if (d == curTriSetDepth) {
                            curTriSet = null;
                            curTriSetDepth = -1;
                        }
                        if (d == curTriSetsDepth)
                            curTriSetsDepth = -1;
                        if (d == curMeshDepth) {
                            curMeshDepth = -1;
                            curTriSetsDepth = -1;
                            curTriSetDepth = -1;
                            curTriSet = null;
                            curMeshTriSetsDropped = false;
                            curBeamLattice = null;
                            curBeamLatticeDepth = -1;
                            curBeamsDepth = -1;
                        }
                        if (d == curObjectDepth) {
                            cur = null;
                            curObjectDepth = -1;
                            curMeshDepth = -1;
                        }
                        if (d == curPropGroupDepth) {
                            curPropGroup = null;
                            curPropGroupRawCount = 0;
                            curPropGroupDepth = -1;
                        }
                        if (d == resourcesDepth)
                            resourcesDepth = -1;
                        continue;
                    }

                    if (xml.NodeType != XmlNodeType.Element)
                        continue;

                    if (!haveRoot) {
                        // without this check a part in an unknown namespace reads as an empty file (#3430)
                        haveRoot = true;
                        if (xml.LocalName != "model" || !is_core(xml.NamespaceURI))
                            return new IOReadResult(IOCode.FileParsingError, string.Format(
                                "3MF part {0} has no model in a supported namespace: its root is '{1}' in '{2}'", path, xml.LocalName, xml.NamespaceURI));
                        check_extensions(xml);
                    }

                    string ns = xml.NamespaceURI;
                    string local = xml.LocalName;

                    if (is_core(ns)) {
                        switch (local) {
                            case "model":
                                string u = xml.GetAttribute("unit");
                                if (string.IsNullOrEmpty(u) == false)
                                    unit = u;
                                break;

                            case "resources":
                                if (!xml.IsEmptyElement && resourcesDepth < 0)
                                    resourcesDepth = xml.Depth;
                                break;

                            case "basematerials":
                                if (resourcesDepth >= 0 && xml.Depth == resourcesDepth + 1) {
                                    int mid;
                                    string idAttr = xml.GetAttribute("id");
                                    if (!try_parse_positive_int(idAttr, out mid)) {
                                        emit_part_warning(ref partWarned, ref partSuppressed,
                                            "3MF basematerials in " + path + " has missing or invalid id '" + (idAttr ?? string.Empty) + "'; skipping group");
                                    } else if (part.PropertyGroups.ContainsKey(mid) || part.UnsupportedPropertyGroupIds.Contains(mid)) {
                                        emit_part_warning(ref partWarned, ref partSuppressed,
                                            "3MF duplicate resource id " + mid + " in " + path + "; keeping the first and skipping the duplicate");
                                    } else {
                                        ThreeMFPropertyGroup grp = new ThreeMFPropertyGroup(mid, ThreeMFPropertyGroupKind.BaseMaterials);
                                        part.PropertyGroups[mid] = grp;
                                        if (!xml.IsEmptyElement) {
                                            curPropGroup = grp;
                                            curPropGroupRawCount = 0;
                                            curPropGroupDepth = xml.Depth;
                                        }
                                    }
                                }
                                break;

                            case "base":
                                if (curPropGroup != null && curPropGroup.Kind == ThreeMFPropertyGroupKind.BaseMaterials) {
                                    if (effMaxElements <= 0 || nParsedProps >= effMaxElements)
                                        return too_large();
                                    nParsedProps++;
                                    int rawIdx = curPropGroupRawCount++;
                                    string colorText = xml.GetAttribute("displaycolor");
                                    Colorb c;
                                    if (!ThreeMFExtensions.TryParseColor(colorText, out c)) {
                                        record_invalid_prop_entry(part, curPropGroup.Id, rawIdx);
                                        emit_part_warning(ref partWarned, ref partSuppressed,
                                            "3MF invalid or missing basematerials displaycolor '" + (colorText ?? string.Empty) + "' in group " + curPropGroup.Id + "; skipping entry");
                                    } else {
                                        string matName = xml.GetAttribute("name") ?? string.Empty;
                                        record_valid_prop_entry(part, curPropGroup.Id, curPropGroup.BaseMaterials.Count);
                                        curPropGroup.BaseMaterials.Add(new ThreeMFBaseMaterial(matName, c));
                                    }
                                }
                                break;

                            case "object":
                                if (effMaxObjects > 0 && ++nParsedObjects > effMaxObjects) {
                                    return fail_limit(string.Format(CultureInfo.InvariantCulture,
                                        "3MF object count ({0}) exceeds limit ({1}) derived from MaxVertices/MaxTriangles",
                                        nParsedObjects, effMaxObjects));
                                }
                                int id;
                                if (int.TryParse(xml.GetAttribute("id"), NumberStyles.Integer, CultureInfo.InvariantCulture, out id) == false)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF object without valid id");
                                cur = new Object3MF() { Name = xml.GetAttribute("name") };
                                string objPid = xml.GetAttribute("pid");
                                if (objPid != null) {
                                    int parsedPid;
                                    if (try_parse_positive_int(objPid, out parsedPid))
                                        cur.PropertyGroupId = parsedPid;
                                    else
                                        emit_part_warning(ref partWarned, ref partSuppressed,
                                            "3MF object " + id + " has invalid pid '" + objPid + "'; ignoring pid");
                                }
                                string objPIndex = xml.GetAttribute("pindex");
                                if (objPIndex != null) {
                                    int parsedPIndex;
                                    if (!cur.PropertyGroupId.HasValue) {
                                        emit_part_warning(ref partWarned, ref partSuppressed,
                                            "3MF object " + id + " specifies pindex without valid pid; ignoring pindex");
                                    } else if (!try_parse_non_negative_int(objPIndex, out parsedPIndex)) {
                                        emit_part_warning(ref partWarned, ref partSuppressed,
                                            "3MF object " + id + " has invalid pindex '" + objPIndex + "'; ignoring pindex");
                                    } else {
                                        cur.PropertyIndex = parsedPIndex;
                                    }
                                }
                                if (part.Objects.ContainsKey(id))
                                    emit_warning("3MF object id " + id + " is used twice in " + path + ", the later object replaces the earlier");
                                part.Objects[id] = cur;
                                if (!xml.IsEmptyElement)
                                    curObjectDepth = xml.Depth;
                                else
                                    cur = null;
                                break;

                            case "mesh":
                                if (cur != null) {
                                    cur.Mesh = new Mesh3MF();
                                    curMeshTriSetsDropped = false;
                                    if (!xml.IsEmptyElement)
                                        curMeshDepth = xml.Depth;
                                }
                                break;

                            case "vertex":
                                if (cur != null && cur.Mesh != null) {
                                    if (add_parsed() == false)
                                        return too_large();
                                    if (effHasMaxVertices) {
                                        if (nParsedVertices >= effMaxVertices)
                                            return too_many_vertices();
                                        nParsedVertices++;
                                    }
                                    cur.Mesh.Vertices.Add(new Vector3d(parse_double(xml, "x"), parse_double(xml, "y"), parse_double(xml, "z")));
                                }
                                break;

                            case "triangle":
                                if (cur != null && cur.Mesh != null) {
                                    if (add_parsed() == false)
                                        return too_large();
                                    if (effHasMaxTriangles) {
                                        if (nParsedTriangles >= effMaxTriangles)
                                            return too_many_triangles();
                                        nParsedTriangles++;
                                    }
                                    int triIndex = cur.Mesh.Triangles.Count;
                                    cur.Mesh.Triangles.Add(new Index3i(parse_int(xml, "v1"), parse_int(xml, "v2"), parse_int(xml, "v3")));

                                    string pidAttr = xml.GetAttribute("pid");
                                    string p1Attr = xml.GetAttribute("p1");
                                    string p2Attr = xml.GetAttribute("p2");
                                    string p3Attr = xml.GetAttribute("p3");
                                    if (pidAttr != null || p1Attr != null || p2Attr != null || p3Attr != null) {
                                        RawTriangleProp rp;
                                        if (try_parse_triangle_prop(cur, triIndex, pidAttr, p1Attr, p2Attr, p3Attr, ref partWarned, ref partSuppressed, out rp)) {
                                            if (cur.Mesh.TriangleProps == null)
                                                cur.Mesh.TriangleProps = new List<RawTriangleProp>(triIndex + 1);
                                            while (cur.Mesh.TriangleProps.Count < triIndex)
                                                cur.Mesh.TriangleProps.Add(default(RawTriangleProp));
                                            cur.Mesh.TriangleProps.Add(rp);
                                        }
                                    }
                                }
                                break;

                            case "component":
                                if (cur != null) {
                                    if (add_parsed_ref() == false)
                                        return too_large();
                                    cur.Components.Add(parse_reference(xml, path));
                                }
                                break;

                            case "item":
                                if (buildItems != null) {
                                    if (add_parsed_ref() == false)
                                        return too_large();
                                    buildItems.Add(parse_reference(xml, path));
                                }
                                break;
                        }
                    } else if (ns == ThreeMFExtensions.MaterialNamespace) {
                        if (local == "colorgroup" && resourcesDepth >= 0 && xml.Depth == resourcesDepth + 1) {
                            int cid;
                            string idAttr = xml.GetAttribute("id");
                            if (!try_parse_positive_int(idAttr, out cid)) {
                                emit_part_warning(ref partWarned, ref partSuppressed,
                                    "3MF m:colorgroup in " + path + " has missing or invalid id '" + (idAttr ?? string.Empty) + "'; skipping group");
                            } else if (part.PropertyGroups.ContainsKey(cid) || part.UnsupportedPropertyGroupIds.Contains(cid)) {
                                emit_part_warning(ref partWarned, ref partSuppressed,
                                    "3MF duplicate resource id " + cid + " in " + path + "; keeping the first and skipping the duplicate");
                            } else {
                                ThreeMFPropertyGroup grp = new ThreeMFPropertyGroup(cid, ThreeMFPropertyGroupKind.ColorGroup);
                                part.PropertyGroups[cid] = grp;
                                if (!xml.IsEmptyElement) {
                                    curPropGroup = grp;
                                    curPropGroupRawCount = 0;
                                    curPropGroupDepth = xml.Depth;
                                }
                            }
                        } else if (local == "color" && curPropGroup != null && curPropGroup.Kind == ThreeMFPropertyGroupKind.ColorGroup) {
                            if (effMaxElements <= 0 || nParsedProps >= effMaxElements)
                                return too_large();
                            nParsedProps++;
                            int rawIdx = curPropGroupRawCount++;
                            string colorText = xml.GetAttribute("color");
                            Colorb c;
                            if (!ThreeMFExtensions.TryParseColor(colorText, out c)) {
                                record_invalid_prop_entry(part, curPropGroup.Id, rawIdx);
                                emit_part_warning(ref partWarned, ref partSuppressed,
                                    "3MF invalid or missing m:color value '" + (colorText ?? string.Empty) + "' in group " + curPropGroup.Id + "; skipping entry");
                            } else {
                                record_valid_prop_entry(part, curPropGroup.Id, curPropGroup.Colors.Count);
                                curPropGroup.Colors.Add(c);
                            }
                        } else if (resourcesDepth >= 0 && xml.Depth == resourcesDepth + 1) {
                            record_unsupported_resource_id(xml, part, path, ref partWarned, ref partSuppressed);
                        }
                    } else if (ns == ThreeMFExtensions.TriangleSetsNamespace) {
                        if (cur != null && cur.Mesh != null && curMeshDepth >= 0 && !curMeshTriSetsDropped) {
                            if (local == "trianglesets") {
                                if (xml.Depth != curMeshDepth + 1 || curTriSetsDepth >= 0) {
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF unexpected nested t:trianglesets element in " + path + "; ignoring");
                                } else {
                                    if (cur.Mesh.TriangleSets == null)
                                        cur.Mesh.TriangleSets = new List<RawTriangleSet>();
                                    if (!xml.IsEmptyElement)
                                        curTriSetsDepth = xml.Depth;
                                }
                            } else if (local == "triangleset") {
                                if (curTriSetsDepth < 0 || xml.Depth != curTriSetsDepth + 1) {
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF unexpected nested or misplaced t:triangleset element in " + path + "; ignoring");
                                } else if (nTriSetRefs >= effMaxElements) {
                                    cur.Mesh.TriangleSets = null;
                                    curTriSet = null;
                                    curTriSetDepth = -1;
                                    curMeshTriSetsDropped = true;
                                    emit_trisets_limit_warning(path);
                                } else {
                                    nTriSetRefs++;
                                    RawTriangleSet ts = new RawTriangleSet() {
                                        Name = xml.GetAttribute("name") ?? string.Empty,
                                        Identifier = xml.GetAttribute("identifier") ?? string.Empty
                                    };
                                    cur.Mesh.TriangleSets.Add(ts);
                                    if (!xml.IsEmptyElement) {
                                        curTriSet = ts;
                                        curTriSetDepth = xml.Depth;
                                    }
                                }
                            } else if (local == "ref" && curTriSet != null && xml.Depth == curTriSetDepth + 1) {
                                int idx;
                                string idxAttr = xml.GetAttribute("index");
                                if (!try_parse_non_negative_int(idxAttr, out idx)) {
                                    curTriSet.HadInvalidRange = true;
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF t:ref in triangle set '" + curTriSet.Name + "' has invalid index '" + (idxAttr ?? string.Empty) + "'; skipping ref");
                                } else if (nTriSetRefs >= effMaxElements) {
                                    cur.Mesh.TriangleSets = null;
                                    curTriSet = null;
                                    curTriSetDepth = -1;
                                    curMeshTriSetsDropped = true;
                                    emit_trisets_limit_warning(path);
                                } else {
                                    nTriSetRefs++;
                                    curTriSet.Ranges.Add(new RawRefRange() { Start = idx, End = idx });
                                }
                            } else if (local == "refrange" && curTriSet != null && xml.Depth == curTriSetDepth + 1) {
                                int start, end;
                                string startAttr = xml.GetAttribute("startindex");
                                string endAttr = xml.GetAttribute("endindex");
                                if (!try_parse_non_negative_int(startAttr, out start) || !try_parse_non_negative_int(endAttr, out end)) {
                                    curTriSet.HadInvalidRange = true;
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF t:refrange in triangle set '" + curTriSet.Name + "' has invalid bounds '" + (startAttr ?? string.Empty) + "'..'" + (endAttr ?? string.Empty) + "'; skipping range");
                                } else if (end < start) {
                                    curTriSet.HadInvalidRange = true;
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF t:refrange endindex (" + end + ") is less than startindex (" + start + ") in triangle set '" + curTriSet.Name + "'; skipping range");
                                } else if (nTriSetRefs >= effMaxElements) {
                                    cur.Mesh.TriangleSets = null;
                                    curTriSet = null;
                                    curTriSetDepth = -1;
                                    curMeshTriSetsDropped = true;
                                    emit_trisets_limit_warning(path);
                                } else {
                                    nTriSetRefs++;
                                    curTriSet.Ranges.Add(new RawRefRange() { Start = start, End = end });
                                }
                            }
                        }
                    } else if (ns == ThreeMFExtensions.BeamLatticeNamespace) {
                        if (cur != null && cur.Mesh != null && curMeshDepth >= 0) {
                            if (local == "beamlattice") {
                                if (xml.Depth != curMeshDepth + 1 || curBeamLatticeDepth >= 0) {
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF unexpected nested b:beamlattice element in " + path + "; ignoring");
                                } else if (cur.Mesh.BeamLattice != null) {
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF mesh contains duplicate b:beamlattice elements in " + path + "; keeping the first");
                                } else {
                                    double radius;
                                    string radiusAttr = xml.GetAttribute("radius");
                                    if (!try_parse_double(radiusAttr, out radius) || !MathUtil.IsFinite(radius) || radius <= 0.0) {
                                        emit_part_warning(ref partWarned, ref partSuppressed,
                                            "3MF b:beamlattice has missing or invalid radius '" + (radiusAttr ?? string.Empty) + "' in " + path + "; skipping beam lattice");
                                    } else {
                                        double minLength = 0.0;
                                        string minLenAttr = xml.GetAttribute("minlength");
                                        if (minLenAttr != null) {
                                            double parsedMinLen;
                                            if (!try_parse_double(minLenAttr, out parsedMinLen) || !MathUtil.IsFinite(parsedMinLen) || parsedMinLen < 0.0) {
                                                emit_part_warning(ref partWarned, ref partSuppressed,
                                                    "3MF b:beamlattice minlength '" + minLenAttr + "' is invalid; defaulting to 0");
                                            } else {
                                                minLength = parsedMinLen;
                                            }
                                        }
                                        BeamLatticeCapMode defaultCap = BeamLatticeCapMode.Sphere;
                                        string capAttr = xml.GetAttribute("cap");
                                        if (capAttr != null && !ThreeMFExtensions.TryParseCapMode(capAttr, out defaultCap)) {
                                            defaultCap = BeamLatticeCapMode.Sphere;
                                            emit_part_warning(ref partWarned, ref partSuppressed,
                                                "3MF invalid b:beamlattice cap mode '" + capAttr + "'; defaulting to 'sphere'");
                                        }
                                        string clipAttr = xml.GetAttribute("clippingmode");
                                        if (!string.IsNullOrEmpty(clipAttr) && clipAttr != "none")
                                            emit_part_warning(ref partWarned, ref partSuppressed,
                                                "3MF beam lattice clippingmode '" + clipAttr + "' is not applied");
                                        string repAttr = xml.GetAttribute("representationmesh");
                                        if (!string.IsNullOrEmpty(repAttr))
                                            emit_part_warning(ref partWarned, ref partSuppressed,
                                                "3MF beam lattice representationmesh '" + repAttr + "' is not applied");
                                        string clipMeshAttr = xml.GetAttribute("clippingmesh");
                                        if (!string.IsNullOrEmpty(clipMeshAttr))
                                            emit_part_warning(ref partWarned, ref partSuppressed,
                                                "3MF beam lattice clippingmesh '" + clipMeshAttr + "' is not applied");

                                        BeamLattice3 lattice = new BeamLattice3() {
                                            MinLength = minLength,
                                            DefaultRadius = radius,
                                            DefaultCapMode = defaultCap
                                        };
                                        cur.Mesh.BeamLattice = lattice;
                                        if (!xml.IsEmptyElement) {
                                            curBeamLattice = lattice;
                                            curBeamLatticeDepth = xml.Depth;
                                        }
                                    }
                                }
                            } else if (local == "beams") {
                                if (curBeamLattice == null || xml.Depth != curBeamLatticeDepth + 1 || curBeamsDepth >= 0) {
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF unexpected nested or misplaced b:beams element in " + path + "; ignoring");
                                } else if (!xml.IsEmptyElement) {
                                    curBeamsDepth = xml.Depth;
                                }
                            } else if (local == "beam" && curBeamLattice != null && curBeamsDepth >= 0 && xml.Depth == curBeamsDepth + 1) {
                                if (MaxBeams > 0 && ++nParsedBeams > MaxBeams)
                                    return cap_exceeded("MaxBeams", MaxBeams);
                                if (add_parsed() == false)
                                    return too_large();
                                int v1, v2;
                                string v1Attr = xml.GetAttribute("v1");
                                string v2Attr = xml.GetAttribute("v2");
                                if (!try_parse_non_negative_int(v1Attr, out v1) || !try_parse_non_negative_int(v2Attr, out v2)) {
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF b:beam has invalid vertex indices ('" + (v1Attr ?? string.Empty) + "', '" + (v2Attr ?? string.Empty) + "'); skipping beam");
                                } else if (v1 == v2) {
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF b:beam references the same vertex index twice (" + v1 + "); skipping beam");
                                } else {
                                    double r1 = curBeamLattice.DefaultRadius;
                                    bool radiiOk = true;
                                    string r1Attr = xml.GetAttribute("r1");
                                    if (r1Attr != null && (!try_parse_double(r1Attr, out r1) || !MathUtil.IsFinite(r1) || r1 <= 0.0))
                                        radiiOk = false;
                                    double r2 = r1;
                                    string r2Attr = xml.GetAttribute("r2");
                                    if (radiiOk && r2Attr != null && (!try_parse_double(r2Attr, out r2) || !MathUtil.IsFinite(r2) || r2 <= 0.0))
                                        radiiOk = false;
                                    if (!radiiOk) {
                                        emit_part_warning(ref partWarned, ref partSuppressed,
                                            "3MF b:beam has invalid radius; skipping beam");
                                    } else {
                                        BeamLatticeCapMode? cap1 = null;
                                        string cap1Attr = xml.GetAttribute("cap1");
                                        if (cap1Attr != null) {
                                            BeamLatticeCapMode parsedCap;
                                            if (ThreeMFExtensions.TryParseCapMode(cap1Attr, out parsedCap))
                                                cap1 = parsedCap;
                                            else
                                                emit_part_warning(ref partWarned, ref partSuppressed,
                                                    "3MF invalid b:beam cap1 mode '" + cap1Attr + "'; using lattice default");
                                        }
                                        BeamLatticeCapMode? cap2 = null;
                                        string cap2Attr = xml.GetAttribute("cap2");
                                        if (cap2Attr != null) {
                                            BeamLatticeCapMode parsedCap;
                                            if (ThreeMFExtensions.TryParseCapMode(cap2Attr, out parsedCap))
                                                cap2 = parsedCap;
                                            else
                                                emit_part_warning(ref partWarned, ref partSuppressed,
                                                    "3MF invalid b:beam cap2 mode '" + cap2Attr + "'; using lattice default");
                                        }
                                        curBeamLattice.Beams.Add(new BeamLatticeBeam(v1, v2, r1, r2, cap1, cap2));
                                    }
                                }
                            } else if ((local == "beamsets" || local == "representationmesh") && curBeamLattice != null && xml.Depth == curBeamLatticeDepth + 1 && !warnedBeamExtras) {
                                warnedBeamExtras = true;
                                emit_part_warning(ref partWarned, ref partSuppressed,
                                    "3MF beam lattice " + local + " elements are ignored");
                            }
                        }
                    } else {
                        if (effMaxUnknownElements > 0 && ++nUnknownElements > effMaxUnknownElements) {
                            return fail_limit(string.Format(CultureInfo.InvariantCulture,
                                "3MF unknown-namespace element count ({0}) exceeds limit ({1}) derived from MaxVertices/MaxTriangles",
                                nUnknownElements, effMaxUnknownElements));
                        }
                        if (resourcesDepth >= 0 && xml.Depth == resourcesDepth + 1)
                            record_unsupported_resource_id(xml, part, path, ref partWarned, ref partSuppressed);
                    }
                }
            }

            IOReadResult validation = validate_model_part(part, path, ref partWarned, ref partSuppressed);
            if (validation.code != IOCode.Ok)
                return validation;
            if (partSuppressed > 0)
                emit_warning("3MF part " + path + " had " + partSuppressed + " additional extension warnings (suppressed)");
            IOReadResult regResult = register_property_groups(part, pendingExtensions);
            if (regResult.code != IOCode.Ok)
                return regResult;
            return IOReadResult.Ok;
        }


        bool try_parse_triangle_prop(Object3MF obj, int triIndex, string pidAttr, string p1Attr, string p2Attr, string p3Attr,
            ref int partWarned, ref int partSuppressed, out RawTriangleProp rp)
        {
            rp = default(RawTriangleProp);
            if (p1Attr == null && (p2Attr != null || p3Attr != null)) {
                emit_part_warning(ref partWarned, ref partSuppressed,
                    "3MF triangle " + triIndex + " specifies p2/p3 without p1; ignoring triangle property");
                rp.Dropped = true;
                return true;
            }
            if (pidAttr != null) {
                int parsedPid;
                if (!try_parse_positive_int(pidAttr, out parsedPid)) {
                    emit_part_warning(ref partWarned, ref partSuppressed,
                        "3MF triangle " + triIndex + " has invalid pid '" + pidAttr + "'; ignoring triangle property");
                    rp.Dropped = true;
                    return true;
                }
                rp.HasPid = true;
                rp.Pid = parsedPid;
            }
            if (p1Attr != null) {
                if (!rp.HasPid && !obj.PropertyGroupId.HasValue) {
                    emit_part_warning(ref partWarned, ref partSuppressed,
                        "3MF triangle " + triIndex + " specifies p1 without pid on triangle or object; ignoring triangle property");
                    rp.Dropped = true;
                    return true;
                }
                int parsedP1;
                if (!try_parse_non_negative_int(p1Attr, out parsedP1)) {
                    emit_part_warning(ref partWarned, ref partSuppressed,
                        "3MF triangle " + triIndex + " has invalid p1 '" + p1Attr + "'; ignoring triangle property");
                    rp.Dropped = true;
                    return true;
                }
                rp.HasP1 = true;
                rp.P1 = parsedP1;
            }
            if (p2Attr != null) {
                int parsedP2;
                if (!try_parse_non_negative_int(p2Attr, out parsedP2)) {
                    emit_part_warning(ref partWarned, ref partSuppressed,
                        "3MF triangle " + triIndex + " has invalid p2 '" + p2Attr + "'; ignoring triangle property");
                    rp = new RawTriangleProp() { Dropped = true };
                    return true;
                }
                rp.HasP2 = true;
                rp.P2 = parsedP2;
            }
            if (p3Attr != null) {
                int parsedP3;
                if (!try_parse_non_negative_int(p3Attr, out parsedP3)) {
                    emit_part_warning(ref partWarned, ref partSuppressed,
                        "3MF triangle " + triIndex + " has invalid p3 '" + p3Attr + "'; ignoring triangle property");
                    rp = new RawTriangleProp() { Dropped = true };
                    return true;
                }
                rp.HasP3 = true;
                rp.P3 = parsedP3;
            }
            return true;
        }


        void record_unsupported_resource_id(XmlReader xml, ModelPart3MF part, string path, ref int partWarned, ref int partSuppressed)
        {
            string idAttr = xml.GetAttribute("id");
            int rid;
            if (idAttr != null && int.TryParse(idAttr, NumberStyles.Integer, CultureInfo.InvariantCulture, out rid) && rid > 0) {
                if (part.PropertyGroups.ContainsKey(rid) || part.UnsupportedPropertyGroupIds.Contains(rid)) {
                    emit_part_warning(ref partWarned, ref partSuppressed,
                        "3MF duplicate resource id " + rid + " in " + path + "; keeping the first");
                    return;
                }
                part.UnsupportedPropertyGroupIds.Add(rid);
            }
        }


        IOReadResult validate_model_part(ModelPart3MF part, string path, ref int partWarned, ref int partSuppressed)
        {
            foreach (KeyValuePair<int, Object3MF> kv in part.Objects) {
                throw_if_cancelled();
                int objId = kv.Key;
                Object3MF obj = kv.Value;

                bool clearObjPid = false;
                HashSet<int> warnedUnsupportedPids = null;
                if (obj.PropertyGroupId.HasValue) {
                    int pid = obj.PropertyGroupId.Value;
                    ThreeMFPropertyGroup grp;
                    if (!part.PropertyGroups.TryGetValue(pid, out grp)) {
                        if (part.UnsupportedPropertyGroupIds.Contains(pid)) {
                            emit_part_warning(ref partWarned, ref partSuppressed,
                                "3MF object " + objId + " references unsupported property group id " + pid + "; properties ignored");
                            warnedUnsupportedPids = new HashSet<int>() { pid };
                        } else {
                            emit_part_warning(ref partWarned, ref partSuppressed,
                                "3MF object " + objId + " in " + path + " references unknown property group id " + pid + "; properties ignored");
                        }
                        clearObjPid = true;
                    } else if (obj.PropertyIndex.HasValue) {
                        int mapped = map_prop_index(part, pid, obj.PropertyIndex.Value, grp.Count);
                        if (mapped < 0) {
                            emit_part_warning(ref partWarned, ref partSuppressed,
                                string.Format("3MF object {0} pindex {1} is out of range or invalid for property group {2} (count {3}); ignoring pindex",
                                    objId, obj.PropertyIndex.Value, pid, grp.Count));
                            obj.PropertyIndex = null;
                        } else {
                            obj.PropertyIndex = mapped;
                        }
                    }
                }

                Mesh3MF mesh = obj.Mesh;
                if (mesh != null && mesh.TriangleProps != null) {
                    bool anyValidProp = false;
                    for (int ti = 0; ti < mesh.TriangleProps.Count; ++ti) {
                        if ((ti & 4095) == 0)
                            throw_if_cancelled();
                        RawTriangleProp rp = mesh.TriangleProps[ti];
                        if (rp.Dropped || (!rp.HasPid && !rp.HasP1))
                            continue;
                        if (rp.HasPid && !rp.HasP1 && (clearObjPid || !obj.PropertyGroupId.HasValue || rp.Pid != obj.PropertyGroupId.Value || !obj.PropertyIndex.HasValue)) {
                            emit_part_warning(ref partWarned, ref partSuppressed,
                                "3MF triangle " + ti + " in object " + objId + " specifies pid without p1; ignoring triangle property");
                            mesh.TriangleProps[ti] = new RawTriangleProp() { Dropped = true };
                            continue;
                        }
                        int pid = rp.HasPid ? rp.Pid : (obj.PropertyGroupId.HasValue ? obj.PropertyGroupId.Value : -1);
                        ThreeMFPropertyGroup grp;
                        if (pid < 1 || !part.PropertyGroups.TryGetValue(pid, out grp)) {
                            if (pid >= 1 && part.UnsupportedPropertyGroupIds.Contains(pid)) {
                                if (warnedUnsupportedPids == null || warnedUnsupportedPids.Add(pid)) {
                                    emit_part_warning(ref partWarned, ref partSuppressed,
                                        "3MF triangle " + ti + " in object " + objId + " references unsupported property group id " + pid + "; ignoring property");
                                    if (warnedUnsupportedPids == null)
                                        warnedUnsupportedPids = new HashSet<int>() { pid };
                                }
                            } else {
                                emit_part_warning(ref partWarned, ref partSuppressed,
                                    "3MF triangle " + ti + " in object " + objId + " references unknown property group id " + pid + "; ignoring triangle property");
                            }
                            mesh.TriangleProps[ti] = new RawTriangleProp() { Dropped = true };
                            continue;
                        }
                        if (rp.HasP1) {
                            int p1 = map_prop_index(part, pid, rp.P1, grp.Count);
                            int p2 = rp.HasP2 ? map_prop_index(part, pid, rp.P2, grp.Count) : p1;
                            int p3 = rp.HasP3 ? map_prop_index(part, pid, rp.P3, grp.Count) : p1;
                            if (p1 < 0 || p2 < 0 || p3 < 0) {
                                emit_part_warning(ref partWarned, ref partSuppressed,
                                    string.Format("3MF triangle {0} property index is out of range or invalid for group {1} (count {2}); ignoring triangle property", ti, pid, grp.Count));
                                mesh.TriangleProps[ti] = new RawTriangleProp() { Dropped = true };
                                continue;
                            }
                            rp.P1 = p1;
                            if (rp.HasP2)
                                rp.P2 = p2;
                            if (rp.HasP3)
                                rp.P3 = p3;
                            mesh.TriangleProps[ti] = rp;
                        }
                        anyValidProp = true;
                    }
                    if (!anyValidProp)
                        mesh.TriangleProps = null;
                }

                if (clearObjPid) {
                    obj.PropertyGroupId = null;
                    obj.PropertyIndex = null;
                }

                if (mesh == null)
                    continue;

                if (mesh.TriangleSets != null) {
                    int triCount = mesh.Triangles.Count;
                    int writeSet = 0;
                    long meshSetSpan = 0;
                    bool dropMeshSets = false;
                    for (int si = 0; si < mesh.TriangleSets.Count; ++si) {
                        throw_if_cancelled();
                        RawTriangleSet ts = mesh.TriangleSets[si];
                        int writeRange = 0;
                        for (int ri = 0; ri < ts.Ranges.Count; ++ri) {
                            RawRefRange r = ts.Ranges[ri];
                            if (r.Start < 0 || r.End < r.Start || r.End >= triCount) {
                                ts.HadInvalidRange = true;
                                emit_part_warning(ref partWarned, ref partSuppressed,
                                    string.Format("3MF triangle set '{0}' references triangle index range [{1}, {2}] outside mesh triangle count {3}; dropping range",
                                        ts.Name, r.Start, r.End, triCount));
                                continue;
                            }
                            ts.Ranges[writeRange++] = r;
                        }
                        if (writeRange < ts.Ranges.Count)
                            ts.Ranges.RemoveRange(writeRange, ts.Ranges.Count - writeRange);

                        // Coalesce overlapping and adjacent ranges so expansion visits each index in a set at most once.
                        if (ts.Ranges.Count > 1) {
                            ts.Ranges.Sort((a, b) => a.Start != b.Start ? a.Start.CompareTo(b.Start) : a.End.CompareTo(b.End));
                            int write = 0;
                            for (int ri = 1; ri < ts.Ranges.Count; ++ri) {
                                RawRefRange curRange = ts.Ranges[write];
                                RawRefRange nextRange = ts.Ranges[ri];
                                if (nextRange.Start <= curRange.End || nextRange.Start - 1 == curRange.End) {
                                    if (nextRange.End > curRange.End) {
                                        curRange.End = nextRange.End;
                                        ts.Ranges[write] = curRange;
                                    }
                                } else {
                                    write++;
                                    ts.Ranges[write] = nextRange;
                                }
                            }
                            if (write + 1 < ts.Ranges.Count)
                                ts.Ranges.RemoveRange(write + 1, ts.Ranges.Count - (write + 1));
                        }

                        for (int ri = 0; ri < ts.Ranges.Count; ++ri) {
                            long span = (long)ts.Ranges[ri].End - ts.Ranges[ri].Start + 1;
                            if (span > effMaxElements - nValidatedSetSpan - meshSetSpan) {
                                dropMeshSets = true;
                                break;
                            }
                            meshSetSpan += span;
                        }
                        if (dropMeshSets) {
                            emit_trisets_limit_warning(path);
                            break;
                        }

                        // Drop a triangle set only when every ref/range in it was invalid; keep genuinely empty sets.
                        if (ts.HadInvalidRange && ts.Ranges.Count == 0)
                            continue;
                        mesh.TriangleSets[writeSet++] = ts;
                    }
                    if (dropMeshSets || writeSet == 0) {
                        mesh.TriangleSets = null;
                    } else {
                        nValidatedSetSpan += meshSetSpan;
                        if (writeSet < mesh.TriangleSets.Count)
                            mesh.TriangleSets.RemoveRange(writeSet, mesh.TriangleSets.Count - writeSet);
                    }
                }

                if (mesh.BeamLattice != null) {
                    // Populate lattice nodes from mesh vertices so validation checks bounds and coordinates consistently.
                    BeamLattice3 lat = mesh.BeamLattice;
                    if (!MathUtil.IsFinite(lat.DefaultRadius) || lat.DefaultRadius <= 0.0) {
                        emit_part_warning(ref partWarned, ref partSuppressed,
                            "3MF b:beamlattice default radius is invalid; skipping beam lattice");
                        mesh.BeamLattice = null;
                    } else {
                        if (!MathUtil.IsFinite(lat.MinLength) || lat.MinLength < 0.0) {
                            emit_part_warning(ref partWarned, ref partSuppressed,
                                "3MF b:beamlattice minlength is invalid; defaulting to 0");
                            lat.MinLength = 0.0;
                        }
                        int writeBeam = 0;
                        for (int bi = 0; bi < lat.Beams.Count; ++bi) {
                            BeamLatticeBeam b = lat.Beams[bi];
                            if (b.V1 < 0 || b.V1 >= mesh.Vertices.Count || b.V2 < 0 || b.V2 >= mesh.Vertices.Count) {
                                emit_part_warning(ref partWarned, ref partSuppressed,
                                    string.Format("3MF b:beam {0} references vertex index ({1}, {2}) outside mesh vertex count {3}; skipping beam", bi, b.V1, b.V2, mesh.Vertices.Count));
                                continue;
                            }
                            lat.Beams[writeBeam++] = b;
                        }
                        if (writeBeam < lat.Beams.Count)
                            lat.Beams.RemoveRange(writeBeam, lat.Beams.Count - writeBeam);

                        lat.Nodes.Clear();
                        if (mesh.Triangles.Count > 0 && lat.Beams.Count > 0) {
                            bool[] usedByTri = new bool[mesh.Vertices.Count];
                            for (int ti = 0; ti < mesh.Triangles.Count; ++ti) {
                                Index3i t = mesh.Triangles[ti];
                                if (t.a >= 0 && t.b >= 0 && t.c >= 0 && t.a < mesh.Vertices.Count && t.b < mesh.Vertices.Count && t.c < mesh.Vertices.Count
                                    && t.a != t.b && t.b != t.c && t.a != t.c) {
                                    usedByTri[t.a] = true;
                                    usedByTri[t.b] = true;
                                    usedByTri[t.c] = true;
                                }
                            }
                            bool[] usedByBeam = new bool[mesh.Vertices.Count];
                            for (int bi = 0; bi < lat.Beams.Count; ++bi) {
                                BeamLatticeBeam b = lat.Beams[bi];
                                usedByBeam[b.V1] = true;
                                usedByBeam[b.V2] = true;
                            }
                            bool[] beamOnly = new bool[mesh.Vertices.Count];
                            bool anyBeamOnly = false;
                            int[] nodeMap = new int[mesh.Vertices.Count];
                            for (int vi = 0; vi < mesh.Vertices.Count; ++vi) {
                                if (usedByBeam[vi]) {
                                    nodeMap[vi] = lat.Nodes.Count;
                                    lat.Nodes.Add(mesh.Vertices[vi]);
                                    if (!usedByTri[vi]) {
                                        beamOnly[vi] = true;
                                        anyBeamOnly = true;
                                    }
                                } else {
                                    nodeMap[vi] = -1;
                                }
                            }
                            for (int bi = 0; bi < lat.Beams.Count; ++bi) {
                                BeamLatticeBeam b = lat.Beams[bi];
                                lat.Beams[bi] = new BeamLatticeBeam(nodeMap[b.V1], nodeMap[b.V2], b.R1, b.R2, b.Cap1, b.Cap2);
                            }
                            mesh.BeamOnlyVertex = anyBeamOnly ? beamOnly : null;
                        } else {
                            lat.Nodes.AddRange(mesh.Vertices);
                            mesh.BeamOnlyVertex = null;
                        }
                    }
                }
            }
            return IOReadResult.Ok;
        }


        IOReadResult register_property_groups(ModelPart3MF part, ThreeMFExtensionData pendingExtensions)
        {
            foreach (KeyValuePair<int, ThreeMFPropertyGroup> kv in part.PropertyGroups) {
                if (kv.Value.Count == 0)
                    continue;
                int localId = kv.Key;
                int exposedId = localId;
                if (pendingExtensions.PropertyGroups.ContainsKey(exposedId)) {
                    while (nextFreePropertyGroupId < int.MaxValue && pendingExtensions.PropertyGroups.ContainsKey(nextFreePropertyGroupId))
                        nextFreePropertyGroupId++;
                    if (nextFreePropertyGroupId == int.MaxValue && pendingExtensions.PropertyGroups.ContainsKey(int.MaxValue))
                        return new IOReadResult(IOCode.FileParsingError, "3MF file exhausted positive property group resource IDs");
                    exposedId = nextFreePropertyGroupId;
                    if (nextFreePropertyGroupId < int.MaxValue)
                        nextFreePropertyGroupId++;
                }
                part.ExposedPropertyGroupIds[localId] = exposedId;
                if (exposedId == localId) {
                    pendingExtensions.PropertyGroups[exposedId] = kv.Value;
                } else if (kv.Value.Kind == ThreeMFPropertyGroupKind.BaseMaterials) {
                    pendingExtensions.PropertyGroups[exposedId] = ThreeMFPropertyGroup.CreateBaseMaterials(exposedId, kv.Value.BaseMaterials);
                } else {
                    pendingExtensions.PropertyGroups[exposedId] = ThreeMFPropertyGroup.CreateColorGroup(exposedId, kv.Value.Colors);
                }
            }
            return IOReadResult.Ok;
        }


        static bool is_core(string ns)
        {
            return ns == CoreNamespace || ns == LegacyNamespace;
        }

        void check_extensions(XmlReader xml)
        {
            string required = xml.GetAttribute("requiredextensions");
            if (required == null)
                return;
            foreach (string prefix in required.Split((char[])null, StringSplitOptions.RemoveEmptyEntries)) {
                string ns = xml.LookupNamespace(prefix) ?? prefix;
                if (Array.IndexOf(HarmlessExtensions, ns) < 0)
                    emit_warning("3MF file requires the extension " + ns + ", which is not read: geometry may be missing");
            }
        }


        Component3MF parse_reference(XmlReader xml, string currentPath)
        {
            Component3MF c = new Component3MF() { Path = currentPath, Transform = Matrix4x3.Identity };
            c.ObjectID = parse_int(xml, "objectid");
            string transform = xml.GetAttribute("transform");
            if (string.IsNullOrEmpty(transform) == false)
                c.Transform = parse_transform(transform);
            // production extension: object can be in another model part
            for (int i = 0; i < xml.AttributeCount; ++i) {
                xml.MoveToAttribute(i);
                if (xml.LocalName == "path" && !is_core(xml.NamespaceURI) && xml.NamespaceURI.Length > 0)
                    c.Path = normalize_path(xml.Value);
            }
            xml.MoveToElement();
            return c;
        }


        static Matrix4x3 parse_transform(string s)
        {
            string[] tokens = s.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
            if (tokens.Length != 12)
                throw new FormatException("3MF transform must have 12 values: " + s);
            double[] m = new double[12];
            for (int i = 0; i < 12; ++i)
                m[i] = MeshIOUtil.ParseDouble(tokens[i]);
            // 3MF: [x y z 1] * [m00 m01 m02; m10 m11 m12; m20 m21 m22; m30 m31 m32]
            // so x' = m00*x + m10*y + m20*z + m30, ie the column-vector matrix is the transpose
            return new Matrix4x3() {
                R = new Matrix3d(m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]),
                T = new Vector3d(m[9], m[10], m[11])
            };
        }


        Object3MF find_object(ZipArchive zip, Dictionary<string, ModelPart3MF> parts, string path, int id, ThreeMFExtensionData pendingExtensions, out ModelPart3MF part, out IOReadResult result)
        {
            result = IOReadResult.Ok;
            if (parts.TryGetValue(path, out part) == false) {
                string unit;
                result = read_model_part(zip, path, parts, null, pendingExtensions, out unit);
                if (result.code != IOCode.Ok)
                    return null;
                if (unit != FileUnit)
                    emit_warning("3MF part " + path + " has the unit '" + unit + "', it is scaled as '" + FileUnit + "', the unit of the root model");
                part = parts[path];
            }
            Object3MF obj;
            if (part.Objects.TryGetValue(id, out obj))
                return obj;
            result = new IOReadResult(IOCode.FileParsingError, string.Format("3MF object {0} not found in {1}", id, path));
            return null;
        }


        // Memoized DAG walk to determine whether a build item needs face groups or vertex colors before AppendNewMesh.
        IOReadResult inspect_item_features(ZipArchive zip, Dictionary<string, ModelPart3MF> parts, Object3MF obj,
            string path, ModelPart3MF part, ThreeMFExtensionData pendingExtensions, int depth, HashSet<Object3MF> visited, ref bool hasTriangleSets, ref bool hasProperties)
        {
            throw_if_cancelled();
            if (depth > 64)
                return new IOReadResult(IOCode.FileParsingError, "3MF components are nested too deeply (cyclic reference?)");
            if (!visited.Add(obj))
                return IOReadResult.Ok;

            if (obj.PropertyGroupId.HasValue && part.ExposedPropertyGroupIds.ContainsKey(obj.PropertyGroupId.Value))
                hasProperties = true;
            if (obj.Mesh != null) {
                if (obj.Mesh.TriangleSets != null && obj.Mesh.TriangleSets.Count > 0)
                    hasTriangleSets = true;
                if (obj.Mesh.TriangleProps != null && obj.Mesh.TriangleProps.Count > 0)
                    hasProperties = true;
            }
            foreach (Component3MF c in obj.Components) {
                ModelPart3MF childPart;
                IOReadResult res;
                Object3MF child = find_object(zip, parts, c.Path, c.ObjectID, pendingExtensions, out childPart, out res);
                if (child == null)
                    return res;
                res = inspect_item_features(zip, parts, child, c.Path, childPart, pendingExtensions, depth + 1, visited, ref hasTriangleSets, ref hasProperties);
                if (res.code != IOCode.Ok)
                    return res;
            }
            return IOReadResult.Ok;
        }


        static ThreeMFTriangleProperty resolve_raw_property(Object3MF obj, ModelPart3MF part, Mesh3MF mesh, int triIndex, out ThreeMFPropertyGroup localGroup)
        {
            localGroup = null;
            RawTriangleProp rp = (mesh.TriangleProps != null && triIndex < mesh.TriangleProps.Count)
                ? mesh.TriangleProps[triIndex]
                : default(RawTriangleProp);
            if (rp.Dropped)
                return ThreeMFTriangleProperty.None;
            int localPid;
            if (rp.HasPid)
                localPid = rp.Pid;
            else if (obj.PropertyGroupId.HasValue)
                localPid = obj.PropertyGroupId.Value;
            else
                return ThreeMFTriangleProperty.None;

            if (!part.PropertyGroups.TryGetValue(localPid, out localGroup) || localGroup.Count == 0)
                return ThreeMFTriangleProperty.None;

            int p1, p2, p3;
            if (rp.HasP1) {
                p1 = rp.P1;
                p2 = rp.HasP2 ? rp.P2 : p1;
                p3 = rp.HasP3 ? rp.P3 : p1;
            } else if (obj.PropertyIndex.HasValue && (!rp.HasPid || (obj.PropertyGroupId.HasValue && rp.Pid == obj.PropertyGroupId.Value))) {
                p1 = p2 = p3 = obj.PropertyIndex.Value;
            } else {
                return ThreeMFTriangleProperty.None;
            }

            int exposedPid;
            if (!part.ExposedPropertyGroupIds.TryGetValue(localPid, out exposedPid))
                return ThreeMFTriangleProperty.None;
            return new ThreeMFTriangleProperty(exposedPid, p1, p2, p3);
        }


        static double vector_length_exact(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (m == 0.0)
                return 0.0;
            int e = BeamLattice3.BinaryExponent(m);
            double x = CoreMath.Ldexp(v.x, -e);
            double y = CoreMath.Ldexp(v.y, -e);
            double z = CoreMath.Ldexp(v.z, -e);
            return CoreMath.Ldexp(Math.Sqrt(x * x + y * y + z * z), e);
        }


        IOReadResult transform_beam_lattice(BeamLattice3 src, Matrix4x3 transform, double scale, bool dropOffendingBeams, out bool isPositionError, out BeamLattice3 dst)
        {
            isPositionError = false;
            dst = null;
            if (!transform.R.Row0.IsFinite || !transform.R.Row1.IsFinite || !transform.R.Row2.IsFinite)
                return new IOReadResult(IOCode.FileParsingError, "3MF beam lattice transform contains non-finite entries");

            double detSign = ExactPredicates.Orient3d(Vector3d.Zero, transform.R.Row0, transform.R.Row1, transform.R.Row2);
            if (detSign == 0.0)
                return new IOReadResult(IOCode.FileParsingError, "3MF beam lattice transform is singular (determinant 0)");

            double r0 = vector_length_exact(transform.R.Row0);
            double r1 = vector_length_exact(transform.R.Row1);
            double r2 = vector_length_exact(transform.R.Row2);
            if (r0 <= 0.0 || r1 <= 0.0 || r2 <= 0.0 || !MathUtil.IsFinite(r0) || !MathUtil.IsFinite(r1) || !MathUtil.IsFinite(r2))
                return new IOReadResult(IOCode.FileParsingError, "3MF beam lattice transform has invalid row scale");

            int e0 = BeamLattice3.BinaryExponent(r0);
            int e1 = BeamLattice3.BinaryExponent(r1);
            int e2 = BeamLattice3.BinaryExponent(r2);
            Vector3d n0 = new Vector3d(CoreMath.Ldexp(transform.R.Row0.x, -e0), CoreMath.Ldexp(transform.R.Row0.y, -e0), CoreMath.Ldexp(transform.R.Row0.z, -e0));
            Vector3d n1 = new Vector3d(CoreMath.Ldexp(transform.R.Row1.x, -e1), CoreMath.Ldexp(transform.R.Row1.y, -e1), CoreMath.Ldexp(transform.R.Row1.z, -e1));
            Vector3d n2 = new Vector3d(CoreMath.Ldexp(transform.R.Row2.x, -e2), CoreMath.Ldexp(transform.R.Row2.y, -e2), CoreMath.Ldexp(transform.R.Row2.z, -e2));
            double normDet = Math.Abs(n0.Dot(n1.Cross(n2)));
            if (normDet == 0.0 || !MathUtil.IsFinite(normDet))
                return new IOReadResult(IOCode.FileParsingError, "3MF beam lattice transform is singular (determinant underflows to 0)");

            // Normalize unit-length rows for shear detection: det(row_i / r_i) = normDet * 2^(e0+e1+e2) / (r0*r1*r2).
            double s0 = CoreMath.Ldexp(r0, -e0);
            double s1 = CoreMath.Ldexp(r1, -e1);
            double s2 = CoreMath.Ldexp(r2, -e2);
            double unitDet = normDet / (s0 * s1 * s2);

            double rScale;
            if (r0 == r1 && r1 == r2 && Math.Abs(unitDet - 1.0) <= 1e-12) {
                // Keep exact uniform scale (identity, rotation, reflection, 2^k) bit-for-bit free of Exp/Log rounding.
                rScale = r0;
            } else {
                double rMin = Math.Min(r0, Math.Min(r1, r2));
                double rMax = Math.Max(r0, Math.Max(r1, r2));
                if ((rMax / rMin) > (1.0 + 1e-6) || Math.Abs(unitDet - 1.0) > 1e-6)
                    emit_expand_warning("3MF beam lattice uses non-uniform or shear transform; radii are scaled by |det|^(1/3)");
                // Compute |det(R)|^(1/3) = (normDet * 2^(e0+e1+e2))^(1/3) in exponent-split form without overflow/underflow.
                int sumE = e0 + e1 + e2;
                int q = sumE >= 0 ? sumE / 3 : (sumE - 2) / 3;
                int rem = sumE - 3 * q;
                double scaledDet = CoreMath.Ldexp(normDet, rem);
                rScale = CoreMath.Ldexp(CoreMath.Exp(CoreMath.Log(scaledDet) / 3.0), q);
            }

            double totalScale = scale * rScale;
            if (!MathUtil.IsFinite(totalScale) || totalScale <= 0.0)
                return new IOReadResult(IOCode.FileParsingError, "3MF beam lattice transform produces an invalid radius scale");

            double minLen = (totalScale == 1.0) ? src.MinLength : src.MinLength * totalScale;
            double defRad = (totalScale == 1.0) ? src.DefaultRadius : src.DefaultRadius * totalScale;
            if (!MathUtil.IsFinite(minLen) || !MathUtil.IsFinite(defRad) || defRad <= 0.0)
                return new IOReadResult(IOCode.FileParsingError, "3MF beam lattice scaled parameters are not finite or positive");

            BeamLattice3 result = new BeamLattice3() {
                MinLength = minLen,
                DefaultRadius = defRad,
                DefaultCapMode = src.DefaultCapMode
            };
            result.Nodes.Capacity = src.Nodes.Count;
            for (int i = 0; i < src.Nodes.Count; ++i) {
                if ((i & 4095) == 0)
                    throw_if_cancelled();
                Vector3d p = scale * transform.Apply(src.Nodes[i]);
                if (ReadOptions.RejectsPosition(readOptions, p.x, p.y, p.z)) {
                    isPositionError = true;
                    return ReadOptions.NonFinitePosition(p.x, p.y, p.z);
                }
                result.Nodes.Add(p);
            }
            result.Beams.Capacity = src.Beams.Count;
            for (int i = 0; i < src.Beams.Count; ++i) {
                if ((i & 4095) == 0)
                    throw_if_cancelled();
                BeamLatticeBeam b = src.Beams[i];
                double br1 = (totalScale == 1.0) ? b.R1 : b.R1 * totalScale;
                double br2 = (totalScale == 1.0) ? b.R2 : b.R2 * totalScale;
                if (!MathUtil.IsFinite(br1) || br1 <= 0.0 || !MathUtil.IsFinite(br2) || br2 <= 0.0) {
                    if (dropOffendingBeams) {
                        emit_expand_warning("3MF beam lattice beam " + i + " scaled radius is not finite or positive; skipping beam");
                        continue;
                    }
                    return new IOReadResult(IOCode.FileParsingError, "3MF beam lattice scaled beam radius is not finite or positive");
                }
                result.Beams.Add(new BeamLatticeBeam(b.V1, b.V2, br1, br2, b.Cap1, b.Cap2));
            }
            dst = result;
            return IOReadResult.Ok;
        }


        IOReadResult append_object(ZipArchive zip, Dictionary<string, ModelPart3MF> parts, Object3MF obj,
            string path, ModelPart3MF part, Matrix4x3 transform, double scale, IMeshBuilder builder,
            ThreeMFExtensionData pendingExtensions, ThreeMFMeshExtensions meshExt, bool hasAnyProps, bool wantColors, bool wantGroups, ref int nextGroupId, int depth)
        {
            throw_if_cancelled();
            if (depth > 64)
                return new IOReadResult(IOCode.FileParsingError, "3MF components are nested too deeply (cyclic reference?)");

            long vCount = obj.Mesh != null ? obj.Mesh.Vertices.Count : 0;
            long tCount = obj.Mesh != null ? obj.Mesh.Triangles.Count : 0;
            long bCount = (obj.Mesh != null && obj.Mesh.BeamLattice != null) ? obj.Mesh.BeamLattice.Beams.Count : 0;
            if (effHasMaxVertices && vCount > effMaxVertices - nAppendedVertices)
                return too_many_vertices();
            if (effHasMaxTriangles && tCount > effMaxTriangles - nAppendedTriangles)
                return too_many_triangles();
            if (MaxBeams > 0 && bCount > MaxBeams - nAppendedBeams)
                return cap_exceeded("MaxBeams", MaxBeams);
            long baseCost = 1 + vCount + tCount + bCount;
            if (add_appended(baseCost) == false)
                return too_large();
            nAppendedVertices += vCount;
            nAppendedTriangles += tCount;
            nAppendedBeams += bCount;

            bool includeTriangleSets = obj.Mesh != null && obj.Mesh.TriangleSets != null && obj.Mesh.TriangleSets.Count > 0;
            if (includeTriangleSets) {
                long setElemCost = obj.Mesh.TriangleSets.Count;
                bool setsOverLimit = setElemCost > effMaxElements - nAppended;
                if (!setsOverLimit) {
                    int setCostOps = 0;
                    for (int si = 0; si < obj.Mesh.TriangleSets.Count && !setsOverLimit; ++si) {
                        RawTriangleSet rts = obj.Mesh.TriangleSets[si];
                        for (int ri = 0; ri < rts.Ranges.Count; ++ri) {
                            if ((setCostOps++ & 4095) == 0)
                                throw_if_cancelled();
                            long span = (long)rts.Ranges[ri].End - rts.Ranges[ri].Start + 1;
                            if (span > effMaxElements - nAppended - setElemCost) {
                                setsOverLimit = true;
                                break;
                            }
                            setElemCost += span;
                        }
                    }
                }
                if (setsOverLimit) {
                    includeTriangleSets = false;
                    emit_trisets_limit_warning(path);
                } else {
                    nAppended += setElemCost;
                }
            }

            bool hasBeams = obj.Mesh != null && obj.Mesh.BeamLattice != null && obj.Mesh.BeamLattice.Beams.Count > 0;
            if (obj.Components.Count == 0 && (obj.Mesh == null || (obj.Mesh.Triangles.Count == 0 && !hasBeams)))
                emit_warning("3MF object " + (obj.Name ?? "without name") + " in " + path + " has no triangles");

            if (obj.Mesh != null) {
                Mesh3MF mesh = obj.Mesh;
                bool hasTriangles = mesh.Triangles.Count > 0;
                bool skipRawVertices = hasBeams && !hasTriangles;

                if (skipRawVertices) {
                    for (int i = 0; i < mesh.Vertices.Count; ++i) {
                        if ((i & 4095) == 0)
                            throw_if_cancelled();
                        Vector3d p = scale * transform.Apply(mesh.Vertices[i]);
                        if (ReadOptions.RejectsPosition(readOptions, p.x, p.y, p.z))
                            return ReadOptions.NonFinitePosition(p.x, p.y, p.z);
                    }
                } else {
                    // Optional deterministic integer-accumulated per-vertex color transfer (canonical triangle order, double divide).
                    long[] colSumR = null, colSumG = null, colSumB = null;
                    int[] colCount = null;
                    bool hasObjectOrTriProps = obj.PropertyGroupId.HasValue || (mesh.TriangleProps != null && mesh.TriangleProps.Count > 0);
                    if (wantColors && hasObjectOrTriProps) {
                        colSumR = new long[mesh.Vertices.Count];
                        colSumG = new long[mesh.Vertices.Count];
                        colSumB = new long[mesh.Vertices.Count];
                        colCount = new int[mesh.Vertices.Count];
                        for (int ti = 0; ti < mesh.Triangles.Count; ++ti) {
                            if ((ti & 4095) == 0)
                                throw_if_cancelled();
                            Index3i t = mesh.Triangles[ti];
                            if (t.a < 0 || t.b < 0 || t.c < 0 || t.a >= mesh.Vertices.Count || t.b >= mesh.Vertices.Count || t.c >= mesh.Vertices.Count || t.a == t.b || t.b == t.c || t.a == t.c)
                                continue;
                            ThreeMFPropertyGroup localGroup;
                            ThreeMFTriangleProperty prop = resolve_raw_property(obj, part, mesh, ti, out localGroup);
                            if (!prop.HasProperty || localGroup == null)
                                continue;
                            Colorb c1 = localGroup.GetColor(prop.P1);
                            Colorb c2 = localGroup.GetColor(prop.P2);
                            Colorb c3 = localGroup.GetColor(prop.P3);
                            colSumR[t.a] += c1.r; colSumG[t.a] += c1.g; colSumB[t.a] += c1.b; colCount[t.a]++;
                            colSumR[t.b] += c2.r; colSumG[t.b] += c2.g; colSumB[t.b] += c2.b; colCount[t.b]++;
                            colSumR[t.c] += c3.r; colSumG[t.c] += c3.g; colSumB[t.c] += c3.b; colCount[t.c]++;
                        }
                    }

                    bool[] beamOnly = mesh.BeamOnlyVertex;
                    if (builder is DMesh3Builder dmb) {
                        int reserveVerts = mesh.Vertices.Count;
                        if (beamOnly != null) {
                            reserveVerts = 0;
                            for (int i = 0; i < beamOnly.Length; ++i)
                                if (!beamOnly[i])
                                    reserveVerts++;
                        }
                        dmb.ReserveActiveMesh(reserveVerts, mesh.Triangles.Count);
                    }
                    int[] map = new int[mesh.Vertices.Count];
                    for (int i = 0; i < mesh.Vertices.Count; ++i) {
                        if ((i & 4095) == 0)
                            throw_if_cancelled();
                        Vector3d p = scale * transform.Apply(mesh.Vertices[i]);
                        if (ReadOptions.RejectsPosition(readOptions, p.x, p.y, p.z))
                            return ReadOptions.NonFinitePosition(p.x, p.y, p.z);
                        if (beamOnly != null && beamOnly[i]) {
                            map[i] = -1;
                            continue;
                        }
                        NewVertexInfo vinfo = new NewVertexInfo(p);
                        if (colCount != null && colCount[i] > 0) {
                            vinfo.bHaveC = true;
                            double denom = 255.0 * colCount[i];
                            vinfo.c = new Vector3f((float)(colSumR[i] / denom), (float)(colSumG[i] / denom), (float)(colSumB[i] / denom));
                        }
                        map[i] = builder.AppendVertex(vinfo);
                    }

                    // Resolve triangle-set group IDs before appending triangles so DMesh3 gets groups immediately.
                    int[] triGroups = null;
                    int[] triIdMap = null;
                    List<ThreeMFTriangleSet> localSets = null;
                    if (includeTriangleSets) {
                        if (wantGroups)
                            triGroups = new int[mesh.Triangles.Count];
                        triIdMap = new int[mesh.Triangles.Count];
                        for (int ti = 0; ti < triIdMap.Length; ++ti) {
                            if ((ti & 4095) == 0)
                                throw_if_cancelled();
                            triIdMap[ti] = -1;
                        }
                        localSets = new List<ThreeMFTriangleSet>(mesh.TriangleSets.Count);
                        bool warnedOverlap = false;
                        int rangeOp = 0;
                        for (int si = 0; si < mesh.TriangleSets.Count; ++si) {
                            RawTriangleSet rts = mesh.TriangleSets[si];
                            int gid = wantGroups ? nextGroupId++ : 0;
                            localSets.Add(new ThreeMFTriangleSet(rts.Name, rts.Identifier, gid));
                            if (wantGroups && triGroups != null) {
                                for (int ri = 0; ri < rts.Ranges.Count; ++ri) {
                                    RawRefRange range = rts.Ranges[ri];
                                    for (int idx = range.Start; idx <= range.End; ++idx) {
                                        if ((rangeOp++ & 4095) == 0)
                                            throw_if_cancelled();
                                        if (triGroups[idx] != 0 && triGroups[idx] != gid && !warnedOverlap) {
                                            warnedOverlap = true;
                                            emit_expand_warning("3MF overlapping triangle sets overwrite earlier triangle group assignments");
                                        }
                                        triGroups[idx] = gid;
                                    }
                                }
                            }
                        }
                    }

                    // a mirroring transform must not change the sign of the volume (3MF core specification, 3.3), so it turns the triangles
                    bool bFlip = transform.IsMirroring();
                    int nInvalid = 0;
                    for (int ti = 0; ti < mesh.Triangles.Count; ++ti) {
                        if ((ti & 4095) == 0)
                            throw_if_cancelled();
                        Index3i t = mesh.Triangles[ti];
                        if (t.a < 0 || t.b < 0 || t.c < 0 || t.a >= map.Length || t.b >= map.Length || t.c >= map.Length || t.a == t.b || t.b == t.c || t.a == t.c) {
                            nInvalid++;
                            continue;
                        }
                        int tid;
                        if (wantGroups && triGroups != null)
                            tid = builder.AppendTriangle(map[t.a], map[bFlip ? t.c : t.b], map[bFlip ? t.b : t.c], triGroups[ti]);
                        else
                            tid = builder.AppendTriangle(map[t.a], map[bFlip ? t.c : t.b], map[bFlip ? t.b : t.c]);
                        if (tid < 0)
                            continue;
                        if (triIdMap != null)
                            triIdMap[ti] = tid;

                        if (hasAnyProps) {
                            if (hasObjectOrTriProps) {
                                ThreeMFPropertyGroup localGroup;
                                ThreeMFTriangleProperty prop = resolve_raw_property(obj, part, mesh, ti, out localGroup);
                                if (prop.HasProperty && localGroup != null) {
                                    // Match emitted corner order when mirroring swaps b and c.
                                    ThreeMFTriangleProperty emittedProp = bFlip
                                        ? new ThreeMFTriangleProperty(prop.PropertyGroupId, prop.P1, prop.P3, prop.P2)
                                        : prop;
                                    meshExt.TriangleProperties.Add(emittedProp);
                                    meshExt.TriangleColors.Add(localGroup.GetColor(prop.P1));
                                } else {
                                    meshExt.TriangleProperties.Add(ThreeMFTriangleProperty.None);
                                    meshExt.TriangleColors.Add(null);
                                }
                            } else {
                                meshExt.TriangleProperties.Add(ThreeMFTriangleProperty.None);
                                meshExt.TriangleColors.Add(null);
                            }
                        }
                    }

                    if (localSets != null && triIdMap != null) {
                        int rangeOp = 0;
                        for (int si = 0; si < mesh.TriangleSets.Count; ++si) {
                            RawTriangleSet rts = mesh.TriangleSets[si];
                            ThreeMFTriangleSet outSet = localSets[si];
                            if (rts.Ranges.Count > 0) {
                                HashSet<int> seen = new HashSet<int>();
                                for (int ri = 0; ri < rts.Ranges.Count; ++ri) {
                                    RawRefRange range = rts.Ranges[ri];
                                    for (int idx = range.Start; idx <= range.End; ++idx) {
                                        if ((rangeOp++ & 4095) == 0)
                                            throw_if_cancelled();
                                        int emittedTid = triIdMap[idx];
                                        if (emittedTid >= 0 && seen.Add(emittedTid))
                                            outSet.TriangleIndices.Add(emittedTid);
                                    }
                                }
                            }
                            meshExt.TriangleSets.Add(outSet);
                        }
                    }

                    if (nInvalid > 0)
                        emit_warning(string.Format("skipped {0} invalid 3MF triangles", nInvalid));
                }

                if (hasBeams && !TessellateBeamLattices)
                    emit_warning("3MF object " + (obj.Name ?? "without name") + " in " + path + " has a beam lattice of " + bCount
                        + " beams, which is not in the mesh: see Extensions or set TessellateBeamLattices");

                if (mesh.BeamLattice != null) {
                    bool isPosErr;
                    BeamLattice3 transformed;
                    IOReadResult beamRes = transform_beam_lattice(mesh.BeamLattice, transform, scale, hasTriangles || !TessellateBeamLattices, out isPosErr, out transformed);
                    if (beamRes.code != IOCode.Ok) {
                        if ((hasTriangles || !TessellateBeamLattices) && !isPosErr) {
                            emit_expand_warning(beamRes.message + "; skipping beam lattice");
                            transformed = null;
                        } else {
                            return beamRes;
                        }
                    }
                    if (transformed != null && (transformed.Beams.Count > 0 || mesh.BeamLattice.Beams.Count == 0)) {
                        meshExt.BeamLattices.Add(transformed);
                        pendingExtensions.BeamLattices.Add(transformed);

                        if (TessellateBeamLattices && transformed.Beams.Count > 0) {
                            long remTri = effHasMaxTriangles
                                ? Math.Min(BeamLattice3.MaxTessellatedTriangles, effMaxTriangles - nAppendedTriangles)
                                : BeamLattice3.MaxTessellatedTriangles;
                            long remVert = effHasMaxVertices ? effMaxVertices - nAppendedVertices : long.MaxValue;
                            long remElem = effMaxElements - nAppended;
                            if (remTri <= 0)
                                return effHasMaxTriangles ? too_many_triangles() : fail_limit("3MF beam lattice exceeds MaxTessellatedTriangles");
                            if (remVert <= 0)
                                return too_many_vertices();
                            if (remElem <= 0)
                                return too_large();

                            DMesh3 latMesh = null;
                            string tessErr = string.Empty;
                            bool tessOk = false;
                            bool tessThrew = false;
                            ProgressCancel cancelBridge = (effCancelA.CanBeCanceled || effCancelB.CanBeCanceled)
                                ? new ProgressCancel(() => is_cancelled())
                                : null;
                            try {
                                tessOk = transformed.TryToDMesh3(BeamLatticeRadialSegments, remTri, remVert, remElem, cancelBridge, out latMesh, out tessErr);
                            } catch (InvalidOperationException ex) {
                                tessThrew = true;
                                tessErr = ex.Message;
                            }
                            if (!tessOk) {
                                if (tessThrew) {
                                    bool isNonFinite = tessErr.IndexOf("non-finite", StringComparison.OrdinalIgnoreCase) >= 0;
                                    if (hasTriangles && (!isNonFinite || (readOptions != null && readOptions.AllowNonFiniteCoordinates))) {
                                        emit_expand_warning(tessErr + "; skipping beam lattice tessellation");
                                        latMesh = null;
                                    } else {
                                        return new IOReadResult(IOCode.FileParsingError, tessErr);
                                    }
                                } else if (tessErr.Contains("MaxTriangles")) {
                                    return effHasMaxTriangles ? too_many_triangles() : fail_limit(tessErr);
                                } else if (tessErr.Contains("MaxVertices")) {
                                    return too_many_vertices();
                                } else if (tessErr.Contains("MaxElements")) {
                                    return too_large();
                                } else if (tessErr.Contains("MaxTessellatedTriangles")) {
                                    return fail_limit(tessErr);
                                } else if (hasTriangles) {
                                    emit_expand_warning(tessErr + "; skipping beam lattice tessellation");
                                    latMesh = null;
                                } else {
                                    return new IOReadResult(IOCode.FileParsingError, tessErr);
                                }
                            }

                            if (latMesh != null) {
                                nAppendedVertices += latMesh.VertexCount;
                                nAppendedTriangles += latMesh.TriangleCount;
                                if (add_appended((long)latMesh.VertexCount + latMesh.TriangleCount) == false)
                                    return too_large();

                                int[] lmap = new int[latMesh.MaxVertexID];
                                foreach (int vid in latMesh.VertexIndices())
                                    lmap[vid] = builder.AppendVertex(new NewVertexInfo(latMesh.GetVertex(vid)));
                                foreach (int tid in latMesh.TriangleIndices()) {
                                    Index3i t = latMesh.GetTriangle(tid);
                                    int outTid = wantGroups
                                        ? builder.AppendTriangle(lmap[t.a], lmap[t.b], lmap[t.c], 0)
                                        : builder.AppendTriangle(lmap[t.a], lmap[t.b], lmap[t.c]);
                                    if (outTid >= 0 && hasAnyProps) {
                                        meshExt.TriangleProperties.Add(ThreeMFTriangleProperty.None);
                                        meshExt.TriangleColors.Add(null);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            foreach (Component3MF c in obj.Components) {
                if (is_cancelled())
                    return cancelled_result();
                ModelPart3MF childPart;
                IOReadResult result;
                Object3MF child = find_object(zip, parts, c.Path, c.ObjectID, pendingExtensions, out childPart, out result);
                if (child == null)
                    return result;
                result = append_object(zip, parts, child, c.Path, childPart, c.Transform.Then(transform), scale, builder, pendingExtensions, meshExt, hasAnyProps, wantColors, wantGroups, ref nextGroupId, depth + 1);
                if (result.code != IOCode.Ok)
                    return result;
            }
            return IOReadResult.Ok;
        }


        static long effective_cap(long a, long b, bool bStrictZero, out bool hasLimit)
        {
            if (bStrictZero) {
                hasLimit = true;
                return 0;
            }
            if (a <= 0 && b <= 0) {
                hasLimit = false;
                return 0;
            }
            hasLimit = true;
            if (a <= 0) return b;
            if (b <= 0) return a;
            return Math.Min(a, b);
        }

        static int effective_cap(int a, int b, bool bStrictZero, out bool hasLimit)
        {
            if (bStrictZero) {
                hasLimit = true;
                return 0;
            }
            if (a <= 0 && b <= 0) {
                hasLimit = false;
                return 0;
            }
            hasLimit = true;
            if (a <= 0) return b;
            if (b <= 0) return a;
            return Math.Min(a, b);
        }

        static long saturate_mul(long a, long b)
        {
            if (a <= 0 || b <= 0) return 0;
            return a > long.MaxValue / b ? long.MaxValue : a * b;
        }

        bool is_cancelled()
        {
            return effCancelA.IsCancellationRequested || effCancelB.IsCancellationRequested;
        }

        IOReadResult cancelled_result()
        {
            if (limits != null)
                return limits.CancelRead();
            return new IOReadResult(IOCode.GenericReaderError, "3MF read cancelled");
        }

        IOReadResult fail_limit(string message)
        {
            if (limits != null) {
                limits.LimitExceeded = true;
                limits.LimitMessage = message;
            }
            return new IOReadResult(IOCode.FileParsingError, message);
        }

        // count one parsed vertex, triangle, or beam against MaxElements, false if the limit is exceeded
        bool add_parsed()
        {
            if (effMaxElements <= 0 || nParsed >= effMaxElements)
                return false;
            nParsed++;
            return true;
        }

        // count one parsed component or build item reference against MaxElements independently of nParsed
        // so millions of empty <item>/<component> elements cannot exhaust memory before expansion
        bool add_parsed_ref()
        {
            if (effMaxElements <= 0 || nParsedRefs >= effMaxElements)
                return false;
            nParsedRefs++;
            return true;
        }

        // count n appended elements against MaxElements, false if the limit is exceeded
        bool add_appended(long n)
        {
            if (n < 0 || effMaxElements <= 0 || n > effMaxElements - nAppended)
                return false;
            nAppended += n;
            return true;
        }

        IOReadResult too_large()
        {
            return fail_limit(string.Format(CultureInfo.InvariantCulture,
                "3MF file expands to more than {0} vertices, triangles and object instances (MaxElements)", effMaxElements));
        }

        IOReadResult too_many_vertices()
        {
            return fail_limit(string.Format(CultureInfo.InvariantCulture,
                "3MF file exceeds MaxVertices ({0})", effMaxVertices));
        }

        IOReadResult too_many_triangles()
        {
            return fail_limit(string.Format(CultureInfo.InvariantCulture,
                "3MF file exceeds MaxTriangles ({0})", effMaxTriangles));
        }

        IOReadResult cap_exceeded(string name, long limit)
        {
            return fail_limit(string.Format(CultureInfo.InvariantCulture,
                "3MF file exceeds {0} ({1})", name, limit));
        }

        sealed class ThreeMFLimitException : Exception
        {
            public ThreeMFLimitException(string message) : base(message) { }
        }

        sealed class BoundedReadStream : Stream
        {
            readonly ThreeMFReader owner;
            readonly Stream inner;
            readonly long entryMax;
            readonly string entryName;
            long entryBytes;

            public BoundedReadStream(ThreeMFReader owner, Stream inner, long entryMax, string entryName)
            {
                this.owner = owner;
                this.inner = inner;
                this.entryMax = entryMax;
                this.entryName = entryName;
            }

            public override bool CanRead { get { return true; } }
            public override bool CanSeek { get { return false; } }
            public override bool CanWrite { get { return false; } }
            public override long Length { get { throw new NotSupportedException(); } }
            public override long Position { get { throw new NotSupportedException(); } set { throw new NotSupportedException(); } }

            public override int Read(byte[] buffer, int offset, int count)
            {
                if (owner.is_cancelled()) {
                    if (owner.limits != null)
                        owner.limits.Cancelled = true;
                    throw new OperationCanceledException();
                }
                int toRead = count;
                if (owner.effHasMaxDecompressedBytes) {
                    long remainingTotal = owner.effMaxDecompressedBytes - owner.nDecompressedBytes;
                    if (remainingTotal < 0)
                        throw_exceeded();
                    long remaining = remainingTotal;
                    if (entryMax > 0) {
                        long remainingEntry = entryMax - entryBytes;
                        if (remainingEntry < 0)
                            throw_exceeded();
                        if (remainingEntry < remaining)
                            remaining = remainingEntry;
                    }
                    if (remaining < count)
                        toRead = (int)(remaining + 1L);
                }
                int n = inner.Read(buffer, offset, toRead);
                if (n > 0) {
                    entryBytes += n;
                    owner.nDecompressedBytes += n;
                    if (owner.effHasMaxDecompressedBytes &&
                        (owner.nDecompressedBytes > owner.effMaxDecompressedBytes || (entryMax > 0 && entryBytes > entryMax))) {
                        throw_exceeded();
                    }
                }
                return n;
            }

            void throw_exceeded()
            {
                long cap = entryMax > 0 ? Math.Min(owner.effMaxDecompressedBytes, entryMax) : owner.effMaxDecompressedBytes;
                string msg = string.Format(CultureInfo.InvariantCulture,
                    "3MF entry '{0}' exceeded MaxDecompressedBytes ({1} bytes)", entryName, cap);
                if (owner.limits != null) {
                    owner.limits.LimitExceeded = true;
                    owner.limits.LimitMessage = msg;
                }
                throw new ThreeMFLimitException(msg);
            }

            public override void Flush() { }
            public override long Seek(long offset, SeekOrigin origin) { throw new NotSupportedException(); }
            public override void SetLength(long value) { throw new NotSupportedException(); }
            public override void Write(byte[] buffer, int offset, int count) { throw new NotSupportedException(); }

            protected override void Dispose(bool disposing)
            {
                if (disposing)
                    inner.Dispose();
                base.Dispose(disposing);
            }
        }


        static double parse_double(XmlReader xml, string name)
        {
            string value = xml.GetAttribute(name);
            if (value == null)
                throw new FormatException("3MF: attribute " + name + " is missing");
            return MeshIOUtil.ParseDouble(value);
        }

        static bool try_parse_double(string value, out double result)
        {
            result = 0.0;
            if (string.IsNullOrEmpty(value))
                return false;
            try {
                result = MeshIOUtil.ParseDouble(value);
                return true;
            } catch (FormatException) {
                return false;
            } catch (OverflowException) {
                return false;
            }
        }

        static int parse_int(XmlReader xml, string name)
        {
            return int.Parse(xml.GetAttribute(name), NumberStyles.Integer, CultureInfo.InvariantCulture);
        }

        static bool try_parse_positive_int(string value, out int result)
        {
            if (value != null && int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out result) && result >= 1)
                return true;
            result = 0;
            return false;
        }

        static bool try_parse_non_negative_int(string value, out int result)
        {
            if (value != null && int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out result) && result >= 0)
                return true;
            result = 0;
            return false;
        }


        private void emit_warning(string sMessage)
        {
            var e = warningEvent;
            if (e != null)
                e(sMessage, null);
        }
    }
}
