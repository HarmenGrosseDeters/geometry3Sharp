using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Threading;
using System.Xml;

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
    /// Materials, colors and extensions (beam lattices, slices, ...) are ignored. Of ReadOptions, AllowNonFiniteCoordinates and Limits are honored.
    /// The namespace of the 3MF 0.93 drafts (<see cref="LegacyNamespace"/>) is read like the core namespace. A model part
    /// whose root is not a model of one of the two is an error; an unknown unit, an object without triangles, a repeated
    /// object id and a required extension that may carry geometry give a warning.
    /// Errors (not a zip package, missing model part, data that does not match its checksum, bad XML or numbers, result larger than <see cref="MaxElements"/>) are returned as
    /// <see cref="IOCode.FileParsingError"/>, exceptions are caught. A file without build items reads Ok with no meshes.
    /// The stream is left open.
    /// </summary>
    public class ThreeMFReader
    {
        /// <summary> XML namespace of the 3MF core specification </summary>
        public const string CoreNamespace = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02";
        /// <summary> XML namespace of the 3MF 0.93 drafts, with the same mesh, component and build elements </summary>
        public const string LegacyNamespace = "http://schemas.microsoft.com/3dmanufacturing/2013/01";
        // extensions a file may require without its triangles changing: materials, production (followed here), triangle sets
        static readonly string[] HarmlessExtensions = new string[] {
            "http://schemas.microsoft.com/3dmanufacturing/material/2015/02",
            "http://schemas.microsoft.com/3dmanufacturing/production/2015/06",
            "http://schemas.microsoft.com/3dmanufacturing/trianglesets/2021/07"
        };
        const string RelsNamespace = "http://schemas.openxmlformats.org/package/2006/relationships";
        const string StartPartType = "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel";
        const long MaxRelsDecompressedBytes = 4L * 1024 * 1024;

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
        /// Limit on the size of the file and of the result (default 50 million, ie a DMesh3 of a few GB): the vertices
        /// and triangles read from the model parts may not exceed it, and neither may the vertices, triangles and
        /// object instances appended after expanding build items and components.
        /// Components may reference the same object several times, so a small file can describe an exponentially
        /// large mesh, and a zip bomb can hold gigabytes of XML. If the limit is exceeded, Read returns
        /// <see cref="IOCode.FileParsingError"/>.
        /// </summary>
        public long MaxElements = 50000000;

        /// <summary>
        /// Optional limit on total vertices parsed across all model parts (including unreferenced objects) and appended
        /// after expanding build items and components. Values of 0 or less mean unlimited (default 0).
        /// </summary>
        public long MaxVertices = 0;

        /// <summary>
        /// Optional limit on total triangles parsed across all model parts (including unreferenced objects) and appended
        /// after expanding build items and components. Values of 0 or less mean unlimited (default 0).
        /// </summary>
        public long MaxTriangles = 0;

        /// <summary>
        /// Optional limit on total decompressed bytes read across <c>_rels/.rels</c>, <c>*.rels</c>, and <c>*.model</c> entries.
        /// Values of 0 or less mean unlimited (default 0). When active, <c>*.rels</c> entries are additionally capped at 4 MiB.
        /// </summary>
        public long MaxDecompressedBytes = 0;

        /// <summary>
        /// Optional limit on the number of entries in the 3MF ZIP archive. Values of 0 or less mean unlimited (default 0).
        /// </summary>
        public int MaxEntries = 0;

        /// <summary>
        /// Optional cancellation token checked while reading and expanding the 3MF package (combined with <see cref="MeshReadLimits.Cancel"/>).
        /// </summary>
        public CancellationToken Cancel = CancellationToken.None;

        long nParsed, nAppended, nParsedRefs;
        long nParsedVertices, nParsedTriangles, nAppendedVertices, nAppendedTriangles;
        long nDecompressedBytes, nParsedObjects, nUnknownElements;
        long effMaxElements, effMaxVertices, effMaxTriangles, effMaxDecompressedBytes;
        bool effHasMaxVertices, effHasMaxTriangles, effHasMaxDecompressedBytes, effHasMaxEntries;
        long effMaxObjects, effMaxUnknownElements;
        int effMaxEntries;
        CancellationToken effCancelA, effCancelB;
        MeshReadLimits limits;
        ZipChecksums checksums;


        class Mesh3MF
        {
            public List<Vector3d> Vertices = new List<Vector3d>();
            public List<Index3i> Triangles = new List<Index3i>();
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
            public Mesh3MF Mesh;
            public List<Component3MF> Components = new List<Component3MF>();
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

        IOReadResult read(Stream stream, IMeshBuilder builder)
        {
            nParsed = nAppended = nParsedRefs = 0;
            nParsedVertices = nParsedTriangles = nAppendedVertices = nAppendedTriangles = 0;
            nDecompressedBytes = nParsedObjects = nUnknownElements = 0;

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
                if (stream.CanSeek == false) {      // (ZipArchive would make the same copy, but the checksums need it too)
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
                    string startPart = find_start_part(zip);
                    if (startPart == null)
                        return new IOReadResult(IOCode.FileParsingError, "3MF package has no 3D model part");

                    Dictionary<string, Dictionary<int, Object3MF>> parts = new Dictionary<string, Dictionary<int, Object3MF>>();
                    List<Component3MF> buildItems = new List<Component3MF>();
                    string unit;
                    IOReadResult result = read_model_part(zip, startPart, parts, buildItems, out unit);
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
                        Object3MF obj = find_object(zip, parts, item.Path, item.ObjectID, out result);
                        if (obj == null)
                            return result;

                        builder.AppendNewMesh(false, false, false, false);
                        if (obj.Name != null && builder.SupportsMetaData)
                            builder.AppendMetaData("name", obj.Name);
                        result = append_object(zip, parts, obj, item.Path, item.Transform, scale, builder, 0);
                        if (result.code != IOCode.Ok)
                            return result;
                        nMeshes++;
                    }
                    if (nMeshes == 0)
                        emit_warning("3MF file has no build items");
                }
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


        Stream open_entry(ZipArchiveEntry entry, bool isRels)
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
                if (is_cancelled())
                    throw new OperationCanceledException();
                // OPC parts must not contain DTDs; prohibiting them also rules out entity expansion bombs
                XmlDocument doc = new XmlDocument() { XmlResolver = null };
                XmlReaderSettings settings = new XmlReaderSettings() { DtdProcessing = DtdProcessing.Prohibit, XmlResolver = null };
                using (Stream s = open_entry(rels, isRels: true))
                using (XmlReader xml = XmlReader.Create(s, settings))
                    doc.Load(xml);
                foreach (XmlNode node in doc.GetElementsByTagName("Relationship", RelsNamespace)) {
                    XmlElement elem = node as XmlElement;
                    if (elem != null && elem.GetAttribute("Type") == StartPartType)
                        return normalize_path(elem.GetAttribute("Target"));
                }
            }
            // fallback for packages without relationships
            if (zip.GetEntry("3D/3dmodel.model") != null)
                return "3D/3dmodel.model";
            return null;
        }


        IOReadResult read_model_part(ZipArchive zip, string path, Dictionary<string, Dictionary<int, Object3MF>> parts,
            List<Component3MF> buildItems, out string unit)
        {
            unit = "millimeter";
            ZipArchiveEntry entry = zip.GetEntry(path);
            if (entry == null)
                return new IOReadResult(IOCode.FileParsingError, "3MF package has no part " + path);

            Dictionary<int, Object3MF> objects = new Dictionary<int, Object3MF>();
            parts[path] = objects;

            bool isRels = path.EndsWith(".rels", StringComparison.OrdinalIgnoreCase);
            XmlReaderSettings settings = new XmlReaderSettings() { IgnoreComments = true, IgnoreWhitespace = true, DtdProcessing = DtdProcessing.Prohibit, XmlResolver = null };
            using (Stream s = open_entry(entry, isRels))
            using (XmlReader xml = XmlReader.Create(s, settings)) {
                Object3MF cur = null;
                bool haveRoot = false;
                long xmlStep = 0;
                while (xml.Read()) {
                    if ((++xmlStep & 255) == 0 && is_cancelled())
                        return cancelled_result();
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
                    if (!is_core(xml.NamespaceURI)) {
                        if (effMaxUnknownElements > 0 && ++nUnknownElements > effMaxUnknownElements) {
                            return fail_limit(string.Format(CultureInfo.InvariantCulture,
                                "3MF unknown-namespace element count ({0}) exceeds limit ({1}) derived from MaxVertices/MaxTriangles",
                                nUnknownElements, effMaxUnknownElements));
                        }
                        continue;
                    }
                    switch (xml.LocalName) {
                        case "model":
                            string u = xml.GetAttribute("unit");
                            if (string.IsNullOrEmpty(u) == false)
                                unit = u;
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
                            if (objects.ContainsKey(id))
                                emit_warning("3MF object id " + id + " is used twice in " + path + ", the later object replaces the earlier");
                            objects[id] = cur;
                            break;

                        case "mesh":
                            if (cur != null)
                                cur.Mesh = new Mesh3MF();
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
                                cur.Mesh.Triangles.Add(new Index3i(parse_int(xml, "v1"), parse_int(xml, "v2"), parse_int(xml, "v3")));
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


        Object3MF find_object(ZipArchive zip, Dictionary<string, Dictionary<int, Object3MF>> parts, string path, int id, out IOReadResult result)
        {
            result = IOReadResult.Ok;
            if (parts.ContainsKey(path) == false) {
                string unit;
                result = read_model_part(zip, path, parts, null, out unit);
                if (result.code != IOCode.Ok)
                    return null;
                if (unit != FileUnit)
                    emit_warning("3MF part " + path + " has the unit '" + unit + "', it is scaled as '" + FileUnit + "', the unit of the root model");
            }
            Object3MF obj;
            if (parts[path].TryGetValue(id, out obj))
                return obj;
            result = new IOReadResult(IOCode.FileParsingError, string.Format("3MF object {0} not found in {1}", id, path));
            return null;
        }


        IOReadResult append_object(ZipArchive zip, Dictionary<string, Dictionary<int, Object3MF>> parts, Object3MF obj,
            string path, Matrix4x3 transform, double scale, IMeshBuilder builder, int depth)
        {
            if (is_cancelled())
                return cancelled_result();
            if (depth > 64)
                return new IOReadResult(IOCode.FileParsingError, "3MF components are nested too deeply (cyclic reference?)");
            if (add_appended(1 + (obj.Mesh != null ? obj.Mesh.Vertices.Count + obj.Mesh.Triangles.Count : 0)) == false)
                return too_large();

            if (obj.Components.Count == 0 && (obj.Mesh == null || obj.Mesh.Triangles.Count == 0))
                emit_warning("3MF object " + (obj.Name ?? "without name") + " in " + path + " has no triangles");

            if (obj.Mesh != null) {
                Mesh3MF mesh = obj.Mesh;
                if (effHasMaxVertices) {
                    if (mesh.Vertices.Count > effMaxVertices - nAppendedVertices)
                        return too_many_vertices();
                    nAppendedVertices += mesh.Vertices.Count;
                }
                if (effHasMaxTriangles) {
                    if (mesh.Triangles.Count > effMaxTriangles - nAppendedTriangles)
                        return too_many_triangles();
                    nAppendedTriangles += mesh.Triangles.Count;
                }
                int[] map = new int[mesh.Vertices.Count];
                for (int i = 0; i < mesh.Vertices.Count; ++i) {
                    if ((i & 1023) == 0 && is_cancelled())
                        return cancelled_result();
                    Vector3d p = scale * transform.Apply(mesh.Vertices[i]);
                    if (ReadOptions.RejectsPosition(readOptions, p.x, p.y, p.z))
                        return ReadOptions.NonFinitePosition(p.x, p.y, p.z);
                    map[i] = builder.AppendVertex(new NewVertexInfo(p));
                }
                // a mirroring transform must not change the sign of the volume (3MF core specification, 3.3), so it turns the triangles
                bool bFlip = transform.IsMirroring();
                int nInvalid = 0;
                for (int ti = 0; ti < mesh.Triangles.Count; ++ti) {
                    if ((ti & 1023) == 0 && is_cancelled())
                        return cancelled_result();
                    Index3i t = mesh.Triangles[ti];
                    if (t.a < 0 || t.b < 0 || t.c < 0 || t.a >= map.Length || t.b >= map.Length || t.c >= map.Length || t.a == t.b || t.b == t.c || t.a == t.c) {
                        nInvalid++;
                        continue;
                    }
                    builder.AppendTriangle(map[t.a], map[bFlip ? t.c : t.b], map[bFlip ? t.b : t.c]);
                }
                if (nInvalid > 0)
                    emit_warning(string.Format("skipped {0} invalid 3MF triangles", nInvalid));
            }

            foreach (Component3MF c in obj.Components) {
                if (is_cancelled())
                    return cancelled_result();
                IOReadResult result;
                Object3MF child = find_object(zip, parts, c.Path, c.ObjectID, out result);
                if (child == null)
                    return result;
                result = append_object(zip, parts, child, c.Path, c.Transform.Then(transform), scale, builder, depth + 1);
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
            return new IOReadResult(IOCode.GenericReaderError, "Read cancelled.");
        }

        IOReadResult fail_limit(string message)
        {
            if (limits != null) {
                limits.LimitExceeded = true;
                limits.LimitMessage = message;
            }
            return new IOReadResult(IOCode.FileParsingError, message);
        }

        // count one parsed vertex or triangle against MaxElements, false if the limit is exceeded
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
            if (effMaxElements <= 0 || n > effMaxElements - nAppended)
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

        static int parse_int(XmlReader xml, string name)
        {
            return int.Parse(xml.GetAttribute(name), NumberStyles.Integer, CultureInfo.InvariantCulture);
        }


        private void emit_warning(string sMessage)
        {
            var e = warningEvent;
            if (e != null)
                e(sMessage, null);
        }
    }
}
