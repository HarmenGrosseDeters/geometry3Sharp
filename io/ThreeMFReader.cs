using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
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
    /// <c>m:colorgroup</c>, <c>t:trianglesets</c> (mapped onto <see cref="DMesh3"/> triangle groups when
    /// <see cref="ApplyTriangleSetsToGroups"/> is true), and <c>b:beamlattice</c> (into <see cref="BeamLattice3"/>;
    /// optionally tessellated when <see cref="TessellateBeamLattices"/> is true). Per-vertex color transfer is opt-in
    /// via <see cref="TransferColorsToVertices"/>. Other extensions (slices, textures, ...) are skipped with a warning
    /// if listed in <c>requiredextensions</c>. ReadOptions.AllowNonFiniteCoordinates is honored.
    /// The namespace of the 3MF 0.93 drafts (<see cref="LegacyNamespace"/>) is read like the core namespace. A model part
    /// whose root is not a model of one of the two is an error; an unknown unit, an object without triangles or beams, a repeated
    /// object id and a required extension that may carry geometry give a warning.
    /// Errors (not a zip package, missing model part, data that does not match its checksum, bad XML, colors, indices or numbers,
    /// or input/result exceeding <see cref="MaxElements"/>, <see cref="MaxVertices"/>, <see cref="MaxTriangles"/>,
    /// <see cref="MaxBeams"/>, or <see cref="MaxXmlBytes"/>) are returned as
    /// <see cref="IOCode.FileParsingError"/>, exceptions are caught. A file without build items reads Ok with no meshes.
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
        /// large mesh, and a zip bomb can hold gigabytes of XML. If the limit is exceeded, Read returns
        /// <see cref="IOCode.FileParsingError"/>.
        /// </summary>
        /// <remarks>
        /// Omitted <c>b:beamlattice/@minlength</c> defaults to 0.0; beam-level <c>pid</c>/<c>p1</c>/<c>p2</c>
        /// attributes are ignored.
        /// </remarks>
        public long MaxElements = 50000000;

        /// <summary>Maximum number of vertices parsed or appended (default 50 million).</summary>
        public long MaxVertices = 50000000;

        /// <summary>Maximum number of triangles parsed or appended, and maximum <c>t:refrange</c> span (default 50 million).</summary>
        public long MaxTriangles = 50000000;

        /// <summary>Maximum number of beam lattice beams parsed or appended (default 1 million).</summary>
        public long MaxBeams = 1000000;

        /// <summary>Maximum total decompressed XML bytes read across all parts of one package (default 256 MiB).</summary>
        public long MaxXmlBytes = 256L * 1024L * 1024L;

        /// <summary>
        /// If true, resolved <c>basematerials</c>/<c>m:colorgroup</c> colors are averaged per vertex (in double precision)
        /// and written as RGB <see cref="Vector3f"/> vertex colors on the built mesh (alpha is discarded because
        /// <see cref="DMesh3"/> vertex colors are RGB only). Default false preserves upstream behavior.
        /// </summary>
        public bool TransferColorsToVertices = false;

        /// <summary>
        /// If true (default), <c>t:trianglesets</c> are mapped onto <see cref="DMesh3"/> triangle groups
        /// (1-based IDs matching <see cref="ThreeMFTriangleSet.GroupId"/>). Files without triangle sets are unaffected.
        /// </summary>
        public bool ApplyTriangleSetsToGroups = true;

        /// <summary>
        /// If true, <c>b:beamlattice</c> objects are also tessellated into the builder via
        /// <see cref="BeamLattice3.ToDMesh3"/> (bounded by remaining <see cref="MaxTriangles"/>,
        /// <see cref="MaxVertices"/>, and <see cref="MaxElements"/> headroom). Default false keeps beam lattices
        /// only in <see cref="Extensions"/>.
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

        long nParsed, nAppended;
        long nParsedVertices, nParsedTriangles, nParsedBeams, nTriSetRefs;
        long nAppendedVertices, nAppendedTriangles, nAppendedBeams;
        ZipChecksums checksums;
        ThreeMFExtensions.ByteCounter xmlBytes;


        struct RawTriangleProp
        {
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
            public List<RawRefRange> Ranges = new List<RawRefRange>();
        }

        class Mesh3MF
        {
            public List<Vector3d> Vertices = new List<Vector3d>();
            public List<Index3i> Triangles = new List<Index3i>();
            public List<RawTriangleProp> TriangleProps;
            public List<RawTriangleSet> TriangleSets;
            public BeamLattice3 BeamLattice;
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
            try {
                return read(stream, builder);
            } catch (Exception e) {
                return new IOReadResult(IOCode.FileParsingError, "error reading 3MF: " + e.Message);
            }
        }


        ReadOptions readOptions;

        long nParsedProps;
        const long MaxRelsBytes = 16L * 1024L * 1024L;

        IOReadResult read(Stream stream, IMeshBuilder builder)
        {
            nParsed = nAppended = 0;
            nParsedVertices = nParsedTriangles = nParsedBeams = nTriSetRefs = nParsedProps = 0;
            nAppendedVertices = nAppendedTriangles = nAppendedBeams = 0;
            Extensions = new ThreeMFExtensionData();
            ThreeMFExtensionData pendingExtensions = new ThreeMFExtensionData();

            if (MaxElements < 0 || MaxVertices < 0 || MaxTriangles < 0 || MaxBeams < 0 || MaxXmlBytes < 0)
                return new IOReadResult(IOCode.FileParsingError, "3MF reader limits must be non-negative");
            xmlBytes = new ThreeMFExtensions.ByteCounter(MaxXmlBytes);

            if (stream.CanSeek == false) {      // (ZipArchive would make the same copy, but the checksums need it too)
                MemoryStream copy = new MemoryStream();
                stream.CopyTo(copy);
                copy.Position = 0;
                stream = copy;
            }
            ZipArchive zip = null;
            try {
                zip = new ZipArchive(stream, ZipArchiveMode.Read, true);
                checksums = new ZipChecksums(stream, zip);
            } catch (Exception e) {
                if (zip != null)
                    zip.Dispose();
                return new IOReadResult(IOCode.FileParsingError, "3MF file is not a valid zip package: " + e.Message);
            }

            using (zip) {
                if (checksums.Known == false)
                    emit_warning("the checksums of the 3MF package are not readable: damaged data is not noticed");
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
            }
            Extensions = pendingExtensions;
            return IOReadResult.Ok;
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


        Stream open_checked_xml(ZipArchiveEntry entry)
        {
            return new ThreeMFExtensions.ByteLimitStream(checksums.Open(entry), xmlBytes);
        }


        string find_start_part(ZipArchive zip)
        {
            ZipArchiveEntry rels = zip.GetEntry("_rels/.rels");
            if (rels != null) {
                // OPC parts must not contain DTDs; cap DOM load of _rels/.rels at 16 MiB (and within MaxXmlBytes).
                long relsLimit = Math.Min(MaxXmlBytes, MaxRelsBytes);
                ThreeMFExtensions.ByteCounter relsCounter = new ThreeMFExtensions.ByteCounter(relsLimit);
                XmlDocument doc = new XmlDocument() { XmlResolver = null };
                XmlReaderSettings settings = new XmlReaderSettings() {
                    DtdProcessing = DtdProcessing.Prohibit,
                    XmlResolver = null,
                    MaxCharactersInDocument = relsLimit
                };
                using (Stream s = new ThreeMFExtensions.ByteLimitStream(open_checked_xml(rels), relsCounter))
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


        IOReadResult read_model_part(ZipArchive zip, string path, Dictionary<string, ModelPart3MF> parts,
            List<Component3MF> buildItems, ThreeMFExtensionData pendingExtensions, out string unit)
        {
            unit = "millimeter";
            ZipArchiveEntry entry = zip.GetEntry(path);
            if (entry == null)
                return new IOReadResult(IOCode.FileParsingError, "3MF package has no part " + path);

            ModelPart3MF part = new ModelPart3MF();
            parts[path] = part;

            XmlReaderSettings settings = new XmlReaderSettings() {
                IgnoreComments = true,
                IgnoreWhitespace = true,
                DtdProcessing = DtdProcessing.Prohibit,
                MaxCharactersInDocument = MaxXmlBytes
            };
            using (Stream s = open_checked_xml(entry))
            using (XmlReader xml = XmlReader.Create(s, settings)) {
                Object3MF cur = null;
                ThreeMFPropertyGroup curPropGroup = null;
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
                bool warnedBeamExtras = false;
                bool haveRoot = false;

                while (xml.Read()) {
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
                                    int mid = parse_positive_int(xml, "id", "basematerials");
                                    if (part.PropertyGroups.ContainsKey(mid) || part.UnsupportedPropertyGroupIds.Contains(mid))
                                        return new IOReadResult(IOCode.FileParsingError, "3MF duplicate resource id " + mid + " in " + path);
                                    ThreeMFPropertyGroup grp = new ThreeMFPropertyGroup(mid, ThreeMFPropertyGroupKind.BaseMaterials);
                                    part.PropertyGroups[mid] = grp;
                                    if (!xml.IsEmptyElement) {
                                        curPropGroup = grp;
                                        curPropGroupDepth = xml.Depth;
                                    }
                                }
                                break;

                            case "base":
                                if (curPropGroup != null && curPropGroup.Kind == ThreeMFPropertyGroupKind.BaseMaterials) {
                                    if (++nParsedProps > MaxElements)
                                        return too_large();
                                    string colorText = xml.GetAttribute("displaycolor");
                                    Colorb c;
                                    if (!ThreeMFExtensions.TryParseColor(colorText, out c))
                                        return new IOReadResult(IOCode.FileParsingError, "3MF invalid basematerials displaycolor: '" + (colorText ?? string.Empty) + "'");
                                    string matName = xml.GetAttribute("name") ?? string.Empty;
                                    curPropGroup.BaseMaterials.Add(new ThreeMFBaseMaterial(matName, c));
                                }
                                break;

                            case "object":
                                int id;
                                if (int.TryParse(xml.GetAttribute("id"), NumberStyles.Integer, CultureInfo.InvariantCulture, out id) == false)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF object without valid id");
                                cur = new Object3MF() { Name = xml.GetAttribute("name") };
                                string objPid = xml.GetAttribute("pid");
                                if (objPid != null)
                                    cur.PropertyGroupId = parse_positive_int_value(objPid, "object/@pid");
                                string objPIndex = xml.GetAttribute("pindex");
                                if (objPIndex != null) {
                                    if (!cur.PropertyGroupId.HasValue)
                                        return new IOReadResult(IOCode.FileParsingError, "3MF object " + id + " specifies pindex without pid");
                                    cur.PropertyIndex = parse_non_negative_int_value(objPIndex, "object/@pindex");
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
                                    if (!xml.IsEmptyElement)
                                        curMeshDepth = xml.Depth;
                                }
                                break;

                            case "vertex":
                                if (cur != null && cur.Mesh != null) {
                                    if (++nParsedVertices > MaxVertices)
                                        return cap_exceeded("MaxVertices", MaxVertices);
                                    if (add_parsed() == false)
                                        return too_large();
                                    cur.Mesh.Vertices.Add(new Vector3d(parse_double(xml, "x"), parse_double(xml, "y"), parse_double(xml, "z")));
                                }
                                break;

                            case "triangle":
                                if (cur != null && cur.Mesh != null) {
                                    if (++nParsedTriangles > MaxTriangles)
                                        return cap_exceeded("MaxTriangles", MaxTriangles);
                                    if (add_parsed() == false)
                                        return too_large();
                                    int triIndex = cur.Mesh.Triangles.Count;
                                    cur.Mesh.Triangles.Add(new Index3i(parse_int(xml, "v1"), parse_int(xml, "v2"), parse_int(xml, "v3")));

                                    string pidAttr = xml.GetAttribute("pid");
                                    string p1Attr = xml.GetAttribute("p1");
                                    string p2Attr = xml.GetAttribute("p2");
                                    string p3Attr = xml.GetAttribute("p3");
                                    if (pidAttr != null || p1Attr != null || p2Attr != null || p3Attr != null) {
                                        if (p1Attr == null && (p2Attr != null || p3Attr != null))
                                            return new IOReadResult(IOCode.FileParsingError, "3MF triangle specifies p2/p3 without p1");
                                        RawTriangleProp rp = new RawTriangleProp();
                                        if (pidAttr != null) {
                                            rp.HasPid = true;
                                            rp.Pid = parse_positive_int_value(pidAttr, "triangle/@pid");
                                        }
                                        if (p1Attr != null) {
                                            if (!rp.HasPid && !cur.PropertyGroupId.HasValue)
                                                return new IOReadResult(IOCode.FileParsingError, "3MF triangle specifies p1 without pid on triangle or object");
                                            rp.HasP1 = true;
                                            rp.P1 = parse_non_negative_int_value(p1Attr, "triangle/@p1");
                                        }
                                        if (p2Attr != null) {
                                            rp.HasP2 = true;
                                            rp.P2 = parse_non_negative_int_value(p2Attr, "triangle/@p2");
                                        }
                                        if (p3Attr != null) {
                                            rp.HasP3 = true;
                                            rp.P3 = parse_non_negative_int_value(p3Attr, "triangle/@p3");
                                        }
                                        if (cur.Mesh.TriangleProps == null)
                                            cur.Mesh.TriangleProps = new List<RawTriangleProp>(triIndex + 1);
                                        while (cur.Mesh.TriangleProps.Count < triIndex)
                                            cur.Mesh.TriangleProps.Add(default(RawTriangleProp));
                                        cur.Mesh.TriangleProps.Add(rp);
                                    }
                                }
                                break;

                            case "component":
                                if (cur != null)
                                    cur.Components.Add(parse_reference(xml, path));
                                break;

                            case "item":
                                if (buildItems != null)
                                    buildItems.Add(parse_reference(xml, path));
                                break;
                        }
                    } else if (ns == ThreeMFExtensions.MaterialNamespace) {
                        if (local == "colorgroup" && resourcesDepth >= 0 && xml.Depth == resourcesDepth + 1) {
                            int cid = parse_positive_int(xml, "id", "m:colorgroup");
                            if (part.PropertyGroups.ContainsKey(cid) || part.UnsupportedPropertyGroupIds.Contains(cid))
                                return new IOReadResult(IOCode.FileParsingError, "3MF duplicate resource id " + cid + " in " + path);
                            ThreeMFPropertyGroup grp = new ThreeMFPropertyGroup(cid, ThreeMFPropertyGroupKind.ColorGroup);
                            part.PropertyGroups[cid] = grp;
                            if (!xml.IsEmptyElement) {
                                curPropGroup = grp;
                                curPropGroupDepth = xml.Depth;
                            }
                        } else if (local == "color" && curPropGroup != null && curPropGroup.Kind == ThreeMFPropertyGroupKind.ColorGroup) {
                            if (++nParsedProps > MaxElements)
                                return too_large();
                            string colorText = xml.GetAttribute("color");
                            Colorb c;
                            if (!ThreeMFExtensions.TryParseColor(colorText, out c))
                                return new IOReadResult(IOCode.FileParsingError, "3MF invalid m:color value: '" + (colorText ?? string.Empty) + "'");
                            curPropGroup.Colors.Add(c);
                        } else if (resourcesDepth >= 0 && xml.Depth == resourcesDepth + 1) {
                            IOReadResult dupRes = record_unsupported_resource_id(xml, part, path);
                            if (dupRes.code != IOCode.Ok)
                                return dupRes;
                        }
                    } else if (ns == ThreeMFExtensions.TriangleSetsNamespace) {
                        if (cur != null && cur.Mesh != null && curMeshDepth >= 0) {
                            if (local == "trianglesets") {
                                if (xml.Depth != curMeshDepth + 1 || curTriSetsDepth >= 0)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF unexpected nested t:trianglesets element in " + path);
                                if (cur.Mesh.TriangleSets == null)
                                    cur.Mesh.TriangleSets = new List<RawTriangleSet>();
                                if (!xml.IsEmptyElement)
                                    curTriSetsDepth = xml.Depth;
                            } else if (local == "triangleset") {
                                if (curTriSetsDepth < 0 || xml.Depth != curTriSetsDepth + 1)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF unexpected nested or misplaced t:triangleset element in " + path);
                                if (++nTriSetRefs > MaxElements)
                                    return too_large();
                                RawTriangleSet ts = new RawTriangleSet() {
                                    Name = xml.GetAttribute("name") ?? string.Empty,
                                    Identifier = xml.GetAttribute("identifier") ?? string.Empty
                                };
                                cur.Mesh.TriangleSets.Add(ts);
                                if (!xml.IsEmptyElement) {
                                    curTriSet = ts;
                                    curTriSetDepth = xml.Depth;
                                }
                            } else if (local == "ref" && curTriSet != null && xml.Depth == curTriSetDepth + 1) {
                                int idx = parse_non_negative_int_value(xml.GetAttribute("index"), "t:ref/@index");
                                if (++nTriSetRefs > MaxElements)
                                    return too_large();
                                curTriSet.Ranges.Add(new RawRefRange() { Start = idx, End = idx });
                            } else if (local == "refrange" && curTriSet != null && xml.Depth == curTriSetDepth + 1) {
                                int start = parse_non_negative_int_value(xml.GetAttribute("startindex"), "t:refrange/@startindex");
                                int end = parse_non_negative_int_value(xml.GetAttribute("endindex"), "t:refrange/@endindex");
                                if (end < start)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF t:refrange endindex (" + end + ") is less than startindex (" + start + ")");
                                long span = (long)end - start + 1;
                                if (span > MaxTriangles)
                                    return cap_exceeded("MaxTriangles", MaxTriangles);
                                if (span > MaxElements - nTriSetRefs)
                                    return too_large();
                                nTriSetRefs += span;
                                curTriSet.Ranges.Add(new RawRefRange() { Start = start, End = end });
                            }
                        }
                    } else if (ns == ThreeMFExtensions.BeamLatticeNamespace) {
                        if (cur != null && cur.Mesh != null && curMeshDepth >= 0) {
                            if (local == "beamlattice") {
                                if (xml.Depth != curMeshDepth + 1 || curBeamLatticeDepth >= 0)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF unexpected nested b:beamlattice element in " + path);
                                if (cur.Mesh.BeamLattice != null)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF mesh contains duplicate b:beamlattice elements in " + path);
                                double radius = parse_double(xml, "radius");
                                if (!MathUtil.IsFinite(radius) || radius <= 0.0)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF b:beamlattice radius must be finite and positive");
                                double minLength = 0.0;
                                string minLenAttr = xml.GetAttribute("minlength");
                                if (minLenAttr != null) {
                                    minLength = MeshIOUtil.ParseDouble(minLenAttr);
                                    if (!MathUtil.IsFinite(minLength) || minLength < 0.0)
                                        return new IOReadResult(IOCode.FileParsingError, "3MF b:beamlattice minlength must be finite and non-negative");
                                }
                                BeamLatticeCapMode defaultCap = BeamLatticeCapMode.Sphere;
                                string capAttr = xml.GetAttribute("cap");
                                if (capAttr != null && !ThreeMFExtensions.TryParseCapMode(capAttr, out defaultCap))
                                    return new IOReadResult(IOCode.FileParsingError, "3MF invalid b:beamlattice cap mode: '" + capAttr + "'");
                                string clipAttr = xml.GetAttribute("clippingmode");
                                if (!string.IsNullOrEmpty(clipAttr) && clipAttr != "none")
                                    emit_warning("3MF beam lattice clippingmode '" + clipAttr + "' is not applied");
                                string repAttr = xml.GetAttribute("representationmesh");
                                if (!string.IsNullOrEmpty(repAttr))
                                    emit_warning("3MF beam lattice representationmesh '" + repAttr + "' is not applied");
                                string clipMeshAttr = xml.GetAttribute("clippingmesh");
                                if (!string.IsNullOrEmpty(clipMeshAttr))
                                    emit_warning("3MF beam lattice clippingmesh '" + clipMeshAttr + "' is not applied");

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
                            } else if (local == "beams") {
                                if (curBeamLattice == null || xml.Depth != curBeamLatticeDepth + 1 || curBeamsDepth >= 0)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF unexpected nested or misplaced b:beams element in " + path);
                                if (!xml.IsEmptyElement)
                                    curBeamsDepth = xml.Depth;
                            } else if (local == "beam" && curBeamLattice != null && curBeamsDepth >= 0 && xml.Depth == curBeamsDepth + 1) {
                                if (++nParsedBeams > MaxBeams)
                                    return cap_exceeded("MaxBeams", MaxBeams);
                                if (add_parsed() == false)
                                    return too_large();
                                int v1 = parse_non_negative_int_value(xml.GetAttribute("v1"), "b:beam/@v1");
                                int v2 = parse_non_negative_int_value(xml.GetAttribute("v2"), "b:beam/@v2");
                                if (v1 == v2)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF b:beam references the same vertex index twice (" + v1 + ")");
                                double r1 = curBeamLattice.DefaultRadius;
                                string r1Attr = xml.GetAttribute("r1");
                                if (r1Attr != null)
                                    r1 = MeshIOUtil.ParseDouble(r1Attr);
                                double r2 = r1;
                                string r2Attr = xml.GetAttribute("r2");
                                if (r2Attr != null)
                                    r2 = MeshIOUtil.ParseDouble(r2Attr);
                                if (!MathUtil.IsFinite(r1) || r1 <= 0.0 || !MathUtil.IsFinite(r2) || r2 <= 0.0)
                                    return new IOReadResult(IOCode.FileParsingError, "3MF b:beam radii must be finite and strictly positive");
                                BeamLatticeCapMode? cap1 = null;
                                string cap1Attr = xml.GetAttribute("cap1");
                                if (cap1Attr != null) {
                                    BeamLatticeCapMode parsedCap;
                                    if (!ThreeMFExtensions.TryParseCapMode(cap1Attr, out parsedCap))
                                        return new IOReadResult(IOCode.FileParsingError, "3MF invalid b:beam cap1 mode: '" + cap1Attr + "'");
                                    cap1 = parsedCap;
                                }
                                BeamLatticeCapMode? cap2 = null;
                                string cap2Attr = xml.GetAttribute("cap2");
                                if (cap2Attr != null) {
                                    BeamLatticeCapMode parsedCap;
                                    if (!ThreeMFExtensions.TryParseCapMode(cap2Attr, out parsedCap))
                                        return new IOReadResult(IOCode.FileParsingError, "3MF invalid b:beam cap2 mode: '" + cap2Attr + "'");
                                    cap2 = parsedCap;
                                }
                                curBeamLattice.Beams.Add(new BeamLatticeBeam(v1, v2, r1, r2, cap1, cap2));
                            } else if ((local == "beamsets" || local == "representationmesh") && curBeamLattice != null && xml.Depth == curBeamLatticeDepth + 1 && !warnedBeamExtras) {
                                warnedBeamExtras = true;
                                emit_warning("3MF beam lattice " + local + " elements are ignored");
                            }
                        }
                    } else if (resourcesDepth >= 0 && xml.Depth == resourcesDepth + 1) {
                        IOReadResult dupRes = record_unsupported_resource_id(xml, part, path);
                        if (dupRes.code != IOCode.Ok)
                            return dupRes;
                    }
                }
            }

            IOReadResult validation = validate_model_part(part, path);
            if (validation.code != IOCode.Ok)
                return validation;
            register_property_groups(part, pendingExtensions);
            return IOReadResult.Ok;
        }


        static IOReadResult record_unsupported_resource_id(XmlReader xml, ModelPart3MF part, string path)
        {
            string idAttr = xml.GetAttribute("id");
            int rid;
            if (idAttr != null && int.TryParse(idAttr, NumberStyles.Integer, CultureInfo.InvariantCulture, out rid) && rid > 0) {
                if (part.PropertyGroups.ContainsKey(rid))
                    return new IOReadResult(IOCode.FileParsingError, "3MF duplicate resource id " + rid + " in " + path);
                part.UnsupportedPropertyGroupIds.Add(rid);
            }
            return IOReadResult.Ok;
        }


        IOReadResult validate_model_part(ModelPart3MF part, string path)
        {
            foreach (KeyValuePair<int, Object3MF> kv in part.Objects) {
                int objId = kv.Key;
                Object3MF obj = kv.Value;

                if (obj.PropertyGroupId.HasValue) {
                    int pid = obj.PropertyGroupId.Value;
                    ThreeMFPropertyGroup grp;
                    if (!part.PropertyGroups.TryGetValue(pid, out grp)) {
                        if (!part.UnsupportedPropertyGroupIds.Contains(pid))
                            return new IOReadResult(IOCode.FileParsingError, "3MF object " + objId + " in " + path + " references unknown property group id " + pid);
                        emit_warning("3MF object " + objId + " references unsupported property group id " + pid + "; properties ignored");
                    } else if (obj.PropertyIndex.HasValue && (obj.PropertyIndex.Value < 0 || obj.PropertyIndex.Value >= grp.Count)) {
                        return new IOReadResult(IOCode.FileParsingError,
                            string.Format("3MF object {0} pindex {1} is out of range for property group {2} (count {3})", objId, obj.PropertyIndex.Value, pid, grp.Count));
                    }
                }

                Mesh3MF mesh = obj.Mesh;
                if (mesh == null)
                    continue;

                if (mesh.TriangleProps != null) {
                    for (int ti = 0; ti < mesh.TriangleProps.Count; ++ti) {
                        RawTriangleProp rp = mesh.TriangleProps[ti];
                        if (!rp.HasPid && !rp.HasP1)
                            continue;
                        if (rp.HasPid && !rp.HasP1 && (!obj.PropertyGroupId.HasValue || rp.Pid != obj.PropertyGroupId.Value || !obj.PropertyIndex.HasValue))
                            return new IOReadResult(IOCode.FileParsingError, "3MF triangle " + ti + " in object " + objId + " specifies pid without p1");
                        int pid = rp.HasPid ? rp.Pid : obj.PropertyGroupId.Value;
                        ThreeMFPropertyGroup grp;
                        if (!part.PropertyGroups.TryGetValue(pid, out grp)) {
                            if (!part.UnsupportedPropertyGroupIds.Contains(pid))
                                return new IOReadResult(IOCode.FileParsingError, "3MF triangle " + ti + " in object " + objId + " references unknown property group id " + pid);
                            continue;
                        }
                        if (rp.HasP1) {
                            int p2 = rp.HasP2 ? rp.P2 : rp.P1;
                            int p3 = rp.HasP3 ? rp.P3 : rp.P1;
                            if (rp.P1 < 0 || rp.P1 >= grp.Count || p2 < 0 || p2 >= grp.Count || p3 < 0 || p3 >= grp.Count)
                                return new IOReadResult(IOCode.FileParsingError,
                                    string.Format("3MF triangle {0} property index out of range for group {1} (count {2})", ti, pid, grp.Count));
                        }
                    }
                }

                if (mesh.TriangleSets != null) {
                    int triCount = mesh.Triangles.Count;
                    for (int si = 0; si < mesh.TriangleSets.Count; ++si) {
                        RawTriangleSet ts = mesh.TriangleSets[si];
                        for (int ri = 0; ri < ts.Ranges.Count; ++ri) {
                            RawRefRange r = ts.Ranges[ri];
                            if (r.Start < 0 || r.End < r.Start || r.End >= triCount)
                                return new IOReadResult(IOCode.FileParsingError,
                                    string.Format("3MF triangle set '{0}' references triangle index range [{1}, {2}] outside mesh triangle count {3}",
                                        ts.Name, r.Start, r.End, triCount));
                        }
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
                    }
                }

                if (mesh.BeamLattice != null) {
                    // Populate lattice nodes from mesh vertices so validation checks bounds and coordinates consistently.
                    BeamLattice3 lat = mesh.BeamLattice;
                    lat.Nodes.Clear();
                    lat.Nodes.AddRange(mesh.Vertices);
                    for (int bi = 0; bi < lat.Beams.Count; ++bi) {
                        BeamLatticeBeam b = lat.Beams[bi];
                        if (b.V1 < 0 || b.V1 >= mesh.Vertices.Count || b.V2 < 0 || b.V2 >= mesh.Vertices.Count)
                            return new IOReadResult(IOCode.FileParsingError,
                                string.Format("3MF b:beam {0} references vertex index ({1}, {2}) outside mesh vertex count {3}", bi, b.V1, b.V2, mesh.Vertices.Count));
                    }
                    // Nodes may legitimately be non-finite if AllowNonFiniteCoordinates is true, so validate radii/caps/indices directly.
                    if (!MathUtil.IsFinite(lat.MinLength) || lat.MinLength < 0.0 || !MathUtil.IsFinite(lat.DefaultRadius) || lat.DefaultRadius <= 0.0)
                        return new IOReadResult(IOCode.FileParsingError, "3MF b:beamlattice parameters are invalid");
                }
            }
            return IOReadResult.Ok;
        }


        static void register_property_groups(ModelPart3MF part, ThreeMFExtensionData pendingExtensions)
        {
            foreach (KeyValuePair<int, ThreeMFPropertyGroup> kv in part.PropertyGroups) {
                int localId = kv.Key;
                int exposedId = localId;
                if (pendingExtensions.PropertyGroups.ContainsKey(exposedId)) {
                    exposedId = 1;
                    foreach (int existing in pendingExtensions.PropertyGroups.Keys) {
                        if (existing >= exposedId)
                            exposedId = existing + 1;
                    }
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
            if (depth > 64)
                return new IOReadResult(IOCode.FileParsingError, "3MF components are nested too deeply (cyclic reference?)");
            if (!visited.Add(obj))
                return IOReadResult.Ok;

            if (obj.PropertyGroupId.HasValue && part.PropertyGroups.ContainsKey(obj.PropertyGroupId.Value))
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
            int localPid;
            if (rp.HasPid)
                localPid = rp.Pid;
            else if (obj.PropertyGroupId.HasValue)
                localPid = obj.PropertyGroupId.Value;
            else
                return ThreeMFTriangleProperty.None;

            if (!part.PropertyGroups.TryGetValue(localPid, out localGroup))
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
                exposedPid = localPid;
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


        IOReadResult transform_beam_lattice(BeamLattice3 src, Matrix4x3 transform, double scale, out BeamLattice3 dst)
        {
            dst = null;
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
                    emit_warning("3MF beam lattice uses non-uniform or shear transform; radii are scaled by |det|^(1/3)");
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
                Vector3d p = scale * transform.Apply(src.Nodes[i]);
                if (ReadOptions.RejectsPosition(readOptions, p.x, p.y, p.z))
                    return ReadOptions.NonFinitePosition(p.x, p.y, p.z);
                result.Nodes.Add(p);
            }
            result.Beams.Capacity = src.Beams.Count;
            for (int i = 0; i < src.Beams.Count; ++i) {
                BeamLatticeBeam b = src.Beams[i];
                double br1 = (totalScale == 1.0) ? b.R1 : b.R1 * totalScale;
                double br2 = (totalScale == 1.0) ? b.R2 : b.R2 * totalScale;
                if (!MathUtil.IsFinite(br1) || br1 <= 0.0 || !MathUtil.IsFinite(br2) || br2 <= 0.0)
                    return new IOReadResult(IOCode.FileParsingError, "3MF beam lattice scaled beam radius is not finite or positive");
                result.Beams.Add(new BeamLatticeBeam(b.V1, b.V2, br1, br2, b.Cap1, b.Cap2));
            }
            dst = result;
            return IOReadResult.Ok;
        }


        IOReadResult append_object(ZipArchive zip, Dictionary<string, ModelPart3MF> parts, Object3MF obj,
            string path, ModelPart3MF part, Matrix4x3 transform, double scale, IMeshBuilder builder,
            ThreeMFExtensionData pendingExtensions, ThreeMFMeshExtensions meshExt, bool hasAnyProps, bool wantColors, bool wantGroups, ref int nextGroupId, int depth)
        {
            if (depth > 64)
                return new IOReadResult(IOCode.FileParsingError, "3MF components are nested too deeply (cyclic reference?)");

            long vCount = obj.Mesh != null ? obj.Mesh.Vertices.Count : 0;
            long tCount = obj.Mesh != null ? obj.Mesh.Triangles.Count : 0;
            long bCount = (obj.Mesh != null && obj.Mesh.BeamLattice != null) ? obj.Mesh.BeamLattice.Beams.Count : 0;
            long setElemCost = 0;
            if (obj.Mesh != null && obj.Mesh.TriangleSets != null) {
                setElemCost = obj.Mesh.TriangleSets.Count;
                for (int si = 0; si < obj.Mesh.TriangleSets.Count; ++si) {
                    RawTriangleSet rts = obj.Mesh.TriangleSets[si];
                    for (int ri = 0; ri < rts.Ranges.Count; ++ri) {
                        long span = (long)rts.Ranges[ri].End - rts.Ranges[ri].Start + 1;
                        if (span > MaxElements - setElemCost)
                            return too_large();
                        setElemCost += span;
                    }
                }
            }
            if (vCount > MaxVertices - nAppendedVertices)
                return cap_exceeded("MaxVertices", MaxVertices);
            if (tCount > MaxTriangles - nAppendedTriangles)
                return cap_exceeded("MaxTriangles", MaxTriangles);
            if (bCount > MaxBeams - nAppendedBeams)
                return cap_exceeded("MaxBeams", MaxBeams);
            long baseCost = 1 + vCount + tCount + bCount;
            if (setElemCost > MaxElements - baseCost)
                return too_large();
            if (add_appended(baseCost + setElemCost) == false)
                return too_large();
            nAppendedVertices += vCount;
            nAppendedTriangles += tCount;
            nAppendedBeams += bCount;

            bool hasBeams = obj.Mesh != null && obj.Mesh.BeamLattice != null && obj.Mesh.BeamLattice.Beams.Count > 0;
            if (obj.Components.Count == 0 && (obj.Mesh == null || (obj.Mesh.Triangles.Count == 0 && !hasBeams)))
                emit_warning("3MF object " + (obj.Name ?? "without name") + " in " + path + " has no triangles");

            if (obj.Mesh != null) {
                Mesh3MF mesh = obj.Mesh;
                bool skipRawVertices = TessellateBeamLattices && mesh.BeamLattice != null && mesh.Triangles.Count == 0;

                if (!skipRawVertices) {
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

                    int[] map = new int[mesh.Vertices.Count];
                    for (int i = 0; i < mesh.Vertices.Count; ++i) {
                        Vector3d p = scale * transform.Apply(mesh.Vertices[i]);
                        if (ReadOptions.RejectsPosition(readOptions, p.x, p.y, p.z))
                            return ReadOptions.NonFinitePosition(p.x, p.y, p.z);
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
                    if (mesh.TriangleSets != null && mesh.TriangleSets.Count > 0) {
                        if (wantGroups)
                            triGroups = new int[mesh.Triangles.Count];
                        triIdMap = new int[mesh.Triangles.Count];
                        for (int ti = 0; ti < triIdMap.Length; ++ti)
                            triIdMap[ti] = -1;
                        localSets = new List<ThreeMFTriangleSet>(mesh.TriangleSets.Count);
                        bool warnedOverlap = false;
                        for (int si = 0; si < mesh.TriangleSets.Count; ++si) {
                            RawTriangleSet rts = mesh.TriangleSets[si];
                            int gid = wantGroups ? nextGroupId++ : 0;
                            localSets.Add(new ThreeMFTriangleSet(rts.Name, rts.Identifier, gid));
                            if (wantGroups && triGroups != null) {
                                for (int ri = 0; ri < rts.Ranges.Count; ++ri) {
                                    RawRefRange range = rts.Ranges[ri];
                                    for (int idx = range.Start; idx <= range.End; ++idx) {
                                        if (triGroups[idx] != 0 && triGroups[idx] != gid && !warnedOverlap) {
                                            warnedOverlap = true;
                                            emit_warning("3MF overlapping triangle sets overwrite earlier triangle group assignments");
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
                        for (int si = 0; si < mesh.TriangleSets.Count; ++si) {
                            RawTriangleSet rts = mesh.TriangleSets[si];
                            ThreeMFTriangleSet outSet = localSets[si];
                            if (rts.Ranges.Count > 0) {
                                HashSet<int> seen = new HashSet<int>();
                                for (int ri = 0; ri < rts.Ranges.Count; ++ri) {
                                    RawRefRange range = rts.Ranges[ri];
                                    for (int idx = range.Start; idx <= range.End; ++idx) {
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

                if (mesh.BeamLattice != null) {
                    BeamLattice3 transformed;
                    IOReadResult beamRes = transform_beam_lattice(mesh.BeamLattice, transform, scale, out transformed);
                    if (beamRes.code != IOCode.Ok)
                        return beamRes;
                    meshExt.BeamLattices.Add(transformed);
                    pendingExtensions.BeamLattices.Add(transformed);

                    if (TessellateBeamLattices && transformed.Beams.Count > 0) {
                        long remTri = Math.Min(BeamLattice3.MaxTessellatedTriangles, MaxTriangles - nAppendedTriangles);
                        long remVert = MaxVertices - nAppendedVertices;
                        long remElem = MaxElements - nAppended;
                        if (remTri <= 0)
                            return cap_exceeded("MaxTriangles", MaxTriangles);
                        if (remVert <= 0)
                            return cap_exceeded("MaxVertices", MaxVertices);
                        if (remElem <= 0)
                            return too_large();

                        DMesh3 latMesh;
                        string tessErr;
                        if (!transformed.TryToDMesh3(BeamLatticeRadialSegments, remTri, remVert, remElem, null, out latMesh, out tessErr))
                            return new IOReadResult(IOCode.FileParsingError, tessErr);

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

            foreach (Component3MF c in obj.Components) {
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


        // count one parsed vertex, triangle, or beam against MaxElements, false if the limit is exceeded
        bool add_parsed()
        {
            return ++nParsed <= MaxElements;
        }

        // count n appended elements against MaxElements, false if the limit is exceeded
        bool add_appended(long n)
        {
            if (n < 0 || n > MaxElements - nAppended)
                return false;
            nAppended += n;
            return true;
        }

        IOReadResult too_large()
        {
            return new IOReadResult(IOCode.FileParsingError,
                string.Format("3MF file expands to more than {0} vertices, triangles and object instances (MaxElements)", MaxElements));
        }

        static IOReadResult cap_exceeded(string name, long limit)
        {
            return new IOReadResult(IOCode.FileParsingError,
                string.Format("3MF file exceeds {0} ({1})", name, limit));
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

        static int parse_positive_int(XmlReader xml, string name, string element)
        {
            return parse_positive_int_value(xml.GetAttribute(name), element + "/@" + name);
        }

        static int parse_positive_int_value(string value, string label)
        {
            int v;
            if (value == null || !int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out v) || v < 1)
                throw new FormatException("3MF: " + label + " must be a positive integer");
            return v;
        }

        static int parse_non_negative_int_value(string value, string label)
        {
            int v;
            if (value == null || !int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out v) || v < 0)
                throw new FormatException("3MF: " + label + " must be a non-negative integer");
            return v;
        }


        private void emit_warning(string sMessage)
        {
            var e = warningEvent;
            if (e != null)
                e(sMessage, null);
        }
    }
}
