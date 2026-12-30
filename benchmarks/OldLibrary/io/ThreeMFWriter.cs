using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Text;
using System.Xml;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Experimental: the struct may change. 3D affine transform (<c>x' = Linear * x + Translation</c>)
    /// written as a 3MF build-item <c>transform</c> attribute by <see cref="ThreeMFWriter"/>.
    /// </summary>
    public struct ThreeMFTransform
    {
        /// <summary>Linear 3x3 part (<c>R</c> in <c>x' = R * x + T</c>).</summary>
        public Matrix3d Linear;

        /// <summary>Translation vector (<c>T</c> in <c>x' = R * x + T</c>).</summary>
        public Vector3d Translation;

        /// <summary>Identity transform (no rotation, scaling, or translation).</summary>
        public static readonly ThreeMFTransform Identity = new ThreeMFTransform(Matrix3d.Identity, Vector3d.Zero);

        /// <summary>Create an affine transform <c>x' = linear * x + translation</c>.</summary>
        public ThreeMFTransform(Matrix3d linear, Vector3d translation)
        {
            Linear = linear;
            Translation = translation;
        }

        /// <summary>Create a pure translation transform.</summary>
        public static ThreeMFTransform FromTranslation(Vector3d translation)
        {
            return new ThreeMFTransform(Matrix3d.Identity, translation);
        }

        /// <summary>Create a rigid transform from a <see cref="Frame3d"/> (<c>FromFrameP</c>).</summary>
        public static ThreeMFTransform FromFrame(Frame3d frame)
        {
            return new ThreeMFTransform(frame.Rotation.ToRotationMatrix(), frame.Origin);
        }

        /// <summary>Create a rigid transform from a rotation and translation.</summary>
        public static ThreeMFTransform FromRotationTranslation(Quaterniond rotation, Vector3d translation)
        {
            return new ThreeMFTransform(rotation.ToRotationMatrix(), translation);
        }

        /// <summary>Apply this affine transform to <paramref name="v"/> (<c>Linear * v + Translation</c>).</summary>
        public Vector3d Apply(Vector3d v)
        {
            return Linear * v + Translation;
        }

        /// <summary>True when all 12 matrix and translation entries are finite.</summary>
        public bool IsFinite
        {
            get {
                return Linear.Row0.IsFinite && Linear.Row1.IsFinite && Linear.Row2.IsFinite && Translation.IsFinite;
            }
        }

        /// <summary>True when this transform is the exact identity.</summary>
        public bool IsIdentity
        {
            get {
                return Linear.Row0.x == 1.0 && Linear.Row0.y == 0.0 && Linear.Row0.z == 0.0 &&
                       Linear.Row1.x == 0.0 && Linear.Row1.y == 1.0 && Linear.Row1.z == 0.0 &&
                       Linear.Row2.x == 0.0 && Linear.Row2.y == 0.0 && Linear.Row2.z == 1.0 &&
                       Translation.x == 0.0 && Translation.y == 0.0 && Translation.z == 0.0;
            }
        }

        // Format as the 12-value 3MF row-vector affine matrix:
        // [x y z 1] * [m00 m01 m02; m10 m11 m12; m20 m21 m22; m30 m31 m32],
        // where x' = m00*x + m10*y + m20*z + m30 (the transpose of column-vector Linear, followed by Translation).
        internal string FormatThreeMF()
        {
            return string.Concat(
                MeshIOUtil.FormatDouble(Linear.Row0.x), " ",
                MeshIOUtil.FormatDouble(Linear.Row1.x), " ",
                MeshIOUtil.FormatDouble(Linear.Row2.x), " ",
                MeshIOUtil.FormatDouble(Linear.Row0.y), " ",
                MeshIOUtil.FormatDouble(Linear.Row1.y), " ",
                MeshIOUtil.FormatDouble(Linear.Row2.y), " ",
                MeshIOUtil.FormatDouble(Linear.Row0.z), " ",
                MeshIOUtil.FormatDouble(Linear.Row1.z), " ",
                MeshIOUtil.FormatDouble(Linear.Row2.z), " ",
                MeshIOUtil.FormatDouble(Translation.x), " ",
                MeshIOUtil.FormatDouble(Translation.y), " ",
                MeshIOUtil.FormatDouble(Translation.z));
        }
    }

    /// <summary>
    /// Write 3MF (3D Manufacturing Format) files, core specification
    /// https://github.com/3MFConsortium/spec_core
    /// 
    /// Each mesh is written as one object (named by WriteMesh.Name) with one build item (optionally positioned with
    /// <see cref="ItemTransforms"/> or the experimental <see cref="Write(Stream, List{WriteMesh}, IReadOnlyList{ThreeMFTransform}, WriteOptions)"/> overload).
    /// If options.bCombineMeshes is set, all meshes are written as a single object instead.
    /// Vertex values are written as given (no scaling), and the model is labelled with Unit (default millimeter).
    /// By default only geometry is written; pass <see cref="Extensions"/> or use the
    /// <see cref="Write(Stream, List{WriteMesh}, IReadOnlyList{ThreeMFTransform}, WriteOptions, ThreeMFWriteExtensions)"/>
    /// overload (or <see cref="WriteBeamLattice"/>) to opt into <c>basematerials</c>, <c>m:colorgroup</c>,
    /// <c>t:trianglesets</c>, and <c>b:beamlattice</c>.
    /// StandardMeshWriter always uses the default Unit; create a ThreeMFWriter to use another one.
    ///
    /// The package is byte-reproducible: every zip entry carries one fixed time (1980-01-01 00:00:00, the first a zip
    /// time stamp can hold) instead of the time of the write, so two writes of the same meshes with the same options
    /// give the same bytes on one runtime and operating system (between them the compressed bytes and the platform
    /// fields of the zip headers may differ).
    /// </summary>
    public class ThreeMFWriter
    {
        /// <summary>
        /// 3MF unit: micron, millimeter, centimeter, inch, foot or meter
        /// </summary>
        public string Unit = "millimeter";

        /// <summary>
        /// Experimental: optional per-mesh build-item transforms (matching the order and count of <c>vMeshes</c>).
        /// Null writes build items without a <c>transform</c> attribute (byte-identical to untransformed output).
        /// </summary>
        public IReadOnlyList<ThreeMFTransform> ItemTransforms;

        /// <summary>
        /// Optional manufacturing extensions (<c>basematerials</c>, <c>m:colorgroup</c>, <c>t:trianglesets</c>,
        /// <c>b:beamlattice</c>). Null preserves byte-identical core-only output.
        /// </summary>
        public ThreeMFWriteExtensions Extensions;

        /// <summary>
        /// The last-write time of every zip entry of the package: 1980-01-01 00:00:00, the first time a zip (DOS) time stamp can
        /// hold. The zip format stores the date and time fields as given, without a time zone, so the stored fields are the same
        /// on every machine (the offset of this value plays no role; it is UTC only to have one).
        /// </summary>
        internal static readonly DateTimeOffset EntryTime = new DateTimeOffset(1980, 1, 1, 0, 0, 0, TimeSpan.Zero);


        /// <summary>
        /// Write the meshes as a 3MF zip package to stream. The stream is left open.
        /// Returns Ok; exceptions (eg from a non-writable stream) are not caught here.
        /// </summary>
        public IOWriteResult Write(Stream stream, List<WriteMesh> vMeshes, WriteOptions options)
        {
            return Write(stream, vMeshes, ItemTransforms, options, Extensions);
        }

        /// <summary>
        /// Experimental: this overload may change. Write the meshes as a 3MF zip package to <paramref name="stream"/>
        /// with an optional per-part build-item transform (<paramref name="itemTransforms"/>, one entry per mesh in
        /// <paramref name="vMeshes"/>; identity transforms omit the <c>transform</c> attribute). Returns
        /// <see cref="IOCode.WriterError"/> if counts mismatch, any transform entry is non-finite or singular
        /// (determinant 0, including an unset <c>default(ThreeMFTransform)</c>), or
        /// <see cref="WriteOptions.bCombineMeshes"/> is set with multiple meshes and a non-identity transform.
        /// </summary>
        public IOWriteResult Write(Stream stream, List<WriteMesh> vMeshes, IReadOnlyList<ThreeMFTransform> itemTransforms, WriteOptions options)
        {
            return Write(stream, vMeshes, itemTransforms, options, Extensions);
        }

        /// <summary>
        /// Write a standalone <see cref="BeamLattice3"/> as a deterministic 3MF zip package containing a single
        /// <c>b:beamlattice</c> object and build item.
        /// </summary>
        public IOWriteResult WriteBeamLattice(Stream stream, BeamLattice3 lattice, WriteOptions options, string name = "lattice")
        {
            if (lattice == null)
                return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: beam lattice is null");
            ThreeMFWriteExtensions ext = new ThreeMFWriteExtensions() {
                MeshExtensions = new List<ThreeMFMeshWriteExtensions>() {
                    new ThreeMFMeshWriteExtensions() { BeamLattice = lattice }
                }
            };
            return Write(stream, new List<WriteMesh>() { new WriteMesh(null, name ?? string.Empty) }, null, options, ext);
        }

        /// <summary>
        /// Write the meshes as a deterministic 3MF zip package to <paramref name="stream"/> with optional
        /// per-part transforms and manufacturing extensions (<c>basematerials</c>, <c>m:colorgroup</c>,
        /// <c>t:trianglesets</c>, <c>b:beamlattice</c>). All inputs are validated before writing to <paramref name="stream"/>.
        /// Passing null for <paramref name="extensions"/> yields byte-identical core-only output.
        /// </summary>
        public IOWriteResult Write(Stream stream, List<WriteMesh> vMeshes, IReadOnlyList<ThreeMFTransform> itemTransforms, WriteOptions options, ThreeMFWriteExtensions extensions)
        {
            if (vMeshes == null)
                return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: vMeshes is null");

            if (itemTransforms != null) {
                if (itemTransforms.Count != vMeshes.Count)
                    return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: itemTransforms count must match vMeshes count");
                bool anyNonIdentity = false;
                for (int i = 0; i < itemTransforms.Count; ++i) {
                    ThreeMFTransform t = itemTransforms[i];
                    if (!t.IsFinite)
                        return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: itemTransforms[" + i + "] contains a non-finite entry");
                    if (ExactPredicates.Orient3d(Vector3d.Zero, t.Linear.Row0, t.Linear.Row1, t.Linear.Row2) == 0)
                        return new IOWriteResult(IOCode.WriterError,
                            "ThreeMFWriter: itemTransforms[" + i + "] is singular (determinant 0; an unset ThreeMFTransform defaults to zero — use ThreeMFTransform.Identity)");
                    if (!t.IsIdentity)
                        anyNonIdentity = true;
                }
                if (options.bCombineMeshes && vMeshes.Count > 1 && anyNonIdentity)
                    return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: per-part itemTransforms cannot be used when WriteOptions.bCombineMeshes is true");
            }

            IOWriteResult extError = validate_extensions(vMeshes, options, extensions);
            if (extError.code != IOCode.Ok)
                return extError;

            List<WriteMesh> finiteCheckList = vMeshes;
            bool hasNullMesh = false;
            for (int i = 0; i < vMeshes.Count; ++i) {
                if (vMeshes[i].Mesh == null) {
                    hasNullMesh = true;
                    break;
                }
            }
            if (hasNullMesh) {
                finiteCheckList = new List<WriteMesh>(vMeshes.Count);
                for (int i = 0; i < vMeshes.Count; ++i) {
                    if (vMeshes[i].Mesh != null)
                        finiteCheckList.Add(vMeshes[i]);
                }
            }

            IOWriteResult nonFinite;
            if (finiteCheckList.Count > 0 && MeshIOUtil.CheckFinite(finiteCheckList, options, false, false, false, out nonFinite) == false)
                return nonFinite;      // a coordinate that is not finite: the file would be unusable (#1873)

            using (ZipArchive zip = new ZipArchive(stream, ZipArchiveMode.Create, true)) {
                write_text_entry(zip, "[Content_Types].xml",
                    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n" +
                    "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\n" +
                    "  <Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>\n" +
                    "  <Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>\n" +
                    "</Types>\n");
                write_text_entry(zip, "_rels/.rels",
                    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n" +
                    "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n" +
                    "  <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n" +
                    "</Relationships>\n");

                ZipArchiveEntry model = zip.CreateEntry("3D/3dmodel.model", CompressionLevel.Optimal);
                model.LastWriteTime = EntryTime;
                using (Stream s = model.Open()) {
                    XmlWriterSettings settings = new XmlWriterSettings() { Indent = true, Encoding = new UTF8Encoding(false) };
                    using (XmlWriter xml = XmlWriter.Create(s, settings))
                        write_model(xml, vMeshes, itemTransforms, options, extensions);
                }
            }
            return IOWriteResult.Ok;
        }


        static IOWriteResult validate_extensions(List<WriteMesh> vMeshes, WriteOptions options, ThreeMFWriteExtensions extensions)
        {
            if (extensions == null) {
                for (int i = 0; i < vMeshes.Count; ++i) {
                    if (vMeshes[i].Mesh == null)
                        return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " is null");
                }
                return IOWriteResult.Ok;
            }

            foreach (KeyValuePair<int, ThreeMFPropertyGroup> kv in extensions.PropertyGroups) {
                if (kv.Key < 1)
                    return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: property group id must be positive: " + kv.Key);
                if (kv.Value == null)
                    return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: property group " + kv.Key + " is null");
                if (kv.Value.Id != kv.Key)
                    return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: property group key " + kv.Key + " does not match Id " + kv.Value.Id);
                if (kv.Value.Kind != ThreeMFPropertyGroupKind.BaseMaterials && kv.Value.Kind != ThreeMFPropertyGroupKind.ColorGroup)
                    return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: property group " + kv.Key + " has invalid Kind " + kv.Value.Kind);
                if (kv.Value.Count <= 0)
                    return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: property group " + kv.Key + " must contain at least one entry");
                if (kv.Value.Kind == ThreeMFPropertyGroupKind.BaseMaterials) {
                    for (int mi = 0; mi < kv.Value.BaseMaterials.Count; ++mi) {
                        if (kv.Value.BaseMaterials[mi] == null)
                            return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: property group " + kv.Key + " contains a null base material entry at index " + mi);
                    }
                }
            }

            if (extensions.MeshExtensions != null && extensions.MeshExtensions.Count != vMeshes.Count)
                return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: Extensions.MeshExtensions count must match vMeshes count");

            bool anyPerMeshExt = false;
            for (int i = 0; i < vMeshes.Count; ++i) {
                IMesh mesh = vMeshes[i].Mesh;
                ThreeMFMeshWriteExtensions me = extensions.MeshExtensions != null ? extensions.MeshExtensions[i] : null;
                if (mesh == null && (me == null || me.BeamLattice == null))
                    return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " is null without a BeamLattice");

                int triCount = mesh != null ? mesh.TriangleCount : 0;
                bool wantGroupSets = (me == null || me.TriangleSets == null) && (extensions.WriteTriangleSetsFromGroups || (me != null && me.WriteTriangleSetsFromGroups));
                if (wantGroupSets && mesh != null && mesh.HasTriangleGroups && triCount > 0)
                    anyPerMeshExt = true;

                if (me == null)
                    continue;

                if (me.ObjectPropertyGroupId.HasValue) {
                    anyPerMeshExt = true;
                    ThreeMFPropertyGroup grp;
                    if (!extensions.PropertyGroups.TryGetValue(me.ObjectPropertyGroupId.Value, out grp))
                        return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " references unknown ObjectPropertyGroupId " + me.ObjectPropertyGroupId.Value);
                    if (me.ObjectPropertyIndex.HasValue && (me.ObjectPropertyIndex.Value < 0 || me.ObjectPropertyIndex.Value >= grp.Count))
                        return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " ObjectPropertyIndex " + me.ObjectPropertyIndex.Value + " is out of range");
                } else if (me.ObjectPropertyIndex.HasValue) {
                    return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " specifies ObjectPropertyIndex without ObjectPropertyGroupId");
                }

                if (me.TriangleProperties != null) {
                    anyPerMeshExt = true;
                    if (me.TriangleProperties.Count != triCount)
                        return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " TriangleProperties count must match TriangleCount");
                    for (int ti = 0; ti < me.TriangleProperties.Count; ++ti) {
                        ThreeMFTriangleProperty tp = me.TriangleProperties[ti];
                        if (tp.PropertyGroupId == 0 && tp.P1 == -1 && tp.P2 == -1 && tp.P3 == -1)
                            continue;
                        if (tp.P2 < -1 || tp.P3 < -1)
                            return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " triangle " + ti + " has invalid negative property index");
                        ThreeMFPropertyGroup grp;
                        if (!extensions.PropertyGroups.TryGetValue(tp.PropertyGroupId, out grp))
                            return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " triangle " + ti + " references unknown property group " + tp.PropertyGroupId);
                        int p2 = tp.P2 == -1 ? tp.P1 : tp.P2;
                        int p3 = tp.P3 == -1 ? tp.P1 : tp.P3;
                        if (tp.P1 < 0 || tp.P1 >= grp.Count || p2 < 0 || p2 >= grp.Count || p3 < 0 || p3 >= grp.Count)
                            return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " triangle " + ti + " property index is out of range");
                    }
                }

                if (me.TriangleSets != null) {
                    anyPerMeshExt = true;
                    for (int si = 0; si < me.TriangleSets.Count; ++si) {
                        ThreeMFTriangleSet ts = me.TriangleSets[si];
                        if (ts == null)
                            return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " TriangleSets[" + si + "] is null");
                        for (int ri = 0; ri < ts.TriangleIndices.Count; ++ri) {
                            int idx = ts.TriangleIndices[ri];
                            if (idx < 0 || idx >= triCount)
                                return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " triangle set '" + ts.Name + "' index " + idx + " is out of range");
                        }
                    }
                }

                if (me.BeamLattice != null) {
                    anyPerMeshExt = true;
                    string err = me.BeamLattice.Validate();
                    if (err.Length != 0)
                        return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: mesh " + i + " BeamLattice is invalid: " + err);
                }
            }

            if (options.bCombineMeshes && vMeshes.Count > 1 && anyPerMeshExt)
                return new IOWriteResult(IOCode.WriterError, "ThreeMFWriter: per-mesh extensions cannot be used when WriteOptions.bCombineMeshes is true");

            return IOWriteResult.Ok;
        }


        static void write_text_entry(ZipArchive zip, string name, string text)
        {
            ZipArchiveEntry entry = zip.CreateEntry(name, CompressionLevel.Optimal);
            entry.LastWriteTime = EntryTime;
            using (Stream s = entry.Open()) {
                byte[] bytes = new UTF8Encoding(false).GetBytes(text);
                s.Write(bytes, 0, bytes.Length);
            }
        }


        void write_model(XmlWriter xml, List<WriteMesh> vMeshes, IReadOnlyList<ThreeMFTransform> itemTransforms, WriteOptions options, ThreeMFWriteExtensions extensions)
        {
            string ns = ThreeMFReader.CoreNamespace;
            CultureInfo ci = CultureInfo.InvariantCulture;

            bool needMaterialNs = false;
            bool needTriangleSetsNs = false;
            bool needBeamLatticeNs = false;
            if (extensions != null) {
                foreach (KeyValuePair<int, ThreeMFPropertyGroup> kv in extensions.PropertyGroups) {
                    if (kv.Value.Kind == ThreeMFPropertyGroupKind.ColorGroup) {
                        needMaterialNs = true;
                        break;
                    }
                }
                for (int i = 0; i < vMeshes.Count; ++i) {
                    ThreeMFMeshWriteExtensions me = extensions.MeshExtensions != null ? extensions.MeshExtensions[i] : null;
                    IMesh mesh = vMeshes[i].Mesh;
                    if (me != null && me.BeamLattice != null)
                        needBeamLatticeNs = true;
                    if (me != null && me.TriangleSets != null) {
                        if (me.TriangleSets.Count > 0)
                            needTriangleSetsNs = true;
                    } else if ((extensions.WriteTriangleSetsFromGroups || (me != null && me.WriteTriangleSetsFromGroups))
                               && mesh != null && mesh.HasTriangleGroups && mesh.TriangleCount > 0) {
                        needTriangleSetsNs = true;
                    }
                }
            }

            xml.WriteStartDocument();
            xml.WriteStartElement("model", ns);
            xml.WriteAttributeString("unit", Unit);
            xml.WriteAttributeString("xml", "lang", null, "en-US");
            if (needMaterialNs)
                xml.WriteAttributeString("xmlns", "m", null, ThreeMFExtensions.MaterialNamespace);
            if (needTriangleSetsNs)
                xml.WriteAttributeString("xmlns", "t", null, ThreeMFExtensions.TriangleSetsNamespace);
            if (needBeamLatticeNs) {
                xml.WriteAttributeString("xmlns", "b", null, ThreeMFExtensions.BeamLatticeNamespace);
                xml.WriteAttributeString("requiredextensions", "b");
            }
            xml.WriteStartElement("metadata", ns);
            xml.WriteAttributeString("name", "Application");
            xml.WriteString("geometry3Sharp");
            xml.WriteEndElement();

            int nObjects = options.bCombineMeshes ? Math.Min(1, vMeshes.Count) : vMeshes.Count;
            int[] objectIds = new int[nObjects];
            int nextObjId = 1;
            for (int oi = 0; oi < nObjects; ++oi) {
                if (extensions != null && extensions.PropertyGroups.Count > 0) {
                    while (extensions.PropertyGroups.ContainsKey(nextObjId))
                        nextObjId++;
                }
                objectIds[oi] = nextObjId++;
            }
            xml.WriteStartElement("resources", ns);

            if (extensions != null && extensions.PropertyGroups.Count > 0) {
                foreach (KeyValuePair<int, ThreeMFPropertyGroup> kv in extensions.PropertyGroups) {
                    ThreeMFPropertyGroup grp = kv.Value;
                    if (grp.Kind == ThreeMFPropertyGroupKind.BaseMaterials) {
                        xml.WriteStartElement("basematerials", ns);
                        xml.WriteAttributeString("id", grp.Id.ToString(ci));
                        for (int mi = 0; mi < grp.BaseMaterials.Count; ++mi) {
                            ThreeMFBaseMaterial mat = grp.BaseMaterials[mi];
                            xml.WriteStartElement("base", ns);
                            xml.WriteAttributeString("name", mat.Name);
                            xml.WriteAttributeString("displaycolor", ThreeMFExtensions.FormatColor(mat.DisplayColor));
                            xml.WriteEndElement();
                        }
                        xml.WriteEndElement();
                    } else {
                        xml.WriteStartElement("m", "colorgroup", ThreeMFExtensions.MaterialNamespace);
                        xml.WriteAttributeString("id", grp.Id.ToString(ci));
                        for (int ciIdx = 0; ciIdx < grp.Colors.Count; ++ciIdx) {
                            xml.WriteStartElement("m", "color", ThreeMFExtensions.MaterialNamespace);
                            xml.WriteAttributeString("color", ThreeMFExtensions.FormatColor(grp.Colors[ciIdx]));
                            xml.WriteEndElement();
                        }
                        xml.WriteEndElement();
                    }
                }
            }

            for (int oi = 0; oi < nObjects; ++oi) {
                ThreeMFMeshWriteExtensions me = (extensions != null && extensions.MeshExtensions != null) ? extensions.MeshExtensions[oi] : null;
                xml.WriteStartElement("object", ns);
                xml.WriteAttributeString("id", objectIds[oi].ToString(ci));
                xml.WriteAttributeString("type", "model");
                if (options.bCombineMeshes == false && string.IsNullOrEmpty(vMeshes[oi].Name) == false)
                    xml.WriteAttributeString("name", vMeshes[oi].Name);
                if (me != null && me.ObjectPropertyGroupId.HasValue) {
                    xml.WriteAttributeString("pid", me.ObjectPropertyGroupId.Value.ToString(ci));
                    if (me.ObjectPropertyIndex.HasValue)
                        xml.WriteAttributeString("pindex", me.ObjectPropertyIndex.Value.ToString(ci));
                }
                xml.WriteStartElement("mesh", ns);

                List<WriteMesh> meshes = options.bCombineMeshes ? vMeshes : new List<WriteMesh>() { vMeshes[oi] };
                xml.WriteStartElement("vertices", ns);
                List<int[]> maps = new List<int[]>();
                int vi = 0;
                for (int mi = 0; mi < meshes.Count; ++mi) {
                    IMesh mesh = meshes[mi].Mesh;
                    if (options.ProgressFunc != null)
                        options.ProgressFunc(oi, nObjects);
                    if (mesh == null) {
                        maps.Add(new int[0]);
                        continue;
                    }
                    int[] map = new int[mesh.MaxVertexID];
                    foreach (int vid in mesh.VertexIndices()) {
                        Vector3d v = mesh.GetVertex(vid);
                        xml.WriteStartElement("vertex", ns);
                        xml.WriteAttributeString("x", MeshIOUtil.FormatDouble(v.x));
                        xml.WriteAttributeString("y", MeshIOUtil.FormatDouble(v.y));
                        xml.WriteAttributeString("z", MeshIOUtil.FormatDouble(v.z));
                        xml.WriteEndElement();
                        map[vid] = vi++;
                    }
                    maps.Add(map);
                }
                int beamVertexOffset = vi;
                if (me != null && me.BeamLattice != null) {
                    for (int ni = 0; ni < me.BeamLattice.Nodes.Count; ++ni) {
                        Vector3d v = me.BeamLattice.Nodes[ni];
                        xml.WriteStartElement("vertex", ns);
                        xml.WriteAttributeString("x", MeshIOUtil.FormatDouble(v.x));
                        xml.WriteAttributeString("y", MeshIOUtil.FormatDouble(v.y));
                        xml.WriteAttributeString("z", MeshIOUtil.FormatDouble(v.z));
                        xml.WriteEndElement();
                        vi++;
                    }
                }
                xml.WriteEndElement();

                bool writeTrianglesElement = (me == null || me.BeamLattice == null);
                if (!writeTrianglesElement) {
                    for (int mi = 0; mi < meshes.Count; ++mi) {
                        if (meshes[mi].Mesh != null && meshes[mi].Mesh.TriangleCount > 0) {
                            writeTrianglesElement = true;
                            break;
                        }
                    }
                }
                if (writeTrianglesElement) {
                    xml.WriteStartElement("triangles", ns);
                    IReadOnlyList<ThreeMFTriangleProperty> triProps = me != null ? me.TriangleProperties : null;
                    int objPid = (me != null && me.ObjectPropertyGroupId.HasValue) ? me.ObjectPropertyGroupId.Value : 0;
                    int triFlatIdx = 0;
                    for (int mi = 0; mi < meshes.Count; ++mi) {
                        IMesh mesh = meshes[mi].Mesh;
                        if (mesh == null)
                            continue;
                        int[] map = maps[mi];
                        foreach (int tid in mesh.TriangleIndices()) {
                            Index3i t = mesh.GetTriangle(tid);
                            xml.WriteStartElement("triangle", ns);
                            xml.WriteAttributeString("v1", map[t.a].ToString(ci));
                            xml.WriteAttributeString("v2", map[t.b].ToString(ci));
                            xml.WriteAttributeString("v3", map[t.c].ToString(ci));
                            if (triProps != null && triFlatIdx < triProps.Count) {
                                ThreeMFTriangleProperty tp = triProps[triFlatIdx];
                                if (tp.HasProperty) {
                                    if (tp.PropertyGroupId != objPid)
                                        xml.WriteAttributeString("pid", tp.PropertyGroupId.ToString(ci));
                                    xml.WriteAttributeString("p1", tp.P1.ToString(ci));
                                    int p2 = tp.P2 >= 0 ? tp.P2 : tp.P1;
                                    int p3 = tp.P3 >= 0 ? tp.P3 : tp.P1;
                                    if (p2 != tp.P1 || p3 != tp.P1) {
                                        xml.WriteAttributeString("p2", p2.ToString(ci));
                                        xml.WriteAttributeString("p3", p3.ToString(ci));
                                    }
                                }
                            }
                            xml.WriteEndElement();
                            triFlatIdx++;
                        }
                    }
                    xml.WriteEndElement();
                }

                if (extensions != null) {
                    IMesh singleMesh = meshes[0].Mesh;
                    if (me != null && me.TriangleSets != null) {
                        if (me.TriangleSets.Count > 0)
                            write_triangle_sets(xml, me.TriangleSets, extensions.WriteTriangleSetRanges, ci);
                    } else if ((extensions.WriteTriangleSetsFromGroups || (me != null && me.WriteTriangleSetsFromGroups))
                               && singleMesh != null && singleMesh.HasTriangleGroups && singleMesh.TriangleCount > 0) {
                        Func<int, string> nameFn = (me != null && me.TriangleSetNameFunc != null) ? me.TriangleSetNameFunc : extensions.TriangleSetNameFunc;
                        Func<int, string> idFn = (me != null && me.TriangleSetIdentifierFunc != null) ? me.TriangleSetIdentifierFunc : extensions.TriangleSetIdentifierFunc;
                        List<ThreeMFTriangleSet> groupSets = build_triangle_sets_from_groups(singleMesh, nameFn, idFn, ci);
                        if (groupSets.Count > 0)
                            write_triangle_sets(xml, groupSets, extensions.WriteTriangleSetRanges, ci);
                    }

                    if (me != null && me.BeamLattice != null)
                        write_beam_lattice(xml, me.BeamLattice, beamVertexOffset, ci);
                }

                xml.WriteEndElement();  // mesh
                xml.WriteEndElement();  // object
            }
            xml.WriteEndElement();  // resources

            xml.WriteStartElement("build", ns);
            for (int oi = 0; oi < nObjects; ++oi) {
                xml.WriteStartElement("item", ns);
                xml.WriteAttributeString("objectid", objectIds[oi].ToString(ci));
                if (itemTransforms != null && oi < itemTransforms.Count && !itemTransforms[oi].IsIdentity)
                    xml.WriteAttributeString("transform", itemTransforms[oi].FormatThreeMF());
                xml.WriteEndElement();
            }
            xml.WriteEndElement();  // build

            xml.WriteEndElement();  // model
            xml.WriteEndDocument();
        }


        static List<ThreeMFTriangleSet> build_triangle_sets_from_groups(IMesh mesh, Func<int, string> nameFn, Func<int, string> idFn, CultureInfo ci)
        {
            SortedDictionary<int, List<int>> byGroup = new SortedDictionary<int, List<int>>();
            int idx = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                int gid = mesh.GetTriangleGroup(tid);
                List<int> list;
                if (!byGroup.TryGetValue(gid, out list)) {
                    list = new List<int>();
                    byGroup[gid] = list;
                }
                list.Add(idx++);
            }

            List<ThreeMFTriangleSet> result = new List<ThreeMFTriangleSet>(byGroup.Count);
            foreach (KeyValuePair<int, List<int>> kv in byGroup) {
                string defaultLabel = "group_" + kv.Key.ToString(ci);
                string name = nameFn != null ? (nameFn(kv.Key) ?? defaultLabel) : defaultLabel;
                string ident = idFn != null ? (idFn(kv.Key) ?? defaultLabel) : defaultLabel;
                result.Add(new ThreeMFTriangleSet(name, ident, kv.Value, kv.Key));
            }
            return result;
        }


        static void write_triangle_sets(XmlWriter xml, IReadOnlyList<ThreeMFTriangleSet> sets, bool useRanges, CultureInfo ci)
        {
            string tns = ThreeMFExtensions.TriangleSetsNamespace;
            xml.WriteStartElement("t", "trianglesets", tns);
            HashSet<string> used = new HashSet<string>();
            for (int si = 0; si < sets.Count; ++si) {
                ThreeMFTriangleSet ts = sets[si];
                // the identifier is unique within the mesh: two components read into one mesh can bring the same one
                string ident = ts.Identifier;
                for (int k = 2; !used.Add(ident); ++k)
                    ident = ts.Identifier + "_" + k.ToString(ci);
                xml.WriteStartElement("t", "triangleset", tns);
                xml.WriteAttributeString("name", ts.Name);
                xml.WriteAttributeString("identifier", ident);

                if (ts.TriangleIndices.Count > 0) {
                    List<int> sorted = new List<int>(ts.TriangleIndices);
                    sorted.Sort();
                    if (useRanges) {
                        int pos = 0;
                        while (pos < sorted.Count) {
                            int start = sorted[pos];
                            int end = start;
                            pos++;
                            while (pos < sorted.Count && (sorted[pos] == end || sorted[pos] == end + 1)) {
                                end = sorted[pos];
                                pos++;
                            }
                            if (end > start) {
                                xml.WriteStartElement("t", "refrange", tns);
                                xml.WriteAttributeString("startindex", start.ToString(ci));
                                xml.WriteAttributeString("endindex", end.ToString(ci));
                                xml.WriteEndElement();
                            } else {
                                xml.WriteStartElement("t", "ref", tns);
                                xml.WriteAttributeString("index", start.ToString(ci));
                                xml.WriteEndElement();
                            }
                        }
                    } else {
                        int prev = -1;
                        for (int pos = 0; pos < sorted.Count; ++pos) {
                            int idx = sorted[pos];
                            if (pos > 0 && idx == prev)
                                continue;
                            prev = idx;
                            xml.WriteStartElement("t", "ref", tns);
                            xml.WriteAttributeString("index", idx.ToString(ci));
                            xml.WriteEndElement();
                        }
                    }
                }
                xml.WriteEndElement();
            }
            xml.WriteEndElement();
        }


        static double beam_length_scale_safe(Vector3d p1, Vector3d p2)
        {
            int preShift = 0;
            double dx = p2.x - p1.x;
            double dy = p2.y - p1.y;
            double dz = p2.z - p1.z;
            if (!MathUtil.IsFinite(dx) || !MathUtil.IsFinite(dy) || !MathUtil.IsFinite(dz)) {
                double mCoord = Math.Max(
                    Math.Max(Math.Abs(p1.x), Math.Max(Math.Abs(p1.y), Math.Abs(p1.z))),
                    Math.Max(Math.Abs(p2.x), Math.Max(Math.Abs(p2.y), Math.Abs(p2.z))));
                if (mCoord == 0.0 || !MathUtil.IsFinite(mCoord))
                    return 0.0;
                preShift = BeamLattice3.BinaryExponent(mCoord);
                dx = CoreMath.Ldexp(p2.x, -preShift) - CoreMath.Ldexp(p1.x, -preShift);
                dy = CoreMath.Ldexp(p2.y, -preShift) - CoreMath.Ldexp(p1.y, -preShift);
                dz = CoreMath.Ldexp(p2.z, -preShift) - CoreMath.Ldexp(p1.z, -preShift);
            }
            double m = Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz)));
            if (m == 0.0)
                return 0.0;
            int e = BeamLattice3.BinaryExponent(m);
            double x = CoreMath.Ldexp(dx, -e);
            double y = CoreMath.Ldexp(dy, -e);
            double z = CoreMath.Ldexp(dz, -e);
            return CoreMath.Ldexp(Math.Sqrt(x * x + y * y + z * z), e + preShift);
        }


        static void write_beam_lattice(XmlWriter xml, BeamLattice3 lattice, int vertexOffset, CultureInfo ci)
        {
            string bns = ThreeMFExtensions.BeamLatticeNamespace;
            double minLength = lattice.MinLength;
            if (minLength <= 0.0) {
                double shortestBeam = double.PositiveInfinity;
                for (int i = 0; i < lattice.Beams.Count; ++i) {
                    BeamLatticeBeam b = lattice.Beams[i];
                    Vector3d p1 = lattice.Nodes[b.V1];
                    Vector3d p2 = lattice.Nodes[b.V2];
                    double len = beam_length_scale_safe(p1, p2);
                    if (len > 0.0 && MathUtil.IsFinite(len) && len < shortestBeam)
                        shortestBeam = len;
                }
                if (MathUtil.IsFinite(shortestBeam)) {
                    double half = 0.5 * shortestBeam;
                    minLength = Math.Min(0.0001, half > 0.0 ? half : shortestBeam);
                } else {
                    minLength = 0.0001;
                }
            }
            xml.WriteStartElement("b", "beamlattice", bns);
            xml.WriteAttributeString("minlength", MeshIOUtil.FormatDouble(minLength));
            xml.WriteAttributeString("radius", MeshIOUtil.FormatDouble(lattice.DefaultRadius));
            xml.WriteAttributeString("cap", ThreeMFExtensions.FormatCapMode(lattice.DefaultCapMode));

            xml.WriteStartElement("b", "beams", bns);
            for (int i = 0; i < lattice.Beams.Count; ++i) {
                BeamLatticeBeam b = lattice.Beams[i];
                xml.WriteStartElement("b", "beam", bns);
                xml.WriteAttributeString("v1", (b.V1 + vertexOffset).ToString(ci));
                xml.WriteAttributeString("v2", (b.V2 + vertexOffset).ToString(ci));
                xml.WriteAttributeString("r1", MeshIOUtil.FormatDouble(b.R1));
                xml.WriteAttributeString("r2", MeshIOUtil.FormatDouble(b.R2));
                if (b.Cap1.HasValue)
                    xml.WriteAttributeString("cap1", ThreeMFExtensions.FormatCapMode(b.Cap1.Value));
                if (b.Cap2.HasValue)
                    xml.WriteAttributeString("cap2", ThreeMFExtensions.FormatCapMode(b.Cap2.Value));
                xml.WriteEndElement();
            }
            xml.WriteEndElement();  // b:beams
            xml.WriteEndElement();  // b:beamlattice
        }
    }
}
