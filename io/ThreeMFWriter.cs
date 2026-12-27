using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Text;
using System.Xml;
using System.Diagnostics.CodeAnalysis;

namespace g3
{
    /// <summary>
    /// Experimental: the struct may change. 3D affine transform (<c>x' = Linear * x + Translation</c>)
    /// written as a 3MF build-item <c>transform</c> attribute by <see cref="ThreeMFWriter"/>.
    /// </summary>
    [Experimental("G3EXP002")]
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
    /// Only geometry is written: no normals, colors, UVs or materials.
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

#pragma warning disable G3EXP002
        /// <summary>
        /// Experimental: optional per-mesh build-item transforms (matching the order and count of <c>vMeshes</c>).
        /// Null writes build items without a <c>transform</c> attribute (byte-identical to untransformed output).
        /// </summary>
        public IReadOnlyList<ThreeMFTransform> ItemTransforms;
#pragma warning restore G3EXP002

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
            return Write(stream, vMeshes, ItemTransforms, options);
        }

#pragma warning disable G3EXP002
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

            IOWriteResult nonFinite;
            if (MeshIOUtil.CheckFinite(vMeshes, options, false, false, false, out nonFinite) == false)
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
                        write_model(xml, vMeshes, itemTransforms, options);
                }
            }
            return IOWriteResult.Ok;
        }
#pragma warning restore G3EXP002


        static void write_text_entry(ZipArchive zip, string name, string text)
        {
            ZipArchiveEntry entry = zip.CreateEntry(name, CompressionLevel.Optimal);
            entry.LastWriteTime = EntryTime;
            using (Stream s = entry.Open()) {
                byte[] bytes = new UTF8Encoding(false).GetBytes(text);
                s.Write(bytes, 0, bytes.Length);
            }
        }


#pragma warning disable G3EXP002
        void write_model(XmlWriter xml, List<WriteMesh> vMeshes, IReadOnlyList<ThreeMFTransform> itemTransforms, WriteOptions options)
#pragma warning restore G3EXP002
        {
            string ns = ThreeMFReader.CoreNamespace;
            CultureInfo ci = CultureInfo.InvariantCulture;

            xml.WriteStartDocument();
            xml.WriteStartElement("model", ns);
            xml.WriteAttributeString("unit", Unit);
            xml.WriteAttributeString("xml", "lang", null, "en-US");
            xml.WriteStartElement("metadata", ns);
            xml.WriteAttributeString("name", "Application");
            xml.WriteString("geometry3Sharp");
            xml.WriteEndElement();

            int nObjects = options.bCombineMeshes ? Math.Min(1, vMeshes.Count) : vMeshes.Count;
            xml.WriteStartElement("resources", ns);
            for (int oi = 0; oi < nObjects; ++oi) {
                xml.WriteStartElement("object", ns);
                xml.WriteAttributeString("id", (oi + 1).ToString(ci));
                xml.WriteAttributeString("type", "model");
                if (options.bCombineMeshes == false && string.IsNullOrEmpty(vMeshes[oi].Name) == false)
                    xml.WriteAttributeString("name", vMeshes[oi].Name);
                xml.WriteStartElement("mesh", ns);

                List<WriteMesh> meshes = options.bCombineMeshes ? vMeshes : new List<WriteMesh>() { vMeshes[oi] };
                xml.WriteStartElement("vertices", ns);
                List<int[]> maps = new List<int[]>();
                int vi = 0;
                for (int mi = 0; mi < meshes.Count; ++mi) {
                    IMesh mesh = meshes[mi].Mesh;
                    if (options.ProgressFunc != null)
                        options.ProgressFunc(oi, nObjects);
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
                xml.WriteEndElement();

                xml.WriteStartElement("triangles", ns);
                for (int mi = 0; mi < meshes.Count; ++mi) {
                    IMesh mesh = meshes[mi].Mesh;
                    int[] map = maps[mi];
                    foreach (int tid in mesh.TriangleIndices()) {
                        Index3i t = mesh.GetTriangle(tid);
                        xml.WriteStartElement("triangle", ns);
                        xml.WriteAttributeString("v1", map[t.a].ToString(ci));
                        xml.WriteAttributeString("v2", map[t.b].ToString(ci));
                        xml.WriteAttributeString("v3", map[t.c].ToString(ci));
                        xml.WriteEndElement();
                    }
                }
                xml.WriteEndElement();

                xml.WriteEndElement();  // mesh
                xml.WriteEndElement();  // object
            }
            xml.WriteEndElement();  // resources

            xml.WriteStartElement("build", ns);
            for (int oi = 0; oi < nObjects; ++oi) {
                xml.WriteStartElement("item", ns);
                xml.WriteAttributeString("objectid", (oi + 1).ToString(ci));
                if (itemTransforms != null && oi < itemTransforms.Count && !itemTransforms[oi].IsIdentity)
                    xml.WriteAttributeString("transform", itemTransforms[oi].FormatThreeMF());
                xml.WriteEndElement();
            }
            xml.WriteEndElement();  // build

            xml.WriteEndElement();  // model
            xml.WriteEndDocument();
        }
    }
}
