using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace g3
{
    /// <summary>
    /// Write PLY (Stanford polygon) mesh format, ascii or binary_little_endian
    /// http://paulbourke.net/dataformats/ply/
    /// 
    /// The TextWriter overload writes ascii, the BinaryWriter overload binary_little_endian
    /// (StandardMeshWriter picks one from options.bWriteBinary).
    /// PLY only stores one mesh, so all input meshes are combined.
    /// Positions are written as double if options.RealPrecisionDigits &gt; 7, otherwise as float.
    /// Normals, colors (uchar) and UVs (s,t) are written if enabled in the options; colors and UVs only if all meshes have them.
    /// A result of this library that has no normals does not take away those of another mesh: its own are then computed from its
    /// triangles (area weighted; zero for a vertex of none).
    /// options.AsciiHeaderFunc lines are written as header comments. Meshes without triangles are written as point sets.
    /// WriteMesh names, materials and UV layers are ignored. Returns Ok, with a message where vertex attributes are left out or computed because not all meshes have them; exceptions are not caught here.
    /// </summary>
    public class PLYWriter : IMeshWriter
    {
        struct Layout
        {
            public bool bDouble, bNormals, bColors, bUVs;
            public IOWriteResult Result;
            public int nVertices, nTriangles;
        }


        public IOWriteResult Write(TextWriter writer, List<WriteMesh> vMeshes, WriteOptions options)
        {
            Layout layout = make_layout(vMeshes, options);
            IOWriteResult nonFinite;
            if (MeshIOUtil.CheckFinite(vMeshes, options, false, true, !layout.bDouble, out nonFinite, checkSeparateUVs: false) == false)
                return nonFinite;      // a coordinate that is not finite: the file would be unusable (#1873)
            writer.Write(make_header(layout, "ascii", options));

            CultureInfo ci = CultureInfo.InvariantCulture;
            StringBuilder line = new StringBuilder();
            for (int mi = 0; mi < vMeshes.Count; ++mi) {
                IMesh mesh = vMeshes[mi].Mesh;
                if (options.ProgressFunc != null)
                    options.ProgressFunc(mi, 2 * vMeshes.Count);
                Vector3f[] computed = computed_normals(mesh, layout);
                foreach (int vid in mesh.VertexIndices()) {
                    line.Clear();
                    Vector3d v = mesh.GetVertex(vid);
                    if (layout.bDouble)
                        line.Append(MeshIOUtil.FormatDouble(v.x)).Append(' ').Append(MeshIOUtil.FormatDouble(v.y)).Append(' ').Append(MeshIOUtil.FormatDouble(v.z));
                    else
                        line.Append(MeshIOUtil.FormatFloat((float)v.x)).Append(' ').Append(MeshIOUtil.FormatFloat((float)v.y)).Append(' ').Append(MeshIOUtil.FormatFloat((float)v.z));
                    if (layout.bNormals) {
                        Vector3f n = computed == null ? mesh.GetVertexNormal(vid) : computed[vid];
                        line.Append(' ').Append(MeshIOUtil.FormatFloat(n.x)).Append(' ').Append(MeshIOUtil.FormatFloat(n.y)).Append(' ').Append(MeshIOUtil.FormatFloat(n.z));
                    }
                    if (layout.bColors) {
                        Vector3f c = mesh.GetVertexColor(vid);
                        line.Append(' ').Append(to_byte(c.x)).Append(' ').Append(to_byte(c.y)).Append(' ').Append(to_byte(c.z));
                    }
                    if (layout.bUVs) {
                        Vector2f uv = mesh.GetVertexUV(vid);
                        line.Append(' ').Append(MeshIOUtil.FormatFloat(uv.x)).Append(' ').Append(MeshIOUtil.FormatFloat(uv.y));
                    }
                    writer.WriteLine(line.ToString());
                }
            }

            int[][] mapV = make_vertex_maps(vMeshes);
            for (int mi = 0; mi < vMeshes.Count; ++mi) {
                IMesh mesh = vMeshes[mi].Mesh;
                if (options.ProgressFunc != null)
                    options.ProgressFunc(vMeshes.Count + mi, 2 * vMeshes.Count);
                int[] map = mapV[mi];
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    writer.WriteLine(string.Format(ci, "3 {0} {1} {2}", map[t.a], map[t.b], map[t.c]));
                }
            }
            return layout.Result;
        }


        public IOWriteResult Write(BinaryWriter writer, List<WriteMesh> vMeshes, WriteOptions options)
        {
            Layout layout = make_layout(vMeshes, options);
            IOWriteResult nonFinite;
            if (MeshIOUtil.CheckFinite(vMeshes, options, false, true, !layout.bDouble, out nonFinite, checkSeparateUVs: false) == false)
                return nonFinite;      // a coordinate that is not finite: the file would be unusable (#1873)
            writer.Write(Encoding.ASCII.GetBytes(make_header(layout, "binary_little_endian", options)));

            // BinaryWriter always writes little-endian
            for (int mi = 0; mi < vMeshes.Count; ++mi) {
                IMesh mesh = vMeshes[mi].Mesh;
                if (options.ProgressFunc != null)
                    options.ProgressFunc(mi, 2 * vMeshes.Count);
                Vector3f[] computed = computed_normals(mesh, layout);
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    if (layout.bDouble) {
                        writer.Write(v.x); writer.Write(v.y); writer.Write(v.z);
                    } else {
                        writer.Write((float)v.x); writer.Write((float)v.y); writer.Write((float)v.z);
                    }
                    if (layout.bNormals) {
                        Vector3f n = computed == null ? mesh.GetVertexNormal(vid) : computed[vid];
                        writer.Write(n.x); writer.Write(n.y); writer.Write(n.z);
                    }
                    if (layout.bColors) {
                        Vector3f c = mesh.GetVertexColor(vid);
                        writer.Write(to_byte(c.x)); writer.Write(to_byte(c.y)); writer.Write(to_byte(c.z));
                    }
                    if (layout.bUVs) {
                        Vector2f uv = mesh.GetVertexUV(vid);
                        writer.Write(uv.x); writer.Write(uv.y);
                    }
                }
            }

            int[][] mapV = make_vertex_maps(vMeshes);
            for (int mi = 0; mi < vMeshes.Count; ++mi) {
                IMesh mesh = vMeshes[mi].Mesh;
                if (options.ProgressFunc != null)
                    options.ProgressFunc(vMeshes.Count + mi, 2 * vMeshes.Count);
                int[] map = mapV[mi];
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    writer.Write((byte)3);
                    writer.Write(map[t.a]); writer.Write(map[t.b]); writer.Write(map[t.c]);
                }
            }
            return layout.Result;
        }



        static Layout make_layout(List<WriteMesh> vMeshes, WriteOptions options)
        {
            Layout layout = new Layout() {
                bDouble = options.RealPrecisionDigits > 7,
                bNormals = options.bPerVertexNormals,
                bColors = options.bPerVertexColors,
                bUVs = options.bPerVertexUVs,
                Result = IOWriteResult.Ok
            };
            layout.bNormals = layout.bNormals && vMeshes.Exists((wm) => wm.Mesh.HasVertexNormals);
            foreach (WriteMesh wm in vMeshes) {
                layout.bNormals = layout.bNormals && (wm.Mesh.HasVertexNormals || (wm.Mesh as DMesh3)?.NormalsLeftOut == true);
                layout.bColors = layout.bColors && wm.Mesh.HasVertexColors;
                layout.bUVs = layout.bUVs && wm.Mesh.HasVertexUVs;
                layout.nVertices += wm.Mesh.VertexCount;
                layout.nTriangles += wm.Mesh.TriangleCount;
            }
            // one vertex element for all meshes: an attribute that only some of them have is left out, and the result says so. Not the
            // normals of the others beside a result without (#4360): that one's are computed, and the result says so
            var left = new List<string>();
            if (options.bPerVertexNormals && !layout.bNormals && vMeshes.Exists((wm) => wm.Mesh.HasVertexNormals))
                left.Add("normals");
            if (options.bPerVertexColors && !layout.bColors && vMeshes.Exists((wm) => wm.Mesh.HasVertexColors))
                left.Add("colors");
            if (options.bPerVertexUVs && !layout.bUVs && vMeshes.Exists((wm) => wm.Mesh.HasVertexUVs))
                left.Add("UVs");
            if (left.Count > 0)
                layout.Result = new IOWriteResult(IOCode.Ok, "PLY vertex " + string.Join(", ", left) + " are not written: not all meshes have them");
            if (layout.bNormals && vMeshes.Exists((wm) => !wm.Mesh.HasVertexNormals))
                layout.Result = new IOWriteResult(IOCode.Ok, (layout.Result.message.Length > 0 ? layout.Result.message + "; " : "") + "PLY vertex normals of the meshes without them are computed from their triangles");
            return layout;
        }


        // the normals of a mesh that has none, where the file has normals; null if the mesh's own are written
        static Vector3f[] computed_normals(IMesh mesh, Layout layout)
        {
            if (!layout.bNormals || mesh.HasVertexNormals)
                return null;
            var sum = new Vector3d[mesh.MaxVertexID];
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                double area;
                Vector3d n = MathUtil.FastNormalArea(ref a, ref b, ref c, out area);
                sum[t.a] += area * n; sum[t.b] += area * n; sum[t.c] += area * n;
            }
            var normals = new Vector3f[mesh.MaxVertexID];
            foreach (int vid in mesh.VertexIndices())
                normals[vid] = (Vector3f)sum[vid].Normalized;
            return normals;
        }

        static string make_header(Layout layout, string format, WriteOptions options)
        {
            StringBuilder sb = new StringBuilder();
            sb.Append("ply\n");
            sb.Append("format ").Append(format).Append(" 1.0\n");
            sb.Append("comment written by geometry3Sharp\n");
            if (options.AsciiHeaderFunc != null) {
                foreach (string line in options.AsciiHeaderFunc().Split('\n')) {
                    if (line.Trim().Length > 0)
                        sb.Append("comment ").Append(line.Trim()).Append('\n');
                }
            }
            string real = layout.bDouble ? "double" : "float";
            sb.Append("element vertex ").Append(layout.nVertices.ToString(CultureInfo.InvariantCulture)).Append('\n');
            sb.Append("property ").Append(real).Append(" x\n");
            sb.Append("property ").Append(real).Append(" y\n");
            sb.Append("property ").Append(real).Append(" z\n");
            if (layout.bNormals)
                sb.Append("property float nx\nproperty float ny\nproperty float nz\n");
            if (layout.bColors)
                sb.Append("property uchar red\nproperty uchar green\nproperty uchar blue\n");
            if (layout.bUVs)
                sb.Append("property float s\nproperty float t\n");
            if (layout.nTriangles > 0) {
                sb.Append("element face ").Append(layout.nTriangles.ToString(CultureInfo.InvariantCulture)).Append('\n');
                sb.Append("property list uchar int vertex_indices\n");
            }
            sb.Append("end_header\n");
            return sb.ToString();
        }


        // map from vertex IDs in each mesh to vertex index in the combined file
        static int[][] make_vertex_maps(List<WriteMesh> vMeshes)
        {
            int[][] mapV = new int[vMeshes.Count][];
            int vi = 0;
            for (int mi = 0; mi < vMeshes.Count; ++mi) {
                IMesh mesh = vMeshes[mi].Mesh;
                mapV[mi] = new int[mesh.MaxVertexID];
                foreach (int vid in mesh.VertexIndices())
                    mapV[mi][vid] = vi++;
            }
            return mapV;
        }


        static byte to_byte(float f)
        {
            return (byte)MathUtil.Clamp(MathUtil.ToIntSaturating(Math.Round(f * 255.0f)), 0, 255);
        }
    }
}
