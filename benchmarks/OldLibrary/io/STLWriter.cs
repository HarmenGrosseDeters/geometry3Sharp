using System;
using System.Collections.Generic;
using System.IO;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Runtime.InteropServices;
using System.Threading;

namespace g3
{

    /// <summary>
    /// Write STL, binary (BinaryWriter overload) or ascii (TextWriter overload); StandardMeshWriter picks one
    /// from options.bWriteBinary. Facet normals are computed from the triangle vertices, coordinates are written
    /// as float in binary. In ascii, with options.RealPrecisionDigits of 15 (the default) or more a coordinate is the shortest text that
    /// reads back as the same double (with an exponent for very small or large values), below 15 it has that many decimals. The same
    /// text on every framework.
    /// Binary STL writes all meshes as one triangle list. Ascii writes one solid per mesh (named by WriteMesh.Name
    /// or "mesh_N"), or one solid "mesh" if options.bCombineMeshes is set. Normals, colors and UVs are not written.
    /// </summary>
    public class STLWriter : IMeshWriter
    {
        // entire data block for stl triangle, that we can directly convert to byte[]
        [StructLayout(LayoutKind.Sequential, Pack=1)]
        struct stl_triangle
        {
            public float nx, ny, nz;
            public float ax, ay, az;
            public float bx, by, bz;
            public float cx, cy, cz;
            public short attrib;
        }


        static void WriteSingleLittleEndian(byte[] buf, int offset, float value)
        {
#if NET8_0_OR_GREATER
            System.Buffers.Binary.BinaryPrimitives.WriteInt32LittleEndian(
                buf.AsSpan(offset, 4), BitConverter.SingleToInt32Bits(value));
#else
            byte[] b = BitConverter.GetBytes(value);
            if (!BitConverter.IsLittleEndian)
                Array.Reverse(b);
            Buffer.BlockCopy(b, 0, buf, offset, 4);
#endif
        }

        static void WriteInt16LittleEndian(byte[] buf, int offset, short value)
        {
#if NET8_0_OR_GREATER
            System.Buffers.Binary.BinaryPrimitives.WriteInt16LittleEndian(buf.AsSpan(offset, 2), value);
#else
            buf[offset] = (byte)value;
            buf[offset + 1] = (byte)(value >> 8);
#endif
        }


        public IOWriteResult Write(BinaryWriter writer, List<WriteMesh> vMeshes, WriteOptions options)
        {
            IOWriteResult nonFinite;
            if (MeshIOUtil.CheckFinite(vMeshes, options, true, false, true, out nonFinite) == false)
                return nonFinite;      // a coordinate that is not finite: the file would be unusable (#1873)
            string header = "g3sharp_stl ";
            byte[] header_bytes = ASCIIEncoding.ASCII.GetBytes(header);
            byte[] stl_header = new byte[80];
            Array.Clear(stl_header, 0, stl_header.Length);
            Array.Copy(header_bytes, stl_header, header_bytes.Length);

            writer.Write(stl_header);

            int total_tris = 0;
            foreach (WriteMesh mesh in vMeshes)
                total_tris += mesh.Mesh.TriangleCount;
            writer.Write(total_tris);

            byte[] tri_bytes = new byte[50];

            for (int mi = 0; mi < vMeshes.Count; ++mi) {
                IMesh mesh = vMeshes[mi].Mesh;

                if (options.ProgressFunc != null)
                    options.ProgressFunc(mi, vMeshes.Count - 1);

                Func<int, stl_triangle> producerF = (ti) => {
                    stl_triangle tri = new stl_triangle();
                    Index3i t = mesh.GetTriangle(ti);
                    Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                    Vector3d n = MathUtil.Normal(a, b, c);

                    tri.nx = (float)n.x; tri.ny = (float)n.y; tri.nz = (float)n.z;
                    tri.ax = (float)a.x; tri.ay = (float)a.y; tri.az = (float)a.z;
                    tri.bx = (float)b.x; tri.by = (float)b.y; tri.bz = (float)b.z;
                    tri.cx = (float)c.x; tri.cy = (float)c.y; tri.cz = (float)c.z;
                    tri.attrib = 0;
                    return tri;
                };
                Action<stl_triangle> consumerF = (tri) => {
                    WriteSingleLittleEndian(tri_bytes, 0, tri.nx);
                    WriteSingleLittleEndian(tri_bytes, 4, tri.ny);
                    WriteSingleLittleEndian(tri_bytes, 8, tri.nz);
                    WriteSingleLittleEndian(tri_bytes, 12, tri.ax);
                    WriteSingleLittleEndian(tri_bytes, 16, tri.ay);
                    WriteSingleLittleEndian(tri_bytes, 20, tri.az);
                    WriteSingleLittleEndian(tri_bytes, 24, tri.bx);
                    WriteSingleLittleEndian(tri_bytes, 28, tri.by);
                    WriteSingleLittleEndian(tri_bytes, 32, tri.bz);
                    WriteSingleLittleEndian(tri_bytes, 36, tri.cx);
                    WriteSingleLittleEndian(tri_bytes, 40, tri.cy);
                    WriteSingleLittleEndian(tri_bytes, 44, tri.cz);
                    WriteInt16LittleEndian(tri_bytes, 48, tri.attrib);
                    writer.Write(tri_bytes);
                };

                ParallelStream<int, stl_triangle> stream = new ParallelStream<int, stl_triangle>();
                stream.ProducerF = producerF;
                stream.ConsumerF = consumerF;

                // sequential: the threaded Run never finishes on single-threaded runtimes (WebAssembly in a browser),
                // and the bytes written are the same in the same order
                stream.Run_NoThreads(mesh.TriangleIndices());
            }

            return new IOWriteResult(IOCode.Ok, "");
        }






        public IOWriteResult Write(TextWriter writer, List<WriteMesh> vMeshes, WriteOptions options)
        {
            IOWriteResult err;
            if (MeshIOUtil.CheckPrecisionDigits(options, out err) == false)
                return err;
            if (MeshIOUtil.CheckFinite(vMeshes, options, true, false, false, out err) == false)
                return err;      // a coordinate that is not finite: the file would be unusable (#1873)
            if (options.bCombineMeshes == true)
                writer.WriteLine("solid \"mesh\"");

            int digits = options.RealPrecisionDigits;
            // the same text on every framework (MeshIOUtil.FormatCoordinate; #1803, #3429)
            string three_floats(double x, double y, double z) =>
                MeshIOUtil.FormatCoordinate(x, digits) + " " + MeshIOUtil.FormatCoordinate(y, digits) + " " + MeshIOUtil.FormatCoordinate(z, digits);

            for (int mi = 0; mi < vMeshes.Count; ++mi) {

                IMesh mesh = vMeshes[mi].Mesh;

                if (options.ProgressFunc != null)
                    options.ProgressFunc(mi, vMeshes.Count - 1);

                string solid_name = string.Format("mesh_{0}", mi);
                if (options.bCombineMeshes == false) {
                    if (vMeshes[mi].Name != null && vMeshes[mi].Name.Length > 0)
                        solid_name = vMeshes[mi].Name;
                    writer.WriteLine("solid \"{0}\"", solid_name);
                }

                foreach ( int ti in mesh.TriangleIndices() ) {
                    Index3i t = mesh.GetTriangle(ti);
                    Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                    Vector3d n = MathUtil.Normal(a, b, c);
                    writer.WriteLine("facet normal " + three_floats(n.x, n.y, n.z));
                    writer.WriteLine("outer loop" + writer.NewLine + "vertex " + three_floats(a.x, a.y, a.z));
                    writer.WriteLine("vertex " + three_floats(b.x, b.y, b.z));
                    writer.WriteLine("vertex " + three_floats(c.x, c.y, c.z));
                    writer.WriteLine("endloop" + writer.NewLine + "endfacet");
                }

                if (options.bCombineMeshes == false)
                    writer.WriteLine("endsolid \"{0}\"", solid_name);
            }

            if (options.bCombineMeshes == true)
                writer.WriteLine("endsolid \"mesh\"");

            return new IOWriteResult(IOCode.Ok, "");
        }


    }
}
