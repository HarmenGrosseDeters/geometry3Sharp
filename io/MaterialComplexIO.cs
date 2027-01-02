using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace g3
{
    /// <summary>
    /// Writes and reads a <see cref="MaterialComplex"/> as one PLY file: the triangles of all walls, each once, with the int face properties
    /// "material_back" and "material_front". The normal points from material_back to material_front, 0 is the outside, and material_back is the larger one.
    /// If the mesh has triangle groups they are the int face property "face_group". Other programs read the file as a plain PLY mesh.
    /// Positions are written as double (as the shortest text that reads back the same in the ascii form), so a file that was written gives back the same walls:
    /// same positions, materials and groups, same order of corners and triangles, with unused IDs closed up. Normals and colors of the vertices are not written.
    /// </summary>
    public static class MaterialComplexIO
    {
        const string Back = "material_back", Front = "material_front";

        /// <summary>Writes ascii PLY. WriterError if a coordinate is not finite; exceptions of the writer are not caught.</summary>
        public static IOWriteResult WritePLY(TextWriter writer, MaterialComplex complex)
        {
            if (writer == null) throw new ArgumentNullException(nameof(writer));
            if (complex == null) throw new ArgumentNullException(nameof(complex));
            if (!is_finite(complex, out IOWriteResult error)) return error;
            NTMesh3 mesh = complex.Mesh;
            writer.Write(header(mesh, "ascii"));
            var line = new StringBuilder();
            int[] map = new int[mesh.MaxVertexID];
            int count = 0;
            foreach (int v in mesh.VertexIndices()) {
                map[v] = count++;
                Vector3d p = mesh.GetVertex(v);
                line.Clear();
                line.Append(MeshIOUtil.FormatDouble(p.x)).Append(' ').Append(MeshIOUtil.FormatDouble(p.y)).Append(' ').Append(MeshIOUtil.FormatDouble(p.z)).Append('\n');
                writer.Write(line.ToString());
            }
            foreach (int t in mesh.TriangleIndices()) {
                line.Clear();
                line.Append('3');
                foreach (int value in face(complex, t, map))
                    line.Append(' ').Append(value.ToString(CultureInfo.InvariantCulture));
                writer.Write(line.Append('\n').ToString());
            }
            return IOWriteResult.Ok;
        }

        /// <summary>Writes binary (little endian) PLY. WriterError if a coordinate is not finite; exceptions of the writer are not caught.</summary>
        public static IOWriteResult WritePLY(BinaryWriter writer, MaterialComplex complex)
        {
            if (writer == null) throw new ArgumentNullException(nameof(writer));
            if (complex == null) throw new ArgumentNullException(nameof(complex));
            if (!is_finite(complex, out IOWriteResult error)) return error;
            NTMesh3 mesh = complex.Mesh;
            writer.Write(Encoding.ASCII.GetBytes(header(mesh, "binary_little_endian")));
            int[] map = new int[mesh.MaxVertexID];
            int count = 0;
            foreach (int v in mesh.VertexIndices()) {
                map[v] = count++;
                Vector3d p = mesh.GetVertex(v);
                writer.Write(p.x); writer.Write(p.y); writer.Write(p.z);
            }
            foreach (int t in mesh.TriangleIndices()) {
                writer.Write((byte)3);
                foreach (int value in face(complex, t, map))
                    writer.Write(value);
            }
            return IOWriteResult.Ok;
        }

        /// <summary>Writes a PLY file. FileAccessError if it cannot be created, WriterError if writing fails later (eg a full disk), which leaves an incomplete file.</summary>
        public static IOWriteResult WriteFile(string path, MaterialComplex complex, bool binary = true)
        {
            if (complex == null) throw new ArgumentNullException(nameof(complex));
            if (!is_finite(complex, out IOWriteResult error)) return error;      // (before the file is touched)
            Stream stream;
            try {
                stream = File.Open(path, FileMode.Create);
            } catch (Exception e) {
                return new IOWriteResult(IOCode.FileAccessError, e.Message);
            }
            try {
                using (stream) {
                    if (binary) {
                        using (var w = new BinaryWriter(stream)) return WritePLY(w, complex);
                    }
                    using (var w = new StreamWriter(stream, new UTF8Encoding(false))) return WritePLY(w, complex);
                }
            } catch (IOException e) {       // (also from the last bytes, written when the file is closed)
                return new IOWriteResult(IOCode.WriterError, e.Message);
            }
        }

        /// <summary>
        /// Reads ascii or binary PLY with the face properties "material_back" and "material_front" (of any number type). complex is null if the result is not Ok:
        /// a file without one of the two properties, a face that is no triangle or uses a corner twice, a material that is negative or no whole number, or a triangle with
        /// the same material on both sides. A triangle whose material_front is the larger one is turned round, with its materials. Without "face_group" the group of
        /// a triangle is the number of its material pair in sorted order. Whether the walls around each material are complete is not checked:
        /// see <see cref="DMesh3.IsClosed"/> of <see cref="MaterialComplex.ExtractMaterial"/>. With <see cref="ReadOptions.AllowNonFiniteCoordinates"/> the
        /// complex can have such corners; taking a material or a wall out of it can then throw an ArgumentException.
        /// Honours <see cref="ReadOptions.Limits"/> (element caps and cancellation).
        /// </summary>
        public static IOReadResult ReadPLY(BinaryReader reader, ReadOptions options, out MaterialComplex complex, ParsingMessagesHandler warnings = null)
        {
            if (reader == null) throw new ArgumentNullException(nameof(reader));
            complex = null;
            MeshReadLimits limits = options != null ? options.Limits : null;
            if (limits != null)
                limits.BeginRead();
            try {
                if (limits != null && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                var ply = new PLYReader { FaceValueNames = new[] { Back, Front, "face_group" } };
                if (warnings != null) ply.warningEvent += warnings;
                var builder = new DPolyMeshBuilder();
                IOReadResult result = ply.Read(reader, options, builder);
                if (limits != null) {
                    if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    if (limits.LimitExceeded && (result.code == IOCode.Ok || result.code == IOCode.GenericReaderError))
                        return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? result.message);
                }
                if (result.code != IOCode.Ok) return result;
                DPolyMesh faces = builder.Mesh;
                if (ply.FaceValues == null)
                    return new IOReadResult(IOCode.GarbageDataError, "the PLY file has no face element: it is a set of points");
                for (int k = 0; k < 2; ++k)
                    if (!ply.FaceValuesFound[k])
                        return new IOReadResult(IOCode.FormatNotSupportedError, "the faces of the PLY file have no property " + ply.FaceValueNames[k] + ", so it does not say which materials a wall is between");

                var tris = new Index3i[faces.FaceCount];
                var pairs = new Index2i[faces.FaceCount];
                for (int f = 0; f < tris.Length; ++f) {
                    if (limits != null && (f & 1023) == 0 && limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    if (faces.FaceVertexCount(f) != 3)
                        return bad_face(f, "has " + faces.FaceVertexCount(f) + " corners, a wall of a material complex has 3");
                    int at = faces.FaceOffsets[f];
                    var t = new Index3i(faces.FaceIndices[at], faces.FaceIndices[at + 1], faces.FaceIndices[at + 2]);
                    if (t.a == t.b || t.b == t.c || t.c == t.a)
                        return bad_face(f, "uses a corner twice");
                    double back = ply.FaceValues[f][0], front = ply.FaceValues[f][1];
                    if (!is_material(back) || !is_material(front))
                        return bad_face(f, "has the materials " + back.ToString(CultureInfo.InvariantCulture) + " and " + front.ToString(CultureInfo.InvariantCulture) + ", they must be whole numbers from 0 on");
                    if (back == front)
                        return bad_face(f, "has material " + (int)back + " on both sides");
                    tris[f] = back > front ? t : new Index3i(t.a, t.c, t.b);
                    pairs[f] = back > front ? new Index2i((int)back, (int)front) : new Index2i((int)front, (int)back);
                }

                var mesh = new NTMesh3(false, false, true);
                for (int v = 0; v < faces.VertexCount; ++v) {
                    if (limits != null && (v & 1023) == 0 && limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    mesh.AppendVertex(faces.GetVertex(v));
                }
                SortedDictionary<(int, int), int> groups = ply.FaceValuesFound[2] ? null : groups_of(pairs);
                for (int f = 0; f < tris.Length; ++f) {
                    if (limits != null && (f & 1023) == 0 && limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    int t = mesh.AppendTriangle(tris[f], groups != null ? groups[(pairs[f].a, pairs[f].b)] : faces.FaceGroups[f]);
                    if (t != f)
                        return bad_face(f, "does not fit into the mesh: too many triangles at one corner");
                }
                complex = new MaterialComplex(mesh, pairs);
                return IOReadResult.Ok;
            } catch (Exception e) {
                if (limits != null) {
                    if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    if (limits.LimitExceeded)
                        return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                }
                throw;
            } finally {
                if (limits != null)
                    limits.EndRead();
            }
        }

        /// <summary>
        /// Reads a PLY file, see <see cref="ReadPLY"/>. FileAccessError if it cannot be opened or read.
        /// Honours <see cref="ReadOptions.Limits"/> (including <see cref="MeshReadLimits.MaxFileBytes"/>, element caps, and <see cref="MeshReadLimits.Cancel"/>).
        /// </summary>
        public static IOReadResult ReadFile(string path, ReadOptions options, out MaterialComplex complex, ParsingMessagesHandler warnings = null)
        {
            complex = null;
            MeshReadLimits limits = options != null ? options.Limits : null;
            if (limits != null)
                limits.BeginRead();
            try {
                if (limits != null && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();

                Stream stream;
                try {
                    stream = File.Open(path, FileMode.Open, FileAccess.Read, FileShare.Read);
                } catch (Exception e) {
                    return new IOReadResult(IOCode.FileAccessError, e.Message);
                }
                using (stream) {
                    if (limits != null) {
                        if (limits.HasFileBytesLimit && stream.CanSeek && stream.Length > limits.EffectiveFileBytesCap)
                            return limits.Exceed("File size ({0} bytes) exceeds MaxFileBytes ({1} bytes).", stream.Length, limits.EffectiveFileBytesCap);
                        try {
                            using (var bounded = new BoundedMeshIO.NonClosingBoundedStream(stream, limits.EffectiveFileBytesCap, limits.Cancel, limits, unlimitedWhenZero: !limits.StrictZeroFileBytes))
                            using (var reader = new BinaryReader(bounded)) {
                                MaterialComplex localComplex;
                                IOReadResult res = ReadPLY(reader, options, out localComplex, warnings);
                                if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                                    return limits.CancelRead();
                                if (limits.LimitExceeded && (res.code == IOCode.Ok || res.code == IOCode.GenericReaderError))
                                    return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? res.message);
                                if (res.code == IOCode.Ok)
                                    complex = localComplex;
                                return res;
                            }
                        } catch (OperationCanceledException) when (limits.Cancelled || limits.Cancel.IsCancellationRequested) {
                            return limits.CancelRead();
                        } catch (BoundedMeshIO.IOByteLimitException e) {
                            return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                        } catch (IOException e) {
                            if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                                return limits.CancelRead();
                            if (limits.LimitExceeded)
                                return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                            return new IOReadResult(IOCode.FileAccessError, e.Message);
                        }
                    }
                    try {
                        using (var reader = new BinaryReader(stream))
                            return ReadPLY(reader, options, out complex, warnings);
                    } catch (IOException e) {
                        return new IOReadResult(IOCode.FileAccessError, e.Message);
                    }
                }
            } finally {
                if (limits != null)
                    limits.EndRead();
            }
        }

        static IOReadResult bad_face(int f, string what)
        {
            return new IOReadResult(IOCode.FileParsingError, "PLY face " + f + " " + what);
        }

        static bool is_material(double m)
        {
            return m >= 0 && m <= int.MaxValue && m == Math.Floor(m);
        }

        // the number of each pair in sorted order
        static SortedDictionary<(int, int), int> groups_of(Index2i[] pairs)
        {
            var groups = new SortedDictionary<(int, int), int>();
            foreach (Index2i p in pairs)
                groups[(p.a, p.b)] = 0;
            int next = 0;
            foreach ((int, int) pair in new List<(int, int)>(groups.Keys))
                groups[pair] = next++;
            return groups;
        }

        static bool is_finite(MaterialComplex complex, out IOWriteResult error)
        {
            return MeshIOUtil.CheckFinite(new List<WriteMesh> { new WriteMesh(complex.Mesh) }, WriteOptions.Defaults, false, false, false, out error);
        }

        static string header(NTMesh3 mesh, string format)
        {
            CultureInfo ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.Append("ply\nformat ").Append(format).Append(" 1.0\ncomment written by geometry3Sharp\n");
            sb.Append("comment walls between materials: the normal of a face points from ").Append(Back).Append(" to ").Append(Front).Append(", 0 is the outside\n");
            sb.Append("element vertex ").Append(mesh.VertexCount.ToString(ci)).Append("\nproperty double x\nproperty double y\nproperty double z\n");
            sb.Append("element face ").Append(mesh.TriangleCount.ToString(ci)).Append("\nproperty list uchar int vertex_indices\n");
            sb.Append("property int ").Append(Back).Append("\nproperty int ").Append(Front).Append('\n');
            if (mesh.HasTriangleGroups)
                sb.Append("property int face_group\n");
            return sb.Append("end_header\n").ToString();
        }

        // the numbers of a face after its count, in the order of the header
        static int[] face(MaterialComplex complex, int t, int[] map)
        {
            NTMesh3 mesh = complex.Mesh;
            Index3i tri = mesh.GetTriangle(t);
            Index2i m = complex.Materials[t];
            return mesh.HasTriangleGroups
                ? new[] { map[tri.a], map[tri.b], map[tri.c], m.a, m.b, mesh.GetTriangleGroup(t) }
                : new[] { map[tri.a], map[tri.b], map[tri.c], m.a, m.b };
        }
    }
}
