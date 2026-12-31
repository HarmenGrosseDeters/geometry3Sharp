using System;
using System.Security.Cryptography;

namespace g3
{
    /// <summary>
    /// Computes a platform-independent SHA-256 fingerprint of a <see cref="DMesh3"/> from its vertex positions
    /// and triangle indices alone.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Format (all integers little-endian, written with explicit byte shifts):
    /// </para>
    /// <list type="number">
    /// <item><description><see cref="DMesh3.VertexCount"/> and <see cref="DMesh3.TriangleCount"/> as 32-bit integers.</description></item>
    /// <item><description>For each live vertex in <see cref="DMesh3.VertexIndices"/> order, the IEEE-754 bit patterns of x, y and z as 64-bit integers.</description></item>
    /// <item><description>For each live triangle in <see cref="DMesh3.TriangleIndices"/> order, its three vertex indices renumbered to 0..n-1 in <see cref="DMesh3.VertexIndices"/> order, as 32-bit integers.</description></item>
    /// </list>
    /// <para>
    /// Only vertex positions and triangles are hashed; normals, colours, UVs and triangle groups are ignored.
    /// Free slots (gaps in vertex or triangle IDs) do not affect the fingerprint, so a mesh and its compact copy
    /// <c>new DMesh3(mesh, true)</c> produce the same value. The stored vertex and triangle order <em>does</em>
    /// affect the fingerprint: two meshes with the same shape but a different numbering produce different values.
    /// <c>-0.0</c> and <c>+0.0</c> have distinct bit patterns and produce different fingerprints; <c>NaN</c> values
    /// are hashed by their raw bit patterns. Nothing is refused except <c>null</c> (<see cref="ArgumentNullException"/>).
    /// </para>
    /// <para>
    /// Equal <c>double</c> values give the same value on every platform. Meshes computed on different platforms can
    /// differ in the last bit, and then the values differ.
    /// </para>
    /// <para>
    /// These change the value although the shape is the same: another vertex or triangle order, another starting corner
    /// within a triangle, <c>CompactInPlace()</c> (it moves entries; <c>new DMesh3(mesh, true)</c> keeps the order),
    /// and a round trip through binary STL (<c>float</c> positions).
    /// </para>
    /// <para>
    /// <see cref="Short64(DMesh3)"/> is for quick comparison and log lines. It is 64 bit: someone can build two meshes
    /// with the same value on purpose (about 2^32 tries), so do not use it for security, for untrusted input, or as
    /// the only proof that two stored models are equal. Use <see cref="Sha256(DMesh3)"/> there.
    /// </para>
    /// <para>
    /// The definition will not change. A different one would get a new method name.
    /// </para>
    /// <para>
    /// The input mesh is never mutated. Safe for concurrent calls on the same mesh while it is not being modified.
    /// </para>
    /// </remarks>
    public static class MeshFingerprint
    {
        /// <summary>
        /// Computes the 32-byte SHA-256 fingerprint of <paramref name="mesh"/>.
        /// </summary>
        /// <remarks>
        /// Positions and triangles only (no normals, colours, UVs or groups). Free slots do not count, but stored
        /// vertex and triangle order does count: two meshes with the same shape and different numbering give
        /// different fingerprints. <c>-0.0</c> and <c>+0.0</c> differ, <c>NaN</c> is hashed by its bit pattern,
        /// and the mesh is never mutated.
        /// </remarks>
        /// <param name="mesh">The mesh to hash.</param>
        /// <returns>A 32-byte SHA-256 digest.</returns>
        /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is <c>null</c>.</exception>
        public static byte[] Sha256(DMesh3 mesh)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));

            using (var writer = new HashWriter()) {
                writer.WriteInt32(mesh.VertexCount);
                writer.WriteInt32(mesh.TriangleCount);

                int[] mapV = null;
                if (!mesh.IsCompactV) {
                    mapV = new int[mesh.MaxVertexID];
                    int nextIndex = 0;
                    int maxV = mesh.MaxVertexID;
                    for (int vid = 0; vid < maxV; ++vid) {
                        if (!mesh.IsVertex(vid))
                            continue;
                        mapV[vid] = nextIndex++;
                        Vector3d v = mesh.GetVertex(vid);
                        writer.WriteDoubleBits(v.x);
                        writer.WriteDoubleBits(v.y);
                        writer.WriteDoubleBits(v.z);
                    }
                } else {
                    int maxV = mesh.MaxVertexID;
                    for (int vid = 0; vid < maxV; ++vid) {
                        Vector3d v = mesh.GetVertex(vid);
                        writer.WriteDoubleBits(v.x);
                        writer.WriteDoubleBits(v.y);
                        writer.WriteDoubleBits(v.z);
                    }
                }

                int maxT = mesh.MaxTriangleID;
                if (mapV != null) {
                    for (int tid = 0; tid < maxT; ++tid) {
                        if (!mesh.IsTriangle(tid))
                            continue;
                        Index3i t = mesh.GetTriangle(tid);
                        writer.WriteInt32(mapV[t.a]);
                        writer.WriteInt32(mapV[t.b]);
                        writer.WriteInt32(mapV[t.c]);
                    }
                } else {
                    for (int tid = 0; tid < maxT; ++tid) {
                        if (!mesh.IsTriangle(tid))
                            continue;
                        Index3i t = mesh.GetTriangle(tid);
                        writer.WriteInt32(t.a);
                        writer.WriteInt32(t.b);
                        writer.WriteInt32(t.c);
                    }
                }

                return writer.Finish();
            }
        }

        /// <summary>
        /// Computes the 64-bit short fingerprint of <paramref name="mesh"/>: the first 8 bytes of
        /// <see cref="Sha256(DMesh3)"/> read as a little-endian unsigned 64-bit integer.
        /// </summary>
        /// <remarks>
        /// <para>
        /// <see cref="Short64(DMesh3)"/> is for quick comparison and log lines. It is 64 bit: someone can build two
        /// meshes with the same value on purpose (about 2^32 tries), so do not use it for security, for untrusted
        /// input, or as the only proof that two stored models are equal. Use <see cref="Sha256(DMesh3)"/> there.
        /// </para>
        /// <para>
        /// Positions and triangles only (no normals, colours, UVs or groups). Free slots do not count, but stored
        /// vertex and triangle order does count. <c>-0.0</c> and <c>+0.0</c> differ, <c>NaN</c> is hashed by its
        /// bit pattern, and the mesh is never mutated.
        /// </para>
        /// <para>
        /// Equal <c>double</c> values give the same value on every platform. Meshes computed on different platforms
        /// can differ in the last bit, and then the values differ.
        /// </para>
        /// <para>
        /// These change the value although the shape is the same: another vertex or triangle order, another starting
        /// corner within a triangle, <c>CompactInPlace()</c> (it moves entries; <c>new DMesh3(mesh, true)</c> keeps
        /// the order), and a round trip through binary STL (<c>float</c> positions).
        /// </para>
        /// <para>
        /// The definition will not change. A different one would get a new method name.
        /// </para>
        /// </remarks>
        /// <param name="mesh">The mesh to hash.</param>
        /// <returns>The first 8 bytes of <see cref="Sha256(DMesh3)"/> interpreted little-endian.</returns>
        /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is <c>null</c>.</exception>
        public static ulong Short64(DMesh3 mesh)
        {
            byte[] digest = Sha256(mesh);
            return ((ulong)digest[0])
                | ((ulong)digest[1] << 8)
                | ((ulong)digest[2] << 16)
                | ((ulong)digest[3] << 24)
                | ((ulong)digest[4] << 32)
                | ((ulong)digest[5] << 40)
                | ((ulong)digest[6] << 48)
                | ((ulong)digest[7] << 56);
        }

        internal sealed class HashWriter : IDisposable
        {
            const int BufferSize = 4096;
            readonly IncrementalHash hash;
            readonly byte[] buffer;
            int pos;

            internal HashWriter()
            {
                hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
                buffer = new byte[BufferSize];
                pos = 0;
            }

            internal void WriteInt32(int value)
            {
                if (pos + 4 > buffer.Length)
                    Flush();
                uint u = (uint)value;
                buffer[pos++] = (byte)u;
                buffer[pos++] = (byte)(u >> 8);
                buffer[pos++] = (byte)(u >> 16);
                buffer[pos++] = (byte)(u >> 24);
            }

            internal void WriteInt64(long value)
            {
                if (pos + 8 > buffer.Length)
                    Flush();
                ulong u = (ulong)value;
                buffer[pos++] = (byte)u;
                buffer[pos++] = (byte)(u >> 8);
                buffer[pos++] = (byte)(u >> 16);
                buffer[pos++] = (byte)(u >> 24);
                buffer[pos++] = (byte)(u >> 32);
                buffer[pos++] = (byte)(u >> 40);
                buffer[pos++] = (byte)(u >> 48);
                buffer[pos++] = (byte)(u >> 56);
            }

            internal void WriteDoubleBits(double value)
            {
                WriteInt64(BitConverter.DoubleToInt64Bits(value));
            }

            internal void WriteBytes(byte[] data, int offset, int count)
            {
                while (count > 0) {
                    int space = buffer.Length - pos;
                    if (space == 0) {
                        Flush();
                        space = buffer.Length;
                    }
                    int take = count < space ? count : space;
                    Buffer.BlockCopy(data, offset, buffer, pos, take);
                    pos += take;
                    offset += take;
                    count -= take;
                }
            }

            void Flush()
            {
                if (pos > 0) {
                    hash.AppendData(buffer, 0, pos);
                    pos = 0;
                }
            }

            internal byte[] Finish()
            {
                Flush();
                return hash.GetHashAndReset();
            }

            public void Dispose()
            {
                hash.Dispose();
            }
        }
    }
}
