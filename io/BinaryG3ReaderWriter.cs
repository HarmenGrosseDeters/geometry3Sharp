using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using System.Runtime.InteropServices;
using System.Threading;

namespace g3
{

    /// <summary>
    /// Writes the internal .g3mesh binary format: a mesh count followed by each DMesh3 stored with gSerialization.
    /// Only DMesh3 meshes are supported (throws NotImplementedException otherwise), and only the BinaryWriter overload
    /// (the TextWriter overload throws NotSupportedException). Not intended for exchange with other software.
    /// </summary>
    public class BinaryG3Writer : IMeshWriter
    {
        public IOWriteResult Write(BinaryWriter writer, List<WriteMesh> vMeshes, WriteOptions options)
        {
            IOWriteResult nonFinite;
            if (MeshIOUtil.CheckFinite(vMeshes, options, false, false, false, out nonFinite) == false)
                return nonFinite;      // a coordinate that is not finite: the file would be unusable (#1873)
            int nMeshes = vMeshes.Count;
            writer.Write(nMeshes);
            for (int k = 0; k < vMeshes.Count; ++k) {
                DMesh3 mesh = vMeshes[k].Mesh as DMesh3;
                if (mesh == null)
                    throw new NotImplementedException("BinaryG3Writer.Write: can only write DMesh3 meshes");
                gSerialization.Store(mesh, writer);
            }

            return new IOWriteResult(IOCode.Ok, "");
        }

        public IOWriteResult Write(TextWriter writer, List<WriteMesh> vMeshes, WriteOptions options)
        {
            throw new NotSupportedException("BinaryG3 Writer does not support ascii mode");
        }

    }



    /// <summary>
    /// Reads the internal .g3mesh binary format written by <see cref="BinaryG3Writer"/>, appending each stored DMesh3
    /// to the builder. Only the BinaryReader overload is supported (the TextReader overload throws NotSupportedException).
    /// Read errors throw; StandardMeshReader catches them and returns GenericReaderError. A vertex with a NaN or infinite
    /// coordinate returns FileParsingError (unless <see cref="ReadOptions.AllowNonFiniteCoordinates"/> is set).
    /// </summary>
    public class BinaryG3Reader : IMeshReader
    {
        public IOReadResult Read(BinaryReader reader, ReadOptions options, IMeshBuilder builder)
        {
            MeshReadLimits limits = options != null ? options.Limits : null;
            if (limits != null)
                limits.BeginRead();
            try {
                if (limits != null && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();

                int nMeshes = reader.ReadInt32();
                if (nMeshes < 0)      // (read as a file without meshes)
                    return new IOReadResult(IOCode.FileParsingError, "g3mesh file declares a negative number of meshes");
                var meshes = new List<DMesh3>();
                long totalVerts = 0, totalTris = 0;
                for (int k = 0; k < nMeshes; ++k) {
                    if (limits != null && limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    DMesh3 m = new DMesh3();
                    try {
                        gSerialization.Restore(m, reader, limits, totalVerts, totalTris);
                    } catch (gSerialization.RestoreLimitException e) {
                        return new IOReadResult(IOCode.FileParsingError, e.Message);
                    } catch (OperationCanceledException) when (limits != null && (limits.Cancelled || limits.Cancel.IsCancellationRequested)) {
                        return limits.CancelRead();
                    } catch (Exception e) {
                        if (limits != null) {
                            if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                                return limits.CancelRead();
                            if (limits.LimitExceeded)
                                return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                        }
                        throw;
                    }
                    if (limits != null) {
                        if (limits.HasVerticesLimit && m.VertexCount > limits.EffectiveVerticesCap - totalVerts)
                            return limits.Exceed("g3mesh vertex count exceeds MaxVertices ({0})", limits.EffectiveVerticesCap);
                        totalVerts += m.VertexCount;
                        if (limits.HasTrianglesLimit && m.TriangleCount > limits.EffectiveTrianglesCap - totalTris)
                            return limits.Exceed("g3mesh triangle count exceeds MaxTriangles ({0})", limits.EffectiveTrianglesCap);
                        totalTris += m.TriangleCount;
                        if (limits.MaxElements > 0 && totalTris > limits.MaxElements - totalVerts)
                            return limits.Exceed("g3mesh element count exceeds MaxElements ({0})", limits.MaxElements);
                    }
                    // a NaN or infinite vertex coordinate fails here (FileParsingError), like in the other readers, unless
                    // ReadOptions.AllowNonFiniteCoordinates is set
                    if (options == null || options.AllowNonFiniteCoordinates == false) {
                        int step = 0;
                        foreach (int vid in m.VertexIndices()) {
                            if (limits != null && (++step & 1023) == 0 && limits.Cancel.IsCancellationRequested)
                                return limits.CancelRead();
                            Vector3d v = m.GetVertex(vid);
                            if (ReadOptions.RejectsPosition(options, v.x, v.y, v.z))
                                return ReadOptions.NonFinitePosition(v.x, v.y, v.z);
                        }
                    }
                    meshes.Add(m);
                }
                // (appended only when every mesh passed: no partial result on an error)
                foreach (DMesh3 m in meshes) {
                    if (limits != null && limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    builder.AppendNewMesh(m);
                }

                return new IOReadResult(IOCode.Ok, "");
            } finally {
                if (limits != null)
                    limits.EndRead();
            }
        }

        public IOReadResult Read(TextReader reader, ReadOptions options, IMeshBuilder builder)
        {
            throw new NotSupportedException("BinaryG3Reader Writer does not support ascii mode");
        }

    }



}
