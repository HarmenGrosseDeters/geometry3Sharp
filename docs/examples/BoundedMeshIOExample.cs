using System.IO;
using System.Threading;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Bounded, leave-open mesh I/O with <see cref="BoundedMeshIO"/> and <see cref="MeshReadLimits"/>:
    /// writes and reads meshes without closing caller streams, enforces byte/entry/vertex/triangle caps
    /// and cancellation directly through <see cref="StandardMeshReader"/>, and collects structured warnings.
    /// </summary>
    public static class BoundedMeshIOExample
    {
        /// <summary>
        /// Writes a mesh to a caller-owned <see cref="MemoryStream"/>, verifies the stream stays
        /// open, reads it back with caps and diagnostics, and demonstrates limit enforcement.
        /// </summary>
        public static MeshReadDiagnostics RoundTripAndGuard(out bool streamStayedOpenAfterWrite, out bool streamStayedOpenAfterRead, out MeshReadDiagnostics capped)
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();

            using (var ms = new MemoryStream()) {
                IOWriteResult writeRes = BoundedMeshIO.WriteMeshToStream(ms, ".glb", box, WriteOptions.Defaults);
                if (writeRes.code != IOCode.Ok)
                    throw new IOException(writeRes.message);

                streamStayedOpenAfterWrite = ms.CanWrite && ms.CanRead && ms.CanSeek;
                ms.Position = 0;

                var options = new BoundedIOOptions {
                    MaxFileBytes = 1024 * 1024,
                    MaxVertices = 1000,
                    MaxTriangles = 1000,
                    Cancel = CancellationToken.None
                };
                MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".glb", options);
                streamStayedOpenAfterRead = ms.CanRead && ms.CanSeek;

                ms.Position = 0;
                capped = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".glb", new BoundedIOOptions {
                    MaxTriangles = 4
                });
                return diag;
            }
        }
    }
}
