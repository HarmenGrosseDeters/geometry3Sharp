using System;
using g3;

namespace g3.Examples
{
    /// <summary> Platform-independent SHA-256 fingerprint of a mesh in stored order, ignoring free slots. </summary>
    public static class MeshFingerprintExample
    {
        public class Result
        {
            public byte[] GappedSha256;
            public byte[] CompactSha256;
            public ulong ShortId;
            public ulong PerturbedShortId;
        }

        /// <summary>
        /// Deletes one corner triangle and vertex from a box so IDs have gaps, compares the fingerprint against
        /// its compact copy (equal), and perturbs one coordinate by 1 ULP (different).
        /// </summary>
        public static Result Run()
        {
            DMesh3 mesh = new TrivialBox3Generator().Generate().MakeDMesh();
            int removedTid = 0;
            int unusedVid = -1;
            mesh.RemoveTriangle(removedTid, bRemoveIsolatedVertices: false);
            foreach (int vid in mesh.VertexIndices()) {
                if (mesh.GetVtxEdgeCount(vid) == 0) {
                    unusedVid = vid;
                    break;
                }
            }
            if (unusedVid < 0) {
                unusedVid = mesh.AppendVertex(new Vector3d(10, 10, 10));
                mesh.AppendVertex(new Vector3d(11, 11, 11));
            }
            mesh.RemoveVertex(unusedVid, bRemoveAllTriangles: false, bPreserveManifold: false);

            var compact = new DMesh3(mesh, bCompact: true);
            byte[] gappedHash = MeshFingerprint.Sha256(mesh);
            byte[] compactHash = MeshFingerprint.Sha256(compact);
            ulong shortId = MeshFingerprint.Short64(mesh);

            // Move one coordinate by a single ULP.
            DMesh3 perturbed = new DMesh3(compact);
            Vector3d v0 = perturbed.GetVertex(0);
            v0.x = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(v0.x) + 1L);
            perturbed.SetVertex(0, v0);
            ulong perturbedShortId = MeshFingerprint.Short64(perturbed);

            return new Result {
                GappedSha256 = gappedHash,
                CompactSha256 = compactHash,
                ShortId = shortId,
                PerturbedShortId = perturbedShortId
            };
        }
    }
}
