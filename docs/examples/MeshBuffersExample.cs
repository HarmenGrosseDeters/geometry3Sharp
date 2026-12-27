using System.Collections.Generic;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Flat-buffer import and export for <see cref="DMesh3"/> and <see cref="DPolyMesh"/>:
    /// Godot/Unity/glTF interop with winding flip, UTM origin recentering, face-group surface splitting, and triangle soup export.
    /// </summary>
    public static class MeshBuffersExample
    {
        /// <summary>
        /// Exports a UTM-positioned mesh to local float32 buffers with flipped winding (CCW to CW)
        /// and re-imports it back to world coordinates with CCW winding.
        /// </summary>
        public static (DMesh3 original, DMesh3 roundTripped) RoundTripWithWindingAndOffset()
        {
            DMesh3 original = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
            var utmOrigin = new Vector3d(500000, 5600000, 0);
            MeshTransforms.Translate(original, utmOrigin);

            // Export local-frame float32 buffers with CW winding (e.g. for Godot ArrayMesh)
            CompactMeshBuffersFloat exported = DMesh3Buffers.ToCompactBuffersFloat(original, new MeshBufferExportOptions {
                FlipTriangleWinding = true,
                OriginOffset = utmOrigin
            });

            // Re-import back to CCW world-space DMesh3
            MeshBufferImportResult imported = DMesh3Buffers.FromIndexedTriangles(
                exported.Positions,
                exported.Indices,
                new MeshBufferImportOptions {
                    FlipTriangleWinding = true,
                    OriginOffset = utmOrigin
                },
                normals: exported.Normals);

            return (original, imported.Mesh);
        }

        /// <summary>
        /// Splits a mesh with multiple triangle groups into independent compacted surface buffers ordered by group ID.
        /// </summary>
        public static IReadOnlyList<SurfaceMeshBuffersFloat> SplitByFaceGroup()
        {
            DMesh3 mesh = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, Vector3d.One),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            mesh.EnableTriangleGroups(0);
            int half = mesh.TriangleCount / 2;
            int idx = 0;
            foreach (int tid in mesh.TriangleIndices())
                mesh.SetTriangleGroup(tid, idx++ < half ? 10 : 20);

            return DMesh3Buffers.ToSurfaceBuffersByGroupFloat(mesh);
        }

        /// <summary>
        /// Exports a flat unindexed float32 triangle soup (9 floats per triangle) for collision shapes.
        /// </summary>
        public static float[] ExportTriangleSoup(DMesh3 mesh)
        {
            return DMesh3Buffers.ToTriangleSoupFloat(mesh, flipTriangleWinding: true);
        }

        /// <summary>
        /// Round-trips a mixed quad/triangle <see cref="DPolyMesh"/> through flat polygon buffers and triangulated export.
        /// </summary>
        public static (DPolyMesh roundTripped, CompactMeshBuffersDouble triangulated) PolygonMeshBuffers()
        {
            var poly = new DPolyMesh();
            poly.AppendVertex(0, 0, 0);
            poly.AppendVertex(1, 0, 0);
            poly.AppendVertex(1, 1, 0);
            poly.AppendVertex(0, 1, 0);
            poly.AppendVertex(0.5, 2, 0);
            poly.AppendQuad(0, 1, 2, 3, group: 1);
            poly.AppendTriangle(3, 2, 4, group: 2);

            CompactPolyMeshBuffersDouble exported = DPolyMeshBuffers.ToCompactBuffersDouble(poly);
            PolyMeshBufferImportResult imported = DPolyMeshBuffers.FromPolygonBuffers(
                exported.Positions, exported.FaceOffsets, exported.FaceIndices, exported.FaceGroups);
            CompactMeshBuffersDouble triangulated = DPolyMeshBuffers.ToTriangulatedBuffersDouble(imported.Mesh);
            return (imported.Mesh, triangulated);
        }
    }
}
