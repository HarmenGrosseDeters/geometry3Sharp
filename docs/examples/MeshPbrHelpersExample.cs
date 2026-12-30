using g3;

namespace g3.Examples
{
    /// <summary>
    /// Real-time PBR preparation helpers: per-corner MikkTSpace tangents with split render layout
    /// (<see cref="MeshTangents"/>), Forsyth post-transform vertex cache optimization (<see cref="MeshLayoutOptimizer"/>),
    /// and high-to-low-poly texture-space baking (<see cref="MeshAttributeBaker"/>).
    /// </summary>
    public static class MeshPbrHelpersExample
    {
        /// <summary>
        /// Computes MikkTSpace corner tangents and splits seam vertices into a GPU-ready layout with packed
        /// <c>float[4 * V]</c> tangents (<c>tx, ty, tz, sign</c>).
        /// </summary>
        public static MeshRenderLayout BuildTangentsAndLayout(DMesh3 uvMesh, out MeshTangents tangents)
        {
            tangents = new MeshTangents(uvMesh);
            tangents.Compute();
            return tangents.BuildRenderReadyLayout();
        }

        /// <summary>
        /// Reorders triangle indices and vertices for a 32-entry post-transform vertex cache and reports
        /// before/after LRU and FIFO cache metrics.
        /// </summary>
        public static DMesh3 OptimizeLayout(
            DMesh3 mesh,
            out MeshLayoutOptimizerStatus status,
            out VertexCacheStats before,
            out VertexCacheStats after)
        {
            return MeshLayoutOptimizer.Optimize(mesh, out status, out before, out after, cacheSize: 32);
        }

        /// <summary>
        /// Bakes OpenGL (+Y up, Godot/glTF) tangent-space normals, cosine-weighted ambient occlusion,
        /// signed height, and mean curvature from a high-poly mesh onto a UV-mapped low-poly mesh.
        /// </summary>
        public static MeshAttributeBaker BakeMaps(DMesh3 highPoly, DMesh3 lowPoly, int resolution = 64)
        {
            var baker = new MeshAttributeBaker(highPoly, lowPoly) {
                Width = resolution,
                Height = resolution,
                DilationPixels = 4,
                AoSampleCount = 16,
                NormalConvention = NormalMapConvention.OpenGL,
                Channels = BakeChannels.TangentSpaceNormal
                         | BakeChannels.AmbientOcclusion
                         | BakeChannels.SignedHeight
                         | BakeChannels.Curvature
            };
            baker.Compute();
            return baker;
        }
    }
}
