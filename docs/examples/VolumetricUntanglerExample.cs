using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// 3D regularized barrier untangling (<see cref="VolumetricMeshUntangler"/>) on a tangled tetrahedral grid.
    /// </summary>
    public static class VolumetricUntanglerExample
    {
        /// <summary>
        /// Untangles a 2x2x2 Kuhn-subdivided cube whose interior vertex was pushed outside the domain,
        /// leaving boundary vertices untouched and certifying all tetrahedra with exact orientation predicates.
        /// </summary>
        public static VolumetricUntangleResult Run()
        {
            const int n = 2;
            const int stride = n + 1;
            int Idx(int ix, int iy, int iz) => (iz * stride + iy) * stride + ix;

            var mesh = new TetMesh3();
            for (int iz = 0; iz <= n; iz++)
                for (int iy = 0; iy <= n; iy++)
                    for (int ix = 0; ix <= n; ix++)
                        mesh.Vertices.Add(new Vector3d((double)ix / n, (double)iy / n, (double)iz / n));

            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++)
                    for (int ix = 0; ix < n; ix++) {
                        int v0 = Idx(ix, iy, iz), v1 = Idx(ix + 1, iy, iz);
                        int v2 = Idx(ix + 1, iy + 1, iz), v3 = Idx(ix, iy + 1, iz);
                        int v4 = Idx(ix, iy, iz + 1), v5 = Idx(ix + 1, iy, iz + 1);
                        int v6 = Idx(ix + 1, iy + 1, iz + 1), v7 = Idx(ix, iy + 1, iz + 1);
                        mesh.Tets.Add(new Index4i(v0, v1, v2, v6));
                        mesh.Tets.Add(new Index4i(v0, v2, v3, v6));
                        mesh.Tets.Add(new Index4i(v0, v3, v7, v6));
                        mesh.Tets.Add(new Index4i(v0, v7, v4, v6));
                        mesh.Tets.Add(new Index4i(v0, v4, v5, v6));
                        mesh.Tets.Add(new Index4i(v0, v5, v1, v6));
                    }

            // Outward boundary triangles matching the Kuhn face diagonals.
            for (int iy = 0; iy < n; iy++)
                for (int ix = 0; ix < n; ix++) {
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, 0), Idx(ix + 1, iy + 1, 0), Idx(ix + 1, iy, 0)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, 0), Idx(ix, iy + 1, 0), Idx(ix + 1, iy + 1, 0)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, n), Idx(ix + 1, iy, n), Idx(ix + 1, iy + 1, n)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, n), Idx(ix + 1, iy + 1, n), Idx(ix, iy + 1, n)));
                }
            for (int iz = 0; iz < n; iz++)
                for (int ix = 0; ix < n; ix++) {
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, 0, iz), Idx(ix + 1, 0, iz), Idx(ix + 1, 0, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, 0, iz), Idx(ix + 1, 0, iz + 1), Idx(ix, 0, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, n, iz), Idx(ix + 1, n, iz + 1), Idx(ix + 1, n, iz)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, n, iz), Idx(ix, n, iz + 1), Idx(ix + 1, n, iz + 1)));
                }
            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++) {
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(0, iy, iz), Idx(0, iy, iz + 1), Idx(0, iy + 1, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(0, iy, iz), Idx(0, iy + 1, iz + 1), Idx(0, iy + 1, iz)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(n, iy, iz), Idx(n, iy + 1, iz), Idx(n, iy + 1, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(n, iy, iz), Idx(n, iy + 1, iz + 1), Idx(n, iy, iz + 1)));
                }

            // Push the interior vertex outside the unit cube to invert incident tetrahedra.
            mesh.Vertices[Idx(1, 1, 1)] = new Vector3d(1.4, -0.3, 1.3);

            var untangler = new VolumetricMeshUntangler(mesh);
            return untangler.Compute();
        }
    }
}
