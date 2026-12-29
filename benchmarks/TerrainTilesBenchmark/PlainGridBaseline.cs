using System;
using System.Collections.Generic;
using g3;
using gs;

namespace TerrainTilesBenchmark
{
    public sealed record PlainGridResult(int Stride, int Vertices, int Triangles, double NodeError, double SurfaceError);

    public static class PlainGridBaseline
    {
        /// <summary>
        /// Builds a plain uniform-stride grid TIN covering the full grid (keeping exact border nodes when (N-1) is not
        /// divisible by stride, skipping cells with any no-data corner, using HeightGrid's fixed diagonal).
        /// </summary>
        public static DMesh3 BuildStridedGrid(HeightGrid g, int stride)
        {
            var xs = BuildAxis(g.NX, stride);
            var ys = BuildAxis(g.NY, stride);
            var mesh = new DMesh3(MeshComponents.None);
            var vid = new int[xs.Count * ys.Count];
            for (int k = 0; k < vid.Length; ++k) vid[k] = -1;

            int Node(int ix, int iy)
            {
                int k = ix + xs.Count * iy;
                if (vid[k] < 0)
                {
                    int gi = xs[ix], gj = ys[iy];
                    vid[k] = mesh.AppendVertex(new Vector3d(g.X0 + gi * g.CellSize, g.Y0 + gj * g.CellSize, g[gi, gj]));
                }
                return vid[k];
            }

            for (int iy = 0; iy + 1 < ys.Count; ++iy)
            {
                for (int ix = 0; ix + 1 < xs.Count; ++ix)
                {
                    int i0 = xs[ix], i1 = xs[ix + 1];
                    int j0 = ys[iy], j1 = ys[iy + 1];
                    // Skip if any node inside this coarse cell is no-data (matches HeightGrid mask conservatively).
                    if (!HeightGrid.IsData(g[i0, j0]) || !HeightGrid.IsData(g[i1, j0]) ||
                        !HeightGrid.IsData(g[i1, j1]) || !HeightGrid.IsData(g[i0, j1]))
                        continue;
                    int a = Node(ix, iy), b = Node(ix + 1, iy), c = Node(ix + 1, iy + 1), d = Node(ix, iy + 1);
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static List<int> BuildAxis(int n, int stride)
        {
            var list = new List<int>();
            for (int i = 0; i < n; i += stride) list.Add(i);
            if (list[^1] != n - 1) list.Add(n - 1);
            return list;
        }

        /// <summary>
        /// Finds the largest stride in {1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 64} whose uniform grid TIN achieves
        /// exact SurfaceError &lt;= <paramref name="epsilon"/> (measured by <see cref="TerrainGridTin.ErrorOfTin"/>).
        /// </summary>
        public static PlainGridResult FindBestStride(HeightGrid g, double epsilon)
        {
            int[] candidates = { 64, 32, 24, 16, 12, 8, 6, 4, 3, 2, 1 };
            foreach (int stride in candidates)
            {
                if (stride >= Math.Min(g.NX, g.NY)) continue;
                if (stride == 1)
                {
                    DMesh3 full = g.BuildMesh();
                    return new PlainGridResult(1, full.VertexCount, full.TriangleCount, 0.0, 0.0);
                }
                DMesh3 m = BuildStridedGrid(g, stride);
                if (m.TriangleCount == 0) continue;
                TerrainGridTin.ErrorOfTin(g, m, out double nodeErr, out double surfErr);
                if (surfErr <= epsilon)
                    return new PlainGridResult(stride, m.VertexCount, m.TriangleCount, nodeErr, surfErr);
            }
            DMesh3 fallback = g.BuildMesh();
            return new PlainGridResult(1, fallback.VertexCount, fallback.TriangleCount, 0.0, 0.0);
        }
    }
}
