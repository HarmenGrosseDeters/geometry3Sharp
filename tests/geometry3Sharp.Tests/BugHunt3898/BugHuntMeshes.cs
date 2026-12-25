using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests.BugHunt3898
{
    /// <summary>Small meshes for the tests of the class-by-class bug hunt (#3898).</summary>
    static class BugHuntMeshes
    {
        /// <summary>A flat n x n grid of squares in z = 0 (or at the height z(x, y)), two triangles each.</summary>
        public static DMesh3 Grid(int n, double size = 1, MeshComponents c = MeshComponents.None, Func<double, double, double> z = null)
        {
            var m = new DMesh3(c);
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(size * i, size * j, z == null ? 0 : z(size * i, size * j)));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int v = j * (n + 1) + i;
                    m.AppendTriangle(v, v + 1, v + n + 2, 0);
                    m.AppendTriangle(v, v + n + 2, v + n + 1, 0);
                }
            return m;
        }

        public static double Area(DMesh3 m) { return m.TriangleIndices().Sum(t => m.GetTriArea(t)); }

        /// <summary>The box [-1, 1]^3 with shared vertices.</summary>
        public static DMesh3 Box(int edgeVertices)
        {
            return new GridBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = edgeVertices, NoSharedVertices = false
            }.Generate().MakeDMesh();
        }
    }
}
