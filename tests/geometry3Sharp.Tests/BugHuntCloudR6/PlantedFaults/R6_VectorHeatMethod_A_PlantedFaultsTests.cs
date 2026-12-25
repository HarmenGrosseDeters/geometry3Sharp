using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_VectorHeatMethod_A_PlantedFaultsTests
    {
        // flat strip of nx x ny unit squares, vertex (i, j) has the id i * (ny + 1) + j
        static DMesh3 Strip(int nx, int ny)
        {
            var m = new DMesh3();
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    m.AppendVertex(new Vector3d(i, j, 0));
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    int a = i * (ny + 1) + j, d = a + 1, b = a + ny + 1, c = b + 1;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            return m;
        }

        // surface of the cube [0, n]^3 with n x n x 2 triangles per side, outward; ids gives the vertex at (x, y, z)
        static DMesh3 Cube(int n, out Func<int, int, int, int> at)
        {
            var m = new DMesh3();
            var ids = new Dictionary<int, int>();
            Func<int[], int> vid = p => {
                int key = p[0] + (n + 1) * (p[1] + (n + 1) * p[2]), v;
                if (ids.TryGetValue(key, out v) == false) {
                    v = m.AppendVertex(new Vector3d(p[0], p[1], p[2]));
                    ids[key] = v;
                }
                return v;
            };
            for (int ax = 0; ax < 3; ++ax)
                for (int side = 0; side <= n; side += n)
                    for (int i = 0; i < n; ++i)
                        for (int j = 0; j < n; ++j) {
                            int u = (ax + 1) % 3, w = (ax + 2) % 3;
                            var q = new int[4];
                            int[] di = { 0, 1, 1, 0 }, dj = { 0, 0, 1, 1 };
                            for (int k = 0; k < 4; ++k) {
                                var p = new int[3];
                                p[ax] = side; p[u] = i + di[k]; p[w] = j + dj[k];
                                q[k] = vid(p);
                            }
                            if (side == 0) {
                                m.AppendTriangle(q[3], q[2], q[1]);
                                m.AppendTriangle(q[3], q[1], q[0]);
                            } else {
                                m.AppendTriangle(q[0], q[1], q[2]);
                                m.AppendTriangle(q[0], q[2], q[3]);
                            }
                        }
            at = (x, y, z) => ids[x + (n + 1) * (y + (n + 1) * z)];
            return m;
        }

        static double AngleDeg(Vector3d a, Vector3d b)
        {
            return Math.Atan2(a.Cross(b).Length, a.Dot(b)) * 180 / Math.PI;
        }

        // Promise (ComputeLogMap): "for every vertex the tangent vector at the source whose geodesic (exponential map)
        // reaches it", and in the code "the neighbours of the source: exactly along their (shortest) edge".
        // Unit square, triangles (0,1,2), (0,2,3), source: the corner (0,0,0). The log map is the offset itself:
        // vertex 3 = (0,1,0) is at angle 90 degrees, vector (0, 1). Line 489 takes the signpost of the last boundary
        // edge at its tail (the neighbour, where it is always 0) and not at the source: (1, 0), the place of vertex 1.
        [Fact]
        public void LogMap_BoundarySource_LastNeighbourGetsDirectionOfFirst()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0));
            int c = m.AppendVertex(new Vector3d(1, 1, 0)), d = m.AppendVertex(new Vector3d(0, 1, 0));
            Assert.True(m.AppendTriangle(a, b, c) >= 0 && m.AppendTriangle(a, c, d) >= 0, "premise: mesh");
            var vh = new VectorHeatMethod(m);
            Vector2d[] log = vh.ComputeLogMap(a);
            Vector3d wb = vh.Triangulation.ToWorld(a, log[b]), wc = vh.Triangulation.ToWorld(a, log[c]), wd = vh.Triangulation.ToWorld(a, log[d]);
            Assert.True(wb.Distance(new Vector3d(1, 0, 0)) < 1e-9, "premise: first neighbour " + wb);
            Assert.True(wc.Distance(new Vector3d(1, 1, 0)) < 1e-9, "premise: middle neighbour " + wc);
            Assert.True(wd.Distance(new Vector3d(0, 1, 0)) < 1e-6, "log map of (0,1,0) from the corner (0,0,0): " + wd + ", expected (0,1,0)");
        }
    }
}
