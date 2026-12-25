using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_VectorHeatMethod_B_PlantedFaultsTests
    {
        // flat grid of nx x ny unit squares in the plane z = 0, all triangles counter-clockwise seen from +z;
        // alternate: the diagonals alternate like a chessboard
        static DMesh3 FlatGrid(int nx, int ny, bool alternate, out int[,] ids)
        {
            var m = new DMesh3();
            ids = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j) ids[i, j] = m.AppendVertex(new Vector3d(i, j, 0));
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    int a = ids[i, j], b = ids[i + 1, j], c = ids[i + 1, j + 1], d = ids[i, j + 1];
                    if (alternate && (i + j) % 2 == 1) {
                        Assert.True(m.AppendTriangle(a, b, d) >= 0);
                        Assert.True(m.AppendTriangle(b, c, d) >= 0);
                    } else {
                        Assert.True(m.AppendTriangle(a, b, c) >= 0);
                        Assert.True(m.AppendTriangle(a, c, d) >= 0);
                    }
                }
            return m;
        }

        // surface of the cube [0,n]^3, n even, every face an n x n grid whose diagonals run towards the face centre: the
        // mesh has all mirror symmetries of the cube
        static DMesh3 SymmetricCube(int n, out Dictionary<Vector3i, int> ids)
        {
            var m = new DMesh3();
            var map = new Dictionary<Vector3i, int>();
            Func<int, int, int, int, int> vid = (axis, side, u, v) => {
                int[] p = new int[3];
                p[axis] = side; p[(axis + 1) % 3] = u; p[(axis + 2) % 3] = v;
                var key = new Vector3i(p[0], p[1], p[2]);
                int id;
                if (map.TryGetValue(key, out id) == false) {
                    id = m.AppendVertex(new Vector3d(p[0], p[1], p[2]));
                    map[key] = id;
                }
                return id;
            };
            for (int axis = 0; axis < 3; ++axis)
                for (int s = 0; s < 2; ++s)
                    for (int i = 0; i < n; ++i)
                        for (int j = 0; j < n; ++j) {
                            int side = s * n;
                            int a = vid(axis, side, i, j), b = vid(axis, side, i + 1, j);
                            int c = vid(axis, side, i + 1, j + 1), d = vid(axis, side, i, j + 1);
                            var t1 = new Index3i(a, b, c); var t2 = new Index3i(a, c, d);
                            if ((i < n / 2) != (j < n / 2)) { t1 = new Index3i(a, b, d); t2 = new Index3i(b, c, d); }
                            if (s == 0) { t1 = new Index3i(t1.a, t1.c, t1.b); t2 = new Index3i(t2.a, t2.c, t2.b); }
                            Assert.True(m.AppendTriangle(t1.a, t1.b, t1.c) >= 0);
                            Assert.True(m.AppendTriangle(t2.a, t2.b, t2.c) >= 0);
                        }
            ids = map;
            return m;
        }

        // signed angle in degrees from a to b in the xy plane
        static double AngleXY(Vector3d a, Vector3d b)
        {
            return Math.Atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y) * 180 / Math.PI;
        }

        [Fact]
        public void ComputeLogMap_BoundarySource_LastNeighbourGetsDirectionOfFirst()
        {
            // Promise (ComputeLogMap): "for every vertex the tangent vector at the source whose geodesic reaches it".
            // One right triangle, source at the right angle a = (0,0): b = (1,0) is the first edge (angle 0), c = (0,1) the last
            // one, at the angle sum pi/2 (boundary vertices are not scaled). Right: log[c] = (0,1), ToWorld (0,1,0).
            // The code takes the signpost of c->a at c (0) instead of the direction of a->c at a: (1,0), the same as log[b].
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0, 1, 0));
            Assert.True(m.AppendTriangle(a, b, c) >= 0);
            var vh = new VectorHeatMethod(m);
            Vector2d[] log = vh.ComputeLogMap(a);
            Vector3d wb = vh.Triangulation.ToWorld(a, log[b]), wc = vh.Triangulation.ToWorld(a, log[c]);
            Assert.True(wb.Distance(new Vector3d(1, 0, 0)) < 1e-6, "premise: log map of b is " + wb);
            // the frame itself is right: the 3D direction of c has the signpost angle 90 degrees
            Vector2d right = vh.Triangulation.FromWorld(a, new Vector3d(0, 1, 0));
            Assert.True(right.Distance(new Vector2d(0, 1)) < 1e-6, "premise: FromWorld of the edge a-c is " + right);
            Assert.True(wc.Distance(new Vector3d(0, 1, 0)) < 1e-6, "log map of c is " + log[c] + ", in 3D " + wc + ", right is (0,1,0)");
        }
    }
}
