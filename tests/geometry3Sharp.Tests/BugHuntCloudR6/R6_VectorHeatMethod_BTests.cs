using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_VectorHeatMethod_BTests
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

        [Fact]
        public void TransportAndLogMap_FarFromSource_NaNAndZeroThoughHeatIsRepresentable()
        {
            // Promise (class comment): NaN only "for vertices without a source in their connected component"; "beyond ~600 edge
            // lengths from a source it would underflow, and then the diffusion time is increased automatically"; the length of
            // the log map "is the geodesic distance". Flat strip of 520 x 1 unit squares, source at one end: the heat at the
            // other end is about 5e-193, above the limit 1e-250 of the automatic increase, but its SQUARE in
            // Sqrt(x*x + y*y) underflows to 0. Right: transported unit vector (1,0,0), log map length 520.
            int n = 520;
            int[,] ids;
            DMesh3 m = FlatGrid(n, 1, false, out ids);
            int s = ids[0, 0], far = ids[n, 0], mid = ids[n / 2, 0];
            var vh = new VectorHeatMethod(m);
            double[] ext = vh.ExtendScalar(new[] { new KeyValuePair<int, double>(s, 5) });
            Assert.True(Math.Abs(ext[far] - 5) < 1e-6, "premise: the scalar heat reaches the far end, extended value " + ext[far]);
            Vector2d[] tr = vh.TransportVector(s, vh.Triangulation.FromWorld(s, new Vector3d(1, 0, 0)));
            Vector2d[] log = vh.ComputeLogMap(s);
            Assert.True(vh.Triangulation.ToWorld(mid, tr[mid]).Distance(new Vector3d(1, 0, 0)) < 1e-6, "premise: transport to the middle " + tr[mid]);
            Assert.True(Math.Abs(log[mid].Length - n / 2) < 10, "premise: log map length in the middle " + log[mid].Length);
            bool trOk = tr[far].IsFinite && vh.Triangulation.ToWorld(far, tr[far]).Distance(new Vector3d(1, 0, 0)) < 1e-3;
            bool logOk = Math.Abs(log[far].Length - n) < 15;
            Assert.True(trOk && logOk, "at the far end: transported vector " + tr[far] + " (right: length 1), log map length " + log[far].Length + " (right: 520)");
        }

        [Fact]
        public void TransportVector_ZeroVector_GivesNaNEverywhere()
        {
            // Promise (class comment): "NaN for vertices without a source in their connected component (and for vertices without
            // triangles)", so not for these. Parallel transport is a linear isometry: the zero vector goes to the zero vector.
            // The code returns NaN where the diffused vector has length 0.
            int[,] ids;
            DMesh3 m = FlatGrid(4, 4, false, out ids);
            var vh = new VectorHeatMethod(m);
            int s = ids[2, 2];
            Vector2d[] unit = vh.TransportVector(s, new Vector2d(1, 0));
            foreach (int v in m.VertexIndices())
                Assert.True(Math.Abs(unit[v].Length - 1) < 1e-6, "premise: unit vector at " + v + ": " + unit[v]);
            Vector2d[] tr = vh.TransportVector(s, Vector2d.Zero);
            foreach (int v in m.VertexIndices())
                Assert.True(tr[v].Length < 1e-9, "the transported zero vector at vertex " + v + " (source " + s + ") is " + tr[v]);
        }

        [Fact]
        public void ExtendScalar_SourceListedTwice_GivesTwiceTheValue()
        {
            // Promise (ExtendScalar): "each vertex gets the value of the geodesically nearest source (smoothly blended near
            // equidistant points)". The only source vertex, named twice with the same value 5: every vertex gets 5. The code adds
            // the values in the numerator, but counts the source once in the denominator: 10.
            int[,] ids;
            DMesh3 m = FlatGrid(6, 6, false, out ids);
            var vh = new VectorHeatMethod(m);
            int s = ids[2, 3];
            double[] once = vh.ExtendScalar(new[] { new KeyValuePair<int, double>(s, 5) });
            double[] twice = vh.ExtendScalar(new[] { new KeyValuePair<int, double>(s, 5), new KeyValuePair<int, double>(s, 5) });
            foreach (int v in m.VertexIndices()) {
                Assert.True(Math.Abs(once[v] - 5) < 1e-6, "premise: one entry gives " + once[v] + " at vertex " + v);
                Assert.True(Math.Abs(twice[v] - 5) < 1e-6, "the source listed twice with the value 5 gives " + twice[v] + " at vertex " + v);
            }
        }

        [Fact]
        public void ComputeLogMap_CubeCorner_DirectionTurnedToOneSide()
        {
            // Promise (class comment): the gradient of r^2/2 at a vertex, measured against the transported reference, "gives the
            // angle at the source"; tangent angles are scaled to sum to 2 pi at interior vertices. Cube [0,6]^3, source at
            // the centre (3,3,6) of the top face: the geodesic to a top corner is the straight half diagonal, offset (+-3,+-3). The
            // mesh is mirror symmetric about that diagonal, so the exact angle error is 0 for any unbiased discretization.
            // The code turns each triangle's gradient by the offset of the corner's FIRST edge only and does not scale the
            // angle between that edge and the gradient (scale 4/3 at a corner with angle sum 3 pi/2): (4/3 - 1) * 45/2 = 7.5
            // degrees, always to the same side and independent of the resolution.
            int n = 6;
            Dictionary<Vector3i, int> ids;
            DMesh3 m = SymmetricCube(n, out ids);
            Assert.True(m.IsClosed(), "premise: closed cube");
            Assert.Equal(6 * n * n + 2, m.VertexCount);
            int s = ids[new Vector3i(3, 3, 6)];
            var vh = new VectorHeatMethod(m);
            Vector2d[] log = vh.ComputeLogMap(s);
            Vector3d edgeMid = vh.Triangulation.ToWorld(s, log[ids[new Vector3i(6, 3, 6)]]);
            Assert.True(Math.Abs(AngleXY(new Vector3d(1, 0, 0), edgeMid)) < 0.5, "premise: direction to the middle of the top edge " + edgeMid);
            var text = new List<string>();
            double max = 0;
            foreach (int x in new[] { 0, n })
                foreach (int y in new[] { 0, n }) {
                    Vector3d w = vh.Triangulation.ToWorld(s, log[ids[new Vector3i(x, y, n)]]);
                    double angle = AngleXY(new Vector3d(x - 3, y - 3, 0), w);
                    Assert.True(w.Length > 3 && w.Length < 5.5, "premise: length to the corner " + w.Length);
                    max = Math.Max(max, Math.Abs(angle));
                    text.Add(angle.ToString("F2"));
                }
            Assert.True(max < 2, "directions to the four top corners are off by " + string.Join(", ", text) + " degrees (right: 0 by symmetry)");
        }

        [Fact]
        public void ComputeLogMap_BoundarySource_LeavesOutTheDirichletHalfOfTheHeat()
        {
            // Promise (heat_distance): "on meshes with a boundary the mean of the Neumann and Dirichlet heat"; class comment:
            // less accurate only "within a few edge lengths of boundary corners". For a source ON the boundary the code uses the
            // Neumann heat alone (MeshGeodesicDistance takes the mean there too, with the source left free). Flat 20 x 20 grid,
            // source (0,10): the exact log map is the offset. At interior vertices at least 4 edges from the source and from
            // all corners the direction is off by up to 14.4 degrees (with the mean: 5.8 degrees, hand calculation in Python).
            int n = 20;
            int[,] ids;
            DMesh3 m = FlatGrid(n, n, true, out ids);
            int s = ids[0, n / 2];
            Assert.True(m.IsBoundaryVertex(s), "premise: boundary source");
            var vh = new VectorHeatMethod(m);
            Vector2d[] log = vh.ComputeLogMap(s);
            Vector3d ahead = vh.Triangulation.ToWorld(s, log[ids[n / 2, n / 2]]);
            Assert.True(ahead.Distance(new Vector3d(n / 2, 0, 0)) < 1, "premise: the vertex straight ahead " + ahead);
            double max = 0; string where = "";
            for (int i = 1; i < n; ++i)
                for (int j = 1; j < n; ++j) {
                    var d = new Vector3d(i, j - n / 2, 0);
                    double cx = Math.Min(i, n - i), cy = Math.Min(j, n - j);
                    if (d.Length < 4 || Math.Sqrt(cx * cx + cy * cy) < 4) continue;
                    Vector3d w = vh.Triangulation.ToWorld(s, log[ids[i, j]]);
                    double angle = Math.Abs(AngleXY(d, w));
                    if (!(angle <= max)) { max = angle; where = "offset " + d + ", log map " + w; }
                }
            Assert.True(max < 9, "the direction is off by " + max.ToString("F1") + " degrees at " + where);
        }
    }
}
