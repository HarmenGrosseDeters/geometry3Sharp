using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_VectorHeatMethod_ATests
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

        // Promise (class comment): the gradient of r^2 / 2 "measured against the transported reference vector of the
        // source (vector heat) gives the angle at the source"; a bias "by some 20 degrees ... independently of the
        // resolution" is what this construction is said to avoid.
        // Cube [0,8]^3, source: the centre (4,4,8) of the top side. The geodesic to a corner of the top side is the
        // diagonal of that side, so by symmetry the log map direction is (+-1,+-1,0). Lines 446-454 rotate the
        // gradient of each triangle by the unscaled offset from ONE edge of the corner into the vertex' scaled angles
        // (scale 4/3 at a cube corner), which turns the direction by up to 15 degrees, at every resolution.
        [Fact]
        public void LogMap_DirectionTurnedAtVertexWithAngleDefect()
        {
            Func<int, int, int, int> at;
            DMesh3 m = Cube(8, out at);
            Assert.True(m.CheckValidity() && m.IsClosed() && m.VertexCount == 6 * 64 + 2, "premise: closed cube");
            int s = at(4, 4, 8);
            var vh = new VectorHeatMethod(m);
            Vector2d[] log = vh.ComputeLogMap(s);
            Vector3d ps = m.GetVertex(s);
            Func<int, int, double> error = (x, y) => {
                int v = at(x, y, 8);
                return AngleDeg(vh.Triangulation.ToWorld(s, log[v]), m.GetVertex(v) - ps);
            };
            // premise: right on the same diagonals one vertex before the corners
            foreach (int x in new[] { 1, 7 })
                foreach (int y in new[] { 1, 7 })
                    Assert.True(error(x, y) < 1, "premise: (" + x + "," + y + ",8) off by " + error(x, y) + " degrees");
            double e00 = error(0, 0), e80 = error(8, 0), e08 = error(0, 8), e88 = error(8, 8);
            Assert.True(Math.Max(Math.Max(e00, e80), Math.Max(e08, e88)) < 4,
                "log map directions to the corners of the top side are off by " + e00 + ", " + e80 + ", " + e08 + ", " + e88 + " degrees, expected 0");
        }

        // Promise (ComputeLogMap): "its length is the geodesic distance".
        // Closed polyhedron with 5 vertices, source v2 = (2,4,0), target v4 = (3,2,2). The two mesh edges v2-v1-v4 are
        // sqrt(2) + sqrt(3) = 3.146 long, so the geodesic distance is at most 3.146. The Delaunay flip of the edge v0-v3
        // makes an intrinsic edge v2-v4 of length 5.754 round the other side; lines 470-494 overwrite the log map (the
        // heat distance is 3.37) with this edge, as if an intrinsic edge were the shortest geodesic.
        [Fact]
        public void LogMap_NeighbourByLongIntrinsicEdge_LengthAboveEdgePath()
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(5, 6, 4), new Vector3d(2, 3, 1), new Vector3d(2, 4, 0), new Vector3d(5, 1, 0), new Vector3d(3, 2, 2) })
                m.AppendVertex(p);
            int[] t = { 0, 2, 1, 0, 1, 4, 0, 3, 2, 0, 4, 3, 1, 2, 3, 1, 3, 4 };
            for (int k = 0; k < t.Length; k += 3) Assert.True(m.AppendTriangle(t[k], t[k + 1], t[k + 2]) >= 0, "premise: triangle");
            Assert.True(m.CheckValidity() && m.IsClosed(), "premise: closed mesh");
            Assert.True(m.FindEdge(2, 1) >= 0 && m.FindEdge(1, 4) >= 0, "premise: edge path 2-1-4");
            double path = m.GetVertex(2).Distance(m.GetVertex(1)) + m.GetVertex(1).Distance(m.GetVertex(4));
            Assert.True(Math.Abs(path - (Math.Sqrt(2) + Math.Sqrt(3))) < 1e-12, "premise: path length " + path);
            double len = new VectorHeatMethod(m).ComputeLogMap(2)[4].Length;
            // (15 % for the heat method, whose own value here is 7 % above the path)
            Assert.True(len < 1.15 * path, "log map length " + len + ", but the edge path 2-1-4 is only " + path + " long");
        }

        // Promise (class comment): "Heat decays by about a factor 2.6 per edge length; beyond ~600 edge lengths from a
        // source it would underflow, and then the diffusion time is increased automatically"; NaN only "for vertices
        // without a source in their connected component".
        // Flat strip of 500 unit squares: the heat at the far end is about 1e-185, above the limit 1e-250 of
        // indicator_heat, but the lengths (lines 392, 462) are square roots of sums of squares: 1e-370 = 0. So transport
        // gives NaN and the log map gives (0,0), "at the source", from about 435 edge lengths on. Right: the
        // transported vector has length 1, and the log map is about 500 long.
        [Fact]
        public void FarVertices_SquareOfHeatUnderflows_TransportNaN_LogMapZero()
        {
            DMesh3 m = Strip(500, 1);
            int far = 500 * 2;
            Assert.True(m.GetVertex(far).Distance(new Vector3d(500, 0, 0)) == 0, "premise: far vertex");
            var vh = new VectorHeatMethod(m);
            double[] ext = vh.ExtendScalar(new[] { new KeyValuePair<int, double>(0, 7) });
            Assert.True(Math.Abs(ext[far] - 7) < 1e-6, "premise: extended scalar " + ext[far]);
            Vector2d t = vh.TransportVector(0, new Vector2d(1, 0))[far];
            Vector2d l = vh.ComputeLogMap(0)[far];
            Assert.True(Math.Abs(t.Length - 1) < 1e-6 && Math.Abs(l.Length - 500) < 25,
                "500 edges from the source: transported unit vector " + t + " (expected length 1), log map " + l + " (expected length 500)");
        }

        // Promise (class comment): results are "NaN for vertices without a source in their connected component (and for
        // vertices without triangles)", so not for a vertex that has a source. Parallel transport is linear and keeps
        // lengths: the zero vector goes to the zero vector. Line 393 returns NaN.
        [Fact]
        public void Transport_ZeroVector_GivesNaN()
        {
            DMesh3 m = Strip(4, 4);
            Vector2d[] one = new VectorHeatMethod(m).TransportVector(12, new Vector2d(1, 0));
            Vector2d[] res = new VectorHeatMethod(m).TransportVector(12, Vector2d.Zero);
            foreach (int v in m.VertexIndices()) {
                Assert.True(Math.Abs(one[v].Length - 1) < 1e-6, "premise: unit vector at " + v + ": " + one[v]);
                Assert.True(res[v].Length < 1e-12, "zero vector transported to vertex " + v + ": " + res[v] + ", expected (0,0)");
            }
        }

        // Promise (ExtendScalar): "each vertex gets the value of the geodesically nearest source". The same source
        // given twice with the same value 5: every source has the value 5, so the answer is 5 everywhere. The
        // values are added (line 356) but the indicator is set to 1 (line 314): 10. The same in TransportVectors.
        [Fact]
        public void SameSourceTwice_ValuesAreSummed()
        {
            DMesh3 m = Strip(4, 4);
            var once = new[] { new KeyValuePair<int, double>(12, 5) };
            var twice = new[] { new KeyValuePair<int, double>(12, 5), new KeyValuePair<int, double>(12, 5) };
            double f1 = new VectorHeatMethod(m).ExtendScalar(once)[0], f2 = new VectorHeatMethod(m).ExtendScalar(twice)[0];
            Assert.True(Math.Abs(f1 - 5) < 1e-9, "premise: one source gives " + f1);
            var v = new KeyValuePair<int, Vector2d>(12, new Vector2d(1, 0));
            double t2 = new VectorHeatMethod(m).TransportVectors(new[] { v, v })[0].Length;
            Assert.True(Math.Abs(f2 - 5) < 1e-6 && Math.Abs(t2 - 1) < 1e-6,
                "source given twice: value " + f2 + " (expected 5), length of the transported unit vector " + t2 + " (expected 1)");
        }
    }
}
