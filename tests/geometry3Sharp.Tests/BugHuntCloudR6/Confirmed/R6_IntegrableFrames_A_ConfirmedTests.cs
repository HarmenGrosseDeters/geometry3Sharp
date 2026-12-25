using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_IntegrableFrames_A_ConfirmedTests
    {
        // An open cylinder about the z axis, 12 columns, 4 rows; the diagonals alternate, so every vertex normal is exactly radial.
        // Ids run up the columns: the neighbour with the lowest id is usually the one around the circumference, so direction 0 of the
        // field (the one in (-45, 45] degrees from the edge to that neighbour) is the tangent of the circle at most vertices.
        static DMesh3 OpenCylinder(int cols, int rows, double radius, double rowHeight)
        {
            var m = new DMesh3();
            for (int i = 0; i < cols; ++i)
                for (int j = 0; j <= rows; ++j) {
                    double a = 2 * Math.PI * i / cols;
                    m.AppendVertex(new Vector3d(radius * Math.Cos(a), radius * Math.Sin(a), rowHeight * j));
                }
            for (int i = 0; i < cols; ++i)
                for (int j = 0; j < rows; ++j) {
                    int i1 = (i + 1) % cols, h = rows + 1;
                    int a = i * h + j, b = i1 * h + j, c = i1 * h + j + 1, d = i * h + j + 1;
                    if (i % 2 == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            return m;
        }

        // Class comment: "a vector of lattice units that is zero where the frames close up", "w is the sum over its three edges of the edge
        // vector in the averaged, aligned cross frame of the edge", "a lattice of constant spacing exists" where the surface is flat
        // (docs/design/QUAD_REMESHING.md 4.5: where the Gauss curvature is 0). A cylinder has Gauss curvature 0 and the field is
        // (tangent, axis) everywhere. Hand calculation, in the averaged frame (tangent, axis) of each edge: a triangle spans one column, so
        // its edges have the tangent coordinates +c, -c, 0 (c the chord) and the axis coordinates are differences of z, which sum to 0:
        // w = 0 in every triangle, CurlBefore = 0.
        // The code takes as the second axis (normal of the FIRST vertex) x (averaged direction). With direction 0 along the circle that is
        // cos(angle from the first vertex to the edge's middle) times the axis: |w| = 2.5/5 (cos 15 - cos 30) = 0.04995 or
        // 2.5/5 (1 - cos 15) = 0.01704 instead of 0; summed: 20 x 0.04995 + 64 x 0.01704 = 2.089.
        [Fact]
        public void CylinderWithoutGaussCurvature_ReportsACurl()
        {
            const double R = 10, H = 2.5, S = 5;
            DMesh3 m = OpenCylinder(12, 4, R, H);
            Assert.Equal(60, m.VertexCount);
            Assert.Equal(96, m.TriangleCount);
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            Assert.True(cf.SingularFaces.Count == 0, "premise: no singular face, got " + cf.SingularFaces.Count);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v), radial = new Vector3d(p.x / R, p.y / R, 0);
                Assert.True((cf.VertexNormal(v) - radial).Length < 1e-9, "premise: radial normal at " + v);
                double z = Math.Abs(cf.VertexDirection(v, 0).z);
                Assert.True(z < 1e-6 || z > 1 - 1e-6, "premise: the field is along the circle or the axis at " + v + ", |z| = " + z);
            }

            var fr = new IntegrableFrames(m, cf) { TargetEdgeLength = S, UseRotation = false };
            Assert.Equal(IntegrableFramesStatus.Success, fr.Compute());
            Assert.True(fr.TrianglesUsed == 96, "premise: all triangles used, got " + fr.TrianglesUsed);
            Assert.True(fr.CurlBefore < 0.01, "the uniform lattice closes up on a cylinder: CurlBefore must be 0, got " + fr.CurlBefore
                + " (CurlAfter " + fr.CurlAfter + ", spacing " + fr.MinSpacing + " .. " + fr.MaxSpacing + " instead of 1)");
        }

        static void AddSphere(DMesh3 m, double radius, Vector3d center)
        {
            // an icosahedron split twice (162 vertices, 320 triangles), on the sphere
            double t = (1 + Math.Sqrt(5)) / 2;
            var P = new List<Vector3d> {
                new Vector3d(-1, t, 0), new Vector3d(1, t, 0), new Vector3d(-1, -t, 0), new Vector3d(1, -t, 0),
                new Vector3d(0, -1, t), new Vector3d(0, 1, t), new Vector3d(0, -1, -t), new Vector3d(0, 1, -t),
                new Vector3d(t, 0, -1), new Vector3d(t, 0, 1), new Vector3d(-t, 0, -1), new Vector3d(-t, 0, 1) };
            for (int i = 0; i < P.Count; ++i) P[i] = P[i] / P[i].Length;
            var T = new List<int[]>();
            int[] f = { 0,11,5, 0,5,1, 0,1,7, 0,7,10, 0,10,11, 1,5,9, 5,11,4, 11,10,2, 10,7,6, 7,1,8,
                        3,9,4, 3,4,2, 3,2,6, 3,6,8, 3,8,9, 4,9,5, 2,4,11, 6,2,10, 8,6,7, 9,8,1 };
            for (int i = 0; i < f.Length; i += 3) T.Add(new[] { f[i], f[i + 1], f[i + 2] });
            for (int level = 0; level < 2; ++level) {
                var mid = new Dictionary<long, int>();
                Func<int, int, int> middle = (a, b) => {
                    long key = (long)Math.Min(a, b) * 100000 + Math.Max(a, b);
                    int id;
                    if (!mid.TryGetValue(key, out id)) {
                        Vector3d p = P[a] + P[b];
                        id = P.Count; P.Add(p / p.Length); mid[key] = id;
                    }
                    return id;
                };
                var next = new List<int[]>();
                foreach (int[] q in T) {
                    int x = middle(q[0], q[1]), y = middle(q[1], q[2]), z = middle(q[2], q[0]);
                    next.Add(new[] { q[0], x, z }); next.Add(new[] { q[1], y, x }); next.Add(new[] { q[2], z, y }); next.Add(new[] { x, y, z });
                }
                T = next;
            }
            int first = m.MaxVertexID;
            foreach (Vector3d p in P) m.AppendVertex(center + radius * p);
            foreach (int[] q in T) m.AppendTriangle(first + q[0], first + q[1], first + q[2]);
        }

        // the geometric mean of the spacing factors of the vertices [from, to)
        static double MeanSpacing(IntegrableFrames fr, int from, int to)
        {
            double sum = 0;
            for (int v = from; v < to; ++v) sum += Math.Log(fr.Spacing[v]);
            return Math.Exp(sum / (to - from));
        }

        static IntegrableFrames Solve(DMesh3 m)
        {
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var fr = new IntegrableFrames(m, cf) { TargetEdgeLength = 1, UseRotation = false };
            Assert.Equal(IntegrableFramesStatus.Success, fr.Compute());
            return fr;
        }
    }
}
