using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_IntegrableFrames_A_OpenContractTests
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

        // Class comment: "the mean of sigma kept at 0 (the gauge: a constant spacing would make w small for nothing)"; TargetEdgeLength: "the
        // edge length of the quads (the mean spacing: the mean of log Spacing is 0)". Two spheres that do not touch are two problems without a
        // common edge, each with its own constant: each alone has the mean spacing 1, and so must it have in one mesh.
        // The code keeps only the mean over ALL vertices at 0, as documented for one part; no document speaks about several parts. The solver
        // moves the two constants against each other: measured mean factors 0.695 (radius 1) and 1.438 (radius 4).
        [Fact]
        public void TwoSeparateSpheres_ShiftTheirMeanSpacingAgainstEachOther()
        {
            var small = new DMesh3(); AddSphere(small, 1, Vector3d.Zero);
            var large = new DMesh3(); AddSphere(large, 4, new Vector3d(10, 0, 0));
            var both = new DMesh3(); AddSphere(both, 1, Vector3d.Zero); AddSphere(both, 4, new Vector3d(10, 0, 0));
            Assert.Equal(162, small.VertexCount);
            Assert.Equal(324, both.VertexCount);
            Assert.Equal(640, both.TriangleCount);
            Assert.True(both.IsClosed(), "premise: closed");

            double aloneSmall = MeanSpacing(Solve(small), 0, 162), aloneLarge = MeanSpacing(Solve(large), 0, 162);
            Assert.True(Math.Abs(aloneSmall - 1) < 1e-9 && Math.Abs(aloneLarge - 1) < 1e-9, "premise: alone the means are 1: " + aloneSmall + ", " + aloneLarge);

            IntegrableFrames fr = Solve(both);
            double s = MeanSpacing(fr, 0, 162), l = MeanSpacing(fr, 162, 324);
            Assert.True(Math.Abs(s - 1) < 0.1 && Math.Abs(l - 1) < 0.1,
                "mean spacing factor of each sphere must stay 1 as alone, got " + s + " (radius 1) and " + l + " (radius 4)");
        }
    }
}
