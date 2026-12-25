using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_IntegrableFrames_B_ConfirmedTests
    {
        // a closed ellipsoid with half axes a: the surface of a cube with n x n squares per face, projected (two triangles per square)
        static void AddEllipsoid(DMesh3 m, int n, Vector3d a)
        {
            var ids = new Dictionary<int, int>();
            Func<int[], int> vid = p => {
                int key = (p[0] * 1000 + p[1]) * 1000 + p[2];
                int id;
                if (!ids.TryGetValue(key, out id)) {
                    double x = Math.Tan(Math.PI / 4 * (2.0 * p[0] / n - 1)), y = Math.Tan(Math.PI / 4 * (2.0 * p[1] / n - 1)), z = Math.Tan(Math.PI / 4 * (2.0 * p[2] / n - 1));
                    double l = Math.Sqrt(x * x + y * y + z * z);
                    id = m.AppendVertex(new Vector3d(a.x * x / l, a.y * y / l, a.z * z / l));
                    ids[key] = id;
                }
                return id;
            };
            for (int d = 0; d < 3; ++d)
                for (int side = 0; side < 2; ++side)
                    for (int i = 0; i < n; ++i)
                        for (int j = 0; j < n; ++j) {
                            var q = new int[4];
                            for (int k = 0; k < 4; ++k) {
                                var p = new int[3];
                                p[d] = side * n;
                                p[(d + 1) % 3] = i + (k == 1 || k == 2 ? 1 : 0);
                                p[(d + 2) % 3] = j + (k >= 2 ? 1 : 0);
                                q[k] = vid(p);
                            }
                            if (side == 1) { m.AppendTriangle(q[0], q[1], q[2]); m.AppendTriangle(q[0], q[2], q[3]); }
                            else { m.AppendTriangle(q[0], q[2], q[1]); m.AppendTriangle(q[0], q[3], q[2]); }
                        }
        }

        // a flat square plate in the plane z = 0 with its corner at (x0, 0): n x n squares of side h
        static void AddPlate(DMesh3 m, int n, double h, double x0)
        {
            var id = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) id[i, j] = m.AppendVertex(new Vector3d(x0 + i * h, j * h, 0));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]);
                    m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
                }
        }

        static CrossField FieldOf(DMesh3 m)
        {
            var cf = new CrossField(m);
            Assert.True(cf.Compute() == CrossFieldStatus.Success, "premise: the cross field succeeds: " + cf.Error);
            return cf;
        }

        // Promise (class comment): w sums "the edge vector in the averaged, aligned cross frame of the edge ... a vector of lattice units that is zero
        // where the frames close up", and a lattice of constant spacing exists where the surface is flat. A cylinder is flat (Gauss curvature 0). Here:
        // 12 columns, R = 10, rings 4 apart, mirrored diagonals, so every vertex normal is exactly radial and the field is exactly axis / circumference.
        // By hand, columns 30 degrees apart, target 1: an arc edge is (chord, 0), an axial edge (0, 4), a diagonal (chord, 4) in the averaged frame of the
        // edge (chord direction, axis), so every triangle sums to (0, 0), CurlBefore = 0 and Spacing = 1. The code takes the second axis from the normal
        // of the triangle's FIRST vertex instead of the edge's: where direction 0 is circumferential, a triangle gets
        // 4 (1 - cos 15) = 0.136 or 4 (cos 15 - cos 30) = 0.400.
        [Fact]
        public void Cylinder_HasCurl_AndGetsAnUnevenSpacing_ThoughItsFramesCloseUp()
        {
            const int M = 12, K = 4;
            var m = new DMesh3();
            for (int i = 0; i < M; ++i)
                for (int j = 0; j <= K; ++j) m.AppendVertex(new Vector3d(10 * Math.Cos(2 * Math.PI * i / M), 10 * Math.Sin(2 * Math.PI * i / M), 4.0 * j));
            Func<int, int, int> id = (i, j) => (i % M) * (K + 1) + j;
            for (int i = 0; i < M; ++i)
                for (int j = 0; j < K; ++j) {
                    int a = id(i, j), b = id(i + 1, j), c = id(i + 1, j + 1), d = id(i, j + 1);
                    if (i % 2 == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(b, c, d); m.AppendTriangle(b, d, a); }
                }
            CrossField cf = FieldOf(m);
            Assert.True(cf.SingularFaces.Count == 0, "premise: no singularity");
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                Assert.True((cf.VertexNormal(v) - new Vector3d(p.x / 10, p.y / 10, 0)).Length < 1e-9, "premise: radial normal at " + v);
                double z = Math.Abs(cf.VertexDirection(v, 0).z);
                Assert.True(z < 1e-6 || z > 1 - 1e-6, "premise: the cross follows the axis at " + v + ": " + z);
            }
            var fr = new IntegrableFrames(m, cf) { TargetEdgeLength = 1, UseRotation = false };
            Assert.True(fr.Compute() == IntegrableFramesStatus.Success, "premise: " + fr.Error);
            Assert.True(fr.TrianglesUsed == 2 * M * K, "premise: all triangles used");
            Assert.True(fr.CurlBefore < 0.5, "the frames of a cylinder close up, CurlBefore must be 0, it is " + fr.CurlBefore + " (spacing " + fr.MinSpacing + " to " + fr.MaxSpacing + ")");
        }
    }
}
