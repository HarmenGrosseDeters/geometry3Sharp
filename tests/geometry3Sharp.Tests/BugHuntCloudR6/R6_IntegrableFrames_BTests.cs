using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_IntegrableFrames_BTests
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

        // Promise (class comment): "Damped Gauss-Newton on the sum of |w|^2 ... (Levenberg: the fixed point is the minimum whatever Damping is), the mean
        // of sigma kept at 0". On a closed mesh the cost is only sum |w|^2 with w proportional to 1 / TargetEdgeLength, so the minimizer (Spacing) and
        // CurlAfter / CurlBefore do not depend on TargetEdgeLength at all. Without a boundary term the step is H^-1 rhs minus its plain mean. As J 1 = -w,
        // H^-1 rhs = 1 - Damping H^-1 1, so the step left after the mean is removed is proportional to Damping: it vanishes when J^T J is large against
        // Damping (a fine target). (The open-mesh path projects with H^-1 1 and has the full length.)
        [Fact]
        public void ClosedMesh_FineTargetEdge_GaussNewtonStepVanishes_CurlIsNotReduced()
        {
            var m = new DMesh3();
            AddEllipsoid(m, 6, new Vector3d(10, 13, 8));
            Assert.True(m.IsClosed(), "premise: closed");
            CrossField cf = FieldOf(m);
            var coarse = new IntegrableFrames(m, cf) { TargetEdgeLength = 2, UseRotation = false, StopTolerance = 0 };
            var fine = new IntegrableFrames(m, cf) { TargetEdgeLength = 2.0 / 32, UseRotation = false, StopTolerance = 0 };
            Assert.True(coarse.Compute() == IntegrableFramesStatus.Success, "premise: coarse " + coarse.Error);
            Assert.True(fine.Compute() == IntegrableFramesStatus.Success, "premise: fine " + fine.Error);
            Assert.True(coarse.TrianglesUsed == fine.TrianglesUsed, "premise: the same triangles");
            Assert.True(Math.Abs(fine.CurlBefore / coarse.CurlBefore - 32) < 1e-6, "premise: the curl scales with 1 / TargetEdgeLength: " + fine.CurlBefore / coarse.CurlBefore);
            double rc = coarse.CurlAfter / coarse.CurlBefore, rf = fine.CurlAfter / fine.CurlBefore;
            Assert.True(rc < 0.9, "premise: the size field lowers the curl of this shape, ratio " + rc);
            Assert.True(rf <= rc + 0.03, "CurlAfter / CurlBefore must not depend on TargetEdgeLength: " + rc + " at 2, but " + rf + " at 2 / 32 after " + fine.StepsTaken + " steps");
        }

        // Promise (class comment): the mean of sigma is kept at 0 as "the gauge: a constant spacing would make w small for nothing"; TargetEdgeLength is "the
        // mean spacing". The constant is free per connected part, but only the mean over all parts is held: a curved part grows and a part
        // without curl pays for it. A flat plate has w = 0 at spacing 1 (its lattice exists), alone it stays at exactly 1, and nothing connects it to
        // the ellipsoid, so its spacing beside the ellipsoid must be 1 too.
        [Fact]
        public void TwoParts_FlatPlateBesideACurvedPart_LosesItsSpacing()
        {
            var alone = new DMesh3();
            AddPlate(alone, 8, 2.5, 40);
            var fa = new IntegrableFrames(alone, FieldOf(alone)) { TargetEdgeLength = 2, UseRotation = false };
            Assert.True(fa.Compute() == IntegrableFramesStatus.Success, "premise: plate alone " + fa.Error);
            Assert.True(fa.CurlBefore < 1e-6 && Math.Abs(fa.MinSpacing - 1) < 1e-6 && Math.Abs(fa.MaxSpacing - 1) < 1e-6, "premise: the plate alone has no curl and spacing 1: " + fa.CurlBefore + ", " + fa.MinSpacing + " to " + fa.MaxSpacing);

            var m = new DMesh3();
            AddEllipsoid(m, 6, new Vector3d(10, 13, 8));
            int first = m.MaxVertexID;
            AddPlate(m, 8, 2.5, 40);
            CrossField cf = FieldOf(m);
            Assert.True(cf.Components == 2, "premise: two connected parts, " + cf.Components);
            var fr = new IntegrableFrames(m, cf) { TargetEdgeLength = 2, UseRotation = false };
            Assert.True(fr.Compute() == IntegrableFramesStatus.Success, "premise: " + fr.Error);
            double min = double.MaxValue, max = 0;
            for (int v = first; v < m.MaxVertexID; ++v) { min = Math.Min(min, fr.Spacing[v]); max = Math.Max(max, fr.Spacing[v]); }
            Assert.True(min > 0.95 && max < 1.05, "the spacing of the flat plate must stay 1, it is " + min + " to " + max);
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
