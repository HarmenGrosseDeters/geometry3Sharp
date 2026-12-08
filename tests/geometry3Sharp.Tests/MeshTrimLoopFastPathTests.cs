using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// White-box tests for internal MeshTrimLoop.try_verify_single_trim_loop_readonly (kept separate from
    /// PartialEditRollbackTests so public-API rollback tests compile and fail cleanly on origin/master).
    /// </summary>
    public class MeshTrimLoopFastPathTests
    {
        static DMesh3 BuildTorus(double R, double r, int nu, int nv)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < nu; ++i) {
                double u = i * MathUtil.TwoPI / nu;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < nv; ++j) {
                    double v = j * MathUtil.TwoPI / nv;
                    double cv = Math.Cos(v), sv = Math.Sin(v);
                    double rad = R + r * cv;
                    mesh.AppendVertex(new Vector3d(rad * cu, r * sv, rad * su));
                }
            }
            for (int i = 0; i < nu; ++i) {
                int i1 = (i + 1) % nu;
                for (int j = 0; j < nv; ++j) {
                    int j1 = (j + 1) % nv;
                    int a = i * nv + j;
                    int b = i1 * nv + j;
                    int c = i1 * nv + j1;
                    int d = i * nv + j1;
                    mesh.AppendTriangle(a, c, b);
                    mesh.AppendTriangle(a, d, c);
                }
            }
            return mesh;
        }

        [Fact]
        public void ReadOnlyFastPath_RejectsTwoDisjointPolarCapsOnOneSphere()
        {
            // N2: Selection of two disjoint polar caps on one sphere has 2 frontier cycles and 1 connected
            // kept equatorial belt (visitedCount == keptCount is true). Only the single-cycle walk rejects it.
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 10 }.Generate().MakeDMesh();
            var twoCaps = new MeshFaceSelection(sphere);
            foreach (int tid in sphere.TriangleIndices()) {
                double cy = sphere.GetTriCentroid(tid).y;
                if (cy > 0.7 || cy < -0.7)
                    twoCaps.Select(tid);
            }
            Assert.True(twoCaps.Count > 0 && twoCaps.Count < sphere.TriangleCount);

            var pts = new List<Vector3d>(16);
            double ring = Math.Sqrt(0.51);
            for (int k = 0; k < 16; ++k) {
                double a = k * MathUtil.TwoPI / 16;
                pts.Add(new Vector3d(ring * Math.Cos(a), 0.7, ring * Math.Sin(a)));
            }
            var trim = new MeshTrimLoop(sphere, new DCurve3(pts, true), new Vector3d(0, 1, 0));
            Assert.False(trim.try_verify_single_trim_loop_readonly(twoCaps, out _, out _));
        }

        [Fact]
        public void ReadOnlyFastPath_AcceptsTorusDiscPatch()
        {
            // O2: Confirms the genus > 0 disc patch takes the read-only fast path without copying the mesh.
            DMesh3 torus = BuildTorus(2.0, 0.7, 48, 32);
            var discPts = new List<Vector3d>(32);
            for (int k = 0; k < 32; ++k) {
                double a = k * MathUtil.TwoPI / 32;
                double u = 0.25 * Math.Cos(a);
                double v = 0.7 * Math.Sin(a);
                double rad = 2.0 + 0.7 * Math.Cos(v);
                discPts.Add(new Vector3d(rad * Math.Cos(u), 0.7 * Math.Sin(v), rad * Math.Sin(u)));
            }
            var discCurve = new DCurve3(discPts, true);
            var spatial = new DMeshAABBTree3(new DMesh3(torus, false, MeshComponents.None));
            spatial.Build();
            int seedTri = spatial.FindNearestTriangle(new Vector3d(2.7, 0.0, 0.0));

            MeshFaceSelection discSel = new MeshFacesFromLoop(torus, discCurve, spatial, seedTri).ToSelection();
            discSel.LocalOptimize(true, true);

            var trim = new MeshTrimLoop(torus, discCurve, seedTri, spatial);
            Assert.True(trim.try_verify_single_trim_loop_readonly(discSel, out int[] loopV, out int[] loopE));
            Assert.True(loopV.Length >= 3);
            Assert.Equal(loopV.Length, loopE.Length);
        }
    }
}
