using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests that need members the base library may not have: the internal MeshTrimLoop.extend_to_single_trim_loop and the
    /// MeshFacesFromLoop constructor with a seed point (separate from MeshTrimLoopCurveTests and PartialEditRollbackTests, so
    /// that those compile on it and fail there).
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
        public void CutCheck_RejectsTwoDisjointPolarCapsOnOneSphere()
        {
            // N2: Selection of two disjoint polar caps on one sphere has 2 frontier cycles and 1 connected
            // kept equatorial belt. Only the single-cycle walk rejects it.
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
            Assert.False(trim.extend_to_single_trim_loop(twoCaps, out _, out _));
        }

        [Fact]
        public void CutCheck_AcceptsTorusDiscPatch()
        {
            // O2: a disc patch on a mesh of genus > 0 has one simple loop.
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
            Assert.True(trim.extend_to_single_trim_loop(discSel, out int[] loopV, out int[] loopE));
            Assert.True(loopV.Length >= 3);
            Assert.Equal(loopV.Length, loopE.Length);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FacesFromLoop_SeedPointNextToTheCurve_GivesItsSide(bool reversed)
        {
            DMesh3 m = MeshTrimLoopCurveTests.Grid(12);
            var spatial = new DMeshAABBTree3(m, true);
            DCurve3 curve = MeshTrimLoopCurveTests.Square(0, 20, 6.1, 5.9, 3);
            if (reversed)
                curve = new DCurve3(curve.Vertices.Reverse(), true);
            int center = spatial.FindNearestTriangle(new Vector3d(6.2, 6.1, 0)), corner = spatial.FindNearestTriangle(new Vector3d(0.6, 0.3, 0));
            int onPath = 0;
            // along all four sides and around the corners, 0.02 from the curve
            for (double t = -3.02; t <= 3.021; t += 0.151) {
                foreach (double d in new[] { 2.98, 3.02 }) {
                    foreach (var q in new[] { new Vector2d(t, d), new Vector2d(t, -d), new Vector2d(d, t), new Vector2d(-d, t) }) {
                        bool inside = Math.Max(Math.Abs(q.x), Math.Abs(q.y)) < 3;
                        var f = new MeshFacesFromLoop(m, curve, spatial, new Vector3d(6.1 + q.x, 5.9 + q.y, 0));
                        var found = new HashSet<int>(f.InteriorTriangles);
                        if (f.PathTriangles.Contains(spatial.FindNearestTriangle(new Vector3d(6.1 + q.x, 5.9 + q.y, 0))))
                            onPath++;
                        Assert.True(found.Contains(center) == inside && found.Contains(corner) != inside, $"seed {q}: center {found.Contains(center)}, corner {found.Contains(corner)}");
                    }
                }
            }
            Assert.True(onPath > 100, "seeds on the path: " + onPath);
        }

        [Fact]
        public void FacesFromLoop_SeedPointAroundASharpCorner_GivesItsSide()
        {
            // a corner of 20 degrees: near its tip, a point outside can lie on the inner side of either segment's line
            DMesh3 m = MeshTrimLoopCurveTests.Grid(12);
            var spatial = new DMeshAABBTree3(m, true);
            double h = 7 * Math.Tan(10 * Math.PI / 180);
            int corner = spatial.FindNearestTriangle(new Vector3d(0.6, 0.3, 0));
            // several tips: which of the two segments is the nearest one there is a matter of rounding
            for (int k = 0; k < 12; ++k) {
                var tip = new Vector3d(2.4 + 0.013 * k, 6.3 - 0.017 * k, 0);
                var corners = new[] { tip, tip + new Vector3d(7, -h, 0), tip + new Vector3d(7, h, 0) };
                var curve = new DCurve3(Enumerable.Range(k, 3).Select(i => corners[i % 3]), true);
                int inner = spatial.FindNearestTriangle(tip + new Vector3d(5.5, 0.1, 0));
                for (int deg = 5; deg < 360; deg += 10) {
                    double a = deg * Math.PI / 180;
                    bool inside = deg < 10 || deg > 350;
                    var found = new HashSet<int>(new MeshFacesFromLoop(m, curve, spatial, tip + 0.05 * new Vector3d(Math.Cos(a), Math.Sin(a), 0)).InteriorTriangles);
                    Assert.True(found.Contains(inner) == inside && found.Contains(corner) != inside, $"tip {tip}, {deg} degrees: inner {found.Contains(inner)}, mesh corner {found.Contains(corner)}");
                }
            }
        }

        [Fact]
        public void FacesFromLoop_CurveAroundTheBox_SeedOnEachSide()
        {
            // the surface normals along the curve point in all four directions
            DMesh3 m = MeshTrimLoopCurveTests.Box(17);
            var spatial = new DMeshAABBTree3(m, true);
            var curve = new DCurve3(new[] { new Vector3d(1, 0.07, 1), new Vector3d(1, 0.07, -1), new Vector3d(-1, 0.07, -1), new Vector3d(-1, 0.07, 1) }, true);
            int top = spatial.FindNearestTriangle(new Vector3d(0.1, 1, 0.2)), bottom = spatial.FindNearestTriangle(new Vector3d(0.1, -1, 0.2));
            foreach (var side in new[] { new Vector3d(1, 0, 0.21), new Vector3d(0.21, 0, 1), new Vector3d(-1, 0, 0.21), new Vector3d(0.21, 0, -1) }) {
                foreach (double y in new[] { 0.05, 0.09 }) {
                    var found = new HashSet<int>(new MeshFacesFromLoop(m, curve, spatial, side + new Vector3d(0, y, 0)).InteriorTriangles);
                    Assert.True(found.Contains(top) == y > 0.07 && found.Contains(bottom) == y < 0.07, $"seed {side}, y {y}: top {found.Contains(top)}, bottom {found.Contains(bottom)}");
                }
            }
        }

        [Fact]
        public void FacesFromLoop_CurveAroundABoxCorner_SeedOnEachFace()
        {
            // the surface normal turns by 90 degrees along the curve
            DMesh3 m = MeshTrimLoopCurveTests.Box(17);
            var spatial = new DMeshAABBTree3(m, true);
            var pts = new List<Vector3d>();
            Vector3d[] corners = { new Vector3d(1, 0.33, 0.31), new Vector3d(1, 0.32, 1), new Vector3d(0.31, 0.33, 1), new Vector3d(0.32, 1, 1), new Vector3d(0.33, 1, 0.32), new Vector3d(1, 1, 0.33) };
            for (int i = 0; i < corners.Length; ++i)
                for (int s = 0; s < 12; ++s)
                    pts.Add(Vector3d.Lerp(corners[i], corners[(i + 1) % corners.Length], s / 12.0));
            var curve = new DCurve3(pts, true);
            int corner = spatial.FindNearestTriangle(new Vector3d(0.95, 0.97, 1)), opposite = spatial.FindNearestTriangle(new Vector3d(-0.95, -0.97, -1));
            for (int k = 0; k < 3; ++k) {
                Vector3d inside = new Vector3d(1, 0.36, 0.7), outside = new Vector3d(1, 0.29, 0.7);
                for (int j = 0; j < k; ++j) {
                    inside = new Vector3d(inside.z, inside.x, inside.y);
                    outside = new Vector3d(outside.z, outside.x, outside.y);
                }
                var a = new HashSet<int>(new MeshFacesFromLoop(m, curve, spatial, inside).InteriorTriangles);
                Assert.True(a.Contains(corner) && !a.Contains(opposite), "inside " + inside);
                var b = new HashSet<int>(new MeshFacesFromLoop(m, curve, spatial, outside).InteriorTriangles);
                Assert.True(!b.Contains(corner) && b.Contains(opposite), "outside " + outside);
            }
        }

        [Fact]
        public void Trim_IslandAndBowtieLeftByTheCut_AreRemoved()
        {
            // the selection of a cut that leaves an island of two triangles, and touches itself at one vertex
            DMesh3 m = MeshTrimLoopCurveTests.Sphere(16);
            var trim = new MeshTrimLoop(m, MeshTrimLoopCurveTests.Circle(0, 0, 0.8, 0.6, 32), new Vector3d(0, 0, 1));
            MeshFaceSelection cap = new MeshFacesFromLoop(m, trim.TrimLine, new DMeshAABBTree3(m, true), new Vector3d(0, 0, 1)).ToSelection();
            cap.LocalOptimize(true, true);
            int full = cap.Count;
            Assert.True(trim.extend_to_single_trim_loop(cap, out int[] loop, out _));
            Assert.Equal(full, cap.Count);

            int island = new DMeshAABBTree3(m, true).FindNearestTriangle(new Vector3d(0.02, 0.03, 1));
            cap.Deselect(island);
            Assert.True(trim.extend_to_single_trim_loop(cap, out int[] loop2, out _));
            Assert.Equal(full, cap.Count);
            Assert.Equal(loop, loop2);

            // a further triangle that touches the cap only at one vertex: that vertex would have two fans of kept triangles
            int touching = m.VtxTrianglesItr(loop[0]).Where(t => !cap.IsSelected(t)).OrderBy(t => m.TriTrianglesItr(t).Count(n => cap.IsSelected(n)) * 1000000 + t).First();
            Assert.DoesNotContain(m.TriTrianglesItr(touching), t => cap.IsSelected(t));
            cap.Select(touching);
            Assert.True(trim.extend_to_single_trim_loop(cap, out int[] loop3, out int[] edges3));
            Assert.All(m.VtxTrianglesItr(loop[0]), t => Assert.True(cap.IsSelected(t)));
            Assert.Equal(loop3.Length, loop3.Distinct().Count());
            for (int i = 0; i < loop3.Length; ++i)
                Assert.Equal(edges3[i], m.FindEdge(loop3[i], loop3[(i + 1) % loop3.Length]));
        }
    }
}
