using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshSlicerAndOverhangTests
    {
        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            Vector3d c = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            return new TrivialBox3Generator {
                Box = new Box3d(c, ext),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeHollowBox(Vector3d outerMin, Vector3d outerMax, Vector3d innerMin, Vector3d innerMax)
        {
            DMesh3 outer = MakeBox(outerMin, outerMax);
            DMesh3 inner = MakeBox(innerMin, innerMax);
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        static DMesh3 MakeOctahedron(double radius)
        {
            var m = new DMesh3();
            int px = m.AppendVertex(new Vector3d(radius, 0, 0));
            int py = m.AppendVertex(new Vector3d(0, radius, 0));
            int nx = m.AppendVertex(new Vector3d(-radius, 0, 0));
            int ny = m.AppendVertex(new Vector3d(0, -radius, 0));
            int pz = m.AppendVertex(new Vector3d(0, 0, radius));
            int nz = m.AppendVertex(new Vector3d(0, 0, -radius));

            // Upper hemisphere (CCW viewed from outside)
            m.AppendTriangle(px, py, pz);
            m.AppendTriangle(py, nx, pz);
            m.AppendTriangle(nx, ny, pz);
            m.AppendTriangle(ny, px, pz);
            // Lower hemisphere
            m.AppendTriangle(py, px, nz);
            m.AppendTriangle(nx, py, nz);
            m.AppendTriangle(ny, nx, nz);
            m.AppendTriangle(px, ny, nz);
            return m;
        }

        static DMesh3 MakeInvertedPyramid(double baseHalfWidth, double apexZ, double topZ)
        {
            var m = new DMesh3();
            int apex = m.AppendVertex(new Vector3d(0, 0, apexZ));
            int a = m.AppendVertex(new Vector3d(-baseHalfWidth, -baseHalfWidth, topZ));
            int b = m.AppendVertex(new Vector3d(baseHalfWidth, -baseHalfWidth, topZ));
            int c = m.AppendVertex(new Vector3d(baseHalfWidth, baseHalfWidth, topZ));
            int d = m.AppendVertex(new Vector3d(-baseHalfWidth, baseHalfWidth, topZ));

            // Outward normals: top cap faces +Z, sides slope down and outward toward apex
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            m.AppendTriangle(apex, b, a);
            m.AppendTriangle(apex, c, b);
            m.AppendTriangle(apex, d, c);
            m.AppendTriangle(apex, a, d);
            return m;
        }

        static DMesh3 MakeTorus(double majorR, double minorR, int majorSegs, int minorSegs)
        {
            var m = new DMesh3();
            int[,] grid = new int[majorSegs, minorSegs];
            for (int i = 0; i < majorSegs; ++i) {
                double u = 2.0 * Math.PI * i / majorSegs;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minorSegs; ++j) {
                    double v = 2.0 * Math.PI * j / minorSegs;
                    double r = majorR + minorR * Math.Cos(v);
                    double z = minorR * Math.Sin(v);
                    grid[i, j] = m.AppendVertex(new Vector3d(r * cu, r * su, z));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int i1 = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int j1 = (j + 1) % minorSegs;
                    int a = grid[i, j];
                    int b = grid[i1, j];
                    int c = grid[i1, j1];
                    int d = grid[i, j1];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        static void AssertValidClosedLayer(SliceLayer2d layer)
        {
            Assert.Empty(layer.OpenChains);
            foreach (GeneralPolygon2d gp in layer.Polygons) {
                Assert.True(gp.Outer.VertexCount >= 3);
                Assert.True(gp.Outer.SignedArea > 0.0 || !MathUtil.IsFinite(gp.Outer.SignedArea),
                    $"Outer ring must be CCW, got SignedArea={gp.Outer.SignedArea}");
                foreach (Vector2d v in gp.Outer.Vertices)
                    Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y));
                foreach (Polygon2d hole in gp.Holes) {
                    Assert.True(hole.VertexCount >= 3);
                    Assert.True(hole.SignedArea < 0.0 || !MathUtil.IsFinite(hole.SignedArea),
                        $"Hole ring must be CW, got SignedArea={hole.SignedArea}");
                    foreach (Vector2d v in hole.Vertices)
                        Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y));
                }
            }
        }

        static void AssertLayersBitIdentical(List<SliceLayer2d> a, List<SliceLayer2d> b, double coordScale = 1.0, double areaScale = 1.0)
        {
            Assert.Equal(a.Count, b.Count);
            for (int l = 0; l < a.Count; ++l) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[l].Height * coordScale), BitConverter.DoubleToInt64Bits(b[l].Height));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[l].Area * areaScale), BitConverter.DoubleToInt64Bits(b[l].Area));
                Assert.Equal(a[l].SegmentCount, b[l].SegmentCount);
                Assert.Equal(a[l].OpenChains.Count, b[l].OpenChains.Count);
                Assert.Equal(a[l].Polygons.Count, b[l].Polygons.Count);
                for (int p = 0; p < a[l].Polygons.Count; ++p) {
                    AssertPolygonBitIdentical(a[l].Polygons[p].Outer, b[l].Polygons[p].Outer, coordScale);
                    Assert.Equal(a[l].Polygons[p].Holes.Count, b[l].Polygons[p].Holes.Count);
                    for (int h = 0; h < a[l].Polygons[p].Holes.Count; ++h)
                        AssertPolygonBitIdentical(a[l].Polygons[p].Holes[h], b[l].Polygons[p].Holes[h], coordScale);
                }
            }
        }

        static void AssertPolygonBitIdentical(Polygon2d a, Polygon2d b, double scale)
        {
            Assert.Equal(a.VertexCount, b.VertexCount);
            for (int i = 0; i < a.VertexCount; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].x * scale), BitConverter.DoubleToInt64Bits(b[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].y * scale), BitConverter.DoubleToInt64Bits(b[i].y));
            }
        }

        static double RiemannVolume(DMesh3 mesh, int slices, out double step)
        {
            var slicer = new MeshSlicer(mesh) { SliceCount = slices };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(slices, slicer.Layers.Count);
            AxisAlignedBox3d b = mesh.CachedBounds;
            step = (b.Max.z - b.Min.z) / slices;
            double sum = 0.0;
            foreach (SliceLayer2d layer in slicer.Layers) {
                AssertValidClosedLayer(layer);
                sum += layer.Area * step;
            }
            return sum;
        }

        static DMesh3 MakeScaleCopy(DMesh3 mesh, double scale)
        {
            var copy = new DMesh3(mesh);
            foreach (int vid in copy.VertexIndices()) {
                Vector3d p = copy.GetVertex(vid);
                copy.SetVertex(vid, new Vector3d(p.x * scale, p.y * scale, p.z * scale));
            }
            return copy;
        }

        static double Pow2(int e) => BitConverter.Int64BitsToDouble((long)(e + 1023) << 52);

        // ---- MeshSlicer tests ----

        [Fact]
        public void MeshSlicer_RiemannVolume_ConvergesAtSecondOrder_SphereAndTorus()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.5, EdgeVertices = 16 }.Generate().MakeDMesh();
            double exactSphere = MeshMeasurements.VolumeArea(sphere, sphere.TriangleIndices(), sphere.GetVertex).x;
            double e20 = Math.Abs(RiemannVolume(sphere, 20, out _) - exactSphere);
            double e40 = Math.Abs(RiemannVolume(sphere, 40, out _) - exactSphere);
            double e80 = Math.Abs(RiemannVolume(sphere, 80, out _) - exactSphere);
            Assert.True(e40 < e20 * 0.40, $"Sphere 20->40 error ratio too large: {e40 / e20}");
            Assert.True(e80 < e20 * 0.10, $"Sphere 20->80 error ratio (expected ~1/16): {e80 / e20}");
            Assert.True(e80 / exactSphere < 1e-3, $"Sphere 80-slice relative error: {e80 / exactSphere}");

            DMesh3 torus = MakeTorus(2.0, 0.7, 36, 20);
            double exactTorus = MeshMeasurements.VolumeArea(torus, torus.TriangleIndices(), torus.GetVertex).x;
            double t20 = Math.Abs(RiemannVolume(torus, 20, out _) - exactTorus);
            double t40 = Math.Abs(RiemannVolume(torus, 40, out _) - exactTorus);
            double t80 = Math.Abs(RiemannVolume(torus, 80, out _) - exactTorus);
            Assert.True(t40 < t20 * 0.40, $"Torus 20->40 error ratio too large: {t40 / t20}");
            Assert.True(t80 < t20 * 0.10, $"Torus 20->80 error ratio (expected ~1/16): {t80 / t20}");
            Assert.True(t80 / exactTorus < 2e-3, $"Torus 80-slice relative error: {t80 / exactTorus}");
        }

        [Fact]
        public void MeshSlicer_ExactPlanesOnHorizontalFacesAndVertices_NoDoubleEdgesOrOpenLoops()
        {
            // Box [0,2] x [0,3] x [0,4] sliced directly on bottom z=0, mid z=2, top z=4.
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 3, 4));
            var slicer = new MeshSlicer(box) { SliceHeights = new[] { 4.0, 0.0, 2.0 } }; // unsorted input
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(3, slicer.Layers.Count);
            Assert.Equal(0, slicer.OpenSliceCount);
            // Symbolic perturbation h >= h_k treats z=0 as strictly above plane -> 0 area; z=2 and z=4 -> exact 6.0.
            Assert.Equal(0.0, slicer.Layers[0].Height);
            Assert.Equal(0.0, slicer.Layers[0].Area);
            Assert.Empty(slicer.Layers[0].Polygons);
            Assert.Equal(2.0, slicer.Layers[1].Height);
            Assert.Equal(6.0, slicer.Layers[1].Area, 12);
            Assert.Single(slicer.Layers[1].Polygons);
            AssertValidClosedLayer(slicer.Layers[1]);
            Assert.Equal(4.0, slicer.Layers[2].Height);
            Assert.Equal(6.0, slicer.Layers[2].Area, 12);
            Assert.Single(slicer.Layers[2].Polygons);
            AssertValidClosedLayer(slicer.Layers[2]);

            // Hollow box [0,4]^3 \ [1,3]^3 sliced on cavity bottom z=1, mid z=2, cavity top z=3.
            DMesh3 hollow = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));
            slicer.Mesh = hollow;
            slicer.SliceHeights = new[] { 1.0, 2.0, 3.0 };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(16.0, slicer.Layers[0].Area, 12); // z = 1 - eps is below cavity
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(12.0, slicer.Layers[1].Area, 12);
            Assert.Single(slicer.Layers[1].Polygons[0].Holes);
            AssertValidClosedLayer(slicer.Layers[1]);
            Assert.Equal(12.0, slicer.Layers[2].Area, 12); // z = 3 - eps is inside cavity
            Assert.Single(slicer.Layers[2].Polygons[0].Holes);
            AssertValidClosedLayer(slicer.Layers[2]);

            // Stepped prism (shelf right at z = 1.0)
            DMesh3 stepped = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 1));
            MeshEditor.Append(stepped, MakeBox(new Vector3d(0, 0, 1), new Vector3d(2, 2, 3)));
            slicer.Mesh = stepped;
            slicer.SliceHeights = new[] { 1.0, 2.0 };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(16.0, slicer.Layers[0].Area, 12);
            Assert.Single(slicer.Layers[0].Polygons);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Equal(4.0, slicer.Layers[1].Area, 12);
            AssertValidClosedLayer(slicer.Layers[1]);

            // Octahedron sliced right through equator vertices (z=0) and apex vertex (z=1).
            DMesh3 oct = MakeOctahedron(2.0);
            slicer.Mesh = oct;
            slicer.SliceHeights = new[] { -2.0, 0.0, 2.0 };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Empty(slicer.Layers[0].Polygons);
            Assert.Equal(8.0, slicer.Layers[1].Area, 12); // square with half-diagonal 2 -> side 2*sqrt(2) -> area 8
            AssertValidClosedLayer(slicer.Layers[1]);
            Assert.Empty(slicer.Layers[2].Polygons); // apex grazing collapses cleanly to zero area
        }

        [Fact]
        public void MeshSlicer_IslandInsideHole_NestedProperly()
        {
            DMesh3 mesh = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(6, 6, 4), new Vector3d(1, 1, 0.5), new Vector3d(5, 5, 3.5));
            MeshEditor.Append(mesh, MakeBox(new Vector3d(2, 2, 1), new Vector3d(4, 4, 3)));

            var slicer = new MeshSlicer(mesh) { SliceHeights = new[] { 2.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            SliceLayer2d layer = Assert.Single(slicer.Layers);
            AssertValidClosedLayer(layer);
            Assert.Equal(2, layer.Polygons.Count); // outer-with-hole + separate island
            Assert.Single(layer.Polygons[0].Holes);
            Assert.Empty(layer.Polygons[1].Holes);
            Assert.Equal(36.0 - 16.0 + 4.0, layer.Area, 12);
        }

        [Fact]
        public void MeshSlicer_ParallelEqualsSerial_BitIdentical_AndPerformanceSanity()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 2.0, EdgeVertices = 24 }.Generate().MakeDMesh();
            Assert.True(sphere.TriangleCount > 5000);

            var serial = new MeshSlicer(sphere) { SliceCount = 240, Parallel = false };
            var parallel = new MeshSlicer(sphere) { SliceCount = 240, Parallel = true };

            Assert.Equal(MeshSlicerStatus.Success, serial.Compute());

            var sw = Stopwatch.StartNew();
            Assert.Equal(MeshSlicerStatus.Success, parallel.Compute());
            sw.Stop();

            Assert.True(sw.ElapsedMilliseconds < 1000, $"240 slices on {sphere.TriangleCount} tris took {sw.ElapsedMilliseconds} ms (expected < 1000 ms)");
            AssertLayersBitIdentical(serial.Layers, parallel.Layers);
            Assert.Equal(serial.TotalSegmentCount, parallel.TotalSegmentCount);
        }

        [Fact]
        public void MeshSlicer_SimilarityAll_AndExtremeScales()
        {
            DMesh3 box = MakeHollowBox(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1), new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5));
            double[] baseHeights = { -0.75, 0.0, 0.75 };
            var refSlicer = new MeshSlicer(box) { SliceHeights = baseHeights, Parallel = false };
            Assert.Equal(MeshSlicerStatus.Success, refSlicer.Compute());

            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(box, s);
                Vector3d dir = s.ApplyDirection(Vector3d.AxisZ);
                double[] heights = baseHeights.Select(h => s.Scale * h + s.Translation.Dot(dir)).ToArray();

                var slicer = new MeshSlicer(transformed) { SliceDirection = dir, SliceHeights = heights, Parallel = true };
                Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
                Assert.Equal(3, slicer.Layers.Count);

                if (s.IsExact) {
                    AssertLayersBitIdentical(refSlicer.Layers, slicer.Layers, s.Scale, s.Scale * s.Scale);
                } else {
                    for (int i = 0; i < 3; ++i) {
                        AssertValidClosedLayer(slicer.Layers[i]);
                        double expectedArea = refSlicer.Layers[i].Area * s.Scale * s.Scale;
                        double tol = Math.Max(1e-6 * expectedArea, s.Resolution(2.0) * 16.0 * s.Scale);
                        Assert.True(Math.Abs(slicer.Layers[i].Area - expectedArea) <= tol,
                            $"{s.Name} layer {i}: area {slicer.Layers[i].Area} vs {expectedArea}");
                    }
                }
            }

            // Extreme scales: 2^-540, 2^540, 1e8, +-1e308
            double sTiny = Pow2(-540);
            var tinySlicer = new MeshSlicer(MakeScaleCopy(box, sTiny)) { SliceHeights = baseHeights.Select(h => h * sTiny).ToArray() };
            Assert.Equal(MeshSlicerStatus.Success, tinySlicer.Compute());
            Assert.Equal(refSlicer.Layers[1].Polygons[0].Outer.VertexCount, tinySlicer.Layers[1].Polygons[0].Outer.VertexCount);
            Assert.Equal(BitConverter.DoubleToInt64Bits(refSlicer.Layers[1].Polygons[0].Outer[0].x * sTiny),
                         BitConverter.DoubleToInt64Bits(tinySlicer.Layers[1].Polygons[0].Outer[0].x));

            double sHuge = Pow2(540);
            var hugeSlicer = new MeshSlicer(MakeScaleCopy(box, sHuge)) { SliceHeights = baseHeights.Select(h => h * sHuge).ToArray() };
            Assert.Equal(MeshSlicerStatus.Success, hugeSlicer.Compute());
            Assert.Equal(BitConverter.DoubleToInt64Bits(refSlicer.Layers[1].Polygons[0].Outer[0].x * sHuge),
                         BitConverter.DoubleToInt64Bits(hugeSlicer.Layers[1].Polygons[0].Outer[0].x));
            Assert.True(double.IsPositiveInfinity(hugeSlicer.Layers[1].Area)); // 3 * 2^1080 overflows double cleanly without NaN

            DMesh3 utmBox = MakeBox(new Vector3d(1e8, 1e8, 1e8), new Vector3d(1e8 + 2, 1e8 + 2, 1e8 + 2));
            var utmSlicer = new MeshSlicer(utmBox) { SliceHeights = new[] { 1e8 + 1.0 } };
            Assert.Equal(MeshSlicerStatus.Success, utmSlicer.Compute());
            Assert.Equal(4.0, utmSlicer.Layers[0].Area, 9);

            DMesh3 maxRange = MakeScaleCopy(MakeBox(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1)), 1e308);
            var maxSlicer = new MeshSlicer(maxRange) { SliceHeights = new[] { 0.0 } };
            Assert.Equal(MeshSlicerStatus.Success, maxSlicer.Compute());
            AssertValidClosedLayer(maxSlicer.Layers[0]);
            Assert.True(double.IsPositiveInfinity(maxSlicer.Layers[0].Area));

            // Unused far vertex must not affect bounds or SliceCount.
            DMesh3 withOutlier = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            withOutlier.AppendVertex(new Vector3d(1e200, 1e200, 1e200));
            var outlierSlicer = new MeshSlicer(withOutlier) { SliceCount = 4 };
            Assert.Equal(MeshSlicerStatus.Success, outlierSlicer.Compute());
            Assert.All(outlierSlicer.Layers, l => Assert.Equal(1.0, l.Area, 12));
        }

        [Fact]
        public void MeshSlicer_OpenMesh_Caps_Reuse_AndMidLoopCancel()
        {
            // Open box (remove a side triangle crossed by z = 1.0)
            DMesh3 open = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            int sideTid = open.TriangleIndices().First(t => {
                AxisAlignedBox3d tb = open.GetTriBounds(t);
                return tb.Min.z < 1.0 && tb.Max.z > 1.0;
            });
            open.RemoveTriangle(sideTid);
            var slicer = new MeshSlicer(open) { SliceHeights = new[] { 1.0 } };
            Assert.Equal(MeshSlicerStatus.OpenOrNonManifoldSlice, slicer.Compute());
            Assert.True(slicer.OpenSliceCount > 0);
            Assert.NotEmpty(slicer.Layers[0].OpenChains);

            // Caps: exact boundary vs one past
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            var capOk = new MeshSlicer(box) { SliceCount = 5, MaxSlices = 5 };
            Assert.Equal(MeshSlicerStatus.Success, capOk.Compute());
            var capOver = new MeshSlicer(box) { SliceCount = 6, MaxSlices = 5 };
            Assert.Equal(MeshSlicerStatus.InvalidInput, capOver.Compute());

            var segCheck = new MeshSlicer(box) { SliceHeights = new[] { 0.5 } };
            Assert.Equal(MeshSlicerStatus.Success, segCheck.Compute());
            int exactSegs = segCheck.Layers[0].SegmentCount;
            segCheck.MaxSegmentsPerSlice = exactSegs;
            Assert.Equal(MeshSlicerStatus.Success, segCheck.Compute());
            segCheck.MaxSegmentsPerSlice = exactSegs - 1;
            Assert.Equal(MeshSlicerStatus.InvalidInput, segCheck.Compute());

            // Mid-loop cancellation (triggers on 5th poll, after slicing starts) and reuse
            int polls = 0;
            var cancelSlicer = new MeshSlicer(box) {
                SliceCount = 20,
                Parallel = false,
                Cancel = new ProgressCancel(() => ++polls >= 5)
            };
            Assert.Equal(MeshSlicerStatus.Cancelled, cancelSlicer.Compute());
            Assert.True(polls >= 5);

            // Reuse same instance without cancellation -> matches fresh instance bit-for-bit
            cancelSlicer.Cancel = null;
            Assert.Equal(MeshSlicerStatus.Success, cancelSlicer.Compute());
            var fresh = new MeshSlicer(box) { SliceCount = 20, Parallel = false };
            Assert.Equal(MeshSlicerStatus.Success, fresh.Compute());
            AssertLayersBitIdentical(fresh.Layers, cancelSlicer.Layers);
        }

        // ---- OverhangAnalysis tests ----

        static DMesh3 MakeTiltedPlate(double tiltFromVerticalDeg)
        {
            // Build a single quad (2 triangles) tilted so its downward outward normal makes (90 - tiltFromVerticalDeg) with -Z.
            double rad = tiltFromVerticalDeg * MathUtil.Deg2Rad;
            Vector3d upEdge = new Vector3d(Math.Sin(rad), 0, Math.Cos(rad));
            Vector3d v0 = Vector3d.Zero;
            Vector3d v1 = new Vector3d(0, 1, 0);
            Vector3d v2 = v1 + upEdge;
            Vector3d v3 = upEdge;
            var m = new DMesh3();
            int i0 = m.AppendVertex(v0), i1 = m.AppendVertex(v1), i2 = m.AppendVertex(v2), i3 = m.AppendVertex(v3);
            // Normal = (v1 - v0) x (v3 - v0) = (0,1,0) x (sin, 0, cos) = (cos, 0, -sin)
            // dot(n, -Z) = +sin(rad) = cos(90 - tiltFromVerticalDeg).
            m.AppendTriangle(i0, i1, i2);
            m.AppendTriangle(i0, i2, i3);
            return m;
        }

        [Fact]
        public void OverhangAnalysis_ThresholdBoundary_RightBelowAndAbove()
        {
            // Below 45 deg limit: 44.5 deg from vertical -> NOT overhang.
            var below = new OverhangAnalysis(MakeTiltedPlate(44.5)) { MaxOverhangDegrees = 45.0, ExcludeBuildPlate = false };
            Assert.Equal(OverhangAnalysisStatus.Success, below.Compute());
            Assert.Empty(below.OverhangTriangleIds);
            Assert.Equal(0.0, below.OverhangFraction);

            // Above 45 deg limit: 45.5 deg from vertical -> OVERHANG.
            var above = new OverhangAnalysis(MakeTiltedPlate(45.5)) { MaxOverhangDegrees = 45.0, ExcludeBuildPlate = false };
            Assert.Equal(OverhangAnalysisStatus.Success, above.Compute());
            Assert.Equal(2, above.OverhangTriangleIds.Count);
            Assert.Equal(1.0, above.OverhangFraction, 12);
            Assert.Single(above.OverhangIslands);

            // Custom limit 30 deg flags 31 deg but not 29 deg.
            var deg29 = new OverhangAnalysis(MakeTiltedPlate(29.0)) { MaxOverhangDegrees = 30.0, ExcludeBuildPlate = false };
            Assert.Equal(OverhangAnalysisStatus.Success, deg29.Compute());
            Assert.Empty(deg29.OverhangTriangleIds);
            var deg31 = new OverhangAnalysis(MakeTiltedPlate(31.0)) { MaxOverhangDegrees = 30.0, ExcludeBuildPlate = false };
            Assert.Equal(OverhangAnalysisStatus.Success, deg31.Compute());
            Assert.Equal(2, deg31.OverhangTriangleIds.Count);
        }

        [Fact]
        public void OverhangAnalysis_InvertedPyramid_AndBuildPlateExclusion()
        {
            // Inverted pyramid with apex at z=1.0, top base at z=3.0, plus a flat base pedestal resting on z=0.0.
            DMesh3 pyramid = MakeInvertedPyramid(3.0, 1.0, 3.0);
            int apexVid = 0; // first appended vertex in MakeInvertedPyramid
            DMesh3 combined = new DMesh3(pyramid);
            MeshEditor.Append(combined, MakeBox(new Vector3d(-3, -3, 0), new Vector3d(-2, -2, 1)));

            var oa = new OverhangAnalysis(combined) {
                MaxOverhangDegrees = 45.0,
                BuildPlateHeight = 0.0,
                ExcludeBuildPlate = true
            };
            Assert.Equal(OverhangAnalysisStatus.Success, oa.Compute());

            // Apex of the inverted pyramid is strictly above z=0 with all neighbors at z=3 -> unsupported minimum!
            Assert.Contains(apexVid, oa.UnsupportedMinimumVertexIds);
            Assert.Single(oa.UnsupportedMinima);
            Assert.Equal(1.0, oa.UnsupportedMinima[0].Height, 12);
            Assert.Equal(0.0, oa.UnsupportedMinima[0].PlateauArea);

            // Pedestal bottom face rests on z=0 -> excluded from overhangs and NOT reported as unsupported minimum.
            Assert.Equal(4, oa.OverhangTriangleIds.Count); // 4 sloped side faces of the pyramid (dot = 3/sqrt(13) > cos(45 deg))
            Assert.Single(oa.OverhangIslands);

            // Now set ExcludeBuildPlate = false on a plain box sitting on z = 0.
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            var excl = new OverhangAnalysis(box) { ExcludeBuildPlate = true };
            Assert.Equal(OverhangAnalysisStatus.Success, excl.Compute());
            Assert.Empty(excl.OverhangTriangleIds);
            Assert.Empty(excl.UnsupportedMinima);

            var incl = new OverhangAnalysis(box) { ExcludeBuildPlate = false };
            Assert.Equal(OverhangAnalysisStatus.Success, incl.Compute());
            Assert.Equal(2, incl.OverhangTriangleIds.Count);
            Assert.Equal(4.0, incl.OverhangArea, 12);
            Assert.Equal(4.0 / 24.0, incl.OverhangFraction, 12);
            Assert.Empty(incl.UnsupportedMinima); // resting on build plate

            // Floating horizontal box at z=5 above build plate z=0 -> 1 flat-plateau unsupported minimum of area 4.
            DMesh3 floating = MakeBox(new Vector3d(0, 0, 5), new Vector3d(2, 2, 6));
            var fl = new OverhangAnalysis(floating) { BuildPlateHeight = 0.0, ExcludeBuildPlate = true };
            Assert.Equal(OverhangAnalysisStatus.Success, fl.Compute());
            Assert.Single(fl.UnsupportedMinima);
            Assert.Equal(4, fl.UnsupportedMinima[0].VertexIds.Length);
            Assert.Equal(5.0, fl.UnsupportedMinima[0].Height, 12);
            Assert.Equal(4.0, fl.UnsupportedMinima[0].PlateauArea, 12);
        }

        [Fact]
        public void OverhangAnalysis_SimilarityAll_ExtremeScales_Reuse_Cancel_AndDeterminism()
        {
            DMesh3 part = MakeInvertedPyramid(3.0, 1.0, 3.0);
            MeshEditor.Append(part, MakeBox(new Vector3d(-4, -4, 0), new Vector3d(-2, -2, 0.5)));

            var refOa = new OverhangAnalysis(part) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, refOa.Compute());

            foreach (Similarity s in Similarity.All()) {
                Vector3d dir = s.ApplyDirection(Vector3d.AxisZ);
                double plateH = s.Translation.Dot(dir);
                var oa = new OverhangAnalysis(Invariance.Transformed(part, s)) {
                    BuildDirection = dir,
                    BuildPlateHeight = plateH
                };
                Assert.Equal(OverhangAnalysisStatus.Success, oa.Compute());
                Assert.Equal(refOa.OverhangTriangleIds, oa.OverhangTriangleIds);
                Assert.Equal(refOa.UnsupportedMinimumVertexIds, oa.UnsupportedMinimumVertexIds);
                if (s.IsExact) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refOa.OverhangFraction), BitConverter.DoubleToInt64Bits(oa.OverhangFraction));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refOa.OverhangArea * s.Scale * s.Scale), BitConverter.DoubleToInt64Bits(oa.OverhangArea));
                } else {
                    double fracTol = Math.Max(1e-12, 16.0 * s.Resolution(4.0) / 0.5);
                    Assert.True(Math.Abs(refOa.OverhangFraction - oa.OverhangFraction) <= fracTol,
                        $"{s.Name}: {refOa.OverhangFraction} vs {oa.OverhangFraction} (tol {fracTol})");
                }
            }

            // Extreme scales
            foreach (double sc in new[] { Pow2(-540), Pow2(540), 1e8 }) {
                var oa = new OverhangAnalysis(MakeScaleCopy(part, sc)) { BuildPlateHeight = 0.0 };
                Assert.Equal(OverhangAnalysisStatus.Success, oa.Compute());
                Assert.Equal(BitConverter.DoubleToInt64Bits(refOa.OverhangFraction), BitConverter.DoubleToInt64Bits(oa.OverhangFraction));
                Assert.Equal(refOa.OverhangTriangleIds, oa.OverhangTriangleIds);
                Assert.Equal(refOa.UnsupportedMinimumVertexIds, oa.UnsupportedMinimumVertexIds);
            }

            DMesh3 maxRange = MakeScaleCopy(MakeBox(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1)), 1e308);
            var maxOa = new OverhangAnalysis(maxRange) { ExcludeBuildPlate = false };
            Assert.Equal(OverhangAnalysisStatus.Success, maxOa.Compute());
            Assert.Equal(1.0 / 6.0, maxOa.OverhangFraction, 12);

            // Permuted vertex/triangle order keeps identical areas and fractions
            DMesh3 perm = Invariance.Permuted(part, 17);
            var permOa = new OverhangAnalysis(perm) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, permOa.Compute());
            Assert.Equal(refOa.OverhangTriangleIds.Count, permOa.OverhangTriangleIds.Count);
            Assert.Equal(refOa.OverhangFraction, permOa.OverhangFraction, 12);
            Assert.Equal(refOa.UnsupportedMinima.Count, permOa.UnsupportedMinima.Count);

            // Mid-loop cancellation & reuse
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 30 }.Generate().MakeDMesh();
            int polls = 0;
            var reuse = new OverhangAnalysis(sphere) { Cancel = new ProgressCancel(() => ++polls >= 2) };
            Assert.Equal(OverhangAnalysisStatus.Cancelled, reuse.Compute());
            reuse.Cancel = null;
            Assert.Equal(OverhangAnalysisStatus.Success, reuse.Compute());
            var fresh = new OverhangAnalysis(sphere);
            Assert.Equal(OverhangAnalysisStatus.Success, fresh.Compute());
            Assert.Equal(fresh.OverhangTriangleIds, reuse.OverhangTriangleIds);
            Assert.Equal(BitConverter.DoubleToInt64Bits(fresh.OverhangFraction), BitConverter.DoubleToInt64Bits(reuse.OverhangFraction));
        }
    }
}
