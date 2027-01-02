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
                Assert.True(gp.Outer.SignedArea > 0.0,
                    $"Outer ring must be CCW with positive finite area, got SignedArea={gp.Outer.SignedArea}");
                foreach (Vector2d v in gp.Outer.Vertices)
                    Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y));
                foreach (Polygon2d hole in gp.Holes) {
                    Assert.True(hole.VertexCount >= 3);
                    Assert.True(hole.SignedArea < 0.0,
                        $"Hole ring must be CW with negative finite area, got SignedArea={hole.SignedArea}");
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
            Assert.Equal(MeshSlicerStatus.Success, parallel.Compute());
            Assert.Equal(240, parallel.Layers.Count);
            Assert.All(parallel.Layers, AssertValidClosedLayer);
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
            Assert.Empty(maxSlicer.Layers[0].OpenChains);
            Assert.Single(maxSlicer.Layers[0].Polygons);
            GeneralPolygon2d maxGp = maxSlicer.Layers[0].Polygons[0];
            Assert.True(maxGp.Outer.VertexCount >= 3);
            Assert.Empty(maxGp.Holes);
            double downScale = Pow2(-1022);
            var scaledOuter = new Polygon2d(maxGp.Outer.Vertices.Select(v => {
                Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y));
                return new Vector2d(v.x * downScale, v.y * downScale);
            }));
            Assert.True(scaledOuter.SignedArea > 0.0,
                $"Scaled maxRange outer ring must be CCW with positive finite area, got {scaledOuter.SignedArea}");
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

        static DMesh3 MakeNoSharedBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var g = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))),
                NoSharedVertices = false
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeRotatedCopy(DMesh3 src, Matrix3d rot)
        {
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, rot * m.GetVertex(vid));
            return m;
        }

        static DMesh3 MakeClosedPyramid(double halfBase, double zBase, double zApex, bool upwardApex)
        {
            var m = new DMesh3();
            int apex = m.AppendVertex(new Vector3d(0, 0, zApex));
            int v0 = m.AppendVertex(new Vector3d(-halfBase, -halfBase, zBase));
            int v1 = m.AppendVertex(new Vector3d(halfBase, -halfBase, zBase));
            int v2 = m.AppendVertex(new Vector3d(halfBase, halfBase, zBase));
            int v3 = m.AppendVertex(new Vector3d(-halfBase, halfBase, zBase));
            if (upwardApex) {
                // Outward normals for zApex > zBase
                m.AppendTriangle(v0, v1, apex);
                m.AppendTriangle(v1, v2, apex);
                m.AppendTriangle(v2, v3, apex);
                m.AppendTriangle(v3, v0, apex);
                m.AppendTriangle(v0, v2, v1);
                m.AppendTriangle(v0, v3, v2);
            } else {
                // Outward normals for zApex < zBase
                m.AppendTriangle(v1, v0, apex);
                m.AppendTriangle(v2, v1, apex);
                m.AppendTriangle(v3, v2, apex);
                m.AppendTriangle(v0, v3, apex);
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
            }
            return m;
        }

        [Fact]
        public void OverhangAnalysis_FloorsAndCavitiesExcluded_HangingPegsAndTipsKept()
        {
            // Exact cup reproducer from #4638: floor at z=2 rests on solid material below.
            DMesh3 ring = SolidOps.Difference(MakeNoSharedBox(2, 2, 1, 8, 8, 4), MakeNoSharedBox(3, 3, 0.5, 7, 7, 5)).Value;
            DMesh3 cup = SolidOps.Union(MakeNoSharedBox(0, 0, 0, 10, 10, 2), ring).Value;
            var cupOa = new OverhangAnalysis(cup);
            Assert.Equal(OverhangAnalysisStatus.Success, cupOa.Compute());
            Assert.Empty(cupOa.UnsupportedMinima);
            Assert.Empty(cupOa.UnsupportedMinimumVertexIds);
            Assert.Equal(0.0, cupOa.OverhangArea, 12);

            // Turned cup: Similarity.All() with rotated BuildDirection stays 0.
            foreach (Similarity s in Similarity.All()) {
                Vector3d dir = s.ApplyDirection(Vector3d.AxisZ);
                var sOa = new OverhangAnalysis(Invariance.Transformed(cup, s)) {
                    BuildDirection = dir,
                    BuildPlateHeight = s.Translation.Dot(dir)
                };
                Assert.Equal(OverhangAnalysisStatus.Success, sOa.Compute());
                Assert.Empty(sOa.UnsupportedMinima);
                Assert.Empty(sOa.UnsupportedMinimumVertexIds);
            }

            // Turned cup with fixed BuildDirection = +Z (including single-vertex interior corner and vertical-wall ridges).
            foreach (var (ax, ay) in new[] { (15.0, 0.0), (30.0, 0.0), (45.0, 0.0), (20.0, 25.0) }) {
                Matrix3d rot = Matrix3d.AxisAngleD(Vector3d.AxisY, ay) * Matrix3d.AxisAngleD(Vector3d.AxisX, ax);
                var rOa = new OverhangAnalysis(MakeRotatedCopy(cup, rot));
                Assert.Equal(OverhangAnalysisStatus.Success, rOa.Compute());
                Assert.Empty(rOa.UnsupportedMinima);
                Assert.Empty(rOa.UnsupportedMinimumVertexIds);
            }

            // Flat floor plateau surrounded by inward-leaning (overhanging) inner walls: floor is still supported, walls still flagged.
            var funnelCup = new DMesh3();
            int[] bOut = {
                funnelCup.AppendVertex(new Vector3d(0, 0, 0)),
                funnelCup.AppendVertex(new Vector3d(10, 0, 0)),
                funnelCup.AppendVertex(new Vector3d(10, 10, 0)),
                funnelCup.AppendVertex(new Vector3d(0, 10, 0))
            };
            int[] tOut = {
                funnelCup.AppendVertex(new Vector3d(0, 0, 4)),
                funnelCup.AppendVertex(new Vector3d(10, 0, 4)),
                funnelCup.AppendVertex(new Vector3d(10, 10, 4)),
                funnelCup.AppendVertex(new Vector3d(0, 10, 4))
            };
            int[] tIn = {
                funnelCup.AppendVertex(new Vector3d(4, 4, 4)),
                funnelCup.AppendVertex(new Vector3d(6, 4, 4)),
                funnelCup.AppendVertex(new Vector3d(6, 6, 4)),
                funnelCup.AppendVertex(new Vector3d(4, 6, 4))
            };
            int[] bIn = {
                funnelCup.AppendVertex(new Vector3d(1, 1, 2)),
                funnelCup.AppendVertex(new Vector3d(9, 1, 2)),
                funnelCup.AppendVertex(new Vector3d(9, 9, 2)),
                funnelCup.AppendVertex(new Vector3d(1, 9, 2))
            };
            funnelCup.AppendTriangle(bOut[0], bOut[2], bOut[1]);
            funnelCup.AppendTriangle(bOut[0], bOut[3], bOut[2]);
            funnelCup.AppendTriangle(bIn[0], bIn[1], bIn[2]);
            funnelCup.AppendTriangle(bIn[0], bIn[2], bIn[3]);
            for (int k = 0; k < 4; ++k) {
                int j = (k + 1) % 4;
                funnelCup.AppendTriangle(bOut[k], bOut[j], tOut[j]);
                funnelCup.AppendTriangle(bOut[k], tOut[j], tOut[k]);
                funnelCup.AppendTriangle(tOut[k], tOut[j], tIn[j]);
                funnelCup.AppendTriangle(tOut[k], tIn[j], tIn[k]);
                // Inner wall slopes inward from (1..9, z=2) to (3..7, z=4): normal faces inward and downward.
                funnelCup.AppendTriangle(tIn[k], tIn[j], bIn[j]);
                funnelCup.AppendTriangle(tIn[k], bIn[j], bIn[k]);
            }
            var funnelOa = new OverhangAnalysis(funnelCup);
            Assert.Equal(OverhangAnalysisStatus.Success, funnelOa.Compute());
            Assert.Empty(funnelOa.UnsupportedMinima);
            Assert.NotEmpty(funnelOa.OverhangTriangleIds);

            // Peg hanging from a ceiling: still reports 1 unsupported minimum (both upright and turned).
            DMesh3 frame = SolidOps.Union(MakeNoSharedBox(0, 0, 0, 2, 10, 6), MakeNoSharedBox(0, 0, 4, 10, 10, 6)).Value;
            DMesh3 peg = SolidOps.Union(frame, MakeNoSharedBox(5, 4, 2, 7, 6, 4.5)).Value;
            var pegOa = new OverhangAnalysis(peg);
            Assert.Equal(OverhangAnalysisStatus.Success, pegOa.Compute());
            Assert.Single(pegOa.UnsupportedMinima);
            Assert.Equal(2.0, pegOa.UnsupportedMinima[0].Height, 12);
            Assert.Equal(4.0, pegOa.UnsupportedMinima[0].PlateauArea, 12);
            Assert.Equal(4, pegOa.UnsupportedMinimumVertexIds.Count);

            Matrix3d pegRot = Matrix3d.AxisAngleD(Vector3d.AxisY, 25.0) * Matrix3d.AxisAngleD(Vector3d.AxisX, 20.0);
            var pegRotOa = new OverhangAnalysis(MakeRotatedCopy(peg, pegRot));
            Assert.Equal(OverhangAnalysisStatus.Success, pegRotOa.Compute());
            Assert.Equal(2, pegRotOa.UnsupportedMinima.Count);
            Vector3d expectedRoofCorner = pegRot * new Vector3d(10, 0, 4);
            Vector3d expectedPegCorner = pegRot * new Vector3d(7, 4, 2);
            Assert.Contains(pegRotOa.UnsupportedMinima, m => m.Position.Distance(expectedRoofCorner) < 1e-9);
            Assert.Contains(pegRotOa.UnsupportedMinima, m => m.Position.Distance(expectedPegCorner) < 1e-9);

            // Single-point pit (cavity pointing downward into solid block): 0 unsupported minima.
            DMesh3 pit = MakeClosedPyramid(halfBase: 2.0, zBase: 5.5, zApex: 2.0, upwardApex: false);
            MeshTransforms.Translate(pit, new Vector3d(5, 5, 0));
            DMesh3 pitBlock = SolidOps.Difference(MakeNoSharedBox(0, 0, 0, 10, 10, 5), pit).Value;
            var pitOa = new OverhangAnalysis(pitBlock);
            Assert.Equal(OverhangAnalysisStatus.Success, pitOa.Compute());
            Assert.Empty(pitOa.UnsupportedMinima);
            Assert.Empty(pitOa.UnsupportedMinimumVertexIds);

            // Single-point hanging tip (pyramid hanging below ceiling): 1 unsupported minimum with PlateauArea == 0.
            DMesh3 tip = MakeClosedPyramid(halfBase: 1.5, zBase: 4.5, zApex: 2.0, upwardApex: false);
            MeshTransforms.Translate(tip, new Vector3d(6, 5, 0));
            DMesh3 tipPart = SolidOps.Union(frame, tip).Value;
            var tipOa = new OverhangAnalysis(tipPart);
            Assert.Equal(OverhangAnalysisStatus.Success, tipOa.Compute());
            Assert.Single(tipOa.UnsupportedMinima);
            Assert.Equal(2.0, tipOa.UnsupportedMinima[0].Height, 12);
            Assert.Equal(0.0, tipOa.UnsupportedMinima[0].PlateauArea, 12);
            Assert.Single(tipOa.UnsupportedMinimumVertexIds);

            // Floating thin plate tilted 30 degrees: top faces point up, bottom faces point down -> lowest edge still reported.
            DMesh3 tiltedPlate = MakeRotatedCopy(MakeNoSharedBox(0, 0, 5, 4, 4, 5.2), Matrix3d.AxisAngleD(Vector3d.AxisX, 30.0));
            var plateOa = new OverhangAnalysis(tiltedPlate) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, plateOa.Compute());
            Assert.Single(plateOa.UnsupportedMinima);
        }

        [Fact]
        public void OverhangAnalysis_AcuteCavities_TurnedHangingTip_AndVerticalWall()
        {
            // Helper: build a closed prism by extruding a CCW 2D (y, z) profile along X in [x0, x1].
            static DMesh3 ExtrudeYZ(double x0, double x1, Vector2d[] profile, int[][] capTris)
            {
                int n = profile.Length;
                var m = new DMesh3();
                int[] a = new int[n];
                int[] b = new int[n];
                for (int i = 0; i < n; ++i) {
                    a[i] = m.AppendVertex(new Vector3d(x0, profile[i].x, profile[i].y));
                    b[i] = m.AppendVertex(new Vector3d(x1, profile[i].x, profile[i].y));
                }
                // Side quads: tangent along profile is t = (0, dy, dz), extrusion is (+1, 0, 0).
                // For a CCW profile in (y, z), (a[i], a[j], b[j]) has normal (0, dy, dz) x (1, 0, 0) = (0, dz, -dy), outward.
                for (int i = 0; i < n; ++i) {
                    int j = (i + 1) % n;
                    m.AppendTriangle(a[i], a[j], b[j]);
                    m.AppendTriangle(a[i], b[j], b[i]);
                }
                foreach (int[] t in capTris) {
                    // x = x0 cap faces -X; x = x1 cap faces +X.
                    m.AppendTriangle(a[t[0]], a[t[2]], a[t[1]]);
                    m.AppendTriangle(b[t[0]], b[t[1]], b[t[2]]);
                }
                return m;
            }

            // 1. Acute ridge cavity (solid directly below the ridge, while one incident cavity wall overhangs >45 deg past vertical).
            // Profile CCW in (y, z): notch floor goes from (2, 2) up to (8, 3.06) (~+10 deg, faces up: triDownDot < 0);
            // overhanging notch wall goes from (2, 2) up to (6.5, 6) (~48.4 deg from vertical, leans over floor, faces down: triDownDot > 0).
            var ridgeCavityProfile = new[] {
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 6),
                new Vector2d(8, 3.06),
                new Vector2d(2, 2),
                new Vector2d(6.5, 6),
                new Vector2d(0, 6)
            };
            var ridgeCapTris = new[] {
                new[] { 0, 1, 3 },
                new[] { 1, 2, 3 },
                new[] { 0, 3, 4 },
                new[] { 0, 4, 6 },
                new[] { 4, 5, 6 }
            };
            DMesh3 ridgeCavity = ExtrudeYZ(0, 4, ridgeCavityProfile, ridgeCapTris);
            Assert.True(ridgeCavity.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.True(new MeshBoundaryLoops(ridgeCavity).Count == 0);
            Assert.Equal(4.0 * 45.24, MeshMeasurements.VolumeArea(ridgeCavity, ridgeCavity.TriangleIndices(), ridgeCavity.GetVertex).x, 9);
            // Confirm at least one triangle touching the ridge at (y=2, z=2) genuinely faces downward (kills old incident-face rule).
            Assert.Contains(ridgeCavity.TriangleIndices(), tid => {
                Vector3d v0 = default, v1 = default, v2 = default;
                ridgeCavity.GetTriVertices(tid, ref v0, ref v1, ref v2);
                bool touchesRidge = Math.Abs(v0.z - 2.0) < 1e-9 || Math.Abs(v1.z - 2.0) < 1e-9 || Math.Abs(v2.z - 2.0) < 1e-9;
                return touchesRidge && ridgeCavity.GetTriNormal(tid).Dot(-Vector3d.AxisZ) > 1e-6;
            });
            var ridgeOa = new OverhangAnalysis(ridgeCavity) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, ridgeOa.Compute());
            Assert.Empty(ridgeOa.UnsupportedMinima);
            Assert.Empty(ridgeOa.UnsupportedMinimumVertexIds);
            Assert.NotEmpty(ridgeOa.OverhangTriangleIds); // overhanging notch wall is still flagged as overhang area

            // 2. Single-vertex acute cavity: pit cut into top of block whose apex is at (5, 5, 2) with one wall leaning >45 deg past vertical.
            // Base of the pit at z=5.5 shifts in +Y (8.8..9.8) so the y-low wall leans 47.4 deg from vertical -> normal has -Z and exceeds 45 deg.
            var acutePit = new DMesh3();
            int pApex = acutePit.AppendVertex(new Vector3d(5.0, 5.0, 2.0));
            int p0 = acutePit.AppendVertex(new Vector3d(3.5, 8.8, 5.5));
            int p1 = acutePit.AppendVertex(new Vector3d(6.5, 8.8, 5.5));
            int p2 = acutePit.AppendVertex(new Vector3d(6.5, 9.8, 5.5));
            int p3 = acutePit.AppendVertex(new Vector3d(3.5, 9.8, 5.5));
            // Outward normals on the pit solid (subtracted from block, so pit walls flip inward).
            acutePit.AppendTriangle(p1, p0, pApex);
            acutePit.AppendTriangle(p2, p1, pApex);
            acutePit.AppendTriangle(p3, p2, pApex);
            acutePit.AppendTriangle(p0, p3, pApex);
            acutePit.AppendTriangle(p0, p1, p2);
            acutePit.AppendTriangle(p0, p2, p3);
            DMesh3 singleVtxCavity = SolidOps.Difference(MakeNoSharedBox(0, 0, 0, 10, 10, 5), acutePit).Value;
            // Verify an incident triangle at the cavity apex faces strictly downward (normal · -Z > 0).
            Assert.Contains(singleVtxCavity.TriangleIndices(), tid => {
                Vector3d v0 = default, v1 = default, v2 = default;
                singleVtxCavity.GetTriVertices(tid, ref v0, ref v1, ref v2);
                bool touchesApex = v0.Distance(new Vector3d(5, 5, 2)) < 1e-6 ||
                                   v1.Distance(new Vector3d(5, 5, 2)) < 1e-6 ||
                                   v2.Distance(new Vector3d(5, 5, 2)) < 1e-6;
                return touchesApex && singleVtxCavity.GetTriNormal(tid).Dot(-Vector3d.AxisZ) > 1e-6;
            });
            var singleVtxOa = new OverhangAnalysis(singleVtxCavity) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, singleVtxOa.Compute());
            Assert.Empty(singleVtxOa.UnsupportedMinima);
            Assert.Empty(singleVtxOa.UnsupportedMinimumVertexIds);
            Assert.NotEmpty(singleVtxOa.OverhangTriangleIds);

            // 3. Turned acute cavity: Similarity.All() with matching BuildDirection stays 0,
            // and a modest fixed-+Z rotation (keeping the block resting along its low edge and the notch interior still supported) stays 0.
            foreach (Similarity s in Similarity.All()) {
                Vector3d dir = s.ApplyDirection(Vector3d.AxisZ);
                var sOa = new OverhangAnalysis(Invariance.Transformed(singleVtxCavity, s)) {
                    BuildDirection = dir,
                    BuildPlateHeight = s.Translation.Dot(dir)
                };
                Assert.Equal(OverhangAnalysisStatus.Success, sOa.Compute());
                Assert.Empty(sOa.UnsupportedMinima);
                Assert.Empty(sOa.UnsupportedMinimumVertexIds);
            }
            // Rotate the single-vertex cavity 5 deg about Y (tilts the cavity so no ridge is horizontal) and anchor plate at min Z.
            Matrix3d cavTilt = Matrix3d.AxisAngleD(Vector3d.AxisY, 5.0);
            DMesh3 tiltedCavity = MakeRotatedCopy(singleVtxCavity, cavTilt);
            // Note: tilting the whole box raises the higher bottom edge; check specifically that the apex vertex is NOT flagged.
            Vector3d tiltedApex = cavTilt * new Vector3d(5, 5, 2);
            var tiltedCavOa = new OverhangAnalysis(tiltedCavity) { BuildPlateHeight = tiltedCavity.CachedBounds.Min.z };
            Assert.Equal(OverhangAnalysisStatus.Success, tiltedCavOa.Compute());
            Assert.DoesNotContain(tiltedCavOa.UnsupportedMinima, m => m.Position.Distance(tiltedApex) < 1e-6);

            // Also rotate the entire block with ridge cavity so its entire bottom stays below the notch, confirming 0 unsupported minima
            // when the cavity sits strictly inside the upright frame rotated in both X and Y.
            Matrix3d cavRotXY = Matrix3d.AxisAngleD(Vector3d.AxisY, 8.0) * Matrix3d.AxisAngleD(Vector3d.AxisX, -4.0);
            DMesh3 rotSingleVtx = MakeRotatedCopy(singleVtxCavity, cavRotXY);
            Vector3d rotApex = cavRotXY * new Vector3d(5, 5, 2);
            var rotCavOa = new OverhangAnalysis(rotSingleVtx) { BuildPlateHeight = rotSingleVtx.CachedBounds.Min.z };
            Assert.Equal(OverhangAnalysisStatus.Success, rotCavOa.Compute());
            Assert.DoesNotContain(rotCavOa.UnsupportedMinima, m => m.Position.Distance(rotApex) < 1e-6);

            // 4. Hanging tip (upright and turned): 1 unsupported minimum with PlateauArea == 0 at the tip.
            DMesh3 frame = SolidOps.Union(MakeNoSharedBox(0, 0, 0, 2, 10, 6), MakeNoSharedBox(0, 0, 4, 10, 10, 6)).Value;
            DMesh3 tip = MakeClosedPyramid(halfBase: 1.5, zBase: 4.5, zApex: 2.0, upwardApex: false);
            MeshTransforms.Translate(tip, new Vector3d(6, 5, 0));
            DMesh3 tipPart = SolidOps.Union(frame, tip).Value;
            Vector3d tipPos = new Vector3d(6, 5, 2);
            foreach (Similarity s in Similarity.All()) {
                Vector3d dir = s.ApplyDirection(Vector3d.AxisZ);
                var sTipOa = new OverhangAnalysis(Invariance.Transformed(tipPart, s)) {
                    BuildDirection = dir,
                    BuildPlateHeight = s.Translation.Dot(dir)
                };
                Assert.Equal(OverhangAnalysisStatus.Success, sTipOa.Compute());
                Assert.Single(sTipOa.UnsupportedMinima);
                Assert.Equal(0.0, sTipOa.UnsupportedMinima[0].PlateauArea, 12);
                Assert.True(sTipOa.UnsupportedMinima[0].Position.Distance(s.Apply(tipPos)) < Math.Max(1e-9 * s.Scale, s.Resolution(12.0)));
            }
            // Fixed BuildDirection = +Z rotation where the pyramid tip remains strictly lower than its base and stays a sharp single-point minimum.
            Matrix3d tipRot = Matrix3d.AxisAngleD(Vector3d.AxisY, -12.0) * Matrix3d.AxisAngleD(Vector3d.AxisX, 10.0);
            DMesh3 rotTipPart = MakeRotatedCopy(tipPart, tipRot);
            var rotTipOa = new OverhangAnalysis(rotTipPart) { BuildPlateHeight = rotTipPart.CachedBounds.Min.z };
            Assert.Equal(OverhangAnalysisStatus.Success, rotTipOa.Compute());
            Assert.Contains(rotTipOa.UnsupportedMinima,
                m => m.PlateauArea == 0.0 && m.Position.Distance(tipRot * tipPos) < 1e-9);

            // 5. Acute floating solid wedge (bottom slopes up at +10 deg -> faces down, top slopes up at +20 deg -> faces up): 1 minimum.
            var wedgeProfile = new[] {
                new Vector2d(2, 3),
                new Vector2d(6, 3 + 4 * Math.Tan(10.0 * MathUtil.Deg2Rad)),
                new Vector2d(6, 3 + 4 * Math.Tan(20.0 * MathUtil.Deg2Rad))
            };
            DMesh3 wedge = ExtrudeYZ(0, 4, wedgeProfile, new[] { new[] { 0, 1, 2 } });
            Assert.True(MeshMeasurements.VolumeArea(wedge, wedge.TriangleIndices(), wedge.GetVertex).x > 0);
            var wedgeOa = new OverhangAnalysis(wedge) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, wedgeOa.Compute());
            Assert.Single(wedgeOa.UnsupportedMinima);
            Assert.Equal(3.0, wedgeOa.UnsupportedMinima[0].Height, 12);

            // 6. Open vertical wall (boundary edge on deciding edge, side unknown): reported as unsupported.
            var wall = new DMesh3();
            int w0 = wall.AppendVertex(new Vector3d(0, 0, 2));
            int w1 = wall.AppendVertex(new Vector3d(2, 0, 2));
            int w2 = wall.AppendVertex(new Vector3d(2, 0, 4));
            int w3 = wall.AppendVertex(new Vector3d(0, 0, 4));
            wall.AppendTriangle(w0, w1, w2);
            wall.AppendTriangle(w0, w2, w3);
            var wallOa = new OverhangAnalysis(wall) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, wallOa.Compute());
            Assert.Single(wallOa.UnsupportedMinima);
            Assert.Equal(2.0, wallOa.UnsupportedMinima[0].Height, 12);

            // 7. Open single sheets wound upward (flat plateau and tilted ridge): boundary edges report 1 minimum each.
            var flatSheet = new DMesh3();
            int fs0 = flatSheet.AppendVertex(new Vector3d(0, 0, 2));
            int fs1 = flatSheet.AppendVertex(new Vector3d(2, 0, 2));
            int fs2 = flatSheet.AppendVertex(new Vector3d(2, 2, 2));
            int fs3 = flatSheet.AppendVertex(new Vector3d(0, 2, 2));
            flatSheet.AppendTriangle(fs0, fs1, fs2);
            flatSheet.AppendTriangle(fs0, fs2, fs3);
            var flatSheetOa = new OverhangAnalysis(flatSheet) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, flatSheetOa.Compute());
            Assert.Single(flatSheetOa.UnsupportedMinima);
            Assert.Equal(4.0, flatSheetOa.UnsupportedMinima[0].PlateauArea, 12);

            var tiltedSheet = new DMesh3();
            int ts0 = tiltedSheet.AppendVertex(new Vector3d(0, 0, 2));
            int ts1 = tiltedSheet.AppendVertex(new Vector3d(2, 0, 2));
            int ts2 = tiltedSheet.AppendVertex(new Vector3d(2, 2, 3));
            int ts3 = tiltedSheet.AppendVertex(new Vector3d(0, 2, 3));
            tiltedSheet.AppendTriangle(ts0, ts1, ts2);
            tiltedSheet.AppendTriangle(ts0, ts2, ts3);
            var tiltedSheetOa = new OverhangAnalysis(tiltedSheet) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, tiltedSheetOa.Compute());
            Assert.Single(tiltedSheetOa.UnsupportedMinima);
            Assert.Equal(2.0, tiltedSheetOa.UnsupportedMinima[0].Height, 12);

            // 8. Flipped cap sliver on the lowest edge of a hanging ridge (mirrors Thingi10K 34783):
            // the thin upward-facing sliver has cosAng ~1.07e-4 closer to -Z than the downward-facing side,
            // so without ThinCosTolerance = 1e-3 the real minimum is lost.
            double alpha = Math.Atan(0.5) - 0.00012;
            var sliverMesh = new DMesh3();
            int svU = sliverMesh.AppendVertex(new Vector3d(0, 0, 2));
            int svW = sliverMesh.AppendVertex(new Vector3d(3, 0, 2));
            int svS = sliverMesh.AppendVertex(new Vector3d(1.5, -0.0004 * Math.Cos(alpha), 2.0 + 0.0004 * Math.Sin(alpha)));
            int svP0 = sliverMesh.AppendVertex(new Vector3d(0, -4, 4));
            int svP1 = sliverMesh.AppendVertex(new Vector3d(3, -4, 4));
            int svP2 = sliverMesh.AppendVertex(new Vector3d(0, 4, 4));
            int svP3 = sliverMesh.AppendVertex(new Vector3d(3, 4, 4));
            Assert.True(sliverMesh.AppendTriangle(svU, svW, svP0) >= 0);
            Assert.True(sliverMesh.AppendTriangle(svW, svP1, svP0) >= 0);
            Assert.True(sliverMesh.AppendTriangle(svW, svU, svS) >= 0);
            Assert.True(sliverMesh.AppendTriangle(svS, svU, svP2) >= 0);
            Assert.True(sliverMesh.AppendTriangle(svP2, svP3, svS) >= 0);
            Assert.True(sliverMesh.AppendTriangle(svW, svS, svP3) >= 0);
            Assert.True(sliverMesh.AppendTriangle(svU, svP0, svP2) >= 0);
            Assert.True(sliverMesh.AppendTriangle(svW, svP3, svP1) >= 0);
            Assert.True(sliverMesh.AppendTriangle(svP0, svP1, svP2) >= 0);
            Assert.True(sliverMesh.AppendTriangle(svP1, svP3, svP2) >= 0);
            Assert.True(sliverMesh.IsClosed());
            Assert.True(MeshMeasurements.VolumeArea(sliverMesh, sliverMesh.TriangleIndices(), sliverMesh.GetVertex).x > 0);
            Vector3d evSl = sliverMesh.GetVertex(svW) - sliverMesh.GetVertex(svU);
            Vector3d eDirSl = evSl.Normalized;
            Vector3d perpDNSl = -Vector3d.AxisZ;
            Vector3d toS = sliverMesh.GetVertex(svS) - sliverMesh.GetVertex(svU);
            Vector3d inFaceS = toS - toS.Dot(eDirSl) * eDirSl;
            Vector3d toP0 = sliverMesh.GetVertex(svP0) - sliverMesh.GetVertex(svU);
            Vector3d inFaceP0 = toP0 - toP0.Dot(eDirSl) * eDirSl;
            double cosS = inFaceS.Normalized.Dot(perpDNSl);
            double cosP0 = inFaceP0.Normalized.Dot(perpDNSl);
            Assert.True(inFaceS.Length < 1e-3 * Math.Max(evSl.Length, toS.Length));
            Assert.True(cosS > cosP0 && cosS - cosP0 < 1e-3);
            var sliverOa = new OverhangAnalysis(sliverMesh) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, sliverOa.Compute());
            Assert.Single(sliverOa.UnsupportedMinima);
            Assert.Equal(2.0, sliverOa.UnsupportedMinima[0].Height, 12);

            // 9. Pit apex whose steepest non-lowest edges border down-facing faces of the pit:
            // kills the mutant where all incident edges decide instead of only the lowest edge(s).
            var pit = new DMesh3();
            pit.AppendVertex(new Vector3d(5, 2, 2));
            pit.AppendVertex(new Vector3d(3.5, 6, 5.5));
            pit.AppendVertex(new Vector3d(5, 4.5, 5.5));
            pit.AppendVertex(new Vector3d(6.5, 6, 5.5));
            pit.AppendVertex(new Vector3d(6.5, 9, 5.5));
            pit.AppendVertex(new Vector3d(3.5, 9, 5.5));
            for (int i = 0; i < 5; ++i)
                Assert.True(pit.AppendTriangle(1 + (i + 1) % 5, 1 + i, 0) >= 0);
            Assert.True(pit.AppendTriangle(1, 2, 3) >= 0);
            Assert.True(pit.AppendTriangle(1, 3, 4) >= 0);
            Assert.True(pit.AppendTriangle(1, 4, 5) >= 0);
            Assert.True(pit.IsClosed());
            Assert.True(MeshMeasurements.VolumeArea(pit, pit.TriangleIndices(), pit.GetVertex).x > 0);
            DMesh3 pitBlock = SolidOps.Difference(MakeNoSharedBox(0, 0, 0, 10, 12, 5), pit).Value;
            var pitOa = new OverhangAnalysis(pitBlock) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, pitOa.Compute());
            Assert.Empty(pitOa.UnsupportedMinima);
        }

        [Fact]
        public void MeshSlicer_ReviewRegressions_AreaParity_Modes_EdgeCases_AndParallelCancel()
        {
            // Pinned shipped defaults.
            var def = new MeshSlicer();
            Assert.Equal(100000, def.MaxSlices);
            Assert.Equal(2000000, def.MaxSegmentsPerSlice);

            // B3: Single inverted box -> emitted polygon is CCW, Area == Polygons.Sum(Area) == 4.0.
            DMesh3 invBox = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            invBox.ReverseOrientation();
            var slicer = new MeshSlicer(invBox) { SliceHeights = new[] { 1.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Equal(4.0, slicer.Layers[0].Area, 12);
            Assert.Equal(slicer.Layers[0].Polygons.Sum(p => p.Area), slicer.Layers[0].Area, 12);

            // B3: Two nested outward-oriented boxes -> united solid (outer CCW, 16, 0 holes); inward inner box -> cavity (1 hole, Area == 12).
            DMesh3 nestedOutward = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            MeshEditor.Append(nestedOutward, MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3)));
            slicer.Mesh = nestedOutward;
            slicer.SliceHeights = new[] { 2.0 };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(16.0, slicer.Layers[0].Area, 12);
            Assert.Equal(slicer.Layers[0].Polygons.Sum(p => p.Area), slicer.Layers[0].Area, 12);

            slicer.Mesh = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(12.0, slicer.Layers[0].Area, 12);
            Assert.Equal(slicer.Layers[0].Polygons.Sum(p => p.Area), slicer.Layers[0].Area, 12);

            // NB9: Failure resets PlaneFrame to Identity after a prior tilted successful run.
            slicer.Mesh = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            slicer.SliceHeights = new[] { 0.5 };
            slicer.SliceDirection = new Vector3d(1, 1, 0);
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.NotEqual(Frame3d.Identity.Z, slicer.PlaneFrame.Z);
            slicer.MaxSlices = int.MaxValue; // NB13: rejected cleanly before numSlices + 1
            Assert.Equal(MeshSlicerStatus.InvalidInput, slicer.Compute());
            Assert.Equal(Frame3d.Identity.Z, slicer.PlaneFrame.Z);

            // SliceStep mode & negative SliceDirection.
            DMesh3 tallBox = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 3, 4));
            var stepSlicer = new MeshSlicer(tallBox) { SliceStep = 1.0, SliceDirection = -Vector3d.AxisZ };
            Assert.Equal(MeshSlicerStatus.Success, stepSlicer.Compute());
            Assert.Equal(4, stepSlicer.Layers.Count);
            Assert.All(stepSlicer.Layers, l => {
                AssertValidClosedLayer(l);
                Assert.Equal(6.0, l.Area, 12);
            });

            // Empty mesh, all-horizontal mesh, zero-area sliver mesh, and single triangle.
            Assert.Equal(MeshSlicerStatus.Success, new MeshSlicer(new DMesh3()) { SliceHeights = new[] { 0.0 } }.Compute());

            var flat = new DMesh3();
            int f0 = flat.AppendVertex(new Vector3d(0, 0, 1));
            int f1 = flat.AppendVertex(new Vector3d(1, 0, 1));
            int f2 = flat.AppendVertex(new Vector3d(0, 1, 1));
            flat.AppendTriangle(f0, f1, f2);
            var flatSlicer = new MeshSlicer(flat) { SliceHeights = new[] { 1.0 } };
            Assert.Equal(MeshSlicerStatus.Success, flatSlicer.Compute());
            Assert.Empty(flatSlicer.Layers[0].Polygons);

            var sliver = new DMesh3();
            int sl0 = sliver.AppendVertex(new Vector3d(0, 0, 0));
            int sl1 = sliver.AppendVertex(new Vector3d(1, 0, 1));
            int sl2 = sliver.AppendVertex(new Vector3d(2, 0, 2));
            sliver.AppendTriangle(sl0, sl1, sl2);
            Assert.Equal(MeshSlicerStatus.OpenOrNonManifoldSlice, new MeshSlicer(sliver) { SliceHeights = new[] { 0.5 } }.Compute());

            // Saddle touching plane z = 0 (two peaks at +1, two valleys at -1 around central vertex (0,0,0)).
            var saddle = MakeBox(new Vector3d(-2, -2, -2), new Vector3d(2, 2, 0));
            MeshEditor.Append(saddle, MakeBox(new Vector3d(-2, -2, 0), new Vector3d(0, 0, 2)));
            MeshEditor.Append(saddle, MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2)));
            var saddleSlicer = new MeshSlicer(saddle) { SliceHeights = new[] { 0.0 } };
            Assert.Equal(MeshSlicerStatus.Success, saddleSlicer.Compute());
            AssertValidClosedLayer(saddleSlicer.Layers[0]);
            Assert.Equal(16.0, saddleSlicer.Layers[0].Area, 12);

            // Parallel mid-loop cancellation.
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 }.Generate().MakeDMesh();
            int polls = 0;
            var pCancel = new MeshSlicer(sphere) {
                SliceCount = 200,
                Parallel = true,
                Cancel = new ProgressCancel(() => System.Threading.Interlocked.Increment(ref polls) >= 10)
            };
            Assert.Equal(MeshSlicerStatus.Cancelled, pCancel.Compute());
        }

        [Fact]
        public void OverhangAnalysis_ReviewRegressions_DSUPlateaus_Angles_ThinPlate_AndIslands()
        {
            // B1 concrete input 1: v0 = 0, v1 = plateTol, v2 = plateTol + 8*eps (connected via non-degenerate triangles).
            double plateTol = 1e-4;
            double eps = MathUtil.Epsilon;
            var m1 = new DMesh3();
            int a0 = m1.AppendVertex(new Vector3d(0, 0, 0));
            int a1 = m1.AppendVertex(new Vector3d(1, 0, plateTol));
            int a2 = m1.AppendVertex(new Vector3d(2, 0, plateTol + 8 * eps));
            int a3 = m1.AppendVertex(new Vector3d(0.5, 1, 2.0));
            int a4 = m1.AppendVertex(new Vector3d(1.5, 1, 2.0));
            m1.AppendTriangle(a0, a1, a3);
            m1.AppendTriangle(a1, a4, a3);
            m1.AppendTriangle(a1, a2, a4);
            var oa1 = new OverhangAnalysis(m1) { BuildPlateHeight = 0.0, BuildPlateTolerance = plateTol };
            Assert.Equal(OverhangAnalysisStatus.Success, oa1.Compute());
            Assert.Empty(oa1.UnsupportedMinima);

            // B1 concrete input 2: chain v3=0, v0=1, v1=1+0.8*t, v2=1+1.6*t under tilted axis (where t = flatTolRel > 0),
            // tested across multiple vertex permutations (DSU must be strictly ID-order independent).
            Vector3d tiltedDir = new Vector3d(1, 0.3, 2).Normalized;
            Vector3d perpU = new Vector3d(0, 1, 0).Cross(tiltedDir).Normalized;
            Vector3d perpV = tiltedDir.Cross(perpU).Normalized;
            double tStep = 16.0 * MathUtil.Epsilon * 2.0 * 0.8;
            Vector3d Pt(double u, double v, double h) => u * perpU + v * perpV + h * tiltedDir;
            var chain = new DMesh3();
            int c0 = chain.AppendVertex(Pt(1, 0, 1.0));
            int c1 = chain.AppendVertex(Pt(2, 0, 1.0 + tStep));
            int c2 = chain.AppendVertex(Pt(3, 0, 1.0 + 2.0 * tStep));
            int c3 = chain.AppendVertex(Pt(0, 0, 0.0));
            int ct1 = chain.AppendVertex(Pt(0.5, 1, 2.0));
            int ct2 = chain.AppendVertex(Pt(1.5, 1, 2.0));
            int ct3 = chain.AppendVertex(Pt(2.5, 1, 2.0));
            chain.AppendTriangle(c3, c0, ct1);
            chain.AppendTriangle(c0, ct2, ct1);
            chain.AppendTriangle(c0, c1, ct2);
            chain.AppendTriangle(c1, ct3, ct2);
            chain.AppendTriangle(c1, c2, ct3);

            for (int seed = 0; seed < 5; ++seed) {
                DMesh3 perm = seed == 0 ? chain : Invariance.Permuted(chain, seed + 100);
                var oac = new OverhangAnalysis(perm) { BuildDirection = tiltedDir, BuildPlateHeight = 0.0 };
                Assert.Equal(OverhangAnalysisStatus.Success, oac.Compute());
                Assert.Empty(oac.UnsupportedMinima);
            }

            // NB5: MaxOverhangDegrees = 0 (flags bottom only, not walls) and 90 (flags zero triangles, even ceiling).
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            var oa0 = new OverhangAnalysis(box) { MaxOverhangDegrees = 0.0, ExcludeBuildPlate = false };
            Assert.Equal(OverhangAnalysisStatus.Success, oa0.Compute());
            Assert.Equal(2, oa0.OverhangTriangleIds.Count);
            var oa90 = new OverhangAnalysis(box) { MaxOverhangDegrees = 90.0, ExcludeBuildPlate = false };
            Assert.Equal(OverhangAnalysisStatus.Success, oa90.Compute());
            Assert.Empty(oa90.OverhangTriangleIds);
            Assert.Equal(0.0, oa90.OverhangFraction);

            // NB10: exact-axis thin plate at z = 1e8 keeps bottom and top faces separate (flatTolRel == 0).
            DMesh3 thinPlate = MakeBox(new Vector3d(0, 0, 1e8), new Vector3d(2, 2, 1e8 + 1e-6));
            var thinOa = new OverhangAnalysis(thinPlate) { BuildPlateHeight = 1e8 - 1.0, BuildPlateTolerance = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, thinOa.Compute());
            Assert.Single(thinOa.UnsupportedMinima);
            Assert.Equal(4, thinOa.UnsupportedMinima[0].VertexIds.Length);
            Assert.Equal(1e8, thinOa.UnsupportedMinima[0].Height);

            // Invalid inputs.
            Assert.Equal(OverhangAnalysisStatus.InvalidInput, new OverhangAnalysis(null).Compute());
            Assert.Equal(OverhangAnalysisStatus.InvalidInput, new OverhangAnalysis(box) { BuildDirection = Vector3d.Zero }.Compute());
            Assert.Equal(OverhangAnalysisStatus.InvalidInput, new OverhangAnalysis(box) { MaxOverhangDegrees = -1.0 }.Compute());
            Assert.Equal(OverhangAnalysisStatus.InvalidInput, new OverhangAnalysis(box) { MaxOverhangDegrees = 91.0 }.Compute());
            Assert.Equal(OverhangAnalysisStatus.InvalidInput, new OverhangAnalysis(box) { MaxOverhangDegrees = double.NaN }.Compute());
            Assert.Equal(OverhangAnalysisStatus.InvalidInput, new OverhangAnalysis(box) { BuildPlateHeight = double.PositiveInfinity }.Compute());
            Assert.Equal(OverhangAnalysisStatus.InvalidInput, new OverhangAnalysis(box) { BuildPlateTolerance = double.NaN }.Compute());

            // Disconnected overhang islands sorted by descending area + bowtie-touching islands (separate edge components).
            DMesh3 twoIslands = MakeBox(new Vector3d(0, 0, 2), new Vector3d(1, 1, 3));      // area 1
            MeshEditor.Append(twoIslands, MakeBox(new Vector3d(5, 0, 2), new Vector3d(7, 2, 3))); // area 4
            var iso = new OverhangAnalysis(twoIslands) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, iso.Compute());
            Assert.Equal(2, iso.OverhangIslands.Count);
            Assert.Equal(4.0, iso.OverhangIslands[0].Area, 12);
            Assert.Equal(1.0, iso.OverhangIslands[1].Area, 12);

            // Degenerate zero-area triangle far above build plate must NOT produce a phantom unsupported minimum.
            DMesh3 withDegen = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            int d0 = withDegen.AppendVertex(new Vector3d(0, 0, 10));
            int d1 = withDegen.AppendVertex(new Vector3d(1, 0, 10));
            int d2 = withDegen.AppendVertex(new Vector3d(2, 0, 10));
            withDegen.AppendTriangle(d0, d1, d2);
            var degenOa = new OverhangAnalysis(withDegen) { BuildPlateHeight = 0.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, degenOa.Compute());
            Assert.Empty(degenOa.UnsupportedMinima);
        }

        [Fact]
        public void OverhangAnalysis_TiltedBlockAtLargeCoordinates_MatchesOrigin()
        {
            // Regression for PR #4274 review point 2:
            // An L-block (base + overhanging plate) turned by 3 degrees about (1,1,0) and shifted to map
            // coordinates (4.5e5, 5.6e6) must produce the same number of unsupported minima (1) and relative heights
            // as at the origin. (3 degrees about (1,1,0) also kills the flatTolRel = 0 mutant on tilted directions.)
            DMesh3 baseAtOrigin = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 2));
            MeshEditor.Append(baseAtOrigin, MakeBox(new Vector3d(1, 0, 1), new Vector3d(3, 1, 2)));
            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1.0, 1.0, 0.0).Normalized, 3.0);
            Vector3d buildDir = rot * Vector3d.AxisZ;
            Vector3d shift = new Vector3d(4.5e5, 5.6e6, 120.0);

            var m0 = new DMesh3(baseAtOrigin);
            var mFar = new DMesh3(baseAtOrigin);
            foreach (int vid in m0.VertexIndices()) {
                Vector3d p = rot * m0.GetVertex(vid);
                m0.SetVertex(vid, p);
                mFar.SetVertex(vid, p + shift);
            }

            var oa0 = new OverhangAnalysis(m0) { BuildDirection = buildDir };
            var oaFar = new OverhangAnalysis(mFar) { BuildDirection = buildDir };
            Assert.Equal(OverhangAnalysisStatus.Success, oa0.Compute());
            Assert.Equal(OverhangAnalysisStatus.Success, oaFar.Compute());
            Assert.Single(oa0.UnsupportedMinima);
            Assert.Equal(oa0.UnsupportedMinima.Count, oaFar.UnsupportedMinima.Count);
            double shiftH = shift.Dot(buildDir.Normalized);
            for (int i = 0; i < oa0.UnsupportedMinima.Count; ++i)
                Assert.Equal(oa0.UnsupportedMinima[i].Height + shiftH, oaFar.UnsupportedMinima[i].Height, 8);
        }

        [Fact]
        public void MeshSlicer_NegativeAxesRightHanded_PyramidNoDupPoints_AndWedgePlateRule()
        {
            // Mutant killer 1: -Z / -X / -Y frames must remain right-handed (cross(Right, Up) == SliceDirection).
            DMesh3 lSolid = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 1, 2));
            MeshEditor.Append(lSolid, MakeBox(new Vector3d(0, 1, 0), new Vector3d(1, 3, 2)));
            foreach (Vector3d dir in new[] { -Vector3d.AxisX, -Vector3d.AxisY, -Vector3d.AxisZ }) {
                var slicer = new MeshSlicer(lSolid) { SliceDirection = dir, SliceCount = 3 };
                Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
                Assert.Equal(3, slicer.Layers.Count);
                Assert.Equal(0, slicer.OpenSliceCount);
                Vector3d cross = slicer.PlaneFrame.X.Cross(slicer.PlaneFrame.Y);
                Assert.True((cross - dir.Normalized).Length < 1e-12, $"Frame for {dir} is left-handed");
                foreach (var layer in slicer.Layers) {
                    Assert.True(layer.Area > 0.0);
                    foreach (var gp in layer.Polygons) {
                        var ring = gp.Outer;
                        for (int i = 0; i < ring.VertexCount; ++i) {
                            Vector2d a = ring[i], b = ring[(i + 1) % ring.VertexCount];
                            Assert.True((b - a).Length > 0.0, "Adjacent ring vertices must differ");
                        }
                    }
                }
            }

            // Mutant killer 2: plane passing directly through apex vertex of a pyramid produces no duplicate consecutive ring points.
            var pyr = new DMesh3();
            int p0 = pyr.AppendVertex(new Vector3d(0, 0, 0));
            int p1 = pyr.AppendVertex(new Vector3d(2, 0, 0));
            int p2 = pyr.AppendVertex(new Vector3d(2, 2, 0));
            int p3 = pyr.AppendVertex(new Vector3d(0, 2, 0));
            int apex = pyr.AppendVertex(new Vector3d(1, 1, 2));
            pyr.AppendTriangle(p0, p2, p1);
            pyr.AppendTriangle(p0, p3, p2);
            pyr.AppendTriangle(p0, p1, apex);
            pyr.AppendTriangle(p1, p2, apex);
            pyr.AppendTriangle(p2, p3, apex);
            pyr.AppendTriangle(p3, p0, apex);
            var pyrSlicer = new MeshSlicer(pyr) { SliceHeights = new[] { 0.0, 1.0, 2.0 } };
            Assert.Equal(MeshSlicerStatus.Success, pyrSlicer.Compute());
            Assert.Equal(0, pyrSlicer.OpenSliceCount);
            foreach (var layer in pyrSlicer.Layers) {
                foreach (var gp in layer.Polygons) {
                    for (int i = 0; i < gp.Outer.VertexCount; ++i) {
                        Vector2d a = gp.Outer[i], b = gp.Outer[(i + 1) % gp.Outer.VertexCount];
                        Assert.True((b - a).Length > 0.0, "Pyramid slice has duplicate consecutive vertex");
                    }
                }
            }

            // Mutant killer 3: wedge whose sloping underside touches the build plate along one edge (plate rule && vs ||).
            var wedge = new DMesh3();
            int w0 = wedge.AppendVertex(new Vector3d(0, 0, 0));
            int w1 = wedge.AppendVertex(new Vector3d(0, 1, 0));
            int w2 = wedge.AppendVertex(new Vector3d(2, 0, 0.4));
            int w3 = wedge.AppendVertex(new Vector3d(2, 1, 0.4));
            int w4 = wedge.AppendVertex(new Vector3d(2, 0, 1.4));
            int w5 = wedge.AppendVertex(new Vector3d(2, 1, 1.4));
            // Sloping underside faces downward (~78.7 deg overhang from vertical) and touches z=0 only at edge w0-w1
            wedge.AppendTriangle(w0, w3, w2);
            wedge.AppendTriangle(w0, w1, w3);
            // Back vertical face (+X)
            wedge.AppendTriangle(w2, w5, w4);
            wedge.AppendTriangle(w2, w3, w5);
            // Top face (+Z)
            wedge.AppendTriangle(w0, w4, w5);
            wedge.AppendTriangle(w0, w5, w1);
            // Two side caps (-Y and +Y)
            wedge.AppendTriangle(w0, w2, w4);
            wedge.AppendTriangle(w1, w5, w3);
            var wOa = new OverhangAnalysis(wedge) { BuildDirection = Vector3d.AxisZ, BuildPlateHeight = 0.0, MaxOverhangDegrees = 45.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, wOa.Compute());
            Assert.Equal(2, wOa.OverhangTriangleIds.Count);
        }

        [Fact]
        public void MeshSlicer_GridBoxMiddleSlice_HasNoRepeatedPoints()
        {
            // Mutant killer: repeated points kept in a ring.
            // GridBox3Generator with EdgeVertices = 3 cut at its middle height has 8 distinct boundary points
            // (16 if duplicate consecutive points are kept).
            DMesh3 gridBox = new GridBox3Generator { EdgeVertices = 3 }.Generate().MakeDMesh();
            var slicer = new MeshSlicer(gridBox) { SliceHeights = new[] { 0.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Single(slicer.Layers);
            Assert.Equal(0, slicer.OpenSliceCount);
            Assert.Single(slicer.Layers[0].Polygons);
            Polygon2d ring = slicer.Layers[0].Polygons[0].Outer;
            Assert.Equal(8, ring.VertexCount);
            for (int i = 0; i < ring.VertexCount; ++i) {
                Vector2d a = ring[i], b = ring[(i + 1) % ring.VertexCount];
                Assert.True((b - a).Length > 0.0, "Adjacent ring vertices must differ");
            }
        }

        [Fact]
        public void OverhangAnalysis_ThinPlateFarFromOrigin_AxisExactMinimumHas4Vertices()
        {
            // Mutant killer: flatness tolerance used on exact coordinate axes too.
            // A plate 2 x 2 x 1e-8 at z = 1e7 beside a box of side 2 around the origin has a bottom minimum
            // with 4 vertices (8 if top and bottom merge under a nonzero axis flatness tolerance).
            DMesh3 mesh = MakeBox(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            MeshEditor.Append(mesh, MakeBox(new Vector3d(10, -1, 1e7), new Vector3d(12, 1, 1e7 + 1e-8)));
            var oa = new OverhangAnalysis(mesh) { BuildDirection = Vector3d.AxisZ, BuildPlateHeight = -1.0 };
            Assert.Equal(OverhangAnalysisStatus.Success, oa.Compute());
            Assert.Single(oa.UnsupportedMinima);
            Assert.Equal(4, oa.UnsupportedMinima[0].VertexIds.Length);
        }
    }
}
