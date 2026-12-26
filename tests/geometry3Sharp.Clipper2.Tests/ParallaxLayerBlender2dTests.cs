using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.Clipper2;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ParallaxLayerBlender2dTests
    {
        static GeneralPolygon2d Rect(double x0, double y0, double x1, double y1)
        {
            return new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1)
            }));
        }

        static GeneralPolygon2d Scaled(GeneralPolygon2d poly, double scale)
        {
            var copy = new GeneralPolygon2d(poly);
            copy.Scale(new Vector2d(scale, scale), Vector2d.Zero);
            return copy;
        }

        static void AssertValidBlendMesh(DMesh3 mesh)
        {
            Assert.True(mesh.TriangleCount > 0);
            Assert.True(mesh.HasVertexColors);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                Vector3f c = mesh.GetVertexColor(vid);
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z));
                Assert.Equal(0.0, p.z);
                Assert.True(MathUtil.IsFinite(c.x) && MathUtil.IsFinite(c.y) && MathUtil.IsFinite(c.z));
                Assert.Equal(c.x, c.y);
                Assert.Equal(c.x, c.z);
                Assert.InRange(c.x, 0.0f, 1.0f);
            }
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                double area2 = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                Assert.True(area2 > 0.0, $"triangle {tid} has non-positive +Z area2={area2}");
            }
        }

        [Fact]
        public void ComputeVisibleRegions_StackedLayers_ZeroOverdrawAndMonotonicSkirt()
        {
            var layers = new[] {
                new ParallaxLayerInput(10, new[] { Rect(0, 0, 6, 4) }),
                new ParallaxLayerInput(20, new[] { Rect(3, 1, 10, 6) }),
                new ParallaxLayerInput(30, new[] { Rect(1, 2, 12, 8) })
            };

            Clipper2Result totalUnion = Clipper2Polygons.Union(layers.SelectMany(l => l.Shapes));
            Assert.True(totalUnion.Ok, totalUnion.Error);

            IReadOnlyList<VisibleParallaxLayer> zero = ParallaxLayerBlender2d.ComputeVisibleRegions(layers, skirtOverlapMargin: 0.0);
            Assert.Equal(3, zero.Count);
            Assert.Equal(new[] { 10, 20, 30 }, zero.Select(l => l.LayerId));
            Assert.Equal(24.0, zero[0].OriginalArea, 10);
            Assert.Equal(24.0, zero[0].VisibleArea, 10);
            double sumVisible = zero.Sum(l => l.VisibleArea);
            Assert.Equal(totalUnion.Area, sumVisible, 8);
            Assert.True(zero[1].VisibleArea < zero[1].OriginalArea);
            Assert.True(zero[2].VisibleArea < zero[2].OriginalArea);

            IReadOnlyList<VisibleParallaxLayer> smallSkirt = ParallaxLayerBlender2d.ComputeVisibleRegions(layers, skirtOverlapMargin: 0.25);
            IReadOnlyList<VisibleParallaxLayer> largeSkirt = ParallaxLayerBlender2d.ComputeVisibleRegions(layers, skirtOverlapMargin: 0.75);

            for (int i = 0; i < layers.Length; ++i) {
                Assert.True(smallSkirt[i].VisibleArea >= zero[i].VisibleArea - 1e-10);
                Assert.True(largeSkirt[i].VisibleArea >= smallSkirt[i].VisibleArea - 1e-10);
                Assert.True(largeSkirt[i].VisibleArea <= largeSkirt[i].OriginalArea + 1e-10);
            }
            Assert.True(smallSkirt[1].VisibleArea > zero[1].VisibleArea);
            Assert.True(largeSkirt[1].VisibleArea > smallSkirt[1].VisibleArea);

            // Margin larger than half the front height leaves the entire back layer visible.
            IReadOnlyList<VisibleParallaxLayer> hugeSkirt = ParallaxLayerBlender2d.ComputeVisibleRegions(layers, skirtOverlapMargin: 5.0);
            Assert.Equal(hugeSkirt[1].OriginalArea, hugeSkirt[1].VisibleArea, 10);
            Assert.Equal(hugeSkirt[2].OriginalArea, hugeSkirt[2].VisibleArea, 10);
        }

        [Fact]
        public void ComputeTransitionMask_OverlappingRectangles_ExactAreaAndSmoothWeights()
        {
            var front = new ParallaxLayerInput(1, new[] { Rect(0, 0, 6, 4) });
            var back = new ParallaxLayerInput(2, new[] { Rect(4, 0, 10, 4) });

            ParallaxTransitionZone zone = ParallaxLayerBlender2d.ComputeTransitionMask(front, back, transitionWidth: 0.0, meshEdgeLength: 0.5);
            Assert.Equal(1, zone.FrontLayerId);
            Assert.Equal(2, zone.BackLayerId);
            Assert.Equal(8.0, zone.OverlapRegions.Sum(p => p.Area), 9);
            Assert.NotNull(zone.BlendMesh);
            AssertValidBlendMesh(zone.BlendMesh!);

            foreach (int vid in zone.BlendMesh!.VertexIndices()) {
                Vector3d p = zone.BlendMesh.GetVertex(vid);
                float w = zone.BlendMesh.GetVertexColor(vid).x;
                double expected = (p.x - 4.0) / 2.0;
                Assert.True(Math.Abs(w - expected) < 1e-5, $"vertex {p}: got weight {w}, expected {expected}");
            }
        }

        [Fact]
        public void ComputeTransitionMask_TouchingWidth_Disjoint_AndContainedIsland()
        {
            // Touching layers expanded by transitionWidth = 1.0 -> overlap strip width 0.5, area 2.0.
            var frontTouch = new ParallaxLayerInput(1, new[] { Rect(0, 0, 4, 4) });
            var backTouch = new ParallaxLayerInput(2, new[] { Rect(4, 0, 8, 4) });
            ParallaxTransitionZone band = ParallaxLayerBlender2d.ComputeTransitionMask(frontTouch, backTouch, transitionWidth: 1.0, meshEdgeLength: 0.25);
            Assert.Equal(2.0, band.OverlapRegions.Sum(p => p.Area), 4);
            Assert.NotNull(band.BlendMesh);
            AssertValidBlendMesh(band.BlendMesh!);

            // Disjoint layers with zero width -> empty overlap and null mesh.
            var farBack = new ParallaxLayerInput(3, new[] { Rect(10, 0, 14, 4) });
            ParallaxTransitionZone empty = ParallaxLayerBlender2d.ComputeTransitionMask(frontTouch, farBack, transitionWidth: 0.0);
            Assert.Empty(empty.OverlapRegions);
            Assert.Null(empty.BlendMesh);

            // Front island wholly inside back layer triggers fallback seam cleanly.
            var island = new ParallaxLayerInput(4, new[] { Rect(2, 2, 4, 4) });
            var backdrop = new ParallaxLayerInput(5, new[] { Rect(0, 0, 8, 8) });
            ParallaxTransitionZone nested = ParallaxLayerBlender2d.ComputeTransitionMask(island, backdrop, transitionWidth: 0.0, meshEdgeLength: 0.5);
            Assert.Equal(4.0, nested.OverlapRegions.Sum(p => p.Area), 9);
            Assert.NotNull(nested.BlendMesh);
            AssertValidBlendMesh(nested.BlendMesh!);
        }

        [Fact]
        public void ComputeVisibleAndTransition_Pow2ScaleInvariance_AndDeterminism()
        {
            var baseFront = new ParallaxLayerInput(0, new[] { Rect(0, 0, 6, 4) });
            var baseBack = new ParallaxLayerInput(1, new[] { Rect(4, 1, 10, 5) });

            var v0 = ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { baseFront, baseBack }, skirtOverlapMargin: 0.25);
            var t0 = ParallaxLayerBlender2d.ComputeTransitionMask(baseFront, baseBack, transitionWidth: 0.5, meshEdgeLength: 0.5);

            // Repeat for determinism check.
            var vRepeat = ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { baseFront, baseBack }, skirtOverlapMargin: 0.25);
            Assert.Equal(BitConverter.DoubleToInt64Bits(v0[1].VisibleArea), BitConverter.DoubleToInt64Bits(vRepeat[1].VisibleArea));

            foreach (double scale in new[] { 1.0 / 1024.0, 1024.0 }) {
                var sf = new ParallaxLayerInput(0, baseFront.Shapes.Select(p => Scaled(p, scale)).ToArray());
                var sb = new ParallaxLayerInput(1, baseBack.Shapes.Select(p => Scaled(p, scale)).ToArray());

                var vs = ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { sf, sb }, skirtOverlapMargin: 0.25 * scale);
                Assert.Equal(v0[1].VisibleShapes.Count, vs[1].VisibleShapes.Count);
                Assert.Equal(BitConverter.DoubleToInt64Bits(v0[1].VisibleArea * scale * scale), BitConverter.DoubleToInt64Bits(vs[1].VisibleArea));

                var ts = ParallaxLayerBlender2d.ComputeTransitionMask(sf, sb, transitionWidth: 0.5 * scale, meshEdgeLength: 0.5 * scale);
                Assert.Equal(t0.BlendMesh!.VertexCount, ts.BlendMesh!.VertexCount);
                Assert.Equal(t0.BlendMesh.TriangleCount, ts.BlendMesh.TriangleCount);
                foreach (int vid in t0.BlendMesh.VertexIndices())
                    Assert.Equal(t0.BlendMesh.GetVertexColor(vid), ts.BlendMesh.GetVertexColor(vid));
            }
        }

        [Fact]
        public void InvalidInputs_ThrowArgumentExceptions()
        {
            var valid = new ParallaxLayerInput(0, new[] { Rect(0, 0, 2, 2) });
            var bad = new ParallaxLayerInput(1, new[] {
                new GeneralPolygon2d(new Polygon2d(new[] {
                    new Vector2d(0, 0), new Vector2d(double.NaN, 0), new Vector2d(1, 1)
                }))
            });

            Assert.Throws<ArgumentNullException>(() => ParallaxLayerBlender2d.ComputeVisibleRegions(null!));
            Assert.Throws<ArgumentException>(() => ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { valid }, skirtOverlapMargin: -0.1));
            Assert.Throws<ArgumentException>(() => ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { bad }));
            Assert.Throws<ArgumentNullException>(() => ParallaxLayerBlender2d.ComputeTransitionMask(null!, valid));
            Assert.Throws<ArgumentNullException>(() => ParallaxLayerBlender2d.ComputeTransitionMask(valid, null!));
            Assert.Throws<ArgumentException>(() => ParallaxLayerBlender2d.ComputeTransitionMask(valid, valid, transitionWidth: -1.0));
            Assert.Throws<ArgumentException>(() => ParallaxLayerBlender2d.ComputeTransitionMask(valid, valid, meshEdgeLength: double.PositiveInfinity));
            Assert.Throws<ArgumentException>(() => ParallaxLayerBlender2d.ComputeTransitionMask(bad, valid));
        }
    }
}
