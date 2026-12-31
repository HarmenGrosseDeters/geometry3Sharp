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

        static void AssertValidBlendMesh(DMesh3 mesh, double scale = 1.0)
        {
            Assert.True(mesh.TriangleCount > 0);
            Assert.True(mesh.HasVertexColors);
            double invScale = scale > 0.0 ? 1.0 / scale : 1.0;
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
                double abx = (b.x - a.x) * invScale, aby = (b.y - a.y) * invScale;
                double acx = (c.x - a.x) * invScale, acy = (c.y - a.y) * invScale;
                double area2 = abx * acy - aby * acx;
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

            // Pairwise intersection of visible regions must be empty (zero overdraw).
            for (int i = 0; i < zero.Count; ++i) {
                for (int j = i + 1; j < zero.Count; ++j) {
                    Clipper2Result inter = Clipper2Polygons.Intersection(zero[i].VisibleShapes, zero[j].VisibleShapes);
                    Assert.True(inter.Ok, inter.Error);
                    Assert.True(inter.Area <= 1e-10, $"layers {i} and {j} overlap by {inter.Area}");
                }
            }

            IReadOnlyList<VisibleParallaxLayer> smallSkirt = ParallaxLayerBlender2d.ComputeVisibleRegions(layers, skirtOverlapMargin: 0.25);
            IReadOnlyList<VisibleParallaxLayer> largeSkirt = ParallaxLayerBlender2d.ComputeVisibleRegions(layers, skirtOverlapMargin: 0.75);

            for (int i = 0; i < layers.Length; ++i) {
                Assert.True(smallSkirt[i].VisibleArea >= zero[i].VisibleArea - 1e-10);
                Assert.True(largeSkirt[i].VisibleArea >= smallSkirt[i].VisibleArea - 1e-10);
                Assert.True(largeSkirt[i].VisibleArea <= largeSkirt[i].OriginalArea + 1e-10);
            }
            Assert.True(smallSkirt[1].VisibleArea > zero[1].VisibleArea);
            Assert.True(largeSkirt[1].VisibleArea > smallSkirt[1].VisibleArea);

            // Huge skirt margins must never overflow ClipperOffset and leave the full back layer visible.
            foreach (double bigMargin in new[] { 5.0, 1e10, 1e308 }) {
                IReadOnlyList<VisibleParallaxLayer> hugeSkirt = ParallaxLayerBlender2d.ComputeVisibleRegions(layers, skirtOverlapMargin: bigMargin);
                Assert.Equal(hugeSkirt[1].OriginalArea, hugeSkirt[1].VisibleArea, 10);
                Assert.Equal(hugeSkirt[2].OriginalArea, hugeSkirt[2].VisibleArea, 10);
            }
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
        public void ComputeTransitionMask_TouchingWidth_Disjoint_Contained_Identical_Holes_AndCW()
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

            // Identical layers produce uniform 0.5 weights across the overlap mesh.
            ParallaxTransitionZone same = ParallaxLayerBlender2d.ComputeTransitionMask(backdrop, backdrop, transitionWidth: 0.0, meshEdgeLength: 1.0);
            AssertValidBlendMesh(same.BlendMesh!);
            foreach (int vid in same.BlendMesh!.VertexIndices())
                Assert.Equal(0.5f, same.BlendMesh.GetVertexColor(vid).x);

            // Layers with holes and CW outer rings preserve exact area and valid BlendMesh.
            var outerCw = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(0, 8), new Vector2d(8, 8), new Vector2d(8, 0) });
            var hole = new Polygon2d(new[] { new Vector2d(2, 2), new Vector2d(6, 2), new Vector2d(6, 6), new Vector2d(2, 6) });
            var withHole = new GeneralPolygon2d(outerCw);
            withHole.AddHole(hole, false, false);
            var layerHole = new ParallaxLayerInput(6, new[] { withHole });
            var half = new ParallaxLayerInput(7, new[] { Rect(4, 0, 10, 8) });
            var vis = ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { layerHole, half });
            Assert.Equal(48.0, vis[0].VisibleArea, 9); // 64 - 16
            Assert.Equal(24.0, vis[1].VisibleArea, 9); // 48 - (32 - 8)
            ParallaxTransitionZone holeZone = ParallaxLayerBlender2d.ComputeTransitionMask(layerHole, half, transitionWidth: 0.0, meshEdgeLength: 0.75);
            Assert.Equal(24.0, holeZone.OverlapRegions.Sum(p => p.Area), 9);
            AssertValidBlendMesh(holeZone.BlendMesh!);
        }

        static double Pow2(int exp) => BitConverter.Int64BitsToDouble(((long)(exp + 1023)) << 52);

        [Fact]
        public void ExtremeScales_2PowMinus540_2Pow540_AndNearMaxDouble_StayFiniteAndValid()
        {
            var baseFront = new ParallaxLayerInput(0, new[] { Rect(-0.75, -0.75, 0.25, 0.75) });
            var baseBack = new ParallaxLayerInput(1, new[] { Rect(-0.25, -0.75, 0.75, 0.75) });

            // 2^-540 and 2^540 must produce valid finite BlendMesh colors (no underflow-to-0.5 or overflow-to-NaN).
            foreach (double scale in new[] { Pow2(-540), Pow2(540) }) {
                var sf = new ParallaxLayerInput(0, baseFront.Shapes.Select(p => Scaled(p, scale)).ToArray());
                var sb = new ParallaxLayerInput(1, baseBack.Shapes.Select(p => Scaled(p, scale)).ToArray());
                var vis = ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { sf, sb }, skirtOverlapMargin: 0.05 * scale);
                Assert.Equal(2, vis.Count);
                Assert.True(vis[1].VisibleShapes.Count > 0);

                ParallaxTransitionZone tz = ParallaxLayerBlender2d.ComputeTransitionMask(sf, sb, transitionWidth: 0.0, meshEdgeLength: 0.25 * scale);
                Assert.NotNull(tz.BlendMesh);
                AssertValidBlendMesh(tz.BlendMesh!, scale);

                foreach (int vid in tz.BlendMesh!.VertexIndices()) {
                    Vector3d p = tz.BlendMesh.GetVertex(vid);
                    double expected = (p.x / scale + 0.25) / 0.5;
                    float w = tz.BlendMesh.GetVertexColor(vid).x;
                    Assert.True(Math.Abs(w - expected) < 1e-5, $"scale={scale}: p={p}, w={w}, expected={expected}");
                }
            }

            // [-0.75 * 2^1022, 0.75 * 2^1022] exercises the exp == 1023 normalization cap (must not collapse to null).
            double huge = Pow2(1022);
            var hf = new ParallaxLayerInput(0, baseFront.Shapes.Select(p => Scaled(p, huge)).ToArray());
            var hb = new ParallaxLayerInput(1, baseBack.Shapes.Select(p => Scaled(p, huge)).ToArray());
            ParallaxTransitionZone hz = ParallaxLayerBlender2d.ComputeTransitionMask(hf, hb, transitionWidth: 0.0, meshEdgeLength: 0.0);
            Assert.NotNull(hz.BlendMesh);
            AssertValidBlendMesh(hz.BlendMesh!, huge);
        }

        [Fact]
        public void ComputeVisibleAndTransition_SimilarityAll2D_Pow2BitIdentical_AndDeterminism()
        {
            var baseFront = new ParallaxLayerInput(0, new[] { Rect(0, 0, 6, 4) });
            var baseBack = new ParallaxLayerInput(1, new[] { Rect(4, 1, 10, 5) });

            var v0 = ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { baseFront, baseBack }, skirtOverlapMargin: 0.25);
            var t0 = ParallaxLayerBlender2d.ComputeTransitionMask(baseFront, baseBack, transitionWidth: 0.5, meshEdgeLength: 0.5);

            // Repeatability check across both VisibleRegions and TransitionMask.
            var vRepeat = ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { baseFront, baseBack }, skirtOverlapMargin: 0.25);
            Assert.Equal(BitConverter.DoubleToInt64Bits(v0[1].VisibleArea), BitConverter.DoubleToInt64Bits(vRepeat[1].VisibleArea));
            var tRepeat = ParallaxLayerBlender2d.ComputeTransitionMask(baseFront, baseBack, transitionWidth: 0.5, meshEdgeLength: 0.5);
            Assert.Equal(t0.BlendMesh!.VertexCount, tRepeat.BlendMesh!.VertexCount);
            Assert.Equal(t0.BlendMesh.TriangleCount, tRepeat.BlendMesh.TriangleCount);
            foreach (int vid in t0.BlendMesh.VertexIndices()) {
                Assert.Equal(t0.BlendMesh.GetVertex(vid), tRepeat.BlendMesh.GetVertex(vid));
                Assert.Equal(t0.BlendMesh.GetVertexColor(vid), tRepeat.BlendMesh.GetVertexColor(vid));
            }

            GeneralPolygon2d MapPoly(GeneralPolygon2d g, Similarity s)
            {
                var copy = new GeneralPolygon2d(g);
                copy.Transform(s.Apply2d);
                return copy;
            }

            foreach (Similarity sim in Similarity.All2D()) {
                var sf = new ParallaxLayerInput(0, baseFront.Shapes.Select(p => MapPoly(p, sim)).ToArray());
                var sb = new ParallaxLayerInput(1, baseBack.Shapes.Select(p => MapPoly(p, sim)).ToArray());
                var vs = ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { sf, sb }, skirtOverlapMargin: 0.25 * sim.Scale);
                var ts = ParallaxLayerBlender2d.ComputeTransitionMask(sf, sb, transitionWidth: 0.5 * sim.Scale, meshEdgeLength: 0.5 * sim.Scale);
                AssertValidBlendMesh(ts.BlendMesh!, sim.Scale);

                if (sim.IsExact) {
                    Assert.Equal(v0[1].VisibleShapes.Count, vs[1].VisibleShapes.Count);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(v0[1].VisibleArea * sim.Scale * sim.Scale), BitConverter.DoubleToInt64Bits(vs[1].VisibleArea));
                    Assert.Equal(t0.BlendMesh.VertexCount, ts.BlendMesh!.VertexCount);
                    Assert.Equal(t0.BlendMesh.TriangleCount, ts.BlendMesh.TriangleCount);
                    foreach (int vid in t0.BlendMesh.VertexIndices()) {
                        Vector3d p0 = t0.BlendMesh.GetVertex(vid);
                        Vector3d ps = ts.BlendMesh.GetVertex(vid);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(p0.x * sim.Scale), BitConverter.DoubleToInt64Bits(ps.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(p0.y * sim.Scale), BitConverter.DoubleToInt64Bits(ps.y));
                        Assert.Equal(t0.BlendMesh.GetVertexColor(vid), ts.BlendMesh.GetVertexColor(vid));
                    }
                } else {
                    double area0 = v0[1].VisibleArea * sim.Scale * sim.Scale;
                    Assert.True(Math.Abs(vs[1].VisibleArea - area0) <= 1e-4 * area0, $"{sim.Name}: {vs[1].VisibleArea} vs {area0}");
                }
            }
        }

        [Fact]
        public void InvalidInputs_EmptyShapes_ExplicitFrame_AndMeshEdgeLengthGuards()
        {
            var valid = new ParallaxLayerInput(0, new[] { Rect(0, 0, 2, 2) });
            var validBack = new ParallaxLayerInput(1, new[] { Rect(1, 0, 3, 2) });
            var bad = new ParallaxLayerInput(1, new[] {
                new GeneralPolygon2d(new Polygon2d(new[] {
                    new Vector2d(0, 0), new Vector2d(double.NaN, 0), new Vector2d(1, 1)
                }))
            });

            // Empty layer list and empty shapes.
            Assert.Empty(ParallaxLayerBlender2d.ComputeVisibleRegions(Array.Empty<ParallaxLayerInput>()));
            var emptyLayer = new ParallaxLayerInput(9, Array.Empty<GeneralPolygon2d>());
            var emptyRes = ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { emptyLayer });
            Assert.Single(emptyRes);
            Assert.Equal(0.0, emptyRes[0].VisibleArea);
            Assert.Null(ParallaxLayerBlender2d.ComputeTransitionMask(emptyLayer, valid).BlendMesh);

            // Null layer entry.
            Assert.Throws<ArgumentNullException>(() => ParallaxLayerBlender2d.ComputeVisibleRegions(new ParallaxLayerInput[] { null! }));

            // Explicit options.Frame succeeds and keeps results valid.
            var frameOpts = new Clipper2Options { Frame = new ClipperFrame(Vector2d.Zero, 1024.0) };
            var framed = ParallaxLayerBlender2d.ComputeTransitionMask(valid, validBack, options: frameOpts);
            Assert.Equal(2.0, framed.OverlapRegions.Sum(p => p.Area), 9);
            AssertValidBlendMesh(framed.BlendMesh!);

            // Invalid options report the offending parameter directly.
            var badMiter = new Clipper2Options { MiterLimit = double.NaN };
            var miterEx = Assert.Throws<ArgumentException>(() => ParallaxLayerBlender2d.ComputeTransitionMask(valid, validBack, options: badMiter));
            Assert.Contains("MiterLimit", miterEx.Message);
            Assert.Throws<ArgumentOutOfRangeException>(() => ParallaxLayerBlender2d.ComputeVisibleRegions(new[] { valid }, options: new Clipper2Options { PrecisionBits = 4 }));

            // meshEdgeLength underflow, overflow, and Steiner-limit impossibility.
            Assert.Throws<ArgumentOutOfRangeException>(() => ParallaxLayerBlender2d.ComputeTransitionMask(valid, validBack, meshEdgeLength: 1e-200));
            Assert.Throws<ArgumentOutOfRangeException>(() => ParallaxLayerBlender2d.ComputeTransitionMask(valid, validBack, meshEdgeLength: 1e300));
            Assert.Throws<InvalidOperationException>(() => ParallaxLayerBlender2d.ComputeTransitionMask(valid, validBack, meshEdgeLength: 1e-100));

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
