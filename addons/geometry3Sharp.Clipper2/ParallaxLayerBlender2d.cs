// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using g3;

namespace g3.Clipper2
{
    /// <summary>
    /// Input silhouette polygons for a single parallax depth layer.
    /// </summary>
    public sealed class ParallaxLayerInput
    {
        /// <summary> Caller-defined identifier preserved on output records. </summary>
        public int LayerId { get; }

        /// <summary> Closed polygons (holes allowed) occupying this parallax layer. </summary>
        public IReadOnlyList<GeneralPolygon2d> Shapes { get; }

        /// <summary> Creates a parallax layer descriptor. </summary>
        /// <param name="layerId">Caller-defined identifier for the layer.</param>
        /// <param name="shapes">Silhouette polygons belonging to the layer.</param>
        /// <exception cref="ArgumentNullException"><paramref name="shapes"/> is null.</exception>
        public ParallaxLayerInput(int layerId, IReadOnlyList<GeneralPolygon2d> shapes)
        {
            LayerId = layerId;
            Shapes = shapes ?? throw new ArgumentNullException(nameof(shapes));
        }
    }

    /// <summary>
    /// Overdraw-culled geometry and area summary for one parallax layer.
    /// </summary>
    public sealed class VisibleParallaxLayer
    {
        /// <summary> Identifier copied from the corresponding <see cref="ParallaxLayerInput"/>. </summary>
        public int LayerId { get; }

        /// <summary> Visible polygons remaining after subtracting occluding front layers. </summary>
        public IReadOnlyList<GeneralPolygon2d> VisibleShapes { get; }

        /// <summary> Unioned area of this layer's input polygons before culling. </summary>
        public double OriginalArea { get; }

        /// <summary> Area of <see cref="VisibleShapes"/> remaining after culling. </summary>
        public double VisibleArea { get; }

        internal VisibleParallaxLayer(int layerId, IReadOnlyList<GeneralPolygon2d> visibleShapes, double originalArea, double visibleArea)
        {
            LayerId = layerId;
            VisibleShapes = visibleShapes;
            OriginalArea = originalArea;
            VisibleArea = visibleArea;
        }
    }

    /// <summary>
    /// Overlap geometry and optional cross-fade triangulation between a front and back parallax layer.
    /// </summary>
    public sealed class ParallaxTransitionZone
    {
        /// <summary> Identifier of the foreground (occluding) layer. </summary>
        public int FrontLayerId { get; }

        /// <summary> Identifier of the background (occluded) layer. </summary>
        public int BackLayerId { get; }

        /// <summary> Exact overlap polygons between the (optionally expanded) front layer and the back layer. </summary>
        public IReadOnlyList<GeneralPolygon2d> OverlapRegions { get; }

        /// <summary>
        /// Optional XY-plane triangulation of <see cref="OverlapRegions"/> with per-vertex grayscale colors
        /// <c>(w, w, w)</c> where <c>w = d_back / (d_front + d_back)</c> lies in <c>[0, 1]</c>, smoothly ramping from
        /// the back-exposed boundary (<c>0</c>) to the front-exposed boundary (<c>1</c>). Null when overlap is empty.
        /// </summary>
        public DMesh3? BlendMesh { get; }

        internal ParallaxTransitionZone(int frontLayerId, int backLayerId, IReadOnlyList<GeneralPolygon2d> overlapRegions, DMesh3? blendMesh)
        {
            FrontLayerId = frontLayerId;
            BackLayerId = backLayerId;
            OverlapRegions = overlapRegions;
            BlendMesh = blendMesh;
        }
    }

    /// <summary>
    /// Exact 2D parallax overdraw culling and overlap transition-mask generation built on <see cref="Clipper2Polygons"/>.
    /// </summary>
    /// <remarks>
    /// All layers in a call share a single power-of-two <see cref="ClipperFrame"/>, ensuring exact boundary alignment,
    /// zero sliver overdraw when <c>skirtOverlapMargin == 0</c>, deterministic single-threaded execution, and bit-identical
    /// results under power-of-two scaling.
    /// </remarks>
    public static class ParallaxLayerBlender2d
    {
        /// <summary>
        /// Subtracts the accumulated union of foreground layers from each subsequent layer to eliminate hidden overdraw.
        /// </summary>
        /// <param name="layersFrontToBack">Parallax layers ordered from nearest (index 0) to farthest.</param>
        /// <param name="skirtOverlapMargin">
        /// Non-negative distance to inset the accumulated front occluder before subtracting, leaving a tucked overlap skirt
        /// beneath front silhouettes to prevent hairline rendering seams.
        /// </param>
        /// <param name="options">Optional Clipper2 configuration; when <see cref="Clipper2Options.Frame"/> is null a shared frame is fitted across all layers.</param>
        /// <returns>One <see cref="VisibleParallaxLayer"/> per input layer, in the same front-to-back order.</returns>
        /// <exception cref="ArgumentNullException"><paramref name="layersFrontToBack"/> or any layer entry is null.</exception>
        /// <exception cref="ArgumentException">A margin is negative/non-finite or a polygon coordinate is non-finite.</exception>
        /// <exception cref="InvalidOperationException">An underlying Clipper2 operation failed.</exception>
        public static IReadOnlyList<VisibleParallaxLayer> ComputeVisibleRegions(
            IReadOnlyList<ParallaxLayerInput> layersFrontToBack,
            double skirtOverlapMargin = 0.0,
            Clipper2Options? options = null)
        {
            if (layersFrontToBack == null)
                throw new ArgumentNullException(nameof(layersFrontToBack));
            if (!MathUtil.IsFinite(skirtOverlapMargin) || skirtOverlapMargin < 0.0)
                throw new ArgumentException("skirtOverlapMargin must be finite and non-negative.", nameof(skirtOverlapMargin));

            var results = new List<VisibleParallaxLayer>(layersFrontToBack.Count);
            if (layersFrontToBack.Count == 0)
                return results;

            var bounds = AxisAlignedBox2d.Empty;
            for (int i = 0; i < layersFrontToBack.Count; ++i) {
                ParallaxLayerInput layer = layersFrontToBack[i] ?? throw new ArgumentNullException(nameof(layersFrontToBack), $"Layer at index {i} is null.");
                AccumulateBoundsAndValidate(layer.Shapes, ref bounds);
            }

            if (bounds.Min.x > bounds.Max.x) {
                for (int i = 0; i < layersFrontToBack.Count; ++i)
                    results.Add(new VisibleParallaxLayer(layersFrontToBack[i].LayerId, Array.Empty<GeneralPolygon2d>(), 0.0, 0.0));
                return results;
            }

            Clipper2Options baseOpts = options ?? new Clipper2Options();
            ValidateOptions(baseOpts);
            Clipper2Options opts = BuildSharedOptions(baseOpts, bounds, 0.0);
            var accumulatedFront = new List<GeneralPolygon2d>();

            for (int i = 0; i < layersFrontToBack.Count; ++i) {
                ParallaxLayerInput layer = layersFrontToBack[i];
                Clipper2Result layerUnion = EnsureOk(Clipper2Polygons.Union(layer.Shapes, null, opts), $"Layer {layer.LayerId} union");
                double originalArea = SumArea(layerUnion.Polygons);

                List<GeneralPolygon2d> visible;
                if (i == 0 || accumulatedFront.Count == 0 || layerUnion.Polygons.Count == 0) {
                    visible = layerUnion.Polygons;
                } else if (skirtOverlapMargin > 0.0) {
                    // Guard against huge margins overflowing long inside ClipperOffset: an inset >= half the smallest extent is empty.
                    var accBounds = AxisAlignedBox2d.Empty;
                    AccumulateBounds(accumulatedFront, ref accBounds);
                    double halfW = 0.5 * accBounds.Max.x - 0.5 * accBounds.Min.x;
                    double halfH = 0.5 * accBounds.Max.y - 0.5 * accBounds.Min.y;
                    double minHalfDim = halfW < halfH ? halfW : halfH;
                    if (!(skirtOverlapMargin < minHalfDim)) {
                        visible = layerUnion.Polygons;
                    } else {
                        Clipper2Result occluder = EnsureOk(Clipper2Polygons.Offset(accumulatedFront, -skirtOverlapMargin, opts), $"Layer {layer.LayerId} occluder inset");
                        if (occluder.Polygons.Count == 0) {
                            visible = layerUnion.Polygons;
                        } else {
                            Clipper2Result diff = EnsureOk(Clipper2Polygons.Difference(layerUnion.Polygons, occluder.Polygons, opts), $"Layer {layer.LayerId} difference");
                            visible = diff.Polygons;
                        }
                    }
                } else {
                    Clipper2Result diff = EnsureOk(Clipper2Polygons.Difference(layerUnion.Polygons, accumulatedFront, opts), $"Layer {layer.LayerId} difference");
                    visible = diff.Polygons;
                }

                results.Add(new VisibleParallaxLayer(layer.LayerId, visible, originalArea, SumArea(visible)));

                if (layerUnion.Polygons.Count > 0) {
                    if (accumulatedFront.Count == 0) {
                        accumulatedFront = new List<GeneralPolygon2d>(layerUnion.Polygons);
                    } else {
                        Clipper2Result nextFront = EnsureOk(Clipper2Polygons.Union(accumulatedFront, layerUnion.Polygons, opts), $"Accumulated union at layer {layer.LayerId}");
                        accumulatedFront = nextFront.Polygons;
                    }
                }
            }

            return results;
        }

        /// <summary>
        /// Computes the overlap region between a foreground and background layer and builds a triangulated
        /// cross-fade mesh whose grayscale vertex colors transition from <c>0</c> (back-exposed boundary) to <c>1</c> (front-exposed boundary).
        /// </summary>
        /// <param name="frontLayer">Foreground parallax layer.</param>
        /// <param name="backLayer">Background parallax layer.</param>
        /// <param name="transitionWidth">
        /// Optional width to expand the front layer by <c>transitionWidth / 2</c> before intersecting with the back layer.
        /// </param>
        /// <param name="meshEdgeLength">
        /// Optional target edge length for <see cref="QualityMesh2"/> refinement of <see cref="ParallaxTransitionZone.BlendMesh"/>.
        /// When 0, builds a constrained Delaunay triangulation without interior refinement.
        /// </param>
        /// <param name="options">Optional Clipper2 configuration; when <see cref="Clipper2Options.Frame"/> is null a shared frame is fitted across both layers.</param>
        /// <returns>The computed <see cref="ParallaxTransitionZone"/> (<see cref="ParallaxTransitionZone.BlendMesh"/> is null only when overlap is empty).</returns>
        /// <exception cref="ArgumentNullException"><paramref name="frontLayer"/> or <paramref name="backLayer"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">An option such as <c>PrecisionBits</c> or <paramref name="meshEdgeLength"/> is out of representable range (underflow/overflow).</exception>
        /// <exception cref="ArgumentException">A numeric parameter is negative/non-finite, an option is invalid, or a polygon coordinate is non-finite.</exception>
        /// <exception cref="InvalidOperationException">An underlying Clipper2 operation failed, overlap triangulation failed, or <see cref="QualityMesh2"/> hit its Steiner limit.</exception>
        public static ParallaxTransitionZone ComputeTransitionMask(
            ParallaxLayerInput frontLayer,
            ParallaxLayerInput backLayer,
            double transitionWidth = 0.0,
            double meshEdgeLength = 0.0,
            Clipper2Options? options = null)
        {
            if (frontLayer == null)
                throw new ArgumentNullException(nameof(frontLayer));
            if (backLayer == null)
                throw new ArgumentNullException(nameof(backLayer));
            if (!MathUtil.IsFinite(transitionWidth) || transitionWidth < 0.0)
                throw new ArgumentException("transitionWidth must be finite and non-negative.", nameof(transitionWidth));
            if (!MathUtil.IsFinite(meshEdgeLength) || meshEdgeLength < 0.0)
                throw new ArgumentException("meshEdgeLength must be finite and non-negative.", nameof(meshEdgeLength));

            var bounds = AxisAlignedBox2d.Empty;
            AccumulateBoundsAndValidate(frontLayer.Shapes, ref bounds);
            AccumulateBoundsAndValidate(backLayer.Shapes, ref bounds);

            if (bounds.Min.x > bounds.Max.x)
                return new ParallaxTransitionZone(frontLayer.LayerId, backLayer.LayerId, Array.Empty<GeneralPolygon2d>(), null);

            Clipper2Options baseOpts = options ?? new Clipper2Options();
            ValidateOptions(baseOpts);
            double margin = 0.5 * transitionWidth * MarginFactor(baseOpts);
            Clipper2Options opts = BuildSharedOptions(baseOpts, bounds, margin);

            Clipper2Result frontUnion = EnsureOk(Clipper2Polygons.Union(frontLayer.Shapes, null, opts), $"Front layer {frontLayer.LayerId} union");
            Clipper2Result backUnion = EnsureOk(Clipper2Polygons.Union(backLayer.Shapes, null, opts), $"Back layer {backLayer.LayerId} union");
            if (frontUnion.Polygons.Count == 0 || backUnion.Polygons.Count == 0)
                return new ParallaxTransitionZone(frontLayer.LayerId, backLayer.LayerId, Array.Empty<GeneralPolygon2d>(), null);

            List<GeneralPolygon2d> effectiveFront = frontUnion.Polygons;
            if (transitionWidth > 0.0) {
                Clipper2Result expanded = EnsureOk(Clipper2Polygons.Offset(frontUnion.Polygons, 0.5 * transitionWidth, opts), $"Front layer {frontLayer.LayerId} transition offset");
                effectiveFront = expanded.Polygons;
                if (effectiveFront.Count == 0)
                    return new ParallaxTransitionZone(frontLayer.LayerId, backLayer.LayerId, Array.Empty<GeneralPolygon2d>(), null);
            }

            Clipper2Result overlap = EnsureOk(Clipper2Polygons.Intersection(effectiveFront, backUnion.Polygons, opts), "Transition overlap intersection");
            if (overlap.Polygons.Count == 0)
                return new ParallaxTransitionZone(frontLayer.LayerId, backLayer.LayerId, overlap.Polygons, null);

            DMesh3 blendMesh = BuildBlendMesh(overlap.Polygons, effectiveFront, backUnion.Polygons, meshEdgeLength, opts.Frame!.Value);
            return new ParallaxTransitionZone(frontLayer.LayerId, backLayer.LayerId, overlap.Polygons, blendMesh);
        }

        static DMesh3 BuildBlendMesh(
            List<GeneralPolygon2d> overlap,
            List<GeneralPolygon2d> effectiveFront,
            List<GeneralPolygon2d> backPolygons,
            double meshEdgeLength,
            ClipperFrame frame)
        {
            var overlapBounds = AxisAlignedBox2d.Empty;
            AccumulateBounds(overlap, ref overlapBounds);
            if (overlapBounds.Min.x > overlapBounds.Max.x)
                throw new InvalidOperationException("ParallaxLayerBlender2d: non-empty overlap has empty bounds.");

            double width = overlapBounds.Width;
            double height = overlapBounds.Height;
            double extent = width > height ? width : height;
            if (!(extent > 0.0) || !MathUtil.IsFinite(extent))
                throw new InvalidOperationException($"ParallaxLayerBlender2d: non-empty overlap has degenerate or non-finite extent ({extent}).");

            // Clamp exponent into [-1022, 1022] so both scale and invScale are normal finite positive powers of two.
            int exp = ClipperFrame.CeilExponent(extent);
            if (exp < -1022) exp = -1022;
            else if (exp > 1022) exp = 1022;
            double scale = ClipperFrame.PowerOfTwo(exp);
            double invScale = ClipperFrame.PowerOfTwo(-exp);
            if (!(scale > 0.0) || !(invScale > 0.0) || !MathUtil.IsFinite(scale) || !MathUtil.IsFinite(invScale))
                throw new InvalidOperationException($"ParallaxLayerBlender2d: overlap extent {extent} cannot be normalized for triangulation.");

            Vector2d origin = new Vector2d(
                0.5 * overlapBounds.Min.x + 0.5 * overlapBounds.Max.x,
                0.5 * overlapBounds.Min.y + 0.5 * overlapBounds.Max.y);

            var points = new List<Vector2d>();
            var rings = new List<Mesh2Ring>();
            for (int p = 0; p < overlap.Count; ++p) {
                GeneralPolygon2d gp = overlap[p];
                if (gp.Outer == null || gp.Outer.VertexCount < 3)
                    continue;
                AddRing(gp.Outer, false, origin, invScale, points, rings);
                for (int h = 0; h < gp.Holes.Count; ++h) {
                    if (gp.Holes[h] != null && gp.Holes[h].VertexCount >= 3)
                        AddRing(gp.Holes[h], true, origin, invScale, points, rings);
                }
            }
            if (rings.Count == 0)
                throw new InvalidOperationException("ParallaxLayerBlender2d: non-empty overlap contains no valid closed rings.");

            var input = new ConstrainedMesh2Input {
                Points = points,
                Rings = rings
            };

            ConstrainedTriangulation2Result triResult;
            if (meshEdgeLength > 0.0) {
                double localH = meshEdgeLength * invScale;
                if (!(localH > 0.0) || !MathUtil.IsFinite(localH))
                    throw new ArgumentOutOfRangeException(nameof(meshEdgeLength), $"Effective meshEdgeLength ({meshEdgeLength}) underflows or overflows relative to overlap extent ({extent}).");
                double maxArea = (Math.Sqrt(3.0) * 0.25) * localH * localH;
                if (!(maxArea > 0.0) || !MathUtil.IsFinite(maxArea))
                    throw new ArgumentOutOfRangeException(nameof(meshEdgeLength), $"Derived maximum triangle area for meshEdgeLength ({meshEdgeLength}) underflows or overflows.");

                int segCount = 0;
                for (int r = 0; r < rings.Count; ++r)
                    segCount += rings[r].Vertices.Length;
                double defaultSteinerLimit = 10.0 * (points.Count + segCount) + 100000.0;
                double localArea = SumLocalArea(overlap, origin, invScale);
                if (localArea / maxArea > 2.0 * (points.Count + defaultSteinerLimit) + 4.0)
                    throw new InvalidOperationException($"ParallaxLayerBlender2d: meshEdgeLength ({meshEdgeLength}) is too fine for the default Steiner limit.");

                var qm = new QualityMesh2 {
                    MinAngle = 20.0,
                    MaxArea = maxArea,
                    Conforming = false
                };
                triResult = qm.Compute(input);
            } else {
                triResult = new ConstrainedDelaunayMesh2().Compute(input);
            }

            if (triResult.Status != Triangulation2Status.Success || triResult.Mesh == null)
                throw new InvalidOperationException("ParallaxLayerBlender2d: overlap triangulation failed: " + (triResult.FailureDetail ?? triResult.Status.ToString()));
            if (triResult.Mesh.SteinerLimitReached)
                throw new InvalidOperationException("ParallaxLayerBlender2d: overlap triangulation hit SteinerLimit before meeting meshEdgeLength.");

            ConstrainedMesh2 cmesh = triResult.Mesh;
            if (cmesh.TriangleCount == 0)
                throw new InvalidOperationException("ParallaxLayerBlender2d: overlap triangulation produced zero triangles.");

            // Classify exposed seam segments and compute distances in the normalized (origin, invScale) frame
            // so extreme coordinates (e.g. 2^540 or 2^-540) never overflow/underflow squared distances.
            var frontAllSegs = CollectBoundarySegmentsLocal(effectiveFront, origin, invScale);
            var backAllSegs = CollectBoundarySegmentsLocal(backPolygons, origin, invScale);
            var overlapSegs = CollectBoundarySegmentsLocal(overlap, origin, invScale);
            double localSeamEps = Math.Max(4.0 * (frame.Resolution * invScale), 1e-11 * (extent * invScale));

            var frontSeam = new List<(Vector2d a, Vector2d b)>();
            var backSeam = new List<(Vector2d a, Vector2d b)>();
            for (int i = 0; i < overlapSegs.Count; ++i) {
                var seg = overlapSegs[i];
                Vector2d mid = new Vector2d(0.5 * seg.a.x + 0.5 * seg.b.x, 0.5 * seg.a.y + 0.5 * seg.b.y);
                double df = DistanceToSegments(mid, frontAllSegs);
                double db = DistanceToSegments(mid, backAllSegs);
                bool onFront = df <= localSeamEps;
                bool onBack = db <= localSeamEps;
                if (onBack && !onFront)
                    backSeam.Add(seg);
                else if (onFront && !onBack)
                    frontSeam.Add(seg);
            }

            // Fallback when one layer strictly contains the other so neither seam overlaps the other's boundary.
            if (frontSeam.Count == 0)
                frontSeam = frontAllSegs;
            if (backSeam.Count == 0)
                backSeam = backAllSegs;

            var mesh = new DMesh3(false, true, false, false);
            for (int v = 0; v < cmesh.Vertices.Count; ++v) {
                Vector2d lv = cmesh.Vertices[v];
                double df = DistanceToSegments(lv, frontSeam);
                double db = DistanceToSegments(lv, backSeam);
                double denom = df + db;
                double w = denom > 0.0 ? db / denom : 0.5;
                if (!(w >= 0.0)) w = 0.0;
                else if (w > 1.0) w = 1.0;
                float wf = (float)w;
                Vector2d wp = new Vector2d(origin.x + lv.x * scale, origin.y + lv.y * scale);
                int vid = mesh.AppendVertex(new Vector3d(wp.x, wp.y, 0.0));
                mesh.SetVertexColor(vid, new Vector3f(wf, wf, wf));
            }
            for (int t = 0; t < cmesh.TriangleCount; ++t) {
                Index3i tri = cmesh.Triangles[t];
                int tid = mesh.AppendTriangle(tri);
                if (tid < 0)
                    throw new InvalidOperationException($"ParallaxLayerBlender2d: failed to append triangle {t} ({tid}).");
            }
            return mesh;
        }

        static void AddRing(Polygon2d poly, bool isHole, Vector2d origin, double invScale, List<Vector2d> points, List<Mesh2Ring> rings)
        {
            int start = points.Count;
            int count = poly.VertexCount;
            var indices = new int[count];
            for (int i = 0; i < count; ++i) {
                Vector2d v = poly[i];
                double lx = (v.x - origin.x) * invScale;
                double ly = (v.y - origin.y) * invScale;
                points.Add(new Vector2d(lx == 0.0 ? 0.0 : lx, ly == 0.0 ? 0.0 : ly));
                indices[i] = start + i;
            }
            rings.Add(new Mesh2Ring(indices, hole: isHole));
        }

        static List<(Vector2d a, Vector2d b)> CollectBoundarySegmentsLocal(List<GeneralPolygon2d> polygons, Vector2d origin, double invScale)
        {
            var segs = new List<(Vector2d a, Vector2d b)>();
            for (int i = 0; i < polygons.Count; ++i) {
                GeneralPolygon2d gp = polygons[i];
                if (gp.Outer != null)
                    AppendRingSegmentsLocal(gp.Outer, origin, invScale, segs);
                for (int h = 0; h < gp.Holes.Count; ++h) {
                    if (gp.Holes[h] != null)
                        AppendRingSegmentsLocal(gp.Holes[h], origin, invScale, segs);
                }
            }
            return segs;
        }

        static void AppendRingSegmentsLocal(Polygon2d ring, Vector2d origin, double invScale, List<(Vector2d a, Vector2d b)> segs)
        {
            int count = ring.VertexCount;
            if (count < 2)
                return;
            for (int i = 0; i < count; ++i) {
                Vector2d va = ring[i];
                Vector2d vb = ring[i + 1 == count ? 0 : i + 1];
                Vector2d a = new Vector2d((va.x - origin.x) * invScale, (va.y - origin.y) * invScale);
                Vector2d b = new Vector2d((vb.x - origin.x) * invScale, (vb.y - origin.y) * invScale);
                if (a.x != b.x || a.y != b.y)
                    segs.Add((a, b));
            }
        }

        static double DistanceToSegments(Vector2d p, List<(Vector2d a, Vector2d b)> segments)
        {
            if (segments.Count == 0)
                return 0.0;
            double bestSq = double.PositiveInfinity;
            for (int i = 0; i < segments.Count; ++i) {
                var seg = segments[i];
                double dx = seg.b.x - seg.a.x;
                double dy = seg.b.y - seg.a.y;
                double len2 = dx * dx + dy * dy;
                double u = len2 > 0.0 ? ((p.x - seg.a.x) * dx + (p.y - seg.a.y) * dy) / len2 : 0.0;
                if (!(u > 0.0)) u = 0.0;
                else if (u > 1.0) u = 1.0;
                double qx = seg.a.x + u * dx - p.x;
                double qy = seg.a.y + u * dy - p.y;
                double d2 = qx * qx + qy * qy;
                if (d2 < bestSq)
                    bestSq = d2;
            }
            return Math.Sqrt(bestSq);
        }

        static double SumLocalArea(List<GeneralPolygon2d> polygons, Vector2d origin, double invScale)
        {
            double total = 0.0;
            for (int i = 0; i < polygons.Count; ++i) {
                GeneralPolygon2d gp = polygons[i];
                if (gp.Outer == null)
                    continue;
                double area = RingLocalArea(gp.Outer, origin, invScale);
                for (int h = 0; h < gp.Holes.Count; ++h) {
                    if (gp.Holes[h] != null)
                        area -= RingLocalArea(gp.Holes[h], origin, invScale);
                }
                total += area;
            }
            return Math.Max(0.0, total);
        }

        static double RingLocalArea(Polygon2d ring, Vector2d origin, double invScale)
        {
            int n = ring.VertexCount;
            if (n < 3)
                return 0.0;
            double sum = 0.0;
            for (int i = 0; i < n; ++i) {
                Vector2d va = ring[i];
                Vector2d vb = ring[i + 1 == n ? 0 : i + 1];
                double ax = (va.x - origin.x) * invScale, ay = (va.y - origin.y) * invScale;
                double bx = (vb.x - origin.x) * invScale, by = (vb.y - origin.y) * invScale;
                sum += ax * by - ay * bx;
            }
            return Math.Abs(sum) * 0.5;
        }

        static void AccumulateBoundsAndValidate(IReadOnlyList<GeneralPolygon2d> shapes, ref AxisAlignedBox2d bounds)
        {
            for (int i = 0; i < shapes.Count; ++i) {
                GeneralPolygon2d? gp = shapes[i];
                if (gp == null)
                    continue;
                if (gp.Outer != null)
                    AccumulateRingBoundsAndValidate(gp.Outer, ref bounds);
                for (int h = 0; h < gp.Holes.Count; ++h) {
                    if (gp.Holes[h] != null)
                        AccumulateRingBoundsAndValidate(gp.Holes[h], ref bounds);
                }
            }
        }

        static void AccumulateRingBoundsAndValidate(Polygon2d ring, ref AxisAlignedBox2d bounds)
        {
            for (int i = 0; i < ring.VertexCount; ++i) {
                Vector2d v = ring[i];
                if (!ClipperFrame.IsFinite(v.x) || !ClipperFrame.IsFinite(v.y))
                    throw new ArgumentException("Polygon contains a non-finite coordinate.");
                bounds.Contain(v);
            }
        }

        static void AccumulateBounds(List<GeneralPolygon2d> shapes, ref AxisAlignedBox2d bounds)
        {
            for (int i = 0; i < shapes.Count; ++i) {
                GeneralPolygon2d gp = shapes[i];
                if (gp.Outer != null) {
                    for (int k = 0; k < gp.Outer.VertexCount; ++k)
                        bounds.Contain(gp.Outer[k]);
                }
                for (int h = 0; h < gp.Holes.Count; ++h) {
                    Polygon2d hole = gp.Holes[h];
                    for (int k = 0; k < hole.VertexCount; ++k)
                        bounds.Contain(hole[k]);
                }
            }
        }

        static void ValidateOptions(Clipper2Options options)
        {
            if (options.Frame.HasValue) {
                ClipperFrame f = options.Frame.Value;
                if (!(f.Scale > 0.0) || !ClipperFrame.IsFinite(f.Scale) || !ClipperFrame.IsFinite(1.0 / f.Scale)
                    || !ClipperFrame.IsFinite(f.Origin.x) || !ClipperFrame.IsFinite(f.Origin.y)) {
                    throw new ArgumentException("Frame scale must be positive, finite, and non-subnormal with a finite origin.", nameof(options));
                }
            } else if (options.PrecisionBits < ClipperFrame.MinPrecisionBits || options.PrecisionBits > ClipperFrame.MaxPrecisionBits) {
                throw new ArgumentOutOfRangeException(nameof(options), $"PrecisionBits must be in [{ClipperFrame.MinPrecisionBits}, {ClipperFrame.MaxPrecisionBits}].");
            }
            if (!Enum.IsDefined(typeof(FillRule), options.FillRule))
                throw new ArgumentException("Unknown FillRule.", nameof(options));
            if (!Enum.IsDefined(typeof(JoinType), options.JoinType))
                throw new ArgumentException("Unknown JoinType.", nameof(options));
            if (!Enum.IsDefined(typeof(EndType), options.EndType))
                throw new ArgumentException("Unknown EndType.", nameof(options));
            if (!ClipperFrame.IsFinite(options.MiterLimit) || options.MiterLimit < 1.0)
                throw new ArgumentException("MiterLimit must be finite and at least 1.", nameof(options));
            if (!ClipperFrame.IsFinite(options.ArcTolerance) || options.ArcTolerance < 0.0)
                throw new ArgumentException("ArcTolerance must be finite and non-negative.", nameof(options));
        }

        static Clipper2Options BuildSharedOptions(Clipper2Options baseOpts, AxisAlignedBox2d bounds, double margin)
        {
            ClipperFrame frame;
            if (baseOpts.Frame.HasValue) {
                frame = baseOpts.Frame.Value;
            } else if (!ClipperFrame.ForBounds(bounds, margin, baseOpts.PrecisionBits, out frame)) {
                throw new ArgumentException("Input bounds exceed representable ClipperFrame range.");
            }
            return new Clipper2Options {
                FillRule = baseOpts.FillRule,
                PrecisionBits = baseOpts.PrecisionBits,
                Frame = frame,
                PreserveCollinear = baseOpts.PreserveCollinear,
                SinglePointInnerJoin = baseOpts.SinglePointInnerJoin,
                JoinType = baseOpts.JoinType,
                EndType = baseOpts.EndType,
                MiterLimit = baseOpts.MiterLimit,
                ArcTolerance = baseOpts.ArcTolerance
            };
        }

        static double MarginFactor(Clipper2Options options)
            => options.JoinType == JoinType.Miter ? Math.Max(Math.Min(options.MiterLimit, Clipper2Options.MaxMiterLimit), 1.5) : 1.5;

        static double SumArea(IReadOnlyList<GeneralPolygon2d> polygons)
        {
            double total = 0.0;
            for (int i = 0; i < polygons.Count; ++i)
                total += polygons[i].Area;
            return total;
        }

        static Clipper2Result EnsureOk(Clipper2Result result, string stage)
        {
            if (!result.Ok)
                throw new InvalidOperationException($"ParallaxLayerBlender2d ({stage}) failed: {result.Status}: {result.Error}");
            return result;
        }
    }
}
