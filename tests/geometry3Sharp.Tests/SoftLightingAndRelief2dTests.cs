using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class SoftLightingAndRelief2dTests
    {
        static Polygon2d Square(double minX, double minY, double size)
        {
            return new Polygon2d(new[] {
                new Vector2d(minX, minY),
                new Vector2d(minX + size, minY),
                new Vector2d(minX + size, minY + size),
                new Vector2d(minX, minY + size)
            });
        }

        static Polygon2d CwSquare(double minX, double minY, double size)
        {
            return new Polygon2d(new[] {
                new Vector2d(minX, minY),
                new Vector2d(minX, minY + size),
                new Vector2d(minX + size, minY + size),
                new Vector2d(minX + size, minY)
            });
        }

        static GeneralPolygon2d SquareWithHole(double size = 4.0, double holeOffset = 1.5, double holeSize = 1.0)
        {
            var gp = new GeneralPolygon2d(Square(0, 0, size));
            gp.AddHole(CwSquare(holeOffset, holeOffset, holeSize), bCheckContainment: true, bCheckOrientation: true);
            return gp;
        }

        static GeneralPolygon2d LShape(double s = 2.0)
        {
            return new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2 * s, 0), new Vector2d(2 * s, s),
                new Vector2d(s, s), new Vector2d(s, 2 * s), new Vector2d(0, 2 * s)
            }));
        }

        static GeneralPolygon2d Transform2D(GeneralPolygon2d poly, Similarity s)
        {
            var outer = new Polygon2d(poly.Outer.Vertices.Select(s.Apply2d));
            var res = new GeneralPolygon2d(outer);
            foreach (Polygon2d h in poly.Holes)
                res.AddHole(new Polygon2d(h.Vertices.Select(s.Apply2d)), bCheckContainment: false, bCheckOrientation: false);
            return res;
        }

        static ConstrainedMesh2 BuildRoomWithPillar(Similarity sim = null)
        {
            sim ??= Similarity.Identity;
            var pts = new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                new Vector2d(4, 4), new Vector2d(6, 4), new Vector2d(6, 6), new Vector2d(4, 6)
            }.Select(sim.Apply2d).ToList();
            var input = new ConstrainedMesh2Input { Points = pts };
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            input.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, hole: true));
            ConstrainedTriangulation2Result r = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, r.Status);
            return r.Mesh;
        }

        static ConstrainedMesh2 BuildRoomWithTwoPillars()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] {
                new Vector2d(0, 0), new Vector2d(12, 0), new Vector2d(12, 10), new Vector2d(0, 10),
                new Vector2d(3, 4), new Vector2d(4.5, 4), new Vector2d(4.5, 6), new Vector2d(3, 6),
                new Vector2d(7, 2.5), new Vector2d(8.5, 2.5), new Vector2d(8.5, 4.2), new Vector2d(7, 4.2)
            });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            input.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, hole: true));
            input.Rings.Add(new Mesh2Ring(new[] { 8, 9, 10, 11 }, hole: true));
            ConstrainedTriangulation2Result r = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, r.Status);
            return r.Mesh;
        }

        static double PointToSegmentDist(Vector2d p, Vector2d a, Vector2d b)
        {
            Vector2d ab = b - a;
            double len2 = ab.LengthSquared;
            double t = len2 > 0 ? Math.Max(0.0, Math.Min(1.0, (p - a).Dot(ab) / len2)) : 0.0;
            return (p - (a + t * ab)).Length;
        }

        static double DistanceToPolygonBoundary(Vector2d p, GeneralPolygon2d poly)
        {
            double best = double.PositiveInfinity;
            void CheckRing(Polygon2d r)
            {
                for (int i = 0; i < r.VertexCount; ++i)
                    best = Math.Min(best, PointToSegmentDist(p, r[i], r[(i + 1) % r.VertexCount]));
            }
            CheckRing(poly.Outer);
            foreach (Polygon2d h in poly.Holes) CheckRing(h);
            return best;
        }

        // =========================================================================
        // PolygonGradient2d
        // =========================================================================

        [Fact]
        public void PolygonGradient2d_SquareOfSide2_ExactMaxDepthBoundaryAndCenter()
        {
            var sq = Square(0, 0, 2.0);
            var grad = new PolygonGradient2d {
                Polygon = sq,
                TargetEdgeLength = 0.0,
                UseStraightSkeletonMaxDepth = true
            };
            Assert.True(grad.Compute(), grad.Error);
            Assert.Equal(PolygonGradientStatus.Success, grad.Status);
            Assert.Equal(1.0, grad.MaxDepth, 12);
            for (int i = 0; i < grad.Mesh.Vertices.Count; ++i) {
                Assert.Equal(0.0, grad.BoundaryDistances[i]);
                Assert.Equal(0.0, grad.NormalizedDepths[i]);
                Assert.Equal(1.0, grad.InwardNormals[i].Length, 12);
                Vector2d toCenter = new Vector2d(1, 1) - grad.Mesh.Vertices[i];
                Assert.True(grad.InwardNormals[i].Dot(toCenter) > 0.99);
            }

            // Refine interior so depth varies smoothly to ~1.0 near center
            grad.TargetEdgeLength = 0.35;
            grad.UseStraightSkeletonMaxDepth = true;
            Assert.True(grad.Compute(), grad.Error);
            Assert.Equal(1.0, grad.MaxDepth, 12);
            int interiorCount = 0;
            double maxDist = 0.0;
            var gp = new GeneralPolygon2d(sq);
            for (int i = 0; i < grad.Mesh.Vertices.Count; ++i) {
                Vector2d p = grad.Mesh.Vertices[i];
                double expected = DistanceToPolygonBoundary(p, gp);
                Assert.Equal(expected, grad.BoundaryDistances[i], 10);
                Assert.Equal(Math.Min(1.0, grad.BoundaryDistances[i] / grad.MaxDepth), grad.NormalizedDepths[i], 12);
                Assert.Equal(1.0, grad.InwardNormals[i].Length, 12);
                if (grad.BoundaryDistances[i] > 0.0) {
                    interiorCount++;
                    maxDist = Math.Max(maxDist, grad.BoundaryDistances[i]);
                    Assert.True(grad.NormalizedDepths[i] > 0.0 && grad.NormalizedDepths[i] <= 1.0);
                }
            }
            Assert.True(interiorCount > 0);
            Assert.True(maxDist > 0.85, $"expected interior vertex near center, maxDist={maxDist}");

            DMesh3 shaded = grad.ToShadedMesh2d(uvScale: 0.5);
            Assert.NotNull(shaded);
            Assert.True(Invariance.AllFinite(shaded));
            Assert.True(shaded.HasVertexNormals && shaded.HasVertexUVs && shaded.HasVertexColors && shaded.HasTriangleGroups);
            Assert.Equal(grad.Mesh.TriangleCount, shaded.TriangleCount);
            foreach (int vid in shaded.VertexIndices()) {
                Vector3d v = shaded.GetVertex(vid);
                Assert.Equal(0.0, v.z);
                Assert.Equal(new Vector3f(0f, 0f, 1f), shaded.GetVertexNormal(vid));
                Vector2f uv = shaded.GetVertexUV(vid);
                Assert.InRange(Math.Abs(uv.x - v.x * 0.5), 0.0, 1e-5);
                Assert.InRange(Math.Abs(uv.y - v.y * 0.5), 0.0, 1e-5);
                Vector3f c = shaded.GetVertexColor(vid);
                Assert.InRange(c.x, 0f, 1f);
                Assert.InRange(c.y, 0f, 1f);
                Assert.InRange(c.z, 0f, 1f);
            }
        }

        [Fact]
        public void PolygonGradient2d_HoleAndReversedInput_InwardNormalsPointIntoDomain()
        {
            // Reverse outer (CW) and hole (CCW) to verify internal normalization without mutating caller input
            var outer = CwSquare(0, 0, 6.0);
            var hole = Square(2.0, 2.0, 2.0);
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole, bCheckContainment: true, bCheckOrientation: true);
            Vector2d outer0Before = outer[0];
            bool outerCwBefore = outer.IsClockwise;

            var grad = new PolygonGradient2d {
                GeneralPolygon = gp,
                TargetEdgeLength = 1.0,
                UseStraightSkeletonMaxDepth = false
            };
            Assert.True(grad.Compute(), grad.Error);
            Assert.Equal(outer0Before, outer[0]);
            Assert.Equal(outerCwBefore, outer.IsClockwise);
            Assert.True(grad.MaxDepth > 0.0);
            Assert.Equal(grad.BoundaryDistances.Max(), grad.MaxDepth, 12);

            for (int i = 0; i < grad.Mesh.Vertices.Count; ++i) {
                Vector2d p = grad.Mesh.Vertices[i];
                Vector2d n = grad.InwardNormals[i];
                Assert.Equal(1.0, n.Length, 12);
                if (grad.BoundaryDistances[i] == 0.0) {
                    // Stepping slightly along inward normal must stay inside the domain
                    Assert.True(grad.Mesh.TryLocate(p + 1e-3 * n, out _), $"boundary normal leaked at {p} with n={n}");
                } else {
                    Assert.Equal(DistanceToPolygonBoundary(p, gp), grad.BoundaryDistances[i], 10);
                }
            }
        }

        [Fact]
        public void PolygonGradient2d_LargeBoundaryUsesQuadtree_MatchesBruteForce()
        {
            const int n = 40;
            var ring = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                double a = 2.0 * Math.PI * i / n;
                double r = (i % 2 == 0) ? 5.0 : 4.2;
                ring[i] = new Vector2d(r * Math.Cos(a), r * Math.Sin(a));
            }
            var poly = new Polygon2d(ring);
            var gp = new GeneralPolygon2d(poly);
            var grad = new PolygonGradient2d {
                Polygon = poly,
                TargetEdgeLength = 1.5,
                UseStraightSkeletonMaxDepth = false
            };
            Assert.True(grad.Compute(), grad.Error);
            for (int i = 0; i < grad.Mesh.Vertices.Count; ++i) {
                double expected = DistanceToPolygonBoundary(grad.Mesh.Vertices[i], gp);
                Assert.Equal(expected, grad.BoundaryDistances[i], 10);
            }
        }

        [Fact]
        public void PolygonGradient2d_InvarianceReuseInvalidAndCancel()
        {
            var basePoly = SquareWithHole();
            var baseline = new PolygonGradient2d {
                GeneralPolygon = basePoly,
                TargetEdgeLength = 0.0,
                UseStraightSkeletonMaxDepth = true
            };
            Assert.True(baseline.Compute(), baseline.Error);

            foreach (Similarity s in Similarity.All2D()) {
                var g = new PolygonGradient2d {
                    GeneralPolygon = Transform2D(basePoly, s),
                    TargetEdgeLength = 0.0,
                    UseStraightSkeletonMaxDepth = true
                };
                Assert.True(g.Compute(), s.Name + ": " + g.Error);
                Assert.Equal(baseline.Mesh.Vertices.Count, g.Mesh.Vertices.Count);
                Assert.Equal(baseline.Mesh.TriangleCount, g.Mesh.TriangleCount);
                if (s.IsExact) {
                    Assert.Equal(baseline.MaxDepth * s.Scale, g.MaxDepth);
                    for (int i = 0; i < baseline.Mesh.Vertices.Count; ++i) {
                        Assert.Equal(baseline.BoundaryDistances[i] * s.Scale, g.BoundaryDistances[i]);
                        Assert.Equal(baseline.NormalizedDepths[i], g.NormalizedDepths[i]);
                        Assert.Equal(baseline.InwardNormals[i], g.InwardNormals[i]);
                    }
                } else {
                    Assert.Equal(baseline.MaxDepth * s.Scale, g.MaxDepth, 6);
                }
            }

            // Reuse: second valid call and then invalid call clear previous outputs
            var reusable = new PolygonGradient2d { Polygon = Square(0, 0, 2.0), TargetEdgeLength = 0.0 };
            Assert.True(reusable.Compute());
            Assert.Equal(1.0, reusable.MaxDepth, 12);
            reusable.Polygon = Square(0, 0, 4.0);
            Assert.True(reusable.Compute());
            Assert.Equal(2.0, reusable.MaxDepth, 12);
            reusable.TargetEdgeLength = -1.0;
            Assert.False(reusable.Compute());
            Assert.Equal(PolygonGradientStatus.InvalidInput, reusable.Status);
            Assert.Null(reusable.Mesh);
            Assert.Null(reusable.ToShadedMesh2d());

            // Pre-cancelled
            using var cts = new CancellationTokenSource();
            cts.Cancel();
            var cancelled = new PolygonGradient2d { Polygon = Square(0, 0, 2.0), Cancellation = cts.Token };
            Assert.False(cancelled.Compute());
            Assert.Equal(PolygonGradientStatus.Cancelled, cancelled.Status);

            // Null / degenerate
            Assert.False(new PolygonGradient2d().Compute());
            Assert.False(new PolygonGradient2d {
                Polygon = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0) })
            }.Compute());
            Assert.Throws<ArgumentException>(() => reusable.ToShadedMesh2d(double.NaN));
        }

        // =========================================================================
        // SoftVisibility2d
        // =========================================================================

        [Fact]
        public void SoftVisibility2d_RoomWithPillar_WedgesStrictlyClippedInsideWalls()
        {
            ConstrainedMesh2 room = BuildRoomWithPillar();
            var softVis = new SoftVisibility2d(room);
            SoftVisibility2dResult res = softVis.Compute(new Vector2d(2, 5), lightRadius: 0.5);
            Assert.True(res.Ok);
            Assert.NotNull(res.HardPolygon);
            Assert.True(res.Penumbras.Count >= 2, $"expected >= 2 penumbra wedges, got {res.Penumbras.Count}");
            Assert.Contains(res.Penumbras, w => w.IsLeftSide);
            Assert.Contains(res.Penumbras, w => !w.IsLeftSide);

            foreach (PenumbraWedge2d w in res.Penumbras) {
                Assert.True(w.ClippedVertices.Length >= 3);
                Assert.Equal(w.ClippedVertices.Length, w.Intensities.Length);
                Assert.Equal(0.5, w.Intensities[0], 12);
                Assert.Equal(w.IsLeftSide ? 1.0 : 0.0, w.Intensities[1], 12);
                Assert.Equal(w.IsLeftSide ? 0.0 : 1.0, w.Intensities[w.Intensities.Length - 1], 12);
                Assert.True(new Polygon2d(w.ClippedVertices).SignedArea > 0.0);

                for (int k = 0; k < w.ClippedVertices.Length; ++k) {
                    Vector2d v = w.ClippedVertices[k];
                    Assert.True(room.TryLocate(v, out _), $"penumbra vertex {v} leaked outside mesh");
                    Assert.InRange(w.Intensities[k], 0.0, 1.0);
                    if (k > 0) {
                        Assert.True(room.TryLocate(0.5 * (w.Corner + v), out _), $"wedge ray midpoint leaked");
                        Assert.True(room.TryLocate(w.Corner + 0.9 * (v - w.Corner), out _), $"wedge ray 90% leaked");
                    }
                }
            }

            DMesh3 lm = res.ToLightMesh2d();
            Assert.NotNull(lm);
            Assert.True(Invariance.AllFinite(lm));
            Assert.True(lm.HasVertexColors && lm.HasVertexNormals && lm.HasTriangleGroups);
            bool hasGroup0 = false, hasGroup1 = false;
            foreach (int tid in lm.TriangleIndices()) {
                int g = lm.GetTriangleGroup(tid);
                if (g == 0) hasGroup0 = true;
                else if (g == 1) hasGroup1 = true;
                Assert.True(lm.GetTriArea(tid) > 0.0);
            }
            Assert.True(hasGroup0 && hasGroup1);
        }

        [Fact]
        public void SoftVisibility2d_MultiPillarAndLargeRadius_NeverLeaksThroughWalls()
        {
            ConstrainedMesh2 room = BuildRoomWithTwoPillars();
            var sv = new SoftVisibility2d(room);

            // Second pillar overlaps the lower penumbra wedge from the first pillar
            SoftVisibility2dResult r1 = sv.Compute(new Vector2d(1.5, 5.0), lightRadius: 0.75);
            Assert.True(r1.Ok);
            Assert.True(r1.Penumbras.Count >= 2);
            foreach (PenumbraWedge2d w in r1.Penumbras) {
                for (int k = 0; k < w.ClippedVertices.Length; ++k) {
                    Assert.True(room.TryLocate(w.ClippedVertices[k], out _));
                    if (k > 0) Assert.True(room.TryLocate(0.5 * (w.Corner + w.ClippedVertices[k]), out _));
                }
            }

            // Very large lightRadius (clamped to 0.99 * d and against occluder walls)
            SoftVisibility2dResult r2 = sv.Compute(new Vector2d(1.5, 5.0), lightRadius: 50.0);
            Assert.True(r2.Ok);
            foreach (PenumbraWedge2d w in r2.Penumbras) {
                for (int k = 0; k < w.ClippedVertices.Length; ++k)
                    Assert.True(room.TryLocate(w.ClippedVertices[k], out _));
            }
        }

        [Fact]
        public void SoftVisibility2d_ZeroRadiusStatusesAndValidation()
        {
            ConstrainedMesh2 room = BuildRoomWithPillar();
            Assert.Throws<ArgumentNullException>(() => new SoftVisibility2d(null));
            var sv = new SoftVisibility2d(room);
            Assert.Throws<ArgumentOutOfRangeException>(() => sv.Compute(new Vector2d(2, 5), -0.1));
            Assert.Throws<ArgumentOutOfRangeException>(() => sv.Compute(new Vector2d(2, 5), double.NaN));

            SoftVisibility2dResult zero = sv.Compute(new Vector2d(2, 5), 0.0);
            Assert.True(zero.Ok);
            Assert.Empty(zero.Penumbras);
            DMesh3 zeroMesh = zero.ToLightMesh2d();
            Assert.NotNull(zeroMesh);
            Assert.All(zeroMesh.TriangleIndices(), tid => Assert.Equal(0, zeroMesh.GetTriangleGroup(tid)));

            SoftVisibility2dResult outside = sv.Compute(new Vector2d(5, 5), 0.5);
            Assert.Equal(Visibility2dStatus.EyeOutside, outside.Status);
            Assert.False(outside.Ok);
            Assert.Null(outside.HardPolygon);
            Assert.Null(outside.ToLightMesh2d());

            SoftVisibility2dResult onWall = sv.Compute(new Vector2d(0, 5), 0.5);
            Assert.Equal(Visibility2dStatus.EyeOnWall, onWall.Status);
            Assert.Null(onWall.ToLightMesh2d());
        }

        [Fact]
        public void SoftVisibility2d_Invariance2DAndReuse()
        {
            var baseRes = new SoftVisibility2d(BuildRoomWithPillar()).Compute(new Vector2d(2, 5), 0.5);
            Assert.True(baseRes.Ok && baseRes.Penumbras.Count >= 2);

            foreach (Similarity s in Similarity.All2D()) {
                ConstrainedMesh2 m = BuildRoomWithPillar(s);
                var r = new SoftVisibility2d(m).Compute(s.Apply2d(new Vector2d(2, 5)), 0.5 * s.Scale);
                Assert.True(r.Ok, s.Name);
                Assert.Equal(baseRes.Penumbras.Count, r.Penumbras.Count);
                foreach (PenumbraWedge2d w in r.Penumbras) {
                    foreach (Vector2d v in w.ClippedVertices)
                        Assert.True(m.TryLocate(v, out _), $"{s.Name}: leaked {v}");
                }
                if (s.IsExact) {
                    for (int i = 0; i < baseRes.Penumbras.Count; ++i) {
                        PenumbraWedge2d w0 = baseRes.Penumbras[i];
                        PenumbraWedge2d wi = r.Penumbras[i];
                        Assert.Equal(w0.IsLeftSide, wi.IsLeftSide);
                        Assert.Equal(w0.Corner * s.Scale, wi.Corner);
                        Assert.Equal(w0.Intensities, wi.Intensities);
                        Assert.Equal(w0.ClippedVertices.Length, wi.ClippedVertices.Length);
                    }
                }
            }
        }

        // =========================================================================
        // DirectionalLightShafts2d
        // =========================================================================

        [Fact]
        public void DirectionalLightShafts2d_CanopyGapAndAngledSun()
        {
            var shafts = new DirectionalLightShafts2d {
                Bounds = new AxisAlignedBox2d(0, 0, 10, 10),
                LightDirection = new Vector2d(0, -1),
                OccluderSegments = new[] {
                    new Segment2d(new Vector2d(0, 7), new Vector2d(4, 7)),
                    new Segment2d(new Vector2d(6, 7), new Vector2d(10, 7))
                }
            };
            Assert.True(shafts.Compute(), shafts.Error);
            Assert.Equal(3, shafts.Shafts.Count);

            // Gap shaft x in [4, 6] reaches all the way down to y = 0
            LightShaft2d gap = shafts.Shafts.Single(s => s.Polygon.Contains(new Vector2d(5, 3)));
            Assert.Equal(2.0, gap.Width, 12);
            Assert.Equal(0.0, gap.MinAlongRay, 12);
            Assert.Equal(10.0, gap.MaxAlongRay, 12);

            // Complete shadow beneath left and right bars
            Assert.DoesNotContain(shafts.Shafts, s => s.Polygon.Contains(new Vector2d(2, 3)));
            Assert.DoesNotContain(shafts.Shafts, s => s.Polygon.Contains(new Vector2d(8, 3)));
            Assert.Equal(4.0 * 3.0 + 2.0 * 10.0 + 4.0 * 3.0, shafts.Shafts.Sum(s => s.Polygon.SignedArea), 10);

            // Angled sun vector + solid polygon + crossing segments
            shafts.LightDirection = new Vector2d(1, -1);
            shafts.OccluderPolygons = new[] { Square(7, 4, 1.5) };
            shafts.OccluderSegments = new[] {
                new Segment2d(new Vector2d(1, 8), new Vector2d(5, 6)),
                new Segment2d(new Vector2d(1, 6), new Vector2d(5, 8))
            };
            Assert.True(shafts.Compute(), shafts.Error);
            Assert.True(shafts.Shafts.Count > 0);
            foreach (LightShaft2d s in shafts.Shafts) {
                Assert.True(s.Polygon.SignedArea > 0.0);
                foreach (Vector2d v in s.Polygon.Vertices) {
                    Assert.InRange(v.x, -1e-9, 10.0 + 1e-9);
                    Assert.InRange(v.y, -1e-9, 10.0 + 1e-9);
                }
            }

            DMesh3 sm = shafts.ToShaftMesh2d();
            Assert.NotNull(sm);
            Assert.True(Invariance.AllFinite(sm));
            Assert.True(sm.HasVertexUVs && sm.HasVertexColors && sm.HasVertexNormals);
            double meshArea = Invariance.Area(sm);
            double polyArea = shafts.Shafts.Sum(s => s.Polygon.SignedArea);
            Assert.Equal(polyArea, meshArea, 9);
            foreach (int vid in sm.VertexIndices()) {
                Assert.Equal(0.0, sm.GetVertex(vid).z);
                Vector2f uv = sm.GetVertexUV(vid);
                Assert.InRange(uv.x, 0f, 1f);
                Assert.InRange(uv.y, 0f, 1f);
                Vector3f c = sm.GetVertexColor(vid);
                Assert.InRange(c.x, 0f, 1f);
            }
        }

        [Fact]
        public void DirectionalLightShafts2d_InvarianceInvalidAndCancel()
        {
            var baseOp = new DirectionalLightShafts2d {
                Bounds = new AxisAlignedBox2d(0, 0, 10, 10),
                LightDirection = new Vector2d(0.3, -1.0),
                OccluderSegments = new[] { new Segment2d(new Vector2d(2, 6), new Vector2d(7, 5)) }
            };
            Assert.True(baseOp.Compute(), baseOp.Error);

            foreach (Similarity s in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large, Similarity.Utm }) {
                Vector2d bMin = s.Apply2d(new Vector2d(0, 0));
                Vector2d bMax = s.Apply2d(new Vector2d(10, 10));
                var op = new DirectionalLightShafts2d {
                    Bounds = new AxisAlignedBox2d(bMin, bMax),
                    LightDirection = baseOp.LightDirection,
                    OccluderSegments = new[] { new Segment2d(s.Apply2d(new Vector2d(2, 6)), s.Apply2d(new Vector2d(7, 5))) }
                };
                Assert.True(op.Compute(), s.Name + ": " + op.Error);
                Assert.Equal(baseOp.Shafts.Count, op.Shafts.Count);
                if (s.IsExact) {
                    for (int i = 0; i < baseOp.Shafts.Count; ++i) {
                        Assert.Equal(baseOp.Shafts[i].Width * s.Scale, op.Shafts[i].Width);
                        Assert.Equal(baseOp.Shafts[i].MinAlongRay * s.Scale, op.Shafts[i].MinAlongRay);
                        Assert.Equal(baseOp.Shafts[i].MaxAlongRay * s.Scale, op.Shafts[i].MaxAlongRay);
                    }
                }
            }

            Assert.False(new DirectionalLightShafts2d { Bounds = AxisAlignedBox2d.Empty }.Compute());
            Assert.False(new DirectionalLightShafts2d { Bounds = new AxisAlignedBox2d(0, 0, 1, 1), LightDirection = Vector2d.Zero }.Compute());
            Assert.False(new DirectionalLightShafts2d {
                Bounds = new AxisAlignedBox2d(0, 0, 1, 1),
                OccluderSegments = new[] { new Segment2d(new Vector2d(double.NaN, 0), new Vector2d(1, 0)) }
            }.Compute());
            using var cts = new CancellationTokenSource();
            cts.Cancel();
            Assert.False(new DirectionalLightShafts2d { Bounds = new AxisAlignedBox2d(0, 0, 1, 1), Cancellation = cts.Token }.Compute());
        }

        // =========================================================================
        // PolygonReliefGenerator
        // =========================================================================

        [Theory]
        [InlineData(ReliefBevelProfile.Linear, 1)]
        [InlineData(ReliefBevelProfile.Linear, 4)]
        [InlineData(ReliefBevelProfile.QuarterCircle, 1)]
        [InlineData(ReliefBevelProfile.QuarterCircle, 4)]
        [InlineData(ReliefBevelProfile.SmoothStep, 1)]
        [InlineData(ReliefBevelProfile.SmoothStep, 4)]
        [InlineData(ReliefBevelProfile.SteepRock, 1)]
        [InlineData(ReliefBevelProfile.SteepRock, 4)]
        public void PolygonReliefGenerator_AllProfilesAndSteps_CleanWatertightAndOpenShell(ReliefBevelProfile profile, int steps)
        {
            GeneralPolygon2d[] shapes = { new GeneralPolygon2d(Square(0, 0, 2.0)), LShape(1.5), SquareWithHole(4.0, 1.5, 1.0) };
            foreach (GeneralPolygon2d shape in shapes) {
                var closed = new PolygonReliefGenerator {
                    GeneralPolygon = shape,
                    BevelWidth = 0.4,
                    Height = 0.8,
                    ProfileSteps = steps,
                    Profile = profile,
                    IncludeBackCap = true,
                    UvScale = 0.5
                };
                Assert.True(closed.Compute(), $"closed {profile} steps={steps}: {closed.Error}");
                Assert.Equal(PolygonReliefStatus.Success, closed.Status);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(closed.Result, true));
                Assert.True(Invariance.Volume(closed.Result) > 0.0);
                Assert.True(Invariance.AllFinite(closed.Result));
                Assert.True(closed.Result.HasVertexNormals && closed.Result.HasVertexUVs && closed.Result.HasVertexColors && closed.Result.HasTriangleGroups);
                Assert.True(closed.HasFlatTop);
                var groups = closed.Result.TriangleIndices().Select(closed.Result.GetTriangleGroup).Distinct().OrderBy(x => x).ToArray();
                Assert.Equal(new[] { 0, 1, 2 }, groups);

                var open = new PolygonReliefGenerator {
                    GeneralPolygon = shape,
                    BevelWidth = 0.4,
                    Height = 0.8,
                    ProfileSteps = steps,
                    Profile = profile,
                    IncludeBackCap = false
                };
                Assert.True(open.Compute(), $"open {profile} steps={steps}: {open.Error}");
                var defects = MeshRobustRepair.FindDefects(open.Result, true) & ~MeshRobustRepair.Defects.NotClosed;
                Assert.Equal(MeshRobustRepair.Defects.None, defects);
                foreach (int vid in open.Result.VertexIndices()) {
                    Vector3f n = open.Result.GetVertexNormal(vid);
                    Assert.True(n.z >= -1e-6f, $"expected upward normal, got {n}");
                    Assert.InRange(n.Length, 0.999f, 1.001f);
                }
                var openGroups = open.Result.TriangleIndices().Select(open.Result.GetTriangleGroup).Distinct().OrderBy(x => x).ToArray();
                Assert.Equal(new[] { 0, 1 }, openGroups);
            }
        }

        [Fact]
        public void PolygonReliefGenerator_VolumesCustomProfileAndFullCollapse()
        {
            Polygon2d sq = Square(0, 0, 2.0);
            double Vol(ReliefBevelProfile p, int steps, Func<double, double> custom = null, double bevel = 1.0)
            {
                var g = new PolygonReliefGenerator {
                    Polygon = sq,
                    BevelWidth = bevel,
                    Height = 1.0,
                    ProfileSteps = steps,
                    Profile = p,
                    CustomProfileF = custom,
                    IncludeBackCap = true
                };
                Assert.True(g.Compute(), g.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(g.Result, true));
                return Invariance.Volume(g.Result);
            }

            double vLin = Vol(ReliefBevelProfile.Linear, 8);
            double vQc = Vol(ReliefBevelProfile.QuarterCircle, 8);
            double vRock = Vol(ReliefBevelProfile.SteepRock, 8);
            double vQuad = Vol(ReliefBevelProfile.Linear, 8, custom: u => u * u);
            Assert.InRange(vLin, 4.0 / 3.0 - 1e-6, 4.0 / 3.0 + 1e-6);
            Assert.True(vQc > vLin * 1.8, $"QuarterCircle={vQc} vs Linear={vLin}");
            Assert.True(vQc < 8.0 / 3.0 + 0.05 && vQc > 2.4, $"QuarterCircle={vQc}");
            Assert.True(vRock > vLin);
            Assert.True(vQuad < vLin);

            // BevelWidth larger than max skeleton time (1.0) -> full collapse, no flat top
            var collapsed = new PolygonReliefGenerator {
                Polygon = sq,
                BevelWidth = 2.0,
                Height = 1.0,
                ProfileSteps = 4,
                Profile = ReliefBevelProfile.Linear,
                IncludeBackCap = true
            };
            Assert.True(collapsed.Compute(), collapsed.Error);
            Assert.False(collapsed.HasFlatTop);
            Assert.Equal(0.5, collapsed.MaxHeight, 12);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(collapsed.Result, true));
        }

        [Fact]
        public void PolygonReliefGenerator_InvarianceReuseInvalidAndCancel()
        {
            GeneralPolygon2d shape = SquareWithHole(4.0, 1.5, 1.0);
            var baseline = new PolygonReliefGenerator {
                GeneralPolygon = shape,
                BevelWidth = 0.4,
                Height = 0.8,
                ProfileSteps = 3,
                Profile = ReliefBevelProfile.QuarterCircle,
                IncludeBackCap = true
            };
            Assert.True(baseline.Compute(), baseline.Error);

            foreach (Similarity s in Similarity.All2D()) {
                var g = new PolygonReliefGenerator {
                    GeneralPolygon = Transform2D(shape, s),
                    BevelWidth = 0.4 * s.Scale,
                    Height = 0.8 * s.Scale,
                    ProfileSteps = 3,
                    Profile = ReliefBevelProfile.QuarterCircle,
                    IncludeBackCap = true
                };
                Assert.True(g.Compute(), s.Name + ": " + g.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(g.Result, true));
                if (s.IsExact) {
                    Assert.Equal("", Invariance.Difference(Invariance.Transformed(baseline.Result, s), g.Result));
                    Assert.Equal(baseline.MaxHeight * s.Scale, g.MaxHeight);
                } else {
                    double expectedVol = Invariance.Volume(baseline.Result) * s.Scale * s.Scale * s.Scale;
                    Assert.InRange(Invariance.Volume(g.Result), expectedVol * (1 - 1e-4), expectedVol * (1 + 1e-4));
                }
            }

            // Reuse & invalid inputs
            var gen = new PolygonReliefGenerator { Polygon = Square(0, 0, 2.0), BevelWidth = 0.5, Height = 1.0, ProfileSteps = 2 };
            Assert.True(gen.Compute());
            Assert.True(gen.HasFlatTop);
            gen.BevelWidth = 0.0;
            Assert.False(gen.Compute());
            Assert.Equal(PolygonReliefStatus.InvalidInput, gen.Status);
            Assert.Null(gen.Result);
            Assert.False(new PolygonReliefGenerator().Compute());
            Assert.False(new PolygonReliefGenerator { Polygon = Square(0, 0, 2.0), ProfileSteps = 0 }.Compute());
            Assert.False(new PolygonReliefGenerator { Polygon = Square(0, 0, 2.0), Height = -1.0 }.Compute());
            Assert.False(new PolygonReliefGenerator { Polygon = Square(0, 0, 2.0), UvScale = double.NaN }.Compute());
            Assert.False(new PolygonReliefGenerator { Polygon = Square(0, 0, 2.0), CustomProfileF = _ => double.NaN }.Compute());

            using var cts = new CancellationTokenSource();
            cts.Cancel();
            Assert.False(new PolygonReliefGenerator { Polygon = Square(0, 0, 2.0), Cancellation = cts.Token }.Compute());
        }
    }
}
