using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class SidescrollerGeometry2dTests
    {
        static double SignedArea2D(DMesh3 mesh, int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a);
            Vector3d b = mesh.GetVertex(t.b);
            Vector3d c = mesh.GetVertex(t.c);
            return 0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
        }

        static double TotalSignedAreaXY(DMesh3 mesh, int? groupFilter = null)
        {
            double area = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                if (groupFilter.HasValue && mesh.GetTriangleGroup(tid) != groupFilter.Value)
                    continue;
                area += SignedArea2D(mesh, tid);
            }
            return area;
        }

        static void AssertAllTrianglesPositiveZAndFinite(DMesh3 mesh)
        {
            Assert.True(Invariance.AllFinite(mesh));
            Assert.True(mesh.TriangleCount > 0);
            foreach (int tid in mesh.TriangleIndices()) {
                Assert.True(SignedArea2D(mesh, tid) > 0.0, $"Triangle {tid} has non-positive XY signed area {SignedArea2D(mesh, tid)}");
                Index3i tri = mesh.GetTriangle(tid);
                Assert.Equal(0.0, mesh.GetVertex(tri.a).z);
                Assert.Equal(0.0, mesh.GetVertex(tri.b).z);
                Assert.Equal(0.0, mesh.GetVertex(tri.c).z);
            }
        }

        static bool PolygonHasSelfIntersection(Polygon2d poly)
        {
            int n = poly.VertexCount;
            for (int i = 0; i < n; ++i) {
                Vector2d a = poly[i];
                Vector2d b = poly[(i + 1) % n];
                for (int j = i + 2; j < n; ++j) {
                    if (i == 0 && j == n - 1)
                        continue;
                    Vector2d c = poly[j];
                    Vector2d d = poly[(j + 1) % n];
                    if (SegmentsIntersectClosed(a, b, c, d))
                        return true;
                }
            }
            return false;
        }

        static bool SegmentsIntersectClosed(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            if (Math.Max(a.x, b.x) < Math.Min(c.x, d.x) || Math.Max(c.x, d.x) < Math.Min(a.x, b.x) ||
                Math.Max(a.y, b.y) < Math.Min(c.y, d.y) || Math.Max(c.y, d.y) < Math.Min(a.y, b.y))
                return false;
            int sc = ExactPredicates.Orient2d(a, b, c);
            int sd = ExactPredicates.Orient2d(a, b, d);
            if (sc * sd > 0) return false;
            int sa = ExactPredicates.Orient2d(c, d, a);
            int sb = ExactPredicates.Orient2d(c, d, b);
            return sa * sb <= 0;
        }

        static Polygon2d Transform2D(Polygon2d poly, Similarity s)
        {
            var pts = new Vector2d[poly.VertexCount];
            for (int i = 0; i < pts.Length; ++i)
                pts[i] = s.Apply2d(poly[i]);
            return new Polygon2d(pts);
        }

        static GeneralPolygon2d Transform2D(GeneralPolygon2d gp, Similarity s)
        {
            var res = new GeneralPolygon2d(Transform2D(gp.Outer, s));
            foreach (Polygon2d h in gp.Holes)
                res.AddHole(Transform2D(h, s), bCheckContainment: false, bCheckOrientation: false);
            return res;
        }

        static DMesh3 MappedBack2D(DMesh3 mesh, Similarity s)
        {
            var copy = new DMesh3(mesh);
            foreach (int vid in copy.VertexIndices()) {
                Vector3d p = copy.GetVertex(vid);
                Vector2d q = s.Inverse2d(new Vector2d(p.x, p.y));
                copy.SetVertex(vid, new Vector3d(q.x, q.y, p.z));
            }
            return copy;
        }

        // ------------------------------------------------------------------ CatmullRomCurve2

        [Fact]
        public void CatmullRomCurve2_Validation_RejectsInvalidInputs()
        {
            Assert.Null(CatmullRomCurve2.TryCreate(null));
            Assert.Null(CatmullRomCurve2.TryCreate(new[] { Vector2d.Zero }, closed: false));
            Assert.Null(CatmullRomCurve2.TryCreate(new[] { Vector2d.Zero, Vector2d.AxisX }, closed: true));
            Assert.Null(CatmullRomCurve2.TryCreate(new[] { Vector2d.Zero, new Vector2d(double.NaN, 1.0) }));
            Assert.Null(CatmullRomCurve2.TryCreate(new[] { Vector2d.Zero, new Vector2d(1, 0), new Vector2d(1, 0) }, closed: false));
            Assert.Null(CatmullRomCurve2.TryCreate(new[] { Vector2d.Zero, new Vector2d(1, 0), Vector2d.Zero }, closed: true));

            Assert.Throws<ArgumentNullException>(() => new CatmullRomCurve2(null!));
            Assert.Throws<ArgumentException>(() => new CatmullRomCurve2(new[] { Vector2d.Zero }));
        }

        [Fact]
        public void CatmullRomCurve2_InterpolatesControlPoints_AndTwoPointStraightLine()
        {
            var pts = new[] {
                new Vector2d(0, 0),
                new Vector2d(1.5, 2.0),
                new Vector2d(4.0, 1.0),
                new Vector2d(6.0, 3.5)
            };

            foreach (CatmullRomType mode in new[] { CatmullRomType.Uniform, CatmullRomType.Centripetal, CatmullRomType.Chordal }) {
                var open = new CatmullRomCurve2(pts, closed: false, type: mode);
                for (int i = 0; i < pts.Length; ++i) {
                    double t = (double)i / (pts.Length - 1);
                    Assert.True(open.Sample(t).Distance(pts[i]) < 1e-12, $"{mode} open knot {i}");
                }

                var closed = new CatmullRomCurve2(pts, closed: true, type: mode);
                for (int i = 0; i < pts.Length; ++i) {
                    double t = (double)i / pts.Length;
                    Assert.True(closed.Sample(t).Distance(pts[i]) < 1e-12, $"{mode} closed knot {i}");
                }
                Assert.True(closed.Sample(1.0).Distance(pts[0]) < 1e-12);
            }

            // Two-point open curve reduces cleanly to straight segment
            var line = new CatmullRomCurve2(new[] { new Vector2d(1, 2), new Vector2d(5, 5) }, closed: false);
            Assert.True(line.Sample(0.5).Distance(new Vector2d(3, 3.5)) < 1e-12);
            Assert.True(line.Tangent(0.5).Distance(new Vector2d(0.8, 0.6)) < 1e-12);
            Assert.InRange(Math.Abs(line.Curvature(0.5)), 0.0, 1e-12);
        }

        [Fact]
        public void CatmullRomCurve2_AnalyticDerivatives_MatchFiniteDifferences_AndSeamContinuity()
        {
            var pts = new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(3.0, 0.5),
                new Vector2d(4.0, 3.0),
                new Vector2d(1.0, 4.0),
                new Vector2d(-1.0, 2.0)
            };

            const double eps = 1e-6;
            foreach (CatmullRomType mode in new[] { CatmullRomType.Uniform, CatmullRomType.Centripetal, CatmullRomType.Chordal }) {
                var curve = new CatmullRomCurve2(pts, closed: true, type: mode);
                foreach (double t in new[] { 0.07, 0.29, 0.51, 0.73, 0.91 }) {
                    Vector2d d1Num = (curve.Sample(t + eps) - curve.Sample(t - eps)) / (2.0 * eps);
                    Vector2d d1Ana = curve.Derivative1(t);
                    Assert.True(d1Ana.Distance(d1Num) < 1e-6, $"{mode} d1 at {t}: {d1Ana} vs {d1Num}");

                    Vector2d d2Num = (curve.Derivative1(t + eps) - curve.Derivative1(t - eps)) / (2.0 * eps);
                    Vector2d d2Ana = curve.Derivative2(t);
                    Assert.True(d2Ana.Distance(d2Num) < 1e-4, $"{mode} d2 at {t}: {d2Ana} vs {d2Num}");

                    Vector2d tan = curve.Tangent(t);
                    Vector2d norm = curve.Normal(t);
                    Assert.InRange(tan.Length, 1.0 - 1e-12, 1.0 + 1e-12);
                    Assert.InRange(norm.Length, 1.0 - 1e-12, 1.0 + 1e-12);
                    Assert.InRange(Math.Abs(tan.Dot(norm)), 0.0, 1e-12);
                    Assert.Equal(tan.y, norm.x, 12);
                    Assert.Equal(-tan.x, norm.y, 12);
                }

                // Closed seam G1/C1 continuity at t = 0 vs t = 1
                Assert.True(curve.Tangent(0.0).Distance(curve.Tangent(1.0)) < 1e-12);
                Assert.True(curve.Normal(0.0).Distance(curve.Normal(1.0)) < 1e-12);
                if (mode == CatmullRomType.Uniform)
                    Assert.True(curve.Derivative1(0.0).Distance(curve.Derivative1(1.0)) < 1e-12);
            }

            // CCW circle approximation: outward right-hand normal points radially outward and curvature is positive
            var sq = new[] { new Vector2d(1, 0), new Vector2d(0, 1), new Vector2d(-1, 0), new Vector2d(0, -1) };
            var loop = new CatmullRomCurve2(sq, closed: true, type: CatmullRomType.Centripetal);
            Assert.InRange(loop.Curvature(0.125), 0.4, 0.5);
            Assert.True(loop.Normal(0.125).Dot(loop.Sample(0.125).Normalized) > 0.99);
        }

        [Fact]
        public void CatmullRomCurve2_Centripetal_AvoidsCuspAndSelfIntersectionOnSharpNonUniformSpacing()
        {
            // Classic Yuksel et al. 2011 test case: short middle segment flanked by long segments causes Uniform to loop
            var pts = new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(5.0, 0.1),
                new Vector2d(5.05, 0.1),
                new Vector2d(10.0, 0.0)
            };

            var centripetal = new CatmullRomCurve2(pts, closed: false, type: CatmullRomType.Centripetal);
            Vector2d[] samples = centripetal.SampleUniform(32);
            for (int i = 1; i < samples.Length; ++i) {
                // Strictly monotone in X (no loop-back / cusp!)
                Assert.True(samples[i].x > samples[i - 1].x, $"Centripetal looped backward at sample {i}: {samples[i - 1].x} -> {samples[i].x}");
            }

            var uniform = new CatmullRomCurve2(pts, closed: false, type: CatmullRomType.Uniform);
            Vector2d[] uSamples = uniform.SampleUniform(32);
            bool uniformLooped = false;
            for (int i = 1; i < uSamples.Length; ++i) {
                if (uSamples[i].x < uSamples[i - 1].x) {
                    uniformLooped = true;
                    break;
                }
            }
            Assert.True(uniformLooped);
        }

        [Fact]
        public void CatmullRomCurve2_AdaptiveSampling_RespectsChordError_AndRefinesCurvedRegions()
        {
            // First segment straight/flat, middle segment high curvature
            var pts = new[] {
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(20, 0),
                new Vector2d(21, 3),
                new Vector2d(22, 0),
                new Vector2d(32, 0)
            };
            var curve = new CatmullRomCurve2(pts, closed: false, type: CatmullRomType.Centripetal);
            double tol = 0.01;
            Vector2d[] adaptive = curve.SampleAdaptive(maxChordError: tol, maxAngleDegrees: 8.0, maxSubdivisionsPerSegment: 8);

            // Verify segment density is higher near x in [19, 23] than in flat [0, 10]
            int flatCount = adaptive.Count(p => p.x >= 0.0 && p.x <= 10.0);
            int curvedCount = adaptive.Count(p => p.x >= 19.0 && p.x <= 23.0);
            Assert.True(curvedCount > flatCount, $"Expected more adaptive samples in curved region ({curvedCount}) than flat ({flatCount}).");
            Assert.True(adaptive[0].Distance(pts[0]) == 0.0);
            Assert.True(adaptive[adaptive.Length - 1].Distance(pts[pts.Length - 1]) == 0.0);

            // Check ToPolyLine2d and ToPolygon2d
            PolyLine2d pl = curve.ToPolyLine2dAdaptive(tol, maxAngleDegrees: 8.0);
            Assert.Equal(adaptive.Length, pl.VertexCount);
            Assert.Throws<InvalidOperationException>(() => curve.ToPolygon2d());

            var closed = new CatmullRomCurve2(new[] {
                new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2)
            }, closed: true);
            Polygon2d poly = closed.ToPolygon2dAdaptive(0.01);
            Assert.False(poly.IsClockwise);
            Assert.True(poly.VertexCount > 8);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void CatmullRomCurve2_ScaleAndSimilarityInvariance(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            var basePts = new[] {
                new Vector2d(0, 0),
                new Vector2d(3, 1.5),
                new Vector2d(5, -1.0),
                new Vector2d(8, 2.0)
            };
            var c0 = new CatmullRomCurve2(basePts, closed: false, type: CatmullRomType.Centripetal);
            Vector2d[] r0 = c0.SampleAdaptive(0.01, 10.0, 8);

            var scaledPts = basePts.Select(p => s.Apply2d(p)).ToArray();
            var c1 = new CatmullRomCurve2(scaledPts, closed: false, type: CatmullRomType.Centripetal);
            Vector2d[] r1 = c1.SampleAdaptive(0.01 * s.Scale, 10.0, 8);

            Assert.Equal(r0.Length, r1.Length);
            double tol = s.IsExact ? 0.0 : 16 * s.Resolution(10.0);
            for (int i = 0; i < r0.Length; ++i) {
                Vector2d mapped = s.Inverse2d(r1[i]);
                if (s.IsExact)
                    Assert.Equal(r0[i], mapped);
                else
                    Assert.True(r0[i].Distance(mapped) <= tol, $"{simName} idx {i}: {r0[i]} vs {mapped}");
            }
        }

        // ------------------------------------------------------------------ PolygonFillet2d

        [Fact]
        public void PolygonFillet2d_SquareAndLShape_ExactArcRadiusAndNoSelfIntersections()
        {
            var square = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10)
            });

            var fillet = new PolygonFillet2d {
                InputPolygon = square,
                Radius = 2.0,
                ArcSegments = 8
            };
            Assert.True(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.Success, fillet.Status);
            Assert.Equal(0, fillet.ClampedCornerCount);
            Assert.NotNull(fillet.ResultPolygon);
            Assert.False(fillet.ResultPolygon!.IsClockwise);
            Assert.Equal(4 * 9, fillet.ResultPolygon.VertexCount);
            Assert.False(PolygonHasSelfIntersection(fillet.ResultPolygon));

            // Every vertex of corner 2 arc (at (10, 10), circle center (8, 8)) must lie at distance 2.0
            var center2 = new Vector2d(8.0, 8.0);
            for (int k = 0; k < 9; ++k) {
                Vector2d v = fillet.ResultPolygon[2 * 9 + k];
                Assert.Equal(2.0, v.Distance(center2), 12);
            }

            // Expected area of square with 4 quarter-circle corners of radius 2: 100 - (4 - pi) * 4
            double expectedArea = 100.0 - (4.0 - Math.PI) * 4.0;
            Assert.InRange(fillet.ResultPolygon.Area, expectedArea - 0.15, expectedArea + 0.01);

            // L-shape with both convex and concave (reflex) corners
            var lShape = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 4),
                new Vector2d(4, 4), new Vector2d(4, 10), new Vector2d(0, 10)
            });
            fillet.InputPolygon = lShape;
            fillet.Radius = 1.0;
            fillet.ArcSegments = 6;
            Assert.True(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.Success, fillet.Status);
            Assert.False(PolygonHasSelfIntersection(fillet.ResultPolygon!));
            Assert.False(fillet.ResultPolygon.IsClockwise);
        }

        [Fact]
        public void PolygonFillet2d_ShortEdgeClamping_PreventsOverlapAndReportsClamped()
        {
            // Thin 10 x 1 rectangle with requested Radius = 2.0 -> short edges force clamping to d <= 0.49
            var rect = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 1), new Vector2d(0, 1)
            });

            var fillet = new PolygonFillet2d {
                InputPolygon = rect,
                Radius = 2.0,
                ArcSegments = 6,
                ClampRadiusPerEdge = true
            };
            Assert.True(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.SuccessClamped, fillet.Status);
            Assert.Equal(4, fillet.ClampedCornerCount);
            Assert.NotNull(fillet.ResultPolygon);
            Assert.False(PolygonHasSelfIntersection(fillet.ResultPolygon!));
            Assert.True(fillet.ResultPolygon.Area > 0.0 && fillet.ResultPolygon.Area < 10.0);
        }

        [Fact]
        public void PolygonFillet2d_GeneralPolygonWithHole_PreservesWinding_AndReuse()
        {
            var outer = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10)
            });
            var hole = new Polygon2d(new[] {
                new Vector2d(3, 3), new Vector2d(3, 7), new Vector2d(7, 7), new Vector2d(7, 3)
            });
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole);

            var fillet = new PolygonFillet2d {
                InputGeneralPolygon = gp,
                Radius = 0.75,
                ArcSegments = 5
            };
            Assert.True(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.Success, fillet.Status);
            Assert.NotNull(fillet.ResultGeneralPolygon);
            Assert.Null(fillet.ResultPolygon);
            Assert.False(fillet.ResultGeneralPolygon!.Outer.IsClockwise);
            Assert.Single(fillet.ResultGeneralPolygon.Holes);
            Assert.True(fillet.ResultGeneralPolygon.Holes[0].IsClockwise);
            Assert.True(fillet.ResultGeneralPolygon.Outer.Contains(fillet.ResultGeneralPolygon.Holes[0]));
            Assert.False(PolygonHasSelfIntersection(fillet.ResultGeneralPolygon.Outer));
            Assert.False(PolygonHasSelfIntersection(fillet.ResultGeneralPolygon.Holes[0]));

            // Reuse same instance for a Polygon2d
            fillet.InputGeneralPolygon = null;
            fillet.InputPolygon = outer;
            fillet.Radius = 0.0;
            Assert.True(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.Success, fillet.Status);
            Assert.Null(fillet.ResultGeneralPolygon);
            Assert.NotNull(fillet.ResultPolygon);
            Assert.Equal(4, fillet.ResultPolygon!.VertexCount);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void PolygonFillet2d_SimilarityInvariance(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            var lShape = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 4),
                new Vector2d(4, 4), new Vector2d(4, 10), new Vector2d(0, 10)
            });

            var op0 = new PolygonFillet2d { InputPolygon = lShape, Radius = 1.0, ArcSegments = 6 };
            Assert.True(op0.Compute());

            var op1 = new PolygonFillet2d { InputPolygon = Transform2D(lShape, s), Radius = 1.0 * s.Scale, ArcSegments = 6 };
            Assert.True(op1.Compute());

            Assert.Equal(op0.ResultPolygon!.VertexCount, op1.ResultPolygon!.VertexCount);
            double tol = s.IsExact ? 0.0 : 16 * s.Resolution(10.0);
            for (int i = 0; i < op0.ResultPolygon.VertexCount; ++i) {
                Vector2d mapped = s.Inverse2d(op1.ResultPolygon[i]);
                if (s.IsExact)
                    Assert.Equal(op0.ResultPolygon[i], mapped);
                else
                    Assert.True(op0.ResultPolygon[i].Distance(mapped) <= tol, $"{simName} idx {i}: {op0.ResultPolygon[i]} vs {mapped}");
            }
        }

        // ------------------------------------------------------------------ PolygonEdgeRibbon2d

        [Fact]
        public void PolygonEdgeRibbon2d_SquareClassifiesTopSideBottomGroups_AndUVsColorsNormals()
        {
            var square = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2)
            });

            var ribbon = new PolygonEdgeRibbon2d {
                Polygon = square,
                OuterWidth = 0.25,
                InnerWidth = 0.25,
                UvScale = 2.0
            };
            Assert.True(ribbon.Compute());
            Assert.Equal(RibbonStatus.Success, ribbon.Status);
            Assert.Equal(4, ribbon.RunCount);

            DMesh3 mesh = ribbon.Result!;
            AssertAllTrianglesPositiveZAndFinite(mesh);
            Assert.True(mesh.HasVertexNormals && mesh.HasVertexUVs && mesh.HasVertexColors && mesh.HasTriangleGroups);

            int topCount = mesh.TriangleIndices().Count(t => mesh.GetTriangleGroup(t) == 1);
            int sideCount = mesh.TriangleIndices().Count(t => mesh.GetTriangleGroup(t) == 2);
            int botCount = mesh.TriangleIndices().Count(t => mesh.GetTriangleGroup(t) == 3);
            Assert.Equal(2, topCount);
            Assert.Equal(4, sideCount);
            Assert.Equal(2, botCount);

            // Total area of 4 strips of length 2 and width 0.5 is 4.0
            Assert.Equal(4.0, TotalSignedAreaXY(mesh), 12);

            foreach (int vid in mesh.VertexIndices()) {
                Assert.Equal(Vector3f.AxisZ, mesh.GetVertexNormal(vid));
                Vector2f uv = mesh.GetVertexUV(vid);
                Assert.True(uv.x >= 0.0f && uv.x <= 4.0f + 1e-6f);
                Assert.True(uv.y == 0.0f || uv.y == 1.0f);
                Vector3f col = mesh.GetVertexColor(vid);
                Assert.True(col.x == 0.0f || col.x == 0.5f || col.x == 1.0f);
                Assert.Equal(uv.y, col.y);
                Assert.Equal(1.0f, col.z);
            }
        }

        [Fact]
        public void PolygonEdgeRibbon2d_WrapAroundRunMerging_AndHoleNormalDirections()
        {
            // Outer polygon starts on a TOP edge (edge 0) and ends on a TOP edge (edge 4) -> must merge into 1 Top run!
            var wrapPoly = new Polygon2d(new[] {
                new Vector2d(2, 4.5), // v0 -> v1: Top
                new Vector2d(0, 4.0), // v1 -> v2: Side (left)
                new Vector2d(0, 0.0), // v2 -> v3: Bottom
                new Vector2d(4, 0.0), // v3 -> v4: Side (right)
                new Vector2d(4, 4.0)  // v4 -> v0: Top (wraps into v0 -> v1!)
            });

            var op = new PolygonEdgeRibbon2d { Polygon = wrapPoly, OuterWidth = 0.2, InnerWidth = 0.2 };
            Assert.True(op.Compute());
            Assert.Equal(4, op.RunCount); // 1 merged Top + 2 Side + 1 Bottom = 4 (not 5!)
            AssertAllTrianglesPositiveZAndFinite(op.Result!);

            // Check monotonic U along the merged Top run (max u should be length(v4->v0) + length(v0->v1))
            double expectedTopLen = wrapPoly[4].Distance(wrapPoly[0]) + wrapPoly[0].Distance(wrapPoly[1]);
            float maxTopU = 0.0f;
            foreach (int tid in op.Result!.TriangleIndices()) {
                if (op.Result.GetTriangleGroup(tid) == 1) {
                    Index3i t = op.Result.GetTriangle(tid);
                    maxTopU = Math.Max(maxTopU, op.Result.GetVertexUV(t.a).x);
                    maxTopU = Math.Max(maxTopU, op.Result.GetVertexUV(t.b).x);
                    maxTopU = Math.Max(maxTopU, op.Result.GetVertexUV(t.c).x);
                }
            }
            Assert.InRange(maxTopU, (float)expectedTopLen - 1e-4f, (float)expectedTopLen + 1e-4f);

            // Hole cave: CW hole inside outer box -> top of cave is ceiling (Bottom, group 3), bottom of cave is floor (Top, group 1)
            var outer = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10)
            });
            var cave = new Polygon2d(new[] {
                new Vector2d(3, 3), new Vector2d(3, 7), new Vector2d(7, 7), new Vector2d(7, 3)
            });
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(cave);

            op.Polygon = null;
            op.GeneralPolygon = gp;
            op.IncludeHoles = true;
            Assert.True(op.Compute());
            Assert.Equal(8, op.RunCount);
            AssertAllTrianglesPositiveZAndFinite(op.Result!);

            // Verify cave ceiling y=7 got group 3 (Bottom) and cave floor y=3 got group 1 (Top)
            bool hasCaveCeiling = op.Result!.TriangleIndices().Any(tid => {
                if (op.Result.GetTriangleGroup(tid) != 3) return false;
                Vector3d c = op.Result.GetTriCentroid(tid);
                return c.x > 3 && c.x < 7 && Math.Abs(c.y - 7.0) < 0.3;
            });
            bool hasCaveFloor = op.Result.TriangleIndices().Any(tid => {
                if (op.Result.GetTriangleGroup(tid) != 1) return false;
                Vector3d c = op.Result.GetTriCentroid(tid);
                return c.x > 3 && c.x < 7 && Math.Abs(c.y - 3.0) < 0.3;
            });
            Assert.True(hasCaveCeiling);
            Assert.True(hasCaveFloor);

            // IncludeHoles = false excludes hole runs
            op.IncludeHoles = false;
            Assert.True(op.Compute());
            Assert.Equal(4, op.RunCount);
        }

        [Fact]
        public void PolygonEdgeRibbon2d_AcuteCornerMiterClamping_AndCancellation_AndReuse()
        {
            // Sharp wedge so all edges classify as Top/Bottom or single-zone closed ring with acute tip
            var wedge = new Polygon2d(new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(10.0, 0.2),
                new Vector2d(0.0, 0.5)
            });

            var op = new PolygonEdgeRibbon2d {
                Polygon = wedge,
                OuterWidth = 0.25,
                InnerWidth = 0.1,
                TopMinNormalY = -1.0, // force single closed run around entire triangle so tip at (10, 0.2) joins!
                BottomMaxNormalY = -1.0,
                MiterLimit = 1.5
            };
            Assert.True(op.Compute());
            Assert.Equal(1, op.RunCount);
            AssertAllTrianglesPositiveZAndFinite(op.Result!);

            // Check no vertex shoots farther than MiterLimit * OuterWidth * sqrt(1 + something) -> distance from (10, 0.2) is bounded!
            double maxTipDist = 0.0;
            var tip = new Vector2d(10.0, 0.2);
            foreach (int vid in op.Result!.VertexIndices()) {
                Vector3d p = op.Result.GetVertex(vid);
                if (p.x > 9.0)
                    maxTipDist = Math.Max(maxTipDist, new Vector2d(p.x, p.y).Distance(tip));
            }
            Assert.True(maxTipDist < 0.7, $"Acute tip miter exceeded limit: {maxTipDist}");

            // Cancellation check
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                op.Cancellation = cts.Token;
                Assert.False(op.Compute());
                Assert.Equal(RibbonStatus.Cancelled, op.Status);
                Assert.Null(op.Result);
            }

            // Reuse after cancellation
            op.Cancellation = CancellationToken.None;
            Assert.True(op.Compute());
            Assert.Equal(RibbonStatus.Success, op.Status);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void PolygonEdgeRibbon2d_SimilarityInvariance(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            var square = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2)
            });

            // Use TopMinNormalY = -1 so all 4 edges form 1 closed run independent of rotation
            var op0 = new PolygonEdgeRibbon2d {
                Polygon = square,
                OuterWidth = 0.2,
                InnerWidth = 0.1,
                TopMinNormalY = -1.0,
                BottomMaxNormalY = -1.0,
                UvScale = 1.0
            };
            Assert.True(op0.Compute());

            var op1 = new PolygonEdgeRibbon2d {
                Polygon = Transform2D(square, s),
                OuterWidth = 0.2 * s.Scale,
                InnerWidth = 0.1 * s.Scale,
                TopMinNormalY = -1.0,
                BottomMaxNormalY = -1.0,
                UvScale = 1.0 / s.Scale
            };
            Assert.True(op1.Compute());

            DMesh3 mapped = MappedBack2D(op1.Result!, s);
            if (s.IsExact) {
                Assert.Equal("", Invariance.Difference(op0.Result!, mapped));
            } else {
                Assert.Equal(op0.Result!.TriangleCount, mapped.TriangleCount);
                Assert.True(Invariance.VertexDistance(op0.Result!, mapped) <= s.DistanceResolution(2.0) + 1e-6);
            }
        }

        // ------------------------------------------------------------------ FeatheredSkirt2d

        [Fact]
        public void FeatheredSkirt2d_CoreAndSkirt_AreasColorsGroupsAndWinding()
        {
            var outer = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(6, 0), new Vector2d(6, 4), new Vector2d(0, 4)
            });
            var hole = new Polygon2d(new[] {
                new Vector2d(2, 1), new Vector2d(2, 3), new Vector2d(4, 3), new Vector2d(4, 1)
            });
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole);

            FeatheredSkirt2d skirt = FeatheredSkirt2d.BuildOpaqueCoreAndSkirt(gp, featherWidth: 0.25);
            Assert.Equal(RibbonStatus.Success, skirt.Status);
            Assert.NotNull(skirt.Result);

            DMesh3 mesh = skirt.Result!;
            AssertAllTrianglesPositiveZAndFinite(mesh);
            Assert.True(skirt.CoreTriangleCount > 0 && skirt.SkirtTriangleCount > 0);
            Assert.Equal(skirt.CoreTriangleCount + skirt.SkirtTriangleCount, mesh.TriangleCount);

            // Group 0 area must equal exact polygon area (outer 24 - hole 4 = 20)
            double coreArea = TotalSignedAreaXY(mesh, groupFilter: 0);
            Assert.Equal(20.0, coreArea, 12);

            // Group 0 vertices all have color (1,1,1); group 1 vertices have (1,1,1) at v=0 and (0,0,0) at v=1
            foreach (int tid in mesh.TriangleIndices()) {
                int grp = mesh.GetTriangleGroup(tid);
                Assert.True(grp == 0 || grp == 1);
                Index3i tv = mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    int vid = tv[k];
                    Vector3f col = mesh.GetVertexColor(vid);
                    if (grp == 0) {
                        Assert.Equal(Vector3f.One, col);
                    } else {
                        Vector2f uv = mesh.GetVertexUV(vid);
                        if (uv.y == 0.0f)
                            Assert.Equal(Vector3f.One, col);
                        else
                            Assert.Equal(Vector3f.Zero, col);
                    }
                }
            }

            // QualityMesh2 refined core (CoreMaxEdgeLength > 0)
            FeatheredSkirt2d refined = FeatheredSkirt2d.BuildOpaqueCoreAndSkirt(gp, featherWidth: 0.25, coreMaxEdgeLength: 0.75);
            Assert.Equal(RibbonStatus.Success, refined.Status);
            Assert.True(refined.CoreTriangleCount > skirt.CoreTriangleCount);
            Assert.Equal(20.0, TotalSignedAreaXY(refined.Result!, groupFilter: 0), 12);
            AssertAllTrianglesPositiveZAndFinite(refined.Result!);
        }

        [Fact]
        public void FeatheredSkirt2d_InwardAndSkirtOnly_AndReuseAndCancel()
        {
            var square = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4)
            });

            var op = new FeatheredSkirt2d {
                Polygon = square,
                FeatherWidth = 0.5,
                Outward = false,
                BuildOpaqueCore = false
            };
            Assert.True(op.Compute());
            Assert.Equal(RibbonStatus.Success, op.Status);
            Assert.Equal(0, op.CoreTriangleCount);
            Assert.Equal(8, op.SkirtTriangleCount);
            AssertAllTrianglesPositiveZAndFinite(op.Result!);

            // Area of inward skirt on 4x4 square of width 0.5: 16 - 9 = 7
            Assert.Equal(7.0, TotalSignedAreaXY(op.Result!, groupFilter: 1), 12);

            // Reuse with BuildOpaqueCore = true, Outward = true
            op.Outward = true;
            op.BuildOpaqueCore = true;
            Assert.True(op.Compute());
            Assert.True(op.CoreTriangleCount >= 2);
            Assert.Equal(8, op.SkirtTriangleCount);
            Assert.Equal(16.0, TotalSignedAreaXY(op.Result!, groupFilter: 0), 12);

            // Cancel
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                op.Cancellation = cts.Token;
                Assert.False(op.Compute());
                Assert.Equal(RibbonStatus.Cancelled, op.Status);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void FeatheredSkirt2d_SimilarityInvariance(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            var square = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4)
            });

            var op0 = FeatheredSkirt2d.BuildOpaqueCoreAndSkirt(square, featherWidth: 0.25, coreMaxEdgeLength: 1.5, uvScale: 1.0);
            Assert.Equal(RibbonStatus.Success, op0.Status);

            var op1 = FeatheredSkirt2d.BuildOpaqueCoreAndSkirt(
                Transform2D(square, s),
                featherWidth: 0.25 * s.Scale,
                coreMaxEdgeLength: 1.5 * s.Scale,
                uvScale: 1.0 / s.Scale);
            Assert.Equal(RibbonStatus.Success, op1.Status);

            DMesh3 mapped = MappedBack2D(op1.Result!, s);
            if (s.IsExact) {
                Assert.Equal("", Invariance.Difference(op0.Result!, mapped));
            } else {
                double expectedCoreArea = 16.0 * s.Scale * s.Scale;
                Assert.Equal(expectedCoreArea, TotalSignedAreaXY(op1.Result!, 0), 8);
                AssertAllTrianglesPositiveZAndFinite(op1.Result!);
            }
        }
    }
}
