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
                Assert.True(
                    ExactPredicates.Orient2d(
                        new Vector2d(mesh.GetVertex(mesh.GetTriangle(tid).a).x, mesh.GetVertex(mesh.GetTriangle(tid).a).y),
                        new Vector2d(mesh.GetVertex(mesh.GetTriangle(tid).b).x, mesh.GetVertex(mesh.GetTriangle(tid).b).y),
                        new Vector2d(mesh.GetVertex(mesh.GetTriangle(tid).c).x, mesh.GetVertex(mesh.GetTriangle(tid).c).y)) > 0,
                    $"Triangle {tid} is not strictly CCW in XY");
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

        static double PointToSegmentDistance(Vector2d p, Vector2d a, Vector2d b)
        {
            Vector2d ab = b - a;
            double len2 = ab.LengthSquared;
            if (len2 == 0.0)
                return p.Distance(a);
            double t = MathUtil.Clamp((p - a).Dot(ab) / len2, 0.0, 1.0);
            return p.Distance(a + t * ab);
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

            // Two-point open curve reduces cleanly to straight segment (all derivatives verified)
            var line = new CatmullRomCurve2(new[] { new Vector2d(1, 2), new Vector2d(5, 5) }, closed: false);
            Assert.True(line.Sample(0.5).Distance(new Vector2d(3, 3.5)) < 1e-12);
            Assert.True(line.Derivative1(0.5).Distance(new Vector2d(4, 3)) < 1e-12);
            Assert.True(line.Derivative2(0.5).Distance(Vector2d.Zero) < 1e-12);
            Assert.True(line.Tangent(0.5).Distance(new Vector2d(0.8, 0.6)) < 1e-12);
            Assert.InRange(Math.Abs(line.Curvature(0.5)), 0.0, 1e-12);
        }

        [Fact]
        public void CatmullRomCurve2_AnalyticDerivatives_MatchFiniteDifferences_OpenAndClosed()
        {
            var pts = new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(3.0, 0.5),
                new Vector2d(4.0, 3.0),
                new Vector2d(1.0, 4.0),
                new Vector2d(-1.0, 2.0)
            };

            const double eps = 1e-6;
            foreach (bool isClosed in new[] { false, true }) {
                foreach (CatmullRomType mode in new[] { CatmullRomType.Uniform, CatmullRomType.Centripetal, CatmullRomType.Chordal }) {
                    var curve = new CatmullRomCurve2(pts, closed: isClosed, type: mode);
                    foreach (double t in new[] { 0.07, 0.29, 0.51, 0.73, 0.91 }) {
                        Vector2d d1Num = (curve.Sample(t + eps) - curve.Sample(t - eps)) / (2.0 * eps);
                        Vector2d d1Ana = curve.Derivative1(t);
                        Assert.True(d1Ana.Distance(d1Num) < 1e-6, $"{mode} closed={isClosed} d1 at {t}: {d1Ana} vs {d1Num}");

                        Vector2d d2Num = (curve.Derivative1(t + eps) - curve.Derivative1(t - eps)) / (2.0 * eps);
                        Vector2d d2Ana = curve.Derivative2(t);
                        Assert.True(d2Ana.Distance(d2Num) < 1e-4, $"{mode} closed={isClosed} d2 at {t}: {d2Ana} vs {d2Num}");

                        Vector2d tan = curve.Tangent(t);
                        Vector2d norm = curve.Normal(t);
                        Assert.InRange(tan.Length, 1.0 - 1e-12, 1.0 + 1e-12);
                        Assert.InRange(norm.Length, 1.0 - 1e-12, 1.0 + 1e-12);
                        Assert.InRange(Math.Abs(tan.Dot(norm)), 0.0, 1e-12);
                        Assert.Equal(tan.y, norm.x, 12);
                        Assert.Equal(-tan.x, norm.y, 12);
                    }

                    if (isClosed) {
                        Assert.True(curve.Tangent(0.0).Distance(curve.Tangent(1.0)) < 1e-12);
                        Assert.True(curve.Normal(0.0).Distance(curve.Normal(1.0)) < 1e-12);
                        if (mode == CatmullRomType.Uniform)
                            Assert.True(curve.Derivative1(0.0).Distance(curve.Derivative1(1.0)) < 1e-12);
                    }
                }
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

            // Verify actual polyline chord error against densely evaluated curve is <= tol
            for (int s = 0; s < 500; ++s) {
                double t = (double)s / 499.0;
                Vector2d q = curve.Sample(t);
                double minDist = double.MaxValue;
                for (int i = 0; i + 1 < adaptive.Length; ++i) {
                    double d = PointToSegmentDistance(q, adaptive[i], adaptive[i + 1]);
                    if (d < minDist) minDist = d;
                }
                Assert.True(minDist <= tol + 1e-6, $"Dense curve sample at t={t} exceeded chord error {tol}: {minDist}");
            }

            int flatCount = adaptive.Count(p => p.x >= 0.0 && p.x <= 10.0);
            int curvedCount = adaptive.Count(p => p.x >= 19.0 && p.x <= 23.0);
            Assert.True(curvedCount > flatCount, $"Expected more adaptive samples in curved region ({curvedCount}) than flat ({flatCount}).");
            Assert.True(adaptive[0].Distance(pts[0]) == 0.0);
            Assert.True(adaptive[adaptive.Length - 1].Distance(pts[pts.Length - 1]) == 0.0);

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

        [Fact]
        public void CatmullRomCurve2_ExtremeScalesRatiosAndSampleCaps_DoNotOverflowOrUnderflow()
        {
            // Phantom endpoint overflow check on 1e308 open segment
            var hugeLine = new CatmullRomCurve2(new[] { new Vector2d(1e308, 0.0), new Vector2d(0.0, 0.0) }, closed: false, type: CatmullRomType.Centripetal);
            Assert.True(hugeLine.Sample(0.25).IsFinite);
            Assert.True(hugeLine.Derivative1(0.25).IsFinite);
            Assert.True(hugeLine.Derivative2(0.25).IsFinite);
            Assert.Equal(0.0, hugeLine.Derivative2(0.25).Length, 12);
            Assert.True(hugeLine.Tangent(0.25).IsFinite);

            // Chordal Derivative2 at d = 1e160 (straight line -> finite and <= 1e-13 * 1e160, not NaN!)
            var chordalHuge = new CatmullRomCurve2(new[] { new Vector2d(0, 0), new Vector2d(1e160, 0), new Vector2d(2e160, 0) }, closed: false, type: CatmullRomType.Chordal);
            Vector2d d2Huge = chordalHuge.Derivative2(0.3);
            Assert.True(d2Huge.IsFinite);
            Assert.True(d2Huge.Length <= 1e-13 * 1e160, $"Expected near-zero d2, got {d2Huge.Length}");
            Assert.Equal(0.0, chordalHuge.Derivative2(0.125).Length);

            // Chordal Derivative2 at d = 1e-170 (curved -> must NOT underflow to zero!)
            var chordalTiny = new CatmullRomCurve2(new[] {
                new Vector2d(0, 0), new Vector2d(1e-170, 0), new Vector2d(2e-170, 1e-170)
            }, closed: false, type: CatmullRomType.Chordal);
            Vector2d d2Tiny = chordalTiny.Derivative2(0.25);
            Assert.True(d2Tiny.IsFinite);
            Assert.True(CatmullRomCurve2.SafeLength(d2Tiny) > 0.0);

            // Extreme chord ratio 1e-160 vs 1e160
            var extremeRatio = new CatmullRomCurve2(new[] {
                new Vector2d(-1e-160, 0.0), new Vector2d(0.0, 0.0), new Vector2d(1e160, 0.0), new Vector2d(1e160, 1e160)
            }, closed: false, type: CatmullRomType.Chordal);
            Assert.True(extremeRatio.Sample(0.4).IsFinite);
            Assert.True(extremeRatio.Derivative1(0.4).IsFinite);
            Assert.True(extremeRatio.Derivative2(0.4).IsFinite);
            Assert.True(extremeRatio.Tangent(0.4).IsFinite);

            // Integer overflow & adaptive sample budget caps
            Assert.Throws<ArgumentOutOfRangeException>(() => hugeLine.SampleUniform(int.MaxValue));
            var curved = new CatmullRomCurve2(new[] {
                new Vector2d(0, 0), new Vector2d(2, 5), new Vector2d(4, 0), new Vector2d(6, 5)
            }, closed: false);
            Assert.Throws<InvalidOperationException>(() => curved.SampleAdaptive(1e-6, 1.0, 12, maxSamples: 10));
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

            var center2 = new Vector2d(8.0, 8.0);
            for (int k = 0; k < 9; ++k) {
                Vector2d v = fillet.ResultPolygon[2 * 9 + k];
                Assert.Equal(2.0, v.Distance(center2), 12);
            }

            double expectedArea = 100.0 - (4.0 - Math.PI) * 4.0;
            Assert.InRange(fillet.ResultPolygon.Area, expectedArea - 0.15, expectedArea + 0.01);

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
        public void PolygonFillet2d_ShortEdgeClamping_ExtremeRadii_AndCaps()
        {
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

            // Huge Radius = 1e308 on rotated unit square: clamped fillets cleanly; unclamped overflows arc geometry -> InvalidInput
            var unitSq = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1)
            });
            var rotSq = Transform2D(unitSq, Similarity.ByName("rotated z"));
            fillet.InputPolygon = rotSq;
            fillet.Radius = 1e308;
            fillet.ClampRadiusPerEdge = true;
            Assert.True(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.SuccessClamped, fillet.Status);
            Assert.Equal(4, fillet.ClampedCornerCount);
            Assert.Equal(4 * 7, fillet.ResultPolygon!.VertexCount);
            Assert.False(PolygonHasSelfIntersection(fillet.ResultPolygon));

            fillet.Radius = double.MaxValue;
            fillet.ClampRadiusPerEdge = false;
            Assert.False(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.InvalidInput, fillet.Status);

            // Reuse after InvalidInput resets Error and ClampedCornerCount
            fillet.ClampRadiusPerEdge = true;
            fillet.Radius = 0.1;
            Assert.True(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.Success, fillet.Status);
            Assert.Equal(0, fillet.ClampedCornerCount);
            Assert.Equal(string.Empty, fillet.Error);

            // Acute corner (1 + c ~ 1.5e-10) with Radius = 1e304
            var acute = new Polygon2d(new[] {
                new Vector2d(0.0, 0.0), new Vector2d(10.0, 0.0), new Vector2d(0.0, 1.7e-4)
            });
            fillet.InputPolygon = acute;
            fillet.Radius = 1e304;
            fillet.ClampRadiusPerEdge = true;
            Assert.True(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.SuccessClamped, fillet.Status);
            Assert.All(fillet.ResultPolygon!.Vertices, v => Assert.True(v.IsFinite));

            fillet.ClampRadiusPerEdge = false;
            Assert.False(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.InvalidInput, fillet.Status);

            // ArcSegments cap & zero-area rejection
            fillet.ClampRadiusPerEdge = true;
            fillet.Radius = 0.1;
            fillet.ArcSegments = PolygonFillet2d.MaxArcSegments + 1;
            Assert.False(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.InvalidInput, fillet.Status);

            fillet.ArcSegments = 6;
            fillet.InputPolygon = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0)
            });
            Assert.False(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.InvalidInput, fillet.Status);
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

            // Reuse same instance for a Polygon2d with Radius == 0
            fillet.InputGeneralPolygon = null;
            fillet.InputPolygon = outer;
            fillet.Radius = 0.0;
            Assert.True(fillet.Compute());
            Assert.Equal(PolygonFilletStatus.Success, fillet.Status);
            Assert.Equal(0, fillet.ClampedCornerCount);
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
        public void PolygonEdgeRibbon2d_WrapAroundRunMerging_AndHoleNormalDirections_AndReuseReset()
        {
            var wrapPoly = new Polygon2d(new[] {
                new Vector2d(2, 4.5), // v0 -> v1: Top
                new Vector2d(0, 4.0), // v1 -> v2: Side (left)
                new Vector2d(0, 0.0), // v2 -> v3: Bottom
                new Vector2d(4, 0.0), // v3 -> v4: Side (right)
                new Vector2d(4, 4.0)  // v4 -> v0: Top (wraps into v0 -> v1!)
            });

            var op = new PolygonEdgeRibbon2d { Polygon = wrapPoly, OuterWidth = 0.2, InnerWidth = 0.2 };
            Assert.True(op.Compute());
            Assert.Equal(4, op.RunCount);
            AssertAllTrianglesPositiveZAndFinite(op.Result!);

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

            // Reuse resetting RunCount from 8 -> 4
            op.IncludeHoles = false;
            Assert.True(op.Compute());
            Assert.Equal(4, op.RunCount);
            Assert.Equal(string.Empty, op.Error);
        }

        [Fact]
        public void PolygonEdgeRibbon2d_ExtremeScales_180Spike_Overflows_AndMidLoopCancel()
        {
            // Scale 2^-540 and 2^540 (rotated 45 deg): triangles must NOT underflow or NaN out
            double invS = ExactPoint3.ScaleB(1.0, -540);
            var tinyDiamond = new Polygon2d(new[] {
                new Vector2d(invS, 0), new Vector2d(2 * invS, invS), new Vector2d(invS, 2 * invS), new Vector2d(0, invS)
            });
            var opTiny = new PolygonEdgeRibbon2d {
                Polygon = tinyDiamond,
                OuterWidth = 0.25 * invS,
                InnerWidth = 0.25 * invS,
                TopMinNormalY = -1.0,
                BottomMaxNormalY = -1.0
            };
            Assert.True(opTiny.Compute());
            AssertAllTrianglesPositiveZAndFinite(opTiny.Result!);
            Assert.Equal(8, opTiny.Result!.TriangleCount);

            double bigS = ExactPoint3.ScaleB(1.0, 540);
            var bigDiamond = new Polygon2d(new[] {
                new Vector2d(bigS, 0), new Vector2d(2 * bigS, bigS), new Vector2d(bigS, 2 * bigS), new Vector2d(0, bigS)
            });
            var opBig = new PolygonEdgeRibbon2d {
                Polygon = bigDiamond,
                OuterWidth = 0.25 * bigS,
                InnerWidth = 0.25 * bigS,
                TopMinNormalY = -1.0,
                BottomMaxNormalY = -1.0,
                UvScale = 1.0 / bigS
            };
            Assert.True(opBig.Compute());
            AssertAllTrianglesPositiveZAndFinite(opBig.Result!);
            Assert.Equal(8, opBig.Result!.TriangleCount);

            // 180-degree spike with OuterWidth > 0, InnerWidth > 0 AND OuterWidth == 0, InnerWidth > 0
            var spike = new Polygon2d(new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(5.0, 0.0),
                new Vector2d(10.0, 0.0),
                new Vector2d(5.0, 0.0), // 180-deg fold at (10, 0)!
                new Vector2d(0.0, 2.0)
            });
            var opSpikeBoth = new PolygonEdgeRibbon2d {
                Polygon = spike,
                OuterWidth = 0.2,
                InnerWidth = 0.15,
                TopMinNormalY = -1.0,
                BottomMaxNormalY = -1.0
            };
            Assert.True(opSpikeBoth.Compute());
            AssertAllTrianglesPositiveZAndFinite(opSpikeBoth.Result!);
            // Verify (10,0) keeps both OuterWidth and InnerWidth and does not shoot past x = 10.0
            foreach (int vid in opSpikeBoth.Result!.VertexIndices()) {
                Vector3d v = opSpikeBoth.Result.GetVertex(vid);
                Assert.True(v.x <= 10.0 + 1e-9, $"180 spike overshot tip: x={v.x}");
            }
            Assert.Contains(opSpikeBoth.Result.Vertices(), v => v.x > 9.9 && Math.Abs(v.y - 0.15) < 1e-9);
            Assert.Contains(opSpikeBoth.Result.Vertices(), v => v.x > 9.9 && Math.Abs(v.y + 0.2) < 1e-9);

            var opSpikeInnerOnly = new PolygonEdgeRibbon2d {
                Polygon = spike,
                OuterWidth = 0.0,
                InnerWidth = 0.2,
                TopMinNormalY = -1.0,
                BottomMaxNormalY = -1.0
            };
            Assert.True(opSpikeInnerOnly.Compute());
            AssertAllTrianglesPositiveZAndFinite(opSpikeInnerOnly.Result!);
            Assert.Contains(opSpikeInnerOnly.Result!.Vertices(), v => v.x > 9.9 && Math.Abs(v.y - 0.2) < 1e-9);

            // Width / Miter / UV float overflow tests
            var unitSq = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1)
            });
            // 1e308 on axis-aligned open runs stays finite without false OuterWidth + InnerWidth overflow
            var opHugeOpen = new PolygonEdgeRibbon2d { Polygon = unitSq, OuterWidth = 1e308, InnerWidth = 1e308 };
            Assert.True(opHugeOpen.Compute());
            AssertAllTrianglesPositiveZAndFinite(opHugeOpen.Result!);

            // Mitered 1.5e308 overflows sqrt(2) * 1.5e308 -> InvalidInput
            var opOverflow = new PolygonEdgeRibbon2d {
                Polygon = unitSq,
                OuterWidth = 1.5e308,
                InnerWidth = 0.0,
                TopMinNormalY = -1.0,
                BottomMaxNormalY = -1.0
            };
            Assert.False(opOverflow.Compute());
            Assert.Equal(RibbonStatus.InvalidInput, opOverflow.Status);
            Assert.Null(opOverflow.Result);

            // MiterLimit = 2.0 on acute corner with OuterWidth = 1e308 overflows cap -> InvalidInput
            opOverflow.Polygon = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0.2), new Vector2d(0, 0.5)
            });
            opOverflow.OuterWidth = 1e308;
            opOverflow.InnerWidth = 0.0;
            opOverflow.MiterLimit = 2.0;
            Assert.False(opOverflow.Compute());
            Assert.Equal(RibbonStatus.InvalidInput, opOverflow.Status);

            var hugeArcPoly = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(1e308, 0), new Vector2d(0, 1)
            });
            var opArcOverflow = new PolygonEdgeRibbon2d { Polygon = hugeArcPoly, OuterWidth = 1.0, InnerWidth = 1.0, UvScale = 1.0 };
            Assert.False(opArcOverflow.Compute());
            Assert.Equal(RibbonStatus.InvalidInput, opArcOverflow.Status);

            // Mid-loop cancellation + clean reuse
            var refOp = new PolygonEdgeRibbon2d { Polygon = unitSq, OuterWidth = 0.2, InnerWidth = 0.2 };
            Assert.True(refOp.Compute());

            using (var cts = new CancellationTokenSource()) {
                int steps = 0;
                var opCancel = new PolygonEdgeRibbon2d {
                    Polygon = unitSq,
                    OuterWidth = 0.2,
                    InnerWidth = 0.2,
                    Cancellation = cts.Token,
                    OnStepForTests = () => {
                        if (++steps == 2) cts.Cancel();
                    }
                };
                Assert.False(opCancel.Compute());
                Assert.Equal(RibbonStatus.Cancelled, opCancel.Status);
                Assert.Null(opCancel.Result);
                Assert.Equal(0, opCancel.RunCount);

                opCancel.OnStepForTests = null;
                opCancel.Cancellation = CancellationToken.None;
                Assert.True(opCancel.Compute());
                Assert.Equal(RibbonStatus.Success, opCancel.Status);
                Assert.Equal("", Invariance.Difference(refOp.Result!, opCancel.Result!));
            }
        }

        [Fact]
        public void PolygonEdgeRibbon2d_AcuteCornerMiterClamping()
        {
            var wedge = new Polygon2d(new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(10.0, 0.2),
                new Vector2d(0.0, 0.5)
            });

            var op = new PolygonEdgeRibbon2d {
                Polygon = wedge,
                OuterWidth = 0.25,
                InnerWidth = 0.1,
                TopMinNormalY = -1.0,
                BottomMaxNormalY = -1.0,
                MiterLimit = 1.5
            };
            Assert.True(op.Compute());
            Assert.Equal(1, op.RunCount);
            AssertAllTrianglesPositiveZAndFinite(op.Result!);

            double maxTipDist = 0.0;
            var tip = new Vector2d(10.0, 0.2);
            foreach (int vid in op.Result!.VertexIndices()) {
                Vector3d p = op.Result.GetVertex(vid);
                if (p.x > 9.0)
                    maxTipDist = Math.Max(maxTipDist, new Vector2d(p.x, p.y).Distance(tip));
            }
            Assert.True(maxTipDist < 0.7, $"Acute tip miter exceeded limit: {maxTipDist}");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void PolygonEdgeRibbon2d_SimilarityInvariance(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            var square = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2)
            });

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
                Assert.Equal(op0.RunCount, op1.RunCount);
                Assert.Equal(op0.Result!.VertexCount, mapped.VertexCount);
                Assert.Equal(op0.Result.TriangleCount, mapped.TriangleCount);
                double tol = 16 * s.Resolution(2.0);
                foreach (int vid in op0.Result.VertexIndices()) {
                    Assert.True(op0.Result.GetVertex(vid).Distance(mapped.GetVertex(vid)) <= tol,
                        $"{simName} v{vid} exceeded {tol}");
                    Assert.Equal(op0.Result.GetVertexColor(vid), mapped.GetVertexColor(vid));
                    Assert.True((op0.Result.GetVertexUV(vid) - mapped.GetVertexUV(vid)).Length < 1e-4f);
                }
                foreach (int tid in op0.Result.TriangleIndices())
                    Assert.Equal(op0.Result.GetTriangleGroup(tid), mapped.GetTriangleGroup(tid));
            }
        }

        // ------------------------------------------------------------------ FeatheredSkirt2d

        [Fact]
        public void FeatheredSkirt2d_CoreAndSkirt_AreasColorsGroupsWindingAndZeroTJunctions()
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
            Assert.Equal(20.0, TotalSignedAreaXY(mesh, groupFilter: 0), 12);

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

            // QualityMesh2 refined core (CoreMaxEdgeLength > 0): interior refines AND zero T-junctions on boundary!
            FeatheredSkirt2d refined = FeatheredSkirt2d.BuildOpaqueCoreAndSkirt(gp, featherWidth: 0.25, coreMaxEdgeLength: 0.75);
            Assert.Equal(RibbonStatus.Success, refined.Status);
            Assert.False(refined.SteinerLimitReached);
            Assert.True(refined.CoreTriangleCount > skirt.CoreTriangleCount);
            Assert.Equal(20.0, TotalSignedAreaXY(refined.Result!, groupFilter: 0), 12);
            AssertAllTrianglesPositiveZAndFinite(refined.Result!);

            // Verify every core boundary edge matches a skirt inner edge 1-to-1 (zero T-junctions)
            var coreBoundaryEdges = new HashSet<(Vector2d, Vector2d)>();
            foreach (int eid in refined.Result!.EdgeIndices()) {
                Index2i et = refined.Result.GetEdgeT(eid);
                int gA = refined.Result.GetTriangleGroup(et.a);
                int gB = et.b >= 0 ? refined.Result.GetTriangleGroup(et.b) : -1;
                if ((gA == 0 && gB != 0) || (gB == 0 && gA != 0)) {
                    Index2i ev = refined.Result.GetEdgeV(eid);
                    Vector2d pa = new Vector2d(refined.Result.GetVertex(ev.a).x, refined.Result.GetVertex(ev.a).y);
                    Vector2d pb = new Vector2d(refined.Result.GetVertex(ev.b).x, refined.Result.GetVertex(ev.b).y);
                    coreBoundaryEdges.Add(pa.CompareTo(pb) <= 0 ? (pa, pb) : (pb, pa));
                }
            }
            var skirtInnerEdges = new HashSet<(Vector2d, Vector2d)>();
            foreach (int eid in refined.Result.EdgeIndices()) {
                Index2i et = refined.Result.GetEdgeT(eid);
                if (refined.Result.GetTriangleGroup(et.a) != 1 || et.b >= 0)
                    continue;
                Index2i ev = refined.Result.GetEdgeV(eid);
                if (refined.Result.GetVertexUV(ev.a).y == 0.0f && refined.Result.GetVertexUV(ev.b).y == 0.0f) {
                    Vector2d pa = new Vector2d(refined.Result.GetVertex(ev.a).x, refined.Result.GetVertex(ev.a).y);
                    Vector2d pb = new Vector2d(refined.Result.GetVertex(ev.b).x, refined.Result.GetVertex(ev.b).y);
                    skirtInnerEdges.Add(pa.CompareTo(pb) <= 0 ? (pa, pb) : (pb, pa));
                }
            }
            Assert.True(coreBoundaryEdges.Count > 8);
            Assert.Equal(coreBoundaryEdges.Count, skirtInnerEdges.Count);
            Assert.True(coreBoundaryEdges.SetEquals(skirtInnerEdges));
        }

        [Fact]
        public void FeatheredSkirt2d_InwardReversedWinding_IncludeHolesFalse_Extremes_AndMidLoopCancel()
        {
            // Reversed winding (CW outer + CCW hole) must still normalize cleanly to outward skirt
            var cwOuter = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(0, 4), new Vector2d(4, 4), new Vector2d(4, 0)
            });
            var ccwHole = new Polygon2d(new[] {
                new Vector2d(1, 1), new Vector2d(3, 1), new Vector2d(3, 3), new Vector2d(1, 3)
            });
            var gpReversed = new GeneralPolygon2d(cwOuter);
            gpReversed.AddHole(ccwHole, bCheckContainment: false, bCheckOrientation: false);

            var opRev = FeatheredSkirt2d.BuildOpaqueCoreAndSkirt(gpReversed, featherWidth: 0.25);
            Assert.Equal(RibbonStatus.Success, opRev.Status);
            Assert.Equal(12.0, TotalSignedAreaXY(opRev.Result!, groupFilter: 0), 12);
            AssertAllTrianglesPositiveZAndFinite(opRev.Result!);

            // IncludeHoles = false keeps core hole area = 12 while omitting hole skirt (only 8 outer skirt triangles)
            var opNoHoleSkirt = FeatheredSkirt2d.BuildOpaqueCoreAndSkirt(gpReversed, featherWidth: 0.25, includeHoles: false);
            Assert.Equal(RibbonStatus.Success, opNoHoleSkirt.Status);
            Assert.Equal(12.0, TotalSignedAreaXY(opNoHoleSkirt.Result!, groupFilter: 0), 12);
            Assert.Equal(8, opNoHoleSkirt.SkirtTriangleCount);

            // Inward skirt WITH BuildOpaqueCore = true
            var square = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4)
            });
            var opInwardWithCore = new FeatheredSkirt2d {
                Polygon = square,
                FeatherWidth = 0.5,
                Outward = false,
                BuildOpaqueCore = true
            };
            Assert.True(opInwardWithCore.Compute());
            Assert.Equal(16.0, TotalSignedAreaXY(opInwardWithCore.Result!, groupFilter: 0), 12);
            Assert.Equal(7.0, TotalSignedAreaXY(opInwardWithCore.Result!, groupFilter: 1), 12);
            AssertAllTrianglesPositiveZAndFinite(opInwardWithCore.Result!);

            // Scale 2^-540 and concave 2^540 with BuildOpaqueCore = false
            double invS = ExactPoint3.ScaleB(1.0, -540);
            var tinySq = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(invS, 0), new Vector2d(invS, invS), new Vector2d(0, invS)
            });
            var opTiny = new FeatheredSkirt2d { Polygon = tinySq, FeatherWidth = 0.2 * invS, BuildOpaqueCore = false };
            Assert.True(opTiny.Compute());
            AssertAllTrianglesPositiveZAndFinite(opTiny.Result!);

            double bigS = ExactPoint3.ScaleB(1.0, 540);
            var bigConcave = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2 * bigS, 0), new Vector2d(2 * bigS, bigS),
                new Vector2d(bigS, bigS), new Vector2d(bigS, 2 * bigS), new Vector2d(0, 2 * bigS)
            });
            var opBig = new FeatheredSkirt2d { Polygon = bigConcave, FeatherWidth = 0.2 * bigS, BuildOpaqueCore = false, UvScale = 1.0 / bigS };
            Assert.True(opBig.Compute());
            AssertAllTrianglesPositiveZAndFinite(opBig.Result!);

            // Float UV overflow at (1e40, 1e40) with BuildOpaqueCore = true -> InvalidInput
            var hugeValidCoord = new Polygon2d(new[] {
                new Vector2d(1e40, 1e40), new Vector2d(1e40 + 1e34, 1e40), new Vector2d(1e40, 1e40 + 1e34)
            });
            var opUvOverflow = new FeatheredSkirt2d { Polygon = hugeValidCoord, FeatherWidth = 1e33, BuildOpaqueCore = true, UvScale = 1.0 };
            Assert.False(opUvOverflow.Compute());
            Assert.Equal(RibbonStatus.InvalidInput, opUvOverflow.Status);
            Assert.Null(opUvOverflow.Result);

            // Mid-loop cancellation + clean reuse
            var refOp = FeatheredSkirt2d.BuildOpaqueCoreAndSkirt(square, featherWidth: 0.25);
            using (var cts = new CancellationTokenSource()) {
                int steps = 0;
                var opCancel = new FeatheredSkirt2d {
                    Polygon = square,
                    FeatherWidth = 0.25,
                    Cancellation = cts.Token,
                    OnStepForTests = () => {
                        if (++steps == 2) cts.Cancel();
                    }
                };
                Assert.False(opCancel.Compute());
                Assert.Equal(RibbonStatus.Cancelled, opCancel.Status);
                Assert.Null(opCancel.Result);
                Assert.Equal(0, opCancel.CoreTriangleCount);
                Assert.Equal(0, opCancel.SkirtTriangleCount);

                opCancel.OnStepForTests = null;
                opCancel.Cancellation = CancellationToken.None;
                Assert.True(opCancel.Compute());
                Assert.Equal(RibbonStatus.Success, opCancel.Status);
                Assert.Equal("", Invariance.Difference(refOp.Result!, opCancel.Result!));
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
                foreach (int tid in op0.Result!.TriangleIndices())
                    Assert.Equal(op0.Result.GetTriangleGroup(tid), mapped.GetTriangleGroup(tid));
            } else {
                double expectedCoreArea = 16.0 * s.Scale * s.Scale;
                Assert.Equal(expectedCoreArea, TotalSignedAreaXY(op1.Result!, 0), 8);
                AssertAllTrianglesPositiveZAndFinite(op1.Result!);
                Assert.True(op1.CoreTriangleCount > 0 && op1.SkirtTriangleCount > 0);
                if (!s.IsRotated && s.Name != "scale 1e-3" && s.Name != "scale 1e3") {
                    Assert.Equal(op0.CoreTriangleCount, op1.CoreTriangleCount);
                    Assert.Equal(op0.SkirtTriangleCount, op1.SkirtTriangleCount);
                }
                Assert.True(Invariance.VertexDistance(op0.Result!, mapped) <= 32 * s.Resolution(4.0),
                    $"{simName} vertex distance exceeded 32*Resolution");
                foreach (int tid in mapped.TriangleIndices()) {
                    int grp = mapped.GetTriangleGroup(tid);
                    Assert.True(grp == 0 || grp == 1);
                    Index3i tv = mapped.GetTriangle(tid);
                    for (int k = 0; k < 3; ++k) {
                        Assert.Equal(Vector3f.AxisZ, mapped.GetVertexNormal(tv[k]));
                        Vector3f col = mapped.GetVertexColor(tv[k]);
                        if (grp == 0)
                            Assert.Equal(Vector3f.One, col);
                        else
                            Assert.Equal(mapped.GetVertexUV(tv[k]).y == 0.0f ? Vector3f.One : Vector3f.Zero, col);
                    }
                }
            }
        }
    }
}
