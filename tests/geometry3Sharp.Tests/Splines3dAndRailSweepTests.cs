using System;
using System.Collections.Generic;
using g3;
using g3.CoreMathPort;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class Splines3dAndRailSweepTests
    {
        static double Pow2(int exp) => CoreMath.Ldexp(1.0, exp);

        static GeneralPolygon2d MakeHollowSquare(double outerHalf, double holeHalf)
        {
            var outer = Polygon2d.MakeRectangle(Vector2d.Zero, 2.0 * outerHalf, 2.0 * outerHalf);
            var hole = Polygon2d.MakeRectangle(Vector2d.Zero, 2.0 * holeHalf, 2.0 * holeHalf);
            hole.Reverse();
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole);
            return gp;
        }

        static Polygon2d MakeLProfile(double scale = 1.0)
        {
            return new Polygon2d(new[] {
                new Vector2d(0.0, 0.0) * scale,
                new Vector2d(1.0, 0.0) * scale,
                new Vector2d(1.0, 0.35) * scale,
                new Vector2d(0.35, 0.35) * scale,
                new Vector2d(0.35, 1.0) * scale,
                new Vector2d(0.0, 1.0) * scale
            });
        }

        static GeneralPolygon2d ScaleProfile(GeneralPolygon2d profile, double scale)
        {
            var copy = new GeneralPolygon2d(profile);
            copy.Scale(new Vector2d(scale, scale), Vector2d.Zero);
            return copy;
        }

        static HashSet<int> CollectGroups(DMesh3 mesh)
        {
            var groups = new HashSet<int>();
            foreach (int tid in mesh.TriangleIndices())
                groups.Add(mesh.GetTriangleGroup(tid));
            return groups;
        }

        static double PointToSegmentDist(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = b - a;
            double len2 = ab.LengthSquared;
            if (!(len2 > 0.0)) return p.Distance(a);
            double t = MathUtil.Clamp((p - a).Dot(ab) / len2, 0.0, 1.0);
            return p.Distance(a + t * ab);
        }

        static double ScaledSignedVolume(DMesh3 mesh)
        {
            Vector3d origin = Vector3d.Zero;
            bool first = true;
            double maxAbs = 0.0;
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                if (first) { origin = p; first = false; }
                Vector3d d = p - origin;
                double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                if (m > maxAbs) maxAbs = m;
            }
            if (!(maxAbs > 0.0)) return 0.0;
            ulong bits = (ulong)BitConverter.DoubleToInt64Bits(maxAbs);
            int exp = (int)((bits >> 52) & 0x7FFUL) - 1023;
            double inv = CoreMath.Ldexp(1.0, -exp);
            double vol = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = (mesh.GetVertex(t.a) - origin) * inv;
                Vector3d b = (mesh.GetVertex(t.b) - origin) * inv;
                Vector3d c = (mesh.GetVertex(t.c) - origin) * inv;
                vol += a.Dot(b.Cross(c));
            }
            return vol / 6.0;
        }

        static bool AllAttributesFinite(DMesh3 mesh, bool expectNormals, bool expectUvs)
        {
            if (expectNormals != mesh.HasVertexNormals) return false;
            if (expectUvs != mesh.HasVertexUVs) return false;
            foreach (int v in mesh.VertexIndices()) {
                if (!mesh.GetVertex(v).IsFinite) return false;
                if (mesh.HasVertexNormals) {
                    Vector3f n = mesh.GetVertexNormal(v);
                    if (!n.IsFinite) return false;
                    if (Math.Abs(n.Length - 1.0f) > 1e-4f) return false;
                }
                if (mesh.HasVertexUVs) {
                    Vector2f uv = mesh.GetVertexUV(v);
                    if (!uv.IsFinite) return false;
                    if (uv.x < -1e-5f || uv.x > 1.0f + 1e-5f || uv.y < -1e-5f || uv.y > 1.0f + 1e-5f)
                        return false;
                }
            }
            return true;
        }

        // ==================== NURBSCurve3 Tests ====================

        [Fact]
        public void Nurbs3_CircularArcAndFullCircle_ExactRadiusInTiltedFrame()
        {
            var center = new Vector3d(12.5, -7.25, 4.0);
            var xAxis = new Vector3d(1.0, 2.0, -1.0);
            var yAxis = new Vector3d(0.5, 1.5, 2.0); // non-orthogonal, non-unit
            double radius = 3.5;

            Vector3d u = xAxis.Normalized;
            Vector3d v = (yAxis - yAxis.Dot(u) * u).Normalized;
            Vector3d planeNormal = u.Cross(v).Normalized;

            double[] sweeps = { Math.PI * 0.4, Math.PI, 1.45 * Math.PI, -0.75 * Math.PI, 2.0 * Math.PI };
            foreach (double sweep in sweeps) {
                NURBSCurve3 arc = NURBSCurve3.CreateCircularArc(center, xAxis, yAxis, radius, 0.3, sweep);
                for (int i = 0; i <= 40; ++i) {
                    double t = arc.DomainMin + (arc.DomainLength * i) / 40.0;
                    Vector3d p = arc.Position(t);
                    Vector3d d = p - center;
                    Assert.True(Math.Abs(d.Length - radius) < 1e-13 * radius, $"sweep={sweep}, err={Math.Abs(d.Length - radius)}");
                    Assert.True(Math.Abs(d.Dot(planeNormal)) < 1e-13 * radius);
                    Assert.True(Math.Abs(arc.Curvature(t) - 1.0 / radius) < 1e-12 / radius);
                    Assert.True(Math.Abs(arc.Torsion(t)) < 1e-11 / radius);
                }
                Assert.True(Math.Abs(arc.ArcLength - radius * Math.Abs(sweep)) < 1e-10 * radius);
            }

            NURBSCurve3 fullCircle = NURBSCurve3.CreateCircle(center, planeNormal, radius);
            Assert.True(fullCircle.IsClosed);
            Assert.True(fullCircle.Position(0.0).Distance(fullCircle.Position(1.0)) < 1e-13 * radius);
            for (int i = 0; i <= 64; ++i) {
                double t = i / 64.0;
                Vector3d p = fullCircle.Position(t);
                Assert.True(Math.Abs((p - center).Length - radius) < 1e-13 * radius);
                Assert.True(Math.Abs((p - center).Dot(planeNormal)) < 1e-13 * radius);
            }
            Assert.True(Math.Abs(fullCircle.ArcLength - 2.0 * Math.PI * radius) < 1e-10 * radius);
        }

        [Fact]
        public void Nurbs3_DerivativesAndTwistedCubicCurvatureTorsion_MatchExact()
        {
            // Rational degree-3 curve with non-uniform knots and non-unit weights.
            var pts = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 2.5, -0.5),
                new Vector3d(2.5, 1.0, 1.8),
                new Vector3d(4.0, -1.2, 2.2),
                new Vector3d(5.2, 0.8, 0.5),
                new Vector3d(6.5, 2.0, -1.0)
            };
            var knots = new[] { 0.0, 0.0, 0.0, 0.0, 0.35, 0.72, 1.0, 1.0, 1.0, 1.0 };
            var weights = new[] { 1.0, 2.5, 0.7, 3.0, 1.2, 1.0 };
            var curve = new NURBSCurve3(3, pts, knots, weights);

            double h = 1e-6;
            foreach (double t in new[] { 0.12, 0.3, 0.5, 0.65, 0.88 }) {
                Vector3d pM = curve.Position(t - h);
                Vector3d p0 = curve.Position(t);
                Vector3d pP = curve.Position(t + h);
                Vector3d fd1 = (pP - pM) / (2.0 * h);
                Vector3d fd2 = (pP - 2.0 * p0 + pM) / (h * h);
                Assert.True((curve.Derivative1(t) - fd1).Length < 1e-7 * Math.Max(1.0, fd1.Length));
                Assert.True((curve.Derivative2(t) - fd2).Length < 1e-4 * Math.Max(1.0, fd2.Length));
                Assert.True(Math.Abs(curve.Tangent(t).Length - 1.0) < 1e-13);

                Vector3d d1P = curve.Derivative2(t + h);
                Vector3d d1M = curve.Derivative2(t - h);
                Vector3d fd3 = (d1P - d1M) / (2.0 * h);
                Assert.True((curve.Derivative3(t) - fd3).Length < 1e-4 * Math.Max(1.0, fd3.Length));
            }

            // Exact twisted cubic C(t) = (t, t^2, t^3) in Bernstein form on [0, 1].
            var twisted = NURBSCurve3.CreateOpenUniform(3, new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0 / 3.0, 0.0, 0.0),
                new Vector3d(2.0 / 3.0, 1.0 / 3.0, 0.0),
                new Vector3d(1.0, 1.0, 1.0)
            });
            foreach (double t in new[] { 0.0, 0.25, 0.5, 0.75, 1.0 }) {
                double q = 9.0 * t * t * t * t + 9.0 * t * t + 1.0;
                double s = 1.0 + 4.0 * t * t + 9.0 * t * t * t * t;
                double expectedKappa = 2.0 * Math.Sqrt(q) / (s * Math.Sqrt(s));
                double expectedTau = 3.0 / q;
                Assert.True(Math.Abs(twisted.Curvature(t) - expectedKappa) < 1e-12, $"t={t}");
                Assert.True(Math.Abs(twisted.Torsion(t) - expectedTau) < 1e-12, $"t={t}");
            }

            // Periodic smooth helix approximation: check curvature and torsion stay close to analytic formulas.
            double a = 2.0, b = 0.6;
            int nH = 48;
            var hPts = new Vector3d[nH];
            for (int i = 0; i < nH; ++i) {
                double th = 4.0 * Math.PI * i / (nH - 1);
                hPts[i] = new Vector3d(a * Math.Cos(th), a * Math.Sin(th), b * th);
            }
            var helix = NURBSCurve3.CreateOpenUniform(3, hPts);
            double helixKappa = a / (a * a + b * b);
            double helixTau = b / (a * a + b * b);
            Assert.True(Math.Abs(helix.Curvature(0.5) - helixKappa) < 0.03 * helixKappa);
            Assert.True(Math.Abs(helix.Torsion(0.5) - helixTau) < 0.05 * helixTau);
        }

        [Fact]
        public void Nurbs3_PeriodicClosed_HasC2SeamContinuity()
        {
            var unique = new[] {
                new Vector3d( 3.0,  0.0,  0.8),
                new Vector3d( 1.5,  2.6, -0.7),
                new Vector3d(-1.5,  2.6,  0.9),
                new Vector3d(-3.0,  0.0, -0.5),
                new Vector3d(-1.5, -2.6,  0.6),
                new Vector3d( 1.5, -2.6, -0.9)
            };
            var w = new[] { 1.0, 1.8, 0.9, 2.2, 1.1, 1.4 };
            NURBSCurve3 loop = NURBSCurve3.CreatePeriodicClosed(3, unique, w);

            Assert.True(loop.IsClosed);
            Assert.True(loop.IsPeriodic);
            Assert.Equal(unique.Length + 3, loop.ControlPointCount);
            Assert.True(loop.Position(0.0).Distance(loop.Position(1.0)) < 1e-13);
            Assert.True(loop.Position(0.3).Distance(loop.Position(2.3)) < 1e-13);

            double eps = 1e-6;
            Assert.True(loop.Position(eps).Distance(loop.Position(1.0 - eps)) < 1e-4);
            Vector3d d1L = loop.Derivative1(1.0 - eps);
            Vector3d d1R = loop.Derivative1(eps);
            Assert.True((d1L - d1R).Length / d1R.Length < 1e-4);
            Vector3d d2L = loop.Derivative2(1.0 - eps);
            Vector3d d2R = loop.Derivative2(eps);
            Assert.True((d2L - d2R).Length / d2R.Length < 1e-3);
        }

        [Fact]
        public void Nurbs3_BoehmKnotInsertion_PreservesGeometry()
        {
            var circle = NURBSCurve3.CreateCircle(new Vector3d(1, -2, 3), new Vector3d(1, 1, 0), new Vector3d(0, 1, 1), 2.5);
            NURBSCurve3 inserted1 = circle.InsertKnot(0.125, 1);
            Assert.Equal(circle.ControlPointCount + 1, inserted1.ControlPointCount);
            Assert.Equal(circle.Knots.Count + 1, inserted1.Knots.Count);

            var rational = NURBSCurve3.CreateOpenUniform(3, new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(1, 3, -1),
                new Vector3d(2.5, -2, 2),
                new Vector3d(4, 1, 3),
                new Vector3d(6, 2, 0)
            }, new[] { 1.0, 2.0, 0.5, 3.0, 1.0 });
            NURBSCurve3 inserted2 = rational.InsertKnot(0.4, 2);
            Assert.Equal(rational.ControlPointCount + 2, inserted2.ControlPointCount);
            Assert.Equal(rational.Knots.Count + 2, inserted2.Knots.Count);

            for (int i = 0; i <= 100; ++i) {
                double t = i / 100.0;
                Assert.True(circle.Position(t).Distance(inserted1.Position(t)) < 1e-13);
                Assert.True(rational.Position(t).Distance(inserted2.Position(t)) < 1e-13);
                Assert.True((rational.Derivative1(t) - inserted2.Derivative1(t)).Length < 1e-11);
            }
        }

        [Fact]
        public void Nurbs3_SampleAdaptive_MeetsChordAngleBoundsAndCap()
        {
            var circle = NURBSCurve3.CreateCircle(Vector3d.Zero, Vector3d.AxisZ, 5.0);
            double tol = 1e-3;
            PolyLine3d poly = circle.SampleAdaptive(tol, maxAngleDegrees: 10.0, maxSamples: 5000);
            Assert.True(poly.VertexCount >= 36 && poly.VertexCount <= 5000);
            Assert.True(poly.Start.Distance(poly.End) < 1e-12);

            double maxErr = 0.0;
            for (int i = 0; i < poly.VertexCount - 1; ++i) {
                Vector3d a = poly[i], b = poly[i + 1];
                Vector3d mid = 0.5 * (a + b);
                Vector3d onCircle = mid.Normalized * 5.0;
                maxErr = Math.Max(maxErr, PointToSegmentDist(onCircle, a, b));
            }
            Assert.True(maxErr <= tol * 1.05, $"maxErr={maxErr}");

            PolyLine3d capped = circle.SampleAdaptive(1e-7, maxAngleDegrees: 1.0, maxSamples: 12);
            Assert.True(capped.VertexCount <= 12);
        }

        [Fact]
        public void Nurbs3_ClosestParameter_AccurateOnOpenCircleAndPeriodic()
        {
            var center = new Vector3d(2.0, -3.0, 1.0);
            var normal = new Vector3d(1.0, 2.0, 3.0).Normalized;
            var circle = NURBSCurve3.CreateCircle(center, normal, 4.0);

            double trueT = 0.37;
            Vector3d onCurve = circle.Position(trueT);
            Vector3d radial = (onCurve - center).Normalized;
            Vector3d query = onCurve + 1.5 * radial + 2.0 * normal;
            double foundT = circle.ClosestParameter(query);
            Vector3d foundP = circle.Position(foundT);
            Assert.True(foundP.Distance(onCurve) < 1e-11, $"dist={foundP.Distance(onCurve)}");

            Vector3d onQuery = circle.Position(0.81);
            double onDist = circle.ClosestPoint(onQuery).Distance(onQuery);
            Assert.True(onDist < 1e-12, $"onDist={onDist}");

            // Open curve endpoint check.
            var open = NURBSCurve3.CreateOpenUniform(3, new[] {
                new Vector3d(0, 0, 0), new Vector3d(1, 1, 0), new Vector3d(2, 0, 1), new Vector3d(3, 1, 0)
            });
            Assert.Equal(0.0, open.ClosestParameter(new Vector3d(-5, 0, 0)), 12);
            Assert.Equal(1.0, open.ClosestParameter(new Vector3d(10, 0, 0)), 12);

            // Periodic closed loop orthogonality check.
            var loop = NURBSCurve3.CreatePeriodicClosed(3, new[] {
                new Vector3d(3, 0, 0), new Vector3d(0, 3, 1), new Vector3d(-3, 0, 0), new Vector3d(0, -3, -1)
            });
            var qLoop = new Vector3d(1.2, 2.5, 0.8);
            double tLoop = loop.ClosestParameter(qLoop);
            Vector3d diff = loop.Position(tLoop) - qLoop;
            Vector3d d1 = loop.Derivative1(tLoop);
            double ortho = Math.Abs(diff.Dot(d1)) / (diff.Length * d1.Length);
            Assert.True(ortho < 1e-11, $"tLoop={tLoop}, ortho={ortho}, dist={diff.Length}");
        }

        [Fact]
        public void Nurbs3_ExtremeScales_AndFarFromOrigin()
        {
            double[] scales = { Pow2(-540), Pow2(540) };
            foreach (double s in scales) {
                var c = NURBSCurve3.CreateCircle(Vector3d.Zero, new Vector3d(1, 1, 1), s);
                for (int i = 0; i <= 16; ++i) {
                    double t = i / 16.0;
                    Vector3d p = c.Position(t);
                    Assert.True(p.IsFinite);
                    double len = Math.Sqrt(CoreMath.Ldexp(p.x, -(s < 1 ? -540 : 540)) * CoreMath.Ldexp(p.x, -(s < 1 ? -540 : 540))
                                         + CoreMath.Ldexp(p.y, -(s < 1 ? -540 : 540)) * CoreMath.Ldexp(p.y, -(s < 1 ? -540 : 540))
                                         + CoreMath.Ldexp(p.z, -(s < 1 ? -540 : 540)) * CoreMath.Ldexp(p.z, -(s < 1 ? -540 : 540)));
                    Assert.True(Math.Abs(len - 1.0) < 1e-13);
                    Vector3d tan = c.Tangent(t);
                    Assert.True(tan.IsFinite && Math.Abs(tan.Length - 1.0) < 1e-13);
                    Assert.True(MathUtil.IsFinite(c.Curvature(t)));
                }
                NURBSCurve3 ins = c.InsertKnot(0.125, 1);
                Assert.True(ins.Position(0.3).IsFinite);
                PolyLine3d adp = c.SampleAdaptive(0.01 * s, 20.0, 200);
                Assert.True(adp.VertexCount >= 8);
                Assert.True(MathUtil.IsFinite(c.ArcLength));
                double tNear = c.ClosestParameter(c.Position(0.42) * 1.25);
                Assert.True(Math.Abs(tNear - 0.42) < 1e-10);
            }

            // Far from origin (1e8) with extreme weight scaling.
            var offset = new Vector3d(1e8, -1e8, 5e7);
            var far = NURBSCurve3.CreateOpenUniform(3, new[] {
                offset + new Vector3d(0, 0, 0),
                offset + new Vector3d(1, 2, 0),
                offset + new Vector3d(2, -1, 1),
                offset + new Vector3d(3, 1, 2)
            }, new[] { Pow2(500), Pow2(501), Pow2(499), Pow2(500) });
            Assert.True(far.Position(0.5).IsFinite);
            Assert.True(Math.Abs(far.Tangent(0.5).Length - 1.0) < 1e-13);
            Assert.True(MathUtil.IsFinite(far.ArcLength));
            var rev = far.Reversed();
            Assert.True(rev.Position(0.25).Distance(far.Position(0.75)) < 1e-6);
        }

        [Fact]
        public void Nurbs3_InvalidInputs_Throw()
        {
            var pts = new[] { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, new Vector3d(1, 1, 1) };
            Assert.Throws<ArgumentOutOfRangeException>(() => NURBSCurve3.CreateOpenUniform(0, pts));
            Assert.Throws<ArgumentException>(() => NURBSCurve3.CreateOpenUniform(4, pts));
            Assert.Throws<ArgumentException>(() => new NURBSCurve3(2, pts, new[] { 0.0, 0.0, 1.0 }));
            Assert.Throws<ArgumentException>(() => new NURBSCurve3(2, pts, new[] { 0.0, 0.0, 0.0, 0.8, 0.5, 1.0, 1.0 }));
            Assert.Throws<ArgumentException>(() => NURBSCurve3.CreateOpenUniform(2, pts, new[] { 1.0, 0.0, 1.0, 1.0 }));
            Assert.Throws<ArgumentException>(() => NURBSCurve3.CreateOpenUniform(2, pts, new[] { 1.0, double.NaN, 1.0, 1.0 }));
            Assert.Throws<ArgumentException>(() => NURBSCurve3.CreateOpenUniform(2, new[] { Vector3d.Zero, new Vector3d(double.PositiveInfinity, 0, 0), Vector3d.AxisX }));
            Assert.Throws<ArgumentException>(() => NURBSCurve3.CreateCircularArc(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisX * 2.0, 1.0, 0.0, 1.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => NURBSCurve3.CreateCircularArc(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, 0.0, 0.0, 1.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => NURBSCurve3.CreateCircularArc(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, 1.0, 0.0, 3.0 * Math.PI));
            Assert.Throws<ArgumentException>(() => NURBSCurve3.CreatePeriodicClosed(3, new[] { Vector3d.Zero, Vector3d.AxisX }));

            var c = NURBSCurve3.CreateOpenUniform(3, pts);
            Assert.Throws<ArgumentOutOfRangeException>(() => c.InsertKnot(-0.1, 1));
            Assert.Throws<ArgumentException>(() => c.InsertKnot(0.5, 4));
            Assert.Throws<ArgumentOutOfRangeException>(() => c.SampleUniform(1));
            Assert.Throws<ArgumentOutOfRangeException>(() => c.SampleUniform(NURBSCurve3.MaxUniformSamples + 1));
            Assert.Throws<ArgumentOutOfRangeException>(() => c.SampleAdaptive(0.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => c.SampleAdaptive(0.1, 200.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => c.SampleAdaptive(0.1, 15.0, 1));
        }

        // ==================== CatmullRomCurve3 Tests ====================

        [Fact]
        public void CatmullRom3_OpenClosedAndTwoPoint_DerivativesMatchFiniteDiff()
        {
            var openPts = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.2, 2.0, 0.5),
                new Vector3d(3.0, 1.0, -1.0),
                new Vector3d(4.5, -0.5, 1.5),
                new Vector3d(6.0, 1.2, 0.0)
            };
            var modes = new[] {
                CatmullRomParameterization.Uniform,
                CatmullRomParameterization.Centripetal,
                CatmullRomParameterization.Chordal
            };
            double h = 1e-6;
            foreach (var mode in modes) {
                var open = new CatmullRomCurve3(openPts, closed: false, mode);
                for (int i = 0; i < openPts.Length; ++i)
                    Assert.Equal(openPts[i], open.Position(i));

                // G1 unit tangent continuity across interior knots (and C1 for Uniform).
                for (int i = 1; i < openPts.Length - 1; ++i) {
                    Vector3d tL = open.Tangent(i - 1e-7);
                    Vector3d tR = open.Tangent(i + 1e-7);
                    Assert.True(tL.Dot(tR) > 0.99999, $"mode={mode}, dot={tL.Dot(tR)}");
                    if (mode == CatmullRomParameterization.Uniform)
                        Assert.True((open.Derivative1(i - 1e-7) - open.Derivative1(i + 1e-7)).Length < 1e-5);
                }

                // Finite-difference derivative check inside segment (optimal steps: h1 = 1e-6 for D1, h2 = 1e-4 for D2).
                double h2 = 1e-4;
                foreach (double t in new[] { 0.4, 1.35, 2.7, 3.55 }) {
                    Vector3d pM = open.Position(t - h), pP = open.Position(t + h);
                    Vector3d fd1 = (pP - pM) / (2.0 * h);
                    Vector3d pM2 = open.Position(t - h2), p0 = open.Position(t), pP2 = open.Position(t + h2);
                    Vector3d fd2 = (pP2 - 2.0 * p0 + pM2) / (h2 * h2);
                    double e1 = (open.Derivative1(t) - fd1).Length;
                    double e2 = (open.Derivative2(t) - fd2).Length;
                    Assert.True(e1 < 1e-7 * Math.Max(1.0, fd1.Length), $"mode={mode}, t={t}, e1={e1}, fd1={fd1}, a1={open.Derivative1(t)}");
                    Assert.True(e2 < 1e-4 * Math.Max(1.0, fd2.Length), $"mode={mode}, t={t}, e2={e2}, fd2={fd2}, a2={open.Derivative2(t)}");
                    Assert.True(MathUtil.IsFinite(open.Curvature(t)), $"kappa not finite mode={mode}, t={t}");
                    Assert.True(MathUtil.IsFinite(open.Torsion(t)), $"tau not finite mode={mode}, t={t}");
                }

                var loop = new CatmullRomCurve3(openPts, closed: true, mode);
                double dClose = loop.Position(0.0).Distance(loop.Position(loop.SegmentCount));
                Assert.True(dClose < 1e-13, $"mode={mode}, dClose={dClose}");
                double dWrap = loop.Position(0.2).Distance(loop.Position(loop.SegmentCount + 0.2));
                Assert.True(dWrap < 1e-13, $"mode={mode}, dWrap={dWrap}");

                // 2-point closed loop must stay finite and interpolate both endpoints.
                var twoPt = new CatmullRomCurve3(new[] { new Vector3d(0, 0, 0), new Vector3d(2, 1, -1) }, closed: true, mode);
                Assert.Equal(2, twoPt.SegmentCount);
                Assert.Equal(new Vector3d(0, 0, 0), twoPt.Position(0.0));
                Assert.Equal(new Vector3d(2, 1, -1), twoPt.Position(1.0));
                Assert.True(twoPt.Position(0.5).IsFinite, $"twoPt pos not finite mode={mode}");
                Assert.True(twoPt.Derivative1(0.5).IsFinite, $"twoPt d1 not finite mode={mode}");
            }
        }

        [Fact]
        public void CatmullRom3_Centripetal_IsCuspFreeOnShortMiddleSegment()
        {
            var pts = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(1.0, 0.01, 0.0),
                new Vector3d(0.0, 0.01, 0.0)
            };
            var uniform = new CatmullRomCurve3(pts, closed: false, CatmullRomParameterization.Uniform);
            var centripetal = new CatmullRomCurve3(pts, closed: false, CatmullRomParameterization.Centripetal);

            double maxXUniform = double.NegativeInfinity;
            double maxXCent = double.NegativeInfinity;
            for (int i = 0; i <= 100; ++i) {
                double t = 1.0 + i / 100.0;
                maxXUniform = Math.Max(maxXUniform, uniform.Position(t).x);
                maxXCent = Math.Max(maxXCent, centripetal.Position(t).x);
            }
            Assert.True(maxXCent < 1.02, $"Centripetal overshot: {maxXCent}");
            Assert.True(maxXUniform > 1.1, $"Expected uniform overshoot, got {maxXUniform}");
        }

        [Fact]
        public void CatmullRom3_ExtremeScalesAndChordRatios()
        {
            // No absolute phantom-point synthesis: (1e308, 0, 0) -> (0, 0, 0) must not overflow.
            var hugeOpen = new CatmullRomCurve3(new[] { new Vector3d(1e308, 0.0, 0.0), Vector3d.Zero }, closed: false);
            Assert.True(hugeOpen.Position(0.5).IsFinite);
            Assert.True(hugeOpen.Position(0.5).x > 0.4e308 && hugeOpen.Position(0.5).x < 0.6e308);
            Assert.True(hugeOpen.Tangent(0.5).IsFinite);

            var hugeClosed = new CatmullRomCurve3(new[] { new Vector3d(1e308, 0.0, 0.0), Vector3d.Zero }, closed: true);
            Assert.True(hugeClosed.Position(0.5).IsFinite);
            Assert.True(hugeClosed.Position(1.5).IsFinite);

            var oppHuge = new CatmullRomCurve3(new[] { new Vector3d(1e308, 0.0, 0.0), new Vector3d(-1e308, 0.0, 0.0) }, closed: false);
            Assert.True(oppHuge.Position(0.5).IsFinite);
            Assert.True(Math.Abs(oppHuge.Position(0.5).x) < 1e293);

            // Extreme uniform scales 2^-540 and 2^540.
            foreach (double s in new[] { Pow2(-540), Pow2(540) }) {
                var c = new CatmullRomCurve3(new[] {
                    new Vector3d(0, 0, 0) * s,
                    new Vector3d(1, 1, 0) * s,
                    new Vector3d(2, 0, 1) * s,
                    new Vector3d(3, 1, 1) * s
                });
                Assert.True(c.Position(1.5).IsFinite);
                Assert.True(Math.Abs(c.Tangent(1.5).Length - 1.0) < 1e-13);
                Assert.True(MathUtil.IsFinite(c.Curvature(1.5)));
                PolyLine3d adp = c.SampleAdaptive(0.05 * s, 20.0, 200);
                Assert.True(adp.VertexCount >= 4);
            }

            // Extreme chord ratio 1e-160 : 1e160.
            var ratioPts = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1e-160, 0.0, 0.0),
                new Vector3d(1e160, 0.0, 0.0),
                new Vector3d(1e160, 1e-160, 0.0)
            };
            foreach (var mode in new[] {
                CatmullRomParameterization.Centripetal,
                CatmullRomParameterization.Chordal,
                CatmullRomParameterization.Uniform }) {
                var cr = new CatmullRomCurve3(ratioPts, closed: false, mode);
                Assert.True(cr.Position(0.5).IsFinite);
                Assert.True(cr.Position(1.5).IsFinite);
                Assert.True(cr.Position(2.5).IsFinite);
                Assert.True(cr.Tangent(1.5).IsFinite);
            }
        }

        [Fact]
        public void CatmullRom3_SampleAdaptive_ArcLength_Reverse_AndInvalidInputs()
        {
            var cr = new CatmullRomCurve3(new[] {
                new Vector3d(0, 0, 0), new Vector3d(1, 2, 0), new Vector3d(3, 2, 2), new Vector3d(4, 0, 1)
            });
            double tol = 1e-3;
            PolyLine3d poly = cr.SampleAdaptive(tol, 12.0, 5000);
            Assert.True(poly.VertexCount >= 8 && poly.VertexCount <= 5000);
            Assert.True(poly.Start.Distance(cr.Position(0)) < 1e-13);
            Assert.True(poly.End.Distance(cr.Position(cr.SegmentCount)) < 1e-13);
            PolyLine3d capped = cr.SampleAdaptive(1e-8, 1.0, 10);
            Assert.True(capped.VertexCount <= 10);

            PolyLine3d fine = cr.ToPolyLine3d(200);
            double polyLen = 0.0;
            for (int i = 0; i < fine.VertexCount - 1; ++i)
                polyLen += fine[i].Distance(fine[i + 1]);
            Assert.True(Math.Abs(cr.ArcLength - polyLen) < 1e-4 * polyLen);

            Vector3d midArc = cr.SampleArcLength(0.5 * cr.ArcLength);
            Assert.True(midArc.IsFinite);

            var clone = (CatmullRomCurve3)cr.Clone();
            clone.Reverse();
            Assert.True(clone.Position(0.0).Distance(cr.Position(cr.SegmentCount)) < 1e-13);
            Assert.True(clone.Position(clone.SegmentCount).Distance(cr.Position(0.0)) < 1e-13);

            Assert.Throws<ArgumentException>(() => new CatmullRomCurve3(new[] { Vector3d.Zero }));
            Assert.Throws<ArgumentException>(() => new CatmullRomCurve3(new[] { Vector3d.Zero, new Vector3d(double.NaN, 0, 0) }));
            Assert.Throws<ArgumentOutOfRangeException>(() => cr.SampleUniform(1));
            Assert.Throws<ArgumentOutOfRangeException>(() => cr.SampleUniform(CatmullRomCurve3.MaxUniformOutputSamples + 1));
            Assert.Throws<ArgumentOutOfRangeException>(() => cr.ToPolyLine3d(CatmullRomCurve3.MaxUniformOutputSamples));
            Assert.Throws<ArgumentOutOfRangeException>(() => cr.SampleAdaptive(0.0));
        }

        // ==================== RailSweepGenerator Tests ====================

        [Fact]
        public void RailSweep_Rmf_NoFlipOnInflectionSCurveAndTrefoilKnot()
        {
            // 3D S-curve with inflection point.
            var sCurve = new CatmullRomCurve3(new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(2.0, 2.0, 1.5),
                new Vector3d(4.0, 0.0, 0.0),
                new Vector3d(6.0, -2.0, -1.5),
                new Vector3d(8.0, 0.0, 0.0)
            });
            var sweepS = new RailSweepGenerator {
                Profile = new GeneralPolygon2d(MakeLProfile(0.2)),
                FrameMode = RailFrameMode.RotationMinimizing,
                Capped = true,
                VerifyClean = true
            };
            sweepS.SetRail(sCurve, 48);
            RailSweepResult resS = sweepS.Compute();
            Assert.Equal(RailSweepStatus.Success, resS.Status);
            Assert.True(resS.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resS.Mesh));
            for (int i = 1; i < resS.Frames.Count; ++i)
                Assert.True(resS.Frames[i - 1].Normal.Dot(resS.Frames[i].Normal) > 0.9, $"Flip at {i}");

            // Closed trefoil knot.
            int nTrefoil = 96;
            var trefoil = new List<Vector3d>(nTrefoil);
            for (int i = 0; i < nTrefoil; ++i) {
                double t = 2.0 * Math.PI * i / nTrefoil;
                trefoil.Add(new Vector3d(
                    CoreMath.Sin(t) + 2.0 * CoreMath.Sin(2.0 * t),
                    CoreMath.Cos(t) - 2.0 * CoreMath.Cos(2.0 * t),
                    -CoreMath.Sin(3.0 * t)));
            }
            var sweepT = new RailSweepGenerator {
                Profile = new GeneralPolygon2d(Polygon2d.MakeCircle(0.25, 12)),
                RailPoints = trefoil,
                ClosedLoop = true,
                FrameMode = RailFrameMode.RotationMinimizing,
                CloseLoopTwist = true,
                VerifyClean = true
            };
            RailSweepResult resT = sweepT.Compute();
            Assert.Equal(RailSweepStatus.Success, resT.Status);
            Assert.True(resT.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resT.Mesh));
            for (int i = 1; i < resT.Frames.Count; ++i)
                Assert.True(resT.Frames[i - 1].Normal.Dot(resT.Frames[i].Normal) > 0.9, $"Trefoil flip at {i}");
            Assert.True(resT.Frames[resT.Frames.Count - 1].Normal.Dot(resT.Frames[0].Normal) > 0.9);
        }

        [Fact]
        public void RailSweep_NonConvexLAndHollowProfiles_AreCleanAndGrouped()
        {
            var straightRail = new[] { new Vector3d(0, 0, 0), new Vector3d(0, 0, 5), new Vector3d(0, 0, 10) };

            // Non-convex L-profile.
            Polygon2d lProf = MakeLProfile(1.0);
            var sweepL = new RailSweepGenerator(lProf, straightRail, closedLoop: false) {
                Capped = true,
                VerifyClean = true
            };
            RailSweepResult resL = sweepL.Compute();
            Assert.Equal(RailSweepStatus.Success, resL.Status);
            Assert.True(resL.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resL.Mesh));
            var groupsL = CollectGroups(resL.Mesh);
            Assert.Contains(RailSweepGenerator.WallGroupId, groupsL);
            Assert.Contains(RailSweepGenerator.StartCapGroupId, groupsL);
            Assert.Contains(RailSweepGenerator.EndCapGroupId, groupsL);
            Assert.DoesNotContain(RailSweepGenerator.HoleWallGroupId, groupsL);
            Assert.True(Math.Abs(Invariance.Volume(resL.Mesh) - lProf.Area * 10.0) < 1e-10);

            // Hollow square with hole along curved rail (reversed caller winding must still succeed without mutating caller).
            GeneralPolygon2d hollow = MakeHollowSquare(1.0, 0.5);
            hollow.Reverse();
            Vector2d callerFirst = hollow.Outer[0];
            var curved = new CatmullRomCurve3(new[] {
                new Vector3d(0, 0, 0), new Vector3d(2, 1, 3), new Vector3d(4, -1, 6), new Vector3d(6, 0, 9)
            });
            var sweepH = new RailSweepGenerator {
                Profile = hollow,
                Capped = true,
                VerifyClean = true
            };
            sweepH.SetRail(curved, 28);
            RailSweepResult resH = sweepH.Compute();
            Assert.Equal(RailSweepStatus.Success, resH.Status);
            Assert.True(resH.CleanlinessVerified);
            Assert.Equal(callerFirst, hollow.Outer[0]);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resH.Mesh));
            var groupsH = CollectGroups(resH.Mesh);
            Assert.Contains(RailSweepGenerator.WallGroupId, groupsH);
            Assert.Contains(RailSweepGenerator.HoleWallGroupId, groupsH);
            Assert.Contains(RailSweepGenerator.StartCapGroupId, groupsH);
            Assert.Contains(RailSweepGenerator.EndCapGroupId, groupsH);

            // Two holes inside one outer ring.
            var twoHoleOuter = Polygon2d.MakeRectangle(Vector2d.Zero, 4.0, 2.0);
            var h1 = Polygon2d.MakeRectangle(new Vector2d(-1.0, 0.0), 0.8, 0.8); h1.Reverse();
            var h2 = Polygon2d.MakeRectangle(new Vector2d( 1.0, 0.0), 0.8, 0.8); h2.Reverse();
            var twoHoles = new GeneralPolygon2d(twoHoleOuter);
            twoHoles.AddHole(h1);
            twoHoles.AddHole(h2);
            var sweep2H = new RailSweepGenerator(twoHoles, straightRail, closedLoop: false) {
                Capped = true,
                VerifyClean = true
            };
            RailSweepResult res2H = sweep2H.Compute();
            Assert.Equal(RailSweepStatus.Success, res2H.Status);
            Assert.True(res2H.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res2H.Mesh));
            Assert.True(Math.Abs(Invariance.Volume(res2H.Mesh) - twoHoles.Area * 10.0) < 1e-10);
        }

        [Fact]
        public void RailSweep_ClosedTorus_VolumeAndSeamlessTwistClosure()
        {
            double R = 4.0, r = 1.0;
            var circle = NURBSCurve3.CreateCircle(Vector3d.Zero, Vector3d.AxisZ, R);
            var sweep = new RailSweepGenerator {
                ClosedLoop = true,
                CloseLoopTwist = true,
                VerifyClean = true
            };
            sweep.SetProfile(Polygon2d.MakeCircle(r, 24));
            sweep.SetRail(circle, 64);
            RailSweepResult res = sweep.Compute();
            Assert.Equal(RailSweepStatus.Success, res.Status);
            Assert.True(res.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res.Mesh));
            Assert.True(Math.Abs(res.ResidualLoopTwistRadians) < 1e-10);
            double expectedVol = 2.0 * Math.PI * Math.PI * R * r * r;
            Assert.True(Math.Abs(Invariance.Volume(res.Mesh) - expectedVol) < 0.02 * expectedVol);
        }

        [Fact]
        public void RailSweep_FixedUpAndGuideCurveModes_AlignFrames()
        {
            var rail = new List<Vector3d>();
            var guide = new List<Vector3d>();
            for (int i = 0; i <= 20; ++i) {
                double t = i / 20.0 * Math.PI;
                var p = new Vector3d(4.0 * CoreMath.Cos(t), 4.0 * CoreMath.Sin(t), 0.5 * CoreMath.Sin(2.0 * t));
                rail.Add(p);
                guide.Add(p + new Vector3d(CoreMath.Cos(t), CoreMath.Sin(t), 0.0) * 2.0);
            }

            var fixedUp = new RailSweepGenerator(MakeLProfile(0.25), rail) {
                FrameMode = RailFrameMode.FixedUpVector,
                UpVector = Vector3d.AxisZ,
                Capped = true,
                VerifyClean = true
            };
            RailSweepResult resUp = fixedUp.Compute();
            Assert.Equal(RailSweepStatus.Success, resUp.Status);
            Assert.True(resUp.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resUp.Mesh));
            foreach (RailFrame f in resUp.Frames)
                Assert.True(f.Binormal.Dot(Vector3d.AxisZ) > 0.9);

            // Vertical fallback along UpVector must stay clean and finite.
            var vertSweep = new RailSweepGenerator(MakeLProfile(0.2), new[] { Vector3d.Zero, Vector3d.AxisZ, new Vector3d(0, 0, 2) }) {
                FrameMode = RailFrameMode.FixedUpVector,
                UpVector = Vector3d.AxisZ,
                VerifyClean = true
            };
            RailSweepResult resVert = vertSweep.Compute();
            Assert.Equal(RailSweepStatus.Success, resVert.Status);
            Assert.True(resVert.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resVert.Mesh));

            var guided = new RailSweepGenerator(MakeLProfile(0.25), rail) {
                FrameMode = RailFrameMode.GuideCurve,
                GuidePoints = guide,
                Capped = true,
                VerifyClean = true
            };
            RailSweepResult resGuide = guided.Compute();
            Assert.Equal(RailSweepStatus.Success, resGuide.Status);
            Assert.True(resGuide.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resGuide.Mesh));
            for (int i = 0; i < rail.Count; ++i) {
                Vector3d expected = (guide[i] - rail[i]);
                expected -= expected.Dot(resGuide.Frames[i].Tangent) * resGuide.Frames[i].Tangent;
                expected.Normalize();
                Assert.True(resGuide.Frames[i].Normal.Dot(expected) > 0.99);
            }
        }

        [Fact]
        public void RailSweep_TwistAndScaleLaws_AndRejections()
        {
            var rail = new List<Vector3d>();
            for (int i = 0; i <= 16; ++i)
                rail.Add(new Vector3d(0, 0, i * 0.5));

            var sweep = new RailSweepGenerator(Polygon2d.MakeRectangle(Vector2d.Zero, 1.0, 1.0), rail) {
                TwistRadiansF = s => 0.5 * Math.PI * s,
                ScaleF = s => 1.0 + 0.5 * s,
                Scale2DF = s => new Vector2d(1.0, 0.8 + 0.2 * s),
                Capped = true,
                VerifyClean = true
            };
            RailSweepResult res = sweep.Compute();
            Assert.Equal(RailSweepStatus.Success, res.Status);
            Assert.True(res.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res.Mesh));
            Assert.True(AllAttributesFinite(res.Mesh, expectNormals: true, expectUvs: true));

            // Invalid scale and twist laws must return InvalidInput.
            sweep.ScaleF = _ => 0.0;
            Assert.Equal(RailSweepStatus.InvalidInput, sweep.Compute().Status);
            sweep.ScaleF = _ => -1.0;
            Assert.Equal(RailSweepStatus.InvalidInput, sweep.Compute().Status);
            sweep.ScaleF = _ => double.NaN;
            Assert.Equal(RailSweepStatus.InvalidInput, sweep.Compute().Status);
            sweep.ScaleF = _ => double.PositiveInfinity;
            Assert.Equal(RailSweepStatus.InvalidInput, sweep.Compute().Status);
            sweep.ScaleF = null;
            sweep.Scale2DF = _ => new Vector2d(1.0, 0.0);
            Assert.Equal(RailSweepStatus.InvalidInput, sweep.Compute().Status);
            sweep.Scale2DF = null;
            sweep.TwistRadiansF = _ => double.NaN;
            Assert.Equal(RailSweepStatus.InvalidInput, sweep.Compute().Status);
        }

        [Fact]
        public void RailSweep_SmoothNormalsOff_KeepsMeshClean()
        {
            var sweep = new RailSweepGenerator(MakeHollowSquare(1.0, 0.5),
                new[] { Vector3d.Zero, new Vector3d(0, 0, 4) }) {
                SmoothNormals = false,
                EnableUVs = true,
                Capped = true,
                VerifyClean = true
            };
            RailSweepResult res = sweep.Compute();
            Assert.Equal(RailSweepStatus.Success, res.Status);
            Assert.True(res.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res.Mesh));
            Assert.True(AllAttributesFinite(res.Mesh, expectNormals: false, expectUvs: true));
        }

        [Fact]
        public void RailSweep_SimilarityAll_AndPow2BitIdentical()
        {
            var baseRail = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.5, 2.0),
                new Vector3d(2.0, -0.5, 4.0),
                new Vector3d(3.0, 0.0, 6.0)
            };
            var baseProfile = MakeHollowSquare(0.4, 0.2);
            var baseInitNormal = new Vector3d(1.0, 0.0, 0.0);

            var baseSweep = new RailSweepGenerator(baseProfile, baseRail) {
                InitialNormal = baseInitNormal,
                Capped = true,
                VerifyClean = true
            };
            RailSweepResult baseRes = baseSweep.Compute();
            Assert.Equal(RailSweepStatus.Success, baseRes.Status);
            Assert.True(baseRes.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(baseRes.Mesh));
            double baseVol = Invariance.Volume(baseRes.Mesh);

            foreach (Similarity sim in Similarity.All()) {
                var rail = new Vector3d[baseRail.Length];
                for (int i = 0; i < baseRail.Length; ++i)
                    rail[i] = sim.Apply(baseRail[i]);
                var gen = new RailSweepGenerator(ScaleProfile(baseProfile, sim.Scale), rail) {
                    InitialNormal = sim.ApplyDirection(baseInitNormal),
                    Capped = true,
                    VerifyClean = true
                };
                RailSweepResult res = gen.Compute();
                Assert.True(res.Status == RailSweepStatus.Success, $"{sim.Name}: {res.Status} {res.Error}");
                Assert.True(res.CleanlinessVerified, sim.Name);
                Assert.Equal(baseRes.Mesh.VertexCount, res.Mesh.VertexCount);
                Assert.Equal(baseRes.Mesh.TriangleCount, res.Mesh.TriangleCount);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(res.Mesh));

                DMesh3 mappedBack = Invariance.MappedBack(res.Mesh, sim);
                if (sim.IsExact) {
                    Assert.Equal("", Invariance.Difference(baseRes.Mesh, mappedBack));
                } else {
                    double dist = Invariance.VertexDistance(baseRes.Mesh, mappedBack);
                    Assert.True(dist <= Math.Max(sim.DistanceResolution(6.0), 1e-6), $"{sim.Name}: dist={dist}");
                    double volRatio = Invariance.Volume(mappedBack) / baseVol;
                    Assert.True(Math.Abs(volRatio - 1.0) < 1e-4, $"{sim.Name}: volRatio={volRatio}");
                }
            }
        }

        [Fact]
        public void RailSweep_ExtremeScales_2Neg540_2Pos540_And1e8()
        {
            var baseRail = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.5, 0.25, 2.0),
                new Vector3d(0.0, -0.25, 4.0)
            };
            var baseProfile = MakeHollowSquare(0.3, 0.15);
            var baseGen = new RailSweepGenerator(baseProfile, baseRail) { Capped = true };
            RailSweepResult baseRes = baseGen.Compute();
            Assert.Equal(RailSweepStatus.Success, baseRes.Status);
            Assert.True(baseRes.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(baseRes.Mesh));
            double baseScaledVol = ScaledSignedVolume(baseRes.Mesh);

            foreach (int exp in new[] { -540, 540 }) {
                double s = Pow2(exp);
                var rail = new Vector3d[baseRail.Length];
                for (int i = 0; i < baseRail.Length; ++i)
                    rail[i] = new Vector3d(CoreMath.Ldexp(baseRail[i].x, exp), CoreMath.Ldexp(baseRail[i].y, exp), CoreMath.Ldexp(baseRail[i].z, exp));
                var prof = new GeneralPolygon2d(new Polygon2d(new[] {
                    new Vector2d(-0.3 * s, -0.3 * s), new Vector2d(0.3 * s, -0.3 * s),
                    new Vector2d(0.3 * s, 0.3 * s), new Vector2d(-0.3 * s, 0.3 * s)
                }));
                var hole = new Polygon2d(new[] {
                    new Vector2d(-0.15 * s, 0.15 * s), new Vector2d(0.15 * s, 0.15 * s),
                    new Vector2d(0.15 * s, -0.15 * s), new Vector2d(-0.15 * s, -0.15 * s)
                });
                prof.AddHole(hole, bCheckContainment: false, bCheckOrientation: false);

                var res = new RailSweepGenerator(prof, rail) { Capped = true, VerifyClean = false }.Compute();
                Assert.Equal(RailSweepStatus.SuccessUnverified, res.Status);
                Assert.True(res.Ok, $"exp={exp}: {res.Error}");
                Assert.False(res.CleanlinessVerified);
                Assert.True(res.Mesh.IsClosed());
                Assert.True(res.Mesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(AllAttributesFinite(res.Mesh, expectNormals: true, expectUvs: true));
                Assert.True(ScaledSignedVolume(res.Mesh) > 0.0);
                // Verify exact 2^k bit-identity on vertices scaled back by -exp.
                Assert.Equal(baseRes.Mesh.VertexCount, res.Mesh.VertexCount);
                for (int v = 0; v < baseRes.Mesh.VertexCount; ++v) {
                    Vector3d p = res.Mesh.GetVertex(v);
                    var back = new Vector3d(CoreMath.Ldexp(p.x, -exp), CoreMath.Ldexp(p.y, -exp), CoreMath.Ldexp(p.z, -exp));
                    Assert.Equal(baseRes.Mesh.GetVertex(v), back);
                }
                Assert.Equal(baseScaledVol, ScaledSignedVolume(res.Mesh), 12);
            }

            // Far-from-origin 1e8 sweep.
            var shift = new Vector3d(1e8, -1e8, 5e7);
            var farRail = new[] { shift + baseRail[0], shift + baseRail[1], shift + baseRail[2] };
            var farRes = new RailSweepGenerator(baseProfile, farRail) { Capped = true, VerifyClean = false }.Compute();
            Assert.Equal(RailSweepStatus.SuccessUnverified, farRes.Status);
            Assert.True(farRes.Ok, farRes.Error);
            Assert.False(farRes.CleanlinessVerified);
            Assert.True(farRes.Mesh.IsClosed());
            Assert.True(farRes.Mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(AllAttributesFinite(farRes.Mesh, expectNormals: true, expectUvs: true));
            Assert.True(ScaledSignedVolume(farRes.Mesh) > 0.0);
        }

        [Fact]
        public void RailSweep_InvalidInputs_SelfIntersectingAndMisplacedHole()
        {
            var rail = new[] { Vector3d.Zero, Vector3d.AxisZ };
            Assert.Equal(RailSweepStatus.InvalidInput, new RailSweepGenerator().Compute().Status);
            Assert.Equal(RailSweepStatus.InvalidInput, new RailSweepGenerator(MakeLProfile(), new[] { Vector3d.Zero }).Compute().Status);
            Assert.Equal(RailSweepStatus.InvalidInput, new RailSweepGenerator(MakeLProfile(), new[] { Vector3d.Zero, Vector3d.AxisZ }, closedLoop: true).Compute().Status);
            Assert.Equal(RailSweepStatus.InvalidInput, new RailSweepGenerator(MakeLProfile(), new[] { Vector3d.Zero, new Vector3d(double.NaN, 0, 1) }).Compute().Status);

            var zeroArea = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0) });
            Assert.Equal(RailSweepStatus.InvalidInput, new RailSweepGenerator(zeroArea, rail).Compute().Status);

            // Asymmetric bowtie self-intersecting outer ring (non-zero signed area, edges cross at (1, 1)).
            var bowtie = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(3, 3), new Vector2d(2, 0), new Vector2d(0, 2) });
            Assert.Equal(RailSweepStatus.TriangulationFailed, new RailSweepGenerator(bowtie, rail) { Capped = true }.Compute().Status);

            // Hole outside outer ring.
            var misplaced = new GeneralPolygon2d(Polygon2d.MakeRectangle(Vector2d.Zero, 1.0, 1.0));
            var outsideHole = Polygon2d.MakeRectangle(new Vector2d(5.0, 0.0), 0.5, 0.5);
            outsideHole.Reverse();
            misplaced.AddHole(outsideHole, bCheckContainment: false, bCheckOrientation: true);
            Assert.Equal(RailSweepStatus.TriangulationFailed, new RailSweepGenerator(misplaced, rail) { Capped = true }.Compute().Status);

            // Missing guide curve.
            Assert.Equal(RailSweepStatus.InvalidInput, new RailSweepGenerator(MakeLProfile(), rail) { FrameMode = RailFrameMode.GuideCurve }.Compute().Status);

            // Self-intersecting tight torus must report NotClean (never silent Success) when VerifyClean is enabled.
            var tightCircle = NURBSCurve3.CreateCircle(Vector3d.Zero, Vector3d.AxisZ, 0.5);
            var badTorus = new RailSweepGenerator { ClosedLoop = true, VerifyClean = true };
            badTorus.SetProfile(Polygon2d.MakeCircle(1.0, 12));
            badTorus.SetRail(tightCircle, 24);
            RailSweepResult badRes = badTorus.Compute();
            Assert.Equal(RailSweepStatus.NotClean, badRes.Status);
            Assert.False(badRes.CleanlinessVerified);
            Assert.Contains("self-intersections", badRes.NotCleanReason);
        }

        [Fact]
        public void RailSweep_Reuse_MidLoopCancellation_AndDeterminism()
        {
            var gen = new RailSweepGenerator();
            gen.Profile = MakeHollowSquare(0.8, 0.4);
            gen.RailPoints = new[] { Vector3d.Zero, new Vector3d(0.5, 0.5, 2.0), new Vector3d(0.0, 0.0, 4.0) };
            gen.ClosedLoop = false;
            gen.Capped = true;
            gen.VerifyClean = true;
            RailSweepResult resA = gen.Compute();
            Assert.Equal(RailSweepStatus.Success, resA.Status);
            Assert.True(resA.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resA.Mesh));

            // Switch to closed torus on the same instance.
            var loop = NURBSCurve3.CreateCircle(Vector3d.Zero, Vector3d.AxisZ, 3.0);
            gen.SetProfile(Polygon2d.MakeCircle(0.4, 12));
            gen.SetRail(loop, 32);
            gen.ClosedLoop = true;
            RailSweepResult resB1 = gen.Compute();
            Assert.Equal(RailSweepStatus.Success, resB1.Status);
            Assert.True(resB1.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resB1.Mesh));

            // Mid-loop cancellation (cancel on the 10th poll).
            int polls = 0;
            gen.Cancel = new ProgressCancel(() => ++polls >= 10);
            RailSweepResult resCancelled = gen.Compute();
            Assert.Equal(RailSweepStatus.Cancelled, resCancelled.Status);
            Assert.Null(resCancelled.Mesh);
            Assert.True(polls >= 10);

            // Reuse after cancellation matches a fresh instance bit-for-bit.
            gen.Cancel = null;
            RailSweepResult resB2 = gen.Compute();
            Assert.Equal(RailSweepStatus.Success, resB2.Status);
            Assert.True(resB2.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resB2.Mesh));
            Assert.Equal("", Invariance.Difference(resB1.Mesh, resB2.Mesh));

            var fresh = new RailSweepGenerator {
                ClosedLoop = true,
                VerifyClean = true
            };
            fresh.SetProfile(Polygon2d.MakeCircle(0.4, 12));
            fresh.SetRail(loop, 32);
            RailSweepResult resFresh = fresh.Compute();
            Assert.Equal(RailSweepStatus.Success, resFresh.Status);
            Assert.True(resFresh.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resFresh.Mesh));
            Assert.Equal("", Invariance.Difference(resB1.Mesh, resFresh.Mesh));
        }

        // ==================== Review Regression Tests ====================

        [Fact]
        public void Nurbs3_ExtremeWeightRatios_NoUnderflowOrNaN()
        {
            var pts4 = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 2.0, 0.0),
                new Vector3d(2.0, 2.0, 1.0),
                new Vector3d(3.0, 0.0, 0.0)
            };
            var w4 = new[] { 1e200, 1e-200, 1e-200, 1e-200 };
            var c4 = NURBSCurve3.CreateOpenUniform(3, pts4, w4);

            Assert.True(c4.Position(0.0).Distance(pts4[0]) < 1e-13);
            Assert.True(c4.Position(0.5).IsFinite);
            Assert.True(c4.Position(1.0).Distance(pts4[3]) < 1e-13);
            Assert.True(c4.Derivative1(1.0).IsFinite);
            Assert.True(c4.Derivative1(1.0).Distance(3.0 * (pts4[3] - pts4[2])) < 1e-12);

            NURBSCurve3 ins4 = c4.InsertKnot(0.5, 1);
            Assert.True(ins4.Position(0.0).Distance(pts4[0]) < 1e-13);
            Assert.True(ins4.Position(1.0).Distance(pts4[3]) < 1e-13);
            Assert.True(ins4.Position(0.5).IsFinite);

            // 5-point degree-3 curve with interior span [0.5, 1.0] having only 1e-200 weights.
            var pts5 = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 1.0, 0.0),
                new Vector3d(2.0, 0.0, 1.0),
                new Vector3d(3.0, 1.0, 0.0),
                new Vector3d(4.0, 0.0, 0.0)
            };
            var w5 = new[] { 1e200, 1e-200, 1e-200, 1e-200, 1e-200 };
            var c5 = NURBSCurve3.CreateOpenUniform(3, pts5, w5);
            Vector3d pEnd = c5.Position(1.0);
            Assert.True(pEnd.Distance(pts5[4]) < 1e-13);
            NURBSCurve3 ins5 = c5.InsertKnot(0.75, 1);
            Assert.True(ins5.Position(0.75).IsFinite);
            Assert.True(ins5.Position(0.75).Distance(c5.Position(0.75)) < 1e-12);
            Assert.True(ins5.Position(1.0).Distance(pts5[4]) < 1e-13);
        }

        [Fact]
        public void Nurbs3_ExtremeKnotSpan_ReverseInsertClosestAndSampleT()
        {
            var pts = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 2.0, 0.0),
                new Vector3d(2.0, -1.0, 1.0),
                new Vector3d(3.0, 1.0, 0.0)
            };
            var knots = new[] { -1e308, -1e308, -1e308, 0.0, 1e308, 1e308, 1e308 };
            var curve = new NURBSCurve3(2, pts, knots);

            Assert.True(curve.Position(0.0).IsFinite);
            Assert.True(curve.SampleT(0.0).Distance(pts[0]) < 1e-13);
            Assert.True(curve.TangentT(1e308).IsFinite);

            NURBSCurve3 rev = curve.Reversed();
            for (int i = 0; i < rev.Knots.Count; ++i) {
                Assert.True(MathUtil.IsFinite(rev.Knots[i]));
                if (i > 0) Assert.True(rev.Knots[i] >= rev.Knots[i - 1]);
            }
            Assert.True(rev.Position(-1e308).Distance(pts[3]) < 1e-12);
            Assert.True(rev.Position(1e308).Distance(pts[0]) < 1e-12);

            NURBSCurve3 ins = curve.InsertKnot(0.5e308, 1);
            Assert.Equal(curve.ControlPointCount + 1, ins.ControlPointCount);
            Assert.True(ins.Position(0.5e308).Distance(curve.Position(0.5e308)) < 1e-12);
            Assert.True(ins.Position(-0.5e308).Distance(curve.Position(-0.5e308)) < 1e-12);

            double tStart = curve.ClosestParameter(new Vector3d(-10.0, 0.0, 0.0));
            double tEnd = curve.ClosestParameter(new Vector3d(10.0, 1.0, 0.0));
            Assert.True(MathUtil.IsFinite(tStart) && tStart >= curve.DomainMin && tStart <= curve.DomainMax);
            Assert.True(MathUtil.IsFinite(tEnd) && tEnd >= curve.DomainMin && tEnd <= curve.DomainMax);
            Assert.True(curve.Position(tStart).Distance(pts[0]) < 1e-11);
            Assert.True(curve.Position(tEnd).Distance(pts[3]) < 1e-11);
        }

        [Fact]
        public void Nurbs3_InsertKnot_PeriodicEndpointAndFullMultiplicity()
        {
            var loop = NURBSCurve3.CreatePeriodicClosed(3, new[] {
                new Vector3d(3, 0, 0), new Vector3d(0, 3, 1), new Vector3d(-3, 0, 0), new Vector3d(0, -3, -1)
            });
            Assert.Throws<ArgumentOutOfRangeException>(() => loop.InsertKnot(loop.DomainMin, 1));
            Assert.Throws<ArgumentOutOfRangeException>(() => loop.InsertKnot(loop.DomainMax, 1));

            NURBSCurve3 insLoop = loop.InsertKnot(0.37, 1);
            Assert.False(insLoop.IsPeriodic);
            Assert.True(insLoop.IsClosed);
            for (int i = 0; i <= 40; ++i) {
                double t = i / 40.0;
                Assert.True(loop.Position(t).Distance(insLoop.Position(t)) < 1e-13);
            }

            // Full interior multiplicity times == degree is valid; degree + 1 throws.
            var bez = NURBSCurve3.CreateOpenUniform(3, new[] {
                new Vector3d(0, 0, 0), new Vector3d(1, 2, 0), new Vector3d(2, -1, 1), new Vector3d(3, 1, 0)
            });
            Assert.Throws<ArgumentException>(() => bez.InsertKnot(0.5, 4));
            NURBSCurve3 split = bez.InsertKnot(0.5, 3);
            Assert.Equal(7, split.ControlPointCount);
            for (int i = 0; i <= 40; ++i) {
                double t = i / 40.0;
                Assert.True(bez.Position(t).Distance(split.Position(t)) < 1e-13);
            }
        }

        [Fact]
        public void Splines3d_SampleAdaptive_StationaryEndpointAndCapBounds()
        {
            // Clamped straight line with repeated start control point (dC/dt == 0 at t = 0).
            var line = NURBSCurve3.CreateOpenUniform(3, new[] {
                new Vector3d(0, 0, 0), new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(4, 0, 0)
            });
            PolyLine3d poly = line.SampleAdaptive(1e-6, 15.0, 1000);
            Assert.True(poly.VertexCount <= 4, $"Expected minimal samples on straight line with stationary start, got {poly.VertexCount}");

            Assert.Throws<ArgumentOutOfRangeException>(() => line.SampleAdaptive(1e-3, 15.0, NURBSCurve3.MaxUniformSamples + 1));
            Assert.Equal(2, line.SampleAdaptive(1e-6, 1.0, 2).VertexCount);

            var cr = new CatmullRomCurve3(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 1, 0), new Vector3d(2, 0, 1) });
            Assert.Throws<ArgumentOutOfRangeException>(() => cr.SampleAdaptive(1e-3, 15.0, CatmullRomCurve3.MaxUniformOutputSamples + 1));
            Assert.Equal(2, cr.SampleAdaptive(1e-6, 1.0, 2).VertexCount);
        }

        [Fact]
        public void CatmullRom3_NumericDerivative3CurvatureAndTorsion()
        {
            var pts = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.2, 2.0, 0.5),
                new Vector3d(3.0, 1.0, -1.0),
                new Vector3d(4.5, -0.5, 1.5),
                new Vector3d(6.0, 1.2, 0.0)
            };
            double h = 1e-5;
            foreach (var mode in new[] {
                CatmullRomParameterization.Uniform,
                CatmullRomParameterization.Centripetal,
                CatmullRomParameterization.Chordal }) {
                var cr = new CatmullRomCurve3(pts, closed: false, mode);
                foreach (double t in new[] { 0.4, 1.35, 2.7, 3.55 }) {
                    Vector3d d1 = cr.Derivative1(t);
                    Vector3d d2 = cr.Derivative2(t);
                    Vector3d d3 = cr.Derivative3(t);
                    Vector3d fd3 = (cr.Derivative2(t + h) - cr.Derivative2(t - h)) / (2.0 * h);
                    Assert.True((d3 - fd3).Length < 1e-5 * Math.Max(1.0, fd3.Length), $"mode={mode}, t={t}");

                    Vector3d cross = d1.Cross(d2);
                    double expectedKappa = cross.Length / (d1.Length * d1.Length * d1.Length);
                    double expectedTau = cross.Dot(d3) / cross.LengthSquared;
                    Assert.True(Math.Abs(cr.Curvature(t) - expectedKappa) < 1e-11 * Math.Max(1.0, expectedKappa));
                    Assert.True(Math.Abs(cr.Torsion(t) - expectedTau) < 1e-11 * Math.Max(1.0, Math.Abs(expectedTau)));
                }
            }

            // Exact parabola (t, t^2, 0) reproduced by Uniform Catmull-Rom on interior segment [1, 2].
            var parabPts = new[] {
                new Vector3d(-1, 1, 0), new Vector3d(0, 0, 0), new Vector3d(1, 1, 0), new Vector3d(2, 4, 0), new Vector3d(3, 9, 0)
            };
            var parab = new CatmullRomCurve3(parabPts, closed: false, CatmullRomParameterization.Uniform);
            double x = 0.5;
            double kExact = 2.0 / Math.Pow(1.0 + 4.0 * x * x, 1.5);
            Assert.True(Math.Abs(parab.Curvature(1.5) - kExact) < 1e-12);
            Assert.True(Math.Abs(parab.Torsion(1.5)) < 1e-12);

            // Straight line has zero curvature and zero torsion.
            var straight = new CatmullRomCurve3(new[] { Vector3d.Zero, new Vector3d(1, 2, 3), new Vector3d(2, 4, 6), new Vector3d(3, 6, 9) });
            Assert.True(straight.Curvature(1.5) < 1e-12);
            Assert.True(Math.Abs(straight.Torsion(1.5)) < 1e-12);
        }

        [Fact]
        public void RailSweep_ReviewRegressions_UpVectorCombinedScaleTwistClosureAndUncapped()
        {
            var rail = new[] { Vector3d.Zero, Vector3d.AxisX, new Vector3d(2, 0, 0) };
            var profile = MakeLProfile(0.2);

            // InitialNormal must NOT bypass UpVector validation in FixedUpVector mode.
            var badUpZero = new RailSweepGenerator(profile, rail) {
                FrameMode = RailFrameMode.FixedUpVector,
                UpVector = Vector3d.Zero,
                InitialNormal = Vector3d.AxisY
            };
            Assert.Equal(RailSweepStatus.InvalidInput, badUpZero.Compute().Status);

            var badUpNan = new RailSweepGenerator(profile, rail) {
                FrameMode = RailFrameMode.FixedUpVector,
                UpVector = new Vector3d(0, double.NaN, 1),
                InitialNormal = Vector3d.AxisY
            };
            Assert.Equal(RailSweepStatus.InvalidInput, badUpNan.Compute().Status);

            // Combined ScaleF * Scale2DF underflow and overflow must return InvalidInput before cap triangulation.
            var underflow = new RailSweepGenerator(profile, rail) {
                ScaleF = _ => 1e-200,
                Scale2DF = _ => new Vector2d(1e-200, 1.0)
            };
            Assert.Equal(RailSweepStatus.InvalidInput, underflow.Compute().Status);

            var overflow = new RailSweepGenerator(profile, rail) {
                ScaleF = _ => 1e200,
                Scale2DF = _ => new Vector2d(1e200, 1.0)
            };
            Assert.Equal(RailSweepStatus.InvalidInput, overflow.Compute().Status);

            // Clean uncapped open rail with VerifyClean = true returns Success (NotClosed excluded; other defects checked).
            var uncapped = new RailSweepGenerator(profile, rail) { Capped = false, VerifyClean = true };
            RailSweepResult uncappedRes = uncapped.Compute();
            Assert.Equal(RailSweepStatus.Success, uncappedRes.Status);
            Assert.True(uncappedRes.Ok);
            Assert.True(uncappedRes.CleanlinessVerified);
            Assert.Equal("", uncappedRes.NotCleanReason);
            Assert.False(uncappedRes.Mesh.IsClosed());
            Assert.Equal(
                MeshRobustRepair.Defects.None,
                MeshRobustRepair.FindDefects(uncappedRes.Mesh, checkSelfIntersections: true) & ~MeshRobustRepair.Defects.NotClosed);

            // Non-planar trefoil knot: verify CloseLoopTwist false vs true and non-zero ResidualLoopTwistRadians.
            int nTrefoil = 96;
            var trefoil = new List<Vector3d>(nTrefoil);
            for (int i = 0; i < nTrefoil; ++i) {
                double t = 2.0 * Math.PI * i / nTrefoil;
                trefoil.Add(new Vector3d(
                    CoreMath.Sin(t) + 2.0 * CoreMath.Sin(2.0 * t),
                    CoreMath.Cos(t) - 2.0 * CoreMath.Cos(2.0 * t),
                    -CoreMath.Sin(3.0 * t)));
            }
            var closedTwist = new RailSweepGenerator(Polygon2d.MakeCircle(0.25, 12), trefoil, closedLoop: true) {
                CloseLoopTwist = true,
                VerifyClean = true
            };
            RailSweepResult resTwist = closedTwist.Compute();
            Assert.Equal(RailSweepStatus.Success, resTwist.Status);
            Assert.True(resTwist.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resTwist.Mesh));
            Assert.True(Math.Abs(resTwist.ResidualLoopTwistRadians) > 0.05, $"Expected nonzero trefoil twist, got {resTwist.ResidualLoopTwistRadians}");

            var noTwist = new RailSweepGenerator(Polygon2d.MakeCircle(0.25, 12), trefoil, closedLoop: true) {
                CloseLoopTwist = false
            };
            RailSweepResult resNoTwist = noTwist.Compute();
            Assert.Equal(RailSweepStatus.Success, resNoTwist.Status);
            Assert.True(resNoTwist.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(resNoTwist.Mesh));
            Assert.Equal(0.0, resNoTwist.ResidualLoopTwistRadians);
            Assert.NotEqual("", Invariance.Difference(resTwist.Mesh, resNoTwist.Mesh));

            // Extreme [-1e308, 1e308] profile extent reports overflow distinctly rather than zero area.
            var hugePoly = new Polygon2d(new[] {
                new Vector2d(-1e308, -1e308), new Vector2d(1e308, -1e308),
                new Vector2d(1e308,  1e308), new Vector2d(-1e308,  1e308)
            });
            RailSweepResult hugeRes = new RailSweepGenerator(hugePoly, new[] { Vector3d.Zero, Vector3d.AxisZ }) { Capped = true }.Compute();
            Assert.Equal(RailSweepStatus.TriangulationFailed, hugeRes.Status);
            Assert.Contains("overflow", hugeRes.Error, StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void RailSweep_DefaultVerifyClean_RejectsTightArcAndHairpin()
        {
            Assert.True(new RailSweepGenerator().VerifyClean);
            Polygon2d unitCircle = Polygon2d.MakeCircle(1.0, 16);

            // Tight arc (radius 0.3 < profile radius 1.0): capped and open must both fail with NotClean (never Success).
            var tightArc = NURBSCurve3.CreateCircularArc(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, 0.3, 0.0, Math.PI);
            var cappedArc = new RailSweepGenerator { Profile = new GeneralPolygon2d(unitCircle), Capped = true };
            cappedArc.SetRail(tightArc, 24);
            RailSweepResult cappedArcRes = cappedArc.Compute();
            Assert.Equal(RailSweepStatus.NotClean, cappedArcRes.Status);
            Assert.False(cappedArcRes.Ok);
            Assert.False(cappedArcRes.CleanlinessVerified);
            Assert.NotEqual("", cappedArcRes.NotCleanReason);
            Assert.Contains("self-intersections", MeshRobustRepair.NotCleanReasons(cappedArcRes.Mesh));

            var openArc = new RailSweepGenerator { Profile = new GeneralPolygon2d(unitCircle), Capped = false };
            openArc.SetRail(tightArc, 24);
            RailSweepResult openArcRes = openArc.Compute();
            Assert.Equal(RailSweepStatus.NotClean, openArcRes.Status);
            Assert.False(openArcRes.Ok);
            Assert.False(openArcRes.CleanlinessVerified);
            Assert.DoesNotContain("not closed", openArcRes.NotCleanReason);
            Assert.Contains("self-intersections", openArcRes.NotCleanReason);

            // Hairpin paths (sharp V-turn, narrow U-turn, and exact 180-degree reversal) must never return Success.
            Vector3d[][] hairpins = {
                new[] { new Vector3d(0.0, 0.0, 0.0), new Vector3d(5.0, 0.0, 0.0), new Vector3d(0.0, 0.2, 0.0) },
                new[] { new Vector3d(0.0, 0.0, 0.0), new Vector3d(5.0, 0.0, 0.0), new Vector3d(5.0, 0.2, 0.0), new Vector3d(0.0, 0.2, 0.0) },
                new[] { new Vector3d(0.0, 0.0, 0.0), new Vector3d(5.0, 0.0, 0.0), new Vector3d(0.0, 0.0, 0.0) }
            };
            foreach (Vector3d[] hairpin in hairpins) {
                RailSweepResult hpRes = new RailSweepGenerator(unitCircle, hairpin) { Capped = true }.Compute();
                Assert.Equal(RailSweepStatus.NotClean, hpRes.Status);
                Assert.False(hpRes.Ok);
                Assert.False(hpRes.CleanlinessVerified);
                Assert.NotEqual("", hpRes.NotCleanReason);
                Assert.Contains("self-intersections", MeshRobustRepair.NotCleanReasons(hpRes.Mesh));
            }

            // Explicit VerifyClean = false must return SuccessUnverified (never Success) with CleanlinessVerified = false.
            var uncheckedArc = new RailSweepGenerator { Profile = new GeneralPolygon2d(unitCircle), VerifyClean = false };
            uncheckedArc.SetRail(tightArc, 24);
            RailSweepResult uncheckedArcRes = uncheckedArc.Compute();
            Assert.Equal(RailSweepStatus.SuccessUnverified, uncheckedArcRes.Status);
            Assert.NotEqual(RailSweepStatus.Success, uncheckedArcRes.Status);
            Assert.True(uncheckedArcRes.Ok);
            Assert.False(uncheckedArcRes.CleanlinessVerified);
            Assert.Equal("", uncheckedArcRes.NotCleanReason);

            RailSweepResult uncheckedClean = new RailSweepGenerator(unitCircle, new[] { Vector3d.Zero, new Vector3d(0.0, 0.0, 4.0) }) {
                VerifyClean = false
            }.Compute();
            Assert.Equal(RailSweepStatus.SuccessUnverified, uncheckedClean.Status);
            Assert.NotEqual(RailSweepStatus.Success, uncheckedClean.Status);
            Assert.True(uncheckedClean.Ok);
            Assert.False(uncheckedClean.CleanlinessVerified);
            Assert.Equal("", uncheckedClean.NotCleanReason);
        }

        [Fact]
        public void RailSweep_MitredCorners_MatchClosedFormVolumeAndMiterLimit()
        {
            Assert.Equal(2.0, new RailSweepGenerator().MiterLimit);

            var straight = new[] { Vector3d.Zero, Vector3d.AxisX };
            foreach (double badLimit in new[] { 0.999, 0.0, -1.0, double.NaN }) {
                Assert.Equal(RailSweepStatus.InvalidInput,
                    new RailSweepGenerator(Polygon2d.MakeCircle(0.5, 16), straight) { MiterLimit = badLimit }.Compute().Status);
            }

            Polygon2d circle16 = Polygon2d.MakeCircle(0.5, 16);
            double circleArea = circle16.Area; // ~0.76536686; L1+L2=10 gives 7.6537 mitred vs 6.5328 unmitred at 90 deg.

            Vector3d[] MakeCornerRail(double interiorDeg, double leg)
            {
                double turnRad = (180.0 - interiorDeg) * MathUtil.Deg2Rad;
                return new[] {
                    new Vector3d(0.0, 0.0, 0.0),
                    new Vector3d(leg, 0.0, 0.0),
                    new Vector3d(leg + leg * Math.Cos(turnRad), leg * Math.Sin(turnRad), 0.0)
                };
            }

            double ClosedFormVolume(double area, double leg, double interiorDeg, double widen)
            {
                double halfTurnRad = 0.5 * (180.0 - interiorDeg) * MathUtil.Deg2Rad;
                return area * leg * (1.0 + widen * Math.Cos(halfTurnRad));
            }

            double MaxCornerRadius(DMesh3 mesh, int ringStart, int ringCount, Vector3d corner)
            {
                double maxR = 0.0;
                for (int j = 0; j < ringCount; ++j)
                    maxR = Math.Max(maxR, mesh.GetVertex(ringStart + j).Distance(corner));
                return maxR;
            }

            // 90-degree and 150-degree interior bends (unclamped at default MiterLimit = 2.0) and 30-degree acute bend (clamped at 2.0, full at 4.0).
            var cases = new[] {
                (interiorDeg: 150.0, leg: 10.0, miterLimit: 2.0, expectedWiden: 1.0 / Math.Cos(15.0 * MathUtil.Deg2Rad), expectedClamped: 0),
                (interiorDeg: 150.0, leg: 10.0, miterLimit: 1.0, expectedWiden: 1.0, expectedClamped: 1),
                (interiorDeg:  90.0, leg:  5.0, miterLimit: 2.0, expectedWiden: Math.Sqrt(2.0), expectedClamped: 0),
                (interiorDeg:  90.0, leg:  5.0, miterLimit: 1.0, expectedWiden: 1.0, expectedClamped: 1),
                (interiorDeg:  30.0, leg: 10.0, miterLimit: 2.0, expectedWiden: 2.0, expectedClamped: 1),
                (interiorDeg:  30.0, leg: 10.0, miterLimit: 4.0, expectedWiden: 1.0 / Math.Cos(75.0 * MathUtil.Deg2Rad), expectedClamped: 0)
            };
            foreach (var c in cases) {
                Vector3d[] cornerRail = MakeCornerRail(c.interiorDeg, c.leg);
                RailSweepResult res = new RailSweepGenerator(circle16, cornerRail) {
                    MiterLimit = c.miterLimit,
                    Capped = true
                }.Compute();
                Assert.True(res.Status == RailSweepStatus.Success, $"interior={c.interiorDeg}, limit={c.miterLimit}: {res.Status} {res.Error}");
                Assert.True(res.CleanlinessVerified);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(res.Mesh));
                Assert.Equal(c.expectedClamped, res.ClampedMiterCornerCount);

                double expectedVol = ClosedFormVolume(circleArea, c.leg, c.interiorDeg, c.expectedWiden);
                double actualVol = Invariance.Volume(res.Mesh);
                Assert.True(Math.Abs(actualVol - expectedVol) < 1e-9 * expectedVol,
                    $"interior={c.interiorDeg}, limit={c.miterLimit}: actual={actualVol}, expected={expectedVol}");

                double maxCornerR = MaxCornerRadius(res.Mesh, circle16.VertexCount, circle16.VertexCount, cornerRail[1]);
                double expectedR = 0.5 * c.expectedWiden;
                Assert.InRange(maxCornerR, 0.99 * expectedR, expectedR + 1e-9);
            }

            // Unit square profile at 90 degrees keeps exact cross-section volume 10.0 (unmitred = 8.5355...).
            Polygon2d square = Polygon2d.MakeRectangle(Vector2d.Zero, 1.0, 1.0);
            Vector3d[] rail90 = MakeCornerRail(90.0, 5.0);
            RailSweepResult sqMitred = new RailSweepGenerator(square, rail90) { Capped = true }.Compute();
            Assert.Equal(RailSweepStatus.Success, sqMitred.Status);
            Assert.True(sqMitred.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(sqMitred.Mesh));
            Assert.Equal(0, sqMitred.ClampedMiterCornerCount);
            Assert.Equal(10.0, Invariance.Volume(sqMitred.Mesh), 9);

            RailSweepResult sqUnmitred = new RailSweepGenerator(square, rail90) { MiterLimit = 1.0, Capped = true }.Compute();
            Assert.Equal(RailSweepStatus.Success, sqUnmitred.Status);
            Assert.True(sqUnmitred.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(sqUnmitred.Mesh));
            Assert.Equal(1, sqUnmitred.ClampedMiterCornerCount);
            Assert.Equal(ClosedFormVolume(square.Area, 5.0, 90.0, 1.0), Invariance.Volume(sqUnmitred.Mesh), 9);

            // Turns beyond default MiterLimit (130, 150, 170 deg on legs of 20) and 90 deg with 5 pieces per leg
            // (short adjacent segment) must report ClampedMiterCornerCount == 1 so callers know the corner narrowed.
            foreach (double turnDeg in new[] { 130.0, 150.0, 170.0 }) {
                Vector3d[] acuteRail = MakeCornerRail(180.0 - turnDeg, 20.0);
                RailSweepResult acuteRes = new RailSweepGenerator(square, acuteRail) { Capped = true }.Compute();
                Assert.Equal(RailSweepStatus.Success, acuteRes.Status);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(acuteRes.Mesh));
                Assert.Equal(1, acuteRes.ClampedMiterCornerCount);
                Assert.True(Invariance.Volume(acuteRes.Mesh) < 40.0);
            }
            var fivePiecePerLeg90 = new List<Vector3d>();
            for (int k = 0; k <= 5; ++k) fivePiecePerLeg90.Add(new Vector3d(k, 0.0, 0.0));
            for (int k = 1; k <= 5; ++k) fivePiecePerLeg90.Add(new Vector3d(5.0, k, 0.0));
            RailSweepResult shortLeg90 = new RailSweepGenerator(square, fivePiecePerLeg90) { Capped = true }.Compute();
            Assert.Equal(RailSweepStatus.Success, shortLeg90.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(shortLeg90.Mesh));
            Assert.Equal(1, shortLeg90.ClampedMiterCornerCount);
            Assert.True(Invariance.Volume(shortLeg90.Mesh) < 10.0);

            // Short-leg reach clamp: leg = 1.3, radius = 1.0, 90 deg -> reach = 0.65 -> widen = sqrt(1 + 0.65^2) < sqrt(2).
            Polygon2d circle1 = Polygon2d.MakeCircle(1.0, 16);
            Vector3d[] shortRail = MakeCornerRail(90.0, 1.3);
            double reachWiden = Math.Sqrt(1.0 + 0.65 * 0.65);
            RailSweepResult shortRes = new RailSweepGenerator(circle1, shortRail) { MiterLimit = 2.0, Capped = true }.Compute();
            Assert.Equal(RailSweepStatus.Success, shortRes.Status);
            Assert.True(shortRes.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(shortRes.Mesh));
            Assert.Equal(1, shortRes.ClampedMiterCornerCount);
            Assert.Equal(ClosedFormVolume(circle1.Area, 1.3, 90.0, reachWiden), Invariance.Volume(shortRes.Mesh), 9);
            Assert.InRange(MaxCornerRadius(shortRes.Mesh, circle1.VertexCount, circle1.VertexCount, shortRail[1]), 0.99 * reachWiden, reachWiden + 1e-9);
        }

        [Fact]
        public void RailSweep_ClosedLoop_NonPeriodicTwistOrScale_IsRefused()
        {
            var loop = new List<Vector3d>(60);
            for (int i = 0; i < 60; ++i) {
                double a = 2.0 * Math.PI * i / 60;
                loop.Add(new Vector3d(2.0 * CoreMath.Cos(a), 2.0 * CoreMath.Sin(a), 0.0));
            }
            Polygon2d square = Polygon2d.MakeRectangle(Vector2d.Zero, 0.5, 0.5);

            // Non-integer-turn twists (quarter turn, 3 radians) must be refused instead of silently unwinding on the closing segment.
            RailSweepResult quarterTurn = new RailSweepGenerator(square, loop, closedLoop: true) {
                TwistRadiansF = s => 0.5 * Math.PI * s
            }.Compute();
            Assert.Equal(RailSweepStatus.InvalidInput, quarterTurn.Status);
            Assert.Contains("2*PI", quarterTurn.Error);

            RailSweepResult threeRad = new RailSweepGenerator(square, loop, closedLoop: true) {
                TwistRadiansF = s => 3.0 * s
            }.Compute();
            Assert.Equal(RailSweepStatus.InvalidInput, threeRad.Status);

            // Mismatched start/end ScaleF or Scale2DF on a closed loop must be refused.
            RailSweepResult badScale = new RailSweepGenerator(square, loop, closedLoop: true) {
                ScaleF = s => 1.0 + 0.5 * s
            }.Compute();
            Assert.Equal(RailSweepStatus.InvalidInput, badScale.Status);

            RailSweepResult badScale2D = new RailSweepGenerator(square, loop, closedLoop: true) {
                Scale2DF = s => new Vector2d(1.0, 1.0 + 0.3 * s)
            }.Compute();
            Assert.Equal(RailSweepStatus.InvalidInput, badScale2D.Status);

            // Full turn (2*PI), periodic oscillating twist, and periodic scale laws succeed cleanly on a closed loop.
            RailSweepResult fullTurn = new RailSweepGenerator(square, loop, closedLoop: true) {
                TwistRadiansF = s => 2.0 * Math.PI * s,
                ScaleF = s => 1.0 + 0.15 * CoreMath.Sin(2.0 * Math.PI * s)
            }.Compute();
            Assert.Equal(RailSweepStatus.Success, fullTurn.Status);
            Assert.True(fullTurn.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(fullTurn.Mesh));
        }

        [Fact]
        public void Nurbs3_ArcLengthAndSampleArcLength_AccurateUnderStrongRationalWeights()
        {
            var pts = new[] { new Vector3d(0.0, 0.0, 0.0), new Vector3d(5.0, 8.0, 0.0), new Vector3d(10.0, 0.0, 0.0) };
            double[] knots = { 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 };

            double PolyArcLength(NURBSCurve3 c, int n)
            {
                double len = 0.0;
                Vector3d prev = c.Position(c.DomainMin);
                for (int i = 1; i <= n; ++i) {
                    double t = c.DomainMin + (c.DomainLength * i) / n;
                    Vector3d cur = c.Position(t);
                    len += cur.Distance(prev);
                    prev = cur;
                }
                return len;
            }

            foreach (double midWeight in new[] { 10.0, 100.0, 1000.0 }) {
                var c = new NURBSCurve3(2, pts, knots, new[] { 1.0, midWeight, 1.0 });
                double refLen = PolyArcLength(c, 40_000);
                double arcLen = c.ArcLength;
                Assert.True(
                    Math.Abs(arcLen - refLen) < 1e-4 * refLen,
                    $"midWeight={midWeight}: ArcLength={arcLen}, ref={refLen}");

                // SampleArcLength at half arc length must land at the symmetric apex (x = 5).
                Vector3d midPt = c.SampleArcLength(0.5 * arcLen);
                Vector3d exactApex = c.Position(0.5);
                Assert.True(midPt.Distance(exactApex) < 1e-6, $"midWeight={midWeight}: midPt={midPt}, apex={exactApex}");

                // Quarter and three-quarter arc-length samples must be symmetric in x around 5 and equal in y.
                Vector3d q1 = c.SampleArcLength(0.25 * arcLen);
                Vector3d q3 = c.SampleArcLength(0.75 * arcLen);
                Assert.InRange(Math.Abs((q1.x + q3.x) - 10.0), 0.0, 1e-5);
                Assert.InRange(Math.Abs(q1.y - q3.y), 0.0, 1e-5);
            }

            // Deterministic random weights in [0.1, 10] on cubic curves must agree closely with fine polygonal ground truth.
            var rng = new Random(20261227);
            for (int trial = 0; trial < 20; ++trial) {
                var cpts = new Vector3d[6];
                var w = new double[6];
                for (int i = 0; i < 6; ++i) {
                    cpts[i] = new Vector3d(i * 2.0 + rng.NextDouble(), (rng.NextDouble() - 0.5) * 6.0, (rng.NextDouble() - 0.5) * 4.0);
                    w[i] = Math.Pow(10.0, -1.0 + 2.0 * rng.NextDouble()); // [0.1, 10]
                }
                var c = NURBSCurve3.CreateOpenUniform(3, cpts, w);
                double refLen = PolyArcLength(c, 20_000);
                double relErr = Math.Abs(c.ArcLength - refLen) / refLen;
                Assert.True(relErr < 1e-4, $"trial={trial}: ArcLength={c.ArcLength}, ref={refLen}, relErr={relErr}");
            }
        }

        [Fact]
        public void SplinesAndRailSweep_ReviewMutantKillers()
        {
            // Mutant 1: Folds always false.
            // Flaring arch (-0.5,-3,0) -> (0,0,0) -> (1.6,0,0) -> (2.1,-3,0) with radius r = 1.0:
            // legs flare apart (no leg collision), while at level 2 (Widen = reachLimit = 1.281) the opposite-leaning
            // corner rings cross across the middle segment (|lean| = 1.656 > L = 1.6 -> NotClean if Folds is disabled);
            // Folds steps both corners down to level 1 (Widen = 1.0, |lean| = 1.293 < 1.6), producing a clean Success.
            Polygon2d circle1 = Polygon2d.MakeCircle(1.0, 16);
            var foldArch = new[] {
                new Vector3d(-0.5, -3.0, 0.0),
                new Vector3d( 0.0,  0.0, 0.0),
                new Vector3d( 1.6,  0.0, 0.0),
                new Vector3d( 2.1, -3.0, 0.0)
            };
            RailSweepResult foldRes = new RailSweepGenerator(circle1, foldArch) { MiterLimit = 2.0, Capped = true }.Compute();
            Assert.Equal(RailSweepStatus.Success, foldRes.Status);
            Assert.True(foldRes.CleanlinessVerified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(foldRes.Mesh));
            Assert.Equal(2, foldRes.ClampedMiterCornerCount);
            // Verify Folds actually stepped station 1 down from widened mitre (1.281) to unwidened level 1 (1.0).
            double maxStation1R = 0.0;
            for (int j = 0; j < circle1.VertexCount; ++j)
                maxStation1R = Math.Max(maxStation1R, foldRes.Mesh.GetVertex(circle1.VertexCount + j).Distance(foldArch[1]));
            Assert.InRange(maxStation1R, 0.99, 1.01);

            // Mutant 2: Second reflection of RMF left out.
            // On a 90-degree bend in XY with InitialNormal at 45 degrees out of the bend plane (0, 1, 1)/sqrt(2),
            // exact double-reflection RMF keeps the out-of-plane Z component at 1/sqrt(2) across station 1 (bisector)
            // and station 2; omitting the second reflection shrinks the in-plane component during projection and
            // introduces ~10 deg spurious twist (z becomes 0.8165 instead of 0.7071).
            var lBend = new[] { new Vector3d(0.0, 0.0, 0.0), new Vector3d(5.0, 0.0, 0.0), new Vector3d(5.0, 5.0, 0.0) };
            RailSweepResult rmfRes = new RailSweepGenerator(Polygon2d.MakeCircle(0.25, 12), lBend) {
                FrameMode = RailFrameMode.RotationMinimizing,
                InitialNormal = new Vector3d(0.0, 1.0, 1.0),
                Capped = true
            }.Compute();
            Assert.Equal(RailSweepStatus.Success, rmfRes.Status);
            Assert.Equal(3, rmfRes.Frames.Count);
            double invSqrt2 = 1.0 / Math.Sqrt(2.0);
            Assert.True(rmfRes.Frames[1].Normal.Distance(new Vector3d(-0.5, 0.5, invSqrt2)) < 1e-12,
                $"Station 1 RMF normal mismatch: {rmfRes.Frames[1].Normal}");
            Assert.True(rmfRes.Frames[2].Normal.Distance(new Vector3d(-invSqrt2, 0.0, invSqrt2)) < 1e-12,
                $"Station 2 RMF normal mismatch: {rmfRes.Frames[2].Normal}");

            // Mutant 3: ScaleF ignored in the profile radius used for mitre reach clamping.
            // Base circle r = 0.5 with ScaleF = 3.0 gives actual radius 1.5 on a 90-degree corner with leg L = 2.0:
            // reach = (0.5 * 2.0) / 1.5 = 2/3 -> reachLimit = sqrt(1 + 4/9) < sqrt(2).
            // Ignoring ScaleF uses r = 0.5 (reach = 2.0 > sqrt(2)), skipping the clamp and yielding ~7% wrong volume.
            Polygon2d circleHalf = Polygon2d.MakeCircle(0.5, 16);
            var leg2Corner = new[] { new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.0, 0.0, 0.0), new Vector3d(2.0, 2.0, 0.0) };
            RailSweepResult scaledCorner = new RailSweepGenerator(circleHalf, leg2Corner) {
                ScaleF = _ => 3.0,
                MiterLimit = 2.0,
                Capped = true
            }.Compute();
            Assert.Equal(RailSweepStatus.Success, scaledCorner.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(scaledCorner.Mesh));
            Assert.Equal(1, scaledCorner.ClampedMiterCornerCount);
            double expectedScaledWiden = Math.Sqrt(1.0 + (2.0 / 3.0) * (2.0 / 3.0));
            double expectedScaledVol = (circleHalf.Area * 9.0) * 2.0 * (1.0 + expectedScaledWiden * invSqrt2);
            Assert.True(
                Math.Abs(Invariance.Volume(scaledCorner.Mesh) - expectedScaledVol) < 1e-9 * expectedScaledVol,
                $"actual={Invariance.Volume(scaledCorner.Mesh)}, expected={expectedScaledVol}");

            // Mutant 4: SampleAdaptive without its quarter points.
            // Antisymmetric cubic S-curve has midpoint exactly on chord P0-P3 (dist = 0) and tangent variation < 9 deg
            // (< maxAngleDegrees = 15), while quarter points deviate by 0.0281 > maxChordError = 0.01.
            var sCurve = NURBSCurve3.CreateOpenUniform(3, new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.1, 0.0),
                new Vector3d(2.0, -0.1, 0.0),
                new Vector3d(3.0, 0.0, 0.0)
            });
            PolyLine3d sPoly = sCurve.SampleAdaptive(maxChordError: 0.01, maxAngleDegrees: 15.0);
            Assert.True(sPoly.VertexCount > 2, "Quarter-point test must subdivide inflection S-curve.");
            double maxChordDist = 0.0;
            for (int k = 0; k <= 200; ++k) {
                Vector3d p = sCurve.Position(k / 200.0);
                double best = double.PositiveInfinity;
                for (int si = 0; si < sPoly.VertexCount - 1; ++si)
                    best = Math.Min(best, new Segment3d(sPoly[si], sPoly[si + 1]).DistanceSquared(p));
                maxChordDist = Math.Max(maxChordDist, Math.Sqrt(best));
            }
            Assert.True(maxChordDist <= 0.0105, $"Expected chord error <= 0.0105, got {maxChordDist}");

            // Mutant 5: One Newton seed instead of four in ClosestParameter.
            // Multi-span curve with a broad shallow valley hit squarely by a coarse sample at dist = 0.30 (u = 0.25),
            // and a narrow deep valley centered halfway between two coarse samples at u = 0.875 (dist = 0.02)
            // while bracketing samples at u = 0.8333 / 0.9167 (initialSamplesPerSpan = 3) are at dist = 0.670 > 0.30.
            // One Newton seed refines only u = 0.25 and stalls at dist = 0.30; four seeds refine the second valley to 0.02.
            var twoValleyKnots = new double[] { 0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1 };
            var twoValleyPts = new[] {
                new Vector3d(0.0, 1.5, 0.0),
                new Vector3d(0.1, 0.30, 0.0),
                new Vector3d(0.0, 0.30, 0.0),    // u = 0.25: coarse sample at dist = 0.30 (shallow local min #1)
                new Vector3d(-0.1, 0.30, 0.0),
                new Vector3d(0.0, 2.0, 0.0),     // u = 0.50: ridge separating valleys
                new Vector3d(-1.0, 2.0, 0.0),
                new Vector3d(-2.0, 0.45, 0.0),   // u = 0.75: coarse sample at dist = 2.05
                new Vector3d(0.0, -0.41, 0.0),   // quadratic midpoint u = 0.875 -> (0, 0.02, 0), dist = 0.02
                new Vector3d(2.0, 0.45, 0.0)     // u = 1.00: coarse sample at dist = 2.05
            };
            var twoValley = new NURBSCurve3(2, twoValleyPts, twoValleyKnots);
            double trueMinDist = twoValley.Position(0.875).Length;
            Assert.True(trueMinDist < 0.03, $"Setup sanity: true min at 0.875 should be 0.02, got {trueMinDist}");
            double dAt025 = twoValley.Position(0.25).Length;
            double dAt0833 = twoValley.Position(0.75 + 0.25 / 3.0).Length;
            Assert.True(dAt025 < dAt0833, $"Setup sanity: coarse sample at 0.25 ({dAt025}) must beat coarse sample at 0.833 ({dAt0833})");
            double closestT = twoValley.ClosestParameter(Vector3d.Zero, initialSamplesPerSpan: 3);
            double foundDist = twoValley.Position(closestT).Length;
            Assert.True(foundDist < 0.03, $"Expected ClosestParameter to find deep valley (~0.02), got dist={foundDist} at t={closestT}");

            // Mutant 6: Reverse() of a closed CatmullRomCurve3 reverses nothing.
            var asymClosed = new CatmullRomCurve3(new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(2.0, 0.0, 0.0),
                new Vector3d(3.0, 1.5, 0.5),
                new Vector3d(0.0, 3.0, -0.5)
            }, closed: true);
            var asymRev = (CatmullRomCurve3)asymClosed.Clone();
            asymRev.Reverse();
            Assert.True(asymRev.Position(0.0).Distance(asymClosed.Position(0.0)) < 1e-12);
            Assert.True(asymRev.Position(0.5).Distance(asymClosed.Position(0.5)) > 0.5,
                "Reversed asymmetric closed Catmull-Rom curve must differ from the unreversed curve at t = 0.5.");
            foreach (double t in new[] { 0.35, 1.2, 2.7 }) {
                double mirror = asymClosed.ParamLength - t;
                Assert.True(asymRev.Position(t).Distance(asymClosed.Position(mirror)) < 1e-10,
                    $"Closed Reverse position mismatch at t={t}");
                Assert.True(asymRev.Tangent(t).Distance(-asymClosed.Tangent(mirror)) < 1e-9,
                    $"Closed Reverse tangent mismatch at t={t}");
            }
        }
    }
}
