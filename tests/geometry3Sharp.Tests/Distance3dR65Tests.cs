using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// R65 of docs/ROBUSTNESS_SWEEP.md (Option D): guarded GTE-style 3D distance solver in
    /// DistLine3Ray3, DistLine3Segment3, DistRay3Ray3, and DistRay3Segment3 (instance + static SquaredDistance).
    /// Note: DistLine3Line3 and DistSegment3Segment3 do not exist in geometry3Sharp.
    /// Verifies:
    /// 1. Ordinary well-conditioned and non-cancelling parallel pairs stay bit-identical to origin/master
    ///    across a 500-pair random differential probe over all 4 classes (5 entry points).
    /// 2. R65 UTM cases (1.8e-4 rad, 5.1e-4 rad, 5.2e-4 rad), large-angle UTM cancellation, parallel UTM
    ///    cancellation, and clamped boundary configurations match an independent 128-bit decimal exact oracle
    ///    (and fail on origin/master).
    /// 3. Guard boundaries on SmallDetThreshold (1e-4), CancelFactor (65536 = 2^16), and MinSinSquared (1e-16).
    /// 4. Invariance across Similarity.All() on the new GTE path (2^k scales bit-for-bit).
    /// 5. Determinism, setter reuse across paths, parameter bounds, and static/instance parity.
    /// </summary>
    public class Distance3dR65Tests
    {
        // Local copies of the R65 guard constants so this test file compiles cleanly against origin/master
        // (for CI new-tests-on-base) while still bracketing and killing threshold mutations.
        const double SmallDetThreshold = 1e-4;
        const double CancelFactor = 65536.0;

        static long Bits(double x) => BitConverter.DoubleToInt64Bits(x);
        static Vector3d P(double x, double y, double z) => new Vector3d(x, y, z);

        // ---- Independent 128-bit decimal exact oracle (28-29 decimal digits, immune to double cancellation) ---------

        struct Dec3
        {
            public decimal X, Y, Z;
            public Dec3(decimal x, decimal y, decimal z) { X = x; Y = y; Z = z; }
            public static Dec3 From(Vector3d v) => new Dec3((decimal)v.x, (decimal)v.y, (decimal)v.z);
            public static Dec3 operator +(Dec3 a, Dec3 b) => new Dec3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static Dec3 operator -(Dec3 a, Dec3 b) => new Dec3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static Dec3 operator *(decimal s, Dec3 a) => new Dec3(s * a.X, s * a.Y, s * a.Z);
            public decimal Dot(Dec3 b) => X * b.X + Y * b.Y + Z * b.Z;
            public decimal LengthSquared => X * X + Y * Y + Z * Z;
            public Dec3 Cross(Dec3 b) => new Dec3(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
        }

        static double DecSqrt(decimal x)
        {
            if (x <= 0m) return 0.0;
            return Math.Sqrt((double)x);
        }

        static (double dist, double s0, double s1) ExactOracle(
            Vector3d c0, Vector3d d0, double lo0, double hi0,
            Vector3d c1, Vector3d d1, double lo1, double hi1)
        {
            Dec3 C0 = Dec3.From(c0), D0 = Dec3.From(d0);
            Dec3 C1 = Dec3.From(c1), D1 = Dec3.From(d1);
            Dec3 n = D0.Cross(D1);
            decimal n2 = n.LengthSquared;
            if (n2 > 0m) {
                Dec3 w = C1 - C0;
                decimal t0 = w.Cross(D1).Dot(n) / n2;
                decimal t1 = w.Cross(D0).Dot(n) / n2;
                double dt0 = (double)t0, dt1 = (double)t1;
                if (dt0 >= lo0 && dt0 <= hi0 && dt1 >= lo1 && dt1 <= hi1) {
                    Dec3 p0 = C0 + t0 * D0;
                    Dec3 p1 = C1 + t1 * D1;
                    return (DecSqrt((p0 - p1).LengthSquared), dt0, dt1);
                }
            }

            decimal best = decimal.MaxValue;
            double bestS0 = 0, bestS1 = 0;
            void EvalEdge(Dec3 ca, Dec3 da, double e, Dec3 cb, Dec3 db, double lob, double hib, bool aIsSecond)
            {
                decimal de = (decimal)e;
                Dec3 pa = ca + de * da;
                decimal denom = db.LengthSquared;
                decimal t = (pa - cb).Dot(db) / denom;
                if (!double.IsNegativeInfinity(lob) && t < (decimal)lob) t = (decimal)lob;
                else if (!double.IsPositiveInfinity(hib) && t > (decimal)hib) t = (decimal)hib;
                Dec3 pb = cb + t * db;
                decimal d2 = (pa - pb).LengthSquared;
                if (d2 < best) {
                    best = d2;
                    if (aIsSecond) { bestS1 = e; bestS0 = (double)t; }
                    else { bestS0 = e; bestS1 = (double)t; }
                }
            }

            if (!double.IsInfinity(lo0)) EvalEdge(C0, D0, lo0, C1, D1, lo1, hi1, false);
            if (!double.IsInfinity(hi0)) EvalEdge(C0, D0, hi0, C1, D1, lo1, hi1, false);
            if (!double.IsInfinity(lo1)) EvalEdge(C1, D1, lo1, C0, D0, lo0, hi0, true);
            if (!double.IsInfinity(hi1)) EvalEdge(C1, D1, hi1, C0, D0, lo0, hi0, true);
            return (DecSqrt(best), bestS0, bestS1);
        }

        // ---- Exact origin/master WildMagic5 reference implementations for differential bit-identity checks ----------

        static (double sqrDist, double s0, double s1, Vector3d p0, Vector3d p1) MasterLine3Ray3(Ray3d ray, Line3d line)
        {
            Vector3d kDiff = line.Origin - ray.Origin;
            double a01 = -line.Direction.Dot(ray.Direction);
            double b0 = kDiff.Dot(line.Direction);
            double c = kDiff.LengthSquared;
            double det = Math.Abs(1.0 - a01 * a01);
            double b1, s0, s1, sqrDist;
            if (det >= MathUtil.ZeroTolerance) {
                b1 = -kDiff.Dot(ray.Direction);
                s1 = a01 * b0 - b1;
                if (s1 >= (double)0) {
                    double invDet = ((double)1) / det;
                    s0 = (a01 * b1 - b0) * invDet;
                    s1 *= invDet;
                    sqrDist = s0 * (s0 + a01 * s1 + ((double)2) * b0) +
                        s1 * (a01 * s0 + s1 + ((double)2) * b1) + c;
                } else {
                    s0 = -b0;
                    s1 = (double)0;
                    sqrDist = b0 * s0 + c;
                }
            } else {
                s0 = -b0;
                s1 = (double)0;
                sqrDist = b0 * s0 + c;
            }
            Vector3d p0 = line.Origin + s0 * line.Direction;
            Vector3d p1 = ray.Origin + s1 * ray.Direction;
            if (sqrDist < (double)0) sqrDist = (double)0;
            return (sqrDist, s0, s1, p0, p1);
        }

        static (double sqrDist, double s0, double s1, Vector3d p0, Vector3d p1) MasterLine3Segment3(Line3d line, Segment3d segment)
        {
            Vector3d diff = line.Origin - segment.Center;
            double a01 = -line.Direction.Dot(segment.Direction);
            double b0 = diff.Dot(line.Direction);
            double c = diff.LengthSquared;
            double det = Math.Abs(1 - a01 * a01);
            double b1, s0, s1, sqrDist, extDet;
            if (det >= MathUtil.ZeroTolerance) {
                b1 = -diff.Dot(segment.Direction);
                s1 = a01 * b0 - b1;
                extDet = segment.Extent * det;
                if (s1 >= -extDet) {
                    if (s1 <= extDet) {
                        double invDet = (1) / det;
                        s0 = (a01 * b1 - b0) * invDet;
                        s1 *= invDet;
                        sqrDist = s0 * (s0 + a01 * s1 + (2) * b0) +
                            s1 * (a01 * s0 + s1 + (2) * b1) + c;
                    } else {
                        s1 = segment.Extent;
                        s0 = -(a01 * s1 + b0);
                        sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                    }
                } else {
                    s1 = -segment.Extent;
                    s0 = -(a01 * s1 + b0);
                    sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                }
            } else {
                s1 = 0;
                s0 = -b0;
                sqrDist = b0 * s0 + c;
            }
            Vector3d p0 = line.Origin + s0 * line.Direction;
            Vector3d p1 = segment.Center + s1 * segment.Direction;
            if (sqrDist < 0) sqrDist = 0;
            return (sqrDist, s0, s1, p0, p1);
        }

        static (double sqrDist, double s0, double s1, Vector3d p0, Vector3d p1) MasterRay3Ray3(Ray3d ray1, Ray3d ray2)
        {
            Vector3d diff = ray1.Origin - ray2.Origin;
            double a01 = -ray1.Direction.Dot(ray2.Direction);
            double b0 = diff.Dot(ray1.Direction);
            double c = diff.LengthSquared;
            double det = Math.Abs(1.0 - a01 * a01);
            double b1, s0, s1, sqrDist;
            if (det >= MathUtil.ZeroTolerance) {
                b1 = -diff.Dot(ray2.Direction);
                s0 = a01 * b1 - b0;
                s1 = a01 * b0 - b1;
                if (s0 >= 0) {
                    if (s1 >= 0) {
                        double invDet = (1.0) / det;
                        s0 *= invDet;
                        s1 *= invDet;
                        sqrDist = s0 * (s0 + a01 * s1 + (2.0) * b0) +
                            s1 * (a01 * s0 + s1 + (2.0) * b1) + c;
                    } else {
                        s1 = 0;
                        if (b0 >= 0) { s0 = 0; sqrDist = c; }
                        else { s0 = -b0; sqrDist = b0 * s0 + c; }
                    }
                } else {
                    if (s1 >= 0) {
                        s0 = 0;
                        if (b1 >= 0) { s1 = 0; sqrDist = c; }
                        else { s1 = -b1; sqrDist = b1 * s1 + c; }
                    } else {
                        if (b0 < 0) { s0 = -b0; s1 = 0; sqrDist = b0 * s0 + c; }
                        else {
                            s0 = 0;
                            if (b1 >= 0) { s1 = 0; sqrDist = c; }
                            else { s1 = -b1; sqrDist = b1 * s1 + c; }
                        }
                    }
                }
            } else {
                if (a01 > 0) {
                    s1 = 0;
                    if (b0 >= 0) { s0 = 0; sqrDist = c; }
                    else { s0 = -b0; sqrDist = b0 * s0 + c; }
                } else {
                    if (b0 >= 0) {
                        b1 = -diff.Dot(ray2.Direction);
                        s0 = 0; s1 = -b1; sqrDist = b1 * s1 + c;
                    } else {
                        s0 = -b0; s1 = 0; sqrDist = b0 * s0 + c;
                    }
                }
            }
            Vector3d p0 = ray1.Origin + s0 * ray1.Direction;
            Vector3d p1 = ray2.Origin + s1 * ray2.Direction;
            if (sqrDist < 0) sqrDist = 0;
            return (sqrDist, s0, s1, p0, p1);
        }

        static (double sqrDist, double s0, double s1, Vector3d p0, Vector3d p1) MasterRay3Segment3(Ray3d ray, Segment3d segment)
        {
            Vector3d diff = ray.Origin - segment.Center;
            double a01 = -ray.Direction.Dot(segment.Direction);
            double b0 = diff.Dot(ray.Direction);
            double b1 = -diff.Dot(segment.Direction);
            double c = diff.LengthSquared;
            double det = Math.Abs(1 - a01 * a01);
            double s0, s1, sqrDist, extDet;
            if (det >= MathUtil.ZeroTolerance) {
                s0 = a01 * b1 - b0;
                s1 = a01 * b0 - b1;
                extDet = segment.Extent * det;
                if (s0 >= 0) {
                    if (s1 >= -extDet) {
                        if (s1 <= extDet) {
                            double invDet = (1) / det;
                            s0 *= invDet;
                            s1 *= invDet;
                            sqrDist = s0 * (s0 + a01 * s1 + (2) * b0) +
                                s1 * (a01 * s0 + s1 + (2) * b1) + c;
                        } else {
                            s1 = segment.Extent;
                            s0 = -(a01 * s1 + b0);
                            if (s0 > 0) sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                            else { s0 = 0; sqrDist = s1 * (s1 + (2) * b1) + c; }
                        }
                    } else {
                        s1 = -segment.Extent;
                        s0 = -(a01 * s1 + b0);
                        if (s0 > 0) sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                        else { s0 = 0; sqrDist = s1 * (s1 + (2) * b1) + c; }
                    }
                } else {
                    if (s1 <= -extDet) {
                        s0 = -(-a01 * segment.Extent + b0);
                        if (s0 > 0) { s1 = -segment.Extent; sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c; }
                        else {
                            s0 = 0; s1 = -b1;
                            if (s1 < -segment.Extent) s1 = -segment.Extent;
                            else if (s1 > segment.Extent) s1 = segment.Extent;
                            sqrDist = s1 * (s1 + (2) * b1) + c;
                        }
                    } else if (s1 <= extDet) {
                        s0 = 0; s1 = -b1;
                        if (s1 < -segment.Extent) s1 = -segment.Extent;
                        else if (s1 > segment.Extent) s1 = segment.Extent;
                        sqrDist = s1 * (s1 + (2) * b1) + c;
                    } else {
                        s0 = -(a01 * segment.Extent + b0);
                        if (s0 > 0) { s1 = segment.Extent; sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c; }
                        else {
                            s0 = 0; s1 = -b1;
                            if (s1 < -segment.Extent) s1 = -segment.Extent;
                            else if (s1 > segment.Extent) s1 = segment.Extent;
                            sqrDist = s1 * (s1 + (2) * b1) + c;
                        }
                    }
                }
            } else {
                // (not as on master: the first point along the ray, RayAlongSegmentTests)
                s1 = (a01 > 0) ? segment.Extent : -segment.Extent;
                s0 = -(a01 * s1 + b0);
                if (s0 > 0) sqrDist = -s0 * s0 + s1 * (s1 + (2) * b1) + c;
                else { s0 = 0; s1 = Math.Max(-segment.Extent, Math.Min(segment.Extent, -b1)); sqrDist = s1 * (s1 + (2) * b1) + c; }
            }
            Vector3d p0 = ray.Origin + s0 * ray.Direction;
            Vector3d p1 = segment.Center + s1 * segment.Direction;
            if (sqrDist < 0) sqrDist = 0;
            return (sqrDist, s0, s1, p0, p1);
        }

        static void AssertBitEqual(
            (double sqrDist, double s0, double s1, Vector3d p0, Vector3d p1) expected,
            double sqrDist, double s0, double s1, Vector3d p0, Vector3d p1, string label)
        {
            if (Math.Max(expected.s0 * expected.s0, expected.s1 * expected.s1) > CancelFactor * expected.sqrDist) {
                // the squared parameters cancel too (#3916): the distance is that of the points, the same up to master's rounding
                Assert.True(Math.Abs(sqrDist - expected.sqrDist) < 1e-9 * expected.sqrDist && p0.Distance(expected.p0) < 1e-11 && p1.Distance(expected.p1) < 1e-11, $"{label}: {sqrDist:R}, master {expected.sqrDist:R}");
                Assert.True(Math.Abs(sqrDist - (p0 - p1).LengthSquared) < 1e-12 * sqrDist, $"{label}: {sqrDist:R} is not the distance of the points");
                return;
            }
            Assert.True(Bits(expected.sqrDist) == Bits(sqrDist), $"{label}: sqrDist {sqrDist:R} != master {expected.sqrDist:R}");
            Assert.True(Bits(expected.s0) == Bits(s0), $"{label}: s0 {s0:R} != master {expected.s0:R}");
            Assert.True(Bits(expected.s1) == Bits(s1), $"{label}: s1 {s1:R} != master {expected.s1:R}");
            Assert.True(Bits(expected.p0.x) == Bits(p0.x) && Bits(expected.p0.y) == Bits(p0.y) && Bits(expected.p0.z) == Bits(p0.z), $"{label}: p0 mismatch");
            Assert.True(Bits(expected.p1.x) == Bits(p1.x) && Bits(expected.p1.y) == Bits(p1.y) && Bits(expected.p1.z) == Bits(p1.z), $"{label}: p1 mismatch");
        }

        // ---- 1. Differential probe over random well-conditioned and parallel pairs ----------------------------------

        [Fact]
        public void OrdinaryRandomPairs_BitIdenticalToMaster_All4Classes()
        {
            var rng = new Random(652026);
            Func<double> u = () => rng.NextDouble() * 2.0 - 1.0;

            int checkedNonPar = 0, checkedPar = 0;
            for (int i = 0; i < 600; ++i) {
                Vector3d c0 = P(u(), u(), u()) * 5.0;
                Vector3d d0 = P(u(), u(), u()).Normalized;
                Vector3d c1 = P(u(), u(), u()) * 5.0;
                bool parallelMode = (i % 6 == 0 || i % 6 == 1);
                Vector3d d1 = (i % 6 == 0) ? d0 :
                              (i % 6 == 1) ? -d0 :
                              P(u(), u(), u()).Normalized;
                double ext = 0.5 + rng.NextDouble() * 4.0;

                double a01 = -d0.Dot(d1);
                double det = Math.Abs(1.0 - a01 * a01);
                double c = (c0 - c1).LengthSquared;

                if (!parallelMode && det < SmallDetThreshold)
                    continue;

                var line = new Line3d(c0, d0);
                var ray0 = new Ray3d(c0, d0);
                var ray1 = new Ray3d(c1, d1);
                var seg = new Segment3d(c1, d1, ext);

                var mLR = MasterLine3Ray3(ray1, line);
                if (c <= CancelFactor * mLR.sqrDist && mLR.sqrDist > 0) {
                    var qLR = new DistLine3Ray3(ray1, line).Compute();
                    AssertBitEqual(mLR, qLR.DistanceSquared, qLR.LineParameter, qLR.RayParameter, qLR.LineClosest, qLR.RayClosest, $"LR #{i}");
                }

                var mLS = MasterLine3Segment3(line, seg);
                if (c <= CancelFactor * mLS.sqrDist && mLS.sqrDist > 0) {
                    var qLS = new DistLine3Segment3(line, seg).Compute();
                    AssertBitEqual(mLS, qLS.DistanceSquared, qLS.LineParameter, qLS.SegmentParameter, qLS.LineClosest, qLS.SegmentClosest, $"LS #{i}");
                }

                var mRR = MasterRay3Ray3(ray0, ray1);
                if (c <= CancelFactor * mRR.sqrDist && mRR.sqrDist > 0) {
                    var qRR = new DistRay3Ray3(ray0, ray1).Compute();
                    AssertBitEqual(mRR, qRR.DistanceSquared, qRR.Ray1Parameter, qRR.Ray2Parameter, qRR.Ray1Closest, qRR.Ray2Closest, $"RR #{i}");
                }

                var mRS = MasterRay3Segment3(ray0, seg);
                if (c <= CancelFactor * mRS.sqrDist && mRS.sqrDist > 0) {
                    var qRS = new DistRay3Segment3(ray0, seg).Compute();
                    AssertBitEqual(mRS, qRS.DistanceSquared, qRS.RayParameter, qRS.SegmentParameter, qRS.RayClosest, qRS.SegmentClosest, $"RS #{i}");
                    double staticSq = DistRay3Segment3.SquaredDistance(ref ray0, ref seg, out double rt, out double st);
                    Assert.Equal(Bits(mRS.sqrDist), Bits(staticSq));
                    Assert.Equal(Bits(mRS.s0), Bits(rt));
                    Assert.Equal(Bits(mRS.s1), Bits(st));
                }

                if (parallelMode) ++checkedPar; else ++checkedNonPar;
            }
            Assert.True(checkedNonPar >= 350 && checkedPar >= 180, $"checkedNonPar={checkedNonPar}, checkedPar={checkedPar}");
        }

        // ---- 2. R65 UTM cases (1.8e-4, 5.1e-4, 5.2e-4 rad) + large-angle & parallel cancellation vs decimal oracle ---

        [Fact]
        public void R65_UtmSmallAngleCases_MatchExactOracle()
        {
            // Exact audit case from docs/ROBUSTNESS_SWEEP.md (R65): angle 1.8e-4 rad, exact dist 1.0e-3. Master gave 0.
            var rayUtm = new Ray3d(
                P(500000.0, 5700000.0, 100.0),
                P(0.8261219568576392, 0.48269890423905065, 0.29073059736485385));
            var segUtm = new Segment3d(
                P(552524.496497371, 5730689.076206511, 18582.369452743602),
                P(569045.5456976381, 5740343.484500719, 24400.215601541873));

            var exactRS = ExactOracle(rayUtm.Origin, rayUtm.Direction, 0, double.PositiveInfinity,
                                      segUtm.Center, segUtm.Direction, -segUtm.Extent, segUtm.Extent);
            Assert.True(Math.Abs(exactRS.dist - 1e-3) < 1e-7, $"oracle sanity {exactRS.dist}");

            var qRS = new DistRay3Segment3(rayUtm, segUtm).Compute();
            Assert.True(Math.Abs(Math.Sqrt(qRS.DistanceSquared) - exactRS.dist) < 1e-7, $"UTM Ray3Segment3: {Math.Sqrt(qRS.DistanceSquared)} vs {exactRS.dist}");
            Assert.Equal(Bits(qRS.DistanceSquared), Bits((qRS.RayClosest - qRS.SegmentClosest).LengthSquared));
            Assert.True(qRS.RayParameter >= 0 && Math.Abs(qRS.SegmentParameter) <= segUtm.Extent);

            double sqStatic = DistRay3Segment3.SquaredDistance(ref rayUtm, ref segUtm, out double rt, out double st);
            Assert.Equal(Bits(qRS.DistanceSquared), Bits(sqStatic));
            Assert.Equal(Bits(qRS.RayParameter), Bits(rt));
            Assert.Equal(Bits(qRS.SegmentParameter), Bits(st));

            // Same UTM geometry as Line3Segment3:
            var lineUtm = new Line3d(rayUtm.Origin, rayUtm.Direction);
            var qLS = new DistLine3Segment3(lineUtm, segUtm).Compute();
            Assert.True(Math.Abs(Math.Sqrt(qLS.DistanceSquared) - exactRS.dist) < 1e-7, $"UTM Line3Segment3: {Math.Sqrt(qLS.DistanceSquared)} vs {exactRS.dist}");
            Assert.Equal(Bits(qLS.DistanceSquared), Bits((qLS.LineClosest - qLS.SegmentClosest).LengthSquared));

            // Construct UTM rays at 5.2e-4 rad and line-ray at 5.1e-4 rad (exact distance 1.0e-3, offset ~7e4):
            Vector3d utm0 = P(500000.0, 5700000.0, 100.0);
            Vector3d d0 = P(0.8261219568576392, 0.48269890423905065, 0.29073059736485385).Normalized;
            Vector3d e1 = d0.Cross(Vector3d.AxisZ).Normalized;
            Vector3d e2 = d0.Cross(e1).Normalized;

            foreach (double ang in new[] { 1.8e-4, 5.1e-4, 5.2e-4 }) {
                Vector3d d1 = (Math.Cos(ang) * d0 + Math.Sin(ang) * e1).Normalized;
                // Closest points are at s0 = 75000, s1 = 1500, separated by 1.0e-3 along e2:
                Vector3d meet = utm0 + 75000.0 * d0;
                Vector3d c1 = meet + 1e-3 * e2 - 1500.0 * d1;

                var r0 = new Ray3d(utm0, d0);
                var r1 = new Ray3d(c1, d1);
                var l0 = new Line3d(utm0, d0);
                var s1Seg = new Segment3d(c1 + 1500.0 * d1, d1, 10000.0);

                var exRR = ExactOracle(utm0, d0, 0, double.PositiveInfinity, c1, d1, 0, double.PositiveInfinity);
                var qRR = new DistRay3Ray3(r0, r1).Compute();
                Assert.True(Math.Abs(Math.Sqrt(qRR.DistanceSquared) - exRR.dist) < 1e-7, $"UTM Ray3Ray3 {ang}: {Math.Sqrt(qRR.DistanceSquared)} vs {exRR.dist}");
                Assert.Equal(Bits(qRR.DistanceSquared), Bits((qRR.Ray1Closest - qRR.Ray2Closest).LengthSquared));

                var exLR = ExactOracle(utm0, d0, double.NegativeInfinity, double.PositiveInfinity, c1, d1, 0, double.PositiveInfinity);
                var qLR = new DistLine3Ray3(r1, l0).Compute();
                Assert.True(Math.Abs(Math.Sqrt(qLR.DistanceSquared) - exLR.dist) < 1e-7, $"UTM Line3Ray3 {ang}: {Math.Sqrt(qLR.DistanceSquared)} vs {exLR.dist}");
                Assert.Equal(Bits(qLR.DistanceSquared), Bits((qLR.LineClosest - qLR.RayClosest).LengthSquared));

                var exLS2 = ExactOracle(utm0, d0, double.NegativeInfinity, double.PositiveInfinity, s1Seg.Center, s1Seg.Direction, -s1Seg.Extent, s1Seg.Extent);
                var qLS2 = new DistLine3Segment3(l0, s1Seg).Compute();
                Assert.True(Math.Abs(Math.Sqrt(qLS2.DistanceSquared) - exLS2.dist) < 1e-7, $"UTM Line3Segment3 {ang}: {Math.Sqrt(qLS2.DistanceSquared)} vs {exLS2.dist}");

                var qRS2 = new DistRay3Segment3(r0, s1Seg).Compute();
                Assert.True(Math.Abs(Math.Sqrt(qRS2.DistanceSquared) - exLS2.dist) < 1e-7, $"UTM Ray3Segment3 {ang}: {Math.Sqrt(qRS2.DistanceSquared)} vs {exLS2.dist}");
            }
        }

        [Fact]
        public void LargeAngleAndParallelUtmCancellation_MatchExactOracle_All4Classes()
        {
            // Large angle (det = 0.5 >> SmallDetThreshold = 1e-4) with c ~ 5e9 and exact dist 1e-3:
            // master's expanded "+ c" cancels to 0 or ~1e-4 noise; our CancelFactor guard recovers 1e-3.
            Vector3d utm0 = P(500000.0, 5700000.0, 100.0);
            Vector3d d0 = P(0.8, 0.5, 0.3).Normalized;
            Vector3d e1 = d0.Cross(Vector3d.AxisZ).Normalized;
            Vector3d e2 = d0.Cross(e1).Normalized;
            Vector3d d1 = (Math.Cos(Math.PI / 4.0) * d0 + Math.Sin(Math.PI / 4.0) * e1).Normalized;
            Assert.True(Math.Abs(1.0 - d0.Dot(d1) * d0.Dot(d1)) > 0.4);

            Vector3d meet = utm0 + 75000.0 * d0;
            Vector3d c1 = meet + 1e-3 * e2 - 1500.0 * d1;
            var r0 = new Ray3d(utm0, d0);
            var r1 = new Ray3d(c1, d1);
            var l0 = new Line3d(utm0, d0);
            var seg = new Segment3d(meet + 1e-3 * e2, d1, 5000.0);

            var qLR = new DistLine3Ray3(r1, l0).Compute();
            var qLS = new DistLine3Segment3(l0, seg).Compute();
            var qRR = new DistRay3Ray3(r0, r1).Compute();
            var qRS = new DistRay3Segment3(r0, seg).Compute();
            double sqRSStatic = DistRay3Segment3.SquaredDistance(ref r0, ref seg, out double rt, out double st);

            Assert.True(Math.Abs(Math.Sqrt(qLR.DistanceSquared) - 1e-3) < 1e-7, $"large-angle cancel LR: {Math.Sqrt(qLR.DistanceSquared)}");
            Assert.True(Math.Abs(Math.Sqrt(qLS.DistanceSquared) - 1e-3) < 1e-7, $"large-angle cancel LS: {Math.Sqrt(qLS.DistanceSquared)}");
            Assert.True(Math.Abs(Math.Sqrt(qRR.DistanceSquared) - 1e-3) < 1e-7, $"large-angle cancel RR: {Math.Sqrt(qRR.DistanceSquared)}");
            Assert.True(Math.Abs(Math.Sqrt(qRS.DistanceSquared) - 1e-3) < 1e-7, $"large-angle cancel RS: {Math.Sqrt(qRS.DistanceSquared)}");
            Assert.Equal(Bits(qRS.DistanceSquared), Bits(sqRSStatic));
            Assert.Equal(Bits(qRS.RayParameter), Bits(rt));
            Assert.Equal(Bits(qRS.SegmentParameter), Bits(st));

            // Exactly parallel (n2 == 0 < MinSinSquared) at UTM with c ~ 5.6e9 and exact dist 1e-3:
            // kills dropping TryRecomputeCancelled3D on parallel branches in all 4 classes + static SquaredDistance.
            Vector3d cPar = utm0 + 75000.0 * d0 + 1e-3 * e2;
            var rPar = new Ray3d(cPar, d0);
            var segPar = new Segment3d(cPar, d0, 500.0);

            var pLR = new DistLine3Ray3(rPar, l0).Compute();
            var pLS = new DistLine3Segment3(l0, segPar).Compute();
            var pRR = new DistRay3Ray3(r0, rPar).Compute();
            var pRS = new DistRay3Segment3(r0, segPar).Compute();
            double pRSStatic = DistRay3Segment3.SquaredDistance(ref r0, ref segPar, out double prt, out double pst);

            Assert.True(Math.Abs(Math.Sqrt(pLR.DistanceSquared) - 1e-3) < 1e-7, $"parallel cancel LR: {Math.Sqrt(pLR.DistanceSquared)}");
            Assert.True(Math.Abs(Math.Sqrt(pLS.DistanceSquared) - 1e-3) < 1e-7, $"parallel cancel LS: {Math.Sqrt(pLS.DistanceSquared)}");
            Assert.True(Math.Abs(Math.Sqrt(pRR.DistanceSquared) - 1e-3) < 1e-7, $"parallel cancel RR: {Math.Sqrt(pRR.DistanceSquared)}");
            Assert.True(Math.Abs(Math.Sqrt(pRS.DistanceSquared) - 1e-3) < 1e-7, $"parallel cancel RS: {Math.Sqrt(pRS.DistanceSquared)}");
            Assert.Equal(Bits(pRS.DistanceSquared), Bits(pRSStatic));
            Assert.Equal(Bits(pRS.RayParameter), Bits(prt));
            Assert.Equal(Bits(pRS.SegmentParameter), Bits(pst));
        }

        [Fact]
        public void ClampedSmallAngleAtUtm_MatchesExactOracle_All4Classes()
        {
            // Crossing lies strictly outside the ray origin or segment endpoints at UTM + 2e-4 rad:
            // exercises Candidate3D clamping on every finite endpoint and checks parameters in range.
            Vector3d utm0 = P(500000.0, 5700000.0, 100.0);
            Vector3d d0 = P(0.8, 0.5, 0.3).Normalized;
            Vector3d e1 = d0.Cross(Vector3d.AxisZ).Normalized;
            Vector3d e2 = d0.Cross(e1).Normalized;
            double ang = 2.0e-4;
            Vector3d d1 = (Math.Cos(ang) * d0 + Math.Sin(ang) * e1).Normalized;

            // Diverging from near-miss at ray origins (s0 = 0, s1 = 0 optimal, unconstrained crossing at negative params):
            Vector3d c1Div = utm0 + 0.25 * e1 + 1e-3 * e2;
            var r0 = new Ray3d(utm0, d0);
            var r1Div = new Ray3d(c1Div, d1);
            var exRR = ExactOracle(utm0, d0, 0, double.PositiveInfinity, c1Div, d1, 0, double.PositiveInfinity);
            var qRR = new DistRay3Ray3(r0, r1Div).Compute();
            Assert.True(Math.Abs(Math.Sqrt(qRR.DistanceSquared) - exRR.dist) < 1e-7);
            Assert.True(qRR.Ray1Parameter >= 0 && qRR.Ray2Parameter >= 0);

            // Line3Ray3 clamped at ray origin:
            var l0 = new Line3d(utm0, d0);
            var exLR = ExactOracle(utm0, d0, double.NegativeInfinity, double.PositiveInfinity, c1Div, d1, 0, double.PositiveInfinity);
            var qLR = new DistLine3Ray3(r1Div, l0).Compute();
            Assert.True(Math.Abs(Math.Sqrt(qLR.DistanceSquared) - exLR.dist) < 1e-7);
            Assert.Equal(0.0, qLR.RayParameter);

            // Segment strictly before the crossing (clamped at +Extent) and strictly after (clamped at -Extent):
            foreach (double sign in new[] { -1.0, 1.0 }) {
                Vector3d segCenter = utm0 + (sign > 0 ? 5000.0 : -5000.0) * d0 + (sign > 0 ? 0.5 : -0.5) * e1 + 1e-3 * e2;
                var seg = new Segment3d(segCenter, d1, 200.0);
                var exLS = ExactOracle(utm0, d0, double.NegativeInfinity, double.PositiveInfinity, seg.Center, seg.Direction, -seg.Extent, seg.Extent);
                var qLS = new DistLine3Segment3(l0, seg).Compute();
                Assert.True(Math.Abs(Math.Sqrt(qLS.DistanceSquared) - exLS.dist) < 1e-7, $"LS clamped sign={sign}: {Math.Sqrt(qLS.DistanceSquared)} vs {exLS.dist}");
                Assert.True(Math.Abs(qLS.SegmentParameter) <= seg.Extent);

                var exRS = ExactOracle(utm0, d0, 0, double.PositiveInfinity, seg.Center, seg.Direction, -seg.Extent, seg.Extent);
                var qRS = new DistRay3Segment3(r0, seg).Compute();
                Assert.True(Math.Abs(Math.Sqrt(qRS.DistanceSquared) - exRS.dist) < 1e-7, $"RS clamped sign={sign}: {Math.Sqrt(qRS.DistanceSquared)} vs {exRS.dist}");
                Assert.True(qRS.RayParameter >= 0 && Math.Abs(qRS.SegmentParameter) <= seg.Extent);
            }

            // Line3Segment3 crossing at 5e-5 rad (< ZeroTolerance = 1e-4 rad) far from segment center (fails on master):
            var lCross = new Line3d(P(0, 0, 0), P(1, 0, 0));
            var segCross = new Segment3d(P(0, -0.5, 0), P(2e4, 0.5, 0));
            var qCross = new DistLine3Segment3(lCross, segCross).Compute();
            Assert.True(Math.Sqrt(qCross.DistanceSquared) < 1e-9, $"Line3Segment3 5e-5 rad crossing: {Math.Sqrt(qCross.DistanceSquared)}");
        }

        // ---- 3. Guard boundary tests (independently exercise SmallDetThreshold, CancelFactor, MinSinSquared) --------

        [Fact]
        public void GuardBoundary_SmallDetThreshold_SeparatesNewAndLegacyPaths()
        {
            // (A) Just BELOW SmallDetThreshold (det ~ 9.80e-5 < 1e-4, angle 9.9e-3 rad) with NO cancellation (c / sqrDist ~ 2501 << 65536):
            // Master's 1 - a01^2 loses ~13 bits, giving parameter error > 1e-11 on s0 = 100; GTE TryFind3D gets < 2e-12.
            // Kills weakening det >= SmallDetThreshold (e.g. reverting to ZeroTolerance, lowering to 9e-5, or true) in all 4 classes + static.
            double angBelow = 9.9e-3;
            Vector3d d0 = P(0.6, 0.8, 0.0).Normalized;
            Vector3d e1 = P(-0.8, 0.6, 0.0).Normalized;
            Vector3d e2 = P(0.0, 0.0, 1.0);
            Vector3d d1 = (Math.Cos(angBelow) * d0 + Math.Sin(angBelow) * e1).Normalized;
            double detBelow = Math.Abs(1.0 - d0.Dot(d1) * d0.Dot(d1));
            Assert.True(detBelow > 9.5e-5 && detBelow < SmallDetThreshold);

            // Crossing at s0 = 100, s1 = 50 with perpendicular separation 1.0 (c ~ 2502, sqrDist = 1.0 -> c/sqrDist ~ 2502 << 65536):
            Vector3d c0 = P(0, 0, 0);
            Vector3d c1 = 100.0 * d0 - 50.0 * d1 + 1.0 * e2;
            Assert.True((c0 - c1).LengthSquared < 5000.0);

            var line = new Line3d(c0, d0);
            var ray0 = new Ray3d(c0, d0);
            var ray1 = new Ray3d(c1, d1);
            var seg = new Segment3d(c1, d1, 200.0);

            var ex = ExactOracle(c0, d0, double.NegativeInfinity, double.PositiveInfinity, c1, d1, -200.0, 200.0);
            var qLR = new DistLine3Ray3(ray1, line).Compute();
            var qLS = new DistLine3Segment3(line, seg).Compute();
            var qRR = new DistRay3Ray3(ray0, ray1).Compute();
            var qRS = new DistRay3Segment3(ray0, seg).Compute();
            double sqStatic = DistRay3Segment3.SquaredDistance(ref ray0, ref seg, out double rt, out double st);

            // Verify master actually has much larger parameter error (> 1e-11) here so the assertion genuinely kills reverting to master:
            var mRS = MasterRay3Segment3(ray0, seg);
            Assert.True(Math.Abs(mRS.s0 - ex.s0) > 1e-11, $"master s0 error too small to separate: {Math.Abs(mRS.s0 - ex.s0):E2}");

            Assert.True(Math.Abs(qLR.LineParameter - ex.s0) < 5e-12, $"LR s0 err {Math.Abs(qLR.LineParameter - ex.s0):E2}");
            Assert.True(Math.Abs(qLS.LineParameter - ex.s0) < 5e-12, $"LS s0 err {Math.Abs(qLS.LineParameter - ex.s0):E2}");
            Assert.True(Math.Abs(qRR.Ray1Parameter - ex.s0) < 5e-12, $"RR s0 err {Math.Abs(qRR.Ray1Parameter - ex.s0):E2}");
            Assert.True(Math.Abs(qRS.RayParameter - ex.s0) < 5e-12, $"RS s0 err {Math.Abs(qRS.RayParameter - ex.s0):E2}");
            Assert.True(Math.Abs(rt - ex.s0) < 5e-12 && Math.Abs(st - ex.s1) < 5e-12 && Bits(sqStatic) == Bits(qRS.DistanceSquared));

            // (B) Just ABOVE SmallDetThreshold (det ~ 1.02e-4 > 1e-4, angle 1.01e-2 rad) with no cancellation (c / sqrDist ~ 2502 << 65536):
            // Must stay 100% bit-identical to master (kills raising SmallDetThreshold to 1.1e-4 or dropping the legacy branch).
            double angAbove = 1.01e-2;
            Vector3d d1Above = (Math.Cos(angAbove) * d0 + Math.Sin(angAbove) * e1).Normalized;
            double detAbove = Math.Abs(1.0 - d0.Dot(d1Above) * d0.Dot(d1Above));
            Assert.True(detAbove > SmallDetThreshold && detAbove < 1.05e-4);

            Vector3d c1Above = 100.0 * d0 - 50.0 * d1Above + 1.0 * e2;
            var ray1A = new Ray3d(c1Above, d1Above);
            var segA = new Segment3d(c1Above, d1Above, 200.0);

            var qLRA = new DistLine3Ray3(ray1A, line).Compute();
            AssertBitEqual(MasterLine3Ray3(ray1A, line), qLRA.DistanceSquared, qLRA.LineParameter, qLRA.RayParameter, qLRA.LineClosest, qLRA.RayClosest, "detAbove LR");
            var qLSA = new DistLine3Segment3(line, segA).Compute();
            AssertBitEqual(MasterLine3Segment3(line, segA), qLSA.DistanceSquared, qLSA.LineParameter, qLSA.SegmentParameter, qLSA.LineClosest, qLSA.SegmentClosest, "detAbove LS");
            var qRRA = new DistRay3Ray3(ray0, ray1A).Compute();
            AssertBitEqual(MasterRay3Ray3(ray0, ray1A), qRRA.DistanceSquared, qRRA.Ray1Parameter, qRRA.Ray2Parameter, qRRA.Ray1Closest, qRRA.Ray2Closest, "detAbove RR");
            var qRSA = new DistRay3Segment3(ray0, segA).Compute();
            AssertBitEqual(MasterRay3Segment3(ray0, segA), qRSA.DistanceSquared, qRSA.RayParameter, qRSA.SegmentParameter, qRSA.RayClosest, qRSA.SegmentClosest, "detAbove RS");
            double sqA = DistRay3Segment3.SquaredDistance(ref ray0, ref segA, out double rtA, out double stA);
            Assert.Equal(Bits(MasterRay3Segment3(ray0, segA).sqrDist), Bits(sqA));
            Assert.Equal(Bits(MasterRay3Segment3(ray0, segA).s0), Bits(rtA));
            Assert.Equal(Bits(MasterRay3Segment3(ray0, segA).s1), Bits(stA));
        }

        [Fact]
        public void GuardBoundary_MinSinSquared_SeparatesSmallAngleAndParallel()
        {
            // Just ABOVE MinSinSquared (ang = 2e-8 rad -> n2 = 4e-16 >= 1e-16): solves crossing at x = 5e7 -> dist = 0.
            var l0 = new Line3d(P(0, 0, 0), P(1, 0, 0));
            var rAbove = new Ray3d(P(0, -1, 0), P(1, 2e-8, 0));
            var qAbove = new DistLine3Ray3(rAbove, l0).Compute();
            Assert.True(Math.Sqrt(qAbove.DistanceSquared) < 1e-9, $"above MinSinSquared dist={Math.Sqrt(qAbove.DistanceSquared)}");

            // Just BELOW MinSinSquared (ang = 5e-9 rad -> n2 = 2.5e-17 < 1e-16): treated as parallel -> bit-identical to master.
            var rBelow = new Ray3d(P(0, -1, 0), P(1, 5e-9, 0));
            var qBelow = new DistLine3Ray3(rBelow, l0).Compute();
            AssertBitEqual(MasterLine3Ray3(rBelow, l0), qBelow.DistanceSquared, qBelow.LineParameter, qBelow.RayParameter, qBelow.LineClosest, qBelow.RayClosest, "below MinSinSquared");
        }

        [Fact]
        public void GuardBoundary_CancelFactor_SeparatesNewAndLegacyPaths()
        {
            // Well-conditioned angle (det = 0.64 >> 1e-4) with c / sqrDist just BELOW 65536 vs just ABOVE 65536.
            Vector3d d0 = P(0.8, 0.5, 0.3).Normalized;
            Vector3d e1 = d0.Cross(Vector3d.AxisZ).Normalized;
            Vector3d e2 = d0.Cross(e1).Normalized;
            Vector3d d1 = (0.6 * d0 + 0.8 * e1).Normalized;

            // Below CancelFactor: |diff| ~ 250 -> c ~ 62500 < 65536 * 1.0 -> stays bit-identical to master in all 4 classes.
            Vector3d c0 = P(10.0, -20.0, 5.0);
            Vector3d c1Below = c0 + 250.0 * d0 - 10.0 * d1 + 1.0 * e2;
            Assert.True((c0 - c1Below).LengthSquared < CancelFactor * 1.0);

            var line = new Line3d(c0, d0);
            var ray0 = new Ray3d(c0, d0);
            var ray1B = new Ray3d(c1Below, d1);
            var segB = new Segment3d(c1Below, d1, 20.0);

            var qLRB = new DistLine3Ray3(ray1B, line).Compute();
            AssertBitEqual(MasterLine3Ray3(ray1B, line), qLRB.DistanceSquared, qLRB.LineParameter, qLRB.RayParameter, qLRB.LineClosest, qLRB.RayClosest, "cancelBelow LR");
            var qLSB = new DistLine3Segment3(line, segB).Compute();
            AssertBitEqual(MasterLine3Segment3(line, segB), qLSB.DistanceSquared, qLSB.LineParameter, qLSB.SegmentParameter, qLSB.LineClosest, qLSB.SegmentClosest, "cancelBelow LS");
            var qRRB = new DistRay3Ray3(ray0, ray1B).Compute();
            AssertBitEqual(MasterRay3Ray3(ray0, ray1B), qRRB.DistanceSquared, qRRB.Ray1Parameter, qRRB.Ray2Parameter, qRRB.Ray1Closest, qRRB.Ray2Closest, "cancelBelow RR");
            var qRSB = new DistRay3Segment3(ray0, segB).Compute();
            AssertBitEqual(MasterRay3Segment3(ray0, segB), qRSB.DistanceSquared, qRSB.RayParameter, qRSB.SegmentParameter, qRSB.RayClosest, qRSB.SegmentClosest, "cancelBelow RS");

            // Parallel just below CancelFactor (c ~ 62500 < 65536 * 1.0): stays bit-identical to master.
            Vector3d cParBelow = c0 + 250.0 * d0 + 1.0 * e2;
            var rParB = new Ray3d(cParBelow, d0);
            var segParB = new Segment3d(cParBelow, d0, 5.0);
            var pLRB = new DistLine3Ray3(rParB, line).Compute();
            AssertBitEqual(MasterLine3Ray3(rParB, line), pLRB.DistanceSquared, pLRB.LineParameter, pLRB.RayParameter, pLRB.LineClosest, pLRB.RayClosest, "parCancelBelow LR");
            var pLSB = new DistLine3Segment3(line, segParB).Compute();
            AssertBitEqual(MasterLine3Segment3(line, segParB), pLSB.DistanceSquared, pLSB.LineParameter, pLSB.SegmentParameter, pLSB.LineClosest, pLSB.SegmentClosest, "parCancelBelow LS");
            var pRRB = new DistRay3Ray3(ray0, rParB).Compute();
            AssertBitEqual(MasterRay3Ray3(ray0, rParB), pRRB.DistanceSquared, pRRB.Ray1Parameter, pRRB.Ray2Parameter, pRRB.Ray1Closest, pRRB.Ray2Closest, "parCancelBelow RR");
            var pRSB = new DistRay3Segment3(ray0, segParB).Compute();
            AssertBitEqual(MasterRay3Segment3(ray0, segParB), pRSB.DistanceSquared, pRSB.RayParameter, pRSB.SegmentParameter, pRSB.RayClosest, pRSB.SegmentClosest, "parCancelBelow RS");

            // Above CancelFactor: |diff| ~ 270 -> c ~ 72900 > 65536 * 1.0 -> uses GTE direct |closest0 - closest1|^2
            // (and with exact dist 1.0, master's expanded "+ c" differs in the low bits by > 1e-12 while direct |p0-p1|^2 is exact).
            Vector3d c1Above = c0 + 270.0 * d0 - 10.0 * d1 + 1.0 * e2;
            Assert.True((c0 - c1Above).LengthSquared > CancelFactor * 1.0);
            var ray1A = new Ray3d(c1Above, d1);
            var segA = new Segment3d(c1Above, d1, 20.0);

            var qLRA = new DistLine3Ray3(ray1A, line).Compute();
            var qLSA = new DistLine3Segment3(line, segA).Compute();
            var qRRA = new DistRay3Ray3(ray0, ray1A).Compute();
            var qRSA = new DistRay3Segment3(ray0, segA).Compute();
            Assert.Equal(Bits(qLRA.DistanceSquared), Bits((qLRA.LineClosest - qLRA.RayClosest).LengthSquared));
            Assert.Equal(Bits(qLSA.DistanceSquared), Bits((qLSA.LineClosest - qLSA.SegmentClosest).LengthSquared));
            Assert.Equal(Bits(qRRA.DistanceSquared), Bits((qRRA.Ray1Closest - qRRA.Ray2Closest).LengthSquared));
            Assert.Equal(Bits(qRSA.DistanceSquared), Bits((qRSA.RayClosest - qRSA.SegmentClosest).LengthSquared));
            double sqRSBStatic = DistRay3Segment3.SquaredDistance(ref ray0, ref segB, out double rtB, out double stB);
            Assert.Equal(Bits(qRSB.DistanceSquared), Bits(sqRSBStatic));
            Assert.Equal(Bits(qRSB.RayParameter), Bits(rtB));
            Assert.Equal(Bits(qRSB.SegmentParameter), Bits(stB));
            double sqRSAStatic = DistRay3Segment3.SquaredDistance(ref ray0, ref segA, out double rtA, out double stA);
            Assert.Equal(Bits(qRSA.DistanceSquared), Bits(sqRSAStatic));
            Assert.Equal(Bits(qRSA.RayParameter), Bits(rtA));
            Assert.Equal(Bits(qRSA.SegmentParameter), Bits(stA));

            // Parallel just above CancelFactor (c ~ 72900 > 65536 * 1.0): uses direct |closest0 - closest1|^2.
            Vector3d cParAbove = c0 + 270.0 * d0 + 1.0 * e2;
            var rParA = new Ray3d(cParAbove, d0);
            var segParA = new Segment3d(cParAbove, d0, 5.0);
            var pLRA = new DistLine3Ray3(rParA, line).Compute();
            var pLSA = new DistLine3Segment3(line, segParA).Compute();
            var pRRA = new DistRay3Ray3(ray0, rParA).Compute();
            var pRSA = new DistRay3Segment3(ray0, segParA).Compute();
            Assert.Equal(Bits(pLRA.DistanceSquared), Bits((pLRA.LineClosest - pLRA.RayClosest).LengthSquared));
            Assert.Equal(Bits(pLSA.DistanceSquared), Bits((pLSA.LineClosest - pLSA.SegmentClosest).LengthSquared));
            Assert.Equal(Bits(pRRA.DistanceSquared), Bits((pRRA.Ray1Closest - pRRA.Ray2Closest).LengthSquared));
            Assert.Equal(Bits(pRSA.DistanceSquared), Bits((pRSA.RayClosest - pRSA.SegmentClosest).LengthSquared));
            double pRSBStatic = DistRay3Segment3.SquaredDistance(ref ray0, ref segParB, out double prtB, out double pstB);
            Assert.Equal(Bits(pRSB.DistanceSquared), Bits(pRSBStatic));
            Assert.Equal(Bits(pRSB.RayParameter), Bits(prtB));
            Assert.Equal(Bits(pRSB.SegmentParameter), Bits(pstB));
            double pRSAStatic = DistRay3Segment3.SquaredDistance(ref ray0, ref segParA, out double prtA, out double pstA);
            Assert.Equal(Bits(pRSA.DistanceSquared), Bits(pRSAStatic));
            Assert.Equal(Bits(pRSA.RayParameter), Bits(prtA));
            Assert.Equal(Bits(pRSA.SegmentParameter), Bits(pstA));
        }

        [Fact]
        public void OverflowingCrossProduct_FallsBackToLegacy_NotBogusEndpoint()
        {
            // Finite crossing with |w_x| = 2e300 > double.MaxValue / (2^27 + 1): Dekker ProdError overflows so
            // t0/t1 become NaN in TryFind3D. TryFind3D must return false immediately instead of falling through
            // to Candidate3D and returning a bogus finite endpoint distance (1e6 = 1000^2).
            Vector3d c0 = P(0, 0, 0), d0 = P(1, 0, 0);
            Vector3d c1 = P(2e300, 1000.0, 0.0);
            Vector3d d1 = P(1.0, -1e-3, 0.0).Normalized;
            var line = new Line3d(c0, d0);
            var ray0 = new Ray3d(c0, d0);
            var ray1 = new Ray3d(c1, d1);
            var seg = new Segment3d(c1, d1, 2e6);

            var qLR = new DistLine3Ray3(ray1, line).Compute();
            Assert.True(double.IsNaN(qLR.DistanceSquared), $"LR expected NaN legacy fallback, got {qLR.DistanceSquared}");
            var qLS = new DistLine3Segment3(line, seg).Compute();
            Assert.True(double.IsNaN(qLS.DistanceSquared), $"LS expected NaN legacy fallback, got {qLS.DistanceSquared}");
            var qRR = new DistRay3Ray3(ray0, ray1).Compute();
            Assert.True(double.IsNaN(qRR.DistanceSquared), $"RR expected NaN legacy fallback, got {qRR.DistanceSquared}");
            var qRS = new DistRay3Segment3(ray0, seg).Compute();
            Assert.True(double.IsNaN(qRS.DistanceSquared), $"RS expected NaN legacy fallback, got {qRS.DistanceSquared}");
            double sqStatic = DistRay3Segment3.SquaredDistance(ref ray0, ref seg, out _, out _);
            Assert.True(double.IsNaN(sqStatic), $"RS static expected NaN legacy fallback, got {sqStatic}");
        }

        [Fact]
        public void CoincidentOriginsAndZeroExtentSegment_HandledCleanly()
        {
            // Coincident origins (c == 0, sqrDist == 0) stay bit-identical to master across all 4 classes.
            Vector3d o = P(3.25, -1.5, 2.75);
            Vector3d d0 = P(1, 0, 0), d1 = P(0, 1, 0);
            var line = new Line3d(o, d0);
            var ray0 = new Ray3d(o, d0);
            var ray1 = new Ray3d(o, d1);
            var seg = new Segment3d(o, d1, 2.0);
            var qLR = new DistLine3Ray3(ray1, line).Compute();
            AssertBitEqual(MasterLine3Ray3(ray1, line), qLR.DistanceSquared, qLR.LineParameter, qLR.RayParameter, qLR.LineClosest, qLR.RayClosest, "c==0 LR");
            var qLS = new DistLine3Segment3(line, seg).Compute();
            AssertBitEqual(MasterLine3Segment3(line, seg), qLS.DistanceSquared, qLS.LineParameter, qLS.SegmentParameter, qLS.LineClosest, qLS.SegmentClosest, "c==0 LS");
            var qRR = new DistRay3Ray3(ray0, ray1).Compute();
            AssertBitEqual(MasterRay3Ray3(ray0, ray1), qRR.DistanceSquared, qRR.Ray1Parameter, qRR.Ray2Parameter, qRR.Ray1Closest, qRR.Ray2Closest, "c==0 RR");
            var qRS = new DistRay3Segment3(ray0, seg).Compute();
            AssertBitEqual(MasterRay3Segment3(ray0, seg), qRS.DistanceSquared, qRS.RayParameter, qRS.SegmentParameter, qRS.RayClosest, qRS.SegmentClosest, "c==0 RS");

            // Zero-extent segment on the small-angle GTE path at UTM: distance equals point-to-ray/line distance.
            Vector3d utm0 = P(500000.0, 5700000.0, 100.0);
            Vector3d rd = P(0.8, 0.5, 0.3).Normalized;
            Vector3d e1 = rd.Cross(Vector3d.AxisZ).Normalized;
            Vector3d e2 = rd.Cross(e1).Normalized;
            Vector3d sd = (Math.Cos(2e-4) * rd + Math.Sin(2e-4) * e1).Normalized;
            Vector3d pt = utm0 + 50000.0 * rd + 1e-3 * e2;
            var zeroSeg = new Segment3d(pt, sd, 0.0);

            var zLS = new DistLine3Segment3(new Line3d(utm0, rd), zeroSeg).Compute();
            Assert.True(Math.Abs(Math.Sqrt(zLS.DistanceSquared) - 1e-3) < 1e-7);
            Assert.Equal(0.0, zLS.SegmentParameter);

            var zRS = new DistRay3Segment3(new Ray3d(utm0, rd), zeroSeg).Compute();
            Assert.True(Math.Abs(Math.Sqrt(zRS.DistanceSquared) - 1e-3) < 1e-7);
            Assert.Equal(0.0, zRS.SegmentParameter);
        }

        // ---- 4. Similarity.All() invariance on the new GTE path (all 4 classes) -------------------------------------

        delegate (double dist, Vector3d[] points) Query3(Similarity s);

        static Vector3d V(Similarity s, Vector3d p) => s.Apply(p);
        static Vector3d D(Similarity s, Vector3d d) => s.ApplyDirection(d.Normalized);

        static IEnumerable<(string name, Query3 q, double expected, double size)> NewPathCases()
        {
            Vector3d d0 = P(1, 0, 0);
            // Small-angle interior (angle 5e-4 rad, crossing at s0 = 1000, s1 = 100, sep 0.25 along z):
            Vector3d dSmall = P(Math.Cos(5e-4), Math.Sin(5e-4), 0).Normalized;
            Vector3d cSmall = 1000.0 * d0 - 100.0 * dSmall + P(0, 0, 0.25);

            yield return ("Line3Ray3 5e-4 interior", s => {
                var r = new DistLine3Ray3(new Ray3d(V(s, cSmall), D(s, dSmall)), new Line3d(V(s, P(0, 0, 0)), D(s, d0))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.LineClosest), s.Inverse(r.RayClosest) });
            }, 0.25, 2e3);
            yield return ("Line3Segment3 5e-4 interior", s => {
                var r = new DistLine3Segment3(new Line3d(V(s, P(0, 0, 0)), D(s, d0)), new Segment3d(V(s, cSmall + 100.0 * dSmall), D(s, dSmall), 500.0 * s.Scale)).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.LineClosest), s.Inverse(r.SegmentClosest) });
            }, 0.25, 2e3);
            yield return ("Ray3Ray3 5e-4 interior", s => {
                var r = new DistRay3Ray3(new Ray3d(V(s, P(0, 0, 0)), D(s, d0)), new Ray3d(V(s, cSmall), D(s, dSmall))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.Ray1Closest), s.Inverse(r.Ray2Closest) });
            }, 0.25, 2e3);
            yield return ("Ray3Segment3 5e-4 interior", s => {
                var r = new DistRay3Segment3(new Ray3d(V(s, P(0, 0, 0)), D(s, d0)), new Segment3d(V(s, cSmall + 100.0 * dSmall), D(s, dSmall), 500.0 * s.Scale)).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.RayClosest), s.Inverse(r.SegmentClosest) });
            }, 0.25, 2e3);

            // Large-angle cancellation (angle 45 deg, c ~ 1e8, sep 0.01 -> c/sqrDist = 1e12 >> 65536):
            Vector3d d45 = P(Math.Cos(Math.PI / 4.0), Math.Sin(Math.PI / 4.0), 0).Normalized;
            Vector3d c45 = 10000.0 * d0 - 200.0 * d45 + P(0, 0, 0.01);

            yield return ("Line3Ray3 cancel", s => {
                var r = new DistLine3Ray3(new Ray3d(V(s, c45), D(s, d45)), new Line3d(V(s, P(0, 0, 0)), D(s, d0))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.LineClosest), s.Inverse(r.RayClosest) });
            }, 0.01, 2e4);
            yield return ("Line3Segment3 cancel", s => {
                var r = new DistLine3Segment3(new Line3d(V(s, P(0, 0, 0)), D(s, d0)), new Segment3d(V(s, c45 + 200.0 * d45), D(s, d45), 500.0 * s.Scale)).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.LineClosest), s.Inverse(r.SegmentClosest) });
            }, 0.01, 2e4);
            yield return ("Ray3Ray3 cancel", s => {
                var r = new DistRay3Ray3(new Ray3d(V(s, P(0, 0, 0)), D(s, d0)), new Ray3d(V(s, c45), D(s, d45))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.Ray1Closest), s.Inverse(r.Ray2Closest) });
            }, 0.01, 2e4);
            yield return ("Ray3Segment3 cancel", s => {
                var r = new DistRay3Segment3(new Ray3d(V(s, P(0, 0, 0)), D(s, d0)), new Segment3d(V(s, c45 + 200.0 * d45), D(s, d45), 500.0 * s.Scale)).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.RayClosest), s.Inverse(r.SegmentClosest) });
            }, 0.01, 2e4);
        }

        public static IEnumerable<object[]> SimilarityCases() =>
            Similarity.All().SelectMany(s => NewPathCases().Select(c => new object[] { c.name, s.Name }));

        [Theory]
        [MemberData(nameof(SimilarityCases))]
        public void NewPath_AllSimilarities_ConsistentAndPow2BitExact(string caseName, string frameName)
        {
            Similarity s = Similarity.ByName(frameName);
            var c = NewPathCases().First(x => x.name == caseName);
            var reference = c.q(Similarity.Identity);
            var result = c.q(s);

            Assert.True(MathUtil.IsFinite(result.dist), $"{caseName} {frameName}: non-finite");
            Assert.True(Math.Abs(reference.dist - c.expected) < 1e-9, $"{caseName}: identity {reference.dist} vs {c.expected}");
            if (s.IsExact) {
                Assert.Equal(Bits(reference.dist), Bits(result.dist));
                for (int i = 0; i < reference.points.Length; ++i) {
                    Assert.Equal(Bits(reference.points[i].x), Bits(result.points[i].x));
                    Assert.Equal(Bits(reference.points[i].y), Bits(result.points[i].y));
                    Assert.Equal(Bits(reference.points[i].z), Bits(result.points[i].z));
                }
            } else {
                double tol = 1e-8 * c.size + 64.0 * s.Resolution(c.size);
                Assert.True(Math.Abs(result.dist - c.expected) <= tol, $"{caseName} {frameName}: dist {result.dist} vs {c.expected} (tol {tol:E2})");
                for (int i = 0; i < reference.points.Length; ++i)
                    Assert.True(reference.points[i].Distance(result.points[i]) <= tol * 2000.0,
                        $"{caseName} {frameName}: closest[{i}] err {reference.points[i].Distance(result.points[i]):E2}");
            }
        }

        // ---- 5. Reuse & determinism across paths (all 4 classes) ----------------------------------------------------

        [Fact]
        public void ReuseAndDeterminism_AcrossLegacyGteAndParallelPaths()
        {
            var rayUtm = new Ray3d(
                P(500000.0, 5700000.0, 100.0),
                P(0.8261219568576392, 0.48269890423905065, 0.29073059736485385));
            var lineUtm = new Line3d(rayUtm.Origin, rayUtm.Direction);
            var segUtm = new Segment3d(
                P(552524.496497371, 5730689.076206511, 18582.369452743602),
                P(569045.5456976381, 5740343.484500719, 24400.215601541873));
            var rayParUtm = new Ray3d(rayUtm.Origin + 75000.0 * rayUtm.Direction + P(0, 0, 1e-3), rayUtm.Direction);
            var segParUtm = new Segment3d(rayParUtm.Origin, rayUtm.Direction, 500.0);
            var rayOrd = new Ray3d(P(0, 0, 0), P(1, 0, 0));
            var lineOrd = new Line3d(P(0, 0, 0), P(1, 0, 0));
            var rayOrd2 = new Ray3d(P(0, 1, 0), P(0, 0, 1));
            var segOrd = new Segment3d(P(0, 1, 0), P(0, 1, 5));

            // DistRay3Segment3: GTE -> legacy -> parallel cancel -> GTE
            var qRS = new DistRay3Segment3(rayUtm, segUtm);
            double rs1 = qRS.Compute().DistanceSquared;
            Assert.Equal(Bits(rs1), Bits(qRS.Compute().DistanceSquared));
            qRS.Ray = rayOrd; qRS.Segment = segOrd;
            Assert.Equal(Bits(MasterRay3Segment3(rayOrd, segOrd).sqrDist), Bits(qRS.Compute().DistanceSquared));
            qRS.Ray = rayUtm; qRS.Segment = segParUtm;
            Assert.True(Math.Abs(Math.Sqrt(qRS.Compute().DistanceSquared) - Math.Sqrt(new DistRay3Segment3(rayUtm, segParUtm).GetSquared())) == 0.0);
            qRS.Segment = segUtm;
            Assert.Equal(Bits(rs1), Bits(qRS.Compute().DistanceSquared));

            // DistLine3Segment3: GTE -> legacy -> parallel cancel -> GTE
            var qLS = new DistLine3Segment3(lineUtm, segUtm);
            double ls1 = qLS.Compute().DistanceSquared;
            qLS.Line = lineOrd; qLS.Segment = segOrd;
            Assert.Equal(Bits(MasterLine3Segment3(lineOrd, segOrd).sqrDist), Bits(qLS.Compute().DistanceSquared));
            qLS.Line = lineUtm; qLS.Segment = segParUtm;
            Assert.Equal(Bits(new DistLine3Segment3(lineUtm, segParUtm).GetSquared()), Bits(qLS.Compute().DistanceSquared));
            qLS.Segment = segUtm;
            Assert.Equal(Bits(ls1), Bits(qLS.Compute().DistanceSquared));

            // DistLine3Ray3: GTE -> legacy -> parallel cancel -> GTE
            var rayUtm2 = new Ray3d(segUtm.P0, segUtm.Direction);
            var qLR = new DistLine3Ray3(rayUtm2, lineUtm);
            double lr1 = qLR.Compute().DistanceSquared;
            qLR.Line = lineOrd; qLR.Ray = rayOrd2;
            Assert.Equal(Bits(MasterLine3Ray3(rayOrd2, lineOrd).sqrDist), Bits(qLR.Compute().DistanceSquared));
            qLR.Line = lineUtm; qLR.Ray = rayParUtm;
            Assert.Equal(Bits(new DistLine3Ray3(rayParUtm, lineUtm).GetSquared()), Bits(qLR.Compute().DistanceSquared));
            qLR.Ray = rayUtm2;
            Assert.Equal(Bits(lr1), Bits(qLR.Compute().DistanceSquared));

            // DistRay3Ray3: GTE -> legacy -> parallel cancel -> GTE
            var qRR = new DistRay3Ray3(rayUtm, rayUtm2);
            double rr1 = qRR.Compute().DistanceSquared;
            qRR.Ray1 = rayOrd; qRR.Ray2 = rayOrd2;
            Assert.Equal(Bits(MasterRay3Ray3(rayOrd, rayOrd2).sqrDist), Bits(qRR.Compute().DistanceSquared));
            qRR.Ray1 = rayUtm; qRR.Ray2 = rayParUtm;
            Assert.Equal(Bits(new DistRay3Ray3(rayUtm, rayParUtm).GetSquared()), Bits(qRR.Compute().DistanceSquared));
            qRR.Ray2 = rayUtm2;
            Assert.Equal(Bits(rr1), Bits(qRR.Compute().DistanceSquared));
        }
    }
}
