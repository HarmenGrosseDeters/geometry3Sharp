#if NET8_0_OR_GREATER
using System;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class SystemNumericsInteropTests
    {
        static void AssertBitEqual(float expected, float actual)
        {
            Assert.Equal(BitConverter.SingleToInt32Bits(expected), BitConverter.SingleToInt32Bits(actual));
        }

        static void AssertBitEqual(double expected, double actual)
        {
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected), BitConverter.DoubleToInt64Bits(actual));
        }

        static void AssertNear(Vector3 expected, Vector3 actual, float tol)
        {
            Assert.True(
                MathF.Abs(expected.X - actual.X) <= tol &&
                MathF.Abs(expected.Y - actual.Y) <= tol &&
                MathF.Abs(expected.Z - actual.Z) <= tol,
                $"Expected {expected}, got {actual} (tol={tol})");
        }

        // Matrix4x4.Invert leaves M44 = 1 only up to float rounding: an inverted rigid transform (eg a view matrix to a camera frame) is
        // still a frame, and maps points back.
        [Fact]
        public void InvertedRigidTransforms_AreFrames()
        {
            var r = new Random(1);
            Func<float> f = () => (float)(2 * r.NextDouble() - 1);
            int rounded = 0;
            for (int i = 0; i < 200; ++i)
            {
                var m = System.Numerics.Matrix4x4.CreateFromQuaternion(
                            System.Numerics.Quaternion.Normalize(new System.Numerics.Quaternion(f(), f(), f(), f())))
                      * System.Numerics.Matrix4x4.CreateTranslation(f(), f(), f());
                Assert.True(System.Numerics.Matrix4x4.Invert(m, out System.Numerics.Matrix4x4 inverse));
                if (inverse.M44 != 1f) ++rounded;
                var p = new Vector3f(f(), f(), f());
                Vector3f there = System.Numerics.Vector3.Transform(p.ToNumerics(), m).ToG3();
                Assert.True((inverse.ToFrame3f().FromFrameP(there) - p).Length < 1e-5f);
                Assert.True((inverse.ToFrame3d().FromFrameP((Vector3d)there) - (Vector3d)p).Length < 1e-5);
            }
            Assert.True(rounded > 0, "no inverse is rounded: the case tests nothing");

            var offHigh = System.Numerics.Matrix4x4.Identity;
            offHigh.M44 = 1.0001f;
            Assert.Throws<ArgumentException>(() => offHigh.ToFrame3f());
            Assert.Throws<ArgumentException>(() => offHigh.ToFrame3d());

            var offLow = System.Numerics.Matrix4x4.Identity;
            offLow.M44 = 0.9999f;
            Assert.Throws<ArgumentException>(() => offLow.ToFrame3f());
            Assert.Throws<ArgumentException>(() => offLow.ToFrame3d());
        }

        [Fact]
        public void FloatVectors_RoundTrip_BitIdentical()
        {
            Vector2f v2 = new Vector2f(-1.25f, 3.5f);
            Vector2 n2 = v2.ToNumerics();
            AssertBitEqual(v2.x, n2.X);
            AssertBitEqual(v2.y, n2.Y);
            Vector2f v2Back = n2.ToG3();
            AssertBitEqual(v2.x, v2Back.x);
            AssertBitEqual(v2.y, v2Back.y);

            Vector3f v3 = new Vector3f(0.5f, -7.125f, 1024.25f);
            Vector3 n3 = v3.ToNumerics();
            AssertBitEqual(v3.x, n3.X);
            AssertBitEqual(v3.y, n3.Y);
            AssertBitEqual(v3.z, n3.Z);
            Vector3f v3Back = n3.ToG3();
            AssertBitEqual(v3.x, v3Back.x);
            AssertBitEqual(v3.y, v3Back.y);
            AssertBitEqual(v3.z, v3Back.z);

            Vector4f v4 = new Vector4f(-0.0f, 1e-30f, 2.5e12f, -42.75f);
            Vector4 n4 = v4.ToNumerics();
            AssertBitEqual(v4.x, n4.X);
            AssertBitEqual(v4.y, n4.Y);
            AssertBitEqual(v4.z, n4.Z);
            AssertBitEqual(v4.w, n4.W);
            Vector4f v4Back = n4.ToG3();
            AssertBitEqual(v4.x, v4Back.x);
            AssertBitEqual(v4.y, v4Back.y);
            AssertBitEqual(v4.z, v4Back.z);
            AssertBitEqual(v4.w, v4Back.w);
        }

        [Fact]
        public void DoubleVectors_RoundTrip_And_UtmOriginOffset_PreservesPrecision()
        {
            Vector2d d2 = new Vector2d(1.5, -2.25);
            Assert.Equal(d2, d2.ToNumerics().ToG3Double());

            Vector3d d3 = new Vector3d(-3.75, 4.125, 0.0625);
            Assert.Equal(d3, d3.ToNumerics().ToG3Double());

            Vector4d d4 = new Vector4d(1.0, -2.0, 3.5, -4.25);
            Assert.Equal(d4, d4.ToNumerics().ToG3Double());

            // At 1e8, float32 ULP is 8.0, so direct narrowing loses metres of precision.
            Vector2d offset2 = new Vector2d(1e8, 2e8);
            Vector2d world2 = new Vector2d(1e8 + 0.125, 2e8 - 0.375);
            Vector2d direct2 = world2.ToNumerics().ToG3Double();
            Vector2d shifted2 = world2.ToNumerics(offset2).ToG3Double(offset2);
            Assert.True(world2.Distance(direct2) > 0.1);
            AssertBitEqual(world2.x, shifted2.x);
            AssertBitEqual(world2.y, shifted2.y);

            Vector3d offset3 = new Vector3d(1e8, 2e8, 500.0);
            Vector3d world3 = new Vector3d(1e8 + 0.125, 2e8 - 0.375, 500.0 + 1.625);
            Vector3d direct3 = world3.ToNumerics().ToG3Double();
            Vector3d shifted3 = world3.ToNumerics(offset3).ToG3Double(offset3);
            Assert.True(world3.Distance(direct3) > 0.1);
            AssertBitEqual(world3.x, shifted3.x);
            AssertBitEqual(world3.y, shifted3.y);
            AssertBitEqual(world3.z, shifted3.z);

            // Non-dyadic coordinates still preserve sub-micrometre accuracy when shifted.
            Vector3d nonDyadicWorld = new Vector3d(1e8 + 0.123456, 2e8 + 0.654321, 500.333333);
            Vector3d nonDyadicBack = nonDyadicWorld.ToNumerics(offset3).ToG3Double(offset3);
            Assert.True(nonDyadicWorld.Distance(nonDyadicBack) < 1e-6);
        }

        [Fact]
        public void NonFiniteValues_Propagate_ThroughPureConversions()
        {
            float nanF = float.NaN;
            float infF = float.PositiveInfinity;
            float ninfF = float.NegativeInfinity;

            Vector2f nv2 = new Vector2f(nanF, infF).ToNumerics().ToG3();
            Assert.True(float.IsNaN(nv2.x) && float.IsPositiveInfinity(nv2.y));

            Vector3f nv3 = new Vector3f(nanF, infF, ninfF).ToNumerics().ToG3();
            Assert.True(float.IsNaN(nv3.x) && float.IsPositiveInfinity(nv3.y) && float.IsNegativeInfinity(nv3.z));

            Vector4f nv4 = new Vector4f(nanF, infF, ninfF, 1f).ToNumerics().ToG3();
            Assert.True(float.IsNaN(nv4.x) && float.IsPositiveInfinity(nv4.y) && float.IsNegativeInfinity(nv4.z));
            AssertBitEqual(1f, nv4.w);

            Vector2d nd2 = new Vector2d(double.NaN, double.NegativeInfinity).ToNumerics().ToG3Double();
            Assert.True(double.IsNaN(nd2.x) && double.IsNegativeInfinity(nd2.y));

            Vector3d nd3 = new Vector3d(double.NaN, double.PositiveInfinity, double.NegativeInfinity).ToNumerics().ToG3Double();
            Assert.True(double.IsNaN(nd3.x) && double.IsPositiveInfinity(nd3.y) && double.IsNegativeInfinity(nd3.z));

            Vector4d nd4 = new Vector4d(double.NaN, double.PositiveInfinity, double.NegativeInfinity, 1.0).ToNumerics().ToG3Double();
            Assert.True(double.IsNaN(nd4.x) && double.IsPositiveInfinity(nd4.y) && double.IsNegativeInfinity(nd4.z));
            AssertBitEqual(1.0, nd4.w);

            // Narrowing overflow of ±1e308 to ±Infinity in float32
            Vector2 ov2 = new Vector2d(1e308, -1e308).ToNumerics();
            Assert.True(float.IsPositiveInfinity(ov2.X) && float.IsNegativeInfinity(ov2.Y));
            Vector3 ov3 = new Vector3d(1e308, -1e308, 1e308).ToNumerics();
            Assert.True(float.IsPositiveInfinity(ov3.X) && float.IsNegativeInfinity(ov3.Y) && float.IsPositiveInfinity(ov3.Z));
            Vector4 ov4 = new Vector4d(1e308, -1e308, 1e308, -1e308).ToNumerics();
            Assert.True(float.IsPositiveInfinity(ov4.X) && float.IsNegativeInfinity(ov4.Y) && float.IsPositiveInfinity(ov4.Z) && float.IsNegativeInfinity(ov4.W));

            // Non-finite originOffset propagation
            Vector2 ovOff2 = new Vector2d(10.0, 20.0).ToNumerics(new Vector2d(double.NaN, double.NegativeInfinity));
            Assert.True(float.IsNaN(ovOff2.X) && float.IsPositiveInfinity(ovOff2.Y));
            Vector3 ovOff3 = new Vector3d(10.0, 20.0, 30.0).ToNumerics(new Vector3d(double.PositiveInfinity, double.NaN, 0.0));
            Assert.True(float.IsNegativeInfinity(ovOff3.X) && float.IsNaN(ovOff3.Y));
            AssertBitEqual(30.0f, ovOff3.Z);

            Vector2d gOff2 = new Vector2(1f, 2f).ToG3Double(new Vector2d(double.NaN, double.PositiveInfinity));
            Assert.True(double.IsNaN(gOff2.x) && double.IsPositiveInfinity(gOff2.y));
            Vector3d gOff3 = new Vector3(1f, 2f, 3f).ToG3Double(new Vector3d(0.0, double.NegativeInfinity, double.NaN));
            AssertBitEqual(1.0, gOff3.x);
            Assert.True(double.IsNegativeInfinity(gOff3.y) && double.IsNaN(gOff3.z));

            Quaternionf nqf = new Quaternionf(nanF, infF, ninfF, 1f).ToNumerics().ToG3();
            Assert.True(float.IsNaN(nqf.x) && float.IsPositiveInfinity(nqf.y) && float.IsNegativeInfinity(nqf.z));
            AssertBitEqual(1f, nqf.w);

            Quaterniond nqd = new Quaterniond(double.NaN, double.PositiveInfinity, 0, 1).ToNumerics().ToG3Double();
            Assert.True(double.IsNaN(nqd.x) && double.IsPositiveInfinity(nqd.y));

            Plane3f npf = new Plane3f(new Vector3f(0, 1, 0), nanF).ToNumerics().ToG3();
            Assert.True(float.IsNaN(npf.Constant));

            Plane3d npd = new Plane3d(new Vector3d(0, 1, 0), double.PositiveInfinity).ToNumerics().ToG3Double();
            Assert.True(float.IsNegativeInfinity(npd.ToNumerics().D));
            Assert.True(double.IsPositiveInfinity(npd.Constant));

            Plane npdOff = new Plane3d(new Vector3d(0, 1, 0), 5.0).ToNumerics(new Vector3d(0, double.NaN, 0));
            Assert.True(float.IsNaN(npdOff.D));
            Plane3d gpdOff = new Plane(Vector3.UnitY, -5f).ToG3Double(new Vector3d(0, double.PositiveInfinity, 0));
            Assert.True(double.IsPositiveInfinity(gpdOff.Constant));

            Matrix3f nm3f = new Matrix3f(nanF, 0, 0, 0, infF, 0, 0, 0, ninfF).ToMatrix4x4().ToMatrix3f();
            Assert.True(float.IsNaN(nm3f.Row0.x) && float.IsPositiveInfinity(nm3f.Row1.y) && float.IsNegativeInfinity(nm3f.Row2.z));

            Matrix3d nm3d = new Matrix3d(double.NaN, 0, 0, 0, double.PositiveInfinity, 0, 0, 0, 1).ToMatrix4x4().ToMatrix3d();
            Assert.True(double.IsNaN(nm3d.Row0.x) && double.IsPositiveInfinity(nm3d.Row1.y));

            Frame3f nf3f = new Frame3f(new Vector3f(nanF, 0f, infF), Quaternionf.Identity);
            Matrix4x4 nm4f = nf3f.ToMatrix4x4();
            Assert.True(float.IsNaN(nm4f.M41) && float.IsPositiveInfinity(nm4f.M43));

            Frame3d nf3d = new Frame3d(new Vector3d(double.NaN, 0.0, double.NegativeInfinity), Quaterniond.Identity);
            Matrix4x4 nm4d = nf3d.ToMatrix4x4();
            Assert.True(float.IsNaN(nm4d.M41) && float.IsNegativeInfinity(nm4d.M43));

            Matrix4x4 nm4dOff = new Frame3d(new Vector3d(1, 2, 3), Quaterniond.Identity).ToMatrix4x4(new Vector3d(double.NaN, 0, 0));
            Assert.True(float.IsNaN(nm4dOff.M41));
            Frame3d fOffInf = Matrix4x4.Identity.ToFrame3d(new Vector3d(double.PositiveInfinity, 0, 0));
            Assert.True(double.IsPositiveInfinity(fOffInf.Origin.x));
        }

        [Fact]
        public void Quaternions_ComponentMapping_And_RotationEquivalence()
        {
            Quaternionf q1 = new Quaternionf(1f, 2f, -3f, 4f).Normalized;
            Quaternionf q2 = new Quaternionf(-2f, 1.5f, 0.5f, 3f).Normalized;
            Quaternion nq1 = q1.ToNumerics();
            Quaternion nq2 = q2.ToNumerics();

            AssertBitEqual(q1.x, nq1.X);
            AssertBitEqual(q1.y, nq1.Y);
            AssertBitEqual(q1.z, nq1.Z);
            AssertBitEqual(q1.w, nq1.W);

            Quaternionf q1Back = nq1.ToG3();
            AssertBitEqual(q1.x, q1Back.x);
            AssertBitEqual(q1.y, q1Back.y);
            AssertBitEqual(q1.z, q1Back.z);
            AssertBitEqual(q1.w, q1Back.w);

            Vector3f[] testVecs = new[]
            {
                new Vector3f(1, 0, 0),
                new Vector3f(0, 1, 0),
                new Vector3f(0, 0, 1),
                new Vector3f(2.5f, -3.75f, 4.25f)
            };

            foreach (Vector3f v in testVecs) {
                Vector3 expected = (q1 * v).ToNumerics();
                Vector3 actual = Vector3.Transform(v.ToNumerics(), nq1);
                AssertNear(expected, actual, 1e-6f);

                Vector3 composedG3 = ((q2 * q1) * v).ToNumerics();
                Vector3 composedNumerics = Vector3.Transform(v.ToNumerics(), nq2 * nq1);
                AssertNear(composedG3, composedNumerics, 2e-6f);
            }

            // Double-precision quaternion conversion & rotation agreement
            Quaterniond qd = new Quaterniond(1.0, -2.0, 3.0, 4.0).Normalized;
            Quaternion nqd = qd.ToNumerics();
            Quaterniond qdBack = nqd.ToG3Double();
            Assert.True(qd.EpsilonEqual(qdBack, 1e-6));
            Vector3d vd = new Vector3d(1.5, -2.5, 3.5);
            Vector3d rotG3 = qd * vd;
            Vector3 rotNum = Vector3.Transform(vd.ToNumerics(), nqd);
            AssertNear(rotG3.ToNumerics(), rotNum, 1e-5f);
        }

        [Fact]
        public void Planes_SignConvention_And_SignedDistanceMatchOnBothSides()
        {
            Vector3f n = new Vector3f(2f, -3f, 6f).Normalized; // exact length 7 -> (2/7, -3/7, 6/7)
            foreach (float constant in new[] { 5.25f, -4.5f, 0.0f }) {
                Plane3f gp = new Plane3f(n, constant);
                Plane np = gp.ToNumerics();

                AssertBitEqual(-gp.Constant, np.D);
                AssertBitEqual(gp.Normal.x, np.Normal.X);
                AssertBitEqual(gp.Normal.y, np.Normal.Y);
                AssertBitEqual(gp.Normal.z, np.Normal.Z);

                Plane3f back = np.ToG3();
                AssertBitEqual(gp.Constant, back.Constant);
                Assert.Equal(gp.Normal, back.Normal);

                Vector3f onPlane = constant * n;
                Vector3f positiveSide = onPlane + 3.5f * n;
                Vector3f negativeSide = onPlane - 2.25f * n;
                Vector3f origin = Vector3f.Zero;

                foreach (Vector3f pt in new[] { onPlane, positiveSide, negativeSide, origin }) {
                    float g3Dist = gp.DistanceTo(pt);
                    float numDist = Plane.DotCoordinate(np, pt.ToNumerics());
                    Assert.True(MathF.Abs(g3Dist - numDist) <= 1e-5f, $"c={constant} pt={pt}: g3={g3Dist} num={numDist}");
                }

                Assert.True(Plane.DotCoordinate(np, positiveSide.ToNumerics()) > 3.0f);
                Assert.True(Plane.DotCoordinate(np, negativeSide.ToNumerics()) < -2.0f);
            }

            // Double-precision Plane3d without origin offset
            Vector3d nd = new Vector3d(1.0, 2.0, 2.0).Normalized; // exact 1/3, 2/3, 2/3
            Plane3d gpdDirect = new Plane3d(nd, 6.5);
            Plane npdDirect = gpdDirect.ToNumerics();
            AssertBitEqual(-6.5f, npdDirect.D);
            Plane3d gpdDirectBack = npdDirect.ToG3Double();
            AssertBitEqual(6.5, gpdDirectBack.Constant);
            Assert.True(gpdDirect.Normal.EpsilonEqual(gpdDirectBack.Normal, 1e-6));
            Vector3d directPos = new Vector3d(3.0, 6.0, 1.5) + 4.0 * nd;
            Vector3d directNeg = new Vector3d(3.0, 6.0, 1.5) - 5.0 * nd;
            Assert.True(Math.Abs(gpdDirect.DistanceTo(directPos) - Plane.DotCoordinate(npdDirect, directPos.ToNumerics())) < 1e-5);
            Assert.True(Math.Abs(gpdDirect.DistanceTo(directNeg) - Plane.DotCoordinate(npdDirect, directNeg.ToNumerics())) < 1e-5);

            // Double-precision Plane3d with UTM origin offset
            Vector3d offset = new Vector3d(1e8, 2e8, 300.0);
            Vector3d pointOnPlaneWorld = offset + new Vector3d(3.0, 6.0, 1.5);
            Plane3d gpd = new Plane3d(nd, pointOnPlaneWorld);
            Plane npdLocal = gpd.ToNumerics(offset);

            Vector3d posWorld = pointOnPlaneWorld + 4.0 * nd;
            Vector3d negWorld = pointOnPlaneWorld - 5.0 * nd;
            Assert.True(Math.Abs(gpd.DistanceTo(posWorld) - Plane.DotCoordinate(npdLocal, posWorld.ToNumerics(offset))) < 1e-5);
            Assert.True(Math.Abs(gpd.DistanceTo(negWorld) - Plane.DotCoordinate(npdLocal, negWorld.ToNumerics(offset))) < 1e-5);

            Plane3d gpdBack = npdLocal.ToG3Double(offset);
            Assert.True(Math.Abs(gpd.DistanceTo(posWorld) - gpdBack.DistanceTo(posWorld)) < 1e-4);

            // Extreme offset where t0 + t1 overflows double.MaxValue (~1.85e308) while Sum4Safe stays finite & exact
            Vector3d nExt = new Vector3d(1.0, 1.0, -1.0) / Math.Sqrt(3.0);
            Vector3d extOffset = new Vector3d(1.6e308, 1.6e308, 1.6e308);
            double exactTerm = nExt.x * 1.6e308;
            Plane3d pExt = new Plane3d(nExt, exactTerm);
            Plane npExt = pExt.ToNumerics(extOffset);
            Assert.True(float.IsFinite(npExt.D));
            AssertBitEqual(0.0f, npExt.D);

            Plane3d pExtBack = new Plane(nExt.ToNumerics(), 0.0f).ToG3Double(extOffset);
            Assert.True(double.IsFinite(pExtBack.Constant));
            AssertBitEqual((double)nExt.ToNumerics().X * 1.6e308, pExtBack.Constant);
        }

        [Fact]
        public void Matrices_RowVsColumnConvention_TransformAndCompositionMatch()
        {
            // Non-symmetric Matrix3f so a missing transpose immediately fails.
            Matrix3f m1 = new Matrix3f(
                1.0f, 2.5f, -0.5f,
                -1.5f, 3.0f, 4.0f,
                0.25f, -2.0f, 1.75f);
            Matrix3f m2 = new Matrix3f(
                0.5f, -1.0f, 2.0f,
                3.0f, 1.25f, -0.75f,
                -2.0f, 0.5f, 1.5f);

            Matrix4x4 n1 = m1.ToMatrix4x4();
            Matrix4x4 n2 = m2.ToMatrix4x4();

            // Round-trip bit-identical for Matrix3f
            Matrix3f m1Back = n1.ToMatrix3f();
            Assert.Equal(m1.Row0, m1Back.Row0);
            Assert.Equal(m1.Row1, m1Back.Row1);
            Assert.Equal(m1.Row2, m1Back.Row2);

            Vector3f v = new Vector3f(1.5f, -2.25f, 3.75f);
            AssertNear((m1 * v).ToNumerics(), Vector3.Transform(v.ToNumerics(), n1), 1e-5f);
            AssertNear((m2 * (m1 * v)).ToNumerics(), Vector3.Transform(v.ToNumerics(), n1 * n2), 1e-5f);

            // Matrix3d -> Matrix4x4 -> Matrix3d
            Matrix3d md = new Matrix3d(
                1.5, -0.25, 2.0,
                0.75, 2.0, -1.5,
                -1.0, 3.25, 0.5);
            Matrix4x4 nd = md.ToMatrix4x4();
            Vector3d vd = new Vector3d(-2.0, 1.5, 4.0);
            AssertNear((md * vd).ToNumerics(), Vector3.Transform(vd.ToNumerics(), nd), 1e-5f);
            Matrix3d mdBack = nd.ToMatrix3d();
            Assert.True(md.EpsilonEqual(mdBack, 1e-6));
        }

        [Fact]
        public void Frames_RowVsColumnConvention_TransformCompositionAndRoundTrip()
        {
            Quaternionf q1 = new Quaternionf(1f, -2f, 3f, 5f).Normalized;
            Quaternionf q2 = new Quaternionf(-3f, 1f, 2f, 4f).Normalized;
            Frame3f f1 = new Frame3f(new Vector3f(10.5f, -4.25f, 7.75f), q1);
            Frame3f f2 = new Frame3f(new Vector3f(-3.0f, 8.5f, 1.25f), q2);

            Matrix4x4 m1 = f1.ToMatrix4x4();
            Matrix4x4 m2 = f2.ToMatrix4x4();

            Vector3f p = new Vector3f(2.0f, -1.5f, 3.25f);
            AssertNear(f1.FromFrameP(p).ToNumerics(), Vector3.Transform(p.ToNumerics(), m1), 1e-5f);
            AssertNear(f1.FromFrameV(p).ToNumerics(), Vector3.TransformNormal(p.ToNumerics(), m1), 1e-5f);

            // Composition: f2.FromFrameP(f1.FromFrameP(p)) == Vector3.Transform(p, f1.ToMatrix4x4() * f2.ToMatrix4x4())
            Vector3 expectedComposed = f2.FromFrameP(f1.FromFrameP(p)).ToNumerics();
            Vector3 actualComposed = Vector3.Transform(p.ToNumerics(), m1 * m2);
            AssertNear(expectedComposed, actualComposed, 1e-4f);

            // Round-trip Frame3f
            Frame3f f1Back = m1.ToFrame3f();
            Assert.True(f1.EpsilonEqual(f1Back, 1e-5f));
            AssertNear(f1.FromFrameP(p).ToNumerics(), f1Back.FromFrameP(p).ToNumerics(), 1e-5f);

            // Frame3d without origin offset
            Quaterniond qd = new Quaterniond(1.0, 2.0, -1.0, 3.0).Normalized;
            Frame3d fdDirect = new Frame3d(new Vector3d(4.5, -2.25, 8.75), qd);
            Matrix4x4 mdDirect = fdDirect.ToMatrix4x4();
            Vector3d localPt = new Vector3d(1.5, -2.0, 3.25);
            AssertNear(fdDirect.FromFrameP(localPt).ToNumerics(), Vector3.Transform(localPt.ToNumerics(), mdDirect), 1e-5f);
            Frame3d fdDirectBack = mdDirect.ToFrame3d();
            AssertBitEqual(fdDirect.Origin.x, fdDirectBack.Origin.x);
            AssertBitEqual(fdDirect.Origin.y, fdDirectBack.Origin.y);
            AssertBitEqual(fdDirect.Origin.z, fdDirectBack.Origin.z);
            Assert.True(fdDirect.FromFrameP(localPt).Distance(fdDirectBack.FromFrameP(localPt)) < 1e-5);

            // 180-degree rotation (trace <= 0 branch in SetFromRotationMatrix)
            Quaternionf q180 = new Quaternionf(1f, 1f, 0f, 0f).Normalized; // 180 deg around (1,1,0)/sqrt(2)
            Frame3f f180 = new Frame3f(new Vector3f(1f, -2f, 3f), q180);
            Frame3f f180Back = f180.ToMatrix4x4().ToFrame3f();
            Frame3d fd180Back = f180.ToMatrix4x4().ToFrame3d();
            AssertNear(f180.FromFrameP(p).ToNumerics(), f180Back.FromFrameP(p).ToNumerics(), 1e-5f);
            Assert.True(((Vector3d)f180.FromFrameP(p)).Distance(fd180Back.FromFrameP((Vector3d)p)) < 1e-5);

            // Frame3d with UTM origin offset
            Vector3d utmOffset = new Vector3d(1e8, 2e8, 500.0);
            Frame3d fd = new Frame3d(new Vector3d(1e8 + 12.5, 2e8 - 7.25, 545.125), qd);
            Matrix4x4 mdLocal = fd.ToMatrix4x4(utmOffset);

            Vector3d worldG3 = fd.FromFrameP(localPt);
            Vector3d worldViaNumerics = Vector3.Transform(localPt.ToNumerics(), mdLocal).ToG3Double(utmOffset);
            Assert.True(worldG3.Distance(worldViaNumerics) < 1e-5);

            Frame3d fdBack = mdLocal.ToFrame3d(utmOffset);
            AssertBitEqual(fd.Origin.x, fdBack.Origin.x);
            AssertBitEqual(fd.Origin.y, fdBack.Origin.y);
            AssertBitEqual(fd.Origin.z, fdBack.Origin.z);
            Assert.True(fd.FromFrameP(localPt).Distance(fdBack.FromFrameP(localPt)) < 1e-5);
        }

        [Fact]
        public void Frames_FromMatrix4x4_HandlesScalingShearAndRejectsInvalidMatrices()
        {
            // Positive non-uniform scale + rotation + translation extracts rotation & origin cleanly.
            Quaternion q = new Quaternionf(1f, 2f, -1f, 4f).Normalized.ToNumerics();
            Matrix4x4 scaled =
                Matrix4x4.CreateScale(2f, 3f, 0.5f) *
                Matrix4x4.CreateFromQuaternion(q) *
                Matrix4x4.CreateTranslation(new Vector3(4f, -5f, 6f));

            Frame3f f = scaled.ToFrame3f();
            Assert.Equal(new Vector3f(4f, -5f, 6f), f.Origin);
            Assert.True(f.Rotation.EpsilonEqual(q.ToG3(), 1e-5f) || f.Rotation.EpsilonEqual((-q).ToG3(), 1e-5f));

            // Shear matrix verifies X -> Y -> Z Gram-Schmidt order (X stays (1,0,0), Y becomes (0,1,0)).
            Matrix4x4 sheared = new Matrix4x4(
                1f, 0f, 0f, 0f,
                1f, 1f, 0f, 0f,
                0.5f, -0.5f, 1f, 0f,
                2f, 3f, 4f, 1f);
            Frame3f fSheared = sheared.ToFrame3f();
            Assert.Equal(new Vector3f(2f, 3f, 4f), fSheared.Origin);
            AssertNear(Vector3.UnitX, fSheared.X.ToNumerics(), 1e-6f);
            AssertNear(Vector3.UnitY, fSheared.Y.ToNumerics(), 1e-6f);
            AssertNear(Vector3.UnitZ, fSheared.Z.ToNumerics(), 1e-6f);

            // Extreme scales: 1e38f, subnormal float.Epsilon, and mixed 1e30f / 1e-30f / 1f.
            Matrix4x4 huge = Matrix4x4.CreateScale(1e38f) * Matrix4x4.CreateFromQuaternion(q);
            Frame3f fHuge = huge.ToFrame3f();
            Assert.True(fHuge.Rotation.EpsilonEqual(q.ToG3(), 1e-5f) || fHuge.Rotation.EpsilonEqual((-q).ToG3(), 1e-5f));

            Matrix4x4 subnormal = Matrix4x4.CreateScale(float.Epsilon) * Matrix4x4.CreateFromQuaternion(q);
            Frame3d fSubnormal = subnormal.ToFrame3d();
            Assert.True(((Vector3d)Vector3f.AxisX).Distance(fSubnormal.Rotation.Inverse() * fSubnormal.X) < 1e-12);

            Matrix4x4 mixed = Matrix4x4.CreateScale(1e30f, 1e-30f, 1f) * Matrix4x4.CreateFromQuaternion(q);
            Frame3f fMixed = mixed.ToFrame3f();
            Assert.True(fMixed.Rotation.EpsilonEqual(q.ToG3(), 1e-5f) || fMixed.Rotation.EpsilonEqual((-q).ToG3(), 1e-5f));

            // Determinant straddling 1e-6 threshold: 5e-7 throws, 2e-6 succeeds.
            Matrix4x4 detBelow = new Matrix4x4(
                1f, 0f, 0f, 0f,
                0f, 1f, 0f, 0f,
                0f, 1f, 5e-7f, 0f,
                0f, 0f, 0f, 1f);
            Assert.Throws<ArgumentException>(() => detBelow.ToFrame3f());
            Assert.Throws<ArgumentException>(() => detBelow.ToFrame3d());

            Matrix4x4 detAbove = new Matrix4x4(
                1f, 0f, 0f, 0f,
                0f, 1f, 0f, 0f,
                0f, 1f, 2e-6f, 0f,
                0f, 0f, 0f, 1f);
            Frame3d fDetAbove = detAbove.ToFrame3d();
            Assert.True(fDetAbove.X.EpsilonEqual(Vector3d.AxisX, 1e-12));
            Assert.True(fDetAbove.Y.EpsilonEqual(Vector3d.AxisY, 1e-12));
            Assert.True(fDetAbove.Z.EpsilonEqual(Vector3d.AxisZ, 1e-12));

            // Non-affine last column (M14..M34 != 0 or M44 != 1) throws ArgumentException.
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0.5f,
                0, 1, 0, 0,
                0, 0, 1, 0,
                0, 0, 0, 1).ToFrame3f());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 1, 0, -0.25f,
                0, 0, 1, 0,
                0, 0, 0, 1).ToFrame3d());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 1, 0, 0,
                0, 0, 1, 1f,
                0, 0, 0, 1).ToFrame3f());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 1, 0, 0,
                0, 0, 1, 0,
                0, 0, 0, 0).ToFrame3f());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 1, 0, 0,
                0, 0, 1, 0,
                0, 0, 0, 2).ToFrame3d());
            Matrix4x4 perspective = Matrix4x4.CreatePerspectiveFieldOfView(1.0f, 1.5f, 0.1f, 100f);
            Assert.Throws<ArgumentException>(() => perspective.ToFrame3f());
            Assert.Throws<ArgumentException>(() => perspective.ToFrame3d());

            // Non-finite entries in M11..M44 (including last column) throw ArgumentException.
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                float.NaN, 0, 0, 0,
                0, 1, 0, 0,
                0, 0, 1, 0,
                0, 0, 0, 1).ToFrame3f());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, float.NaN,
                0, 1, 0, 0,
                0, 0, 1, 0,
                0, 0, 0, 1).ToFrame3f());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 1, 0, float.PositiveInfinity,
                0, 0, 1, 0,
                0, 0, 0, 1).ToFrame3d());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 1, 0, 0,
                0, 0, 1, float.NegativeInfinity,
                0, 0, 0, 1).ToFrame3f());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 1, 0, 0,
                0, 0, 1, 0,
                0, 0, 0, float.NaN).ToFrame3d());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 1, 0, 0,
                0, 0, 1, 0,
                float.PositiveInfinity, 0, 0, 1).ToFrame3d());

            // Single zero row (each row independently) throws ArgumentException.
            Assert.Throws<ArgumentException>(() => default(Matrix4x4).ToFrame3f());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                0, 0, 0, 0,
                0, 1, 0, 0,
                0, 0, 1, 0,
                0, 0, 0, 1).ToFrame3f());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 0, 0, 0,
                0, 0, 1, 0,
                0, 0, 0, 1).ToFrame3d());
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                0, 1, 0, 0,
                0, 0, 0, 0,
                0, 0, 0, 1).ToFrame3f());

            // Singular (linearly dependent rows)
            Assert.Throws<ArgumentException>(() => new Matrix4x4(
                1, 0, 0, 0,
                2, 0, 0, 0,
                0, 0, 1, 0,
                0, 0, 0, 1).ToFrame3d());

            // Reflection (negative determinant)
            Assert.Throws<ArgumentException>(() => Matrix4x4.CreateScale(-1f, 1f, 1f).ToFrame3f());
            Assert.Throws<ArgumentException>(() => Matrix4x4.CreateScale(-1f, 1f, 1f).ToFrame3d());
        }

        [Fact]
        public void SpanViews_LayoutMatches_And_MutationsAliasInPlace()
        {
            Assert.Equal(Unsafe.SizeOf<Vector2f>(), Unsafe.SizeOf<Vector2>());
            Assert.Equal(Unsafe.SizeOf<Vector3f>(), Unsafe.SizeOf<Vector3>());
            Assert.Equal(Unsafe.SizeOf<Vector4f>(), Unsafe.SizeOf<Vector4>());
            Assert.Equal(Unsafe.SizeOf<Quaternionf>(), Unsafe.SizeOf<Quaternion>());

            // Verify exact field offsets match between g3 and System.Numerics structs.
            Vector2f g2 = default;
            Vector2 n2 = default;
            Assert.Equal((nint)0, Unsafe.ByteOffset(ref g2.x, ref g2.x));
            Assert.Equal((nint)4, Unsafe.ByteOffset(ref g2.x, ref g2.y));
            Assert.Equal((nint)0, Unsafe.ByteOffset(ref n2.X, ref n2.X));
            Assert.Equal((nint)4, Unsafe.ByteOffset(ref n2.X, ref n2.Y));

            Vector3f g3 = default;
            Vector3 n3 = default;
            Assert.Equal((nint)0, Unsafe.ByteOffset(ref g3.x, ref g3.x));
            Assert.Equal((nint)4, Unsafe.ByteOffset(ref g3.x, ref g3.y));
            Assert.Equal((nint)8, Unsafe.ByteOffset(ref g3.x, ref g3.z));
            Assert.Equal((nint)0, Unsafe.ByteOffset(ref n3.X, ref n3.X));
            Assert.Equal((nint)4, Unsafe.ByteOffset(ref n3.X, ref n3.Y));
            Assert.Equal((nint)8, Unsafe.ByteOffset(ref n3.X, ref n3.Z));

            Vector4f g4 = default;
            Vector4 n4 = default;
            Assert.Equal((nint)0, Unsafe.ByteOffset(ref g4.x, ref g4.x));
            Assert.Equal((nint)4, Unsafe.ByteOffset(ref g4.x, ref g4.y));
            Assert.Equal((nint)8, Unsafe.ByteOffset(ref g4.x, ref g4.z));
            Assert.Equal((nint)12, Unsafe.ByteOffset(ref g4.x, ref g4.w));
            Assert.Equal((nint)0, Unsafe.ByteOffset(ref n4.X, ref n4.X));
            Assert.Equal((nint)4, Unsafe.ByteOffset(ref n4.X, ref n4.Y));
            Assert.Equal((nint)8, Unsafe.ByteOffset(ref n4.X, ref n4.Z));
            Assert.Equal((nint)12, Unsafe.ByteOffset(ref n4.X, ref n4.W));

            Quaternionf gq = default;
            Quaternion nq = default;
            Assert.Equal((nint)0, Unsafe.ByteOffset(ref gq.x, ref gq.x));
            Assert.Equal((nint)4, Unsafe.ByteOffset(ref gq.x, ref gq.y));
            Assert.Equal((nint)8, Unsafe.ByteOffset(ref gq.x, ref gq.z));
            Assert.Equal((nint)12, Unsafe.ByteOffset(ref gq.x, ref gq.w));
            Assert.Equal((nint)0, Unsafe.ByteOffset(ref nq.X, ref nq.X));
            Assert.Equal((nint)4, Unsafe.ByteOffset(ref nq.X, ref nq.Y));
            Assert.Equal((nint)8, Unsafe.ByteOffset(ref nq.X, ref nq.Z));
            Assert.Equal((nint)12, Unsafe.ByteOffset(ref nq.X, ref nq.W));

            // Vector2f <-> Vector2
            Vector2f[] v2Arr = new[] { new Vector2f(1, 2), new Vector2f(3, 4) };
            Span<Vector2> v2View = v2Arr.AsSpan().AsNumericsSpan();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Vector2f, byte>(ref v2Arr[0]),
                ref Unsafe.As<Vector2, byte>(ref MemoryMarshal.GetReference(v2View))));
            v2View[1] = new Vector2(9, 10);
            Assert.Equal(new Vector2f(9, 10), v2Arr[1]);
            ReadOnlySpan<Vector2> v2Ro = ((ReadOnlySpan<Vector2f>)v2Arr).AsNumericsReadOnlySpan();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Vector2f, byte>(ref v2Arr[0]),
                ref Unsafe.As<Vector2, byte>(ref MemoryMarshal.GetReference(v2Ro))));
            Assert.Equal(new Vector2(9, 10), v2Ro[1]);

            Vector2[] n2Arr = new[] { new Vector2(5, 6), new Vector2(7, 8) };
            Span<Vector2f> g2View = n2Arr.AsSpan().AsG3Span();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Vector2, byte>(ref n2Arr[0]),
                ref Unsafe.As<Vector2f, byte>(ref MemoryMarshal.GetReference(g2View))));
            g2View[0] = new Vector2f(-1, -2);
            Assert.Equal(new Vector2(-1, -2), n2Arr[0]);
            Assert.Equal(new Vector2f(-1, -2), ((ReadOnlySpan<Vector2>)n2Arr).AsG3ReadOnlySpan()[0]);

            // Vector3f <-> Vector3
            Vector3f[] v3Arr = new[] { new Vector3f(1, 2, 3), new Vector3f(4, 5, 6) };
            Span<Vector3> v3View = v3Arr.AsSpan().AsNumericsSpan();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Vector3f, byte>(ref v3Arr[0]),
                ref Unsafe.As<Vector3, byte>(ref MemoryMarshal.GetReference(v3View))));
            v3View[0] *= 2f;
            Assert.Equal(new Vector3f(2, 4, 6), v3Arr[0]);
            ReadOnlySpan<Vector3> v3Ro = ((ReadOnlySpan<Vector3f>)v3Arr).AsNumericsReadOnlySpan();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Vector3f, byte>(ref v3Arr[0]),
                ref Unsafe.As<Vector3, byte>(ref MemoryMarshal.GetReference(v3Ro))));
            Assert.Equal(new Vector3(4, 5, 6), v3Ro[1]);

            Vector3[] n3Arr = new[] { new Vector3(1, 2, 3), new Vector3(4, 5, 6) };
            Span<Vector3f> g3View = n3Arr.AsSpan().AsG3Span();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Vector3, byte>(ref n3Arr[0]),
                ref Unsafe.As<Vector3f, byte>(ref MemoryMarshal.GetReference(g3View))));
            g3View[1] = new Vector3f(7, 8, 9);
            Assert.Equal(new Vector3(7, 8, 9), n3Arr[1]);
            Assert.Equal(new Vector3f(1, 2, 3), ((ReadOnlySpan<Vector3>)n3Arr).AsG3ReadOnlySpan()[0]);

            // Vector4f <-> Vector4
            Vector4f[] v4Arr = new[] { new Vector4f(1, 2, 3, 4), new Vector4f(5, 6, 7, 8) };
            Span<Vector4> v4View = v4Arr.AsSpan().AsNumericsSpan();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Vector4f, byte>(ref v4Arr[0]),
                ref Unsafe.As<Vector4, byte>(ref MemoryMarshal.GetReference(v4View))));
            v4View[1] = new Vector4(10, 20, 30, 40);
            Assert.Equal(new Vector4f(10, 20, 30, 40), v4Arr[1]);
            ReadOnlySpan<Vector4> v4Ro = ((ReadOnlySpan<Vector4f>)v4Arr).AsNumericsReadOnlySpan();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Vector4f, byte>(ref v4Arr[0]),
                ref Unsafe.As<Vector4, byte>(ref MemoryMarshal.GetReference(v4Ro))));
            Assert.Equal(new Vector4(1, 2, 3, 4), v4Ro[0]);

            Vector4[] n4Arr = new[] { new Vector4(1, 2, 3, 4) };
            Span<Vector4f> g4View = n4Arr.AsSpan().AsG3Span();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Vector4, byte>(ref n4Arr[0]),
                ref Unsafe.As<Vector4f, byte>(ref MemoryMarshal.GetReference(g4View))));
            g4View[0] = new Vector4f(9, 8, 7, 6);
            Assert.Equal(new Vector4(9, 8, 7, 6), n4Arr[0]);
            Assert.Equal(new Vector4f(9, 8, 7, 6), ((ReadOnlySpan<Vector4>)n4Arr).AsG3ReadOnlySpan()[0]);

            // Quaternionf <-> Quaternion
            Quaternionf[] qArr = new[] { Quaternionf.Identity, new Quaternionf(1, 2, 3, 4) };
            Span<Quaternion> qView = qArr.AsSpan().AsNumericsSpan();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Quaternionf, byte>(ref qArr[0]),
                ref Unsafe.As<Quaternion, byte>(ref MemoryMarshal.GetReference(qView))));
            qView[1] = new Quaternion(5, 6, 7, 8);
            Assert.Equal(new Quaternionf(5, 6, 7, 8), qArr[1]);
            ReadOnlySpan<Quaternion> qRo = ((ReadOnlySpan<Quaternionf>)qArr).AsNumericsReadOnlySpan();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Quaternionf, byte>(ref qArr[0]),
                ref Unsafe.As<Quaternion, byte>(ref MemoryMarshal.GetReference(qRo))));
            Assert.Equal(new Quaternion(0, 0, 0, 1), qRo[0]);

            Quaternion[] nqArr = new[] { Quaternion.Identity };
            Span<Quaternionf> gqView = nqArr.AsSpan().AsG3Span();
            Assert.True(Unsafe.AreSame(
                ref Unsafe.As<Quaternion, byte>(ref nqArr[0]),
                ref Unsafe.As<Quaternionf, byte>(ref MemoryMarshal.GetReference(gqView))));
            gqView[0] = new Quaternionf(2, 3, 4, 5);
            Assert.Equal(new Quaternion(2, 3, 4, 5), nqArr[0]);
            Assert.Equal(new Quaternionf(2, 3, 4, 5), ((ReadOnlySpan<Quaternion>)nqArr).AsG3ReadOnlySpan()[0]);

            // Empty spans
            Assert.Equal(0, Span<Vector3f>.Empty.AsNumericsSpan().Length);
            Assert.Equal(0, ReadOnlySpan<Vector3>.Empty.AsG3ReadOnlySpan().Length);
        }

        [Fact]
        public void Conversions_AreDeterministicAcrossRepeatedCalls()
        {
            Vector3d d = new Vector3d(500000.125, 5600000.375, 42.5);
            Vector3d offset = new Vector3d(500000.0, 5600000.0, 0.0);
            Quaternionf q = new Quaternionf(1f, -2f, 3f, 4f).Normalized;
            Plane3f p = new Plane3f(new Vector3f(1f, 2f, 2f).Normalized, 7.25f);
            Frame3f f = new Frame3f(new Vector3f(1.5f, -2.5f, 3.5f), q);

            Vector3 nFirst = d.ToNumerics(offset);
            Plane pFirst = p.ToNumerics();
            Matrix4x4 mFirst = f.ToMatrix4x4();
            Frame3f fFirst = mFirst.ToFrame3f();

            for (int i = 0; i < 8; ++i) {
                Vector3 nNext = d.ToNumerics(offset);
                Plane pNext = p.ToNumerics();
                Matrix4x4 mNext = f.ToMatrix4x4();
                Frame3f fNext = mNext.ToFrame3f();

                AssertBitEqual(nFirst.X, nNext.X);
                AssertBitEqual(nFirst.Y, nNext.Y);
                AssertBitEqual(nFirst.Z, nNext.Z);

                AssertBitEqual(pFirst.Normal.X, pNext.Normal.X);
                AssertBitEqual(pFirst.Normal.Y, pNext.Normal.Y);
                AssertBitEqual(pFirst.Normal.Z, pNext.Normal.Z);
                AssertBitEqual(pFirst.D, pNext.D);

                AssertBitEqual(mFirst.M11, mNext.M11);
                AssertBitEqual(mFirst.M12, mNext.M12);
                AssertBitEqual(mFirst.M13, mNext.M13);
                AssertBitEqual(mFirst.M14, mNext.M14);
                AssertBitEqual(mFirst.M21, mNext.M21);
                AssertBitEqual(mFirst.M22, mNext.M22);
                AssertBitEqual(mFirst.M23, mNext.M23);
                AssertBitEqual(mFirst.M24, mNext.M24);
                AssertBitEqual(mFirst.M31, mNext.M31);
                AssertBitEqual(mFirst.M32, mNext.M32);
                AssertBitEqual(mFirst.M33, mNext.M33);
                AssertBitEqual(mFirst.M34, mNext.M34);
                AssertBitEqual(mFirst.M41, mNext.M41);
                AssertBitEqual(mFirst.M42, mNext.M42);
                AssertBitEqual(mFirst.M43, mNext.M43);
                AssertBitEqual(mFirst.M44, mNext.M44);

                AssertBitEqual(fFirst.Rotation.x, fNext.Rotation.x);
                AssertBitEqual(fFirst.Rotation.y, fNext.Rotation.y);
                AssertBitEqual(fFirst.Rotation.z, fNext.Rotation.z);
                AssertBitEqual(fFirst.Rotation.w, fNext.Rotation.w);
                AssertBitEqual(fFirst.Origin.x, fNext.Origin.x);
                AssertBitEqual(fFirst.Origin.y, fNext.Origin.y);
                AssertBitEqual(fFirst.Origin.z, fNext.Origin.z);
            }
        }
    }
}
#endif
