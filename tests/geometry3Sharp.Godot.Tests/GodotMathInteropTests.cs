using System;
using g3;
using Godot;
using Xunit;

namespace geometry3Sharp.Godot.Tests
{
    public class GodotMathInteropTests
    {
        [Fact]
        public void Vector2_RoundTripsAndOriginOffset()
        {
            var vf = new Vector2f(1.25f, -3.5f);
            Assert.Equal(new Vector2(1.25f, -3.5f), vf.ToGodot());
            Assert.Equal(vf, vf.ToGodot().ToG3f());

            var vd = new Vector2d(632117.25, 5712043.5);
            var origin = new Vector2d(632117.0, 5712043.0);
            Vector2 local = vd.ToGodot(origin);
            Assert.Equal(0.25f, local.X);
            Assert.Equal(0.5f, local.Y);
            Assert.Equal(vd, local.ToG3d(origin));

            Vector2 flipped = vd.ToGodot(origin, flipY: true);
            Assert.Equal(0.25f, flipped.X);
            Assert.Equal(-0.5f, flipped.Y);
            Assert.Equal(vd, flipped.ToG3d(origin, flipY: true));
        }

        [Fact]
        public void Vector3_RoundTripsAndUtmOriginOffset()
        {
            var vf = new Vector3f(-2.5f, 4.0f, 8.125f);
            Assert.Equal(vf, vf.ToGodot().ToG3f());

            var origin = new Vector3d(100_000_000.0, 50_000_000.0, 250.0);
            var p0 = origin + new Vector3d(0.125, 0.25, 0.5);
            var p1 = origin + new Vector3d(1.125, 0.25, 0.5);

            // Without origin offset, 1e8 in float loses resolution below 8 m.
            Vector3 g0 = p0.ToGodot(origin);
            Vector3 g1 = p1.ToGodot(origin);
            Assert.Equal(1.0f, g1.X - g0.X);
            Assert.Equal(p0, g0.ToG3d(origin));
            Assert.Equal(p1, g1.ToG3d(origin));
        }

        [Fact]
        public void Vector4_AndQuaternion_RoundTrip()
        {
            var v4f = new Vector4f(1.0f, -2.0f, 3.5f, -4.25f);
            Assert.Equal(v4f, v4f.ToGodot().ToG3f());
            var v4d = new Vector4d(1.0, -2.0, 3.5, -4.25);
            Assert.Equal(v4d, v4d.ToGodot().ToG3d());

            var qf = new Quaternionf(new Vector3f(1, 2, 3).Normalized, 37.0f);
            Quaternion gq = qf.ToGodot();
            Assert.Equal(qf.x, gq.X);
            Assert.Equal(qf.y, gq.Y);
            Assert.Equal(qf.z, gq.Z);
            Assert.Equal(qf.w, gq.W);
            Assert.Equal(qf, gq.ToG3f());

            var qd = new Quaterniond(new Vector3d(-1, 3, 2).Normalized, 61.0);
            Quaterniond qdBack = qd.ToGodot().ToG3d();
            Assert.InRange(Math.Abs(qd.Dot(qdBack)), 1.0 - 1e-6, 1.0 + 1e-6);
        }

        [Fact]
        public void Matrix3_Basis_PreservesColumnVectorMultiplication()
        {
            // Deliberately asymmetric matrix to catch row/column transpose errors.
            var mf = new Matrix3f(
                1.0f, 2.0f, 3.0f,
                -4.0f, 5.0f, 0.5f,
                0.25f, -1.5f, 2.0f);
            Basis b = mf.ToGodot();

            var v = new Vector3f(0.5f, -2.0f, 3.0f);
            Vector3f expected = mf * v;
            Vector3 actual = b * v.ToGodot();
            AssertClose(expected, actual.ToG3f(), 1e-5f);

            Matrix3f backF = b.ToMatrix3f();
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    Assert.Equal(mf[r, c], backF[r, c]);

            var md = new Matrix3d(
                1.0, 2.0, 3.0,
                -4.0, 5.0, 0.5,
                0.25, -1.5, 2.0);
            Basis bd = md.ToGodot();
            var vd = new Vector3d(0.5, -2.0, 3.0);
            AssertClose((Vector3f)(md * vd), (bd * vd.ToGodot()).ToG3f(), 1e-5f);
            Matrix3d backD = bd.ToMatrix3d();
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    Assert.Equal(md[r, c], backD[r, c]);
        }

        [Fact]
        public void Frame3_Transform3D_MatchesPointMappingAndOriginOffset()
        {
            var rotF = new Quaternionf(new Vector3f(1, 2, 3).Normalized, 43.0f);
            var ff = new Frame3f(new Vector3f(3.0f, -4.0f, 5.0f), rotF);
            Transform3D tf = ff.ToGodot();

            var localPt = new Vector3f(1.5f, -2.5f, 0.75f);
            AssertClose(ff.FromFrameP(localPt), (tf * localPt.ToGodot()).ToG3f(), 1e-4f);

            Frame3f ffBack = tf.ToFrame3f();
            AssertClose(ff.Origin, ffBack.Origin, 1e-5f);
            AssertClose(ff.FromFrameP(localPt), ffBack.FromFrameP(localPt), 1e-4f);

            var utmOffset = new Vector3d(632117.25, 5712043.5, 113.75);
            var rotD = new Quaterniond(new Vector3d(2, -1, 3).Normalized, 29.0);
            var fd = new Frame3d(utmOffset + new Vector3d(2.0, -3.0, 4.0), rotD);
            Transform3D td = fd.ToGodot(utmOffset);

            var localD = new Vector3d(1.0, 2.0, -1.5);
            Vector3 mappedLocal = td * localD.ToGodot();
            Vector3d worldFromGodot = mappedLocal.ToG3d(utmOffset);
            Vector3d worldFromG3 = fd.FromFrameP(localD);
            Assert.InRange((worldFromGodot - worldFromG3).Length, 0.0, 1e-5);

            Frame3d fdBack = td.ToFrame3d(utmOffset);
            Assert.InRange((fdBack.Origin - fd.Origin).Length, 0.0, 1e-6);
            Assert.InRange((fdBack.FromFrameP(localD) - worldFromG3).Length, 0.0, 1e-5);
        }

        [Fact]
        public void Plane3_GodotPlane_MatchesSignedDistanceAndUtmOffset()
        {
            var n = new Vector3f(1.0f, 2.0f, 2.0f).Normalized;
            var pf = new Plane3f(n, 3.5f);
            Plane gp = pf.ToGodot();

            foreach (var p in new[] { new Vector3f(0, 0, 0), new Vector3f(5, 1, -2), n * 3.5f })
                Assert.InRange(Math.Abs(pf.DistanceTo(p) - gp.DistanceTo(p.ToGodot())), 0.0f, 1e-5f);
            AssertClose(pf.Normal, gp.ToG3f().Normal, 1e-6f);
            Assert.Equal(pf.Constant, gp.ToG3f().Constant);

            var utmOffset = new Vector3d(500_000.0, 5_600_000.0, 100.0);
            var nd = new Vector3d(0.0, 1.0, 0.0);
            var pointOnPlane = utmOffset + new Vector3d(2.0, 7.25, -4.0);
            var pd = new Plane3d(nd, pointOnPlane);
            Plane localPlane = pd.ToGodot(utmOffset);
            Assert.Equal(7.25f, localPlane.D);
            Assert.Equal(2.75f, localPlane.DistanceTo(new Vector3(2.0f, 10.0f, -4.0f)));
            Assert.Equal(-1.25f, localPlane.DistanceTo(new Vector3(2.0f, 6.0f, -4.0f)));

            Plane3d roundTrip = localPlane.ToG3d(utmOffset);
            Assert.Equal(pd.Constant, roundTrip.Constant);
            Assert.Equal(pd.Normal, roundTrip.Normal);
        }

        [Fact]
        public void Box2AndBox3_RoundTripEmptyAndOriginOffset()
        {
            var b2f = new AxisAlignedBox2f(-1.0f, 2.0f, 3.0f, 7.5f);
            Rect2 r2 = b2f.ToGodot();
            Assert.Equal(new Vector2(-1.0f, 2.0f), r2.Position);
            Assert.Equal(new Vector2(4.0f, 5.5f), r2.Size);
            Assert.Equal(b2f, r2.ToG3f());
            Assert.Equal(default(Rect2), AxisAlignedBox2f.Empty.ToGodot());
            Assert.Equal(new AxisAlignedBox2f(1.0f, 2.0f, 4.0f, 6.0f), new Rect2(4.0f, 6.0f, -3.0f, -4.0f).ToG3f());

            var origin2 = new Vector2d(632_000.0, 5_712_000.0);
            var b2d = new AxisAlignedBox2d(origin2 + new Vector2d(1.0, 2.0), origin2 + new Vector2d(4.0, 6.5));
            Rect2 r2Flip = b2d.ToGodot(origin2, flipY: true);
            Assert.Equal(new Vector2(1.0f, -6.5f), r2Flip.Position);
            Assert.Equal(new Vector2(3.0f, 4.5f), r2Flip.Size);
            Assert.Equal(b2d, r2Flip.ToG3d(origin2, flipY: true));
            Assert.Equal(default(Rect2), AxisAlignedBox2d.Empty.ToGodot(origin2));

            var b3f = new AxisAlignedBox3f(-1.0f, 2.0f, -3.0f, 3.0f, 7.5f, 1.0f);
            Aabb aabb = b3f.ToGodot();
            Assert.Equal(new Vector3(-1.0f, 2.0f, -3.0f), aabb.Position);
            Assert.Equal(new Vector3(4.0f, 5.5f, 4.0f), aabb.Size);
            Assert.Equal(b3f, aabb.ToG3f());
            Assert.Equal(default(Aabb), AxisAlignedBox3f.Empty.ToGodot());
            Assert.Equal(new AxisAlignedBox3f(1, 2, 3, 4, 6, 8), new Aabb(new Vector3(4, 6, 8), new Vector3(-3, -4, -5)).ToG3f());

            var origin3 = new Vector3d(100_000_000.0, 50_000_000.0, 250.0);
            var b3d = new AxisAlignedBox3d(origin3 + new Vector3d(1.0, 2.0, 3.0), origin3 + new Vector3d(2.5, 4.25, 7.0));
            Aabb localAabb = b3d.ToGodot(origin3);
            Assert.Equal(new Vector3(1.0f, 2.0f, 3.0f), localAabb.Position);
            Assert.Equal(new Vector3(1.5f, 2.25f, 4.0f), localAabb.Size);
            Assert.Equal(b3d, localAabb.ToG3d(origin3));
            Assert.Equal(default(Aabb), AxisAlignedBox3d.Empty.ToGodot(origin3));
        }

        [Fact]
        public void Color_RoundTrips()
        {
            var cf = new Colorf(0.25f, 0.5f, 0.75f, 0.875f);
            Color gc = cf.ToGodot();
            Assert.Equal(cf, gc.ToColorf());

            var cb = new Colorb(0, 128, 255, 64);
            Colorb cbBack = cb.ToGodot().ToColorb();
            Assert.Equal(cb.r, cbBack.r);
            Assert.Equal(cb.g, cbBack.g);
            Assert.Equal(cb.b, cbBack.b);
            Assert.Equal(cb.a, cbBack.a);
        }

        [Fact]
        public void ObliqueUtmPlane_TransformValidation_AndBoxOverflowPrecision()
        {
            // Oblique non-dyadic UTM plane: normal (1, 2, 2)/3.
            var utmOffset = new Vector3d(632117.25, 5712043.5, 113.75);
            var n = new Vector3d(1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0);
            var anchor = utmOffset + new Vector3d(3.0, 6.0, -3.0);
            var pd = new Plane3d(n, anchor);
            Plane localPlane = pd.ToGodot(utmOffset);
            Vector3 probeLocal = new Vector3(3.0f, 6.0f, -3.0f) + localPlane.Normal * 4.5f;
            Assert.InRange(Math.Abs(localPlane.DistanceTo(probeLocal) - 4.5f), 0.0f, 1e-4f);
            Plane3d roundTrip = localPlane.ToG3d(utmOffset);
            Assert.InRange(Math.Abs(roundTrip.DistanceTo(anchor)), 0.0, 1e-4);

            // Transform3D.ToFrame3f / ToFrame3d reject singular, reflecting, and non-finite bases; accept uniform scale.
            var singular = new Transform3D(new Basis(Vector3.Right, Vector3.Up, Vector3.Zero), Vector3.Zero);
            var reflected = new Transform3D(new Basis(-Vector3.Right, Vector3.Up, Vector3.Back), Vector3.Zero);
            var nanOrigin = new Transform3D(Basis.Identity, new Vector3(float.NaN, 0, 0));
            Assert.Throws<ArgumentException>(() => singular.ToFrame3f());
            Assert.Throws<ArgumentException>(() => singular.ToFrame3d());
            Assert.Throws<ArgumentException>(() => reflected.ToFrame3f());
            Assert.Throws<ArgumentException>(() => reflected.ToFrame3d());
            Assert.Throws<ArgumentException>(() => nanOrigin.ToFrame3f());
            Assert.Throws<ArgumentException>(() => nanOrigin.ToFrame3d());
            Assert.Throws<ArgumentException>(() => Transform3D.Identity.ToFrame3d(new Vector3d(double.PositiveInfinity, 0, 0)));

            var scaled = new Transform3D(Basis.Identity.Scaled(new Vector3(2.0f, 2.0f, 2.0f)), new Vector3(1, 2, 3));
            Frame3f sf = scaled.ToFrame3f();
            AssertClose(new Vector3f(1, 2, 3), sf.Origin, 1e-6f);
            AssertClose(Vector3f.AxisX, sf.X, 1e-6f);

            // Box NaN / Infinite overflow guards.
            Assert.Throws<ArgumentException>(() => AxisAlignedBox2f.Infinite.ToGodot());
            Assert.Throws<ArgumentException>(() => AxisAlignedBox2d.Infinite.ToGodot());
            Assert.Throws<ArgumentException>(() => AxisAlignedBox3f.Infinite.ToGodot());
            Assert.Throws<ArgumentException>(() => AxisAlignedBox3d.Infinite.ToGodot());
            Assert.Throws<ArgumentException>(() => new AxisAlignedBox2f(float.NaN, 0, 1, 1).ToGodot());
            Assert.Throws<ArgumentException>(() => new AxisAlignedBox2d(double.NaN, 0, 1, 1).ToGodot());
            Assert.Throws<ArgumentException>(() => new AxisAlignedBox3f(0, float.NaN, 0, 1, 1, 1).ToGodot());
            Assert.Throws<ArgumentException>(() => new AxisAlignedBox3d(0, 0, double.NaN, 1, 1, 1).ToGodot());

            // Rect2 / Aabb ToG3d preserve small sizes at large float positions (float End would collapse width to 0).
            var bigRect = new Rect2(1e8f, 0.0f, 1.0f, 2.0f);
            Assert.Equal(bigRect.Position.X, bigRect.End.X); // confirms float End collapses
            AxisAlignedBox2d b2 = bigRect.ToG3d();
            Assert.Equal(1.0, b2.Width);
            Assert.Equal(2.0, b2.Height);

            var bigAabb = new Aabb(new Vector3(1e8f, 0.0f, 0.0f), new Vector3(1.0f, 2.0f, 3.0f));
            Assert.Equal(bigAabb.Position.X, bigAabb.End.X);
            AxisAlignedBox3d b3 = bigAabb.ToG3d();
            Assert.Equal(1.0, b3.Width);
            Assert.Equal(2.0, b3.Height);
            Assert.Equal(3.0, b3.Depth);
        }

        static void AssertClose(Vector3f expected, Vector3f actual, float tol)
        {
            Assert.InRange(Math.Abs(expected.x - actual.x), 0.0f, tol);
            Assert.InRange(Math.Abs(expected.y - actual.y), 0.0f, tol);
            Assert.InRange(Math.Abs(expected.z - actual.z), 0.0f, tol);
        }
    }
}
