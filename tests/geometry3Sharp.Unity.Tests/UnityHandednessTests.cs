#nullable enable
using System;
using g3;
using Xunit;

namespace geometry3Sharp.Unity.Tests
{
    public class UnityHandednessTests
    {
        [Theory]
        [InlineData(UnityHandednessFlipAxis.NegateZ)]
        [InlineData(UnityHandednessFlipAxis.NegateX)]
        public void Position_Normal_Tangent_UV_And_Winding_RoundTrip_And_PreserveBitangent(UnityHandednessFlipAxis axis)
        {
            var pf = new Vector3f(1.25f, -2.5f, 3.75f);
            var pd = new Vector3d(1.25, -2.5, 3.75);

            Vector3f pfConverted = UnityHandedness.ConvertPosition(pf, axis);
            Vector3d pdConverted = UnityHandedness.ConvertPosition(pd, axis);

            if (axis == UnityHandednessFlipAxis.NegateZ)
            {
                Assert.Equal(new Vector3f(1.25f, -2.5f, -3.75f), pfConverted);
                Assert.Equal(new Vector3d(1.25, -2.5, -3.75), pdConverted);
            }
            else
            {
                Assert.Equal(new Vector3f(-1.25f, -2.5f, 3.75f), pfConverted);
                Assert.Equal(new Vector3d(-1.25, -2.5, 3.75), pdConverted);
            }

            Assert.Equal(pf, UnityHandedness.ConvertPosition(pfConverted, axis));
            Assert.Equal(pd, UnityHandedness.ConvertPosition(pdConverted, axis));

            var nf = new Vector3f(0.3f, 0.4f, 0.5f).Normalized;
            var nd = new Vector3d(0.3, 0.4, 0.5).Normalized;
            Assert.Equal(nf, UnityHandedness.ConvertNormal(UnityHandedness.ConvertNormal(nf, axis), axis));
            Assert.Equal(nd, UnityHandedness.ConvertNormal(UnityHandedness.ConvertNormal(nd, axis), axis));

            // Tangent bitangent sign check for both w = +1 and w = -1:
            // cross(n', t'.xyz) * t'.w == M * (cross(n, t.xyz) * t.w)
            Vector3f tangentDir = new Vector3f(0.8f, -0.6f, 0.1f);
            tangentDir = (tangentDir - nf * nf.Dot(tangentDir)).Normalized;
            foreach (float w in new[] { 1.0f, -1.0f })
            {
                var tangent = new Vector4f(tangentDir.x, tangentDir.y, tangentDir.z, w);
                Vector4f convertedTangent = UnityHandedness.ConvertTangent(tangent, axis);
                Assert.Equal(-w, convertedTangent.w);
                Assert.Equal(tangent, UnityHandedness.ConvertTangent(convertedTangent, axis));

                Vector3f rhBitangent = nf.Cross(tangentDir) * tangent.w;
                Vector3f lhNormal = UnityHandedness.ConvertNormal(nf, axis);
                Vector3f lhTangentDir = new Vector3f(convertedTangent.x, convertedTangent.y, convertedTangent.z);
                Vector3f lhBitangent = lhNormal.Cross(lhTangentDir) * convertedTangent.w;
                Vector3f expectedLhBitangent = UnityHandedness.ConvertNormal(rhBitangent, axis);
                Assert.True(lhBitangent.Distance(expectedLhBitangent) < 1e-6f);
            }

            // FlipTriangleWinding and ConvertUV
            var tri = new Index3i(3, 7, 11);
            Index3i flippedTri = UnityHandedness.FlipTriangleWinding(tri);
            Assert.Equal(new Index3i(3, 11, 7), flippedTri);
            Assert.Equal(tri, UnityHandedness.FlipTriangleWinding(flippedTri));

            var uv = new Vector2f(0.25f, 0.75f);
            Assert.Equal(uv, UnityHandedness.ConvertUV(uv, flipV: false));
            Assert.Equal(new Vector2f(0.25f, 0.25f), UnityHandedness.ConvertUV(uv, flipV: true));
            Assert.Equal(uv, UnityHandedness.ConvertUV(UnityHandedness.ConvertUV(uv, flipV: true), flipV: true));
        }

        [Theory]
        [InlineData(UnityHandednessFlipAxis.NegateZ)]
        [InlineData(UnityHandednessFlipAxis.NegateX)]
        public void Quaternion_Satisfies_AlgebraicConjugation_And_Composition(UnityHandednessFlipAxis axis)
        {
            var q1d = new Quaterniond(new Vector3d(1.0, 2.0, -3.0).Normalized, 47.5);
            var q2d = new Quaterniond(new Vector3d(-0.5, 1.5, 2.5).Normalized, -113.25);
            var vd = new Vector3d(2.5, -4.25, 7.75);

            Quaterniond cq1d = UnityHandedness.ConvertQuaternion(q1d, axis);
            Quaterniond cq2d = UnityHandedness.ConvertQuaternion(q2d, axis);

            // Involution
            Assert.Equal(q1d.x, UnityHandedness.ConvertQuaternion(cq1d, axis).x);
            Assert.Equal(q1d.y, UnityHandedness.ConvertQuaternion(cq1d, axis).y);
            Assert.Equal(q1d.z, UnityHandedness.ConvertQuaternion(cq1d, axis).z);
            Assert.Equal(q1d.w, UnityHandedness.ConvertQuaternion(cq1d, axis).w);

            // Exact algebraic conjugation: ConvertPosition(q * v) == ConvertQuaternion(q) * ConvertPosition(v)
            Vector3d lhs = UnityHandedness.ConvertPosition(q1d * vd, axis);
            Vector3d rhs = cq1d * UnityHandedness.ConvertPosition(vd, axis);
            Assert.True(lhs.Distance(rhs) < 1e-14, $"Conjugation mismatch ({axis}): {lhs} vs {rhs}");

            // Homomorphism: ConvertQuaternion(q1 * q2) == ConvertQuaternion(q1) * ConvertQuaternion(q2)
            Quaterniond prodConverted = UnityHandedness.ConvertQuaternion(q1d * q2d, axis);
            Quaterniond convertedProd = cq1d * cq2d;
            Assert.True(prodConverted.EpsilonEqual(convertedProd, 1e-15));

            // Matrix agreement: ConvertQuaternion(q).ToRotationMatrix() == ConvertMatrix3(q.ToRotationMatrix())
            Matrix3d mFromQ = cq1d.ToRotationMatrix();
            Matrix3d mConverted = UnityHandedness.ConvertMatrix3(q1d.ToRotationMatrix(), axis);
            Assert.True(mFromQ.EpsilonEqual(mConverted, 1e-14));

            // Single-precision float overload
            var q1f = new Quaternionf((float)q1d.x, (float)q1d.y, (float)q1d.z, (float)q1d.w).Normalized;
            var vf = new Vector3f(2.5f, -4.25f, 7.75f);
            Quaternionf cq1f = UnityHandedness.ConvertQuaternion(q1f, axis);
            Assert.Equal(q1f, UnityHandedness.ConvertQuaternion(cq1f, axis));
            Vector3f lhsf = UnityHandedness.ConvertPosition(q1f * vf, axis);
            Vector3f rhsf = cq1f * UnityHandedness.ConvertPosition(vf, axis);
            Assert.True(lhsf.Distance(rhsf) < 1e-5f);
        }

        [Theory]
        [InlineData(UnityHandednessFlipAxis.NegateZ)]
        [InlineData(UnityHandednessFlipAxis.NegateX)]
        public void Matrix3_Conjugates_GeneralLinearTransforms(UnityHandednessFlipAxis axis)
        {
            var md = new Matrix3d(
                1.5, -2.0, 3.25,
                0.5, 4.0, -1.5,
                -2.25, 0.75, 2.5);
            var vd = new Vector3d(-1.5, 3.0, 4.5);

            Matrix3d cmd = UnityHandedness.ConvertMatrix3(md, axis);
            Assert.True(UnityHandedness.ConvertMatrix3(cmd, axis).EpsilonEqual(md, 0));
            Assert.True(UnityHandedness.ConvertPosition(md * vd, axis).Distance(cmd * UnityHandedness.ConvertPosition(vd, axis)) < 1e-13);

            var mf = new Matrix3f(
                1.5f, -2.0f, 3.25f,
                0.5f, 4.0f, -1.5f,
                -2.25f, 0.75f, 2.5f);
            var vf = new Vector3f(-1.5f, 3.0f, 4.5f);
            Matrix3f cmf = UnityHandedness.ConvertMatrix3(mf, axis);
            Assert.True(UnityHandedness.ConvertMatrix3(cmf, axis).EpsilonEqual(mf, 0));
            Assert.True(UnityHandedness.ConvertPosition(mf * vf, axis).Distance(cmf * UnityHandedness.ConvertPosition(vf, axis)) < 1e-5f);
        }

        [Theory]
        [InlineData(UnityHandednessFlipAxis.NegateZ)]
        [InlineData(UnityHandednessFlipAxis.NegateX)]
        public void Frame3_Bounds_And_Ray_PreserveLocalGeometry_And_UtmOriginOffset(UnityHandednessFlipAxis axis)
        {
            var offset = new Vector3d(100000000.0, 200000000.0, 50000000.0); // 1e8 UTM/large scale
            var localPos = new Vector3d(1.25, -2.5, 3.75);
            var worldPos = offset + localPos;

            Vector3f unityPos = UnityHandedness.ToUnityPosition(worldPos, offset, axis);
            Vector3d roundTripPos = UnityHandedness.FromUnityPosition(unityPos, offset, axis);
            Assert.Equal(worldPos, roundTripPos);

            Vector3d shiftedD = UnityHandedness.ConvertPosition(worldPos, offset, axis);
            Assert.Equal(UnityHandedness.ConvertPosition(localPos, axis), shiftedD);

            // Frame3 consistency (double & float, with and without OriginOffset)
            var rot = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 35.0);
            var worldFrame = new Frame3d(worldPos, rot);

            Frame3d f3dRt = UnityHandedness.ConvertFrame3(UnityHandedness.ConvertFrame3(worldFrame, axis), axis);
            Assert.Equal(worldFrame.Origin, f3dRt.Origin);
            Assert.True(worldFrame.Rotation.EpsilonEqual(f3dRt.Rotation, 0));

            Frame3d f3dShifted = UnityHandedness.ConvertFrame3(worldFrame, offset, axis);
            Assert.Equal(UnityHandedness.ConvertPosition(localPos, axis), f3dShifted.Origin);

            Frame3f unityFrame = UnityHandedness.ToUnityFrame3(worldFrame, offset, axis);
            Frame3d roundTripFrame = UnityHandedness.FromUnityFrame3(unityFrame, offset, axis);
            Assert.True(worldFrame.Origin.Distance(roundTripFrame.Origin) < 1e-6);
            Assert.True(worldFrame.Rotation.EpsilonEqual(roundTripFrame.Rotation, 1e-6));

            var localSample = new Vector3d(0.5, -1.5, 2.0);
            Vector3d rhSampleWorld = worldFrame.FromFrameP(localSample);
            Vector3d lhSampleUnity = ((Frame3d)unityFrame).FromFrameP(UnityHandedness.ConvertPosition(localSample, axis));
            Assert.True(UnityHandedness.ConvertPosition(rhSampleWorld - offset, axis).Distance(lhSampleUnity) < 1e-5);

            var f3f = new Frame3f(new Vector3f(1, 2, 3), new Quaternionf(Vector3f.AxisY, 25.0f));
            Frame3f f3fRt = UnityHandedness.ConvertFrame3(UnityHandedness.ConvertFrame3(f3f, axis), axis);
            Assert.Equal(f3f.Origin, f3fRt.Origin);
            Assert.Equal(f3f.Rotation, f3fRt.Rotation);

            // Bounds consistency (float & double, with and without OriginOffset, empty preservation)
            var boxf = new AxisAlignedBox3f(-1, -2, -3, 4, 5, 6);
            Assert.Equal(boxf, UnityHandedness.ConvertBounds(UnityHandedness.ConvertBounds(boxf, axis), axis));
            Assert.Equal(AxisAlignedBox3f.Empty, UnityHandedness.ConvertBounds(AxisAlignedBox3f.Empty, axis));

            var worldBox = new AxisAlignedBox3d(offset + new Vector3d(-2, -3, -4), offset + new Vector3d(5, 6, 7));
            Assert.Equal(worldBox, UnityHandedness.ConvertBounds(UnityHandedness.ConvertBounds(worldBox, axis), axis));
            AxisAlignedBox3f unityBox = UnityHandedness.ToUnityBounds(worldBox, offset, axis);
            Assert.True(unityBox.Min.x <= unityBox.Max.x && unityBox.Min.y <= unityBox.Max.y && unityBox.Min.z <= unityBox.Max.z);
            AxisAlignedBox3d roundTripBox = UnityHandedness.FromUnityBounds(unityBox, offset, axis);
            Assert.Equal(worldBox, roundTripBox);

            Assert.Equal(AxisAlignedBox3d.Empty, UnityHandedness.ConvertBounds(AxisAlignedBox3d.Empty, axis));
            Assert.Equal(AxisAlignedBox3d.Empty, UnityHandedness.ConvertBounds(AxisAlignedBox3d.Empty, offset, axis));
            Assert.Equal(AxisAlignedBox3f.Empty, UnityHandedness.ToUnityBounds(AxisAlignedBox3d.Empty, offset, axis));
            Assert.Equal(AxisAlignedBox3d.Empty, UnityHandedness.FromUnityBounds(AxisAlignedBox3f.Empty, offset, axis));

            // Ray consistency (float & double, with and without OriginOffset)
            var dir = new Vector3d(1, -2, 3).Normalized;
            var worldRay = new Ray3d(worldPos, dir);
            Ray3d ray3dRt = UnityHandedness.ConvertRay(UnityHandedness.ConvertRay(worldRay, axis), axis);
            Assert.Equal(worldRay.Origin, ray3dRt.Origin);
            Assert.Equal(worldRay.Direction, ray3dRt.Direction);

            Ray3d ray3dShifted = UnityHandedness.ConvertRay(worldRay, offset, axis);
            Assert.Equal(UnityHandedness.ConvertPosition(localPos, axis), ray3dShifted.Origin);

            var ray3f = new Ray3f(new Vector3f(1, 2, 3), new Vector3f(1, -2, 3).Normalized);
            Ray3f ray3fRt = UnityHandedness.ConvertRay(UnityHandedness.ConvertRay(ray3f, axis), axis);
            Assert.Equal(ray3f.Origin, ray3fRt.Origin);
            Assert.Equal(ray3f.Direction, ray3fRt.Direction);

            Ray3f unityRay = UnityHandedness.ToUnityRay(worldRay, offset, axis);
            Ray3d roundTripRay = UnityHandedness.FromUnityRay(unityRay, offset, axis);
            Assert.Equal(worldRay.Origin, roundTripRay.Origin);
            Assert.True(worldRay.Direction.Distance(roundTripRay.Direction) < 1e-6);
            Vector3d ptOnWorldRay = worldRay.PointAt(10.0);
            Vector3f ptOnUnityRay = unityRay.PointAt(10.0f);
            Assert.True(UnityHandedness.ToUnityPosition(ptOnWorldRay, offset, axis).Distance(ptOnUnityRay) < 1e-5f);
        }

        [Fact]
        public void ConvertBounds_Rejects_NaN()
        {
            var nanBoxF = new AxisAlignedBox3f(float.NaN, 0, 0, 1, 1, 1);
            var nanBoxD = new AxisAlignedBox3d(0, double.NaN, 0, 1, 1, 1);
            var nanOffset = new Vector3d(double.NaN, 0, 0);

            Assert.Throws<ArgumentException>(() => UnityHandedness.ConvertBounds(nanBoxF));
            Assert.Throws<ArgumentException>(() => UnityHandedness.ConvertBounds(nanBoxD));
            Assert.Throws<ArgumentException>(() => UnityHandedness.ConvertBounds(nanBoxD, Vector3d.Zero));
            Assert.Throws<ArgumentException>(() => UnityHandedness.ConvertBounds(AxisAlignedBox3d.UnitPositive, nanOffset));
            Assert.Throws<ArgumentException>(() => UnityHandedness.ToUnityBounds(nanBoxD, Vector3d.Zero));
            Assert.Throws<ArgumentException>(() => UnityHandedness.ToUnityBounds(AxisAlignedBox3d.UnitPositive, nanOffset));
            Assert.Throws<ArgumentException>(() => UnityHandedness.FromUnityBounds(nanBoxF, Vector3d.Zero));
            Assert.Throws<ArgumentException>(() => UnityHandedness.FromUnityBounds(AxisAlignedBox3f.UnitPositive, nanOffset));
        }

        [Fact]
        public void InvalidFlipAxis_ThrowsArgumentOutOfRangeException()
        {
            var invalid = (UnityHandednessFlipAxis)99;
            Assert.Throws<ArgumentOutOfRangeException>(() => UnityHandedness.ConvertPosition(Vector3f.One, invalid));
            Assert.Throws<ArgumentOutOfRangeException>(() => UnityHandedness.ConvertQuaternion(Quaterniond.Identity, invalid));
            Assert.Throws<ArgumentOutOfRangeException>(() => UnityHandedness.ConvertMatrix3(Matrix3d.Identity, invalid));
            Assert.Throws<ArgumentOutOfRangeException>(() => UnityHandedness.ConvertTangent(Vector4f.One, invalid));
            Assert.Throws<ArgumentOutOfRangeException>(() => UnityHandedness.ConvertBounds(AxisAlignedBox3d.UnitPositive, invalid));
        }
    }
}
