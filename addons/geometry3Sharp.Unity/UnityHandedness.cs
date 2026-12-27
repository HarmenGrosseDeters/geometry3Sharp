// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;

namespace g3
{
    /// <summary>
    /// Reflection axis used when converting between right-handed (<c>g3</c>) and left-handed (Unity) coordinate systems.
    /// </summary>
    public enum UnityHandednessFlipAxis
    {
        /// <summary>
        /// Negates the Z axis: <c>(x, y, z) -&gt; (x, y, -z)</c>. Matches Unity's +Z forward convention.
        /// </summary>
        NegateZ = 0,

        /// <summary>
        /// Negates the X axis: <c>(x, y, z) -&gt; (-x, y, z)</c>.
        /// </summary>
        NegateX = 1
    }

    /// <summary>
    /// Pure managed coordinate, normal, tangent, rotation, matrix, frame, bounds, and ray conversions between
    /// right-handed (<c>g3</c>) and left-handed (Unity) spaces, including double-precision <c>OriginOffset</c>
    /// overloads for UTM and other large-coordinate worlds.
    /// </summary>
    /// <remarks>
    /// Both <see cref="UnityHandednessFlipAxis.NegateZ"/> and <see cref="UnityHandednessFlipAxis.NegateX"/> are
    /// reflections <c>M = M^-1 = M^T</c> with <c>det(M) = -1</c>. Every unshifted <c>Convert*</c> operation is an
    /// exact involution, and rotation conversion applies <c>M * R * M</c> conjugation so
    /// <c>ConvertPosition(q * v) == ConvertQuaternion(q) * ConvertPosition(v)</c>.
    /// Arithmetic is unchecked (no clamping or float-range overflow checks); use <see cref="UnityMeshData"/> with
    /// <see cref="UnityMeshExportOptions.RejectNonFinite"/> when strict range validation is required.
    /// </remarks>
    public static class UnityHandedness
    {
        internal static void ValidateFlipAxis(UnityHandednessFlipAxis flipAxis)
        {
            if (flipAxis != UnityHandednessFlipAxis.NegateZ && flipAxis != UnityHandednessFlipAxis.NegateX)
                throw new ArgumentOutOfRangeException(nameof(flipAxis), flipAxis, "Unsupported handedness flip axis.");
        }

        private static bool HasNaN(AxisAlignedBox3f bounds)
        {
            return float.IsNaN(bounds.Min.x) || float.IsNaN(bounds.Min.y) || float.IsNaN(bounds.Min.z)
                || float.IsNaN(bounds.Max.x) || float.IsNaN(bounds.Max.y) || float.IsNaN(bounds.Max.z);
        }

        private static bool HasNaN(AxisAlignedBox3d bounds)
        {
            return double.IsNaN(bounds.Min.x) || double.IsNaN(bounds.Min.y) || double.IsNaN(bounds.Min.z)
                || double.IsNaN(bounds.Max.x) || double.IsNaN(bounds.Max.y) || double.IsNaN(bounds.Max.z);
        }

        /// <summary>
        /// Reflects a single-precision position across the specified handedness flip axis.
        /// </summary>
        public static Vector3f ConvertPosition(Vector3f position, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new Vector3f(position.x, position.y, -position.z)
                : new Vector3f(-position.x, position.y, position.z);
        }

        /// <summary>
        /// Reflects a double-precision position across the specified handedness flip axis.
        /// </summary>
        public static Vector3d ConvertPosition(Vector3d position, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new Vector3d(position.x, position.y, -position.z)
                : new Vector3d(-position.x, position.y, position.z);
        }

        /// <summary>
        /// Subtracts <paramref name="originOffset"/> in double precision and reflects across <paramref name="flipAxis"/>.
        /// Unchecked: callers are responsible for finite inputs and overflow-free offsets.
        /// </summary>
        public static Vector3d ConvertPosition(
            Vector3d position,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return ConvertPosition(position - originOffset, flipAxis);
        }

        /// <summary>
        /// Converts a double-precision right-handed world position to a single-precision Unity local position
        /// by subtracting <paramref name="originOffset"/> in double precision before reflecting and narrowing to <see cref="float"/>.
        /// Unchecked: values beyond <see cref="float.MaxValue"/> narrow to infinity without throwing.
        /// </summary>
        public static Vector3f ToUnityPosition(
            Vector3d worldPosition,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            Vector3d shifted = ConvertPosition(worldPosition - originOffset, flipAxis);
            return new Vector3f((float)shifted.x, (float)shifted.y, (float)shifted.z);
        }

        /// <summary>
        /// Converts a single-precision Unity local position back to a double-precision right-handed world position
        /// by reflecting first and adding <paramref name="originOffset"/> in double precision (unchecked).
        /// </summary>
        public static Vector3d FromUnityPosition(
            Vector3f unityPosition,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return ConvertPosition((Vector3d)unityPosition, flipAxis) + originOffset;
        }

        /// <summary>
        /// Reflects a single-precision surface normal across the specified handedness flip axis.
        /// Matches the geometric normal of triangles whose winding is simultaneously flipped by <see cref="FlipTriangleWinding"/>.
        /// </summary>
        public static Vector3f ConvertNormal(Vector3f normal, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return ConvertPosition(normal, flipAxis);
        }

        /// <summary>
        /// Reflects a double-precision surface normal across the specified handedness flip axis.
        /// </summary>
        public static Vector3d ConvertNormal(Vector3d normal, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return ConvertPosition(normal, flipAxis);
        }

        /// <summary>
        /// Converts a Unity-style tangent <c>(tx, ty, tz, w)</c> across the specified handedness flip axis.
        /// Reflects <c>(tx, ty, tz)</c> and negates <c>w</c> so <c>cross(normal, tangent.xyz) * tangent.w</c>
        /// keeps the reflected bitangent direction.
        /// </summary>
        public static Vector4f ConvertTangent(Vector4f tangent, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new Vector4f(tangent.x, tangent.y, -tangent.z, -tangent.w)
                : new Vector4f(-tangent.x, tangent.y, tangent.z, -tangent.w);
        }

        /// <summary>
        /// Converts a single-precision rotation quaternion by exact <c>M * R * M</c> conjugation:
        /// <c>(-x, -y, z, w)</c> for <see cref="UnityHandednessFlipAxis.NegateZ"/> and
        /// <c>(x, -y, -z, w)</c> for <see cref="UnityHandednessFlipAxis.NegateX"/>.
        /// </summary>
        public static Quaternionf ConvertQuaternion(Quaternionf rotation, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new Quaternionf(-rotation.x, -rotation.y, rotation.z, rotation.w)
                : new Quaternionf(rotation.x, -rotation.y, -rotation.z, rotation.w);
        }

        /// <summary>
        /// Converts a double-precision rotation quaternion by exact <c>M * R * M</c> conjugation:
        /// <c>(-x, -y, z, w)</c> for <see cref="UnityHandednessFlipAxis.NegateZ"/> and
        /// <c>(x, -y, -z, w)</c> for <see cref="UnityHandednessFlipAxis.NegateX"/>.
        /// </summary>
        public static Quaterniond ConvertQuaternion(Quaterniond rotation, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new Quaterniond(-rotation.x, -rotation.y, rotation.z, rotation.w)
                : new Quaterniond(rotation.x, -rotation.y, -rotation.z, rotation.w);
        }

        /// <summary>
        /// Conjugates a single-precision 3x3 matrix by the reflection matrix <c>M</c> (<c>M * matrix * M</c>).
        /// </summary>
        public static Matrix3f ConvertMatrix3(Matrix3f matrix, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new Matrix3f(
                     matrix.Row0.x,  matrix.Row0.y, -matrix.Row0.z,
                     matrix.Row1.x,  matrix.Row1.y, -matrix.Row1.z,
                    -matrix.Row2.x, -matrix.Row2.y,  matrix.Row2.z)
                : new Matrix3f(
                     matrix.Row0.x, -matrix.Row0.y, -matrix.Row0.z,
                    -matrix.Row1.x,  matrix.Row1.y,  matrix.Row1.z,
                    -matrix.Row2.x,  matrix.Row2.y,  matrix.Row2.z);
        }

        /// <summary>
        /// Conjugates a double-precision 3x3 matrix by the reflection matrix <c>M</c> (<c>M * matrix * M</c>).
        /// </summary>
        public static Matrix3d ConvertMatrix3(Matrix3d matrix, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new Matrix3d(
                     matrix.Row0.x,  matrix.Row0.y, -matrix.Row0.z,
                     matrix.Row1.x,  matrix.Row1.y, -matrix.Row1.z,
                    -matrix.Row2.x, -matrix.Row2.y,  matrix.Row2.z)
                : new Matrix3d(
                     matrix.Row0.x, -matrix.Row0.y, -matrix.Row0.z,
                    -matrix.Row1.x,  matrix.Row1.y,  matrix.Row1.z,
                    -matrix.Row2.x,  matrix.Row2.y,  matrix.Row2.z);
        }

        /// <summary>
        /// Converts a single-precision coordinate frame across the specified handedness flip axis.
        /// </summary>
        public static Frame3f ConvertFrame3(Frame3f frame, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return new Frame3f(
                ConvertPosition(frame.Origin, flipAxis),
                ConvertQuaternion(frame.Rotation, flipAxis));
        }

        /// <summary>
        /// Converts a double-precision coordinate frame across the specified handedness flip axis.
        /// </summary>
        public static Frame3d ConvertFrame3(Frame3d frame, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return new Frame3d(
                ConvertPosition(frame.Origin, flipAxis),
                ConvertQuaternion(frame.Rotation, flipAxis));
        }

        /// <summary>
        /// Subtracts <paramref name="originOffset"/> from <paramref name="frame"/>'s origin in double precision
        /// and converts both origin and rotation across <paramref name="flipAxis"/> (unchecked).
        /// </summary>
        public static Frame3d ConvertFrame3(
            Frame3d frame,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return new Frame3d(
                ConvertPosition(frame.Origin, originOffset, flipAxis),
                ConvertQuaternion(frame.Rotation, flipAxis));
        }

        /// <summary>
        /// Converts a double-precision right-handed frame to a single-precision Unity frame relative to <paramref name="originOffset"/>
        /// (unchecked narrowing to <see cref="float"/>).
        /// </summary>
        public static Frame3f ToUnityFrame3(
            Frame3d worldFrame,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            Quaterniond q = ConvertQuaternion(worldFrame.Rotation, flipAxis);
            return new Frame3f(
                ToUnityPosition(worldFrame.Origin, originOffset, flipAxis),
                new Quaternionf((float)q.x, (float)q.y, (float)q.z, (float)q.w));
        }

        /// <summary>
        /// Converts a single-precision Unity frame back to a double-precision right-handed world frame using <paramref name="originOffset"/>
        /// (unchecked).
        /// </summary>
        public static Frame3d FromUnityFrame3(
            Frame3f unityFrame,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            Quaternionf q = ConvertQuaternion(unityFrame.Rotation, flipAxis);
            return new Frame3d(
                FromUnityPosition(unityFrame.Origin, originOffset, flipAxis),
                new Quaterniond(q.x, q.y, q.z, q.w));
        }

        /// <summary>
        /// Converts a single-precision axis-aligned bounding box across <paramref name="flipAxis"/>, preserving empty boxes
        /// and rejecting <c>NaN</c> coordinates.
        /// </summary>
        public static AxisAlignedBox3f ConvertBounds(AxisAlignedBox3f bounds, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            if (HasNaN(bounds))
                throw new ArgumentException("Bounds contain NaN.", nameof(bounds));
            if (bounds.Min.x > bounds.Max.x || bounds.Min.y > bounds.Max.y || bounds.Min.z > bounds.Max.z)
                return AxisAlignedBox3f.Empty;

            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new AxisAlignedBox3f(bounds.Min.x, bounds.Min.y, -bounds.Max.z, bounds.Max.x, bounds.Max.y, -bounds.Min.z)
                : new AxisAlignedBox3f(-bounds.Max.x, bounds.Min.y, bounds.Min.z, -bounds.Min.x, bounds.Max.y, bounds.Max.z);
        }

        /// <summary>
        /// Converts a double-precision axis-aligned bounding box across <paramref name="flipAxis"/>, preserving empty boxes
        /// and rejecting <c>NaN</c> coordinates.
        /// </summary>
        public static AxisAlignedBox3d ConvertBounds(AxisAlignedBox3d bounds, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            if (HasNaN(bounds))
                throw new ArgumentException("Bounds contain NaN.", nameof(bounds));
            if (bounds.Min.x > bounds.Max.x || bounds.Min.y > bounds.Max.y || bounds.Min.z > bounds.Max.z)
                return AxisAlignedBox3d.Empty;

            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new AxisAlignedBox3d(bounds.Min.x, bounds.Min.y, -bounds.Max.z, bounds.Max.x, bounds.Max.y, -bounds.Min.z)
                : new AxisAlignedBox3d(-bounds.Max.x, bounds.Min.y, bounds.Min.z, -bounds.Min.x, bounds.Max.y, bounds.Max.z);
        }

        /// <summary>
        /// Subtracts <paramref name="originOffset"/> in double precision and converts <paramref name="bounds"/> across <paramref name="flipAxis"/>
        /// (rejects <c>NaN</c>; arithmetic is otherwise unchecked).
        /// </summary>
        public static AxisAlignedBox3d ConvertBounds(
            AxisAlignedBox3d bounds,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            if (HasNaN(bounds))
                throw new ArgumentException("Bounds contain NaN.", nameof(bounds));
            if (double.IsNaN(originOffset.x) || double.IsNaN(originOffset.y) || double.IsNaN(originOffset.z))
                throw new ArgumentException("OriginOffset contains NaN.", nameof(originOffset));
            if (bounds.Min.x > bounds.Max.x || bounds.Min.y > bounds.Max.y || bounds.Min.z > bounds.Max.z)
                return AxisAlignedBox3d.Empty;

            Vector3d min = bounds.Min - originOffset;
            Vector3d max = bounds.Max - originOffset;
            return flipAxis == UnityHandednessFlipAxis.NegateZ
                ? new AxisAlignedBox3d(min.x, min.y, -max.z, max.x, max.y, -min.z)
                : new AxisAlignedBox3d(-max.x, min.y, min.z, -min.x, max.y, max.z);
        }

        /// <summary>
        /// Converts double-precision right-handed bounds to single-precision Unity bounds relative to <paramref name="originOffset"/>
        /// (rejects <c>NaN</c>; narrowing to <see cref="float"/> is otherwise unchecked).
        /// </summary>
        public static AxisAlignedBox3f ToUnityBounds(
            AxisAlignedBox3d worldBounds,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            if (HasNaN(worldBounds))
                throw new ArgumentException("Bounds contain NaN.", nameof(worldBounds));
            if (double.IsNaN(originOffset.x) || double.IsNaN(originOffset.y) || double.IsNaN(originOffset.z))
                throw new ArgumentException("OriginOffset contains NaN.", nameof(originOffset));
            if (worldBounds.Min.x > worldBounds.Max.x || worldBounds.Min.y > worldBounds.Max.y || worldBounds.Min.z > worldBounds.Max.z)
                return AxisAlignedBox3f.Empty;

            AxisAlignedBox3d converted = ConvertBounds(worldBounds, originOffset, flipAxis);
            return new AxisAlignedBox3f(
                (float)converted.Min.x, (float)converted.Min.y, (float)converted.Min.z,
                (float)converted.Max.x, (float)converted.Max.y, (float)converted.Max.z);
        }

        /// <summary>
        /// Converts single-precision Unity bounds back to double-precision right-handed world bounds using <paramref name="originOffset"/>
        /// (rejects <c>NaN</c>; arithmetic is otherwise unchecked).
        /// </summary>
        public static AxisAlignedBox3d FromUnityBounds(
            AxisAlignedBox3f unityBounds,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            ValidateFlipAxis(flipAxis);
            if (HasNaN(unityBounds))
                throw new ArgumentException("Bounds contain NaN.", nameof(unityBounds));
            if (double.IsNaN(originOffset.x) || double.IsNaN(originOffset.y) || double.IsNaN(originOffset.z))
                throw new ArgumentException("OriginOffset contains NaN.", nameof(originOffset));
            if (unityBounds.Min.x > unityBounds.Max.x || unityBounds.Min.y > unityBounds.Max.y || unityBounds.Min.z > unityBounds.Max.z)
                return AxisAlignedBox3d.Empty;

            AxisAlignedBox3d rhLocal = ConvertBounds(
                new AxisAlignedBox3d(
                    unityBounds.Min.x, unityBounds.Min.y, unityBounds.Min.z,
                    unityBounds.Max.x, unityBounds.Max.y, unityBounds.Max.z),
                flipAxis);
            return new AxisAlignedBox3d(rhLocal.Min + originOffset, rhLocal.Max + originOffset);
        }

        /// <summary>
        /// Converts a single-precision ray across <paramref name="flipAxis"/>.
        /// </summary>
        public static Ray3f ConvertRay(Ray3f ray, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return new Ray3f(
                ConvertPosition(ray.Origin, flipAxis),
                ConvertNormal(ray.Direction, flipAxis),
                bIsNormalized: true);
        }

        /// <summary>
        /// Converts a double-precision ray across <paramref name="flipAxis"/>.
        /// </summary>
        public static Ray3d ConvertRay(Ray3d ray, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return new Ray3d(
                ConvertPosition(ray.Origin, flipAxis),
                ConvertNormal(ray.Direction, flipAxis),
                bIsNormalized: true);
        }

        /// <summary>
        /// Subtracts <paramref name="originOffset"/> from <paramref name="ray"/>'s origin in double precision
        /// and converts origin and direction across <paramref name="flipAxis"/>.
        /// </summary>
        public static Ray3d ConvertRay(
            Ray3d ray,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return new Ray3d(
                ConvertPosition(ray.Origin, originOffset, flipAxis),
                ConvertNormal(ray.Direction, flipAxis),
                bIsNormalized: true);
        }

        /// <summary>
        /// Converts a double-precision right-handed ray to a single-precision Unity ray relative to <paramref name="originOffset"/>.
        /// </summary>
        public static Ray3f ToUnityRay(
            Ray3d worldRay,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            Vector3d dir = ConvertNormal(worldRay.Direction, flipAxis);
            return new Ray3f(
                ToUnityPosition(worldRay.Origin, originOffset, flipAxis),
                new Vector3f((float)dir.x, (float)dir.y, (float)dir.z),
                bIsNormalized: false);
        }

        /// <summary>
        /// Converts a single-precision Unity ray back to a double-precision right-handed world ray using <paramref name="originOffset"/>.
        /// </summary>
        public static Ray3d FromUnityRay(
            Ray3f unityRay,
            Vector3d originOffset,
            UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
        {
            return new Ray3d(
                FromUnityPosition(unityRay.Origin, originOffset, flipAxis),
                ConvertNormal((Vector3d)unityRay.Direction, flipAxis),
                bIsNormalized: false);
        }

        /// <summary>
        /// Reverses triangle winding from <c>(a, b, c)</c> to <c>(a, c, b)</c> so reflected triangles keep outward orientation
        /// and preserve signed volume.
        /// </summary>
        public static Index3i FlipTriangleWinding(Index3i triangle)
        {
            return new Index3i(triangle.a, triangle.c, triangle.b);
        }

        /// <summary>
        /// Converts texture coordinates, optionally flipping the V coordinate (<c>1 - v</c>).
        /// </summary>
        public static Vector2f ConvertUV(Vector2f uv, bool flipV)
        {
            return flipV ? new Vector2f(uv.x, 1.0f - uv.y) : uv;
        }
    }
}
