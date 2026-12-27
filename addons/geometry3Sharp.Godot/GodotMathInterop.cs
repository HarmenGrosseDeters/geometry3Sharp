// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using Godot;

namespace g3
{
    /// <summary>
    /// Bidirectional conversions between geometry3Sharp math/color structs and Godot 4 value types.
    /// Single-precision conversions (<c>float</c> ↔ <c>float</c>) and widening conversions (<c>float</c> → <c>double</c>)
    /// are lossless; narrowing conversions (<c>double</c> → <c>float</c>) round to nearest IEEE-754 single.
    /// Use the <c>originOffset</c> overloads for UTM or large world coordinates so subtraction happens in <c>double</c>
    /// before narrowing to Godot's single-precision types.
    /// </summary>
    public static class GodotMathInterop
    {
        // --- Vector2 ---

        /// <summary>Convert a single-precision 2D vector to <see cref="Vector2"/>.</summary>
        public static Vector2 ToGodot(this Vector2f v) => new Vector2(v.x, v.y);

        /// <summary>Convert a double-precision 2D vector to <see cref="Vector2"/> (explicitly narrowing to <c>float</c>).</summary>
        public static Vector2 ToGodot(this Vector2d v) => new Vector2((float)v.x, (float)v.y);

        /// <summary>
        /// Shift a double-precision 2D point by <paramref name="originOffset"/> in <c>double</c> precision,
        /// optionally negate Y for Godot's Y-down 2D canvas, and narrow to <see cref="Vector2"/>.
        /// </summary>
        public static Vector2 ToGodot(this Vector2d v, Vector2d originOffset, bool flipY = false)
        {
            double x = v.x - originOffset.x;
            double y = v.y - originOffset.y;
            return new Vector2((float)x, (float)(flipY ? -y : y));
        }

        /// <summary>Convert a <see cref="Vector2"/> to <see cref="Vector2f"/>.</summary>
        public static Vector2f ToG3f(this Vector2 v) => new Vector2f(v.X, v.Y);

        /// <summary>Convert a <see cref="Vector2"/> to <see cref="Vector2d"/> (lossless widening).</summary>
        public static Vector2d ToG3d(this Vector2 v) => new Vector2d(v.X, v.Y);

        /// <summary>
        /// Convert a Godot <see cref="Vector2"/> back to world-space <see cref="Vector2d"/>,
        /// optionally un-flipping Y and adding <paramref name="originOffset"/> in <c>double</c> precision.
        /// </summary>
        public static Vector2d ToG3d(this Vector2 v, Vector2d originOffset, bool flipY = false)
        {
            double x = (double)v.X + originOffset.x;
            double y = (flipY ? -(double)v.Y : (double)v.Y) + originOffset.y;
            return new Vector2d(x, y);
        }

        // --- Vector3 ---

        /// <summary>Convert a single-precision 3D vector to <see cref="Vector3"/>.</summary>
        public static Vector3 ToGodot(this Vector3f v) => new Vector3(v.x, v.y, v.z);

        /// <summary>Convert a double-precision 3D vector to <see cref="Vector3"/> (explicitly narrowing to <c>float</c>).</summary>
        public static Vector3 ToGodot(this Vector3d v) => new Vector3((float)v.x, (float)v.y, (float)v.z);

        /// <summary>
        /// Shift a double-precision 3D point by <paramref name="originOffset"/> in <c>double</c> precision
        /// (preserving precision for UTM / large world coordinates) and narrow to <see cref="Vector3"/>.
        /// </summary>
        public static Vector3 ToGodot(this Vector3d v, Vector3d originOffset)
            => new Vector3((float)(v.x - originOffset.x), (float)(v.y - originOffset.y), (float)(v.z - originOffset.z));

        /// <summary>Convert a <see cref="Vector3"/> to <see cref="Vector3f"/>.</summary>
        public static Vector3f ToG3f(this Vector3 v) => new Vector3f(v.X, v.Y, v.Z);

        /// <summary>Convert a <see cref="Vector3"/> to <see cref="Vector3d"/> (lossless widening).</summary>
        public static Vector3d ToG3d(this Vector3 v) => new Vector3d(v.X, v.Y, v.Z);

        /// <summary>Convert a local Godot <see cref="Vector3"/> back to world-space <see cref="Vector3d"/> by adding <paramref name="originOffset"/> in <c>double</c>.</summary>
        public static Vector3d ToG3d(this Vector3 v, Vector3d originOffset)
            => new Vector3d((double)v.X + originOffset.x, (double)v.Y + originOffset.y, (double)v.Z + originOffset.z);

        // --- Vector4 ---

        /// <summary>Convert a single-precision 4D vector to <see cref="Vector4"/>.</summary>
        public static Vector4 ToGodot(this Vector4f v) => new Vector4(v.x, v.y, v.z, v.w);

        /// <summary>Convert a double-precision 4D vector to <see cref="Vector4"/> (explicitly narrowing to <c>float</c>).</summary>
        public static Vector4 ToGodot(this Vector4d v) => new Vector4((float)v.x, (float)v.y, (float)v.z, (float)v.w);

        /// <summary>Convert a <see cref="Vector4"/> to <see cref="Vector4f"/>.</summary>
        public static Vector4f ToG3f(this Vector4 v) => new Vector4f(v.X, v.Y, v.Z, v.W);

        /// <summary>Convert a <see cref="Vector4"/> to <see cref="Vector4d"/> (lossless widening).</summary>
        public static Vector4d ToG3d(this Vector4 v) => new Vector4d(v.X, v.Y, v.Z, v.W);

        // --- Quaternion ---

        /// <summary>Convert a single-precision quaternion (<c>x, y, z, w</c>) to <see cref="Quaternion"/>.</summary>
        public static Quaternion ToGodot(this Quaternionf q) => new Quaternion(q.x, q.y, q.z, q.w);

        /// <summary>Convert a double-precision quaternion (<c>x, y, z, w</c>) to <see cref="Quaternion"/> (explicitly narrowing to <c>float</c>).</summary>
        public static Quaternion ToGodot(this Quaterniond q) => new Quaternion((float)q.x, (float)q.y, (float)q.z, (float)q.w);

        /// <summary>Convert a <see cref="Quaternion"/> to <see cref="Quaternionf"/>.</summary>
        public static Quaternionf ToG3f(this Quaternion q) => new Quaternionf(q.X, q.Y, q.Z, q.W);

        /// <summary>Convert a <see cref="Quaternion"/> to <see cref="Quaterniond"/> (lossless widening).</summary>
        public static Quaterniond ToG3d(this Quaternion q) => new Quaterniond(q.X, q.Y, q.Z, q.W);

        // --- Matrix3 / Basis ---

        /// <summary>
        /// Convert a <see cref="Matrix3f"/> to a Godot <see cref="Basis"/> using column vectors.
        /// Both multiply column vectors on the right (<c>basis * v = v.X * Column0 + v.Y * Column1 + v.Z * Column2</c>).
        /// </summary>
        public static Basis ToGodot(this Matrix3f m)
            => new Basis(m.Column(0).ToGodot(), m.Column(1).ToGodot(), m.Column(2).ToGodot());

        /// <summary>
        /// Convert a <see cref="Matrix3d"/> to a Godot <see cref="Basis"/> using column vectors (explicitly narrowing to <c>float</c>).
        /// </summary>
        public static Basis ToGodot(this Matrix3d m)
            => new Basis(m.Column(0).ToGodot(), m.Column(1).ToGodot(), m.Column(2).ToGodot());

        /// <summary>Convert a Godot <see cref="Basis"/> to <see cref="Matrix3f"/> preserving column vectors.</summary>
        public static Matrix3f ToMatrix3f(this Basis b)
            => new Matrix3f(b.Column0.ToG3f(), b.Column1.ToG3f(), b.Column2.ToG3f(), bRows: false);

        /// <summary>Convert a Godot <see cref="Basis"/> to <see cref="Matrix3d"/> preserving column vectors (lossless widening).</summary>
        public static Matrix3d ToMatrix3d(this Basis b)
            => new Matrix3d(b.Column0.ToG3d(), b.Column1.ToG3d(), b.Column2.ToG3d(), bRows: false);

        // --- Frame3 / Transform3D ---

        /// <summary>
        /// Convert a <see cref="Frame3f"/> to a Godot <see cref="Transform3D"/> such that
        /// <c>transform * v</c> matches <c>frame.FromFrameP(v)</c>.
        /// </summary>
        public static Transform3D ToGodot(this Frame3f f)
            => new Transform3D(new Basis(f.X.ToGodot(), f.Y.ToGodot(), f.Z.ToGodot()), f.Origin.ToGodot());

        /// <summary>
        /// Convert a <see cref="Frame3d"/> to a Godot <see cref="Transform3D"/> (explicitly narrowing to <c>float</c>),
        /// optionally subtracting <paramref name="originOffset"/> from <see cref="Frame3d.Origin"/> in <c>double</c> precision.
        /// </summary>
        public static Transform3D ToGodot(this Frame3d f, Vector3d originOffset = default)
            => new Transform3D(new Basis(f.X.ToGodot(), f.Y.ToGodot(), f.Z.ToGodot()), f.Origin.ToGodot(originOffset));

        /// <summary>
        /// Convert a Godot <see cref="Transform3D"/> to a rigid <see cref="Frame3f"/>.
        /// Orthonormalizes the basis before extracting the quaternion so uniform scale or minor float drift is tolerated.
        /// </summary>
        public static Frame3f ToFrame3f(this Transform3D t)
        {
            Basis ortho = t.Basis.Orthonormalized();
            return new Frame3f(t.Origin.ToG3f(), ortho.GetRotationQuaternion().ToG3f());
        }

        /// <summary>
        /// Convert a Godot <see cref="Transform3D"/> to a rigid <see cref="Frame3d"/>, optionally adding
        /// <paramref name="originOffset"/> to <see cref="Transform3D.Origin"/> in <c>double</c> precision.
        /// Orthonormalizes the basis before extracting the quaternion.
        /// </summary>
        public static Frame3d ToFrame3d(this Transform3D t, Vector3d originOffset = default)
        {
            Basis ortho = t.Basis.Orthonormalized();
            return new Frame3d(t.Origin.ToG3d(originOffset), ortho.GetRotationQuaternion().ToG3d());
        }

        // --- AxisAlignedBox2 / Rect2 ---

        /// <summary>
        /// Convert an <see cref="AxisAlignedBox2f"/> to a Godot <see cref="Rect2"/>.
        /// Returns <c>default</c> (zero rect at origin) if the box is empty (<c>Max &lt; Min</c> on either axis).
        /// </summary>
        public static Rect2 ToGodot(this AxisAlignedBox2f box)
        {
            if (box.Max.x < box.Min.x || box.Max.y < box.Min.y)
                return default;
            return new Rect2(box.Min.x, box.Min.y, box.Max.x - box.Min.x, box.Max.y - box.Min.y);
        }

        /// <summary>
        /// Convert an <see cref="AxisAlignedBox2d"/> to a Godot <see cref="Rect2"/>, subtracting
        /// <paramref name="originOffset"/> and computing size in <c>double</c> before narrowing to <c>float</c>.
        /// Returns <c>default</c> (zero rect at origin) if the box is empty (<c>Max &lt; Min</c> on either axis).
        /// </summary>
        public static Rect2 ToGodot(this AxisAlignedBox2d box, Vector2d originOffset = default, bool flipY = false)
        {
            if (box.Max.x < box.Min.x || box.Max.y < box.Min.y)
                return default;
            double minX = box.Min.x - originOffset.x;
            double width = box.Max.x - box.Min.x;
            double height = box.Max.y - box.Min.y;
            double minY = flipY ? -(box.Max.y - originOffset.y) : (box.Min.y - originOffset.y);
            return new Rect2((float)minX, (float)minY, (float)width, (float)height);
        }

        /// <summary>Convert a Godot <see cref="Rect2"/> to <see cref="AxisAlignedBox2f"/> (handling negative sizes via min/max ordering).</summary>
        public static AxisAlignedBox2f ToG3f(this Rect2 r)
            => new AxisAlignedBox2f(r.Position.ToG3f(), r.End.ToG3f());

        /// <summary>
        /// Convert a Godot <see cref="Rect2"/> to <see cref="AxisAlignedBox2d"/>, optionally un-flipping Y
        /// and adding <paramref name="originOffset"/> in <c>double</c> precision.
        /// </summary>
        public static AxisAlignedBox2d ToG3d(this Rect2 r, Vector2d originOffset = default, bool flipY = false)
        {
            Vector2d p0 = r.Position.ToG3d(originOffset, flipY);
            Vector2d p1 = r.End.ToG3d(originOffset, flipY);
            return new AxisAlignedBox2d(p0, p1);
        }

        // --- AxisAlignedBox3 / Aabb ---

        /// <summary>
        /// Convert an <see cref="AxisAlignedBox3f"/> to a Godot <see cref="Aabb"/>.
        /// Returns <c>default</c> (zero box at origin) if the box is empty (<c>Max &lt; Min</c> on any axis).
        /// </summary>
        public static Aabb ToGodot(this AxisAlignedBox3f box)
        {
            if (box.Max.x < box.Min.x || box.Max.y < box.Min.y || box.Max.z < box.Min.z)
                return default;
            return new Aabb(box.Min.ToGodot(), (box.Max - box.Min).ToGodot());
        }

        /// <summary>
        /// Convert an <see cref="AxisAlignedBox3d"/> to a Godot <see cref="Aabb"/>, subtracting
        /// <paramref name="originOffset"/> and computing size in <c>double</c> before narrowing to <c>float</c>.
        /// Returns <c>default</c> (zero box at origin) if the box is empty (<c>Max &lt; Min</c> on any axis).
        /// </summary>
        public static Aabb ToGodot(this AxisAlignedBox3d box, Vector3d originOffset = default)
        {
            if (box.Max.x < box.Min.x || box.Max.y < box.Min.y || box.Max.z < box.Min.z)
                return default;
            Vector3 pos = box.Min.ToGodot(originOffset);
            Vector3 size = new Vector3(
                (float)(box.Max.x - box.Min.x),
                (float)(box.Max.y - box.Min.y),
                (float)(box.Max.z - box.Min.z));
            return new Aabb(pos, size);
        }

        /// <summary>Convert a Godot <see cref="Aabb"/> to <see cref="AxisAlignedBox3f"/> (handling negative sizes via min/max ordering).</summary>
        public static AxisAlignedBox3f ToG3f(this Aabb box)
            => new AxisAlignedBox3f(box.Position.ToG3f(), box.End.ToG3f());

        /// <summary>
        /// Convert a Godot <see cref="Aabb"/> to <see cref="AxisAlignedBox3d"/>, optionally adding
        /// <paramref name="originOffset"/> in <c>double</c> precision.
        /// </summary>
        public static AxisAlignedBox3d ToG3d(this Aabb box, Vector3d originOffset = default)
            => new AxisAlignedBox3d(box.Position.ToG3d(originOffset), box.End.ToG3d(originOffset));

        // --- Plane3 / Plane ---

        /// <summary>
        /// Convert a <see cref="Plane3f"/> to a Godot <see cref="Plane"/>.
        /// Both conventions satisfy <c>Normal · p = D</c> (<c>DistanceTo(p) = Normal · p - D</c>).
        /// </summary>
        public static Plane ToGodot(this Plane3f p)
            => new Plane(p.Normal.ToGodot(), p.Constant);

        /// <summary>
        /// Convert a <see cref="Plane3d"/> to a Godot <see cref="Plane"/>, optionally shifting the plane by
        /// <paramref name="originOffset"/> (<c>d_local = Constant - Normal · originOffset</c>) in <c>double</c>
        /// precision before narrowing to <c>float</c>.
        /// </summary>
        public static Plane ToGodot(this Plane3d p, Vector3d originOffset = default)
        {
            double dLocal = p.Constant - p.Normal.Dot(originOffset);
            return new Plane(p.Normal.ToGodot(), (float)dLocal);
        }

        /// <summary>Convert a Godot <see cref="Plane"/> to <see cref="Plane3f"/>.</summary>
        public static Plane3f ToG3f(this Plane p)
            => new Plane3f(p.Normal.ToG3f(), p.D);

        /// <summary>
        /// Convert a Godot <see cref="Plane"/> to <see cref="Plane3d"/>, optionally shifting from local space
        /// back to world space (<c>Constant = D + Normal · originOffset</c>) in <c>double</c> precision.
        /// </summary>
        public static Plane3d ToG3d(this Plane p, Vector3d originOffset = default)
        {
            Vector3d n = p.Normal.ToG3d();
            double c = (double)p.D + n.Dot(originOffset);
            return new Plane3d(n, c);
        }

        // --- Color ---

        /// <summary>Convert a floating-point RGBA <see cref="Colorf"/> to a Godot <see cref="Color"/>.</summary>
        public static Color ToGodot(this Colorf c) => new Color(c.r, c.g, c.b, c.a);

        /// <summary>Convert an 8-bit RGBA <see cref="Colorb"/> to a Godot <see cref="Color"/>.</summary>
        public static Color ToGodot(this Colorb c) => Color.Color8(c.r, c.g, c.b, c.a);

        /// <summary>Convert a Godot <see cref="Color"/> to <see cref="Colorf"/>.</summary>
        public static Colorf ToColorf(this Color c) => new Colorf(c.R, c.G, c.B, c.A);

        /// <summary>Convert a Godot <see cref="Color"/> to <see cref="Colorb"/> (clamped to [0, 255], rounded away from zero).</summary>
        public static Colorb ToColorb(this Color c) => new Colorb(c.R, c.G, c.B, c.A);
    }
}
