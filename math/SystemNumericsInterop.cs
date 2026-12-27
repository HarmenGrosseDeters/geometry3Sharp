#if NET8_0_OR_GREATER
#nullable enable

using System;
using System.Runtime.InteropServices;

namespace g3
{
    /// <summary>
    /// Interoperability helpers between <c>g3</c> math types and <see cref="System.Numerics"/> SIMD types on .NET 8+.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Sign convention for planes:</b> <see cref="Plane3f"/> and <see cref="Plane3d"/> store
    /// <c>Dot(Normal, P) - Constant = 0</c>, whereas <see cref="System.Numerics.Plane"/> stores
    /// <c>Dot(Normal, P) + D = 0</c>. Conversions negate the offset (<c>D = -Constant</c> and <c>Constant = -D</c>)
    /// so signed distances agree on both sides of the plane.
    /// </para>
    /// <para>
    /// <b>Row- vs. column-vector convention for matrices and frames:</b> <see cref="Matrix3f"/>, <see cref="Matrix3d"/>,
    /// <see cref="Frame3f"/>, and <see cref="Frame3d"/> use column vectors (<c>M * v</c> and <c>R * v + Origin</c>),
    /// whereas <see cref="System.Numerics.Matrix4x4"/> uses row vectors (<c>Vector3.Transform(v, M) = v * M</c> with
    /// translation in <c>M41..M43</c>). <c>ToMatrix4x4()</c> therefore transposes the 3x3 linear part so that
    /// <c>M11..M13</c>, <c>M21..M23</c>, <c>M31..M33</c> hold the X, Y, Z basis axes and <c>M41..M43</c> holds the
    /// translation. Matrix multiplication order reverses accordingly: <c>f2.FromFrameP(f1.FromFrameP(p))</c> matches
    /// <c>Vector3.Transform(p, f1.ToMatrix4x4() * f2.ToMatrix4x4())</c>.
    /// </para>
    /// </remarks>
    public static class SystemNumericsInterop
    {
        // --- Vectors (float <-> System.Numerics) ---

        /// <summary>Converts a <see cref="Vector2f"/> to a <see cref="System.Numerics.Vector2"/>.</summary>
        public static System.Numerics.Vector2 ToNumerics(this Vector2f v)
        {
            return new System.Numerics.Vector2(v.x, v.y);
        }

        /// <summary>Converts a <see cref="System.Numerics.Vector2"/> to a <see cref="Vector2f"/>.</summary>
        public static Vector2f ToG3(this System.Numerics.Vector2 v)
        {
            return new Vector2f(v.X, v.Y);
        }

        /// <summary>Converts a <see cref="Vector3f"/> to a <see cref="System.Numerics.Vector3"/>.</summary>
        public static System.Numerics.Vector3 ToNumerics(this Vector3f v)
        {
            return new System.Numerics.Vector3(v.x, v.y, v.z);
        }

        /// <summary>Converts a <see cref="System.Numerics.Vector3"/> to a <see cref="Vector3f"/>.</summary>
        public static Vector3f ToG3(this System.Numerics.Vector3 v)
        {
            return new Vector3f(v.X, v.Y, v.Z);
        }

        /// <summary>Converts a <see cref="Vector4f"/> to a <see cref="System.Numerics.Vector4"/>.</summary>
        public static System.Numerics.Vector4 ToNumerics(this Vector4f v)
        {
            return new System.Numerics.Vector4(v.x, v.y, v.z, v.w);
        }

        /// <summary>Converts a <see cref="System.Numerics.Vector4"/> to a <see cref="Vector4f"/>.</summary>
        public static Vector4f ToG3(this System.Numerics.Vector4 v)
        {
            return new Vector4f(v.X, v.Y, v.Z, v.W);
        }

        // --- Vectors (double <-> System.Numerics, with optional origin offset) ---

        /// <summary>
        /// Explicitly narrows a <see cref="Vector2d"/> to a <see cref="System.Numerics.Vector2"/>.
        /// For large coordinates (such as UTM), use <see cref="ToNumerics(Vector2d, Vector2d)"/> to shift in double
        /// precision before narrowing.
        /// </summary>
        public static System.Numerics.Vector2 ToNumerics(this Vector2d v)
        {
            return new System.Numerics.Vector2((float)v.x, (float)v.y);
        }

        /// <summary>
        /// Subtracts <paramref name="originOffset"/> from <paramref name="v"/> in double precision before narrowing
        /// to <see cref="System.Numerics.Vector2"/>, preserving sub-millimetre precision at large world coordinates.
        /// </summary>
        public static System.Numerics.Vector2 ToNumerics(this Vector2d v, Vector2d originOffset)
        {
            return new System.Numerics.Vector2((float)(v.x - originOffset.x), (float)(v.y - originOffset.y));
        }

        /// <summary>Widens a <see cref="System.Numerics.Vector2"/> to a <see cref="Vector2d"/>.</summary>
        public static Vector2d ToG3Double(this System.Numerics.Vector2 v)
        {
            return new Vector2d(v.X, v.Y);
        }

        /// <summary>
        /// Widens a local <see cref="System.Numerics.Vector2"/> to double precision and adds
        /// <paramref name="originOffset"/> back in double precision.
        /// </summary>
        public static Vector2d ToG3Double(this System.Numerics.Vector2 v, Vector2d originOffset)
        {
            return new Vector2d(v.X + originOffset.x, v.Y + originOffset.y);
        }

        /// <summary>
        /// Explicitly narrows a <see cref="Vector3d"/> to a <see cref="System.Numerics.Vector3"/>.
        /// For large coordinates (such as UTM), use <see cref="ToNumerics(Vector3d, Vector3d)"/> to shift in double
        /// precision before narrowing.
        /// </summary>
        public static System.Numerics.Vector3 ToNumerics(this Vector3d v)
        {
            return new System.Numerics.Vector3((float)v.x, (float)v.y, (float)v.z);
        }

        /// <summary>
        /// Subtracts <paramref name="originOffset"/> from <paramref name="v"/> in double precision before narrowing
        /// to <see cref="System.Numerics.Vector3"/>, preserving sub-millimetre precision at large world coordinates.
        /// </summary>
        public static System.Numerics.Vector3 ToNumerics(this Vector3d v, Vector3d originOffset)
        {
            return new System.Numerics.Vector3(
                (float)(v.x - originOffset.x),
                (float)(v.y - originOffset.y),
                (float)(v.z - originOffset.z));
        }

        /// <summary>Widens a <see cref="System.Numerics.Vector3"/> to a <see cref="Vector3d"/>.</summary>
        public static Vector3d ToG3Double(this System.Numerics.Vector3 v)
        {
            return new Vector3d(v.X, v.Y, v.Z);
        }

        /// <summary>
        /// Widens a local <see cref="System.Numerics.Vector3"/> to double precision and adds
        /// <paramref name="originOffset"/> back in double precision.
        /// </summary>
        public static Vector3d ToG3Double(this System.Numerics.Vector3 v, Vector3d originOffset)
        {
            return new Vector3d(v.X + originOffset.x, v.Y + originOffset.y, v.Z + originOffset.z);
        }

        /// <summary>Explicitly narrows a <see cref="Vector4d"/> to a <see cref="System.Numerics.Vector4"/>.</summary>
        public static System.Numerics.Vector4 ToNumerics(this Vector4d v)
        {
            return new System.Numerics.Vector4((float)v.x, (float)v.y, (float)v.z, (float)v.w);
        }

        /// <summary>Widens a <see cref="System.Numerics.Vector4"/> to a <see cref="Vector4d"/>.</summary>
        public static Vector4d ToG3Double(this System.Numerics.Vector4 v)
        {
            return new Vector4d(v.X, v.Y, v.Z, v.W);
        }

        // --- Quaternions ---

        /// <summary>
        /// Converts a <see cref="Quaternionf"/> to a <see cref="System.Numerics.Quaternion"/>
        /// with identical <c>(x, y, z, w)</c> components and right-handed rotation convention.
        /// </summary>
        public static System.Numerics.Quaternion ToNumerics(this Quaternionf q)
        {
            return new System.Numerics.Quaternion(q.x, q.y, q.z, q.w);
        }

        /// <summary>Converts a <see cref="System.Numerics.Quaternion"/> to a <see cref="Quaternionf"/>.</summary>
        public static Quaternionf ToG3(this System.Numerics.Quaternion q)
        {
            return new Quaternionf(q.X, q.Y, q.Z, q.W);
        }

        /// <summary>Explicitly narrows a <see cref="Quaterniond"/> to a <see cref="System.Numerics.Quaternion"/>.</summary>
        public static System.Numerics.Quaternion ToNumerics(this Quaterniond q)
        {
            return new System.Numerics.Quaternion((float)q.x, (float)q.y, (float)q.z, (float)q.w);
        }

        /// <summary>Widens a <see cref="System.Numerics.Quaternion"/> to a <see cref="Quaterniond"/>.</summary>
        public static Quaterniond ToG3Double(this System.Numerics.Quaternion q)
        {
            return new Quaterniond(q.X, q.Y, q.Z, q.W);
        }

        // --- Planes (g3: Normal·P - Constant = 0  <->  System.Numerics: Normal·P + D = 0) ---

        /// <summary>
        /// Converts a <see cref="Plane3f"/> (<c>Dot(Normal, P) = Constant</c>) to a
        /// <see cref="System.Numerics.Plane"/> (<c>Dot(Normal, P) + D = 0</c>, setting <c>D = -Constant</c>).
        /// </summary>
        public static System.Numerics.Plane ToNumerics(this Plane3f p)
        {
            return new System.Numerics.Plane(p.Normal.ToNumerics(), -p.Constant);
        }

        /// <summary>
        /// Converts a <see cref="System.Numerics.Plane"/> (<c>Dot(Normal, P) + D = 0</c>) to a
        /// <see cref="Plane3f"/> (<c>Dot(Normal, P) = Constant</c>, setting <c>Constant = -D</c>).
        /// </summary>
        public static Plane3f ToG3(this System.Numerics.Plane p)
        {
            return new Plane3f(p.Normal.ToG3(), -p.D);
        }

        /// <summary>
        /// Explicitly narrows a <see cref="Plane3d"/> (<c>Dot(Normal, P) = Constant</c>) to a
        /// <see cref="System.Numerics.Plane"/> (<c>Dot(Normal, P) + D = 0</c>, setting <c>D = (float)(-Constant)</c>).
        /// </summary>
        public static System.Numerics.Plane ToNumerics(this Plane3d p)
        {
            return new System.Numerics.Plane(p.Normal.ToNumerics(), (float)(-p.Constant));
        }

        /// <summary>
        /// Shifts a <see cref="Plane3d"/> into local coordinates centered at <paramref name="originOffset"/> in double
        /// precision (<c>D = (float)(Dot(Normal, originOffset) - Constant)</c>) before narrowing to
        /// <see cref="System.Numerics.Plane"/>.
        /// </summary>
        public static System.Numerics.Plane ToNumerics(this Plane3d p, Vector3d originOffset)
        {
            double d = Sum4Safe(
                p.Normal.x * originOffset.x,
                p.Normal.y * originOffset.y,
                p.Normal.z * originOffset.z,
                -p.Constant);
            return new System.Numerics.Plane(p.Normal.ToNumerics(), (float)d);
        }

        /// <summary>
        /// Widens a <see cref="System.Numerics.Plane"/> (<c>Dot(Normal, P) + D = 0</c>) to a
        /// <see cref="Plane3d"/> (<c>Dot(Normal, P) = Constant</c>, setting <c>Constant = -D</c>).
        /// </summary>
        public static Plane3d ToG3Double(this System.Numerics.Plane p)
        {
            return new Plane3d(p.Normal.ToG3Double(), -(double)p.D);
        }

        /// <summary>
        /// Widens a local <see cref="System.Numerics.Plane"/> to a <see cref="Plane3d"/> in world coordinates shifted by
        /// <paramref name="originOffset"/> in double precision (<c>Constant = Dot(Normal, originOffset) - D</c>).
        /// </summary>
        public static Plane3d ToG3Double(this System.Numerics.Plane p, Vector3d originOffset)
        {
            Vector3d normal = p.Normal.ToG3Double();
            double constant = Sum4Safe(
                normal.x * originOffset.x,
                normal.y * originOffset.y,
                normal.z * originOffset.z,
                -(double)p.D);
            return new Plane3d(normal, constant);
        }

        static double Sum4Safe(double t0, double t1, double t2, double t3)
        {
            double maxAbs = Math.Max(Math.Max(Math.Abs(t0), Math.Abs(t1)), Math.Max(Math.Abs(t2), Math.Abs(t3)));
            return maxAbs > 1e307
                ? 4.0 * (0.25 * t0 + 0.25 * t1 + 0.25 * t2 + 0.25 * t3)
                : (t0 + t1 + t2) + t3;
        }

        // --- Matrices & Frames (g3 column-vector <-> System.Numerics row-vector Matrix4x4) ---

        /// <summary>
        /// Converts a column-vector <see cref="Matrix3f"/> to a row-vector <see cref="System.Numerics.Matrix4x4"/>
        /// by transposing the 3x3 entries so that <c>Vector3.Transform(v.ToNumerics(), m.ToMatrix4x4())</c> equals
        /// <c>(m * v).ToNumerics()</c>.
        /// </summary>
        public static System.Numerics.Matrix4x4 ToMatrix4x4(this Matrix3f m)
        {
            return new System.Numerics.Matrix4x4(
                m.Row0.x, m.Row1.x, m.Row2.x, 0f,
                m.Row0.y, m.Row1.y, m.Row2.y, 0f,
                m.Row0.z, m.Row1.z, m.Row2.z, 0f,
                0f, 0f, 0f, 1f);
        }

        /// <summary>
        /// Extracts the transposed upper-left 3x3 block of a row-vector <see cref="System.Numerics.Matrix4x4"/>
        /// into a column-vector <see cref="Matrix3f"/>.
        /// </summary>
        public static Matrix3f ToMatrix3f(this System.Numerics.Matrix4x4 m)
        {
            return new Matrix3f(
                m.M11, m.M21, m.M31,
                m.M12, m.M22, m.M32,
                m.M13, m.M23, m.M33);
        }

        /// <summary>
        /// Explicitly narrows a column-vector <see cref="Matrix3d"/> to a row-vector
        /// <see cref="System.Numerics.Matrix4x4"/> by transposing the 3x3 entries.
        /// </summary>
        public static System.Numerics.Matrix4x4 ToMatrix4x4(this Matrix3d m)
        {
            return new System.Numerics.Matrix4x4(
                (float)m.Row0.x, (float)m.Row1.x, (float)m.Row2.x, 0f,
                (float)m.Row0.y, (float)m.Row1.y, (float)m.Row2.y, 0f,
                (float)m.Row0.z, (float)m.Row1.z, (float)m.Row2.z, 0f,
                0f, 0f, 0f, 1f);
        }

        /// <summary>
        /// Widens the transposed upper-left 3x3 block of a row-vector <see cref="System.Numerics.Matrix4x4"/>
        /// into a column-vector <see cref="Matrix3d"/>.
        /// </summary>
        public static Matrix3d ToMatrix3d(this System.Numerics.Matrix4x4 m)
        {
            return new Matrix3d(
                m.M11, m.M21, m.M31,
                m.M12, m.M22, m.M32,
                m.M13, m.M23, m.M33);
        }

        /// <summary>
        /// Converts a <see cref="Frame3f"/> (<c>FromFrameP(p) = R * p + Origin</c>) to a row-vector
        /// <see cref="System.Numerics.Matrix4x4"/> (<c>M11..M13 = X</c>, <c>M21..M23 = Y</c>, <c>M31..M33 = Z</c>,
        /// <c>M41..M43 = Origin</c>) so that <c>Vector3.Transform(p.ToNumerics(), f.ToMatrix4x4())</c> equals
        /// <c>f.FromFrameP(p).ToNumerics()</c>.
        /// </summary>
        public static System.Numerics.Matrix4x4 ToMatrix4x4(this Frame3f f)
        {
            Vector3f x = f.X;
            Vector3f y = f.Y;
            Vector3f z = f.Z;
            Vector3f o = f.Origin;
            return new System.Numerics.Matrix4x4(
                x.x, x.y, x.z, 0f,
                y.x, y.y, y.z, 0f,
                z.x, z.y, z.z, 0f,
                o.x, o.y, o.z, 1f);
        }

        /// <summary>
        /// Converts a <see cref="Frame3d"/> to a row-vector <see cref="System.Numerics.Matrix4x4"/>, narrowing the axes
        /// and <see cref="Frame3d.Origin"/> directly to <see cref="float"/>.
        /// For large origins (such as UTM), use <see cref="ToMatrix4x4(Frame3d, Vector3d)"/>.
        /// </summary>
        public static System.Numerics.Matrix4x4 ToMatrix4x4(this Frame3d f)
        {
            Vector3d x = f.X;
            Vector3d y = f.Y;
            Vector3d z = f.Z;
            Vector3d o = f.Origin;
            return new System.Numerics.Matrix4x4(
                (float)x.x, (float)x.y, (float)x.z, 0f,
                (float)y.x, (float)y.y, (float)y.z, 0f,
                (float)z.x, (float)z.y, (float)z.z, 0f,
                (float)o.x, (float)o.y, (float)o.z, 1f);
        }

        /// <summary>
        /// Converts a <see cref="Frame3d"/> to a row-vector <see cref="System.Numerics.Matrix4x4"/> after subtracting
        /// <paramref name="originOffset"/> from <see cref="Frame3d.Origin"/> in double precision.
        /// </summary>
        public static System.Numerics.Matrix4x4 ToMatrix4x4(this Frame3d f, Vector3d originOffset)
        {
            Vector3d x = f.X;
            Vector3d y = f.Y;
            Vector3d z = f.Z;
            Vector3d o = f.Origin;
            return new System.Numerics.Matrix4x4(
                (float)x.x, (float)x.y, (float)x.z, 0f,
                (float)y.x, (float)y.y, (float)y.z, 0f,
                (float)z.x, (float)z.y, (float)z.z, 0f,
                (float)(o.x - originOffset.x), (float)(o.y - originOffset.y), (float)(o.z - originOffset.z), 1f);
        }

        /// <summary>
        /// Extracts a <see cref="Frame3f"/> from a row-vector <see cref="System.Numerics.Matrix4x4"/> by taking
        /// <c>M41..M43</c> as <see cref="Frame3f.Origin"/> and Gram-Schmidt orthonormalizing the upper-left 3x3 rows
        /// (<c>X = M11..M13</c>, <c>Y = M21..M23</c>, <c>Z = M31..M33</c>) into a unit quaternion.
        /// </summary>
        /// <remarks>
        /// Requires an affine matrix whose last column is <c>(0, 0, 0, 1)</c> (M44 up to <c>1e-5</c>, the rounding of an inverted matrix) and all 16 entries are finite.
        /// Uniform or non-uniform positive scaling is removed by normalization; shear is orthogonalized in
        /// <c>X -&gt; Y -&gt; Z</c> order. Any non-finite entry, non-affine last column, zero-length axis, or
        /// singular/left-handed basis (normalized determinant <c>&lt;= 1e-6</c>) throws <see cref="ArgumentException"/>.
        /// </remarks>
        /// <exception cref="ArgumentException">
        /// <paramref name="m"/> has a non-finite entry, a non-affine last column, a zero-length basis axis, or a
        /// normalized determinant <c>&lt;= 1e-6</c>.
        /// </exception>
        public static Frame3f ToFrame3f(this System.Numerics.Matrix4x4 m)
        {
            Matrix3d rot = ExtractOrthonormalBasis(m);
            Quaternionf q = (Quaternionf)rot.ToQuaternion();
            q.Normalize();
            return new Frame3f(new Vector3f(m.M41, m.M42, m.M43), q);
        }

        /// <summary>
        /// Extracts a <see cref="Frame3d"/> from a row-vector <see cref="System.Numerics.Matrix4x4"/> by taking
        /// <c>M41..M43</c> as <see cref="Frame3d.Origin"/> and Gram-Schmidt orthonormalizing the upper-left 3x3 rows
        /// into a unit quaternion.
        /// </summary>
        /// <remarks>
        /// Requires an affine matrix whose last column is <c>(0, 0, 0, 1)</c> (M44 up to <c>1e-5</c>, the rounding of an inverted matrix) and all 16 entries are finite.
        /// Uniform or non-uniform positive scaling is removed by normalization; shear is orthogonalized in
        /// <c>X -&gt; Y -&gt; Z</c> order. Any non-finite entry, non-affine last column, zero-length axis, or
        /// singular/left-handed basis (normalized determinant <c>&lt;= 1e-6</c>) throws <see cref="ArgumentException"/>.
        /// </remarks>
        /// <exception cref="ArgumentException">
        /// <paramref name="m"/> has a non-finite entry, a non-affine last column, a zero-length basis axis, or a
        /// normalized determinant <c>&lt;= 1e-6</c>.
        /// </exception>
        public static Frame3d ToFrame3d(this System.Numerics.Matrix4x4 m)
        {
            Matrix3d rot = ExtractOrthonormalBasis(m);
            return new Frame3d(new Vector3d(m.M41, m.M42, m.M43), rot.ToQuaternion());
        }

        /// <summary>
        /// Extracts a <see cref="Frame3d"/> from a local <see cref="System.Numerics.Matrix4x4"/> and adds
        /// <paramref name="originOffset"/> back to <c>M41..M43</c> in double precision.
        /// </summary>
        /// <remarks>
        /// Requires <paramref name="m"/> to be affine (last column <c>(0, 0, 0, 1)</c>, M44 up to <c>1e-5</c>, all 16 entries finite) with a
        /// right-handed non-singular upper-left 3x3 (normalized determinant <c>&gt; 1e-6</c>);
        /// <paramref name="originOffset"/> is added directly to <c>M41..M43</c> without a finiteness check.
        /// </remarks>
        /// <exception cref="ArgumentException">
        /// <paramref name="m"/> has a non-finite entry, a non-affine last column, a zero-length basis axis, or a
        /// normalized determinant <c>&lt;= 1e-6</c>.
        /// </exception>
        public static Frame3d ToFrame3d(this System.Numerics.Matrix4x4 m, Vector3d originOffset)
        {
            Matrix3d rot = ExtractOrthonormalBasis(m);
            Vector3d origin = new Vector3d(
                m.M41 + originOffset.x,
                m.M42 + originOffset.y,
                m.M43 + originOffset.z);
            return new Frame3d(origin, rot.ToQuaternion());
        }

        static bool IsFinite(System.Numerics.Matrix4x4 m)
        {
            return float.IsFinite(m.M11) && float.IsFinite(m.M12) && float.IsFinite(m.M13) && float.IsFinite(m.M14)
                && float.IsFinite(m.M21) && float.IsFinite(m.M22) && float.IsFinite(m.M23) && float.IsFinite(m.M24)
                && float.IsFinite(m.M31) && float.IsFinite(m.M32) && float.IsFinite(m.M33) && float.IsFinite(m.M34)
                && float.IsFinite(m.M41) && float.IsFinite(m.M42) && float.IsFinite(m.M43) && float.IsFinite(m.M44);
        }

        static Matrix3d ExtractOrthonormalBasis(System.Numerics.Matrix4x4 m)
        {
            if (!IsFinite(m))
                throw new ArgumentException("Matrix4x4 contains non-finite entries.", nameof(m));

            // Matrix4x4.Invert gives an affine matrix M44 = 1 only up to its float rounding (a few 1e-7); M14, M24 and M34 stay exactly 0.
            if (m.M14 != 0f || m.M24 != 0f || m.M34 != 0f || MathF.Abs(m.M44 - 1f) > 1e-5f)
                throw new ArgumentException("Matrix4x4 must be affine (last column must be (0, 0, 0, 1)).", nameof(m));

            Vector3d x = new Vector3d(m.M11, m.M12, m.M13);
            Vector3d y = new Vector3d(m.M21, m.M22, m.M23);
            Vector3d z = new Vector3d(m.M31, m.M32, m.M33);

            double lx = x.Normalize(0);
            double ly = y.Normalize(0);
            double lz = z.Normalize(0);
            if (lx == 0 || ly == 0 || lz == 0)
                throw new ArgumentException("Matrix4x4 upper-left 3x3 has a zero basis axis.", nameof(m));

            double det = x.Dot(y.Cross(z));
            if (det <= 1e-6)
                throw new ArgumentException("Matrix4x4 upper-left 3x3 must be non-singular and right-handed (normalized determinant > 1e-6).", nameof(m));

            Vector3d.Orthonormalize(ref x, ref y, ref z);
            return new Matrix3d(x, y, z, false);
        }

        // --- Zero-copy Span views ---

        /// <summary>Reinterprets a <see cref="Span{T}"/> of <see cref="Vector2f"/> as <see cref="System.Numerics.Vector2"/> without copying.</summary>
        public static Span<System.Numerics.Vector2> AsNumericsSpan(this Span<Vector2f> span)
        {
            return MemoryMarshal.Cast<Vector2f, System.Numerics.Vector2>(span);
        }

        /// <summary>Reinterprets a <see cref="ReadOnlySpan{T}"/> of <see cref="Vector2f"/> as <see cref="System.Numerics.Vector2"/> without copying.</summary>
        public static ReadOnlySpan<System.Numerics.Vector2> AsNumericsReadOnlySpan(this ReadOnlySpan<Vector2f> span)
        {
            return MemoryMarshal.Cast<Vector2f, System.Numerics.Vector2>(span);
        }

        /// <summary>Reinterprets a <see cref="Span{T}"/> of <see cref="System.Numerics.Vector2"/> as <see cref="Vector2f"/> without copying.</summary>
        public static Span<Vector2f> AsG3Span(this Span<System.Numerics.Vector2> span)
        {
            return MemoryMarshal.Cast<System.Numerics.Vector2, Vector2f>(span);
        }

        /// <summary>Reinterprets a <see cref="ReadOnlySpan{T}"/> of <see cref="System.Numerics.Vector2"/> as <see cref="Vector2f"/> without copying.</summary>
        public static ReadOnlySpan<Vector2f> AsG3ReadOnlySpan(this ReadOnlySpan<System.Numerics.Vector2> span)
        {
            return MemoryMarshal.Cast<System.Numerics.Vector2, Vector2f>(span);
        }

        /// <summary>Reinterprets a <see cref="Span{T}"/> of <see cref="Vector3f"/> as <see cref="System.Numerics.Vector3"/> without copying.</summary>
        public static Span<System.Numerics.Vector3> AsNumericsSpan(this Span<Vector3f> span)
        {
            return MemoryMarshal.Cast<Vector3f, System.Numerics.Vector3>(span);
        }

        /// <summary>Reinterprets a <see cref="ReadOnlySpan{T}"/> of <see cref="Vector3f"/> as <see cref="System.Numerics.Vector3"/> without copying.</summary>
        public static ReadOnlySpan<System.Numerics.Vector3> AsNumericsReadOnlySpan(this ReadOnlySpan<Vector3f> span)
        {
            return MemoryMarshal.Cast<Vector3f, System.Numerics.Vector3>(span);
        }

        /// <summary>Reinterprets a <see cref="Span{T}"/> of <see cref="System.Numerics.Vector3"/> as <see cref="Vector3f"/> without copying.</summary>
        public static Span<Vector3f> AsG3Span(this Span<System.Numerics.Vector3> span)
        {
            return MemoryMarshal.Cast<System.Numerics.Vector3, Vector3f>(span);
        }

        /// <summary>Reinterprets a <see cref="ReadOnlySpan{T}"/> of <see cref="System.Numerics.Vector3"/> as <see cref="Vector3f"/> without copying.</summary>
        public static ReadOnlySpan<Vector3f> AsG3ReadOnlySpan(this ReadOnlySpan<System.Numerics.Vector3> span)
        {
            return MemoryMarshal.Cast<System.Numerics.Vector3, Vector3f>(span);
        }

        /// <summary>Reinterprets a <see cref="Span{T}"/> of <see cref="Vector4f"/> as <see cref="System.Numerics.Vector4"/> without copying.</summary>
        public static Span<System.Numerics.Vector4> AsNumericsSpan(this Span<Vector4f> span)
        {
            return MemoryMarshal.Cast<Vector4f, System.Numerics.Vector4>(span);
        }

        /// <summary>Reinterprets a <see cref="ReadOnlySpan{T}"/> of <see cref="Vector4f"/> as <see cref="System.Numerics.Vector4"/> without copying.</summary>
        public static ReadOnlySpan<System.Numerics.Vector4> AsNumericsReadOnlySpan(this ReadOnlySpan<Vector4f> span)
        {
            return MemoryMarshal.Cast<Vector4f, System.Numerics.Vector4>(span);
        }

        /// <summary>Reinterprets a <see cref="Span{T}"/> of <see cref="System.Numerics.Vector4"/> as <see cref="Vector4f"/> without copying.</summary>
        public static Span<Vector4f> AsG3Span(this Span<System.Numerics.Vector4> span)
        {
            return MemoryMarshal.Cast<System.Numerics.Vector4, Vector4f>(span);
        }

        /// <summary>Reinterprets a <see cref="ReadOnlySpan{T}"/> of <see cref="System.Numerics.Vector4"/> as <see cref="Vector4f"/> without copying.</summary>
        public static ReadOnlySpan<Vector4f> AsG3ReadOnlySpan(this ReadOnlySpan<System.Numerics.Vector4> span)
        {
            return MemoryMarshal.Cast<System.Numerics.Vector4, Vector4f>(span);
        }

        /// <summary>Reinterprets a <see cref="Span{T}"/> of <see cref="Quaternionf"/> as <see cref="System.Numerics.Quaternion"/> without copying.</summary>
        public static Span<System.Numerics.Quaternion> AsNumericsSpan(this Span<Quaternionf> span)
        {
            return MemoryMarshal.Cast<Quaternionf, System.Numerics.Quaternion>(span);
        }

        /// <summary>Reinterprets a <see cref="ReadOnlySpan{T}"/> of <see cref="Quaternionf"/> as <see cref="System.Numerics.Quaternion"/> without copying.</summary>
        public static ReadOnlySpan<System.Numerics.Quaternion> AsNumericsReadOnlySpan(this ReadOnlySpan<Quaternionf> span)
        {
            return MemoryMarshal.Cast<Quaternionf, System.Numerics.Quaternion>(span);
        }

        /// <summary>Reinterprets a <see cref="Span{T}"/> of <see cref="System.Numerics.Quaternion"/> as <see cref="Quaternionf"/> without copying.</summary>
        public static Span<Quaternionf> AsG3Span(this Span<System.Numerics.Quaternion> span)
        {
            return MemoryMarshal.Cast<System.Numerics.Quaternion, Quaternionf>(span);
        }

        /// <summary>Reinterprets a <see cref="ReadOnlySpan{T}"/> of <see cref="System.Numerics.Quaternion"/> as <see cref="Quaternionf"/> without copying.</summary>
        public static ReadOnlySpan<Quaternionf> AsG3ReadOnlySpan(this ReadOnlySpan<System.Numerics.Quaternion> span)
        {
            return MemoryMarshal.Cast<System.Numerics.Quaternion, Quaternionf>(span);
        }
    }
}

#nullable restore
#endif
