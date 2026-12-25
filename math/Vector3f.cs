using System;
using System.Globalization;
using System.Collections.Generic;
using System.Text;

#if G3_USING_UNITY
using UnityEngine;
#endif

namespace g3
{
    public struct Vector3f : IComparable<Vector3f>, IEquatable<Vector3f>
    {
        public float x;
        public float y;
        public float z;

        public Vector3f(float f) {  x = y = z = f; }
        public Vector3f(float x, float y, float z) { this.x = x; this.y = y; this.z = z; }
        public Vector3f(float[] v2) { x = v2[0]; y = v2[1]; z = v2[2]; }
        public Vector3f(Vector3f copy) {  x = copy.x; y = copy.y; z = copy.z; }

        public Vector3f(double f) {  x = y = z = (float)f; }
        public Vector3f(double x, double y, double z) { this.x = (float)x; this.y = (float)y; this.z = (float)z; }
        public Vector3f(double[] v2) {  x = (float)v2[0]; y = (float)v2[1]; z = (float)v2[2]; }
        public Vector3f(Vector3d copy) {  x = (float)copy.x; y = (float)copy.y; z = (float)copy.z; }

        static public readonly Vector3f Zero = new Vector3f(0.0f, 0.0f, 0.0f);
        static public readonly Vector3f One = new Vector3f(1.0f, 1.0f, 1.0f);
        static public readonly Vector3f OneNormalized = new Vector3f(1.0f, 1.0f, 1.0f).Normalized;
        static public readonly Vector3f Invalid = new Vector3f(float.MaxValue, float.MaxValue, float.MaxValue);
        static public readonly Vector3f AxisX = new Vector3f(1.0f, 0.0f, 0.0f);
        static public readonly Vector3f AxisY = new Vector3f(0.0f, 1.0f, 0.0f);
        static public readonly Vector3f AxisZ = new Vector3f(0.0f, 0.0f, 1.0f);
		static public readonly Vector3f MaxValue = new Vector3f(float.MaxValue,float.MaxValue,float.MaxValue);
		static public readonly Vector3f MinValue = new Vector3f(float.MinValue,float.MinValue,float.MinValue);

        public float this[int key]
        {
            get { return (key == 0) ? x : (key == 1) ? y : z; }
            set { if (key == 0) x = value; else if (key == 1) y = value; else z = value; }
        }

        public Vector2f xy {
            get { return new Vector2f(x, y); }
            set { x = value.x; y = value.y; }
        }
        public Vector2f xz {
            get { return new Vector2f(x, z); }
            set { x = value.x; z = value.y; }
        }
        public Vector2f yz {
            get { return new Vector2f(y, z); }
            set { y = value.x; z = value.y; }
        }

        public float LengthSquared
        {
            get { return x * x + y * y + z * z; }
        }
        public float Length
        {
            get { return (float)Math.Sqrt(LengthSquared); }
        }

        public float LengthL1
        {
            get { return Math.Abs(x) + Math.Abs(y) + Math.Abs(z); }
        }

		public float Max {
			get { return Math.Max(x, Math.Max(y, z)); }
		}
		public float Min {
			get { return Math.Min(x, Math.Min(y, z)); }
		}
		public float MaxAbs {
			get { return Math.Max(Math.Abs(x), Math.Max(Math.Abs(y), Math.Abs(z))); }
		}
		public float MinAbs {
			get { return Math.Min(Math.Abs(x), Math.Min(Math.Abs(y), Math.Abs(z))); }
		}


        public float Normalize(float epsilon = MathUtil.Epsilonf)
        {
            float length = Length;
            if (length > epsilon) {
                float invLength = 1.0f / length;
                x *= invLength;
                y *= invLength;
                z *= invLength;
            } else {
                length = 0;
                x = y = z = 0;
            }
            return length;
        }
        public Vector3f Normalized {
            get {
                float length = Length;
                if (length > MathUtil.Epsilonf) {
                    float invLength = 1 / length;
                    return new Vector3f(x * invLength, y * invLength, z * invLength);
                } else
                    return Vector3f.Zero;
            }
        }

		public bool IsNormalized {
			get { return Math.Abs( (x * x + y * y + z * z) - 1) < MathUtil.ZeroTolerancef; }
		}

        /// <summary> every component is finite (neither NaN nor infinite). Upstream tested the sum of the components, which overflows
        /// for finite large values such as (3e38, 3e38) and then reported them as not finite. </summary>
        public bool IsFinite
        {
            get { return MathUtil.IsFinite(x) && MathUtil.IsFinite(y) && MathUtil.IsFinite(z); }
        }


        /// <summary>
        /// Rounds each component to <paramref name="nDecimals"/> fractional digits via <see cref="Math.Round(double, int)"/>
        /// and casts back to <see cref="float"/>.
        /// </summary>
        /// <remarks>
        /// Follows the running runtime's <see cref="Math.Round(double, int)"/>: .NET 11 rounds the exact binary64 value
        /// correctly, while .NET 10 and .NET Framework 4.8 can differ in the last decimal near decimal midpoints.
        /// </remarks>
        public void Round(int nDecimals) {
            x = (float)Math.Round(x, nDecimals);
            y = (float)Math.Round(y, nDecimals);
            z = (float)Math.Round(z, nDecimals);
        }


        public float Dot(Vector3f v2)
        {
            return x * v2[0] + y * v2[1] + z * v2[2];
        }
        public static float Dot(Vector3f v1, Vector3f v2) {
            return v1.Dot(v2);
        }


        public Vector3f Cross(Vector3f v2)
        {
            return new Vector3f(
                y * v2.z - z * v2.y,
                z * v2.x - x * v2.z,
                x * v2.y - y * v2.x);
        }
        public static Vector3f Cross(Vector3f v1, Vector3f v2) {
            return v1.Cross(v2);
        }

        public Vector3f UnitCross(Vector3f v2) {
            Vector3f n = new Vector3f(
                y * v2.z - z * v2.y,
                z * v2.x - x * v2.z,
                x * v2.y - y * v2.x);
            // (short vectors: their cross product is below the length that Normalize takes for zero, or underflows. In
            // double the products of floats are exact, so it is zero only for parallel or zero vectors)
            // (long ones: its square overflows the float)
            float length = n.Normalize();
            if (length == 0 || float.IsInfinity(length)) {
                double cx = (double)y * v2.z - (double)z * v2.y, cy = (double)z * v2.x - (double)x * v2.z, cz = (double)x * v2.y - (double)y * v2.x;
                double len = Math.Sqrt(cx * cx + cy * cy + cz * cz);
                if (len > 0)
                    n = new Vector3f((float)(cx / len), (float)(cy / len), (float)(cz / len));
            }
            return n;
        }

        // atan2 of the cross and dot product in double: acos of the float dot product lost angles up to about 3e-4 (0.02
        // degrees) to the rounding next to 1. A zero vector gives a right angle, as acos(0) did
        double angle_radians(Vector3f v2)
        {
            double cx = (double)y * v2.z - (double)z * v2.y, cy = (double)z * v2.x - (double)x * v2.z, cz = (double)x * v2.y - (double)y * v2.x;
            double cross = Math.Sqrt(cx * cx + cy * cy + cz * cz), dot = (double)x * v2.x + (double)y * v2.y + (double)z * v2.z;
            return cross == 0 && dot == 0 ? Math.PI / 2 : Math.Atan2(cross, dot);
        }

        public float AngleD(Vector3f v2) {
            return (float)(angle_radians(v2) * MathUtil.Rad2Deg);
        }
        public static float AngleD(Vector3f v1, Vector3f v2) {
            return v1.AngleD(v2);
        }
        public float AngleR(Vector3f v2) {
            return (float)(angle_radians(v2));
        }
        public static float AngleR(Vector3f v1, Vector3f v2) {
            return v1.AngleR(v2);
        }


        public float DistanceSquared(Vector3f v2) {
			float dx = v2.x-x, dy = v2.y-y, dz = v2.z-z;
			return dx*dx + dy*dy + dz*dz;
        }
        public float Distance(Vector3f v2) {
            float dx = v2.x-x, dy = v2.y-y, dz = v2.z-z;
			return (float)Math.Sqrt(dx*dx + dy*dy + dz*dz);
		}



        public void Set(Vector3f o)
        {
            x = o[0]; y = o[1]; z = o[2];
        }
        public void Set(float fX, float fY, float fZ)
        {
            x = fX; y = fY; z = fZ;
        }
        public void Add(Vector3f o)
        {
            x += o[0]; y += o[1]; z += o[2];
        }
        public void Subtract(Vector3f o)
        {
            x -= o[0]; y -= o[1]; z -= o[2];
        }



        public static Vector3f operator -(Vector3f v)
        {
            return new Vector3f(-v.x, -v.y, -v.z);
        }

        public static Vector3f operator *(float f, Vector3f v)
        {
            return new Vector3f(f * v.x, f * v.y, f * v.z);
        }
        public static Vector3f operator *(Vector3f v, float f)
        {
            return new Vector3f(f * v.x, f * v.y, f * v.z);
        }
        public static Vector3f operator /(Vector3f v, float f)
        {
            return new Vector3f(v.x /f, v.y /f, v.z /f);
        }
        public static Vector3f operator /(float f, Vector3f v)
        {
            return new Vector3f(f / v.x, f / v.y, f / v.z);
        }

        public static Vector3f operator *(Vector3f a, Vector3f b)
        {
            return new Vector3f(a.x * b.x, a.y * b.y, a.z * b.z);
        }
        public static Vector3f operator /(Vector3f a, Vector3f b)
        {
            return new Vector3f(a.x / b.x, a.y / b.y, a.z / b.z);
        }


        public static Vector3f operator +(Vector3f v0, Vector3f v1)
        {
            return new Vector3f(v0.x + v1.x, v0.y + v1.y, v0.z + v1.z);
        }
        public static Vector3f operator +(Vector3f v0, float f)
        {
            return new Vector3f(v0.x + f, v0.y + f, v0.z + f);
        }

        public static Vector3f operator -(Vector3f v0, Vector3f v1)
        {
            return new Vector3f(v0.x - v1.x, v0.y - v1.y, v0.z - v1.z);
        }
        public static Vector3f operator -(Vector3f v0, float f)
        {
            return new Vector3f(v0.x - f, v0.y - f, v0.z - f);
        }


        public static bool operator ==(Vector3f a, Vector3f b)
        {
            return (a.x == b.x && a.y == b.y && a.z == b.z);
        }
        public static bool operator !=(Vector3f a, Vector3f b)
        {
            return (a.x != b.x || a.y != b.y || a.z != b.z);
        }
        public override bool Equals(object obj)
        {
            return obj is Vector3f && this == (Vector3f)obj;
        }
        public override int GetHashCode()
        {
            unchecked // Overflow is fine, just wrap
            {
                int hash = (int) 2166136261;
                // Suitable nullity checks etc, of course :)
                hash = (hash * 16777619) ^ x.GetHashCode();
                hash = (hash * 16777619) ^ y.GetHashCode();
                hash = (hash * 16777619) ^ z.GetHashCode();
                return hash;
            }
        }
        public int CompareTo(Vector3f other)
        {
            // as float.CompareTo per component, so that NaN has a place in the order
            int order = x.CompareTo(other.x);
            if (order == 0) order = y.CompareTo(other.y);
            if (order == 0) order = z.CompareTo(other.z);
            return Math.Sign(order);
        }
        public bool Equals(Vector3f other)
        {
            return (x == other.x && y == other.y && z == other.z);
        }


        public bool EpsilonEqual(Vector3f v2, float epsilon) {
            return (float)Math.Abs(x - v2.x) <= epsilon && 
                   (float)Math.Abs(y - v2.y) <= epsilon &&
                   (float)Math.Abs(z - v2.z) <= epsilon;
        }


        public static Vector3f Lerp(Vector3f a, Vector3f b, float t)
        {
            float s = 1 - t;
            return new Vector3f(s * a.x + t * b.x, s * a.y + t * b.y, s * a.z + t * b.z);
        }



        public override string ToString() {
            return string.Format(CultureInfo.InvariantCulture, "{0:F8} {1:F8} {2:F8}", x, y, z);
        }
        public string ToString(string fmt) {
            return string.Format("{0} {1} {2}", x.ToString(fmt, CultureInfo.InvariantCulture), y.ToString(fmt, CultureInfo.InvariantCulture), z.ToString(fmt, CultureInfo.InvariantCulture));
        }





#if G3_USING_UNITY
        public static implicit operator Vector3f(UnityEngine.Vector3 v)
        {
            return new Vector3f(v.x, v.y, v.z);
        }
        public static implicit operator Vector3(Vector3f v)
        {
            return new Vector3(v.x, v.y, v.z);
        }
        public static implicit operator Color(Vector3f v)
        {
            return new Color(v.x, v.y, v.z, 1.0f);
        }
        public static implicit operator Vector3f(Color c)
        {
            return new Vector3f(c.r, c.g, c.b);
        }
#endif

    }
}
