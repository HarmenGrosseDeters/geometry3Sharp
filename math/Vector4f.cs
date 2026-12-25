using System;
using System.Globalization;
using System.Collections.Generic;
using System.Text;

#if G3_USING_UNITY
using UnityEngine;
#endif

namespace g3
{
    public struct Vector4f : IComparable<Vector4f>, IEquatable<Vector4f>
    {
        public float x;
        public float y;
        public float z;
        public float w;

        public Vector4f(float f) { x = y = z = w = f; }
        public Vector4f(float x, float y, float z, float w) { this.x = x; this.y = y; this.z = z; this.w = w; }
        public Vector4f(float[] v2) { x = v2[0]; y = v2[1]; z = v2[2]; w = v2[3]; }
        public Vector4f(Vector4f copy) { x = copy.x; y = copy.y; z = copy.z; w = copy.w; }

        static public readonly Vector4f Zero = new Vector4f(0.0f, 0.0f, 0.0f, 0.0f);
        static public readonly Vector4f One = new Vector4f(1.0f, 1.0f, 1.0f, 1.0f);

        public float this[int key]
        {
            get { return (key < 2) ? ((key == 0) ? x : y) : ((key == 2) ? z : w); }
            set {
                if (key < 2) { if (key == 0) x = value; else y = value; }
                else { if (key == 2) z = value; else w = value; }
            }
        }

        public float LengthSquared
        {
            get { return x * x + y * y + z * z + w * w; }
        }
        public float Length
        {
            get { return (float)Math.Sqrt(LengthSquared); }
        }

        public float LengthL1
        {
            get { return Math.Abs(x) + Math.Abs(y) + Math.Abs(z) + Math.Abs(w); }
        }


        public float Normalize(float epsilon = MathUtil.Epsilonf)
        {
            float length = Length;
            if (length > epsilon) {
                float invLength = 1.0f / length;
                x *= invLength;
                y *= invLength;
                z *= invLength;
                w *= invLength;
            } else {
                length = 0;
                x = y = z = w = 0;
            }
            return length;
        }
        public Vector4f Normalized {
            get {
                float length = Length;
                if (length > MathUtil.Epsilonf) {
                    float invLength = 1.0f / length;
                    return new Vector4f(x * invLength, y * invLength, z * invLength, w * invLength);
                } else
                    return Vector4f.Zero;
            }
        }

        public bool IsNormalized {
            get { return Math.Abs((x * x + y * y + z * z + w * w) - 1) < MathUtil.ZeroTolerancef; }
        }


        /// <summary> every component is finite (neither NaN nor infinite). Upstream tested the sum of the components, which overflows
        /// for finite large values such as (3e38, 3e38) and then reported them as not finite. </summary>
        public bool IsFinite
        {
            get { return MathUtil.IsFinite(x) && MathUtil.IsFinite(y) && MathUtil.IsFinite(z) && MathUtil.IsFinite(w); }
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
            w = (float)Math.Round(w, nDecimals);
        }


        public float Dot(Vector4f v2) {
            return x * v2.x + y * v2.y + z * v2.z + w * v2.w;
        }
        public float Dot(ref Vector4f v2) {
            return x * v2.x + y * v2.y + z * v2.z + w * v2.w;
        }

        public static float Dot(Vector4f v1, Vector4f v2) {
            return v1.Dot(v2);
        }


        // twice the atan2 of the difference and the sum of the vectors brought to one length (Kahan), in double: acos of the
        // float dot product lost angles up to about 3e-4 to the rounding next to 1. A zero vector gives a right angle
        double angle_radians(Vector4f v2)
        {
            double a0 = x, a1 = y, a2 = z, a3 = w, b0 = v2.x, b1 = v2.y, b2 = v2.z, b3 = v2.w;
            double la = Math.Sqrt(a0 * a0 + a1 * a1 + a2 * a2 + a3 * a3), lb = Math.Sqrt(b0 * b0 + b1 * b1 + b2 * b2 + b3 * b3);
            if (la == 0 || lb == 0)
                return Math.PI / 2;
            double d0 = a0 * lb - b0 * la, d1 = a1 * lb - b1 * la, d2 = a2 * lb - b2 * la, d3 = a3 * lb - b3 * la;
            double s0 = a0 * lb + b0 * la, s1 = a1 * lb + b1 * la, s2 = a2 * lb + b2 * la, s3 = a3 * lb + b3 * la;
            return 2 * Math.Atan2(Math.Sqrt(d0 * d0 + d1 * d1 + d2 * d2 + d3 * d3), Math.Sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3));
        }

        public float AngleD(Vector4f v2)
        {
            return (float)(angle_radians(v2) * MathUtil.Rad2Deg);
        }
        public static float AngleD(Vector4f v1, Vector4f v2)
        {
            return v1.AngleD(v2);
        }
        public float AngleR(Vector4f v2)
        {
            return (float)(angle_radians(v2));
        }
        public static float AngleR(Vector4f v1, Vector4f v2)
        {
            return v1.AngleR(v2);
        }

		public float DistanceSquared(Vector4f v2) {
			float dx = v2.x-x, dy = v2.y-y, dz = v2.z-z, dw = v2.w-w;
			return dx*dx + dy*dy + dz*dz + dw*dw;
		}
		public float DistanceSquared(ref Vector4f v2) {
			float dx = v2.x-x, dy = v2.y-y, dz = v2.z-z, dw = v2.w-w;
			return dx*dx + dy*dy + dz*dz + dw*dw;
		}

        public float Distance(Vector4f v2) {
            float dx = v2.x-x, dy = v2.y-y, dz = v2.z-z, dw = v2.w - w;
			return (float)Math.Sqrt(dx*dx + dy*dy + dz*dz + dw*dw);
		}
        public float Distance(ref Vector4f v2) {
            float dx = v2.x-x, dy = v2.y-y, dz = v2.z-z, dw = v2.w - w;
			return (float)Math.Sqrt(dx*dx + dy*dy + dz*dz + dw*dw);
		}


        public static Vector4f operator -(Vector4f v)
        {
            return new Vector4f(-v.x, -v.y, -v.z, -v.w);
        }

        public static Vector4f operator *(float f, Vector4f v)
        {
            return new Vector4f(f * v.x, f * v.y, f * v.z, f * v.w);
        }
        public static Vector4f operator *(Vector4f v, float f)
        {
            return new Vector4f(f * v.x, f * v.y, f * v.z, f * v.w);
        }
        public static Vector4f operator /(Vector4f v, float f)
        {
            return new Vector4f(v.x / f, v.y / f, v.z / f, v.w / f);
        }
        public static Vector4f operator /(float f, Vector4f v)
        {
            return new Vector4f(f / v.x, f / v.y, f / v.z, f / v.w);
        }

        public static Vector4f operator *(Vector4f a, Vector4f b)
        {
            return new Vector4f(a.x * b.x, a.y * b.y, a.z * b.z, a.w * b.w);
        }
        public static Vector4f operator /(Vector4f a, Vector4f b)
        {
            return new Vector4f(a.x / b.x, a.y / b.y, a.z / b.z, a.w / b.w);
        }


        public static Vector4f operator +(Vector4f v0, Vector4f v1)
        {
            return new Vector4f(v0.x + v1.x, v0.y + v1.y, v0.z + v1.z, v0.w + v1.w);
        }
        public static Vector4f operator +(Vector4f v0, float f)
        {
            return new Vector4f(v0.x + f, v0.y + f, v0.z + f, v0.w + f);
        }

        public static Vector4f operator -(Vector4f v0, Vector4f v1)
        {
            return new Vector4f(v0.x - v1.x, v0.y - v1.y, v0.z - v1.z, v0.w - v1.w);
        }
        public static Vector4f operator -(Vector4f v0, float f)
        {
            return new Vector4f(v0.x - f, v0.y - f, v0.z - f, v0.w - f);
        }



        public static bool operator ==(Vector4f a, Vector4f b)
        {
            return (a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w);
        }
        public static bool operator !=(Vector4f a, Vector4f b)
        {
            return (a.x != b.x || a.y != b.y || a.z != b.z || a.w != b.w);
        }
        public override bool Equals(object obj)
        {
            return obj is Vector4f && this == (Vector4f)obj;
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
                hash = (hash * 16777619) ^ w.GetHashCode();
                return hash;
            }
        }
        public int CompareTo(Vector4f other)
        {
            // as float.CompareTo per component, so that NaN has a place in the order
            int order = x.CompareTo(other.x);
            if (order == 0) order = y.CompareTo(other.y);
            if (order == 0) order = z.CompareTo(other.z);
            if (order == 0) order = w.CompareTo(other.w);
            return Math.Sign(order);
        }
        public bool Equals(Vector4f other)
        {
            return (x == other.x && y == other.y && z == other.z && w == other.w);
        }


        public bool EpsilonEqual(Vector4f v2, float epsilon) {
            return Math.Abs(x - v2.x) <= epsilon && 
                   Math.Abs(y - v2.y) <= epsilon &&
                   Math.Abs(z - v2.z) <= epsilon &&
                   Math.Abs(w - v2.w) <= epsilon;
        }



        public override string ToString() {
            return string.Format(CultureInfo.InvariantCulture, "{0:F8} {1:F8} {2:F8} {3:F8}", x, y, z, w);
        }
        public string ToString(string fmt) {
            return string.Format("{0} {1} {2} {3}", x.ToString(fmt, CultureInfo.InvariantCulture), y.ToString(fmt, CultureInfo.InvariantCulture), z.ToString(fmt, CultureInfo.InvariantCulture), w.ToString(fmt, CultureInfo.InvariantCulture));
        }




#if G3_USING_UNITY
        public static implicit operator Vector4f(Vector4 v)
        {
            return new Vector4f(v.x, v.y, v.z, v.w);
        }
        public static implicit operator Vector4(Vector4f v)
        {
            return new Vector4(v.x, v.y, v.z, v.w);
        }
        public static implicit operator Color(Vector4f v)
        {
            return new Color(v.x, v.y, v.z, v.w);
        }
        public static implicit operator Vector4f(Color c)
        {
            return new Vector4f(c.r, c.g, c.b, c.a);
        }
#endif

    }
}
