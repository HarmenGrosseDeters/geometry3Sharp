using System;
using System.Collections.Generic;

namespace g3
{
    public struct AxisAlignedBox3i : IComparable<AxisAlignedBox3i>, IEquatable<AxisAlignedBox3i>
    {
        public Vector3i Min;
        public Vector3i Max;

        public static readonly AxisAlignedBox3i Empty = new AxisAlignedBox3i(false);
        public static readonly AxisAlignedBox3i Zero = new AxisAlignedBox3i(0);
        public static readonly AxisAlignedBox3i UnitPositive = new AxisAlignedBox3i(1);
        public static readonly AxisAlignedBox3i Infinite =
            new AxisAlignedBox3i(int.MinValue, int.MinValue, int.MinValue, int.MaxValue, int.MaxValue, int.MaxValue);


        public AxisAlignedBox3i(bool bIgnore)
        {
            Min = new Vector3i(int.MaxValue, int.MaxValue, int.MaxValue);
            Max = new Vector3i(int.MinValue, int.MinValue, int.MinValue);
        }

        public AxisAlignedBox3i(int xmin, int ymin, int zmin, int xmax, int ymax, int zmax)
        {
            Min = new Vector3i(xmin, ymin, zmin);
            Max = new Vector3i(xmax, ymax, zmax);
        }

        public AxisAlignedBox3i(int fCubeSize)
        {
            Min = new Vector3i(0, 0, 0);
            Max = new Vector3i(fCubeSize, fCubeSize, fCubeSize);
        }

        public AxisAlignedBox3i(int fWidth, int fHeight, int fDepth)
        {
            Min = new Vector3i(0, 0, 0);
            Max = new Vector3i(fWidth, fHeight, fDepth);
        }

        public AxisAlignedBox3i(Vector3i vMin, Vector3i vMax)
        {
            Min = new Vector3i(Math.Min(vMin.x, vMax.x), Math.Min(vMin.y, vMax.y), Math.Min(vMin.z, vMax.z));
            Max = new Vector3i(Math.Max(vMin.x, vMax.x), Math.Max(vMin.y, vMax.y), Math.Max(vMin.z, vMax.z));
        }

        public AxisAlignedBox3i(Vector3i vCenter, int fHalfWidth, int fHalfHeight, int fHalfDepth)
        {
            Min = new Vector3i(vCenter.x - fHalfWidth, vCenter.y - fHalfHeight, vCenter.z - fHalfDepth);
            Max = new Vector3i(vCenter.x + fHalfWidth, vCenter.y + fHalfHeight, vCenter.z + fHalfDepth);
        }
        public AxisAlignedBox3i(Vector3i vCenter, int fHalfSize)
        {
            Min = new Vector3i(vCenter.x - fHalfSize, vCenter.y - fHalfSize, vCenter.z - fHalfSize);
            Max = new Vector3i(vCenter.x + fHalfSize, vCenter.y + fHalfSize, vCenter.z + fHalfSize);
        }

        public AxisAlignedBox3i(Vector3i vCenter) {
            Min = Max = vCenter;
        }

        public int Width {
            get { return (Max.x > Min.x) ? Max.x - Min.x : 0; }
        }
        public int Height {
            get { return (Max.y > Min.y) ? Max.y - Min.y : 0; }
        }
        public int Depth {
            get { return (Max.z > Min.z) ? Max.z - Min.z : 0; }
        }

        public int Volume
        {
            get { return Width * Height * Depth; }
        }
        public int DiagonalLength
        {
            get {
                double dx = side(Min.x, Max.x), dy = side(Min.y, Max.y), dz = side(Min.z, Max.z);
                return MathUtil.ToIntSaturating(Math.Sqrt(dx*dx + dy*dy + dz*dz));
            }
        }
        public int MaxDim
        {
            get { return Math.Max(Width, Math.Max(Height, Depth)); }
        }

        public Vector3i Diagonal
        {
            get { return (this == Empty) ? Vector3i.Zero : new Vector3i(Max.x - Min.x, Max.y - Min.y, Max.z - Min.z); }
        }
        public Vector3i Extents
        {
            get { return new Vector3i((Max.x - Min.x)/2, (Max.y - Min.y)/2, (Max.z - Min.z)/2); }
        }
        public Vector3i Center
        {
            get { return new Vector3i((Min.x + Max.x)/2, (Min.y + Max.y)/2, (Min.z + Max.z)/2); }
        }

        // side length without the wrap of int (a box can be up to 2^32 - 1 wide); 0 for an inverted side, as in Width
        static double side(int min, int max) {
            return (max > min) ? (double)max - min : 0;
        }

        // [min,max] scaled about its middle. The width is exact; if the middle lets the ends fall between two integers, both move down by a half.
        static void scale_side(ref int min, ref int max, int s) {
            decimal width = ((decimal)max - min) * s;
            decimal lo = Math.Floor(((decimal)min + max - width) / 2);
            min = saturate(lo);
            max = saturate(lo + width);
        }
        static int saturate(decimal d) {
            return (d >= int.MaxValue) ? int.MaxValue : ((d <= int.MinValue) ? int.MinValue : (int)d);
        }

        public static bool operator ==(AxisAlignedBox3i a, AxisAlignedBox3i b) {
            return a.Min == b.Min && a.Max == b.Max;
        }
        public static bool operator !=(AxisAlignedBox3i a, AxisAlignedBox3i b) {
            return a.Min != b.Min || a.Max != b.Max;
        }
        public override bool Equals(object obj) {
            return obj is AxisAlignedBox3i && this == (AxisAlignedBox3i)obj;
        }
        public bool Equals(AxisAlignedBox3i other) {
            return this == other;
        }
        public int CompareTo(AxisAlignedBox3i other) {
            int c = this.Min.CompareTo(other.Min);
            if (c == 0)
                return this.Max.CompareTo(other.Max);
            return c;
        }
        public override int GetHashCode() {
            unchecked { // Overflow is fine, just wrap
                int hash = (int) 2166136261;
                hash = (hash * 16777619) ^ Min.GetHashCode();
                hash = (hash * 16777619) ^ Max.GetHashCode();
                return hash;
            }
        }


        // TODO
        ////! 0 == bottom-left, 1 = bottom-right, 2 == top-right, 3 == top-left
        //public Vector3i GetCorner(int i) {
        //    return new Vector3i((i % 3 == 0) ? Min.x : Max.x, (i < 2) ? Min.y : Max.y);
        //}

        //! value is subtracted from min and added to max
        public void Expand(int nRadius)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Min.x -= nRadius; Min.y -= nRadius; Min.z -= nRadius;
            Max.x += nRadius; Max.y += nRadius; Max.z += nRadius;
        }
        //! value is added to min and subtracted from max
        public void Contract(int nRadius)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Min.x += nRadius; Min.y += nRadius; Min.z += nRadius;
            Max.x -= nRadius; Max.y -= nRadius; Max.z -= nRadius;
        }

        public void Scale(int sx, int sy, int sz)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            scale_side(ref Min.x, ref Max.x, sx);
            scale_side(ref Min.y, ref Max.y, sy);
            scale_side(ref Min.z, ref Max.z, sz);
        }

        public void Contain(Vector3i v)
        {
            Min.x = Math.Min(Min.x, v.x);
            Min.y = Math.Min(Min.y, v.y);
            Min.z = Math.Min(Min.z, v.z);
            Max.x = Math.Max(Max.x, v.x);
            Max.y = Math.Max(Max.y, v.y);
            Max.z = Math.Max(Max.z, v.z);
        }

        public void Contain(AxisAlignedBox3i box)
        {
            Min.x = Math.Min(Min.x, box.Min.x);
            Min.y = Math.Min(Min.y, box.Min.y);
            Min.z = Math.Min(Min.z, box.Min.z);
            Max.x = Math.Max(Max.x, box.Max.x);
            Max.y = Math.Max(Max.y, box.Max.y);
            Max.z = Math.Max(Max.z, box.Max.z);
        }


        public void Contain(Vector3d v)
        {
            Min.x = Math.Min(Min.x, MathUtil.FloorToIntSaturating(v.x));
            Min.y = Math.Min(Min.y, MathUtil.FloorToIntSaturating(v.y));
            Min.z = Math.Min(Min.z, MathUtil.FloorToIntSaturating(v.z));
            Max.x = Math.Max(Max.x, MathUtil.FloorToIntSaturating(v.x));
            Max.y = Math.Max(Max.y, MathUtil.FloorToIntSaturating(v.y));
            Max.z = Math.Max(Max.z, MathUtil.FloorToIntSaturating(v.z));
        }

        public void Contain(AxisAlignedBox3d box)
        {
            Min.x = Math.Min(Min.x, MathUtil.FloorToIntSaturating(box.Min.x));
            Min.y = Math.Min(Min.y, MathUtil.FloorToIntSaturating(box.Min.y));
            Min.z = Math.Min(Min.z, MathUtil.FloorToIntSaturating(box.Min.z));
            Max.x = Math.Max(Max.x, MathUtil.FloorToIntSaturating(box.Max.x));
            Max.y = Math.Max(Max.y, MathUtil.FloorToIntSaturating(box.Max.y));
            Max.z = Math.Max(Max.z, MathUtil.FloorToIntSaturating(box.Max.z));

        }


        public AxisAlignedBox3i Intersect(AxisAlignedBox3i box)
        {
            AxisAlignedBox3i intersect = new AxisAlignedBox3i(
                Math.Max(Min.x, box.Min.x), Math.Max(Min.y, box.Min.y), Math.Max(Min.z, box.Min.z),
                Math.Min(Max.x, box.Max.x), Math.Min(Max.y, box.Max.y), Math.Min(Max.z, box.Max.z));
            if (intersect.Height <= 0 || intersect.Width <= 0 || intersect.Depth <= 0)
                return AxisAlignedBox3i.Empty;
            else
                return intersect;
        }



        public bool Contains(Vector3i v)
        {
            return (Min.x <= v.x) && (Min.y <= v.y) && (Min.z <= v.z)
                && (Max.x >= v.x) && (Max.y >= v.y) && (Max.z >= v.z);
        }
        public bool Intersects(AxisAlignedBox3i box)
        {
            return !((box.Max.x <= Min.x) || (box.Min.x >= Max.x)
                || (box.Max.y <= Min.y) || (box.Min.y >= Max.y)
                || (box.Max.z <= Min.z) || (box.Min.z >= Max.z));
        }


        public double DistanceSquared(Vector3i v)
        {
            double dx = (v.x < Min.x) ? (double)Min.x - v.x : (v.x > Max.x ? (double)v.x - Max.x : 0);
            double dy = (v.y < Min.y) ? (double)Min.y - v.y : (v.y > Max.y ? (double)v.y - Max.y : 0);
            double dz = (v.z < Min.z) ? (double)Min.z - v.z : (v.z > Max.z ? (double)v.z - Max.z : 0);
            return dx * dx + dy * dy + dz * dz;
        }
        public int Distance(Vector3i v)
        {
            return MathUtil.ToIntSaturating(Math.Sqrt(DistanceSquared(v)));
        }


        public Vector3i NearestPoint(Vector3i v)
        {
            int x = (v.x < Min.x) ? Min.x : (v.x > Max.x ? Max.x : v.x);
            int y = (v.y < Min.y) ? Min.y : (v.y > Max.y ? Max.y : v.y);
            int z = (v.z < Min.z) ? Min.z : (v.z > Max.z ? Max.z : v.z);
            return new Vector3i(x, y, z);
        }


        /// <summary>
        /// Clamp v to grid bounds [min, max]
        /// </summary>
        public Vector3i ClampInclusive(Vector3i v) {
            return new Vector3i(
                MathUtil.Clamp(v.x, Min.x, Max.x),
                MathUtil.Clamp(v.y, Min.y, Max.y),
                MathUtil.Clamp(v.z, Min.z, Max.z));
        }

        /// <summary>
        /// clamp v to grid bounds [min,max)
        /// </summary>
        public Vector3i ClampExclusive(Vector3i v) {
            return new Vector3i(
                MathUtil.Clamp(v.x, Min.x, Max.x-1),
                MathUtil.Clamp(v.y, Min.y, Max.y-1),
                MathUtil.Clamp(v.z, Min.z, Max.z-1));
        }



        //! relative translation
        public void Translate(Vector3i vTranslate)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Min.Add(vTranslate);
            Max.Add(vTranslate);
        }

        public void MoveMin(Vector3i vNewMin)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Max.x = vNewMin.x + (Max.x - Min.x);
            Max.y = vNewMin.y + (Max.y - Min.y);
            Max.z = vNewMin.z + (Max.z - Min.z);
            Min.Set(vNewMin);
        }
        public void MoveMin(int fNewX, int fNewY, int fNewZ)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Max.x = fNewX + (Max.x - Min.x);
            Max.y = fNewY + (Max.y - Min.y);
            Max.z = fNewZ + (Max.z - Min.z);
            Min.Set(fNewX, fNewY, fNewZ);
        }




        public IEnumerable<Vector3i> IndicesInclusive() {
            // the int counters would wrap around and never end at int.MaxValue: long counters there
            return (Max.x == int.MaxValue || Max.y == int.MaxValue || Max.z == int.MaxValue) ?
                indices_inclusive_long() : indices_inclusive_int();
        }
        IEnumerable<Vector3i> indices_inclusive_int() {
            for ( int zi = Min.z; zi <= Max.z; ++zi) {
                for (int yi = Min.y; yi <= Max.y; ++yi) {
                    for (int xi = Min.x; xi <= Max.x; ++xi)
                        yield return new Vector3i(xi, yi, zi);
                }
            }
        }
        IEnumerable<Vector3i> indices_inclusive_long() {
            for (long zi = Min.z; zi <= Max.z; ++zi) {
                for (long yi = Min.y; yi <= Max.y; ++yi) {
                    for (long xi = Min.x; xi <= Max.x; ++xi)
                        yield return new Vector3i((int)xi, (int)yi, (int)zi);
                }
            }
        }
        public IEnumerable<Vector3i> IndicesExclusive() {
            for ( int zi = Min.z; zi < Max.z; ++zi) {
                for (int yi = Min.y; yi < Max.y; ++yi) {
                    for (int xi = Min.x; xi < Max.x; ++xi)
                        yield return new Vector3i(xi, yi, zi);
                }
            }
        }



        public override string ToString()
        {
            return string.Format("x[{0},{1}] y[{2},{3}] z[{4},{5}]", Min.x, Max.x, Min.y, Max.y, Min.z, Max.z);
        }




    }
}
