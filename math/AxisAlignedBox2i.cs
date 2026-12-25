using System;
using System.Collections.Generic;



namespace g3
{
    public struct AxisAlignedBox2i : IComparable<AxisAlignedBox2i>, IEquatable<AxisAlignedBox2i>
    {
        public Vector2i Min;
        public Vector2i Max;

        public static readonly AxisAlignedBox2i Empty = new AxisAlignedBox2i(false);
        public static readonly AxisAlignedBox2i Zero = new AxisAlignedBox2i(0);
        public static readonly AxisAlignedBox2i UnitPositive = new AxisAlignedBox2i(1);
        public static readonly AxisAlignedBox2i Infinite =
            new AxisAlignedBox2i(int.MinValue, int.MinValue, int.MaxValue, int.MaxValue);


        public AxisAlignedBox2i(bool bIgnore)
        {
            Min = new Vector2i(int.MaxValue, int.MaxValue);
            Max = new Vector2i(int.MinValue, int.MinValue);
        }

        public AxisAlignedBox2i(int xmin, int ymin, int xmax, int ymax)
        {
            Min = new Vector2i(xmin, ymin);
            Max = new Vector2i(xmax, ymax);
        }

        public AxisAlignedBox2i(int fCubeSize)
        {
            Min = new Vector2i(0, 0);
            Max = new Vector2i(fCubeSize, fCubeSize);
        }

        public AxisAlignedBox2i(int fWidth, int fHeight)
        {
            Min = new Vector2i(0, 0);
            Max = new Vector2i(fWidth, fHeight);
        }

        public AxisAlignedBox2i(Vector2i vMin, Vector2i vMax)
        {
            Min = new Vector2i(Math.Min(vMin.x, vMax.x), Math.Min(vMin.y, vMax.y));
            Max = new Vector2i(Math.Max(vMin.x, vMax.x), Math.Max(vMin.y, vMax.y));
        }

        public AxisAlignedBox2i(Vector2i vCenter, int fHalfWidth, int fHalfHeight, int fHalfDepth)
        {
            Min = new Vector2i(vCenter.x - fHalfWidth, vCenter.y - fHalfHeight);
            Max = new Vector2i(vCenter.x + fHalfWidth, vCenter.y + fHalfHeight);
        }
        public AxisAlignedBox2i(Vector2i vCenter, int fHalfSize)
        {
            Min = new Vector2i(vCenter.x - fHalfSize, vCenter.y - fHalfSize);
            Max = new Vector2i(vCenter.x + fHalfSize, vCenter.y + fHalfSize);
        }

        public AxisAlignedBox2i(Vector2i vCenter) {
            Min = Max = vCenter;
        }

        public int Width {
            get { return (Max.x > Min.x) ? Max.x - Min.x : 0; }
        }
        public int Height {
            get { return (Max.y > Min.y) ? Max.y - Min.y : 0; }
        }


        public int Area
        {
            get { return Width * Height; }
        }
        public int DiagonalLength
        {
            get {
                double dx = side(Min.x, Max.x), dy = side(Min.y, Max.y);
                return MathUtil.ToIntSaturating(Math.Sqrt(dx*dx + dy*dy));
            }
        }
        public int MaxDim
        {
            get { return Math.Max(Width, Height); }
        }

        public Vector2i Diagonal
        {
            get { return (this == Empty) ? Vector2i.Zero : new Vector2i(Max.x - Min.x, Max.y - Min.y); }
        }
        public Vector2i Extents
        {
            get { return new Vector2i((Max.x - Min.x)/2, (Max.y - Min.y)/2); }
        }
        public Vector2i Center
        {
            get { return new Vector2i((Min.x + Max.x)/2, (Min.y + Max.y)/2); }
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

        public static bool operator ==(AxisAlignedBox2i a, AxisAlignedBox2i b) {
            return a.Min == b.Min && a.Max == b.Max;
        }
        public static bool operator !=(AxisAlignedBox2i a, AxisAlignedBox2i b) {
            return a.Min != b.Min || a.Max != b.Max;
        }
        public override bool Equals(object obj) {
            return obj is AxisAlignedBox2i && this == (AxisAlignedBox2i)obj;
        }
        public bool Equals(AxisAlignedBox2i other) {
            return this == other;
        }
        public int CompareTo(AxisAlignedBox2i other) {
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


        //! 0 == bottom-left, 1 = bottom-right, 2 == top-right, 3 == top-left
        public Vector2i GetCorner(int i)
        {
            return new Vector2i((i % 3 == 0) ? Min.x : Max.x, (i < 2) ? Min.y : Max.y);
        }

        //! value is subtracted from min and added to max
        public void Expand(int nRadius)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Min.x -= nRadius; Min.y -= nRadius;
            Max.x += nRadius; Max.y += nRadius;
        }
        //! value is added to min and subtracted from max
        public void Contract(int nRadius)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Min.x += nRadius; Min.y += nRadius;
            Max.x -= nRadius; Max.y -= nRadius;
        }

        public void Scale(int sx, int sy, int sz)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            scale_side(ref Min.x, ref Max.x, sx);
            scale_side(ref Min.y, ref Max.y, sy);
        }

        public void Contain(Vector2i v)
        {
            Min.x = Math.Min(Min.x, v.x);
            Min.y = Math.Min(Min.y, v.y);
            Max.x = Math.Max(Max.x, v.x);
            Max.y = Math.Max(Max.y, v.y);
        }

        public void Contain(AxisAlignedBox2i box)
        {
            Min.x = Math.Min(Min.x, box.Min.x);
            Min.y = Math.Min(Min.y, box.Min.y);
            Max.x = Math.Max(Max.x, box.Max.x);
            Max.y = Math.Max(Max.y, box.Max.y);
        }


        public void Contain(Vector3d v)
        {
            Min.x = Math.Min(Min.x, MathUtil.FloorToIntSaturating(v.x));
            Min.y = Math.Min(Min.y, MathUtil.FloorToIntSaturating(v.y));
            Max.x = Math.Max(Max.x, MathUtil.FloorToIntSaturating(v.x));
            Max.y = Math.Max(Max.y, MathUtil.FloorToIntSaturating(v.y));
        }

        public void Contain(AxisAlignedBox3d box)
        {
            Min.x = Math.Min(Min.x, MathUtil.FloorToIntSaturating(box.Min.x));
            Min.y = Math.Min(Min.y, MathUtil.FloorToIntSaturating(box.Min.y));
            Max.x = Math.Max(Max.x, MathUtil.FloorToIntSaturating(box.Max.x));
            Max.y = Math.Max(Max.y, MathUtil.FloorToIntSaturating(box.Max.y));
        }


        public AxisAlignedBox2i Intersect(AxisAlignedBox2i box)
        {
            AxisAlignedBox2i intersect = new AxisAlignedBox2i(
                Math.Max(Min.x, box.Min.x), Math.Max(Min.y, box.Min.y), 
                Math.Min(Max.x, box.Max.x), Math.Min(Max.y, box.Max.y) );
            if (intersect.Height <= 0 || intersect.Width <= 0)
                return AxisAlignedBox2i.Empty;
            else
                return intersect;
        }



        public bool Contains(Vector2i v) {
            return (Min.x <= v.x) && (Min.y <= v.y)
                && (Max.x >= v.x) && (Max.y >= v.y);
        }
        public bool Contains(ref Vector2i v) {
            return (Min.x <= v.x) && (Min.y <= v.y)
                && (Max.x >= v.x) && (Max.y >= v.y);
        }


        public bool Contains(AxisAlignedBox2i box) {
            return Contains(ref box.Min) && Contains(ref box.Max);
        }
        public bool Contains(ref AxisAlignedBox2i box) {
            return Contains(ref box.Min) && Contains(ref box.Max);
        }



        public bool Intersects(AxisAlignedBox2i box)
        {
            return !((box.Max.x <= Min.x) || (box.Min.x >= Max.x)
                || (box.Max.y <= Min.y) || (box.Min.y >= Max.y));
        }


        public double DistanceSquared(Vector2i v)
        {
            double dx = (v.x < Min.x) ? (double)Min.x - v.x : (v.x > Max.x ? (double)v.x - Max.x : 0);
            double dy = (v.y < Min.y) ? (double)Min.y - v.y : (v.y > Max.y ? (double)v.y - Max.y : 0);
            return dx * dx + dy * dy;
        }
        public int Distance(Vector2i v)
        {
            return MathUtil.ToIntSaturating(Math.Sqrt(DistanceSquared(v)));
        }


        public Vector2i NearestPoint(Vector2i v)
        {
            int x = (v.x < Min.x) ? Min.x : (v.x > Max.x ? Max.x : v.x);
            int y = (v.y < Min.y) ? Min.y : (v.y > Max.y ? Max.y : v.y);
            return new Vector2i(x, y);
        }



        //! relative translation
        public void Translate(Vector2i vTranslate)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Min += vTranslate;
            Max += vTranslate;
        }

        public void MoveMin(Vector2i vNewMin)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Max.x = vNewMin.x + (Max.x - Min.x);
            Max.y = vNewMin.y + (Max.y - Min.y);
            Min = vNewMin;
        }
        public void MoveMin(int fNewX, int fNewY)
        {
            if (this == Empty) return;      // (its int.MaxValue / int.MinValue limits would wrap around)
            Max.x = fNewX + (Max.x - Min.x);
            Max.y = fNewY + (Max.y - Min.y);
            Min= new Vector2i(fNewX, fNewY);
        }




        public IEnumerable<Vector2i> IndicesInclusive() {
            // the int counters would wrap around and never end at int.MaxValue: long counters there
            return (Max.x == int.MaxValue || Max.y == int.MaxValue) ? indices_inclusive_long() : indices_inclusive_int();
        }
        IEnumerable<Vector2i> indices_inclusive_int() {
            for (int yi = Min.y; yi <= Max.y; ++yi) {
                for (int xi = Min.x; xi <= Max.x; ++xi)
                    yield return new Vector2i(xi, yi);
            }
        }
        IEnumerable<Vector2i> indices_inclusive_long() {
            for (long yi = Min.y; yi <= Max.y; ++yi) {
                for (long xi = Min.x; xi <= Max.x; ++xi)
                    yield return new Vector2i((int)xi, (int)yi);
            }
        }
        public IEnumerable<Vector2i> IndicesExclusive() {
            for (int yi = Min.y; yi < Max.y; ++yi) {
                for (int xi = Min.x; xi < Max.x; ++xi)
                    yield return new Vector2i(xi, yi);
            }
        }


        public override string ToString()
        {
            return string.Format("x[{0},{1}] y[{2},{3}]", Min.x, Max.x, Min.y, Max.y);
        }




    }
}
