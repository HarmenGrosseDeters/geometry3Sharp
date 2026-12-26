using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    // Port of Wm5Query2Int64 from WildMagic5 library by David Eberly / geometrictools.com

    /// <summary>
    /// 2D queries for integer coordinates. 
    /// Note that input Vector2d values are directly cast to int64 - you must
    /// scale them to suitable coordinates yourself!
    /// The signs are exact for all of these integers. A coordinate outside the int64 range counts as the end of the
    /// range (+-2^63), NaN as 0.
    /// </summary>
    public class Query2Int64 : Query2d
    {

        public Query2Int64(IList<Vector2d> Vertices) : base(Vertices)
        {
        }


        public override int ToLine(ref Vector2d test, int v0, int v1)
        {
            Vector2d vec0 = mVertices[v0], vec1 = mVertices[v1];

            long px = MathUtil.ToLongSaturating(test.x), py = MathUtil.ToLongSaturating(test.y);
            long ax = MathUtil.ToLongSaturating(vec0.x), ay = MathUtil.ToLongSaturating(vec0.y);
            long bx = MathUtil.ToLongSaturating(vec1.x), by = MathUtil.ToLongSaturating(vec1.y);

            // All coordinates in [-2^30, 2^30): the differences are below 2^31, the products below 2^62, so nothing overflows
            // (for a coordinate near the ends of the range the sum wraps to a negative number, whose highest bit is set).
            const long Half = 1L << 30;
            ulong all = unchecked((ulong)(px + Half) | (ulong)(py + Half) | (ulong)(ax + Half) | (ulong)(ay + Half)
                | (ulong)(bx + Half) | (ulong)(by + Half));
            if (all < 2 * (ulong)Half) {
                long det = (px - ax) * (by - ay) - (bx - ax) * (py - ay);
                return (det > 0 ? +1 : (det < 0 ? -1 : 0));
            }
            return -ExactPredicates.Orient2d(ToInteger(vec0), ToInteger(vec1), ToInteger(test));
        }


        // (ToTriangle of the base class asks ToLine for the sides, and this for a triangle without area)
        private protected override bool InTriangleBounds(Vector2d test, int v0, int v1, int v2)
        {
            Vector2d p = ToInteger(test);
            return MathUtil.InTriangleBounds(ref p, ToInteger(mVertices[v0]), ToInteger(mVertices[v1]), ToInteger(mVertices[v2]));
        }


        public override int ToCircumcircle(ref Vector2d test, int v0, int v1, int v2)
        {
            return -ExactPredicates.InCircle(ToInteger(mVertices[v0]), ToInteger(mVertices[v1]), ToInteger(mVertices[v2]), ToInteger(test));
        }


        // The coordinates cast to int64, kept as doubles: every value the cast gives is a double (2^63 for long.MaxValue). The
        // products of the determinants don't fit into int64 (the circle test needs four times the bits of a coordinate), so
        // the exact predicates decide.
        static Vector2d ToInteger(Vector2d v)
        {
            return new Vector2d(ToInteger(v.x), ToInteger(v.y));
        }

        static double ToInteger(double f)
        {
            const double Limit = 9223372036854775808.0;     // 2^63
            if (double.IsNaN(f)) return 0;
            return f >= Limit ? Limit : (f <= -Limit ? -Limit : Math.Truncate(f));
        }
    }
}
