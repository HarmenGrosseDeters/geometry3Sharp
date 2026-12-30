using System;

namespace g3
{
    /// <summary>
    /// Where a point that a cut inserts lies on its edge or triangle: the parameters for DMesh3.SplitEdge and PokeTriangle,
    /// which interpolate the vertex normals, colors and UVs there (a split at the midpoint, moved afterwards, keeps the
    /// attributes of the midpoint). Degenerate input gives the midpoint or centroid.
    /// </summary>
    internal static class CutParameters
    {
        /// <summary> parameter in [0,1] of the point of the segment a-b nearest to p </summary>
        public static double OnEdge(Vector3d a, Vector3d b, Vector3d p)
        {
            Vector3d d = b - a;
            double m = d.MaxAbs;
            d /= m;         // (scaled, so that the squares neither overflow nor underflow)
            double t = ((p - a) / m).Dot(d) / d.Dot(d);
            return double.IsNaN(t) ? 0.5 : MathUtil.Clamp(t, 0.0, 1.0);
        }

        /// <summary> barycentric weights in [0,1] of the point p of the triangle a, b, c </summary>
        public static Vector3d InTriangle(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
        {
            Vector3d u = a - c, v = b - c, w = p - c;
            double m = Math.Max(u.MaxAbs, v.MaxAbs);
            u /= m; v /= m; w /= m;
            Vector3d n = u.Cross(v);
            double nn = n.Dot(n);
            double wa = Math.Max(0, w.Cross(v).Dot(n) / nn), wb = Math.Max(0, u.Cross(w).Dot(n) / nn);
            double wc = Math.Max(0, 1 - wa - wb);
            double sum = wa + wb + wc;
            if (!(sum > 0 && sum < double.MaxValue))
                return Vector3d.One / 3.0;
            return new Vector3d(wa / sum, wb / sum, wc / sum);
        }
    }
}
