using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The parts of a closed mesh that are not where they belong (#3463), without any rounding and without the predicates of the library: the coordinates as
    /// integers, and the winding number of the rest at the exact middle of every triangle of the part. (A middle rounded to doubles can lie on the other side
    /// of a surface less than a unit in the last place away: a judge that asked there called 13 of 19 right results wrong.)
    /// </summary>
    static class ExactPlaces
    {
        /// <summary> the solid parts that lie inside the rest, and the hollow spaces that do not lie inside it ("" if none) </summary>
        public static string Wrong(DMesh3 mesh)
        {
            var components = new MeshConnectedComponents(mesh);
            components.FindConnectedT();
            if (components.Count < 2)
                return "";
            BigInteger[][] points = Integers(mesh);
            BigInteger[][] corners(int t) { Index3i v = mesh.GetTriangle(t); return new[] { points[v.a], points[v.b], points[v.c] }; }
            List<List<BigInteger[][]>> parts = components.Components.Select(c => c.Indices.Select(corners).ToList()).ToList();
            string wrong = "";
            for (int i = 0; i < parts.Count; ++i) {
                BigInteger volume = 0;
                foreach (BigInteger[][] t in parts[i])
                    volume += t[0][0] * (t[1][1] * t[2][2] - t[1][2] * t[2][1]) - t[0][1] * (t[1][0] * t[2][2] - t[1][2] * t[2][0]) + t[0][2] * (t[1][0] * t[2][1] - t[1][1] * t[2][0]);
                List<BigInteger[][]> rest = parts.Where((p, k) => k != i).SelectMany(p => p).ToList();
                int count = parts[i].Count(t => {
                    BigInteger[] middle = { (t[0][0] + t[1][0] + t[2][0]) / 3, (t[0][1] + t[1][1] + t[2][1]) / 3, (t[0][2] + t[1][2] + t[2][2]) / 3 };
                    int? w = Winding(middle, rest);
                    return w != null && w != (volume.Sign > 0 ? 0 : 1);
                });
                if (count > 0)
                    wrong += $" {(volume.Sign > 0 ? "solid" : "hollow")} part of {parts[i].Count} triangles, {count} of them on the wrong side";
            }
            return wrong;
        }

        // the coordinates times a common power of two and times 3 (so the middle of a triangle is an integer)
        static BigInteger[][] Integers(DMesh3 mesh)
        {
            int exponent(double x) => Math.Max((int)((BitConverter.DoubleToInt64Bits(x) >> 52) & 2047), 1);
            int low = mesh.Vertices().SelectMany(p => new[] { p.x, p.y, p.z }).Where(x => x != 0).Select(exponent).DefaultIfEmpty(1).Min();
            BigInteger integer(double x)
            {
                long bits = BitConverter.DoubleToInt64Bits(x);
                BigInteger f = bits & 0xFFFFFFFFFFFFFL;
                if (((bits >> 52) & 2047) > 0)
                    f += 1L << 52;
                return x == 0 ? 0 : 3 * (x < 0 ? -f : f) << (exponent(x) - low);
            }
            var points = new BigInteger[mesh.MaxVertexID][];
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                points[v] = new[] { integer(p.x), integer(p.y), integer(p.z) };
            }
            return points;
        }

        // the winding number at p along the ray in the direction +z; null if p is on a triangle
        static int? Winding(BigInteger[] p, List<BigInteger[][]> triangles)
        {
            int winding = 0;
            foreach (BigInteger[][] t in triangles) {
                int cover = Passing(p, t[0], t[1]) + Passing(p, t[1], t[2]) + Passing(p, t[2], t[0]);
                BigInteger[] n = new BigInteger[3];
                for (int k = 0; k < 3; ++k) {
                    int i = (k + 1) % 3, j = (k + 2) % 3;
                    n[k] = (t[1][i] - t[0][i]) * (t[2][j] - t[0][j]) - (t[1][j] - t[0][j]) * (t[2][i] - t[0][i]);
                }
                int side = (n[0] * (p[0] - t[0][0]) + n[1] * (p[1] - t[0][1]) + n[2] * (p[2] - t[0][2])).Sign;
                if (side == 0 && IsInside(p, t, n))
                    return null;
                if (cover * side < 0)
                    winding += cover;
            }
            return winding;
        }

        static int Turn(BigInteger[] p, BigInteger[] a, BigInteger[] b, int i, int j) => ((b[i] - a[i]) * (p[j] - a[j]) - (b[j] - a[j]) * (p[i] - a[i])).Sign;

        // the edge passes the ray from p in the direction +x, seen from above: up (1), down (-1) or not
        static int Passing(BigInteger[] p, BigInteger[] a, BigInteger[] b)
        {
            bool up = a[1] <= p[1] && p[1] < b[1], down = b[1] <= p[1] && p[1] < a[1];
            return up && Turn(p, a, b, 0, 1) > 0 ? 1 : down && Turn(p, a, b, 0, 1) < 0 ? -1 : 0;
        }

        // p in the plane of the triangle: is it in the triangle? (seen along an axis the plane does not contain)
        static bool IsInside(BigInteger[] p, BigInteger[][] t, BigInteger[] n)
        {
            int k = n[2].IsZero == false ? 2 : n[1].IsZero == false ? 1 : 0, i = (k + 1) % 3, j = (k + 2) % 3;
            int a = Turn(p, t[0], t[1], i, j), b = Turn(p, t[1], t[2], i, j), c = Turn(p, t[2], t[0], i, j);
            return (a >= 0 && b >= 0 && c >= 0) || (a <= 0 && b <= 0 && c <= 0);
        }
    }
}
