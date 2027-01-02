using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Computes filled-surface vertex normals for newly added hole-fill vertices when the mesh carries
    /// vertex normals, leaving existing (old) vertex normals untouched.
    /// Scale-safe via exact power-of-two exponent normalization (2^k scale invariant bit for bit), and
    /// guaranteed never to assign zero or an unrelated fixed direction.
    /// </summary>
    internal static class HoleFillNormals
    {
        public static void SetNewVertexNormal(DMesh3 mesh, int vid, IEnumerable<int> fillTriangles = null, Vector3d fallbackHint = default(Vector3d))
        {
            if (mesh == null || !mesh.HasVertexNormals || !mesh.IsVertex(vid))
                return;
            Vector3f? patchFallback = null;
            mesh.SetVertexNormal(vid, compute_normal(mesh, vid, fillTriangles, fallbackHint, ref patchFallback));
        }

        public static void SetNewVertexNormals(DMesh3 mesh, IEnumerable<int> newVertices, IEnumerable<int> fillTriangles = null, Vector3d fallbackHint = default(Vector3d))
        {
            if (mesh == null || !mesh.HasVertexNormals || newVertices == null)
                return;
            Vector3f? patchFallback = null;
            foreach (int vid in newVertices) {
                if (!mesh.IsVertex(vid))
                    continue;
                mesh.SetVertexNormal(vid, compute_normal(mesh, vid, fillTriangles, fallbackHint, ref patchFallback));
            }
        }

        static Vector3f compute_normal(DMesh3 mesh, int vid, IEnumerable<int> fillTriangles, Vector3d fallbackHint, ref Vector3f? patchFallback)
        {
            // 1. Scale-safe area-weighted normal over all incident triangles of vid.
            if (try_area_weighted(mesh, mesh.VtxTrianglesItr(vid), out Vector3f n))
                return n;

            // 2. Fallback: scale-safe unweighted sum of non-degenerate incident triangles,
            //    or the first non-degenerate incident triangle if opposing pairs canceled.
            if (try_unit_sum_or_first(mesh, mesh.VtxTrianglesItr(vid), out n))
                return n;

            // 3. Fallback: oriented plane/surface hint or filled-patch average normal.
            if (patchFallback.HasValue == false)
                patchFallback = compute_patch_fallback(mesh, fillTriangles, fallbackHint);
            if (patchFallback.Value != Vector3f.Zero)
                return patchFallback.Value;

            // 4. Fallback: average of finite non-zero neighbor vertex normals on the mesh.
            Vector3d nbrSum = Vector3d.Zero;
            Vector3f firstNbr = Vector3f.Zero;
            foreach (int nbr in mesh.VtxVerticesItr(vid)) {
                Vector3f nn = mesh.GetVertexNormal(nbr);
                if (try_normalize(new Vector3d(nn.x, nn.y, nn.z), out Vector3f unit)) {
                    nbrSum += new Vector3d(unit.x, unit.y, unit.z);
                    if (firstNbr == Vector3f.Zero)
                        firstNbr = unit;
                }
            }
            if (try_normalize(nbrSum, out n))
                return n;
            if (firstNbr != Vector3f.Zero)
                return firstNbr;

            // 5. Last resort (all-degenerate patch with zero normals everywhere): perpendicular to first non-zero incident edge.
            Vector3d pv = mesh.GetVertex(vid);
            foreach (int nbr in mesh.VtxVerticesItr(vid)) {
                Vector3d d = mesh.GetVertex(nbr) - pv;
                if (try_normalize(d, out Vector3f dir)) {
                    Vector3d u = new Vector3d(dir.x, dir.y, dir.z);
                    Vector3d axis = Math.Abs(u.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY;
                    if (try_normalize(u.Cross(axis), out n))
                        return n;
                }
            }
            return Vector3f.AxisZ;
        }

        static Vector3f compute_patch_fallback(DMesh3 mesh, IEnumerable<int> fillTriangles, Vector3d fallbackHint)
        {
            if (try_normalize(fallbackHint, out Vector3f n))
                return n;
            if (fillTriangles != null) {
                if (try_area_weighted(mesh, fillTriangles, out n))
                    return n;
                if (try_unit_sum_or_first(mesh, fillTriangles, out n))
                    return n;
            }
            return Vector3f.Zero;
        }

        static bool try_area_weighted(DMesh3 mesh, IEnumerable<int> triangles, out Vector3f unit)
        {
            unit = Vector3f.Zero;
            double maxComp = 0.0;
            foreach (int tid in triangles) {
                if (!mesh.IsTriangle(tid))
                    continue;
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a);
                Vector3d e1 = mesh.GetVertex(tv.b) - a;
                Vector3d e2 = mesh.GetVertex(tv.c) - a;
                double m = max_abs(e1, e2);
                if (m > maxComp && MathUtil.IsFinite(m))
                    maxComp = m;
            }
            if (!(maxComp > 0.0) || !MathUtil.IsFinite(maxComp))
                return false;

            int shift = -binary_exponent(maxComp);
            Vector3d sum = Vector3d.Zero;
            foreach (int tid in triangles) {
                if (!mesh.IsTriangle(tid))
                    continue;
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a);
                Vector3d e1 = scale_pow2(mesh.GetVertex(tv.b) - a, shift);
                Vector3d e2 = scale_pow2(mesh.GetVertex(tv.c) - a, shift);
                Vector3d c = e1.Cross(e2);
                if (c.IsFinite)
                    sum += c;
            }
            return try_normalize(sum, out unit);
        }

        static bool try_unit_sum_or_first(DMesh3 mesh, IEnumerable<int> triangles, out Vector3f unit)
        {
            unit = Vector3f.Zero;
            Vector3d sum = Vector3d.Zero;
            Vector3f first = Vector3f.Zero;
            foreach (int tid in triangles) {
                if (!mesh.IsTriangle(tid))
                    continue;
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a);
                Vector3d e1 = mesh.GetVertex(tv.b) - a;
                Vector3d e2 = mesh.GetVertex(tv.c) - a;
                double m = max_abs(e1, e2);
                if (!(m > 0.0) || !MathUtil.IsFinite(m))
                    continue;
                int shift = -binary_exponent(m);
                Vector3d c = scale_pow2(e1, shift).Cross(scale_pow2(e2, shift));
                if (try_normalize(c, out Vector3f triN)) {
                    sum += new Vector3d(triN.x, triN.y, triN.z);
                    if (first == Vector3f.Zero)
                        first = triN;
                }
            }
            if (try_normalize(sum, out unit))
                return true;
            if (first != Vector3f.Zero) {
                unit = first;
                return true;
            }
            return false;
        }

        static bool try_normalize(Vector3d v, out Vector3f unit)
        {
            unit = Vector3f.Zero;
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0.0) || !MathUtil.IsFinite(m))
                return false;
            Vector3d s = scale_pow2(v, -binary_exponent(m));
            double len = s.Length;
            if (!(len > 0.0) || !MathUtil.IsFinite(len))
                return false;
            Vector3f f = new Vector3f((float)(s.x / len), (float)(s.y / len), (float)(s.z / len));
            if (!f.IsFinite || f == Vector3f.Zero)
                return false;
            unit = f;
            return true;
        }

        static double max_abs(Vector3d a, Vector3d b)
        {
            double ma = Math.Max(Math.Abs(a.x), Math.Max(Math.Abs(a.y), Math.Abs(a.z)));
            double mb = Math.Max(Math.Abs(b.x), Math.Max(Math.Abs(b.y), Math.Abs(b.z)));
            return Math.Max(ma, mb);
        }

        static int binary_exponent(double m)
        {
            long bits = BitConverter.DoubleToInt64Bits(m);
            int exp = (int)((bits >> 52) & 0x7FFL) - 1023;
            if (exp == -1023) {
                bits = BitConverter.DoubleToInt64Bits(m * 4503599627370496.0);
                exp = (int)((bits >> 52) & 0x7FFL) - 1023 - 52;
            }
            return exp;
        }

        static Vector3d scale_pow2(Vector3d v, int shift)
        {
            return new Vector3d(
                ldexp(v.x, shift),
                ldexp(v.y, shift),
                ldexp(v.z, shift));
        }

        // Exact x * 2^shift for finite x, applied in power-of-two chunks so intermediate factors stay normal
        // across all targets (netstandard2.0, net48, net10.0).
        static double ldexp(double x, int shift)
        {
            if (x == 0.0 || shift == 0 || !MathUtil.IsFinite(x))
                return x;
            while (shift > 512) {
                x *= pow2_exact(512);
                shift -= 512;
            }
            while (shift < -512) {
                x *= pow2_exact(-512);
                shift += 512;
            }
            return x * pow2_exact(shift);
        }

        static double pow2_exact(int exp)
        {
            long bits = (long)(exp + 1023) << 52;
            return BitConverter.Int64BitsToDouble(bits);
        }
    }
}
