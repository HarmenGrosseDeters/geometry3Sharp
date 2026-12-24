// copied from tests/geometry3Sharp.Tests/Harness (ContactAssemblies.cs: Rat; BooleanFuzzCases.cs: BooleanFuzzShapes), whose
// files need internals of the library
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary> an exact rational </summary>
    public struct Rat : IComparable<Rat>, IEquatable<Rat>
    {
        public readonly BigInteger N, D;     // D > 0, reduced
        public Rat(BigInteger n, BigInteger d)
        {
            if (d.IsZero) throw new DivideByZeroException();
            if (d.Sign < 0) { n = -n; d = -d; }
            BigInteger g = BigInteger.GreatestCommonDivisor(n, d);
            if (g.IsOne == false && g.IsZero == false) { n /= g; d /= g; }
            if (n.IsZero) d = BigInteger.One;
            N = n; D = d;
        }
        public static Rat Int(long v) => new Rat(v, 1);
        public static readonly Rat Zero = new Rat(0, 1);
        public static Rat operator +(Rat a, Rat b) => new Rat(a.N * b.D + b.N * a.D, a.D * b.D);
        public static Rat operator -(Rat a, Rat b) => new Rat(a.N * b.D - b.N * a.D, a.D * b.D);
        public static Rat operator *(Rat a, Rat b) => new Rat(a.N * b.N, a.D * b.D);
        public static Rat operator /(Rat a, Rat b) => new Rat(a.N * b.D, a.D * b.N);
        public static Rat operator -(Rat a) => new Rat(-a.N, a.D);
        public int Sign => N.Sign;
        public int CompareTo(Rat o) => (N * o.D).CompareTo(o.N * D);
        public bool Equals(Rat o) => N == o.N && D == o.D;
        public override bool Equals(object obj) => obj is Rat r && Equals(r);
        public override int GetHashCode() => N.GetHashCode() * 31 + D.GetHashCode();
        public static bool operator ==(Rat a, Rat b) => a.Equals(b);
        public static bool operator !=(Rat a, Rat b) => a.Equals(b) == false;
        public static bool operator <(Rat a, Rat b) => a.CompareTo(b) < 0;
        public static bool operator >(Rat a, Rat b) => a.CompareTo(b) > 0;
        public static bool operator <=(Rat a, Rat b) => a.CompareTo(b) <= 0;
        public static bool operator >=(Rat a, Rat b) => a.CompareTo(b) >= 0;
        public override string ToString() => D.IsOne ? N.ToString() : N + "/" + D;
    }

    /// <summary> Mesh builders of the Boolean fuzzer: everything is procedural, nothing is read from a file. </summary>
    public static class BooleanFuzzShapes
    {
        public static DMesh3 FromBits(long[] coordinates, int[] triangles)
        {
            var m = new DMesh3();
            for (int i = 0; i < coordinates.Length; i += 3)
                m.AppendVertex(new Vector3d(BitConverter.Int64BitsToDouble(coordinates[i]), BitConverter.Int64BitsToDouble(coordinates[i + 1]), BitConverter.Int64BitsToDouble(coordinates[i + 2])));
            for (int i = 0; i < triangles.Length; i += 3)
                m.AppendTriangle(triangles[i], triangles[i + 1], triangles[i + 2]);
            return m;
        }

        /// <summary> an outward-oriented box of 8 vertices and 12 triangles </summary>
        public static DMesh3 Box(Vector3d lo, Vector3d hi)
        {
            var m = new DMesh3();
            for (int k = 0; k < 8; ++k)
                m.AppendVertex(new Vector3d((k & 1) == 0 ? lo.x : hi.x, (k & 2) == 0 ? lo.y : hi.y, (k & 4) == 0 ? lo.z : hi.z));
            int[][] quads = {
                new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 } };
            foreach (int[] q in quads) {
                m.AppendTriangle(q[0], q[1], q[2]);
                m.AppendTriangle(q[0], q[2], q[3]);
            }
            return m;
        }

        public static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => Box(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));

        /// <summary> an outward-oriented tetrahedron, or null if the points are coplanar </summary>
        public static DMesh3 Tet(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            double det = (b - a).Dot((c - a).Cross(d - a));
            if (det == 0) return null;
            if (det < 0) { Vector3d t = b; b = c; c = t; }
            var m = new DMesh3();
            int ia = m.AppendVertex(a), ib = m.AppendVertex(b), ic = m.AppendVertex(c), id = m.AppendVertex(d);
            m.AppendTriangle(ia, ic, ib); m.AppendTriangle(ia, ib, id); m.AppendTriangle(ib, ic, id); m.AppendTriangle(ic, ia, id);
            return m;
        }

        public static DMesh3 Map(DMesh3 mesh, Func<Vector3d, Vector3d> f)
        {
            var m = new DMesh3(mesh);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, f(m.GetVertex(v)));
            return m;
        }

        public static DMesh3 Reversed(DMesh3 mesh)
        {
            var m = new DMesh3();
            var map = new Dictionary<int, int>();
            foreach (int v in mesh.VertexIndices()) map[v] = m.AppendVertex(mesh.GetVertex(v));
            foreach (int t in mesh.TriangleIndices()) { Index3i f = mesh.GetTriangle(t); m.AppendTriangle(map[f.a], map[f.c], map[f.b]); }
            return m;
        }

        /// <summary> the meshes as one mesh (separate vertices) </summary>
        public static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) {
                var map = new Dictionary<int, int>();
                foreach (int v in p.VertexIndices()) map[v] = m.AppendVertex(p.GetVertex(v));
                foreach (int t in p.TriangleIndices()) { Index3i f = p.GetTriangle(t); m.AppendTriangle(map[f.a], map[f.b], map[f.c]); }
            }
            return m;
        }

        /// <summary> the mesh without some triangles (an open mesh) </summary>
        public static DMesh3 Without(DMesh3 mesh, params int[] triangles)
        {
            var m = new DMesh3(mesh);
            foreach (int t in triangles) m.RemoveTriangle(t, true, false);
            return new DMesh3(m, true);
        }

        /// <summary>
        /// x moved by k units in the last place (k of either sign); a zero moves by k * 2^-52, the unit of the coordinates
        /// around it (its own unit, 2^-1074, is outside the supported range of the rounding, 2^-200 .. 2^200)
        /// </summary>
        public static double Ulps(double x, int k)
        {
            if (k == 0) return x;
            if (x == 0) return k * MathUtil.Epsilon;
            long bits = BitConverter.DoubleToInt64Bits(x);
            long moved = (bits & long.MaxValue) + k;   // the magnitude grows with k
            return moved < 0 ? -x : BitConverter.Int64BitsToDouble(moved | (bits & long.MinValue));
        }
    }
}
