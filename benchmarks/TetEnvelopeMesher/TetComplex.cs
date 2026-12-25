using System;
using System.Collections.Generic;
using g3;

namespace TetEnvelopeMesher
{
    /// <summary> a growing list of ints without the overhead of List (one per vertex) </summary>
    struct IntList
    {
        public int[] A; public int N;
        public void Add(int v) { if (A == null) A = new int[8]; else if (N == A.Length) Array.Resize(ref A, 2 * N); A[N++] = v; }
        public void Remove(int v)
        {
            for (int i = 0; i < N; ++i) if (A[i] == v) { A[i] = A[--N]; return; }
            throw new InvalidOperationException("IntList: not found");
        }
        public ReadOnlySpan<int> Span => new ReadOnlySpan<int>(A, 0, N);
    }

    /// <summary>
    /// A conforming tet mesh of a box: positions, tets (4 corners each, exact Orient3d &gt; 0), the tets at every vertex, a label per tet
    /// (1 inside, 0 outside) and, while the surface is being inserted, a tag per tet face (the set of surface triangles that cover it, 0 none).
    /// </summary>
    sealed class TetComplex
    {
        public Vector3d[] P = new Vector3d[1024]; public int NV;
        public int[] V = new int[4096]; public int NT;          // V[4t] < 0: free slot
        public int[] Tag = new int[4096];
        public byte[] Label = new byte[1024];
        public int[] Parent = new int[1024];                    // the background tet it was cut from (a number, that tet is gone)
        public IntList[] VT = new IntList[1024];
        public bool[] Hull = new bool[1024];                    // vertex on the border of the box
        readonly Stack<int> free = new Stack<int>();
        public int Count;

        // face f is opposite corner f; its three corners in the order that is outward for a positive tet
        public static readonly int[] F = { 1, 2, 3, 0, 3, 2, 0, 1, 3, 0, 2, 1 };
        public static readonly int[] E = { 0, 1, 0, 2, 0, 3, 1, 2, 1, 3, 2, 3 };

        /// <summary> of the positions in use, the tets and the labels </summary>
        public string Bits()
        {
            var p = new List<double>(); var t = new List<int>();
            for (int v = 0; v < NV; ++v) if (VT[v].N > 0) { p.Add(P[v].x); p.Add(P[v].y); p.Add(P[v].z); }
            for (int i = 0; i < NT; ++i) if (Alive(i)) { for (int k = 0; k < 4; ++k) t.Add(V[4 * i + k]); t.Add(Label[i]); }
            return Hash(p, t);
        }
        public static string Hash(IEnumerable<double> p, IEnumerable<int> t)
        {
            var b = new System.IO.MemoryStream(); var w = new System.IO.BinaryWriter(b); foreach (double x in p) w.Write(x); foreach (int i in t) w.Write(i);
            return Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(b.ToArray())).Substring(0, 12);
        }

        public int AddVertex(Vector3d p, bool hull = false)
        {
            if (NV == P.Length) { Array.Resize(ref P, 2 * NV); Array.Resize(ref VT, 2 * NV); Array.Resize(ref Hull, 2 * NV); }
            P[NV] = p; Hull[NV] = hull; VT[NV] = default;
            return NV++;
        }
        public int AddTet(int a, int b, int c, int d, byte label, int ta = 0, int tb = 0, int tc = 0, int td = 0, int parent = -1)
        {
            int t;
            if (free.Count > 0) t = free.Pop();
            else {
                t = NT++;
                if (4 * t + 4 > V.Length) { Array.Resize(ref V, 2 * V.Length); Array.Resize(ref Tag, 2 * Tag.Length); Array.Resize(ref Label, 2 * Label.Length); Array.Resize(ref Parent, 2 * Parent.Length); }
            }
            int o = 4 * t;
            V[o] = a; V[o + 1] = b; V[o + 2] = c; V[o + 3] = d;
            Tag[o] = ta; Tag[o + 1] = tb; Tag[o + 2] = tc; Tag[o + 3] = td;
            Label[t] = label; Parent[t] = parent < 0 ? t : parent;
            VT[a].Add(t); VT[b].Add(t); VT[c].Add(t); VT[d].Add(t);
            Count++;
            return t;
        }
        public void RemoveTet(int t)
        {
            int o = 4 * t;
            VT[V[o]].Remove(t); VT[V[o + 1]].Remove(t); VT[V[o + 2]].Remove(t); VT[V[o + 3]].Remove(t);
            V[o] = -1; free.Push(t); Count--;
        }
        public bool Alive(int t) => V[4 * t] >= 0;
        public bool Has(int t, int v) { int o = 4 * t; return V[o] == v || V[o + 1] == v || V[o + 2] == v || V[o + 3] == v; }
        public int IndexOf(int t, int v) { int o = 4 * t; return V[o] == v ? 0 : V[o + 1] == v ? 1 : V[o + 2] == v ? 2 : V[o + 3] == v ? 3 : -1; }

        /// <summary> the tet on the other side of face f of t, -1 on the border of the box </summary>
        public int Neighbour(int t, int f)
        {
            int o = 4 * t, a = V[o + F[3 * f]], b = V[o + F[3 * f + 1]], c = V[o + F[3 * f + 2]];
            if (VT[b].N < VT[a].N) (a, b) = (b, a);
            if (VT[c].N < VT[a].N) (a, c) = (c, a);
            int[] l = VT[a].A;
            for (int i = 0, n = VT[a].N; i < n; ++i) { int s = l[i]; if (s != t && Has(s, b) && Has(s, c)) return s; }
            return -1;
        }
        public int FaceIndex(int t, int a, int b, int c)
        {
            int o = 4 * t;
            for (int i = 0; i < 4; ++i) { int v = V[o + i]; if (v != a && v != b && v != c) return i; }
            return -1;
        }
        public Vector3d Centroid(int t) { int o = 4 * t; return 0.25 * (P[V[o]] + P[V[o + 1]] + P[V[o + 2]] + P[V[o + 3]]); }
        public static double Vol6(in Vector3d a, in Vector3d b, in Vector3d c, in Vector3d d)
        {
            double bx = b.x - a.x, by = b.y - a.y, bz = b.z - a.z, cx = c.x - a.x, cy = c.y - a.y, cz = c.z - a.z, dx = d.x - a.x, dy = d.y - a.y, dz = d.z - a.z;
            return dx * (by * cz - bz * cy) + dy * (bz * cx - bx * cz) + dz * (bx * cy - by * cx);
        }
        public double Vol6(int t) { int o = 4 * t; return Vol6(P[V[o]], P[V[o + 1]], P[V[o + 2]], P[V[o + 3]]); }

        /// <summary> every tet positive, every face shared by at most two tets, lists consistent; null if so (tests and debugging) </summary>
        public string Check()
        {
            for (int t = 0; t < NT; ++t) {
                if (!Alive(t)) continue;
                int o = 4 * t;
                if (ExactPredicates.Orient3d(P[V[o]], P[V[o + 1]], P[V[o + 2]], P[V[o + 3]]) <= 0) return "tet " + t + " not positive";
                for (int f = 0; f < 4; ++f) {
                    int a = V[o + F[3 * f]], b = V[o + F[3 * f + 1]], c = V[o + F[3 * f + 2]], n = 0;
                    foreach (int s in VT[a].Span) if (Has(s, b) && Has(s, c)) n++;
                    if (n > 2) return "face used " + n + " times";
                    if (n == 1 && !(Hull[a] && Hull[b] && Hull[c])) return "open face inside the box";
                    int nb = Neighbour(t, f);
                    if (nb >= 0 && Tag[4 * nb + FaceIndex(nb, a, b, c)] != Tag[o + f]) return "tags of the two sides differ";
                }
            }
            return null;
        }
    }
}
