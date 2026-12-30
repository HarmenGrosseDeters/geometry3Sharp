// The judge of a multi-material partition (#3982). It must not use the library it judges: this file has no "using g3" and its own vectors, box tree,
// ray casts and exact predicates. Program.cs copies the meshes into the plain arrays below.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;

readonly struct P3 : IComparable<P3>, IEquatable<P3>
{
    public readonly double X, Y, Z;
    public P3(double x, double y, double z) { X = x; Y = y; Z = z; }
    public static P3 operator +(P3 a, P3 b) => new P3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static P3 operator -(P3 a, P3 b) => new P3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static P3 operator *(double s, P3 a) => new P3(s * a.X, s * a.Y, s * a.Z);
    public double Dot(P3 b) => X * b.X + Y * b.Y + Z * b.Z;
    public P3 Cross(P3 b) => new P3(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public double Length => Math.Sqrt(Dot(this));
    public double this[int i] => i == 0 ? X : i == 1 ? Y : Z;
    public int CompareTo(P3 o) { int c = X.CompareTo(o.X); if (c == 0) c = Y.CompareTo(o.Y); return c == 0 ? Z.CompareTo(o.Z) : c; }
    public bool Equals(P3 o) => X == o.X && Y == o.Y && Z == o.Z;
    public override bool Equals(object o) => o is P3 p && Equals(p);
    public override int GetHashCode() => HashCode.Combine(X + 0.0, Y + 0.0, Z + 0.0);      // (-0 and 0 are one place)
}

/// <summary>Triangles as plain arrays: corner k of triangle t is V[T[3 * t + k]].</summary>
sealed class Surface
{
    public P3[] V;
    public int[] T;
    public int Count => T.Length / 3;
    public P3 At(int t, int k) => V[T[3 * t + k]];

    public double Volume(P3 o)
    {
        double sum = 0;
        for (int t = 0; t < Count; ++t) sum += (At(t, 0) - o).Dot((At(t, 1) - o).Cross(At(t, 2) - o));
        return sum / 6;
    }
    public double Area() { double sum = 0; for (int t = 0; t < Count; ++t) sum += (At(t, 1) - At(t, 0)).Cross(At(t, 2) - At(t, 0)).Length; return sum / 2; }

    /// <summary>every directed edge as often as its reverse, the corners taken by position</summary>
    public bool Closed()
    {
        var id = Weld(V);
        var n = new Dictionary<(int, int), int>();
        for (int t = 0; t < Count; ++t)
            for (int k = 0; k < 3; ++k) {
                int a = id[T[3 * t + k]], b = id[T[3 * t + (k + 1) % 3]];
                if (a == b) continue;
                var key = a < b ? (a, b) : (b, a);
                n[key] = n.GetValueOrDefault(key) + (a < b ? 1 : -1);
            }
        return n.Values.All(x => x == 0);
    }

    public static int[] Weld(P3[] v)
    {
        var first = new Dictionary<P3, int>();
        var id = new int[v.Length];
        for (int i = 0; i < v.Length; ++i) { if (!first.TryGetValue(v[i], out id[i])) first[v[i]] = id[i] = i; }
        return id;
    }

    public static Surface Join(IEnumerable<Surface> parts)
    {
        var v = new List<P3>(); var t = new List<int>();
        foreach (Surface s in parts) { int o = v.Count; v.AddRange(s.V); t.AddRange(s.T.Select(i => i + o)); }
        return new Surface { V = v.ToArray(), T = t.ToArray() };
    }
}

static class Exact
{
    // the sign of det(b - a, c - a, d - a): in double with an error bound, else in integers
    public static int Orient3(P3 a, P3 b, P3 c, P3 d)
    {
        double ux = b.X - a.X, uy = b.Y - a.Y, uz = b.Z - a.Z, vx = c.X - a.X, vy = c.Y - a.Y, vz = c.Z - a.Z, wx = d.X - a.X, wy = d.Y - a.Y, wz = d.Z - a.Z;
        double p1 = vy * wz, p2 = vz * wy, p3 = vz * wx, p4 = vx * wz, p5 = vx * wy, p6 = vy * wx;
        double det = ux * (p1 - p2) + uy * (p3 - p4) + uz * (p5 - p6);
        double size = Math.Abs(ux) * (Math.Abs(p1) + Math.Abs(p2)) + Math.Abs(uy) * (Math.Abs(p3) + Math.Abs(p4)) + Math.Abs(uz) * (Math.Abs(p5) + Math.Abs(p6));
        if (size > 1e-250 && Math.Abs(det) > 1e-15 * size) return Math.Sign(det);
        BigInteger[] i = Integers(a, b, c, d);
        BigInteger Ux = i[3] - i[0], Uy = i[4] - i[1], Uz = i[5] - i[2], Vx = i[6] - i[0], Vy = i[7] - i[1], Vz = i[8] - i[2], Wx = i[9] - i[0], Wy = i[10] - i[1], Wz = i[11] - i[2];
        return (Ux * (Vy * Wz - Vz * Wy) + Uy * (Vz * Wx - Vx * Wz) + Uz * (Vx * Wy - Vy * Wx)).Sign;
    }

    // the same for det(b - a, c - a) of the coordinates j and k
    public static int Orient2(P3 a, P3 b, P3 c, int j, int k)
    {
        double p = (b[j] - a[j]) * (c[k] - a[k]), q = (b[k] - a[k]) * (c[j] - a[j]), det = p - q, size = Math.Abs(p) + Math.Abs(q);
        if (size > 1e-280 && Math.Abs(det) > 1e-15 * size) return Math.Sign(det);
        BigInteger[] i = Integers(a, b, c);
        return ((i[3 + j] - i[j]) * (i[6 + k] - i[k]) - (i[3 + k] - i[k]) * (i[6 + j] - i[j])).Sign;
    }

    static BigInteger[] Integers(params P3[] p)
    {
        var m = new long[3 * p.Length]; var e = new int[3 * p.Length];
        int min = int.MaxValue;
        for (int i = 0; i < m.Length; ++i) {
            long bits = BitConverter.DoubleToInt64Bits(p[i / 3][i % 3]);
            int x = (int)((bits >> 52) & 0x7ff);
            m[i] = (bits & 0xfffffffffffffL) | (x == 0 ? 0 : 1L << 52);
            e[i] = Math.Max(x, 1);
            if (m[i] != 0) min = Math.Min(min, e[i]);
            if (bits < 0) m[i] = -m[i];
        }
        return m.Select((x, i) => x == 0 ? BigInteger.Zero : (BigInteger)x << (e[i] - min)).ToArray();
    }

    /// <summary>The triangles meet in more than the corners and edges they share. ia, ib: the places of the corners.</summary>
    public static bool MeetBeyondShared(int[] ia, P3[] a, int[] ib, P3[] b)
    {
        int shared = 0, freeA = -1, freeB = -1;
        for (int k = 0; k < 3; ++k) { if (Array.IndexOf(ib, ia[k]) >= 0) ++shared; else freeA = k; if (Array.IndexOf(ia, ib[k]) < 0) freeB = k; }
        if (shared == 3) return true;
        if (shared == 2) {      // only if they lie in one plane on the same side of the common edge
            if (Orient3(a[0], a[1], a[2], b[freeB]) != 0) return false;
            P3 p = a[(freeA + 1) % 3], q = a[(freeA + 2) % 3];
            var (j, k) = Plane(a);
            return j >= 0 && Orient2(p, q, a[freeA], j, k) == Orient2(p, q, b[freeB], j, k);
        }
        if (shared == 1) {      // the common part starts in the common corner and leaves one of the two through the edge opposite to it
            int ca = Array.FindIndex(ia, x => Array.IndexOf(ib, x) >= 0), cb = Array.IndexOf(ib, ia[ca]);
            return Meets(a[(ca + 1) % 3], a[(ca + 2) % 3], b) || Meets(b[(cb + 1) % 3], b[(cb + 2) % 3], a);
        }
        for (int k = 0; k < 3; ++k) if (Meets(a[k], a[(k + 1) % 3], b) || Meets(b[k], b[(k + 1) % 3], a)) return true;
        return false;
    }

    // two coordinates in which the triangle has an area
    static (int, int) Plane(P3[] t)
    {
        for (int d = 2; d >= 0; --d) if (Orient2(t[0], t[1], t[2], (d + 1) % 3, (d + 2) % 3) != 0) return ((d + 1) % 3, (d + 2) % 3);
        return (-1, -1);
    }

    static bool Meets(P3 p, P3 q, P3[] t)
    {
        int sp = Orient3(t[0], t[1], t[2], p), sq = Orient3(t[0], t[1], t[2], q);
        if (sp * sq > 0) return false;
        if (sp != 0 || sq != 0) {
            int x = Orient3(p, q, t[0], t[1]), y = Orient3(p, q, t[1], t[2]), z = Orient3(p, q, t[2], t[0]);
            return !(x > 0 || y > 0 || z > 0) || !(x < 0 || y < 0 || z < 0);
        }
        var (j, k) = Plane(t);
        if (j < 0) return false;      // (a triangle without area is reported on its own)
        bool In(P3 c)
        {
            int x = Orient2(t[0], t[1], c, j, k), y = Orient2(t[1], t[2], c, j, k), z = Orient2(t[2], t[0], c, j, k);
            return !(x > 0 || y > 0 || z > 0) || !(x < 0 || y < 0 || z < 0);
        }
        if (In(p) || In(q)) return true;
        for (int i = 0; i < 3; ++i) {
            P3 u = t[i], v = t[(i + 1) % 3];
            int pu = Orient2(p, q, u, j, k), pv = Orient2(p, q, v, j, k);
            if (pu == 0 && pv == 0) {      // on one line: do they overlap there
                if (Between(p, q, u) || Between(p, q, v)) return true;
            } else if (pu * pv <= 0 && Orient2(u, v, p, j, k) * Orient2(u, v, q, j, k) <= 0) return true;
        }
        return false;
    }

    static bool Between(P3 p, P3 q, P3 x) { for (int i = 0; i < 3; ++i) if (x[i] < Math.Min(p[i], q[i]) || x[i] > Math.Max(p[i], q[i])) return false; return true; }

    public static bool NoArea(P3[] t) => Plane(t).Item1 < 0;
}

/// <summary>A tree of boxes over triangles: lines, distances and pairs of triangles.</summary>
sealed class Tree
{
    readonly Surface s;
    readonly int[] order;
    readonly List<(P3 lo, P3 hi, int from, int to, int right)> nodes = new();      // right: 0 for a leaf; the left child follows its parent
    public readonly P3 Lo, Hi;

    public Tree(Surface surface)
    {
        s = surface;
        order = Enumerable.Range(0, s.Count).ToArray();
        var mid = new P3[s.Count];
        for (int t = 0; t < s.Count; ++t) mid[t] = s.At(t, 0) + s.At(t, 1) + s.At(t, 2);
        if (s.Count > 0) { Build(0, s.Count, mid); Lo = nodes[0].lo; Hi = nodes[0].hi; }
    }

    void Build(int from, int to, P3[] mid)
    {
        double x0 = double.MaxValue, y0 = x0, z0 = x0, x1 = double.MinValue, y1 = x1, z1 = x1;
        for (int i = from; i < to; ++i)
            for (int k = 0; k < 3; ++k) {
                P3 p = s.At(order[i], k);
                x0 = Math.Min(x0, p.X); y0 = Math.Min(y0, p.Y); z0 = Math.Min(z0, p.Z); x1 = Math.Max(x1, p.X); y1 = Math.Max(y1, p.Y); z1 = Math.Max(z1, p.Z);
            }
        int me = nodes.Count;
        nodes.Add((new P3(x0, y0, z0), new P3(x1, y1, z1), from, to, 0));
        if (to - from <= 4) return;
        int axis = x1 - x0 >= y1 - y0 && x1 - x0 >= z1 - z0 ? 0 : y1 - y0 >= z1 - z0 ? 1 : 2;
        var keys = new double[to - from];
        for (int i = from; i < to; ++i) keys[i - from] = mid[order[i]][axis];
        var part = new int[to - from];
        Array.Copy(order, from, part, 0, part.Length);
        Array.Sort(keys, part);
        Array.Copy(part, 0, order, from, part.Length);
        int half = (from + to) / 2;
        Build(from, half, mid);
        var n = nodes[me]; n.right = nodes.Count; nodes[me] = n;
        Build(half, to, mid);
    }

    /// <summary>Every crossing of the line o + t d as (t, triangle, +1 if the line goes the way of the normal); false if it hits an edge or a corner.</summary>
    public bool Line(P3 o, P3 d, List<(double t, int tri, int sign)> hits)
    {
        hits.Clear();
        if (s.Count == 0) return true;
        P3 e1 = Math.Abs(d.X) < 0.6 ? new P3(0, d.Z, -d.Y) : new P3(-d.Z, 0, d.X);
        e1 = (1 / e1.Length) * e1;
        P3 e2 = d.Cross(e1);
        double slack = 1e-12 * ((Hi - Lo).Length + (o - Lo).Length);
        var stack = new Stack<int>();
        stack.Push(0);
        // the side of the line an edge passes on, computed the same way for both triangles at the edge: no crossing is lost or counted twice
        double Side(P3 a, P3 b)
        {
            bool turn = a.CompareTo(b) > 0;
            if (turn) (a, b) = (b, a);
            P3 p = a - o, q = b - o;
            double x = p.Dot(e1) * q.Dot(e2) - p.Dot(e2) * q.Dot(e1);
            return turn ? -x : x;
        }
        while (stack.Count > 0) {
            int i = stack.Pop();
            var n = nodes[i];
            double t0 = double.MinValue, t1 = double.MaxValue;
            for (int k = 0; k < 3; ++k) {
                double a = (n.lo[k] - slack - o[k]) / d[k], b = (n.hi[k] + slack - o[k]) / d[k];
                t0 = Math.Max(t0, Math.Min(a, b)); t1 = Math.Min(t1, Math.Max(a, b));
            }
            if (t0 > t1) continue;
            if (n.right != 0) { stack.Push(i + 1); stack.Push(n.right); continue; }
            for (int j = n.from; j < n.to; ++j) {
                int tri = order[j];
                P3 a = s.At(tri, 0), b = s.At(tri, 1), c = s.At(tri, 2);
                double x = Side(b, c), y = Side(c, a), z = Side(a, b);
                if ((x > 0 || y > 0 || z > 0) && (x < 0 || y < 0 || z < 0)) continue;
                if (a.Equals(b) && b.Equals(c)) continue;      // (no surface)
                if (x == 0 || y == 0 || z == 0) return false;
                hits.Add((Place(o, d, a, b, c, x / (x + y + z), y / (x + y + z), z / (x + y + z)), tri, x > 0 ? 1 : -1));
            }
        }
        return true;
    }

    // where the line meets a triangle, from the weights of its corners. In a triangle thinner than the rounding the weights are noise and their point is
    // beside the line, anywhere along the triangle: there the edge nearest to the line gives the place
    static double Place(P3 o, P3 d, P3 a, P3 b, P3 c, double x, double y, double z)
    {
        P3 p = x * (a - o) + y * (b - o) + z * (c - o);
        double t = p.Dot(d), size = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
        if ((p - t * d).Length <= 1e-9 * size) return t;
        double best = double.MaxValue;
        foreach (var (from, to) in new[] { (a, b), (b, c), (c, a) }) {
            P3 u = to - from, w = from - o;
            P3 across = u - u.Dot(d) * d;
            double length = across.Dot(across), k = length == 0 ? 0 : Math.Clamp(-w.Dot(across) / length, 0, 1);
            P3 q = w + k * u;
            double off = (q - q.Dot(d) * d).Length;
            if (off < best) { best = off; t = q.Dot(d); }
        }
        return t;
    }

    public double Distance(P3 p, double atMost = double.MaxValue)
    {
        double best = atMost;
        void Visit(int i)
        {
            var n = nodes[i];
            if (Gap(n.lo, n.hi, p) >= best) return;
            if (n.right != 0) {
                int l = i + 1, r = n.right;
                if (Gap(nodes[l].lo, nodes[l].hi, p) > Gap(nodes[r].lo, nodes[r].hi, p)) (l, r) = (r, l);
                Visit(l); Visit(r);
                return;
            }
            for (int j = n.from; j < n.to; ++j) best = Math.Min(best, ToTriangle(p, s.At(order[j], 0), s.At(order[j], 1), s.At(order[j], 2)));
        }
        if (s.Count > 0) Visit(0);
        return best;
    }

    static double Gap(P3 lo, P3 hi, P3 p)
    {
        double x = Math.Max(0, Math.Max(lo.X - p.X, p.X - hi.X)), y = Math.Max(0, Math.Max(lo.Y - p.Y, p.Y - hi.Y)), z = Math.Max(0, Math.Max(lo.Z - p.Z, p.Z - hi.Z));
        return Math.Sqrt(x * x + y * y + z * z);
    }

    static double ToTriangle(P3 p, P3 a, P3 b, P3 c)
    {
        double Segment(P3 u, P3 v) { P3 e = v - u; double l = e.Dot(e), t = l > 0 ? Math.Clamp((p - u).Dot(e) / l, 0, 1) : 0; return (p - (u + t * e)).Length; }
        P3 n = (b - a).Cross(c - a);
        double best = Math.Min(Segment(a, b), Math.Min(Segment(b, c), Segment(c, a))), len = n.Length;
        if (len > 0 && n.Dot((b - a).Cross(p - a)) >= 0 && n.Dot((c - b).Cross(p - b)) >= 0 && n.Dot((a - c).Cross(p - c)) >= 0) best = Math.Min(best, Math.Abs(n.Dot(p - a)) / len);
        return best;
    }

    /// <summary>Pairs of triangles that meet in more than what they share, at most limit (which ones is then left open), and the number of triangles without area, which are in no pair.</summary>
    public List<(int, int)> Crossings(int limit, out int flat, Func<int, int, bool> only = null)
    {
        int[] id = Surface.Weld(s.V);
        var found = new List<(int, int)>();
        var ids = new int[s.Count][]; var pos = new P3[s.Count][]; var none = new bool[s.Count];
        for (int t = 0; t < s.Count; ++t) {
            ids[t] = new[] { id[s.T[3 * t]], id[s.T[3 * t + 1]], id[s.T[3 * t + 2]] };
            pos[t] = new[] { s.At(t, 0), s.At(t, 1), s.At(t, 2) };
            none[t] = Exact.NoArea(pos[t]);
        }
        flat = none.Count(x => x);
        static bool Apart(P3 alo, P3 ahi, P3 blo, P3 bhi) => alo.X > bhi.X || ahi.X < blo.X || alo.Y > bhi.Y || ahi.Y < blo.Y || alo.Z > bhi.Z || ahi.Z < blo.Z;
        static P3 Min(P3 a, P3 b) => new P3(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
        static P3 Max(P3 a, P3 b) => new P3(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
        var gate = new object();
        Parallel.For(0, s.Count, t => {
            if (none[t]) return;
            P3 lo = Min(pos[t][0], Min(pos[t][1], pos[t][2])), hi = Max(pos[t][0], Max(pos[t][1], pos[t][2]));
            var stack = new Stack<int>();
            stack.Push(0);
            while (stack.Count > 0) {
                int i = stack.Pop();
                var n = nodes[i];
                if (Apart(lo, hi, n.lo, n.hi)) continue;
                if (n.right != 0) { stack.Push(i + 1); stack.Push(n.right); continue; }
                for (int j = n.from; j < n.to; ++j) {
                    int u = order[j];
                    if (u <= t || none[u] || (only != null && !only(t, u))) continue;
                    if (Apart(lo, hi, Min(pos[u][0], Min(pos[u][1], pos[u][2])), Max(pos[u][0], Max(pos[u][1], pos[u][2])))) continue;
                    if (Exact.MeetBeyondShared(ids[t], pos[t], ids[u], pos[u])) lock (gate) { if (found.Count < limit) found.Add((t, u)); }
                }
            }
        });
        found.Sort();
        return found;
    }
}

/// <summary>What a partition returned, copied into plain arrays.</summary>
sealed class Result
{
    public Surface Walls;
    public int[] Back, Front;                                    // per wall triangle; the normal points from Back to Front
    public Dictionary<int, Surface> Materials = new();           // the extracted meshes
    public Dictionary<int, (double lo, double hi)> Volumes = new();
    public Func<int[], int> Rule;                                // the winding numbers of the inputs -> the material that is right (-1: the result has no name for it)

    public Result Copy() => new Result { Walls = new Surface { V = (P3[])Walls.V.Clone(), T = (int[])Walls.T.Clone() }, Back = (int[])Back.Clone(), Front = (int[])Front.Clone(),
        Materials = Materials.ToDictionary(m => m.Key, m => new Surface { V = (P3[])m.Value.V.Clone(), T = (int[])m.Value.T.Clone() }), Volumes = new(Volumes), Rule = Rule };
}

sealed class Judge
{
    public const double Drift = 1.5e-5;      // of the diagonal of the scene: the documented rounding (1e-5 of a part's diagonal) with a margin
    const int MaxPartLines = 400, MaxPairLines = 4000;

    public readonly Surface[] Inputs;
    readonly Surface all;
    readonly int[] owner;
    readonly Tree tree;
    readonly P3 center;
    public readonly double Diagonal;
    public readonly bool Closed;
    public readonly int InputCrossings;                          // pairs that cross inside one input (at most 10 are counted)
    public readonly int PairsBetween;                            // pairs of triangles of two inputs that meet in more than a common corner or edge
    public readonly int PairsFirstTwo;                           // of the first two inputs
    public readonly int MinWinding, MaxWinding;                  // seen on the lines
    public readonly double[] InsideOut;                          // of each input: the longest piece of a line where it goes round the wrong way, in diagonals
    readonly bool[] simple;                                      // the input has winding numbers 0 and 1 only, as far as seen
    readonly (P3 o, P3 d, List<(double t, int tri, int sign)> hits)[] lines = { };

    public bool Usable => Closed && Inputs.All(s => s.Volume(center) > 0);

    public int Lines => lines.Length;
    public readonly int LinesLost;                               // no direction without an edge or a corner was found

    // of the last Check
    public double WorstDrift, WorstPlace, WorstVolume, WorstSum; // in diagonals, in diagonals, in diagonals per area, in cubed diagonals

    public Judge(IEnumerable<Surface> inputs, int lineCount = 6000, int seed = 5)
    {
        Inputs = inputs.ToArray();
        all = Surface.Join(Inputs);
        owner = Inputs.SelectMany((s, i) => Enumerable.Repeat(i, s.Count)).ToArray();
        tree = new Tree(all);
        center = 0.5 * (tree.Lo + tree.Hi);
        Diagonal = (tree.Hi - tree.Lo).Length;
        Closed = Inputs.All(s => s.Closed());
        simple = Inputs.Select(_ => true).ToArray();
        InsideOut = new double[Inputs.Length];
        for (int i = 0; i < Inputs.Length; ++i) {
            int n = Inputs[i].Count == 0 ? 0 : new Tree(Inputs[i]).Crossings(10, out _).Count;
            InputCrossings += n;
            if (n > 0) simple[i] = false;
        }
        if (!Closed) return;
        int low = 0, high = 0;
        var random = new Random(seed);
        // through the box, through the triangles, and through every part (the smallest first)
        var aims = new List<P3>();
        for (int i = 0; i < lineCount * 2 / 5; ++i) aims.Add(new P3(tree.Lo.X + random.NextDouble() * (tree.Hi.X - tree.Lo.X), tree.Lo.Y + random.NextDouble() * (tree.Hi.Y - tree.Lo.Y), tree.Lo.Z + random.NextDouble() * (tree.Hi.Z - tree.Lo.Z)));
        for (int i = 0; i < lineCount * 3 / 5; ++i) aims.Add(InTriangle(random.Next(all.Count), random));
        foreach (int t in SmallParts()) aims.Add(InTriangle(t, random));
        // and where two inputs cross: small regions are there
        if (Inputs.Length > 1) {
            List<(int, int)> pairs = tree.Crossings(int.MaxValue, out _, (t, u) => owner[t] != owner[u]);
            PairsBetween = pairs.Count;
            PairsFirstTwo = pairs.Count(p => owner[p.Item1] + owner[p.Item2] == 1);
            int step = 1 + (pairs.Count - 1) / MaxPairLines;
            foreach (var (t, u) in pairs.Where((_, i) => i % step == 0)) aims.Add(InTriangle(Extent(t) < Extent(u) ? t : u, random));
        }
        var made = new (P3 o, P3 d, List<(double t, int tri, int sign)> hits)[aims.Count];
        var gate = new object();
        Parallel.For(0, aims.Count, a => {
            var mine = new Random(seed + 7919 * a);
            var hits = new List<(double t, int tri, int sign)>();
            int[] w = new int[Inputs.Length];
            for (int tries = 0; tries < 50; ++tries) {
                P3 d = new P3(2 * mine.NextDouble() - 1, 2 * mine.NextDouble() - 1, 2 * mine.NextDouble() - 1);
                if (d.Length > 1 || Math.Min(Math.Abs(d.X), Math.Min(Math.Abs(d.Y), Math.Abs(d.Z))) < 1e-3) continue;
                d = (1 / d.Length) * d;
                P3 aim = tries < 30 ? aims[a] : aims[a] + Beside(tries, mine);      // (as in CheckLines)
                if (!tree.Line(aim, d, hits)) continue;
                hits.Sort();
                made[a] = (aim, d, hits);
                int lo = 0, hi = 0;
                var negative = new double[w.Length];
                for (int i = 0; i < hits.Count; ++i) {
                    int m = owner[hits[i].tri];
                    w[m] -= hits[i].sign;
                    if (i + 1 < hits.Count && hits[i + 1].t - hits[i].t < 1e-9 * Diagonal) continue;      // (faces in one place come in any order)
                    for (int j = 0; j < w.Length; ++j) { lo = Math.Min(lo, w[j]); hi = Math.Max(hi, w[j]); if (w[j] < 0 || w[j] > 1) simple[j] = false; }
                    if (i + 1 == hits.Count) continue;
                    for (int j = 0; j < w.Length; ++j) if (w[j] < 0) negative[j] = Math.Max(negative[j], (hits[i + 1].t - hits[i].t) / Diagonal);
                }
                lock (gate) { low = Math.Min(low, lo); high = Math.Max(high, hi); for (int j = 0; j < w.Length; ++j) InsideOut[j] = Math.Max(InsideOut[j], negative[j]); }
                break;
            }
        });
        MinWinding = low; MaxWinding = high;
        lines = made.Where(l => l.hits != null).ToArray();
        LinesLost = made.Length - lines.Length;
    }

    P3 Beside(int tries, Random random) => 1e-9 * tries * Diagonal * new P3(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);

    double Extent(int t) => (all.At(t, 1) - all.At(t, 0)).Length + (all.At(t, 2) - all.At(t, 0)).Length;

    P3 InTriangle(int t, Random random)
    {
        double u = random.NextDouble(), v = random.NextDouble();
        if (u + v > 1) { u = 1 - u; v = 1 - v; }
        return all.At(t, 0) + u * (all.At(t, 1) - all.At(t, 0)) + v * (all.At(t, 2) - all.At(t, 0));
    }

    IEnumerable<int> SmallParts()
    {
        var up = Enumerable.Range(0, all.V.Length).ToArray();
        int Find(int x) { while (up[x] != x) x = up[x] = up[up[x]]; return x; }
        foreach (int t in Enumerable.Range(0, all.Count)) { up[Find(all.T[3 * t])] = Find(all.T[3 * t + 1]); up[Find(all.T[3 * t + 1])] = Find(all.T[3 * t + 2]); }
        return Enumerable.Range(0, all.Count).GroupBy(t => Find(all.T[3 * t])).OrderBy(g => g.Count()).Take(MaxPartLines).SelectMany(g => new[] { g.First(), g.Last() });
    }

    /// <summary>"" if the result is right, else what is wrong (every check once).</summary>
    public string Check(Result r)
    {
        var bad = new List<string>();
        void Add(string s) { if (s != "") bad.Add(s); }
        WorstDrift = WorstVolume = 0;
        Add(CheckWalls(r));
        Add(CheckPlaces(r));
        Add(CheckMaterials(r));
        Add(CheckLines(r));
        return string.Join("; ", bad);
    }

    static string CheckWalls(Result r)
    {
        Surface s = r.Walls;
        if (r.Back.Length != s.Count || r.Front.Length != s.Count) return "a wall without materials";
        if (Surface.Weld(s.V).Where((x, i) => x != i).Any()) return "two corners in one place";
        var seen = new HashSet<(int, int, int)>();
        var edges = new Dictionary<(int, int, int), int>();
        for (int t = 0; t < s.Count; ++t) {
            int a = s.T[3 * t], b = s.T[3 * t + 1], c = s.T[3 * t + 2];
            if (r.Back[t] == r.Front[t] || r.Back[t] < 0 || r.Front[t] < 0) return "a wall that does not separate two materials";
            if (a == b || b == c || c == a) return "a wall with a repeated corner";
            int lo = Math.Min(a, Math.Min(b, c)), hi = Math.Max(a, Math.Max(b, c));
            if (!seen.Add((lo, a + b + c - lo - hi, hi))) return "a wall that is there twice";
            for (int k = 0; k < 3; ++k) {
                int u = s.T[3 * t + k], v = s.T[3 * t + (k + 1) % 3], sign = u < v ? 1 : -1;
                if (u > v) (u, v) = (v, u);
                edges[(u, v, r.Back[t])] = edges.GetValueOrDefault((u, v, r.Back[t])) + sign;
                edges[(u, v, r.Front[t])] = edges.GetValueOrDefault((u, v, r.Front[t])) - sign;
            }
        }
        foreach (var e in edges) if (e.Value != 0) return "the boundary of material " + e.Key.Item3 + " is open";
        if (s.Count == 0) return "";
        int pairs = new Tree(s).Crossings(10, out int flat).Count;
        return pairs > 0 ? "walls that cross: " + pairs : flat > 0 ? "walls without area: " + flat : "";
    }

    // every wall lies on the surface of an input: its corners and its middle
    string CheckPlaces(Result r)
    {
        Surface s = r.Walls;
        var off = new double[s.V.Length + s.Count];
        Parallel.For(0, off.Length, i => {
            P3 p = i < s.V.Length ? s.V[i] : (1 / 3.0) * (s.At(i - s.V.Length, 0) + s.At(i - s.V.Length, 1) + s.At(i - s.V.Length, 2));
            off[i] = tree.Distance(p) / Diagonal;
        });
        WorstPlace = off.Length == 0 ? 0 : off.Max();
        int n = off.Count(x => x > Drift);
        return n == 0 ? "" : "walls " + WorstPlace.ToString("e1") + " diagonals away from every input surface, " + n + " places";
    }

    string CheckMaterials(Result r)
    {
        var used = new HashSet<int>(r.Back.Concat(r.Front).Where(m => m > 0));
        if (!used.SetEquals(r.Materials.Keys)) return "the walls name other materials than the list";
        var walls = used.ToDictionary(m => m, _ => new List<P3[]>());
        for (int t = 0; t < r.Walls.Count; ++t) {
            P3 a = r.Walls.At(t, 0), b = r.Walls.At(t, 1), c = r.Walls.At(t, 2);
            if (r.Back[t] > 0) walls[r.Back[t]].Add(new[] { a, b, c });
            if (r.Front[t] > 0) walls[r.Front[t]].Add(new[] { a, c, b });
        }
        double cube = Diagonal * Diagonal * Diagonal;
        foreach (var (m, s) in r.Materials) {
            string shape = Manifold(s);
            if (shape != "") return "material " + m + ": " + shape;
            if (!SameTriangles(s, walls[m])) return "material " + m + " has other triangles than the walls";
            double volume = s.Volume(center), area = s.Area();
            if (!r.Volumes.TryGetValue(m, out var range)) return "material " + m + " has no volume";
            double off = Math.Max(0, Math.Max(range.lo - volume, volume - range.hi));
            WorstVolume = Math.Max(WorstVolume, off / (area * Diagonal));
            if (off > area * Drift * Diagonal + 1e-13 * cube) return "material " + m + ": the volume is " + (off / cube).ToString("e1") + " cubed diagonals outside the reported interval";
        }
        foreach (var v in r.Volumes) if (v.Key > 0 && v.Value.lo > 0 && !r.Materials.ContainsKey(v.Key)) return "material " + v.Key + " has a volume but no walls";
        return "";
    }

    // the same triangles, turned the same way. Where a material touches itself along an edge the extraction may split the triangles there at the middle of that
    // edge (documented). Every other triangle must be a piece of one such wall, and the pieces of a wall must fill it (in integers, on the wall's corners and middles)
    static bool SameTriangles(Surface s, List<P3[]> walls)
    {
        static (P3, P3, P3) Key(P3 a, P3 b, P3 c) => a.CompareTo(b) < 0 && a.CompareTo(c) < 0 ? (a, b, c) : b.CompareTo(c) < 0 ? (b, c, a) : (c, a, b);
        static (P3, P3) Edge(P3 a, P3 b) => a.CompareTo(b) < 0 ? (a, b) : (b, a);
        var left = new Dictionary<(P3 a, P3 b, P3 c), int>();
        var use = new Dictionary<(P3, P3), int>();
        foreach (P3[] w in walls) {
            var k = Key(w[0], w[1], w[2]);
            left[k] = left.GetValueOrDefault(k) + 1;
            for (int i = 0; i < 3; ++i) { var e = Edge(w[i], w[(i + 1) % 3]); use[e] = use.GetValueOrDefault(e) + 1; }
        }
        var other = new List<P3[]>();
        for (int t = 0; t < s.Count; ++t) {
            var k = Key(s.At(t, 0), s.At(t, 1), s.At(t, 2));
            if (left.TryGetValue(k, out int n) && n > 0) left[k] = n - 1; else other.Add(new[] { k.Item1, k.Item2, k.Item3 });
        }
        var split = new List<(Dictionary<P3, (int x, int y)> places, HashSet<((int, int), (int, int))> edges, int[] area)>();
        var at = new Dictionary<P3, List<int>>();
        foreach (var ((a, b, c), n) in left) {
            if (n == 0) continue;
            if (n > 1) return false;
            var places = new Dictionary<P3, (int x, int y)> { [a] = (0, 0), [b] = (2, 0), [c] = (0, 2) };
            foreach (var (u, v) in new[] { (a, b), (b, c), (c, a) })
                if (use[Edge(u, v)] > 2) places.TryAdd(0.5 * u + 0.5 * v, ((places[u].x + places[v].x) / 2, (places[u].y + places[v].y) / 2));
            foreach (P3 p in places.Keys) { if (!at.TryGetValue(p, out var l)) at[p] = l = new(); l.Add(split.Count); }
            split.Add((places, new(), new int[1]));
        }
        foreach (P3[] t in other) {
            if (!at.TryGetValue(t[0], out var near)) return false;
            int i = near.FindIndex(w => split[w].places.ContainsKey(t[1]) && split[w].places.ContainsKey(t[2]) && Area(split[w].places, t) > 0);
            if (i < 0) return false;
            var (places, edges, area) = split[near[i]];
            area[0] += Area(places, t);
            for (int k = 0; k < 3; ++k) if (!edges.Add((places[t[k]], places[t[(k + 1) % 3]]))) return false;
        }
        return split.All(w => w.area[0] == 4);
        static int Area(Dictionary<P3, (int x, int y)> places, P3[] t)
        {
            var (a, b, c) = (places[t[0]], places[t[1]], places[t[2]]);
            return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        }
    }

    // closed, every edge once in each direction, one fan of triangles per corner
    static string Manifold(Surface s)
    {
        var next = new Dictionary<(int, int), int>();
        var degree = new Dictionary<int, int>();
        for (int t = 0; t < s.Count; ++t)
            for (int k = 0; k < 3; ++k) {
                int a = s.T[3 * t + k], b = s.T[3 * t + (k + 1) % 3], c = s.T[3 * t + (k + 2) % 3];
                if (a == b || !next.TryAdd((a, b), c)) return "an edge used twice in one direction";
                degree[a] = degree.GetValueOrDefault(a) + 1;
            }
        foreach (var (a, b) in next.Keys) if (!next.ContainsKey((b, a))) return "an open edge";
        var walked = new HashSet<int>();
        foreach (var (a, b) in next.Keys) {
            if (!walked.Add(a)) continue;
            int n = 0, x = b;
            do { x = next[(a, x)]; ++n; } while (x != b && n <= degree[a]);
            if (n != degree[a]) return "a corner with several fans";
        }
        return "";
    }

    string CheckLines(Result r)
    {
        var walls = new Tree(r.Walls);
        var gate = new object();
        string bad = "", none = "";
        int count = 0, first = int.MaxValue;
        double worst = 0;
        Parallel.For(0, lines.Length, number => {
            var line = lines[number];
            var hits = new List<(double t, int tri, int sign)>();
            var random = new Random(number);
            P3 d = line.d, o = line.o;
            List<(double t, int tri, int sign)> input = line.hits;
            for (int tries = 0; !walls.Line(o, d, hits); ++tries) {
                if (tries == 50) { lock (gate) none = "no line through the walls"; return; }
                int near = 0;
                do {      // (through an edge of a wall: another line near it)
                    if (++near == 50) { lock (gate) none = "no line through the walls"; return; }
                    // (the place itself can be on an edge, eg of a triangle without area: then no direction helps, and a place beside it does)
                    if (tries > 10 || near > 10) o = line.o + Beside(near + tries, random);
                    d = line.d + 0.1 * new P3(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                    d = (1 / d.Length) * d;
                    input = new();
                } while (!tree.Line(o, d, input));
                input.Sort();
            }
            hits.Sort();
            var w = new int[Inputs.Length];
            var inside = new Dictionary<int, int>();
            int i = 0, j = 0;
            while (i < input.Count || j < hits.Count) {
                double from;
                if (j >= hits.Count || (i < input.Count && input[i].t <= hits[j].t)) { from = input[i].t; w[owner[input[i].tri]] -= input[i].sign; ++i; }
                else {
                    from = hits[j].t;
                    int b = r.Back[hits[j].tri], f = r.Front[hits[j].tri], sign = hits[j].sign; ++j;
                    inside[b] = inside.GetValueOrDefault(b) - sign; inside[f] = inside.GetValueOrDefault(f) + sign;
                }
                double to = Math.Min(i < input.Count ? input[i].t : double.MaxValue, j < hits.Count ? hits[j].t : double.MaxValue);
                if (to == double.MaxValue) to = from + 0.01 * Diagonal;      // (behind the last wall)
                if (to - from < 1e-13 * Diagonal) continue;
                int want = r.Rule(w);
                bool ok = want == 0 || inside.GetValueOrDefault(want) == 1;
                foreach (var m in inside) if (m.Key != 0 && m.Value != (m.Key == want ? 1 : 0)) ok = false;
                if (ok) continue;
                // the material is another one: only the rounding may be the reason, so an input must have its surface right there
                double off = tree.Distance(o + (0.5 * (from + to)) * d) / Diagonal;
                lock (gate) {
                    worst = Math.Max(worst, off);
                    if (off <= Drift) continue;
                    ++count;
                    if (number < first) { first = number; bad = "wrong material " + off.ToString("e1") + " diagonals from every input surface (right: " + want + ")"; }
                }
            }
        });
        WorstDrift = worst;
        return none != "" ? none : bad == "" ? "" : bad + ", " + count + " times";
    }

    /// <summary>For sums of volumes, in cubed diagonals. absorbed: thin cells went to a neighbour, each at most 4 ulp thick, over the area of the surfaces at most.</summary>
    public double Tolerance(bool absorbed)
    {
        double far = Math.Max(Math.Max(Math.Abs(tree.Lo.X), Math.Abs(tree.Hi.X)), Math.Max(Math.Max(Math.Abs(tree.Lo.Y), Math.Abs(tree.Hi.Y)), Math.Max(Math.Abs(tree.Lo.Z), Math.Abs(tree.Hi.Z))));
        return 1e-12 + (absorbed ? 4 * 2.3e-16 * far * all.Area() / (Diagonal * Diagonal * Diagonal) : 0);
    }

    /// <summary>The volumes of the regions inside an input add up to its volume. inside(material, input): from the masks of the occupancy rule.</summary>
    public string CheckSums(Dictionary<int, (double lo, double hi)> volumes, Func<int, int, bool> inside, double tolerance = 1e-12)
    {
        WorstSum = 0;
        double cube = Diagonal * Diagonal * Diagonal;
        for (int i = 0; i < Inputs.Length; ++i) {
            if (!simple[i]) continue;
            double sum = volumes.Where(v => inside(v.Key, i)).Sum(v => 0.5 * (v.Value.lo + v.Value.hi)), off = Math.Abs(sum - Inputs[i].Volume(center)) / cube;
            WorstSum = Math.Max(WorstSum, off);
            if (off > tolerance) return "the regions inside input " + i + " differ from its volume by " + off.ToString("e1") + " cubed diagonals";
        }
        return "";
    }

    /// <summary>The materials of a rule are made of the regions of the occupancy rule: the volumes must agree.</summary>
    public string CheckRules(Result regions, Func<int, bool[]> mask, Result other, double tolerance = 1e-12)
    {
        double cube = Diagonal * Diagonal * Diagonal;
        var sums = new Dictionary<int, double>();
        foreach (var v in regions.Volumes) {
            int m = other.Rule(mask(v.Key).Select(x => x ? 1 : 0).ToArray());
            sums[m] = sums.GetValueOrDefault(m) + 0.5 * (v.Value.lo + v.Value.hi);
        }
        foreach (int m in sums.Keys.Union(other.Volumes.Keys)) {
            if (m == 0) continue;
            double a = sums.GetValueOrDefault(m), b = other.Volumes.TryGetValue(m, out var v) ? 0.5 * (v.lo + v.hi) : 0;
            if (Math.Abs(a - b) > tolerance * cube) return "material " + m + ": the volumes of the two rules differ by " + (Math.Abs(a - b) / cube).ToString("e1") + " cubed diagonals";
        }
        return "";
    }
}
