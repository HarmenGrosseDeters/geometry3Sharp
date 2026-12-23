using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using geometry3Sharp.Tests;

namespace BooleanBreeder
{
    /// <summary> one part of a recipe; every gene is decoded deterministically </summary>
    public struct Part
    {
        public int Kind;       // 0 box, 1 tet, 2 wedge, 3 L, 4 thin, 5 hollow, 6 near copy of an earlier part
        public int Shape;      // seed of the shape
        public int Scale;      // the part is 2^-Scale of its drawn size
        public int Thin;       // one axis is 2^-Thin
        public int Turn;       // 0 none, 1 a quarter turn, 2 a small angle, 3 any
        public int Shift;      // seed of the grid shift; 0 none
        public int Attach;     // 0 none, 1 vertex, 2 edge, 3 face of an earlier part
        public int Target;     // which part and feature
        public int Gap;        // 0 touching, else off by 10^-Gap, either way
        public int Reach;      // index into the reaches of the last-bit shifts
        public int Seed;       // seed of turn, gap and last-bit shifts

        public const int Genes = 11;
        public int[] ToArray() => new[] { Kind, Shape, Scale, Thin, Turn, Shift, Attach, Target, Gap, Reach, Seed };
        public static Part Of(int[] g, int at) => new Part { Kind = g[at], Shape = g[at + 1], Scale = g[at + 2], Thin = g[at + 3], Turn = g[at + 4], Shift = g[at + 5], Attach = g[at + 6], Target = g[at + 7], Gap = g[at + 8], Reach = g[at + 9], Seed = g[at + 10] };
    }

    public sealed class Recipe
    {
        public List<Part> Parts = new List<Part>();
        public int Op;       // 0 union, 1 difference, 2 intersection
        public int Chain;    // 1: two at a time, each rounded result is the next input
        public int Turn;     // 0 none, else the seed of a turn of the whole scene
        public int Far;      // 0 none, else shifted by 10^Far
        public const int MaxParts = 5;
        static readonly int[] Reaches = { 0, 1, 2, 4, 1000, 1000000 };

        public Recipe Clone() => new Recipe { Parts = Parts.ToList(), Op = Op, Chain = Chain, Turn = Turn, Far = Far };

        public override string ToString() => string.Join(",", new[] { Op, Chain, Turn, Far }.Concat(Parts.SelectMany(p => p.ToArray())).Select(i => i.ToString(CultureInfo.InvariantCulture)));

        public static Recipe Parse(string text)
        {
            int[] g = text.Split(',').Select(s => int.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            var r = new Recipe { Op = g[0], Chain = g[1], Turn = g[2], Far = g[3] };
            for (int at = 4; at < g.Length; at += Part.Genes) r.Parts.Add(Part.Of(g, at));
            return r;
        }

        // ---------------------------------------------------------------- drawing, mutation, crossover (one gene space for all of them)

        static bool Chance(Random r, double p) => r.NextDouble() < p;
        static int Small(Random r, double pNone, int max) => Chance(r, pNone) ? 0 : 1 + r.Next(max);

        static void Gene(Random r, ref Part p, int which)
        {
            switch (which) {
                case 0: p.Kind = r.Next(7); break;
                case 1: p.Shape = r.Next(1 << 30); break;
                case 2: p.Scale = Small(r, 0.7, 40); break;
                case 3: p.Thin = Small(r, 0.8, 30); break;
                case 4: p.Turn = Small(r, 0.75, 3); break;
                case 5: p.Shift = Small(r, 0.4, 1 << 20); break;
                case 6: p.Attach = Small(r, 0.5, 3); break;
                case 7: p.Target = r.Next(1 << 30); break;
                case 8: p.Gap = Small(r, 0.6, 16); break;
                case 9: p.Reach = Small(r, 0.75, Reaches.Length - 1); break;
                default: p.Seed = r.Next(1 << 30); break;
            }
        }

        static Part NewPart(Random r)
        {
            var p = new Part();
            for (int i = 0; i < Part.Genes; ++i) Gene(r, ref p, i);
            return p;
        }

        public static Recipe Fresh(Random r)
        {
            var x = new Recipe { Op = r.Next(3), Chain = Chance(r, 0.3) ? 1 : 0, Turn = Small(r, 0.7, 1 << 20), Far = Small(r, 0.75, 8) };
            int n = 2 + r.Next(MaxParts - 1);
            for (int i = 0; i < n; ++i) x.Parts.Add(NewPart(r));
            return x;
        }

        public Recipe Mutate(Random r)
        {
            Recipe x = Clone();
            int edits = 1 + r.Next(3);
            for (int e = 0; e < edits; ++e) {
                int what = r.Next(20), i = r.Next(x.Parts.Count);
                if (what == 0 && x.Parts.Count < MaxParts) x.Parts.Insert(r.Next(x.Parts.Count + 1), NewPart(r));
                else if (what == 1 && x.Parts.Count > 2) x.Parts.RemoveAt(i);
                else if (what == 2 && x.Parts.Count < MaxParts) { Part c = x.Parts[i]; Gene(r, ref c, 8); c.Kind = 6; Gene(r, ref c, 10); x.Parts.Add(c); }
                else if (what == 3) x.Op = r.Next(3);
                else if (what == 4) x.Chain ^= 1;
                else if (what == 5) x.Turn = Small(r, 0.5, 1 << 20);
                else if (what == 6) x.Far = Small(r, 0.3, 8);
                else {
                    Part p = x.Parts[i];
                    int g = r.Next(Part.Genes);
                    // small steps of the sizes, else a new value
                    if (g == 2 && Chance(r, 0.5)) p.Scale = Math.Max(0, Math.Min(40, p.Scale + r.Next(-3, 4)));
                    else if (g == 3 && Chance(r, 0.5)) p.Thin = Math.Max(0, Math.Min(30, p.Thin + r.Next(-3, 4)));
                    else if (g == 8 && Chance(r, 0.5)) p.Gap = Math.Max(0, Math.Min(16, p.Gap + r.Next(-2, 3)));
                    else Gene(r, ref p, g);
                    x.Parts[i] = p;
                }
            }
            return x;
        }

        public Recipe Cross(Recipe other, Random r)
        {
            Recipe x = Clone();
            x.Parts = x.Parts.Take(1 + r.Next(x.Parts.Count)).Concat(other.Parts.Skip(r.Next(other.Parts.Count))).Take(MaxParts).ToList();
            if (x.Parts.Count < 2) x.Parts.Add(other.Parts[0]);
            if (Chance(r, 0.5)) { x.Turn = other.Turn; x.Far = other.Far; }
            if (Chance(r, 0.5)) x.Op = other.Op;
            return x;
        }

        // ---------------------------------------------------------------- the meshes

        static Vector3d Grid(Random r, int k) => new Vector3d(r.Next(k + 1), r.Next(k + 1), r.Next(k + 1));
        static double Sym(Random r) => 2 * r.NextDouble() - 1;

        static DMesh3 Shape(int kind, int seed)
        {
            var r = new Random(seed);
            switch (kind) {
                case 0: { Vector3d a = Grid(r, 2); return BooleanFuzzShapes.Box(a, a + new Vector3d(1 + r.Next(2), 1 + r.Next(2), 1 + r.Next(2))); }
                case 1: {
                    for (int i = 0; i < 20; ++i) {
                        DMesh3 t = BooleanFuzzShapes.Tet(Grid(r, 3), Grid(r, 3), Grid(r, 3), Grid(r, 3));
                        if (t != null) return t;
                    }
                    return null;
                }
                case 2: case 3: {
                    DMesh3 m;
                    // (Lattice draws one of its four shapes; take the wanted kind by its triangle count)
                    for (int i = 0; i < 100; ++i) {
                        m = BooleanManySolidsCases.Lattice(r, 3);
                        if (kind == 2 ? m.TriangleCount == 8 : m.TriangleCount == 20) return m;
                    }
                    return null;
                }
                case 4: {
                    var points = new List<Vector3d>();
                    int n = 4 + r.Next(6);
                    for (int i = 0; i < n; ++i) points.Add(new Vector3d(3 * r.NextDouble(), 3 * r.NextDouble(), Math.Pow(10, -4 * r.NextDouble()) * r.NextDouble()));
                    var hull = new ConvexHull3(points) { MergeCoplanarFaces = false };
                    return hull.Compute() ? new DMesh3(hull.Result, true) : null;
                }
                default: return BooleanManySolidsCases.Hollow(r);
            }
        }

        static DMesh3 Map(DMesh3 m, Func<Vector3d, Vector3d> f) => BooleanFuzzShapes.Map(m, f);

        /// <summary> the solids; null if a gene set gives no solid </summary>
        public DMesh3[] Build()
        {
            var solids = new List<DMesh3>();
            foreach (Part p in Parts) {
                var r = new Random(p.Seed);
                DMesh3 m;
                if (p.Kind == 6 && solids.Count > 0)
                    m = new DMesh3(solids[p.Target % solids.Count]);
                else
                    m = Shape(p.Kind == 6 ? 0 : p.Kind, p.Shape);
                if (m == null) return null;
                if (p.Scale > 0 || p.Thin > 0) {
                    Vector3d c = m.GetBounds().Min;
                    var s = Math.Pow(2, -p.Scale) * Vector3d.One;
                    if (p.Thin > 0) s[p.Shape % 3] *= Math.Pow(2, -p.Thin);
                    m = Map(m, v => c + s * (v - c));
                }
                if (p.Turn > 0) {
                    Vector3d c = m.GetBounds().Center;
                    if (p.Turn == 1) { int axis = r.Next(3); m = Map(m, v => c + Quarter(v - c, axis)); }
                    else {
                        var q = new Quaterniond(new Vector3d(Sym(r), Sym(r), Sym(r)).Normalized, p.Turn == 2 ? Math.Pow(10, -2 - 13 * r.NextDouble()) : 360 * r.NextDouble());
                        m = Map(m, v => c + q * (v - c));
                    }
                }
                if (p.Shift > 0) {
                    var s = new Random(p.Shift);
                    Vector3d d = new Vector3d(s.Next(-4, 5), s.Next(-4, 5), s.Next(-4, 5)) * 0.5;
                    m = Map(m, v => v + d);
                }
                if (p.Attach > 0 && solids.Count > 0) {
                    DMesh3 to = solids[p.Target % solids.Count];
                    var a = new Random(p.Target);
                    int[] tris = to.TriangleIndices().ToArray();
                    Index3i t = to.GetTriangle(tris[a.Next(tris.Length)]);
                    Vector3d x = to.GetVertex(t.a), y = to.GetVertex(t.b), z = to.GetVertex(t.c);
                    double u = a.Next(1, 8) / 16.0, w = a.Next(1, 8) / 16.0;
                    Vector3d spot = p.Attach == 1 ? x : p.Attach == 2 ? x + u * (y - x) : x + u * (y - x) + w * (z - x);
                    int[] own = m.VertexIndices().ToArray();
                    Vector3d anchor = m.GetVertex(own[r.Next(own.Length)]);
                    if (p.Gap > 0) spot += Math.Pow(10, -p.Gap) * new Vector3d(Sym(r), Sym(r), Sym(r));
                    Vector3d move = spot - anchor;
                    m = Map(m, v => v + move);
                } else if (p.Gap > 0) {
                    Vector3d d = Math.Pow(10, -p.Gap) * new Vector3d(Sym(r), Sym(r), Sym(r));
                    m = Map(m, v => v + d);
                }
                if (p.Reach > 0)
                    m = BooleanManySolidsCases.Nudged(r, m, Reaches[p.Reach]);
                solids.Add(m);
            }
            if (Turn > 0 || Far > 0) {
                var r = new Random(Turn * 31 + Far);
                var q = Turn > 0 ? new Quaterniond(new Vector3d(Sym(r), Sym(r), Sym(r)).Normalized, 360 * r.NextDouble()) : Quaterniond.Identity;
                Vector3d shift = Far > 0 ? Math.Pow(10, Far) * new Vector3d(Sym(r), Sym(r), Sym(r)) : Vector3d.Zero;
                for (int i = 0; i < solids.Count; ++i) solids[i] = Map(solids[i], v => (Turn > 0 ? q * v : v) + shift);
            }
            return solids.ToArray();
        }

        static Vector3d Quarter(Vector3d v, int axis) => axis == 0 ? new Vector3d(v.x, -v.z, v.y) : axis == 1 ? new Vector3d(v.z, v.y, -v.x) : new Vector3d(-v.y, v.x, v.z);
    }
}
