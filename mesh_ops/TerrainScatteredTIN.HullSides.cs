// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class TerrainScatteredTIN
    {
        /// <summary> how far behind the border no height may be over the bound, as a part of the mean distance of the points (that of <see cref="StepDistance"/>) </summary>
        const double BorderDepth = 1.0 / 50;

        /// <summary>
        /// The border of a run without outline and holes: the hull, except where a side runs straight past points right behind it with other
        /// heights. The outer row of a grid that is not parallel to the axes is straight only up to the rounding of its coordinates, so the hull
        /// passes most of its points by, and between hull and row stands a wall as thin as that rounding. Such a side is replaced by a chain
        /// through these points: afterwards no edge of the border is more than maxError off a point less than <paramref name="depth"/> behind it.
        /// The strip between hull and chain belongs to no triangle. No such side: nothing changes.
        /// </summary>
        static bool FixHullSides(Refinement run, double maxError, double depth, List<int> outside, out bool changed)
        {
            changed = false;
            List<Index2i> sides = run.HullSides();
            var chains = new List<int>[sides.Count];
            for (int i = 0; i < chains.Length; ++i) {
                chains[i] = run.HullChain(sides, i, maxError, depth);
                changed |= chains[i] != null;
            }
            if (!changed) return true;

            for (int i = 0; i < chains.Length; ++i) {
                int from = sides[i].a;
                if (chains[i] != null)
                    foreach (int u in chains[i]) {
                        int v = run.InsertFixedVertex(u);
                        run.FixSegment(from, v, Refinement.RingEdge);
                        from = v;
                    }
                run.FixSegment(from, sides[i].b, Refinement.RingEdge);
            }
            if (!run.TagDomain()) return run.Fail(TerrainScatteredTINStatus.TriangulationFailed, "the border of the points is not closed");
            if (!run.Reassign(outside) || !run.Refine()) return false;
            if (outside.Count > 0) return run.Fail(TerrainScatteredTINStatus.TriangulationFailed, "a point is outside the border of the points");
            if (run.TotalVertices > run.MaxVertices) run.HitLimit = true;
            return true;
        }

        sealed partial class Refinement
        {
            public int MaxVertices => maxVertices;

            /// <summary> the sides of the hull as kernel vertices, the surface to the left </summary>
            public List<Index2i> HullSides()
            {
                var sides = new List<Index2i>();
                for (int e = 0; e < 3 * Kernel.TriangleSlots; ++e)
                    if (!Kernel.IsGhost(e / 3) && Kernel.IsGhost(Kernel.H[e] / 3)) sides.Add(new Index2i(Kernel.V[e], Kernel.V[NextEdge(e)]));
                return sides;
            }

            /// <summary> a point behind a hull side a-b: at T (0 to 1) along it and Off inside of it </summary>
            struct Behind { public int U; public bool Vertex; public Vector2d P; public double Z, T, Off; }
            readonly List<Behind> behind = new List<Behind>();
            readonly List<Index2i> linesBehind = new List<Index2i>();

            /// <summary> The points (cloud indices) that the border at hull side i goes through between its ends, or null if it can stay straight. </summary>
            public List<int> HullChain(List<Index2i> sides, int i, double maxError, double depth)
            {
                Index2i side = sides[i];
                int e = Kernel.FindEdge(side.a, side.b);
                if (IsFixed(e, LineEdge)) return null;   // a breakline is the border there
                Vector2d a = Kernel.Pts[side.a], b = Kernel.Pts[side.b];
                double za = uz[State.KToU[side.a]], zb = uz[State.KToU[side.b]], unit = Unit(a, b);
                depth = Math.Max(depth, 8 * unit);
                PointsBehind(e, depth);
                bool wall = false;
                foreach (Behind q in behind) wall |= Exceeds(q.Z - (za + q.T * (zb - za)), maxError, za, zb, q.Z);
                if (!wall) return null;

                // the chain can go deeper than depth step by step; the strip that is searched must reach depth behind it
                for (double strip = 2 * depth; ; strip *= 4) {
                    PointsBehind(e, strip);
                    // the sides that can be nearer to a point in the strip than this one
                    nearSides.Clear();
                    double reach = 2 * strip + 16 * unit;
                    for (int j = 0; j < sides.Count; ++j) {
                        if (j == i) continue;
                        Vector2d c = Kernel.Pts[sides[j].a], d = Kernel.Pts[sides[j].b];
                        double apart = Math.Min(Math.Min(ToSegment(a, b, c), ToSegment(a, b, d)), Math.Min(ToSegment(c, d, a), ToSegment(c, d, b)));
                        if (apart <= reach) nearSides.Add(sides[j]);
                    }
                    double deepest = 0;
                    List<int> chain = Chain(a, b, za, zb, maxError, depth, unit, ref deepest);
                    if (chain == null || deepest + depth <= strip) return chain;
                }
            }

            // over maxError, and by more than the rounding of the heights
            static bool Exceeds(double d, double maxError, double z0, double z1, double z2)
            {
                return Math.Abs(d) > maxError + Math.Max(Math.Abs(z0), Math.Max(Math.Abs(z1), Math.Abs(z2))) / (1L << 48);
            }

            // Quickhull and Douglas-Peucker in one: while a point is outside a chain edge the one farthest outside, else while a point less than
            // depth behind the edge is more than maxError off it the worst one becomes a corner of the chain. Vertices that near go on it as well: they
            // would leave triangles as thin as the wall.
            List<int> Chain(Vector2d a, Vector2d b, double za, double zb, double maxError, double depth, double unit, ref double deepest)
            {
                // A sharp corner or a very narrow hull has points behind two sides. Each takes only those nearer to it than to any other: in a convex hull
                // these fill a convex part per side, which holds the whole chain, so chains of two sides can't cross.
                bool alongX = Math.Abs(b.x - a.x) >= Math.Abs(b.y - a.y);
                double Along(Vector2d p) => alongX ? (b.x > a.x ? p.x : -p.x) : (b.y > a.y ? p.y : -p.y);
                double from = Along(a), to = Along(b);
                var line = new List<Behind> { new Behind { U = -1, P = a, Z = za }, new Behind { U = -1, P = b, Z = zb, T = 1 } };
                foreach (Behind q in behind)
                    if (Along(q.P) > from && Along(q.P) < to && !Hidden(q.P, Along) && OwnPart(q, unit)) line.Add(q);
                line.Sort((p, q) => {
                    int c = Along(p.P).CompareTo(Along(q.P));
                    if (c == 0) c = p.Off.CompareTo(q.Off);
                    return c != 0 ? c : p.U.CompareTo(q.U);
                });

                var keep = new List<int>();
                var ranges = new Stack<Index2i>();
                ranges.Push(new Index2i(0, line.Count - 1));
                while (ranges.Count > 0) {
                    Index2i r = ranges.Pop();
                    Behind p = line[r.a], q = line[r.b];
                    double x0 = Along(p.P), dx = Along(q.P) - x0, length = p.P.Distance(q.P), most = 0;
                    int worst = -1, vertex = -1;
                    bool outer = false;
                    for (int k = r.a + 1; k < r.b; ++k) {
                        Behind c = line[k];
                        double x = Along(c.P);
                        if (x <= x0 || x >= x0 + dx) continue;   // (above or below a corner of the chain)
                        double inside = Area(p.P, q.P, c.P) / length;
                        if (inside <= 16 * unit && ExactPredicates.Orient2d(p.P, q.P, c.P) < 0) {
                            if (!outer || -inside > most) { outer = true; most = -inside; worst = k; }
                            continue;
                        }
                        if (outer || inside > depth) continue;
                        if (c.Vertex) vertex = k;
                        double d = p.Z + (x - x0) / dx * (q.Z - p.Z) - c.Z;
                        if (Math.Abs(d) > most && Exceeds(d, maxError, p.Z, q.Z, c.Z)) { most = Math.Abs(d); worst = k; }
                    }
                    if (worst < 0) worst = vertex;
                    if (worst < 0) { if (r.a > 0) keep.Add(r.a); continue; }
                    deepest = Math.Max(deepest, line[worst].Off);
                    ranges.Push(new Index2i(worst, r.b));
                    ranges.Push(new Index2i(r.a, worst));
                }
                if (keep.Count == 0) return null;

                // every point behind the side has to be inside the chain, also those left out above
                var chain = new List<int>(keep.Count);
                foreach (int k in keep) chain.Add(line[k].U);
                foreach (Behind q in behind) {
                    double x = Along(q.P);
                    if (x < from || x > to) continue;
                    int lo = 0, hi = keep.Count;
                    while (lo < hi) { int mid = (lo + hi) / 2; if (Along(line[keep[mid]].P) <= x) lo = mid + 1; else hi = mid; }
                    Vector2d p0 = lo == 0 ? a : line[keep[lo - 1]].P, p1 = lo == keep.Count ? b : line[keep[lo]].P;
                    if (ExactPredicates.Orient2d(p0, p1, q.P) < 0) return null;
                }
                return chain;
            }

            // a breakline runs between the side and p
            bool Hidden(Vector2d p, Func<Vector2d, double> along)
            {
                foreach (Index2i l in linesBehind) {
                    Vector2d u = Kernel.Pts[l.a], w = Kernel.Pts[l.b];
                    if (along(u) > along(w)) (u, w) = (w, u);
                    if (along(u) < along(p) && along(p) < along(w) && ExactPredicates.Orient2d(u, w, p) > 0) return true;
                }
                return false;
            }

            readonly List<Index2i> nearSides = new List<Index2i>();

            bool OwnPart(in Behind q, double unit)
            {
                foreach (Index2i s in nearSides)
                    if (ToSegment(Kernel.Pts[s.a], Kernel.Pts[s.b], q.P) < q.Off + 16 * unit) return false;
                return true;
            }

            static double ToSegment(Vector2d c, Vector2d d, Vector2d p)
            {
                Vector2d cd = d - c, cp = p - c;
                return (cp - Math.Max(0, Math.Min(1, cp.Dot(cd) / cd.LengthSquared)) * cd).Length;
            }

            // All vertices and points at most limit behind the hull side (half-edge) and beside it, and the breakline pieces there: from the side through
            // all triangles that reach into that strip.
            void PointsBehind(int side, double limit)
            {
                behind.Clear();
                linesBehind.Clear();
                Vector2d a = Kernel.Pts[Kernel.V[side]], b = Kernel.Pts[Kernel.V[NextEdge(side)]], along = b - a;
                double length = along.Length, length2 = along.LengthSquared;
                if (seen.Length < Kernel.TriangleSlots) { seen = new int[Kernel.TriangleSlots]; seenStamp = 0; }
                seenStamp++;
                void Add(int u, Vector2d p, bool vertex)
                {
                    double off = Area(a, b, p) / length, t = (p - a).Dot(along) / length2;
                    if (off <= limit && t > 0 && t < 1) behind.Add(new Behind { U = u, Vertex = vertex, P = p, Z = uz[u], T = t, Off = off });
                }
                var listed = new HashSet<int> { Kernel.V[side], Kernel.V[NextEdge(side)] };
                sweep.Push(side / 3);
                while (sweep.Count > 0) {
                    int t = sweep.Pop();
                    if (seen[t] == seenStamp) continue;
                    seen[t] = seenStamp;
                    for (int p = State.Slots[t].Head; p >= 0; p = State.Next[p]) Add(p, new Vector2d(ux[p], uy[p]), false);
                    for (int e = 3 * t; e < 3 * t + 3; ++e) {
                        int v = Kernel.V[e], w = Kernel.V[NextEdge(e)];
                        if (listed.Add(v)) Add(State.KToU[v], Kernel.Pts[v], true);
                        Vector2d pv = Kernel.Pts[v], pw = Kernel.Pts[w];
                        // the part of the edge beside the side, and its nearest end
                        double tv = (pv - a).Dot(along) / length2, tw = (pw - a).Dot(along) / length2, ov = Area(a, b, pv) / length, ow = Area(a, b, pw) / length;
                        if (tv <= 0 && tw <= 0 || tv >= 1 && tw >= 1) continue;
                        double At(double x) => ov + (x - tv) / (tw - tv) * (ow - ov);
                        double near = Math.Min(tv < 0 ? At(0) : tv > 1 ? At(1) : ov, tw < 0 ? At(0) : tw > 1 ? At(1) : ow);
                        if (near > limit) continue;
                        if (IsFixed(e, LineEdge)) linesBehind.Add(new Index2i(v, w));
                        int next = Kernel.H[e] / 3;
                        if (!Kernel.IsGhost(next)) sweep.Push(next);
                    }
                }
            }
        }
    }
}
