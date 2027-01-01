// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // the test of MeshAlphaWrap.SkipNearFacets: does a facet stay near the input?
    internal partial class AlphaWrapOracle
    {
        const int MaxNearSplits = 500;

        /// <summary>
        /// Is some point of the triangle abc farther than d from the input? false is certain (up to the rounding of single
        /// distances): the distance to one primitive (point, segment, triangle: convex) is a convex function, so three corners within d of the same
        /// primitive settle the triangle; and the distance to the input changes by at most the way moved, so it is at most the
        /// largest corner value plus longest edge / sqrt(3) (no point of a triangle is farther than that from its nearest corner).
        /// Otherwise the triangle is split in four. true: a point farther than d was found, or MaxNearSplits was reached (limit), which only
        /// makes the wrap refine a facet it could have left.
        /// na, nb, nc: the primitive nearest to each corner, -1 if not known yet (then it is found and set). splits: the triangles split
        /// in four. The answer is a function of the corners (in their order), d and the input
        /// </summary>
        internal bool FacetReachesBeyond(Vector3d a, Vector3d b, Vector3d c, double d, out bool limit, ref int na, ref int nb, ref int nc)
        {
            return FacetReachesBeyond(a, b, c, d, out limit, out _, ref na, ref nb, ref nc);
        }
        internal bool FacetReachesBeyond(Vector3d a, Vector3d b, Vector3d c, double d, out bool limit, out int splits, ref int na, ref int nb, ref int nc)
        {
            limit = false;
            splits = 0;
            if (kind.Length == 0) return true;
            // (na, nb, nc: the primitive nearest to each corner, found once per vertex, -1: not yet)
            int ia = corner_primitive(a, ref na), ib = corner_primitive(b, ref nb), ic = corner_primitive(c, ref nc);
            if (within_of_primitive(ia, a, b, c, d) || (ib != ia && within_of_primitive(ib, a, b, c, d)) || (ic != ia && ic != ib && within_of_primitive(ic, a, b, c, d))) return false;
            int hint = ia;
            if (nearest_primitive((a + b + c) / 3.0, ref hint) > d) return true;
            if (hint != ia && hint != ib && hint != ic && within_of_primitive(hint, a, b, c, d)) return false;
            double da = closest_on_primitive(ia, a).Distance(a), db = closest_on_primitive(ib, b).Distance(b), dc = closest_on_primitive(ic, c).Distance(c);
            var seen = midpoints ??= new Dictionary<Vector3d, Midpoint>();
            seen.Clear();
            return reaches_beyond(a, b, c, da, db, dc, ia, ib, ic, d, seen, ref splits, ref limit);
        }

        // the midpoints of one test: the triangles on the two sides of an edge share its midpoint, and the search for the nearest
        // primitive is most of the test. (Per thread, cleared by each test.)
        [ThreadStatic]
        static Dictionary<Vector3d, Midpoint> midpoints;

        // the squared distance of a point to the input and a primitive at that distance. First: the search took it in place of its
        // hint, so it is the first of the nearest primitives in the order of the search, whatever the hint
        internal struct Midpoint
        {
            public double DistanceSquared;
            public int Primitive;
            public bool First;
        }

        // nearest_primitive(p, ref hint) with the answers of this test remembered: the same distance and primitive, up to the rounding
        // of the box distances (a box can round to slightly farther than a primitive in it, which a search with a nearer hint then
        // skips). The answer of a test stays a function of its triangle
        internal double nearest_midpoint(Vector3d p, ref int hint, Dictionary<Vector3d, Midpoint> seen)
        {
            if (seen.TryGetValue(p, out Midpoint m)) {
                // (the search keeps its hint unless another primitive is strictly nearer)
                double own = closest_on_primitive(hint, p).DistanceSquared(p);
                if (own <= m.DistanceSquared) return Math.Sqrt(own);
                if (m.First) { hint = m.Primitive; return Math.Sqrt(m.DistanceSquared); }
            }
            int before = hint;
            double best = closest_on_primitive(hint, p).DistanceSquared(p);
            nearest_primitive_in(0, p, ref best, ref hint);
            seen[p] = new Midpoint { DistanceSquared = best, Primitive = hint, First = hint != before };
            return Math.Sqrt(best);
        }
        // known is shared by the threads: read once, and written once with the final value. (The search must not run on known itself:
        // another thread would take a best-so-far for the nearest primitive.)
        int corner_primitive(Vector3d p, ref int known)
        {
            int i = System.Threading.Volatile.Read(ref known);
            if (i >= 0) return i;
            nearest_primitive(p, ref i);
            System.Threading.Volatile.Write(ref known, i);
            return i;
        }
        bool reaches_beyond(Vector3d a, Vector3d b, Vector3d c, double da, double db, double dc, int ia, int ib, int ic, double d,
            Dictionary<Vector3d, Midpoint> seen, ref int work, ref bool limit)
        {
            if (da > d || db > d || dc > d) return true;
            if (within_of_primitive(ia, a, b, c, d) || (ib != ia && within_of_primitive(ib, a, b, c, d)) || (ic != ia && ic != ib && within_of_primitive(ic, a, b, c, d))) return false;
            double e = Math.Sqrt(Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a))));
            if (Math.Max(da, Math.Max(db, dc)) + e / Math.Sqrt(3) <= d) return false;
            if (++work > MaxNearSplits) { limit = true; return true; }
            Vector3d ab = 0.5 * (a + b), bc = 0.5 * (b + c), ca = 0.5 * (c + a);
            int x = ia, y = ib, z = ic;
            double dx = nearest_midpoint(ab, ref x, seen), dy = nearest_midpoint(bc, ref y, seen), dz = nearest_midpoint(ca, ref z, seen);
            if (dx > d || dy > d || dz > d) return true;
            return reaches_beyond(ab, bc, ca, dx, dy, dz, x, y, z, d, seen, ref work, ref limit) || reaches_beyond(a, ab, ca, da, dx, dz, ia, x, z, d, seen, ref work, ref limit)
                || reaches_beyond(ab, b, bc, dx, db, dy, x, ib, y, d, seen, ref work, ref limit) || reaches_beyond(ca, bc, c, dz, dy, dc, z, y, ic, d, seen, ref work, ref limit);
        }
        bool within_of_primitive(int i, Vector3d a, Vector3d b, Vector3d c, double d)
        {
            double r2 = d * d;
            return closest_on_primitive(i, a).DistanceSquared(a) <= r2 && closest_on_primitive(i, b).DistanceSquared(b) <= r2 && closest_on_primitive(i, c).DistanceSquared(c) <= r2;
        }
        internal double nearest_primitive(Vector3d p, ref int hint)
        {
            double best = double.MaxValue;
            if (hint >= 0) best = closest_on_primitive(hint, p).DistanceSquared(p);
            nearest_primitive_in(0, p, ref best, ref hint);
            return Math.Sqrt(best);
        }
        void nearest_primitive_in(int node, Vector3d p, ref double best, ref int at)
        {
            if (nd[node].Count > 0) {
                int end = nd[node].Start + nd[node].Count;
                for (int k = nd[node].Start; k < end; ++k) {
                    double d = closest_on_primitive(order[k], p).DistanceSquared(p);
                    if (d < best) { best = d; at = order[k]; }
                }
                return;
            }
            int c0 = nd[node].Start, c1 = c0 + 1;
            double d0 = box_dist_sqr(c0, p), d1 = box_dist_sqr(c1, p);
            if (d1 < d0) { int t = c0; c0 = c1; c1 = t; double td = d0; d0 = d1; d1 = td; }
            if (d0 < best) nearest_primitive_in(c0, p, ref best, ref at);
            if (d1 < best) nearest_primitive_in(c1, p, ref best, ref at);
        }
    }
}
