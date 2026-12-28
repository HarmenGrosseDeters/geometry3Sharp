// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Keeps the rims of thin walls and narrow slits. The envelope is asked from the border to the input only. Where a wall is thicker than about twice the envelope that is enough: a rim that moves in leaves it.
    /// In a thinner wall every point is close to the input, so the rim could move in freely (a fin of 0.16 % of the diagonal lost 10 %). There, points on the creases of the input are attached to border
    /// faces, and a step is refused if one of them would be farther than Limit from the faces it changes. Other inputs have no such points and pay nothing.
    /// </summary>
    internal sealed class EnvelopeThinGuard
    {
        readonly EnvelopeTetComplex M; readonly Vector3d[] at; readonly double[] limit; readonly bool[] buried;
        readonly System.Collections.Concurrent.ConcurrentDictionary<(int, int, int), List<int>> on = new System.Collections.Concurrent.ConcurrentDictionary<(int, int, int), List<int>>();      // (a list is only used by steps at its face)
        public int Count => at.Length;
        public int Lost { get; private set; } public double Farthest { get; private set; }

        public EnvelopeThinGuard(EnvelopeTetComplex mesh, DMesh3 input, DMeshAABBTree3 tree, double eps)
        {
            M = mesh; double r = 2 * eps, apart = 5 * eps; tree.FastWindingNumber(Vector3d.Zero);
            // is there a wall or gap thinner than 4 eps at a point of a triangle: no ball of radius 2 eps touches it from this side or that
            bool thin(int t, in Vector3d p) { Vector3d n = input.GetTriNormal(t); return n.LengthSquared > 0.5 && (tree.FindNearestTriangle(p + r * n, out _, 0.99 * r) != DMesh3.InvalidID || tree.FindNearestTriangle(p - r * n, out _, 0.99 * r) != DMesh3.InvalidID); }
            // (at a crease no ball fits into the corner itself: the triangles beside it are asked a little away from it)
            bool thin_beside(int t, in Vector3d p)
            {
                Vector3d c = input.GetTriCentroid(t); double l = c.Distance(p), away = 2.5 * r; return thin(t, l <= away ? c : p + (away / l) * (c - p));
            }
            bool both(in Vector3d p, int t) { Vector3d n = 0.05 * eps * input.GetTriNormal(t); return Math.Abs(tree.FastWindingNumber(p + n)) > 0.5 && Math.Abs(tree.FastWindingNumber(p - n)) > 0.5; }
            var points = new List<Vector3d>(); var hidden = new List<bool>(); var cells = new Dictionary<(long, long, long), List<int>>();
            void take(in Vector3d p, int t)
            {
                (long x, long y, long z) = ((long)Math.Floor(p.x / apart), (long)Math.Floor(p.y / apart), (long)Math.Floor(p.z / apart));
                for (long i = -1; i <= 1; ++i) for (long j = -1; j <= 1; ++j) for (long k = -1; k <= 1; ++k) if (cells.TryGetValue((x + i, y + j, z + k), out var l)) foreach (int s in l) if (points[s].Distance(p) < apart) return;
                if (!cells.TryGetValue((x, y, z), out var own)) cells[(x, y, z)] = own = new List<int>();
                own.Add(points.Count); points.Add(p); hidden.Add(both(p + 1e-3 * (input.GetTriCentroid(t) - p), t));
            }
            var creases = new List<int>(); var ends = new Dictionary<int, int>();
            foreach (int e in input.EdgeIndices()) {
                Index2i t = input.GetEdgeT(e); if (t.b == DMesh3.InvalidID || input.GetTriNormal(t.a).Dot(input.GetTriNormal(t.b)) > 0.98) continue;       // (an open rim ends no solid)
                creases.Add(e); Index2i v = input.GetEdgeV(e); foreach (int u in new[] { v.a, v.b }) ends[u] = ends.TryGetValue(u, out int n) ? n + 1 : 1;
            }
            // corners first, then the other vertices of creases, then points along them
            foreach (var (v, n) in ends.OrderBy(x => x.Value == 2).ThenBy(x => x.Key).Select(x => (x.Key, x.Value))) { Vector3d p = input.GetVertex(v); foreach (int t in input.VtxTrianglesItr(v)) if (thin_beside(t, p)) { take(p, t); break; } }
            foreach (int e in creases) {
                Index2i v = input.GetEdgeV(e), t = input.GetEdgeT(e); Vector3d a = input.GetVertex(v.a), b = input.GetVertex(v.b); int n = (int)(a.Distance(b) / apart);
                for (int i = 1; i <= n; ++i) { Vector3d p = Vector3d.Lerp(a, b, i / (n + 1.0)); if (thin_beside(t.a, p)) take(p, t.a); else if (thin_beside(t.b, p)) take(p, t.b); }
            }
            at = points.ToArray(); buried = hidden.ToArray(); limit = new double[at.Length]; for (int i = 0; i < limit.Length; ++i) limit[i] = eps;
        }

        static (int, int, int) key(int a, int b, int c) { int lo = Math.Min(a, Math.Min(b, c)), hi = Math.Max(a, Math.Max(b, c)); return (lo, a + b + c - lo - hi, hi); }
        /// <summary> attaches every point to the border as it is now. A point that is already farther than its limit keeps this distance as limit; farther than most it is lost (buried ones are left out) </summary>
        public void Attach(double most)
        {
            on.Clear(); Lost = 0; Farthest = 0; if (at.Length == 0) return;
            var border = new DMesh3(); var map = new Dictionary<int, int>(); var back = new List<int>(); var soup = new List<Index3i>();
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1) for (int f = 0; f < 4; ++f) { int nb = M.Neighbour(t, f); if (nb < 0 || M.Label[nb] != 1) soup.Add(new Index3i(M.V[4 * t + EnvelopeTetComplex.F[3 * f]], M.V[4 * t + EnvelopeTetComplex.F[3 * f + 1]], M.V[4 * t + EnvelopeTetComplex.F[3 * f + 2]])); }
            foreach (Index3i t in soup) for (int i = 0; i < 3; ++i) border.AppendVertex(M.P[t[i]]);
            for (int i = 0; i < soup.Count; ++i) border.AppendTriangle(3 * i, 3 * i + 1, 3 * i + 2);
            var tree = new DMeshAABBTree3(border, true);
            for (int s = 0; s < at.Length; ++s) {
                int n = soup.Count == 0 ? DMesh3.InvalidID : tree.FindNearestTriangle(at[s], out double d2); if (n == DMesh3.InvalidID) { if (!buried[s]) Lost++; continue; }
                double d = Math.Sqrt(MeshQueries.TriangleDistance(border, n, at[s]).DistanceSquared);
                if (buried[s] && d > limit[s]) continue;
                Farthest = Math.Max(Farthest, d); if (d > most) { Lost++; continue; }
                limit[s] = Math.Max(limit[s], 1.000001 * d); Index3i f = soup[n]; put(key(f.a, f.b, f.c), s);
            }
        }
        void put((int, int, int) k, int s) { if (!on.TryGetValue(k, out var l)) on[k] = l = new List<int>(2); l.Add(s); }

        /// <summary>
        /// A step of the improver, as the points see it: Old with every border face that goes or moves, New with every face that comes (and those that stay, as further places for the points), Fits, and Commit once
        /// it is done. Several threads may each test a step of their own; those that commit beside each other must have no border face in common
        /// </summary>
        public sealed class Step
        {
            readonly EnvelopeThinGuard guard;
            readonly List<int> points = new List<int>(); readonly List<(Vector3d a, Vector3d b, Vector3d c, (int, int, int) k)> faces = new List<(Vector3d, Vector3d, Vector3d, (int, int, int))>(); readonly List<(int, int, int)> old = new List<(int, int, int)>(), target = new List<(int, int, int)>();
            public Step(EnvelopeThinGuard g) { guard = g; }
            public void Begin() { points.Clear(); faces.Clear(); old.Clear(); }
            public void Old(int a, int b, int c) { var k = key(a, b, c); if (guard.on.TryGetValue(k, out var l)) { points.AddRange(l); old.Add(k); } }
            public bool Any => points.Count > 0;
            public void New(int a, int b, int c) => New(a, b, c, guard.M.P[a], guard.M.P[b], guard.M.P[c]);
            public void New(int a, int b, int c, in Vector3d pa, in Vector3d pb, in Vector3d pc) => faces.Add((pa, pb, pc, key(a, b, c)));
            public bool Fits(bool force = false)
            {
                target.Clear();
                foreach (int s in points) {
                    double best = double.MaxValue; (int, int, int) k = default; var q = new DistPoint3Triangle3(guard.at[s], new Triangle3d());
                    foreach (var f in faces) { q = new DistPoint3Triangle3(guard.at[s], new Triangle3d(f.a, f.b, f.c)); double d = q.GetSquared(); if (d < best) { best = d; k = f.k; } }
                    if (!force && !(best <= guard.limit[s] * guard.limit[s])) return false;
                    target.Add(k);
                }
                return true;
            }
            /// <summary> the points move to their new faces, given to moved (null: nobody asks) </summary>
            public void Commit(Action<int, int, int> moved = null)
            {
                foreach (var k in old) guard.on.TryRemove(k, out _); for (int i = 0; i < points.Count; ++i) guard.put(target[i], points[i]);
                if (moved != null) foreach (var (a, b, c) in target) moved(a, b, c);
            }
        }
    }
}
