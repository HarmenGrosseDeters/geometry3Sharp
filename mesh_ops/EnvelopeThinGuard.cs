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

        public EnvelopeThinGuard(EnvelopeTetComplex mesh, EnvelopeInput input, double eps)
        {
            M = mesh; at = input.Thin; buried = input.Buried; limit = new double[at.Length]; for (int i = 0; i < limit.Length; ++i) limit[i] = eps;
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
