// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Which triangle of the input meshes holds a given triangle (all three corners within a bound): the one with the same id
    /// first, then those with exactly the same corner positions, then a search. Among several, the one that faces the same
    /// way, then the lowest mesh and the nearest, then the lowest id (ExactMeshBoolean.best_source).
    /// </summary>
    internal sealed class SourceMatcher
    {
        public readonly DMesh3[] Inputs;
        readonly double bound;
        // how often a search was needed (for tests)
        public int Searches;
        readonly TriangleBoxTree[] trees;
        readonly int[][] treeTriangles;
        // per input, the triangles by their corner positions: first[key] is the lowest id, next[id] the next one or -1
        readonly Dictionary<Vector3d, int>[] points;
        readonly Dictionary<Index3i, int>[] first;
        readonly int[][] next;

        public SourceMatcher(DMesh3[] inputs, double bound)
        {
            Inputs = inputs;
            this.bound = bound;
            trees = new TriangleBoxTree[inputs.Length];
            treeTriangles = new int[inputs.Length][];
            points = new Dictionary<Vector3d, int>[inputs.Length];
            first = new Dictionary<Index3i, int>[inputs.Length];
            next = new int[inputs.Length][];
        }

        // the largest absolute coordinate of the triangles' corners, for a bound from the rounding of the coordinates. (A
        // loose vertex or a corner that is not finite would make the bound infinite, and every triangle would hold every other)
        public static double LargestCoordinate(IEnumerable<DMesh3> meshes)
        {
            double size = 0;
            var c = new Vector3d[3];
            foreach (DMesh3 m in meshes)
                foreach (int t in m.TriangleIndices()) {
                    m.GetTriVertices(t, ref c[0], ref c[1], ref c[2]);
                    for (int k = 0; k < 3; ++k)
                        if (c[k].IsFinite)
                            size = Math.Max(size, c[k].MaxAbs);
                }
            return size;
        }

        // The input triangle of the inputs firstInput .. firstInput + count - 1 that holds the corners c (Reversed: turned the
        // other way), or None. sameId >= 0: the triangle of that id in the first of those inputs is tried first
        public TriangleProvenance Find(int firstInput, int count, int sameId, Vector3d[] c)
        {
            var candidates = new List<TriangleProvenance>();
            if (sameId >= 0 && Inputs[firstInput].IsTriangle(sameId))
                candidates.Add(new TriangleProvenance { MeshIndex = firstInput, SourceTriangle = sameId });
            TriangleProvenance best;
            double distance;
            bool on = ExactMeshBoolean.best_source(Inputs, candidates, c, bound, out best, out distance);
            // (an operation may renumber the triangles it keeps. The same id may then be another triangle, or a reversed
            // copy of a face that the input also has the right way round)
            if (!on || turned(best, c)) {
                int tried = candidates.Count;
                for (int i = firstInput; i < firstInput + count; ++i)
                    sameCorners(i, c, candidates);
                // (no triangle has exactly these corners, or only ones turned the other way: search for the ones that hold them. A face
                // that holds them the right way round can have other corners, eg a plate under a rib that stands flush on it)
                if (all_turned(candidates, tried, c)) {
                    ++Searches;
                    for (int i = firstInput; i < firstInput + count; ++i)
                        near(i, c, candidates);
                }
                if (!ExactMeshBoolean.best_source(Inputs, candidates, c, bound, out best, out distance)) {
                    // (its distance loses digits beside a thin triangle: a second look with one that does not)
                    best = held(candidates, c);
                    if (!best.IsValid)
                        return best;
                }
            }
            best.Reversed = turned(best, c);
            return best;
        }

        // the candidate that holds all three corners: facing the same way if one does, then the lowest mesh and id; or None
        TriangleProvenance held(List<TriangleProvenance> candidates, Vector3d[] c)
        {
            TriangleProvenance best = TriangleProvenance.None;
            bool bestTurned = false;
            foreach (TriangleProvenance p in candidates) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
                Inputs[p.MeshIndex].GetTriVertices(p.SourceTriangle, ref a, ref b, ref d);
                if (!(distance(c[0], a, b, d) <= bound && distance(c[1], a, b, d) <= bound && distance(c[2], a, b, d) <= bound))
                    continue;
                bool away = turned(p, c);
                if (!best.IsValid || (bestTurned && !away) || (bestTurned == away && ExactMeshBoolean.compare_prov(p, best) < 0)) {
                    best = p;
                    bestTurned = away;
                }
            }
            return best;
        }

        // The distance from p to a point of the triangle abc: the point under p where p is over it, else the nearest on an
        // edge. Both are points of the triangle also where rounding noise is all that is left of its height, so the true
        // distance is never larger than the result, and On is never claimed wrongly
        static double distance(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            // (relative to a and scaled by a power of two: squares of tiny or huge coordinates would be 0 or infinite)
            p -= a; b -= a; c -= a;
            double size = Math.Max(p.MaxAbs, Math.Max(b.MaxAbs, c.MaxAbs));
            if (!(size < double.PositiveInfinity))
                return double.PositiveInfinity;
            if (size == 0)
                return 0;
            int scale = ExactMeshBoolean.ilogb_pos(size);
            a = Vector3d.Zero; p = scaled(p, -scale); b = scaled(b, -scale); c = scaled(c, -scale);
            // (the longest edge as the base ab)
            double ab = (b - a).LengthSquared, bc = (c - b).LengthSquared, ca = (a - c).LengthSquared;
            if (bc > ab && bc >= ca) {
                Vector3d t = a; a = b; b = c; c = t;
            } else if (ca > ab && ca > bc) {
                Vector3d t = a; a = c; c = b; b = t;
            }
            double best = Math.Min(to_segment(p, a, b), Math.Min(to_segment(p, b, c), to_segment(p, c, a)));
            Vector3d u = b - a, h = c - a, q = p - a;
            double length = u.Length;
            if (!(length > 0))
                return ExactMeshBoolean.ldexp_exact(best, scale);
            u /= length;
            double along = h.Dot(u);
            h -= along * u;
            // (again: beside a thin triangle the first time leaves rounding noise along the base)
            h -= h.Dot(u) * u;
            double height = h.Length;
            if (!(height > 0))
                return ExactMeshBoolean.ldexp_exact(best, scale);
            h /= height;
            // the point under p in the plane, moved into the triangle
            double y = Math.Max(0, Math.Min(height, q.Dot(h)));
            double s = y / height;
            along = Math.Max(0, Math.Min(length, along));
            double x = Math.Max(along * s, Math.Min(length + (along - length) * s, q.Dot(u)));
            double over = (q - x * u - y * h).Length;
            return ExactMeshBoolean.ldexp_exact(over < best ? over : best, scale);
        }

        static Vector3d scaled(Vector3d v, int shift)
        {
            return new Vector3d(ExactMeshBoolean.ldexp_exact(v.x, shift), ExactMeshBoolean.ldexp_exact(v.y, shift), ExactMeshBoolean.ldexp_exact(v.z, shift));
        }

        static double to_segment(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d e = b - a;
            double length = e.LengthSquared;
            double t = length > 0 ? Math.Max(0, Math.Min(1, (p - a).Dot(e) / length)) : 0;
            return (p - a - t * e).Length;
        }

        // whether the input triangle faces the other way than the corners
        internal bool turned(TriangleProvenance p, Vector3d[] c)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
            Inputs[p.MeshIndex].GetTriVertices(p.SourceTriangle, ref a, ref b, ref d);
            return ExactMeshBoolean.scaled_cross(c[1] - c[0], c[2] - c[0]).Dot(ExactMeshBoolean.scaled_cross(b - a, d - a)) < 0;
        }

        bool all_turned(List<TriangleProvenance> candidates, int from, Vector3d[] c)
        {
            for (int i = from; i < candidates.Count; ++i)
                if (!turned(candidates[i], c))
                    return false;
            return true;
        }

        // the triangles of an input with these corner positions, in any order
        void sameCorners(int input, Vector3d[] c, List<TriangleProvenance> candidates)
        {
            DMesh3 m = Inputs[input];
            if (first[input] == null) {
                var at = points[input] = new Dictionary<Vector3d, int>(m.VertexCount);
                var head = first[input] = new Dictionary<Index3i, int>(m.TriangleCount);
                next[input] = new int[m.MaxTriangleID];
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
                for (int t = m.MaxTriangleID - 1; t >= 0; --t) {
                    if (m.IsTriangle(t) == false)
                        continue;
                    m.GetTriVertices(t, ref a, ref b, ref d);
                    Index3i key = sortedIds(pointId(at, a), pointId(at, b), pointId(at, d));
                    int after;
                    next[input][t] = head.TryGetValue(key, out after) ? after : -1;
                    head[key] = t;
                }
            }
            int i, j, k, tid;
            if (points[input].TryGetValue(c[0], out i) && points[input].TryGetValue(c[1], out j) && points[input].TryGetValue(c[2], out k)
                && first[input].TryGetValue(sortedIds(i, j, k), out tid))
                for (; tid >= 0; tid = next[input][tid])
                    candidates.Add(new TriangleProvenance { MeshIndex = input, SourceTriangle = tid });
        }

        static int pointId(Dictionary<Vector3d, int> at, Vector3d p)
        {
            int id;
            if (at.TryGetValue(p, out id) == false)
                at[p] = id = at.Count;
            return id;
        }

        static Index3i sortedIds(int a, int b, int c)
        {
            return new Index3i(Math.Min(a, Math.Min(b, c)), Math.Max(Math.Min(a, b), Math.Min(Math.Max(a, b), c)), Math.Max(a, Math.Max(b, c)));
        }

        // the triangles of an input near the corners
        void near(int input, Vector3d[] c, List<TriangleProvenance> candidates)
        {
            DMesh3 m = Inputs[input];
            if (trees[input] == null) {
                var ids = new List<int>(m.TriangleCount);
                var boxes = new List<AxisAlignedBox3d>(m.TriangleCount);
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
                foreach (int t in m.TriangleIndices()) {
                    m.GetTriVertices(t, ref a, ref b, ref d);
                    var box = new AxisAlignedBox3d(a);
                    box.Contain(b);
                    box.Contain(d);
                    ids.Add(t);
                    boxes.Add(box);
                }
                treeTriangles[input] = ids.ToArray();
                trees[input] = new TriangleBoxTree(boxes);
            }
            var query = new AxisAlignedBox3d(c[0]);
            query.Contain(c[1]);
            query.Contain(c[2]);
            var hits = new List<int>();
            trees[input].Query(new AxisAlignedBox3d(query.Min.x - bound, query.Min.y - bound, query.Min.z - bound,
                query.Max.x + bound, query.Max.y + bound, query.Max.z + bound), hits);
            foreach (int h in hits)
                candidates.Add(new TriangleProvenance { MeshIndex = input, SourceTriangle = treeTriangles[input][h] });
        }
    }
}
