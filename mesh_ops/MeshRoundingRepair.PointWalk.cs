using System;
using System.Collections.Generic;

namespace g3
{
    // the walk of single points: docs/internal/design/SAFE_ROUNDING.md section 9.8
    public partial class MeshRoundingRepair
    {
        /// <summary>defects that the walk removed (MovePointsAtOpenEdges): the points around a group of defects, moved one after the other</summary>
        public int PointWalkRepairs;

        // the state of the walk: the proposal of the joint sample (sampleAt, sampleOrder, sampleTris) and its defects now
        readonly HashSet<long> walkCross = new HashSet<long>(EdgeKeyComparer.Instance);
        readonly HashSet<int> walkBad = new HashSet<int>();
        readonly HashSet<ContactEdge> walkEdges = new HashSet<ContactEdge>();
        readonly List<int> walkStar = new List<int>();
        readonly HashSet<int> walkInStar = new HashSet<int>();
        readonly List<long> walkCrossBefore = new List<long>(), walkCrossAfter = new List<long>();
        readonly List<int> walkBadBefore = new List<int>(), walkBadAfter = new List<int>();
        readonly List<ContactEdge> walkEdgesBefore = new List<ContactEdge>(), walkEdgesAfter = new List<ContactEdge>();

        // steps without a commit before the walk starts again from the mesh, and the sizes of a step (the ball of the point over 2^j)
        internal int PointWalkRestart = 2000;
        // one step of this many may add a defect
        const int PointWalkUphill = 24;

        int walk_count { get { return walkCross.Count + walkBad.Count + walkEdges.Count; } }

        void walk_reset(List<Index2i> pairs, List<int> bad, List<ContactEdge> edges)
        {
            sample_clear();
            walkCross.Clear(); walkBad.Clear(); walkEdges.Clear();
            foreach (Index2i p in pairs) walkCross.Add(LockedKey(p.a, p.b));
            foreach (int t in bad) walkBad.Add(t);
            foreach (ContactEdge e in edges) walkEdges.Add(e);
        }

        // the crossings of the triangles of the moved point (walkStar) with everything, in the state
        bool walk_crossings(List<long> found, int most)
        {
            found.Clear();
            farOf = -1;
            foreach (int r in walkStar) {
                Index3i t = Mesh.GetTriangle(r);
                Triangle3d T = sample_triangle(t);
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                var b = new AxisAlignedBox3d(T.V0);
                b.Contain(T.V1); b.Contain(T.V2);
                near(b, sampleNear);
                sampleNear.RemoveAll(sampleTris.Contains);
                enumeratedNeighbours += sampleTris.Count / 4;
                foreach (int x in sampleTris) {
                    if (x == r || (x < r && walkInStar.Contains(x)))
                        continue;
                    Triangle3d X = sample_triangle(Mesh.GetTriangle(x));
                    var bx = new AxisAlignedBox3d(X.V0);
                    bx.Contain(X.V1); bx.Contain(X.V2);
                    if (bx.Intersects(b))
                        sampleNear.Add(x);
                }
                Index3i ct = sample_canonical(t);
                foreach (int x in sampleNear) {
                    Index3i u = Mesh.GetTriangle(x);
                    Triangle3d U = sample_triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    if (pairTests >= samplePairTestsEnd)
                        return false;
                    if (far_apart(r, ref T, ref U)) {
                        enumeratedNeighbours++;
                        continue;
                    }
                    ExactPairTests++;
                    if (TriangleTriangleFilter.IntersectsBeyondShared(ct, ref T, sample_canonical(u), ref U) == false)
                        continue;
                    found.Add(LockedKey(r, x));
                    if (found.Count > most)
                        return false;
                }
            }
            return true;
        }

        // one group of defects: walks from the mesh, until the state has fewer defects than the group had (and no kind more), which is then made
        bool walk_group(List<Index2i> pairs, List<int> bad, List<ContactEdge> edges, int seed, long pairTestsEnd)
        {
            long save = samplePairTestsEnd;
            samplePairTestsEnd = Math.Min(save, pairTestsEnd);
            try {
                return walk(pairs, bad, edges, seed);
            } finally {
                samplePairTestsEnd = save;
                sample_clear();
            }
        }

        bool walk(List<Index2i> pairs, List<int> bad, List<ContactEdge> edges, int seed)
        {
            int start = pairs.Count + bad.Count + edges.Count;
            var balls = new Dictionary<int, List<SampleBall>>();
            var corners = new List<int>();
            sampleState = (ulong)seed * 7919 + 1;
            for (int restart = 0; pairTests < samplePairTestsEnd; ++restart) {
                walk_reset(pairs, bad, edges);
                // (the first step sizes of the walks: the ball of the point over 2^1, 2^6, 2^12, 2^22, then any up to 2^28)
                int size = 4 * (restart % 5 == 0 ? 1 : restart % 5 == 1 ? 6 : restart % 5 == 2 ? 12 : restart % 5 == 3 ? 22 : sample_next(29)), refused = 0;
                for (int step = 0; step < PointWalkRestart && pairTests < samplePairTestsEnd; ++step) {
                    ExactPairTests++;       // (a step that tests no pair counts too)
                    // a defect, and a point of its triangles (in a fixed order: the sets are filled in the same order in every run)
                    int k = sample_next(walk_count), i = 0;
                    corners.Clear();
                    void take(int t) { Index3i c = Mesh.GetTriangle(t); corners.Add(c.a); corners.Add(c.b); corners.Add(c.c); }
                    if (k < walkCross.Count) {
                        foreach (long key in walkCross)
                            if (i++ == k) { take((int)(key >> 32)); take((int)(key & 0xffffffff)); break; }
                    } else if ((k -= walkCross.Count) < walkBad.Count) {
                        foreach (int t in walkBad)
                            if (i++ == k) { take(t); break; }
                    } else {
                        k -= walkBad.Count;
                        foreach (ContactEdge e in walkEdges)
                            if (i++ == k) { foreach (int t in e.Tris) take(t); break; }
                    }
                    int v = corners[sample_next(corners.Count)];
                    sample_copies(v, sampleCopies);
                    v = sampleCopies[0];
                    List<SampleBall> b;
                    if (balls.TryGetValue(v, out b) == false) {
                        b = null;
                        if (sampleCopies.TrueForAll(sample_movable)) {
                            b = new List<SampleBall>();
                            foreach (int u in sampleCopies)
                                sample_add_balls(u, b);
                        }
                        balls[v] = b;
                    }
                    if (b == null)
                        continue;
                    double r = double.MaxValue;
                    foreach (SampleBall ball in b)
                        r = Math.Min(r, ball.Radius);
                    if (!(r > 0))
                        continue;
                    double s = r / (1 << (size / 4)) / (1 << 19) * (1 - 0.125 * (size & 3));
                    int x = sample_next(1 << 20), y = sample_next(1 << 20), z = sample_next(1 << 20);
                    Vector3d old = sample_pos(v), p = sample_pull(old + s * new Vector3d(x - (1 << 19), y - (1 << 19), z - (1 << 19)), b);
                    if (walk_step(v, old, p, sample_next(PointWalkUphill) == 0 ? 1 : 0) == false) {
                        if (++refused >= 14) {
                            refused = 0;
                            size += 4;
                            if (size >= 4 * 30)
                                size = 4 * sample_next(29);
                        }
                        continue;
                    }
                    refused = 0;
                    if (size > 0)
                        size--;
                    if (walk_count < start && walkCross.Count <= pairs.Count && walkBad.Count <= bad.Count && walkEdges.Count <= edges.Count && walk_commit(pairs, bad))
                        return true;
                    if (walk_count == 0)
                        break;      // (clean, but not allowed)
                }
            }
            return false;
        }

        // v's point from old to p in the state: made if it leaves at most uphill more defects
        bool walk_step(int v, Vector3d old, Vector3d p, int uphill)
        {
            List<int> there;
            if (atPosition != null && atPosition.TryGetValue(key(p), out there))
                foreach (int u in there)
                    if (sampleAt.ContainsKey(u) == false && sampleCopies.Contains(u) == false)
                        return false;
            foreach (int u in sampleOrder)
                if (sampleUnit[u] != v && key(sampleAt[u]) == key(p))
                    return false;
            walkStar.Clear(); walkInStar.Clear();
            foreach (int u in sampleCopies)
                foreach (int t in Mesh.VtxTrianglesItr(u))
                    if (walkInStar.Add(t))
                        walkStar.Add(t);
            bool known = sampleAt.ContainsKey(v);
            walkCrossBefore.Clear(); walkBadBefore.Clear();
            foreach (long k in walkCross)
                if (walkInStar.Contains((int)(k >> 32)) || walkInStar.Contains((int)(k & 0xffffffff)))
                    walkCrossBefore.Add(k);
            foreach (int t in walkStar)
                if (walkBad.Contains(t))
                    walkBadBefore.Add(t);
            double cost = walk_cost(walkCrossBefore, walkBadBefore);
            foreach (int u in sampleCopies) {
                if (known == false) { sampleOrder.Add(u); sampleUnit[u] = v; }
                sampleAt[u] = p;
            }
            var added = new List<int>();
            foreach (int t in walkStar)
                if (sampleTris.Add(t))
                    added.Add(t);
            // the defects of the star before
            walkBadAfter.Clear(); walkEdgesBefore.Clear(); walkEdgesAfter.Clear();
            foreach (int t in walkStar) {
                Index3i tv = Mesh.GetTriangle(t);
                Triangle3d T = sample_triangle(tv);
                if (0.5 * (T.V1 - T.V0).Cross(T.V2 - T.V0).Length < areaEps_of(tv.a) || ExactTriangleIntersection.IsDegenerate(ref T))
                    walkBadAfter.Add(t);
            }
            if (sampleContacts.Count > 0) {
                sampleSeen.Clear();
                samplePlaces.Clear();
                foreach (int u in sampleOrder)
                    samplePlaces[key(Mesh.GetVertex(u))] = sampleAt[u];
                foreach (int t in walkStar) {
                    List<ContactEdge> at;
                    if (sampleContacts.TryGetValue(t, out at))
                        foreach (ContactEdge e in at)
                            if (sampleSeen.Add(e)) {
                                ExactPairTests++;
                                if (walkEdges.Contains(e))
                                    walkEdgesBefore.Add(e);
                                if (is_crossed(e, Vector3d.Zero, Vector3d.Zero, samplePlaces))
                                    walkEdgesAfter.Add(e);
                            }
                }
            }
            int most = walkCrossBefore.Count + walkBadBefore.Count + walkEdgesBefore.Count + uphill - walkBadAfter.Count - walkEdgesAfter.Count;
            if (most < 0 || walk_crossings(walkCrossAfter, most) == false
                || (uphill == 0 && walkCrossAfter.Count == most && walk_cost(walkCrossAfter, walkBadAfter) > cost)) {
                if (known) {
                    foreach (int u in sampleCopies) sampleAt[u] = old;
                } else {
                    foreach (int u in sampleCopies) { sampleAt.Remove(u); sampleUnit.Remove(u); }
                    sampleOrder.RemoveRange(sampleOrder.Count - sampleCopies.Count, sampleCopies.Count);
                }
                foreach (int t in added) sampleTris.Remove(t);
                return false;
            }
            foreach (long k in walkCrossBefore) walkCross.Remove(k);
            foreach (long k in walkCrossAfter) walkCross.Add(k);
            foreach (int t in walkBadBefore) walkBad.Remove(t);
            foreach (int t in walkBadAfter) walkBad.Add(t);
            foreach (ContactEdge e in walkEdgesBefore) walkEdges.Remove(e);
            foreach (ContactEdge e in walkEdgesAfter) walkEdges.Add(e);
            return true;
        }

        // how far a crossing is from none: the smallest distance by which one triangle lies on the wrong side of the plane of the other, over the bound (at most 1).
        // Only the order of the steps depends on it, never whether a result is clean
        static double walk_depth(ref Triangle3d A, ref Triangle3d B, double bound)
        {
            return Math.Min(1, Math.Min(depth_in(ref A, ref B), depth_in(ref B, ref A)) / bound);
        }

        static double depth_in(ref Triangle3d A, ref Triangle3d B)
        {
            Vector3d n = (A.V1 - A.V0).Cross(A.V2 - A.V0);
            double len = n.Length;
            if (!(len > 0))
                return double.MaxValue;
            double d0 = n.Dot(B.V0 - A.V0) / len, d1 = n.Dot(B.V1 - A.V0) / len, d2 = n.Dot(B.V2 - A.V0) / len;
            return Math.Min(Math.Max(0, Math.Max(d0, Math.Max(d1, d2))), Math.Max(0, -Math.Min(d0, Math.Min(d1, d2))));
        }

        double walk_cost(List<long> cross, List<int> bad)
        {
            double sum = 0;
            foreach (long k in cross) {
                int a = (int)(k >> 32);
                Triangle3d A = sample_triangle(Mesh.GetTriangle(a)), B = sample_triangle(Mesh.GetTriangle((int)(k & 0xffffffff)));
                sum += walk_depth(ref A, ref B, maxLength_of(Mesh.GetTriangle(a).a));
            }
            foreach (int t in bad) {
                Triangle3d T = sample_triangle(Mesh.GetTriangle(t));
                sum += 1 - Math.Min(1, 0.5 * (T.V1 - T.V0).Cross(T.V2 - T.V0).Length / areaEps_of(Mesh.GetTriangle(t).a));
            }
            return sum;
        }

        // the state into the mesh, if every check of the joint sample allows it
        bool walk_commit(List<Index2i> pairs, List<int> bad)
        {
            if (sample_valid(int.MaxValue) == false || moves_to_wrong_side(sampleAt, sampleTris))
                return false;
            sample_commit();
            PointWalkRepairs++;
            return true;
        }

        // the defects in groups that share a point or a triangle, or lie next to each other
        bool walk_stage(List<Index2i> pairs, List<int> bad, List<ContactEdge> edges)
        {
            var parent = new Dictionary<int, int>();
            int find(int x)
            {
                int p;
                if (parent.TryGetValue(x, out p) == false) { parent[x] = x; return x; }
                while (p != x) { x = p; p = parent[x]; }
                return x;
            }
            void join(int a, int b) { a = find(a); b = find(b); if (a != b) parent[Math.Max(a, b)] = Math.Min(a, b); }
            void around_tri(int t, int with)
            {
                Index3i c = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    join(canonical(c[k]), with);
                    foreach (int n in Mesh.VtxVerticesItr(c[k]))
                        join(canonical(n), with);
                }
            }
            foreach (Index2i p in pairs) { int w = canonical(Mesh.GetTriangle(p.a).a); around_tri(p.a, w); around_tri(p.b, w); }
            foreach (int t in bad) around_tri(t, canonical(Mesh.GetTriangle(t).a));
            foreach (ContactEdge e in edges) { int w = canonical(Mesh.GetTriangle(e.Tris[0]).a); foreach (int t in e.Tris) around_tri(t, w); }
            int group(int t) { return find(canonical(Mesh.GetTriangle(t).a)); }
            var order = new List<int>();
            var groups = new Dictionary<int, (List<Index2i> Pairs, List<int> Bad, List<ContactEdge> Edges)>();
            (List<Index2i> Pairs, List<int> Bad, List<ContactEdge> Edges) of(int g)
            {
                (List<Index2i>, List<int>, List<ContactEdge>) x;
                if (groups.TryGetValue(g, out x) == false) {
                    groups[g] = x = (new List<Index2i>(), new List<int>(), new List<ContactEdge>());
                    order.Add(g);
                }
                return x;
            }
            foreach (Index2i p in pairs) of(group(p.a)).Pairs.Add(p);
            foreach (int t in bad) of(group(t)).Bad.Add(t);
            foreach (ContactEdge e in edges) of(group(e.Tris[0])).Edges.Add(e);
            // (crossed contacts alone are first left to the stage of section 9.3)
            if (sampleCrossedContacts == false)
                order.RemoveAll(g => groups[g].Pairs.Count == 0 && groups[g].Bad.Count == 0);
            for (int k = 0; k < order.Count; ++k) {
                var g = groups[order[k]];
                if (walk_group(g.Pairs, g.Bad, g.Edges, k, pairTests + (samplePairTestsEnd - pairTests) / (order.Count - k)))
                    return true;
            }
            return false;
        }
    }
}
