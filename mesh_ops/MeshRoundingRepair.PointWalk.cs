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
        readonly List<long> walkCross = new List<long>();
        readonly List<int> walkBad = new List<int>();
        readonly List<ContactEdge> walkEdges = new List<ContactEdge>();
        readonly List<int> walkStar = new List<int>();
        readonly HashSet<int> walkInStar = new HashSet<int>();
        readonly List<long> walkCrossBefore = new List<long>(), walkCrossAfter = new List<long>();
        readonly List<int> walkBadBefore = new List<int>(), walkBadAfter = new List<int>();
        readonly List<ContactEdge> walkEdgesBefore = new List<ContactEdge>(), walkEdgesAfter = new List<ContactEdge>();

        // steps without a commit before the walk starts again from the mesh, and the sizes of a step (the ball of the point over 2^j)
        internal int PointWalkRestart = 400;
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

        // the points of one step, where they were and where they go
        readonly List<int> stepPoints = new List<int>();
        readonly List<Vector3d> stepFrom = new List<Vector3d>(), stepTo = new List<Vector3d>();
        Dictionary<int, List<SampleBall>> walkBalls;
        readonly List<int> walkCorners = new List<int>();

        // the best state so far, to start again from
        readonly Dictionary<int, Vector3d> bestAt = new Dictionary<int, Vector3d>();

        // the balls of the point v (its smallest vertex); null if it may not move
        List<SampleBall> walk_balls(int v)
        {
            List<SampleBall> b;
            if (walkBalls.TryGetValue(v, out b))
                return b;
            sample_copies(v, sampleCopies);
            if (sampleCopies.TrueForAll(sample_movable) && (MovePointsAtOpenEdges || sampleCopies.Exists(Mesh.IsBoundaryVertex) == false)) {
                b = new List<SampleBall>();
                foreach (int u in sampleCopies)
                    sample_add_balls(u, b);
                if (b.Exists(x => !(x.Radius > 0)))
                    b = null;
            }
            walkBalls[v] = b;
            return b;
        }

        // the corners of the triangles of one of the defects of the state
        void walk_pick_defect()
        {
            int k = sample_next(walk_count);
            walkCorners.Clear();
            if (k < walkCross.Count) {
                walk_take((int)(walkCross[k] >> 32));
                walk_take((int)(walkCross[k] & 0xffffffff));
            } else if (k < walkCross.Count + walkBad.Count) {
                walk_take(walkBad[k - walkCross.Count]);
            } else {
                foreach (int t in walkEdges[k - walkCross.Count - walkBad.Count].Tris)
                    walk_take(t);
            }
        }

        void walk_take(int t)
        {
            Index3i c = Mesh.GetTriangle(t);
            walkCorners.Add(c.a); walkCorners.Add(c.b); walkCorners.Add(c.c);
        }

        // a point of the picked defect, or (one time in four) a neighbour of one, by at most the ball of the point over 2^(size / 4), into the step
        void walk_add(int v, int size)
        {
            if (sample_next(4) == 0) {
                int n = sample_next(Mesh.GetVtxEdgeCount(v));
                foreach (int u in Mesh.VtxVerticesItr(v))
                    if (n-- == 0) { v = u; break; }
            }
            sample_copies(v, sampleCopies);
            v = sampleCopies[0];
            List<SampleBall> b = walk_balls(v);
            if (b == null || stepPoints.Contains(v))
                return;
            double s = smallest_ball(b) / (1 << (size / 4)) / (1 << 19) * (1 - 0.125 * (size & 3));
            int x = sample_next(1 << 20), y = sample_next(1 << 20), z = sample_next(1 << 20);
            Vector3d old = sample_pos(v);
            stepPoints.Add(v);
            stepFrom.Add(old);
            stepTo.Add(sample_pull(old + s * new Vector3d(x - (1 << 19), y - (1 << 19), z - (1 << 19)), b));
        }

        void walk_clear_step() { stepPoints.Clear(); stepFrom.Clear(); stepTo.Clear(); }

        bool walk(List<Index2i> pairs, List<int> bad, List<ContactEdge> edges, int seed)
        {
            int start = pairs.Count + bad.Count + edges.Count, best = start;
            walkBalls = new Dictionary<int, List<SampleBall>>();
            bestAt.Clear();
            sampleState = (ulong)seed * 7919 + 1;
            for (int restart = 0; pairTests < samplePairTestsEnd; ++restart) {
                walk_reset(pairs, bad, edges);
                if (restart % 4 != 0 && bestAt.Count > 0) {
                    walk_clear_step();
                    foreach (KeyValuePair<int, Vector3d> a in bestAt) {
                        stepPoints.Add(a.Key); stepFrom.Add(Mesh.GetVertex(a.Key)); stepTo.Add(a.Value);
                    }
                    walk_step(int.MaxValue / 2);
                }
                // (the first step sizes of the walks: the ball of the point over 2^1, 2^6, 2^12, 2^22, then any up to 2^28; in the cure of crossed contacts from the smallest)
                int first = sample_small_first() && restart % 5 < 4 ? 3 - restart % 5 : restart % 5;
                int size = 4 * (first == 0 ? 1 : first == 1 ? 6 : first == 2 ? 12 : first == 3 ? 22 : sample_next(29)), refused = 0;
                if (restart >= 5 && walk_count > 0) {
                    // a kick: all corners of a few defects at once, by any size
                    walk_clear_step();
                    int by = 4 * sample_next(29);
                    for (int k = 0; k < 3; ++k) {
                        walk_pick_defect();
                        foreach (int c in walkCorners.ToArray())
                            walk_add(c, by);
                    }
                    if (walk_step(4) && walk_count == 0 && walk_commit())
                        return true;
                }
                for (int step = 0; step < PointWalkRestart && pairTests < samplePairTestsEnd && walk_count > 0; ++step) {
                    ExactPairTests++;       // (a step that tests no pair counts too)
                    walk_pick_defect();
                    walk_clear_step();
                    int many = sample_next(10);
                    for (int k = many < 7 ? 1 : many < 9 ? 2 : 3; k > 0; --k)
                        walk_add(walkCorners[sample_next(walkCorners.Count)], size);
                    if (stepPoints.Count == 0)
                        continue;
                    if (walk_step(sample_next(PointWalkUphill) == 0 ? 1 : 0) == false) {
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
                    if (walk_count < best) {
                        best = walk_count;
                        bestAt.Clear();
                        foreach (int u in sampleOrder)
                            if (sampleUnit[u] == u)
                                bestAt[u] = sampleAt[u];
                        step = 0;
                    }
                    if (walk_count == 0) {
                        if (walk_commit())
                            return true;
                        // (a state without defects that the last checks refuse: no walk starts from it)
                        bestAt.Clear();
                        best = start;
                    }
                }
            }
            // no walk removed all of them: the state with the fewest, if no kind has grown
            if (best < start) {
                walk_reset(pairs, bad, edges);
                walk_clear_step();
                foreach (KeyValuePair<int, Vector3d> a in bestAt) {
                    stepPoints.Add(a.Key); stepFrom.Add(Mesh.GetVertex(a.Key)); stepTo.Add(a.Value);
                }
                long save = samplePairTestsEnd;
                samplePairTestsEnd = long.MaxValue;
                bool made = walk_step(int.MaxValue / 2) && walk_count < start && walkCross.Count <= pairs.Count && walkBad.Count <= bad.Count && walkEdges.Count <= edges.Count && walk_commit();
                samplePairTestsEnd = save;
                return made;
            }
            return false;
        }

        // the points of the step from stepFrom to stepTo in the state: made if that leaves at most uphill more defects, and with uphill 0 no greater cost at the
        // same number
        bool walk_step(int uphill)
        {
            walkStar.Clear(); walkInStar.Clear();
            var copies = new List<int>();
            var isNew = new List<int>();
            for (int i = 0; i < stepPoints.Count; ++i) {
                sample_copies(stepPoints[i], sampleCopies);
                foreach (int u in sampleCopies) {
                    copies.Add(u);
                    if (sampleAt.ContainsKey(u) == false) isNew.Add(u);
                    foreach (int t in Mesh.VtxTrianglesItr(u))
                        if (walkInStar.Add(t))
                            walkStar.Add(t);
                }
            }
            walkCrossBefore.Clear(); walkBadBefore.Clear();
            foreach (long k in walkCross)
                if (walkInStar.Contains((int)(k >> 32)) || walkInStar.Contains((int)(k & 0xffffffff)))
                    walkCrossBefore.Add(k);
            foreach (int t in walkStar)
                if (walkBad.Contains(t))
                    walkBadBefore.Add(t);
            double cost = walk_cost(walkCrossBefore, walkBadBefore);
            for (int i = 0; i < stepPoints.Count; ++i) {
                sample_copies(stepPoints[i], sampleCopies);
                foreach (int u in sampleCopies) {
                    sampleAt[u] = stepTo[i];
                    if (sampleUnit.ContainsKey(u) == false) { sampleOrder.Add(u); sampleUnit[u] = stepPoints[i]; }
                }
            }
            var added = new List<int>();
            ExactPairTests += walkStar.Count / OpenEdgeTrianglesPerTest;
            foreach (int t in walkStar)
                if (sampleTris.Add(t))
                    added.Add(t);
            if (walk_places_free() && walk_try(uphill, cost)) {
                walkCross.RemoveAll(walkCrossBefore.Contains);
                walkCross.AddRange(walkCrossAfter);
                walkBad.RemoveAll(walkBadBefore.Contains);
                walkBad.AddRange(walkBadAfter);
                walkEdges.RemoveAll(walkEdgesBefore.Contains);
                walkEdges.AddRange(walkEdgesAfter);
                return true;
            }
            for (int i = 0; i < stepPoints.Count; ++i) {
                sample_copies(stepPoints[i], sampleCopies);
                foreach (int u in sampleCopies)
                    sampleAt[u] = stepFrom[i];
            }
            foreach (int u in isNew) { sampleAt.Remove(u); sampleUnit.Remove(u); }
            sampleOrder.RemoveRange(sampleOrder.Count - isNew.Count, isNew.Count);
            foreach (int t in added) sampleTris.Remove(t);
            return false;
        }

        // no point of the step on another one
        bool walk_places_free()
        {
            for (int i = 0; i < stepPoints.Count; ++i) {
                List<int> there;
                Vector3d p = key(stepTo[i]);
                if (atPosition.TryGetValue(p, out there))
                    foreach (int u in there)
                        if (sampleAt.ContainsKey(u) == false)
                            return false;
                foreach (int u in sampleOrder)
                    if (sampleUnit[u] != stepPoints[i] && key(sampleAt[u]) == p)
                        return false;
            }
            return true;
        }

        bool walk_try(int uphill, double cost)
        {
            walkBadAfter.Clear(); walkEdgesBefore.Clear(); walkEdgesAfter.Clear();
            foreach (int t in walkStar) {
                if (pointTriangles.Contains(t))
                    continue;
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
            return most >= 0 && walk_crossings(walkCrossAfter, most)
                && (uphill > 0 || walkCrossAfter.Count < most || walk_cost(walkCrossAfter, walkBadAfter) <= cost);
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
        bool walk_commit()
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
            bad = bad.FindAll(t => pointTriangles.Contains(t) == false);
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
