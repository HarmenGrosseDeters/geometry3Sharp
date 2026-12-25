using System;
using System.Collections.Generic;

namespace g3
{
    // the walk of single points: docs/internal/design/SAFE_ROUNDING.md section 9.8
    public partial class MeshRoundingRepair
    {
        /// <summary>defects that the walk removed (MovePointsAtOpenEdges): the points around a group of defects, moved one after the other</summary>
        public int PointWalkRepairs;

        /// <summary>triangles that MovePointsAtOpenEdges took out of open parts: two of their corners were copies of one point, so they were only an edge</summary>
        public int PointTrianglesRemoved;

        // a degenerate triangle with two corners at one exact point is only the edge from that point to its third corner, and no move of whole points can
        // change that. In an open part it goes, if another triangle has that edge (the surface as a set of points stays as it is); in a closed part the
        // passes contract its edge of length 0
        bool remove_point_triangles(List<int> bad)
        {
            bool any = false;
            HashSet<int> open = null;
            foreach (int t in bad) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    int a = tv[k], b = tv[(k + 1) % 3], c = tv[(k + 2) % 3];
                    sample_copies(a, sampleCopies);
                    if (sampleCopies.Contains(b) == false || locked(a, b) || locked(b, c) || locked(c, a))
                        continue;
                    if (open == null)
                        open = triangles_of_open_parts();
                    if (open.Contains(t) == false)
                        break;
                    // another triangle with the edge
                    int[] at = sampleCopies.ToArray();
                    sample_copies(c, sampleCopies);
                    int a1 = -1, c1 = -1;
                    foreach (int u in at)
                        foreach (int w in sampleCopies) {
                            int e = a1 < 0 ? Mesh.FindEdge(u, w) : DMesh3.InvalidID;
                            if (e == DMesh3.InvalidID)
                                continue;
                            Index2i et = Mesh.GetEdgeT(e);
                            if (is_other(et.a, t, at) || is_other(et.b, t, at)) { a1 = u; c1 = w; }
                        }
                    if (a1 < 0)
                        break;
                    take_out(t, k, a1, c1);
                    any = true;
                    break;
                }
            }
            return any;
        }

        // a triangle other than t that has at most one corner in the point
        bool is_other(int x, int t, int[] point)
        {
            if (x == DMesh3.InvalidID || x == t)
                return false;
            Index3i tv = Mesh.GetTriangle(x);
            int at = 0;
            for (int k = 0; k < 3; ++k)
                if (Array.IndexOf(point, tv[k]) >= 0)
                    at++;
            return at == 1;
        }

        // t (corners k and k + 1 at the point of a, k + 2 at that of c) out of the mesh: a ghost on the edge a-c, which stays
        void take_out(int t, int k, int a, int c)
        {
            Index3i tv = Mesh.GetTriangle(t), at = Index3i.Zero;
            at[k] = at[(k + 1) % 3] = a;
            at[(k + 2) % 3] = c;
            var g = new Ghost { at = at, a0 = refAnchor[3 * t], a1 = refAnchor[3 * t + 1], a2 = refAnchor[3 * t + 2], carry = refCarry[t] };
            list_ghost(a, g);
            list_ghost(c, g);
            var before = new Vector3d[3];
            for (int j = 0; j < 3; ++j)
                before[j] = Mesh.GetVertex(tv[j]);
            remove_triangle(t, true);
            for (int j = 0; j < 3; ++j) {
                int v = tv[j];
                if (Mesh.IsVertex(v))
                    continue;
                position_remove(v, before[j]);
                // (its ghosts: at the copy that stays)
                int to = j == (k + 2) % 3 ? c : a;
                List<Ghost> list;
                if (ghostsAt.TryGetValue(v, out list)) {
                    ghostsAt.Remove(v);
                    foreach (Ghost h in list) {
                        h.at = new Index3i(h.at.a == v ? to : h.at.a, h.at.b == v ? to : h.at.b, h.at.c == v ? to : h.at.c);
                        list_ghost(to, h);
                    }
                }
            }
            PointTrianglesRemoved++;
        }

        void list_ghost(int v, Ghost g)
        {
            List<Ghost> list;
            if (ghostsAt.TryGetValue(v, out list) == false)
                ghostsAt[v] = list = new List<Ghost>();
            if (list.Contains(g) == false)
                list.Add(g);
        }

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
            if (sampleCopies.TrueForAll(sample_movable)) {
                b = new List<SampleBall>();
                foreach (int u in sampleCopies)
                    sample_add_balls(u, b);
                if (b.Exists(x => !(x.Radius > 0)))
                    b = null;
            }
            walkBalls[v] = b;
            return b;
        }

        // the corners of the triangles of one of the defects of the state (in a fixed order: the sets are filled in the same order in every run)
        void walk_pick_defect()
        {
            int k = sample_next(walk_count), i = 0;
            walkCorners.Clear();
            void take(int t) { Index3i c = Mesh.GetTriangle(t); walkCorners.Add(c.a); walkCorners.Add(c.b); walkCorners.Add(c.c); }
            if (k < walkCross.Count) {
                foreach (long key in walkCross)
                    if (i++ == k) { take((int)(key >> 32)); take((int)(key & 0xffffffff)); return; }
            } else if ((k -= walkCross.Count) < walkBad.Count) {
                foreach (int t in walkBad)
                    if (i++ == k) { take(t); return; }
            } else {
                k -= walkBad.Count;
                foreach (ContactEdge e in walkEdges)
                    if (i++ == k) { foreach (int t in e.Tris) take(t); return; }
            }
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
            double r = double.MaxValue;
            foreach (SampleBall ball in b)
                r = Math.Min(r, ball.Radius);
            double s = r / (1 << (size / 4)) / (1 << 19) * (1 - 0.125 * (size & 3));
            int x = sample_next(1 << 20), y = sample_next(1 << 20), z = sample_next(1 << 20);
            Vector3d old = sample_pos(v);
            stepPoints.Add(v);
            stepFrom.Add(old);
            stepTo.Add(sample_pull(old + s * new Vector3d(x - (1 << 19), y - (1 << 19), z - (1 << 19)), b));
        }

        // the corners of one triangle of the defect together (with their neighbours), along its normal: a piece of a sheet past the sheet it crosses
        void walk_add_triangle(int i, bool neighbours, int size)
        {
            int a = walkCorners[3 * i], b = walkCorners[3 * i + 1], c = walkCorners[3 * i + 2];
            Vector3d n = (sample_pos(b) - sample_pos(a)).Cross(sample_pos(c) - sample_pos(a));
            double len = n.Length;
            if (!(len > 0))
                return;
            var points = new List<int>() { a, b, c };
            if (neighbours)
                for (int k = 0; k < 3; ++k)
                    foreach (int u in Mesh.VtxVerticesItr(points[k]))
                        points.Add(u);
            double s = maxLength_of(a) / (1 << (size / 4)) * (sample_next(1 << 20) - (1 << 19)) / (1 << 19) / len;
            foreach (int u in points) {
                sample_copies(u, sampleCopies);
                int v = sampleCopies[0];
                List<SampleBall> balls = walk_balls(v);
                if (balls == null || stepPoints.Contains(v))
                    continue;
                Vector3d old = sample_pos(v);
                stepPoints.Add(v);
                stepFrom.Add(old);
                stepTo.Add(sample_pull(old + s * n, balls));
            }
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
                if (restart % 3 != 0 && bestAt.Count > 0) {
                    walk_clear_step();
                    foreach (KeyValuePair<int, Vector3d> a in bestAt) {
                        stepPoints.Add(a.Key); stepFrom.Add(Mesh.GetVertex(a.Key)); stepTo.Add(a.Value);
                    }
                    walk_step(int.MaxValue / 2);
                }
                // (the first step sizes of the walks: the ball of the point over 2^1, 2^6, 2^12, 2^22, then any up to 2^28)
                int size = 4 * (restart % 5 == 0 ? 1 : restart % 5 == 1 ? 6 : restart % 5 == 2 ? 12 : restart % 5 == 3 ? 22 : sample_next(29)), refused = 0;
                if (restart >= 5) {
                    // a kick: all corners of a few defects at once, by any size
                    walk_clear_step();
                    int by = 4 * sample_next(29);
                    for (int k = 0; k < 3; ++k) {
                        walk_pick_defect();
                        foreach (int c in walkCorners.ToArray())
                            walk_add(c, by);
                    }
                    walk_step(4);
                }
                for (int step = 0; step < PointWalkRestart && pairTests < samplePairTestsEnd && walk_count > 0; ++step) {
                    ExactPairTests++;       // (a step that tests no pair counts too)
                    walk_pick_defect();
                    walk_clear_step();
                    int many = sample_next(10);
                    if (many >= 8)
                        walk_add_triangle(sample_next(walkCorners.Count / 3), many == 9, size);
                    else
                        for (int k = many < 6 ? 1 : many - 4; k > 0; --k)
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
                    if (walk_count == 0 && walk_commit())
                        return true;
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
            foreach (int t in walkStar)
                if (sampleTris.Add(t))
                    added.Add(t);
            if (walk_places_free() && walk_try(uphill, cost)) {
                foreach (long k in walkCrossBefore) walkCross.Remove(k);
                foreach (long k in walkCrossAfter) walkCross.Add(k);
                foreach (int t in walkBadBefore) walkBad.Remove(t);
                foreach (int t in walkBadAfter) walkBad.Add(t);
                foreach (ContactEdge e in walkEdgesBefore) walkEdges.Remove(e);
                foreach (ContactEdge e in walkEdgesAfter) walkEdges.Add(e);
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
