using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // Stage 1 of docs/design/COPLANAR_REGION_CLIPPING.md (#1630): the regions of the input triangles. Nothing in the arrangement uses them yet.
    internal partial class ExactMeshArrangement
    {
        /// <summary> compute RegionOf in find_intersections (off by default; no effect on any result) </summary>
        internal bool BuildRegions;

        /// <summary>
        /// #1630 (stage 2 of docs/design/COPLANAR_REGION_CLIPPING.md, off by default): the edges of a triangle that are flat edges of its region are not
        /// clipped into the coplanar triangles of the other meshes as constraints (the pair is still clipped, so the coplanar relation is recorded).
        /// The pieces then follow the boundaries of the regions, not every input edge; the output triangulation of coplanar clusters changes (same
        /// surface). Implies the regions. ExactMeshBoolean pairs it with the region rank of its stacks; alone it leaves the stacks to the caller.
        /// </summary>
        internal bool RegionClipping;

        /// <summary>
        /// When true (opt-in from ExactMeshBoolean.PreserveTriangleGroups), edges between two coplanar triangles
        /// of the same mesh that have different TriangleGroup ids are treated as region boundary edges instead of
        /// flat edges, so RegionClipping never merges across group/material seams. Off by default (zero effect).
        /// </summary>
        internal bool PreserveTriangleGroups;

        /// <summary> per triangle id of the first mesh, how often it counts (ExactMeshBoolean.TriangleWeights; null: once) </summary>
        internal int[] TriangleWeights;

        /// <summary> how often input triangle t counts in the winding numbers </summary>
        internal int WeightOf(int t)
        {
            return TriangleWeights == null || triMesh[t] != 0 ? 1 : TriangleWeights[triTid[t]];
        }

        // bit k of flatMask[t]: the edge from corner k to corner k+1 of triangle t is a flat edge (RegionClipping only)
        byte[] flatMask;

        static bool same_corners(InputTriangle t, InputTriangle u)
        {
            for (int k = 0; k < 3; ++k)
                if (u.Corners[k] != t.Corners[0] && u.Corners[k] != t.Corners[1] && u.Corners[k] != t.Corners[2])
                    return false;
            return true;
        }

        // RegionClipping: per region (by its lowest triangle): true while the region is embedded, i.e. no triangle of the mesh in its plane meets another one that is not its
        // neighbour (the pairs that meet are found in the pair loop, which only ever writes false). A region that is not embedded (it overlaps itself or another region of
        // its mesh) is clipped as before and counted per triangle; written by the pair loop, read after it.
        bool[] regionClipped;

        /// <summary> RegionClipping: the key of a triangle's region for the windings of a stack: its region if embedded, else the triangle itself (valid after the pair stage) </summary>
        internal int RegionKey(int t)
        {
            int r = RegionOf[t];
            return regionClipped != null && regionClipped[r] == false ? t : r;
        }

        // RegionClipping: a clip of a flat edge of an embedded region was added to t as a constraint (the pair loop adds every clip, as before). Its crossings with the
        // constraints of t, and its ends where they are on a constraint or on a side of t that is not a flat edge of t's own region, are vertices of t: the same points
        // that every other triangle carrying that constraint segment or that side gets from its pair with the triangle that carries the flat edge (a function of the
        // constraint segment, whatever the number of coplanar layers). Crossings with other ghosts are not needed: neither is a constraint.
        // With covers (UsedCoverFacets) such a pair can have left the point out (covered_point); it is asked the same here
        [MethodImpl(JitHints.Optimize)]
        void ghost_points(InputTriangle t, int ti, Segment g, BoxGrid2 grid, List<Segment> real)
        {
            // (a triangle of a region that is not embedded takes every side as a side to keep points on: its flat neighbours may be culled, and the fallback is the old rule)
            int flat = regionClipped[RegionOf[ti]] ? flatMask[ti] : 0;
            for (int e = 0; e < 2; ++e) {
                int y = e == 0 ? g.P : g.Q;
                for (int k = 0; k < 3; ++k)
                    if ((flat & (1 << k)) == 0 && Orient(t, t.Corners[k], t.Corners[(k + 1) % 3], y) == 0) {
                        add_ghost_point(t, ti, g, y);
                        break;
                    }
            }
            grid.ForEachGhost(t, ti, g, real);
        }

        // the point p of the flat edge g on a line that the triangle x has in t
        void add_ghost_point(InputTriangle t, int x, Segment g, int p)
        {
            if (UsedCoverFacets == false || covered_point(p, x, g.Line >> 2, out _) == false)
                t.Points.Add(p);
        }

        [MethodImpl(JitHints.Optimize)]
        void test_ghost_against_real(InputTriangle t, int ti, Segment g, Segment a)
        {
            if (a.P == g.P || a.P == g.Q || a.Q == g.P || a.Q == g.Q)
                return;
            int o1 = Orient(t, a.P, a.Q, g.P), o2 = Orient(t, a.P, a.Q, g.Q);
            if (o1 * o2 < 0) {
                int o3 = Orient(t, g.P, g.Q, a.P), o4 = Orient(t, g.P, g.Q, a.Q);
                if (o3 * o4 < 0)
                    add_ghost_point(t, a.Line >> 2, g, PlanesPointImplicit(4 * ti, a.Line, g.Line));
            } else {
                if (o1 == 0 && strictly_between_points(a.P, a.Q, g.P))
                    add_ghost_point(t, a.Line >> 2, g, g.P);
                if (o2 == 0 && strictly_between_points(a.P, a.Q, g.Q))
                    add_ghost_point(t, a.Line >> 2, g, g.Q);
            }
        }

        /// <summary>
        /// per input triangle, its region: the lowest triangle index of the set of triangles of one mesh that lie in one exact plane and are joined
        /// through flat edges. A flat edge is an edge of exactly two triangles of the mesh by point id (DMesh3 holds no third triangle on an edge, but unwelded vertices at one position share a point id: an edge that a third triangle reaches is no flat edge, #3166) that traverse it in opposite directions (consistent
        /// orientation; not "opposite normals"), lie in the same exact plane, and have their third corners strictly on opposite sides of it
        /// (exact in-plane Orient of input points, as meets_only_at_shared). A triangle with no flat edge is a region of its own. Null unless
        /// BuildRegions is set, and before the pair stage. Serial, a function of the triangles alone.
        /// </summary>
        internal int[] RegionOf { get; private set; }

        // eligible (RegionClipping, from find_intersections): the triangles that are in a candidate pair; only they can have
        // a coplanar partner, so only they are put into regions (the others are regions of their own, their edges are boundary
        // edges and clipped as before, and no exact planes are computed for triangles far from every other mesh).
        // null: every triangle (BuildRegions alone, the tests).
        void build_regions(bool[] eligible = null)
        {
            var parent = new int[Triangles.Count];
            for (int i = 0; i < parent.Length; ++i) parent[i] = i;
            flatMask = RegionClipping ? new byte[Triangles.Count] : null;
            regionClipped = null;
            for (int mi = 0; mi < Meshes.Count; ++mi) {
                // the (at most) two triangles of each edge, in the order of the mesh's triangles (DMesh3 holds no edge of three, but the corners are point
                // ids: unwelded vertices at one position share an id, so a third triangle can reach an edge; #3166: such an edge is no flat edge, the
                // third triangle's plane has to see the points on it. A flat edge is joined only after the mesh's loop, once it is known to have two)
                var first = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                List<int> joins = null;   // (other, ti, k, oj) of each flat pair found
                Dictionary<long, int> multi = null;
                foreach (int ti in MeshTriangles[mi]) {
                    // (an ineligible triangle is in no candidate pair, so no other mesh puts points on its sides: it need not mark an edge as multi)
                    if (triDegenerate[ti] || (eligible != null && eligible[ti] == false)) continue;
                    for (int k = 0; k < 3; ++k) {
                        int a = triCorners[ti][k], b = triCorners[ti][(k + 1) % 3];
                        long e = EdgeKey(a, b);
                        int other, oj;
                        if (first.TryGetValue(e, out other) == false)
                            first[e] = ti;
                        else if (other < 0)
                            (multi ?? (multi = new Dictionary<long, int>(EdgeKeyComparer.Instance)))[e] = 1;
                        else {
                            first[e] = ~other;   // (a second triangle has come)
                            if (flat_edge(other, ti, a, b, triCorners[ti][(k + 2) % 3], out oj))
                            {
                                List<int> jl = joins ?? (joins = new List<int>());
                                jl.Add(other); jl.Add(ti); jl.Add(k); jl.Add(oj);
                            }
                        }
                    }
                }
                if (joins != null)
                    for (int q = 0; q < joins.Count; q += 4) {
                        int jo = joins[q], jt = joins[q + 1], jk = joins[q + 2], joj = joins[q + 3];
                        if (multi != null && multi.ContainsKey(EdgeKey(triCorners[jt][jk], triCorners[jt][(jk + 1) % 3])))
                            continue;
                        join(parent, jo, jt);
                        if (flatMask != null) {
                            flatMask[jt] |= (byte)(1 << jk);
                            flatMask[jo] |= (byte)(1 << joj);
                        }
                    }
            }
            for (int i = 0; i < parent.Length; ++i) {
                int r = i;
                while (parent[r] != r) r = parent[r];
                parent[i] = r;
            }
            RegionOf = parent;
            if (RegionClipping) {
                regionClipped = new bool[parent.Length];
                for (int i = 0; i < parent.Length; ++i) regionClipped[i] = true;
                // a region with a culled triangle is not embedded for this purpose: its boundary edges on culled triangles are never paired, so a piece of another
                // triangle could cross its real boundary (the early-out of CullOutsideA, the default)
                if (Culled != null)
                    for (int i = 0; i < parent.Length; ++i)
                        if (Culled[i])
                            regionClipped[parent[i]] = false;
            }
        }

        // the edge a->b (opposite corner c) of non-degenerate triangle ti is a flat edge shared with non-degenerate triangle oi;
        // sets oj to the edge index of b->a in oi when flat
        bool flat_edge(int oi, int ti, int a, int b, int c, out int oj)
        {
            Index3i oc = triCorners[oi];
            oj = oc[0] == b ? 0 : oc[1] == b ? 1 : 2;
            int d = oc[(oj + 2) % 3];
            // exact coplanarity of two non-degenerate triangles sharing edge a-b: Orient3d(a, b, c, d) == 0
            // (filtered double on non-coplanar edges, exact adaptive fallback; independent of plane_bucket / round_key / MaxPlaneCandidates
            // and does no BigInteger work in flat_edge on non-coplanar edges)
            if (ExactPredicates.Orient3d(inputCoords[a], inputCoords[b], inputCoords[c], inputCoords[d]) != 0) return false;
            return flat_edge_coplanar(oi, ti, a, b, d);
        }

        // coplanar-already half of flat_edge: checks group preservation and opposite-side orientation for corner d of oi
        bool flat_edge_coplanar(int oi, int ti, int a, int b, int d)
        {
            if (PreserveTriangleGroups) {
                InputTriangle T = Triangles[ti], O = Triangles[oi];
                DMesh3 gm = Meshes[T.Mesh];
                if (gm.HasTriangleGroups && gm.GetTriangleGroup(T.Tid) != gm.GetTriangleGroup(O.Tid))
                    return false;
            }
            // (a region is one crossing of a stack: its triangles count equally often. They need not where a triangle without area on the edge makes up the difference)
            if (TriangleWeights != null && WeightOf(oi) != WeightOf(ti))
                return false;
            // (a, b, c) is a cyclic permutation of T's corners, so Orient(T, a, b, c) == +1; d lies strictly on the opposite side iff Orient == -1
            // (for a flipped neighbour traversing a->b, d == a so Orient(T, a, b, a) == 0 != -1)
            return Orient(Triangles[ti], a, b, d) == -1;
        }

        // union by the lowest index as the root
        static void join(int[] parent, int a, int b)
        {
            while (parent[a] != a) a = parent[a] = parent[parent[a]];
            while (parent[b] != b) b = parent[b] = parent[parent[b]];
            if (a < b) parent[b] = a;
            else if (b < a) parent[a] = b;
        }

        // ---- Stage 5 (4B-1) Commit 2b: Region-Proxy 3D BVH & deduplicated non-coplanar walks ----
        // Spec: docs/design/COPLANAR_REGION_CLIPPING.md section 10 (10.2, 10.4, Commit 2 scope clarification).
        // In Commit 2b, all cross-mesh coplanar pairs stay legacy; proxies and walks replace only non-coplanar
        // proxy pair discovery and same-mesh certified-plane skipping, preserving bit-identical Result,
        // SelfIntersectingPairs, and IntersectingPairs.

        const int LinearProxyMinSize = 4;

        // ---- The choice of the pair path per coplanar plane (B2 lever 1, #2293; docs/design/COPLANAR_REGION_CLIPPING.md
        // "Choosing the pair path") ----
        // A plane of N triangles (of all meshes on it) costs the legacy join about alpha S, S = sum of the degrees of its triangles'
        // corners = sum over its vertices of deg^2, plus gamma kmin for the coplanar pairs of two meshes' overlap (kmin triangles on the
        // smaller side); the proxy path about beta N. With the measured band (alpha 0.08-0.2 us, beta 8-15 us, gamma 20-50 us) a plane is
        // certified iff S + 300 kmin >= K N, K = LinearProxyCostRatio (100). The choice is made before Step 2: only planes that can
        // pass are put up (those holding a triangle whose corner degrees sum to K or more, as the mean cannot reach K without one, and
        // those that two meshes may share, by a bucket of the approximate plane), and their members are found exactly. Steps 2-3 then
        // run on the triangles of the selected planes only; the others take the legacy path, as a plane with small components does
        // (10.2 B1, 10.3: the result does not depend on which planes are put up, as long as each is put up with all its triangles).
        /// <summary> the cost ratio K of the path choice (0: every plane with a large component is put up, the path before the choice) </summary>
        internal int LinearProxyCostRatio = DefaultLinearProxyCostRatio;
        internal const int DefaultLinearProxyCostRatio = 100;
        /// <summary> the weight of the coplanar overlap of two meshes in the choice (gamma / alpha) </summary>
        internal const int LinearProxyOverlapWeight = 300;
        /// <summary> more candidate planes than this: the choice falls back to the path before it (every plane put up) </summary>
        internal const int LinearProxyMaxCandidatePlanes = 256;
        /// <summary> the last Compute(): no plane passed the choice, the proxy path was left before Step 2 </summary>
        internal bool PathChoiceEarlyExit;
        /// <summary> the last Compute(): candidate planes, the planes selected, their triangles; fell back to every plane </summary>
        internal int PathChoiceCandidatePlanes, PathChoiceSelectedPlanes, PathChoiceSelectedTriangles;
        internal bool PathChoiceFallback;
        /// <summary> the last Compute(): the fallback came from the hub triangles (more candidate planes than LinearProxyMaxCandidatePlanes among the planes of hub triangles), not from planes two meshes share (#2230) </summary>
        internal bool PathChoiceFallbackHub;
        /// <summary> for tests: a fallback caused by hub triangles puts up every plane (the behaviour before #2230) instead of taking the legacy pair path </summary>
        [ThreadStatic] internal static bool NoHubFallbackToLegacyOnThisThread;

        // the triangles of the planes that pass the choice (null: no plane passes; all true is not returned: the fallback is signalled by
        // PathChoiceFallback and a null mask). skip[m]: meshes that Step 2 skips (small isolated meshes)
        // (JitHints.Optimize here and on the helpers: the choice runs once per Compute, so with tiered compilation its loops ran as
        // unoptimized code, about 0.2 s per boolean in a fresh process, one boolean per process on the Thingi runs)
        [MethodImpl(JitHints.Optimize)]
        bool[] select_proxy_planes(bool[] skipMesh, List<AxisAlignedBox3d> meshBoxes, out bool fallback)
        {
            fallback = false;
            int nT = Triangles.Count;
            long K = LinearProxyCostRatio;
            int nBlocks = (nT + ChoiceBlock - 1) / ChoiceBlock;
            int nM0 = Meshes.Count;
            bool active(int ti) { return choice_active(ti, skipMesh); }
            var degree = new int[inputCoords.Count];
            for (int ti = 0; ti < nT; ++ti) {
                if (active(ti) == false)
                    continue;
                Index3i c = triCorners[ti];
                degree[c.a]++; degree[c.b]++; degree[c.c]++;
            }
            // candidate planes, by a representative triangle each (pairwise apart by the floating-point plane test)
            // (kept once per plane by the floating-point test of the approximate membership: an exact Orient3d of a triangle on a
            // candidate's plane is an exact zero, which its filter cannot certify, and every hub triangle of a fan after the first is
            // on its plane; two planes taken for one only lose a candidate, the cost)
            var reps = new List<int>();
            var repPlanes = new List<RepPlane>();
            bool add_rep(int ti)
            {
                for (int r = 0; r < reps.Count; ++r)
                    if (near_plane(repPlanes[r], ti))
                        return true;
                if (reps.Count >= LinearProxyMaxCandidatePlanes)
                    return false;
                reps.Add(ti);
                repPlanes.Add(rep_plane(ti));
                return true;
            }
            // (a) hub triangles: a plane whose mean t = deg a + deg b + deg c reaches K holds a triangle with t >= K. Only one with a
            // coplanar edge neighbour in its mesh is taken: the wedges around the apex of a cone are hub triangles on as many planes,
            // each a component of one triangle, which Stage 5 never puts up (a plane whose hub triangles all lack a flat neighbour is
            // missed: legacy for it, the cost only)
            for (int ti = 0; ti < nT; ++ti) {
                if (active(ti) == false)
                    continue;
                Index3i c = triCorners[ti];
                if ((long)degree[c.a] + degree[c.b] + degree[c.c] >= K && has_flat_neighbour(ti) && add_rep(ti) == false) {
                    fallback = true;
                    PathChoiceFallbackHub = true;
                    return null;
                }
            }
            // (b) planes that two meshes may share: a bucket of the approximate plane (from the double corners) with triangles of two
            // meshes. A shared plane that rounds into two buckets is missed: it takes the legacy path, the cost only
            if (Meshes.Count > 1) {
                // (only a triangle whose box meets the box of another mesh: kmin counts the triangles of two meshes in their common
                // box, which lies in both meshes' boxes, so a plane shared there has such a triangle of each mesh)
                var shared = new AxisAlignedBox3d[nM0];
                for (int m = 0; m < nM0; ++m) {
                    shared[m] = AxisAlignedBox3d.Empty;
                    for (int o = 0; o < nM0; ++o) {
                        if (o == m)
                            continue;
                        AxisAlignedBox3d inter = intersect_box(meshBoxes[m], meshBoxes[o]);
                        if (box_nonempty(in inter))
                            shared[m].Contain(inter);
                    }
                }
                // (the keys and their 64-bit hashes in parallel, each from its own triangle; the buckets filled in triangle order. Two
                // keys with one hash share a bucket only if the keys are equal: a collision of different keys misses a shared plane, the
                // cost only)
                var keys = new (double, double, double, double)[nT];
                var keyHash = new long[nT];
                var hasKey = new bool[nT];
                gParallel.ForRange(nBlocks, (b) => choice_keys(b, nT, skipMesh, shared, keys, keyHash, hasKey));
                var bucket = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                for (int ti = 0; ti < nT; ++ti) {
                    if (hasKey[ti] == false)
                        continue;
                    int first;
                    if (bucket.TryGetValue(keyHash[ti], out first) == false)
                        bucket[keyHash[ti]] = ti;
                    else if (first >= 0 && triMesh[first] != triMesh[ti] && same_key(in keys[first], in keys[ti])) {
                        if (add_rep(first) == false || add_rep(ti) == false) {
                            fallback = true;
                            return null;
                        }
                        bucket[keyHash[ti]] = -1 - ti;      // (shared: put up once)
                    }
                }
            }
            PathChoiceCandidatePlanes = reps.Count;
            if (reps.Count == 0)
                return null;
            // the members of each candidate plane, approximately, for the decision: an active triangle whose corners are within a
            // relative tolerance of the representative's plane (near_plane; the counts n, S and kmin only decide the path, so a
            // triangle counted wrongly costs time). The exact members are found below for the planes that pass only: an exact
            // Orient3d of a member is an exact zero, which its filter cannot certify, about 1 us each on the large flat faces of CAD
            // meshes, where no plane passes
            int P = reps.Count;
            RepPlane[] repPlane = repPlanes.ToArray();
            var planeOf = new int[nT];
            gParallel.ForRange(nBlocks, (b) => choice_members(b, nT, skipMesh, repPlane, planeOf));
            var n = new long[P];
            var S = new long[P];
            int nM = Meshes.Count;
            // the members of each plane by mesh (in triangle order), with each mesh's box on the plane
            var members = new List<int>[P];
            for (int ti = 0; ti < nT; ++ti) {
                int r = planeOf[ti];
                if (r < 0)
                    continue;
                Index3i c = triCorners[ti];
                n[r]++;
                S[r] += (long)degree[c.a] + degree[c.b] + degree[c.c];
                (members[r] ?? (members[r] = new List<int>())).Add(ti);
            }
            // kmin: for each pair of meshes on the plane, the triangles of each in their common box; the smaller count, the largest pair.
            // The cost is (meshes on the plane - 1) times its members, not meshes^2 times all triangles
            var kmin = new long[P];
            var meshSlot = new int[nM];
            for (int r = 0; r < P; ++r) {
                List<int> mem = members[r];
                if (mem == null)
                    continue;
                var onMesh = new List<int>();
                var byMesh = new List<List<int>>();
                var boxes = new List<AxisAlignedBox3d>();
                for (int i = 0; i < mem.Count; ++i) {
                    int m = triMesh[mem[i]];
                    int slot = meshSlot[m] - 1;
                    if (slot < 0 || slot >= onMesh.Count || onMesh[slot] != m) {
                        onMesh.Add(m);
                        byMesh.Add(new List<int>());
                        boxes.Add(AxisAlignedBox3d.Empty);
                        slot = onMesh.Count - 1;
                        meshSlot[m] = slot + 1;
                    }
                    byMesh[slot].Add(mem[i]);
                    AxisAlignedBox3d bb = boxes[slot];
                    bb.Contain(triangle_box(Triangles[mem[i]]));
                    boxes[slot] = bb;
                }
                for (int a = 0; a < onMesh.Count; ++a)
                    for (int b = a + 1; b < onMesh.Count; ++b) {
                        AxisAlignedBox3d inter = intersect_box(boxes[a], boxes[b]);
                        if (box_nonempty(in inter) == false)
                            continue;
                        long ka = count_in_box(byMesh[a], in inter), kb = count_in_box(byMesh[b], in inter);
                        long k = ka < kb ? ka : kb;
                        if (k > kmin[r]) kmin[r] = k;
                    }
            }
            var pass = new bool[P];
            bool any = false;
            for (int r = 0; r < P; ++r) {
                pass[r] = S[r] + LinearProxyOverlapWeight * kmin[r] >= K * n[r];
                if (pass[r]) {
                    any = true;
                    PathChoiceSelectedPlanes++;
                }
            }
            if (any == false)
                return null;
            // the exact members of the planes that pass: every active triangle whose corners are on one of them (an unoriented plane:
            // the same set as the triangles whose NormalizedPlaneKey is the plane's, which Step 3 groups by), whatever the approximate
            // test said
            var passing = new List<int>();
            for (int r = 0; r < P; ++r)
                if (pass[r])
                    passing.Add(reps[r]);
            var selected = new bool[nT];
            gParallel.ForRange(nBlocks, (b) => choice_exact_members(b, nT, skipMesh, passing, selected));
            for (int ti = 0; ti < nT; ++ti)
                if (selected[ti])
                    PathChoiceSelectedTriangles++;
            return selected;
        }

        // whether triangle ti's corners are within 2^-40 |e1| |e2| |q - p0| of a representative's plane (p0, n = e1 x e2, s = |e1| |e2|):
        // scale-invariant while the products of three lengths stay in the normal range (lengths of about 1e-100 to 1e100; outside,
        // underflow or overflow decides, the cost only), deterministic; it only counts triangles for the path decision
        struct RepPlane { public Vector3d P0, N; public double S; }

        const int ChoiceBlock = 4096;

        RepPlane rep_plane(int ti)
        {
            InputTriangle rt = Triangles[ti];
            Vector3d r0 = input_vertex(rt, 0), e1 = input_vertex(rt, 1) - r0, e2 = input_vertex(rt, 2) - r0;
            return new RepPlane { P0 = r0, N = e1.Cross(e2), S = e1.Length * e2.Length };
        }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        bool choice_active(int ti, bool[] skipMesh)
        {
            return triDegenerate[ti] == false && Culled[ti] == false && skipMesh[triMesh[ti]] == false;
        }

        // the parallel loops of select_proxy_planes, one block of triangles each; every iteration writes only its triangle's slots
        // (only triangles with a flat neighbour get a key: a triangle without one is a component of one triangle, never put up)
        [MethodImpl(JitHints.Optimize)]
        void choice_keys(int b, int nT, bool[] skipMesh, AxisAlignedBox3d[] shared, (double, double, double, double)[] keys, long[] keyHash, bool[] hasKey)
        {
            int end = Math.Min(nT, (b + 1) * ChoiceBlock);
            for (int ti = b * ChoiceBlock; ti < end; ++ti) {
                if (choice_active(ti, skipMesh) == false)
                    continue;
                AxisAlignedBox3d tb = triangle_box(Triangles[ti]);
                if (boxes_overlap_3d(in tb, in shared[triMesh[ti]]) == false)
                    continue;
                if (has_flat_neighbour(ti) && approx_plane_key(ti, out keys[ti])) {
                    hasKey[ti] = true;
                    keyHash[ti] = plane_key_hash(in keys[ti]);
                }
            }
        }

        [MethodImpl(JitHints.Optimize)]
        void choice_members(int b, int nT, bool[] skipMesh, RepPlane[] repPlane, int[] planeOf)
        {
            int end = Math.Min(nT, (b + 1) * ChoiceBlock);
            for (int ti = b * ChoiceBlock; ti < end; ++ti) {
                planeOf[ti] = -1;
                if (choice_active(ti, skipMesh) == false)
                    continue;
                for (int r = 0; r < repPlane.Length; ++r)
                    if (near_plane(in repPlane[r], ti)) {
                        planeOf[ti] = r;
                        break;
                    }
            }
        }

        [MethodImpl(JitHints.Optimize)]
        void choice_exact_members(int b, int nT, bool[] skipMesh, List<int> passing, bool[] selected)
        {
            int end = Math.Min(nT, (b + 1) * ChoiceBlock);
            for (int ti = b * ChoiceBlock; ti < end; ++ti) {
                if (choice_active(ti, skipMesh) == false)
                    continue;
                for (int k = 0; k < passing.Count; ++k)
                    if (coplanar_with_ref(passing[k], ti)) {
                        selected[ti] = true;
                        break;
                    }
            }
        }

        [MethodImpl(JitHints.Optimize)]
        bool near_plane(in RepPlane pl, int ti)
        {
            InputTriangle t = Triangles[ti];
            for (int k = 0; k < 3; ++k) {
                Vector3d q = input_vertex(t, k) - pl.P0;
                if (!(Math.Abs(pl.N.Dot(q)) <= FlatNeighbourTolerance * pl.S * q.Length))
                    return false;
            }
            return true;
        }

        // a bucket of the plane of triangle ti from its double corners: the normal and offset divided by the largest normal component,
        // rounded as plane_bucket rounds (round_key; a key only, two equal planes may round apart; false where the triangle is
        // degenerate in doubles)
        [MethodImpl(JitHints.Optimize)]
        bool approx_plane_key(int ti, out (double, double, double, double) key)
        {
            Index3i c = triCorners[ti];
            Vector3d a = inputCoords[c.a], b = inputCoords[c.b], d = inputCoords[c.c];
            Vector3d nrm = (b - a).Cross(d - a);
            double m = Math.Abs(nrm.x) >= Math.Abs(nrm.y) && Math.Abs(nrm.x) >= Math.Abs(nrm.z) ? nrm.x : Math.Abs(nrm.y) >= Math.Abs(nrm.z) ? nrm.y : nrm.z;
            key = default((double, double, double, double));
            if (!(m != 0) || double.IsInfinity(m))
                return false;
            double nx = nrm.x / m, ny = nrm.y / m, nz = nrm.z / m, off = -(nx * a.x + ny * a.y + nz * a.z);
            key = (round_key(nx), round_key(ny), round_key(nz), round_key(off));
            return double.IsNaN(key.Item4) == false && double.IsInfinity(key.Item4) == false;
        }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static long plane_key_hash(in (double, double, double, double) k)
        {
            ulong h = 0x9E3779B97F4A7C15UL;
            h = mix_key(h, k.Item1); h = mix_key(h, k.Item2); h = mix_key(h, k.Item3); h = mix_key(h, k.Item4);
            return unchecked((long)h);
        }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static bool same_key(in (double, double, double, double) a, in (double, double, double, double) b)
        {
            return a.Item1 == b.Item1 && a.Item2 == b.Item2 && a.Item3 == b.Item3 && a.Item4 == b.Item4;
        }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static ulong mix_key(ulong h, double d)
        {
            h ^= unchecked((ulong)BitConverter.DoubleToInt64Bits(d));
            h = unchecked(h * 0xBF58476D1CE4E5B9UL);
            return h ^ (h >> 31);
        }

        // an edge neighbour of triangle ti in its mesh (DMesh3 topology) whose far corner is on ti's plane, by a floating-point test
        // relative to the sizes (|det| <= 2^-40 |e1| |e2| |q - p0|; scale-invariant while the products of three lengths stay in the
        // normal range, lengths of about 1e-100 to 1e100, so the 2^k frames decide alike there; outside, underflow or overflow decides,
        // the cost only). It only chooses
        // candidates: a flat neighbour missed or a near-flat one taken costs time, the membership is exact. (An exact Orient3d here
        // was the cost: on the flat faces of CAD meshes most neighbours are coplanar, its filter cannot certify a zero, and every
        // such test took the exact stage, about 1 us per triangle on Thingi)
        [MethodImpl(JitHints.Optimize)]
        bool has_flat_neighbour(int ti)
        {
            DMesh3 mesh = Meshes[triMesh[ti]];
            int tid = triTid[ti];
            Index3i tv = mesh.GetTriangle(tid);
            Index3i nb = mesh.GetTriNeighbourTris(tid);
            Vector3d p0 = mesh.GetVertex(tv.a), p1 = mesh.GetVertex(tv.b), p2 = mesh.GetVertex(tv.c);
            Vector3d e1 = p1 - p0, e2 = p2 - p0;
            Vector3d n = e1.Cross(e2);
            double s12 = e1.Length * e2.Length;
            for (int j = 0; j < 3; ++j) {
                int nt = nb[j];
                if (nt < 0)
                    continue;
                Index3i nv = mesh.GetTriangle(nt);
                for (int k = 0; k < 3; ++k) {
                    int v = nv[k];
                    if (v == tv.a || v == tv.b || v == tv.c)
                        continue;
                    Vector3d q = mesh.GetVertex(v) - p0;
                    double det = n.Dot(q);
                    if (Math.Abs(det) <= FlatNeighbourTolerance * s12 * q.Length)
                        return true;
                }
            }
            return false;
        }
        /// <summary> the relative tolerance of the floating-point flat tests of the path choice (2^-40; tests may set any value: it chooses
        /// candidates and counts, never the result) </summary>
        internal double FlatNeighbourTolerance = DefaultFlatNeighbourTolerance;
        internal const double DefaultFlatNeighbourTolerance = 9.094947017729282e-13;    // 2^-40

        [MethodImpl(JitHints.Optimize)]
        long count_in_box(List<int> tris, in AxisAlignedBox3d box)
        {
            long k = 0;
            for (int i = 0; i < tris.Count; ++i) {
                AxisAlignedBox3d tb = triangle_box(Triangles[tris[i]]);
                if (boxes_overlap_3d(in tb, in box))
                    k++;
            }
            return k;
        }

        readonly struct NormalizedPlaneKey : IEquatable<NormalizedPlaneKey>
        {
            public readonly BigInteger A, B, C, D;

            public NormalizedPlaneKey(BigInteger a, BigInteger b, BigInteger c, BigInteger d)
            {
                A = a; B = b; C = c; D = d;
            }

            public static NormalizedPlaneKey FromPlane(Plane p)
            {
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(p.A), BigInteger.Abs(p.B));
                g = BigInteger.GreatestCommonDivisor(g, BigInteger.Abs(p.C));
                g = BigInteger.GreatestCommonDivisor(g, BigInteger.Abs(p.D));
                BigInteger a = p.A, b = p.B, c = p.C, d = p.D;
                if (g.IsZero == false && g.IsOne == false) {
                    a /= g; b /= g; c /= g; d /= g;
                }
                int s = a.IsZero == false ? a.CompareTo(BigInteger.Zero)
                    : (b.IsZero == false ? b.CompareTo(BigInteger.Zero) : c.CompareTo(BigInteger.Zero));
                if (s < 0) {
                    a = -a; b = -b; c = -c; d = -d;
                }
                return new NormalizedPlaneKey(a, b, c, d);
            }

            public bool Equals(NormalizedPlaneKey o) { return A == o.A && B == o.B && C == o.C && D == o.D; }
            public override bool Equals(object obj) { return obj is NormalizedPlaneKey o && Equals(o); }
            public override int GetHashCode()
            {
                ulong h = (ulong)(int)(A & int.MaxValue);
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(int)(B & int.MaxValue);
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(int)(C & int.MaxValue);
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(int)(D & int.MaxValue);
                h ^= h >> 33;
                return (int)h ^ (int)(h >> 32);
            }
        }

        readonly struct TriPlaneKey : IEquatable<TriPlaneKey>
        {
            public readonly int Tri;
            public readonly int Mesh;
            public readonly int Plane;

            public TriPlaneKey(int tri, int mesh, int plane) { Tri = tri; Mesh = mesh; Plane = plane; }
            public bool Equals(TriPlaneKey o) { return Tri == o.Tri && Mesh == o.Mesh && Plane == o.Plane; }
            public override bool Equals(object obj) { return obj is TriPlaneKey o && Equals(o); }
            public override int GetHashCode()
            {
                ulong h = (ulong)(uint)Tri;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)Mesh;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)Plane;
                h ^= h >> 33;
                return (int)h ^ (int)(h >> 32);
            }
        }

        readonly struct PlanePlaneKey : IEquatable<PlanePlaneKey>
        {
            public readonly int MeshA, PlaneA, MeshB, PlaneB;

            public PlanePlaneKey(int ma, int pa, int mb, int pb)
            {
                MeshA = ma; PlaneA = pa; MeshB = mb; PlaneB = pb;
            }
            public bool Equals(PlanePlaneKey o) { return MeshA == o.MeshA && PlaneA == o.PlaneA && MeshB == o.MeshB && PlaneB == o.PlaneB; }
            public override bool Equals(object obj) { return obj is PlanePlaneKey o && Equals(o); }
            public override int GetHashCode()
            {
                ulong h = (ulong)(uint)MeshA;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)PlaneA;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)MeshB;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)PlaneB;
                h ^= h >> 33;
                return (int)h ^ (int)(h >> 32);
            }
        }

        sealed class ProxyComponent
        {
            public int Mesh;
            public int PlaneIdx;
            public int Root;
            public int PlaneMeshTriCount;
            public List<int> Triangles;
            public AxisAlignedBox3d Box;
        }

        struct PlanePlaneTask
        {
            public PlanePlaneKey Key;
            public AxisAlignedBox3d QueryBox;
        }

        struct LineSweepEvent
        {
            public int PointId;
            public byte Kind; // 0=StartA, 1=StartB, 2=PointA, 3=PointB, 4=EndA, 5=EndB
            public int Index; // triangle index for Start/End; corner-only count for PointA/PointB
        }

        static double linear_min_d(double a, double b) { return a < b ? a : b; }
        static double linear_max_d(double a, double b) { return a > b ? a : b; }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static AxisAlignedBox3d intersect_box(in AxisAlignedBox3d a, in AxisAlignedBox3d b)
        {
            return new AxisAlignedBox3d(
                new Vector3d(linear_max_d(a.Min.x, b.Min.x), linear_max_d(a.Min.y, b.Min.y), linear_max_d(a.Min.z, b.Min.z)),
                new Vector3d(linear_min_d(a.Max.x, b.Max.x), linear_min_d(a.Max.y, b.Max.y), linear_min_d(a.Max.z, b.Max.z)));
        }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static bool box_nonempty(in AxisAlignedBox3d b)
        {
            return b.Min.x <= b.Max.x && b.Min.y <= b.Max.y && b.Min.z <= b.Max.z;
        }

        bool coplanar_with_ref(int refTi, int ti)
        {
            InputTriangle r = Triangles[refTi], t = Triangles[ti];
            Vector3d r0 = input_vertex(r, 0), r1 = input_vertex(r, 1), r2 = input_vertex(r, 2);
            return ExactPredicates.Orient3d(r0, r1, r2, input_vertex(t, 0)) == 0
                && ExactPredicates.Orient3d(r0, r1, r2, input_vertex(t, 1)) == 0
                && ExactPredicates.Orient3d(r0, r1, r2, input_vertex(t, 2)) == 0;
        }

        // Exact clip of line L = Pi_A ∩ Pi_B (direction d = N_A x N_B != 0) to closed 3D AABB box in grid coordinates.
        // Returns false iff L ∩ box is empty; otherwise sets idA, idB to exact point IDs of the closed segment L ∩ box.
        bool clip_line_to_box(in Plane pA, in Plane pB, in Direction d, in AxisAlignedBox3d box, out int idA, out int idB)
        {
            idA = -1;
            idB = -1;
            BigInteger dx = d.X, dy = d.Y, dz = d.Z;
            BigInteger adx = BigInteger.Abs(dx), ady = BigInteger.Abs(dy), adz = BigInteger.Abs(dz);
            BigInteger p0x, p0y, p0z, p0w;
            if (adz.CompareTo(adx) >= 0 && adz.CompareTo(ady) >= 0) {
                // dz != 0: z = 0, A1*x + B1*y = D1, A2*x + B2*y = D2
                p0x = pA.D * pB.B - pA.B * pB.D;
                p0y = pA.A * pB.D - pA.D * pB.A;
                p0z = BigInteger.Zero;
                p0w = dz;
            } else if (adx.CompareTo(ady) >= 0) {
                // dx != 0: x = 0, B1*y + C1*z = D1, B2*y + C2*z = D2
                p0x = BigInteger.Zero;
                p0y = pA.D * pB.C - pA.C * pB.D;
                p0z = pA.B * pB.D - pA.D * pB.B;
                p0w = dx;
            } else {
                // dy != 0: y = 0, C1*z + A1*x = D1, C2*z + A2*x = D2
                p0x = pA.C * pB.D - pA.D * pB.C;
                p0y = BigInteger.Zero;
                p0z = pA.D * pB.A - pA.A * pB.D;
                p0w = dy;
            }
            if (p0w.CompareTo(BigInteger.Zero) < 0) {
                p0x = -p0x; p0y = -p0y; p0z = -p0z; p0w = -p0w;
            }

            bool hasLo = false, hasHi = false;
            BigInteger loNum = BigInteger.Zero, loDen = BigInteger.One;
            BigInteger hiNum = BigInteger.Zero, hiDen = BigInteger.One;

            for (int k = 0; k < 3; ++k) {
                BigInteger minG = GridValue(box.Min[k], k) * p0w;
                BigInteger maxG = GridValue(box.Max[k], k) * p0w;
                BigInteger pk = k == 0 ? p0x : (k == 1 ? p0y : p0z);
                BigInteger dk = k == 0 ? dx : (k == 1 ? dy : dz);
                if (dk.IsZero) {
                    if (pk.CompareTo(minG) < 0 || pk.CompareTo(maxG) > 0)
                        return false;
                    continue;
                }
                BigInteger den = dk * p0w;
                BigInteger nLo = minG - pk;
                BigInteger nHi = maxG - pk;
                if (den.CompareTo(BigInteger.Zero) < 0) {
                    den = -den;
                    BigInteger tmp = nLo;
                    nLo = -nHi;
                    nHi = -tmp;
                }
                if (hasLo == false || (nLo * loDen).CompareTo(loNum * den) > 0) {
                    loNum = nLo; loDen = den; hasLo = true;
                }
                if (hasHi == false || (nHi * hiDen).CompareTo(hiNum * den) < 0) {
                    hiNum = nHi; hiDen = den; hasHi = true;
                }
            }

            if (hasLo == false || hasHi == false || (loNum * hiDen).CompareTo(hiNum * loDen) > 0)
                return false;

            ExactPoint3 sA = ExactPoint3.Create(
                p0x * loDen + dx * p0w * loNum,
                p0y * loDen + dy * p0w * loNum,
                p0z * loDen + dz * p0w * loNum,
                p0w * loDen);
            ExactPoint3 sB = ExactPoint3.Create(
                p0x * hiDen + dx * p0w * hiNum,
                p0y * hiDen + dy * p0w * hiNum,
                p0z * hiDen + dz * p0w * hiNum,
                p0w * hiDen);
            idA = AddPoint(sA);
            idB = AddPoint(sB);
            return true;
        }

        int cmp_line_event(in Direction d, in LineSweepEvent a, in LineSweepEvent b)
        {
            int c = compare_along(in d, a.PointId, b.PointId);
            if (c != 0) return c;
            if (a.Kind != b.Kind) return a.Kind < b.Kind ? -1 : 1;
            return a.Index.CompareTo(b.Index);
        }

        void merge_sort_line_events(LineSweepEvent[] evs, LineSweepEvent[] buf, int lo, int hi, in Direction d)
        {
            if (hi - lo <= 1)
                return;
            int mid = lo + ((hi - lo) >> 1);
            merge_sort_line_events(evs, buf, lo, mid, in d);
            merge_sort_line_events(evs, buf, mid, hi, in d);
            int i = lo, j = mid, k = lo;
            while (i < mid && j < hi) {
                if (cmp_line_event(in d, in evs[i], in evs[j]) <= 0)
                    buf[k++] = evs[i++];
                else
                    buf[k++] = evs[j++];
            }
            while (i < mid) buf[k++] = evs[i++];
            while (j < hi) buf[k++] = evs[j++];
            for (int p = lo; p < hi; ++p) evs[p] = buf[p];
        }

        static bool has_corner(InputTriangle t, int pointId)
        {
            Index3i c = t.Corners;
            return c.a == pointId || c.b == pointId || c.c == pointId;
        }

        // (#2492) where the triangle W can meet the plane of the triangle R (not coplanar with W): 0 nowhere (its corners all
        // strictly on one side), 1 only in the hull of its corners in the plane (the others strictly on one side), with box the box
        // of those corners; 2 elsewhere too (W crosses the plane: box is not set). Exact (Orient3d on the input points)
        [MethodImpl(JitHints.Optimize)]
        int plane_contact_box(InputTriangle W, InputTriangle R, out AxisAlignedBox3d box)
        {
            Vector3d r0 = input_vertex(R, 0), r1 = input_vertex(R, 1), r2 = input_vertex(R, 2);
            box = AxisAlignedBox3d.Empty;
            int side = 0;
            bool any = false;
            for (int k = 0; k < 3; ++k) {
                Vector3d w = input_vertex(W, k);
                int o = ExactPredicates.Orient3d(r0, r1, r2, w);
                if (o == 0) {
                    if (any == false) {
                        box = new AxisAlignedBox3d(w);
                        any = true;
                    } else
                        box.Contain(w);
                } else if (side == 0)
                    side = o;
                else if (o != side)
                    return 2;
            }
            return any ? 1 : 0;
        }

        bool any_in_proxy_needed(int ma, int proxyId, int wi, in AxisAlignedBox3d boxW, bool sameMesh,
            TriangleBoxTree treeA, int[] proxyOfTri, List<int> hits)
        {
            InputTriangle W = Triangles[wi];
            List<int> trisA = MeshTriangles[ma];
            hits.Clear();
            treeA.Query(boxW, hits);
            ProxyNeededHits += hits.Count;
            for (int i = 0; i < hits.Count; ++i) {
                int ti = trisA[hits[i]];
                if (proxyOfTri[ti] != proxyId)
                    continue;
                InputTriangle T = Triangles[ti];
                if (sameMesh ? (touch_only(T, W) == false) : (separated(T, W) == false))
                    return true;
            }
            return false;
        }

        [MethodImpl(JitHints.Optimize)]
        List<int> scan_edge_chunk(DMesh3 mesh, int[] vp, int triBase, int[] tidToTri, int start, int end, bool[] selected)
        {
            List<int> hits = null;
            int va = 0, vb = 0, et0 = 0, et1 = 0;
            for (int eid = start; eid < end; ++eid) {
                if (mesh.IsEdge(eid) == false)
                    continue;
                mesh.GetEdge(eid, ref va, ref vb, ref et0, ref et1);
                if (et1 == DMesh3.InvalidID)
                    continue;
                int t0, t1;
                if (tidToTri != null) {
                    t0 = tidToTri[et0];
                    t1 = tidToTri[et1];
                    if (t0 < 0 || t1 < 0)
                        continue;
                } else {
                    t0 = triBase + et0;
                    t1 = triBase + et1;
                    if (triDegenerate[t0] || triDegenerate[t1] || Culled[t0] || Culled[t1])
                        continue;
                }
                // (the path choice: an edge between two triangles of the selected planes only; an edge with a triangle of another plane
                // is not flat)
                if (selected != null && (selected[t0] == false || selected[t1] == false))
                    continue;
                Index3i c0 = triCorners[t0];
                Index3i c1 = triCorners[t1];
                int pa = vp[va], pb = vp[vb];
                int pc = c0.a ^ c0.b ^ c0.c ^ pa ^ pb;
                int pd = c1.a ^ c1.b ^ c1.c ^ pa ^ pb;
                if (ExactPredicates.Orient3d(inputCoords[pa], inputCoords[pb], inputCoords[pc], inputCoords[pd]) != 0)
                    continue;
                if (hits == null)
                    hits = new List<int>();
                hits.Add(eid);
            }
            return hits;
        }

        void scan_mesh_flat_edges_manifold(int mi, int triBase, int[] tidToTri, ref int[] compParent, bool[] selected)
        {
            DMesh3 mesh = Meshes[mi];
            int[] vp = VertexPoints[mi];
            int nT = Triangles.Count;
            int maxEid = mesh.MaxEdgeID;
            const int ChunkSize = 4096;
            int nChunks = (maxEid + ChunkSize - 1) / ChunkSize;
            List<int>[] chunkHits = null;
            List<int> singleHits = null;
            if (nChunks <= 1) {
                if (maxEid > 0)
                    singleHits = scan_edge_chunk(mesh, vp, triBase, tidToTri, 0, maxEid, selected);
            } else {
                chunkHits = new List<int>[nChunks];
                gParallel.ForRange(nChunks, (c) => {
                    int start = c * ChunkSize;
                    int end = start + ChunkSize;
                    if (end > maxEid) end = maxEid;
                    chunkHits[c] = scan_edge_chunk(mesh, vp, triBase, tidToTri, start, end, selected);
                });
            }
            int sva = 0, svb = 0, set0 = 0, set1 = 0;
            int hitLists = nChunks <= 1 ? 1 : nChunks;
            for (int c = 0; c < hitLists; ++c) {
                List<int> hits = nChunks <= 1 ? singleHits : chunkHits[c];
                if (hits == null)
                    continue;
                for (int i = 0; i < hits.Count; ++i) {
                    mesh.GetEdge(hits[i], ref sva, ref svb, ref set0, ref set1);
                    int t0 = tidToTri != null ? tidToTri[set0] : triBase + set0;
                    int t1 = tidToTri != null ? tidToTri[set1] : triBase + set1;
                    int pa = vp[sva], pb = vp[svb];
                    Index3i c1 = triCorners[t1];
                    bool forward = (c1.a == pa && c1.b == pb) || (c1.b == pa && c1.c == pb) || (c1.c == pa && c1.a == pb);
                    int ea = forward ? pa : pb;
                    int eb = forward ? pb : pa;
                    Index3i c0 = triCorners[t0];
                    int oj = c0[0] == eb ? 0 : c0[1] == eb ? 1 : 2;
                    int d = c0[(oj + 2) % 3];
                    if (flat_edge_coplanar(t0, t1, ea, eb, d)) {
                        if (compParent == null) {
                            compParent = new int[nT];
                            for (int j = 0; j < nT; ++j) compParent[j] = j;
                        }
                        join(compParent, t0, t1);
                    }
                }
            }
        }

        sealed class PlaneMeshEntry
        {
            public int Mesh;
            public List<int> Tris;
            public bool Embedded;
            public bool NeedsIndex;
            public CoplanarEmbeddingResult Embedding;
            public CoplanarRegionIndex Index;
            public AxisAlignedBox3d Box;
        }

        static PlaneMeshEntry find_plane_mesh(List<PlaneMeshEntry> entries, int mesh)
        {
            int lo = 0, hi = entries.Count - 1;
            while (lo <= hi) {
                int mid = lo + ((hi - lo) >> 1);
                int cm = entries[mid].Mesh;
                if (cm == mesh) return entries[mid];
                if (cm < mesh) lo = mid + 1;
                else hi = mid - 1;
            }
            return null;
        }

        readonly struct CertEntryJob
        {
            public readonly int Plane;
            public readonly PlaneMeshEntry Entry;
            public readonly bool SingleOnPlane;

            public CertEntryJob(int plane, PlaneMeshEntry entry, bool singleOnPlane)
            {
                Plane = plane;
                Entry = entry;
                SingleOnPlane = singleOnPlane;
            }
        }

        struct CertEntryResult
        {
            public bool Embedded;
            public bool Isolated;
            public CoplanarEmbeddingResult Embedding;
            public CoplanarRegionIndex Index;
        }

        sealed class WalkChunkResult
        {
            public List<long> Pairs;
            public List<Index2i> Cuts;
            public List<Index2i> ExtraPts;
            public List<Index2i> ExtraCrossTouches;
            public List<Index2i> ExtraPointTouches;
            public int Self;
            public int ExtraInter;
        }

        sealed class PlanePlaneWorkerScratch
        {
            public readonly CoplanarWalkScratch WalkA = new CoplanarWalkScratch();
            public readonly CoplanarWalkScratch WalkB = new CoplanarWalkScratch();
            public readonly List<int> ActiveA = new List<int>(8);
            public readonly List<int> ActiveB = new List<int>(8);
            public readonly List<LineSweepEvent> EvList = new List<LineSweepEvent>(32);
            public LineSweepEvent[] EvArr;
            public LineSweepEvent[] EvBuf;
        }

        const int SmallIsolatedMeshMaxTris = 16;
        const int SmallFaceCertSkip = 24;
        const int LargeNonFanMinTris = 64;

        int stage5ParallelDispatches;
        internal int Stage5ParallelDispatches { get { return UsedLinearCoplanarPairs ? stage5ParallelDispatches : 0; } }
        /// <summary>
        /// Maximum product of plane-mesh triangle counts for non-coplanar Proxy-vs-Proxy pairs to expand directly
        /// into leaf pairs via handle_pair instead of scheduling a WalkSegmentInto plane-plane walk (0 disables expansion).
        /// </summary>
        internal int SmallProxyPairExpand = 512;
        int smallProxyPairsExpanded;
        internal int SmallProxyPairsExpanded { get { return UsedLinearCoplanarPairs ? smallProxyPairsExpanded : 0; } }
        int stage5EntriesCertified;
        /// <summary>
        /// Number of (mesh, plane) entries submitted to Theorem E1 certification in Step 4a.
        /// Intentionally stays set after a <c>return false</c> legacy fallback (cleared only on the next
        /// <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5EntriesCertified { get { return stage5EntriesCertified; } }
        int stage5IndicesBuilt;
        /// <summary>
        /// Number of certified entries for which Step 4b lazily built a <see cref="CoplanarRegionIndex"/>.
        /// Intentionally stays set after a <c>return false</c> legacy fallback (cleared only on the next
        /// <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5IndicesBuilt { get { return stage5IndicesBuilt; } }
        int stage5MeshesSkippedIsolated;
        /// <summary>
        /// Number of small isolated meshes skipped in Step 2 by the multi-mesh broad-phase pre-filter.
        /// Intentionally stays set after a <c>return false</c> legacy fallback (for example,
        /// <c>DisjointSheets1024</c> relies on observing this counter when every mesh skips and Stage 5
        /// falls back to legacy; cleared only on the next <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5MeshesSkippedIsolated { get { return stage5MeshesSkippedIsolated; } }
        int stage5SingleMeshPlanesSkipped;
        /// <summary>
        /// Number of single-mesh candidate planes skipped in Step 4a (large non-fan planes or small outer
        /// faces whose bounding box hits no other mesh). Intentionally stays set after a <c>return false</c>
        /// legacy fallback (cleared only on the next <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5SingleMeshPlanesSkipped { get { return stage5SingleMeshPlanesSkipped; } }
        int stage5LocalizedPlanesSkipped;
        /// <summary>
        /// Number of 2-mesh candidate planes skipped in Step 4a by the localized non-fan overlap heuristic.
        /// Intentionally stays set after a <c>return false</c> legacy fallback (cleared only on the next
        /// <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5LocalizedPlanesSkipped { get { return stage5LocalizedPlanesSkipped; } }
        /// <summary>Test hook: forces the first lazy CoplanarRegionIndex.TryBuild to fail (return null), exercising the legacy fallback.</summary>
        internal bool ForceLazyIndexFailureForTests;
        /// <summary>Test hook: reverses the lazy CoplanarRegionIndex build list before executing Step 4b to verify build-order independence.</summary>
        internal bool ReverseLazyIndexBuildOrderForTests;
        /// <summary>Sorted non-coplanar cut-triangle lists per active plane (populated only when KeepCandidatePairs is true).</summary>
        internal int[][] ActivePlaneCutLists;

        void reset_stage5_diagnostics()
        {
            stage5ParallelDispatches = 0;
            smallProxyPairsExpanded = 0;
            stage5EntriesCertified = 0;
            stage5IndicesBuilt = 0;
            stage5MeshesSkippedIsolated = 0;
            stage5SingleMeshPlanesSkipped = 0;
            stage5LocalizedPlanesSkipped = 0;
            PathChoiceEarlyExit = PathChoiceFallback = PathChoiceFallbackHub = false;
            PathChoiceCandidatePlanes = PathChoiceSelectedPlanes = PathChoiceSelectedTriangles = 0;
            ActivePlaneCutLists = null;
        }

        void certify_plane_entries_parallel(
            List<CertEntryJob> jobs,
            CertEntryResult[] results,
            CoplanarPlaneRef[] planeRefs,
            List<AxisAlignedBox3d>[] boxes,
            int[] localIdx,
            bool[] meshHasNeighbor,
            int[] meshActiveTris,
            int[] compParent,
            int[] compSize,
            bool[] isProxied)
        {
            void run_one(int j)
            {
                CertEntryJob job = jobs[j];
                PlaneMeshEntry entry = job.Entry;
                if (planeRefs == null) {
                    if (ForceLazyIndexFailureForTests && j == 0)
                        return;
                    results[j] = new CertEntryResult { Index = CoplanarRegionIndex.TryBuild(this, entry.Embedding, isProxied) };
                    return;
                }
                int m = entry.Mesh;
                List<int> tris = entry.Tris;
                AxisAlignedBox3d pbox = AxisAlignedBox3d.Empty;
                for (int i = 0; i < tris.Count; ++i)
                    pbox.Contain(boxes[m][localIdx[tris[i]]]);
                entry.Box = pbox;

                CoplanarEmbeddingResult emb = ExactMeshCoplanarPlane.CertifyEmbedding(this, planeRefs[job.Plane], tris, PreserveTriangleGroups);
                if (emb.IsEmbedded == false)
                    return;

                // An isolated single-plane mesh alone on plane p with a certified planar embedding has zero
                // self-intersections (Theorem E1), zero triangles off plane p, zero overlapping other meshes,
                // and plane p can never become active -> no 2D index or proxy needed.
                if (job.SingleOnPlane && meshHasNeighbor[m] == false && tris.Count == meshActiveTris[m]) {
                    results[j] = new CertEntryResult { Embedded = true, Isolated = true };
                    return;
                }

                for (int i = 0; i < tris.Count; ++i) {
                    int ti = tris[i];
                    if (compSize[compParent[ti]] >= LinearProxyMinSize)
                        isProxied[ti] = true;
                }
                results[j] = new CertEntryResult { Embedded = true, Isolated = false, Embedding = emb };
            }

            if (jobs.Count >= 4) {
                stage5ParallelDispatches++;
                gParallel.ForRange(jobs.Count, run_one);
            } else {
                for (int j = 0; j < jobs.Count; ++j)
                    run_one(j);
            }
        }

        WalkChunkResult[] run_tri_plane_walks_parallel(
            List<TriPlaneKey> walkTriPlane,
            CoplanarPlaneRef[] planeRefs,
            List<PlaneMeshEntry>[] planeEntries,
            List<AxisAlignedBox3d>[] boxes,
            int[] localIdx,
            int[] triPlane,
            bool[] isProxied)
        {
            const int ChunkSize = 16;
            int n = walkTriPlane.Count;
            int nChunks = (n + ChunkSize - 1) / ChunkSize;
            var chunkResults = new WalkChunkResult[nChunks];

            void run_chunk(int c, CoplanarWalkScratch walkScratch)
            {
                int start = c * ChunkSize;
                int end = start + ChunkSize;
                if (end > n) end = n;
                List<long> localPairs = null;
                List<Index2i> localCuts = null;
                List<Index2i> localExtraPts = null;
                List<Index2i> localExtraCrossTouches = null;
                List<Index2i> localExtraPointTouches = null;
                int localSelf = 0, localExtraInter = 0;

                for (int i = start; i < end; ++i) {
                    TriPlaneKey k = walkTriPlane[i];
                    int wi = k.Tri, ma = k.Mesh, pIdx = k.Plane;
                    InputTriangle W = Triangles[wi];
                    bool sameMesh = W.Mesh == ma;
                    CoplanarPlaneRef pr = planeRefs[pIdx];
                    InputTriangle refT = pr.RefTri;
                    Vector3d r0 = input_vertex(refT, 0), r1 = input_vertex(refT, 1), r2 = input_vertex(refT, 2);
                    int[] sW = {
                        ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 0)),
                        ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 1)),
                        ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 2))
                    };
                    if ((sW[0] > 0 && sW[1] > 0 && sW[2] > 0) || (sW[0] < 0 && sW[1] < 0 && sW[2] < 0))
                        continue;
                    List<int> pts = plane_points(W, sW, 4 * pr.RefTriIndex);
                    int pa = pts[0], pb = pts.Count > 1 ? pts[pts.Count - 1] : pa;
                    AxisAlignedBox3d boxW = boxes[W.Mesh][localIdx[wi]];
                    find_plane_mesh(planeEntries[pIdx], ma).Index.WalkSegmentInto(pa, pb, in boxW, walkScratch, needVertexEvents: true);

                    int wPlane = triPlane[wi];
                    bool anyHitOnPlane = false;
                    List<int> vis = walkScratch.VisitedList;
                    for (int j = 0; j < vis.Count; ++j) {
                        int ti = vis[j];
                        if (isProxied[ti] == false)
                            continue;
                        if (sameMesh) {
                            if (touch_only(Triangles[ti], W))
                                continue;
                            int lo = ti < wi ? ti : wi, hi = ti < wi ? wi : ti;
                            (localPairs ?? (localPairs = new List<long>())).Add(((long)lo << 32) | (uint)hi);
                            localSelf++;
                            anyHitOnPlane = true;
                            if (wPlane >= 0) (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(wPlane, ti));
                        } else {
                            (localPairs ?? (localPairs = new List<long>())).Add(ma < W.Mesh ? (((long)ti << 32) | (uint)wi) : (((long)wi << 32) | (uint)ti));
                            anyHitOnPlane = true;
                            if (wPlane >= 0) (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(wPlane, ti));
                        }
                    }
                    if (anyHitOnPlane)
                        (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pIdx, wi));

                    List<CoplanarWalkVertexEvent> vevs = walkScratch.Events;
                    for (int j = 0; j < vevs.Count; ++j) {
                        CoplanarWalkVertexEvent ev = vevs[j];
                        int nCornerOnly = ev.DegreeProxied - ev.VisitedProxied;
                        if (nCornerOnly <= 0)
                            continue;
                        int v = ev.Vertex;
                        bool isCornerOfW = has_corner(W, v);
                        if (sameMesh) {
                            if (isCornerOfW == false) {
                                localSelf += nCornerOnly;
                                localExtraInter += nCornerOnly;
                                (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(wi, v));
                                (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pIdx, wi));
                            }
                        } else {
                            localExtraInter += nCornerOnly;
                            if (isCornerOfW == false)
                                (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(wi, v));
                            if (crossMeshMask != null) {
                                (localExtraCrossTouches ?? (localExtraCrossTouches = new List<Index2i>())).Add(new Index2i(wi, ma));
                                (localExtraPointTouches ?? (localExtraPointTouches = new List<Index2i>())).Add(new Index2i(v, W.Mesh));
                            }
                            (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pIdx, wi));
                        }
                    }
                }
                // Allocation-only elision: an empty chunk merges as a no-op (localSelf and localExtraInter imply Pairs or Cuts).
                // Stryker disable once Statement
                if (localPairs != null || localCuts != null || localExtraPts != null || localExtraCrossTouches != null || localExtraPointTouches != null) {
                    chunkResults[c] = new WalkChunkResult {
                        Pairs = localPairs,
                        Cuts = localCuts,
                        ExtraPts = localExtraPts,
                        ExtraCrossTouches = localExtraCrossTouches,
                        ExtraPointTouches = localExtraPointTouches,
                        Self = localSelf,
                        ExtraInter = localExtraInter
                    };
                }
            }

            if (nChunks > 1) {
                stage5ParallelDispatches++;
                gParallel.ForRange(nChunks, () => new CoplanarWalkScratch(), run_chunk);
            } else {
                run_chunk(0, new CoplanarWalkScratch());
            }
            return chunkResults;
        }

        WalkChunkResult[] run_plane_plane_walks_parallel(
            List<PlanePlaneTask> walkPlanePlane,
            CoplanarPlaneRef[] planeRefs,
            List<PlaneMeshEntry>[] planeEntries,
            bool[] isProxied)
        {
            const int ChunkSize = 16;
            int n = walkPlanePlane.Count;
            int nChunks = (n + ChunkSize - 1) / ChunkSize;
            var chunkResults = new WalkChunkResult[nChunks];

            void run_chunk(int c, PlanePlaneWorkerScratch ws)
            {
                int start = c * ChunkSize;
                int end = start + ChunkSize;
                if (end > n) end = n;
                List<long> localPairs = null;
                List<Index2i> localCuts = null;
                List<Index2i> localExtraPts = null;
                List<Index2i> localExtraCrossTouches = null;
                List<Index2i> localExtraPointTouches = null;
                int localSelf = 0, localExtraInter = 0;
                List<int> activeA = ws.ActiveA, activeB = ws.ActiveB;
                List<LineSweepEvent> evList = ws.EvList;

                for (int i = start; i < end; ++i) {
                    PlanePlaneTask task = walkPlanePlane[i];
                    int ma = task.Key.MeshA, pAIdx = task.Key.PlaneA, mb = task.Key.MeshB, pBIdx = task.Key.PlaneB;
                    bool sameMesh = ma == mb;
                    CoplanarPlaneRef prA = planeRefs[pAIdx], prB = planeRefs[pBIdx];
                    Plane pA = prA.RefTri.P, pB = prB.RefTri.P;
                    var d = new Direction(pA.B * pB.C - pA.C * pB.B, pA.C * pB.A - pA.A * pB.C, pA.A * pB.B - pA.B * pB.A);
                    if (d.X.IsZero && d.Y.IsZero && d.Z.IsZero)
                        continue;
                    int segA, segB;
                    if (clip_line_to_box(in pA, in pB, in d, in task.QueryBox, out segA, out segB) == false)
                        continue;

                    find_plane_mesh(planeEntries[pAIdx], ma).Index.WalkSegmentInto(segA, segB, in task.QueryBox, ws.WalkA, needVertexEvents: true);
                    find_plane_mesh(planeEntries[pBIdx], mb).Index.WalkSegmentInto(segA, segB, in task.QueryBox, ws.WalkB, needVertexEvents: true);
                    List<int> visA = ws.WalkA.VisitedList, visB = ws.WalkB.VisitedList;
                    List<CoplanarWalkVertexEvent> evA = ws.WalkA.Events, evB = ws.WalkB.Events;
                    if ((visA.Count == 0 && evA.Count == 0)
                        || (visB.Count == 0 && evB.Count == 0))
                        continue;

                    evList.Clear();
                    InputTriangle refA = prA.RefTri, refB = prB.RefTri;
                    Vector3d a0 = input_vertex(refA, 0), a1 = input_vertex(refA, 1), a2 = input_vertex(refA, 2);
                    Vector3d b0 = input_vertex(refB, 0), b1 = input_vertex(refB, 1), b2 = input_vertex(refB, 2);

                    for (int j = 0; j < visA.Count; ++j) {
                        int ti = visA[j];
                        if (isProxied[ti] == false)
                            continue;
                        InputTriangle T = Triangles[ti];
                        int[] sT = {
                            ExactPredicates.Orient3d(b0, b1, b2, input_vertex(T, 0)),
                            ExactPredicates.Orient3d(b0, b1, b2, input_vertex(T, 1)),
                            ExactPredicates.Orient3d(b0, b1, b2, input_vertex(T, 2))
                        };
                        List<int> pts = plane_points(T, sT, 4 * prB.RefTriIndex);
                        int lo, hi;
                        min_max(pts, in d, out lo, out hi);
                        evList.Add(new LineSweepEvent { PointId = lo, Kind = 0, Index = ti });
                        evList.Add(new LineSweepEvent { PointId = hi, Kind = 4, Index = ti });
                    }
                    for (int j = 0; j < visB.Count; ++j) {
                        int ui = visB[j];
                        if (isProxied[ui] == false)
                            continue;
                        InputTriangle U = Triangles[ui];
                        int[] sU = {
                            ExactPredicates.Orient3d(a0, a1, a2, input_vertex(U, 0)),
                            ExactPredicates.Orient3d(a0, a1, a2, input_vertex(U, 1)),
                            ExactPredicates.Orient3d(a0, a1, a2, input_vertex(U, 2))
                        };
                        List<int> pts = plane_points(U, sU, 4 * prA.RefTriIndex);
                        int lo, hi;
                        min_max(pts, in d, out lo, out hi);
                        evList.Add(new LineSweepEvent { PointId = lo, Kind = 1, Index = ui });
                        evList.Add(new LineSweepEvent { PointId = hi, Kind = 5, Index = ui });
                    }
                    for (int j = 0; j < evA.Count; ++j) {
                        CoplanarWalkVertexEvent ev = evA[j];
                        int cA = ev.DegreeProxied - ev.VisitedProxied;
                        if (cA > 0)
                            evList.Add(new LineSweepEvent { PointId = ev.Vertex, Kind = 2, Index = cA });
                    }
                    for (int j = 0; j < evB.Count; ++j) {
                        CoplanarWalkVertexEvent ev = evB[j];
                        int cB = ev.DegreeProxied - ev.VisitedProxied;
                        if (cB > 0)
                            evList.Add(new LineSweepEvent { PointId = ev.Vertex, Kind = 3, Index = cB });
                    }

                    int evCount = evList.Count;
                    if (evCount < 2)
                        continue;
                    if (ws.EvArr == null || ws.EvArr.Length < evCount) {
                        int cap = Math.Max(evCount, ws.EvArr == null ? 32 : ws.EvArr.Length * 2);
                        ws.EvArr = new LineSweepEvent[cap];
                        ws.EvBuf = new LineSweepEvent[cap];
                    }
                    LineSweepEvent[] evArr = ws.EvArr;
                    for (int j = 0; j < evCount; ++j)
                        evArr[j] = evList[j];
                    merge_sort_line_events(evArr, ws.EvBuf, 0, evCount, in d);

                    activeA.Clear();
                    activeB.Clear();
                    int lastPointA = -1, lastCountA = 0;

                    for (int j = 0; j < evCount; ++j) {
                        LineSweepEvent ev = evArr[j];
                        switch (ev.Kind) {
                            case 0: {
                                int ti = ev.Index;
                                for (int b = 0; b < activeB.Count; ++b) {
                                    int ui = activeB[b];
                                    if (sameMesh) {
                                        if (touch_only(Triangles[ti], Triangles[ui]))
                                            continue;
                                        int lo = ti < ui ? ti : ui, hi = ti < ui ? ui : ti;
                                        (localPairs ?? (localPairs = new List<long>())).Add(((long)lo << 32) | (uint)hi);
                                        localSelf++;
                                    } else {
                                        (localPairs ?? (localPairs = new List<long>())).Add(((long)ti << 32) | (uint)ui);
                                    }
                                    (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pAIdx, ui));
                                    localCuts.Add(new Index2i(pBIdx, ti));
                                }
                                activeA.Add(ti);
                                break;
                            }
                            case 1: {
                                int ui = ev.Index;
                                for (int a = 0; a < activeA.Count; ++a) {
                                    int ti = activeA[a];
                                    if (sameMesh) {
                                        if (touch_only(Triangles[ti], Triangles[ui]))
                                            continue;
                                        int lo = ti < ui ? ti : ui, hi = ti < ui ? ui : ti;
                                        (localPairs ?? (localPairs = new List<long>())).Add(((long)lo << 32) | (uint)hi);
                                        localSelf++;
                                    } else {
                                        (localPairs ?? (localPairs = new List<long>())).Add(((long)ti << 32) | (uint)ui);
                                    }
                                    (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pAIdx, ui));
                                    localCuts.Add(new Index2i(pBIdx, ti));
                                }
                                activeB.Add(ui);
                                break;
                            }
                            case 2: {
                                int vA = ev.PointId, cA = ev.Index;
                                lastPointA = vA;
                                lastCountA = cA;
                                for (int b = 0; b < activeB.Count; ++b) {
                                    int ui = activeB[b];
                                    bool isCornerOfU = has_corner(Triangles[ui], vA);
                                    if (sameMesh) {
                                        if (isCornerOfU == false) {
                                            localSelf += cA;
                                            localExtraInter += cA;
                                            (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(ui, vA));
                                            (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pAIdx, ui));
                                        }
                                    } else {
                                        localExtraInter += cA;
                                        if (isCornerOfU == false)
                                            (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(ui, vA));
                                        if (crossMeshMask != null) {
                                            (localExtraCrossTouches ?? (localExtraCrossTouches = new List<Index2i>())).Add(new Index2i(ui, ma));
                                            (localExtraPointTouches ?? (localExtraPointTouches = new List<Index2i>())).Add(new Index2i(vA, mb));
                                        }
                                        (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pAIdx, ui));
                                    }
                                }
                                break;
                            }
                            case 3: {
                                int vB = ev.PointId, cB = ev.Index;
                                for (int a = 0; a < activeA.Count; ++a) {
                                    int ti = activeA[a];
                                    bool isCornerOfT = has_corner(Triangles[ti], vB);
                                    if (sameMesh) {
                                        if (isCornerOfT == false) {
                                            localSelf += cB;
                                            localExtraInter += cB;
                                            (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(ti, vB));
                                            (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pBIdx, ti));
                                        }
                                    } else {
                                        localExtraInter += cB;
                                        if (isCornerOfT == false)
                                            (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(ti, vB));
                                        if (crossMeshMask != null) {
                                            (localExtraCrossTouches ?? (localExtraCrossTouches = new List<Index2i>())).Add(new Index2i(ti, mb));
                                            (localExtraPointTouches ?? (localExtraPointTouches = new List<Index2i>())).Add(new Index2i(vB, ma));
                                        }
                                        (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pBIdx, ti));
                                    }
                                }
                                if (lastCountA > 0 && compare_along(in d, lastPointA, vB) == 0 && sameMesh == false)
                                    localExtraInter += lastCountA * cB;
                                break;
                            }
                            case 4:
                                activeA.Remove(ev.Index);
                                break;
                            case 5:
                                activeB.Remove(ev.Index);
                                break;
                        }
                    }
                }
                // Allocation-only elision: an empty chunk merges as a no-op (localSelf implies Pairs or Cuts; localExtraInter can be non-zero alone on vertex-vertex touches).
                // Stryker disable once Statement
                if (localPairs != null || localCuts != null || localExtraPts != null || localExtraCrossTouches != null || localExtraPointTouches != null || localExtraInter != 0) {
                    chunkResults[c] = new WalkChunkResult {
                        Pairs = localPairs,
                        Cuts = localCuts,
                        ExtraPts = localExtraPts,
                        ExtraCrossTouches = localExtraCrossTouches,
                        ExtraPointTouches = localExtraPointTouches,
                        Self = localSelf,
                        ExtraInter = localExtraInter
                    };
                }
            }

            if (nChunks > 1) {
                stage5ParallelDispatches++;
                gParallel.ForRange(nChunks, () => new PlanePlaneWorkerScratch(), run_chunk);
            } else {
                run_chunk(0, new PlanePlaneWorkerScratch());
            }
            return chunkResults;
        }

        sealed class ActivePlaneState
        {
            public int LowestTri;
            public CoplanarPlaneRef Ref;
            public PlaneMeshEntry[] Entries;
            public List<int> Cuts;
        }

        sealed class LinearCoplanarState
        {
            public int[] CompParent;
            public bool[] TriCertified;
            public int[] LocalIdx;
            public List<AxisAlignedBox3d>[] Boxes;
            public ActivePlaneState[] ActivePlanes;
        }

        sealed class ActivePlaneLookup
        {
            public int[] CertifiedMeshes;
            public CoplanarTrapMap[] CertifiedMaps;
            public CoplanarEmbeddingResult[] CertifiedEmbs;
            public AxisAlignedBox3d[] CertifiedGridBoxes;
            public int[] CertifiedGridIndices;
            public TriangleBoxTree CertifiedGridTree;
            public int[] CertifiedFallback;
            public int[] NonEmbTris;
            public TriangleBoxTree NonEmbGridTree;
            public int[] NonEmbFallback;
        }

        sealed class ActiveCoplanarData
        {
            public int[] TriActivePlane; // -1 if not on an active Stage 5 plane; else index into Planes
            public ActivePlaneLookup[] Planes;
        }

        ActiveCoplanarData activeCoplanar;

        /// <summary>True if the last Compute() activated Stage 5 Passes 2A-2C on at least one coplanar plane.</summary>
        internal bool HasActiveCoplanarPlanes { get { return activeCoplanar != null; } }

        /// <summary>Number of active Stage 5 coplanar planes in the last Compute() (diagnostic for tests).</summary>
        internal int ActiveCoplanarPlaneCount { get { return activeCoplanar == null ? 0 : activeCoplanar.Planes.Length; } }

        internal bool IsOnActiveCoplanarPlane(int ti)
        {
            ActiveCoplanarData d = activeCoplanar;
            return d != null && d.TriActivePlane[ti] >= 0;
        }

        void locate_certified_partner(ActivePlaneLookup pl, int ci, int srcMesh, ref CentroidQuery centroid, List<int> partners)
        {
            if (pl.CertifiedMeshes[ci] == srcMesh)
                return;
            TrapLocation loc = pl.CertifiedMaps[ci].Locate(this, ref centroid);
            switch (loc.Kind) {
                case TrapLocationKind.Interior:
                    partners.Add(loc.Triangle);
                    break;
                case TrapLocationKind.Edge:
                    if (loc.TriA >= 0) partners.Add(loc.TriA);
                    if (loc.TriB >= 0) partners.Add(loc.TriB);
                    break;
                case TrapLocationKind.Vertex: {
                    IReadOnlyList<VertexWedge> fan = pl.CertifiedEmbs[ci].VertexFan(loc.VertexId);
                    for (int k = 0; k < fan.Count; ++k)
                        partners.Add(fan[k].TriIndex);
                    break;
                }
            }
        }

        // Thread-safe (read-only on TrapMap + [ThreadStatic] TriangleBoxTree.Query): appends candidate coplanar
        // partner triangle indices from other meshes on sourceTi's active Stage 5 plane (caller deduplicates & confirms).
        internal void QueryActiveCoplanarPartners(
            int sourceTi,
            ref CentroidQuery centroid,
            double gx0, double gy0, double gz0,
            double gx1, double gy1, double gz1,
            List<int> partners)
        {
            ActiveCoplanarData d = activeCoplanar;
            int ap = d.TriActivePlane[sourceTi];
            ActivePlaneLookup pl = d.Planes[ap];
            int srcMesh = triMesh[sourceTi];

            bool validBox = double.IsNaN(gx0) == false && double.IsInfinity(gx0) == false
                && double.IsNaN(gy0) == false && double.IsInfinity(gy0) == false
                && double.IsNaN(gz0) == false && double.IsInfinity(gz0) == false
                && double.IsNaN(gx1) == false && double.IsInfinity(gx1) == false
                && double.IsNaN(gy1) == false && double.IsInfinity(gy1) == false
                && double.IsNaN(gz1) == false && double.IsInfinity(gz1) == false;
            AxisAlignedBox3d qbox = validBox
                ? new AxisAlignedBox3d(new Vector3d(gx0, gy0, gz0), new Vector3d(gx1, gy1, gz1))
                : AxisAlignedBox3d.Empty;
            List<int> hits = null;

            int[] cMeshes = pl.CertifiedMeshes;
            if (cMeshes.Length > 0) {
                if (validBox) {
                    if (pl.CertifiedGridTree != null) {
                        hits = new List<int>();
                        pl.CertifiedGridTree.Query(qbox, hits);
                        int[] cIdx = pl.CertifiedGridIndices;
                        for (int i = 0; i < hits.Count; ++i)
                            locate_certified_partner(pl, cIdx[hits[i]], srcMesh, ref centroid, partners);
                    } else if (pl.CertifiedGridIndices != null) {
                        int[] cIdx = pl.CertifiedGridIndices;
                        AxisAlignedBox3d[] cBoxes = pl.CertifiedGridBoxes;
                        for (int i = 0; i < cIdx.Length; ++i) {
                            if (boxes_overlap_3d(in cBoxes[i], in qbox))
                                locate_certified_partner(pl, cIdx[i], srcMesh, ref centroid, partners);
                        }
                    }
                    if (pl.CertifiedFallback != null) {
                        int[] cFb = pl.CertifiedFallback;
                        for (int i = 0; i < cFb.Length; ++i)
                            locate_certified_partner(pl, cFb[i], srcMesh, ref centroid, partners);
                    }
                } else {
                    for (int i = 0; i < cMeshes.Length; ++i)
                        locate_certified_partner(pl, i, srcMesh, ref centroid, partners);
                }
            }

            if (pl.NonEmbGridTree != null) {
                if (validBox) {
                    if (hits == null) hits = new List<int>();
                    else hits.Clear();
                    pl.NonEmbGridTree.Query(qbox, hits);
                    int[] ntris = pl.NonEmbTris;
                    for (int i = 0; i < hits.Count; ++i) {
                        int ui = ntris[hits[i]];
                        if (triMesh[ui] != srcMesh)
                            partners.Add(ui);
                    }
                } else {
                    int[] ntris = pl.NonEmbTris;
                    for (int i = 0; i < ntris.Length; ++i)
                        if (triMesh[ntris[i]] != srcMesh)
                            partners.Add(ntris[i]);
                }
            }
            if (pl.NonEmbFallback != null) {
                int[] fb = pl.NonEmbFallback;
                for (int i = 0; i < fb.Length; ++i)
                    if (triMesh[fb[i]] != srcMesh)
                        partners.Add(fb[i]);
            }
        }

        /// <summary> for tests: false runs the same-mesh proxy self-join of find_intersections_linear serially, as before #2313 </summary>
        internal bool ParallelProxySelfJoin = true;
        /// <summary> for tests: true queries the proxy of a leaf of the same mesh by the leaf's whole box, as before #2492 </summary>
        [ThreadStatic] internal static bool NoProxyContactBoxOnThisThread;
        /// <summary> diagnostic for tests: the triangles of a proxy that the queries for the needed leaves found (any_in_proxy_needed), in the last Compute() </summary>
        internal long ProxyNeededHits;

        // the same-mesh self-join over a proxy tree (find_intersections_linear), its work items in parallel: per item, in the order of
        // its box pairs, the pairs (idA, idB) (leaf ids: triangle indices; proxies: ~proxy id; the smaller tree index first) that the
        // serial loop must see: a pair of leaves only if handle_pair's filter keeps it (it reads only triDegenerate, Culled, triPlane,
        // triCertified, which the loop does not write, and the exact touch_only), a pair with a proxy always. Integers only
        [MethodImpl(JitHints.Optimize)]
        List<long>[] proxy_self_pairs_parallel(TriangleBoxTree tree, int[] leafIds, List<int> meshTris, int[] triPlane, bool[] triCertified)
        {
            List<Index2i> tasks = tree.SelfPairTasks(SelfJoinTasks);
            var found = new List<long>[tasks.Count];
            gParallel.ForRange(tasks.Count, () => new List<Index2i>(), (t, boxPairs) => {
                boxPairs.Clear();
                tree.SelfPairs(tasks[t], boxPairs);
                List<long> list = null;
                foreach (Index2i bp in boxPairs) {
                    int la = bp.a < bp.b ? bp.a : bp.b, lb = bp.a < bp.b ? bp.b : bp.a;
                    int idA = leafIds == null ? meshTris[la] : leafIds[la], idB = leafIds == null ? meshTris[lb] : leafIds[lb];
                    if (idA >= 0 && idB >= 0) {
                        if (triDegenerate[idA] || Culled[idA] || triDegenerate[idB] || Culled[idB])
                            continue;
                        int pa = triPlane[idA], pb = triPlane[idB];
                        if (pa >= 0 && pa == pb && triCertified[idA])
                            continue;
                        if (touch_only(Triangles[idA], Triangles[idB]))
                            continue;
                    }
                    (list ?? (list = new List<long>())).Add(((long)idA << 32) | (uint)idB);
                }
                found[t] = list;
            });
            return found;
        }

        bool find_intersections_linear(
            List<AxisAlignedBox3d>[] boxes,
            TriangleBoxTree[] trees,
            List<long> pairs,
            out int selfCount,
            out bool[] extraNeeded,
            out List<Index2i> extraPoints,
            out List<Index2i> extraCrossTouches,
            out List<Index2i> extraPointTouches,
            out int extraIntersecting,
            out LinearCoplanarState state,
            out List<AxisAlignedBox3d> meshBoxes,
            out TriangleBoxTree meshTree)
        {
            reset_stage5_diagnostics();
            selfCount = 0;
            extraNeeded = null;
            extraPoints = null;
            extraCrossTouches = null;
            extraPointTouches = null;
            extraIntersecting = 0;
            state = null;
            meshBoxes = null;
            meshTree = null;

            int nT = Triangles.Count;
            int nM = Meshes.Count;
            if (nT < LinearProxyMinSize)
                return false;

            // Broad-phase per-mesh neighbor detection before Step 2:
            // in a multi-mesh scene, an isolated mesh (meshHasNeighbor[m] == false) with <= SmallIsolatedMeshMaxTris
            // triangles never shares a plane with another mesh and is faster on legacy leaf self-pair checks than
            // running flat-edge scan + NormalizedPlaneKey + Theorem E1 certification (per-mesh, never per-run).
            meshBoxes = new List<AxisAlignedBox3d>(nM);
            for (int m = 0; m < nM; ++m) {
                AxisAlignedBox3d mb = AxisAlignedBox3d.Empty;
                List<AxisAlignedBox3d> bList = boxes[m];
                for (int k = 0; k < bList.Count; ++k)
                    mb.Contain(bList[k]);
                meshBoxes.Add(mb);
            }
            meshTree = new TriangleBoxTree(meshBoxes);
            var near = new List<int>();
            var meshHasNeighbor = new bool[nM];
            for (int m = 0; m < nM; ++m) {
                if (boxes[m].Count == 0)
                    continue;
                near.Clear();
                meshTree.Query(meshBoxes[m], near);
                for (int ni = 0; ni < near.Count; ++ni) {
                    if (near[ni] != m) {
                        meshHasNeighbor[m] = true;
                        break;
                    }
                }
            }

            // the path choice (before Step 2): the triangles of the planes that pass; null with gated == false is the path before the choice
            bool[] selected = null;
            bool gated = LinearProxyCostRatio > 0;
            if (gated) {
                var skipMesh = new bool[nM];
                for (int m = 0; m < nM; ++m)
                    skipMesh[m] = nM > 1 && meshHasNeighbor[m] == false && MeshTriangles[m].Count >= LinearProxyMinSize
                        && MeshTriangles[m].Count <= SmallIsolatedMeshMaxTris;
                bool fallback;
                selected = select_proxy_planes(skipMesh, meshBoxes, out fallback);
                if (fallback) {
                    PathChoiceFallback = true;
                    // (#2230) a fallback from the hub triangles: more than LinearProxyMaxCandidatePlanes planes among them are small groups
                    // of a fan (eg a fan cap whose corners were snapped to a grid), and putting them all up makes every proxy query the whole
                    // star of its hub, quadratic in the degree. The legacy path pairs the star by MeshStarIntersections (self_pairs_hubs).
                    // A fallback from planes two meshes share keeps every plane up: there the proxies are the point. The arrangement is the
                    // same either way; only the diagnostics differ (intersecting_pairs counts differently on the two paths, used_linear_coplanar_pairs).
                    if (PathChoiceFallbackHub && NoHubFallbackToLegacyOnThisThread == false)
                        return false;
                    gated = false;
                } else if (selected == null) {
                    PathChoiceEarlyExit = true;
                    return false;
                }
            }

            // Step 2: coarse coplanar components per mesh over non-culled, non-degenerate triangles.
            // Fast path: when mesh mi has no two distinct DMesh3 vertices welded to the same position, every
            // geometric shared edge is a DMesh3 edge -> parallel chunked GetEdge scan with zero hash allocation.
            // Unwelded/duplicate-vertex meshes fall back to a pre-sized Dictionary.
            int[] compParent = null;
            uint[] posBits = null;
            List<int> touchedPosWords = null;
            var meshSkippedIsolated = new bool[nM];
            for (int mi = 0; mi < nM; ++mi) {
                List<int> mtris = MeshTriangles[mi];
                int mCount = mtris.Count;
                if (mCount < LinearProxyMinSize)
                    continue;
                if (nM > 1 && meshHasNeighbor[mi] == false && mCount <= SmallIsolatedMeshMaxTris) {
                    meshSkippedIsolated[mi] = true;
                    stage5MeshesSkippedIsolated++;
                    continue;
                }
                DMesh3 mesh = Meshes[mi];
                if (posBits == null) {
                    posBits = new uint[(inputCoords.Count + 31) >> 5];
                    touchedPosWords = new List<int>(64);
                } else if (touchedPosWords.Count * 4 >= posBits.Length) {
                    Array.Clear(posBits, 0, posBits.Length);
                    touchedPosWords.Clear();
                } else {
                    for (int tw = 0; tw < touchedPosWords.Count; ++tw)
                        posBits[touchedPosWords[tw]] = 0;
                    touchedPosWords.Clear();
                }
                int[] vp = VertexPoints[mi];
                int maxVid = mesh.MaxVertexID;
                bool hasUnweldedDuplicate = false;
                for (int vid = 0; vid < maxVid; ++vid) {
                    if (mesh.IsVertex(vid) == false)
                        continue;
                    int pid = vp[vid];
                    uint mask = 1u << (pid & 31);
                    int word = pid >> 5;
                    uint curWord = posBits[word];
                    if ((curWord & mask) != 0) {
                        hasUnweldedDuplicate = true;
                        break;
                    }
                    if (curWord == 0)
                        touchedPosWords.Add(word);
                    posBits[word] = curWord | mask;
                }

                if (hasUnweldedDuplicate == false) {
                    int maxTid = mesh.MaxTriangleID;
                    int[] tidToTri = null;
                    int triBase = mtris[0];
                    if (maxTid != mCount) {
                        tidToTri = new int[maxTid];
                        for (int t = 0; t < maxTid; ++t) tidToTri[t] = -1;
                        int activeCount = 0;
                        for (int k = 0; k < mCount; ++k) {
                            int ti = mtris[k];
                            if (triDegenerate[ti] || Culled[ti])
                                continue;
                            activeCount++;
                            tidToTri[triTid[ti]] = ti;
                        }
                        if (activeCount < LinearProxyMinSize)
                            continue;
                    }
                    scan_mesh_flat_edges_manifold(mi, triBase, tidToTri, ref compParent, selected);
                } else {
                    int activeCount = 0;
                    for (int k = 0; k < mCount; ++k) {
                        int ti = mtris[k];
                        if (triDegenerate[ti] == false && Culled[ti] == false)
                            activeCount++;
                    }
                    if (activeCount < LinearProxyMinSize)
                        continue;
                    var first = new Dictionary<long, int>(activeCount * 2, EdgeKeyComparer.Instance);
                    for (int k = 0; k < mCount; ++k) {
                        int ti = mtris[k];
                        if (triDegenerate[ti] || Culled[ti] || (selected != null && selected[ti] == false))
                            continue;
                        Index3i c = triCorners[ti];
                        for (int e = 0; e < 3; ++e) {
                            int a = c[e], b = c[(e + 1) % 3];
                            long key = EdgeKey(a, b);
                            int other, oj;
                            if (first.TryGetValue(key, out other) == false)
                                first[key] = ti;
                            else if (flat_edge(other, ti, a, b, c[(e + 2) % 3], out oj)) {
                                if (compParent == null) {
                                    compParent = new int[nT];
                                    for (int j = 0; j < nT; ++j) compParent[j] = j;
                                }
                                join(compParent, other, ti);
                            }
                        }
                    }
                }
            }

            if (compParent == null)
                return false;

            var compSize = new int[nT];
            bool anyLarge = false;
            for (int ti = 0; ti < nT; ++ti) {
                // (a triangle of no selected plane: no component, as one of a small component on no plane)
                if (triDegenerate[ti] || Culled[ti] || (selected != null && selected[ti] == false))
                    continue;
                int r = ti;
                while (compParent[r] != r) r = compParent[r];
                compParent[ti] = r;
                if (++compSize[r] >= LinearProxyMinSize)
                    anyLarge = true;
            }
            if (anyLarge == false)
                return false;

            // Step 3: exact plane grouping for every plane carrying at least one component with |R| >= LinearProxyMinSize.
            var planeByKey = new Dictionary<NormalizedPlaneKey, int>();
            var planeRepTri = new List<int>();
            var compPlane = new int[nT];
            for (int ti = 0; ti < nT; ++ti) compPlane[ti] = -1;

            for (int r = 0; r < nT; ++r) {
                if (compSize[r] < LinearProxyMinSize)
                    continue;
                NormalizedPlaneKey key = NormalizedPlaneKey.FromPlane(Triangles[r].P);
                int pid;
                if (planeByKey.TryGetValue(key, out pid) == false) {
                    pid = planeRepTri.Count;
                    planeByKey[key] = pid;
                    planeRepTri.Add(r);
                }
                compPlane[r] = pid;
            }

            int nP = planeRepTri.Count;
            // Assign smaller components (including singletons) to candidate planes so Theorem E1 sees ALL triangles of (m, Pi),
            // while keeping Step-2-skipped isolated meshes on legacy leaf handling (so RegionOf/flatMask stay consistent).
            for (int r = 0; r < nT; ++r) {
                if (compSize[r] == 0 || compPlane[r] >= 0 || meshSkippedIsolated[triMesh[r]])
                    continue;
                if (nP <= 32) {
                    for (int p = 0; p < nP; ++p) {
                        if (coplanar_with_ref(planeRepTri[p], r)) {
                            compPlane[r] = p;
                            break;
                        }
                    }
                } else {
                    int pid;
                    if (planeByKey.TryGetValue(NormalizedPlaneKey.FromPlane(Triangles[r].P), out pid))
                        compPlane[r] = pid;
                }
            }

            var triPlane = new int[nT];
            var planeEntries = new List<PlaneMeshEntry>[nP];
            var planeLowestTri = new int[nP];
            for (int p = 0; p < nP; ++p) planeLowestTri[p] = int.MaxValue;
            var localIdx = new int[nT];
            var meshActiveTris = new int[nM];

            for (int m = 0; m < nM; ++m) {
                List<int> mtris = MeshTriangles[m];
                int activeCnt = 0;
                for (int k = 0; k < mtris.Count; ++k) {
                    int ti = mtris[k];
                    localIdx[ti] = k;
                    if (triDegenerate[ti] || Culled[ti]) {
                        triPlane[ti] = -1;
                        continue;
                    }
                    activeCnt++;
                    int r = compParent[ti];
                    int p = compPlane[r];
                    triPlane[ti] = p;
                    if (p < 0)
                        continue;
                    if (ti < planeLowestTri[p])
                        planeLowestTri[p] = ti;
                    List<PlaneMeshEntry> entries = planeEntries[p];
                    if (entries == null)
                        planeEntries[p] = entries = new List<PlaneMeshEntry>(2);
                    PlaneMeshEntry entry;
                    if (entries.Count > 0 && entries[entries.Count - 1].Mesh == m) {
                        entry = entries[entries.Count - 1];
                    } else {
                        entry = new PlaneMeshEntry { Mesh = m, Tris = new List<int>() };
                        entries.Add(entry);
                    }
                    entry.Tris.Add(ti);
                }
                meshActiveTris[m] = activeCnt;
            }

            // Step 4a: Theorem E1 certification for populated (m, p) on candidate planes (CoplanarRegionIndex is built lazily in Step 4b).
            // Exact-plane B1 / large non-fan skip: after exact NormalizedPlaneKey grouping across all meshes:
            //   1) A single-mesh plane (entries.Count == 1) can never become an active coplanar plane; skip E1 + proxying
            //      when (a) it is a small outer face (<= SmallFaceCertSkip) of a multi-mesh object whose box does not overlap
            //      any other mesh, OR (b) it is a large non-fan plane (>= LargeNonFanMinTris with maxVertexDegree * 4 < |tris|),
            //      where legacy BVH pairs are already O(n) (e.g. perforated plates in LongHoleGrid; radial fans stay certified).
            //   2) A 2-mesh plane (entries.Count == 2) where at least one mesh is large (>= LargeNonFanMinTris), neither is a
            //      radial fan, and their overlap box touches only a localized subset (< 25% of one side and kA * kB <= 2 * (|A| + |B|)),
            //      also skips E1 + CoplanarTrapMap because legacy BVH leaf pairs do O(kA * kB) work vs O(|A| + |B|) on the whole plate.
            var isProxied = new bool[nT];
            var triCertified = new bool[nT];
            var proxyOfTri = new int[nT];
            for (int ti = 0; ti < nT; ++ti) proxyOfTri[ti] = -1;
            var meshIsolatedCertified = new bool[nM];
            bool anyCertified = false;
            var proxies = new List<ProxyComponent>();
            var meshProxies = new List<int>[nM];

            var planeRefs = new CoplanarPlaneRef[nP];
            var certJobs = new List<CertEntryJob>();
            int[] degCounts = null;
            List<int> touchedDeg = null;
            bool is_non_fan_entry(List<int> tris)
            {
                if (tris.Count < LargeNonFanMinTris)
                    return true;
                if (degCounts == null) {
                    degCounts = new int[inputCoords.Count];
                    touchedDeg = new List<int>(256);
                }
                int maxDeg = 0;
                for (int i = 0; i < tris.Count; ++i) {
                    Index3i c = triCorners[tris[i]];
                    for (int k = 0; k < 3; ++k) {
                        int v = c[k];
                        int d = degCounts[v];
                        if (d == 0)
                            touchedDeg.Add(v);
                        d++;
                        degCounts[v] = d;
                        if (d > maxDeg) maxDeg = d;
                    }
                }
                for (int i = 0; i < touchedDeg.Count; ++i)
                    degCounts[touchedDeg[i]] = 0;
                touchedDeg.Clear();
                return (long)maxDeg * 4 < tris.Count;
            }

            List<int> overlapHits = null;
            for (int p = 0; p < nP; ++p) {
                List<PlaneMeshEntry> entries = planeEntries[p];
                if (entries == null)
                    continue;
                bool singleOnPlane = entries.Count == 1;
                if (singleOnPlane) {
                    PlaneMeshEntry e0 = entries[0];
                    List<int> tris = e0.Tris;
                    bool skipSingle = false;
                    if (gated) {
                        // (the path choice has decided this plane: the skip rules of #2282 are replaced by it)
                    } else if (tris.Count >= LargeNonFanMinTris) {
                        skipSingle = is_non_fan_entry(tris);
                    } else if (meshHasNeighbor[e0.Mesh] && tris.Count <= SmallFaceCertSkip) {
                        AxisAlignedBox3d fbox = AxisAlignedBox3d.Empty;
                        List<AxisAlignedBox3d> bList = boxes[e0.Mesh];
                        for (int i = 0; i < tris.Count; ++i)
                            fbox.Contain(bList[localIdx[tris[i]]]);
                        near.Clear();
                        meshTree.Query(fbox, near);
                        bool hitsOtherMesh = false;
                        for (int ni = 0; ni < near.Count; ++ni) {
                            if (near[ni] != e0.Mesh) {
                                hitsOtherMesh = true;
                                break;
                            }
                        }
                        if (hitsOtherMesh == false)
                            skipSingle = true;
                    }
                    if (skipSingle) {
                        stage5SingleMeshPlanesSkipped++;
                        for (int i = 0; i < tris.Count; ++i)
                            triPlane[tris[i]] = -1;
                        continue;
                    }
                } else if (entries.Count == 2 && gated == false) {
                    PlaneMeshEntry eA = entries[0], eB = entries[1];
                    int maxN = eA.Tris.Count > eB.Tris.Count ? eA.Tris.Count : eB.Tris.Count;
                    if (maxN >= LargeNonFanMinTris && is_non_fan_entry(eA.Tris) && is_non_fan_entry(eB.Tris)) {
                        AxisAlignedBox3d boxA = AxisAlignedBox3d.Empty, boxB = AxisAlignedBox3d.Empty;
                        List<AxisAlignedBox3d> bA = boxes[eA.Mesh], bB = boxes[eB.Mesh];
                        for (int i = 0; i < eA.Tris.Count; ++i) boxA.Contain(bA[localIdx[eA.Tris[i]]]);
                        for (int i = 0; i < eB.Tris.Count; ++i) boxB.Contain(bB[localIdx[eB.Tris[i]]]);
                        AxisAlignedBox3d interBox = intersect_box(in boxA, in boxB);
                        long kA = 0, kB = 0;
                        if (box_nonempty(in interBox)) {
                            if (overlapHits == null) overlapHits = new List<int>(64);
                            overlapHits.Clear();
                            trees[eA.Mesh].Query(interBox, overlapHits);
                            List<int> mTrisA = MeshTriangles[eA.Mesh];
                            for (int i = 0; i < overlapHits.Count; ++i)
                                if (triPlane[mTrisA[overlapHits[i]]] == p) kA++;
                            overlapHits.Clear();
                            trees[eB.Mesh].Query(interBox, overlapHits);
                            List<int> mTrisB = MeshTriangles[eB.Mesh];
                            for (int i = 0; i < overlapHits.Count; ++i)
                                if (triPlane[mTrisB[overlapHits[i]]] == p) kB++;
                        }
                        bool localized = kA * 4 < eA.Tris.Count || kB * 4 < eB.Tris.Count;
                        long estPairs = kA * kB;
                        if (localized && estPairs <= 2L * ((long)eA.Tris.Count + eB.Tris.Count)) {
                            stage5LocalizedPlanesSkipped++;
                            for (int i = 0; i < eA.Tris.Count; ++i) triPlane[eA.Tris[i]] = -1;
                            for (int i = 0; i < eB.Tris.Count; ++i) triPlane[eB.Tris[i]] = -1;
                            continue;
                        }
                    }
                }
                planeRefs[p] = CoplanarPlaneRef.FromTriangle(this, planeLowestTri[p]);
                for (int ei = 0; ei < entries.Count; ++ei)
                    certJobs.Add(new CertEntryJob(p, entries[ei], singleOnPlane));
            }
            if (certJobs.Count == 0)
                return false;

            stage5EntriesCertified = certJobs.Count;
            var certResults = new CertEntryResult[certJobs.Count];
            certify_plane_entries_parallel(certJobs, certResults, planeRefs, boxes, localIdx, meshHasNeighbor, meshActiveTris, compParent, compSize, isProxied);

            for (int j = 0; j < certJobs.Count; ++j) {
                CertEntryResult res = certResults[j];
                if (res.Embedded == false)
                    continue;
                CertEntryJob job = certJobs[j];
                PlaneMeshEntry entry = job.Entry;
                int p = job.Plane;
                int m = entry.Mesh;
                List<int> tris = entry.Tris;
                entry.Embedded = true;
                anyCertified = true;
                for (int i = 0; i < tris.Count; ++i)
                    triCertified[tris[i]] = true;
                if (res.Isolated) {
                    meshIsolatedCertified[m] = true;
                    continue;
                }
                entry.Embedding = res.Embedding;

                // Create one ProxyComponent per large component (|R| >= LinearProxyMinSize) in ascending root order.
                var proxyByRoot = new Dictionary<int, int>();
                for (int i = 0; i < tris.Count; ++i) {
                    int ti = tris[i];
                    if (isProxied[ti] == false)
                        continue;
                    int r = compParent[ti];
                    int pid;
                    if (proxyByRoot.TryGetValue(r, out pid) == false) {
                        pid = proxies.Count;
                        proxyByRoot[r] = pid;
                        proxies.Add(new ProxyComponent {
                            Mesh = m, PlaneIdx = p, Root = r,
                            PlaneMeshTriCount = tris.Count,
                            Triangles = new List<int>(compSize[r]),
                            Box = AxisAlignedBox3d.Empty
                        });
                        if (meshProxies[m] == null)
                            meshProxies[m] = new List<int>(4);
                        meshProxies[m].Add(pid);
                    }
                    ProxyComponent pc = proxies[pid];
                    pc.Triangles.Add(ti);
                    pc.Box.Contain(boxes[m][localIdx[ti]]);
                    proxyOfTri[ti] = pid;
                }
            }

            if (proxies.Count == 0 && anyCertified == false)
                return false;

            // Step 5: Region-Proxy 3D BVH per mesh (reuses Trees[m] when mesh m has no proxies; skips isolated certified sheets).
            var proxyTrees = new TriangleBoxTree[nM];
            var proxyBoxes = new List<AxisAlignedBox3d>[nM];
            var proxyLeafId = new int[nM][]; // >= 0: triangle index ti; < 0: ~proxyId

            for (int m = 0; m < nM; ++m) {
                if (meshIsolatedCertified[m])
                    continue;
                List<int> mp = meshProxies[m];
                if (mp == null || mp.Count == 0) {
                    proxyTrees[m] = trees[m];
                    proxyBoxes[m] = boxes[m];
                    proxyLeafId[m] = null;
                } else {
                    List<int> mtris = MeshTriangles[m];
                    var pboxes = new List<AxisAlignedBox3d>(mtris.Count);
                    var pids = new List<int>(mtris.Count);
                    for (int k = 0; k < mtris.Count; ++k) {
                        int ti = mtris[k];
                        if (triDegenerate[ti] || Culled[ti] || isProxied[ti])
                            continue;
                        pboxes.Add(boxes[m][k]);
                        pids.Add(ti);
                    }
                    for (int i = 0; i < mp.Count; ++i) {
                        int pid = mp[i];
                        pboxes.Add(proxies[pid].Box);
                        pids.Add(~pid);
                    }
                    proxyBoxes[m] = pboxes;
                    proxyLeafId[m] = pids.ToArray();
                    proxyTrees[m] = new TriangleBoxTree(pboxes);
                }
            }

            // Step 6: Proxy pair search (Commit 3: mark active coplanar planes & skip O(n^2) coplanar proxy pairs;
            // deduplicate non-coplanar walks and record non-coplanar cuts on every candidate plane).
            var neededExtra = new bool[nT];
            var planeActive = new bool[nP];
            var activePlaneCuts = new List<int>[nP];
            var activePlaneCutSets = new HashSet<int>[nP];
            var walkTriPlane = new List<TriPlaneKey>();
            var walkTriPlaneSet = new HashSet<TriPlaneKey>();
            var walkPlanePlane = new List<PlanePlaneTask>();
            var walkPlanePlaneMap = new Dictionary<PlanePlaneKey, int>();
            var tmpHits = new List<int>();
            int self = 0;

            void record_cut(int pIdx, int wi)
            {
                if (pIdx < 0)
                    return;
                HashSet<int> set = activePlaneCutSets[pIdx];
                if (set == null) {
                    activePlaneCutSets[pIdx] = set = new HashSet<int>();
                    activePlaneCuts[pIdx] = new List<int>();
                }
                if (set.Add(wi))
                    activePlaneCuts[pIdx].Add(wi);
            }

            int leaf_of(int m, int idx)
            {
                int[] ids = proxyLeafId[m];
                return ids == null ? MeshTriangles[m][idx] : ids[idx];
            }

            // a pair of leaves of one mesh that the filter of handle_pair keeps (not degenerate or culled, not E1, not touch_only)
            void commit_self_leaf(int idA, int idB)
            {
                int pa = triPlane[idA], pb = triPlane[idB];
                int lo = idA < idB ? idA : idB, hi = idA < idB ? idB : idA;
                pairs.Add(((long)lo << 32) | (uint)hi);
                self++;
                if (pa != pb) {
                    if (pa >= 0) record_cut(pa, idB);
                    if (pb >= 0) record_cut(pb, idA);
                }
            }

            void handle_pair(int ma, int idA, int mb, int idB)
            {
                bool sameMesh = ma == mb;
                if (idA >= 0 && idB >= 0) {
                    // Leaf vs Leaf
                    if (triDegenerate[idA] || Culled[idA] || triDegenerate[idB] || Culled[idB])
                        return;
                    int pa = triPlane[idA], pb = triPlane[idB];
                    if (sameMesh) {
                        if (pa >= 0 && pa == pb && triCertified[idA])
                            return; // Theorem E1 certified: touch_only == true
                        if (touch_only(Triangles[idA], Triangles[idB]))
                            return;
                        commit_self_leaf(idA, idB);
                    } else {
                        if (separated(Triangles[idA], Triangles[idB]))
                            return;
                        pairs.Add(((long)idA << 32) | (uint)idB);
                        if (pa != pb) {
                            if (pa >= 0) record_cut(pa, idB);
                            if (pb >= 0) record_cut(pb, idA);
                        }
                    }
                    return;
                }

                if (idA < 0 && idB < 0) {
                    // Proxy vs Proxy
                    int pA = ~idA, pB = ~idB;
                    ProxyComponent cA = proxies[pA], cB = proxies[pB];
                    if (cA.PlaneIdx == cB.PlaneIdx) {
                        if (sameMesh)
                            return; // same certified (m, Pi): Theorem E1 certified touch_only == true
                        // Commit 3: mark plane active and skip O(n^2) cross-mesh coplanar pairs (Passes 2A-2C + coplanar_stack).
                        planeActive[cA.PlaneIdx] = true;
                        return;
                    }
                    // Non-coplanar Proxy vs Proxy: expand small plane-mesh pairs directly via leaf handle_pair
                    // (keyed on PlaneMeshTriCount so all components on a (mesh, plane) pair agree and never mix
                    // expansion with a PlanePlaneTask walk for the same PlanePlaneKey); otherwise deduplicate walk.
                    AxisAlignedBox3d inter = intersect_box(in cA.Box, in cB.Box);
                    if (box_nonempty(in inter) == false)
                        return;
                    if ((long)cA.PlaneMeshTriCount * cB.PlaneMeshTriCount <= SmallProxyPairExpand) {
                        smallProxyPairsExpanded++;
                        List<int> ta = cA.Triangles, tb = cB.Triangles;
                        for (int i = 0; i < ta.Count; ++i) {
                            int ti = ta[i];
                            AxisAlignedBox3d bt = boxes[ma][localIdx[ti]];
                            if (boxes_overlap_3d(in bt, in inter) == false)
                                continue;
                            for (int j = 0; j < tb.Count; ++j) {
                                int tj = tb[j];
                                AxisAlignedBox3d bu = boxes[mb][localIdx[tj]];
                                if (boxes_overlap_3d(in bt, in bu))
                                    handle_pair(ma, ti, mb, tj);
                            }
                        }
                        return;
                    }
                    int rma = ma, rpa = cA.PlaneIdx, rmb = mb, rpb = cB.PlaneIdx;
                    if (sameMesh && rpa > rpb) {
                        int tmp = rpa; rpa = rpb; rpb = tmp;
                    }
                    var ppKey = new PlanePlaneKey(rma, rpa, rmb, rpb);
                    int idx;
                    if (walkPlanePlaneMap.TryGetValue(ppKey, out idx) == false) {
                        walkPlanePlaneMap[ppKey] = walkPlanePlane.Count;
                        walkPlanePlane.Add(new PlanePlaneTask { Key = ppKey, QueryBox = inter });
                    } else {
                        PlanePlaneTask task = walkPlanePlane[idx];
                        task.QueryBox.Contain(inter);
                        walkPlanePlane[idx] = task;
                    }
                    return;
                }

                // Proxy vs Leaf: normalize so proxy is (mp, pid) and leaf is (mw, wi).
                int mp, pid, mw, wi;
                if (idA < 0) {
                    mp = ma; pid = ~idA; mw = mb; wi = idB;
                } else {
                    mp = mb; pid = ~idB; mw = ma; wi = idA;
                }
                if (triDegenerate[wi] || Culled[wi])
                    return;
                ProxyComponent pc = proxies[pid];
                if (triPlane[wi] == pc.PlaneIdx) {
                    if (sameMesh)
                        return; // same certified (m, Pi): Theorem E1 certified touch_only == true
                    // Commit 3: mark plane active, skip O(n) coplanar pairs, and preserve exact needed[wi] for S_nonemb(Pi).
                    planeActive[pc.PlaneIdx] = true;
                    if (triCertified[wi] == false && neededExtra[wi] == false) {
                        AxisAlignedBox3d boxW = boxes[mw][localIdx[wi]];
                        if (any_in_proxy_needed(mp, pid, wi, in boxW, false, trees[mp], proxyOfTri, tmpHits))
                            neededExtra[wi] = true;
                    }
                    return;
                }

                // Non-coplanar Proxy vs Leaf: N-B5 exact needed[wi] for non-certified wi, then deduplicate walk per (wi, mp, pc.PlaneIdx).
                if (triCertified[wi] == false && neededExtra[wi] == false) {
                    AxisAlignedBox3d boxW = boxes[mw][localIdx[wi]];
                    // (#2492, same mesh: a triangle T of the proxy lies in its plane, so where touch_only(T, W) is false, T meets W
                    // in a point of W in the plane; if W does not cross the plane, that point lies in the hull of W's corners in
                    // the plane, and T's box overlaps their box. The query by that box finds every such T, and by W's box (all
                    // of a cone's base around its axis, for every side triangle: quadratic in the degree of the base's hub) also
                    // others, which touch_only rejects: the same answer)
                    int contact = 2;
                    AxisAlignedBox3d boxC = boxW;
                    if (sameMesh && NoProxyContactBoxOnThisThread == false) {
                        contact = plane_contact_box(Triangles[wi], Triangles[pc.Triangles[0]], out boxC);
                        if (contact == 2)
                            boxC = boxW;
                    }
                    if (contact != 0 && any_in_proxy_needed(mp, pid, wi, in boxC, sameMesh, trees[mp], proxyOfTri, tmpHits))
                        neededExtra[wi] = true;
                }
                var tpKey = new TriPlaneKey(wi, mp, pc.PlaneIdx);
                if (walkTriPlaneSet.Add(tpKey))
                    walkTriPlane.Add(tpKey);
            }

            // (#2492) the same-mesh self-join of mesh m when its leaves have a hub (a point of degree >= DefaultHubDegree among
            // them): the pairs of two leaves from the hub-star join of the legacy path (self_pairs_hubs, #2230), which pairs
            // the triangles of a star by MeshStarIntersections instead of by their boxes (all boxes of a star contain the hub,
            // so the box join is quadratic in its degree), then handle_pair's filter for leaves (E1; self_pairs_hubs applies
            // the rest: not degenerate, not touch_only; culled leaves are left out here); and the pairs with a proxy from a
            // query of each proxy's box in the proxy tree. Both cover the box pairs of the tree's self-join exactly once (closed
            // boxes, as SelfPairs), so the pairs and the cuts are those of the self-join, in another order (the cuts are
            // sorted where they are used). False (nothing done) where the hub join is off or no leaf point is a hub.
            bool proxy_self_pairs_hubs(int m)
            {
                if (DisableHubJoinOnThisThread)
                    return false;
                int hubDegree = HubDegreeOverrideOnThisThread > 0 ? Math.Max(2, HubDegreeOverrideOnThisThread) : DefaultHubDegree;
                int[] ids = proxyLeafId[m];
                List<AxisAlignedBox3d> pboxes = proxyBoxes[m];
                int count = pboxes.Count;
                var leaves = new List<int>();
                var leafBoxes = new List<AxisAlignedBox3d>();
                for (int k = 0; k < count; ++k) {
                    int id = ids == null ? MeshTriangles[m][k] : ids[k];
                    if (id < 0 || triDegenerate[id] || Culled[id])
                        continue;
                    leaves.Add(id);
                    leafBoxes.Add(pboxes[k]);
                }
                if (leaves.Count < hubDegree)
                    return false;
                int[] hubPoints, hubIndex;
                int minPt;
                if (find_hubs_in_mesh(leaves, null, leaves.Count, hubDegree, out hubPoints, out hubIndex, out minPt) == false)
                    return false;
                var leafPairs = new List<long>();
                self_pairs_hubs(leaves, null, leafBoxes, hubPoints, hubIndex, minPt, leafPairs);
                ProxySelfJoinHubMeshes++;
                foreach (long e in leafPairs) {
                    int idA = (int)(e >> 32), idB = (int)(e & 0xFFFFFFFF);
                    int pa = triPlane[idA], pb = triPlane[idB];
                    if (pa >= 0 && pa == pb && triCertified[idA])
                        continue; // Theorem E1 certified: touch_only == true
                    commit_self_leaf(idA, idB);
                }
                if (ids != null) {
                    var hits = new List<int>();
                    for (int k = 0; k < count; ++k) {
                        if (ids[k] >= 0)
                            continue;
                        hits.Clear();
                        proxyTrees[m].Query(pboxes[k], hits);   // (in an order that depends only on the tree)
                        foreach (int j in hits) {
                            // (each pair once: a proxy pairs with every leaf, and with the proxies after it)
                            if (j == k || (ids[j] < 0 && j < k))
                                continue;
                            int lo = j < k ? j : k, hi = j < k ? k : j;
                            handle_pair(m, ids[lo], m, ids[hi]);
                        }
                    }
                }
                return true;
            }

            // Same-mesh proxy pairs
            var selfBoxPairs = new List<Index2i>();
            var queryHits = new List<int>();
            for (int m = 0; m < nM; ++m) {
                if (proxyBoxes[m] == null)
                    continue;
                int count = proxyBoxes[m].Count;
                if (count < 2)
                    continue;
                if (skip_self_pairs(m)) {
                    SkippedSelfJoins++;
                    continue;
                }
                if (SelfJoin && proxy_self_pairs_hubs(m))
                    continue;
                if (SelfJoin && ParallelProxySelfJoin) {
                    // the tasks in parallel: each keeps, in its box-pair order, the pairs of leaves that handle_pair's filter keeps
                    // and the pairs with a proxy (whose handling writes shared state); then, serially in task order, the kept
                    // pairs are committed and the others handled, so every side effect comes in the order of the serial loop (#2313)
                    List<long>[] found = proxy_self_pairs_parallel(proxyTrees[m], proxyLeafId[m], MeshTriangles[m], triPlane, triCertified);
                    foreach (List<long> list in found) {
                        if (list == null)
                            continue;
                        foreach (long e in list) {
                            int idA = (int)(e >> 32), idB = (int)(e & 0xFFFFFFFF);
                            if (idA >= 0 && idB >= 0)
                                commit_self_leaf(idA, idB);
                            else
                                handle_pair(m, idA, m, idB);
                        }
                    }
                } else if (SelfJoin) {
                    List<Index2i> tasks = proxyTrees[m].SelfPairTasks(SelfJoinTasks);
                    for (int t = 0; t < tasks.Count; ++t) {
                        selfBoxPairs.Clear();
                        proxyTrees[m].SelfPairs(tasks[t], selfBoxPairs);
                        for (int i = 0; i < selfBoxPairs.Count; ++i) {
                            Index2i bp = selfBoxPairs[i];
                            int la = bp.a < bp.b ? bp.a : bp.b;
                            int lb = bp.a < bp.b ? bp.b : bp.a;
                            handle_pair(m, leaf_of(m, la), m, leaf_of(m, lb));
                        }
                    }
                } else {
                    for (int ka = 0; ka < count; ++ka) {
                        queryHits.Clear();
                        proxyTrees[m].Query(proxyBoxes[m][ka], queryHits);
                        for (int i = 0; i < queryHits.Count; ++i) {
                            int kb = queryHits[i];
                            if (kb <= ka)
                                continue;
                            handle_pair(m, leaf_of(m, ka), m, leaf_of(m, kb));
                        }
                    }
                }
            }

            // Cross-mesh proxy pairs (ma < mb)
            for (int ma = 0; ma < nM; ++ma) {
                if (proxyBoxes[ma] == null || proxyBoxes[ma].Count == 0)
                    continue;
                near.Clear();
                meshTree.Query(meshBoxes[ma], near);
                for (int ni = 0; ni < near.Count; ++ni) {
                    int mb = near[ni];
                    if (mb <= ma || proxyBoxes[mb] == null || proxyBoxes[mb].Count == 0)
                        continue;
                    List<AxisAlignedBox3d> boxesA = proxyBoxes[ma];
                    TriangleBoxTree treeB = proxyTrees[mb];
                    for (int ka = 0; ka < boxesA.Count; ++ka) {
                        int idA = leaf_of(ma, ka);
                        queryHits.Clear();
                        treeB.Query(boxesA[ka], queryHits);
                        for (int j = 0; j < queryHits.Count; ++j)
                            handle_pair(ma, idA, mb, leaf_of(mb, queryHits[j]));
                    }
                }
            }

            // Step 4b: lazily build CoplanarRegionIndex only for certified (m, p) entries actually needed by
            // walkTriPlane, walkPlanePlane, or active coplanar planes (planeActive[p] == true).
            for (int i = 0; i < walkTriPlane.Count; ++i) {
                TriPlaneKey k = walkTriPlane[i];
                find_plane_mesh(planeEntries[k.Plane], k.Mesh).NeedsIndex = true;
            }
            for (int i = 0; i < walkPlanePlane.Count; ++i) {
                PlanePlaneKey k = walkPlanePlane[i].Key;
                find_plane_mesh(planeEntries[k.PlaneA], k.MeshA).NeedsIndex = true;
                find_plane_mesh(planeEntries[k.PlaneB], k.MeshB).NeedsIndex = true;
            }
            int activePlaneCount = 0;
            for (int p = 0; p < nP; ++p) {
                if (planeActive[p] == false)
                    continue;
                activePlaneCount++;
                List<PlaneMeshEntry> entries = planeEntries[p];
                for (int ei = 0; ei < entries.Count; ++ei) {
                    if (entries[ei].Embedded)
                        entries[ei].NeedsIndex = true;
                }
            }

            var indexJobs = new List<CertEntryJob>();
            for (int p = 0; p < nP; ++p) {
                List<PlaneMeshEntry> entries = planeEntries[p];
                if (entries == null)
                    continue;
                for (int ei = 0; ei < entries.Count; ++ei) {
                    PlaneMeshEntry entry = entries[ei];
                    if (entry.NeedsIndex)
                        indexJobs.Add(new CertEntryJob(p, entry, false));
                    else
                        entry.Embedding = default;
                }
            }
            if (indexJobs.Count > 0) {
                if (ReverseLazyIndexBuildOrderForTests)
                    indexJobs.Reverse();
                var indexResults = new CertEntryResult[indexJobs.Count];
                certify_plane_entries_parallel(indexJobs, indexResults, null, null, null, null, null, null, null, isProxied);
                bool anyIndexFailed = false;
                for (int j = 0; j < indexJobs.Count; ++j) {
                    PlaneMeshEntry entry = indexJobs[j].Entry;
                    entry.Embedding = default;
                    if (indexResults[j].Index == null) {
                        anyIndexFailed = true;
                        break;
                    }
                    entry.Index = indexResults[j].Index;
                }
                if (anyIndexFailed) {
                    // Defensive fallback: if any required lazy CoplanarTrapMap exceeds DefaultMaxSeedAttempts (4),
                    // clear partial Stage 5 pairs and fall back deterministically to the legacy pair search.
                    pairs.Clear();
                    selfCount = 0;
                    extraNeeded = null;
                    extraPoints = null;
                    extraCrossTouches = null;
                    extraPointTouches = null;
                    extraIntersecting = 0;
                    state = null;
                    return false;
                }
                stage5IndicesBuilt = indexJobs.Count;
            }

            // Execute deduplicated non-coplanar walks in parallel chunks and merge serially in ascending task order.
            var extraPts = new List<Index2i>();
            List<Index2i> extraCross = null, extraPtTouch = null;
            int extraInter = 0;
            void merge_walk_chunks(WalkChunkResult[] chunks)
            {
                for (int c = 0; c < chunks.Length; ++c) {
                    WalkChunkResult cr = chunks[c];
                    if (cr == null)
                        continue;
                    if (cr.Pairs != null) {
                        for (int j = 0; j < cr.Pairs.Count; ++j)
                            pairs.Add(cr.Pairs[j]);
                    }
                    if (cr.Cuts != null) {
                        for (int j = 0; j < cr.Cuts.Count; ++j)
                            record_cut(cr.Cuts[j].a, cr.Cuts[j].b);
                    }
                    if (cr.ExtraPts != null) {
                        for (int j = 0; j < cr.ExtraPts.Count; ++j)
                            extraPts.Add(cr.ExtraPts[j]);
                    }
                    if (cr.ExtraCrossTouches != null) {
                        var dst = extraCross ?? (extraCross = new List<Index2i>());
                        for (int j = 0; j < cr.ExtraCrossTouches.Count; ++j)
                            dst.Add(cr.ExtraCrossTouches[j]);
                    }
                    if (cr.ExtraPointTouches != null) {
                        var dst = extraPtTouch ?? (extraPtTouch = new List<Index2i>());
                        for (int j = 0; j < cr.ExtraPointTouches.Count; ++j)
                            dst.Add(cr.ExtraPointTouches[j]);
                    }
                    self += cr.Self;
                    extraInter += cr.ExtraInter;
                }
            }
            if (walkTriPlane.Count > 0)
                merge_walk_chunks(run_tri_plane_walks_parallel(walkTriPlane, planeRefs, planeEntries, boxes, localIdx, triPlane, isProxied));
            if (walkPlanePlane.Count > 0)
                merge_walk_chunks(run_plane_plane_walks_parallel(walkPlanePlane, planeRefs, planeEntries, isProxied));

            if (activePlaneCount > 0) {
                var activePlanes = new ActivePlaneState[activePlaneCount];
                int ap = 0;
                for (int p = 0; p < nP; ++p) {
                    if (planeActive[p] == false)
                        continue;
                    activePlanes[ap++] = new ActivePlaneState {
                        LowestTri = planeLowestTri[p],
                        Ref = planeRefs[p],
                        Entries = planeEntries[p].ToArray(),
                        Cuts = activePlaneCuts[p]
                    };
                }
                state = new LinearCoplanarState {
                    CompParent = compParent,
                    TriCertified = triCertified,
                    LocalIdx = localIdx,
                    Boxes = boxes,
                    ActivePlanes = activePlanes
                };
            }

            selfCount = self;
            extraNeeded = neededExtra;
            extraPoints = extraPts.Count > 0 ? extraPts : null;
            extraCrossTouches = extraCross;
            extraPointTouches = extraPtTouch;
            extraIntersecting = extraInter;
            return true;
        }

        // Unify planeRep for every triangle on an active coplanar plane so CanonicalPlane keys match across layers.
        void apply_active_plane_reps(LinearCoplanarState st, int[] rep)
        {
            ActivePlaneState[] planes = st.ActivePlanes;
            for (int ap = 0; ap < planes.Length; ++ap) {
                ActivePlaneState ps = planes[ap];
                int lo = ps.LowestTri;
                PlaneMeshEntry[] entries = ps.Entries;
                for (int ei = 0; ei < entries.Length; ++ei) {
                    List<int> tris = entries[ei].Tris;
                    for (int i = 0; i < tris.Count; ++i)
                        rep[tris[i]] = lo;
                }
            }
        }

        // Populate exact RegionOf, regionClipped = true, and flatMask for every certified (m, p) on an active plane.
        void apply_certified_regions(LinearCoplanarState st)
        {
            ActivePlaneState[] planes = st.ActivePlanes;
            for (int ap = 0; ap < planes.Length; ++ap) {
                PlaneMeshEntry[] entries = planes[ap].Entries;
                for (int ei = 0; ei < entries.Length; ++ei) {
                    PlaneMeshEntry entry = entries[ei];
                    if (entry.Embedded == false)
                        continue;
                    List<int> tris = entry.Tris;
                    CoplanarEmbeddingResult emb = entry.Index.Embedding;
                    var edgeFlatByKey = new Dictionary<long, bool>(emb.Edges.Count * 2, EdgeKeyComparer.Instance);
                    for (int e = 0; e < emb.Edges.Count; ++e) {
                        CoplanarEdge ce = emb.Edges[e];
                        edgeFlatByKey[EdgeKey(ce.P, ce.Q)] = ce.IsFlat;
                    }
                    for (int i = 0; i < tris.Count; ++i) {
                        int ti = tris[i];
                        int r = st.CompParent[ti];
                        RegionOf[ti] = r;
                        regionClipped[r] = true;
                        byte mask = 0;
                        Index3i c = triCorners[ti];
                        for (int k = 0; k < 3; ++k) {
                            if (edgeFlatByKey[EdgeKey(c[k], c[(k + 1) % 3])])
                                mask |= (byte)(1 << k);
                        }
                        flatMask[ti] = mask;
                    }
                }
            }
        }

        // ---- Stage 5 Commit 3: Step 8 Passes 2A, 2B, 2C and ActiveCoplanarData ----

        struct RealCoplanarSeg
        {
            public int P, Q;
            public int Line;
            public int OwnerTri;
            public int OwnerMesh;
            public bool IsNonCoplanar;
            public AxisAlignedBox3d Box;
        }

        struct SegCarrier
        {
            public int Tri;
            public int P, Q;
        }

        static AxisAlignedBox3d edge_input_box(InputTriangle t, int k)
        {
            Vector3d a = k == 0 ? t.V0 : (k == 1 ? t.V1 : t.V2);
            Vector3d b = k == 0 ? t.V1 : (k == 1 ? t.V2 : t.V0);
            return new AxisAlignedBox3d(
                new Vector3d(linear_min_d(a.x, b.x), linear_min_d(a.y, b.y), linear_min_d(a.z, b.z)),
                new Vector3d(linear_max_d(a.x, b.x), linear_max_d(a.y, b.y), linear_max_d(a.z, b.z)));
        }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static bool boxes_overlap_3d(in AxisAlignedBox3d a, in AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x
                && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y
                && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }

        internal static void MergeSortInts(List<int> a, int[] buf, int lo, int hi)
        {
            if (hi - lo <= 1)
                return;
            int mid = lo + ((hi - lo) >> 1);
            MergeSortInts(a, buf, lo, mid);
            MergeSortInts(a, buf, mid, hi);
            int i = lo, j = mid, k = lo;
            while (i < mid && j < hi) {
                if (a[i] <= a[j]) buf[k++] = a[i++];
                else buf[k++] = a[j++];
            }
            while (i < mid) buf[k++] = a[i++];
            while (j < hi) buf[k++] = a[j++];
            for (int p = lo; p < hi; ++p) a[p] = buf[p];
        }

        void merge_sort_points_along(int[] pts, int[] buf, int lo, int hi, in Direction d)
        {
            if (hi - lo <= 1)
                return;
            int mid = lo + ((hi - lo) >> 1);
            merge_sort_points_along(pts, buf, lo, mid, in d);
            merge_sort_points_along(pts, buf, mid, hi, in d);
            int i = lo, j = mid, k = lo;
            while (i < mid && j < hi) {
                int c = compare_along(in d, pts[i], pts[j]);
                if (c < 0 || (c == 0 && pts[i] <= pts[j]))
                    buf[k++] = pts[i++];
                else
                    buf[k++] = pts[j++];
            }
            while (i < mid) buf[k++] = pts[i++];
            while (j < hi) buf[k++] = pts[j++];
            for (int p = lo; p < hi; ++p) pts[p] = buf[p];
        }

        // Exact closed-triangle clip of segment [p, q] (on line) into triangle t (identical geometry to clip_into).
        bool clip_segment_to_tri(InputTriangle t, int p, int q, int line, bool isNonCoplanar, out int lo, out int hi, out bool isSeg)
        {
            lo = -1; hi = -1; isSeg = false;
            var cands = new List<int>(4);
            if (inside(t, p)) cands.Add(p);
            if (inside(t, q)) cands.Add(q);
            Direction d = line_direction(t, PlaneOf(line));
            for (int k = 0; k < 3; ++k) {
                int ci = t.Corners[k], cj = t.Corners[(k + 1) % 3];
                int o1 = Orient(t, p, q, ci), o2 = Orient(t, p, q, cj);
                if (o1 == 0 && between(in d, p, q, ci))
                    cands.Add(ci);
                if (o1 * o2 < 0) {
                    int o3 = Orient(t, ci, cj, p), o4 = Orient(t, ci, cj, q);
                    if (o3 * o4 < 0) {
                        cands.Add(isNonCoplanar
                            ? EdgePlanePointImplicit(ci, cj, line)
                            : SegmentsPointImplicit(p, q, ci, cj, t.Axis));
                    }
                }
            }
            if (cands.Count == 0)
                return false;
            min_max(cands, in d, out lo, out hi);
            isSeg = compare_along(in d, lo, hi) != 0;
            return true;
        }

        static bool axis_bounds_finite(double lo, double hi)
        {
            double s = lo + hi;
            return double.IsNaN(lo) == false && double.IsInfinity(lo) == false
                && double.IsNaN(hi) == false && double.IsInfinity(hi) == false
                && double.IsNaN(s) == false && double.IsInfinity(s) == false;
        }

        bool tri_grid_box(InputTriangle t, out AxisAlignedBox3d gbox)
        {
            double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, z0 = double.PositiveInfinity;
            double x1 = double.NegativeInfinity, y1 = double.NegativeInfinity, z1 = double.NegativeInfinity;
            Index3i c = t.Corners;
            for (int k = 0; k < 3; ++k) {
                int id = c[k];
                Vector3d v = Approx(id);
                double e = ApproxError(id), lo, hi;
                ExactMeshBoolean.widened(v.x, e, out lo, out hi); x0 = linear_min_d(x0, lo); x1 = linear_max_d(x1, hi);
                ExactMeshBoolean.widened(v.y, e, out lo, out hi); y0 = linear_min_d(y0, lo); y1 = linear_max_d(y1, hi);
                ExactMeshBoolean.widened(v.z, e, out lo, out hi); z0 = linear_min_d(z0, lo); z1 = linear_max_d(z1, hi);
            }
            gbox = new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));
            return axis_bounds_finite(x0, x1) && axis_bounds_finite(y0, y1) && axis_bounds_finite(z0, z1);
        }

        // Defensive widening via ExactMeshBoolean.widened matches piece_box/tri_grid_box (input triangle corners
        // have ApproxError == 0, so an unwidened mutant on these corners is benign).
        bool tris_grid_box(List<int> tris, out AxisAlignedBox3d gbox)
        {
            double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, z0 = double.PositiveInfinity;
            double x1 = double.NegativeInfinity, y1 = double.NegativeInfinity, z1 = double.NegativeInfinity;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i c = triCorners[tris[i]];
                for (int k = 0; k < 3; ++k) {
                    int id = c[k];
                    Vector3d v = Approx(id);
                    double e = ApproxError(id), lo, hi;
                    ExactMeshBoolean.widened(v.x, e, out lo, out hi); x0 = linear_min_d(x0, lo); x1 = linear_max_d(x1, hi);
                    ExactMeshBoolean.widened(v.y, e, out lo, out hi); y0 = linear_min_d(y0, lo); y1 = linear_max_d(y1, hi);
                    ExactMeshBoolean.widened(v.z, e, out lo, out hi); z0 = linear_min_d(z0, lo); z1 = linear_max_d(z1, hi);
                }
            }
            gbox = new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));
            return axis_bounds_finite(x0, x1) && axis_bounds_finite(y0, y1) && axis_bounds_finite(z0, z1);
        }

        readonly struct TriSegWrite
        {
            public readonly int Tri;
            public readonly Segment Seg;

            public TriSegWrite(int tri, Segment seg)
            {
                Tri = tri;
                Seg = seg;
            }
        }

        sealed class PassChunkResult
        {
            public List<TriSegWrite> Segs;
            public List<Index2i> Pts;
        }

        sealed class PassWorkerScratch
        {
            public readonly CoplanarWalkScratch Walk = new CoplanarWalkScratch();
            public readonly List<int> SplitPts = new List<int>(16);
            public readonly List<SegCarrier> Carriers = new List<SegCarrier>(16);
            public readonly List<int> CertHits = new List<int>(16);
            public int[] CertHitsBuf;
            public readonly List<int> TmpHits = new List<int>(16);
            public int[] SpArr;
            public int[] SpBuf;
        }

        readonly struct Pass2CTask
        {
            public readonly int Vertex;
            public readonly int MeshB;
            public readonly bool CheckNonEmb;

            public Pass2CTask(int vertex, int meshB, bool checkNonEmb)
            {
                Vertex = vertex;
                MeshB = meshB;
                CheckNonEmb = checkNonEmb;
            }
        }

        sealed class Pass2CWorkerScratch
        {
            public readonly List<int> CertHits = new List<int>(16);
            public int[] CertHitsBuf;
            public readonly List<int> TmpHits = new List<int>(16);
        }

        PassChunkResult[] run_pass2ab_parallel(
            List<RealCoplanarSeg> realSegs,
            List<PlaneMeshEntry> certEntries,
            TriangleBoxTree certInputTree,
            TriangleBoxTree nonEmbInputTree,
            List<int> nonEmbTris,
            bool[] triCertified)
        {
            const int ChunkSize = 16;
            int n = realSegs.Count;
            int nChunks = (n + ChunkSize - 1) / ChunkSize;
            var chunkResults = new PassChunkResult[nChunks];

            void run_chunk(int c, PassWorkerScratch ws)
            {
                int start = c * ChunkSize;
                int end = start + ChunkSize;
                if (end > n) end = n;
                List<TriSegWrite> localSegs = null;
                List<Index2i> localPts = null;
                List<int> splitPts = ws.SplitPts;
                List<SegCarrier> carriers = ws.Carriers;
                List<int> certHits = ws.CertHits;
                List<int> tmpHits = ws.TmpHits;

                void walk_cert_entry(in RealCoplanarSeg seg, int ci)
                {
                    PlaneMeshEntry entry = certEntries[ci];
                    int m = entry.Mesh;
                    if (seg.IsNonCoplanar == false && m == seg.OwnerMesh)
                        return;
                    entry.Index.WalkSegmentInto(seg.P, seg.Q, in seg.Box, ws.Walk, needVertexEvents: false);
                    List<int> vis = ws.Walk.VisitedList;
                    for (int j = 0; j < vis.Count; ++j) {
                        int ti = vis[j];
                        InputTriangle T = Triangles[ti];
                        if (seg.IsNonCoplanar == false) {
                            if (PreDecideCoplanar && meets_only_at_shared(T, Triangles[seg.OwnerTri]))
                                continue;
                            int lo, hi; bool isSeg;
                            if (clip_segment_to_tri(T, seg.P, seg.Q, seg.Line, false, out lo, out hi, out isSeg) == false)
                                continue;
                            splitPts.Add(lo);
                            if (isSeg) {
                                splitPts.Add(hi);
                                (localSegs ?? (localSegs = new List<TriSegWrite>())).Add(new TriSegWrite(ti, new Segment(lo, hi, seg.Line)));
                                carriers.Add(new SegCarrier { Tri = ti, P = lo, Q = hi });
                            } else {
                                (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(ti, lo));
                            }
                        } else {
                            bool sameMesh = m == seg.OwnerMesh;
                            if (sameMesh && touch_only(T, Triangles[seg.OwnerTri]) && !shares_edge(T, Triangles[seg.OwnerTri]))
                                continue;   // (a shared edge is not skipped: #3165)
                            int lo, hi; bool isSeg;
                            if (clip_segment_to_tri(T, seg.P, seg.Q, seg.Line, true, out lo, out hi, out isSeg) == false)
                                continue;
                            splitPts.Add(lo);
                            if (isSeg) {
                                splitPts.Add(hi);
                                carriers.Add(new SegCarrier { Tri = ti, P = lo, Q = hi });
                            }
                        }
                    }
                }

                for (int si = start; si < end; ++si) {
                    RealCoplanarSeg s = realSegs[si];
                    splitPts.Clear();
                    carriers.Clear();

                    // N-S3: register owner coplanar triangle as carrier so it receives split points from other layers' flat edges.
                    if (s.IsNonCoplanar == false)
                        carriers.Add(new SegCarrier { Tri = s.OwnerTri, P = s.P, Q = s.Q });

                    // Walk s across every certified E(m, p) whose box meets s.Box (including m == OwnerMesh for non-coplanar cuts, B4).
                    if (certInputTree != null) {
                        certHits.Clear();
                        certInputTree.Query(s.Box, certHits);
                        if (certHits.Count > 1) {
                            if (ws.CertHitsBuf == null || ws.CertHitsBuf.Length < certHits.Count)
                                ws.CertHitsBuf = new int[Math.Max(certHits.Count, ws.CertHitsBuf == null ? 16 : ws.CertHitsBuf.Length * 2)];
                            MergeSortInts(certHits, ws.CertHitsBuf, 0, certHits.Count);
                        }
                        for (int h = 0; h < certHits.Count; ++h)
                            walk_cert_entry(in s, certHits[h]);
                    } else {
                        for (int ci = 0; ci < certEntries.Count; ++ci) {
                            if (boxes_overlap_3d(in certEntries[ci].Box, in s.Box))
                                walk_cert_entry(in s, ci);
                        }
                    }

                    // Against S_nonemb(p): clip coplanar sides from certified meshes into S_nonemb(p), and collect carriers/splitPts.
                    if (nonEmbInputTree != null) {
                        tmpHits.Clear();
                        nonEmbInputTree.Query(s.Box, tmpHits);
                        bool ownerCertified = s.IsNonCoplanar == false && triCertified[s.OwnerTri];
                        for (int j = 0; j < tmpHits.Count; ++j) {
                            int ui = nonEmbTris[tmpHits[j]];
                            if (ui == s.OwnerTri)
                                continue;
                            InputTriangle U = Triangles[ui];
                            if (s.IsNonCoplanar == false) {
                                if (triMesh[ui] == s.OwnerMesh) {
                                    if (touch_only(U, Triangles[s.OwnerTri]))
                                        continue;
                                } else if (PreDecideCoplanar && meets_only_at_shared(U, Triangles[s.OwnerTri])) {
                                    continue;
                                }
                                int lo, hi; bool isSeg;
                                if (clip_segment_to_tri(U, s.P, s.Q, s.Line, false, out lo, out hi, out isSeg) == false)
                                    continue;
                                splitPts.Add(lo);
                                if (isSeg) {
                                    splitPts.Add(hi);
                                    if (ownerCertified)
                                        (localSegs ?? (localSegs = new List<TriSegWrite>())).Add(new TriSegWrite(ui, new Segment(lo, hi, s.Line)));
                                    carriers.Add(new SegCarrier { Tri = ui, P = lo, Q = hi });
                                } else if (ownerCertified) {
                                    (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(ui, lo));
                                }
                            } else {
                                if (triMesh[ui] == s.OwnerMesh && touch_only(U, Triangles[s.OwnerTri]) && !shares_edge(U, Triangles[s.OwnerTri]))
                                    continue;   // (a shared edge is not skipped: #3165, the same rule as the carrier walk above; no input found where it matters here, 872 variants and 6000 random lattice cases give identical output)
                                int lo, hi; bool isSeg;
                                if (clip_segment_to_tri(U, s.P, s.Q, s.Line, true, out lo, out hi, out isSeg) == false)
                                    continue;
                                splitPts.Add(lo);
                                if (isSeg) {
                                    splitPts.Add(hi);
                                    carriers.Add(new SegCarrier { Tri = ui, P = lo, Q = hi });
                                }
                            }
                        }
                    }

                    // Pass 2B: sort & deduplicate splitPts along s's direction d, and distribute to all carriers of s.
                    if (splitPts.Count == 0 || carriers.Count == 0)
                        continue;
                    ExactPoint3 ep = Exact(s.P), eq = Exact(s.Q);
                    var ds = new Direction(
                        eq.X * ep.W - ep.X * eq.W,
                        eq.Y * ep.W - ep.Y * eq.W,
                        eq.Z * ep.W - ep.Z * eq.W);
                    int nSp = splitPts.Count;
                    if (ws.SpArr == null || ws.SpArr.Length < nSp) {
                        int cap = Math.Max(nSp, ws.SpArr == null ? 16 : ws.SpArr.Length * 2);
                        ws.SpArr = new int[cap];
                        ws.SpBuf = new int[cap];
                    }
                    int[] spArr = ws.SpArr;
                    for (int j = 0; j < nSp; ++j) spArr[j] = splitPts[j];
                    if (nSp > 1)
                        merge_sort_points_along(spArr, ws.SpBuf, 0, nSp, in ds);
                    int uCount = 1;
                    for (int j = 1; j < nSp; ++j) {
                        if (compare_along(in ds, spArr[uCount - 1], spArr[j]) != 0)
                            spArr[uCount++] = spArr[j];
                    }
                    for (int j = 0; j < carriers.Count; ++j) {
                        SegCarrier cr = carriers[j];
                        int cLo = cr.P, cHi = cr.Q;
                        if (compare_along(in ds, cLo, cHi) > 0) {
                            int tmp = cLo; cLo = cHi; cHi = tmp;
                        }
                        int loIdx = 0, hiIdx = uCount;
                        while (loIdx < hiIdx) {
                            int mid = loIdx + ((hiIdx - loIdx) >> 1);
                            if (compare_along(in ds, spArr[mid], cLo) < 0)
                                loIdx = mid + 1;
                            else
                                hiIdx = mid;
                        }
                        while (loIdx < uCount && compare_along(in ds, spArr[loIdx], cHi) <= 0) {
                            (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(cr.Tri, spArr[loIdx]));
                            loIdx++;
                        }
                    }
                }

                // Allocation-only elision: an empty chunk merges as a no-op.
                // Stryker disable once Statement
                if (localSegs != null || localPts != null) {
                    chunkResults[c] = new PassChunkResult {
                        Segs = localSegs,
                        Pts = localPts
                    };
                }
            }

            if (nChunks > 1) {
                stage5ParallelDispatches++;
                gParallel.ForRange(nChunks, () => new PassWorkerScratch(), run_chunk);
            } else {
                run_chunk(0, new PassWorkerScratch());
            }
            return chunkResults;
        }

        List<Index2i>[] run_pass2c_parallel(
            List<Pass2CTask> tasks,
            List<PlaneMeshEntry> certEntries,
            List<int> certMeshes,
            List<CoplanarTrapMap> certMaps,
            TriangleBoxTree certInputTree,
            TriangleBoxTree nonEmbInputTree,
            List<int> nonEmbTris)
        {
            const int ChunkSize = 32;
            int n = tasks.Count;
            int nChunks = (n + ChunkSize - 1) / ChunkSize;
            var chunkPts = new List<Index2i>[nChunks];

            bool is_shared_flat_edge(int ta, int tb)
            {
                byte fma = flatMask[ta];
                if (fma == 0)
                    return false;
                Index3i ca = triCorners[ta];
                Index3i cb = triCorners[tb];
                for (int k = 0; k < 3; ++k) {
                    if ((fma & (1 << k)) == 0)
                        continue;
                    int ea = ca[k], eb = ca[(k + 1) % 3];
                    bool hasA = ea == cb.a || ea == cb.b || ea == cb.c;
                    bool hasB = eb == cb.a || eb == cb.b || eb == cb.c;
                    if (hasA && hasB)
                        return true;
                }
                return false;
            }

            void run_chunk(int c, Pass2CWorkerScratch ws)
            {
                int start = c * ChunkSize;
                int end = start + ChunkSize;
                if (end > n) end = n;
                List<Index2i> localPts = null;
                List<int> certHits = ws.CertHits;
                List<int> tmpHits = ws.TmpHits;

                for (int i = start; i < end; ++i) {
                    Pass2CTask t = tasks[i];
                    int v = t.Vertex, mB = t.MeshB;
                    Vector3d vp = inputCoords[v];
                    var vBox = new AxisAlignedBox3d(vp, vp);

                    if (certInputTree != null) {
                        certHits.Clear();
                        certInputTree.Query(vBox, certHits);
                        if (certHits.Count > 1) {
                            if (ws.CertHitsBuf == null || ws.CertHitsBuf.Length < certHits.Count)
                                ws.CertHitsBuf = new int[Math.Max(certHits.Count, ws.CertHitsBuf == null ? 16 : ws.CertHitsBuf.Length * 2)];
                            MergeSortInts(certHits, ws.CertHitsBuf, 0, certHits.Count);
                        }
                        for (int h = 0; h < certHits.Count; ++h) {
                            int ca = certHits[h];
                            if (certMeshes[ca] == mB)
                                continue;
                            TrapLocation loc = certMaps[ca].Locate(this, v);
                            if (loc.Kind == TrapLocationKind.Edge && loc.TriA >= 0 && loc.TriB >= 0 && is_shared_flat_edge(loc.TriA, loc.TriB)) {
                                (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(loc.TriA, v));
                                localPts.Add(new Index2i(loc.TriB, v));
                            }
                        }
                    } else {
                        for (int ca = 0; ca < certEntries.Count; ++ca) {
                            if (certMeshes[ca] == mB)
                                continue;
                            if (boxes_overlap_3d(in certEntries[ca].Box, in vBox) == false)
                                continue;
                            TrapLocation loc = certMaps[ca].Locate(this, v);
                            if (loc.Kind == TrapLocationKind.Edge && loc.TriA >= 0 && loc.TriB >= 0 && is_shared_flat_edge(loc.TriA, loc.TriB)) {
                                (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(loc.TriA, v));
                                localPts.Add(new Index2i(loc.TriB, v));
                            }
                        }
                    }

                    if (t.CheckNonEmb && nonEmbInputTree != null) {
                        tmpHits.Clear();
                        nonEmbInputTree.Query(vBox, tmpHits);
                        for (int j = 0; j < tmpHits.Count; ++j) {
                            int ui = nonEmbTris[tmpHits[j]];
                            if (triMesh[ui] == mB || regionClipped[RegionOf[ui]] == false)
                                continue;
                            byte fm = flatMask[ui];
                            if (fm == 0)
                                continue;
                            InputTriangle U = Triangles[ui];
                            Index3i uc = U.Corners;
                            for (int k = 0; k < 3; ++k) {
                                if ((fm & (1 << k)) == 0)
                                    continue;
                                int a = uc[k], b = uc[(k + 1) % 3];
                                if (v != a && v != b && Orient(U, a, b, v) == 0) {
                                    Direction de = line_direction(U, PlaneOf(4 * ui + 1 + k));
                                    if (between(in de, a, b, v))
                                        (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(ui, v));
                                }
                            }
                        }
                    }
                }

                chunkPts[c] = localPts;
            }

            if (nChunks > 1) {
                stage5ParallelDispatches++;
                gParallel.ForRange(nChunks, () => new Pass2CWorkerScratch(), run_chunk);
            } else {
                run_chunk(0, new Pass2CWorkerScratch());
            }
            return chunkPts;
        }

        void run_active_coplanar_passes(LinearCoplanarState st)
        {
            int nT = Triangles.Count;
            var triActivePlane = new int[nT];
            for (int ti = 0; ti < nT; ++ti) triActivePlane[ti] = -1;
            ActivePlaneState[] activePlanes = st.ActivePlanes;
            var lookups = new ActivePlaneLookup[activePlanes.Length];
            if (KeepCandidatePairs)
                ActivePlaneCutLists = new int[activePlanes.Length][];

            for (int apIdx = 0; apIdx < activePlanes.Length; ++apIdx) {
                ActivePlaneState ps = activePlanes[apIdx];
                CoplanarPlaneRef pr = ps.Ref;
                PlaneMeshEntry[] entries = ps.Entries;

                // Partition meshes on active plane into certified vs non-embedded (S_nonemb(p)).
                var certEntries = new List<PlaneMeshEntry>();
                var certMeshes = new List<int>();
                var certMaps = new List<CoplanarTrapMap>();
                var certEmbs = new List<CoplanarEmbeddingResult>();
                var certInputBoxes = new List<AxisAlignedBox3d>();
                var certGridBoxes = new List<AxisAlignedBox3d>();
                var certGridIndices = new List<int>();
                var certFallback = new List<int>();
                var nonEmbTris = new List<int>();
                var nonEmbInputBoxes = new List<AxisAlignedBox3d>();
                var nonEmbGridTris = new List<int>();
                var nonEmbGridBoxes = new List<AxisAlignedBox3d>();
                var nonEmbFallback = new List<int>();

                for (int ei = 0; ei < entries.Length; ++ei) {
                    PlaneMeshEntry entry = entries[ei];
                    int m = entry.Mesh;
                    List<int> tris = entry.Tris;
                    for (int i = 0; i < tris.Count; ++i)
                        triActivePlane[tris[i]] = apIdx;
                    if (entry.Embedded) {
                        int ci = certEntries.Count;
                        CoplanarRegionIndex idx = entry.Index;
                        certEntries.Add(entry);
                        certMeshes.Add(m);
                        certMaps.Add(idx.TrapMap);
                        certEmbs.Add(idx.Embedding);
                        certInputBoxes.Add(entry.Box);
                        AxisAlignedBox3d cgbox;
                        if (tris_grid_box(tris, out cgbox)) {
                            certGridBoxes.Add(cgbox);
                            certGridIndices.Add(ci);
                        } else {
                            certFallback.Add(ci);
                        }
                    } else {
                        for (int i = 0; i < tris.Count; ++i) {
                            int ti = tris[i];
                            nonEmbTris.Add(ti);
                            nonEmbInputBoxes.Add(st.Boxes[m][st.LocalIdx[ti]]);
                            AxisAlignedBox3d gbox;
                            if (tri_grid_box(Triangles[ti], out gbox)) {
                                nonEmbGridTris.Add(ti);
                                nonEmbGridBoxes.Add(gbox);
                            } else {
                                nonEmbFallback.Add(ti);
                            }
                        }
                    }
                }

                TriangleBoxTree certInputTree = certEntries.Count > 8 ? new TriangleBoxTree(certInputBoxes) : null;
                TriangleBoxTree certGridTree = certGridBoxes.Count > 8 ? new TriangleBoxTree(certGridBoxes) : null;
                TriangleBoxTree nonEmbInputTree = nonEmbTris.Count > 0 ? new TriangleBoxTree(nonEmbInputBoxes) : null;
                TriangleBoxTree nonEmbGridTree = nonEmbGridTris.Count > 0 ? new TriangleBoxTree(nonEmbGridBoxes) : null;
                lookups[apIdx] = new ActivePlaneLookup {
                    CertifiedMeshes = certMeshes.ToArray(),
                    CertifiedMaps = certMaps.ToArray(),
                    CertifiedEmbs = certEmbs.ToArray(),
                    CertifiedGridBoxes = certGridBoxes.Count > 0 ? certGridBoxes.ToArray() : null,
                    CertifiedGridIndices = certGridIndices.Count > 0 ? certGridIndices.ToArray() : null,
                    CertifiedGridTree = certGridTree,
                    CertifiedFallback = certFallback.Count > 0 ? certFallback.ToArray() : null,
                    NonEmbTris = nonEmbGridTris.ToArray(),
                    NonEmbGridTree = nonEmbGridTree,
                    NonEmbFallback = nonEmbFallback.Count > 0 ? nonEmbFallback.ToArray() : null
                };

                // Build B(p): per-owner-side real segments (non-flat sides of certified E(m,p), real sides of S_nonemb(p),
                // and deduplicated non-coplanar cuts W ∩ Pi including same-mesh self-cuts).
                var realSegs = new List<RealCoplanarSeg>();

                for (int ci = 0; ci < certEntries.Count; ++ci) {
                    PlaneMeshEntry entry = certEntries[ci];
                    int m = entry.Mesh;
                    List<int> tris = entry.Tris;
                    for (int i = 0; i < tris.Count; ++i) {
                        int ti = tris[i];
                        byte fm = flatMask[ti];
                        InputTriangle T = Triangles[ti];
                        Index3i c = T.Corners;
                        for (int k = 0; k < 3; ++k) {
                            if ((fm & (1 << k)) != 0)
                                continue; // flat edge: NEVER enters B(p) (B2)
                            realSegs.Add(new RealCoplanarSeg {
                                P = c[k], Q = c[(k + 1) % 3],
                                Line = 4 * ti + 1 + k,
                                OwnerTri = ti, OwnerMesh = m,
                                IsNonCoplanar = false,
                                Box = edge_input_box(T, k)
                            });
                        }
                    }
                }

                for (int i = 0; i < nonEmbTris.Count; ++i) {
                    int ui = nonEmbTris[i];
                    bool embSub = regionClipped[RegionOf[ui]];
                    byte fm = flatMask[ui];
                    InputTriangle U = Triangles[ui];
                    Index3i c = U.Corners;
                    int mu = triMesh[ui];
                    for (int k = 0; k < 3; ++k) {
                        if (embSub && (fm & (1 << k)) != 0)
                            continue;
                        realSegs.Add(new RealCoplanarSeg {
                            P = c[k], Q = c[(k + 1) % 3],
                            Line = 4 * ui + 1 + k,
                            OwnerTri = ui, OwnerMesh = mu,
                            IsNonCoplanar = false,
                            Box = edge_input_box(U, k)
                        });
                    }
                }

                List<int> cutList = ps.Cuts;
                if (cutList != null && cutList.Count > 0) {
                    if (cutList.Count > 1)
                        MergeSortInts(cutList, new int[cutList.Count], 0, cutList.Count);
                    List<int> effectiveCuts = KeepCandidatePairs ? new List<int>(cutList.Count) : null;
                    InputTriangle refT = pr.RefTri;
                    Vector3d r0 = input_vertex(refT, 0), r1 = input_vertex(refT, 1), r2 = input_vertex(refT, 2);
                    for (int i = 0; i < cutList.Count; ++i) {
                        int wi = cutList[i];
                        InputTriangle W = Triangles[wi];
                        int[] sW = {
                            ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 0)),
                            ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 1)),
                            ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 2))
                        };
                        if ((sW[0] > 0 && sW[1] > 0 && sW[2] > 0) || (sW[0] < 0 && sW[1] < 0 && sW[2] < 0))
                            continue;
                        if (sW[0] == 0 && sW[1] == 0 && sW[2] == 0)
                            continue;
                        List<int> pts = plane_points(W, sW, 4 * pr.RefTriIndex);
                        int pa = pts[0], pb = pts.Count > 1 ? pts[pts.Count - 1] : pa;
                        if (pr.LexCompare(this, pa, pb) == 0)
                            continue; // single-point non-coplanar touch already handled in Step 6
                        if (effectiveCuts != null)
                            effectiveCuts.Add(wi);
                        realSegs.Add(new RealCoplanarSeg {
                            P = pa, Q = pb,
                            Line = 4 * wi,
                            OwnerTri = wi, OwnerMesh = W.Mesh,
                            IsNonCoplanar = true,
                            Box = st.Boxes[W.Mesh][st.LocalIdx[wi]]
                        });
                    }
                    if (effectiveCuts != null && effectiveCuts.Count > 0)
                        ActivePlaneCutLists[apIdx] = effectiveCuts.ToArray();
                }

                // Pass 2A + Pass 2B: walk each s in B(p) in parallel chunks, then commit segments/points serially in ascending order.
                if (realSegs.Count > 0) {
                    PassChunkResult[] passChunks = run_pass2ab_parallel(
                        realSegs, certEntries, certInputTree, nonEmbInputTree, nonEmbTris, st.TriCertified);
                    for (int c = 0; c < passChunks.Length; ++c) {
                        PassChunkResult cr = passChunks[c];
                        if (cr == null)
                            continue;
                        if (cr.Segs != null) {
                            for (int j = 0; j < cr.Segs.Count; ++j)
                                Triangles[cr.Segs[j].Tri].AddSegment(cr.Segs[j].Seg);
                        }
                        if (cr.Pts != null) {
                            for (int j = 0; j < cr.Pts.Count; ++j)
                                Triangles[cr.Pts[j].a].AddPoint(cr.Pts[j].b);
                        }
                    }
                }

                // Pass 2C: interior-vertex flat-edge touch pass (exact match to clip_into line 2899).
                // Collect interior vertices serially, locate in parallel chunks, and commit AddPoint serially in ascending order.
                var pass2cTasks = new List<Pass2CTask>();
                var vertList = new List<int>();
                for (int ci = 0; ci < certEntries.Count; ++ci) {
                    int mB = certMeshes[ci];
                    CoplanarEmbeddingResult embB = certEmbs[ci];
                    var nonFlatVerts = new HashSet<int>();
                    var allVerts = new HashSet<int>();
                    vertList.Clear();
                    for (int e = 0; e < embB.Edges.Count; ++e) {
                        CoplanarEdge ce = embB.Edges[e];
                        if (allVerts.Add(ce.P)) vertList.Add(ce.P);
                        if (allVerts.Add(ce.Q)) vertList.Add(ce.Q);
                        if (ce.IsFlat == false) {
                            nonFlatVerts.Add(ce.P);
                            nonFlatVerts.Add(ce.Q);
                        }
                    }
                    for (int vi = 0; vi < vertList.Count; ++vi) {
                        int v = vertList[vi];
                        if (nonFlatVerts.Contains(v))
                            continue; // boundary/non-flat vertex is already an endpoint of a segment in B(p)
                        pass2cTasks.Add(new Pass2CTask(v, mB, true));
                    }
                }

                // Symmetrically, interior vertices of regionClipped == true sub-regions inside S_nonemb(p) against certified TrapMaps.
                if (nonEmbTris.Count > 0 && certEntries.Count > 0) {
                    var nonEmbMeshes = new HashSet<int>();
                    var nonEmbMeshList = new List<int>();
                    for (int i = 0; i < nonEmbTris.Count; ++i) {
                        int mB = triMesh[nonEmbTris[i]];
                        if (nonEmbMeshes.Add(mB))
                            nonEmbMeshList.Add(mB);
                    }
                    for (int mi = 0; mi < nonEmbMeshList.Count; ++mi) {
                        int mB = nonEmbMeshList[mi];
                        var nonFlatVerts = new HashSet<int>();
                        var allVerts = new HashSet<int>();
                        vertList.Clear();
                        for (int i = 0; i < nonEmbTris.Count; ++i) {
                            int ui = nonEmbTris[i];
                            if (triMesh[ui] != mB)
                                continue;
                            bool embSub = regionClipped[RegionOf[ui]];
                            byte fm = flatMask[ui];
                            Index3i uc = triCorners[ui];
                            for (int k = 0; k < 3; ++k) {
                                int a = uc[k], b = uc[(k + 1) % 3];
                                if (allVerts.Add(a)) vertList.Add(a);
                                if (embSub == false || (fm & (1 << k)) == 0) {
                                    nonFlatVerts.Add(a);
                                    nonFlatVerts.Add(b);
                                }
                            }
                        }
                        for (int vi = 0; vi < vertList.Count; ++vi) {
                            int v = vertList[vi];
                            if (nonFlatVerts.Contains(v))
                                continue;
                            pass2cTasks.Add(new Pass2CTask(v, mB, false));
                        }
                    }
                }

                if (pass2cTasks.Count > 0) {
                    List<Index2i>[] pass2cChunks = run_pass2c_parallel(
                        pass2cTasks, certEntries, certMeshes, certMaps, certInputTree, nonEmbInputTree, nonEmbTris);
                    for (int c = 0; c < pass2cChunks.Length; ++c) {
                        List<Index2i> pts = pass2cChunks[c];
                        if (pts == null)
                            continue;
                        for (int j = 0; j < pts.Count; ++j)
                            Triangles[pts[j].a].AddPoint(pts[j].b);
                    }
                }
            }

            if (lookups.Length > 0) {
                activeCoplanar = new ActiveCoplanarData {
                    TriActivePlane = triActivePlane,
                    Planes = lookups
                };
            }
            if (crossMeshMask != null) {
                for (int apIdx = 0; apIdx < activePlanes.Length; ++apIdx) {
                    PlaneMeshEntry[] entries = activePlanes[apIdx].Entries;
                    ulong planeMask = 0;
                    for (int ei = 0; ei < entries.Length; ++ei)
                        if (entries[ei].Mesh < 64)
                            planeMask |= 1UL << entries[ei].Mesh;
                    if ((planeMask & (planeMask - 1)) == 0)
                        continue;
                    for (int ei = 0; ei < entries.Length; ++ei) {
                        int m = entries[ei].Mesh;
                        ulong other = planeMask & ~(1UL << m);
                        List<int> tris = entries[ei].Tris;
                        for (int i = 0; i < tris.Count; ++i)
                            crossMeshMask[tris[i]] |= other;
                    }
                }
            }
        }
    }
}
