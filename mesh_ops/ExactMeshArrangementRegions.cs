using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // Stage 1 of docs/internal/design/COPLANAR_REGION_CLIPPING.md (#1630): the regions of the input triangles. Nothing in the arrangement uses them yet.
    internal partial class ExactMeshArrangement
    {
        /// <summary> compute RegionOf in find_intersections (off by default; no effect on any result) </summary>
        internal bool BuildRegions;

        /// <summary>
        /// #1630 (stage 2 of docs/internal/design/COPLANAR_REGION_CLIPPING.md, off by default): the edges of a triangle that are flat edges of its region are not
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
        void ghost_points(InputTriangle t, int ti, Segment g, BoxGrid2 grid, List<Segment> real, KeyCache cache = null)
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
            grid.ForEachGhost(t, ti, g, real, cache);
        }

        // the point p of the flat edge g on a line that the triangle x has in t
        void add_ghost_point(InputTriangle t, int x, Segment g, int p)
        {
            if (UsedCoverFacets == false || covered_point(p, x, g.Line >> 2, out _) == false)
                t.Points.Add(p);
        }

        [MethodImpl(JitHints.Optimize)]
        void test_ghost_against_real(InputTriangle t, int ti, Segment g, Segment a, KeyCache cache = null)
        {
            if (a.P == g.P || a.P == g.Q || a.Q == g.P || a.Q == g.Q)
                return;
            int o1 = Orient(t, a.P, a.Q, g.P), o2 = Orient(t, a.P, a.Q, g.Q);
            if (o1 * o2 < 0) {
                int o3 = Orient(t, g.P, g.Q, a.P), o4 = Orient(t, g.P, g.Q, a.Q);
                if (o3 * o4 < 0)
                    add_ghost_point(t, a.Line >> 2, g, PlanesPointImplicit(4 * ti, a.Line, g.Line, cache));
            } else {
                if (o1 == 0 && strictly_between_points(a.P, a.Q, g.P))
                    add_ghost_point(t, a.Line >> 2, g, g.P);
                if (o2 == 0 && strictly_between_points(a.P, a.Q, g.Q))
                    add_ghost_point(t, a.Line >> 2, g, g.Q);
            }
        }

        /// <summary>
        /// per input triangle, its region: the lowest triangle index of the set of triangles of one mesh that lie in one exact plane and are joined
        /// through flat edges. A flat edge is an edge of exactly two triangles of the mesh by point id (DMesh3 holds no third triangle on an edge, but unwelded vertices at one position share a point id: an edge that a third triangle reaches is no flat edge) that traverse it in opposite directions (consistent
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
        // Spec: docs/internal/design/COPLANAR_REGION_CLIPPING.md section 10 (10.2, 10.4, Commit 2 scope clarification).
        // In Commit 2b, all cross-mesh coplanar pairs stay legacy; proxies and walks replace only non-coplanar
        // proxy pair discovery and same-mesh certified-plane skipping, preserving bit-identical Result,
        // SelfIntersectingPairs, and IntersectingPairs.

        const int LinearProxyMinSize = 4;

        // ---- The choice of the pair path per coplanar plane (B2 lever 1, #2293; docs/internal/design/COPLANAR_REGION_CLIPPING.md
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
        /// <summary> the last Compute(): the fallback came from the hub triangles (more candidate planes than LinearProxyMaxCandidatePlanes among the planes of hub triangles), not from planes two meshes share </summary>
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
    }
}
