// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Removes the vertices of a boolean result that the shape does not need: new points (not input vertices)
    /// that lie inside a flat region, or on a straight edge between two flat regions, and retriangulates the
    /// region around each one. Such points come from the arrangement splitting coplanar overlapping triangles
    /// along each other's edges and diagonals (for example the faces of overlapping boxes); rounded to double,
    /// they lie slightly off the faces and edges, and repeated booleans split at them again and again.
    ///
    /// All decisions are exact: the triangles of a region lie in the same plane (their source triangles have the
    /// same plane, compared as normalized integer planes) with the same orientation, and the retriangulation uses
    /// the arrangement's exact orientation and incircle predicates in the plane's coordinate projection. A point
    /// is removed only if its triangles form one closed fan whose edges are all used by exactly two triangles,
    /// and either all of them are in one region, or exactly two of its edges separate two regions of different
    /// planes (then both edges lie on the line where the planes meet, on opposite sides of the point). The hole
    /// (a star-shaped polygon) is triangulated by kernel ears (spoke flips from the removed point, kernel_ears; ear
    /// clipping where its precondition does not hold, docs/internal/design/PLANAR_SIMPLIFY_REGIONS.md section 9), then edges inside
    /// regions are flipped towards the Delaunay triangulation of the projection (Lawson), for better shaped triangles. The surface covers the same set, so it stays closed
    /// and keeps its exact volume; the remaining vertices keep their exact coordinates.
    ///
    /// Whether a point can be removed does not depend on the other removals (a removal keeps the regions and the
    /// lines between them), and the points are removed in a deterministic order (dynamic min-degree with ComparePoints tie-breaks).
    /// </summary>
    internal class ExactPlanarSimplify
    {
        readonly ExactMeshArrangement arr;
        // triangles (point ids, counter-clockwise seen from the solid's outside) and their region (oriented plane)
        public readonly List<Index3i> Tris;
        readonly List<int> group;
        readonly List<bool> alive;
        // per group: the unoriented plane, an input triangle in the plane for the projection, the sign of the
        // group's orientation relative to that triangle
        readonly List<int> groupPlane = new List<int>();
        readonly List<ExactMeshArrangement.InputTriangle> groupTri = new List<ExactMeshArrangement.InputTriangle>();
        readonly List<int> groupSign = new List<int>();
        // triangles at each point (by point id): from arrays of the initial triangles (start, tris; built by Run), as a
        // list once the point's triangles change; removed: points removed (no triangles, like points without any)
        int[] vtStart, vtTris;
        List<int>[] vtList;
        bool[] vtRemoved;
        List<int> triPos;

        /// <summary> number of points removed </summary>
        public int Removed;
        /// <summary> number of edge flips </summary>
        public int Flips;

        /// <summary> minimum removable candidates before decomposing into independent connected components for parallel execution </summary>
        internal const int DefaultParallelFrom = 16;
        /// <summary> minimum unique source triangles before normalizing planes in parallel during candidate discovery </summary>
        internal const int DefaultParallelPlanesFrom = 64;
        /// <summary> maximum BFS triangles visited per candidate-star triangle before try_run_parallel bails out to serial </summary>
        internal const int DefaultParallelBfsBudgetFactor = 4;
        /// <summary> enable parallel component and plane-normalization execution (still obeys gParallel.SerialOnThisThread) </summary>
        internal bool Parallel = true;
        /// <summary> candidate threshold for parallel component execution (per-instance hook for tests) </summary>
        internal int ParallelFrom = DefaultParallelFrom;
        /// <summary> source-triangle threshold for parallel plane normalization (per-instance hook for tests) </summary>
        internal int ParallelPlanesFrom = DefaultParallelPlanesFrom;
        /// <summary> enable the pre-BFS single-component and BFS-budget gate in try_run_parallel (false reproduces ungated whole-mesh BFS, for A/B tests and benchmarks) </summary>
        internal bool ParallelGate = true;
        /// <summary> BFS visit budget per candidate-star triangle (0 disables the budget cap, for tests) </summary>
        internal int ParallelBfsBudgetFactor = DefaultParallelBfsBudgetFactor;
        /// <summary> optional absolute BFS probe cap for tests (0 uses the default 16 * bfsBudget) </summary>
        internal long ParallelBfsProbeLimit;
        /// <summary> number of connected components dispatched in parallel in Run() (0 if the direct serial path ran) </summary>
        internal int ParallelComponents;
        /// <summary> true if the parallel component pass detected a cross-component border-edge conflict and fell back to serial </summary>
        internal bool ParallelConflictFallback;
        /// <summary> enable dynamic min-degree removal order with ComparePoints tie-breaks (#2230 / #2257 Step B; false reproduces Step A ComparePoints order for A/B tests and benchmarks) </summary>
        internal bool MinDegreeOrder = true;
        /// <summary> triangles scanned while looking up edge-adjacent pairs in delaunay / local_delaunay (for tests) </summary>
        internal long DelaunayScans;
        /// <summary> sum of incident-triangle counts across removed vertices in remove / local_remove (for work-bound tests) </summary>
        internal long RemoveDegreeSum;
        /// <summary> triangles visited by the patch BFS in try_run_parallel on the last Run() (0 if skipped before BFS) </summary>
        internal int ParallelBfsVisited;
        /// <summary> vertex-star scan probes executed by the patch BFS in try_run_parallel on the last Run() (0 if skipped before BFS) </summary>
        internal long ParallelBfsProbes;
        /// <summary> true if try_run_parallel bailed out early (single local candidate component or BFS budget exceeded) </summary>
        internal bool ParallelGateSkipped;

        readonly List<int> source;
        readonly List<bool> flipped;
        int[] triGroupKeys;
        bool preserveSources;
        List<int> groupSource;
        List<bool> groupFlipped;
        List<int> groupKey;
        readonly Dictionary<int, int> srcGroup = new Dictionary<int, int>();
        readonly Dictionary<(BigInteger, BigInteger, BigInteger, BigInteger), int> groups = new Dictionary<(BigInteger, BigInteger, BigInteger, BigInteger), int>();
        Dictionary<(long, int), int> keyedGroups;
        readonly Dictionary<(BigInteger, BigInteger, BigInteger, BigInteger), int> planes = new Dictionary<(BigInteger, BigInteger, BigInteger, BigInteger), int>();

        /// <summary> tris: triangles of point ids; source: input triangle (arr.Triangles) of each; flipped: oriented opposite to it </summary>
        [MethodImpl(JitHints.Optimize)]
        public ExactPlanarSimplify(ExactMeshArrangement arr, List<Index3i> tris, List<int> source, List<bool> flipped)
        {
            this.arr = arr;
            this.source = source;
            this.flipped = flipped;
            Tris = new List<Index3i>(tris);
            group = new List<int>(tris.Count);
            alive = new List<bool>(tris.Count);
            for (int i = 0; i < tris.Count; ++i) {
                group.Add(-1);
                alive.Add(true);
            }
        }

        /// <summary>
        /// Opt-in before Run(): keep each (source, flipped) input triangle in its own simplification group so vertices
        /// are never removed across input-triangle seams and every output triangle retains its exact source triangle.
        /// </summary>
        internal void EnablePreserveSources()
        {
            preserveSources = true;
            triGroupKeys = null;
            groupSource = new List<int>();
            groupFlipped = new List<bool>();
        }

        /// <summary>
        /// Opt-in before Run(): partition coplanar regions by (orientedPlane, keys[source]) so group/material seams are
        /// never merged across. Ignored if EnablePreserveSources() is also called.
        /// </summary>
        internal void SetGroupKeys(int[] keys)
        {
            if (preserveSources || keys == null)
                return;
            triGroupKeys = keys;
            groupKey = new List<int>();
            keyedGroups = new Dictionary<(long, int), int>();
        }

        struct NormalizedPlane
        {
            public BigInteger A, B, C, E;
            public int Sign;
        }

        // normalized: divided by the gcd, first non-zero normal component positive (unoriented plane)
        // (one component after the other: the gcd of the first two is mostly small, then the others are cheap)
        [MethodImpl(JitHints.Optimize)]
        static NormalizedPlane normalize_plane(ExactMeshArrangement.Plane P)
        {
            BigInteger d = BigInteger.GreatestCommonDivisor(BigInteger.GreatestCommonDivisor(BigInteger.GreatestCommonDivisor(P.A, P.B), P.C), P.D);
            BigInteger a = P.A, b = P.B, c = P.C, e = P.D;
            if (d.IsOne == false) {
                a /= d; b /= d; c /= d; e /= d;
            }
            int s = (a.Sign != 0) ? a.Sign : (b.Sign != 0) ? b.Sign : c.Sign;
            if (s < 0) { a = -a; b = -b; c = -c; e = -e; }
            return new NormalizedPlane { A = a, B = b, C = c, E = e, Sign = s };
        }

        [MethodImpl(JitHints.Optimize)]
        int register_source_group(int srcIdx, bool flp, ExactMeshArrangement.InputTriangle t, ref NormalizedPlane np)
        {
            int key = 2 * srcIdx + (flp ? 1 : 0);
            int g;
            if (srcGroup.TryGetValue(key, out g))
                return g;
            var plane = (np.A, np.B, np.C, np.E);
            int pid;
            if (planes.TryGetValue(plane, out pid) == false) {
                pid = planes.Count;
                planes[plane] = pid;
            }
            if (preserveSources) {
                g = groupPlane.Count;
                groupPlane.Add(pid);
                groupTri.Add(t);
                groupSign.Add(flp ? -1 : 1);
                groupSource.Add(srcIdx);
                groupFlipped.Add(flp);
            } else if (triGroupKeys != null) {
                int orient = np.Sign * (flp ? -1 : 1);
                long orientedPlane = ((long)pid << 1) | (orient > 0 ? 1L : 0L);
                int gk = triGroupKeys[srcIdx];
                var k = (orientedPlane, gk);
                if (keyedGroups.TryGetValue(k, out g) == false) {
                    g = groupPlane.Count;
                    keyedGroups[k] = g;
                    groupPlane.Add(pid);
                    groupTri.Add(t);
                    groupSign.Add(flp ? -1 : 1);
                    groupKey.Add(gk);
                }
            } else {
                int orient = np.Sign * (flp ? -1 : 1);
                var oriented = orient > 0 ? plane : (-np.A, -np.B, -np.C, -np.E);
                if (groups.TryGetValue(oriented, out g) == false) {
                    g = groupPlane.Count;
                    groups[oriented] = g;
                    groupPlane.Add(pid);
                    groupTri.Add(t);
                    groupSign.Add(flp ? -1 : 1);
                }
            }
            srcGroup[key] = g;
            return g;
        }

        // the group of triangle i (computed when first needed: most triangles are far from removable points)
        [MethodImpl(JitHints.Optimize)]
        internal int group_of(int i)
        {
            int g = group[i];
            if (g >= 0)
                return g;
            int srcIdx = source[i];
            bool flp = flipped[i];
            int key = 2 * srcIdx + (flp ? 1 : 0);
            if (srcGroup.TryGetValue(key, out g) == false) {
                var t = arr.Triangles[srcIdx];
                NormalizedPlane np = normalize_plane(t.P);
                g = register_source_group(srcIdx, flp, t, ref np);
            }
            group[i] = g;
            return g;
        }

        // the group of the pieces of input triangle srcIdx in this orientation (ExactMeshBoolean.TrackSources, after Run)
        internal int GroupOfSource(int srcIdx, bool flp)
        {
            int g;
            if (srcGroup.TryGetValue(2 * srcIdx + (flp ? 1 : 0), out g))
                return g;
            var t = arr.Triangles[srcIdx];
            NormalizedPlane np = normalize_plane(t.P);
            return register_source_group(srcIdx, flp, t, ref np);
        }

        // pre-normalize the distinct source triangles touched by closed-fan candidate discovery in parallel
        [MethodImpl(JitHints.Optimize)]
        void pre_normalize_sources(List<int> uniqueSources, List<int> uniqueKeys)
        {
            var norm = new NormalizedPlane[uniqueSources.Count];
            gParallel.ForRange(uniqueSources.Count, (k) => {
                norm[k] = normalize_plane(arr.Triangles[uniqueSources[k]].P);
            });
            var srcToPos = new Dictionary<int, int>(uniqueSources.Count);
            for (int k = 0; k < uniqueSources.Count; ++k)
                srcToPos[uniqueSources[k]] = k;
            for (int k = 0; k < uniqueKeys.Count; ++k) {
                int key = uniqueKeys[k];
                int srcIdx = key >> 1;
                bool flp = (key & 1) != 0;
                int pos = srcToPos[srcIdx];
                register_source_group(srcIdx, flp, arr.Triangles[srcIdx], ref norm[pos]);
            }
        }

        // record or update triangle t's slot inside vertex p's incidence list (matching expectedPos handles any
        // degenerate triangle repeating vertex p)
        [MethodImpl(JitHints.Optimize)]
        static void set_tri_pos(List<int> pos, List<Index3i> tris, int t, int p, int expectedPos, int newPos)
        {
            Index3i f = tris[t];
            int b = 3 * t;
            if (f.a == p && pos[b] == expectedPos) pos[b] = newPos;
            else if (f.b == p && pos[b + 1] == expectedPos) pos[b + 1] = newPos;
            else if (f.c == p && pos[b + 2] == expectedPos) pos[b + 2] = newPos;
            else throw new InvalidOperationException("ExactPlanarSimplify.set_tri_pos: triangle does not contain vertex at expected slot.");
        }

        // O(1) swap-remove of triangle t (at corner) from vertex p's incidence list l; order of l is not preserved
        // (fan, has_edge and remove are order-independent; delaunay orders its pair by triStamp)
        [MethodImpl(JitHints.Optimize)]
        static void swap_remove(List<int> l, List<Index3i> tris, List<int> pos, int t, int corner, int p)
        {
            int idx = pos[3 * t + corner];
            pos[3 * t + corner] = -1;
            int lastIdx = l.Count - 1;
            if (idx != lastIdx) {
                int lastT = l[lastIdx];
                l[idx] = lastT;
                set_tri_pos(pos, tris, lastT, p, lastIdx, idx);
            }
            l.RemoveAt(lastIdx);
        }

        // the triangles at p, as a list that can be changed (unordered once swap-remove runs; see triPos)
        [MethodImpl(JitHints.Optimize)]
        List<int> incident(int p)
        {
            List<int> l = vtList[p];
            if (l == null) {
                l = new List<int>(Math.Max(6, vtStart[p + 1] - vtStart[p]));
                if (vtRemoved[p])
                    vtRemoved[p] = false;       // (a removed point gets triangles again: none of the old ones)
                else
                    for (int k = vtStart[p]; k < vtStart[p + 1]; ++k) {
                        int t = vtTris[k];
                        set_tri_pos(triPos, Tris, t, p, -1, l.Count);
                        l.Add(t);
                    }
                vtList[p] = l;
            }
            return l;
        }

        [MethodImpl(JitHints.Optimize)]
        void add_incident(int t, int corner, int p)
        {
            List<int> l = incident(p);
            triPos[3 * t + corner] = l.Count;
            l.Add(t);
        }

        [MethodImpl(JitHints.Optimize)]
        void remove_incident(int t, int corner, int p)
        {
            swap_remove(incident(p), Tris, triPos, t, corner, p);
        }

        // the number of triangles at p (p has incidence)
        int incidence_count(int p)
        {
            List<int> l = vtList[p];
            return l != null ? l.Count : vtStart[p + 1] - vtStart[p];
        }

        // p has triangles, or had some (a list, also when it became empty), and is not removed
        bool has_incidence(int p)
        {
            return vtRemoved[p] == false && (vtList[p] != null || vtStart[p + 1] > vtStart[p]);
        }

        // +1 if p, q, r are counter-clockwise in the oriented plane of group g
        internal int orient(int g, int p, int q, int r)
        {
            return groupSign[g] * arr.Orient(groupTri[g], p, q, r);
        }

        // check whether v's initial triangles in vtTris form one closed manifold cycle of length n >= 3 (no vtList
        // allocation and no ComparePoints: the cyclic order alone decides removability)
        [MethodImpl(JitHints.Optimize)]
        bool try_initial_closed_fan(int v, List<int> cycleTris, int[] sb, int[] sc, int[] st)
        {
            int s = vtStart[v], e = vtStart[v + 1];
            int n = e - s;
            if (n < 3)
                return false;
            cycleTris.Clear();
            if (n <= sb.Length) {
                for (int i = 0; i < n; ++i) {
                    int t = vtTris[s + i];
                    Index3i f = at(t, v);
                    for (int j = 0; j < i; ++j)
                        if (sb[j] == f.b || sc[j] == f.c)
                            return false;
                    sb[i] = f.b;
                    sc[i] = f.c;
                    st[i] = t;
                }
                int startB = sb[0];
                int cur = startB;
                for (int step = 0; step < n; ++step) {
                    int found = -1;
                    for (int j = 0; j < n; ++j)
                        if (sb[j] == cur) { found = j; break; }
                    if (found < 0)
                        return false;
                    cycleTris.Add(st[found]);
                    cur = sc[found];
                    if (cur == startB)
                        return step + 1 == n;
                }
                return false;
            }
            var next = new Dictionary<int, int>(n);
            var ends = new HashSet<int>();
            for (int k = s; k < e; ++k) {
                int t = vtTris[k];
                Index3i f = at(t, v);
                if (next.ContainsKey(f.b) || ends.Add(f.c) == false)
                    return false;
                next[f.b] = t;
            }
            int x0 = at(vtTris[s], v).b;
            int x = x0;
            for (int step = 0; step < n; ++step) {
                int t;
                if (next.TryGetValue(x, out t) == false)
                    return false;
                cycleTris.Add(t);
                x = at(t, v).c;
                if (x == x0)
                    return step + 1 == n;
            }
            return false;
        }

        // true if triangle t2 has the same oriented group g as triangle u (assigning group[t2] if needed, avoiding
        // BigInteger plane normalization on obvious same-source / preserveSources / mismatched-groupKey fast paths)
        [MethodImpl(JitHints.Optimize)]
        bool same_group_as(int u, int g, int t2)
        {
            int g2 = group[t2];
            if (g2 >= 0)
                return g2 == g;
            if (source[t2] == source[u] && flipped[t2] == flipped[u]) {
                group[t2] = g;
                return true;
            }
            if (preserveSources)
                return false;
            if (triGroupKeys != null && triGroupKeys[source[t2]] != groupKey[g])
                return false;
            return group_of(t2) == g;
        }

        static int uf_find(int[] parent, int x)
        {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        }

        static void uf_union(int[] parent, int a, int b)
        {
            a = uf_find(parent, a);
            b = uf_find(parent, b);
            if (a != b) {
                if (a < b) parent[b] = a;
                else parent[a] = b;
            }
        }

        /// <summary> removes the points that are not input vertices where possible; the triangles are in Result() </summary>
        [MethodImpl(JitHints.Optimize)]
        public void Run(bool[] keep)
        {
            ParallelComponents = 0;
            ParallelConflictFallback = false;
            DelaunayScans = 0;
            RemoveDegreeSum = 0;
            ParallelBfsVisited = 0;
            ParallelBfsProbes = 0;
            ParallelGateSkipped = false;
            bool any = false;
            for (int i = 0; i < Tris.Count; ++i) {
                Index3i f = Tris[i];
                if (keep[f.a] == false || keep[f.b] == false || keep[f.c] == false) {
                    any = true;
                    break;
                }
            }
            if (any == false)
                return;
            // (the triangles of each point in increasing order, as lists filled in the order of the triangles)
            int np = keep.Length;
            vtStart = new int[np + 1];
            for (int i = 0; i < Tris.Count; ++i) {
                Index3i f = Tris[i];
                vtStart[f.a + 1]++; vtStart[f.b + 1]++; vtStart[f.c + 1]++;
            }
            for (int p = 0; p < np; ++p)
                vtStart[p + 1] += vtStart[p];
            vtTris = new int[vtStart[np]];
            var fill = (int[])vtStart.Clone();
            for (int i = 0; i < Tris.Count; ++i) {
                Index3i f = Tris[i];
                vtTris[fill[f.a]++] = i;
                vtTris[fill[f.b]++] = i;
                vtTris[fill[f.c]++] = i;
            }
            // collect non-input points with valence >= 3 in the order of their first triangle (independent of point ids)
            var nonInput = new List<int>();
            var seen = new bool[np];
            for (int i = 0; i < Tris.Count; ++i) {
                Index3i f = Tris[i];
                int p = f.a;
                if (seen[p] == false) { seen[p] = true; if (keep[p] == false && vtStart[p + 1] - vtStart[p] >= 3) nonInput.Add(p); }
                p = f.b;
                if (seen[p] == false) { seen[p] = true; if (keep[p] == false && vtStart[p + 1] - vtStart[p] >= 3) nonInput.Add(p); }
                p = f.c;
                if (seen[p] == false) { seen[p] = true; if (keep[p] == false && vtStart[p + 1] - vtStart[p] >= 3) nonInput.Add(p); }
            }
            if (nonInput.Count == 0)
                return;

            // filter to closed manifold fans (read-only over vtTris) and optionally pre-normalize their planes in parallel
            var closedVerts = new List<int>(nonInput.Count);
            var closedFanStart = new List<int>(nonInput.Count + 1);
            var closedFanTris = new List<int>();
            var cycleTmp = new List<int>(16);
            var sb = new int[16];
            var sc = new int[16];
            var st = new int[16];
            var uniqueSources = new List<int>();
            var uniqueKeys = new List<int>();
            HashSet<int> seenSrc = null;
            HashSet<int> seenKey = null;
            bool preNorm = Parallel && nonInput.Count >= ParallelPlanesFrom;
            if (preNorm) {
                seenSrc = new HashSet<int>();
                seenKey = new HashSet<int>();
            }
            for (int i = 0; i < nonInput.Count; ++i) {
                int p = nonInput[i];
                if (try_initial_closed_fan(p, cycleTmp, sb, sc, st) == false)
                    continue;
                closedVerts.Add(p);
                closedFanStart.Add(closedFanTris.Count);
                for (int j = 0; j < cycleTmp.Count; ++j) {
                    int t = cycleTmp[j];
                    closedFanTris.Add(t);
                    if (preNorm && group[t] < 0) {
                        int srcIdx = source[t];
                        int key = 2 * srcIdx + (flipped[t] ? 1 : 0);
                        if (srcGroup.ContainsKey(key) == false && seenKey.Add(key)) {
                            uniqueKeys.Add(key);
                            if (seenSrc.Add(srcIdx))
                                uniqueSources.Add(srcIdx);
                        }
                    }
                }
            }
            closedFanStart.Add(closedFanTris.Count);
            if (closedVerts.Count == 0)
                return;
            if (preNorm && uniqueSources.Count >= ParallelPlanesFrom)
                pre_normalize_sources(uniqueSources, uniqueKeys);

            var candidates = new List<int>(closedVerts.Count);
            for (int ci = 0; ci < closedVerts.Count; ++ci) {
                int fs = closedFanStart[ci], fe = closedFanStart[ci + 1];
                int n = fe - fs;
                int f0 = -1, f1 = -1, fCount = 0;
                int prevG = group_of(closedFanTris[fe - 1]);
                for (int j = 0; j < n; ++j) {
                    int curG = group_of(closedFanTris[fs + j]);
                    if (curG != prevG) {
                        if (fCount == 0) f0 = j;
                        else if (fCount == 1) f1 = j;
                        fCount++;
                        if (fCount > 2)
                            break;
                    }
                    prevG = curG;
                }
                if (fCount == 0) {
                    candidates.Add(closedVerts[ci]);
                } else if (fCount == 2) {
                    int g0 = group_of(closedFanTris[fs + f0]);
                    int g1 = group_of(closedFanTris[fs + f1]);
                    if (groupPlane[g0] != groupPlane[g1])
                        candidates.Add(closedVerts[ci]);
                }
            }
            if (candidates.Count == 0)
                return;
            candidates.Sort(arr.ComparePoints);

            if (Parallel && candidates.Count >= ParallelFrom && try_run_parallel(candidates))
                return;
            run_serial(np, candidates);
        }

        // Indexed binary min-heap ordering items by (deg, tie) with strictly unique tie keys (ComparePoints ranks).
        // Zero allocations during Pop/Update; exact integer comparisons only.
        sealed class MinDegreeHeap
        {
            readonly int[] heap;
            readonly int[] pos;
            readonly int[] deg;
            readonly int[] tie;
            int count;

            public MinDegreeHeap(int n)
            {
                heap = new int[n];
                pos = new int[n];
                deg = new int[n];
                tie = new int[n];
                for (int i = 0; i < n; ++i)
                    pos[i] = -1;
            }

            public int Count => count;

            [MethodImpl(JitHints.Optimize)]
            public bool Contains(int item) => pos[item] >= 0;

            [MethodImpl(JitHints.Optimize)]
            bool less(int a, int b)
            {
                int da = deg[a], db = deg[b];
                return da < db || (da == db && tie[a] < tie[b]);
            }

            [MethodImpl(JitHints.Optimize)]
            public void Push(int item, int d, int t)
            {
                deg[item] = d;
                tie[item] = t;
                int i = count++;
                heap[i] = item;
                pos[item] = i;
                sift_up(i);
            }

            [MethodImpl(JitHints.Optimize)]
            public int Pop(out int outDeg)
            {
                int top = heap[0];
                outDeg = deg[top];
                pos[top] = -1;
                int last = heap[--count];
                if (count > 0) {
                    heap[0] = last;
                    pos[last] = 0;
                    sift_down(0);
                }
                return top;
            }

            [MethodImpl(JitHints.Optimize)]
            public void Update(int item, int newDeg)
            {
                int i = pos[item];
                if (i < 0)
                    return;
                int oldDeg = deg[item];
                if (newDeg == oldDeg)
                    return;
                deg[item] = newDeg;
                if (newDeg < oldDeg)
                    sift_up(i);
                else
                    sift_down(i);
            }

            [MethodImpl(JitHints.Optimize)]
            void sift_up(int i)
            {
                int item = heap[i];
                while (i > 0) {
                    int p = (i - 1) >> 1;
                    int parent = heap[p];
                    if (less(item, parent) == false)
                        break;
                    heap[i] = parent;
                    pos[parent] = i;
                    i = p;
                }
                heap[i] = item;
                pos[item] = i;
            }

            [MethodImpl(JitHints.Optimize)]
            void sift_down(int i)
            {
                int item = heap[i];
                int half = count >> 1;
                while (i < half) {
                    int c = (i << 1) + 1;
                    int child = heap[c];
                    int r = c + 1;
                    if (r < count && less(heap[r], child)) {
                        c = r;
                        child = heap[r];
                    }
                    if (less(child, item) == false)
                        break;
                    heap[i] = child;
                    pos[child] = i;
                    i = c;
                }
                heap[i] = item;
                pos[item] = i;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        void run_serial(int np, List<int> candidates)
        {
            vtList = new List<int>[np];
            vtRemoved = new bool[np];
            int first = Tris.Count;
            triPos = new List<int>((first + candidates.Count * 4) * 3);
            for (int i = 0; i < first * 3; ++i)
                triPos.Add(-1);
            if (MinDegreeOrder && candidates.Count > 1) {
                int candCount = candidates.Count;
                var candOfPoint = new int[np];
                for (int p = 0; p < np; ++p)
                    candOfPoint[p] = -1;
                var heap = new MinDegreeHeap(candCount);
                for (int ci = 0; ci < candCount; ++ci) {
                    int v = candidates[ci];
                    candOfPoint[v] = ci;
                    heap.Push(ci, vtStart[v + 1] - vtStart[v], ci);
                }
                var touched = new List<int>(16);
                while (heap.Count > 0) {
                    int poppedDeg;
                    int ci = heap.Pop(out poppedDeg);
                    int v = candidates[ci];
                    touched.Clear();
                    if (remove(v, candOfPoint, heap, touched)) {
                        for (int i = 0; i < touched.Count; ++i) {
                            int u = touched[i];
                            heap.Update(candOfPoint[u], incidence_count(u));
                        }
                    }
                }
            } else {
                foreach (int v in candidates)
                    remove(v, null, null, null);
            }
            // the edges of the new triangles that remain (directed as in their first triangle: an EdgeKey puts the
            // smaller point id first, and point ids depend on the thread schedule)
            var flipQueue = new List<long>();
            var queued = new HashSet<long>(EdgeKeyComparer.Instance);
            for (int i = first; i < Tris.Count; ++i)
                if (alive[i])
                    for (int k = 0; k < 3; ++k) {
                        int a = Tris[i][k], b = Tris[i][(k + 1) % 3];
                        if (queued.Add(ExactMeshArrangement.EdgeKey(a, b)))
                            flipQueue.Add(directed(a, b));
                    }
            delaunay(flipQueue);
        }

        // Partition active planar regions into edge-connected same-group patches, union patches coupled by any crease
        // candidate, and run independent components in parallel (each executing removals in dynamic min-degree order
        // with ComparePoints tie-breaks when MinDegreeOrder is enabled, or ComparePoints order otherwise, followed by
        // its own Lawson flips). Every cross-component border-edge query/write is tracked; if any pair of components
        // touches the same border edge (e.g., overlapping double-sided sheets), returns false so Run() falls back to
        // the untouched serial path. Otherwise merges in exact original and k-way (popDeg, candIdx) / (candIdx,
        // localAddIdx) order, producing output bit-identical to run_serial.
        [MethodImpl(JitHints.Optimize)]
        bool try_run_parallel(List<int> candidates)
        {
            int first = Tris.Count;
            int candCount = candidates.Count;
            int candStarCount = 0;

            if (ParallelGate) {
                // Cheap pre-check on candidate-star triangles only (all already have group[t] assigned during discovery):
                // union triangles sharing a candidate vertex or sharing a same-group edge. Flood-filling untouched mesh
                // triangles can only merge components further, never split one component into two, so localComps < 2
                // proves numComps == 1 without allocating O(Tris.Count) arrays or normalizing any untouched plane.
                var candTriToLocal = new Dictionary<int, int>();
                var candLocalTri = new List<int>();
                for (int ci = 0; ci < candCount; ++ci) {
                    int v = candidates[ci];
                    int vs = vtStart[v], ve = vtStart[v + 1];
                    for (int k = vs; k < ve; ++k) {
                        int t = vtTris[k];
                        if (candTriToLocal.ContainsKey(t) == false) {
                            candTriToLocal[t] = candLocalTri.Count;
                            candLocalTri.Add(t);
                        }
                    }
                }
                candStarCount = candLocalTri.Count;
                var localParent = new int[candStarCount];
                for (int i = 0; i < candStarCount; ++i)
                    localParent[i] = i;
                int localComps = candStarCount;
                for (int ci = 0; ci < candCount; ++ci) {
                    int v = candidates[ci];
                    int vs = vtStart[v], ve = vtStart[v + 1];
                    int r0 = uf_find(localParent, candTriToLocal[vtTris[vs]]);
                    for (int k = vs + 1; k < ve; ++k) {
                        int rk = uf_find(localParent, candTriToLocal[vtTris[k]]);
                        if (rk != r0) {
                            uf_union(localParent, r0, rk);
                            r0 = uf_find(localParent, r0);
                            localComps--;
                        }
                    }
                }
                if (localComps > 1) {
                    int edgeCap = (int)Math.Min((long)candStarCount * 2, int.MaxValue);
                    var edgeOwner = new Dictionary<(int, int, int), int>(edgeCap);
                    for (int lt = 0; lt < candStarCount && localComps > 1; ++lt) {
                        int t = candLocalTri[lt];
                        int g = group_of(t);
                        Index3i f = Tris[t];
                        for (int ek = 0; ek < 3; ++ek) {
                            int ea = f[ek], eb = f[(ek + 1) % 3];
                            var key = ea < eb ? (ea, eb, g) : (eb, ea, g);
                            int prev;
                            if (edgeOwner.TryGetValue(key, out prev)) {
                                int ra = uf_find(localParent, prev);
                                int rb = uf_find(localParent, lt);
                                if (ra != rb) {
                                    uf_union(localParent, ra, rb);
                                    localComps--;
                                }
                            } else {
                                edgeOwner[key] = lt;
                            }
                        }
                    }
                }
                if (localComps < 2) {
                    ParallelGateSkipped = true;
                    return false;
                }
            }

            // Global BFS work budget: if serial patch flood-fill visits far more untouched triangles, vertex-star
            // scan iterations, or untouched plane normalizations (4x BigInteger GCD each) than the candidate stars
            // themselves, its serial partitioning cost exceeds run_serial on the active stars, so bail out early.
            int baseSrcGroups = srcGroup.Count;
            long bfsBudget = ParallelGate && ParallelBfsBudgetFactor > 0
                ? (long)ParallelBfsBudgetFactor * candStarCount
                : (long)first;
            long probeBudget = ParallelGate && ParallelBfsProbeLimit > 0
                ? ParallelBfsProbeLimit
                : (ParallelGate && ParallelBfsBudgetFactor > 0 ? bfsBudget * 16 : long.MaxValue);
            long normBudget = ParallelGate && ParallelBfsBudgetFactor > 0
                ? Math.Max(64L, (long)baseSrcGroups * 2)
                : long.MaxValue;
            int initCap = (int)Math.Min((long)first, Math.Max(candStarCount > 0 ? (long)candStarCount * 2 : (long)first, 16L));
            var triPatch = new Dictionary<int, int>(initCap);
            var patchTris = new List<List<int>>();
            var bfs = new Queue<int>();
            int bfsVisited = 0;
            long bfsProbes = 0;

            // flood-fill same-group edge-connected patches starting from all candidate fans
            for (int ci = 0; ci < candCount; ++ci) {
                int v = candidates[ci];
                int vs = vtStart[v], ve = vtStart[v + 1];
                for (int k = vs; k < ve; ++k) {
                    int seed = vtTris[k];
                    if (triPatch.ContainsKey(seed))
                        continue;
                    int pid = patchTris.Count;
                    var pList = new List<int>();
                    patchTris.Add(pList);
                    int g = group_of(seed);
                    triPatch[seed] = pid;
                    bfs.Enqueue(seed);
                    bfsVisited++;
                    while (bfs.Count > 0) {
                        int u = bfs.Dequeue();
                        pList.Add(u);
                        Index3i f = Tris[u];
                        for (int ek = 0; ek < 3; ++ek) {
                            int a = f[ek], b = f[(ek + 1) % 3];
                            int da = vtStart[a + 1] - vtStart[a];
                            int db = vtStart[b + 1] - vtStart[b];
                            int scan = (da <= db) ? a : b;
                            int other = (da <= db) ? b : a;
                            int ss = vtStart[scan], se = vtStart[scan + 1];
                            for (int j = ss; j < se; ++j) {
                                bfsProbes++;
                                if (bfsProbes > probeBudget) {
                                    ParallelBfsVisited = bfsVisited;
                                    ParallelBfsProbes = bfsProbes;
                                    ParallelGateSkipped = true;
                                    return false;
                                }
                                int t2 = vtTris[j];
                                if (triPatch.ContainsKey(t2))
                                    continue;
                                Index3i f2 = Tris[t2];
                                if (f2.a != other && f2.b != other && f2.c != other)
                                    continue;
                                if (same_group_as(u, g, t2)) {
                                    triPatch[t2] = pid;
                                    bfs.Enqueue(t2);
                                    bfsVisited++;
                                }
                                if (bfsVisited > bfsBudget || (srcGroup.Count - baseSrcGroups) > normBudget) {
                                    ParallelBfsVisited = bfsVisited;
                                    ParallelBfsProbes = bfsProbes;
                                    ParallelGateSkipped = true;
                                    return false;
                                }
                            }
                        }
                    }
                }
            }
            ParallelBfsVisited = bfsVisited;
            ParallelBfsProbes = bfsProbes;

            int numPatches = patchTris.Count;
            if (numPatches < 2)
                return false;

            // union patches that share a crease candidate
            var parent = new int[numPatches];
            for (int p = 0; p < numPatches; ++p)
                parent[p] = p;
            for (int ci = 0; ci < candCount; ++ci) {
                int v = candidates[ci];
                int vs = vtStart[v], ve = vtStart[v + 1];
                int p0 = triPatch[vtTris[vs]];
                for (int k = vs + 1; k < ve; ++k) {
                    int pk = triPatch[vtTris[k]];
                    if (pk != p0)
                        uf_union(parent, p0, pk);
                }
            }

            // number connected components 0 .. numComps - 1
            var rootToComp = new int[numPatches];
            for (int p = 0; p < numPatches; ++p)
                rootToComp[p] = -1;
            int numComps = 0;
            for (int p = 0; p < numPatches; ++p) {
                int r = uf_find(parent, p);
                if (rootToComp[r] < 0)
                    rootToComp[r] = numComps++;
            }
            if (numComps < 2)
                return false;

            var compOrigTris = new List<int>[numComps];
            var compCands = new List<int>[numComps];
            for (int m = 0; m < numComps; ++m) {
                compOrigTris[m] = new List<int>();
                compCands[m] = new List<int>();
            }

            // build read-only triComp[t] (-1 outside active components) and triLocalIdx[t] only once parallel dispatch is confirmed
            var triComp = new int[first];
            for (int i = 0; i < first; ++i)
                triComp[i] = -1;
            var triLocalIdx = new int[first];
            for (int p = 0; p < numPatches; ++p) {
                int m = rootToComp[uf_find(parent, p)];
                List<int> src = patchTris[p];
                List<int> dst = compOrigTris[m];
                for (int i = 0; i < src.Count; ++i) {
                    int t = src[i];
                    triComp[t] = m;
                    triLocalIdx[t] = dst.Count;
                    dst.Add(t);
                }
            }

            var candComp = new int[candCount];
            var candLocalPos = new int[candCount];
            var compGlobalCand = new List<int>[numComps];
            for (int m = 0; m < numComps; ++m)
                compGlobalCand[m] = new List<int>();
            for (int ci = 0; ci < candCount; ++ci) {
                int v = candidates[ci];
                int m = triComp[vtTris[vtStart[v]]];
                candComp[ci] = m;
                candLocalPos[ci] = compCands[m].Count;
                compCands[m].Add(v);
                compGlobalCand[m].Add(ci);
            }

            ParallelComponents = numComps;
            var results = new ComponentResult[numComps];
            gParallel.ForRange(numComps, (m) => {
                var worker = new ComponentWorker(this, m, compOrigTris[m], compCands[m], triComp, triLocalIdx);
                results[m] = worker.Run();
            });

            // check for any cross-component border-edge conflict (W_{m1} intersects W_{m2} U Q_{m2} for m1 != m2)
            bool conflict = false;
            var writerComp = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int m = 0; m < numComps && conflict == false; ++m) {
                List<long> written = results[m].ChangedBorder;
                for (int i = 0; i < written.Count; ++i) {
                    long k = written[i];
                    int prev;
                    if (writerComp.TryGetValue(k, out prev)) {
                        if (prev != m) {
                            conflict = true;
                            break;
                        }
                    } else {
                        writerComp[k] = m;
                    }
                }
            }
            if (conflict == false && writerComp.Count > 0) {
                for (int m = 0; m < numComps && conflict == false; ++m) {
                    List<long> queried = results[m].QueriedBorder;
                    for (int i = 0; i < queried.Count; ++i) {
                        int w;
                        if (writerComp.TryGetValue(queried[i], out w) && w != m) {
                            conflict = true;
                            break;
                        }
                    }
                }
            }
            if (conflict) {
                ParallelComponents = 0;
                ParallelConflictFallback = true;
                return false;
            }

            // merge original triangle slots back (disjoint across components)
            for (int m = 0; m < numComps; ++m) {
                ComponentResult res = results[m];
                List<int> orig = compOrigTris[m];
                for (int lt = 0; lt < orig.Count; ++lt) {
                    int t = orig[lt];
                    Tris[t] = res.Tris[lt];
                    alive[t] = res.Alive[lt];
                }
                Removed += res.Removed;
                Flips += res.Flips;
                EarTests += res.EarTests;
                EarExactOrients += res.EarExactOrients;
                KernelFallbacks += res.KernelFallbacks;
                DelaunayScans += res.DelaunayScans;
                RemoveDegreeSum += res.RemoveDegreeSum;
            }
            // append new triangles in the exact global removal order of run_serial
            if (MinDegreeOrder) {
                var ptr = new int[numComps];
                var merge = new MinDegreeHeap(numComps);
                for (int m = 0; m < numComps; ++m) {
                    int[] popOrder = results[m].PopOrder;
                    if (popOrder.Length > 0)
                        merge.Push(m, results[m].PopDeg[0], compGlobalCand[m][popOrder[0]]);
                }
                while (merge.Count > 0) {
                    int poppedDeg;
                    int m = merge.Pop(out poppedDeg);
                    ComponentResult res = results[m];
                    int j = ptr[m]++;
                    int lp = res.PopOrder[j];
                    int ns = res.CandNewStart[lp];
                    int nc = res.CandNewCount[lp];
                    for (int i = 0; i < nc; ++i) {
                        int lt = ns + i;
                        Tris.Add(res.Tris[lt]);
                        group.Add(res.Grp[lt]);
                        alive.Add(res.Alive[lt]);
                    }
                    if (ptr[m] < res.PopOrder.Length) {
                        int nextLp = res.PopOrder[ptr[m]];
                        merge.Push(m, res.PopDeg[ptr[m]], compGlobalCand[m][nextLp]);
                    }
                }
            } else {
                for (int ci = 0; ci < candCount; ++ci) {
                    int m = candComp[ci];
                    int lp = candLocalPos[ci];
                    ComponentResult res = results[m];
                    int ns = res.CandNewStart[lp];
                    int nc = res.CandNewCount[lp];
                    for (int i = 0; i < nc; ++i) {
                        int lt = ns + i;
                        Tris.Add(res.Tris[lt]);
                        group.Add(res.Grp[lt]);
                        alive.Add(res.Alive[lt]);
                    }
                }
            }
            return true;
        }

        sealed class ComponentResult
        {
            public List<Index3i> Tris;
            public List<int> Grp;
            public List<bool> Alive;
            public int[] CandNewStart;
            public int[] CandNewCount;
            public int[] PopOrder;
            public int[] PopDeg;
            public List<long> QueriedBorder;
            public List<long> ChangedBorder;
            public int Removed;
            public int Flips;
            public long EarTests;
            public long EarExactOrients;
            public long KernelFallbacks;
            public long DelaunayScans;
            public long RemoveDegreeSum;
        }

        sealed class ComponentWorker
        {
            readonly ExactPlanarSimplify owner;
            readonly int compId;
            readonly int nOrig;
            readonly List<int> origTris;
            readonly List<int> candVerts;
            readonly int[] triComp;
            readonly int[] triLocalIdx;

            readonly List<Index3i> tris;
            readonly List<int> grp;
            readonly List<bool> alive;
            readonly List<int> triPos;

            readonly Dictionary<int, int> ptMap = new Dictionary<int, int>();
            readonly List<List<int>> lvTris = new List<List<int>>();
            readonly List<bool> lvBorder = new List<bool>();
            readonly List<bool> lvRemoved = new List<bool>();

            readonly HashSet<long> queriedSet = new HashSet<long>(EdgeKeyComparer.Instance);
            readonly List<long> queriedList = new List<long>();
            readonly HashSet<long> changedSet = new HashSet<long>(EdgeKeyComparer.Instance);
            readonly List<long> changedList = new List<long>();

            int removed;
            int flips;
            long earTests;
            long earExactOrients;
            long kernelFallbacks;
            long delaunayScans;
            long removeDegreeSum;

            public ComponentWorker(ExactPlanarSimplify owner, int compId, List<int> origTris, List<int> candVerts, int[] triComp, int[] triLocalIdx)
            {
                this.owner = owner;
                this.compId = compId;
                this.nOrig = origTris.Count;
                this.origTris = origTris;
                this.candVerts = candVerts;
                this.triComp = triComp;
                this.triLocalIdx = triLocalIdx;
                int cap = nOrig + candVerts.Count * 4;
                tris = new List<Index3i>(cap);
                grp = new List<int>(cap);
                alive = new List<bool>(cap);
                triPos = new List<int>(cap * 3);
                for (int i = 0; i < nOrig; ++i) {
                    int t = origTris[i];
                    tris.Add(owner.Tris[t]);
                    grp.Add(owner.group[t]);
                    alive.Add(true);
                    triPos.Add(-1); triPos.Add(-1); triPos.Add(-1);
                }
            }

            [MethodImpl(JitHints.Optimize)]
            int local_vert(int p)
            {
                int lv;
                if (ptMap.TryGetValue(p, out lv))
                    return lv;
                lv = lvTris.Count;
                ptMap[p] = lv;
                int s = owner.vtStart[p], e = owner.vtStart[p + 1];
                var list = new List<int>(Math.Max(6, e - s));
                bool border = false;
                for (int k = s; k < e; ++k) {
                    int t = owner.vtTris[k];
                    if (triComp[t] == compId) {
                        int lt = triLocalIdx[t];
                        set_tri_pos(triPos, tris, lt, p, -1, list.Count);
                        list.Add(lt);
                    } else {
                        border = true;
                    }
                }
                lvTris.Add(list);
                lvBorder.Add(border);
                lvRemoved.Add(false);
                return lv;
            }

            [MethodImpl(JitHints.Optimize)]
            List<int> local_incident(int p)
            {
                int lv = local_vert(p);
                List<int> l = lvTris[lv];
                if (l == null) {
                    l = new List<int>(6);
                    lvRemoved[lv] = false;
                    lvTris[lv] = l;
                }
                return l;
            }

            [MethodImpl(JitHints.Optimize)]
            void local_add_incident(int lt, int corner, int p)
            {
                List<int> l = local_incident(p);
                triPos[3 * lt + corner] = l.Count;
                l.Add(lt);
            }

            [MethodImpl(JitHints.Optimize)]
            void local_remove_incident(int lt, int corner, int p)
            {
                swap_remove(local_incident(p), tris, triPos, lt, corner, p);
            }

            [MethodImpl(JitHints.Optimize)]
            bool is_border(int p)
            {
                return lvBorder[local_vert(p)];
            }

            [MethodImpl(JitHints.Optimize)]
            void record_queried_border(long edgeKey)
            {
                if (queriedSet.Add(edgeKey))
                    queriedList.Add(edgeKey);
            }

            [MethodImpl(JitHints.Optimize)]
            void record_changed_border(long edgeKey)
            {
                if (changedSet.Add(edgeKey))
                    changedList.Add(edgeKey);
            }

            [MethodImpl(JitHints.Optimize)]
            Index3i local_at(int lt, int v)
            {
                Index3i f = tris[lt];
                return (f.a == v) ? f : (f.b == v) ? new Index3i(f.b, f.c, f.a) : new Index3i(f.c, f.a, f.b);
            }

            [MethodImpl(JitHints.Optimize)]
            bool has_external_edge(int a, int b)
            {
                int sa = owner.vtStart[a], ea = owner.vtStart[a + 1];
                int sb = owner.vtStart[b], eb = owner.vtStart[b + 1];
                int s = sa, e = ea, other = b;
                // Perf-only choice (output-equivalent): scanning the shorter CSR range checks the same external edges.
                if (eb - sb < ea - sa) { s = sb; e = eb; other = a; }
                for (int k = s; k < e; ++k) {
                    int t = owner.vtTris[k];
                    if (triComp[t] == compId)
                        continue;
                    Index3i f = owner.Tris[t];
                    if (f.a == other || f.b == other || f.c == other)
                        return true;
                }
                return false;
            }

            [MethodImpl(JitHints.Optimize)]
            bool local_has_edge(int a, int b)
            {
                int lva = local_vert(a);
                if (lvRemoved[lva])
                    return false;
                List<int> la = lvTris[lva];
                if (la != null) {
                    // (a local triangle with the edge is in the lists of both ends: the shorter list is scanned for it, which
                    // is O(1) instead of O(degree) next to a hub; the answer is the same)
                    List<int> scan = la;
                    int other = b;
                    int lvbScan;
                    if (ptMap.TryGetValue(b, out lvbScan) && lvRemoved[lvbScan] == false && lvTris[lvbScan] != null && lvTris[lvbScan].Count < la.Count) {
                        scan = lvTris[lvbScan];
                        other = a;
                    }
                    for (int i = 0; i < scan.Count; ++i) {
                        Index3i f = tris[scan[i]];
                        if (f.a == other || f.b == other || f.c == other)
                            return true;
                    }
                }
                if (lvBorder[lva] == false)
                    return false;
                int lvb = local_vert(b);
                if (lvBorder[lvb] == false)
                    return false;
                // Defensive read-set record: on a valid arrangement, an absent border chord (a, b) cannot be created
                // by another component unless the open segment lies inside both components' regions (in which case the
                // arrangement already contains edges along it), and concurrent creation by two components already collides
                // in changed-border sets.
                // Stryker disable once Statement: defensive read-set guard (equivalent on arrangement inputs)
                record_queried_border(ExactMeshArrangement.EdgeKey(a, b));
                return has_external_edge(a, b);
            }

            // the edges b - c of the triangles (v, b, c) around v, by EdgeKey (the link edges of v), once per removal
            [MethodImpl(JitHints.Optimize)]
            HashSet<long> local_link_edges(int v)
            {
                List<int> lv = local_incident(v);
                var set = new HashSet<long>(EdgeKeyComparer.Instance);
                for (int i = 0; i < lv.Count; ++i) {
                    Index3i f = local_at(lv[i], v);
                    set.Add(ExactMeshArrangement.EdgeKey(f.b, f.c));
                }
                return set;
            }

            [MethodImpl(JitHints.Optimize)]
            List<List<int>> local_fan(int v)
            {
                List<int> list = local_incident(v);
                int n = list.Count;
                if (n < 3)
                    return null;
                var next = new Dictionary<int, int>(n);
                var ends = new HashSet<int>();
                for (int i = 0; i < n; ++i) {
                    int lt = list[i];
                    Index3i f = local_at(lt, v);
                    if (next.ContainsKey(f.b) || ends.Add(f.c) == false)
                        return null;
                    next[f.b] = lt;
                }
                int start = local_at(list[0], v).b;
                for (int i = 1; i < n; ++i) {
                    int b = local_at(list[i], v).b;
                    if (owner.arr.ComparePoints(b, start) < 0)
                        start = b;
                }
                var cycle = new List<int>(n);
                var tri = new List<int>(n);
                int x = start;
                for (int step = 0; step < n; ++step) {
                    int lt;
                    if (next.TryGetValue(x, out lt) == false)
                        return null;
                    cycle.Add(x);
                    tri.Add(lt);
                    x = local_at(lt, v).c;
                    if (x == start) {
                        if (step + 1 != n)
                            return null;
                        break;
                    }
                }
                if (cycle.Count != n || x != start)
                    return null;
                var features = new List<int>(2);
                for (int i = 0; i < n; ++i)
                    if (grp[tri[i]] != grp[tri[(i + n - 1) % n]]) {
                        if (features.Count == 2)
                            return null;
                        features.Add(i);
                    }
                var polys = new List<List<int>>();
                if (features.Count == 0) {
                    cycle.Add(grp[tri[0]]);
                    polys.Add(cycle);
                    return polys;
                }
                if (features.Count != 2)
                    return null;
                int i0 = features[0], i1 = features[1];
                int g0 = grp[tri[i0]], g1 = grp[tri[i1]];
                if (owner.groupPlane[g0] == owner.groupPlane[g1])
                    return null;
                var p0 = new List<int>();
                for (int i = i0; ; i = (i + 1) % n) {
                    p0.Add(cycle[i]);
                    if (i == i1) break;
                }
                var p1 = new List<int>();
                for (int i = i1; ; i = (i + 1) % n) {
                    p1.Add(cycle[i]);
                    if (i == i0) break;
                }
                p0.Add(g0);
                p1.Add(g1);
                polys.Add(p0);
                polys.Add(p1);
                return polys;
            }

            [MethodImpl(JitHints.Optimize)]
            int local_remove(int v, Dictionary<int, int> candOfPoint, MinDegreeHeap heap, List<int> touched)
            {
                List<List<int>> polys = local_fan(v);
                if (polys == null)
                    return 0;
                var add = new List<Index3i>();
                var addGroup = new List<int>();
                for (int pi = 0; pi < polys.Count; ++pi) {
                    List<int> poly = polys[pi];
                    int g = poly[poly.Count - 1];
                    poly.RemoveAt(poly.Count - 1);
                    if (owner.hole_clip(g, v, poly, polys.Count == 2, add, ref earTests, ref earExactOrients, ref kernelFallbacks) == false)
                        return 0;
                    while (addGroup.Count < add.Count)
                        addGroup.Add(g);
                }
                // (the link edges of v as a set: the old scan of v's triangles is linkEdges.Contains(EdgeKey(a, b)), the same answer
                // without a scan of v's triangles per edge)
                HashSet<long> linkEdges = local_link_edges(v);
                for (int i = 0; i < add.Count; ++i) {
                    Index3i f = add[i];
                    for (int k = 0; k < 3; ++k) {
                        int a = f[k], b = f[(k + 1) % 3];
                        if (local_has_edge(a, b) && linkEdges.Contains(ExactMeshArrangement.EdgeKey(a, b)) == false)
                            return 0;
                    }
                }
                for (int i = 0; i < add.Count; ++i) {
                    Index3i f = add[i];
                    for (int k = 0; k < 3; ++k) {
                        int a = f[k], b = f[(k + 1) % 3];
                        if (is_border(a) && is_border(b) && linkEdges.Contains(ExactMeshArrangement.EdgeKey(a, b)) == false)
                            record_changed_border(ExactMeshArrangement.EdgeKey(a, b));
                    }
                }
                int lvv = local_vert(v);
                List<int> lv = local_incident(v);
                removeDegreeSum += lv.Count;
                for (int i = 0; i < lv.Count; ++i) {
                    int lt = lv[i];
                    alive[lt] = false;
                    Index3i f = tris[lt];
                    if (f.a != v) {
                        local_remove_incident(lt, 0, f.a);
                        if (touched != null && candOfPoint.TryGetValue(f.a, out int lpa) && heap.Contains(lpa)) touched.Add(f.a);
                    }
                    if (f.b != v) {
                        local_remove_incident(lt, 1, f.b);
                        if (touched != null && candOfPoint.TryGetValue(f.b, out int lpb) && heap.Contains(lpb)) touched.Add(f.b);
                    }
                    if (f.c != v) {
                        local_remove_incident(lt, 2, f.c);
                        if (touched != null && candOfPoint.TryGetValue(f.c, out int lpc) && heap.Contains(lpc)) touched.Add(f.c);
                    }
                }
                lvTris[lvv] = null;
                lvRemoved[lvv] = true;
                for (int i = 0; i < add.Count; ++i) {
                    int lt = tris.Count;
                    Index3i f = add[i];
                    tris.Add(f);
                    grp.Add(addGroup[i]);
                    alive.Add(true);
                    triPos.Add(-1); triPos.Add(-1); triPos.Add(-1);
                    local_add_incident(lt, 0, f.a);
                    local_add_incident(lt, 1, f.b);
                    local_add_incident(lt, 2, f.c);
                }
                removed++;
                return add.Count;
            }

            [MethodImpl(JitHints.Optimize)]
            void local_delaunay()
            {
                long nGlobalOrig = owner.Tris.Count;
                var triStamp = new long[tris.Count];
                for (int lt = 0; lt < nOrig; ++lt)
                    triStamp[lt] = origTris[lt];
                for (int lt = nOrig; lt < tris.Count; ++lt)
                    triStamp[lt] = nGlobalOrig + (lt - nOrig);
                long stampClock = nGlobalOrig + (tris.Count - nOrig);

                var flipQueue = new List<long>();
                var queued = new HashSet<long>(EdgeKeyComparer.Instance);
                for (int lt = nOrig; lt < tris.Count; ++lt)
                    if (alive[lt])
                        for (int k = 0; k < 3; ++k) {
                            int a = tris[lt][k], b = tris[lt][(k + 1) % 3];
                            if (queued.Add(ExactMeshArrangement.EdgeKey(a, b)))
                                flipQueue.Add(directed(a, b));
                        }
                var pending = new HashSet<long>(EdgeKeyComparer.Instance);
                for (int i = 0; i < flipQueue.Count; ++i) {
                    long d = flipQueue[i];
                    pending.Add(ExactMeshArrangement.EdgeKey((int)(d >> 32), (int)(d & 0xFFFFFFFF)));
                }
                var work = new Queue<long>(flipQueue);
                var two = new List<int>(2);
                while (work.Count > 0) {
                    long e = work.Dequeue();
                    int x = (int)(e >> 32), y = (int)(e & 0xFFFFFFFF);
                    pending.Remove(ExactMeshArrangement.EdgeKey(x, y));
                    int lvx = local_vert(x);
                    if (lvRemoved[lvx])
                        continue;
                    int lvy = local_vert(y);
                    if (lvRemoved[lvy])
                        continue;
                    List<int> lx = lvTris[lvx], ly = lvTris[lvy];
                    List<int> lscan = (ly.Count < lx.Count) ? ly : lx;
                    int other = (ly.Count < lx.Count) ? x : y;
                    delaunayScans += lscan.Count;
                    two.Clear();
                    for (int i = 0; i < lscan.Count; ++i) {
                        int lt = lscan[i];
                        Index3i f = tris[lt];
                        if (f.a == other || f.b == other || f.c == other)
                            two.Add(lt);
                    }
                    if (two.Count != 2)
                        continue;
                    int ia = two[0], ib = two[1];
                    if (triStamp[ia] > triStamp[ib]) { int tmp = ia; ia = ib; ib = tmp; }
                    if (grp[ia] != grp[ib])
                        continue;
                    bool xyBorder = lvBorder[lvx] && lvBorder[lvy];
                    if (xyBorder) {
                        // Defensive read-set record: if has_external_edge(x, y) is true, another component also holds
                        // border edge (x, y) and cannot remove it (neither border endpoint can be removed, and
                        // local_delaunay skips any edge with an external copy). If it is false and this component
                        // flips (x, y), record_changed_border below already records the write.
                        // Stryker disable once Statement: defensive read-set guard (equivalent on arrangement inputs)
                        record_queried_border(ExactMeshArrangement.EdgeKey(x, y));
                        if (has_external_edge(x, y))
                            continue;
                    }
                    int g = grp[ia];
                    Index3i t1 = local_at(ia, x), t2 = local_at(ib, x);
                    if (t1.b != y) { Index3i tmp = t1; t1 = t2; t2 = tmp; }
                    if (t1.b != y || t2.c != y)
                        continue;
                    int p = t1.c, q = t2.b;
                    if (p == q || owner.groupSign[g] * owner.arr.InCircle(owner.groupTri[g], x, y, p, q) <= 0)
                        continue;
                    if (owner.orient(g, p, x, q) <= 0 || owner.orient(g, q, y, p) <= 0 || local_has_edge(p, q))
                        continue;
                    if (xyBorder)
                        record_changed_border(ExactMeshArrangement.EdgeKey(x, y));
                    if (is_border(p) && is_border(q))
                        record_changed_border(ExactMeshArrangement.EdgeKey(p, q));
                    Index3i fa = tris[ia], fb = tris[ib];
                    local_remove_incident(ia, 0, fa.a); local_remove_incident(ia, 1, fa.b); local_remove_incident(ia, 2, fa.c);
                    local_remove_incident(ib, 0, fb.a); local_remove_incident(ib, 1, fb.b); local_remove_incident(ib, 2, fb.c);
                    tris[ia] = new Index3i(p, x, q);
                    tris[ib] = new Index3i(q, y, p);
                    local_add_incident(ia, 0, p); local_add_incident(ia, 1, x); local_add_incident(ia, 2, q);
                    local_add_incident(ib, 0, q); local_add_incident(ib, 1, y); local_add_incident(ib, 2, p);
                    triStamp[ia] = ++stampClock;
                    triStamp[ib] = ++stampClock;
                    flips++;
                    long e0 = directed(x, q), e1 = directed(q, y), e2 = directed(y, p), e3 = directed(p, x);
                    if (pending.Add(ExactMeshArrangement.EdgeKey(x, q))) work.Enqueue(e0);
                    if (pending.Add(ExactMeshArrangement.EdgeKey(q, y))) work.Enqueue(e1);
                    if (pending.Add(ExactMeshArrangement.EdgeKey(y, p))) work.Enqueue(e2);
                    if (pending.Add(ExactMeshArrangement.EdgeKey(p, x))) work.Enqueue(e3);
                }
            }

            [MethodImpl(JitHints.Optimize)]
            public ComponentResult Run()
            {
                int nCand = candVerts.Count;
                var candNewStart = new int[nCand];
                var candNewCount = new int[nCand];
                int[] popOrder = null;
                int[] popDeg = null;
                if (owner.MinDegreeOrder) {
                    popOrder = new int[nCand];
                    popDeg = new int[nCand];
                    var candOfPoint = new Dictionary<int, int>(nCand);
                    var heap = new MinDegreeHeap(nCand);
                    for (int lp = 0; lp < nCand; ++lp) {
                        int v = candVerts[lp];
                        candOfPoint[v] = lp;
                        heap.Push(lp, owner.vtStart[v + 1] - owner.vtStart[v], lp);
                    }
                    var touched = new List<int>(16);
                    int step = 0;
                    while (heap.Count > 0) {
                        int d;
                        int lp = heap.Pop(out d);
                        popOrder[step] = lp;
                        popDeg[step] = d;
                        step++;
                        int v = candVerts[lp];
                        candNewStart[lp] = tris.Count;
                        touched.Clear();
                        int nc = local_remove(v, candOfPoint, heap, touched);
                        candNewCount[lp] = nc;
                        if (nc > 0) {
                            for (int i = 0; i < touched.Count; ++i) {
                                int u = touched[i];
                                int lvu = local_vert(u);
                                List<int> lu = lvTris[lvu];
                                heap.Update(candOfPoint[u], lu != null ? lu.Count : 0);
                            }
                        }
                    }
                } else {
                    for (int i = 0; i < nCand; ++i) {
                        candNewStart[i] = tris.Count;
                        candNewCount[i] = local_remove(candVerts[i], null, null, null);
                    }
                }
                local_delaunay();
                return new ComponentResult {
                    Tris = tris,
                    Grp = grp,
                    Alive = alive,
                    CandNewStart = candNewStart,
                    CandNewCount = candNewCount,
                    PopOrder = popOrder,
                    PopDeg = popDeg,
                    QueriedBorder = queriedList,
                    ChangedBorder = changedList,
                    Removed = removed,
                    Flips = flips,
                    EarTests = earTests,
                    EarExactOrients = earExactOrients,
                    KernelFallbacks = kernelFallbacks,
                    DelaunayScans = delaunayScans,
                    RemoveDegreeSum = removeDegreeSum
                };
            }
        }

        /// <summary> the remaining triangles, in a deterministic order </summary>
        [MethodImpl(JitHints.Optimize)]
        public List<Index3i> Result()
        {
            var r = new List<Index3i>();
            for (int i = 0; i < Tris.Count; ++i)
                if (alive[i])
                    r.Add(Tris[i]);
            return r;
        }

        /// <summary> tests: the groups (group_of) of the remaining triangles, in the order of Result() </summary>
        internal List<int> ResultGroups()
        {
            var r = new List<int>();
            for (int i = 0; i < Tris.Count; ++i)
                if (alive[i])
                    r.Add(group_of(i));
            return r;
        }

        // for each triangle of Result(), in its order, its index i here (for group_of)
        internal List<int> ResultSlots()
        {
            var r = new List<int>();
            for (int i = 0; i < Tris.Count; ++i)
                if (alive[i])
                    r.Add(i);
            return r;
        }

        /// <summary> tests: the exact incircle sign of (p, q, r, s) in the projection of group g, oriented like the group </summary>
        internal int incircle(int g, int p, int q, int r, int s)
        {
            return groupSign[g] * arr.InCircle(groupTri[g], p, q, r, s);
        }

        /// <summary>
        /// The remaining triangles together with their exact (source, flipped) provenance (only when constructed with
        /// preserveSources = true, where every group corresponds to one input triangle and orientation).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal List<Index3i> Result(out List<int> outSource, out List<bool> outFlipped)
        {
            if (preserveSources == false)
                throw new InvalidOperationException("ExactPlanarSimplify.Result(outSource, outFlipped) requires EnablePreserveSources() before Run().");
            var r = new List<Index3i>();
            outSource = new List<int>();
            outFlipped = new List<bool>();
            for (int i = 0; i < Tris.Count; ++i) {
                if (alive[i] == false)
                    continue;
                r.Add(Tris[i]);
                int g = group[i];
                if (g >= 0) {
                    outSource.Add(groupSource[g]);
                    outFlipped.Add(groupFlipped[g]);
                } else {
                    outSource.Add(source[i]);
                    outFlipped.Add(flipped[i]);
                }
            }
            return r;
        }

        /// <summary>
        /// The remaining triangles together with their preserved group key (only when constructed with non-null
        /// triGroupKeys and preserveSources = false).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal List<Index3i> Result(out List<int> outGroups)
        {
            if (triGroupKeys == null)
                throw new InvalidOperationException("ExactPlanarSimplify.Result(outGroups) requires SetGroupKeys() before Run().");
            var r = new List<Index3i>();
            outGroups = new List<int>();
            for (int i = 0; i < Tris.Count; ++i) {
                if (alive[i] == false)
                    continue;
                r.Add(Tris[i]);
                int g = group[i];
                outGroups.Add(g >= 0 ? groupKey[g] : triGroupKeys[source[i]]);
            }
            return r;
        }

        // the triangle rotated to start at v: (v, p, q)
        [MethodImpl(JitHints.Optimize)]
        Index3i at(int t, int v)
        {
            Index3i f = Tris[t];
            return (f.a == v) ? f : (f.b == v) ? new Index3i(f.b, f.c, f.a) : new Index3i(f.c, f.a, f.b);
        }

        /// <summary>
        /// The polygons around v to retriangulate (each counter-clockwise in its group's plane, with the group as
        /// the last element), or null if v cannot be removed.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        List<List<int>> fan(int v)
        {
            List<int> list = incident(v);
            int n = list.Count;
            if (n < 3)
                return null;
            // link edges p -> q of the triangles (v, p, q); every link vertex starts and ends one of them exactly
            // once (each edge v-x has two triangles, in opposite directions)
            var next = new Dictionary<int, int>(n);     // p -> triangle
            var ends = new HashSet<int>();
            foreach (int t in list) {
                Index3i f = at(t, v);
                if (next.ContainsKey(f.b) || ends.Add(f.c) == false)
                    return null;
                next[f.b] = t;
            }
            foreach (int q in ends)
                if (next.ContainsKey(q) == false)
                    return null;
            // one cycle; feature edges: where the group changes. It starts at the smallest link point (ComparePoints), not at
            // a corner of v's first triangle: the hole of a flat region is clipped from the start of its cycle, and the flips
            // towards Delaunay leave the choice where the filter does not decide (points on a circle), so a start that
            // follows the order of the triangles made the triangulation depend on the order of the input (#1464)
            int start = at(list[0], v).b;
            for (int i = 1; i < n; ++i) {
                int b = at(list[i], v).b;
                if (arr.ComparePoints(b, start) < 0)
                    start = b;
            }
            var cycle = new List<int>(n);       // link vertices in order
            var tri = new List<int>(n);         // triangle (v, cycle[i], cycle[i+1])
            int x = start;
            do {
                int t = next[x];
                cycle.Add(x);
                tri.Add(t);
                x = at(t, v).c;
            } while (x != start && cycle.Count <= n);
            if (cycle.Count != n)
                return null;
            var features = new List<int>(2);    // i: edge v-cycle[i] separates tri[i-1] and tri[i]
            for (int i = 0; i < n; ++i)
                if (group_of(tri[i]) != group_of(tri[(i + n - 1) % n])) {
                    if (features.Count == 2)
                        return null;
                    features.Add(i);
                }
            var polys = new List<List<int>>();
            if (features.Count == 0) {
                cycle.Add(group_of(tri[0]));
                polys.Add(cycle);
                return polys;
            }
            if (features.Count != 2)
                return null;
            int i0 = features[0], i1 = features[1];
            int g0 = group_of(tri[i0]), g1 = group_of(tri[i1]);
            if (groupPlane[g0] == groupPlane[g1])
                return null;
            // the two edges lie on the line where the planes meet, on opposite sides of v (they do not overlap):
            // each side is a polygon cycle[i0..i1] (resp. cycle[i1..i0]) closed by a straight edge through v
            var p0 = new List<int>();
            for (int i = i0; ; i = (i + 1) % n) {
                p0.Add(cycle[i]);
                if (i == i1) break;
            }
            var p1 = new List<int>();
            for (int i = i1; ; i = (i + 1) % n) {
                p1.Add(cycle[i]);
                if (i == i0) break;
            }
            p0.Add(g0);
            p1.Add(g1);
            polys.Add(p0);
            polys.Add(p1);
            return polys;
        }

        [MethodImpl(JitHints.Optimize)]
        bool has_edge(int a, int b)
        {
            if (has_incidence(a) == false)
                return false;
            // (a triangle with the edge is in the lists of both ends: the shorter one is scanned, the same answer in O(1)
            // instead of O(degree) next to a hub)
            if (has_incidence(b) && incidence_count(b) < incidence_count(a)) {
                int t = a;
                a = b;
                b = t;
            }
            List<int> l = vtList[a];
            if (l == null) {
                for (int k = vtStart[a]; k < vtStart[a + 1]; ++k) {
                    Index3i f = Tris[vtTris[k]];
                    if (f.a == b || f.b == b || f.c == b)
                        return true;
                }
                return false;
            }
            foreach (int t in l) {
                Index3i f = Tris[t];
                if (f.a == b || f.b == b || f.c == b)
                    return true;
            }
            return false;
        }

        [MethodImpl(JitHints.Optimize)]
        bool remove(int v, int[] candOfPoint, MinDegreeHeap heap, List<int> touched)
        {
            List<List<int>> polys = fan(v);
            if (polys == null)
                return false;
            var add = new List<Index3i>();
            var addGroup = new List<int>();
            foreach (List<int> poly in polys) {
                int g = poly[poly.Count - 1];
                poly.RemoveAt(poly.Count - 1);
                if (hole_clip(g, v, poly, polys.Count == 2, add, ref EarTests, ref EarExactOrients, ref KernelFallbacks) == false)
                    return false;
                while (addGroup.Count < add.Count)
                    addGroup.Add(g);
            }
            // the new edges must not exist elsewhere (they cannot in a valid arrangement; checked for safety); the link edges
            // of v as a set (a - b is an edge of a triangle around v that is not incident to v: it stays; one set instead of a scan of v's triangles per edge)
            var linkEdges = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (int t in incident(v)) {
                Index3i lf = at(t, v);
                linkEdges.Add(ExactMeshArrangement.EdgeKey(lf.b, lf.c));
            }
            foreach (Index3i f in add)
                for (int k = 0; k < 3; ++k) {
                    int a = f[k], b = f[(k + 1) % 3];
                    if (has_edge(a, b) && linkEdges.Contains(ExactMeshArrangement.EdgeKey(a, b)) == false)
                        return false;
                }
            List<int> lv = incident(v);
            RemoveDegreeSum += lv.Count;
            for (int i = 0; i < lv.Count; ++i) {
                int t = lv[i];
                alive[t] = false;
                Index3i f = Tris[t];
                if (f.a != v) {
                    remove_incident(t, 0, f.a);
                    if (touched != null && candOfPoint[f.a] >= 0 && heap.Contains(candOfPoint[f.a])) touched.Add(f.a);
                }
                if (f.b != v) {
                    remove_incident(t, 1, f.b);
                    if (touched != null && candOfPoint[f.b] >= 0 && heap.Contains(candOfPoint[f.b])) touched.Add(f.b);
                }
                if (f.c != v) {
                    remove_incident(t, 2, f.c);
                    if (touched != null && candOfPoint[f.c] >= 0 && heap.Contains(candOfPoint[f.c])) touched.Add(f.c);
                }
            }
            vtList[v] = null;
            vtRemoved[v] = true;
            for (int i = 0; i < add.Count; ++i) {
                int t = Tris.Count;
                Index3i f = add[i];
                Tris.Add(f);
                group.Add(addGroup[i]);
                alive.Add(true);
                triPos.Add(-1); triPos.Add(-1); triPos.Add(-1);
                add_incident(t, 0, f.a);
                add_incident(t, 1, f.b);
                add_incident(t, 2, f.c);
            }
            Removed++;
            return true;
        }

        /// <summary> tests: false switches the box and half-plane prefilters of ear_clip off (the plain loop over all points) </summary>
        internal bool EarPrefilter = true;

        /// <summary> orient() calls of ear_clip made because the floating-point filter left the sign open (for tests: the exact calls the filter saves) </summary>
        internal long EarExactOrients;
        /// <summary> points x that ear_clip tested against a triangle </summary>
        internal long EarTests;

        // x lies in the closed counter-clockwise triangle (a, b, c): orient(a, b, x), orient(b, c, x) and orient(c, a, x) are all
        // >= 0. Any one of them that the floating-point filter shows to be negative decides the answer false (the exact sign has the
        // sign of the filter's, see ExactMeshArrangement.EdgeSign), so the exact orient (which for x on a line of the triangle is 0 and always
        // runs the exact stage) is called only for the signs the filter left open, and only if none is negative. The value is the
        // AND of the same three exact signs as before.
        [MethodImpl(JitHints.Optimize)]
        internal bool in_closed_triangle(int g, int a, int b, int c, int x)
        {
            var f = arr.BeginTriangleFilter(groupTri[g], a, b, c);
            return in_closed_triangle(g, a, b, c, x, ref f, ref EarTests, ref EarExactOrients);
        }

        [MethodImpl(JitHints.Optimize)]
        bool in_closed_triangle(int g, int a, int b, int c, int x, ref ExactMeshArrangement.TriangleFilter f, ref long earTests, ref long earExactOrients)
        {
            earTests++;
            int sg = groupSign[g];
            int s1 = sg * arr.EdgeSign(ref f, 0, x);
            if (s1 < 0) return false;
            int s2 = sg * arr.EdgeSign(ref f, 1, x);
            if (s2 < 0) return false;
            int s3 = sg * arr.EdgeSign(ref f, 2, x);
            if (s3 < 0) return false;
            if (s1 == 0) { earExactOrients++; if (orient(g, a, b, x) < 0) return false; }
            if (s2 == 0) { earExactOrients++; if (orient(g, b, c, x) < 0) return false; }
            if (s3 == 0) { earExactOrients++; if (orient(g, c, a, x) < 0) return false; }
            return true;
        }

        // the box of a point in the coordinates (i, j): its approximation widened by its error and by a relative margin that covers the
        // roundings of the widening (2^-50 of the largest magnitude involved). A coordinate that is not finite gives the whole line, so
        // that the point is never skipped
        [MethodImpl(JitHints.Optimize)]
        void point_box(int x, int i, int j, out double loI, out double hiI, out double loJ, out double hiJ)
        {
            Vector3d a = arr.Approx(x);
            double e = arr.ApproxError(x);
            box_axis(a[i], e, out loI, out hiI);
            box_axis(a[j], e, out loJ, out hiJ);
        }

        [MethodImpl(JitHints.Optimize)]
        internal static void box_axis(double v, double e, out double lo, out double hi)
        {
            double w = (v < 0 ? -v : v) + e;
            double margin = w * 8.8817841970012523e-16 + 1e-300;     // 2^-50 w
            if (!(w <= double.MaxValue / 4) || !(e >= 0)) {
                lo = double.NegativeInfinity; hi = double.PositiveInfinity;
                return;
            }
            lo = v - e - margin;
            hi = v + e + margin;
        }

        // true if the floating-point filter shows that the point j lies strictly on the outer side of one of the edges (a, b), (b, c),
        // (c, a) of the counter-clockwise ear triangle: the same decision as the first stage of in_closed_triangle (EdgeSign: the same
        // orient2d_approx, the same bounds), from local copies of the approximations. sgn is the product of the group's sign and the
        // plane's, so that a negative filtered sign (the point is outside) is a negative product. False where the filter does not decide
        // or an error bound is not a number
        [MethodImpl(JitHints.Optimize)]
        // what both ear loops know of a polygon point: its error-widened box in the plane's axes, its approximation and the error bound of
        // the approximation (the half-plane filter's input)
        internal void ear_point(int p, int axI, int axJ, out double loI, out double hiI, out double loJ, out double hiJ, out Vector3d apx, out double apxErr)
        {
            point_box(p, axI, axJ, out loI, out hiI, out loJ, out hiJ);
            apx = arr.Approx(p);
            apxErr = arr.ApproxError(p);
        }

        internal static bool outside_by_filter(Vector3d[] ap, double[] er, int ia, int ib, int ic, int jx, int axI, int axJ, int sgn)
        {
            double ex = er[jx];
            for (int edge = 0; edge < 3; ++edge) {
                int u = edge == 0 ? ia : (edge == 1 ? ib : ic);
                int w = edge == 0 ? ib : (edge == 1 ? ic : ia);
                double e = er[u];
                if (!(e >= 0) || !(er[w] >= 0) || !(ex >= 0))
                    return false;
                if (er[w] > e) e = er[w];
                if (ex > e) e = ex;
                double err;
                double fdet = ExactMeshArrangement.orient2d_approx(ap[u], ap[w], ap[jx], axI, axJ, e, out err);
                if (fdet > err) { if (sgn < 0) return true; }
                else if (-fdet > err) { if (sgn > 0) return true; }
            }
            return false;
        }

        /// <summary> V2: the hole of a removed point is triangulated by kernel ears (kernel_ears); false: ear_clip, as before (tests) </summary>
        internal bool KernelEars = true;
        /// <summary> holes that kernel_ears did not triangulate, so ear_clip did (design note section 9: none for a valid star) </summary>
        internal long KernelFallbacks;

        // the hole of v: kernel ears, or ear_clip where kernel_ears gives up (counted)
        [MethodImpl(JitHints.Optimize)]
        internal bool hole_clip(int g, int v, List<int> poly, bool half, List<Index3i> add, ref long earTests, ref long earExactOrients, ref long kernelFallbacks)
        {
            // (a side of fewer than three points: one triangle on a side of a crease point, which an exact arrangement does not have,
            // because a point inside the straight edge of two planes would make it of zero area; the point stays. ear_clip would read
            // p[2] past the end)
            if (poly.Count < 3)
                return false;
            if (KernelEars) {
                int start = add.Count;
                if (kernel_ears(g, v, poly, half, add))
                    return true;
                while (add.Count > start)
                    add.RemoveAt(add.Count - 1);
                kernelFallbacks++;
            }
            return ear_clip(g, poly, add, ref earTests, ref earExactOrients);
        }

        // Triangulates the hole of the removed point v by kernel ears (design note PLANAR_SIMPLIFY_REGIONS.md section 9): poly is the
        // link of v, counter-clockwise; whole star (half false): v inside the polygon; half star (half true): v on the closing edge
        // poly[m-1] - poly[0]. A link point k is an ear when the quad (v, prev, k, next) is strictly convex: prev, k, next turn strictly
        // left and v lies strictly on the other side of the chord prev - next. Clipping it is the flip of the spoke v - k, and the star
        // stays a star. Every point is tested again only when a neighbour was clipped (a queue in link order), so the hole costs O(m)
        // exact orientations and no emptiness test. Ends with one triangle, or with the two of a quadrilateral whose diagonal holds v
        // (section 9.2). False, with add unchanged in meaning (the caller drops what was added), where the precondition does not hold
        // (a star triangle not strictly counter-clockwise, a link that turns around v other than once, or for a half star v not
        // strictly inside the closing edge) or no end state is reached: then ear_clip triangulates the hole
        [MethodImpl(JitHints.Optimize)]
        internal bool kernel_ears(int g, int v, List<int> poly, bool half, List<Index3i> add)
        {
            int m = poly.Count;
            if (m < 3)
                return false;
            int p0 = poly[0], p1 = poly[1];
            // the star triangles (v, poly[k], poly[k + 1]) strictly counter-clockwise (v strictly inside the kernel)
            int pairs = half ? m - 1 : m;
            for (int k = 0; k < pairs; ++k)
                if (orient(g, v, poly[k], poly[k + 1 == m ? 0 : k + 1]) <= 0)
                    return false;
            // the turn of the link around v (section 9.1): the side of each point to the line v - p0. A whole star: no point after p1 in
            // the direction of p0 and no step from the right side to the left side (each would be one more turn). A half star: every
            // inner point strictly left, the last one on the line (then opposite p0: the star triangle before it turns by less than pi)
            int prevSide = orient(g, v, p0, p1);
            for (int k = 2; k < m; ++k) {
                int side = orient(g, v, p0, poly[k]);
                if (half) {
                    if (k < m - 1 ? side <= 0 : side != 0)
                        return false;
                } else {
                    if (side == 0 && orient(g, v, p1, poly[k]) < 0)
                        return false;
                    if (prevSide < 0 && side > 0)
                        return false;
                }
                prevSide = side;
            }
            var prv = new int[m];
            var nxt = new int[m];
            var gone = new bool[m];
            for (int k = 0; k < m; ++k) {
                prv[k] = k == 0 ? m - 1 : k - 1;
                nxt[k] = k + 1 == m ? 0 : k + 1;
            }
            // (the ends of a half star enter the queue too, but are never ears: v lies on the segment between them, on the end's side
            // of its chord, section 9.3)
            var work = new Queue<int>();
            for (int k = 0; k < m; ++k)
                work.Enqueue(k);
            int count = m;
            while (count > 3 && work.Count > 0) {
                int k = work.Dequeue();
                if (gone[k])
                    continue;
                int a = prv[k], c = nxt[k];
                int pa = poly[a], pk = poly[k], pc = poly[c];
                if (orient(g, pa, pk, pc) <= 0 || orient(g, pa, pc, v) <= 0)
                    continue;
                add.Add(new Index3i(pa, pk, pc));
                gone[k] = true;
                nxt[a] = c;
                prv[c] = a;
                count--;
                work.Enqueue(a);
                work.Enqueue(c);
            }
            var r = new int[4];
            int nr = 0;
            for (int k = 0; k < m && nr <= 4; ++k)
                if (gone[k] == false) {
                    if (nr < 4)
                        r[nr] = poly[k];
                    nr++;
                }
            if (nr == 3) {
                add.Add(new Index3i(r[0], r[1], r[2]));
                return true;
            }
            // no ear and four points left: v lies on a diagonal (section 9.2; only a whole star gets here)
            if (nr == 4 && half == false) {
                if (orient(g, r[0], r[2], v) == 0) {
                    add.Add(new Index3i(r[0], r[1], r[2]));
                    add.Add(new Index3i(r[2], r[3], r[0]));
                    return true;
                }
                if (orient(g, r[1], r[3], v) == 0) {
                    add.Add(new Index3i(r[1], r[2], r[3]));
                    add.Add(new Index3i(r[3], r[0], r[1]));
                    return true;
                }
            }
            return false;
        }

        // triangulates a simple counter-clockwise polygon (no repeated vertices) without new vertices
        [MethodImpl(JitHints.Optimize)]
        internal bool ear_clip(int g, List<int> poly, List<Index3i> add)
        {
            return ear_clip(g, poly, add, ref EarTests, ref EarExactOrients);
        }

        [MethodImpl(JitHints.Optimize)]
        bool ear_clip(int g, List<int> poly, List<Index3i> add, ref long earTests, ref long earExactOrients)
        {
            if (EarPrefilter && arr.DisableFilters == false && poly.Count >= EarIndexFrom) {
                int r = ear_clip_indexed(g, poly, add, ref earTests, ref earExactOrients);
                if (r >= 0)
                    return r == 1;
            }
            var p = new List<int>(poly);
            // the boxes of the points (their approximations widened by their errors, in the projection of the group's plane): a point whose
            // box is disjoint from the box of an ear's three corners lies outside the closed triangle, so the closed-triangle test would
            // say false; it is not run for it. The ear chosen is the same, only the tests that cannot say true are saved (#2257: a
            // polygon of m points cost m tests per ear, and the polygons grow with the size of the flat region)
            double[] loI = null, hiI = null, loJ = null, hiJ = null;
            Vector3d[] apx = null;
            double[] apxErr = null;
            int axI = 0, axJ = 0;
            if (EarPrefilter && arr.DisableFilters == false && p.Count > 8) {
                axI = (groupTri[g].Axis + 1) % 3; axJ = (groupTri[g].Axis + 2) % 3;
                loI = new double[p.Count]; hiI = new double[p.Count]; loJ = new double[p.Count]; hiJ = new double[p.Count];
                apx = new Vector3d[p.Count]; apxErr = new double[p.Count];
                for (int k = 0; k < p.Count; ++k)
                    ear_point(p[k], axI, axJ, out loI[k], out hiI[k], out loJ[k], out hiJ[k], out apx[k], out apxErr[k]);
            }
            while (p.Count > 3) {
                int n = p.Count;
                bool found = false;
                for (int i = 0; i < n && found == false; ++i) {
                    int ia = (i + n - 1) % n, ic = (i + 1) % n;
                    int a = p[ia], b = p[i], c = p[ic];
                    if (orient(g, a, b, c) <= 0)
                        continue;
                    bool empty = true;
                    var filter = arr.BeginTriangleFilter(groupTri[g], a, b, c);
                    double minI = 0, maxI = 0, minJ = 0, maxJ = 0;
                    int sgn = groupSign[g] * groupTri[g].Sign;
                    if (loI != null) {
                        // (no NaN: the bounds are finite or infinite, see box_axis)
                        minI = loI[ia]; if (loI[i] < minI) minI = loI[i]; if (loI[ic] < minI) minI = loI[ic];
                        maxI = hiI[ia]; if (hiI[i] > maxI) maxI = hiI[i]; if (hiI[ic] > maxI) maxI = hiI[ic];
                        minJ = loJ[ia]; if (loJ[i] < minJ) minJ = loJ[i]; if (loJ[ic] < minJ) minJ = loJ[ic];
                        maxJ = hiJ[ia]; if (hiJ[i] > maxJ) maxJ = hiJ[i]; if (hiJ[ic] > maxJ) maxJ = hiJ[ic];
                    }
                    for (int j = 0; j < n && empty; ++j) {
                        int x = p[j];
                        if (x == a || x == b || x == c)
                            continue;
                        // (the boxes are !(<) and !(>) tests: a NaN bound never skips a point)
                        if (loI != null && (hiI[j] < minI || loI[j] > maxI || hiJ[j] < minJ || loJ[j] > maxJ))
                            continue;
                        if (loI != null && outside_by_filter(apx, apxErr, ia, i, ic, j, axI, axJ, sgn))
                            continue;
                        if (in_closed_triangle(g, a, b, c, x, ref filter, ref earTests, ref earExactOrients))
                            empty = false;
                    }
                    if (empty == false)
                        continue;
                    add.Add(new Index3i(a, b, c));
                    p.RemoveAt(i);
                    if (loI != null) {
                        // (the boxes follow the points)
                        Array.Copy(loI, i + 1, loI, i, n - 1 - i); Array.Copy(hiI, i + 1, hiI, i, n - 1 - i);
                        Array.Copy(loJ, i + 1, loJ, i, n - 1 - i); Array.Copy(hiJ, i + 1, hiJ, i, n - 1 - i);
                        Array.Copy(apx, i + 1, apx, i, n - 1 - i); Array.Copy(apxErr, i + 1, apxErr, i, n - 1 - i);
                    }
                    found = true;
                }
                if (found == false)
                    return false;
            }
            if (orient(g, p[0], p[1], p[2]) <= 0)
                return false;
            add.Add(new Index3i(p[0], p[1], p[2]));
            return true;
        }

        /// <summary> polygons of at least this many points are clipped by ear_clip_indexed (tests may lower it) </summary>
        internal int EarIndexFrom = DefaultEarIndexFrom;
        internal const int DefaultEarIndexFrom = 256;
        /// <summary> polygons clipped by ear_clip_indexed (for tests) </summary>
        internal long EarIndexedPolygons;
        /// <summary> points that ear_clip_indexed's emptiness tests visited (for tests: the work the tree saves) </summary>
        internal long EarPointVisits;

        // ear_clip for large polygons (#2257, B2 lever 2), the same ears in the same order: the polygon is a doubly linked list
        // walked from its first point, as the loop over p from index 0 is (clipping p[i] removes it from the list; the first
        // point is then the next one if p[0] was clipped), so no List.RemoveAt and no shift of the boxes per ear; and the
        // emptiness test asks a LooseQuadtree2d of the points' boxes for the points whose box meets the ear's box. That is a
        // superset of the points the box prefilter of ear_clip keeps (the same closed test: boxes that touch meet), each of
        // which gets the same three tests (the box, the half-plane filter, the exact closed triangle); the others the box
        // prefilter skips anyway. So an ear is empty here iff it is empty there, and every choice is the same. A clipped point
        // leaves the tree (it is no longer a point of the polygon, as it leaves p). Returns 1 / 0 as ear_clip, or -1 where a box
        // is not finite (the tree takes finite boxes only): then ear_clip runs as before
        [MethodImpl(JitHints.Optimize)]
        int ear_clip_indexed(int g, List<int> poly, List<Index3i> add, ref long earTests, ref long earExactOrients)
        {
            int m = poly.Count;
            int axI = (groupTri[g].Axis + 1) % 3, axJ = (groupTri[g].Axis + 2) % 3;
            var v = new EarVisitor {
                LoI = new double[m], HiI = new double[m], LoJ = new double[m], HiJ = new double[m],
                Apx = new Vector3d[m], ApxErr = new double[m], AxI = axI, AxJ = axJ, Poly = poly, Owner = this, G = g,
                Sgn = groupSign[g] * groupTri[g].Sign
            };
            var boxes = new AxisAlignedBox2d[m];
            for (int k = 0; k < m; ++k) {
                ear_point(poly[k], axI, axJ, out v.LoI[k], out v.HiI[k], out v.LoJ[k], out v.HiJ[k], out v.Apx[k], out v.ApxErr[k]);
                if (double.IsInfinity(v.LoI[k]) || double.IsInfinity(v.HiI[k]) || double.IsInfinity(v.LoJ[k]) || double.IsInfinity(v.HiJ[k]))
                    return -1;
                boxes[k] = new AxisAlignedBox2d(new Vector2d(v.LoI[k], v.LoJ[k]), new Vector2d(v.HiI[k], v.HiJ[k]));
            }
            EarIndexedPolygons++;
            var tree = new LooseQuadtree2d(boxes, false);
            var next = new int[m];
            var prev = new int[m];
            for (int k = 0; k < m; ++k) {
                next[k] = k + 1 < m ? k + 1 : 0;
                prev[k] = k > 0 ? k - 1 : m - 1;
            }
            int head = 0, n = m;
            // (m - 2 triangles: one growth of add instead of a doubling chain per polygon)
            if (add.Capacity < add.Count + m)
                add.Capacity = add.Count + m;
            v.EarTests = earTests;
            v.EarExactOrients = earExactOrients;
            v.Visits = 0;
            try {
                while (n > 3) {
                    bool found = false;
                    for (int i = head, tried = 0; tried < n && found == false; i = next[i], ++tried) {
                        int ia = prev[i], ic = next[i];
                        int a = poly[ia], b = poly[i], c = poly[ic];
                        if (orient(g, a, b, c) <= 0)
                            continue;
                        v.A = a; v.B = b; v.C = c; v.Ia = ia; v.Ib = i; v.Ic = ic;
                        v.Filter = arr.BeginTriangleFilter(groupTri[g], a, b, c);
                        // (as in ear_clip; no NaN: the bounds are finite here)
                        v.MinI = v.LoI[ia]; if (v.LoI[i] < v.MinI) v.MinI = v.LoI[i]; if (v.LoI[ic] < v.MinI) v.MinI = v.LoI[ic];
                        v.MaxI = v.HiI[ia]; if (v.HiI[i] > v.MaxI) v.MaxI = v.HiI[i]; if (v.HiI[ic] > v.MaxI) v.MaxI = v.HiI[ic];
                        v.MinJ = v.LoJ[ia]; if (v.LoJ[i] < v.MinJ) v.MinJ = v.LoJ[i]; if (v.LoJ[ic] < v.MinJ) v.MinJ = v.LoJ[ic];
                        v.MaxJ = v.HiJ[ia]; if (v.HiJ[i] > v.MaxJ) v.MaxJ = v.HiJ[i]; if (v.HiJ[ic] > v.MaxJ) v.MaxJ = v.HiJ[ic];
                        // (Traverse is true iff the visitor found a point in the closed ear: then it is no ear)
                        if (tree.Traverse(ref v))
                            continue;
                        add.Add(new Index3i(a, b, c));
                        next[ia] = ic;
                        prev[ic] = ia;
                        if (head == i)
                            head = ic;
                        --n;
                        tree.Remove(i);
                        found = true;
                    }
                    if (found == false)
                        return 0;
                }
                int p1 = next[head], p2 = next[p1];
                if (orient(g, poly[head], poly[p1], poly[p2]) <= 0)
                    return 0;
                add.Add(new Index3i(poly[head], poly[p1], poly[p2]));
                return 1;
            } finally {
                earTests = v.EarTests;
                earExactOrients = v.EarExactOrients;
                EarPointVisits += v.Visits;
            }
        }

        // the emptiness test of one ear over the tree: the points of ear_clip's loop, in the tree's order (the answer, whether
        // any point is in the closed ear, does not depend on the order)
        struct EarVisitor : IQuadtreeVisitor2d
        {
            public double[] LoI, HiI, LoJ, HiJ, ApxErr;
            public Vector3d[] Apx;
            public List<int> Poly;
            public ExactPlanarSimplify Owner;
            public ExactMeshArrangement.TriangleFilter Filter;
            public int G, AxI, AxJ, Sgn, A, B, C, Ia, Ib, Ic;
            public double MinI, MaxI, MinJ, MaxJ;
            public long EarTests, EarExactOrients, Visits;

            public bool TestRegion(AxisAlignedBox2d region)
            {
                return region.Min.x <= MaxI && region.Max.x >= MinI && region.Min.y <= MaxJ && region.Max.y >= MinJ;
            }

            public bool Visit(int j)
            {
                Visits++;
                int x = Poly[j];
                if (x == A || x == B || x == C)
                    return false;
                // (the tests of ear_clip's loop, in its order)
                if (HiI[j] < MinI || LoI[j] > MaxI || HiJ[j] < MinJ || LoJ[j] > MaxJ)
                    return false;
                if (outside_by_filter(Apx, ApxErr, Ia, Ib, Ic, j, AxI, AxJ, Sgn))
                    return false;
                return Owner.in_closed_triangle(G, A, B, C, x, ref Filter, ref EarTests, ref EarExactOrients);
            }
        }

        static long directed(int a, int b)
        {
            return ((long)a << 32) | (uint)b;
        }

        // Lawson flips of the edges inside regions, starting from the given edges, towards the Delaunay
        // triangulation of the projection. Only for the shape of the triangles: an edge is flipped only if the
        // opposite point is strictly inside the circumcircle, by the exact sign (so it terminates: every flip is a
        // strict step towards Delaunay; and does not depend on DisableFilters); points exactly on the circle are left
        // as they are. Until #1464 the floating-point filter alone decided, and what it did not decide was left: its
        // verdict follows the stored approximation of a point, which depends on how the arrangement computed the
        // point, so the same flat region got other diagonals for another order of the input. The
        // new triangles are checked exactly (strictly convex quad). The queue holds directed edges (directed());
        // pending, their EdgeKeys.
        [MethodImpl(JitHints.Optimize)]
        void delaunay(List<long> queue)
        {
            // Every triangle starts with its creation index as its timestamp, matching the strictly increasing order
            // of incident() on master before any flips; each flip stamps ia then ib with strictly larger values,
            // matching master's Remove + Add-at-end order on all three vertices of each flipped triangle. Ordering
            // the pair by triStamp keeps Tris[ia]/Tris[ib] slots and group_of call order bit-identical to master
            // under O(1) swap-remove and shorter-list scanning.
            int nTris = Tris.Count;
            var triStamp = new long[nTris];
            for (int i = 0; i < nTris; ++i)
                triStamp[i] = i;
            long stampClock = nTris;

            var pending = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (long d in queue)
                pending.Add(ExactMeshArrangement.EdgeKey((int)(d >> 32), (int)(d & 0xFFFFFFFF)));
            var work = new Queue<long>(queue);
            var two = new List<int>(2);
            while (work.Count > 0) {
                long e = work.Dequeue();
                int x = (int)(e >> 32), y = (int)(e & 0xFFFFFFFF);
                pending.Remove(ExactMeshArrangement.EdgeKey(x, y));
                if (has_incidence(x) == false || has_incidence(y) == false)
                    continue;
                List<int> lx = incident(x), ly = incident(y);
                List<int> lscan = (ly.Count < lx.Count) ? ly : lx;
                int other = (ly.Count < lx.Count) ? x : y;
                DelaunayScans += lscan.Count;
                two.Clear();
                for (int i = 0; i < lscan.Count; ++i) {
                    int t = lscan[i];
                    Index3i f = Tris[t];
                    if (f.a == other || f.b == other || f.c == other)
                        two.Add(t);
                }
                if (two.Count != 2)
                    continue;
                int ia = two[0], ib = two[1];
                if (triStamp[ia] > triStamp[ib]) { int tmp = ia; ia = ib; ib = tmp; }
                if (group_of(ia) != group_of(ib))
                    continue;
                int g = group_of(ia);
                // t1 = (x, y, p), t2 = (y, x, q)
                Index3i t1 = at(ia, x), t2 = at(ib, x);
                if (t1.b != y) { Index3i tmp = t1; t1 = t2; t2 = tmp; }
                if (t1.b != y || t2.c != y)
                    continue;
                int p = t1.c, q = t2.b;
                if (p == q || groupSign[g] * arr.InCircle(groupTri[g], x, y, p, q) <= 0)
                    continue;
                // the quad x, q, y, p must be strictly convex at x and y
                if (orient(g, p, x, q) <= 0 || orient(g, q, y, p) <= 0 || has_edge(p, q))
                    continue;
                Index3i fa = Tris[ia], fb = Tris[ib];
                remove_incident(ia, 0, fa.a); remove_incident(ia, 1, fa.b); remove_incident(ia, 2, fa.c);
                remove_incident(ib, 0, fb.a); remove_incident(ib, 1, fb.b); remove_incident(ib, 2, fb.c);
                Tris[ia] = new Index3i(p, x, q);
                Tris[ib] = new Index3i(q, y, p);
                add_incident(ia, 0, p); add_incident(ia, 1, x); add_incident(ia, 2, q);
                add_incident(ib, 0, q); add_incident(ib, 1, y); add_incident(ib, 2, p);
                triStamp[ia] = ++stampClock;
                triStamp[ib] = ++stampClock;
                Flips++;
                long e0 = directed(x, q), e1 = directed(q, y), e2 = directed(y, p), e3 = directed(p, x);
                if (pending.Add(ExactMeshArrangement.EdgeKey(x, q))) work.Enqueue(e0);
                if (pending.Add(ExactMeshArrangement.EdgeKey(q, y))) work.Enqueue(e1);
                if (pending.Add(ExactMeshArrangement.EdgeKey(y, p))) work.Enqueue(e2);
                if (pending.Add(ExactMeshArrangement.EdgeKey(p, x))) work.Enqueue(e3);
            }
        }
    }
}
