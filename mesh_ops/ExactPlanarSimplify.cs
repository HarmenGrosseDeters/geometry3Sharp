// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// ExactPlanarSimplify: this file holds the fields, the choice of removable vertices, the serial run, their removal and the edge flips. Further parts:
//   ExactPlanarSimplify.Parallel.cs: the parallel run over independent patches
//   ExactPlanarSimplify.Ears.cs: triangulating the hole of a removed vertex (kernel ears and ear clipping)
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
    internal partial class ExactPlanarSimplify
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

        /// <summary> V2: the hole of a removed point is triangulated by kernel ears (kernel_ears); false: ear_clip, as before (tests) </summary>
        internal bool KernelEars = true;

        /// <summary> polygons of at least this many points are clipped by ear_clip_indexed (tests may lower it) </summary>
        internal int EarIndexFrom = DefaultEarIndexFrom;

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
