// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    public partial class MeshAlphaWrap
    {
        /// <summary>
        /// Moves outside cells to the inside until every edge has at most two result facets and the result
        /// facets around every vertex form one disk: around a non-manifold edge or vertex, the outside cells are
        /// grouped into connected runs (through facets containing the edge / vertex); the run connected to the
        /// box boundary, otherwise the largest one, stays outside. If the inside cells around a vertex are not
        /// connected, outside cells move inside one at a time (cells joining inside components, small cells and
        /// cells without a box corner first). Only inside is added, so the input stays enclosed;
        /// every flip moves a cell inside for good, so this terminates. Vertices are checked from a work list (the
        /// vertices on the result, then those of flipped cells).
        /// </summary>
        // Success, Failed (no manifold result within the step limit) or Cancelled
        WrapStatus make_manifold(List<int> seedVertices = null)
        {
            build_stars();      // (the triangulation does not change here, only labels)
            long flips = 0, processed = 0;
            var queued = new bool[dt.VertexCount];
            var work = new Queue<int>();
            Action<int> enqueue_cell = (c) => {
                for (int j = 0; j < 4; ++j) {
                    int v = dt.CellVertex(c, j);
                    if (!queued[v]) { queued[v] = true; work.Enqueue(v); }
                }
            };
            // start with the vertices on the result (or the given ones: a local trial); a flip queues the vertices of the
            // flipped cell again
            if (seedVertices != null) {
                foreach (int v in seedVertices)
                    if (v >= 0 && v < queued.Length && !queued[v]) { queued[v] = true; work.Enqueue(v); }
            } else {
                foreach (int c in dt.CellIndices()) {
                    if (label[c] != Inside) continue;
                    for (int i = 0; i < 4; ++i)
                        if (label_of(dt.Neighbour(c, i)) == Outside) { enqueue_cell(c); break; }
                }
            }
            // (the edges v-x of the result facets around v and their facet counts, in the order first reached: the order the
            // dictionary of before enumerated them in; edgeSlot[x] is x's entry while edgeStamp[x] is the current check's)
            if (edgeSlot.Length < dt.VertexCount) {
                edgeSlot = new int[Math.Max(dt.VertexCount, 2 * edgeSlot.Length)];
                edgeStamp = new int[edgeSlot.Length];
                edgeStampValue = 0;
            }
            long limit = 100L * dt.VertexCount + 1000;
            // (in parallel, before the loop: the queued vertices whose check changes nothing; such a result stays valid while
            // no cell of the vertex's star is flipped, as the check reads only the labels of its star)
            bool pre = precheck_stars(work);
            while (true) {
                while (work.Count > 0) {
                    if (++processed > limit)
                        return WrapStatus.Failed;
                    if ((processed & 1023) == 0 && cancelled())
                        return WrapStatus.Cancelled;
                    int v = work.Dequeue();
                    queued[v] = false;
                    flippedCells.Clear();
                    if (pre && starTrivial[v] == starMark && starDirty[v] != starMark)
                        continue;
                    // edges v-x: result facets around them (all contain v, so they are facets of the star of v)
                    edgeX.Clear(); edgeN.Clear();
                    if (++edgeStampValue == int.MaxValue) { Array.Clear(edgeStamp, 0, edgeStamp.Length); edgeStampValue = 1; }
                    // (and the result facets' link edges x-y, for the disk test below; hull: a facet through v on the box)
                    bool hull = false;
                    linkA.Clear(); linkB.Clear();
                    for (int k = starStart[v]; k < starStart[v + 1]; ++k) {
                        int c = starCells[k];
                        for (int i = 0; i < 4; ++i) {
                            if (dt.CellVertex(c, i) == v) continue;
                            int nb = dt.Neighbour(c, i);
                            if (nb < 0) hull = true;
                            if (label[c] != Inside || label_of(nb) != Outside) continue;
                            int first = -1;
                            for (int j = 0; j < 4; ++j) {
                                int x = dt.CellVertex(c, j);
                                if (j == i || x == v) continue;
                                if (edgeStamp[x] != edgeStampValue) {
                                    edgeStamp[x] = edgeStampValue;
                                    edgeSlot[x] = edgeX.Count;
                                    edgeX.Add(x); edgeN.Add(0);
                                }
                                edgeN[edgeSlot[x]]++;
                                if (first < 0) first = edgeSlot[x];
                                else { linkA.Add(first); linkB.Add(edgeSlot[x]); }
                            }
                        }
                    }
                    for (int e = 0; e < edgeX.Count; ++e)
                        if (edgeN[e] > 2) fix_star(v, edgeX[e]);
                    // the vertex (once its edges are manifold; otherwise it is queued again by the flips), unless its result
                    // facets form one disk (link_is_one_cycle): then the star has one inside and one outside component and
                    // fix_star would change nothing. (The hull guard is for the 8 box corners, the only vertices on the box:
                    // their link is a disk, not a sphere; their stars carry no result facets in practice, see the PR #670 review)
                    if (flippedCells.Count == 0 && !(edgeX.Count == 0 || !hull && link_is_one_cycle()))
                        fix_star(v, -1);
                    flips += flippedCells.Count;
                    foreach (int c in flippedCells) {
                        enqueue_cell(c);
                        if (pre) mark_dirty(c);
                    }
                }
                flippedCells.Clear();
                remove_pockets(flippedCells);
                if (flippedCells.Count == 0)
                    break;
                foreach (int c in flippedCells) {
                    enqueue_cell(c);
                    if (pre) mark_dirty(c);
                }
            }
            Counts["manifold_flips"] = flips;
            Counts["manifold_star_work"] = manifoldWork;
            Counts["manifold_vertex_checks"] = processed;
            return WrapStatus.Success;
        }

        readonly List<int> flippedCells = new List<int>();

        // per vertex: its check changes nothing (starTrivial == starMark), a cell of its star was flipped since (starDirty == starMark)
        int[] starTrivial = new int[0], starDirty = new int[0];
        int starMark;
        sealed class StarScratch
        {
            public readonly List<int> X = new List<int>(), N = new List<int>(), A = new List<int>(), B = new List<int>(), P = new List<int>();
        }
        readonly List<StarScratch> starScratch = new List<StarScratch>();

        void mark_dirty(int c)
        {
            for (int j = 0; j < 4; ++j) starDirty[dt.CellVertex(c, j)] = starMark;
        }

        bool precheck_stars(Queue<int> work)
        {
            if (!parallel_trials(4 * work.Count))
                return false;
            int nv = dt.VertexCount;
            if (starTrivial.Length < nv) {
                starTrivial = new int[Math.Max(nv, 2 * starTrivial.Length)];
                starDirty = new int[starTrivial.Length];
                starMark = 0;
            }
            if (++starMark == int.MaxValue) { Array.Clear(starTrivial, 0, starTrivial.Length); Array.Clear(starDirty, 0, starDirty.Length); starMark = 1; }
            int[] vs = work.ToArray();
            int chunks = Math.Min(64, Math.Max(1, vs.Length / 256));
            while (starScratch.Count < chunks) starScratch.Add(new StarScratch());
            int mark = starMark;
            team.For(chunks, k => {
                StarScratch sc = starScratch[k];
                int i0 = (int)((long)vs.Length * k / chunks), i1 = (int)((long)vs.Length * (k + 1) / chunks);
                for (int q = i0; q < i1; ++q)
                    if (check_changes_nothing(vs[q], sc)) starTrivial[vs[q]] = mark;
            });
            return true;
        }

        // (read only) true if the manifold step's check of v changes nothing: no result facet around v, or (away from the box)
        // every edge v-x on two result facets and those facets forming one cycle around v, as in make_manifold
        bool check_changes_nothing(int v, StarScratch sc)
        {
            sc.X.Clear(); sc.N.Clear(); sc.A.Clear(); sc.B.Clear();
            bool hull = false;
            for (int k = starStart[v]; k < starStart[v + 1]; ++k) {
                int c = starCells[k];
                for (int i = 0; i < 4; ++i) {
                    if (dt.CellVertex(c, i) == v) continue;
                    int nb = dt.Neighbour(c, i);
                    if (nb < 0) hull = true;
                    if (label[c] != Inside || label_of(nb) != Outside) continue;
                    int first = -1;
                    for (int j = 0; j < 4; ++j) {
                        int x = dt.CellVertex(c, j);
                        if (j == i || x == v) continue;
                        int slot = sc.X.IndexOf(x);
                        if (slot < 0) { slot = sc.X.Count; sc.X.Add(x); sc.N.Add(0); }
                        sc.N[slot]++;
                        if (first < 0) first = slot;
                        else { sc.A.Add(first); sc.B.Add(slot); }
                    }
                }
            }
            int n = sc.X.Count;
            if (n == 0) return true;
            if (hull) return false;
            for (int e = 0; e < n; ++e)
                if (sc.N[e] != 2) return false;
            var parent = sc.P;
            parent.Clear();
            for (int e = 0; e < n; ++e) parent.Add(e);
            int parts = n;
            for (int k = 0; k < sc.A.Count; ++k) {
                int a = sc.A[k], b = sc.B[k];
                while (parent[a] != a) a = parent[a];
                while (parent[b] != b) b = parent[b];
                if (a != b) { parent[a] = b; parts--; }
            }
            return parts == 1;
        }
        // the link of a vertex v away from the box: a triangulated sphere, whose triangles are the cells of the star and whose
        // edges are their facets through v. The result facets through v are link edges between an inside and an outside
        // triangle. If every link vertex x has exactly two of them (edge v-x on two result facets) and they are connected,
        // they form one simple closed curve, which cuts the sphere into two connected regions (Jordan): one inside and one
        // outside component of the star, so the vertex is manifold
        readonly List<int> linkA = new List<int>(), linkB = new List<int>(), linkParent = new List<int>();
        bool link_is_one_cycle()
        {
            int n = edgeX.Count;
            for (int e = 0; e < n; ++e)
                if (edgeN[e] != 2) return false;
            linkParent.Clear();
            for (int e = 0; e < n; ++e) linkParent.Add(e);
            int parts = n;
            for (int k = 0; k < linkA.Count; ++k) {
                int a = link_root(linkA[k]), b = link_root(linkB[k]);
                if (a != b) { linkParent[a] = b; parts--; }
            }
            return parts == 1;
        }
        int link_root(int e)
        {
            while (linkParent[e] != e) { linkParent[e] = linkParent[linkParent[e]]; e = linkParent[e]; }
            return e;
        }
        int[] edgeSlot = new int[0], edgeStamp = new int[0];
        int edgeStampValue;
        readonly List<int> edgeX = new List<int>(), edgeN = new List<int>();

        static long edge_key(int a, int b)
        {
            return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
        }

        // star of vertex v (w < 0) or of edge v-w: cells containing it, connected through facets containing it
        readonly List<int> local = new List<int>();
        // the position of cell c in local while localStamp[c] is the current star's (localStampValue)
        int[] localPos = new int[0], localStamp = new int[0];
        int localStampValue;
        bool local_index(int c, out int k)
        {
            if (c < localStamp.Length && localStamp[c] == localStampValue) { k = localPos[c]; return true; }
            k = -1;
            return false;
        }
        readonly List<int> comp = new List<int>();
        readonly List<byte> compLabel = new List<byte>();
        readonly List<bool> compExterior = new List<bool>();
        // (the volume of a component only when the choice needs it: the sum of its cells' volumes in the order the search
        // reached them, compOrder[compBegin[id] ..], as it was summed during the search before; NaN until computed)
        readonly List<double> compVolume = new List<double>();
        readonly List<int> compOrder = new List<int>(), compBegin = new List<int>();
        double comp_volume(int id)
        {
            if (double.IsNaN(compVolume[id])) {
                double sum = 0;
                int end = id + 1 < compBegin.Count ? compBegin[id + 1] : compOrder.Count;
                for (int j = compBegin[id]; j < end; ++j) sum += dt.CellVolume(local[compOrder[j]]);
                compVolume[id] = sum;
            }
            return compVolume[id];
        }
        readonly List<bool> compCorner = new List<bool>();
        readonly Stack<int> compStack = new Stack<int>();

        int fix_star(int v, int w)
        {
            local.Clear();
            if (localStamp.Length < dt.MaxCellID) {
                localStamp = new int[Math.Max(dt.MaxCellID, 2 * localStamp.Length)];
                localPos = new int[localStamp.Length];
                localStampValue = 0;
            }
            if (++localStampValue == int.MaxValue) { Array.Clear(localStamp, 0, localStamp.Length); localStampValue = 1; }
            for (int k = starStart[v]; k < starStart[v + 1]; ++k) {
                int c = starCells[k];
                if (w >= 0 && dt.VertexIndexIn(c, w) < 0) continue;
                localStamp[c] = localStampValue;
                localPos[c] = local.Count;
                local.Add(c);
            }
            int n = local.Count;
            if (n == 0) return 0;
            int flipped = 0;
            for (int iter = 0; iter <= n; ++iter) {
                star_components(v, w);
                // the box boundary is outside: outside components touching it are one component (with it), and
                // an inside component touching it has the box boundary as outside neighbour
                int nIn = 0, nOut = 0;
                bool exterior = false;
                for (int k = 0; k < compLabel.Count; ++k) {
                    if (compExterior[k]) exterior = true;
                    if (compLabel[k] == Inside) nIn++;
                    else if (!compExterior[k]) nOut++;
                }
                if (exterior) nOut++;
                if (nIn == 0 || nOut == 0 || (nIn == 1 && nOut == 1))
                    return flipped;       // not on the result, or manifold
                if (nOut > 1) {
                    // keep the outside connected to the box boundary, otherwise the outside component with a box corner
                    // (moving it inside would put the corner on the result), otherwise the largest one
                    int keep = -1;
                    for (int k = 0; k < compLabel.Count; ++k) {
                        if (compLabel[k] != Outside || exterior) continue;
                        if (keep < 0 || compCorner[k] && !compCorner[keep] || compCorner[k] == compCorner[keep] && comp_volume(k) > comp_volume(keep)) keep = k;
                    }
                    for (int k = 0; k < n; ++k) {
                        int ck = comp[k];
                        if (compLabel[ck] != Outside) continue;
                        bool stays = exterior ? compExterior[ck] : ck == keep;
                        if (!stays) { label[local[k]] = Inside; flippedCells.Add(local[k]); flipped++; }
                    }
                    continue;
                }
                // several inside components, one outside: move one outside cell inside, preferring one that
                // joins inside components, then small cells and cells without a box corner (which would put
                // the corner on the result)
                int outsideComps = 0;
                bool allExterior = true;
                for (int k = 0; k < compLabel.Count; ++k)
                    if (compLabel[k] == Outside) { outsideComps++; if (!compExterior[k]) allExterior = false; }
                manifoldWork += n;
                if (nIn > 1 && !ReferenceFixStar && (outsideComps == 1 || allExterior)) {
                    // the same moves, one cell at a time, without recomputing the components of the star for each (issue #1607)
                    int r = join_inside_components(v, w, nIn, allExterior, ref flipped);
                    if (r >= 0) return flipped;
                    continue;       // the outside may have split: the general step again, on the labels as they are
                }
                int best = -1;
                bool bestCorner = false, bestJoins = false;
                double bestVolume = 0;
                for (int k = 0; k < n; ++k) {
                    int c = local[k];
                    if (label[c] != Outside) continue;
                    int firstIn = -1, joins = 0, touches = 0;
                    for (int i = 0; i < 4; ++i) {
                        int cvx = dt.CellVertex(c, i);
                        if (cvx == v || cvx == w) continue;
                        int m = dt.Neighbour(c, i);
                        if (m < 0 || label[m] != Inside || !local_index(m, out int mk)) continue;
                        touches = 1;
                        if (firstIn < 0) firstIn = comp[mk];
                        else if (comp[mk] != firstIn) joins = 1;
                    }
                    if (touches == 0) continue;
                    bool corner = false;
                    for (int i = 0; i < 4; ++i) if (dt.CellVertex(c, i) < 8) corner = true;
                    double volume = dt.CellVolume(c);
                    if (best < 0 || preferred_flip(corner, joins == 1, volume, bestCorner, bestJoins, bestVolume)) {
                        best = k; bestCorner = corner; bestJoins = joins == 1; bestVolume = volume;
                    }
                }
                if (best < 0)
                    return flipped;
                label[local[best]] = Inside;
                flippedCells.Add(local[best]);
                flipped++;
            }
            return flipped;
        }

        // scratch of join_inside_components
        readonly List<int> ufParent = new List<int>();
        readonly List<JoinCandidate> joinHeap = new List<JoinCandidate>();
        int[] joinVersion = new int[0], visStamp = new int[0], visOwner = new int[0];
        int visStampValue;
        readonly List<int> bfsQueue = new List<int>();

        internal struct JoinCandidate
        {
            public bool Corner, Joins;
            public double Volume;
            public int K, Version;
        }

        // a before b in the order of preferred_flip, the local index breaking ties (the first cell wins, as in a scan in local order)
        internal static bool before(in JoinCandidate a, in JoinCandidate b)
        {
            if (a.Corner != b.Corner) return !a.Corner;
            if (a.Joins != b.Joins) return a.Joins;
            if (a.Volume != b.Volume) return a.Volume < b.Volume;
            return a.K < b.K;
        }

        void heap_push(JoinCandidate c)
        {
            var h = joinHeap;
            h.Add(c);
            int i = h.Count - 1;
            while (i > 0) {
                int parent = (i - 1) / 2;
                if (!before(h[i], h[parent])) break;
                (h[i], h[parent]) = (h[parent], h[i]);
                i = parent;
            }
        }

        JoinCandidate heap_pop()
        {
            var h = joinHeap;
            JoinCandidate top = h[0];
            int last = h.Count - 1;
            h[0] = h[last];
            h.RemoveAt(last);
            int i = 0;
            while (true) {
                int l = 2 * i + 1, r = l + 1, m = i;
                if (l < h.Count && before(h[l], h[m])) m = l;
                if (r < h.Count && before(h[r], h[m])) m = r;
                if (m == i) break;
                (h[i], h[m]) = (h[m], h[i]);
                i = m;
            }
            return top;
        }

        int uf_find(int a)
        {
            while (ufParent[a] != a) { ufParent[a] = ufParent[ufParent[a]]; a = ufParent[a]; }
            return a;
        }

        // the key of the outside cell local[k] as a candidate to move inside (the loop of fix_star scanned all cells for it); false if it has
        // no inside neighbour in the star. The inside components are the union-find sets of comp[]
        bool join_candidate(int k, int v, int w, out JoinCandidate cand)
        {
            int c = local[k];
            int firstIn = -1, joins = 0, touches = 0;
            for (int i = 0; i < 4; ++i) {
                int cvx = dt.CellVertex(c, i);
                if (cvx == v || cvx == w) continue;
                int m = dt.Neighbour(c, i);
                if (m < 0 || label[m] != Inside || !local_index(m, out int mk)) continue;
                touches = 1;
                int root = uf_find(comp[mk]);
                if (firstIn < 0) firstIn = root;
                else if (root != firstIn) joins = 1;
            }
            cand = new JoinCandidate { K = k };
            if (touches == 0) return false;
            cand.Corner = has_corner(c);
            cand.Joins = joins == 1;
            cand.Volume = dt.CellVolume(c);
            return true;
        }

        /// <summary>
        /// The branch of fix_star for several inside components and one outside component, in one pass: moves the outside cell that
        /// preferred_flip picks inside, again and again, until the inside is one component. The same moves in the same order as
        /// recomputing star_components and scanning every cell after each move (which made the step quadratic in the size of the star,
        /// issue #1607), by a union-find over the inside components and a heap of the candidates. Keys only get worse by a merge of
        /// inside components (joins goes from true to false), so a popped entry is checked against its current key and pushed again
        /// if it changed; the keys of the neighbours of a moved cell are renewed. After every move the outside must still be one
        /// component (a search from the moved cell's outside neighbours), otherwise it returns -1 and fix_star continues with the
        /// general step on the labels. Returns 0 when done (the step of fix_star returns).
        /// </summary>
        int join_inside_components(int v, int w, int nIn, bool allExterior, ref int flipped)
        {
            int n = local.Count;
            manifoldWork += n;
            ufParent.Clear();
            for (int k = 0; k < compLabel.Count; ++k) ufParent.Add(k);
            if (joinVersion.Length < n) { joinVersion = new int[Math.Max(n, 2 * joinVersion.Length)]; visStamp = new int[joinVersion.Length]; visOwner = new int[joinVersion.Length]; visStampValue = 0; }
            Array.Clear(joinVersion, 0, n);
            joinHeap.Clear();
            int outsideCount = 0;
            for (int k = 0; k < n; ++k) {
                if (label[local[k]] != Outside) continue;
                outsideCount++;
                if (join_candidate(k, v, w, out JoinCandidate cand)) heap_push(cand);
            }
            var nbrs = new int[3];
            if (allExterior) build_outside_tree(v, w);
            while (true) {
                int best = -1;
                while (joinHeap.Count > 0) {
                    JoinCandidate top = heap_pop();
                    if (top.Version != joinVersion[top.K] || label[local[top.K]] != Outside) continue;
                    if (!join_candidate(top.K, v, w, out JoinCandidate now)) continue;
                    if (now.Corner != top.Corner || now.Joins != top.Joins) { now.Version = top.Version; heap_push(now); continue; }
                    best = top.K;
                    break;
                }
                if (best < 0)
                    return 0;
                int nn = join_flip(best, v, w, ref nIn, nbrs, ref flipped);
                outsideCount--;
                joinVersion[best]++;
                if (outsideCount == 0)
                    return 0;
                if (allExterior) {
                    // the outside components all touch the box boundary and count as one; a piece cut off from it by the move would be
                    // a component of its own, and fix_star would move all of it inside (the other outside components stay). The pieces in
                    // the order of the local cells, as that step moves them
                    deadCells.Clear();
                    outside_pieces_cut_off(best, v, w, deadCells);
                    if (deadCells.Count > 0) {
                        if (deadCells.Count == outsideCount)
                            return -1;      // no outside component left that touches the boundary: the general step
                        deadCells.Sort();
                        var none = new int[3];
                        foreach (int dk in deadCells) {
                            join_flip(dk, v, w, ref nIn, none, ref flipped);
                            joinVersion[dk]++;
                            outsideCount--;
                        }
                    }
                } else if (!outside_stays_connected(v, w, nbrs, nn))
                    return -1;
                if (nIn == 1)
                    return 0;
                // the keys of the outside neighbours changed (a new inside neighbour)
                for (int j = 0; j < nn; ++j) {
                    int k = nbrs[j];
                    if (label[local[k]] != Outside) continue;
                    joinVersion[k]++;
                    if (join_candidate(k, v, w, out JoinCandidate cand)) { cand.Version = joinVersion[k]; heap_push(cand); }
                }
            }
        }

        readonly List<int> deadCells = new List<int>();

        // moves the outside cell local[k] inside: its inside neighbours' components and it become one component (nIn is updated), its
        // outside neighbours (local indices) are returned in nbrs, their number as the result
        int join_flip(int k, int v, int w, ref int nIn, int[] nbrs, ref int flipped)
        {
            int c = local[k];
            label[c] = Inside;
            flippedCells.Add(c);
            flipped++;
            int distinct = 0, rootIn = -1, nn = 0;
            for (int i = 0; i < 4; ++i) {
                int cvx = dt.CellVertex(c, i);
                if (cvx == v || cvx == w) continue;
                int m = dt.Neighbour(c, i);
                if (m < 0 || !local_index(m, out int mk)) continue;
                if (label[m] == Inside) {
                    int root = uf_find(comp[mk]);
                    if (rootIn < 0) { rootIn = root; distinct = 1; }
                    else if (root != rootIn) { ufParent[root] = rootIn; distinct++; }
                } else if (nn < nbrs.Length) {
                    nbrs[nn++] = mk;
                }
            }
            if (rootIn < 0) { rootIn = ufParent.Count; ufParent.Add(rootIn); }
            comp[k] = rootIn;
            nIn = nIn + 1 - distinct;
            return nn;
        }

        // a spanning forest of the outside cells of the star, rooted at the cells with a facet on the box boundary (treeParent[k] is -1 for such a
        // root, else the local index of the neighbour towards a root): while it exists, every outside cell is in a component that touches the boundary
        int[] treeParent = new int[0], treeMark = new int[0];
        int treeMarkValue;

        void build_outside_tree(int v, int w)
        {
            int n = local.Count;
            if (treeParent.Length < n) { treeParent = new int[Math.Max(n, 2 * treeParent.Length)]; treeMark = new int[treeParent.Length]; treeMarkValue = 0; }
            if (++treeMarkValue >= int.MaxValue - 2) { Array.Clear(treeMark, 0, treeMark.Length); treeMarkValue = 1; }
            var q = bfsQueue;
            q.Clear();
            for (int k = 0; k < n; ++k) {
                int c = local[k];
                if (label[c] != Outside) continue;
                for (int i = 0; i < 4; ++i) {
                    int cvx = dt.CellVertex(c, i);
                    if (cvx == v || cvx == w) continue;
                    if (dt.Neighbour(c, i) < 0) { treeParent[k] = -1; treeMark[k] = treeMarkValue; q.Add(k); break; }
                }
            }
            for (int h = 0; h < q.Count; ++h) {
                int u = q[h], c = local[u];
                for (int i = 0; i < 4; ++i) {
                    int cvx = dt.CellVertex(c, i);
                    if (cvx == v || cvx == w) continue;
                    int m = dt.Neighbour(c, i);
                    if (m < 0 || label[m] != Outside || !local_index(m, out int mk) || treeMark[mk] == treeMarkValue) continue;
                    treeMark[mk] = treeMarkValue; treeParent[mk] = u;
                    q.Add(mk);
                }
            }
            manifoldWork += q.Count;
        }

        /// <summary>
        /// Test hook: fix_star moves the cells of the one-outside-component case one at a time with a full recomputation of the star's
        /// components each (the step before issue #1607) instead of join_inside_components; the result is the same
        /// </summary>
        internal bool ReferenceFixStar;
        // the cells visited by fix_star: the components of its stars, and in join_inside_components its set up, the forest's construction, the
        // re-attachment after a move and the searches that decide whether the outside stays connected: Counts["manifold_star_work"].
        // There is no bound that is linear in the moves for every input: a move cuts a subtree of the forest (or, with one non-exterior
        // outside component, searches until the pieces meet or run out), and a fallback to the general step recomputes the star. Measured:
        // 4.7, 7.5 and 9.5 cells per move on the point-limit sphere at 20000, 40000 and 80000 points (3.2 at 5000, 20 at 160000 with few moves), 20 to 85 on small stars of random soups, 4 to 13
        // times less than the old step's visits on those
        long manifoldWork;

        readonly List<int> detached = new List<int>(), reattach = new List<int>();

        // the outside cell local[xk] was moved inside: the cells whose way to the boundary led through it (its subtree of the forest) look
        // for another one, from the cells next to the rest of the forest outward; those without one are the pieces that the move cut
        // off from the boundary (all the cells of such a component were in the subtree), added to dead (local indices)
        void outside_pieces_cut_off(int xk, int v, int w, List<int> dead)
        {
            var det = detached;
            det.Clear();
            int cx = local[xk];
            for (int i = 0; i < 4; ++i) {
                int cvx = dt.CellVertex(cx, i);
                if (cvx == v || cvx == w) continue;
                int m = dt.Neighbour(cx, i);
                if (m < 0 || label[m] != Outside || !local_index(m, out int mk)) continue;
                if (treeParent[mk] == xk) det.Add(mk);
            }
            if (det.Count == 0) return;
            manifoldWork += det.Count;
            for (int h = 0; h < det.Count; ++h) {
                int u = det[h], c = local[u];
                for (int i = 0; i < 4; ++i) {
                    int cvx = dt.CellVertex(c, i);
                    if (cvx == v || cvx == w) continue;
                    int m = dt.Neighbour(c, i);
                    if (m < 0 || label[m] != Outside || !local_index(m, out int mk)) continue;
                    if (treeParent[mk] == u) det.Add(mk);
                }
            }
            // (mark the detached cells with treeMarkValue + 1, those attached again with + 2)
            int detMark = treeMarkValue + 1, attMark = treeMarkValue + 2;
            foreach (int u in det) treeMark[u] = detMark;
            var q = reattach;
            q.Clear();
            foreach (int u in det) {
                int c = local[u];
                for (int i = 0; i < 4; ++i) {
                    int cvx = dt.CellVertex(c, i);
                    if (cvx == v || cvx == w) continue;
                    int m = dt.Neighbour(c, i);
                    if (m < 0 || label[m] != Outside || !local_index(m, out int mk)) continue;
                    if (treeMark[mk] == detMark || treeMark[mk] == attMark) continue;
                    treeParent[u] = mk; treeMark[u] = attMark; q.Add(u);
                    break;
                }
            }
            for (int h = 0; h < q.Count; ++h) {
                int u = q[h], c = local[u];
                for (int i = 0; i < 4; ++i) {
                    int cvx = dt.CellVertex(c, i);
                    if (cvx == v || cvx == w) continue;
                    int m = dt.Neighbour(c, i);
                    if (m < 0 || label[m] != Outside || !local_index(m, out int mk)) continue;
                    if (treeMark[mk] != detMark) continue;
                    treeParent[mk] = u; treeMark[mk] = attMark; q.Add(mk);
                }
            }
            manifoldWork += q.Count;
            foreach (int u in det)
                if (treeMark[u] == detMark) dead.Add(u);
            // (back to the value of the forest's cells: the marks above are values above it)
            foreach (int u in det) treeMark[u] = treeMarkValue;
        }

        // after the move of a cell: are its outside neighbours nbrs[0..nn) in one component of the outside cells of the star (which was
        // one component with the cell)? Searches from each of them in turn (one cell per search and round); if the search of a group of
        // them is exhausted while another group is not reached, it is no longer one component
        bool outside_stays_connected(int v, int w, int[] nbrs, int nn)
        {
            if (nn == 1) return true;
            if (nn == 0) return false;
            if (++visStampValue == int.MaxValue) { Array.Clear(visStamp, 0, visStamp.Length); visStampValue = 1; }
            var queues = new List<int>[nn];
            var heads = new int[nn];
            var group = new int[nn];
            for (int j = 0; j < nn; ++j) {
                queues[j] = new List<int> { nbrs[j] };
                group[j] = j;
                visStamp[nbrs[j]] = visStampValue; visOwner[nbrs[j]] = j;
            }
            Func<int, int> find = null;
            find = (a) => group[a] == a ? a : (group[a] = find(group[a]));
            int groups = nn;
            while (groups > 1) {
                bool progressed = false;
                for (int j = 0; j < nn && groups > 1; ++j) {
                    if (heads[j] >= queues[j].Count) continue;
                    progressed = true;
                    int kk = queues[j][heads[j]++];
                    int c = local[kk];
                    for (int i = 0; i < 4; ++i) {
                        int cvx = dt.CellVertex(c, i);
                        if (cvx == v || cvx == w) continue;
                        int m = dt.Neighbour(c, i);
                        if (m < 0 || label[m] != Outside || !local_index(m, out int mk)) continue;
                        if (visStamp[mk] == visStampValue) {
                            int a = find(visOwner[mk]), b = find(j);
                            if (a != b) { group[a] = b; groups--; }
                        } else {
                            visStamp[mk] = visStampValue; visOwner[mk] = j;
                            queues[j].Add(mk);
                        }
                    }
                }
                if (groups == 1) break;
                if (!progressed) { for (int j = 0; j < nn; ++j) manifoldWork += queues[j].Count; return false; }
                // a group with all its searches exhausted while another exists: split
                for (int g = 0; g < nn; ++g) {
                    if (find(g) != g) continue;
                    bool alive = false;
                    for (int j = 0; j < nn && !alive; ++j)
                        if (find(j) == g && heads[j] < queues[j].Count) alive = true;
                    if (!alive) { for (int j = 0; j < nn; ++j) manifoldWork += queues[j].Count; return false; }
                }
            }
            for (int j = 0; j < nn; ++j) manifoldWork += queues[j].Count;
            return true;
        }

        /// <summary>
        /// The order of the manifold step's candidates for a move inside (a before b): no box corner first, then one that
        /// joins inside components, then the smaller volume. Compared as a key, not as a sum with volume / (1 + volume),
        /// which rounded to 1 for volumes above about 2^53 (large coordinates) and then tied, and depended on the unit
        /// </summary>
        internal static bool preferred_flip(bool cornerA, bool joinsA, double volumeA, bool cornerB, bool joinsB, double volumeB)
        {
            if (cornerA != cornerB) return !cornerA;
            if (joinsA != joinsB) return joinsA;
            return volumeA < volumeB;
        }

        // connected components of equal labels in the star (local), and whether they touch the box boundary
        void star_components(int v, int w)
        {
            int n = local.Count;
            comp.Clear();
            for (int k = 0; k < n; ++k) comp.Add(-1);
            compLabel.Clear(); compExterior.Clear(); compVolume.Clear(); compCorner.Clear();
            compOrder.Clear(); compBegin.Clear();
            var stack = compStack;
            for (int k = 0; k < n; ++k) {
                if (comp[k] >= 0) continue;
                int id = compLabel.Count;
                byte lab = label[local[k]];
                compLabel.Add(lab); compExterior.Add(false); compVolume.Add(double.NaN); compCorner.Add(false);
                compBegin.Add(compOrder.Count);
                comp[k] = id;
                stack.Push(k);
                while (stack.Count > 0) {
                    int kk = stack.Pop();
                    int c = local[kk];
                    compOrder.Add(kk);
                    if (has_corner(c)) compCorner[id] = true;
                    for (int i = 0; i < 4; ++i) {
                        int cvx = dt.CellVertex(c, i);
                        if (cvx == v || cvx == w) continue;     // facet i does not contain the vertex / edge
                        int m = dt.Neighbour(c, i);
                        if (m < 0) { compExterior[id] = true; continue; }
                        if (local_index(m, out int mk) && comp[mk] < 0 && label[m] == lab) {
                            comp[mk] = id;
                            stack.Push(mk);
                        }
                    }
                }
            }
        }

        // does cell c have a box corner (vertices 0 to 7) as a vertex?
        bool has_corner(int c)
        {
            for (int i = 0; i < 4; ++i)
                if (dt.CellVertex(c, i) < 8) return true;
            return false;
        }
    }
}
