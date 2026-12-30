// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary> outcome of <see cref="TerrainBasins.Compute"/> </summary>
    public enum TerrainBasinsStatus
    {
        Ok = 0,
        /// <summary> no terrain, no triangle, or an undefined <see cref="TerrainBasins.UpAxis"/> </summary>
        InvalidInput,
        /// <summary> a coordinate of a used vertex is NaN or infinite </summary>
        NonFiniteCoordinate,
        /// <summary> <see cref="TerrainBasins.CancelF"/> returned true </summary>
        Cancelled
    }

    /// <summary>
    /// One node of the basin tree of <see cref="TerrainBasins"/>: a leaf is a local minimum of the terrain (a depression), an inner node is a saddle at which
    /// two or more lakes meet. The node is the lake that stands in the depression(s) below it, for every level from <see cref="Level"/> up to <see cref="SpillLevel"/>.
    /// </summary>
    public sealed class TerrainBasinNode
    {
        /// <summary> index in <see cref="TerrainBasins.Nodes"/> </summary>
        public int Id { get; internal set; }
        /// <summary> the node that this lake joins at <see cref="SpillLevel"/>, or -1 for a root </summary>
        public int Parent { get; internal set; } = -1;
        /// <summary> the lakes that meet at this saddle (in increasing id order); empty for a leaf </summary>
        public IReadOnlyList<int> Children { get { return children ?? (children = Array.AsReadOnly(ChildIds)); } }
        internal int[] ChildIds = new int[0];
        IReadOnlyList<int> children;
        /// <summary> true for a depression that is a local minimum (a node without children) or an outlet (see <see cref="IsOutside"/>) </summary>
        public bool IsLeaf { get { return ChildIds.Length == 0; } }
        /// <summary>
        /// an outlet: the pseudo leaf at the height of a boundary vertex through which a lake leaves the terrain. Every lake that reaches the boundary
        /// gets its own outlet, so two valleys that drain separately stay two lakes. No triangles, <see cref="MinVertex"/> is -1.
        /// </summary>
        public bool IsOutside { get; internal set; }
        /// <summary> the lowest vertex of the lake (in the order of height, then vertex id); -1 for <see cref="IsOutside"/> </summary>
        public int MinVertex { get; internal set; } = -1;
        /// <summary> height of <see cref="MinVertex"/> (leaf: the bottom of the depression; an outlet: its own height) </summary>
        public double MinHeight { get; internal set; }
        /// <summary> the height at which this node begins to exist: a leaf the height of its minimum, an inner node the height of its saddle vertex </summary>
        public double Level { get; internal set; }
        /// <summary> the vertex at which the children merge (inner nodes), else -1 </summary>
        public int SaddleVertex { get; internal set; } = -1;
        /// <summary> the surface boundary is reachable from this lake at or below <see cref="Level"/>: water that reaches the saddle leaves the terrain (a lake of this node cannot rise above it) </summary>
        public bool IsOpen { get; internal set; }
        /// <summary> the height at which this lake overflows into its <see cref="Parent"/> (the parent's <see cref="Level"/>); +infinity for a root </summary>
        public double SpillLevel { get { return spill; } }
        /// <summary> the saddle vertex at which this lake overflows (the parent's <see cref="SaddleVertex"/>), -1 for a root. For a saddle on a flat of equal height it is the lowest vertex of that flat in the order (height, vertex id), which need not touch the lake: the lake overflows somewhere on the flat, at this height </summary>
        public int SpillVertex { get; internal set; } = -1;
        internal double spill = double.PositiveInfinity;
        /// <summary> the highest vertex of the lake before it joins its parent is not tracked; the depth is SpillLevel - MinHeight </summary>
        public double Depth { get { return spill - MinHeight; } }
        internal int DfsIndex, DfsEnd;
    }

    /// <summary>
    /// Connected depressions of a terrain surface (a height field as a TIN): which depressions (basins) there are, the level at which each overflows
    /// and into which neighbour, how lakes merge as the level rises, and the water volume and area of a lake at a level.
    ///
    /// Method: the join tree (merge tree) of the sublevel sets of the height function (Carr, Snoeyink and Axen 2003; the same hierarchy as priority-flood
    /// depression filling, Barnes, Lehman and Mulla 2014, and the basin tree of Fill-Spill-Merge, Barnes, Callaghan and Wickert 2021). On a piecewise
    /// linear surface the critical points are at vertices, so every spill level and merge level is the height of an input vertex and which vertices
    /// are connected below a level follows from comparisons of input heights alone: the tree is exact, and bit-identical under translation and under
    /// scaling by a power of two. A connected set of vertices of equal height (a flat) is one unit: it is a depression of its own only if no member has a lower
    /// neighbour, and a shelf on the rim of a lake is part of that lake, not a spill. Spill levels, merge levels and the vertex sets of the lakes do not depend on the vertex ids (the representative vertices, the node numbering and the order of the children do).
    ///
    /// The boundary of the surface is open: the first boundary vertex that a lake reaches gives that lake an outlet (a pseudo leaf,
    /// <see cref="TerrainBasinNode.IsOutside"/>) at the height of that vertex, and the lake is open (<see cref="TerrainBasinNode.IsOpen"/>): it drains there and
    /// holds no water above that height. A hole of the mesh is a boundary too. Lakes are the connected components of the sublevel set, so two valleys that drain at different
    /// places are two nodes until they meet at a saddle; an open node is the terrain below the level over a connected region that reaches the boundary, not a body of water.
    /// A boundary vertex that is a local minimum is a leaf of depth 0 and is counted by <see cref="LeafCount"/>. A vertex that no triangle uses is not part of
    /// the terrain (<see cref="NodeAtLevel"/> gives -1 for it).
    ///
    /// Volumes and areas are sums over the triangles below a level in double arithmetic, in a fixed order (repeatable bit for bit); each triangle is
    /// integrated by a closed formula (the error is a small multiple of 2^-52 relative to the triangle's own terms, documented by tests against rational arithmetic),
    /// not certified. Triangles with zero area in the overlay plane (vertical walls) are skipped like in <see cref="TerrainVolumeDifference"/> but still connect
    /// their vertices. The surface must be a height field; an overhang or a fold is not detected (use <see cref="TerrainVolumeDifference"/>'s check or <see cref="TerrainGridTin"/> input).
    ///
    /// Up axis: heights are read along <see cref="UpAxis"/> like in <see cref="TerrainVolumeDifference"/>. Cost: sort O(n log n), union-find near linear.
    /// </summary>
    public sealed class TerrainBasins
    {
        /// <summary> the terrain: a triangle mesh that is a height field along <see cref="UpAxis"/> </summary>
        public DMesh3 Terrain;
        /// <summary> the axis that heights are read along </summary>
        public TerrainUpAxis UpAxis = TerrainUpAxis.Z;
        /// <summary> polled during the sweep; true cancels <see cref="Compute"/> (null: never) </summary>
        public Func<bool> CancelF = () => false;

        /// <summary> result of the last <see cref="Compute"/> </summary>
        public TerrainBasinsStatus Status { get; private set; }
        /// <summary> why the last <see cref="Compute"/> failed; empty when it succeeded </summary>
        public string Message { get; private set; } = "";
        /// <summary> all nodes: leaves (depressions and outlets) and saddles; a node always has a higher id than its children </summary>
        public IReadOnlyList<TerrainBasinNode> Nodes { get { return nodes; } }
        /// <summary> the nodes without a parent: one per connected piece of the terrain (a piece that touches the boundary has an open root) </summary>
        public IReadOnlyList<int> Roots { get { return roots; } }
        /// <summary> the number of leaves that are local minima (outlets are not counted; a flat floor is one leaf, and a boundary minimum counts too) </summary>
        public int LeafCount { get; private set; }

        List<TerrainBasinNode> nodes = new List<TerrainBasinNode>();
        List<int> roots = new List<int>();
        int[] jump = new int[0];
        int[] owner;            // per vertex id: the node that owns the vertex (the lake the vertex joins when it is reached)
        double[] heightOf;      // per vertex id
        // triangles with positive overlay area, grouped by the DFS index of the owner of their lowest vertex, then by that vertex's height
        double[] triArea, triZ1, triZ2, triZ3;
        int[] groupStart;       // per DFS index: first triangle of the group (length nodes + 1)

        /// <summary> computes the tree; false (see <see cref="Status"/>) on invalid input, a non-finite coordinate or cancellation </summary>
        public bool Compute()
        {
            nodes = new List<TerrainBasinNode>(); roots = new List<int>();
            jump = new int[0]; owner = null; heightOf = null; triArea = triZ1 = triZ2 = triZ3 = null; groupStart = null;
            LeafCount = 0;
            if (Terrain == null || Terrain.TriangleCount == 0 || Enum.IsDefined(typeof(TerrainUpAxis), UpAxis) == false)
                return Fail(TerrainBasinsStatus.InvalidInput, "no terrain, no triangle or an undefined up axis");

            int maxV = Terrain.MaxVertexID;
            heightOf = new double[maxV];
            double[] ua = new double[maxV], ub = new double[maxV];
            var used = new bool[maxV];
            foreach (int tid in Terrain.TriangleIndices()) {
                Index3i t = Terrain.GetTriangle(tid);
                used[t.a] = used[t.b] = used[t.c] = true;
            }
            var vids = new List<int>();
            for (int v = 0; v < maxV; ++v) {
                if (used[v] == false || Terrain.IsVertex(v) == false) continue;
                Vector3d p = Terrain.GetVertex(v);
                if (double.IsNaN(p.x) || double.IsInfinity(p.x) || double.IsNaN(p.y) || double.IsInfinity(p.y) || double.IsNaN(p.z) || double.IsInfinity(p.z))
                    return Fail(TerrainBasinsStatus.NonFiniteCoordinate, "vertex " + v + " has a non-finite coordinate");
                switch (UpAxis) {
                    case TerrainUpAxis.Z: heightOf[v] = p.z; ua[v] = p.x; ub[v] = p.y; break;
                    case TerrainUpAxis.Y: heightOf[v] = p.y; ua[v] = p.z; ub[v] = p.x; break;
                    default: heightOf[v] = p.x; ua[v] = p.y; ub[v] = p.z; break;
                }
                vids.Add(v);
            }

            // total order: height, then vertex id
            int n = vids.Count;
            int[] order = vids.ToArray();
            double[] h = heightOf;
            Array.Sort(order, (a, b) => { int c = h[a].CompareTo(h[b]); return c != 0 ? c : a.CompareTo(b); });
            var pos = new int[maxV];
            for (int i = 0; i < maxV; ++i) pos[i] = -1;
            for (int i = 0; i < n; ++i) pos[order[i]] = i;

            owner = new int[maxV];
            for (int i = 0; i < maxV; ++i) owner[i] = -1;   // -1: the vertex is not used by any triangle
            var uf = new int[maxV];
            var compNode = new int[maxV];
            for (int i = 0; i < maxV; ++i) uf[i] = -1;      // -1: not yet reached
            int Find(int x)
            {
                while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; }
                return x;
            }

            // the neighbours that come earlier in the order (a vertex is joined to the lakes of its lower neighbours), in one array: no iterator per vertex.
            // An edge of two triangles is listed twice; the duplicates fall away in the union-find.
            var lowStart = new int[n + 1];
            foreach (int tid in Terrain.TriangleIndices()) {
                Index3i t = Terrain.GetTriangle(tid);
                CountLower(pos, t.a, t.b, lowStart); CountLower(pos, t.b, t.c, lowStart); CountLower(pos, t.c, t.a, lowStart);
            }
            for (int i = 0; i < n; ++i) lowStart[i + 1] += lowStart[i];
            var lowFill = new int[n];
            var lower = new int[lowStart[n]];
            foreach (int tid in Terrain.TriangleIndices()) {
                Index3i t = Terrain.GetTriangle(tid);
                AddLower(pos, t.a, t.b, lowStart, lowFill, lower); AddLower(pos, t.b, t.c, lowStart, lowFill, lower); AddLower(pos, t.c, t.a, lowStart, lowFill, lower);
            }
            var isBoundary = new bool[maxV];
            foreach (int eid in Terrain.EdgeIndices()) {
                if (Terrain.IsBoundaryEdge(eid) == false) continue;
                Index2i ev = Terrain.GetEdgeV(eid);
                isBoundary[ev.a] = true; isBoundary[ev.b] = true;
            }

            // a flat (a connected set of vertices of equal height) is one unit: it has a lake of its own only if no member has a lower neighbour, and it joins
            // the lakes of the lower neighbours of all its members at once. (Taken vertex by vertex, a rim shelf of equal height would show up as a depth-0 depression
            // that the lake "spills into" at the shelf height, and which of several equal vertices is a minimum would depend on the vertex ids.)
            var flatUf = new int[maxV];
            for (int i = 0; i < maxV; ++i) flatUf[i] = i;
            int FlatFind(int x) { while (flatUf[x] != x) { flatUf[x] = flatUf[flatUf[x]]; x = flatUf[x]; } return x; }
            foreach (int tid in Terrain.TriangleIndices()) {
                Index3i t = Terrain.GetTriangle(tid);
                if (h[t.a] == h[t.b]) flatUf[FlatFind(t.a)] = FlatFind(t.b);
                if (h[t.b] == h[t.c]) flatUf[FlatFind(t.b)] = FlatFind(t.c);
                if (h[t.c] == h[t.a]) flatUf[FlatFind(t.c)] = FlatFind(t.a);
            }
            var flatStart = new int[maxV + 1];
            foreach (int v in order) ++flatStart[FlatFind(v) + 1];
            for (int i = 0; i < maxV; ++i) flatStart[i + 1] += flatStart[i];
            var flatFill = new int[maxV];
            var flatMem = new int[n];
            foreach (int v in order) { int fr = FlatFind(v); flatMem[flatStart[fr] + flatFill[fr]++] = v; }   // members in the vertex order
            var flatDone = new bool[maxV];
            void AssignFlat(int fr, int node, int rootElem)
            {
                for (int q = flatStart[fr]; q < flatStart[fr + 1]; ++q) { int mv = flatMem[q]; owner[mv] = node; uf[mv] = rootElem; }
            }

            var comps = new List<int>();
            var listedStamp = new int[maxV];
            Func<bool> cancel = CancelF;
            for (int oi = 0; oi < n; ++oi) {
                if ((oi & 0xFFFF) == 0 && cancel != null && cancel()) return Fail(TerrainBasinsStatus.Cancelled, "cancelled");
                int v = order[oi];      // the first vertex of its flat in the order: the flat's representative
                int fr = FlatFind(v);
                if (flatDone[fr]) continue;
                flatDone[fr] = true;
                comps.Clear();
                bool boundary = false;
                int stamp = oi + 1;     // marks the lake roots already listed for this flat: a flat that touches K lakes costs O(K), not O(K^2)
                for (int q = flatStart[fr]; q < flatStart[fr + 1]; ++q) {
                    int mv = flatMem[q];
                    if (isBoundary[mv]) boundary = true;
                    int mp = pos[mv];
                    for (int k = lowStart[mp]; k < lowStart[mp + 1]; ++k) {
                        if (!(h[lower[k]] < h[mv])) continue;   // a neighbour of equal height is a member of the flat
                        int r = Find(lower[k]);
                        if (listedStamp[r] != stamp) { listedStamp[r] = stamp; comps.Add(r); }
                    }
                }
                if (comps.Count == 0) {
                    // a local minimum (a whole flat without a lower neighbour): a new depression; on the boundary it drains at once (depth 0)
                    var leaf = new TerrainBasinNode { Id = nodes.Count, MinVertex = v, MinHeight = h[v], Level = h[v] };
                    nodes.Add(leaf);
                    LeafCount++;
                    AssignFlat(fr, leaf.Id, v); compNode[v] = leaf.Id;
                    if (boundary == false) continue;
                    comps.Add(v);   // the new leaf drains at once: it gets its outlet below
                }
                // a boundary vertex gives every lake that does not drain yet its outlet
                bool needOutlet = false;
                if (boundary) {
                    needOutlet = true;
                    foreach (int r in comps) if (nodes[compNode[r]].IsOpen) { needOutlet = false; break; }
                }
                if (comps.Count == 1 && needOutlet == false) {
                    AssignFlat(fr, compNode[comps[0]], comps[0]);
                } else {
                    var kids = new List<int>(comps.Count + 1);
                    bool open = needOutlet;
                    foreach (int r in comps) { kids.Add(compNode[r]); open |= nodes[compNode[r]].IsOpen; }
                    if (needOutlet) {
                        var outlet = new TerrainBasinNode { Id = nodes.Count, IsOutside = true, IsOpen = true, Level = h[v], MinHeight = h[v] };
                        nodes.Add(outlet);
                        kids.Add(outlet.Id);
                    }
                    kids.Sort();
                    int minV = -1;
                    foreach (int k in kids) {
                        TerrainBasinNode kn = nodes[k];
                        if (kn.IsOutside) continue;
                        if (minV < 0 || pos[kn.MinVertex] < pos[minV]) minV = kn.MinVertex;
                    }
                    var m = new TerrainBasinNode { Id = nodes.Count, ChildIds = kids.ToArray(), SaddleVertex = v, Level = h[v], IsOpen = open, MinVertex = minV, MinHeight = minV >= 0 ? h[minV] : h[v] };
                    nodes.Add(m);
                    foreach (int k in kids) { nodes[k].Parent = m.Id; nodes[k].spill = m.Level; nodes[k].SpillVertex = v; }
                    // union all lakes into the first discovered one; the vertex joins it
                    int root = comps[0];
                    for (int i = 1; i < comps.Count; ++i) uf[comps[i]] = root;
                    compNode[root] = m.Id;
                    AssignFlat(fr, m.Id, root);
                }
            }
            for (int i = 0; i < nodes.Count; ++i) if (nodes[i].Parent < 0) roots.Add(i);

            // skew-binary jump pointers (parent ids are larger than child ids, so one pass from the top): Top() is O(log depth)
            jump = new int[nodes.Count];
            var depth = new int[nodes.Count];
            for (int i = nodes.Count - 1; i >= 0; --i) {
                int pa = nodes[i].Parent;
                if (pa < 0) { jump[i] = i; depth[i] = 0; continue; }
                depth[i] = depth[pa] + 1;
                int jp = jump[pa];
                jump[i] = (depth[pa] - depth[jp] == depth[jp] - depth[jump[jp]]) ? jump[jp] : pa;
            }

            // DFS numbering (children in id order), roots in id order
            int dfs = 0;
            var stack = new Stack<(int node, int child)>();
            var allRoots = new List<int>();
            for (int i = 0; i < nodes.Count; ++i) if (nodes[i].Parent < 0) allRoots.Add(i);
            foreach (int r in allRoots) {
                stack.Push((r, -1));
                while (stack.Count > 0) {
                    var (nd, ci) = stack.Pop();
                    TerrainBasinNode node = nodes[nd];
                    if (ci < 0) node.DfsIndex = dfs++;
                    if (ci + 1 < node.ChildIds.Length) {
                        stack.Push((nd, ci + 1));
                        stack.Push((node.ChildIds[ci + 1], -1));
                    } else node.DfsEnd = dfs;
                }
            }

            // triangles: counting sort by DFS index of the owner of the lowest vertex, then by that height (then triangle id)
            int nn = nodes.Count;
            var counts = new int[nn + 1];
            // every triangle is read with its vertices in the vertex order (height, then id): its area and the sums below then do not depend on the
            // triangle ids, on the order the triangles were added, or on the corner a triangle is stored from
            var tris = new List<Index3i>();
            foreach (int tid in Terrain.TriangleIndices()) {
                Index3i t = Terrain.GetTriangle(tid);
                int x = t.a, y = t.b, z = t.c, tmpV;
                if (pos[y] < pos[x]) { tmpV = x; x = y; y = tmpV; }
                if (pos[z] < pos[y]) { tmpV = y; y = z; z = tmpV; }
                if (pos[y] < pos[x]) { tmpV = x; x = y; y = tmpV; }
                t = new Index3i(x, y, z);
                double area = OverlayArea(ua, ub, t);
                if (!(area > 0.0)) continue;
                tris.Add(t);
            }
            var lowest = new int[tris.Count];
            var key = new int[tris.Count];
            for (int i = 0; i < tris.Count; ++i) {
                int a = tris[i].a;   // the lowest vertex: the triangles are stored in vertex order
                lowest[i] = a;
                key[i] = nodes[owner[a]].DfsIndex;
                counts[key[i] + 1]++;
            }
            for (int i = 0; i < nn; ++i) counts[i + 1] += counts[i];
            groupStart = counts;
            var next = (int[])counts.Clone();
            int m2 = tris.Count;
            var sorted = new int[m2];
            for (int i = 0; i < m2; ++i) sorted[next[key[i]]++] = i;
            // within a group: by height of the lowest vertex, then by the vertex order of the corners (not by triangle id; the group is small; Array.Sort on a slice)
            for (int g = 0; g < nn; ++g) {
                int s = groupStart[g], e = groupStart[g + 1];
                if (e - s > 1)
                    Array.Sort(sorted, s, e - s, Comparer<int>.Create((x, y) => {
                        int c = h[lowest[x]].CompareTo(h[lowest[y]]);
                        if (c != 0) return c;
                        c = pos[tris[x].a].CompareTo(pos[tris[y].a]);
                        if (c != 0) return c;
                        c = pos[tris[x].b].CompareTo(pos[tris[y].b]);
                        return c != 0 ? c : pos[tris[x].c].CompareTo(pos[tris[y].c]);
                    }));
            }
            triArea = new double[m2]; triZ1 = new double[m2]; triZ2 = new double[m2]; triZ3 = new double[m2];
            for (int i = 0; i < m2; ++i) {
                Index3i t = tris[sorted[i]];
                double z1 = h[t.a], z2 = h[t.b], z3 = h[t.c];   // non-decreasing: the corners are in vertex order (height first)
                triArea[i] = OverlayArea(ua, ub, t); triZ1[i] = z1; triZ2[i] = z2; triZ3[i] = z3;
            }
            Status = TerrainBasinsStatus.Ok; Message = "";
            return true;
        }

        static double OverlayArea(double[] ua, double[] ub, Index3i t)
        {
            double e1a = ua[t.b] - ua[t.a], e1b = ub[t.b] - ub[t.a], e2a = ua[t.c] - ua[t.a], e2b = ub[t.c] - ub[t.a];
            return Math.Abs(e1a * e2b - e1b * e2a) * 0.5;
        }

        static void CountLower(int[] pos, int x, int y, int[] lowStart)
        {
            if (pos[y] < pos[x]) lowStart[pos[x] + 1]++; else lowStart[pos[y] + 1]++;
        }

        static void AddLower(int[] pos, int x, int y, int[] lowStart, int[] fill, int[] lower)
        {
            int hi = x, lo = y;
            if (pos[y] > pos[x]) { hi = y; lo = x; }
            int p = pos[hi];
            lower[lowStart[p] + fill[p]++] = lo;
        }

        bool Fail(TerrainBasinsStatus s, string msg)
        {
            Status = s; Message = msg;
            nodes = new List<TerrainBasinNode>(); roots = new List<int>();
            return false;
        }

        // ------------------------------------------------------------------ queries

        /// <summary>
        /// the node whose lake contains the vertex at <paramref name="level"/> (the lake of the sublevel set z &lt; level), or -1 if the vertex is not below the level
        /// </summary>
        public int NodeAtLevel(int vertex, double level)
        {
            RequireComputed();
            if (vertex < 0 || vertex >= owner.Length || owner[vertex] < 0 || heightOf == null || !(heightOf[vertex] < level) || Terrain.IsVertex(vertex) == false) return -1;
            return Top(owner[vertex], level);
        }

        // the highest ancestor of the node (itself included) that exists at the level
        int Top(int node, double level) { return Top(node, level, out _); }

        int Top(int node, double level, out int steps)
        {
            steps = 0;
            while (true) {
                ++steps;
                int j = jump[node];
                if (j != node && nodes[j].Level < level) { node = j; continue; }
                int p = nodes[node].Parent;
                if (p >= 0 && nodes[p].Level < level) node = p; else return node;
            }
        }

        // test hooks: the jump pointer of a node, and the number of climbing steps of a level query
        internal int JumpOf(int node) { return jump[node]; }
        internal int ClimbSteps(int vertex, double level) { int steps; Top(owner[vertex], level, out steps); return steps; }

        // the lakes (tops) at the level that contain a depression of the node's subtree, in increasing node id
        List<int> Collect(int node, double level)
        {
            var set = new HashSet<int>();
            var stack = new Stack<int>();
            stack.Push(node);
            while (stack.Count > 0) {
                int x = stack.Pop();
                TerrainBasinNode nd = nodes[x];
                if (nd.IsOutside) continue;
                if (nd.Level < level) set.Add(Top(x, level));
                else foreach (int c in nd.ChildIds) stack.Push(c);
            }
            var list = new List<int>(set);
            list.Sort();
            return list;
        }

        /// <summary>
        /// the volume between the plane at <paramref name="level"/> and the surface, over the connected region(s) of {z &lt; level} that contain a depression of the
        /// subtree of <paramref name="node"/>. For a level up to the node's <see cref="TerrainBasinNode.SpillLevel"/> that is the lake of the node; above it the
        /// lake has joined its parent (the result is the volume of the merged lake); below the node's own <see cref="TerrainBasinNode.Level"/> an inner node
        /// is the sum of its children's lakes. 0 for a level at or below the lowest point.
        /// </summary>
        public double VolumeBelow(int node, double level) { return Integrate(node, level, true); }

        /// <summary> the area of the surface footprint (in the overlay plane) of the same region as <see cref="VolumeBelow"/> </summary>
        public double AreaBelow(int node, double level) { return Integrate(node, level, false); }

        /// <summary> the volume that the lake of <paramref name="node"/> holds when it is full: <c>VolumeBelow(node, node.SpillLevel)</c>; +infinity for a root </summary>
        public double Capacity(int node)
        {
            RequireComputed();
            double s = nodes[node].SpillLevel;
            return double.IsPositiveInfinity(s) ? double.PositiveInfinity : VolumeBelow(node, s);
        }

        /// <summary>
        /// the level at which the lake of <paramref name="node"/> holds <paramref name="volume"/>. The lake of a node exists from <see cref="TerrainBasinNode.Level"/> (a leaf: its
        /// minimum) to its <see cref="TerrainBasinNode.SpillLevel"/>; false if the volume lies outside what it holds in that range: level = SpillLevel if it exceeds the
        /// capacity (the lake overflows into its parent first), level = Level (a leaf: its minimum) if it is negative, or if an inner node's children already hold more at the saddle. Solved by bisection on the monotone
        /// volume; <paramref name="tolerance"/> is the absolute height tolerance (0: 2^-40 of the range).
        /// </summary>
        public bool TryLevelForVolume(int node, double volume, out double level, double tolerance = 0.0)
        {
            RequireComputed();
            TerrainBasinNode nd = nodes[node];
            double lo = nd.IsLeaf ? nd.MinHeight : nd.Level, hi = nd.SpillLevel;
            level = lo;
            if (double.IsNaN(volume) || nd.IsOpen || nd.IsOutside) return false;
            if (volume < 0.0 || (!nd.IsLeaf && VolumeBelow(node, lo) > volume)) return false;
            if (volume == 0.0) return true;
            if (double.IsPositiveInfinity(hi)) hi = MaxHeightOf(node);
            if (VolumeBelow(node, hi) < volume) { level = nd.SpillLevel; return false; }
            double tol = tolerance > 0.0 ? tolerance : (hi - lo) * Math.Pow(2.0, -40);
            for (int it = 0; it < 200 && hi - lo > tol; ++it) {
                double mid = 0.5 * (lo + hi);
                if (VolumeBelow(node, mid) < volume) lo = mid; else hi = mid;
            }
            level = 0.5 * (lo + hi);
            return true;
        }

        double MaxHeightOf(int node)
        {
            double mx = nodes[node].MinHeight;
            for (int g = nodes[node].DfsIndex; g < nodes[node].DfsEnd; ++g)
                for (int i = groupStart[g]; i < groupStart[g + 1]; ++i) mx = Math.Max(mx, triZ3[i]);
            return mx;
        }

        double Integrate(int node, double level, bool volume)
        {
            RequireComputed();
            if (node < 0 || node >= nodes.Count) throw new ArgumentOutOfRangeException(nameof(node));
            if (double.IsNaN(level)) return 0.0;
            double total = 0.0;
            foreach (int top in Collect(node, level)) {
                TerrainBasinNode t = nodes[top];
                double part = 0.0;
                // the groups of the subtree are contiguous, each sorted by its lowest height; the sum runs in storage order
                for (int g = t.DfsIndex; g < t.DfsEnd; ++g) {
                    int e = groupStart[g + 1];
                    for (int i = groupStart[g]; i < e; ++i) {
                        double z1 = triZ1[i];
                        if (!(z1 < level)) break;
                        part += volume ? ClippedVolume(triArea[i], z1, triZ2[i], triZ3[i], level) : ClippedArea(triArea[i], z1, triZ2[i], triZ3[i], level);
                    }
                }
                total += part;
            }
            return total;
        }

        /// <summary> the volume between the plane z = h and a triangle of overlay area a and sorted vertex heights z1 &lt;= z2 &lt;= z3, over the part where the triangle is below h </summary>
        internal static double ClippedVolume(double a, double z1, double z2, double z3, double h)
        {
            if (!(h > z1)) return 0.0;
            if (h <= z2) {
                double s = (h - z1) / (z2 - z1), u = (h - z1) / (z3 - z1);
                return a * s * u * (h - z1) / 3.0;
            }
            if (h < z3) {
                // the part below h is a quadrilateral: the triangle (1, 2, P23) of area a * s and the triangle (1, P23, P13) of area a * q * u, P13 and P23 the
                // crossings of the plane with the edges 1-3 and 2-3. Every term is non-negative, so nothing cancels when z3 is far above h.
                double d1 = h - z1, d2 = h - z2;
                double s = d2 / (z3 - z2), q = (z3 - h) / (z3 - z2), u = d1 / (z3 - z1);
                return a * (s * (d1 + d2) + q * u * d1) / 3.0;
            }
            return a * ((h - z1) + (h - z2) + (h - z3)) / 3.0;
        }

        internal static double ClippedArea(double a, double z1, double z2, double z3, double h)
        {
            if (!(h > z1)) return 0.0;
            if (h <= z2) return a * ((h - z1) / (z2 - z1)) * ((h - z1) / (z3 - z1));
            if (h < z3) return a * (1.0 - ((z3 - h) / (z3 - z1)) * ((z3 - h) / (z3 - z2)));
            return a;
        }

        void RequireComputed()
        {
            if (Status != TerrainBasinsStatus.Ok || owner == null) throw new InvalidOperationException("Compute() has not succeeded");
        }
    }
}
