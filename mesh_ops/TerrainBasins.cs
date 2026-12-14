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
        public int[] Children { get; internal set; } = new int[0];
        public bool IsLeaf { get { return Children.Length == 0; } }
        /// <summary> the pseudo leaf that stands for everything beyond the boundary of the terrain (no triangles; level minus infinity) </summary>
        public bool IsOutside { get; internal set; }
        /// <summary> the lowest vertex of the lake (in the order of height, then vertex id); -1 for <see cref="IsOutside"/> </summary>
        public int MinVertex { get; internal set; } = -1;
        /// <summary> height of <see cref="MinVertex"/> (leaf: the bottom of the depression) </summary>
        public double MinHeight { get; internal set; }
        /// <summary> the height at which this node begins to exist: a leaf the height of its minimum, an inner node the height of its saddle vertex </summary>
        public double Level { get; internal set; }
        /// <summary> the vertex at which the children merge (inner nodes), else -1 </summary>
        public int SaddleVertex { get; internal set; } = -1;
        /// <summary> the surface boundary is reachable from this lake at or below <see cref="Level"/>: water that reaches the saddle leaves the terrain (a lake of this node cannot rise above it) </summary>
        public bool IsOpen { get; internal set; }
        /// <summary> the height at which this lake overflows into its <see cref="Parent"/> (the parent's <see cref="Level"/>); +infinity for a root </summary>
        public double SpillLevel { get { return spill; } }
        /// <summary> the saddle vertex at which this lake overflows (the parent's <see cref="SaddleVertex"/>), -1 for a root </summary>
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
    /// scaling by a power of two. Vertices of equal height are ordered by vertex id (a symbolic perturbation), so a flat area has one deterministic result;
    /// a flat bowl floor shows as leaves of depth 0 that merge at their own height.
    ///
    /// The boundary of the surface is open: a vertex on a boundary edge is connected to the pseudo node <see cref="OutsideNode"/> at its own height, so
    /// a lake that reaches the lowest boundary height drains out (<see cref="TerrainBasinNode.IsOpen"/>). A hole of the mesh is a boundary too.
    /// All boundary vertices join one pseudo node, so above the height at which two valleys each drain to the boundary they are one open node: such a node is not a body
    /// of water, its volume is the volume of the terrain below the level over those valleys. A boundary vertex that is a local minimum is a leaf of depth 0 and is counted by
    /// <see cref="LeafCount"/>. A vertex that no triangle uses is not part of the terrain (<see cref="NodeAtLevel"/> gives -1 for it).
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
        public DMesh3 Terrain;
        public TerrainUpAxis UpAxis = TerrainUpAxis.Z;
        public Func<bool> CancelF = () => false;

        public TerrainBasinsStatus Status { get; private set; }
        public string Message { get; private set; } = "";
        /// <summary> all nodes: leaves and saddles, the pseudo leaf <see cref="OutsideNode"/> at index 0 </summary>
        public IReadOnlyList<TerrainBasinNode> Nodes { get { return nodes; } }
        /// <summary> the nodes without a parent: one per connected piece of the terrain that does not touch the boundary, and one open root for everything that drains to the boundary </summary>
        public IReadOnlyList<int> Roots { get { return roots; } }
        /// <summary> the number of leaves that are depressions (without <see cref="OutsideNode"/>) </summary>
        public int LeafCount { get; private set; }
        /// <summary> index of the pseudo leaf for the outside (always 0 after a successful Compute) </summary>
        public const int OutsideNode = 0;

        List<TerrainBasinNode> nodes = new List<TerrainBasinNode>();
        List<int> roots = new List<int>();
        int[] owner;            // per vertex id: the node that owns the vertex (the lake the vertex joins when it is reached)
        double[] heightOf;      // per vertex id
        // triangles with positive overlay area, grouped by the DFS index of the owner of their lowest vertex, then by that vertex's height
        double[] triArea, triZ1, triZ2, triZ3;
        int[] groupStart;       // per DFS index: first triangle of the group (length nodes + 1)

        /// <summary> computes the tree; false (see <see cref="Status"/>) on invalid input, a non-finite coordinate or cancellation </summary>
        public bool Compute()
        {
            nodes = new List<TerrainBasinNode>(); roots = new List<int>();
            owner = null; heightOf = null; triArea = triZ1 = triZ2 = triZ3 = null; groupStart = null;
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

            // node 0: the outside
            nodes.Add(new TerrainBasinNode { Id = 0, IsOutside = true, IsOpen = true, Level = double.NegativeInfinity, MinHeight = double.NegativeInfinity });
            owner = new int[maxV];
            for (int i = 0; i < maxV; ++i) owner[i] = -1;   // -1: the vertex is not used by any triangle
            var uf = new int[maxV + 1];          // element maxV is the outside
            var compNode = new int[maxV + 1];
            for (int i = 0; i <= maxV; ++i) uf[i] = -1;   // -1: not yet reached (a vertex) ; the outside is reached from the start
            uf[maxV] = maxV; compNode[maxV] = 0;
            int Find(int x)
            {
                while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; }
                return x;
            }
            var comps = new List<int>();
            for (int oi = 0; oi < n; ++oi) {
                if ((oi & 0xFFFF) == 0 && CancelF()) return Fail(TerrainBasinsStatus.Cancelled, "cancelled");
                int v = order[oi];
                comps.Clear();
                foreach (int u in Terrain.VtxVerticesItr(v)) {
                    if (u >= maxV || pos[u] < 0 || pos[u] > oi) continue;
                    int r = Find(u);
                    if (comps.Contains(r) == false) comps.Add(r);
                }
                bool boundary = Terrain.IsBoundaryVertex(v);
                if (comps.Count == 0) {
                    // a local minimum: a new depression; on the boundary it drains at once (depth 0)
                    var leaf = new TerrainBasinNode { Id = nodes.Count, MinVertex = v, MinHeight = h[v], Level = h[v] };
                    nodes.Add(leaf);
                    LeafCount++;
                    owner[v] = leaf.Id; uf[v] = v; compNode[v] = leaf.Id;
                    if (boundary == false) continue;
                    comps.Add(v);   // the new leaf drains at once: fall through to the merge with the outside
                }
                if (boundary) {
                    int ro = Find(maxV);
                    if (comps.Contains(ro) == false) comps.Add(ro);
                }
                if (comps.Count == 1) {

                    owner[v] = compNode[comps[0]];
                    uf[v] = comps[0];
                } else {
                    var kids = new List<int>(comps.Count);
                    bool open = false;
                    foreach (int r in comps) { kids.Add(compNode[r]); open |= nodes[compNode[r]].IsOpen; }
                    kids.Sort();
                    int minV = -1;
                    foreach (int k in kids) {
                        TerrainBasinNode kn = nodes[k];
                        if (kn.IsOutside) continue;
                        if (minV < 0 || pos[kn.MinVertex] < pos[minV]) minV = kn.MinVertex;
                    }
                    var m = new TerrainBasinNode { Id = nodes.Count, Children = kids.ToArray(), SaddleVertex = v, Level = h[v], IsOpen = open, MinVertex = minV, MinHeight = minV >= 0 ? h[minV] : h[v] };
                    nodes.Add(m);
                    foreach (int k in kids) { nodes[k].Parent = m.Id; nodes[k].spill = m.Level; nodes[k].SpillVertex = v; }
                    // union all into the first (smallest) root; the vertex joins it
                    int root = comps[0];
                    for (int i = 1; i < comps.Count; ++i) uf[comps[i]] = root;
                    uf[v] = root; compNode[root] = m.Id;
                    owner[v] = m.Id;
                }
            }
            for (int i = 0; i < nodes.Count; ++i) if (nodes[i].Parent < 0 && nodes[i].IsOutside == false) roots.Add(i);

            // DFS numbering (children in id order); roots in id order, the outside is reached through its parent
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
                    if (ci + 1 < node.Children.Length) {
                        stack.Push((nd, ci + 1));
                        stack.Push((node.Children[ci + 1], -1));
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
        int Top(int node, double level)
        {
            while (true) {
                int p = nodes[node].Parent;
                if (p >= 0 && nodes[p].Level < level) node = p; else return node;
            }
        }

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
                else foreach (int c in nd.Children) stack.Push(c);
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
        /// capacity (the lake overflows into its parent first), level = Level if an inner node's children already hold more at the saddle. Solved by bisection on the monotone
        /// volume; <paramref name="tolerance"/> is the absolute height tolerance (0: 2^-40 of the range).
        /// </summary>
        public bool TryLevelForVolume(int node, double volume, out double level, double tolerance = 0.0)
        {
            RequireComputed();
            TerrainBasinNode nd = nodes[node];
            double lo = nd.IsLeaf ? nd.MinHeight : nd.Level, hi = nd.SpillLevel;
            level = lo;
            if (!(volume > 0.0)) return true;
            if (!nd.IsLeaf && VolumeBelow(node, lo) > volume) return false;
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
