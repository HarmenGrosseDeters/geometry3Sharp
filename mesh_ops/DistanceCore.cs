// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;

namespace g3
{
    /// <summary>
    /// The part of space nearer than Reach to a mesh, as cells of an octree that is built where it is asked. A cell counts as inside only if all of it is (in doubles; Reach has to
    /// leave room for their error). The state of a cell depends on the cell alone, and the cell size on the mesh and the limits, so the answers do not depend on the order of the questions or the threads.
    /// docs/internal/design/MITERED_COVERED_CUT_LINES.md, section 7a.
    /// </summary>
    internal sealed class DistanceCore
    {
        /// <summary>
        /// Octree nodes, at most about this many per pair of triangles that the arrangement has to intersect, so that the questions take a small part of the time of the pairs, and in all
        /// (memory: about 100 bytes each)
        /// </summary>
        internal const double NodesPerPair = 25, MaxNodes = 3e6;
        /// <summary> below this part of the size of the mesh the error of a distance is no longer small against the part of the distance that Reach leaves out </summary>
        internal const double MinRelativeReach = 1e-5;
        const double Sqrt3 = 1.7320508075688776;

        sealed class Node
        {
            public Vector3d Center;
            public double Half;
            public int State;           // 0: not asked yet
            public Node[] Children;
            public int Leaf;            // (Agrees)
        }
        const int Inside = 1, Outside = 2, Mixed = 3;

        readonly DMesh3 mesh;
        readonly DMeshAABBTree3 tree;
        readonly double reach;
        double minCell;         // (final before the first question)
        readonly Node root;

        DistanceCore(DMesh3 mesh, double reach, double minCell)
        {
            this.mesh = mesh;
            this.reach = reach;
            this.minCell = minCell;
            tree = new DMeshAABBTree3(mesh, true);
            AxisAlignedBox3d b = mesh.CachedBounds;
            double size = minCell;      // (the cells are exactly minCell at the bottom)
            while (size < b.MaxDim + 4 * reach)
                size *= 2;
            root = new Node() { Center = b.Center, Half = 0.5 * size };
        }

        /// <summary>
        /// A new DistanceCore with cells of minCell, or twice that, ... up to maxCell: the smallest that needs at most about maxNodes nodes. Null: none, reach is too small for the
        /// mesh or not finite, or cancelled. The nodes are counted where the surface at the distance reach is, which can be much larger than the mesh (around a thin wire)
        /// </summary>
        internal static DistanceCore Create(DMesh3 mesh, double reach, double minCell, double maxCell, double maxNodes, CancellationToken cancel = default)
        {
            maxNodes = Math.Min(MaxNodes, maxNodes);
            if (mesh.TriangleCount == 0 || !(reach >= MinRelativeReach * mesh.CachedBounds.MaxDim) || double.IsInfinity(reach))
                return null;
            // (at least one cell in the area of a cell's side, and seen from both of its sides and in the levels above about 13 nodes)
            double area = 0;
            foreach (int tid in mesh.TriangleIndices())
                area += mesh.GetTriArea(tid);
            double cell = minCell;
            while (cell <= maxCell && 13 * area > maxNodes * cell * cell)
                cell *= 2;
            if (!(cell <= maxCell))
                return null;
            var core = new DistanceCore(mesh, reach, cell);
            return core.fit(maxCell, maxNodes, cancel) ? core : null;
        }

        // builds the levels down to cells of about reach, counts those with a part of the surface, and takes larger cells if the levels below would have too many. False: even maxCell is too small, or cancelled
        bool fit(double maxCell, double maxNodes, CancellationToken cancel)
        {
            var level = new List<Node>() { root };
            double size = 2 * root.Half, built = 1;
            for ( ; ; size *= 0.5) {
                List<Node> nodes = level;
                gParallel.ForRange(nodes.Count, (i) => {
                    if (cancel.IsCancellationRequested == false)
                        nodes[i].State = state_of(nodes[i]);
                });
                if (cancel.IsCancellationRequested)
                    return false;
                nodes = nodes.FindAll((n) => n.State == Mixed);
                if (size <= reach || size <= minCell || nodes.Count == 0) {
                    // (four times as many in each level, eight children each)
                    double below = 0, count = 8.0 * nodes.Count;
                    var totals = new List<double>();
                    for (double s = 0.5 * size; s >= minCell; s *= 0.5, count *= 4)
                        totals.Add(below += count);
                    for (int k = totals.Count - 1; k >= 0 && built + totals[k] > maxNodes; --k)
                        minCell *= 2;
                    return minCell <= maxCell && built <= maxNodes;
                }
                built += 8.0 * nodes.Count;
                if (built > maxNodes)
                    return false;
                level = new List<Node>(8 * nodes.Count);
                foreach (Node n in nodes)
                    level.AddRange(n.Children = children_of(n));
            }
        }

        static Node[] children_of(Node n)
        {
            double h = 0.5 * n.Half;
            var children = new Node[8];
            for (int i = 0; i < 8; ++i)
                children[i] = new Node() { Half = h, Center = n.Center + new Vector3d((i & 1) != 0 ? h : -h, (i & 2) != 0 ? h : -h, (i & 4) != 0 ? h : -h) };
            return children;
        }

        /// <summary> 1: the box is certainly inside, -1: no cell it meets is, 0: neither </summary>
        internal int Ask(Vector3d min, Vector3d max)
        {
            if (min.x < root.Center.x - root.Half || min.y < root.Center.y - root.Half || min.z < root.Center.z - root.Half
                || max.x > root.Center.x + root.Half || max.y > root.Center.y + root.Half || max.z > root.Center.z + root.Half)
                return -1;
            int state = ask(root, min, max);
            return state == Inside ? 1 : state == Mixed ? 0 : -1;
        }

        // the states of the leaves that meet the box, as bits
        int ask(Node n, in Vector3d min, in Vector3d max)
        {
            if (min.x > n.Center.x + n.Half || min.y > n.Center.y + n.Half || min.z > n.Center.z + n.Half
                || max.x < n.Center.x - n.Half || max.y < n.Center.y - n.Half || max.z < n.Center.z - n.Half)
                return 0;
            int state = Volatile.Read(ref n.State);
            if (state == 0) {
                state = state_of(n);
                Volatile.Write(ref n.State, state);
            }
            if (state != Mixed)
                return state;
            Node[] children = Volatile.Read(ref n.Children);
            if (children == null) {
                children = children_of(n);
                children = Interlocked.CompareExchange(ref n.Children, children, null) ?? children;
            }
            int found = 0;
            for (int i = 0; i < 8 && found != Mixed; ++i)
                found |= ask(children[i], min, max);
            return found;
        }

        /// <summary>
        /// Whether a closed mesh is right everywhere that this core was used to leave surface out, so that a gap between the polyhedra cannot go unnoticed (section 7a of the note). inside: the
        /// core belongs to the solid (false: to its complement); solid: whether a point outside the core belongs to it, by the operands; byMesh: the same where the mesh of this core decides it
        /// alone (or null). No triangle meets the core, and at the center of every cell that no triangle meets the winding number is 1 in the solid and 0 outside. It is the same in all of a
        /// group of such cells joined by faces, so the result is asked once per group; and so is byMesh, because its mesh lies in the core. solid is asked at every cell.
        /// Builds the whole octree. True when cancelled.
        /// </summary>
        internal bool Agrees(DMesh3 result, bool inside, Func<Vector3d, bool?> byMesh, Func<Vector3d, bool> solid, CancellationToken cancel = default)
        {
            var leaves = new List<Node>();
            var level = new List<Node>() { root };
            while (level.Count > 0) {
                List<Node> nodes = level;
                gParallel.ForRange(nodes.Count, (i) => {
                    Node n = nodes[i];
                    if (cancel.IsCancellationRequested)
                        return;
                    if (n.State == 0)
                        n.State = state_of(n);
                    if (n.State == Mixed && n.Children == null)
                        n.Children = children_of(n);
                });
                if (cancel.IsCancellationRequested)
                    return true;
                level = new List<Node>();
                foreach (Node n in nodes)
                    if (n.State == Mixed) {
                        level.AddRange(n.Children);
                    } else {
                        n.Leaf = leaves.Count;
                        leaves.Add(n);
                    }
            }
            var met = new int[leaves.Count];
            int bad = 0;
            int[] triangles = result.TriangleIndices().ToArray();
            gParallel.ForRange(triangles.Length, (i) => {
                if (Volatile.Read(ref bad) != 0 || cancel.IsCancellationRequested)
                    return;
                Vector3d a = default, b = default, c = default;
                result.GetTriVertices(triangles[i], ref a, ref b, ref c);
                if (meets_core(root, a, b, c, result.GetTriBounds(triangles[i]), met))
                    Volatile.Write(ref bad, 1);
            });
            if (cancel.IsCancellationRequested)
                return true;
            if (bad != 0)
                return false;
            var group = new int[leaves.Count];
            for (int i = 0; i < group.Length; ++i) group[i] = i;
            join_groups(root, met, group);
            var asked = new List<int>();
            for (int i = 0; i < group.Length; ++i) {
                group[i] = group[group[i]];         // (the smallest id is the root, and is done before)
                if (group[i] == i && met[i] == 0)
                    asked.Add(i);
            }
            DMeshAABBTree3 tree = WindingTree(result);
            gParallel.ForRange(asked.Count, (k) => {
                if (cancel.IsCancellationRequested)
                    return;
                Node n = leaves[asked[k]];
                int w = Winding(tree, n.Center);
                bool? right = n.State == Inside ? inside : byMesh(n.Center);
                if ((w != 0 && w != 1) || (right != null && right.Value != (w == 1)))
                    Volatile.Write(ref bad, 1);
                met[asked[k]] = right != null ? 1 : w == 1 ? 2 : 3;     // (1: nothing more to ask)
            });
            gParallel.ForRange(leaves.Count, (i) => {
                if (met[group[i]] > 1 && Volatile.Read(ref bad) == 0 && cancel.IsCancellationRequested == false && solid(leaves[i].Center) != (met[group[i]] == 2))
                    Volatile.Write(ref bad, 1);
            });
            return bad == 0 || cancel.IsCancellationRequested;
        }

        /// <summary> a tree for Winding from several threads </summary>
        internal static DMeshAABBTree3 WindingTree(DMesh3 mesh)
        {
            var tree = new DMeshAABBTree3(mesh, true);
            tree.EnsureFastWindingBoundCache();
            return tree;
        }

        /// <summary> the winding number of a closed mesh: the integer that the bound of the fast sum leaves, else the full sum. (Next to many polyhedra the fast sum can be off by more than 1) </summary>
        internal static int Winding(DMeshAABBTree3 tree, Vector3d p)
        {
            tree.FastWindingNumberWithBound(p, 0.5, out double w, out double bound);
            return (int)Math.Round(bound < 1 - Math.Abs(w - Math.Round(w)) ? w : tree.WindingNumber(p));
        }

        // whether the triangle meets a cell of the core; marks the other cells that it meets
        static bool meets_core(Node n, in Vector3d a, in Vector3d b, in Vector3d c, in AxisAlignedBox3d box, int[] met)
        {
            // (a little larger: a triangle in the common face of two cells must meet at least one of them, whatever the rounding, or they are joined across it)
            double h = (1 + 1e-6) * n.Half;
            if (box.Min.x > n.Center.x + h || box.Min.y > n.Center.y + h || box.Min.z > n.Center.z + h
                || box.Max.x < n.Center.x - h || box.Max.y < n.Center.y - h || box.Max.z < n.Center.z - h)
                return false;
            if (n.State == Outside && Volatile.Read(ref met[n.Leaf]) != 0)
                return false;
            if (gs.WindingNumberOctree.TriangleBoxOverlap(a - n.Center, b - n.Center, c - n.Center, h) == false)
                return false;
            if (n.State == Inside)
                return true;
            if (n.State == Outside) {
                Volatile.Write(ref met[n.Leaf], 1);
                return false;
            }
            foreach (Node child in n.Children)
                if (meets_core(child, a, b, c, box, met))
                    return true;
            return false;
        }

        // joins the leaves of one kind that share a part of a face, without those that a triangle meets (axis: the bit of the children)
        static void join_groups(Node n, int[] met, int[] group)
        {
            if (n.State != Mixed)
                return;
            for (int i = 0; i < 8; ++i) {
                join_groups(n.Children[i], met, group);
                for (int axis = 1; axis < 8; axis *= 2)
                    if ((i & axis) == 0)
                        join_across(n.Children[i], n.Children[i | axis], axis, met, group);
            }
        }

        static void join_across(Node low, Node high, int axis, int[] met, int[] group)
        {
            if (low.State != Mixed && high.State != Mixed) {
                if (low.State == high.State && met[low.Leaf] == 0 && met[high.Leaf] == 0) {
                    int a = ExactMeshArrangement.find_root(group, low.Leaf), b = ExactMeshArrangement.find_root(group, high.Leaf);
                    if (a != b)
                        group[Math.Max(a, b)] = Math.Min(a, b);
                }
                return;
            }
            for (int i = 0; i < 8; ++i)
                if ((i & axis) == 0)
                    join_across(low.State == Mixed ? low.Children[i | axis] : low, high.State == Mixed ? high.Children[i] : high, axis, met, group);
        }

        int state_of(Node n)
        {
            double r = Sqrt3 * n.Half;
            int tid = tree.FindNearestTriangle(n.Center, reach + r);
            if (tid == DMesh3.InvalidID)
                return Outside;
            double dist = Math.Sqrt(MeshQueries.TriangleDistance(mesh, tid, n.Center).DistanceSquared);
            return dist + r < reach ? Inside : dist - r >= reach || 2 * n.Half <= minCell ? Outside : Mixed;
        }
    }
}
