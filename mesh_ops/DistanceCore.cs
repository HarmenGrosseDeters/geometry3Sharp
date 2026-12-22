// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{
    /// <summary>
    /// The part of space nearer than Reach to a mesh, as cells of an octree that is built where it is asked. A cell counts as inside only if all of it is (in doubles; Reach has to
    /// leave room for their error). The state of a cell depends on the cell alone, and the cell size on the mesh and the limits, so the answers do not depend on the order of the questions or the threads.
    /// docs/design/MITERED_COVERED_CUT_LINES.md, section 7a.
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
        /// Ask of a new DistanceCore with cells of minCell, or twice that, ... up to maxCell: the smallest that needs at most about maxNodes nodes. Null: none, reach is too small for the
        /// mesh or not finite, or cancelled. The nodes are counted where the surface at the distance reach is, which can be much larger than the mesh (around a thin wire)
        /// </summary>
        internal static Func<Vector3d, Vector3d, int> Create(DMesh3 mesh, double reach, double minCell, double maxCell, double maxNodes, CancellationToken cancel = default)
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
            return core.fit(maxCell, maxNodes, cancel) ? core.Ask : (Func<Vector3d, Vector3d, int>)null;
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
