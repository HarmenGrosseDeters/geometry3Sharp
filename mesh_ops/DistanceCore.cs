// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Threading;

namespace g3
{
    /// <summary>
    /// The part of space nearer than Reach to a mesh, as cells of an octree that is built where it is asked. A cell counts as inside only if all of it is (in doubles; Reach has to
    /// leave room for their error). The state of a cell depends on the cell alone, so the answers do not depend on the order of the questions or the threads.
    /// docs/design/MITERED_COVERED_CUT_LINES.md, section 7a.
    /// </summary>
    internal sealed class DistanceCore
    {
        /// <summary>
        /// Cells over the surface of the mesh (its area / the area of a cell's side; at worst 10 to 20 octree nodes each): at most this many per pair of triangles that the arrangement has to
        /// intersect, so that the questions take a small part of the time of the pairs, and in all (memory)
        /// </summary>
        internal const double CellsPerPair = 2, MaxSurfaceCells = 1e6;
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
        readonly double reach, minCell;
        readonly Node root;

        DistanceCore(DMesh3 mesh, double reach, double minCell)
        {
            this.mesh = mesh;
            this.reach = reach;
            this.minCell = minCell;
            tree = new DMeshAABBTree3(mesh, true);
            AxisAlignedBox3d b = mesh.CachedBounds;
            root = new Node() { Center = b.Center, Half = 0.5 * b.MaxDim + 2 * reach };
        }

        /// <summary> Ask of a new DistanceCore with the smallest cell size in minCell..maxCell that gives at most maxCells over the surface; null: none </summary>
        internal static Func<Vector3d, Vector3d, int> Create(DMesh3 mesh, double reach, double minCell, double maxCell, double maxCells)
        {
            double area = 0;
            foreach (int tid in mesh.TriangleIndices())
                area += mesh.GetTriArea(tid);
            double cell = Math.Max(minCell, Math.Sqrt(area / Math.Min(MaxSurfaceCells, maxCells)));
            return cell <= maxCell ? new DistanceCore(mesh, reach, cell).Ask : (Func<Vector3d, Vector3d, int>)null;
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
                double h = 0.5 * n.Half;
                children = new Node[8];
                for (int i = 0; i < 8; ++i)
                    children[i] = new Node() { Half = h, Center = n.Center + new Vector3d((i & 1) != 0 ? h : -h, (i & 2) != 0 ? h : -h, (i & 4) != 0 ? h : -h) };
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
