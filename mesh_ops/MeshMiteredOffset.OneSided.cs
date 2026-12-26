using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // #3930: a DoubleSided offset of a one-sided sheet can keep a slit down to the sheet and still be a Success. Where it does, the result is marked
    public partial class MeshMiteredOffset
    {
        /// <summary>
        /// <see cref="OffsetModes.DoubleSided"/> on a one-sided sheet (eg a Moebius strip, no orientation suits all faces) only: the middle of some inner edge of the
        /// sheet is closer to <see cref="Result"/> than it should be (0.95 <see cref="Distance"/>, near the open rim half its distance to the rim), eg by a thin slit
        /// from the surface down to the sheet. <see cref="Status"/> stays Success. False for every other input and mode, and after a failure.
        /// </summary>
        public bool SlitToSheet { get; private set; }

        bool slit_to_sheet()
        {
            if (Mode != OffsetModes.DoubleSided || Result == null || Result.TriangleCount == 0) return false;

            // the sheet with vertices at one position taken as one (as the offset reads it), and its edges with their faces and directions
            var ids = new Dictionary<Vector3d, int>();
            var positions = new List<Vector3d>();
            var edges = new Dictionary<Index2i, (int count, int t0, int t1, bool up0, bool up1)>();
            var order = new List<Index2i>();       // (the edges as first met: nothing depends on the hashing)
            int nt = 0;
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i f = Mesh.GetTriangle(tid);
                int a = weld(f.a), b = weld(f.b), c = weld(f.c);
                if (a == b || b == c || c == a) continue;
                add(a, b, nt); add(b, c, nt); add(c, a, nt);
                ++nt;
            }

            // one-sided: walking over the edges, some face would have to be turned and not turned
            var parent = new int[nt];
            var turned = new int[nt];
            var size = new int[nt];
            for (int i = 0; i < nt; ++i) { parent[i] = i; size[i] = 1; }
            bool oneSided = false;
            var rim = new List<(Vector3d a, Vector3d b)>();
            foreach (Index2i key in order) {
                var e = edges[key];
                if (e.count == 1) rim.Add((positions[key.a], positions[key.b]));
                if (e.count != 2) continue;
                int flip = e.up0 == e.up1 ? 1 : 0;
                int r0 = find(e.t0, out int s0), r1 = find(e.t1, out int s1);
                if (r0 == r1) oneSided |= (s0 ^ s1) != flip;
                else {
                    // (the smaller tree under the larger one: the way to a root stays short in any order of the faces)
                    if (size[r0] < size[r1]) { int r = r0; r0 = r1; r1 = r; }
                    parent[r1] = r0; turned[r1] = s0 ^ s1 ^ flip; size[r0] += size[r1];
                }
            }
            if (!oneSided) return false;

            var tree = new DMeshAABBTree3(Result, true);
            var rimTree = rim.Count > 0 ? new SegmentBvh(rim) : null;
            foreach (Index2i key in order) {
                if (edges[key].count != 2) continue;
                Vector3d mid = 0.5 * (positions[key.a] + positions[key.b]);
                double near = 0.95 * Distance;
                if (rimTree != null) near = Math.Min(near, 0.5 * Math.Sqrt(Math.Max(0.0, rimTree.MinDistanceSquared(mid))));
                if (tree.FindNearestTriangle(mid, near) != DMesh3.InvalidID) return true;
            }
            return false;

            int weld(int vid)
            {
                Vector3d p = Mesh.GetVertex(vid);
                if (!ids.TryGetValue(p, out int id)) { id = positions.Count; ids.Add(p, id); positions.Add(p); }
                return id;
            }

            void add(int u, int v, int t)
            {
                var key = u < v ? new Index2i(u, v) : new Index2i(v, u);
                if (!edges.TryGetValue(key, out var e)) { order.Add(key); edges[key] = (1, t, -1, u < v, false); }
                else edges[key] = (e.count + 1, e.t0, t, e.up0, u < v);
            }

            // the root of t and whether t is turned against it
            int find(int t, out int sign)
            {
                sign = 0;
                while (parent[t] != t) { sign ^= turned[t]; t = parent[t]; }
                return t;
            }
        }
    }
}
