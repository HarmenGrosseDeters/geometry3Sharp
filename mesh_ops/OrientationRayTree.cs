using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The ray tree of MeshRepairOrientation.ComputeStatistics for meshes with long oblique triangles (#2359, #2431): the nearest triangle hit
    /// by a ray, the same answer as DMeshAABBTree3.FindNearestHitTriangle (the triangle with the smallest ray parameter, ties to the lowest
    /// position), with long triangles whose axis-aligned box is much larger than the triangle held as several boxes (early split clipping,
    /// Ernst and Greiner 2007: each piece is the box of the part of the triangle in one slab of its longest box axis). A ray that crosses
    /// the big box of such a triangle but not the triangle used to descend into all its neighbours' boxes (on the rotated 718k-triangle
    /// models of #2359 1.5 % of the triangles took 99 % of the leaf tests of the rays: 505 per ray against 10.6).
    ///
    /// Same answer, by construction: a box only decides which triangles are tested, never the answer. Every entry box is the box of a
    /// part of its triangle, computed from points of the triangle with rounding errors of a few units in the last place of the
    /// coordinates, and padded by DMeshAABBTree3's own padding (2^-40 of the size of the mesh or of its distance from the origin, thousands
    /// of units in the last place), so the union of the entry boxes of a triangle contains the triangle; the ray test is the same
    /// conservative IntrExactBox3.RayAabbMay as the tree's, and the triangle test and the tie rule are those of the tree's. A hit
    /// that the legacy tree finds is therefore found here, and nothing else is accepted.
    /// </summary>
    internal sealed class OrientationRayTree
    {
        const int LeafSize = 4;
        const double SplitRatio = 16;       // box area over triangle area above which a triangle is split
        const int MaxPieces = 24;

        readonly DMesh3 mesh;
        readonly int[] order;               // order[position] = triangle id; ties go to the lowest position
        int[] entryTri;                     // position of the triangle of each entry, in leaf order
        double[] nodeBox;                   // 6 per node: min xyz, max xyz (padded)
        int[] nodeA, nodeB;                 // internal: children; leaf: -(start + 1) and count
        int nodeCount;
        /// <summary> boxes (entries) in the tree, and triangles that were split into pieces </summary>
        internal int EntryCount, SplitTriangles;

        /// <summary>
        /// The share of the triangles whose box is at least 100 times their area (long oblique triangles): the tree is worth building for
        /// a mesh with at least 200 of them and at least one per thousand. A rotated mesh of the cases of #2359 has 0.17 to 0.83 %, an unrotated one none.
        /// </summary>
        internal static bool Worthwhile(DMesh3 mesh, IReadOnlyList<int> tris)
        {
            int fat = 0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in tris) {
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                if (!(a.IsFinite && b.IsFinite && c.IsFinite)) continue;
                double area = mesh.GetTriArea(t);
                if (!(area > 0)) continue;
                double bx = Math.Max(a.x, Math.Max(b.x, c.x)) - Math.Min(a.x, Math.Min(b.x, c.x));
                double by = Math.Max(a.y, Math.Max(b.y, c.y)) - Math.Min(a.y, Math.Min(b.y, c.y));
                double bz = Math.Max(a.z, Math.Max(b.z, c.z)) - Math.Min(a.z, Math.Min(b.z, c.z));
                if (2 * (bx * by + bx * bz + by * bz) > 100 * area) ++fat;
            }
            return fat >= 200 && (long)fat * 1000 >= tris.Count;
        }

        /// <param name="triangleOrder">the triangles of the tree; the answer of a query is a position in this list (its lowest position wins a tie)</param>
        internal OrientationRayTree(DMesh3 mesh, int[] triangleOrder)
        {
            this.mesh = mesh;
            order = triangleOrder;
            build();
        }

        void build()
        {
            int n = order.Length;
            var tri = new List<int>(n + n / 8);
            var box = new List<double>((n + n / 8) * 6);
            double[] lo = { double.MaxValue, double.MaxValue, double.MaxValue }, hi = { -double.MaxValue, -double.MaxValue, -double.MaxValue };
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            for (int pos = 0; pos < n; ++pos) {
                int t = order[pos];
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                if (!(a.IsFinite && b.IsFinite && c.IsFinite)) continue;        // (no ray hits a triangle with a non-finite vertex)
                double mnx = Math.Min(a.x, Math.Min(b.x, c.x)), mny = Math.Min(a.y, Math.Min(b.y, c.y)), mnz = Math.Min(a.z, Math.Min(b.z, c.z));
                double mxx = Math.Max(a.x, Math.Max(b.x, c.x)), mxy = Math.Max(a.y, Math.Max(b.y, c.y)), mxz = Math.Max(a.z, Math.Max(b.z, c.z));
                double ex = mxx - mnx, ey = mxy - mny, ez = mxz - mnz;
                int pieces = 1;
                double area = mesh.GetTriArea(t);
                if (area > 0 && 2 * (ex * ey + ex * ez + ey * ez) > SplitRatio * area) {
                    double longest = Math.Max(ex, Math.Max(ey, ez));
                    double longestEdge = Math.Max((a - b).Length, Math.Max((b - c).Length, (c - a).Length));
                    double altitude = 2 * area / longestEdge;
                    if (longestEdge > 0 && altitude > 0 && longest > 0)
                        pieces = Math.Min(MaxPieces, (int)Math.Ceiling(longest / (4 * altitude)));
                }
                if (pieces < 2) {
                    tri.Add(pos); box.Add(mnx); box.Add(mny); box.Add(mnz); box.Add(mxx); box.Add(mxy); box.Add(mxz);
                } else {
                    ++SplitTriangles;
                    int ax = (ex >= ey && ex >= ez) ? 0 : (ey >= ez ? 1 : 2);
                    double amin = ax == 0 ? mnx : ax == 1 ? mny : mnz, aext = ax == 0 ? ex : ax == 1 ? ey : ez;
                    for (int k = 0; k < pieces; ++k) {
                        double plo = k == 0 ? amin : amin + aext * k / pieces, phi = k == pieces - 1 ? amin + aext : amin + aext * (k + 1) / pieces;
                        double[] pmin = { double.MaxValue, double.MaxValue, double.MaxValue }, pmax = { -double.MaxValue, -double.MaxValue, -double.MaxValue };
                        int found = 0;
                        for (int e = 0; e < 3; ++e) {
                            Vector3d u = e == 0 ? a : e == 1 ? b : c, v = e == 0 ? b : e == 1 ? c : a;
                            if (u[ax] >= plo && u[ax] <= phi) { contain(pmin, pmax, u); ++found; }
                            double ua = u[ax], va = v[ax];
                            if (ua != va) {
                                foreach (double p in new[] { plo, phi }) {
                                    if ((ua - p) * (va - p) < 0) { double s = (p - ua) / (va - ua); contain(pmin, pmax, u + s * (v - u)); ++found; }
                                }
                            }
                        }
                        if (found == 0) { pmin[0] = mnx; pmin[1] = mny; pmin[2] = mnz; pmax[0] = mxx; pmax[1] = mxy; pmax[2] = mxz; }
                        tri.Add(pos); box.Add(pmin[0]); box.Add(pmin[1]); box.Add(pmin[2]); box.Add(pmax[0]); box.Add(pmax[1]); box.Add(pmax[2]);
                    }
                }
                lo[0] = Math.Min(lo[0], mnx); lo[1] = Math.Min(lo[1], mny); lo[2] = Math.Min(lo[2], mnz);
                hi[0] = Math.Max(hi[0], mxx); hi[1] = Math.Max(hi[1], mxy); hi[2] = Math.Max(hi[2], mxz);
            }
            int m = tri.Count;
            EntryCount = m;
            entryTri = new int[m];
            int nodes = count_nodes(m);
            nodeBox = new double[6 * nodes];
            nodeA = new int[nodes]; nodeB = new int[nodes];
            if (m == 0) { nodeCount = 0; return; }
            // the padding of DMeshAABBTree3 (2^-40 of the size or of the distance from the origin)
            Vector3d center = new Vector3d(0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]), 0.5 * (lo[2] + hi[2]));
            Vector3d ext = new Vector3d(0.5 * (hi[0] - lo[0]), 0.5 * (hi[1] - lo[1]), 0.5 * (hi[2] - lo[2]));
            double pad = DMeshAABBTree3.ComputeBoxPadding(center, ext);
            // Morton order of the centres of the entry boxes (21 bits per axis), built once; the tree is the balanced split of that order
            var keys = new ulong[m]; var perm = new int[m];
            double sx = ext.x > 0 ? 2097151.0 / (2 * ext.x) : 0, sy = ext.y > 0 ? 2097151.0 / (2 * ext.y) : 0, sz = ext.z > 0 ? 2097151.0 / (2 * ext.z) : 0;
            for (int i = 0; i < m; ++i) {
                double cx = 0.5 * (box[6 * i] + box[6 * i + 3]), cy = 0.5 * (box[6 * i + 1] + box[6 * i + 4]), cz = 0.5 * (box[6 * i + 2] + box[6 * i + 5]);
                keys[i] = morton(q((cx - lo[0]) * sx), q((cy - lo[1]) * sy), q((cz - lo[2]) * sz));
                perm[i] = i;
            }
            Array.Sort(keys, perm);
            var sortedBox = new double[6 * m];
            for (int i = 0; i < m; ++i) {
                int s = perm[i];
                entryTri[i] = tri[s];
                for (int j = 0; j < 6; ++j) sortedBox[6 * i + j] = box[6 * s + j];
            }
            nodeCount = 0;
            build_node(0, m, sortedBox, pad);
        }

        // (the nodes of the balanced split: leaves hold up to LeafSize entries, as few as 2)
        static int count_nodes(int n) { return n <= LeafSize ? 1 : 1 + count_nodes(n / 2) + count_nodes(n - n / 2); }

        static void contain(double[] mn, double[] mx, Vector3d p)
        {
            for (int i = 0; i < 3; ++i) { if (p[i] < mn[i]) mn[i] = p[i]; if (p[i] > mx[i]) mx[i] = p[i]; }
        }
        static uint q(double v) { return v <= 0 ? 0u : v >= 2097151.0 ? 2097151u : (uint)v; }
        static ulong spread(uint v)
        {
            ulong x = v & 0x1fffffUL;
            x = (x | (x << 32)) & 0x1f00000000ffffUL;
            x = (x | (x << 16)) & 0x1f0000ff0000ffUL;
            x = (x | (x << 8)) & 0x100f00f00f00f00fUL;
            x = (x | (x << 4)) & 0x10c30c30c30c30c3UL;
            x = (x | (x << 2)) & 0x1249249249249249UL;
            return x;
        }
        static ulong morton(uint x, uint y, uint z) { return spread(x) | (spread(y) << 1) | (spread(z) << 2); }

        int build_node(int start, int end, double[] sortedBox, double pad)
        {
            int node = nodeCount++;
            double mnx = double.MaxValue, mny = double.MaxValue, mnz = double.MaxValue, mxx = -double.MaxValue, mxy = -double.MaxValue, mxz = -double.MaxValue;
            if (end - start <= LeafSize) {
                for (int i = start; i < end; ++i) {
                    mnx = Math.Min(mnx, sortedBox[6 * i]); mny = Math.Min(mny, sortedBox[6 * i + 1]); mnz = Math.Min(mnz, sortedBox[6 * i + 2]);
                    mxx = Math.Max(mxx, sortedBox[6 * i + 3]); mxy = Math.Max(mxy, sortedBox[6 * i + 4]); mxz = Math.Max(mxz, sortedBox[6 * i + 5]);
                }
                nodeA[node] = -(start + 1); nodeB[node] = end - start;
            } else {
                int mid = start + (end - start) / 2;
                int l = build_node(start, mid, sortedBox, pad), r = build_node(mid, end, sortedBox, pad);
                nodeA[node] = l; nodeB[node] = r;
                // (children's boxes are already padded: the parent is their union, not padded again)
                mnx = Math.Min(nodeBox[6 * l], nodeBox[6 * r]); mny = Math.Min(nodeBox[6 * l + 1], nodeBox[6 * r + 1]); mnz = Math.Min(nodeBox[6 * l + 2], nodeBox[6 * r + 2]);
                mxx = Math.Max(nodeBox[6 * l + 3], nodeBox[6 * r + 3]); mxy = Math.Max(nodeBox[6 * l + 4], nodeBox[6 * r + 4]); mxz = Math.Max(nodeBox[6 * l + 5], nodeBox[6 * r + 5]);
                nodeBox[6 * node] = mnx; nodeBox[6 * node + 1] = mny; nodeBox[6 * node + 2] = mnz; nodeBox[6 * node + 3] = mxx; nodeBox[6 * node + 4] = mxy; nodeBox[6 * node + 5] = mxz;
                return node;
            }
            nodeBox[6 * node] = mnx - pad; nodeBox[6 * node + 1] = mny - pad; nodeBox[6 * node + 2] = mnz - pad;
            nodeBox[6 * node + 3] = mxx + pad; nodeBox[6 * node + 4] = mxy + pad; nodeBox[6 * node + 5] = mxz + pad;
            return node;
        }

        [ThreadStatic] static int[] tsNode;
        [ThreadStatic] static double[] tsT;

        double box_t(int node, ref Ray3d ray)
        {
            var bx = new AxisAlignedBox3d(nodeBox[6 * node], nodeBox[6 * node + 1], nodeBox[6 * node + 2], nodeBox[6 * node + 3], nodeBox[6 * node + 4], nodeBox[6 * node + 5]);
            return IntrExactBox3.RayAabbMay(ref ray.Origin, ref ray.Direction, ref bx, 0, out double t) ? t : double.PositiveInfinity;
        }

        /// <summary> the position (in the order given to the constructor) of the nearest triangle hit by the ray, -1 for none; ties to the lowest position. The direction must be normalized. </summary>
        internal int FindNearestHit(Ray3d ray)
        {
            if (nodeCount == 0) return -1;
            double nearest = double.MaxValue; int best = -1;
            double e = MathUtil.ZeroTolerancef;
            Vector3d lineDirection = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            int[] stackNode = tsNode ?? (tsNode = new int[128]); double[] stackT = tsT ?? (tsT = new double[128]);
            int sp = 0;
            double t0 = box_t(0, ref ray);
            if (t0 == double.PositiveInfinity) return -1;
            stackNode[sp] = 0; stackT[sp] = t0; sp++;
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            while (sp > 0) {
                --sp;
                int node = stackNode[sp]; double nt = stackT[sp];
                if (!(nt <= nearest + e)) continue;
                int a = nodeA[node];
                if (a < 0) {
                    int start = -a - 1, count = nodeB[node];
                    for (int i = start; i < start + count; ++i) {
                        int pos = entryTri[i];
                        mesh.GetTriVertices(order[pos], ref v0, ref v1, ref v2);
                        if (IntrRay3Triangle3.Intersects(ref ray, ref lineDirection, ref v0, ref v1, ref v2, out double rayt)) {
                            if (rayt < nearest || (rayt == nearest && pos < best)) { nearest = rayt; best = pos; }
                        }
                    }
                } else {
                    int l = a, r = nodeB[node];
                    double tl = box_t(l, ref ray), tr = box_t(r, ref ray);
                    // (nearer child on top of the stack)
                    if (tl < tr) {
                        if (tr <= nearest + e) { stackNode[sp] = r; stackT[sp] = tr; sp++; }
                        if (tl <= nearest + e) { stackNode[sp] = l; stackT[sp] = tl; sp++; }
                    } else {
                        if (tl <= nearest + e) { stackNode[sp] = l; stackT[sp] = tl; sp++; }
                        if (tr <= nearest + e) { stackNode[sp] = r; stackT[sp] = tr; sp++; }
                    }
                }
            }
            return best;
        }
    }
}
