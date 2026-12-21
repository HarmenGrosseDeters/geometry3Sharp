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
    /// coordinates, and padded by the padding of DMeshAABBTree3 (2^-40 of the size of the triangle or of its distance from the origin, thousands
    /// of units in the last place), so the union of the entry boxes of a triangle contains the triangle; the ray test is the same
    /// conservative IntrExactBox3.RayAabbMay as the tree's, and the triangle test and the tie rule are those of the tree's. A hit
    /// that the legacy tree finds is therefore found here, and nothing else is accepted.
    /// </summary>
    internal sealed class OrientationRayTree
    {
        const int LeafSize = 4;
        const int MaxMidpointDepth = 48;     // (deeper nodes are split at the median: the stack of the query holds 128, and the depth of a median split is log2 of the entries)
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
        /// <summary> triangle tests of all queries so far (a count for tests; not exact when queries run in parallel) </summary>
        internal long LeafTests;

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
        internal OrientationRayTree(DMesh3 mesh, int[] triangleOrder, bool keepEntryBoxes = false)
        {
            this.mesh = mesh;
            order = triangleOrder;
            keepBoxes = keepEntryBoxes;
            build();
        }

        readonly bool keepBoxes;
        int[] entryPosKept; double[] entryBoxKept; Dictionary<int, List<int>> entriesOfPos;      // (tests only: the padded box of every entry and the position of its triangle)

        /// <summary> tests: is the point inside one of the (padded) boxes of the entries of the triangle at this position? Needs keepEntryBoxes. </summary>
        internal bool EntryBoxesContain(int pos, Vector3d p)
        {
            if (!entriesOfPos.TryGetValue(pos, out List<int> list)) return false;
            foreach (int i in list) {
                if (p.x >= entryBoxKept[6 * i] && p.y >= entryBoxKept[6 * i + 1] && p.z >= entryBoxKept[6 * i + 2] && p.x <= entryBoxKept[6 * i + 3] && p.y <= entryBoxKept[6 * i + 4] && p.z <= entryBoxKept[6 * i + 5]) return true;
            }
            return false;
        }

        void build()
        {
            int n = order.Length;
            int[] tri = new int[n + n / 8 + 16];
            double[] box = new double[6 * tri.Length];
            int cnt = 0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            double[] pmin = new double[3], pmax = new double[3];
            for (int pos = 0; pos < n; ++pos) {
                int t = order[pos];
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                if (!(a.IsFinite && b.IsFinite && c.IsFinite)) continue;        // (no ray hits a triangle with a non-finite vertex)
                double mnx = Math.Min(a.x, Math.Min(b.x, c.x)), mny = Math.Min(a.y, Math.Min(b.y, c.y)), mnz = Math.Min(a.z, Math.Min(b.z, c.z));
                double mxx = Math.Max(a.x, Math.Max(b.x, c.x)), mxy = Math.Max(a.y, Math.Max(b.y, c.y)), mxz = Math.Max(a.z, Math.Max(b.z, c.z));
                double ex = mxx - mnx, ey = mxy - mny, ez = mxz - mnz;
                // (padding from the triangle's own coordinates, as DMeshAABBTree3 pads by its own size and distance from the origin: one far triangle elsewhere must not fatten every box)
                double pad = DMeshAABBTree3.ComputeBoxPadding(new Vector3d(0.5 * (mnx + mxx), 0.5 * (mny + mxy), 0.5 * (mnz + mxz)), new Vector3d(0.5 * ex, 0.5 * ey, 0.5 * ez));
                int pieces = 1;
                double area = mesh.GetTriArea(t);
                if (area > 0 && 2 * (ex * ey + ex * ez + ey * ez) > SplitRatio * area) {
                    double longest = Math.Max(ex, Math.Max(ey, ez));
                    double longestEdge = Math.Max((a - b).Length, Math.Max((b - c).Length, (c - a).Length));
                    double altitude = 2 * area / longestEdge;
                    if (longestEdge > 0 && altitude > 0 && longest > 0)
                        { double want = Math.Ceiling(longest / (4 * altitude)); pieces = want < MaxPieces ? (int)want : MaxPieces; }       // (clamped in double: the cast of a huge value differs between runtimes)
                }
                if (pieces < 2) {
                    if (cnt == tri.Length) { Array.Resize(ref tri, 2 * cnt); Array.Resize(ref box, 12 * cnt); }
                    tri[cnt] = pos; box[6 * cnt] = mnx - pad; box[6 * cnt + 1] = mny - pad; box[6 * cnt + 2] = mnz - pad; box[6 * cnt + 3] = mxx + pad; box[6 * cnt + 4] = mxy + pad; box[6 * cnt + 5] = mxz + pad; ++cnt;
                } else {
                    ++SplitTriangles;
                    int ax = (ex >= ey && ex >= ez) ? 0 : (ey >= ez ? 1 : 2);
                    double amin = ax == 0 ? mnx : ax == 1 ? mny : mnz, aext = ax == 0 ? ex : ax == 1 ? ey : ez;
                    for (int k = 0; k < pieces; ++k) {
                        double plo = k == 0 ? amin : amin + aext * k / pieces, phi = k == pieces - 1 ? amin + aext : amin + aext * (k + 1) / pieces;
                        pmin[0] = pmin[1] = pmin[2] = double.MaxValue; pmax[0] = pmax[1] = pmax[2] = -double.MaxValue;
                        int found = 0;
                        for (int e = 0; e < 3; ++e) {
                            Vector3d u = e == 0 ? a : e == 1 ? b : c, v = e == 0 ? b : e == 1 ? c : a;
                            if (u[ax] >= plo && u[ax] <= phi) { contain(pmin, pmax, u); ++found; }
                            double ua = u[ax], va = v[ax];
                            if (ua != va) {
                                for (int w = 0; w < 2; ++w) {
                                    double p = w == 0 ? plo : phi;
                                    if ((ua - p) * (va - p) < 0) { double s = (p - ua) / (va - ua); contain(pmin, pmax, u + s * (v - u)); ++found; }
                                }
                            }
                        }
                        if (found == 0) { pmin[0] = mnx; pmin[1] = mny; pmin[2] = mnz; pmax[0] = mxx; pmax[1] = mxy; pmax[2] = mxz; }
                        if (cnt == tri.Length) { Array.Resize(ref tri, 2 * cnt); Array.Resize(ref box, 12 * cnt); }
                        tri[cnt] = pos; box[6 * cnt] = pmin[0] - pad; box[6 * cnt + 1] = pmin[1] - pad; box[6 * cnt + 2] = pmin[2] - pad; box[6 * cnt + 3] = pmax[0] + pad; box[6 * cnt + 4] = pmax[1] + pad; box[6 * cnt + 5] = pmax[2] + pad; ++cnt;
                    }
                }
            }
            int m = cnt;
            EntryCount = m;
            if (m == 0) { nodeCount = 0; return; }
            // the tree: every node is split at the median of the centres of its entry boxes on the longest axis of those centres (as the plain tree does), so
            // that a far outlier cannot spoil the order of the others (a Morton order over the bounds did: 248 s instead of 1 s with one triangle at 1e12, review of #3184)
            var cen = new double[3 * m];
            for (int i = 0; i < m; ++i) {
                cen[3 * i] = 0.5 * (box[6 * i] + box[6 * i + 3]); cen[3 * i + 1] = 0.5 * (box[6 * i + 1] + box[6 * i + 4]); cen[3 * i + 2] = 0.5 * (box[6 * i + 2] + box[6 * i + 5]);
            }
            var perm = new int[m];
            for (int i = 0; i < m; ++i) perm[i] = i;
            int nodes = Math.Max(16, m / 2);       // (grown on demand: the midpoint split makes smaller leaves than the median split)
            nodeBox = new double[6 * nodes];
            nodeA = new int[nodes]; nodeB = new int[nodes];
            nodeCount = 0;
            double[] boxArr = box;
            build_node(0, m, perm, cen, boxArr, 0);
            entryTri = new int[m];
            for (int i = 0; i < m; ++i) entryTri[i] = tri[perm[i]];
            if (keepBoxes) {
                entryPosKept = new int[m]; Array.Copy(tri, entryPosKept, m); entryBoxKept = boxArr; entriesOfPos = new Dictionary<int, List<int>>();
                for (int i = 0; i < m; ++i) { if (!entriesOfPos.TryGetValue(entryPosKept[i], out List<int> l)) entriesOfPos[entryPosKept[i]] = l = new List<int>(); l.Add(i); }
            }
        }

        // the entries perm[start..end) of the node, ordered so that the first half is left of the median of the longest axis of their centres
        static void select(int[] perm, double[] cen, int axis, int start, int end, int k)
        {
            int lo = start, hi = end - 1;
            while (lo < hi) {
                double pivot = cen[3 * perm[lo + (hi - lo) / 2] + axis];
                int i = lo, j = hi;
                while (i <= j) {
                    while (cen[3 * perm[i] + axis] < pivot) ++i;
                    while (cen[3 * perm[j] + axis] > pivot) --j;
                    if (i <= j) { int t = perm[i]; perm[i] = perm[j]; perm[j] = t; ++i; --j; }
                }
                if (k <= j) hi = j; else if (k >= i) lo = i; else return;
            }
        }

        int build_node(int start, int end, int[] perm, double[] cen, double[] boxArr, int depth)
        {
            int node = nodeCount++;
            if (node == nodeA.Length) { int g = 2 * nodeA.Length; Array.Resize(ref nodeA, g); Array.Resize(ref nodeB, g); Array.Resize(ref nodeBox, 6 * g); }
            if (end - start <= LeafSize) {
                double mnx = double.MaxValue, mny = double.MaxValue, mnz = double.MaxValue, mxx = -double.MaxValue, mxy = -double.MaxValue, mxz = -double.MaxValue;
                for (int i = start; i < end; ++i) {
                    int e = perm[i];
                    mnx = Math.Min(mnx, boxArr[6 * e]); mny = Math.Min(mny, boxArr[6 * e + 1]); mnz = Math.Min(mnz, boxArr[6 * e + 2]);
                    mxx = Math.Max(mxx, boxArr[6 * e + 3]); mxy = Math.Max(mxy, boxArr[6 * e + 4]); mxz = Math.Max(mxz, boxArr[6 * e + 5]);
                }
                nodeA[node] = -(start + 1); nodeB[node] = end - start;
                nodeBox[6 * node] = mnx; nodeBox[6 * node + 1] = mny; nodeBox[6 * node + 2] = mnz;
                nodeBox[6 * node + 3] = mxx; nodeBox[6 * node + 4] = mxy; nodeBox[6 * node + 5] = mxz;
                return node;
            }
            double[] cmin = { double.MaxValue, double.MaxValue, double.MaxValue }, cmax = { -double.MaxValue, -double.MaxValue, -double.MaxValue };
            for (int i = start; i < end; ++i)
                for (int ax = 0; ax < 3; ++ax) {
                    double v = cen[3 * perm[i] + ax];
                    if (v < cmin[ax]) cmin[ax] = v;
                    if (v > cmax[ax]) cmax[ax] = v;
                }
            int axis = 0; double best = cmax[0] - cmin[0];
            for (int ax = 1; ax < 3; ++ax) if (cmax[ax] - cmin[ax] > best) { best = cmax[ax] - cmin[ax]; axis = ax; }
            int mid;
            double span = cmax[axis] - cmin[axis];
            if (depth < MaxMidpointDepth && span > 0) {
                // the midpoint of the centres on the longest axis (one pass, as the plain tree's default); a side that stays empty (or tiny: a far outlier) falls back to the median
                double cut = 0.5 * (cmin[axis] + cmax[axis]);
                int i = start, j = end - 1;
                while (i <= j) {
                    while (i <= j && cen[3 * perm[i] + axis] < cut) ++i;
                    while (i <= j && cen[3 * perm[j] + axis] >= cut) --j;
                    if (i < j) { int t = perm[i]; perm[i] = perm[j]; perm[j] = t; ++i; --j; }
                }
                mid = i;
                if (mid - start < (end - start) / 8 || end - mid < (end - start) / 8) { mid = start + (end - start) / 2; select(perm, cen, axis, start, end, mid); }
            } else {
                mid = start + (end - start) / 2;
                select(perm, cen, axis, start, end, mid);
            }
            int l = build_node(start, mid, perm, cen, boxArr, depth + 1), r = build_node(mid, end, perm, cen, boxArr, depth + 1);
            nodeA[node] = l; nodeB[node] = r;
            // (the entry boxes are padded: a node is the union of its entries)
            nodeBox[6 * node] = Math.Min(nodeBox[6 * l], nodeBox[6 * r]); nodeBox[6 * node + 1] = Math.Min(nodeBox[6 * l + 1], nodeBox[6 * r + 1]); nodeBox[6 * node + 2] = Math.Min(nodeBox[6 * l + 2], nodeBox[6 * r + 2]);
            nodeBox[6 * node + 3] = Math.Max(nodeBox[6 * l + 3], nodeBox[6 * r + 3]); nodeBox[6 * node + 4] = Math.Max(nodeBox[6 * l + 4], nodeBox[6 * r + 4]); nodeBox[6 * node + 5] = Math.Max(nodeBox[6 * l + 5], nodeBox[6 * r + 5]);
            return node;
        }

        static void contain(double[] mn, double[] mx, Vector3d p)
        {
            for (int i = 0; i < 3; ++i) { if (p[i] < mn[i]) mn[i] = p[i]; if (p[i] > mx[i]) mx[i] = p[i]; }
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
            int tested = 0;
            while (sp > 0) {
                --sp;
                int node = stackNode[sp]; double nt = stackT[sp];
                if (!(nt <= nearest + e)) continue;
                int a = nodeA[node];
                if (a < 0) {
                    int start = -a - 1, count = nodeB[node];
                    for (int i = start; i < start + count; ++i) {
                        int pos = entryTri[i];
                        ++tested;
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
            LeafTests += tested;
            return best;
        }
    }
}
