// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;

namespace gs
{
    public partial class MeshMiteredOffset
    {
        /// <summary>
        /// (tests) true (default): enable certified octree Inward empty proof and certified drop of fully buried
        /// face prisms and convex edge wedges with disjoint 3D cuboid fillers (#2363).
        /// </summary>
        internal bool OctreeCertifiedDropEnabled = true;

        /// <summary> (tests) diagnostics from the last Compute(): dropped prisms, wedges, corners, emitted filler cuboids, Inward empty proof hit, and work counters. </summary>
        internal int OctreeDroppedPrisms;
        internal int OctreeDroppedWedges;
        internal int OctreeDroppedCorners;
        internal int OctreeFillerBoxes;
        internal bool OctreeProvedInwardEmpty;
        internal int OctreeNodesVisited;
        internal int OctreeEmptyProbes;
        internal bool OctreeHitNodeCap;
        internal bool OctreeHitEmptyProbeCap;
        /// <summary> Outward only: no prism top vertex lies within <see cref="OctreeBuriedProbeFraction"/> * d of the surface, so nothing can be buried and no octree was built. </summary>
        internal bool OctreeSkippedNoBuriedCandidate;
        /// <summary> Outward: the octree drops were discarded because fewer than <see cref="OctreeMinDropsPerFiller"/> primitives were dropped per cuboid filler (the fillers cost more than the drops save). </summary>
        internal bool OctreeFellBackNoBenefit;
        /// <summary> The octree drops were discarded because a thin-blade rim corner was lost (#2062). </summary>
        internal bool OctreeFellBackThinRim;

        const double OctreeCertFraction = 0.992;
        const int OctreeMaxFillerDepth = 7;
        /// <summary> Heuristic gate (not a necessary condition; 0.9 is stricter than 0.992): the octree is built only if some prism top vertex is nearer than this fraction of d to the surface (own triangle: exactly d). </summary>
        internal const double OctreeBuriedProbeFraction = 0.9;
        /// <summary>
        /// Benefit rule (heuristic from the #2363 Thingi10K sweep, not a proof): the cuboid fillers cut the arrangement of the
        /// surviving primitives, so in Outward mode fewer than this many dropped prisms/wedges/corners per filler cost more than they save
        /// (500118 Outward 0.035: 8.7 drops per filler, 19.7 s to 35.2 s; 1223674 Outward 0.035: 5 per filler, 14.3 s to 17.7 s).
        /// Applied to Outward only: an Inward offset that drops 34 primitives for 4 fillers (the knob) goes from over the piece budget
        /// to 6 k pieces, and no measured Inward case was slower because of fillers.
        /// </summary>
        internal int OctreeMinDropsPerFiller = 10;
        const int OctreeMaxEmptyDepth = 11;
        const int OctreeMaxNodes = 65536;
        const int OctreeMaxEmptyProbes = 65536;

        internal enum OctCellState : byte
        {
            Internal = 0,
            CoveredEmit = 1,
            CoveredNoEmit = 2,
            Uncovered = 3
        }

        internal sealed class CertifiedOctNode
        {
            public Vector3d Min, Max;
            public int Ix, Iy, Iz, Depth;
            public OctCellState State;
            public CertifiedOctNode[] Kids;
            public bool Used;
        }

        internal sealed class CertifiedOctree
        {
            public CertifiedOctNode Root;
            public Vector3d RootMin;
            public Vector3d RootMax;
            public double RootSize;
            public int MaxDepth;
            public int NodeCount;
            public bool ProvedInwardEmpty;
        }

        /// <summary>
        /// Exact bottom-up AABB hierarchy over the closed input mesh triangles. Every node stores exact
        /// Math.Min / Math.Max bounds of its leaf triangle vertices (zero arithmetic, zero rounding error),
        /// allowing certified triangle-vs-box disjointness tests when combined with
        /// <see cref="CertifiedPointMeshDistance.plane_lower_squared_exceeds"/>.
        /// </summary>
        internal sealed class ExactSurfaceBvh
        {
            struct FlatNode
            {
                public double MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
                public int Left;   // internal: left child index; leaf: start index in tris
                public int Right;  // internal: right child index (>= 0); leaf: -count (< 0)
            }

            struct FlatTri
            {
                public Vector3d A, B, C;
                public double MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
            }

            readonly FlatNode[] nodes;
            readonly FlatTri[] tris;

            ExactSurfaceBvh(FlatNode[] nodes, FlatTri[] tris)
            {
                this.nodes = nodes;
                this.tris = tris;
            }

            public static ExactSurfaceBvh Build(DMesh3 mesh)
            {
                int nt = mesh.TriangleCount;
                if (nt == 0)
                    return null;
                var raw = new FlatTri[nt];
                int k = 0;
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i f = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(f.a);
                    Vector3d b = mesh.GetVertex(f.b);
                    Vector3d c = mesh.GetVertex(f.c);
                    if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
                        return null;
                    raw[k++] = new FlatTri {
                        A = a, B = b, C = c,
                        MinX = Math.Min(a.x, Math.Min(b.x, c.x)),
                        MaxX = Math.Max(a.x, Math.Max(b.x, c.x)),
                        MinY = Math.Min(a.y, Math.Min(b.y, c.y)),
                        MaxY = Math.Max(a.y, Math.Max(b.y, c.y)),
                        MinZ = Math.Min(a.z, Math.Min(b.z, c.z)),
                        MaxZ = Math.Max(a.z, Math.Max(b.z, c.z))
                    };
                }
                var nodeList = new List<FlatNode>(Math.Max(1, k));
                build_recursive(raw, 0, k, 0, nodeList);
                return new ExactSurfaceBvh(nodeList.ToArray(), raw);
            }

            static int build_recursive(FlatTri[] arr, int start, int count, int depth, List<FlatNode> nodeList)
            {
                double minX = arr[start].MinX, maxX = arr[start].MaxX;
                double minY = arr[start].MinY, maxY = arr[start].MaxY;
                double minZ = arr[start].MinZ, maxZ = arr[start].MaxZ;
                for (int i = start + 1; i < start + count; ++i) {
                    if (arr[i].MinX < minX) minX = arr[i].MinX;
                    if (arr[i].MaxX > maxX) maxX = arr[i].MaxX;
                    if (arr[i].MinY < minY) minY = arr[i].MinY;
                    if (arr[i].MaxY > maxY) maxY = arr[i].MaxY;
                    if (arr[i].MinZ < minZ) minZ = arr[i].MinZ;
                    if (arr[i].MaxZ > maxZ) maxZ = arr[i].MaxZ;
                }

                int myIdx = nodeList.Count;
                nodeList.Add(default(FlatNode));

                if (count <= 4) {
                    nodeList[myIdx] = new FlatNode {
                        MinX = minX, MaxX = maxX, MinY = minY, MaxY = maxY, MinZ = minZ, MaxZ = maxZ,
                        Left = start, Right = -count
                    };
                    return myIdx;
                }

                double sx = maxX - minX, sy = maxY - minY, sz = maxZ - minZ;
                int axis = (sx >= sy && sx >= sz) ? 0 : (sy >= sz ? 1 : 2);
                double midSum = axis == 0 ? (minX + maxX) : (axis == 1 ? (minY + maxY) : (minZ + maxZ));

                int lo = start, hi = start + count - 1;
                while (lo <= hi) {
                    double key = axis == 0 ? (arr[lo].MinX + arr[lo].MaxX)
                               : (axis == 1 ? (arr[lo].MinY + arr[lo].MaxY) : (arr[lo].MinZ + arr[lo].MaxZ));
                    if (key < midSum) {
                        lo++;
                    } else {
                        FlatTri tmp = arr[lo]; arr[lo] = arr[hi]; arr[hi] = tmp;
                        hi--;
                    }
                }
                int leftCount = lo - start;
                // Fall back to a balanced split when spatial midpoint partitioning is skewed (or past depth 40),
                // guaranteeing O(n log n) build and tree depth < 64 for BoxDisjointFromSurface's fixed stack.
                int minSide = Math.Max(1, count >> 3);
                if (leftCount < minSide || leftCount > count - minSide || depth >= 40)
                    leftCount = count >> 1;

                int leftNode = build_recursive(arr, start, leftCount, depth + 1, nodeList);
                int rightNode = build_recursive(arr, start + leftCount, count - leftCount, depth + 1, nodeList);
                nodeList[myIdx] = new FlatNode {
                    MinX = minX, MaxX = maxX, MinY = minY, MaxY = maxY, MinZ = minZ, MaxZ = maxZ,
                    Left = leftNode, Right = rightNode
                };
                return myIdx;
            }

            /// <summary>
            /// Certified disjointness proof: returns true only if every triangle of the mesh is provably
            /// disjoint from the closed box [bMin, bMax] via exact AABB separation, certified supporting-plane
            /// distance (<see cref="CertifiedPointMeshDistance.plane_lower_squared_exceeds"/>), or an
            /// <see cref="ExactInterval"/>-certified separating axis (triangle normal + 9 edge x coordinate axes).
            /// Fails closed (returns false) on any ambiguity or stack overflow.
            /// </summary>
            public bool BoxDisjointFromSurface(Vector3d bMin, Vector3d bMax, Vector3d c, double rBSqHi)
            {
                if (nodes == null || nodes.Length == 0 || !MathUtil.IsFinite(rBSqHi) || !(rBSqHi >= 0.0)
                    || !bMin.IsFinite || !bMax.IsFinite || !c.IsFinite
                    || bMin.x > bMax.x || bMin.y > bMax.y || bMin.z > bMax.z)
                    return false;
                var stack = new int[64];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    FlatNode n = nodes[stack[--sp]];
                    if (bMax.x < n.MinX || bMin.x > n.MaxX
                        || bMax.y < n.MinY || bMin.y > n.MaxY
                        || bMax.z < n.MinZ || bMin.z > n.MaxZ)
                        continue;
                    if (n.Right < 0) {
                        int end = n.Left - n.Right;
                        for (int i = n.Left; i < end; ++i) {
                            FlatTri t = tris[i];
                            if (bMax.x < t.MinX || bMin.x > t.MaxX
                                || bMax.y < t.MinY || bMin.y > t.MaxY
                                || bMax.z < t.MinZ || bMin.z > t.MaxZ)
                                continue;
                            if (CertifiedPointMeshDistance.plane_lower_squared_exceeds(t.A, t.B, t.C, c, rBSqHi))
                                continue;
                            if (triangle_strictly_separated_from_box(t.A, t.B, t.C, bMin, bMax))
                                continue;
                            return false;
                        }
                    } else {
                        if (sp + 2 > stack.Length)
                            return false; // fail closed
                        stack[sp++] = n.Right;
                        stack[sp++] = n.Left;
                    }
                }
                return true;
            }

            static bool separated_on_axis_3d(double nx, double ny, double nz,
                Vector3d a, Vector3d b, Vector3d c, Vector3d bMin, Vector3d bMax)
            {
                if (!MathUtil.IsFinite(nx) || !MathUtil.IsFinite(ny) || !MathUtil.IsFinite(nz))
                    return false;
                ExactInterval inx = ExactInterval.Of(nx), iny = ExactInterval.Of(ny), inz = ExactInterval.Of(nz);
                ExactInterval ia = inx * ExactInterval.Of(a.x) + iny * ExactInterval.Of(a.y) + inz * ExactInterval.Of(a.z);
                ExactInterval ib = inx * ExactInterval.Of(b.x) + iny * ExactInterval.Of(b.y) + inz * ExactInterval.Of(b.z);
                ExactInterval ic = inx * ExactInterval.Of(c.x) + iny * ExactInterval.Of(c.y) + inz * ExactInterval.Of(c.z);
                double tLo = Math.Min(ia.Lo, Math.Min(ib.Lo, ic.Lo));
                double tHi = Math.Max(ia.Hi, Math.Max(ib.Hi, ic.Hi));

                double lx = nx >= 0.0 ? bMin.x : bMax.x, hx = nx >= 0.0 ? bMax.x : bMin.x;
                double ly = ny >= 0.0 ? bMin.y : bMax.y, hy = ny >= 0.0 ? bMax.y : bMin.y;
                double lz = nz >= 0.0 ? bMin.z : bMax.z, hz = nz >= 0.0 ? bMax.z : bMin.z;
                ExactInterval bLo = inx * ExactInterval.Of(lx) + iny * ExactInterval.Of(ly) + inz * ExactInterval.Of(lz);
                ExactInterval bHi = inx * ExactInterval.Of(hx) + iny * ExactInterval.Of(hy) + inz * ExactInterval.Of(hz);
                return tHi < bLo.Lo || tLo > bHi.Hi;
            }

            static bool separated_on_axis_2d(double n0, double n1,
                double a0, double a1, double b0, double b1, double c0, double c1,
                double min0, double max0, double min1, double max1)
            {
                if (!MathUtil.IsFinite(n0) || !MathUtil.IsFinite(n1))
                    return false;
                ExactInterval in0 = ExactInterval.Of(n0), in1 = ExactInterval.Of(n1);
                ExactInterval ia = in0 * ExactInterval.Of(a0) + in1 * ExactInterval.Of(a1);
                ExactInterval ib = in0 * ExactInterval.Of(b0) + in1 * ExactInterval.Of(b1);
                ExactInterval ic = in0 * ExactInterval.Of(c0) + in1 * ExactInterval.Of(c1);
                double tLo = Math.Min(ia.Lo, Math.Min(ib.Lo, ic.Lo));
                double tHi = Math.Max(ia.Hi, Math.Max(ib.Hi, ic.Hi));

                double l0 = n0 >= 0.0 ? min0 : max0, h0 = n0 >= 0.0 ? max0 : min0;
                double l1 = n1 >= 0.0 ? min1 : max1, h1 = n1 >= 0.0 ? max1 : min1;
                ExactInterval bLo = in0 * ExactInterval.Of(l0) + in1 * ExactInterval.Of(l1);
                ExactInterval bHi = in0 * ExactInterval.Of(h0) + in1 * ExactInterval.Of(h1);
                return tHi < bLo.Lo || tLo > bHi.Hi;
            }

            internal static bool triangle_strictly_separated_from_box(Vector3d a, Vector3d b, Vector3d c,
                Vector3d bMin, Vector3d bMax)
            {
                Vector3d e0 = b - a;
                Vector3d e1 = c - b;
                Vector3d e2 = a - c;
                // Face normal axis
                Vector3d fn = e0.Cross(c - a);
                if (separated_on_axis_3d(fn.x, fn.y, fn.z, a, b, c, bMin, bMax))
                    return true;
                // 9 edge x coordinate-axis separating directions:
                // e x X = (0, e.z, -e.y), e x Y = (-e.z, 0, e.x), e x Z = (e.y, -e.x, 0)
                for (int ei = 0; ei < 3; ++ei) {
                    Vector3d e = ei == 0 ? e0 : (ei == 1 ? e1 : e2);
                    if (separated_on_axis_2d(e.z, -e.y, a.y, a.z, b.y, b.z, c.y, c.z, bMin.y, bMax.y, bMin.z, bMax.z))
                        return true;
                    if (separated_on_axis_2d(-e.z, e.x, a.x, a.z, b.x, b.z, c.x, c.z, bMin.x, bMax.x, bMin.z, bMax.z))
                        return true;
                    if (separated_on_axis_2d(e.y, -e.x, a.x, a.y, b.x, b.y, c.x, c.y, bMin.x, bMax.x, bMin.y, bMax.y))
                        return true;
                }
                return false;
            }
        }

        /// <summary>
        /// Certified interval upper bound of exact Euclidean distance from <paramref name="c"/> to triangle
        /// (<paramref name="v0"/>, <paramref name="v1"/>, <paramref name="v2"/>), evaluated at a valid convex
        /// combination derived from <paramref name="bary"/>. Guaranteed &gt;= exact dist(c, T); returns +infinity on
        /// overflow or non-finite input.
        /// </summary>
        internal static double CertifiedPointTriangleDistUpper(Vector3d c, Vector3d v0, Vector3d v1, Vector3d v2, Vector3d bary)
        {
            double w0 = bary.x > 0.0 && MathUtil.IsFinite(bary.x) ? bary.x : 0.0;
            double w1 = bary.y > 0.0 && MathUtil.IsFinite(bary.y) ? bary.y : 0.0;
            double w2 = bary.z > 0.0 && MathUtil.IsFinite(bary.z) ? bary.z : 0.0;
            if (!(w0 + w1 + w2 > 0.0)) {
                w0 = 1.0; w1 = 0.0; w2 = 0.0;
            }

            ExactInterval iw0 = ExactInterval.Of(w0);
            ExactInterval iw1 = ExactInterval.Of(w1);
            ExactInterval iw2 = ExactInterval.Of(w2);
            ExactInterval iSum = iw0 + iw1 + iw2;
            if (!(iSum.Lo > 0.0))
                return double.PositiveInfinity;

            ExactInterval dx = (iw0 * (ExactInterval.Of(v0.x) - ExactInterval.Of(c.x))
                              + iw1 * (ExactInterval.Of(v1.x) - ExactInterval.Of(c.x))
                              + iw2 * (ExactInterval.Of(v2.x) - ExactInterval.Of(c.x))) / iSum;
            ExactInterval dy = (iw0 * (ExactInterval.Of(v0.y) - ExactInterval.Of(c.y))
                              + iw1 * (ExactInterval.Of(v1.y) - ExactInterval.Of(c.y))
                              + iw2 * (ExactInterval.Of(v2.y) - ExactInterval.Of(c.y))) / iSum;
            ExactInterval dz = (iw0 * (ExactInterval.Of(v0.z) - ExactInterval.Of(c.z))
                              + iw1 * (ExactInterval.Of(v1.z) - ExactInterval.Of(c.z))
                              + iw2 * (ExactInterval.Of(v2.z) - ExactInterval.Of(c.z))) / iSum;

            ExactInterval d2 = ExactInterval.Square(dx) + ExactInterval.Square(dy) + ExactInterval.Square(dz);
            return ExactInterval.Sqrt(d2).Hi;
        }

        static double interval_max_abs(ExactInterval a)
        {
            return Math.Max(Math.Abs(a.Lo), Math.Abs(a.Hi));
        }

        /// <summary>
        /// Computes the box center <paramref name="c"/> and certified interval upper bounds
        /// <paramref name="rBHi"/> &gt;= max_{x in box} ||x - c|| and
        /// <paramref name="rBSqHi"/> &gt;= max_{x in box} ||x - c||^2.
        /// </summary>
        internal static void CertifiedBoxCenterAndRadiusHi(Vector3d min, Vector3d max,
            out Vector3d c, out double rBHi, out double rBSqHi)
        {
            c = new Vector3d(0.5 * (min.x + max.x), 0.5 * (min.y + max.y), 0.5 * (min.z + max.z));
            double mx = Math.Max(interval_max_abs(ExactInterval.Of(max.x) - ExactInterval.Of(c.x)),
                                 interval_max_abs(ExactInterval.Of(c.x) - ExactInterval.Of(min.x)));
            double my = Math.Max(interval_max_abs(ExactInterval.Of(max.y) - ExactInterval.Of(c.y)),
                                 interval_max_abs(ExactInterval.Of(c.y) - ExactInterval.Of(min.y)));
            double mz = Math.Max(interval_max_abs(ExactInterval.Of(max.z) - ExactInterval.Of(c.z)),
                                 interval_max_abs(ExactInterval.Of(c.z) - ExactInterval.Of(min.z)));
            ExactInterval r2 = ExactInterval.Square(ExactInterval.Of(mx))
                             + ExactInterval.Square(ExactInterval.Of(my))
                             + ExactInterval.Square(ExactInterval.Of(mz));
            rBSqHi = r2.Hi;
            rBHi = ExactInterval.Sqrt(r2).Hi;
        }

        static bool box_intersects_box(Vector3d aMin, Vector3d aMax, Vector3d bMin, Vector3d bMax)
        {
            return aMin.x <= bMax.x && aMax.x >= bMin.x
                && aMin.y <= bMax.y && aMax.y >= bMin.y
                && aMin.z <= bMax.z && aMax.z >= bMin.z;
        }

        static bool box_inside_box(Vector3d innerMin, Vector3d innerMax, Vector3d outerMin, Vector3d outerMax)
        {
            return innerMin.x >= outerMin.x && innerMax.x <= outerMax.x
                && innerMin.y >= outerMin.y && innerMax.y <= outerMax.y
                && innerMin.z >= outerMin.z && innerMax.z <= outerMax.z;
        }

        /// <summary>
        /// Certified interval upper bound rhsHi &gt;= max_{v in verts} (n . v), guaranteeing the closed
        /// half-space { x : n . x &lt;= rhsHi } contains conv(verts) in exact real arithmetic.
        /// </summary>
        internal static double CertifiedPlaneRhsHi(Vector3d n, Vector3d[] verts, int vertCount)
        {
            ExactInterval nx = ExactInterval.Of(n.x), ny = ExactInterval.Of(n.y), nz = ExactInterval.Of(n.z);
            double rhsHi = double.NegativeInfinity;
            for (int i = 0; i < vertCount; ++i) {
                Vector3d v = verts[i];
                ExactInterval d = nx * ExactInterval.Of(v.x) + ny * ExactInterval.Of(v.y) + nz * ExactInterval.Of(v.z);
                if (d.Hi > rhsHi) rhsHi = d.Hi;
            }
            return rhsHi;
        }

        /// <summary>
        /// Certified separating-plane test: returns true only if the closed box [bMin, bMax] lies strictly on
        /// the positive side (n . x &gt; rhsHi &gt;= max_{p in P} n . p) of at least one plane, proving
        /// box \cap P = \emptyset in exact real arithmetic via <see cref="ExactInterval"/>.
        /// </summary>
        internal static bool BoxStrictlySeparatedByPlanes(Vector3d bMin, Vector3d bMax,
            (Vector3d n, double rhsHi)[] planes, int planeCount)
        {
            if (planes == null || !bMin.IsFinite || !bMax.IsFinite
                || bMin.x > bMax.x || bMin.y > bMax.y || bMin.z > bMax.z)
                return false;
            for (int i = 0; i < planeCount; ++i) {
                Vector3d n = planes[i].n;
                double cx = n.x >= 0.0 ? bMin.x : bMax.x;
                double cy = n.y >= 0.0 ? bMin.y : bMax.y;
                double cz = n.z >= 0.0 ? bMin.z : bMax.z;
                ExactInterval minDot = ExactInterval.Of(n.x) * ExactInterval.Of(cx)
                                     + ExactInterval.Of(n.y) * ExactInterval.Of(cy)
                                     + ExactInterval.Of(n.z) * ExactInterval.Of(cz);
                if (minDot.Lo > planes[i].rhsHi)
                    return true;
            }
            return false;
        }

        static bool is_poly_covered_by_octree(CertifiedOctNode node, Vector3d pMin, Vector3d pMax,
            (Vector3d n, double rhsHi)[] planes, int planeCount)
        {
            if (!box_intersects_box(node.Min, node.Max, pMin, pMax))
                return true;
            if (planeCount > 0 && BoxStrictlySeparatedByPlanes(node.Min, node.Max, planes, planeCount))
                return true;
            if (node.State == OctCellState.CoveredEmit || node.State == OctCellState.CoveredNoEmit)
                return true;
            if (node.State == OctCellState.Uncovered)
                return false;
            for (int i = 0; i < 8; ++i) {
                if (!is_poly_covered_by_octree(node.Kids[i], pMin, pMax, planes, planeCount))
                    return false;
            }
            return true;
        }

        static void mark_octree_used(CertifiedOctNode node, Vector3d pMin, Vector3d pMax,
            (Vector3d n, double rhsHi)[] planes, int planeCount)
        {
            if (!box_intersects_box(node.Min, node.Max, pMin, pMax))
                return;
            if (planeCount > 0 && BoxStrictlySeparatedByPlanes(node.Min, node.Max, planes, planeCount))
                return;
            if (node.State == OctCellState.CoveredEmit) {
                node.Used = true;
                return;
            }
            if (node.State != OctCellState.Internal)
                return;
            for (int i = 0; i < 8; ++i)
                mark_octree_used(node.Kids[i], pMin, pMax, planes, planeCount);
        }

        static void add_certified_plane(Vector3d n, Vector3d[] verts, int vertCount,
            (Vector3d n, double rhsHi)[] planes, ref int planeCount)
        {
            if (planeCount >= planes.Length || !n.IsFinite)
                return;
            if (n.x == 0.0 && n.y == 0.0 && n.z == 0.0)
                return;
            double rhsHi = CertifiedPlaneRhsHi(n, verts, vertCount);
            if (MathUtil.IsFinite(rhsHi))
                planes[planeCount++] = (n, rhsHi);
        }

        /// <summary>
        /// True when <see cref="append_prism"/> would emit this prism as a strictly positive polyhedron. A prism that is not
        /// (a folded sliver, a failed bottom cap) must go through append_prism unchanged so that its failure or its
        /// nonPositivePolyhedron flag (the two-mesh fallback) is never hidden by a drop.
        /// </summary>
        static bool prism_is_strictly_positive(Vector3d a0, Vector3d b0, Vector3d c0, Vector3d a1, Vector3d b1, Vector3d c1,
            int idA, int idB, int idC)
        {
            var scratch = new DMesh3();
            bool nonPositive = false;
            return append_prism(scratch, a0, b0, c0, a1, b1, c1, idA, idB, idC, ref nonPositive) && !nonPositive;
        }

        /// <summary>
        /// Drops a prism (both the Outward and the Inward prism go through here, so the guard cannot differ between them) only if
        /// <see cref="append_prism"/> would have emitted it as a strictly positive polyhedron and the octree covers it.
        /// </summary>
        static bool try_drop_positive_prism_by_octree(CertifiedOctree oct, Vector3d a0, Vector3d b0, Vector3d c0,
            Vector3d a1, Vector3d b1, Vector3d c1, int idA, int idB, int idC, Vector3d faceN)
        {
            return prism_is_strictly_positive(a0, b0, c0, a1, b1, c1, idA, idB, idC)
                && try_drop_prism_by_octree(oct, a0, b0, c0, a1, b1, c1, faceN);
        }

        /// <summary>
        /// Certified coverage check and octree cell marking for a 6-vertex triangular offset prism.
        /// Uses the exact emitted prism vertices (including per-patch plane shifts).
        /// </summary>
        static bool try_drop_prism_by_octree(CertifiedOctree oct,
            Vector3d a0, Vector3d b0, Vector3d c0, Vector3d a1, Vector3d b1, Vector3d c1, Vector3d faceN)
        {
            if (oct == null || oct.Root == null)
                return false;
            if (!a0.IsFinite || !b0.IsFinite || !c0.IsFinite || !a1.IsFinite || !b1.IsFinite || !c1.IsFinite)
                return false;

            var verts = new Vector3d[6] { a0, b0, c0, a1, b1, c1 };
            var box = new AxisAlignedBox3d(a0);
            for (int i = 1; i < 6; ++i) box.Contain(verts[i]);
            if (!box_inside_box(box.Min, box.Max, oct.RootMin, oct.RootMax))
                return false;

            var planes = new (Vector3d n, double rhsHi)[5];
            int pc = 0;
            add_certified_plane(faceN, verts, 6, planes, ref pc);
            add_certified_plane(-faceN, verts, 6, planes, ref pc);

            Vector3d cent = (a0 + b0 + c0) * (1.0 / 3.0);
            void add_side(Vector3d p0, Vector3d p1)
            {
                Vector3d sn = (p1 - p0).Cross(faceN);
                if (sn.Dot(cent - p0) > 0.0) sn = -sn;
                add_certified_plane(sn, verts, 6, planes, ref pc);
            }
            add_side(a0, b0);
            add_side(b0, c0);
            add_side(c0, a0);

            if (!is_poly_covered_by_octree(oct.Root, box.Min, box.Max, planes, pc))
                return false;
            mark_octree_used(oct.Root, box.Min, box.Max, planes, pc);
            return true;
        }

        /// <summary>
        /// Certified coverage check and octree cell marking for an unclipped extruded edge wedge with exact
        /// end-cap vertices <paramref name="ptsA"/> and <paramref name="ptsB"/> (including miter/bevel profile
        /// and per-patch plane shifts).
        /// </summary>
        internal static bool try_drop_wedge_prism_by_octree(CertifiedOctree oct, Vector3d[] ptsA, Vector3d[] ptsB)
        {
            if (oct == null || oct.Root == null || ptsA == null || ptsB == null || ptsA.Length != ptsB.Length || ptsA.Length < 3)
                return false;
            int k = ptsA.Length;
            int nv = 2 * k;
            var verts = new Vector3d[nv];
            var box = new AxisAlignedBox3d(ptsA[0]);
            Vector3d centA = Vector3d.Zero;
            for (int i = 0; i < k; ++i) {
                if (!ptsA[i].IsFinite || !ptsB[i].IsFinite)
                    return false;
                verts[i] = ptsA[i];
                verts[k + i] = ptsB[i];
                box.Contain(ptsA[i]);
                box.Contain(ptsB[i]);
                centA += ptsA[i];
            }
            if (!box_inside_box(box.Min, box.Max, oct.RootMin, oct.RootMax))
                return false;
            centA /= k;

            Vector3d eVec = ptsB[0] - ptsA[0];
            var planes = new (Vector3d n, double rhsHi)[k + 2];
            int pc = 0;
            add_certified_plane(eVec, verts, nv, planes, ref pc);
            add_certified_plane(-eVec, verts, nv, planes, ref pc);
            for (int i = 0; i < k; ++i) {
                int j = (i + 1) % k;
                Vector3d sn = (ptsA[j] - ptsA[i]).Cross(eVec);
                if (sn.Dot(centA - ptsA[i]) > 0.0) sn = -sn;
                add_certified_plane(sn, verts, nv, planes, ref pc);
            }

            if (!is_poly_covered_by_octree(oct.Root, box.Min, box.Max, planes, pc))
                return false;
            mark_octree_used(oct.Root, box.Min, box.Max, planes, pc);
            return true;
        }

        /// <summary>
        /// Certified coverage check and octree cell marking for an emitted <see cref="ConvexPolyhedron"/>
        /// (endpoint-clipped wedge or clipped vertex corner) transformed by <paramref name="origin"/> +
        /// <paramref name="scale"/> * v. Uses only vertices actually referenced by the clipped faces.
        /// </summary>
        static bool try_drop_convex_poly_by_octree(CertifiedOctree oct, ConvexPolyhedron poly, Vector3d origin, double scale)
        {
            if (oct == null || oct.Root == null || poly == null || poly.Faces == null || poly.Faces.Count < 4)
                return false;

            bool identity = scale == 1.0 && origin == Vector3d.Zero;
            var mapped = new Vector3d[poly.Verts.Count];
            var usedMask = new bool[poly.Verts.Count];
            var activeVerts = new List<Vector3d>(poly.Verts.Count);
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            Vector3d cent = Vector3d.Zero;
            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                var face = poly.Faces[fi];
                for (int i = 0; i < face.Count; ++i) {
                    int vi = face[i];
                    if (vi < 0 || vi >= usedMask.Length)
                        return false;
                    if (usedMask[vi])
                        continue;
                    usedMask[vi] = true;
                    Vector3d p = identity ? poly.Verts[vi] : origin + scale * poly.Verts[vi];
                    if (!p.IsFinite)
                        return false;
                    mapped[vi] = p;
                    activeVerts.Add(p);
                    box.Contain(p);
                    cent += p;
                }
            }
            if (activeVerts.Count < 4)
                return false;
            if (!box_inside_box(box.Min, box.Max, oct.RootMin, oct.RootMax))
                return false;
            cent /= activeVerts.Count;

            Vector3d[] vertArr = activeVerts.ToArray();
            var planes = new (Vector3d n, double rhsHi)[poly.Faces.Count];
            int pc = 0;
            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                var face = poly.Faces[fi];
                if (face.Count < 3) continue;
                Vector3d v0 = mapped[face[0]];
                Vector3d n = Vector3d.Zero;
                for (int i = 1; i < face.Count - 1; ++i)
                    n += (mapped[face[i]] - v0).Cross(mapped[face[i + 1]] - v0);
                if (n.Dot(cent - v0) > 0.0) n = -n;
                add_certified_plane(n, vertArr, vertArr.Length, planes, ref pc);
            }

            if (!is_poly_covered_by_octree(oct.Root, box.Min, box.Max, planes, pc))
                return false;
            mark_octree_used(oct.Root, box.Min, box.Max, planes, pc);
            return true;
        }

        /// <summary>
        /// Certified coverage check and octree cell marking for a validated C1 strictly-convex corner cell.
        /// </summary>
        static bool try_drop_c1_corner_by_octree(CertifiedOctree oct, List<Vector3d> snapWorkCoords,
            List<(List<int> loop, byte kind)> cleanedLoops)
        {
            if (oct == null || oct.Root == null || snapWorkCoords == null || snapWorkCoords.Count < 4 || cleanedLoops == null || cleanedLoops.Count < 4)
                return false;

            int nv = snapWorkCoords.Count;
            var vertArr = new Vector3d[nv];
            var box = new AxisAlignedBox3d(snapWorkCoords[0]);
            Vector3d cent = Vector3d.Zero;
            for (int i = 0; i < nv; ++i) {
                Vector3d p = snapWorkCoords[i];
                if (!p.IsFinite)
                    return false;
                vertArr[i] = p;
                box.Contain(p);
                cent += p;
            }
            if (!box_inside_box(box.Min, box.Max, oct.RootMin, oct.RootMax))
                return false;
            cent /= nv;

            var planes = new (Vector3d n, double rhsHi)[cleanedLoops.Count];
            int pc = 0;
            for (int fi = 0; fi < cleanedLoops.Count; ++fi) {
                var loop = cleanedLoops[fi].loop;
                if (loop.Count < 3) continue;
                Vector3d v0 = vertArr[loop[0]];
                Vector3d n = Vector3d.Zero;
                for (int i = 1; i < loop.Count - 1; ++i)
                    n += (vertArr[loop[i]] - v0).Cross(vertArr[loop[i + 1]] - v0);
                if (n.Dot(cent - v0) > 0.0) n = -n;
                add_certified_plane(n, vertArr, nv, planes, ref pc);
            }

            if (!is_poly_covered_by_octree(oct.Root, box.Min, box.Max, planes, pc))
                return false;
            mark_octree_used(oct.Root, box.Min, box.Max, planes, pc);
            return true;
        }

        /// <summary>
        /// Cheap heuristic gate for Outward prism drops (not a necessary condition): a prism lies inside B(dM, 0.992 d) only if its offset
        /// vertices do, and a vertex of the own offset face is at distance d from the surface unless another part of the
        /// surface is nearer. The gate asks for less than 0.9 d, which is stricter than 0.992 d, and a prism can also be covered by
        /// cells deep inside M or in free space (CoveredNoEmit), so a prism with all vertices between 0.9 d and 0.992 d is missed.
        /// A miss only skips the optimisation (the result is the path without drops), it never changes a result.
        /// </summary>
        static bool any_prism_top_near_surface(DMesh3 workMesh, DMeshAABBTree3 tree, double dWork)
        {
            double lim = OctreeBuriedProbeFraction * dWork;
            double limSq = lim * lim;
            foreach (int tid in workMesh.TriangleIndices()) {
                Index3i f = workMesh.GetTriangle(tid);
                Vector3d n = workMesh.GetTriNormal(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = workMesh.GetVertex(f[k]) + dWork * n;
                    int near = tree.FindNearestTriangle(p, out double dsq);
                    if (near != DMesh3.InvalidID && dsq < limSq)
                        return true;
                }
            }
            return false;
        }

        /// <summary>
        /// Builds the 2^k-exact certified octree in the normalized work frame for a closed input mesh.
        /// Every <see cref="OctCellState.CoveredEmit"/> cell is certified via <see cref="ExactInterval"/> to lie
        /// strictly inside B(\partial M, <see cref="OctreeCertFraction"/> * dWork).
        /// Every <see cref="OctCellState.CoveredNoEmit"/> cell is certified disjoint from \partial M via exact
        /// bottom-up AABBs + <see cref="CertifiedPointMeshDistance.plane_lower_squared_exceeds"/> and classified
        /// with exact integer winding via <see cref="ExactWindingCache"/> (aborts cleanly if winding is outside {0, 1}).
        /// In Inward mode, runs a targeted deep branch-and-bound empty proof up to depth <see cref="OctreeMaxEmptyDepth"/>.
        /// </summary>
        internal CertifiedOctree build_certified_octree(DMesh3 workMesh, double dWork, bool isOutward, bool recordDropStats = true)
        {
            if (workMesh == null || workMesh.TriangleCount == 0 || !(dWork > 0.0) || !MathUtil.IsFinite(dWork))
                return null;

            AxisAlignedBox3d meshBounds = workMesh.CachedBounds;
            double diag = safe_diag(meshBounds);
            if (!(dWork >= 1e-3 * diag) || !MathUtil.IsFinite(diag))
                return null;

            AxisAlignedBox3d region = meshBounds;
            region.Expand(dWork * 1.125);
            double maxAbs = max_abs_coord(region);
            if (!(maxAbs > 0.0) || !MathUtil.IsFinite(maxAbs))
                return null;
            int rootExp = pow2_exp(maxAbs) + 1;
            if (rootExp > 1000)
                return null;
            double rootHalf = ExactPoint3.ScaleB(1.0, rootExp);
            double rootSize = 2.0 * rootHalf;
            if (!MathUtil.IsFinite(rootSize) || !(rootSize > 0.0))
                return null;

            int maxDepth = 0;
            double leafSize = rootSize;
            while (maxDepth < OctreeMaxFillerDepth && leafSize > 0.35 * dWork) {
                leafSize *= 0.5;
                maxDepth++;
            }
            if (maxDepth < 2) maxDepth = 2;
            leafSize = rootSize / (1 << maxDepth);

            double certLimit = OctreeCertFraction * dWork;
            // In Outward mode (no Inward empty proof), skip building spatial trees entirely if even the finest
            // depth-7 cell half-diagonal already exceeds certLimit so zero cells could ever certify CoveredEmit.
            if (isOutward && 0.8660254037844387 * leafSize >= certLimit)
                return null;

            var aabbTree = new DMeshAABBTree3(workMesh, autoBuild: true);
            if (isOutward && !any_prism_top_near_surface(workMesh, aabbTree, dWork)) {
                if (recordDropStats)
                    OctreeSkippedNoBuriedCandidate = true;
                return null;
            }
            ExactWindingCache exactWinding = aabbTree.GetExactWindingCache();
            if (exactWinding == null || exactWinding.BoundaryCount != 0)
                return null;

            ExactSurfaceBvh exactBvh = ExactSurfaceBvh.Build(workMesh);
            if (exactBvh == null)
                return null;

            int nodeCount = 0;
            bool hitNodeCap = false;
            bool aborted = false;

            bool cell_strictly_within_offset(Vector3d c, double rBHi, out double approxDelta)
            {
                approxDelta = double.PositiveInfinity;
                int nearTid = aabbTree.FindNearestTriangle(c, out double dsq);
                if (nearTid == DMesh3.InvalidID || !(dsq >= 0.0) || !MathUtil.IsFinite(dsq))
                    return false;
                approxDelta = Math.Sqrt(dsq);
                if (approxDelta + rBHi > dWork)
                    return false;

                Index3i f = workMesh.GetTriangle(nearTid);
                Vector3d v0 = workMesh.GetVertex(f.a);
                Vector3d v1 = workMesh.GetVertex(f.b);
                Vector3d v2 = workMesh.GetVertex(f.c);
                var dp = new DistPoint3Triangle3(c, new Triangle3d(v0, v1, v2)).Compute();
                double deltaHi = CertifiedPointTriangleDistUpper(c, v0, v1, v2, dp.TriangleBaryCoords);
                double totalHi = ExactInterval.Up(deltaHi + rBHi);
                return totalHi <= certLimit && totalHi < dWork;
            }

            CertifiedOctNode build_node(Vector3d min, Vector3d max, int ix, int iy, int iz, int depth)
            {
                nodeCount++;
                var node = new CertifiedOctNode { Min = min, Max = max, Ix = ix, Iy = iy, Iz = iz, Depth = depth };
                if (aborted || ((nodeCount & 63) == 0 && is_cancelled())) {
                    aborted = true;
                    node.State = OctCellState.Uncovered;
                    return node;
                }
                if (!box_intersects_box(min, max, region.Min, region.Max)) {
                    node.State = OctCellState.Uncovered;
                    return node;
                }

                CertifiedBoxCenterAndRadiusHi(min, max, out Vector3d c, out double rBHi, out double rBSqHi);

                // 1. Exact box-disjointness + exact integer winding classification.
                if (exactBvh.BoxDisjointFromSurface(min, max, c, rBSqHi)) {
                    double wn = exactWinding.Evaluate(c);
                    if (wn != 0.0 && wn != 1.0) {
                        // Non-0/1 winding (inside-out or self-overlapping input): abort octree drop so
                        // the exact boolean path enforces InsideOut refusal or self-overlap resolution.
                        aborted = true;
                        node.State = OctCellState.Uncovered;
                        return node;
                    }
                    if (isOutward && wn == 1.0) {
                        node.State = OctCellState.CoveredNoEmit;
                        return node;
                    }
                    if (!isOutward && wn == 0.0) {
                        node.State = OctCellState.CoveredNoEmit;
                        return node;
                    }
                    if (cell_strictly_within_offset(c, rBHi, out double approxDelta)) {
                        node.State = OctCellState.CoveredEmit;
                        return node;
                    }
                    // Strictly outside (Outward) or strictly inside (Inward) and well beyond dWork: safe to stop subdividing.
                    if (MathUtil.IsFinite(approxDelta) && approxDelta - rBHi > dWork) {
                        node.State = OctCellState.Uncovered;
                        return node;
                    }
                } else {
                    // Box may touch \partial M: can still be certified CoveredEmit if every point lies within certLimit of \partial M.
                    if (cell_strictly_within_offset(c, rBHi, out _)) {
                        node.State = OctCellState.CoveredEmit;
                        return node;
                    }
                }

                if (depth >= maxDepth) {
                    node.State = OctCellState.Uncovered;
                    return node;
                }
                if (nodeCount >= OctreeMaxNodes) {
                    hitNodeCap = true;
                    node.State = OctCellState.Uncovered;
                    return node;
                }

                node.State = OctCellState.Internal;
                node.Kids = new CertifiedOctNode[8];
                int cx = ix << 1, cy = iy << 1, cz = iz << 1;
                for (int i = 0; i < 8; ++i) {
                    int dx = i & 1, dy = (i >> 1) & 1, dz = (i >> 2) & 1;
                    Vector3d cMin = new Vector3d(dx == 0 ? min.x : c.x, dy == 0 ? min.y : c.y, dz == 0 ? min.z : c.z);
                    Vector3d cMax = new Vector3d(dx == 0 ? c.x : max.x, dy == 0 ? c.y : max.y, dz == 0 ? c.z : max.z);
                    node.Kids[i] = build_node(cMin, cMax, cx | dx, cy | dy, cz | dz, depth + 1);
                    if (aborted) {
                        for (int j = i + 1; j < 8; ++j)
                            node.Kids[j] = new CertifiedOctNode { State = OctCellState.Uncovered };
                        return node;
                    }
                }
                return node;
            }

            Vector3d rMin = new Vector3d(-rootHalf, -rootHalf, -rootHalf);
            Vector3d rMax = new Vector3d(rootHalf, rootHalf, rootHalf);
            CertifiedOctNode root = build_node(rMin, rMax, 0, 0, 0, 0);
            if (recordDropStats) {
                OctreeNodesVisited = nodeCount;
                OctreeHitNodeCap = hitNodeCap;
            }
            if (aborted)
                return null;

            // 2. For Inward mode: targeted deep branch-and-bound proof (up to OctreeMaxEmptyDepth) that every
            //    point of M lies within B(\partial M, dWork), i.e., M \ B(\partial M, dWork) = \emptyset.
            bool provedEmpty = false;
            if (!isOutward) {
                int emptyProbes = 0;
                bool hitEmptyProbeCap = false;
                bool prove_box_empty(Vector3d min, Vector3d max, int depth)
                {
                    if (!box_intersects_box(min, max, meshBounds.Min, meshBounds.Max))
                        return true;
                    if (++emptyProbes > OctreeMaxEmptyProbes) {
                        hitEmptyProbeCap = true;
                        return false;
                    }
                    if ((emptyProbes & 63) == 0 && is_cancelled())
                        return false;

                    CertifiedBoxCenterAndRadiusHi(min, max, out Vector3d c, out double rBHi, out double rBSqHi);
                    if (exactBvh.BoxDisjointFromSurface(min, max, c, rBSqHi)) {
                        double wn = exactWinding.Evaluate(c);
                        if (wn != 0.0 && wn != 1.0) {
                            aborted = true;
                            return false;
                        }
                        if (wn == 0.0)
                            return true; // strictly outside M
                        if (cell_strictly_within_offset(c, rBHi, out double approxDelta))
                            return true;
                        if (MathUtil.IsFinite(approxDelta) && approxDelta - rBHi >= dWork)
                            return false; // surviving interior core exists
                    } else {
                        if (cell_strictly_within_offset(c, rBHi, out _))
                            return true;
                    }

                    if (depth >= OctreeMaxEmptyDepth)
                        return false;
                    for (int i = 0; i < 8; ++i) {
                        int dx = i & 1, dy = (i >> 1) & 1, dz = (i >> 2) & 1;
                        Vector3d cMin = new Vector3d(dx == 0 ? min.x : c.x, dy == 0 ? min.y : c.y, dz == 0 ? min.z : c.z);
                        Vector3d cMax = new Vector3d(dx == 0 ? c.x : max.x, dy == 0 ? c.y : max.y, dz == 0 ? c.z : max.z);
                        if (!prove_box_empty(cMin, cMax, depth + 1))
                            return false;
                    }
                    return true;
                }

                bool check_oct_empty(CertifiedOctNode n)
                {
                    if (!box_intersects_box(n.Min, n.Max, meshBounds.Min, meshBounds.Max))
                        return true;
                    if (n.State == OctCellState.CoveredEmit || n.State == OctCellState.CoveredNoEmit)
                        return true;
                    if (n.State == OctCellState.Uncovered)
                        return prove_box_empty(n.Min, n.Max, n.Depth);
                    for (int i = 0; i < 8; ++i) {
                        if (!check_oct_empty(n.Kids[i]))
                            return false;
                    }
                    return true;
                }

                provedEmpty = check_oct_empty(root);
                OctreeEmptyProbes = emptyProbes;
                OctreeHitEmptyProbeCap = hitEmptyProbeCap;
                if (aborted)
                    return null;
            }

            return new CertifiedOctree {
                Root = root,
                RootMin = rMin,
                RootMax = rMax,
                RootSize = rootSize,
                MaxDepth = maxDepth,
                NodeCount = nodeCount,
                ProvedInwardEmpty = provedEmpty
            };
        }

        /// <summary>
        /// Emits the union of all Used certified octree cells as disjoint, closed, strictly outward-oriented
        /// maximal 3D axis-aligned cuboids (greedy 3D cuboid merging). Every emitted cuboid is a watertight
        /// 12-triangle convex box with exact power-of-two corner coordinates (zero T-junctions, passes
        /// ExactMeshBoolean.IsWindingClosed and strict positive-orientation). Returns the number of cuboids.
        /// </summary>
        static int emit_used_octree_cuboids(DMesh3 dst, CertifiedOctree oct)
        {
            Debug.Assert(OctreeMaxFillerDepth <= 7);
            if (oct == null || oct.Root == null)
                return 0;

            int maxUsedDepth = -1;
            void find_max_depth(CertifiedOctNode n)
            {
                if (n.State == OctCellState.CoveredEmit) {
                    if (n.Used && n.Depth > maxUsedDepth) maxUsedDepth = n.Depth;
                    return;
                }
                if (n.State != OctCellState.Internal) return;
                for (int i = 0; i < 8; ++i) find_max_depth(n.Kids[i]);
            }
            find_max_depth(oct.Root);
            if (maxUsedDepth < 0 || maxUsedDepth > OctreeMaxFillerDepth)
                return 0;

            int gridN = 1 << maxUsedDepth;
            int totalBits = gridN * gridN * gridN;
            var bits = new uint[(totalBits + 31) >> 5];
            int minX = gridN, maxX = -1, minY = gridN, maxY = -1, minZ = gridN, maxZ = -1;

            void set_vox(int x, int y, int z)
            {
                int idx = ((x << maxUsedDepth) | y) << maxUsedDepth | z;
                bits[idx >> 5] |= 1u << (idx & 31);
            }
            bool has_vox(int x, int y, int z)
            {
                int idx = ((x << maxUsedDepth) | y) << maxUsedDepth | z;
                return (bits[idx >> 5] & (1u << (idx & 31))) != 0u;
            }
            void clear_vox(int x, int y, int z)
            {
                int idx = ((x << maxUsedDepth) | y) << maxUsedDepth | z;
                bits[idx >> 5] &= ~(1u << (idx & 31));
            }

            void collect_voxels(CertifiedOctNode n)
            {
                if (n.State == OctCellState.CoveredEmit) {
                    if (!n.Used) return;
                    int shift = maxUsedDepth - n.Depth;
                    int span = 1 << shift;
                    int x0 = n.Ix << shift, y0 = n.Iy << shift, z0 = n.Iz << shift;
                    int x1 = x0 + span, y1 = y0 + span, z1 = z0 + span;
                    if (x0 < minX) minX = x0;
                    if (x1 - 1 > maxX) maxX = x1 - 1;
                    if (y0 < minY) minY = y0;
                    if (y1 - 1 > maxY) maxY = y1 - 1;
                    if (z0 < minZ) minZ = z0;
                    if (z1 - 1 > maxZ) maxZ = z1 - 1;
                    for (int x = x0; x < x1; ++x)
                        for (int y = y0; y < y1; ++y)
                            for (int z = z0; z < z1; ++z)
                                set_vox(x, y, z);
                    return;
                }
                if (n.State != OctCellState.Internal) return;
                for (int i = 0; i < 8; ++i) collect_voxels(n.Kids[i]);
            }
            collect_voxels(oct.Root);
            if (maxX < minX)
                return 0;

            double cellSize = oct.RootSize / gridN;
            double ox = oct.RootMin.x, oy = oct.RootMin.y, oz = oct.RootMin.z;

            void emit_box(int x0, int y0, int z0, int x1, int y1, int z1)
            {
                double lx = ox + x0 * cellSize, hx = ox + x1 * cellSize;
                double ly = oy + y0 * cellSize, hy = oy + y1 * cellSize;
                double lz = oz + z0 * cellSize, hz = oz + z1 * cellSize;
                int v000 = dst.AppendVertex(new Vector3d(lx, ly, lz));
                int v100 = dst.AppendVertex(new Vector3d(hx, ly, lz));
                int v110 = dst.AppendVertex(new Vector3d(hx, hy, lz));
                int v010 = dst.AppendVertex(new Vector3d(lx, hy, lz));
                int v001 = dst.AppendVertex(new Vector3d(lx, ly, hz));
                int v101 = dst.AppendVertex(new Vector3d(hx, ly, hz));
                int v111 = dst.AppendVertex(new Vector3d(hx, hy, hz));
                int v011 = dst.AppendVertex(new Vector3d(lx, hy, hz));
                // -Z
                dst.AppendTriangle(v000, v010, v110); dst.AppendTriangle(v000, v110, v100);
                // +Z
                dst.AppendTriangle(v001, v101, v111); dst.AppendTriangle(v001, v111, v011);
                // -Y
                dst.AppendTriangle(v000, v100, v101); dst.AppendTriangle(v000, v101, v001);
                // +Y
                dst.AppendTriangle(v010, v011, v111); dst.AppendTriangle(v010, v111, v110);
                // -X
                dst.AppendTriangle(v000, v001, v011); dst.AppendTriangle(v000, v011, v010);
                // +X
                dst.AppendTriangle(v100, v110, v111); dst.AppendTriangle(v100, v111, v101);
            }

            int boxes = 0;
            for (int x0 = minX; x0 <= maxX; ++x0) {
                for (int y0 = minY; y0 <= maxY; ++y0) {
                    for (int z0 = minZ; z0 <= maxZ; ++z0) {
                        if (!has_vox(x0, y0, z0))
                            continue;
                        int z1 = z0 + 1;
                        while (z1 <= maxZ && has_vox(x0, y0, z1)) z1++;
                        int y1 = y0 + 1;
                        while (y1 <= maxY) {
                            bool ok = true;
                            for (int z = z0; z < z1; ++z) {
                                if (!has_vox(x0, y1, z)) { ok = false; break; }
                            }
                            if (!ok) break;
                            y1++;
                        }
                        int x1 = x0 + 1;
                        while (x1 <= maxX) {
                            bool ok = true;
                            for (int y = y0; y < y1 && ok; ++y) {
                                for (int z = z0; z < z1; ++z) {
                                    if (!has_vox(x1, y, z)) { ok = false; break; }
                                }
                            }
                            if (!ok) break;
                            x1++;
                        }
                        for (int x = x0; x < x1; ++x)
                            for (int y = y0; y < y1; ++y)
                                for (int z = z0; z < z1; ++z)
                                    clear_vox(x, y, z);
                        emit_box(x0, y0, z0, x1, y1, z1);
                        boxes++;
                    }
                }
            }
            return boxes;
        }
    }
}
