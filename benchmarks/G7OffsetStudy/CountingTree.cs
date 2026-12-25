using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace G7OffsetStudy
{
    public struct QuerySnapshot
    {
        public long FindNearest;
        public long IsInside;
        public long DoTraversal;
        public long BoxTests;
        public long TriTests;

        public long TotalCalls => FindNearest + IsInside + DoTraversal;
        public static QuerySnapshot operator -(QuerySnapshot a, QuerySnapshot b) => new QuerySnapshot {
            FindNearest = a.FindNearest - b.FindNearest,
            IsInside = a.IsInside - b.IsInside,
            DoTraversal = a.DoTraversal - b.DoTraversal,
            BoxTests = a.BoxTests - b.BoxTests,
            TriTests = a.TriTests - b.TriTests
        };
    }

    /// <summary>
    /// Instrumented DMeshAABBTree3 that counts exact virtual query calls and also exposes
    /// closest-first early-exit traversal + optional per-node oriented slab / patch metadata
    /// using DMeshAABBTree3's protected arrays (zero edits to DMeshAABBTree.cs).
    /// </summary>
    public sealed class CountingTree : DMeshAABBTree3
    {
        public long FindNearestCount;
        public long IsInsideCount;
        public long DoTraversalCount;
        public long BoxTestsCount;
        public long TriTestsCount;

        readonly double paddedBoxEps;

        // Optional node metadata (for measuring oriented-slab / single-patch BVH pruning honestly beside plain AABB)
        public int[] NodeSinglePatch;      // >= 0 iff every triangle in subtree has this exact coplanar patch id, else -1
        public Vector3d[] NodeSlabN;       // unit mean unsigned normal of subtree
        public double[] NodeSlabMin;       // conservative min (NodeSlabN . v) over all vertices in subtree
        public double[] NodeSlabMax;       // conservative max (NodeSlabN . v) over all vertices in subtree
        public bool[] NodeSlabValid;

        public CountingTree(DMesh3 m, bool autoBuild = true) : base(m, autoBuild)
        {
            if (root_index >= 0)
                paddedBoxEps = ComputeBoxPadding(box_centers[root_index], box_extents[root_index]);
            else
                paddedBoxEps = 50.0 * MathUtil.Epsilonf;
        }

        public void ResetCounts()
        {
            Interlocked.Exchange(ref FindNearestCount, 0);
            Interlocked.Exchange(ref IsInsideCount, 0);
            Interlocked.Exchange(ref DoTraversalCount, 0);
            Interlocked.Exchange(ref BoxTestsCount, 0);
            Interlocked.Exchange(ref TriTestsCount, 0);
        }

        public QuerySnapshot Snapshot() => new QuerySnapshot {
            FindNearest = Interlocked.Read(ref FindNearestCount),
            IsInside = Interlocked.Read(ref IsInsideCount),
            DoTraversal = Interlocked.Read(ref DoTraversalCount),
            BoxTests = Interlocked.Read(ref BoxTestsCount),
            TriTests = Interlocked.Read(ref TriTestsCount)
        };

        public override int FindNearestTriangle(Vector3d p, double fMaxDist = double.MaxValue)
        {
            Interlocked.Increment(ref FindNearestCount);
            return base.FindNearestTriangle(p, fMaxDist);
        }

        public override int FindNearestTriangle(Vector3d p, out double fNearestDistSqr, double fMaxDist = double.MaxValue)
        {
            Interlocked.Increment(ref FindNearestCount);
            return base.FindNearestTriangle(p, out fNearestDistSqr, fMaxDist);
        }

        public override bool IsInside(Vector3d p)
        {
            Interlocked.Increment(ref IsInsideCount);
            return base.IsInside(p);
        }

        public override void DoTraversal(TreeTraversal traversal)
        {
            Interlocked.Increment(ref DoTraversalCount);
            base.DoTraversal(traversal);
        }

        public AxisAlignedBox3d GetPaddedBox(int iBox)
        {
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
            return new AxisAlignedBox3d(ref c, e.x + paddedBoxEps, e.y + paddedBoxEps, e.z + paddedBoxEps);
        }

        /// <summary>
        /// Exact mirror of find_nearest_tri that also counts BoxTests and TriTests (for calibrating baseline work weight).
        /// </summary>
        public int FindNearestWithWork(Vector3d p, out double fNearestSqr, double fMaxDist, ref long boxTests, ref long triTests)
        {
            fNearestSqr = (fMaxDist < double.MaxValue) ? fMaxDist * fMaxDist : double.MaxValue;
            int tNear = DMesh3.InvalidID;
            if (root_index >= 0)
                find_nearest_work(root_index, ref p, ref fNearestSqr, ref tNear, ref boxTests, ref triTests);
            return tNear;
        }

        double box_dist_sqr_raw(int iBox, ref Vector3d p)
        {
            Vector3d c = box_centers[iBox], e = box_extents[iBox];
            double dx = Math.Abs(p.x - c.x) - (e.x + paddedBoxEps);
            double dy = Math.Abs(p.y - c.y) - (e.y + paddedBoxEps);
            double dz = Math.Abs(p.z - c.z) - (e.z + paddedBoxEps);
            double s = 0;
            if (dx > 0) s += dx * dx;
            if (dy > 0) s += dy * dy;
            if (dz > 0) s += dz * dz;
            return s;
        }

        void find_nearest_work(int iBox, ref Vector3d p, ref double nearestSqr, ref int tNear, ref long boxTests, ref long triTests)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int n = index_list[idx];
                for (int i = 1; i <= n; ++i) {
                    int ti = index_list[idx + i];
                    triTests++;
                    double dSqr = MeshQueries.TriDistanceSqr(Mesh, ti, p);
                    if (dSqr < nearestSqr) { nearestSqr = dSqr; tNear = ti; }
                }
                return;
            }
            int i0 = index_list[idx];
            if (i0 < 0) {
                i0 = (-i0) - 1;
                boxTests++;
                if (box_dist_sqr_raw(i0, ref p) < nearestSqr)
                    find_nearest_work(i0, ref p, ref nearestSqr, ref tNear, ref boxTests, ref triTests);
                return;
            }
            i0 = i0 - 1;
            int i1 = index_list[idx + 1] - 1;
            boxTests += 2;
            double d0 = box_dist_sqr_raw(i0, ref p);
            double d1 = box_dist_sqr_raw(i1, ref p);
            if (d0 < d1) {
                if (d0 < nearestSqr) {
                    find_nearest_work(i0, ref p, ref nearestSqr, ref tNear, ref boxTests, ref triTests);
                    if (d1 < nearestSqr)
                        find_nearest_work(i1, ref p, ref nearestSqr, ref tNear, ref boxTests, ref triTests);
                }
            } else {
                if (d1 < nearestSqr) {
                    find_nearest_work(i1, ref p, ref nearestSqr, ref tNear, ref boxTests, ref triTests);
                    if (d0 < nearestSqr)
                        find_nearest_work(i0, ref p, ref nearestSqr, ref tNear, ref boxTests, ref triTests);
                }
            }
        }

        /// <summary>
        /// Build O(N_boxes) node metadata: single coplanar patch id per subtree + conservative oriented slab (N, Min, Max).
        /// Zero changes to exact code.
        /// </summary>
        public void BuildNodeMetadata(int[] patchOf)
        {
            int nBoxes = box_centers.Length;
            NodeSinglePatch = new int[nBoxes];
            NodeSlabN = new Vector3d[nBoxes];
            NodeSlabMin = new double[nBoxes];
            NodeSlabMax = new double[nBoxes];
            NodeSlabValid = new bool[nBoxes];
            if (root_index < 0) return;

            var triAcc = new List<int>(64);
            // Bottom-up pass using post-order
            BuildMetaRec(root_index, patchOf, out _);
        }

        Vector3d BuildMetaRec(int iBox, int[] patchOf, out int count)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int n = index_list[idx];
                count = n;
                int pid = -2;
                Vector3d sumN = Vector3d.Zero;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                for (int i = 1; i <= n; ++i) {
                    int ti = index_list[idx + i];
                    int p = (patchOf != null && ti < patchOf.Length) ? patchOf[ti] : -1;
                    if (pid == -2) pid = p;
                    else if (pid != p) pid = -1;
                    Mesh.GetTriVertices(ti, ref a, ref b, ref c);
                    Vector3d fn = (b - a).Cross(c - a);
                    if (sumN.Dot(fn) < 0) fn = -fn;
                    sumN += fn;
                }
                NodeSinglePatch[iBox] = pid < 0 ? -1 : pid;
                double len = sumN.Length;
                if (len > 1e-20) {
                    Vector3d u = sumN / len;
                    double mn = double.PositiveInfinity, mx = double.NegativeInfinity, maxMag = 0;
                    for (int i = 1; i <= n; ++i) {
                        int ti = index_list[idx + i];
                        Mesh.GetTriVertices(ti, ref a, ref b, ref c);
                        double da = u.Dot(a), db = u.Dot(b), dc = u.Dot(c);
                        if (da < mn) mn = da; if (da > mx) mx = da;
                        if (db < mn) mn = db; if (db > mx) mx = db;
                        if (dc < mn) mn = dc; if (dc > mx) mx = dc;
                        maxMag = Math.Max(maxMag, Math.Max(a.Length, Math.Max(b.Length, c.Length)));
                    }
                    double pad = 1e-12 * (1.0 + maxMag);
                    NodeSlabN[iBox] = u;
                    NodeSlabMin[iBox] = mn - pad;
                    NodeSlabMax[iBox] = mx + pad;
                    NodeSlabValid[iBox] = true;
                }
                return sumN;
            }
            int i0 = index_list[idx];
            if (i0 < 0) {
                i0 = (-i0) - 1;
                Vector3d s0 = BuildMetaRec(i0, patchOf, out count);
                NodeSinglePatch[iBox] = NodeSinglePatch[i0];
                NodeSlabN[iBox] = NodeSlabN[i0];
                NodeSlabMin[iBox] = NodeSlabMin[i0];
                NodeSlabMax[iBox] = NodeSlabMax[i0];
                NodeSlabValid[iBox] = NodeSlabValid[i0];
                return s0;
            }
            i0 = i0 - 1;
            int i1 = index_list[idx + 1] - 1;
            Vector3d sa = BuildMetaRec(i0, patchOf, out int c0);
            Vector3d sb = BuildMetaRec(i1, patchOf, out int c1);
            count = c0 + c1;
            NodeSinglePatch[iBox] = (NodeSinglePatch[i0] >= 0 && NodeSinglePatch[i0] == NodeSinglePatch[i1]) ? NodeSinglePatch[i0] : -1;
            if (sa.Dot(sb) < 0) sb = -sb;
            Vector3d tot = sa + sb;
            // Only compute oriented slab for subtrees where both children align closely (thin flat or gentle wall)
            if (NodeSlabValid[i0] && NodeSlabValid[i1] && Math.Abs(NodeSlabN[i0].Dot(NodeSlabN[i1])) > 0.9999) {
                Vector3d u = NodeSlabN[i0];
                double sign = NodeSlabN[i0].Dot(NodeSlabN[i1]) >= 0 ? 1.0 : -1.0;
                double mn1 = sign > 0 ? NodeSlabMin[i1] : -NodeSlabMax[i1];
                double mx1 = sign > 0 ? NodeSlabMax[i1] : -NodeSlabMin[i1];
                // Conservative angular drift slack over child 1's box diameter
                double sinDrift = Math.Sqrt(Math.Max(0.0, 1.0 - Math.Min(1.0, Math.Pow(NodeSlabN[i0].Dot(NodeSlabN[i1]), 2))));
                double rad1 = box_centers[i1].Length + box_extents[i1].Length + paddedBoxEps;
                double slack = sinDrift * rad1 + 1e-12 * (1.0 + rad1);
                NodeSlabN[iBox] = u;
                NodeSlabMin[iBox] = Math.Min(NodeSlabMin[i0], mn1 - slack);
                NodeSlabMax[iBox] = Math.Max(NodeSlabMax[i0], mx1 + slack);
                NodeSlabValid[iBox] = true;
            }
            return tot;
        }

        /// <summary>
        /// Closest-child-first early-exit traversal for Design B / C dominance and slab queries.
        /// Returns true if a violating triangle was found (witnessTri >= 0), false if ALL triangles passed.
        /// Counts exact boxTests and triTests!
        /// </summary>
        public bool FindViolatingTriangle(
            Func<int, AxisAlignedBox3d, bool> boxNeedsVisit,
            Func<int, bool> triViolates,
            Vector3d targetCenter,
            ref long boxTests,
            ref long triTests,
            out int witnessTri)
        {
            witnessTri = DMesh3.InvalidID;
            if (root_index < 0) return false;
            boxTests++;
            AxisAlignedBox3d rb = GetPaddedBox(root_index);
            if (!boxNeedsVisit(root_index, rb)) return false;
            return FindViolRec(root_index, boxNeedsVisit, triViolates, ref targetCenter, ref boxTests, ref triTests, out witnessTri);
        }

        bool FindViolRec(
            int iBox,
            Func<int, AxisAlignedBox3d, bool> boxNeedsVisit,
            Func<int, bool> triViolates,
            ref Vector3d target,
            ref long boxTests,
            ref long triTests,
            out int witnessTri)
        {
            witnessTri = DMesh3.InvalidID;
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int n = index_list[idx];
                for (int i = 1; i <= n; ++i) {
                    int ti = index_list[idx + i];
                    triTests++;
                    if (triViolates(ti)) { witnessTri = ti; return true; }
                }
                return false;
            }
            int i0 = index_list[idx];
            if (i0 < 0) {
                i0 = (-i0) - 1;
                boxTests++;
                AxisAlignedBox3d b0 = GetPaddedBox(i0);
                if (boxNeedsVisit(i0, b0))
                    return FindViolRec(i0, boxNeedsVisit, triViolates, ref target, ref boxTests, ref triTests, out witnessTri);
                return false;
            }
            i0 = i0 - 1;
            int i1 = index_list[idx + 1] - 1;
            double d0 = box_dist_sqr_raw(i0, ref target);
            double d1 = box_dist_sqr_raw(i1, ref target);
            int first = d0 <= d1 ? i0 : i1;
            int second = d0 <= d1 ? i1 : i0;

            boxTests++;
            AxisAlignedBox3d bf = GetPaddedBox(first);
            if (boxNeedsVisit(first, bf)) {
                if (FindViolRec(first, boxNeedsVisit, triViolates, ref target, ref boxTests, ref triTests, out witnessTri))
                    return true;
            }
            boxTests++;
            AxisAlignedBox3d bs = GetPaddedBox(second);
            if (boxNeedsVisit(second, bs)) {
                if (FindViolRec(second, boxNeedsVisit, triViolates, ref target, ref boxTests, ref triTests, out witnessTri))
                    return true;
            }
            return false;
        }
    }
}
