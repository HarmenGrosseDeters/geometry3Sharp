// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Selective outlier partition for triangle broad-phase pair searches (#2359 Stage 1): splits a mesh's
    /// triangles into normal triangles (kept in an untouched single-box TriangleBoxTree) and long, thin, slanted
    /// outlier triangles (whose AABBs are bloated along diagonal axes, causing O(T^1.5) false box overlaps).
    ///
    /// Soundness (superset of every real intersecting pair):
    ///   - Every triangle index 0 .. n - 1 is placed into exactly one of Normal or Outlier, partitioning all
    ///     unordered pairs {i, j} (i != j) into three disjoint sets: (Normal, Normal), (Outlier, Normal), and
    ///     (Outlier, Outlier).
    ///   - (Normal, Normal) is enumerated by NormTree.SelfPairs (exact overlapping closed AABBs).
    ///   - (Outlier, Normal) is enumerated by NormTree.QueryAgainstAxes(outBox, outAxes, ...), which skips a BVH
    ///     node or leaf only when TriangleSeparatingAxes.BoxApart proves the triangle and box have no common point
    ///     in exact real arithmetic.
    ///   - (Outlier, Outlier) is enumerated by OutTree.SelfPairs (using unsplit boxes for O &lt;= EscSplitFrom, or
    ///     conservative slab-clipped sub-boxes SplitTriangleBox for O &gt; EscSplitFrom whose union provably covers
    ///     each outlier triangle), filtered by TriangleSeparatingAxes.Apart on both triangles' axes and deduplicated
    ///     into canonical ascending (oi, oj) order.
    ///   - Because every omitted pair is proved disjoint in exact real arithmetic, the candidate set is a superset of
    ///     all intersecting pairs and downstream exact tests produce bit-identical pair lists.
    /// </summary>
    internal sealed class OutlierBoxPartition
    {
        internal const int MinTriangles = 64;
        internal const int MinOutliers = 16;
        internal const int EscSplitFrom = 512;
        internal const int EscParts = 16;

        // conservative outward pad for slab-clipped edge crossings (see SplitTriangleBox proof below):
        //   SplitPad = 32 * u (u = 2^-53), SplitTiny = 2^-1070 (4 * TriangleSeparatingAxes.Tiny)
        internal const double SplitPad = 32 * 1.1102230246251565e-16;
        internal const double SplitTiny = 7.9050503334599447e-323;

        // test hooks and diagnostics (thread-local so parallel test classes do not interfere)
        [ThreadStatic] internal static bool DisableOnThisThread;
        [ThreadStatic] internal static bool ForceOnThisThread;
        [ThreadStatic] internal static long LastActivations;
        [ThreadStatic] internal static int LastOutlierCount;

        internal delegate void GetTriangleDelegate(int index, out Vector3d v0, out Vector3d v1, out Vector3d v2);

        internal readonly int Count;
        internal readonly int[] NormalIndices;
        internal readonly int[] OutlierIndices;
        internal readonly int[] OutlierSlotOf;
        internal readonly AxisAlignedBox3d[] OutlierBoxes;
        internal readonly double[] OutlierAxes;
        internal readonly TriangleBoxTree NormTree;
        internal readonly TriangleBoxTree OutTree;
        internal readonly int[] OutBoxOwner;
        /// <summary>
        /// The outliers' boxes in a frame aligned to them, for their pairs among themselves only (CollectOutlierOutlierCandidates): long
        /// triangles of one direction, such as a turned tube beside another part, stay fat on the world axes however they are cut into slabs
        /// (#2230). Null: OutTree. Boxes of such a frame contain what their triangles contain (ExactMeshAlignedBoxes), so the candidates
        /// stay a superset of the pairs that meet. QueryOutliers asks with boxes of the world axes and keeps OutTree.
        /// </summary>
        internal TriangleBoxTree AlignedOutTree { get; set; }

        OutlierBoxPartition(int count, int[] normalIndices, int[] outlierIndices, int[] outlierSlotOf,
            AxisAlignedBox3d[] outlierBoxes, double[] outlierAxes, TriangleBoxTree normTree,
            TriangleBoxTree outTree, int[] outBoxOwner)
        {
            Count = count;
            NormalIndices = normalIndices;
            OutlierIndices = outlierIndices;
            OutlierSlotOf = outlierSlotOf;
            OutlierBoxes = outlierBoxes;
            OutlierAxes = outlierAxes;
            NormTree = normTree;
            OutTree = outTree;
            OutBoxOwner = outBoxOwner;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static double max_nan(double a, double b)
        {
            if (double.IsNaN(a) || double.IsNaN(b)) return double.NaN;
            return a > b ? a : b;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static double min_nan(double a, double b)
        {
            if (double.IsNaN(a) || double.IsNaN(b)) return double.NaN;
            return a < b ? a : b;
        }

        /// <summary>
        /// Test whether triangle (v0, v1, v2) with AABB box is slanted and thin: its second-largest AABB extent
        /// exceeds twice its altitude (midE &gt; 2 * |cross| / maxEdge), evaluated after rescaling by 1 / maxE so
        /// the test never overflows or underflows and is exact under power-of-two scaling.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static bool IsSlantedThin(ref AxisAlignedBox3d box, Vector3d v0, Vector3d v1, Vector3d v2)
        {
            double ex = box.Max.x - box.Min.x, ey = box.Max.y - box.Min.y, ez = box.Max.z - box.Min.z;
            double maxE, midE;
            if (ex >= ey && ex >= ez) { maxE = ex; midE = ey >= ez ? ey : ez; }
            else if (ey >= ez) { maxE = ey; midE = ex >= ez ? ex : ez; }
            else { maxE = ez; midE = ex >= ey ? ex : ey; }
            if (!(maxE > 0 && maxE < double.PositiveInfinity && midE > 0))
                return false;
            double inv = 1.0 / maxE;
            if (!(inv > 0 && inv < double.PositiveInfinity))
                return false;
            double smid = midE * inv;
            double e0x = (v1.x - v0.x) * inv, e0y = (v1.y - v0.y) * inv, e0z = (v1.z - v0.z) * inv;
            double e1x = (v2.x - v1.x) * inv, e1y = (v2.y - v1.y) * inv, e1z = (v2.z - v1.z) * inv;
            double e2x = (v0.x - v2.x) * inv, e2y = (v0.y - v2.y) * inv, e2z = (v0.z - v2.z) * inv;
            double l0 = e0x * e0x + e0y * e0y + e0z * e0z;
            double l1 = e1x * e1x + e1y * e1y + e1z * e1z;
            double l2 = e2x * e2x + e2y * e2y + e2z * e2z;
            double maxEdgeSq = l0 >= l1 ? (l0 >= l2 ? l0 : l2) : (l1 >= l2 ? l1 : l2);
            double cx = e2y * e0z - e2z * e0y, cy = e2z * e0x - e2x * e0z, cz = e2x * e0y - e2y * e0x;
            double crossSq = cx * cx + cy * cy + cz * cz;
            return smid * smid * maxEdgeSq > 4.0 * crossSq;
        }

        /// <summary>
        /// Build an outlier partition for boxes[0 .. count - 1] if enough slanted, long thin triangles exist to
        /// bloat AABB overlap; returns null when the standard single-tree join should be used directly.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static OutlierBoxPartition TryBuild(int count, IList<AxisAlignedBox3d> boxes, GetTriangleDelegate getTri,
            int escSplitFrom = EscSplitFrom)
        {
            if (DisableOnThisThread)
                return null;
            bool force = ForceOnThisThread;
            if (count < 2 || (!force && count < MinTriangles))
                return null;

            var maxExt = new double[count];
            double mx0 = double.PositiveInfinity, my0 = double.PositiveInfinity, mz0 = double.PositiveInfinity;
            double mx1 = double.NegativeInfinity, my1 = double.NegativeInfinity, mz1 = double.NegativeInfinity;
            for (int i = 0; i < count; ++i) {
                AxisAlignedBox3d b = boxes[i];
                double x0 = b.Min.x, y0 = b.Min.y, z0 = b.Min.z, x1 = b.Max.x, y1 = b.Max.y, z1 = b.Max.z;
                if (x0 < mx0) mx0 = x0; if (y0 < my0) my0 = y0; if (z0 < mz0) mz0 = z0;
                if (x1 > mx1) mx1 = x1; if (y1 > my1) my1 = y1; if (z1 > mz1) mz1 = z1;
                double ex = x1 - x0, ey = y1 - y0, ez = z1 - z0;
                maxExt[i] = ex >= ey ? (ex >= ez ? ex : ez) : (ey >= ez ? ey : ez);
            }
            double mEx = mx1 - mx0, mEy = my1 - my0, mEz = mz1 - mz0;
            double meshMaxE = mEx >= mEy ? (mEx >= mEz ? mEx : mEz) : (mEy >= mEz ? mEy : mEz);
            if (!(meshMaxE > 0 && meshMaxE < double.PositiveInfinity))
                return null;

            int sampleLen = count <= 4096 ? count : 4096;
            var sample = new double[sampleLen];
            if (sampleLen == count) {
                Array.Copy(maxExt, sample, count);
            } else {
                for (int s = 0; s < sampleLen; ++s)
                    sample[s] = maxExt[(int)((long)s * count / sampleLen)];
            }
            Array.Sort(sample);
            double medMaxE = sample[sampleLen / 2];
            if (!(medMaxE > 0 && medMaxE < double.PositiveInfinity))
                return null;

            double sizeThresh = force ? 2.0 * medMaxE : 8.0 * medMaxE;
            double meshInv = 1.0 / meshMaxE;
            if (!(meshInv > 0 && meshInv < double.PositiveInfinity))
                return null;
            double nMx = mEx * meshInv, nMy = mEy * meshInv, nMz = mEz * meshInv;
            double normMeshArea = nMx * nMy + nMy * nMz + nMz * nMx;

            var outIndicesList = new List<int>();
            double normOutArea = 0;
            for (int i = 0; i < count; ++i) {
                if (!(maxExt[i] > sizeThresh))
                    continue;
                AxisAlignedBox3d b = boxes[i];
                getTri(i, out Vector3d v0, out Vector3d v1, out Vector3d v2);
                if (IsSlantedThin(ref b, v0, v1, v2) == false)
                    continue;
                outIndicesList.Add(i);
                double nx = (b.Max.x - b.Min.x) * meshInv;
                double ny = (b.Max.y - b.Min.y) * meshInv;
                double nz = (b.Max.z - b.Min.z) * meshInv;
                normOutArea += nx * ny + ny * nz + nz * nx;
            }

            const int MaxOutliers = (int.MaxValue / 16) / TriangleSeparatingAxes.Stride;
            int outCount = outIndicesList.Count;
            if (outCount == 0 || outCount > MaxOutliers)
                return null;
            if (!force && (outCount < MinOutliers || !(normOutArea >= 0.5 * normMeshArea)))
                return null;

            LastActivations++;
            LastOutlierCount = outCount;

            var outlierSlotOf = new int[count];
            for (int i = 0; i < count; ++i)
                outlierSlotOf[i] = -1;
            var outlierIndices = outIndicesList.ToArray();
            var outlierBoxes = new AxisAlignedBox3d[outCount];
            for (int oi = 0; oi < outCount; ++oi) {
                int idx = outlierIndices[oi];
                outlierSlotOf[idx] = oi;
                outlierBoxes[oi] = boxes[idx];
            }

            int normCount = count - outCount;
            var normalIndices = new int[normCount];
            var normBoxes = new List<AxisAlignedBox3d>(normCount);
            for (int i = 0, ni = 0; i < count; ++i) {
                if (outlierSlotOf[i] < 0) {
                    normalIndices[ni++] = i;
                    normBoxes.Add(boxes[i]);
                }
            }

            var outlierAxes = new double[TriangleSeparatingAxes.Stride * outCount];
            if (outCount < 256) {
                for (int oi = 0; oi < outCount; ++oi) {
                    getTri(outlierIndices[oi], out Vector3d v0, out Vector3d v1, out Vector3d v2);
                    TriangleSeparatingAxes.Compute(v0, v1, v2, outlierAxes, TriangleSeparatingAxes.Stride * oi);
                }
            } else {
                const int Block = 256;
                gParallel.ForRange((outCount + Block - 1) / Block, (b) => {
                    int end = Math.Min(outCount, (b + 1) * Block);
                    for (int oi = b * Block; oi < end; ++oi) {
                        getTri(outlierIndices[oi], out Vector3d v0, out Vector3d v1, out Vector3d v2);
                        TriangleSeparatingAxes.Compute(v0, v1, v2, outlierAxes, TriangleSeparatingAxes.Stride * oi);
                    }
                });
            }

            TriangleBoxTree normTree = normCount > 0 ? new TriangleBoxTree(normBoxes) : null;

            TriangleBoxTree outTree = null;
            int[] outBoxOwner = null;
            const int MaxEscOutliers = (int.MaxValue / 64) / EscParts;
            if (outCount > 0) {
                if (outCount <= escSplitFrom || outCount > MaxEscOutliers) {
                    var ob = new List<AxisAlignedBox3d>(outCount);
                    for (int oi = 0; oi < outCount; ++oi) ob.Add(outlierBoxes[oi]);
                    outTree = new TriangleBoxTree(ob);
                } else {
                    var escBoxes = new List<AxisAlignedBox3d>(outCount * EscParts);
                    var escOwner = new List<int>(outCount * EscParts);
                    for (int oi = 0; oi < outCount; ++oi) {
                        getTri(outlierIndices[oi], out Vector3d v0, out Vector3d v1, out Vector3d v2);
                        SplitTriangleBox(v0, v1, v2, outlierBoxes[oi], EscParts, oi, escBoxes, escOwner);
                    }
                    outTree = new TriangleBoxTree(escBoxes);
                    outBoxOwner = escOwner.ToArray();
                }
            }

            return new OutlierBoxPartition(count, normalIndices, outlierIndices, outlierSlotOf,
                outlierBoxes, outlierAxes, normTree, outTree, outBoxOwner);
        }

        /// <summary>
        /// Conservative slab-clipped sub-boxes of triangle (v0, v1, v2) along its longest AABB axis (Ernst &amp; Greiner
        /// 2007 ESC).
        ///
        /// Proof of coverage. The shared split coordinates s_0 = lo &lt;= s_1 &lt;= ... &lt;= s_k = hi partition [lo, hi]
        /// with no gaps, so every point x of T lies in some slab [s_p, s_{p+1}]. The slice T \cap {x_axis in [a, b]} is
        /// the convex hull of the triangle vertices in [a, b] and the exact edge crossings e(s) = p + t (q - p) with
        /// t = (s - p_d) / (q_d - p_d) in [0, 1] at s in {a, b}. In IEEE 754 binary64 without FMA, for finite corners
        /// with M = max |coord|, fl(s - p_d) and fl(q_d - p_d) each have relative error at most u (plus subnormal
        /// rounding at most 2^-1075), so the clamped quotient t~ satisfies |t~ - t| &lt;= 4u (normal) and each computed
        /// crossing coordinate e~_j = fl(p_j + fl(t~ * fl(q_j - p_j))) satisfies |e~_j - e_j| &lt;= 14u M + 4 * 2^-1075.
        /// Expanding every slab box outward by pad = 32u M + 2^-1070 (clamped to fullBox, and falling back to fullBox
        /// if any coordinate, span, crossing or pad is non-finite) guarantees that the union of emitted boxes covers T
        /// in exact real arithmetic.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static void SplitTriangleBox(Vector3d v0, Vector3d v1, Vector3d v2, AxisAlignedBox3d fullBox,
            int parts, int ownerId, List<AxisAlignedBox3d> outBoxes, List<int> outOwner)
        {
            double ex = fullBox.Max.x - fullBox.Min.x, ey = fullBox.Max.y - fullBox.Min.y, ez = fullBox.Max.z - fullBox.Min.z;
            int axis = ex >= ey && ex >= ez ? 0 : (ey >= ez ? 1 : 2);
            double lo = axis == 0 ? fullBox.Min.x : axis == 1 ? fullBox.Min.y : fullBox.Min.z;
            double hi = axis == 0 ? fullBox.Max.x : axis == 1 ? fullBox.Max.y : fullBox.Max.z;
            double span = hi - lo;
            if (parts <= 1 || !(span > 0 && span < double.PositiveInfinity)) {
                outBoxes.Add(fullBox); outOwner.Add(ownerId);
                return;
            }
            double maxAbs = max_nan(
                max_nan(Math.Abs(v0.x), max_nan(Math.Abs(v0.y), Math.Abs(v0.z))),
                max_nan(
                    max_nan(Math.Abs(v1.x), max_nan(Math.Abs(v1.y), Math.Abs(v1.z))),
                    max_nan(Math.Abs(v2.x), max_nan(Math.Abs(v2.y), Math.Abs(v2.z)))));
            double pad = SplitPad * maxAbs + SplitTiny;
            if (!(maxAbs < double.PositiveInfinity && pad >= 0 && pad < double.PositiveInfinity)) {
                outBoxes.Add(fullBox); outOwner.Add(ownerId);
                return;
            }

            double c0 = axis == 0 ? v0.x : axis == 1 ? v0.y : v0.z;
            double c1 = axis == 0 ? v1.x : axis == 1 ? v1.y : v1.z;
            double c2 = axis == 0 ? v2.x : axis == 1 ? v2.y : v2.z;

            var slabBuf = new AxisAlignedBox3d[parts];
            int slabCount = 0;
            double prevSplit = lo;
            double step = span / parts;
            for (int p = 0; p < parts; ++p) {
                double a = prevSplit;
                double b = (p == parts - 1) ? hi : lo + step * (p + 1);
                if (b < a) b = a;
                if (b > hi) b = hi;
                prevSplit = b;

                AxisAlignedBox3d sb = AxisAlignedBox3d.Empty;
                if (c0 >= a && c0 <= b) sb.Contain(v0);
                if (c1 >= a && c1 <= b) sb.Contain(v1);
                if (c2 >= a && c2 <= b) sb.Contain(v2);
                if (!ClipEdge(v0, c0, v1, c1, a, b, ref sb)
                    || !ClipEdge(v1, c1, v2, c2, a, b, ref sb)
                    || !ClipEdge(v2, c2, v0, c0, a, b, ref sb)) {
                    outBoxes.Add(fullBox); outOwner.Add(ownerId);
                    return;
                }
                if (sb.Min.x > sb.Max.x)
                    continue;
                double sx0 = max_nan(fullBox.Min.x, sb.Min.x - pad);
                double sy0 = max_nan(fullBox.Min.y, sb.Min.y - pad);
                double sz0 = max_nan(fullBox.Min.z, sb.Min.z - pad);
                double sx1 = min_nan(fullBox.Max.x, sb.Max.x + pad);
                double sy1 = min_nan(fullBox.Max.y, sb.Max.y + pad);
                double sz1 = min_nan(fullBox.Max.z, sb.Max.z + pad);
                if (!(sx0 <= sx1 && sy0 <= sy1 && sz0 <= sz1)
                    || double.IsInfinity(sx0) || double.IsInfinity(sx1)
                    || double.IsInfinity(sy0) || double.IsInfinity(sy1)
                    || double.IsInfinity(sz0) || double.IsInfinity(sz1)) {
                    outBoxes.Add(fullBox); outOwner.Add(ownerId);
                    return;
                }
                slabBuf[slabCount++] = new AxisAlignedBox3d(new Vector3d(sx0, sy0, sz0), new Vector3d(sx1, sy1, sz1));
            }
            if (slabCount == 0) {
                outBoxes.Add(fullBox); outOwner.Add(ownerId);
                return;
            }
            for (int p = 0; p < slabCount; ++p) {
                outBoxes.Add(slabBuf[p]);
                outOwner.Add(ownerId);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool ClipEdge(Vector3d p, double cp, Vector3d q, double cq, double a, double b, ref AxisAlignedBox3d sb)
        {
            double denom = cq - cp;
            if (denom == 0)
                return true;
            if ((cp < a && cq > a) || (cq < a && cp > a)) {
                double t = (a - cp) / denom;
                if (double.IsNaN(t) || double.IsInfinity(t)) return false;
                if (t < 0) t = 0; else if (t > 1) t = 1;
                sb.Contain(new Vector3d(p.x + t * (q.x - p.x), p.y + t * (q.y - p.y), p.z + t * (q.z - p.z)));
            }
            if ((cp < b && cq > b) || (cq < b && cp > b)) {
                double t = (b - cp) / denom;
                if (double.IsNaN(t) || double.IsInfinity(t)) return false;
                if (t < 0) t = 0; else if (t > 1) t = 1;
                sb.Contain(new Vector3d(p.x + t * (q.x - p.x), p.y + t * (q.y - p.y), p.z + t * (q.z - p.z)));
            }
            return true;
        }

        /// <summary>
        /// Collect all unique outlier-outlier candidate pairs (oi &lt; oj) whose boxes (or ESC sub-boxes) overlap
        /// and that are not separated by either triangle's 4 separating axes, sorted in canonical ascending
        /// ((long)oi &lt;&lt; 32) | (uint)oj order. Also reports the box-pair work count.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal long[] CollectOutlierOutlierCandidates(GetTriangleDelegate getTri, out long boxWork, bool filterAxes = true)
        {
            boxWork = 0;
            if (OutTree == null || OutlierIndices.Length < 2)
                return new long[0];

            TriangleBoxTree join = AlignedOutTree ?? OutTree;
            List<Index2i> tasks = join.SelfPairTasks(64);
            var perTask = new List<long>[tasks.Count];
            var workAt = new long[tasks.Count];
            int[] owner = AlignedOutTree != null ? null : OutBoxOwner;

            gParallel.ForRange(tasks.Count, (k) => {
                long w = 0;
                List<long> local = null;
                HashSet<long> seen = owner != null ? new HashSet<long>(EdgeKeyComparer.Instance) : null;
                join.SelfPairs(tasks[k], (bi, bj) => {
                    int oi = owner == null ? bi : owner[bi];
                    int oj = owner == null ? bj : owner[bj];
                    if (oi == oj)
                        return true;
                    if (oi > oj) { int tmp = oi; oi = oj; oj = tmp; }
                    long key = ((long)oi << 32) | (uint)oj;
                    if (seen != null && seen.Add(key) == false)
                        return true;
                    ++w;
                    if (filterAxes) {
                        getTri(OutlierIndices[oi], out Vector3d a0, out Vector3d a1, out Vector3d a2);
                        getTri(OutlierIndices[oj], out Vector3d b0, out Vector3d b1, out Vector3d b2);
                        if (TriangleSeparatingAxes.Apart(OutlierAxes, TriangleSeparatingAxes.Stride * oi, b0, b1, b2)
                            || TriangleSeparatingAxes.Apart(OutlierAxes, TriangleSeparatingAxes.Stride * oj, a0, a1, a2))
                            return true;
                    }
                    (local ?? (local = new List<long>())).Add(key);
                    return true;
                });
                perTask[k] = local;
                workAt[k] = w;
            });

            long totalWork = 0;
            int totalFound = 0;
            for (int k = 0; k < tasks.Count; ++k) {
                totalWork += workAt[k];
                if (perTask[k] != null) totalFound += perTask[k].Count;
            }
            boxWork = totalWork;
            if (totalFound == 0)
                return new long[0];

            var all = new long[totalFound];
            int pos = 0;
            for (int k = 0; k < tasks.Count; ++k) {
                List<long> l = perTask[k];
                if (l == null) continue;
                for (int i = 0; i < l.Count; ++i)
                    all[pos++] = l[i];
            }
            Array.Sort(all);
            if (owner == null)
                return all;
            int unique = 0;
            for (int i = 0; i < all.Length; ++i) {
                if (i == 0 || all[i] != all[i - 1])
                    all[unique++] = all[i];
            }
            if (unique == all.Length)
                return all;
            var dedup = new long[unique];
            Array.Copy(all, dedup, unique);
            return dedup;
        }

        /// <summary>
        /// Query all distinct outlier slots (0 .. O - 1) whose box (or ESC sub-box) overlaps query and is not
        /// strictly apart from query along the outlier's own 4 axes (BoxApart). Deduplicates in O(1) per hit
        /// using a caller-owned stamp array of length OutlierIndices.Length (null when OutBoxOwner == null).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void QueryOutliers(AxisAlignedBox3d query, List<int> rawHits, int[] seenStamp, ref int stamp, List<int> result, bool filterBoxApart = true)
        {
            if (OutTree == null)
                return;
            rawHits.Clear();
            OutTree.Query(query, rawHits);
            int[] owner = OutBoxOwner;
            double x0 = query.Min.x, y0 = query.Min.y, z0 = query.Min.z;
            double x1 = query.Max.x, y1 = query.Max.y, z1 = query.Max.z;
            if (owner == null) {
                for (int i = 0; i < rawHits.Count; ++i) {
                    int oi = rawHits[i];
                    if (filterBoxApart == false || TriangleSeparatingAxes.BoxApart(OutlierAxes, TriangleSeparatingAxes.Stride * oi, x0, y0, z0, x1, y1, z1) == false)
                        result.Add(oi);
                }
                return;
            }
            int s = ++stamp;
            if (s == int.MaxValue) {
                Array.Clear(seenStamp, 0, seenStamp.Length);
                stamp = s = 1;
            }
            for (int i = 0; i < rawHits.Count; ++i) {
                int oi = owner[rawHits[i]];
                if (seenStamp[oi] == s)
                    continue;
                seenStamp[oi] = s;
                if (filterBoxApart == false || TriangleSeparatingAxes.BoxApart(OutlierAxes, TriangleSeparatingAxes.Stride * oi, x0, y0, z0, x1, y1, z1) == false)
                    result.Add(oi);
            }
        }
    }
}
