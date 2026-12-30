using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        internal ExactMeshBoolean runBoolean(List<DMesh3> meshes, List<int> active, bool batchLeaf = false)
        {
            var op = new ExactMeshBoolean(meshes, Operation) { ReadOneSide = false, RefuseInsideOutInputs = false, InputNumbers = active };
            op.CertifiedInputs = SelfIntersectionCertificate.ValidOf(meshes);      // (the result of a step of this pipeline that was clean, handed on as it was)
            op.Orientation = Orientation;
            op.CountInsideOutCells = true;      // (the InsideOutInput refusal and Report.InsideOutCells)
            op.PreserveTriangleGroups = PreserveTriangleGroups;
            op.TrackFaceProvenance = TrackFaceProvenance;
            op.TrackSources = TrackSources && !batchLeaf;
            int[] activeOffsets = null;
            if (GroupOffsets != null) {
                activeOffsets = new int[active.Count];
                for (int k = 0; k < active.Count; ++k)
                    activeOffsets[k] = active[k] < GroupOffsets.Length ? GroupOffsets[active[k]] : 0;
                op.GroupOffsets = activeOffsets;
            }
            if (ConfigureBoolean != null)
                ConfigureBoolean(op);
            // (only in the last run of the route, see conflictRetry; off there too if ConfigureBoolean set it off)
            if (!conflictRun)
                op.RoundingConflictSearch = false;
            // (only in the last run of RepairOnRefusal, see residueRetry; not in the parts of a batched union, whose results are inputs of the next boolean)
            if (residueRun && !batchLeaf) {
                op.AcceptThinRemovedThickness = Math.Max(op.AcceptThinRemovedThickness, ResidueThickness * ExtentOf(meshes));
                op.AcceptInputDegenerates = true;
            }
            if (batchLeaf) {
                // Re-apply pipeline-owned per-leaf arrays after ConfigureBoolean so caller arrays sized for Inputs do not clobber or crash a leaf subset.
                op.GroupOffsets = activeOffsets;
                op.Roles = null;
                op.TrackFaceProvenance = false;
            }
            // (the roles of the inputs the boolean gets, in its order)
            if (InputRoles != null || autoSheet != null) {
                var roles = new List<ExactMeshBoolean.InputRole>(active.Count);
                foreach (int i in active)
                    roles.Add(isSheet(i) ? ExactMeshBoolean.InputRole.Sheet : InputRoles != null && i < InputRoles.Count ? InputRoles[i] : ExactMeshBoolean.InputRole.Solid);
                op.Roles = roles;
                op.SheetUncutSide = UncutSide;
            }
            op.AllowOpenMeshes = false;
            op.StrictRounding = true;
            op.SkipMeshOutput = false;
            if (!AllowInsideOutInputs)
                op.CountInsideOutCells = true;
            op.Cancellation = Cancellation;
            op.RecordCertificate = (Verification & (VerificationModes.ExactQuantities | VerificationModes.TopologyPreservation)) != 0;
            // (the rounding repair that this boolean creates records the components it found, for RoundingVolume / ExactQuantities)
            MeshRoundingRepair.RecordComponentsOfNewRepairs = (Verification & (VerificationModes.RoundingVolume | VerificationModes.ExactQuantities)) != 0;
            try {
                op.Compute();
            } finally {
                MeshRoundingRepair.RecordComponentsOfNewRepairs = false;
            }
            roundingBound = op.Rounding != null ? op.Rounding.MaxLength : 0;
            return op;
        }

        // ---- BatchUnion (4A-2: Morton-ordered batched union tree for dense multi-input Unions) ----

        internal const int BatchUnionMinInputs = 24;
        internal const int BatchUnionGroupSize = 16;
        internal const double BatchUnionMinMeanDegree = 11.0;

        // normalized AABBs cached from the predictor for Morton ordering in the same Compute()
        AxisAlignedBox3d[] batchNormAabbs;
        // number of components removed by rounding on the root merge of a batched union (-1 when single-pass)
        int batchRootRoundingRemoved;
        // thin-part rounding volume change of the root merge of a batched union (for ExactQuantities)
        double batchRootRoundingExplained;
        // total thin components kept across all leaves and merges of a batched union (-1 when single-pass)
        int batchThinComponentsKept;
        // ExactQuantities and TopologyPreservation time spent on non-root leaves and merges
        long batchExactQtyMs, batchTopoMs;
        // ExactQuantities / TopologyPreservation failures detected on non-root leaves or merges
        List<string> batchVerificationFailures;
        // Test-only observer invoked after each batch leaf/merge ExactMeshBoolean completes (null in production)
        internal Action<ExactMeshBoolean, string> BatchOpObserverForTests;

        // 15-axis Separating Axis Theorem for two OBBs in the same normalized coordinate frame (Gottschalk et al. 1996 / Ericson RTCD §4.4.1)
        internal static bool ObbIntersects(ref Box3d a, ref Box3d b)
        {
            Vector3d a0 = a.AxisX, a1 = a.AxisY, a2 = a.AxisZ;
            Vector3d b0 = b.AxisX, b1 = b.AxisY, b2 = b.AxisZ;
            double ea0 = a.Extent.x, ea1 = a.Extent.y, ea2 = a.Extent.z;
            double eb0 = b.Extent.x, eb1 = b.Extent.y, eb2 = b.Extent.z;

            double r00 = a0.Dot(b0), r01 = a0.Dot(b1), r02 = a0.Dot(b2);
            double r10 = a1.Dot(b0), r11 = a1.Dot(b1), r12 = a1.Dot(b2);
            double r20 = a2.Dot(b0), r21 = a2.Dot(b1), r22 = a2.Dot(b2);

            const double eps = 1e-12;
            double ar00 = Math.Abs(r00) + eps, ar01 = Math.Abs(r01) + eps, ar02 = Math.Abs(r02) + eps;
            double ar10 = Math.Abs(r10) + eps, ar11 = Math.Abs(r11) + eps, ar12 = Math.Abs(r12) + eps;
            double ar20 = Math.Abs(r20) + eps, ar21 = Math.Abs(r21) + eps, ar22 = Math.Abs(r22) + eps;

            Vector3d tVec = b.Center - a.Center;
            double t0 = tVec.Dot(a0), t1 = tVec.Dot(a1), t2 = tVec.Dot(a2);

            // Axes A0, A1, A2
            if (Math.Abs(t0) > ea0 + eb0 * ar00 + eb1 * ar01 + eb2 * ar02) return false;
            if (Math.Abs(t1) > ea1 + eb0 * ar10 + eb1 * ar11 + eb2 * ar12) return false;
            if (Math.Abs(t2) > ea2 + eb0 * ar20 + eb1 * ar21 + eb2 * ar22) return false;

            // Axes B0, B1, B2
            if (Math.Abs(t0 * r00 + t1 * r10 + t2 * r20) > ea0 * ar00 + ea1 * ar10 + ea2 * ar20 + eb0) return false;
            if (Math.Abs(t0 * r01 + t1 * r11 + t2 * r21) > ea0 * ar01 + ea1 * ar11 + ea2 * ar21 + eb1) return false;
            if (Math.Abs(t0 * r02 + t1 * r12 + t2 * r22) > ea0 * ar02 + ea1 * ar12 + ea2 * ar22 + eb2) return false;

            // 9 cross-product axes Ai x Bj
            if (Math.Abs(t2 * r10 - t1 * r20) > ea1 * ar20 + ea2 * ar10 + eb1 * ar02 + eb2 * ar01) return false;
            if (Math.Abs(t2 * r11 - t1 * r21) > ea1 * ar21 + ea2 * ar11 + eb0 * ar02 + eb2 * ar00) return false;
            if (Math.Abs(t2 * r12 - t1 * r22) > ea1 * ar22 + ea2 * ar12 + eb0 * ar01 + eb1 * ar00) return false;

            if (Math.Abs(t0 * r20 - t2 * r00) > ea0 * ar20 + ea2 * ar00 + eb1 * ar12 + eb2 * ar11) return false;
            if (Math.Abs(t0 * r21 - t2 * r01) > ea0 * ar21 + ea2 * ar01 + eb0 * ar12 + eb2 * ar10) return false;
            if (Math.Abs(t0 * r22 - t2 * r02) > ea0 * ar22 + ea2 * ar02 + eb0 * ar11 + eb1 * ar10) return false;

            if (Math.Abs(t1 * r00 - t0 * r10) > ea0 * ar10 + ea1 * ar00 + eb1 * ar22 + eb2 * ar21) return false;
            if (Math.Abs(t1 * r01 - t0 * r11) > ea0 * ar11 + ea1 * ar01 + eb0 * ar22 + eb2 * ar20) return false;
            if (Math.Abs(t1 * r02 - t0 * r12) > ea0 * ar12 + ea1 * ar02 + eb0 * ar21 + eb1 * ar20) return false;

            return true;
        }

        static bool IsFiniteVec(Vector3d v)
        {
            return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);
        }

        static bool IsFiniteBox(ref Box3d b)
        {
            return IsFiniteVec(b.Center) && IsFiniteVec(b.AxisX) && IsFiniteVec(b.AxisY) && IsFiniteVec(b.AxisZ) && IsFiniteVec(b.Extent);
        }

        // Collect unique triangle-referenced vertex coordinates of mesh, scaled by 2^-scaleE (exact power-of-two multiply),
        // in ascending vertex-id order so the result is bit-identical across any 2^k scaling of the inputs.
        static Vector3d[] CollectNormalizedUsedVertices(DMesh3 mesh, int scaleE, out AxisAlignedBox3d normBox)
        {
            normBox = AxisAlignedBox3d.Empty;
            if (mesh == null || mesh.TriangleCount == 0)
                return new Vector3d[0];
            int maxV = mesh.MaxVertexID;
            var used = new bool[maxV];
            int count = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                if (!used[tv.a]) { used[tv.a] = true; count++; }
                if (!used[tv.b]) { used[tv.b] = true; count++; }
                if (!used[tv.c]) { used[tv.c] = true; count++; }
            }
            var verts = new Vector3d[count];
            int idx = 0;
            for (int vid = 0; vid < maxV; ++vid) {
                if (!used[vid])
                    continue;
                Vector3d v = mesh.GetVertex(vid);
                Vector3d nv = new Vector3d(
                    ExactPoint3.ScaleB(v.x, -scaleE),
                    ExactPoint3.ScaleB(v.y, -scaleE),
                    ExactPoint3.ScaleB(v.z, -scaleE));
                verts[idx++] = nv;
                normBox.Contain(nv);
            }
            return verts;
        }

        // Global power-of-two exponent S over all triangle-referenced vertices of meshes (so ScaleB(v, -S) lies in [-1, 1]);
        // returns false if any referenced coordinate is non-finite or all meshes have zero magnitude / no triangles.
        static bool TryGlobalScaleExp(IReadOnlyList<DMesh3> meshes, out int scaleE)
        {
            scaleE = 0;
            double maxAbs = 0;
            for (int i = 0; i < meshes.Count; ++i) {
                DMesh3 m = meshes[i];
                if (m == null || m.TriangleCount == 0)
                    continue;
                foreach (int tid in m.TriangleIndices()) {
                    Index3i tv = m.GetTriangle(tid);
                    for (int k = 0; k < 3; ++k) {
                        Vector3d v = m.GetVertex(k == 0 ? tv.a : (k == 1 ? tv.b : tv.c));
                        if (!IsFiniteVec(v))
                            return false;
                        double ax = Math.Abs(v.x), ay = Math.Abs(v.y), az = Math.Abs(v.z);
                        if (ax > maxAbs) maxAbs = ax;
                        if (ay > maxAbs) maxAbs = ay;
                        if (az > maxAbs) maxAbs = az;
                    }
                }
            }
            if (!(maxAbs > 0))
                return false;
            scaleE = CeilLog2(maxAbs);
            return true;
        }

        /// <summary>
        /// Mean pairwise overlap degree using Bounding Sphere ∧ PCA-OBB (ContOrientedBox3 + 15-axis SAT) in a
        /// global power-of-two-normalized frame (ContOrientedBox3 itself is untouched; normalization and per-mesh
        /// centering happen here so 2^k scalings are bit-identical and UTM offsets do not cancel inside PCA).
        /// </summary>
        internal static double ComputeBatchUnionMeanDegree(IReadOnlyList<DMesh3> meshes)
        {
            AxisAlignedBox3d[] unused;
            return ComputeBatchUnionMeanDegree(meshes, out unused);
        }

        static double ComputeBatchUnionMeanDegree(IReadOnlyList<DMesh3> meshes, out AxisAlignedBox3d[] normAabbs)
        {
            normAabbs = null;
            if (meshes == null || meshes.Count < 2)
                return 0.0;
            int scaleE;
            if (!TryGlobalScaleExp(meshes, out scaleE))
                return 0.0;

            int n = meshes.Count;
            normAabbs = new AxisAlignedBox3d[n];
            var hasMesh = new bool[n];
            var sc = new Vector3d[n];
            var sr = new double[n];
            var obbs = new Box3d[n];

            for (int i = 0; i < n; ++i) {
                AxisAlignedBox3d nb;
                Vector3d[] nv = CollectNormalizedUsedVertices(meshes[i], scaleE, out nb);
                normAabbs[i] = nb;
                if (nv.Length == 0)
                    continue;
                hasMesh[i] = true;
                // Center each mesh around its own normalized AABB center and locally prescale by a power of two
                // before ContOrientedBox3 so UTM offsets cancel and mixed-exponent outliers (>= 1e154) cannot underflow
                // PCA covariance or squared radii, while preserving bit-identity under global 2^k scaling.
                Vector3d origin = nb.Center;
                var shifted = new Vector3d[nv.Length];
                double localMax = 0;
                for (int k = 0; k < nv.Length; ++k) {
                    Vector3d s = nv[k] - origin;
                    shifted[k] = s;
                    double ax = Math.Abs(s.x), ay = Math.Abs(s.y), az = Math.Abs(s.z);
                    if (ax > localMax) localMax = ax;
                    if (ay > localMax) localMax = ay;
                    if (az > localMax) localMax = az;
                }
                int localE = localMax > 0 ? CeilLog2(localMax) : 0;
                if (localE != 0) {
                    for (int k = 0; k < shifted.Length; ++k)
                        shifted[k] = new Vector3d(
                            ExactPoint3.ScaleB(shifted[k].x, -localE),
                            ExactPoint3.ScaleB(shifted[k].y, -localE),
                            ExactPoint3.ScaleB(shifted[k].z, -localE));
                }

                var fit = new ContOrientedBox3(shifted);
                Box3d obb = (fit.ResultValid && IsFiniteBox(ref fit.Box))
                    ? fit.Box
                    : new Box3d(Vector3d.Zero, new Vector3d(
                        ExactPoint3.ScaleB(nb.Extents.x, -localE),
                        ExactPoint3.ScaleB(nb.Extents.y, -localE),
                        ExactPoint3.ScaleB(nb.Extents.z, -localE)));

                Vector3d cLocal = obb.Center;
                double r2 = 0;
                for (int k = 0; k < shifted.Length; ++k) {
                    double d2 = shifted[k].DistanceSquared(cLocal);
                    if (d2 > r2) r2 = d2;
                }
                double radius = Math.Sqrt(r2);
                if (localE != 0) {
                    cLocal = new Vector3d(
                        ExactPoint3.ScaleB(cLocal.x, localE),
                        ExactPoint3.ScaleB(cLocal.y, localE),
                        ExactPoint3.ScaleB(cLocal.z, localE));
                    obb.Extent = new Vector3d(
                        ExactPoint3.ScaleB(obb.Extent.x, localE),
                        ExactPoint3.ScaleB(obb.Extent.y, localE),
                        ExactPoint3.ScaleB(obb.Extent.z, localE));
                    radius = ExactPoint3.ScaleB(radius, localE);
                }
                obb.Center = cLocal + origin;
                obbs[i] = obb;
                sc[i] = obb.Center;
                sr[i] = radius;
            }

            // Deterministic 1D Sweep-and-Prune on the widest normalized AABB axis (O(N log N + K) instead of O(N^2);
            // examines the exact same AABB-overlapping pairs and is bit-identical under global 2^k coordinate scaling).
            var activeIds = new List<int>(n);
            AxisAlignedBox3d globalBox = AxisAlignedBox3d.Empty;
            for (int i = 0; i < n; ++i) {
                if (!hasMesh[i])
                    continue;
                activeIds.Add(i);
                globalBox.Contain(normAabbs[i]);
            }
            int activeCount = activeIds.Count;
            if (activeCount < 2)
                return 0.0;

            Vector3d span = globalBox.Max - globalBox.Min;
            int sweepAxis = 0;
            double bestSpan = span.x;
            if (span.y > bestSpan) { sweepAxis = 1; bestSpan = span.y; }
            if (span.z > bestSpan) { sweepAxis = 2; }

            AxisAlignedBox3d[] aabbsLocal = normAabbs;
            var sweepOrder = activeIds.ToArray();
            Array.Sort(sweepOrder, (a, b) => {
                double ma = aabbsLocal[a].Min[sweepAxis], mb = aabbsLocal[b].Min[sweepAxis];
                return ma != mb ? ma.CompareTo(mb) : a.CompareTo(b);
            });

            long bothSum = 0;
            for (int p = 0; p < activeCount; ++p) {
                int i = sweepOrder[p];
                double maxI = normAabbs[i].Max[sweepAxis];
                for (int q = p + 1; q < activeCount; ++q) {
                    int j = sweepOrder[q];
                    if (normAabbs[j].Min[sweepAxis] > maxI)
                        break;
                    if (!normAabbs[i].Intersects(normAabbs[j]))
                        continue;
                    int u = i < j ? i : j;
                    int v = i < j ? j : i;
                    double rSum = sr[u] + sr[v];
                    Vector3d diff = sc[u] - sc[v];
                    if (rSum > 0 && rSum < 1e-150) {
                        int pe = CeilLog2(rSum);
                        rSum = ExactPoint3.ScaleB(rSum, -pe);
                        diff = new Vector3d(
                            ExactPoint3.ScaleB(diff.x, -pe),
                            ExactPoint3.ScaleB(diff.y, -pe),
                            ExactPoint3.ScaleB(diff.z, -pe));
                    }
                    if (diff.LengthSquared > rSum * rSum)
                        continue;
                    if (ObbIntersects(ref obbs[u], ref obbs[v]))
                        bothSum += 2;
                }
            }
            return (double)bothSum / activeCount;
        }

        static uint Part1By2(uint x)
        {
            x &= 0x000003ffu;
            x = (x | (x << 16)) & 0x030000ffu;
            x = (x | (x << 8)) & 0x0300f00fu;
            x = (x | (x << 4)) & 0x030c30c3u;
            x = (x | (x << 2)) & 0x09249249u;
            return x;
        }

        static uint Quantize10(double c, double min, double span)
        {
            if (!(span > 0))
                return 0;
            double v = (c - min) / span * 1023.0;
            if (v <= 0 || double.IsNaN(v))
                return 0;
            if (v >= 1023.0)
                return 1023u;
            return (uint)v;
        }

        /// <summary>
        /// Deterministic 30-bit Morton spatial ordering of meshes (tie-broken by original index), computed from
        /// power-of-two-normalized bounding box centers so 2^k scalings produce the exact same order.
        /// </summary>
        internal static int[] MortonOrderIndices(IReadOnlyList<DMesh3> meshes, AxisAlignedBox3d[] normAabbs = null)
        {
            if (meshes == null)
                return new int[0];
            int n = meshes.Count;
            var order = new int[n];
            for (int i = 0; i < n; ++i)
                order[i] = i;
            if (n <= 1)
                return order;

            if (normAabbs == null) {
                int scaleE;
                if (!TryGlobalScaleExp(meshes, out scaleE))
                    return order;
                normAabbs = new AxisAlignedBox3d[n];
                for (int i = 0; i < n; ++i) {
                    AxisAlignedBox3d nb;
                    CollectNormalizedUsedVertices(meshes[i], scaleE, out nb);
                    normAabbs[i] = nb;
                }
            }

            AxisAlignedBox3d all = AxisAlignedBox3d.Empty;
            var centers = new Vector3d[n];
            for (int i = 0; i < n; ++i) {
                if (meshes[i] != null && meshes[i].TriangleCount > 0) {
                    centers[i] = normAabbs[i].Center;
                    all.Contain(centers[i]);
                }
            }
            Vector3d d = all.Max - all.Min;
            var keys = new uint[n];
            for (int i = 0; i < n; ++i) {
                if (meshes[i] == null || meshes[i].TriangleCount == 0) {
                    keys[i] = 0;
                    continue;
                }
                uint x = Quantize10(centers[i].x, all.Min.x, d.x);
                uint y = Quantize10(centers[i].y, all.Min.y, d.y);
                uint z = Quantize10(centers[i].z, all.Min.z, d.z);
                keys[i] = (Part1By2(x) << 2) | (Part1By2(y) << 1) | Part1By2(z);
            }
            Array.Sort(order, (a, b) => keys[a] != keys[b] ? keys[a].CompareTo(keys[b]) : a.CompareTo(b));
            return order;
        }

        bool shouldBatchUnion(List<DMesh3> used, List<int> active, bool anyOpen, out double meanDegree, out int groupSize)
        {
            meanDegree = 0;
            groupSize = BatchUnionGroupSize;
            batchNormAabbs = null;
            if (Operation != ExactMeshBoolean.Operations.Union || anyOpen)
                return false;
            if (InputRoles != null)
                for (int i = 0; i < InputRoles.Count; ++i)
                    if (InputRoles[i] != ExactMeshBoolean.InputRole.Solid)
                        return false;
            int nonEmpty = 0;
            for (int i = 0; i < used.Count; ++i)
                if (used[i].TriangleCount > 0)
                    nonEmpty++;
            if (nonEmpty < 3)
                return false;
            if (TrackFaceProvenance) {
                if (BatchUnion == BatchUnionModes.ForceBatched || nonEmpty >= BatchUnionMinInputs)
                    step("BatchUnion", -1, "BatchUnion = " + BatchUnion + " skipped because TrackFaceProvenance requires a single arrangement", "stays single-pass");
                return false;
            }
            if (BatchUnion == BatchUnionModes.Auto && nonEmpty < BatchUnionMinInputs)
                return false;

            var inv = System.Globalization.CultureInfo.InvariantCulture;
            meanDegree = ComputeBatchUnionMeanDegree(used, out batchNormAabbs);
            if (BatchUnion == BatchUnionModes.Auto) {
                if (meanDegree < BatchUnionMinMeanDegree) {
                    step("BatchUnion", -1, "BatchUnion = Auto (N = " + nonEmpty.ToString(inv) + ", mean Sphere ^ PCA-OBB degree = " + meanDegree.ToString("F2", inv) + " < " + BatchUnionMinMeanDegree.ToString("F1", inv) + ")", "stays single-pass");
                    return false;
                }
                groupSize = BatchUnionGroupSize;
                return true;
            }
            // ForceBatched
            groupSize = nonEmpty > BatchUnionGroupSize ? BatchUnionGroupSize : (nonEmpty + 1) / 2;
            return true;
        }

        ExactMeshBoolean runBooleanBatchMerge(DMesh3 left, DMesh3 right, int rightOrigActive)
        {
            var meshes = new List<DMesh3>(2) { left, right };
            var op = new ExactMeshBoolean(meshes, ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false };
            op.Orientation = Orientation;
            op.CountInsideOutCells = rightOrigActive >= 0;
            op.PreserveTriangleGroups = PreserveTriangleGroups;
            op.TrackFaceProvenance = false;
            int[] mergeOffsets = (GroupOffsets != null && rightOrigActive >= 0)
                ? new[] { 0, rightOrigActive < GroupOffsets.Length ? GroupOffsets[rightOrigActive] : 0 }
                : null;
            op.GroupOffsets = mergeOffsets;
            if (ConfigureBoolean != null)
                ConfigureBoolean(op);
            // (only in the last run of the route, see conflictRetry; off there too if ConfigureBoolean set it off)
            if (!conflictRun)
                op.RoundingConflictSearch = false;
            // Re-apply pipeline-owned per-input merge settings so a ConfigureBoolean callback written for single-pass
            // inputs cannot apply full-input-length per-input arrays to a 2-input subtree merge.
            op.GroupOffsets = mergeOffsets;
            op.Roles = null;
            op.TrackFaceProvenance = false;
            op.AllowOpenMeshes = false;
            op.StrictRounding = true;
            op.SkipMeshOutput = false;
            if (!AllowInsideOutInputs && rightOrigActive >= 0)
                op.CountInsideOutCells = true;
            op.Cancellation = Cancellation;
            op.RecordCertificate = (Verification & (VerificationModes.ExactQuantities | VerificationModes.TopologyPreservation)) != 0;
            MeshRoundingRepair.RecordComponentsOfNewRepairs = (Verification & (VerificationModes.RoundingVolume | VerificationModes.ExactQuantities)) != 0;
            try {
                op.Compute();
            } finally {
                MeshRoundingRepair.RecordComponentsOfNewRepairs = false;
            }
            return op;
        }

        sealed class BatchUnionAccumulator
        {
            public readonly List<MeshRoundingRepair.RemovedComponentInfo> AllRemoved = new List<MeshRoundingRepair.RemovedComponentInfo>();
            public readonly SortedSet<int> OutsideZeroOneSet = new SortedSet<int>();
            public readonly List<string> VerificationFailures = new List<string>();
            public int TotalInsideOut;
            public int TotalInsideOutUndecided;
            public int TotalThinComponentsKept;
            public bool AnyRoundingRan;
            public double NetRoundingDelta;
            public double TotalThinExplained;
            public int TotalThinParts;
            public long TotalMeasureMs;
            public long TotalExactQtyMs;
            public long TotalTopoMs;
        }

        // Consumes status, rounding diagnostics, inside-out checks, and (for non-root nodes) ExactQuantities /
        // TopologyPreservation checks from one leaf or binary merge op of runBatchUnion.
        // For leaf ops, checkInsideOut is true and opActive maps every operand index to its original pipeline index.
        // For merge ops with a raw 3rd input (rightRaw >= 0), checkInsideOut is true and singleRawRightIndex == rightRaw
        // (only operand 1 is a raw caller input; operand 0 is an already-checked subtree).
        bool consumeBatchOpResult(ExactMeshBoolean op, List<int> opActive, bool checkInsideOut, int singleRawRightIndex,
            bool isRoot, string nodeLabel, bool needThinChange, double batchExactFloor, BatchUnionAccumulator acc, Stopwatch clock, Stopwatch total,
            ref double levelMaxBound, out DMesh3 resultMesh, out bool thinOnly, out double thinExplained)
        {
            resultMesh = null;
            thinOnly = false;
            thinExplained = 0;
            BooleanStatus = op.Status;
            if (op.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
                return fail(PipelineStatus.Cancelled, "cancelled", total);
            }
            if (op.Status == ExactMeshBoolean.BooleanStatus.InconsistentOrientation || op.Status == ExactMeshBoolean.BooleanStatus.SelfIntersectingInconsistent) {
                Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
                // (the operands of a merge are not the inputs of the same numbers)
                return fail(PipelineStatus.InconsistentOrientation, (opActive != null ? "" : nodeLabel + " (input mesh 0 is a union of some of the inputs, input mesh 1 " +
                    (singleRawRightIndex >= 0 ? "is input " + singleRawRightIndex : "too") + "): ") + op.Error, total);
            }
            if (op.Status == ExactMeshBoolean.BooleanStatus.InvalidInput) {
                Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
                return fail(PipelineStatus.InvalidInput, op.Error, total);
            }
            thinOnly = op.Status == ExactMeshBoolean.BooleanStatus.RoundingNotClean && OnlyThinComponents(op.Rounding);
            if (op.Rounding != null) {
                acc.AllRemoved.AddRange(op.Rounding.RemovedComponentInfos);
                acc.AnyRoundingRan = true;
                acc.NetRoundingDelta += op.Rounding.VolumeAfter - op.Rounding.VolumeBefore;
                if (op.Rounding.MaxLength > levelMaxBound)
                    levelMaxBound = op.Rounding.MaxLength;
                if (thinOnly)
                    acc.TotalThinComponentsKept += op.Rounding.ScaleDisparity;
                captureRoundingDiagnostics(op.Rounding);
            }
            if (op.Status != ExactMeshBoolean.BooleanStatus.Success && !thinOnly) {
                Report.RoundingRemoved = acc.AllRemoved;
                Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
                return fail(op.Status == ExactMeshBoolean.BooleanStatus.OpenInput ? PipelineStatus.OpenInput : PipelineStatus.BooleanFailed, op.Status + ": " + (op.Status == ExactMeshBoolean.BooleanStatus.OpenInput ? OpenInputText : op.Error), total);
            }
            if (checkInsideOut) {
                int insideOutCount = singleRawRightIndex >= 0 && op.InsideOutCellsOfInput != null && op.InsideOutCellsOfInput.Length > 1
                    ? op.InsideOutCellsOfInput[1]
                    : op.InsideOutCells;
                acc.TotalInsideOut += insideOutCount;
                // ExactMeshBoolean.InsideOutUndecided is boolean-wide (no per-input array); keep conservative fail-closed tracking when checking a raw input.
                acc.TotalInsideOutUndecided += op.InsideOutUndecided;
                if (op.InsideOutCellsOfInput != null) {
                    var ioList = new List<int>();
                    if (singleRawRightIndex >= 0) {
                        if (op.InsideOutCellsOfInput.Length > 1 && op.InsideOutCellsOfInput[1] > 0)
                            ioList.Add(singleRawRightIndex);
                    } else {
                        for (int k = 0; k < op.InsideOutCellsOfInput.Length && k < opActive.Count; ++k)
                            if (op.InsideOutCellsOfInput[k] > 0)
                                ioList.Add(opActive[k]);
                    }
                    if (ioList.Count > 0)
                        lastInsideOutInputs = ioList;
                }
                if (op.WindingOutsideZeroOneOfInput != null) {
                    if (singleRawRightIndex >= 0) {
                        if (op.WindingOutsideZeroOneOfInput.Length > 1 && op.WindingOutsideZeroOneOfInput[1])
                            acc.OutsideZeroOneSet.Add(singleRawRightIndex);
                    } else {
                        for (int k = 0; k < op.WindingOutsideZeroOneOfInput.Length && k < opActive.Count; ++k)
                            if (op.WindingOutsideZeroOneOfInput[k])
                                acc.OutsideZeroOneSet.Add(opActive[k]);
                    }
                }
                if (op.InsideOutUndecided > 0 && !AllowInsideOutInputs) {
                    Report.InsideOutCells = acc.TotalInsideOut;
                    Report.InsideOutUndecided = acc.TotalInsideOutUndecided;
                    Report.InputsWithWindingOutsideZeroOne.AddRange(acc.OutsideZeroOneSet);
                    Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
                    return fail(PipelineStatus.InsideOutInput, op.InsideOutUndecided + " component(s) of the closed inputs could not be tested for being inside-out (no ray found); set AllowInsideOutInputs to use them as they are", total);
                }
                if (insideOutCount > 0 && !AllowInsideOutInputs) {
                    Report.InsideOutCells = acc.TotalInsideOut;
                    Report.InsideOutUndecided = acc.TotalInsideOutUndecided;
                    Report.InputsWithWindingOutsideZeroOne.AddRange(acc.OutsideZeroOneSet);
                    Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
                    List<int> adviceActive = singleRawRightIndex >= 0
                        ? new List<int> { -1, singleRawRightIndex }
                        : opActive;
                    int adviceStart = singleRawRightIndex >= 0 ? 1 : 0;
                    return fail(PipelineStatus.InsideOutInput, insideOutCount + " component(s) of the closed inputs are inside-out (the winding number in front of them is negative: an empty or reversed solid, not what the surface encloses); " +
                        InsideOutAdvice(op, adviceActive, Report.RepairedInputs, adviceStart), total);
                }
            }

            resultMesh = thinOnly ? op.Rounding.Mesh : op.Result;
            if (needThinChange && op.Rounding != null) {
                clock.Stop();
                try {
                    var partsClock = Stopwatch.StartNew();
                    int parts;
                    thinExplained = RoundingVolumeThinChangeOf(op.Rounding, resultMesh, out parts);
                    acc.TotalThinExplained += thinExplained;
                    acc.TotalThinParts += parts;
                    acc.TotalMeasureMs += partsClock.ElapsedMilliseconds;
                } finally {
                    clock.Start();
                }
            }
            if (!isRoot && (Verification & VerificationModes.ExactQuantities) != 0) {
                clock.Stop();
                try {
                    var qtyClock = Stopwatch.StartNew();
                    double vLo, vHi, aLo, aHi;
                    bool okQty = ComputeExactQuantities(op, out vLo, out vHi, out aLo, out aHi);
                    double rVol = ComponentShiftedVolume(resultMesh);
                    if (!okQty) {
                        if (resultMesh.TriangleCount > 0)
                            acc.VerificationFailures.Add("ExactQuantities (" + nodeLabel + "): exact boolean surface was not recorded for a non-empty result");
                    } else {
                        double floor = batchExactFloor;
                        double adjusted = rVol - thinExplained;
                        double dV = adjusted < vLo ? vLo - adjusted : (adjusted > vHi ? adjusted - vHi : 0.0);
                        double basis = Math.Max(Math.Abs(vLo), Math.Abs(vHi));
                        var ci = System.Globalization.CultureInfo.InvariantCulture;
                        if (!IsFinite(vLo) || !IsFinite(vHi) || !IsFinite(aLo) || !IsFinite(aHi) || !IsFinite(rVol) || !IsFinite(thinExplained) || !IsFinite(dV) || !IsFinite(floor))
                            acc.VerificationFailures.Add("ExactQuantities (" + nodeLabel + "): exact or rounded quantity is not finite (volume [" + vLo.ToString("G6", ci) + ", " + vHi.ToString("G6", ci) + "], area [" + aLo.ToString("G6", ci) + ", " + aHi.ToString("G6", ci) + "], rounded " + rVol.ToString("G6", ci) + ")");
                        else if (!double.IsPositiveInfinity(MaxRoundingVolumeChange) && (basis > 0 ? dV > MaxRoundingVolumeChange * basis : dV > 0) && dV > floor)
                            acc.VerificationFailures.Add("ExactQuantities (" + nodeLabel + "): rounded volume " + rVol.ToString("G6", ci) + " (adjusted " + adjusted.ToString("G6", ci) + ") differs from exact volume interval [" + vLo.ToString("G6", ci) + ", " + vHi.ToString("G6", ci)
                                + "] by " + dV.ToString("G6", ci) + ", more than MaxRoundingVolumeChange " + MaxRoundingVolumeChange.ToString("G6", ci) + " and floor " + floor.ToString("G6", ci));
                    }
                    acc.TotalExactQtyMs += qtyClock.ElapsedMilliseconds;
                } finally {
                    clock.Start();
                }
            }
            if (!isRoot && (Verification & VerificationModes.TopologyPreservation) != 0) {
                clock.Stop();
                try {
                    var topoClock = Stopwatch.StartNew();
                    if (op.CertificateAssembled == null) {
                        if (resultMesh.TriangleCount > 0)
                            acc.VerificationFailures.Add("TopologyPreservation (" + nodeLabel + "): exact boolean surface was not recorded for a non-empty result");
                    } else {
                        TopologySnapshot eT = MeasureTopology(op.CertificateAssembled);
                        TopologySnapshot rT = MeasureTopology(resultMesh);
                        int removedHere = op.Rounding != null ? op.Rounding.RemovedComponentInfos.Count : 0;
                        string why;
                        if (!TopologyMatches(eT, rT, removedHere, out why))
                            acc.VerificationFailures.Add("TopologyPreservation (" + nodeLabel + ", exact -> rounded): " + why);
                    }
                    acc.TotalTopoMs += topoClock.ElapsedMilliseconds;
                } finally {
                    clock.Start();
                }
            }
            return true;
        }

        bool runBatchUnion(List<DMesh3> used, List<int> active, double meanDegree, int groupSize, Stopwatch total,
            out ExactMeshBoolean rootOp, out DMesh3 finalMesh, out bool finalThinOnly)
        {
            rootOp = null;
            finalMesh = null;
            finalThinOnly = false;
            var clock = Stopwatch.StartNew();
            var inv = System.Globalization.CultureInfo.InvariantCulture;

            // (with groups kept, a coplanar overlap takes the group of the lowest input. Each node of the tree prefers its left side, so the
            // inputs stay in their order; reordering them for locality would break that)
            int[] morton = PreserveTriangleGroups ? null : MortonOrderIndices(used, batchNormAabbs);
            var orderedIdx = new List<int>(used.Count);
            for (int k = 0; k < used.Count; ++k) {
                int u = morton == null ? k : morton[k];
                if (used[u].TriangleCount > 0)
                    orderedIdx.Add(u);
            }

            int m = orderedIdx.Count;
            var acc = new BatchUnionAccumulator();
            double totalRoundingBound = 0;
            bool needThinChange = (Verification & (VerificationModes.RoundingVolume | VerificationModes.ExactQuantities)) != 0;
            double batchExactFloor = 0;
            if ((Verification & VerificationModes.ExactQuantities) != 0) {
                clock.Stop();
                try {
                    var floorClock = Stopwatch.StartNew();
                    batchExactFloor = RoundingVolumeFloor();
                    acc.TotalExactQtyMs += floorClock.ElapsedMilliseconds;
                } finally {
                    clock.Start();
                }
            }

            // Current level items: (mesh, rawOriginalActiveIndex or -1 if already processed by a boolean leaf)
            var curMeshes = new List<DMesh3>();
            var curRawActive = new List<int>();
            int leafCount = 0;
            double leafMaxBound = 0;

            for (int pos = 0; pos < m;) {
                if (Cancellation.IsCancellationRequested) {
                    Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
                    return fail(PipelineStatus.Cancelled, "cancelled", total);
                }
                int remaining = m - pos;
                int len = remaining < groupSize ? remaining : groupSize;
                // Avoid a size-1 tail leaf when m >= 4 so every input goes through a leaf boolean with full checks/offsets
                if (m >= 4 && remaining == groupSize + 1)
                    len = groupSize - 1;

                if (len == 1) {
                    int ui = orderedIdx[pos];
                    curMeshes.Add(used[ui]);
                    curRawActive.Add(active[ui]);
                    pos += 1;
                    continue;
                }

                var leafMeshes = new List<DMesh3>(len);
                var leafActive = new List<int>(len);
                for (int j = 0; j < len; ++j) {
                    int ui = orderedIdx[pos + j];
                    leafMeshes.Add(used[ui]);
                    leafActive.Add(active[ui]);
                }
                pos += len;
                leafCount++;

                ExactMeshBoolean leafOp = runBoolean(leafMeshes, leafActive, batchLeaf: true);
                string leafLabel = "batch leaf " + leafCount.ToString(inv);
                BatchOpObserverForTests?.Invoke(leafOp, leafLabel);
                DMesh3 leafMesh;
                bool leafThinOnly;
                double leafThinExplained;
                if (!consumeBatchOpResult(leafOp, leafActive, true, -1, false, leafLabel, needThinChange, batchExactFloor, acc, clock, total,
                    ref leafMaxBound, out leafMesh, out leafThinOnly, out leafThinExplained))
                    return false;
                curMeshes.Add(leafMesh);
                curRawActive.Add(-1);
            }
            totalRoundingBound += leafMaxBound;

            int mergeCount = 0;
            ExactMeshBoolean lastOp = null;
            bool lastThinOnly = false;
            while (curMeshes.Count > 1) {
                var nextMeshes = new List<DMesh3>((curMeshes.Count + 1) / 2);
                var nextRawActive = new List<int>((curMeshes.Count + 1) / 2);
                double levelMaxBound = 0;
                for (int i = 0; i < curMeshes.Count; i += 2) {
                    if (Cancellation.IsCancellationRequested) {
                        Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
                        return fail(PipelineStatus.Cancelled, "cancelled", total);
                    }
                    if (i + 1 == curMeshes.Count) {
                        nextMeshes.Add(curMeshes[i]);
                        nextRawActive.Add(curRawActive[i]);
                        continue;
                    }
                    bool isRoot = curMeshes.Count == 2;
                    int rightRaw = curRawActive[i + 1];
                    mergeCount++;
                    ExactMeshBoolean mergeOp = runBooleanBatchMerge(curMeshes[i], curMeshes[i + 1], rightRaw);
                    string mergeLabel = "batch merge " + mergeCount.ToString(inv);
                    BatchOpObserverForTests?.Invoke(mergeOp, mergeLabel);
                    DMesh3 mergeMesh;
                    bool mergeThinOnly;
                    double mergeThinExplained;
                    if (!consumeBatchOpResult(mergeOp, null, rightRaw >= 0, rightRaw, isRoot, mergeLabel, needThinChange, batchExactFloor, acc, clock, total,
                        ref levelMaxBound, out mergeMesh, out mergeThinOnly, out mergeThinExplained))
                        return false;
                    nextMeshes.Add(mergeMesh);
                    nextRawActive.Add(-1);
                    if (isRoot) {
                        lastOp = mergeOp;
                        lastThinOnly = mergeThinOnly;
                        batchRootRoundingExplained = mergeThinExplained;
                    }
                }
                totalRoundingBound += levelMaxBound;
                curMeshes = nextMeshes;
                curRawActive = nextRawActive;
            }

            Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
            rootOp = lastOp;
            finalMesh = curMeshes[0];
            finalThinOnly = lastThinOnly;
            BooleanStatus = rootOp.Status;
            Report.RoundingRemoved = acc.AllRemoved;
            Report.InsideOutCells = acc.TotalInsideOut;
            Report.InsideOutUndecided = acc.TotalInsideOutUndecided;
            Report.InputsWithWindingOutsideZeroOne.AddRange(acc.OutsideZeroOneSet);
            roundingRan = acc.AnyRoundingRan;
            roundingBound = totalRoundingBound;
            roundingExplained = acc.TotalThinExplained;
            roundingThinParts = acc.TotalThinParts;
            roundingMeasureMs = acc.TotalMeasureMs;
            batchRootRoundingRemoved = rootOp.Rounding != null ? rootOp.Rounding.RemovedComponentInfos.Count : 0;
            batchThinComponentsKept = acc.TotalThinComponentsKept;
            batchExactQtyMs = acc.TotalExactQtyMs;
            batchTopoMs = acc.TotalTopoMs;
            batchVerificationFailures = acc.VerificationFailures.Count > 0 ? acc.VerificationFailures : null;
            if (acc.AnyRoundingRan) {
                double finalVol = rootOp.Rounding != null ? rootOp.Rounding.VolumeAfter : ComponentShiftedVolume(finalMesh);
                Report.RoundingVolumeAfter = finalVol;
                Report.RoundingVolumeBefore = finalVol - acc.NetRoundingDelta;
            }
            step("BatchUnion", -1,
                "BatchUnion = " + BatchUnion + " (N = " + m.ToString(inv) + ", mean Sphere ^ PCA-OBB degree = " + meanDegree.ToString("F2", inv) + ")",
                (morton == null ? "Batches in input order of " : "Morton-ordered batches of ") + groupSize.ToString(inv) + " + balanced binary merge tree (" + leafCount.ToString(inv) + " leaves, " + mergeCount.ToString(inv) + " merges; multi-pass rounding)");
            return true;
        }

        // ---- Verification ----

        // the run's boolean ran a rounding repair (Report.RoundingVolumeBefore and After are its volumes)
        bool roundingRan;
        // RoundingVolume: the signed change of the volume of the thin parts of the run's boolean result (RoundingVolumeThinChangeOf), their number, and the
        // time that measuring them took
        double roundingExplained;
        int roundingThinParts;
        long roundingMeasureMs;
        // ExactQuantities: whether the exact surface E_s was measured, the local-shifted rounded volume before MinThickness/reduction, and time taken
        bool exactQtyMeasured;
        double exactRoundedVolume;
        long exactQtyMeasureMs;
        // TopologyPreservation: snapshots of exact E_s, post-rounding, pre-reduction (post-MinThickness), and final post-reduction meshes
        bool topoMeasured;
        long topoMeasureMs;
        TopologySnapshot exactTopo, roundedTopo, preReduceTopo, reducedTopo;
        // the bound that the rounding repair of the run's last boolean applied (MeshRoundingRepair.MaxLength: the largest over the components of the mesh before
        // the repair), 0 if it did not run
        double roundingBound;
        // the samples that NoInventedSurface measured in the run and how many of them needed the exact search (see NearestInputDistance)
        internal long VerificationSamples, VerificationFallbacks;
    }
}
