// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using gs;

namespace g3
{
    public partial class ExactMeshSweptVolume
    {
        static readonly double MinExtent = ExactPoint3.ScaleB(1.0, -900);
        static readonly double MaxExtent = ExactPoint3.ScaleB(1.0, 900);

        void reset_outputs()
        {
            Status = SweepStatus.NotComputed;
            Error = null;
            Result = null;
            SegmentCount = 0;
            Contacts = 0;
            CancelledTrianglePairs = 0;
            RoundingClean = false;
            UsedBatchedTree = false;
            MaxExcess = 0;
            MaxRoundingDrift = 0;
            HullCount = 0;
            LargestStepCount = 0;
            SurfacePieceCount = 0;
            preparedDrift = worldRepairDrift = 0;
            LastPlaneNet = null;
            netCycle = null;
            netAdded = null;
            netWeights = null;
        }

        bool fail(SweepStatus status, string error)
        {
            Status = status;
            Error = error;
            Result = null;
            RoundingClean = false;
            return false;
        }

        bool is_cancelled()
        {
            return Cancellation.IsCancellationRequested;
        }

        ExactMeshBoolean track_boolean(ExactMeshBoolean op)
        {
            Action<ExactMeshBoolean> hook = BooleanCreatedHook;
            if (hook != null)
                hook(op);
            return op;
        }

        bool validate_and_collect(
            out List<Vector3d> vertsOrig,
            out List<Index3i> trisOrig,
            out AxisAlignedBox3d toolBox,
            out List<Vector3d> dedupWaypoints,
            out AxisAlignedBox3d pathBox,
            out SweepStatus errStatus,
            out string errMsg)
        {
            vertsOrig = null;
            trisOrig = null;
            toolBox = AxisAlignedBox3d.Empty;
            dedupWaypoints = null;
            pathBox = AxisAlignedBox3d.Empty;
            errStatus = SweepStatus.Success;
            errMsg = null;

            if (is_cancelled()) {
                errStatus = SweepStatus.Cancelled;
                errMsg = "cancelled";
                return false;
            }
            if (MaxPieces < 0) {
                errStatus = SweepStatus.InvalidParameters;
                errMsg = "MaxPieces must not be negative";
                return false;
            }
            if (MaxCycleEntries < 0) {
                errStatus = SweepStatus.InvalidParameters;
                errMsg = "MaxCycleEntries must not be negative";
                return false;
            }
            if (BatchSegments < 0) {
                errStatus = SweepStatus.InvalidParameters;
                errMsg = "BatchSegments must not be negative";
                return false;
            }
            if (RepairRetryOrders < 0 || RepairRetryOrders > 3) {
                errStatus = SweepStatus.InvalidParameters;
                errMsg = "RepairRetryOrders must be in [0, 3]";
                return false;
            }
            if (Tool == null || Tool.TriangleCount == 0) {
                errStatus = SweepStatus.InvalidInput;
                errMsg = "tool mesh is null or empty";
                return false;
            }
            if (Waypoints == null || Waypoints.Count == 0) {
                errStatus = SweepStatus.InvalidInput;
                errMsg = "waypoints list is null or empty";
                return false;
            }

            dedupWaypoints = new List<Vector3d>(Waypoints.Count);
            for (int i = 0; i < Waypoints.Count; ++i) {
                Vector3d p = Waypoints[i];
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z)) {
                    errStatus = SweepStatus.InvalidInput;
                    errMsg = "waypoints contain non-finite coordinates";
                    return false;
                }
                Vector3d cp = canon_pos(p);
                if (dedupWaypoints.Count == 0 || !exact_vec_eq(dedupWaypoints[dedupWaypoints.Count - 1], cp)) {
                    dedupWaypoints.Add(cp);
                    pathBox.Contain(cp);
                }
            }

            var posToIdx = new Dictionary<ExactPosKey, int>(Tool.VertexCount);
            vertsOrig = new List<Vector3d>(Tool.VertexCount);
            trisOrig = new List<Index3i>(Tool.TriangleCount);
            foreach (int tid in Tool.TriangleIndices()) {
                Index3i t = Tool.GetTriangle(tid);
                Vector3d a = Tool.GetVertex(t.a);
                Vector3d b = Tool.GetVertex(t.b);
                Vector3d c = Tool.GetVertex(t.c);
                if (!MathUtil.IsFinite(a.x) || !MathUtil.IsFinite(a.y) || !MathUtil.IsFinite(a.z)
                    || !MathUtil.IsFinite(b.x) || !MathUtil.IsFinite(b.y) || !MathUtil.IsFinite(b.z)
                    || !MathUtil.IsFinite(c.x) || !MathUtil.IsFinite(c.y) || !MathUtil.IsFinite(c.z)) {
                    errStatus = SweepStatus.InvalidInput;
                    errMsg = "tool mesh contains non-finite vertex coordinates";
                    return false;
                }
                Vector3d ca = canon_pos(a);
                Vector3d cb = canon_pos(b);
                Vector3d cc = canon_pos(c);
                if (exact_vec_eq(ca, cb) || exact_vec_eq(cb, cc) || exact_vec_eq(cc, ca))
                    continue;
                int ia = map_vert_pos(ca, posToIdx, vertsOrig, ref toolBox);
                int ib = map_vert_pos(cb, posToIdx, vertsOrig, ref toolBox);
                int ic = map_vert_pos(cc, posToIdx, vertsOrig, ref toolBox);
                trisOrig.Add(new Index3i(ia, ib, ic));
            }
            if (trisOrig.Count == 0) {
                errStatus = SweepStatus.InvalidInput;
                errMsg = "tool mesh has no non-degenerate triangles";
                return false;
            }

            double toolExtent = safe_box_extent(toolBox);
            if (!MathUtil.IsFinite(toolExtent) || toolExtent < MinExtent || toolExtent > MaxExtent) {
                errStatus = SweepStatus.InvalidInput;
                errMsg = "tool mesh extent is zero or outside supported range [2^-900, 2^900]";
                return false;
            }

            // Ensure every shifted tool vertex in world space is finite (guards overflow of Min/Max sums too).
            double combMinX = toolBox.Min.x + pathBox.Min.x;
            double combMinY = toolBox.Min.y + pathBox.Min.y;
            double combMinZ = toolBox.Min.z + pathBox.Min.z;
            double combMaxX = toolBox.Max.x + pathBox.Max.x;
            double combMaxY = toolBox.Max.y + pathBox.Max.y;
            double combMaxZ = toolBox.Max.z + pathBox.Max.z;
            if (!MathUtil.IsFinite(combMinX) || !MathUtil.IsFinite(combMinY) || !MathUtil.IsFinite(combMinZ)
                || !MathUtil.IsFinite(combMaxX) || !MathUtil.IsFinite(combMaxY) || !MathUtil.IsFinite(combMaxZ)) {
                errStatus = SweepStatus.InvalidInput;
                errMsg = "swept world bounds overflow double range";
                return false;
            }
            double combExtent = Math.Max(combMaxX - combMinX, Math.Max(combMaxY - combMinY, combMaxZ - combMinZ));
            if (!MathUtil.IsFinite(combExtent) || combExtent < MinExtent || combExtent > MaxExtent) {
                errStatus = SweepStatus.InvalidInput;
                errMsg = "swept extent is zero or outside supported range [2^-900, 2^900]";
                return false;
            }

            double maxWorldAbs = Math.Max(
                Math.Max(Math.Max(Math.Abs(combMinX), Math.Abs(combMaxX)), Math.Max(Math.Abs(combMinY), Math.Abs(combMaxY))),
                Math.Max(Math.Abs(combMinZ), Math.Abs(combMaxZ)));
            if (!(toolExtent > ulp_of(maxWorldAbs))) {
                errStatus = SweepStatus.InvalidInput;
                errMsg = "tool mesh extent is at or below world-coordinate floating-point resolution";
                return false;
            }

            return true;
        }

        static double resolve_exact_origin_sum(double a, double b, out double outA, out double outB)
        {
            double s = a + b;
            double bb = s - a;
            double err = (a - (s - bb)) + (b - bb);
            if (err == 0.0 && MathUtil.IsFinite(s)) {
                outA = a;
                outB = b;
                return s;
            }
            // Keep the dominant exact offset so UTM recentering is never lost when tool and path origins differ widely.
            if (Math.Abs(b) >= Math.Abs(a)) {
                outA = 0.0;
                outB = b;
                return b;
            }
            outA = a;
            outB = 0.0;
            return a;
        }

        static bool compute_work_frame(
            List<Vector3d> vertsOrig,
            List<Index3i> trisOrig,
            AxisAlignedBox3d toolBox,
            List<Vector3d> dedupWaypoints,
            AxisAlignedBox3d pathBox,
            out Vector3d originTool,
            out Vector3d originPath,
            out Vector3d originWorld,
            out int scaleExp,
            out Vector3d[] workVerts,
            out Vector3d[] workPath,
            out SweepStatus errStatus,
            out string errMsg)
        {
            originTool = Vector3d.Zero;
            originPath = Vector3d.Zero;
            originWorld = Vector3d.Zero;
            scaleExp = 0;
            workVerts = null;
            workPath = null;
            errStatus = SweepStatus.Success;
            errMsg = null;

#pragma warning disable G3EXP005
            double tx = MeshMiteredOffset.ExactOriginAxis(vertsOrig, 0, toolBox.Min.x, toolBox.Max.x);
            double ty = MeshMiteredOffset.ExactOriginAxis(vertsOrig, 1, toolBox.Min.y, toolBox.Max.y);
            double tz = MeshMiteredOffset.ExactOriginAxis(vertsOrig, 2, toolBox.Min.z, toolBox.Max.z);

            double px = MeshMiteredOffset.ExactOriginAxis(dedupWaypoints, 0, pathBox.Min.x, pathBox.Max.x);
            double py = MeshMiteredOffset.ExactOriginAxis(dedupWaypoints, 1, pathBox.Min.y, pathBox.Max.y);
            double pz = MeshMiteredOffset.ExactOriginAxis(dedupWaypoints, 2, pathBox.Min.z, pathBox.Max.z);
#pragma warning restore G3EXP005

            double otx, oty, otz, opx, opy, opz;
            double owx = resolve_exact_origin_sum(tx, px, out otx, out opx);
            double owy = resolve_exact_origin_sum(ty, py, out oty, out opy);
            double owz = resolve_exact_origin_sum(tz, pz, out otz, out opz);
            originTool = new Vector3d(otx, oty, otz);
            originPath = new Vector3d(opx, opy, opz);
            originWorld = new Vector3d(owx, owy, owz);

            double minTx = toolBox.Min.x - otx, maxTx = toolBox.Max.x - otx;
            double minTy = toolBox.Min.y - oty, maxTy = toolBox.Max.y - oty;
            double minTz = toolBox.Min.z - otz, maxTz = toolBox.Max.z - otz;
            double minPx = pathBox.Min.x - opx, maxPx = pathBox.Max.x - opx;
            double minPy = pathBox.Min.y - opy, maxPy = pathBox.Max.y - opy;
            double minPz = pathBox.Min.z - opz, maxPz = pathBox.Max.z - opz;

            double extent = Math.Max(
                (maxTx - minTx) + (maxPx - minPx),
                Math.Max((maxTy - minTy) + (maxPy - minPy), (maxTz - minTz) + (maxPz - minPz)));
            if (!(extent > 0.0) || !MathUtil.IsFinite(extent)) {
                errStatus = SweepStatus.InvalidInput;
                errMsg = "work-frame extent is zero or non-finite";
                return false;
            }
            scaleExp = pow2_exp(extent);

            workVerts = new Vector3d[vertsOrig.Count];
            for (int i = 0; i < vertsOrig.Count; ++i)
                workVerts[i] = scale_vec(vertsOrig[i] - originTool, -scaleExp);

            if (!has_non_degenerate_tri(workVerts, trisOrig)) {
                errStatus = SweepStatus.InvalidInput;
                errMsg = "tool mesh collapsed to degenerate triangles after work-frame scaling (mixed-exponent underflow)";
                return false;
            }

            workPath = new Vector3d[dedupWaypoints.Count];
            for (int i = 0; i < dedupWaypoints.Count; ++i)
                workPath[i] = scale_vec(dedupWaypoints[i] - originPath, -scaleExp);

            return true;
        }

        bool prepare_work_tool(
            ref Vector3d[] workVerts,
            ref List<Index3i> tris,
            out bool wasResolvedCleanly,
            out SweepStatus errStatus,
            out string errMsg)
        {
            wasResolvedCleanly = false;
            preparedDrift = 0;
            errStatus = SweepStatus.Success;
            errMsg = null;

            canonicalize_input_order(ref workVerts, ref tris);
            DMesh3 workToolMesh = build_unwelded_mesh(workVerts, tris);

            if (!ExactMeshBoolean.IsWindingClosed(workToolMesh)) {
                errStatus = SweepStatus.NotClosed;
                errMsg = "tool mesh is not closed in the winding-number sense";
                return false;
            }

            if (is_cancelled()) {
                errStatus = SweepStatus.Cancelled;
                errMsg = "cancelled";
                return false;
            }

            var pre = track_boolean(new ExactMeshBoolean(workToolMesh, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                SafeRounding = false,
                AllowOpenMeshes = false,
                Orientation = ExactMeshBoolean.OrientationModes.Refuse,
                CountInsideOutCells = true,
                RetainClassification = true,
                SkipMeshOutput = true,
                MaxPieces = MaxPieces,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 64,
                Cancellation = Cancellation
            });
            bool preOk = pre.Compute();
            if (!preOk) {
                errStatus = map_boolean_status(pre.Status);
                errMsg = pre.Error ?? ("tool pre-check failed: " + pre.Status);
                return false;
            }

            bool insideOut = (pre.InsideOutCellsOfInput != null && pre.InsideOutCellsOfInput[0] > 0) || pre.InsideOutUndecided > 0;
            if (insideOut) {
                errStatus = SweepStatus.InsideOut;
                errMsg = "tool mesh contains an inside-out closed shell";
                return false;
            }

            bool outside01 = pre.WindingOutsideZeroOneOfInput != null && pre.WindingOutsideZeroOneOfInput[0];
            if (outside01) {
                var resolve = track_boolean(new ExactMeshBoolean(workToolMesh, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                    SafeRounding = SafeRounding,
                    StrictRounding = SafeRounding,
                    SimplifyFlatRegions = SimplifyFlatRegions,
                    RoundingRetryOrders = RepairRetryOrders,
                    AllowOpenMeshes = false,
                    Orientation = ExactMeshBoolean.OrientationModes.Refuse,
                    CountInsideOutCells = false,
                    MaxPieces = MaxPieces,
                    CellGraphMinMeshes = 2,
                    CellGraphMinPatches = 64,
                    Cancellation = Cancellation
                });
                if (!resolve.Compute()) {
                    errStatus = map_boolean_status(resolve.Status);
                    errMsg = resolve.Error ?? ("tool self-overlap resolve failed: " + resolve.Status);
                    return false;
                }
                if (resolve.Result == null || resolve.Result.TriangleCount == 0) {
                    errStatus = SweepStatus.Failed;
                    errMsg = "tool self-overlap resolve returned an empty mesh";
                    return false;
                }
                extract_welded_vertices(resolve.Result, out workVerts, out tris);
                if (tris.Count == 0) {
                    errStatus = SweepStatus.Failed;
                    errMsg = "tool self-overlap resolve left no non-degenerate triangles";
                    return false;
                }
                canonicalize_input_order(ref workVerts, ref tris);
                preparedDrift = union_drift(resolve);
                wasResolvedCleanly = true;
            }

            return true;
        }

        static SweepStatus map_boolean_status(ExactMeshBoolean.BooleanStatus bs)
        {
            switch (bs) {
                case ExactMeshBoolean.BooleanStatus.Cancelled:
                    return SweepStatus.Cancelled;
                case ExactMeshBoolean.BooleanStatus.BudgetExceeded:
                    return SweepStatus.BudgetExceeded;
                case ExactMeshBoolean.BooleanStatus.OpenInput:
                case ExactMeshBoolean.BooleanStatus.InconsistentOrientation:
                    return SweepStatus.NotClosed;
                case ExactMeshBoolean.BooleanStatus.InvalidInput:
                    return SweepStatus.InvalidInput;
                default:
                    return SweepStatus.Failed;
            }
        }

        bool compute_internal()
        {
            reset_outputs();
            if (Poses == null)
                return compute_waypoints();
            StageProgressReporter rep = StageProgressReporter.Create(Progress);
            if (rep != null)
                rep.BeginStage("validate", 2);
            if (is_cancelled())
                return fail(SweepStatus.Cancelled, "cancelled");
            return compute_poses(rep);
        }

        // how far the union of a tool that overlaps itself moved its surface, in the frame that prepare_work_tool got
        double preparedDrift;
        // how far the repair after the way back to the caller's coordinates moved the surface, in those
        internal double worldRepairDrift;

        // how far the rounding of a union and the repair after it moved the surface, in the frame of the union
        static double union_drift(ExactMeshBoolean op)
        {
            // (a corner moves by at most half a last digit per axis)
            return (op.Rounding == null ? 0 : op.Rounding.MaxDrift) + ulp_of(max_abs_corner(op.Result));
        }

        static double max_abs_corner(DMesh3 mesh)
        {
            AxisAlignedBox3d box = mesh.CachedBounds;
            return Math.Max(max_abs(box.Min), max_abs(box.Max));
        }

        bool compute_waypoints()
        {
            StageProgressReporter rep = StageProgressReporter.Create(Progress);
            if (rep != null) {
                rep.BeginStage("validate", 2);
                if (is_cancelled())
                    return fail(SweepStatus.Cancelled, "cancelled");
            }

            List<Vector3d> vertsOrig;
            List<Index3i> trisOrig;
            AxisAlignedBox3d toolBox;
            List<Vector3d> dedupWaypoints;
            AxisAlignedBox3d pathBox;
            SweepStatus valStatus;
            string valErr;
            if (!validate_and_collect(out vertsOrig, out trisOrig, out toolBox, out dedupWaypoints, out pathBox, out valStatus, out valErr))
                return fail(valStatus, valErr);

            SegmentCount = dedupWaypoints.Count - 1;

            Vector3d originTool, originPath, originWorld;
            int scaleExp;
            Vector3d[] workVerts;
            Vector3d[] workPath;
            if (!compute_work_frame(vertsOrig, trisOrig, toolBox, dedupWaypoints, pathBox,
                out originTool, out originPath, out originWorld, out scaleExp, out workVerts, out workPath, out valStatus, out valErr))
                return fail(valStatus, valErr);

            if (rep != null) {
                rep.ReportUnits("validate", 1, 2);
                if (is_cancelled())
                    return fail(SweepStatus.Cancelled, "cancelled");
            }

            bool toolWasResolved;
            SweepStatus prepStatus;
            string prepErr;
            if (!prepare_work_tool(ref workVerts, ref trisOrig, out toolWasResolved, out prepStatus, out prepErr))
                return fail(prepStatus, prepErr);
            untwist_poses(ref workVerts, trisOrig, ref workPath);
            WorkExponent = scaleExp;
            // the drift of the unions that follow one another, and the poses: rounded to a grid of a last digit of the largest one where they were twisted (tool and way), and to doubles
            double mostTool = 0, mostPath = 0;
            foreach (Vector3d v in workVerts) mostTool = Math.Max(mostTool, max_abs(v));
            foreach (Vector3d v in workPath) mostPath = Math.Max(mostPath, max_abs(v));
            double drift = preparedDrift + 4 * ulp_of(mostTool + mostPath);

            if (rep != null) {
                rep.CompleteStage("validate", 2);
                if (is_cancelled())
                    return fail(SweepStatus.Cancelled, "cancelled");
            }

            DMesh3 res;
            bool booleanRoundingClean;
            int totalCancelled = 0;

            if (SegmentCount == 0) {
                if (MaxCycleEntries > 0 && trisOrig.Count > MaxCycleEntries)
                    return fail(SweepStatus.BudgetExceeded, "sweep 2-cycle exceeded MaxCycleEntries (" + MaxCycleEntries + ")");
                if (rep != null) {
                    rep.BeginStage("boolean_union", 1);
                    if (is_cancelled())
                        return fail(SweepStatus.Cancelled, "cancelled");
                }
                DMesh3 placed = build_unwelded_mesh_shifted(workVerts, trisOrig, workPath[0], TrackSegmentGroups ? 0 : -1);
                ExactMeshBoolean op = run_union_boolean(placed, DMesh3.WithoutNormals(), TrackSegmentGroups);
                if (op == null)
                    return false;
                res = op.Result;
                drift += union_drift(op);
                booleanRoundingClean = op.RoundingClean;
                if (rep != null) {
                    rep.CompleteStage("boolean_union", 1);
                    if (is_cancelled())
                        return fail(SweepStatus.Cancelled, "cancelled");
                }
            } else if (BatchSegments == 0 || SegmentCount <= BatchSegments) {
                UsedBatchedTree = false;
                DMesh3 cycle = build_segment_range_cycle(workVerts, trisOrig, workPath, 0, SegmentCount, out int cancelledPairs, rep, "build_cycle");
                if (cycle == null)
                    return false;
                totalCancelled = cancelledPairs;
                if (rep != null) {
                    rep.BeginStage("boolean_union", 1);
                    if (is_cancelled())
                        return fail(SweepStatus.Cancelled, "cancelled");
                }
                ExactMeshBoolean op = run_union_boolean(cycle, DMesh3.WithoutNormals(), TrackSegmentGroups);
                if (op == null)
                    return false;
                res = op.Result;
                drift += union_drift(op);
                booleanRoundingClean = op.RoundingClean;
                if (rep != null) {
                    rep.CompleteStage("boolean_union", 1);
                    if (is_cancelled())
                        return fail(SweepStatus.Cancelled, "cancelled");
                }
            } else {
                UsedBatchedTree = true;
                int estChunks = 1 + (SegmentCount - 1) / BatchSegments;
                var chunkSolids = new List<DMesh3>(estChunks);
                var chunkClean = new List<bool>(estChunks);
                var chunkDrift = new List<double>(estChunks);
                if (rep != null) {
                    rep.BeginStage("sweep_chunks", estChunks);
                    if (is_cancelled())
                        return fail(SweepStatus.Cancelled, "cancelled");
                }
                int chunkIdx = 0;
                for (int s0 = 0; s0 < SegmentCount; s0 += BatchSegments) {
                    if (is_cancelled())
                        return fail(SweepStatus.Cancelled, "cancelled");
                    int s1 = Math.Min(s0 + BatchSegments, SegmentCount);
                    DMesh3 chunkCycle = build_segment_range_cycle(workVerts, trisOrig, workPath, s0, s1, out int cancelledPairs, null, null);
                    if (chunkCycle == null)
                        return false;
                    totalCancelled += cancelledPairs;
                    ExactMeshBoolean chunkOp = run_union_boolean(chunkCycle, DMesh3.WithoutNormals(), TrackSegmentGroups);
                    if (chunkOp == null)
                        return false;
                    if (chunkOp.Result == null || chunkOp.Result.TriangleCount == 0)
                        return fail(SweepStatus.Failed, "chunk exact boolean returned an empty mesh");
                    chunkSolids.Add(chunkOp.Result);
                    chunkClean.Add(chunkOp.RoundingClean);
                    chunkDrift.Add(union_drift(chunkOp));
                    chunkIdx++;
                    if (rep != null) {
                        rep.ReportUnits("sweep_chunks", chunkIdx, estChunks);
                        if (is_cancelled())
                            return fail(SweepStatus.Cancelled, "cancelled");
                    }
                }
                if (rep != null)
                    rep.CompleteStage("sweep_chunks", estChunks);

                int totalMerges = Math.Max(0, chunkSolids.Count - 1);
                int mergesDone = 0;
                if (rep != null && totalMerges > 0) {
                    rep.BeginStage("merge_chunks", totalMerges);
                    if (is_cancelled())
                        return fail(SweepStatus.Cancelled, "cancelled");
                }
                bool mergedClean;
                res = merge_chunk_range(chunkSolids, chunkClean, chunkDrift, 0, chunkSolids.Count - 1, out mergedClean, out double mergedDrift, rep, ref mergesDone, totalMerges);
                if (res == null)
                    return false;
                if (rep != null && totalMerges > 0) {
                    rep.CompleteStage("merge_chunks", totalMerges);
                    if (is_cancelled())
                        return fail(SweepStatus.Cancelled, "cancelled");
                }
                booleanRoundingClean = mergedClean;
                drift += mergedDrift;
            }

            CancelledTrianglePairs = totalCancelled;

            if (res == null || res.TriangleCount == 0)
                return fail(SweepStatus.Failed, "exact boolean returned an empty mesh");

            if (rep != null) {
                rep.BeginStage("finalize", 1);
                if (is_cancelled())
                    return fail(SweepStatus.Cancelled, "cancelled");
            }

            if (!check_and_place(ref res, booleanRoundingClean, originWorld, scaleExp, toolBox))
                return false;

            if (rep != null) {
                rep.CompleteStage("finalize", 1);
                if (is_cancelled())
                    return fail(SweepStatus.Cancelled, "cancelled");
            }

            MaxExcess = MaxRoundingDrift = ExactPoint3.ScaleB(drift, scaleExp) + worldRepairDrift + 4 * ulp_of(max_abs_corner(res));
            Result = res;
            Status = SweepStatus.Success;
            Error = null;
            return true;
        }

        // Checks the result in the work frame, moves it to the caller's coordinates and repairs what that rounding broke (worldRepairDrift)
        bool check_and_place(ref DMesh3 res, bool booleanRoundingClean, Vector3d originWorld, int scaleExp, AxisAlignedBox3d toolBox)
        {
            worldRepairDrift = 0;
            // Verify cleanliness and unscale back to world coordinates (matching MeshMiteredOffset).
            if (originWorld == Vector3d.Zero) {
                if (SafeRounding) {
                    string reason = MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true);
#pragma warning disable G3EXP005
                    bool pureContacts = MeshMiteredOffset.is_pure_contacts_only(res, reason);
#pragma warning restore G3EXP005
                    if (reason != "" && !pureContacts)
                        return fail(SweepStatus.Failed, "output failed cleanliness verification: " + reason);
                    Contacts = count_contacts(res);
                    RoundingClean = booleanRoundingClean && (reason == "" || pureContacts);
                } else {
                    Contacts = count_contacts(res);
                    RoundingClean = false;
                }
                if (!unscale_mesh(res, originWorld, scaleExp))
                    return fail(SweepStatus.Failed, "unscaled coordinates overflowed double range");
                if (!has_non_degenerate_tri(res))
                    return fail(SweepStatus.Failed, "unscaled result collapsed to degenerate triangles");
            } else {
                Dictionary<int, int> prePointIds = SafeRounding ? build_point_ids(res) : null;
                if (!unscale_mesh(res, originWorld, scaleExp))
                    return fail(SweepStatus.Failed, "unscaled coordinates overflowed double range");

                if (SafeRounding) {
                    int checkShift = extreme_world_shift(res);
                    DMesh3 checkMesh = checkShift != 0 ? new DMesh3(res) : res;
                    if (checkShift != 0 && !scale_mesh_inplace(checkMesh, -checkShift))
                        return fail(SweepStatus.Failed, "world-coordinate cleanliness check shift overflowed double range");

                    bool hasNewFalseContact = has_new_false_contact(res, prePointIds);
                    string reason = MeshRobustRepair.NotCleanReason(checkMesh, checkSelfIntersections: true);
#pragma warning disable G3EXP005
                    bool pureContacts = !hasNewFalseContact && MeshMiteredOffset.is_pure_contacts_only(checkMesh, reason);
#pragma warning restore G3EXP005
                    bool worldRepairOk = true;
                    bool didWorldRepair = false;

                    if (hasNewFalseContact || (reason != "" && !pureContacts)) {
                        if (is_cancelled())
                            return fail(SweepStatus.Cancelled, "cancelled before world-coordinate rounding repair");
                        double checkDiag = safe_box_diag(checkMesh.CachedBounds);
                        double toolDiagCheck = ExactPoint3.ScaleB(safe_box_diag(toolBox), -checkShift);
                        double worldMaxDisp = (checkDiag > 0.0 && MathUtil.IsFinite(toolDiagCheck) && toolDiagCheck > 0.0)
                            ? Math.Min(1e-5, 1e-3 * toolDiagCheck / checkDiag)
                            : 1e-5;
                        var repair = new MeshRoundingRepair(checkMesh) {
                            SharedPositionsTouch = true,
                            UlpFactor = 0,
                            AbsoluteTolerance = 0,
                            MaxDisplacement = worldMaxDisp,
                            PointIdF = vid => prePointIds.TryGetValue(vid, out int pid) ? pid : -1
                        };
                        worldRepairOk = repair.Apply();
                        worldRepairDrift = ExactPoint3.ScaleB(repair.MaxDrift, checkShift);
                        didWorldRepair = true;
                        if (is_cancelled())
                            return fail(SweepStatus.Cancelled, "cancelled during world-coordinate rounding repair");
                        reason = checkMesh.TriangleCount > 0 ? MeshRobustRepair.NotCleanReason(checkMesh, checkSelfIntersections: true) : "";
#pragma warning disable G3EXP005
                        pureContacts = MeshMiteredOffset.is_pure_contacts_only(checkMesh, reason);
#pragma warning restore G3EXP005
                    }

                    if (didWorldRepair && checkShift != 0) {
                        if (!scale_mesh_inplace(checkMesh, checkShift))
                            return fail(SweepStatus.Failed, "world-coordinate rounding repair overflowed double range");
                        res = checkMesh;
                    }

                    if (res.TriangleCount == 0)
                        return fail(SweepStatus.Failed, "rounding repair left an empty mesh");
                    if (!worldRepairOk || (reason != "" && !pureContacts))
                        return fail(SweepStatus.Failed, "output failed world-coordinate cleanliness verification: " + (reason != "" ? reason : "rounding repair left defects"));

                    Contacts = count_contacts(res);
                    RoundingClean = booleanRoundingClean && worldRepairOk && (reason == "" || pureContacts);
                } else {
                    if (!has_non_degenerate_tri(res))
                        return fail(SweepStatus.Failed, "unscaled result collapsed to degenerate triangles");
                    Contacts = count_contacts(res);
                    RoundingClean = false;
                }
            }
            return true;
        }

        DMesh3 build_exact_sweep_cycle_internal(out SweepStatus status, out string error)
        {
            if (Poses != null) {
                status = SweepStatus.InvalidParameters;
                error = "the unrounded cycle is only available for Waypoints: call Compute and use Result";
                return null;
            }
            StageProgressReporter rep = StageProgressReporter.Create(Progress);
            if (rep != null) {
                rep.BeginStage("validate", 2);
                if (is_cancelled()) {
                    status = SweepStatus.Cancelled;
                    error = "cancelled";
                    return null;
                }
            }

            List<Vector3d> vertsOrig;
            List<Index3i> trisOrig;
            AxisAlignedBox3d toolBox;
            List<Vector3d> dedupWaypoints;
            AxisAlignedBox3d pathBox;
            if (!validate_and_collect(out vertsOrig, out trisOrig, out toolBox, out dedupWaypoints, out pathBox, out status, out error))
                return null;

            Vector3d[] origVertsSnapshot = vertsOrig.ToArray();
            var origTrisSnapshot = new List<Index3i>(trisOrig);

            Vector3d originTool, originPath, originWorld;
            int scaleExp;
            Vector3d[] workVerts;
            Vector3d[] workPath;
            if (!compute_work_frame(vertsOrig, trisOrig, toolBox, dedupWaypoints, pathBox,
                out originTool, out originPath, out originWorld, out scaleExp, out workVerts, out workPath, out status, out error))
                return null;

            if (rep != null) {
                rep.ReportUnits("validate", 1, 2);
                if (is_cancelled()) {
                    status = SweepStatus.Cancelled;
                    error = "cancelled";
                    return null;
                }
            }

            bool toolWasResolved;
            if (!prepare_work_tool(ref workVerts, ref trisOrig, out toolWasResolved, out status, out error))
                return null;

            if (rep != null) {
                rep.CompleteStage("validate", 2);
                if (is_cancelled()) {
                    status = SweepStatus.Cancelled;
                    error = "cancelled";
                    return null;
                }
            }

            Vector3d[] worldVerts;
            if (toolWasResolved) {
                worldVerts = new Vector3d[workVerts.Length];
                for (int i = 0; i < workVerts.Length; ++i) {
                    Vector3d p = originTool + scale_vec(workVerts[i], scaleExp);
                    if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z)) {
                        status = SweepStatus.Failed;
                        error = "unscaled resolved tool vertex overflowed double range";
                        return null;
                    }
                    worldVerts[i] = p;
                }
            } else {
                // Canonicalize the validated snapshot so world coordinates stay bit-exact without round-trip scaling.
                canonicalize_input_order(ref origVertsSnapshot, ref origTrisSnapshot);
                worldVerts = origVertsSnapshot;
                trisOrig = origTrisSnapshot;
            }

            // O(V + K) finiteness check via AABB monotonicity of IEEE-754 addition.
            AxisAlignedBox3d worldBox = AxisAlignedBox3d.Empty;
            for (int i = 0; i < worldVerts.Length; ++i)
                worldBox.Contain(worldVerts[i]);
            if (!MathUtil.IsFinite(worldBox.Min.x + pathBox.Min.x) || !MathUtil.IsFinite(worldBox.Min.y + pathBox.Min.y) || !MathUtil.IsFinite(worldBox.Min.z + pathBox.Min.z)
                || !MathUtil.IsFinite(worldBox.Max.x + pathBox.Max.x) || !MathUtil.IsFinite(worldBox.Max.y + pathBox.Max.y) || !MathUtil.IsFinite(worldBox.Max.z + pathBox.Max.z)) {
                status = SweepStatus.InvalidInput;
                error = "swept vertex coordinates overflow double range";
                return null;
            }

            Vector3d[] pathArr = dedupWaypoints.ToArray();
            int segCount = pathArr.Length - 1;
            untwist_poses(ref worldVerts, trisOrig, ref pathArr);
            DMesh3 cycle;
            if (segCount == 0) {
                if (MaxCycleEntries > 0 && trisOrig.Count > MaxCycleEntries) {
                    status = SweepStatus.BudgetExceeded;
                    error = "sweep 2-cycle exceeded MaxCycleEntries (" + MaxCycleEntries + ")";
                    return null;
                }
                cycle = build_unwelded_mesh_shifted(worldVerts, trisOrig, pathArr[0], TrackSegmentGroups ? 0 : -1);
            } else {
                int unusedCancelled;
                cycle = build_segment_range_cycle_no_fail_state(worldVerts, trisOrig, pathArr, 0, segCount, out unusedCancelled, out status, out error, rep, "build_cycle");
                if (cycle == null)
                    return null;
            }

            if (cycle.TriangleCount == 0 || !has_non_degenerate_tri(cycle)) {
                status = SweepStatus.InvalidInput;
                error = "constructed sweep 2-cycle is empty or collapsed to degenerate triangles";
                return null;
            }

            if (!ExactMeshBoolean.IsWindingClosed(cycle)) {
                status = SweepStatus.Failed;
                error = "constructed sweep 2-cycle is not winding-closed";
                return null;
            }

            status = SweepStatus.Success;
            error = null;
            return cycle;
        }

        // the last cycle whose flat planes were replaced (ExactMeshPlaneNet), which of its vertices that made, and how often its triangles count
        DMesh3 netCycle;
        bool[] netAdded;
        int[] netWeights;

        ExactMeshBoolean run_union_boolean(DMesh3 meshA, DMesh3 meshB, bool preserveGroups)
        {
            if (is_cancelled()) {
                fail(SweepStatus.Cancelled, "cancelled");
                return null;
            }
            var op = track_boolean(new ExactMeshBoolean(meshA, meshB, ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                AddedVertices = meshA == netCycle ? netAdded : null,
                TriangleWeights = meshA == netCycle ? netWeights : null,
                SafeRounding = SafeRounding,
                StrictRounding = SafeRounding,
                SimplifyFlatRegions = SimplifyFlatRegions,
                PreserveTriangleGroups = preserveGroups,
                GroupOffsets = preserveGroups ? new int[] { 0, 0 } : null,
                RoundingRetryOrders = RepairRetryOrders,
                AllowOpenMeshes = false,
                Orientation = ExactMeshBoolean.OrientationModes.Refuse,
                CountInsideOutCells = false,
                MaxPieces = MaxPieces,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 64,
                Cancellation = Cancellation
            });
            if (!op.Compute()) {
                fail(map_boolean_status(op.Status), op.Error ?? ("exact boolean failed: " + op.Status));
                return null;
            }
            return op;
        }

        DMesh3 merge_chunk_range(
            List<DMesh3> chunks, List<bool> chunkClean, List<double> chunkDrift, int lo, int hi, out bool roundingClean, out double drift,
            StageProgressReporter rep, ref int mergesDone, int totalMerges)
        {
            drift = chunkDrift[lo];
            if (lo == hi) {
                roundingClean = chunkClean[lo];
                return chunks[lo];
            }
            if (is_cancelled()) {
                roundingClean = false;
                fail(SweepStatus.Cancelled, "cancelled");
                return null;
            }
            int mid = lo + (hi - lo) / 2;
            bool cleanLeft, cleanRight;
            DMesh3 left = merge_chunk_range(chunks, chunkClean, chunkDrift, lo, mid, out cleanLeft, out double driftLeft, rep, ref mergesDone, totalMerges);
            if (left == null) {
                roundingClean = false;
                return null;
            }
            DMesh3 right = merge_chunk_range(chunks, chunkClean, chunkDrift, mid + 1, hi, out cleanRight, out double driftRight, rep, ref mergesDone, totalMerges);
            if (right == null) {
                roundingClean = false;
                return null;
            }

            ExactMeshBoolean mergeOp = run_union_boolean(left, right, TrackSegmentGroups);
            if (mergeOp == null) {
                roundingClean = false;
                return null;
            }
            mergesDone++;
            if (rep != null && totalMerges > 0) {
                rep.ReportUnits("merge_chunks", mergesDone, totalMerges);
                if (is_cancelled()) {
                    roundingClean = false;
                    fail(SweepStatus.Cancelled, "cancelled");
                    return null;
                }
            }
            roundingClean = mergeOp.RoundingClean && cleanLeft && cleanRight;
            drift = Math.Max(driftLeft, driftRight) + union_drift(mergeOp);
            return mergeOp.Result;
        }

        DMesh3 build_segment_range_cycle(
            Vector3d[] verts,
            List<Index3i> tris,
            Vector3d[] path,
            int segStart,
            int segEnd,
            out int cancelledPairs,
            StageProgressReporter rep,
            string progressStage)
        {
            SweepStatus status;
            string error;
            DMesh3 cycle = build_segment_range_cycle_no_fail_state(verts, tris, path, segStart, segEnd, out cancelledPairs, out status, out error, rep, progressStage);
            if (cycle == null) {
                fail(status, error);
                return null;
            }
            // (with groups the cap and wall triangles must stay apart, segment by segment)
            if (MergePlanes && TrackSegmentGroups == false) {
                var net = new ExactMeshPlaneNet() { Cancellation = Cancellation };
                try {
                    cycle = net.Apply(cycle);
                } catch (OperationCanceledException) {
                    fail(SweepStatus.Cancelled, "cancelled");
                    return null;
                }
                if (LastPlaneNet != null) net.AddCounts(LastPlaneNet);      // (the batches before)
                LastPlaneNet = net; netCycle = cycle; netAdded = net.AddedVertices; netWeights = net.Weights;
            }
            return cycle;
        }

        DMesh3 build_segment_range_cycle_no_fail_state(
            Vector3d[] verts,
            List<Index3i> tris,
            Vector3d[] path,
            int segStart,
            int segEnd,
            out int cancelledPairs,
            out SweepStatus status,
            out string error,
            StageProgressReporter rep = null,
            string progressStage = null)
        {
            cancelledPairs = 0;
            status = SweepStatus.Success;
            error = null;

            int steps = segEnd - segStart;
            int nv = verts.Length;
            int nt = tris.Count;
            long maxEntries = MaxCycleEntries;
            if (maxEntries > 0 && nt > maxEntries) {
                status = SweepStatus.BudgetExceeded;
                error = "sweep 2-cycle exceeded MaxCycleEntries (" + maxEntries + ")";
                return null;
            }
            if (rep != null && progressStage != null) {
                rep.BeginStage(progressStage, steps);
                if (is_cancelled()) {
                    status = SweepStatus.Cancelled;
                    error = "cancelled";
                    return null;
                }
            }
            bool trackGroups = TrackSegmentGroups;
            long capHint = maxEntries > 0 ? Math.Min(maxEntries, 1000000L) : 1000000L;
            int estVerts = (int)Math.Min((long)nv * ((long)steps + 1), capHint);
            int estBalance = (int)Math.Min((long)nt * 2, capHint);
            int estEntries = (int)Math.Min((long)nt * ((long)steps + 1), capHint);
            var posMap = new Dictionary<ExactPosKey, int>(estVerts);
            var balance = new Dictionary<OrientedTriKey, int>(estBalance);
            var entries = new List<CycleTriEntry>(estEntries);
            int nextPosId = 0;
            // (MaxCycleEntries counts the start and the two ends and three walls of every front triangle, emitted or not)
            long rawEntries = 0;

            void EmitTri(Vector3d va, Vector3d vb, Vector3d vc, int gid)
            {
                var ka = new ExactPosKey(va);
                int pa;
                if (!posMap.TryGetValue(ka, out pa)) { pa = nextPosId++; posMap[ka] = pa; }
                var kb = new ExactPosKey(vb);
                int pb;
                if (!posMap.TryGetValue(kb, out pb)) { pb = nextPosId++; posMap[kb] = pb; }
                var kc = new ExactPosKey(vc);
                int pc;
                if (!posMap.TryGetValue(kc, out pc)) { pc = nextPosId++; posMap[kc] = pc; }
                if (pa == pb || pb == pc || pc == pa)
                    return;

                // Rotate cyclically so smallest welded position id is first (preserves orientation).
                int x = pa, y = pb, z = pc;
                if (pb < pa && pb < pc) { x = pb; y = pc; z = pa; }
                else if (pc < pa && pc < pb) { x = pc; y = pa; z = pb; }

                OrientedTriKey key;
                int sign;
                if (y < z) { key = new OrientedTriKey(x, y, z); sign = 1; }
                else { key = new OrientedTriKey(x, z, y); sign = -1; }

                entries.Add(new CycleTriEntry { Key = key, Sign = sign, A = va, B = vb, C = vc, Group = gid });
                int cur;
                balance.TryGetValue(key, out cur);
                balance[key] = cur + sign;
            }

            bool OverBudget(out SweepStatus st, out string err)
            {
                bool over = maxEntries > 0 && rawEntries > maxEntries;
                st = over ? SweepStatus.BudgetExceeded : SweepStatus.Success;
                err = over ? "sweep 2-cycle exceeded MaxCycleEntries (" + maxEntries + ")" : null;
                return over;
            }

            // The undirected edges of the tool: side j of triangle t runs along edge edgeOf[3 t + j], from the smaller to the larger vertex or back.
            var edgeOf = new int[3 * nt];
            var edgeIds = new Dictionary<long, int>(3 * nt / 2 + 1, EdgeKeyComparer.Instance);
            for (int h = 0; h < edgeOf.Length; ++h) {
                int a = tris[h / 3][h % 3], b = tris[h / 3][(h + 1) % 3];
                long key = ((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b);
                if (edgeIds.TryGetValue(key, out edgeOf[h]) == false)
                    edgeIds[key] = edgeOf[h] = edgeIds.Count;
            }
            var contour = new int[edgeIds.Count];       // per edge: the front triangles that run it upwards minus those that run it downwards

            Vector3d[] Pose(int k, Vector3d[] into)
            {
                for (int i = 0; i < nv; ++i)
                    into[i] = canon_pos(verts[i] + path[k]);
                return into;
            }

            // The tool's boundary at the start, then for each segment the change of the boundary of the swept solid: the front triangles leave the
            // start and arrive at the end, and walls stand on the contour, the edges between a front triangle and another one. What a segment adds
            // at its end and the next one takes away again is not emitted.
            Vector3d[] p0 = Pose(segStart, new Vector3d[nv]), p1 = Pose(segStart + 1, new Vector3d[nv]), p2 = new Vector3d[nv];
            bool[] before = null, front = front_triangles(tris, p0, p1);
            int baseGroup = trackGroups ? segStart : 0;
            for (int ti = 0; ti < nt; ++ti) {
                Index3i f = tris[ti];
                rawEntries++;
                if (front[ti] == false)
                    EmitTri(p0[f.a], p0[f.b], p0[f.c], baseGroup);
            }

            for (int r = 0; r < steps; ++r) {
                if (is_cancelled()) {
                    status = SweepStatus.Cancelled;
                    error = "cancelled";
                    return null;
                }
                int gid = trackGroups ? (segStart + r + 1) : 0;
                bool[] next = r + 1 < steps ? front_triangles(tris, p1, Pose(segStart + r + 2, p2)) : null;

                for (int h = 0; h < edgeOf.Length; ++h)
                    if (front[h / 3])
                        contour[edgeOf[h]] += tris[h / 3][h % 3] < tris[h / 3][(h + 1) % 3] ? 1 : -1;

                for (int ti = 0; ti < nt; ++ti) {
                    if (front[ti] == false)
                        continue;
                    // (the triangle from its smallest vertex on)
                    int j0 = tris[ti].a < tris[ti].b ? (tris[ti].a < tris[ti].c ? 0 : 2) : (tris[ti].b < tris[ti].c ? 1 : 2);
                    int a = tris[ti][j0], b = tris[ti][(j0 + 1) % 3], c = tris[ti][(j0 + 2) % 3];
                    rawEntries += 8;
                    if (r > 0 && before[ti] == false)
                        EmitTri(p0[a], p0[c], p0[b], gid);
                    if (next == null || next[ti] == false)
                        EmitTri(p1[a], p1[b], p1[c], gid);
                    for (int j = j0; j < j0 + 3; ++j) {
                        int x = tris[ti][j % 3], y = tris[ti][(j + 1) % 3], e = edgeOf[3 * ti + j % 3], sign = x < y ? 1 : -1;
                        if (contour[e] * sign <= 0)
                            continue;
                        contour[e] -= sign;
                        // (the diagonal runs from the smaller vertex at the start to the larger one at the end)
                        if (x < y) {
                            EmitTri(p0[x], p0[y], p1[y], gid);
                            EmitTri(p0[x], p1[y], p1[x], gid);
                        } else {
                            EmitTri(p0[x], p0[y], p1[x], gid);
                            EmitTri(p0[y], p1[y], p1[x], gid);
                        }
                    }
                    if (OverBudget(out status, out error))
                        return null;
                }
                if (rep != null && progressStage != null) {
                    rep.ReportUnits(progressStage, r + 1, steps);
                    if (is_cancelled()) {
                        status = SweepStatus.Cancelled;
                        error = "cancelled";
                        return null;
                    }
                }
                Vector3d[] swap = p0;
                p0 = p1;
                p1 = p2;
                p2 = swap;
                before = front;
                front = next;
            }
            if (OverBudget(out status, out error))
                return null;

            var outMesh = DMesh3.WithoutNormals();
            if (trackGroups)
                outMesh.EnableTriangleGroups();
            int kept = 0;
            for (int i = 0; i < entries.Count; ++i) {
                CycleTriEntry e = entries[i];
                int bal;
                if (!balance.TryGetValue(e.Key, out bal) || bal == 0)
                    continue;
                if ((bal > 0 && e.Sign > 0) || (bal < 0 && e.Sign < 0)) {
                    int ia = outMesh.AppendVertex(e.A);
                    int ib = outMesh.AppendVertex(e.B);
                    int ic = outMesh.AppendVertex(e.C);
                    outMesh.AppendTriangle(ia, ib, ic, trackGroups ? e.Group : 0);
                    balance[e.Key] = bal - e.Sign;
                    kept++;
                }
            }
            cancelledPairs = (int)Math.Min(int.MaxValue, (rawEntries - kept) / 2);
            return outMesh;
        }

        // The triangles that face the way from pose p to pose q: moved along, they enclose a slab with an inside. (The poses are translations of each
        // other or at least not twisted, untwist_poses: one orientation decides.)
        static bool[] front_triangles(List<Index3i> tris, Vector3d[] p, Vector3d[] q)
        {
            var front = new bool[tris.Count];
            for (int i = 0; i < front.Length; ++i) {
                Index3i t = tris[i];
                front[i] = ExactPredicates.Orient3d(p[t.a], p[t.b], p[t.c], q[Math.Max(t.a, Math.Max(t.b, t.c))]) > 0;
            }
            return front;
        }

        // Did the rounding of the poses turn the ends and the walls of the slab of a triangle to different sides?
        static bool is_twisted(Index3i t, Vector3d[] p, Vector3d[] q)
        {
            // (from the smallest vertex a on; the walls are cut from the smaller vertex at the start to the larger one at the end)
            int a = t.a, b = t.b, c = t.c;
            if (b < a && b < c) { a = t.b; b = t.c; c = t.a; }
            else if (c < a && c < b) { a = t.c; b = t.a; c = t.b; }
            int most = Math.Max(b, c), mid = Math.Min(b, c);
            bool start = ExactPredicates.Orient3d(p[a], p[b], p[c], q[most]) > 0, end = ExactPredicates.Orient3d(q[a], q[c], q[b], p[a]) > 0;
            bool wall = (b < c ? ExactPredicates.Orient3d(p[a], p[mid], q[most], q[mid]) : ExactPredicates.Orient3d(p[a], q[most], p[mid], q[mid])) > 0;
            return start != end || start != wall;
        }

        // A pose v + p is rounded, so the poses of a triangle almost parallel to the way can be twisted by an ulp: then no choice of front triangles gives
        // a boundary without folds. In that case the tool and the way are rounded to a grid, per axis, on which every v + p is a double: all poses are then
        // exact translations of each other. The grid is the last bit of the largest pose; a pose moves by up to one step of it.
        void untwist_poses(ref Vector3d[] verts, List<Index3i> tris, ref Vector3d[] path)
        {
            bool twisted = false;
            var p = new Vector3d[verts.Length];
            var q = new Vector3d[verts.Length];
            for (int k = 0; k + 1 < path.Length && twisted == false && is_cancelled() == false; ++k) {
                for (int i = 0; i < verts.Length; ++i) {
                    p[i] = canon_pos(verts[i] + path[k]);
                    q[i] = canon_pos(verts[i] + path[k + 1]);
                }
                for (int i = 0; i < tris.Count && twisted == false; ++i)
                    twisted = is_twisted(tris[i], p, q);
            }
            if (twisted == false)
                return;
            verts = (Vector3d[])verts.Clone();
            path = (Vector3d[])path.Clone();
            for (int c = 0; c < 3; ++c) {
                double mostVert = 0, mostPath = 0;
                foreach (Vector3d v in verts) mostVert = Math.Max(mostVert, Math.Abs(v[c]));
                foreach (Vector3d w in path) mostPath = Math.Max(mostPath, Math.Abs(w[c]));
                double most = mostVert + mostPath;
                if (most == 0)
                    continue;
                // (most < 2^e, and a sum of two multiples of 2^(e - 53) that is at most 2^e is a double)
                int bit = exponent_above(most) - 53;
                for (int i = 0; i < verts.Length; ++i) verts[i][c] = to_grid(verts[i][c], bit);
                for (int i = 0; i < path.Length; ++i) path[i][c] = to_grid(path[i][c], bit);
            }
        }

        // the nearest multiple of 2^bit (ties to even)
        static double to_grid(double x, int bit)
        {
            if (bit < -1074)
                return x;           // (every double is one)
            return ExactPoint3.ScaleB(Math.Round(ExactPoint3.ScaleB(x, -bit)), bit);
        }

        // e with x < 2^e, for x > 0
        static int exponent_above(double x)
        {
            return (int)((BitConverter.DoubleToInt64Bits(x) >> 52) & 0x7FF) - 1022;
        }

        struct CycleTriEntry
        {
            public OrientedTriKey Key;
            public int Sign;
            public Vector3d A, B, C;
            public int Group;
        }

        readonly struct ExactPosKey : IEquatable<ExactPosKey>
        {
            public readonly long X, Y, Z;

            public ExactPosKey(Vector3d v)
            {
                X = BitConverter.DoubleToInt64Bits(v.x == 0.0 ? 0.0 : v.x);
                Y = BitConverter.DoubleToInt64Bits(v.y == 0.0 ? 0.0 : v.y);
                Z = BitConverter.DoubleToInt64Bits(v.z == 0.0 ? 0.0 : v.z);
            }

            public bool Equals(ExactPosKey o) { return X == o.X && Y == o.Y && Z == o.Z; }
            public override bool Equals(object obj) { return obj is ExactPosKey o && Equals(o); }

            public override int GetHashCode()
            {
                ulong h = (ulong)X * 0x9E3779B97F4A7C15UL;
                h = (h ^ (ulong)Y) * 0xBF58476D1CE4E5B9UL;
                h = (h ^ (ulong)Z) * 0x94D049BB133111EBUL;
                return (int)(h ^ (h >> 32));
            }
        }

        readonly struct OrientedTriKey : IEquatable<OrientedTriKey>
        {
            public readonly int A, B, C;

            public OrientedTriKey(int a, int b, int c) { A = a; B = b; C = c; }

            public bool Equals(OrientedTriKey o) { return A == o.A && B == o.B && C == o.C; }
            public override bool Equals(object obj) { return obj is OrientedTriKey o && Equals(o); }

            public override int GetHashCode()
            {
                ulong h = ((ulong)(uint)A << 32) | (uint)B;
                h *= 0x9E3779B97F4A7C15UL;
                h = (h ^ (uint)C) * 0xBF58476D1CE4E5B9UL;
                return (int)(h ^ (h >> 32));
            }
        }

        static void canonicalize_input_order(ref Vector3d[] verts, ref List<Index3i> tris)
        {
            Vector3d[] origVerts = verts;
            int nv = origVerts.Length;
            var order = new int[nv];
            for (int i = 0; i < nv; ++i) order[i] = i;
            Array.Sort(order, (u, v) => {
                Vector3d a = origVerts[u], b = origVerts[v];
                int c = a.x.CompareTo(b.x);
                if (c != 0) return c;
                c = a.y.CompareTo(b.y);
                if (c != 0) return c;
                c = a.z.CompareTo(b.z);
                return c != 0 ? c : u.CompareTo(v);
            });
            var remap = new int[nv];
            var sortedVerts = new Vector3d[nv];
            for (int i = 0; i < nv; ++i) {
                remap[order[i]] = i;
                sortedVerts[i] = origVerts[order[i]];
            }
            var sortedTris = new List<Index3i>(tris.Count);
            for (int i = 0; i < tris.Count; ++i) {
                Index3i tv = tris[i];
                int a = remap[tv.a], b = remap[tv.b], c = remap[tv.c];
                if (b < a && b <= c) sortedTris.Add(new Index3i(b, c, a));
                else if (c < a && c < b) sortedTris.Add(new Index3i(c, a, b));
                else sortedTris.Add(new Index3i(a, b, c));
            }
            sortedTris.Sort((x, y) => {
                int c = x.a.CompareTo(y.a);
                if (c != 0) return c;
                c = x.b.CompareTo(y.b);
                return c != 0 ? c : x.c.CompareTo(y.c);
            });
            verts = sortedVerts;
            tris = sortedTris;
        }

        static void extract_welded_vertices(DMesh3 mesh, out Vector3d[] verts, out List<Index3i> tris)
        {
            var posToIdx = new Dictionary<ExactPosKey, int>(mesh.VertexCount);
            var vertList = new List<Vector3d>(mesh.VertexCount);
            tris = new List<Index3i>(mesh.TriangleCount);
            AxisAlignedBox3d dummy = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d ca = canon_pos(mesh.GetVertex(t.a));
                Vector3d cb = canon_pos(mesh.GetVertex(t.b));
                Vector3d cc = canon_pos(mesh.GetVertex(t.c));
                if (exact_vec_eq(ca, cb) || exact_vec_eq(cb, cc) || exact_vec_eq(cc, ca))
                    continue;
                int ia = map_vert_pos(ca, posToIdx, vertList, ref dummy);
                int ib = map_vert_pos(cb, posToIdx, vertList, ref dummy);
                int ic = map_vert_pos(cc, posToIdx, vertList, ref dummy);
                tris.Add(new Index3i(ia, ib, ic));
            }
            verts = vertList.ToArray();
        }

        static DMesh3 build_unwelded_mesh(Vector3d[] verts, List<Index3i> tris)
        {
            var mesh = DMesh3.WithoutNormals();
            for (int i = 0; i < tris.Count; ++i) {
                Index3i t = tris[i];
                int ia = mesh.AppendVertex(verts[t.a]);
                int ib = mesh.AppendVertex(verts[t.b]);
                int ic = mesh.AppendVertex(verts[t.c]);
                mesh.AppendTriangle(ia, ib, ic);
            }
            return mesh;
        }

        static DMesh3 build_unwelded_mesh_shifted(Vector3d[] verts, List<Index3i> tris, Vector3d shift, int groupId = -1)
        {
            var mesh = DMesh3.WithoutNormals();
            if (groupId >= 0)
                mesh.EnableTriangleGroups();
            for (int i = 0; i < tris.Count; ++i) {
                Index3i t = tris[i];
                int ia = mesh.AppendVertex(canon_pos(verts[t.a] + shift));
                int ib = mesh.AppendVertex(canon_pos(verts[t.b] + shift));
                int ic = mesh.AppendVertex(canon_pos(verts[t.c] + shift));
                mesh.AppendTriangle(ia, ib, ic, groupId >= 0 ? groupId : 0);
            }
            return mesh;
        }

        static int map_vert_pos(Vector3d p, Dictionary<ExactPosKey, int> map, List<Vector3d> verts, ref AxisAlignedBox3d box)
        {
            var key = new ExactPosKey(p);
            int idx;
            if (!map.TryGetValue(key, out idx)) {
                idx = verts.Count;
                map[key] = idx;
                verts.Add(p);
                box.Contain(p);
            }
            return idx;
        }

        static Vector3d canon_pos(Vector3d v)
        {
            return new Vector3d(v.x == 0.0 ? 0.0 : v.x, v.y == 0.0 ? 0.0 : v.y, v.z == 0.0 ? 0.0 : v.z);
        }

        static bool exact_vec_eq(Vector3d a, Vector3d b)
        {
            return a.x == b.x && a.y == b.y && a.z == b.z;
        }

        static double safe_box_extent(AxisAlignedBox3d b)
        {
            return Math.Max(b.Width, Math.Max(b.Height, b.Depth));
        }

        static double max_abs(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        static Vector3d scale_vec(Vector3d v, int exp)
        {
            return new Vector3d(
                ExactPoint3.ScaleB(v.x, exp),
                ExactPoint3.ScaleB(v.y, exp),
                ExactPoint3.ScaleB(v.z, exp));
        }

        static bool unscale_mesh(DMesh3 mesh, Vector3d origin, int scaleExp)
        {
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = origin + scale_vec(mesh.GetVertex(vid), scaleExp);
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                    return false;
                mesh.SetVertex(vid, p);
            }
            return true;
        }

        static int extreme_world_shift(DMesh3 mesh)
        {
            double maxC = 0.0;
            foreach (int vid in mesh.VertexIndices())
                maxC = Math.Max(maxC, max_abs(mesh.GetVertex(vid)));
            if (!(maxC > 0.0) || !MathUtil.IsFinite(maxC))
                return 0;
            int e = pow2_exp(maxC);
            return Math.Abs(e) > 100 ? e : 0;
        }

        static bool scale_mesh_inplace(DMesh3 mesh, int exp)
        {
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = scale_vec(mesh.GetVertex(vid), exp);
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                    return false;
                mesh.SetVertex(vid, p);
            }
            return true;
        }

        static Dictionary<int, int> build_point_ids(DMesh3 mesh)
        {
            var posToId = new Dictionary<ExactPosKey, int>(mesh.VertexCount);
            var vidToPid = new Dictionary<int, int>(mesh.VertexCount);
            int nextPid = 0;
            foreach (int vid in mesh.VertexIndices()) {
                var key = new ExactPosKey(canon_pos(mesh.GetVertex(vid)));
                int pid;
                if (!posToId.TryGetValue(key, out pid)) {
                    pid = nextPid++;
                    posToId[key] = pid;
                }
                vidToPid[vid] = pid;
            }
            return vidToPid;
        }

        static bool has_new_false_contact(DMesh3 mesh, Dictionary<int, int> prePointIds)
        {
            var posToPid = new Dictionary<ExactPosKey, int>(mesh.VertexCount);
            foreach (int vid in mesh.VertexIndices()) {
                int pid;
                if (!prePointIds.TryGetValue(vid, out pid))
                    continue;
                var key = new ExactPosKey(canon_pos(mesh.GetVertex(vid)));
                int firstPid;
                if (posToPid.TryGetValue(key, out firstPid)) {
                    if (firstPid != pid)
                        return true;
                } else {
                    posToPid[key] = pid;
                }
            }
            return false;
        }

        static int count_contacts(DMesh3 mesh)
        {
            var seen = new Dictionary<ExactPosKey, int>(mesh.VertexCount);
            int contacts = 0;
            foreach (int vid in mesh.VertexIndices()) {
                var key = new ExactPosKey(canon_pos(mesh.GetVertex(vid)));
                int c;
                if (seen.TryGetValue(key, out c)) {
                    if (c == 1) contacts++;
                    seen[key] = c + 1;
                } else {
                    seen[key] = 1;
                }
            }
            return contacts;
        }

        static int pow2_exp(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int biased = (int)((bits >> 52) & 0x7FFL);
            if (biased != 0)
                return biased - 1023;
            long sbits = BitConverter.DoubleToInt64Bits(v * 18014398509481984.0); // 2^54
            return (int)((sbits >> 52) & 0x7FFL) - 1023 - 54;
        }

        static double ulp_of(double v)
        {
            double a = Math.Abs(v);
            if (!(a > 0.0) || !MathUtil.IsFinite(a))
                return 0.0;
            int e = pow2_exp(a);
            int ulpExp = Math.Max(-1074, e - 52);
            return ExactPoint3.ScaleB(1.0, ulpExp);
        }

        static double safe_box_diag(AxisAlignedBox3d b)
        {
            double wx = b.Width, wy = b.Height, wz = b.Depth;
            double m = Math.Max(wx, Math.Max(wy, wz));
            if (!(m > 0.0) || !MathUtil.IsFinite(m))
                return 0.0;
            double rx = wx / m, ry = wy / m, rz = wz / m;
            return m * Math.Sqrt(rx * rx + ry * ry + rz * rz);
        }

        static bool has_non_degenerate_tri(Vector3d[] verts, List<Index3i> tris)
        {
            for (int i = 0; i < tris.Count; ++i) {
                Index3i t = tris[i];
                Vector3d a = canon_pos(verts[t.a]);
                Vector3d b = canon_pos(verts[t.b]);
                Vector3d c = canon_pos(verts[t.c]);
                if (!exact_vec_eq(a, b) && !exact_vec_eq(b, c) && !exact_vec_eq(c, a))
                    return true;
            }
            return false;
        }

        static bool has_non_degenerate_tri(DMesh3 mesh)
        {
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = canon_pos(mesh.GetVertex(t.a));
                Vector3d b = canon_pos(mesh.GetVertex(t.b));
                Vector3d c = canon_pos(mesh.GetVertex(t.c));
                if (!exact_vec_eq(a, b) && !exact_vec_eq(b, c) && !exact_vec_eq(c, a))
                    return true;
            }
            return false;
        }
    }
}
