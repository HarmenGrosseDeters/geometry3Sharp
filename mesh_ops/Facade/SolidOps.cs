#nullable enable
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Threading;
using gs;

namespace g3
{
    /// <summary>Options for safe-by-default solid boolean operations in <see cref="SolidOps"/>.</summary>
    public sealed class SolidBooleanFacadeOptions
    {
        /// <summary>Verify that the output solid is clean (default true; facade-owned).</summary>
        public bool VerifyClean { get; set; } = true;

        /// <summary>
        /// Allow valid manifold outputs whose solids touch at duplicated contact vertices (default true, reported as
        /// <see cref="GeometryStatus.SuccessWithWarnings"/>). When false, contact outputs fail with <see cref="GeometryStatus.NotClean"/>.
        /// </summary>
        public bool AllowContacts { get; set; } = true;

        /// <summary>
        /// Override <see cref="SolidBooleanPipeline.RepairOnRefusal"/>. When null (default), the pipeline's own default governs;
        /// set false to refuse defective inputs strictly without repair, or true to enable repair on refusal explicitly.
        /// </summary>
        public bool? RepairOnRefusal { get; set; }

        /// <summary>Preserve triangle group IDs through the exact boolean (null leaves <see cref="SolidBooleanPipeline.PreserveTriangleGroups"/> at its default).</summary>
        public bool? PreserveTriangleGroups { get; set; }





    }

    /// <summary>
    /// Options for safe-by-default mesh repair in <see cref="SolidOps.Repair"/> and <see cref="MeshOps.Repair"/>.
    /// All properties default to null so <see cref="MeshRobustRepair"/>'s own defaults govern unless explicitly overridden.
    /// </summary>
    public sealed class SolidRepairFacadeOptions
    {





        /// <summary>Allow alpha wrapping as the last-resort fallback (null leaves <see cref="MeshRobustRepair.AlphaWrapFallback"/> at its default).</summary>
        public bool? AlphaWrapFallback { get; set; }


        /// <summary>Alpha wrap alpha parameter expressed as diagonal divisor (null leaves <see cref="MeshRobustRepair.WrapRelativeAlpha"/> at its default).</summary>
        public double? WrapRelativeAlpha { get; set; }

        /// <summary>Alpha wrap offset parameter expressed as diagonal divisor (null leaves <see cref="MeshRobustRepair.WrapRelativeOffset"/> at its default).</summary>
        public double? WrapRelativeOffset { get; set; }





    }

    /// <summary>Options for safe-by-default simplification in <see cref="SolidOps.Simplify"/> and <see cref="MeshOps.Simplify"/>.</summary>
    public sealed class SolidSimplifyFacadeOptions
    {
        /// <summary>Target maximum triangle count (mutually exclusive with <see cref="TargetEdgeLength"/>).</summary>
        public int? TargetTriangleCount { get; set; }

        /// <summary>
        /// True: the shape comes before <see cref="TargetTriangleCount"/>, and the result has more triangles, with a warning, if the count is too small for the
        /// shape. False: the count comes first, eg for a level of detail with a fixed budget (null leaves <see cref="Reducer.KeepShape"/> at its default, true).
        /// </summary>
        public bool? KeepShape { get; set; }

        /// <summary>Collapse edges shorter than this length (mutually exclusive with <see cref="TargetTriangleCount"/>).</summary>
        public double? TargetEdgeLength { get; set; }

        /// <summary>Certified maximum deviation from the input, both ways unless <see cref="MaxDeviationTwoSided"/> is false.</summary>
        public double? MaxDeviation { get; set; }

        /// <summary>Enforce a two-sided Hausdorff deviation bound when <see cref="MaxDeviation"/> is positive (null leaves <see cref="Reducer.MaxDeviationTwoSided"/> at its default).</summary>
        public bool? MaxDeviationTwoSided { get; set; }

        /// <summary>
        /// Prevent edge collapses from creating self-intersections. When null (default), the facade enables <c>true</c>
        /// for safety; set <c>false</c> to opt out explicitly.
        /// </summary>
        public bool? PreventSelfIntersections { get; set; }


        /// <summary>Keep boundary vertices fixed during simplification of open meshes (null leaves <see cref="Reducer.PreserveBoundaryShape"/> at its default).</summary>
        public bool? PreserveBoundaryShape { get; set; }

        /// <summary>Optional crease feature angle in degrees in [0, 180] (null leaves <see cref="Reducer.FeatureAngle"/> at its default).</summary>
        public double? FeatureAngle { get; set; }


        /// <summary>Verify cleanliness of the output mesh before returning success (default true; facade-owned).</summary>
        public bool VerifyClean { get; set; } = true;
    }

    /// <summary>Options for safe-by-default guarded remeshing in <see cref="SolidOps.Remesh"/>.</summary>
    public sealed class SolidRemeshFacadeOptions
    {
        /// <summary>Target isotropic edge length (must be finite and positive).</summary>
        public double TargetEdgeLength { get; set; }

        /// <summary>Number of remesh passes to run (default 10; must be positive; facade-owned).</summary>
        public int Passes { get; set; } = 10;

        /// <summary>Project remeshed vertices onto a copy of the original input surface (default true; facade-owned).</summary>
        public bool ProjectToInput { get; set; } = true;

        /// <summary>Fix all boundary edges if any exist (default true; facade-owned).</summary>
        public bool PreserveBoundary { get; set; } = true;


        /// <summary>Optional certified one-sided deviation band relative to the input (0 or null disables; must be non-negative if set).</summary>
        public double? MaxDeviation { get; set; }

        /// <summary>Optional triangle limit above which guarded rerun is skipped (null uses <see cref="GuardedRemesh"/>'s default).</summary>
        internal int? MaxRerunTriangles { get; set; }

        /// <summary>Exact pair-test budget for the guarded rerun (null uses <see cref="GuardedRemesh.DefaultMaxRerunWork"/>).</summary>
        internal long? MaxRerunWork { get; set; }

        /// <summary>Verify cleanliness of the output solid before returning success (default true; facade-owned).</summary>
        public bool VerifyClean { get; set; } = true;
    }

    /// <summary>Options for safe-by-default offset / inset operations in <see cref="SolidOps.Offset"/>.</summary>
    public sealed class SolidOffsetFacadeOptions
    {
        /// <summary>
        /// Explicit grid cell size in mesh units (null leaves <see cref="MeshOffset.CellSize"/> at its default).
        /// Ignored when <c>distance == 0</c> (which returns a clean copy without voxelizing), though negative or non-finite values are rejected.
        /// </summary>
        public double? CellSize { get; set; }

        /// <summary>Grid cell size as a fraction of |distance| in (0, 0.5] when <see cref="CellSize"/> is 0 (null leaves <see cref="MeshOffset.RelativeCellSize"/> at its default).</summary>
        public double? RelativeCellSize { get; set; }

        /// <summary>Target band tolerance in mesh units (null leaves <see cref="MeshOffset.BandTolerance"/> at its default).</summary>
        public double? BandTolerance { get; set; }







        /// <summary>Adaptively refine cells around uncertified triangles (null leaves <see cref="MeshOffset.RefineUncertified"/> at its default).</summary>
        public bool? RefineUncertified { get; set; }

        /// <summary>Retry once on a half-size grid if the result is not band certified (null leaves <see cref="MeshOffset.FallbackToFinerCell"/> at its default).</summary>
        public bool? FallbackToFinerCell { get; set; }

        /// <summary>Retry once at the coarsest cell (half |distance|) if the requested grid exceeds limits (null leaves <see cref="MeshOffset.AllowCoarserCell"/> at its default).</summary>
        public bool? AllowCoarserCell { get; set; }


        /// <summary>Read one outward side for parts stored with doubled faces (null leaves <see cref="MeshOffset.ReadOneSide"/> at its default).</summary>
        public bool? ReadOneSide { get; set; }

        /// <summary>Verify cleanliness of the output solid before returning success (default true; facade-owned).</summary>
        public bool VerifyClean { get; set; } = true;
    }

    /// <summary>Options for safe-by-default solid plane cuts in <see cref="SolidOps.PlaneCut"/>.</summary>
    public sealed class SolidPlaneCutFacadeOptions
    {
        /// <summary>Compute the removed half internally as well to catch shells on the removed side and match cut faces (null leaves <see cref="SolidPlaneCut.ComputeRemoved"/> at its default).</summary>
        public bool? ComputeRemoved { get; set; }

        /// <summary>Read one outward side for parts stored with doubled faces (null leaves <see cref="SolidPlaneCut.ReadOneSide"/> at its default).</summary>
        public bool? ReadOneSide { get; set; }

        /// <summary>Assign a triangle group ID to newly created cut faces when the mesh has no groups (null leaves <see cref="SolidPlaneCut.TagCutFaces"/> at its default).</summary>
        public bool? TagCutFaces { get; set; }

        /// <summary>
        /// Allow valid solids that touch themselves at duplicated vertices on the cut plane (default true, reported as
        /// <see cref="GeometryStatus.SuccessWithWarnings"/>). When false, contact outputs fail with <see cref="GeometryStatus.NotClean"/>.
        /// </summary>
        public bool AllowContacts { get; set; } = true;

        /// <summary>Verify cleanliness of a non-empty kept solid before returning success (default true; facade-owned).</summary>
        public bool VerifyClean { get; set; } = true;
    }

    /// <summary>
    /// Safe-by-default, non-mutating facade for closed manifold solid operations.
    /// Every method validates preconditions up front, operates on defensive copies so caller inputs are never mutated,
    /// returns <see cref="GeometryResult{T}"/> instead of throwing on geometric failures, and checks output cleanliness.
    /// </summary>
    public static class SolidOps
    {
        [ThreadStatic]
        internal static Action? OnRemeshPassForTests;

        [ThreadStatic]
        internal static Action? OnSimplifyCancelPollForTests;

        /// <summary>
        /// Computes the union of two solids via <see cref="SolidBooleanPipeline"/> without mutating either input.
        /// Validates only null, empty, and non-finite coordinates up front; <see cref="SolidBooleanPipeline"/>'s own defaults
        /// govern repair and refusal unless overridden on <paramref name="options"/>.
        /// </summary>
        public static GeometryResult<DMesh3> Union(
            DMesh3 a,
            DMesh3 b,
            SolidBooleanFacadeOptions? options = null,
            CancellationToken cancel = default)
        {
            return RunBoolean(new[] { a, b }, ExactMeshBoolean.Operations.Union, options, cancel);
        }

        /// <summary>
        /// Computes the difference (<paramref name="a"/> minus <paramref name="b"/>) of two solids via <see cref="SolidBooleanPipeline"/>
        /// without mutating either input. Validates only null, empty, and non-finite coordinates up front.
        /// </summary>
        public static GeometryResult<DMesh3> Difference(
            DMesh3 a,
            DMesh3 b,
            SolidBooleanFacadeOptions? options = null,
            CancellationToken cancel = default)
        {
            return RunBoolean(new[] { a, b }, ExactMeshBoolean.Operations.Difference, options, cancel);
        }

        /// <summary>
        /// Computes the intersection of two solids via <see cref="SolidBooleanPipeline"/> without mutating either input.
        /// Validates only null, empty, and non-finite coordinates up front.
        /// </summary>
        public static GeometryResult<DMesh3> Intersection(
            DMesh3 a,
            DMesh3 b,
            SolidBooleanFacadeOptions? options = null,
            CancellationToken cancel = default)
        {
            return RunBoolean(new[] { a, b }, ExactMeshBoolean.Operations.Intersection, options, cancel);
        }

        /// <summary>
        /// Computes the union of one or more solids via <see cref="SolidBooleanPipeline"/> without mutating any input mesh.
        /// Validates only null, empty, and non-finite coordinates up front.
        /// </summary>
        public static GeometryResult<DMesh3> UnionAll(
            IReadOnlyList<DMesh3> solids,
            SolidBooleanFacadeOptions? options = null,
            CancellationToken cancel = default)
        {
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (solids == null)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Input solid list is null.");
            if (solids.Count == 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Input solid list must contain at least one solid.");

            SolidBooleanFacadeOptions opts = options ?? new SolidBooleanFacadeOptions();

            var copies = new List<DMesh3>(solids.Count);
            for (int i = 0; i < solids.Count; ++i)
            {
                if (cancel.IsCancellationRequested)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

                GeometryResult<DMesh3> validated = CloneAndValidateGeneralMesh(solids[i], "input " + i.ToString(CultureInfo.InvariantCulture), requireNonEmpty: true, cancel);
                if (!validated.IsSuccess || validated.Value == null)
                    return validated;
                copies.Add(validated.Value);
            }

            return ExecuteBooleanPipeline(copies, ExactMeshBoolean.Operations.Union, opts, cancel);
        }

        /// <summary>
        /// Repairs a mesh copy into a clean closed solid using <see cref="MeshRobustRepair"/> without mutating the input.
        /// A file that cannot be repaired comes back as a rough closed shell around its surfaces: a success with <see cref="GeometryResult{T}.IsRoughShell"/> true and a warning. Check it where you need the solid of the file, eg for its
        /// volume or for booleans; <see cref="MeshRobustRepair"/> with <see cref="MeshRobustRepair.WrapInput"/> = None refuses such a file instead.
        /// Surfaces any non-zero <see cref="MeshRobustRepair.ResultLosses"/> flags and fallback paths as warnings.
        /// </summary>
        public static GeometryResult<DMesh3> Repair(
            DMesh3 mesh,
            SolidRepairFacadeOptions? options = null,
            CancellationToken cancel = default)
        {
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

            SolidRepairFacadeOptions opts = options ?? new SolidRepairFacadeOptions();
            GeometryResult<DMesh3>? optErr = ValidateRepairOptions(opts);
            if (optErr != null)
                return optErr;

            GeometryResult<DMesh3> validated = CloneAndValidateGeneralMesh(mesh, "input", requireNonEmpty: true, cancel);
            if (!validated.IsSuccess || validated.Value == null)
                return validated;

            var repair = new MeshRobustRepair(validated.Value);
            ApplyRepairOptions(repair, opts);
            repair.CancelF = () => cancel.IsCancellationRequested;

            bool ok;
            try
            {
                ok = repair.Apply();
            }
            catch (OperationCanceledException)
            {
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            }

            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

            List<string> warnings = CollectRepairWarnings(repair);
            if (!ok)
            {
                string reason = repair.ResultReason ?? "";
                if (reason == MeshRobustRepair.ScaleNotFinite ||
                    reason == MeshRobustRepair.OutsideRange ||
                    reason == MeshRobustRepair.NoArea)
                {
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, reason, warnings);
                }

                if (repair.Mesh != null && repair.Mesh.TriangleCount > 0)
                {
                    if (reason.Length == 0)
                        reason = MeshRobustRepair.NotCleanReason(repair.Mesh, repair.CheckSelfIntersections);
                    return GeometryResult<DMesh3>.Fail(
                        GeometryStatus.NotClean,
                        "Repair did not produce a clean solid: " + reason,
                        warnings);
                }

                return GeometryResult<DMesh3>.Fail(
                    GeometryStatus.OperationFailed,
                    reason.Length > 0 ? "Repair failed: " + reason : "Repair failed.",
                    warnings);
            }

            if (repair.Mesh == null || repair.Mesh.TriangleCount == 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Repair returned an empty mesh.", warnings);

            string postReason = MeshRobustRepair.NotCleanReason(repair.Mesh, repair.CheckSelfIntersections);
            if (postReason.Length > 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Repair returned an unclean mesh: " + postReason, warnings);

            GeometryResult<DMesh3> repaired = warnings.Count > 0
                ? GeometryResult<DMesh3>.OkWithWarnings(repair.Mesh, warnings)
                : GeometryResult<DMesh3>.Ok(repair.Mesh);
            return repair.InputWrapReason != "" ? repaired.AsRoughShell() : repaired;
        }

        /// <summary>
        /// Simplifies a closed solid copy using <see cref="Reducer"/> with self-intersection prevention enabled by default.
        /// A warning says so if the target is missed, or if the result is found to be more than 2 % of the model's size away from the input (without
        /// <see cref="SolidSimplifyFacadeOptions.MaxDeviation"/>). That is a quick look at points of both meshes: it can miss a small spot, <see cref="MeshHausdorffDistance"/> measures exactly.
        /// Never mutates <paramref name="mesh"/>.
        /// </summary>
        public static GeometryResult<DMesh3> Simplify(
            DMesh3 mesh,
            SolidSimplifyFacadeOptions options,
            CancellationToken cancel = default)
        {
            return RunSimplify(mesh, options, requireClosedSolid: true, cancel);
        }

        /// <summary>
        /// Remeshes a closed solid copy using <see cref="GuardedRemesh"/> without mutating <paramref name="mesh"/>.
        /// Surfaces guard fallback, budget, unchanged, and loss diagnostics honestly as warnings or <see cref="GeometryStatus.NotClean"/>.
        /// Inside <see cref="GuardedRemesh"/> guarded/region reruns (which run within a fixed work limit),
        /// cancellation takes effect between passes because <see cref="GuardedRemesh"/> binds its internal work-budget progress object.
        /// </summary>
        public static GeometryResult<DMesh3> Remesh(
            DMesh3 mesh,
            SolidRemeshFacadeOptions options,
            CancellationToken cancel = default)
        {
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (options == null)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Remesh options are null.");

            GeometryResult<DMesh3>? optErr = ValidateRemeshOptions(options);
            if (optErr != null)
                return optErr;

            GeometryResult<DMesh3> validated = CloneAndValidateSolid(mesh, "input", cancel);
            if (!validated.IsSuccess || validated.Value == null)
                return validated;

            DMesh3 work = validated.Value;
            GuardedRemeshStatus status;
            GuardedRemeshReport report;
            try
            {
                status = GuardedRemesh.Run(
                    work,
                    m =>
                    {
                        var r = new Remesher(m);
                        r.SetTargetEdgeLength(options.TargetEdgeLength);
                        if (options.ProjectToInput)
                            r.SetProjectionTarget(MeshProjectionTarget.Auto(m));
                        ApplyRemeshOptions(r, options);
                        if (options.PreserveBoundary)
                            MeshConstraintUtil.FixAllBoundaryEdges(r);
                        r.Progress = new ProgressCancel(() => cancel.IsCancellationRequested);
                        return r;
                    },
                    r =>
                    {
                        for (int pass = 0; pass < options.Passes; ++pass)
                        {
                            cancel.ThrowIfCancellationRequested();
                            r.BasicRemeshPass();
                            OnRemeshPassForTests?.Invoke();
                            cancel.ThrowIfCancellationRequested();
                        }
                    },
                    options.MaxRerunTriangles ?? 0,
                    options.MaxRerunWork ?? GuardedRemesh.DefaultMaxRerunWork,
                    out _,
                    out report);
            }
            catch (OperationCanceledException)
            {
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            }

            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

            var warnings = new List<string>();
            if (status == GuardedRemeshStatus.TooLargeForRerun)
                warnings.Add("Remesh produced self-intersections and the mesh is too large for the guarded rerun, which was skipped. Call GuardedRemesh.Run to set the limit.");
            else if (status == GuardedRemeshStatus.RerunBudgetExceeded)
                warnings.Add("Guarded remesh rerun exceeded its work limit (GuardedRemesh.DefaultMaxRerunWork); unguarded result kept. Call GuardedRemesh.Run to set a larger limit.");
            else if (status == GuardedRemeshStatus.InputIntersecting)
                warnings.Add("Input mesh already contained self-intersections; guard could not remove them. Call SolidOps.Repair first.");

            if (report.Unchanged && options.Passes > 0)
                warnings.Add("Remesh left the mesh unchanged after the requested passes.");
            if (report.AreaFloorUsed)
                warnings.Add("Remesh retried with a minimum triangle area floor to prevent degenerate triangles.");
            if (report.InvertingPartsHeld > 0)
                warnings.Add("Remesh held " + report.InvertingPartsHeld.ToString(CultureInfo.InvariantCulture) + " closed part(s) unchanged to prevent inversion.");
            if (report.CollapsedParts > 0)
                warnings.Add("Remesh collapsed " + report.CollapsedParts.ToString(CultureInfo.InvariantCulture) + " closed part(s).");
            if (report.Loss.SurfaceLost)
                warnings.Add("Remesh reported significant surface loss relative to the input.");

            DMesh3 result = new DMesh3(work, bCompact: true);
            if (options.VerifyClean)
            {
                string notClean = MeshRobustRepair.NotCleanReason(result, checkSelfIntersections: true);
                if (notClean.Length > 0)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Remeshed solid is not clean: " + notClean, warnings);
            }

            return warnings.Count > 0
                ? GeometryResult<DMesh3>.OkWithWarnings(result, warnings)
                : GeometryResult<DMesh3>.Ok(result);
        }

        /// <summary>
        /// Offsets (positive <paramref name="distance"/>) or insets (negative <paramref name="distance"/>) a closed solid copy
        /// via <see cref="MeshOffset"/> without mutating <paramref name="mesh"/>. A distance of exactly 0 returns a validated
        /// compact copy with unused isolated vertices removed without voxelizing (range checks on options still run, and a
        /// positive <see cref="SolidOffsetFacadeOptions.CellSize"/> emits a warning noting it was ignored).
        /// </summary>
        public static GeometryResult<DMesh3> Offset(
            DMesh3 mesh,
            double distance,
            SolidOffsetFacadeOptions? options = null,
            CancellationToken cancel = default)
        {
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (!MathUtil.IsFinite(distance))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Offset distance must be finite.");

            SolidOffsetFacadeOptions opts = options ?? new SolidOffsetFacadeOptions();
            GeometryResult<DMesh3>? optErr = ValidateOffsetOptions(opts, distance);
            if (optErr != null)
                return optErr;

            GeometryResult<DMesh3> validated = CloneAndValidateSolid(mesh, "input", cancel);
            if (!validated.IsSuccess || validated.Value == null)
                return validated;

            if (distance == 0)
            {
                DMesh3 zeroCopy = validated.Value;
                MeshEditor.RemoveUnusedVertices(zeroCopy);
                zeroCopy = new DMesh3(zeroCopy, bCompact: true);
                if (opts.VerifyClean)
                {
                    string reason = MeshRobustRepair.NotCleanReason(zeroCopy, checkSelfIntersections: true);
                    if (reason.Length > 0)
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Input solid is not clean: " + reason + ". Call SolidOps.Repair first.");
                }
                if (opts.CellSize.HasValue && opts.CellSize.Value > 0)
                {
                    return GeometryResult<DMesh3>.OkWithWarnings(
                        zeroCopy,
                        new[] { "Offset distance is 0; returned a clean copy without voxelizing (CellSize was ignored)." });
                }
                return GeometryResult<DMesh3>.Ok(zeroCopy);
            }

            var offset = new MeshOffset(validated.Value, distance);
            ApplyOffsetOptions(offset, opts);
            offset.CancelF = () => cancel.IsCancellationRequested;
            OffsetForTests?.Invoke(offset);

            bool ok;
            try
            {
                ok = offset.Compute();
            }
            catch (OperationCanceledException)
            {
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            }

            if (cancel.IsCancellationRequested || offset.ResultStatus == MeshOffset.Status.Cancelled)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

            if (offset.ResultStatus == MeshOffset.Status.Empty)
            {
                return GeometryResult<DMesh3>.OkWithWarnings(
                    new DMesh3(),
                    new[] { "Offset removed the entire solid (empty result)." });
            }

            if (!ok || offset.ResultStatus != MeshOffset.Status.Success || offset.Result == null)
            {
                switch (offset.ResultStatus)
                {
                    case MeshOffset.Status.InvalidInput:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Offset failed: " + offset.ResultStatus + ". Call SolidOps.Repair first.");
                    case MeshOffset.Status.InvalidParameters:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Offset failed: " + offset.ResultStatus);
                    case MeshOffset.Status.NotClosed:
                    case MeshOffset.Status.InsideOut:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Offset input is not a valid outward solid: " + offset.ResultStatus + ". Call SolidOps.Repair first.");
                    case MeshOffset.Status.LargePartMissing:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.OperationFailed, "Offset lacks a large part, up to " + offset.MissingDistance.ToString("G6", CultureInfo.InvariantCulture)
                            + " away from the result: use a smaller CellSize than " + offset.UsedCellSize.ToString("G6", CultureInfo.InvariantCulture) + ".");
                    case MeshOffset.Status.NotResolved:
                        string msg = offset.SuggestedCellSize > 0
                            ? "Offset was not resolved at the current grid; try SuggestedCellSize " + offset.SuggestedCellSize.ToString("G6", CultureInfo.InvariantCulture) + "."
                            : "Offset was not resolved at the current grid.";
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.OperationFailed, msg);
                    default:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.OperationFailed, "Offset failed: " + offset.ResultStatus);
                }
            }

            var warnings = new List<string>();
            if (offset.CoarserCellUsed)
                warnings.Add("Offset used the coarsest allowed grid cell (" + offset.UsedCellSize.ToString("G6", CultureInfo.InvariantCulture) + ").");
            if (offset.FinerCellUsed)
                warnings.Add("Offset retried on a finer grid cell (" + offset.UsedCellSize.ToString("G6", CultureInfo.InvariantCulture) + ").");
            AddDoubledInputWarnings(warnings, offset.DoubledInput, "Input");
            if (offset.MissingThinPoints > 0)
            {
                warnings.Add(
                    "Offset reported " + offset.MissingThinPoints.ToString(CultureInfo.InvariantCulture) +
                    " missing thin point(s) (MissingThinDistance=" +
                    offset.MissingThinDistance.ToString("G6", CultureInfo.InvariantCulture) + ").");
            }
            if (!offset.SelfIntersectionFree)
                warnings.Add("Offset output is not certified free of self-intersections or degenerate triangles.");
            if (!offset.BandCertified)
            {
                warnings.Add(
                    "Offset band was not certified (BandDeviation=" +
                    offset.BandDeviation.ToString("G6", CultureInfo.InvariantCulture) +
                    ", UncertifiedTriangles=" +
                    offset.UncertifiedTriangles.ToString(CultureInfo.InvariantCulture) +
                    ", SurfaceComplete=" + offset.SurfaceComplete +
                    ", MissingBound=" +
                    offset.MissingBound.ToString("G6", CultureInfo.InvariantCulture) +
                    ", MissingPoints=" +
                    offset.MissingPoints.ToString(CultureInfo.InvariantCulture) + ").");
            }

            if (opts.VerifyClean)
            {
                if (!offset.SelfIntersectionFree)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Offset output is not clean (self-intersections or degenerate triangles).", warnings);
                string notClean = MeshRobustRepair.NotCleanReason(offset.Result, checkSelfIntersections: true);
                if (notClean.Length > 0)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Offset output is not clean: " + notClean, warnings);
            }

            return warnings.Count > 0
                ? GeometryResult<DMesh3>.OkWithWarnings(offset.Result, warnings)
                : GeometryResult<DMesh3>.Ok(offset.Result);
        }

        /// <summary>
        /// Cuts a closed solid copy with the specified plane via <see cref="SolidPlaneCut"/> and returns the kept half
        /// (the side opposite <paramref name="planeNormal"/>) without mutating <paramref name="mesh"/>.
        /// Note: <see cref="SolidPlaneCut"/> does not accept a cancellation token internally, so <paramref name="cancel"/>
        /// is checked before and after <see cref="SolidPlaneCut.Compute"/>.
        /// </summary>
        public static GeometryResult<DMesh3> PlaneCut(
            DMesh3 mesh,
            Vector3d planeOrigin,
            Vector3d planeNormal,
            SolidPlaneCutFacadeOptions? options = null,
            CancellationToken cancel = default)
        {
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (!planeOrigin.IsFinite)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Plane origin must be finite.");
            if (!planeNormal.IsFinite || planeNormal.MaxAbs == 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Plane normal must be finite and non-zero.");

            SolidPlaneCutFacadeOptions opts = options ?? new SolidPlaneCutFacadeOptions();
            GeometryResult<DMesh3> validated = CloneAndValidateSolid(mesh, "input", cancel);
            if (!validated.IsSuccess || validated.Value == null)
                return validated;

            var cut = new SolidPlaneCut(validated.Value, planeOrigin, planeNormal);
            ApplyPlaneCutOptions(cut, opts);

            bool ok;
            try
            {
                ok = cut.Compute();
            }
            catch (OperationCanceledException)
            {
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            }

            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

            if (!ok || cut.Status != SolidPlaneCut.CutStatus.Success)
            {
                string error = !string.IsNullOrEmpty(cut.Error) ? cut.Error : cut.Status.ToString();
                switch (cut.Status)
                {
                    case SolidPlaneCut.CutStatus.InvalidInput:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, error);
                    case SolidPlaneCut.CutStatus.OpenInput:
                    case SolidPlaneCut.CutStatus.InconsistentOrientation:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, error + " Call SolidOps.Repair first.");
                    default:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.OperationFailed, error);
                }
            }

            if (cut.Kept == null)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.OperationFailed, "Plane cut returned a null kept half.");

            var warnings = new List<string>();
            if (cut.IsExact)
                warnings.Add("Plane cut used the exact boolean fallback (coordinates were rounded once more).");
            if (cut.ComputeRemoved && !cut.CutFacesMatch)
                warnings.Add("Cut faces of kept and removed halves may not match bit for bit (CutFacesMatch=false).");
            AddDoubledInputWarnings(warnings, cut.DoubledInput, "Input");
            if (cut.LargestMove > 0 && MathUtil.IsFinite(cut.LargestMove))
                warnings.Add("Plane cut merged near-coincident vertices by up to " + cut.LargestMove.ToString("G6", CultureInfo.InvariantCulture) + ".");

            if (cut.KeptKind == SolidPlaneCut.HalfKind.SolidWithContacts)
            {
                if (!opts.AllowContacts)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Kept half touches itself along the cut plane (SolidWithContacts).", warnings);
                warnings.Add("Kept half touches itself along the cut plane (SolidWithContacts).");
            }
            else if (cut.KeptKind == SolidPlaneCut.HalfKind.Solid && opts.VerifyClean)
            {
                string notClean = MeshRobustRepair.NotCleanReason(cut.Kept, checkSelfIntersections: true);
                if (notClean.Length > 0)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Plane cut result is not clean: " + notClean, warnings);
            }

            return warnings.Count > 0
                ? GeometryResult<DMesh3>.OkWithWarnings(cut.Kept, warnings)
                : GeometryResult<DMesh3>.Ok(cut.Kept);
        }

        internal static GeometryResult<DMesh3> RunSimplify(
            DMesh3 mesh,
            SolidSimplifyFacadeOptions options,
            bool requireClosedSolid,
            CancellationToken cancel)
        {
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (options == null)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Simplify options are null.");

            GeometryResult<DMesh3>? optErr = ValidateSimplifyOptions(options);
            if (optErr != null)
                return optErr;

            GeometryResult<DMesh3> validated = requireClosedSolid
                ? CloneAndValidateSolid(mesh, "input", cancel)
                : CloneAndValidateGeneralMesh(mesh, "input", requireNonEmpty: true, cancel);
            if (!validated.IsSuccess || validated.Value == null)
                return validated;

            DMesh3 work = validated.Value;
            bool wasClosed = work.IsClosed();
            var reducer = new Reducer(work);
            ApplySimplifyOptions(reducer, options);
            reducer.Progress = new ProgressCancel(() =>
            {
                OnSimplifyCancelPollForTests?.Invoke();
                return cancel.IsCancellationRequested;
            });

            try
            {
                if (options.TargetTriangleCount.HasValue)
                    reducer.ReduceToTriangleCount(options.TargetTriangleCount.Value);
                else if (options.TargetEdgeLength.HasValue)
                    reducer.ReduceToEdgeLength(options.TargetEdgeLength.Value);
                else
                    reducer.ReduceToTriangleCount(requireClosedSolid || wasClosed ? 4 : 1);
            }
            catch (OperationCanceledException)
            {
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            }
            catch (InvalidOperationException ex)
            {
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, ex.Message);
            }

            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

            DMesh3 result = new DMesh3(work, bCompact: true);
            var warnings = new List<string>();
            if (options.TargetTriangleCount.HasValue && result.TriangleCount > options.TargetTriangleCount.Value)
            {
                warnings.Add(
                    "Requested target triangle count " + options.TargetTriangleCount.Value.ToString(CultureInfo.InvariantCulture) +
                    " was not reached; stopped at " + result.TriangleCount.ToString(CultureInfo.InvariantCulture) + " triangles.");
            }
            else if (options.TargetEdgeLength.HasValue)
            {
                double target = options.TargetEdgeLength.Value;
                int shortEdges = CountEdgesShorterThan(result, target);
                if (shortEdges > 0)
                {
                    warnings.Add(
                        "Requested target edge length " + target.ToString("G6", CultureInfo.InvariantCulture) +
                        " was not fully reached; " + shortEdges.ToString(CultureInfo.InvariantCulture) + " edge(s) remain shorter.");
                }
            }
            // (a deviation that the caller allowed is no loss)
            if (!(options.MaxDeviation > 0) && ShapeHint(reducer, mesh, result) is string hint)
                warnings.Add(hint);

            if (options.VerifyClean)
            {
                if (requireClosedSolid || wasClosed)
                {
                    string reason = MeshRobustRepair.NotCleanReason(result, checkSelfIntersections: true);
                    if (reason.Length > 0)
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Simplified mesh is not clean: " + reason, warnings);
                }
                else
                {
                    MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(result, checkSelfIntersections: true);
                    defects &= ~MeshRobustRepair.Defects.NotClosed;
                    if (defects != MeshRobustRepair.Defects.None)
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Simplified mesh has defects: " + defects, warnings);
                }
            }

            return warnings.Count > 0
                ? GeometryResult<DMesh3>.OkWithWarnings(result, warnings)
                : GeometryResult<DMesh3>.Ok(result);
        }

        internal static GeometryResult<DMesh3> CloneAndValidateGeneralMesh(
            DMesh3? mesh,
            string label,
            bool requireNonEmpty,
            CancellationToken cancel)
        {
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (mesh == null)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Mesh (" + label + ") is null.");
            if (requireNonEmpty && mesh.TriangleCount == 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Mesh (" + label + ") has no triangles.");

            int badVid = FindFirstNonFiniteVertex(mesh, cancel);
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (badVid >= 0)
            {
                return GeometryResult<DMesh3>.Fail(
                    GeometryStatus.InvalidInput,
                    "Mesh (" + label + ") has a non-finite coordinate at vertex " + badVid.ToString(CultureInfo.InvariantCulture) + ".");
            }

            return GeometryResult<DMesh3>.Ok(new DMesh3(mesh));
        }

        internal static int FindFirstNonFiniteVertex(DMesh3 mesh, CancellationToken cancel)
        {
            int count = 0;
            foreach (int vid in mesh.VertexIndices())
            {
                if ((count++ & 4095) == 0 && cancel.IsCancellationRequested)
                    return -1;
                if (!mesh.GetVertex(vid).IsFinite)
                    return vid;
            }
            return -1;
        }

        private static GeometryResult<DMesh3> CloneAndValidateSolid(DMesh3? mesh, string label, CancellationToken cancel)
        {
            GeometryResult<DMesh3> general = CloneAndValidateGeneralMesh(mesh, label, requireNonEmpty: true, cancel);
            if (!general.IsSuccess || general.Value == null)
                return general;

            DMesh3 copy = general.Value;
            if (!copy.IsClosed())
                return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Solid (" + label + ") is not closed. Call SolidOps.Repair first.");

            int checkedVerts = 0;
            foreach (int vid in copy.VertexIndices())
            {
                if ((checkedVerts++ & 4095) == 0 && cancel.IsCancellationRequested)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
                if (copy.IsBowtieVertex(vid))
                {
                    return GeometryResult<DMesh3>.Fail(
                        GeometryStatus.NotClean,
                        "Solid (" + label + ") has bowtie vertex " + vid.ToString(CultureInfo.InvariantCulture) + ". Call SolidOps.Repair first.");
                }
            }

            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (MeshRobustRepair.HasDegenerateTriangles(copy))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Solid (" + label + ") has degenerate triangles. Call SolidOps.Repair first.");
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(copy) > 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Solid (" + label + ") has inconsistent triangle orientation. Call SolidOps.Repair first.");
            if (MeshPostRepairCleanup.OrientationFlips(copy, null).Count > 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Solid (" + label + ") has inside-out component(s). Call SolidOps.Repair first.");
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

            int pairCap = SolidBooleanPipeline.FinalCheckPairCap;
            int siCount = MeshRepairMetrics.SelfIntersectionsAtMost(copy, pairCap);
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            if (siCount > pairCap)
            {
                return GeometryResult<DMesh3>.Fail(
                    GeometryStatus.NotClean,
                    "Solid (" + label + ") has self-intersections (exceeds " + pairCap.ToString(CultureInfo.InvariantCulture) + " intersecting triangle pairs). Call SolidOps.Repair first.");
            }
            if (siCount > 0)
            {
                bool hasCrossing = SolidBooleanPipeline.CrossingTrianglesOfAll(copy).Count > 0;
                if (cancel.IsCancellationRequested)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
                if (hasCrossing)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, "Solid (" + label + ") has self-intersections. Call SolidOps.Repair first.");
            }

            return general;
        }

        internal static void ApplyBooleanOptions(SolidBooleanPipeline pipeline, SolidBooleanFacadeOptions opts)
        {
            if (opts.RepairOnRefusal.HasValue)
                pipeline.RepairOnRefusal = opts.RepairOnRefusal.Value;
            if (opts.PreserveTriangleGroups.HasValue)
                pipeline.PreserveTriangleGroups = opts.PreserveTriangleGroups.Value;
        }

        internal static void ApplyRepairOptions(MeshRobustRepair repair, SolidRepairFacadeOptions opts)
        {
            if (opts.AlphaWrapFallback.HasValue)
                repair.AlphaWrapFallback = opts.AlphaWrapFallback.Value;
            if (opts.WrapRelativeAlpha.HasValue)
                repair.WrapRelativeAlpha = opts.WrapRelativeAlpha.Value;
            if (opts.WrapRelativeOffset.HasValue)
                repair.WrapRelativeOffset = opts.WrapRelativeOffset.Value;
        }

        // (the Reducer has looked already, unless it keeps to the count)
        internal static string? ShapeHint(Reducer reducer, DMesh3 input, DMesh3 result)
        {
            return reducer.ShapeStatus == ReducerShapeStatus.NotChecked ? SimplifiedShape.Warning(input, result) : reducer.ShapeWarning;
        }

        internal static void ApplySimplifyOptions(Reducer reducer, SolidSimplifyFacadeOptions opts)
        {
            if (opts.KeepShape.HasValue)
                reducer.KeepShape = opts.KeepShape.Value;
            reducer.PreventSelfIntersections = opts.PreventSelfIntersections ?? true;
            if (opts.PreserveBoundaryShape.HasValue)
                reducer.PreserveBoundaryShape = opts.PreserveBoundaryShape.Value;
            if (opts.MaxDeviationTwoSided.HasValue)
                reducer.MaxDeviationTwoSided = opts.MaxDeviationTwoSided.Value;
            if (opts.MaxDeviation.HasValue)
                reducer.MaxDeviation = opts.MaxDeviation.Value;
            if (opts.FeatureAngle.HasValue)
                reducer.FeatureAngle = opts.FeatureAngle.Value;
        }

        internal static void ApplyRemeshOptions(Remesher remesher, SolidRemeshFacadeOptions? opts)
        {
            if (opts == null)
                return;
            if (opts.MaxDeviation.HasValue)
                remesher.MaxDeviation = opts.MaxDeviation.Value;
        }

        // (tests, on this thread) called with the offset before it is computed
        [ThreadStatic] internal static Action<MeshOffset>? OffsetForTests;

        internal static void ApplyOffsetOptions(MeshOffset offset, SolidOffsetFacadeOptions opts)
        {
            if (opts.CellSize.HasValue)
                offset.CellSize = opts.CellSize.Value;
            if (opts.RelativeCellSize.HasValue)
                offset.RelativeCellSize = opts.RelativeCellSize.Value;
            if (opts.BandTolerance.HasValue)
                offset.BandTolerance = opts.BandTolerance.Value;
            if (opts.RefineUncertified.HasValue)
                offset.RefineUncertified = opts.RefineUncertified.Value;
            if (opts.FallbackToFinerCell.HasValue)
                offset.FallbackToFinerCell = opts.FallbackToFinerCell.Value;
            if (opts.AllowCoarserCell.HasValue)
                offset.AllowCoarserCell = opts.AllowCoarserCell.Value;
            if (opts.ReadOneSide.HasValue)
                offset.ReadOneSide = opts.ReadOneSide.Value;
        }

        internal static void ApplyPlaneCutOptions(SolidPlaneCut cut, SolidPlaneCutFacadeOptions opts)
        {
            if (opts.ComputeRemoved.HasValue)
                cut.ComputeRemoved = opts.ComputeRemoved.Value;
            if (opts.ReadOneSide.HasValue)
                cut.ReadOneSide = opts.ReadOneSide.Value;
            if (opts.TagCutFaces.HasValue)
                cut.TagCutFaces = opts.TagCutFaces.Value;
        }

        private static GeometryResult<DMesh3> RunBoolean(
            DMesh3[] inputs,
            ExactMeshBoolean.Operations op,
            SolidBooleanFacadeOptions? options,
            CancellationToken cancel)
        {
            if (cancel.IsCancellationRequested)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

            SolidBooleanFacadeOptions opts = options ?? new SolidBooleanFacadeOptions();

            var copies = new List<DMesh3>(inputs.Length);
            for (int i = 0; i < inputs.Length; ++i)
            {
                GeometryResult<DMesh3> validated = CloneAndValidateGeneralMesh(inputs[i], "input " + i.ToString(CultureInfo.InvariantCulture), requireNonEmpty: true, cancel);
                if (!validated.IsSuccess || validated.Value == null)
                    return validated;
                copies.Add(validated.Value);
            }

            return ExecuteBooleanPipeline(copies, op, opts, cancel);
        }

        private static GeometryResult<DMesh3> ExecuteBooleanPipeline(
            List<DMesh3> copies,
            ExactMeshBoolean.Operations op,
            SolidBooleanFacadeOptions opts,
            CancellationToken cancel)
        {
            var pipeline = new SolidBooleanPipeline(copies, op);
            ApplyBooleanOptions(pipeline, opts);
            pipeline.Cancellation = cancel;

            bool ok;
            try
            {
                ok = pipeline.Compute();
            }
            catch (OperationCanceledException)
            {
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");
            }

            if (cancel.IsCancellationRequested || pipeline.Status == SolidBooleanPipeline.PipelineStatus.Cancelled)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

            return BuildBooleanResult(pipeline, opts, ok);
        }

        internal static GeometryResult<DMesh3> BuildBooleanResult(
            SolidBooleanPipeline pipeline,
            SolidBooleanFacadeOptions opts,
            bool ok)
        {
            List<string> warnings = CollectBooleanWarnings(pipeline.Report, opts.VerifyClean);
            if (!ok || pipeline.Status != SolidBooleanPipeline.PipelineStatus.Success)
            {
                string error = !string.IsNullOrEmpty(pipeline.Error) ? pipeline.Error : pipeline.Status.ToString();
                error = AppendUnconfirmedResultNote(error, pipeline.Report);
                switch (pipeline.Status)
                {
                    case SolidBooleanPipeline.PipelineStatus.InvalidInput:
                    case SolidBooleanPipeline.PipelineStatus.ThinInput:
                    case SolidBooleanPipeline.PipelineStatus.DoubledInput:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, error, warnings);
                    case SolidBooleanPipeline.PipelineStatus.OpenInput:
                    case SolidBooleanPipeline.PipelineStatus.InconsistentOrientation:
                    case SolidBooleanPipeline.PipelineStatus.InsideOutInput:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.NotClean, error, warnings);
                    default:
                        return GeometryResult<DMesh3>.Fail(GeometryStatus.OperationFailed, error, warnings);
                }
            }

            if (pipeline.Result == null)
            {
                return GeometryResult<DMesh3>.Fail(
                    GeometryStatus.OperationFailed,
                    AppendUnconfirmedResultNote("Boolean pipeline returned a null result.", pipeline.Report),
                    warnings);
            }

            SolidBooleanReport report = pipeline.Report;
            if (report.ResultKind == SolidBooleanResultKind.SolidWithContacts)
            {
                if (!opts.AllowContacts)
                {
                    return GeometryResult<DMesh3>.Fail(
                        GeometryStatus.NotClean,
                        AppendUnconfirmedResultNote(
                            "Boolean result has self-contacts at " + report.ContactsResult.ToString(CultureInfo.InvariantCulture) + " position(s).",
                            report),
                        warnings);
                }
            }
            else if (report.ResultKind == SolidBooleanResultKind.SolidNotClean && opts.VerifyClean)
            {
                return GeometryResult<DMesh3>.Fail(
                    GeometryStatus.NotClean,
                    AppendUnconfirmedResultNote("Boolean result is not clean: " + report.NotCleanReason, report),
                    warnings);
            }

            return warnings.Count > 0
                ? GeometryResult<DMesh3>.OkWithWarnings(pipeline.Result, warnings)
                : GeometryResult<DMesh3>.Ok(pipeline.Result);
        }

        private static string AppendUnconfirmedResultNote(string error, SolidBooleanReport? report)
        {
            if (report != null && report.UnconfirmedResult != null && !error.Contains("Report.UnconfirmedResult"))
                return error + " An unconfirmed repaired result exists; re-run with SolidBooleanPipeline directly to inspect Report.UnconfirmedResult.";
            return error;
        }

        private static int CountEdgesShorterThan(DMesh3 mesh, double target)
        {
            int count = 0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero;
            foreach (int eid in mesh.EdgeIndices())
            {
                if (!mesh.GetEdgeV(eid, ref a, ref b))
                    continue;
                Vector3d d = b - a;
                if (!d.IsFinite)
                    continue;
                double maxAbs = d.MaxAbs;
                if (maxAbs >= target)
                    continue;
                if (maxAbs == 0)
                {
                    count++;
                    continue;
                }
                double len = maxAbs * (d / maxAbs).Length;
                if (len < target)
                    count++;
            }
            return count;
        }

        private struct LeftOutCount
        {
            public int Parts;
            public int Triangles;
        }

        private static void AddDoubledInputWarnings(List<string> warnings, SolidBooleanDoubledInput? d, string label)
        {
            if (d == null || (d.Parts <= 0 && d.OpenParts <= 0 && !d.UnclearSides && d.NestedParts <= 0))
                return;

            var details = new List<string>();
            if (d.Parts > 0)
                details.Add(d.Parts.ToString(CultureInfo.InvariantCulture) + " doubled-face part(s)" + (d.ReadOneSide ? " (one side read)" : ""));
            if (d.OpenParts > 0)
                details.Add("OpenParts=" + d.OpenParts.ToString(CultureInfo.InvariantCulture));
            if (d.NestedParts > 0)
                details.Add("NestedParts=" + d.NestedParts.ToString(CultureInfo.InvariantCulture));
            if (d.UnclearSides)
                details.Add("UnclearSides=true");
            warnings.Add(label + " had doubled-face diagnostics: " + string.Join(", ", details) + ".");
        }

        private static GeometryResult<DMesh3>? ValidateRepairOptions(SolidRepairFacadeOptions opts)
        {
            if (opts.WrapRelativeAlpha.HasValue && (!MathUtil.IsFinite(opts.WrapRelativeAlpha.Value) || opts.WrapRelativeAlpha.Value <= 0))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "WrapRelativeAlpha must be finite and positive.");
            if (opts.WrapRelativeOffset.HasValue && (!MathUtil.IsFinite(opts.WrapRelativeOffset.Value) || opts.WrapRelativeOffset.Value <= 0))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "WrapRelativeOffset must be finite and positive.");
            return null;
        }

        private static GeometryResult<DMesh3>? ValidateSimplifyOptions(SolidSimplifyFacadeOptions opts)
        {
            if (opts.TargetTriangleCount.HasValue && opts.TargetTriangleCount.Value <= 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "TargetTriangleCount must be positive.");
            if (opts.TargetEdgeLength.HasValue && (!MathUtil.IsFinite(opts.TargetEdgeLength.Value) || opts.TargetEdgeLength.Value <= 0))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "TargetEdgeLength must be finite and positive.");
            if (opts.TargetTriangleCount.HasValue && opts.TargetEdgeLength.HasValue)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Specify only one of TargetTriangleCount or TargetEdgeLength.");
            if (opts.MaxDeviation.HasValue && (!MathUtil.IsFinite(opts.MaxDeviation.Value) || opts.MaxDeviation.Value < 0))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "MaxDeviation must be finite and non-negative.");
            if (opts.MaxDeviationTwoSided == true && (!opts.MaxDeviation.HasValue || opts.MaxDeviation.Value <= 0))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "MaxDeviationTwoSided requires a positive MaxDeviation.");
            if (opts.FeatureAngle.HasValue && (!MathUtil.IsFinite(opts.FeatureAngle.Value) || opts.FeatureAngle.Value < 0 || opts.FeatureAngle.Value > 180))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "FeatureAngle must be finite and in [0, 180].");
            if (!opts.TargetTriangleCount.HasValue && !opts.TargetEdgeLength.HasValue && (!opts.MaxDeviation.HasValue || opts.MaxDeviation.Value <= 0))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Specify TargetTriangleCount, TargetEdgeLength, or a positive MaxDeviation.");
            return null;
        }

        private static GeometryResult<DMesh3>? ValidateRemeshOptions(SolidRemeshFacadeOptions opts)
        {
            if (!MathUtil.IsFinite(opts.TargetEdgeLength) || opts.TargetEdgeLength <= 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "TargetEdgeLength must be finite and positive.");
            if (opts.Passes <= 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "Passes must be positive.");
            if (opts.MaxDeviation.HasValue && (!MathUtil.IsFinite(opts.MaxDeviation.Value) || opts.MaxDeviation.Value < 0))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "MaxDeviation must be finite and non-negative.");
            if (opts.MaxRerunTriangles.HasValue && opts.MaxRerunTriangles.Value < 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "MaxRerunTriangles must be non-negative.");
            if (opts.MaxRerunWork.HasValue && opts.MaxRerunWork.Value < 0)
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "MaxRerunWork must be non-negative.");
            return null;
        }

        private static GeometryResult<DMesh3>? ValidateOffsetOptions(SolidOffsetFacadeOptions opts, double distance)
        {
            if (opts.CellSize.HasValue && (!MathUtil.IsFinite(opts.CellSize.Value) || opts.CellSize.Value < 0))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "CellSize must be finite and non-negative.");
            if (opts.RelativeCellSize.HasValue && (!MathUtil.IsFinite(opts.RelativeCellSize.Value) || opts.RelativeCellSize.Value <= 0 || opts.RelativeCellSize.Value > 0.5))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "RelativeCellSize must be finite and in (0, 0.5].");
            if (opts.CellSize.HasValue && opts.CellSize.Value > 0 && distance != 0 && opts.CellSize.Value > 0.5 * Math.Abs(distance))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "CellSize must be at most half of |distance|.");
            if (opts.BandTolerance.HasValue && (!MathUtil.IsFinite(opts.BandTolerance.Value) || opts.BandTolerance.Value < 0))
                return GeometryResult<DMesh3>.Fail(GeometryStatus.InvalidInput, "BandTolerance must be finite and non-negative.");
            return null;
        }

        private static List<string> CollectBooleanWarnings(SolidBooleanReport? report, bool verifyClean)
        {
            var warnings = new List<string>();
            if (report == null)
                return warnings;

            if (report.ResultKind == SolidBooleanResultKind.SolidWithContacts)
            {
                warnings.Add(
                    "Boolean result touches itself at " +
                    report.ContactsResult.ToString(CultureInfo.InvariantCulture) +
                    " contact position(s) (duplicated vertices).");
            }
            else if (report.ResultKind == SolidBooleanResultKind.EmptyAfterRounding)
            {
                warnings.Add("Boolean result became empty after rounding or thin-solid removal.");
            }

            if (report.RepairedInputs != null && report.RepairedInputs.Count > 0)
            {
                for (int i = 0; i < report.RepairedInputs.Count; ++i)
                {
                    SolidBooleanInputRepair r = report.RepairedInputs[i];
                    if (r == null)
                        continue;
                    string method = string.IsNullOrEmpty(r.Method) ? "repair" : r.Method;
                    string detail = "Input " + r.Index.ToString(CultureInfo.InvariantCulture) + " was repaired via " + method;
                    if (r.RepairPath != MeshRobustRepair.ResultPaths.None)
                        detail += " (stage: " + r.RepairPath + ")";
                    if (r.ClosedSurface)
                        detail += " (open surface closed into a solid)";
                    if (r.OpenPartsLost > 0)
                    {
                        string lost = r.OpenPartsLost.ToString(CultureInfo.InvariantCulture) + " loose open part(s) dropped";
                        if (MathUtil.IsFinite(r.OpenPartsLostAreaShare) && r.OpenPartsLostAreaShare > 0)
                            lost += " (" + (100.0 * r.OpenPartsLostAreaShare).ToString("G3", CultureInfo.InvariantCulture) + "% area)";
                        detail += " (" + lost + ")";
                    }
                    if (r.UnclearHollowSpaces > 0)
                        detail += " (" + r.UnclearHollowSpaces.ToString(CultureInfo.InvariantCulture) + " unclear hollow space(s) filled)";
                    if (r.UnclearShellsFilled > 0)
                        detail += " (" + r.UnclearShellsFilled.ToString(CultureInfo.InvariantCulture) + " unclear nested shell(s) filled)";
                    if (r.HollowSpacesPutBack)
                        detail += " (hollow space wall(s) restored)";
                    if (r.WallsAcrossBodies > 0)
                        detail += " (" + r.WallsAcrossBodies.ToString(CultureInfo.InvariantCulture) + " wall(s) in several bodies together, of hollow spaces or of bodies inside out)";
                    if (r.WallsUnderAHole > 0)
                        detail += " (" + r.WallsUnderAHole.ToString(CultureInfo.InvariantCulture) + " wall(s) under a hole, of hollow spaces or of bodies inside out)";
                    if (r.DoubtfulHollowSpaces > 0)
                        detail += " (" + r.DoubtfulHollowSpaces.ToString(CultureInfo.InvariantCulture) + " hollow space(s) that the input does not clearly have)";
                    warnings.Add(detail + ".");
                }
            }

            if (report.TurnedInputs != null && report.TurnedInputs.Count > 0)
            {
                for (int i = 0; i < report.TurnedInputs.Count; ++i)
                {
                    SolidBooleanTurnedInput t = report.TurnedInputs[i];
                    if (t == null)
                        continue;
                    string idx = t.Index.ToString(CultureInfo.InvariantCulture);
                    if (t.Parts > 0)
                    {
                        string detail = "Input " + idx + " had " + t.Parts.ToString(CultureInfo.InvariantCulture) + " inside-out part(s) turned outward";
                        if (t.UnclearParts > 0)
                            detail += " (" + t.UnclearParts.ToString(CultureInfo.InvariantCulture) + " ambiguous part(s) kept as given)";
                        warnings.Add(detail + ".");
                    }
                    else if (t.UnclearParts > 0)
                    {
                        warnings.Add(
                            "Input " + idx + " had " + t.UnclearParts.ToString(CultureInfo.InvariantCulture) +
                            " inside-out part(s) with ambiguous orientation (kept as given).");
                    }
                    else
                    {
                        warnings.Add("Input " + idx + " had turned-input diagnostics.");
                    }
                }
            }

            if (report.LeftOutParts != null && report.LeftOutParts.Count > 0)
            {
                var leftOutByInput = new SortedDictionary<int, LeftOutCount>();
                for (int i = 0; i < report.LeftOutParts.Count; ++i)
                {
                    SolidBooleanLeftOutPart p = report.LeftOutParts[i];
                    if (p == null)
                        continue;
                    leftOutByInput.TryGetValue(p.Index, out LeftOutCount cur);
                    cur.Parts++;
                    cur.Triangles += p.Triangles;
                    leftOutByInput[p.Index] = cur;
                }
                foreach (KeyValuePair<int, LeftOutCount> kv in leftOutByInput)
                {
                    string detail = "Input " + kv.Key.ToString(CultureInfo.InvariantCulture) +
                        " had " + kv.Value.Parts.ToString(CultureInfo.InvariantCulture) + " part(s)";
                    if (kv.Value.Triangles > 0)
                        detail += " (" + kv.Value.Triangles.ToString(CultureInfo.InvariantCulture) + " triangle(s))";
                    detail += " left out of the boolean result.";
                    warnings.Add(detail);
                }
            }
            if (report.LeftOutVolumeShare > 0)
            {
                if (MathUtil.IsFinite(report.LeftOutVolumeShare))
                {
                    warnings.Add(
                        "Left-out input parts could enclose up to " +
                        (100.0 * report.LeftOutVolumeShare).ToString("G3", CultureInfo.InvariantCulture) +
                        "% of the result volume.");
                }
                else
                {
                    warnings.Add("Left-out input parts were dropped while the boolean result is empty.");
                }
            }

            if (report.RepairLostParts > 0)
                warnings.Add("Repaired boolean result lost " + report.RepairLostParts.ToString(CultureInfo.InvariantCulture) + " part(s) of the inputs.");
            if (MathUtil.IsFinite(report.RepairResultError) && report.RepairResultError > 0)
            {
                warnings.Add(
                    "Repaired boolean result differed from raw inputs on about " +
                    (100.0 * report.RepairResultError).ToString("G3", CultureInfo.InvariantCulture) +
                    "% of the solid (RepairResultError).");
            }

            if (report.InputSnappedVertices > 0)
                warnings.Add("Input grid snapping moved " + report.InputSnappedVertices.ToString(CultureInfo.InvariantCulture) + " vertex/vertices.");
            if (report.InputsUsedUnsnapped != null && report.InputsUsedUnsnapped.Count > 0)
                warnings.Add("InputGrid snapping was skipped to avoid folding; inputs were used unsnapped.");
            if (report.RoundingRemoved != null && report.RoundingRemoved.Count > 0)
                warnings.Add("Rounding removed " + report.RoundingRemoved.Count.ToString(CultureInfo.InvariantCulture) + " thin component(s).");
            if (report.DroppedInsideOutComponents != null && report.DroppedInsideOutComponents.Count > 0)
                warnings.Add("Dropped " + report.DroppedInsideOutComponents.Count.ToString(CultureInfo.InvariantCulture) + " thin inside-out component(s) before the boolean.");
            if (report.RemovedThinSolids != null && report.RemovedThinSolids.Count > 0)
                warnings.Add("Removed " + report.RemovedThinSolids.Count.ToString(CultureInfo.InvariantCulture) + " thin solid(s) from the result.");
            if (report.ThinInputs != null && report.ThinInputs.Count > 0)
            {
                var thinIndices = new SortedSet<int>();
                for (int i = 0; i < report.ThinInputs.Count; ++i)
                {
                    if (report.ThinInputs[i] != null)
                        thinIndices.Add(report.ThinInputs[i].Index);
                }
                warnings.Add(
                    "Input(s) thinner than MinThickness: " +
                    string.Join(", ", thinIndices) +
                    " (" + report.ThinInputs.Count.ToString(CultureInfo.InvariantCulture) + " input(s)).");
            }
            if (report.InputsWithWindingOutsideZeroOne != null && report.InputsWithWindingOutsideZeroOne.Count > 0)
                warnings.Add("Input(s) with winding number outside {0, 1}: " + string.Join(", ", report.InputsWithWindingOutsideZeroOne) + ".");
            if (report.InputsWithFilledHollows != null && report.InputsWithFilledHollows.Count > 0)
                warnings.Add("Input(s) with filled hollow spaces: " + string.Join(", ", report.InputsWithFilledHollows) + ".");
            if (report.InsideOutCells > 0)
                warnings.Add("Boolean inputs contained " + report.InsideOutCells.ToString(CultureInfo.InvariantCulture) + " inside-out component(s).");
            if (report.InsideOutUndecided > 0)
                warnings.Add("Boolean inputs contained " + report.InsideOutUndecided.ToString(CultureInfo.InvariantCulture) + " component(s) whose inside-out orientation could not be decided.");
            if (report.DoubledInputs != null)
            {
                for (int i = 0; i < report.DoubledInputs.Count; ++i)
                {
                    SolidBooleanDoubledInput d = report.DoubledInputs[i];
                    if (d != null)
                        AddDoubledInputWarnings(warnings, d, "Input " + d.Index.ToString(CultureInfo.InvariantCulture));
                }
            }
            if (report.SheetExtensions != null)
            {
                for (int i = 0; i < report.SheetExtensions.Count; ++i)
                {
                    SolidBooleanSheetExtension ext = report.SheetExtensions[i];
                    if (ext != null && ext.InResult)
                    {
                        warnings.Add(
                            "Sheet input " + ext.Input.ToString(CultureInfo.InvariantCulture) +
                            " was extended by " + ext.AddedTriangles.ToString(CultureInfo.InvariantCulture) +
                            " triangle(s) to reach the workpiece surface.");
                    }
                }
            }
            if (report.RepairVolumeNotConfirmed)
                warnings.Add("Repair volume was not confirmed against the raw inputs.");
            if (report.RepairResultRefused)
                warnings.Add("A repaired result was refused because it could not be confirmed against the raw inputs.");
            if (report.ThinComponentsKept > 0)
                warnings.Add("Kept " + report.ThinComponentsKept.ToString(CultureInfo.InvariantCulture) + " thin component(s) below the strict rounding bound.");
            if (report.InputDegenerateKept > 0)
                warnings.Add("Kept " + report.InputDegenerateKept.ToString(CultureInfo.InvariantCulture) + " degenerate input triangle(s) in the result.");
            if (report.InventedTriangles > 0)
            {
                warnings.Add(
                    "Verification detected " + report.InventedTriangles.ToString(CultureInfo.InvariantCulture) +
                    " triangle(s) farther than tolerance from all inputs (InventedSurfaceShare=" +
                    report.InventedSurfaceShare.ToString("G3", CultureInfo.InvariantCulture) + ").");
            }
            if (report.SelfContactMovesRevertedAsWorse)
                warnings.Add("Self-contact separation moves were reverted because they made the result worse.");
            if (report.ClosedOpeningNotConfirmed)
            {
                if (MathUtil.IsFinite(report.ClosedOpeningVolumeShare) && report.ClosedOpeningVolumeShare > 0)
                {
                    warnings.Add(
                        "Result volume depends on how an opening was closed (ClosedOpeningVolumeShare up to " +
                        (100.0 * report.ClosedOpeningVolumeShare).ToString("G3", CultureInfo.InvariantCulture) + "%).");
                }
                else
                {
                    warnings.Add("Result volume depends on how an opening was closed.");
                }
            }
            if (!verifyClean && report.ResultKind == SolidBooleanResultKind.SolidNotClean && report.NotCleanReason.Length > 0)
                warnings.Add("Boolean result is not clean: " + report.NotCleanReason + ".");

            return warnings;
        }

        internal static List<string> CollectRepairWarnings(MeshRobustRepair repair)
        {
            var warnings = new List<string>();
            if (repair.InputWrapWarning != "")
                warnings.Add("Repair: " + repair.InputWrapWarning + ".");
            if (repair.ResultLosses != MeshRobustRepair.Losses.None)
            {
                string detail = "Repair reported losses (" + repair.ResultLosses + ")";
                if (MathUtil.IsFinite(repair.LostSurfaceShare))
                    detail += ", LostSurfaceShare=" + repair.LostSurfaceShare.ToString("G6", CultureInfo.InvariantCulture);
                if (MathUtil.IsFinite(repair.LostOpenSurfaceShare))
                    detail += ", LostOpenSurfaceShare=" + repair.LostOpenSurfaceShare.ToString("G6", CultureInfo.InvariantCulture);
                warnings.Add(detail + ".");
            }

            if (repair.UsedSolidify)
                warnings.Add("Solidify fallback was used (surface was remeshed).");
            if (repair.UsedAlphaWrap)
                warnings.Add("Alpha wrap fallback was used (surface was wrapped and may fill narrow cavities).");
            if (repair.ExactKeptOnLoss)
                warnings.Add("Exact resolve result was kept despite detected surface loss (ExactKeptOnLoss).");
            if (repair.AcceptedAsGiven)
                warnings.Add("Exact resolve result matched the raw input rather than the normalized reading.");
            if (repair.ResolvedOpenInput)
                warnings.Add("Exact resolve used the nonzero rule for an open or self-crossing input.");
            if (repair.TopologyChanged)
            {
                string detail = "Exact resolve changed the mesh topology";
                if (MathUtil.IsFinite(repair.GenusBefore) && MathUtil.IsFinite(repair.GenusAfter))
                    detail += " (genus " + repair.GenusBefore.ToString("G6", CultureInfo.InvariantCulture) + " -> " + repair.GenusAfter.ToString("G6", CultureInfo.InvariantCulture) + ")";
                warnings.Add(detail + ".");
            }
            if (repair.InputReversedAsAWhole)
                warnings.Add("Input was inside-out as a whole and was reversed before repair.");
            if (repair.UnclearShellsFilled > 0)
                warnings.Add("Repair filled " + repair.UnclearShellsFilled.ToString(CultureInfo.InvariantCulture) + " nested shell(s) with ambiguous orientation.");
            if (repair.HollowSpacesPutBack)
                warnings.Add("Repair restored hollow space wall(s) that had been filled.");
            if (repair.ComponentsFlippedByNesting > 0)
                warnings.Add("Repair flipped " + repair.ComponentsFlippedByNesting.ToString(CultureInfo.InvariantCulture) + " component(s) due to nesting.");
            if (repair.LostParts.Count > 0)
                warnings.Add("Repair lost " + repair.LostParts.Count.ToString(CultureInfo.InvariantCulture) + " separable part(s).");
            if (repair.AlphaWrapCoarsening > 1)
                warnings.Add("Alpha wrap was coarsened by factor " + repair.AlphaWrapCoarsening.ToString("G6", CultureInfo.InvariantCulture) + ".");
            if (repair.WrapAlphaEscalation > 1)
                warnings.Add("Alpha wrap escalated alpha and offset by factor " + repair.WrapAlphaEscalation.ToString(CultureInfo.InvariantCulture) + ".");

            return warnings;
        }
    }
}
