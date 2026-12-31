// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Globalization;
using g3;

namespace gs
{
    /// <summary> Status returned by <see cref="TerrainBuildingPad.Compute"/>. </summary>
    [Experimental("G3EXP008")]
    public enum TerrainBuildingPadStatus
    {
        /// <summary> Pad solved cleanly with all cut/fill slopes daylighting inside valid data. </summary>
        Ok = 0,
        /// <summary> Invalid grid, polygon, slope, swell factor, or elevation tolerance. </summary>
        InvalidInput,
        /// <summary> One or more pad polygon vertices lie outside the grid bounds. </summary>
        PadOutOfBounds,
        /// <summary> One or more grid nodes of the flattened pad footprint have missing data. </summary>
        PadHitsNoData,
        /// <summary> The graded cut or fill slope reached the outer border of the grid without daylighting. </summary>
        SlopeRunsOffMap,
        /// <summary> The graded cut or fill slope encountered missing-data cells without daylighting. </summary>
        SlopeHitsNoData,
        /// <summary>
        /// Earth balance jumps across zero at a height discontinuity (e.g. a slope spilling into a valley steeper
        /// than the asked slope), so no elevation balances cut and fill. Inspect <c>JumpLow*</c> and <c>JumpHigh*</c>.
        /// </summary>
        NoBalancedElevation,
        /// <summary> Computation was cancelled via <see cref="TerrainBuildingPad.CancelF"/>. </summary>
        Cancelled,
        /// <summary> Unexpected numerical or bracketing failure. </summary>
        Failed
    }

    /// <summary>
    /// Computes a level building pad inside a simple 2D polygon on a <see cref="HeightGrid"/> with cut and fill
    /// side slopes, optionally solving by bisection for the elevation where bank cut (scaled by
    /// <see cref="SwellFactor"/>) balances placed fill.
    /// <para>
    /// Flat footprint: every corner of every <see cref="HeightGrid"/> triangle whose interior overlaps the polygon
    /// (plus edge corners where the outline touches or crosses a grid edge) is fixed at the pad elevation, so the
    /// surface is identically level over the entire polygon—including sub-cell pads and thin strips between rows.
    /// </para>
    /// <para>
    /// Slope enforcement: cut and fill propagate outward from the pad using a dimensionless Lipschitz-1 distance
    /// field (exact 2D EDT relaxed over <see cref="HeightGrid"/>'s fixed <c>(i, j)-(i+1, j+1)</c> triangulation)
    /// plus 8-connected BFS and monotone daylight repair. Pure-cut and pure-fill graded triangles—and daylight
    /// triangles on terrain no steeper than the asked slope—never exceed <see cref="CutSlope"/> or
    /// <see cref="FillSlope"/>. Mixed cut-to-fill transition triangles stay within <c>max(CutSlope, FillSlope)</c>
    /// on terrain up to that slope and stay bounded by the pre-existing terrain slope across steeper natural cliffs.
    /// Disconnected valleys or hills behind ungraded ridges are never modified.
    /// </para>
    /// <para>
    /// Balance may not exist: <c>FillVolume(h) - CutVolume(h) * SwellFactor</c> is monotonically non-decreasing in
    /// <c>h</c>, so there is at most one balanced elevation, but it can jump discontinuously across zero when a
    /// slope stops daylighting and spills into terrain steeper than itself. In that case <see cref="Compute"/>
    /// returns <c>false</c> with <see cref="TerrainBuildingPadStatus.NoBalancedElevation"/> and populates
    /// <see cref="JumpLowElevation"/> / <see cref="JumpHighElevation"/> and their cut/fill volumes.
    /// </para>
    /// <para>
    /// Safety: never silently truncates a pad. If any modified node touches the grid border
    /// (<see cref="TerrainBuildingPadStatus.SlopeRunsOffMap"/>) or is 8-adjacent to a missing-data node
    /// (<see cref="TerrainBuildingPadStatus.SlopeHitsNoData"/>), <see cref="Compute"/> returns <c>false</c>
    /// and clears primary elevation, volume, and change-window outputs.
    /// </para>
    /// <para>
    /// Volume integration uses the exact fixed <c>(i, j)-(i+1, j+1)</c> diagonal triangulation of
    /// <see cref="HeightGrid.BuildMesh"/> with cancellation-free positive/negative sub-triangle splitting,
    /// matching <see cref="TerrainVolumeDifference"/> up to floating-point rounding.
    /// <see cref="ApplyTo"/> writes only the changed nodes, leaving unrelated edits untouched.
    /// Deterministic and single-threaded; never mutates <see cref="Grid"/>.
    /// </para>
    /// </summary>
    [Experimental("G3EXP008")]
    public sealed class TerrainBuildingPad
    {
        /// <summary> Source height grid (never mutated). </summary>
        public HeightGrid Grid;

        /// <summary> Simple non-self-intersecting 2D pad footprint polygon in grid world coordinates (at least 3 finite vertices). </summary>
        public Polygon2d Polygon;

        /// <summary> Maximum allowed cut slope rising outward from the pad (default <c>1:1</c>). </summary>
        public SlopeSpec CutSlope = SlopeSpec.Ratio(1.0);

        /// <summary> Maximum allowed fill slope falling outward from the pad (default <c>1:1.5</c>). </summary>
        public SlopeSpec FillSlope = SlopeSpec.Ratio(1.5);

        /// <summary> Optional fixed pad elevation. When <c>null</c>, bisection solves for equal earth balance. </summary>
        public double? FixedElevation;

        /// <summary> Placed fill volume produced per unit of in-situ bank cut (default <c>1.0</c>, must be finite and positive). </summary>
        public double SwellFactor = 1.0;

        /// <summary> Elevation convergence tolerance for bisection (default <c>1e-6</c>, must be finite and positive). </summary>
        public double ElevationTolerance = 1e-6;

        /// <summary> Cooperative cancellation callback. </summary>
        public Func<bool> CancelF = () => false;

        /// <summary> Outcome of the most recent <see cref="Compute"/> call. </summary>
        public TerrainBuildingPadStatus Status { get; private set; } = TerrainBuildingPadStatus.InvalidInput;

        /// <summary> Diagnostic message when <see cref="Status"/> is not <see cref="TerrainBuildingPadStatus.Ok"/>. </summary>
        public string Message { get; private set; } = "";

        /// <summary> Solved or fixed pad elevation (<c>0</c> when <see cref="Status"/> is not <see cref="TerrainBuildingPadStatus.Ok"/>). </summary>
        public double PadElevation { get; private set; }

        /// <summary> In-situ bank volume removed where the graded surface lies below the original grid (<c>0</c> on failure). </summary>
        public double CutVolume { get; private set; }

        /// <summary> Placed volume added where the graded surface lies above the original grid (<c>0</c> on failure). </summary>
        public double FillVolume { get; private set; }

        /// <summary> Leftover expanded earth (<c>max(0, CutVolume * SwellFactor - FillVolume)</c>, <c>0</c> on failure). </summary>
        public double SurplusVolume { get; private set; }

        /// <summary> Missing earth needed from off-site (<c>max(0, FillVolume - CutVolume * SwellFactor)</c>, <c>0</c> on failure). </summary>
        public double DeficitVolume { get; private set; }

        /// <summary> Signed balance <c>CutVolume * SwellFactor - FillVolume</c> (positive = surplus, negative = deficit; <c>0</c> on failure). </summary>
        public double EarthBalance { get; private set; }

        /// <summary> Lower bracket elevation when <see cref="Status"/> is <see cref="TerrainBuildingPadStatus.NoBalancedElevation"/>. </summary>
        public double JumpLowElevation { get; private set; }

        /// <summary> Cut volume at <see cref="JumpLowElevation"/> when <see cref="Status"/> is <see cref="TerrainBuildingPadStatus.NoBalancedElevation"/>. </summary>
        public double JumpLowCutVolume { get; private set; }

        /// <summary> Fill volume at <see cref="JumpLowElevation"/> when <see cref="Status"/> is <see cref="TerrainBuildingPadStatus.NoBalancedElevation"/>. </summary>
        public double JumpLowFillVolume { get; private set; }

        /// <summary> Upper bracket elevation when <see cref="Status"/> is <see cref="TerrainBuildingPadStatus.NoBalancedElevation"/>. </summary>
        public double JumpHighElevation { get; private set; }

        /// <summary> Cut volume at <see cref="JumpHighElevation"/> when <see cref="Status"/> is <see cref="TerrainBuildingPadStatus.NoBalancedElevation"/>. </summary>
        public double JumpHighCutVolume { get; private set; }

        /// <summary> Fill volume at <see cref="JumpHighElevation"/> when <see cref="Status"/> is <see cref="TerrainBuildingPadStatus.NoBalancedElevation"/>. </summary>
        public double JumpHighFillVolume { get; private set; }

        /// <summary> Number of bisection iterations executed (<c>0</c> for fixed elevation or exact bracket hit). </summary>
        public int BisectionIterations { get; private set; }

        /// <summary> Number of grid nodes whose height changed. </summary>
        public int ChangedNodeCount { get; private set; }

        /// <summary> Minimum changed grid node X index (<c>-1</c> if none or failed). </summary>
        public int ChangedMinI { get; private set; } = -1;

        /// <summary> Minimum changed grid node Y index (<c>-1</c> if none or failed). </summary>
        public int ChangedMinJ { get; private set; } = -1;

        /// <summary> Maximum changed grid node X index (<c>-1</c> if none or failed). </summary>
        public int ChangedMaxI { get; private set; } = -1;

        /// <summary> Maximum changed grid node Y index (<c>-1</c> if none or failed). </summary>
        public int ChangedMaxJ { get; private set; } = -1;

        /// <summary> World-space XY bounding box of changed grid nodes (<see cref="AxisAlignedBox2d.Empty"/> if none or failed). </summary>
        public AxisAlignedBox2d ChangedBounds { get; private set; } = AxisAlignedBox2d.Empty;

        /// <summary> Compact <see cref="HeightGrid"/> over <c>[ChangedMinI..ChangedMaxI] x [ChangedMinJ..ChangedMaxJ]</c> containing the updated heights (<c>null</c> if none or failed). </summary>
        public HeightGrid ChangedWindow { get; private set; }

        int _computedNX, _computedNY;
        double _computedX0, _computedY0, _computedCellSize;
        int[] _changedIndices;
        double[] _changedHeights;

        static bool IsFinite(double v) { return !double.IsNaN(v) && !double.IsInfinity(v); }

        void ResetState()
        {
            Status = TerrainBuildingPadStatus.InvalidInput;
            Message = "";
            PadElevation = 0.0;
            CutVolume = 0.0;
            FillVolume = 0.0;
            SurplusVolume = 0.0;
            DeficitVolume = 0.0;
            EarthBalance = 0.0;
            JumpLowElevation = 0.0;
            JumpLowCutVolume = 0.0;
            JumpLowFillVolume = 0.0;
            JumpHighElevation = 0.0;
            JumpHighCutVolume = 0.0;
            JumpHighFillVolume = 0.0;
            BisectionIterations = 0;
            ChangedNodeCount = 0;
            ChangedMinI = ChangedMinJ = ChangedMaxI = ChangedMaxJ = -1;
            ChangedBounds = AxisAlignedBox2d.Empty;
            ChangedWindow = null;
            _computedNX = _computedNY = 0;
            _computedX0 = _computedY0 = _computedCellSize = 0.0;
            _changedIndices = null;
            _changedHeights = null;
        }

        bool Fail(TerrainBuildingPadStatus status, string message)
        {
            Status = status;
            Message = message;
            PadElevation = 0.0;
            CutVolume = 0.0;
            FillVolume = 0.0;
            SurplusVolume = 0.0;
            DeficitVolume = 0.0;
            EarthBalance = 0.0;
            if (status != TerrainBuildingPadStatus.NoBalancedElevation) {
                JumpLowElevation = 0.0;
                JumpLowCutVolume = 0.0;
                JumpLowFillVolume = 0.0;
                JumpHighElevation = 0.0;
                JumpHighCutVolume = 0.0;
                JumpHighFillVolume = 0.0;
            }
            ChangedNodeCount = 0;
            ChangedMinI = ChangedMinJ = ChangedMaxI = ChangedMaxJ = -1;
            ChangedBounds = AxisAlignedBox2d.Empty;
            ChangedWindow = null;
            _changedIndices = null;
            _changedHeights = null;
            return false;
        }

        /// <summary>
        /// Computes the building pad and populates all result properties. Returns <c>true</c> iff
        /// <see cref="Status"/> is <see cref="TerrainBuildingPadStatus.Ok"/>. Safe to call repeatedly.
        /// </summary>
        public bool Compute()
        {
            ResetState();

            Func<bool> cancel = CancelF ?? (() => false);
            if (cancel())
                return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");

            HeightGrid g = Grid;
            if (g == null || g.Z == null || g.NX < 2 || g.NY < 2 || g.Z.Length != (long)g.NX * g.NY)
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Grid must be non-null with at least 2 x 2 nodes and matching Z length.");
            if (!IsFinite(g.X0) || !IsFinite(g.Y0) || !IsFinite(g.CellSize) || !(g.CellSize > 0.0))
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Grid origin must be finite and CellSize must be positive and finite.");
            if (!IsFinite(g.X1) || !IsFinite(g.Y1))
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Grid world extent overflows finite double range.");

            if (!CutSlope.IsValid)
                return Fail(TerrainBuildingPadStatus.InvalidInput, "CutSlope must be valid and positive.");
            if (!FillSlope.IsValid)
                return Fail(TerrainBuildingPadStatus.InvalidInput, "FillSlope must be valid and positive.");
            double sCut = CutSlope.S;
            double sFill = FillSlope.S;
            if (!IsFinite(sCut) || !(sCut > 0.0) || !IsFinite(sFill) || !(sFill > 0.0))
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Slope ratios must be finite and positive.");

            if (!IsFinite(SwellFactor) || !(SwellFactor > 0.0))
                return Fail(TerrainBuildingPadStatus.InvalidInput, "SwellFactor must be finite and positive.");
            if (!IsFinite(ElevationTolerance) || !(ElevationTolerance > 0.0))
                return Fail(TerrainBuildingPadStatus.InvalidInput, "ElevationTolerance must be finite and positive.");
            if (FixedElevation.HasValue && !IsFinite(FixedElevation.Value))
                return Fail(TerrainBuildingPadStatus.InvalidInput, "FixedElevation must be finite when specified.");

            if (Polygon == null || Polygon.VertexCount < 3)
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Polygon must be non-null with at least 3 vertices.");

            int n = Polygon.VertexCount;
            double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
            double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
            for (int i = 0; i < n; ++i) {
                Vector2d v = Polygon[i];
                if (!IsFinite(v.x) || !IsFinite(v.y))
                    return Fail(TerrainBuildingPadStatus.InvalidInput, "Polygon vertex " + i + " is non-finite.");
                if (v.x < minX) minX = v.x;
                if (v.x > maxX) maxX = v.x;
                if (v.y < minY) minY = v.y;
                if (v.y > maxY) maxY = v.y;
            }

            if (minX < g.X0 || maxX > g.X1 || minY < g.Y0 || maxY > g.Y1)
                return Fail(TerrainBuildingPadStatus.PadOutOfBounds, "Polygon extends outside the grid bounds.");

            Vector2d polyOrigin = Polygon[0];
            var localVerts = new Vector2d[n];
            double maxLocal = 0.0;
            for (int i = 0; i < n; ++i) {
                Vector2d lv = Polygon[i] - polyOrigin;
                localVerts[i] = lv;
                double ma = Math.Max(Math.Abs(lv.x), Math.Abs(lv.y));
                if (ma > maxLocal) maxLocal = ma;
            }

            // Reject duplicate consecutive vertices and zero area using power-of-two scaling to avoid overflow/underflow.
            double invAreaScale = PowerOfTwoInvScale(maxLocal);
            double signedArea2 = 0.0;
            for (int i = 0; i < n; ++i) {
                Vector2d a = localVerts[i];
                Vector2d b = localVerts[(i + 1) % n];
                if (a.x == b.x && a.y == b.y)
                    return Fail(TerrainBuildingPadStatus.InvalidInput, "Polygon contains duplicate consecutive vertices at index " + i + ".");
                signedArea2 += (a.x * invAreaScale) * (b.y * invAreaScale) - (a.y * invAreaScale) * (b.x * invAreaScale);
            }
            if (signedArea2 == 0.0 || !IsFinite(signedArea2))
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Polygon must have positive finite area.");

            // Exact self-intersection check with AABB rejection and cooperative cancellation.
            if (HasSelfIntersectionExact(localVerts, cancel, out bool siCancelled)) {
                if (siCancelled)
                    return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Polygon is self-intersecting.");
            }

            int nx = g.NX, ny = g.NY;
            double x0 = g.X0, y0 = g.Y0, cell = g.CellSize;
            int[] padNodes = CollectPadNodes(g, polyOrigin, localVerts, minX, maxX, minY, maxY,
                cancel, out int padMinI, out int padMinJ, out int padMaxI, out int padMaxJ,
                out bool collectCancelled);
            if (collectCancelled)
                return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
            if (padNodes == null || padNodes.Length == 0)
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Polygon covers no grid nodes.");

            double minZPad = double.PositiveInfinity, maxZPad = double.NegativeInfinity;
            for (int k = 0; k < padNodes.Length; ++k) {
                int idx = padNodes[k];
                double z = g.Z[idx];
                if (!HeightGrid.IsData(z)) {
                    int pi = idx % nx;
                    int pj = idx / nx;
                    return Fail(TerrainBuildingPadStatus.PadHitsNoData,
                        string.Format(CultureInfo.InvariantCulture, "Pad node ({0},{1}) has missing data.", pi, pj));
                }
                if (z < minZPad) minZPad = z;
                if (z > maxZPad) maxZPad = z;
            }

            var ctx = new EvalContext(g, padNodes, padMinI, padMinJ, padMaxI, padMaxJ, sCut, sFill, cancel);

            EvalResult finalEval;
            if (FixedElevation.HasValue) {
                finalEval = ctx.Evaluate(FixedElevation.Value, captureMod: true);
                if (finalEval.Cancelled)
                    return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                BisectionIterations = 0;
            } else {
                double lo = minZPad;
                double hi = maxZPad;
                EvalResult evalLo = ctx.Evaluate(lo, captureMod: false);
                if (evalLo.Cancelled)
                    return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                EvalResult evalHi = (hi == lo) ? evalLo : ctx.Evaluate(hi, captureMod: false);
                if (evalHi.Cancelled)
                    return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");

                double fLo = BalanceFunc(evalLo, SwellFactor);
                double fHi = BalanceFunc(evalHi, SwellFactor);

                // Fallback bracket to full grid finite range for mesas / trenches.
                if (fLo > 0.0 || fHi < 0.0) {
                    double minZGrid = double.PositiveInfinity, maxZGrid = double.NegativeInfinity;
                    double[] zArr = g.Z;
                    for (int k = 0; k < zArr.Length; ++k) {
                        double zv = zArr[k];
                        if (HeightGrid.IsData(zv)) {
                            if (zv < minZGrid) minZGrid = zv;
                            if (zv > maxZGrid) maxZGrid = zv;
                        }
                    }
                    if (fLo > 0.0) {
                        lo = minZGrid;
                        evalLo = ctx.Evaluate(lo, captureMod: false);
                        if (evalLo.Cancelled)
                            return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                        fLo = BalanceFunc(evalLo, SwellFactor);
                    }
                    if (fHi < 0.0) {
                        hi = maxZGrid;
                        evalHi = ctx.Evaluate(hi, captureMod: false);
                        if (evalHi.Cancelled)
                            return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                        fHi = BalanceFunc(evalHi, SwellFactor);
                    }
                }

                if (!IsFinite(fLo) || !IsFinite(fHi) || fLo > 0.0 || fHi < 0.0)
                    return Fail(TerrainBuildingPadStatus.Failed, "Could not bracket balanced pad elevation.");

                if (fLo == 0.0) {
                    finalEval = ctx.Evaluate(lo, captureMod: true);
                    if (finalEval.Cancelled)
                        return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                    BisectionIterations = 0;
                } else if (fHi == 0.0) {
                    finalEval = ctx.Evaluate(hi, captureMod: true);
                    if (finalEval.Cancelled)
                        return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                    BisectionIterations = 0;
                } else {
                    EvalResult evalMid = evalLo;
                    double fMid = fLo;
                    bool haveMid = false;
                    bool exactHit = false;
                    bool converged = false;
                    int iters = 0;
                    const int maxIterations = 80;
                    while (iters < maxIterations) {
                        double bracketScale = Math.Max(Math.Abs(lo), Math.Abs(hi));
                        double tol = Math.Max(ElevationTolerance, 1e-12 * bracketScale);
                        if (0.5 * hi - 0.5 * lo <= 0.5 * tol) {
                            converged = true;
                            break;
                        }
                        if (cancel())
                            return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                        double mid = 0.5 * lo + 0.5 * hi;
                        if (mid == lo || mid == hi) {
                            converged = true;
                            break;
                        }
                        evalMid = ctx.Evaluate(mid, captureMod: false);
                        if (evalMid.Cancelled)
                            return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                        fMid = BalanceFunc(evalMid, SwellFactor);
                        haveMid = true;
                        iters++;
                        if (!IsFinite(fMid))
                            return Fail(TerrainBuildingPadStatus.Failed, "Non-finite volume balance during bisection.");
                        if (fMid == 0.0) {
                            exactHit = true;
                            converged = true;
                            break;
                        }
                        if (fMid < 0.0) {
                            lo = mid;
                            evalLo = evalMid;
                            fLo = fMid;
                        } else {
                            hi = mid;
                            evalHi = evalMid;
                            fHi = fMid;
                        }
                    }

                    if (!converged)
                        return Fail(TerrainBuildingPadStatus.Failed,
                            string.Format(CultureInfo.InvariantCulture, "Bisection did not converge within {0} iterations.", maxIterations));

                    BisectionIterations = iters;

                    if (exactHit) {
                        finalEval = ctx.Evaluate(evalMid.Elevation, captureMod: true);
                        if (finalEval.Cancelled)
                            return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                    } else {
                        // Detect discontinuous jumps across zero where f(h) changes sign faster than the continuous
                        // derivative bound (unionArea * (1 + SwellFactor) * deltaH) can explain.
                        double deltaH = hi - lo;
                        double bracketScale = Math.Max(Math.Abs(lo), Math.Abs(hi));
                        double tol = Math.Max(ElevationTolerance, 1e-12 * bracketScale);
                        double unionCells = (double)evalLo.TouchedCellCount + (double)evalHi.TouchedCellCount;
                        double cellArea = cell * cell;
                        double unionArea = unionCells * cellArea;
                        double volScale = Math.Max(
                            Math.Max(evalLo.CutVolume * SwellFactor, evalLo.FillVolume),
                            Math.Max(evalHi.CutVolume * SwellFactor, evalHi.FillVolume));
                        double continuousBound = 1.5 * unionArea * (1.0 + SwellFactor) * Math.Max(deltaH, tol)
                            + 1e-9 * volScale;
                        if (fHi - fLo > continuousBound) {
                            JumpLowElevation = evalLo.Elevation;
                            JumpLowCutVolume = evalLo.CutVolume;
                            JumpLowFillVolume = evalLo.FillVolume;
                            JumpHighElevation = evalHi.Elevation;
                            JumpHighCutVolume = evalHi.CutVolume;
                            JumpHighFillVolume = evalHi.FillVolume;
                            string extra = "";
                            if (evalLo.RunsOffMap || evalHi.RunsOffMap)
                                extra = " (one or both bracket sides reached the grid border)";
                            else if (evalLo.HitsNoData || evalHi.HitsNoData)
                                extra = " (one or both bracket sides hit missing data)";
                            return Fail(TerrainBuildingPadStatus.NoBalancedElevation,
                                string.Format(CultureInfo.InvariantCulture,
                                    "No balanced elevation exists: earth balance jumped from {0:G6} (cut {1:G6}, fill {2:G6}) at h={3:G10} to {4:G6} (cut {5:G6}, fill {6:G6}) at h={7:G10}{8}.",
                                    fLo, evalLo.CutVolume, evalLo.FillVolume, evalLo.Elevation,
                                    fHi, evalHi.CutVolume, evalHi.FillVolume, evalHi.Elevation, extra));
                        }

                        // Choose the evaluated endpoint with smallest residual deterministically (mid, lo, hi).
                        double bestElev = haveMid ? evalMid.Elevation : evalLo.Elevation;
                        double bestAbs = haveMid ? Math.Abs(fMid) : Math.Abs(fLo);
                        if (Math.Abs(fLo) < bestAbs) {
                            bestElev = evalLo.Elevation;
                            bestAbs = Math.Abs(fLo);
                        }
                        if (Math.Abs(fHi) < bestAbs) {
                            bestElev = evalHi.Elevation;
                        }
                        finalEval = ctx.Evaluate(bestElev, captureMod: true);
                        if (finalEval.Cancelled)
                            return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                    }
                }
            }

            double scaledCut = finalEval.CutVolume * SwellFactor;
            double balance = scaledCut - finalEval.FillVolume;
            if (!IsFinite(finalEval.CutVolume) || !IsFinite(finalEval.FillVolume) || !IsFinite(scaledCut) || !IsFinite(balance))
                return Fail(TerrainBuildingPadStatus.Failed, "Computed cut/fill volume or balance overflowed finite double range.");

            if (finalEval.RunsOffMap)
                return Fail(TerrainBuildingPadStatus.SlopeRunsOffMap,
                    string.Format(CultureInfo.InvariantCulture,
                        "Graded slope reached the grid border at node ({0},{1}).", finalEval.BorderI, finalEval.BorderJ));
            if (finalEval.HitsNoData)
                return Fail(TerrainBuildingPadStatus.SlopeHitsNoData,
                    string.Format(CultureInfo.InvariantCulture,
                        "Graded slope encountered missing data adjacent to node ({0},{1}).", finalEval.NoDataI, finalEval.NoDataJ));

            PadElevation = finalEval.Elevation;
            CutVolume = finalEval.CutVolume;
            FillVolume = finalEval.FillVolume;
            EarthBalance = balance;
            SurplusVolume = balance > 0.0 ? balance : 0.0;
            DeficitVolume = balance < 0.0 ? -balance : 0.0;

            _computedNX = nx;
            _computedNY = ny;
            _computedX0 = x0;
            _computedY0 = y0;
            _computedCellSize = cell;

            int changedCount = finalEval.ChangedIndices != null ? finalEval.ChangedIndices.Length : 0;
            ChangedNodeCount = changedCount;

            if (changedCount > 0) {
                _changedIndices = finalEval.ChangedIndices;
                _changedHeights = finalEval.ChangedHeights;
                ChangedMinI = finalEval.MinI;
                ChangedMinJ = finalEval.MinJ;
                ChangedMaxI = finalEval.MaxI;
                ChangedMaxJ = finalEval.MaxJ;
                ChangedBounds = new AxisAlignedBox2d(
                    g.X(ChangedMinI), g.Y(ChangedMinJ),
                    g.X(ChangedMaxI), g.Y(ChangedMaxJ));

                int wnx = ChangedMaxI - ChangedMinI + 1;
                int wny = ChangedMaxJ - ChangedMinJ + 1;
                var winZ = new double[wnx * wny];
                for (int wj = 0; wj < wny; ++wj) {
                    int gj = ChangedMinJ + wj;
                    Array.Copy(g.Z, ChangedMinI + nx * gj, winZ, wnx * wj, wnx);
                }
                for (int k = 0; k < changedCount; ++k) {
                    int idx = _changedIndices[k];
                    int gi = idx % nx;
                    int gj = idx / nx;
                    winZ[(gi - ChangedMinI) + wnx * (gj - ChangedMinJ)] = _changedHeights[k];
                }
                ChangedWindow = new HeightGrid(winZ, wnx, wny, g.X(ChangedMinI), g.Y(ChangedMinJ), cell);
            }

            Status = TerrainBuildingPadStatus.Ok;
            return true;
        }

        /// <summary>
        /// Writes only the nodes modified by the pad into <paramref name="target"/> in place, leaving all other
        /// nodes (including unrelated edits inside <see cref="ChangedWindow"/>) untouched.
        /// Validates that <paramref name="target"/> matches the dimensions, origin, and cell size snapshotted by
        /// <see cref="Compute"/>. Safe no-op when <see cref="ChangedNodeCount"/> is <c>0</c>.
        /// </summary>
        /// <exception cref="InvalidOperationException"> Called when <see cref="Status"/> is not <see cref="TerrainBuildingPadStatus.Ok"/>. </exception>
        /// <exception cref="ArgumentNullException"> <paramref name="target"/> is <c>null</c>. </exception>
        /// <exception cref="ArgumentException"> <paramref name="target"/> dimensions, origin, or cell size do not match the computed snapshot. </exception>
        public void ApplyTo(HeightGrid target)
        {
            if (Status != TerrainBuildingPadStatus.Ok)
                throw new InvalidOperationException("TerrainBuildingPad must succeed (Status == Ok) before ApplyTo.");
            if (target == null)
                throw new ArgumentNullException(nameof(target));
            ValidateMatchingGrid(target, nameof(target));
            if (ChangedNodeCount == 0 || _changedIndices == null)
                return;

            double[] z = target.Z;
            int[] idxs = _changedIndices;
            double[] vals = _changedHeights;
            for (int k = 0; k < idxs.Length; ++k)
                z[idxs[k]] = vals[k];
        }

        /// <summary>
        /// Returns a new <see cref="HeightGrid"/> cloned from <paramref name="source"/> (defaults to <see cref="Grid"/>)
        /// with only the changed pad nodes written. <paramref name="source"/> must match the grid dimensions, origin,
        /// and cell size snapshotted by <see cref="Compute"/> and is never mutated.
        /// </summary>
        /// <exception cref="InvalidOperationException"> Called when <see cref="Status"/> is not <see cref="TerrainBuildingPadStatus.Ok"/>. </exception>
        /// <exception cref="ArgumentNullException"> Both <paramref name="source"/> and <see cref="Grid"/> are <c>null</c>. </exception>
        /// <exception cref="ArgumentException"> The source grid dimensions, origin, or cell size do not match the computed snapshot. </exception>
        public HeightGrid BuildModifiedGrid(HeightGrid source = null)
        {
            if (Status != TerrainBuildingPadStatus.Ok)
                throw new InvalidOperationException("TerrainBuildingPad must succeed (Status == Ok) before BuildModifiedGrid.");
            HeightGrid src = source ?? Grid;
            if (src == null)
                throw new ArgumentNullException(nameof(source));
            ValidateMatchingGrid(src, nameof(source));
            var copy = new HeightGrid((double[])src.Z.Clone(), src.NX, src.NY, src.X0, src.Y0, src.CellSize);
            ApplyTo(copy);
            return copy;
        }

        void ValidateMatchingGrid(HeightGrid target, string paramName)
        {
            if (target.Z == null || target.NX != _computedNX || target.NY != _computedNY
                || target.Z.Length != (long)_computedNX * _computedNY
                || target.X0 != _computedX0 || target.Y0 != _computedY0 || target.CellSize != _computedCellSize)
                throw new ArgumentException("Target HeightGrid must match the dimensions, origin, and cell size used by Compute().", paramName);
        }

        static double BalanceFunc(EvalResult eval, double swellFactor)
        {
            return eval.FillVolume - eval.CutVolume * swellFactor;
        }

        struct ScanCrossing : IComparable<ScanCrossing>
        {
            public int LeftNode;
            public int Dir;
            public int CompareTo(ScanCrossing other)
            {
                return LeftNode.CompareTo(other.LeftNode);
            }
        }

        // Fast 3-pass collection of every grid node needed to keep the closed polygon identically flat at h:
        //   Pass A: scanline winding fill (with ExactPredicates.Orient2d at crossing columns, polling cancel per row).
        //   Pass B: polygon vertices strictly inside a triangle (all 3 corners) or open grid edge (both endpoints).
        //   Pass C: polygon edges walked tightly across cells: proper edge/triangle crossings mark the triangle,
        //           collinear edge overlaps mark the edge endpoints, and nodes within boundaryTol are marked.
        static int[] CollectPadNodes(
            HeightGrid g, Vector2d polyOrigin, Vector2d[] verts,
            double minX, double maxX, double minY, double maxY,
            Func<bool> cancel,
            out int padMinI, out int padMinJ, out int padMaxI, out int padMaxJ,
            out bool cancelled)
        {
            cancelled = false;
            int locMinI = int.MaxValue, locMinJ = int.MaxValue;
            int locMaxI = int.MinValue, locMaxJ = int.MinValue;
            padMinI = locMinI; padMinJ = locMinJ;
            padMaxI = locMaxI; padMaxJ = locMaxJ;

            int nx = g.NX, ny = g.NY;
            double x0 = g.X0, y0 = g.Y0, cell = g.CellSize;
            int nVerts = verts.Length;

            double fi0 = Math.Floor((minX - x0) / cell) - 1.0;
            double fi1 = Math.Ceiling((maxX - x0) / cell) + 1.0;
            double fj0 = Math.Floor((minY - y0) / cell) - 1.0;
            double fj1 = Math.Ceiling((maxY - y0) / cell) + 1.0;
            int bi0 = fi0 <= 0.0 ? 0 : (fi0 >= nx - 1 ? nx - 1 : (int)fi0);
            int bi1 = fi1 <= 0.0 ? 0 : (fi1 >= nx - 1 ? nx - 1 : (int)fi1);
            int bj0 = fj0 <= 0.0 ? 0 : (fj0 >= ny - 1 ? ny - 1 : (int)fj0);
            int bj1 = fj1 <= 0.0 ? 0 : (fj1 >= ny - 1 ? ny - 1 : (int)fj1);

            int bw = bi1 - bi0 + 1;
            int bh = bj1 - bj0 + 1;
            var marks = new byte[(long)bw * bh];
            var marked = new List<int>(Math.Max(16, Math.Min(bw * bh, 1024)));

            void Mark(int gi, int gj)
            {
                if (gi < bi0 || gi > bi1 || gj < bj0 || gj > bj1) return;
                long li = (long)(gi - bi0) + (long)bw * (gj - bj0);
                if (marks[li] != 0) return;
                marks[li] = 1;
                marked.Add(gi + nx * gj);
                if (gi < locMinI) locMinI = gi;
                if (gi > locMaxI) locMaxI = gi;
                if (gj < locMinJ) locMinJ = gj;
                if (gj > locMaxJ) locMaxJ = gj;
            }

            // Pass A: exact scanline winding number fill over rows [bj0..bj1].
            var crossings = new List<ScanCrossing>(64);
            var edgeMinY = new double[nVerts];
            var edgeMaxY = new double[nVerts];
            for (int e = 0; e < nVerts; ++e) {
                double ay = verts[e].y;
                double by = verts[(e + 1) % nVerts].y;
                edgeMinY[e] = ay < by ? ay : by;
                edgeMaxY[e] = ay > by ? ay : by;
            }

            for (int gj = bj0; gj <= bj1; ++gj) {
                if (cancel()) { cancelled = true; return null; }
                double ly = (y0 + gj * cell) - polyOrigin.y;
                crossings.Clear();

                for (int e = 0; e < nVerts; ++e) {
                    if (ly < edgeMinY[e] || ly > edgeMaxY[e]) continue;
                    Vector2d a = verts[e];
                    Vector2d b = verts[(e + 1) % nVerts];
                    int dir;
                    if (a.y <= ly) {
                        if (!(b.y > ly)) continue;
                        dir = 1;
                    } else {
                        if (!(b.y <= ly)) continue;
                        dir = -1;
                    }

                    // Estimate crossing x in global grid index space, then refine to exact last node strictly left of edge.
                    double t = (ly - a.y) / (b.y - a.y);
                    double cx = a.x + t * (b.x - a.x);
                    double fx = (cx + polyOrigin.x - x0) / cell;
                    int est = fx <= bi0 - 1.0 ? bi0 - 1 : (fx >= bi1 + 1.0 ? bi1 + 1 : (int)Math.Floor(fx));

                    // For upward edge (dir=+1), Orient2d(a, b, p) > 0 means p is strictly LEFT of edge (smaller x).
                    // For downward edge (dir=-1), Orient2d(a, b, p) < 0 means p is strictly LEFT of edge (smaller x).
                    while (est >= bi0) {
                        var pt = new Vector2d((x0 + est * cell) - polyOrigin.x, ly);
                        int o = ExactPredicates.Orient2d(a, b, pt);
                        bool strictlyLeft = dir > 0 ? (o > 0) : (o < 0);
                        if (strictlyLeft) break;
                        est--;
                    }
                    while (est < bi1) {
                        var ptNext = new Vector2d((x0 + (est + 1) * cell) - polyOrigin.x, ly);
                        int oNext = ExactPredicates.Orient2d(a, b, ptNext);
                        bool strictlyLeftNext = dir > 0 ? (oNext > 0) : (oNext < 0);
                        if (!strictlyLeftNext) break;
                        est++;
                    }
                    crossings.Add(new ScanCrossing { LeftNode = est, Dir = dir });
                }

                if (crossings.Count == 0) continue;
                crossings.Sort();
                int wn = 0;
                int idxC = 0;
                while (idxC < crossings.Count) {
                    int xKey = crossings[idxC].LeftNode;
                    while (idxC < crossings.Count && crossings[idxC].LeftNode == xKey) {
                        wn += crossings[idxC].Dir;
                        idxC++;
                    }
                    if (wn != 0 && idxC < crossings.Count) {
                        int iStart = Math.Max(bi0, xKey + 1);
                        int iEnd = Math.Min(bi1, crossings[idxC].LeftNode);
                        for (int gi = iStart; gi <= iEnd; ++gi)
                            Mark(gi, gj);
                    }
                }
            }

            // Pass B: polygon vertices strictly inside triangles (mark 3 corners) or open edges (mark 2 endpoints).
            double boundaryTol = 1e-12 * cell;
            for (int k = 0; k < nVerts; ++k) {
                if ((k & 255) == 0 && cancel()) { cancelled = true; return null; }
                Vector2d v = verts[k];
                double wx = v.x + polyOrigin.x;
                double wy = v.y + polyOrigin.y;
                int ci = ClampCellIndex(Math.Floor((wx - x0) / cell), nx - 2);
                int cj = ClampCellIndex(Math.Floor((wy - y0) / cell), ny - 2);

                int c0 = Math.Max(0, ci - 1), c1 = Math.Min(nx - 2, ci + 1);
                int r0 = Math.Max(0, cj - 1), r1 = Math.Min(ny - 2, cj + 1);
                for (int r = r0; r <= r1; ++r) {
                    for (int c = c0; c <= c1; ++c) {
                        Vector2d p00 = GridLocal(x0, y0, cell, polyOrigin, c, r);
                        Vector2d p10 = GridLocal(x0, y0, cell, polyOrigin, c + 1, r);
                        Vector2d p11 = GridLocal(x0, y0, cell, polyOrigin, c + 1, r + 1);
                        Vector2d p01 = GridLocal(x0, y0, cell, polyOrigin, c, r + 1);

                        if (PointDistTo(v, p00) <= boundaryTol) Mark(c, r);
                        if (PointDistTo(v, p10) <= boundaryTol) Mark(c + 1, r);
                        if (PointDistTo(v, p11) <= boundaryTol) Mark(c + 1, r + 1);
                        if (PointDistTo(v, p01) <= boundaryTol) Mark(c, r + 1);

                        MarkPointInTriangle(v, p00, c, r, p10, c + 1, r, p11, c + 1, r + 1, Mark);
                        MarkPointInTriangle(v, p00, c, r, p11, c + 1, r + 1, p01, c, r + 1, Mark);
                    }
                }
            }

            // Pass C: polygon edges walked tightly across cells (supercover) to mark crossed triangles, overlapped
            // edges, and nodes within boundaryTol of an edge.
            for (int e = 0; e < nVerts; ++e) {
                if ((e & 255) == 0 && cancel()) { cancelled = true; return null; }
                Vector2d a = verts[e];
                Vector2d b = verts[(e + 1) % nVerts];
                double fax = (a.x + polyOrigin.x - x0) / cell;
                double fay = (a.y + polyOrigin.y - y0) / cell;
                double fbx = (b.x + polyOrigin.x - x0) / cell;
                double fby = (b.y + polyOrigin.y - y0) / cell;

                int cMin = ClampCellIndex(Math.Floor(Math.Min(fax, fbx)) - 1.0, nx - 2);
                int cMax = ClampCellIndex(Math.Floor(Math.Max(fax, fbx)) + 1.0, nx - 2);
                int rMin = ClampCellIndex(Math.Floor(Math.Min(fay, fby)) - 1.0, ny - 2);
                int rMax = ClampCellIndex(Math.Floor(Math.Max(fay, fby)) + 1.0, ny - 2);

                if (cMax - cMin <= 3 || rMax - rMin <= 3) {
                    for (int cj = rMin; cj <= rMax; ++cj)
                        for (int ci = cMin; ci <= cMax; ++ci)
                            MarkEdgeInCell(a, b, x0, y0, cell, polyOrigin, ci, cj, boundaryTol, Mark);
                } else {
                    // Walk major axis with a +/-1 cell band so floating-point drift cannot miss a grazed cell.
                    double adx = Math.Abs(fbx - fax);
                    double ady = Math.Abs(fby - fay);
                    if (adx >= ady) {
                        for (int ci = cMin; ci <= cMax; ++ci) {
                            double fx0 = ci - 1.0;
                            double fx1 = ci + 2.0;
                            double t0 = (fx0 - fax) / (fbx - fax);
                            double t1 = (fx1 - fax) / (fbx - fax);
                            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
                            if (t0 < 0.0) t0 = 0.0;
                            if (t1 > 1.0) t1 = 1.0;
                            double ya = fay + t0 * (fby - fay);
                            double yb = fay + t1 * (fby - fay);
                            int jr0 = ClampCellIndex(Math.Floor(Math.Min(ya, yb)) - 1.0, ny - 2);
                            int jr1 = ClampCellIndex(Math.Floor(Math.Max(ya, yb)) + 1.0, ny - 2);
                            for (int cj = jr0; cj <= jr1; ++cj)
                                MarkEdgeInCell(a, b, x0, y0, cell, polyOrigin, ci, cj, boundaryTol, Mark);
                        }
                    } else {
                        for (int cj = rMin; cj <= rMax; ++cj) {
                            double fy0 = cj - 1.0;
                            double fy1 = cj + 2.0;
                            double t0 = (fy0 - fay) / (fby - fay);
                            double t1 = (fy1 - fay) / (fby - fay);
                            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
                            if (t0 < 0.0) t0 = 0.0;
                            if (t1 > 1.0) t1 = 1.0;
                            double xa = fax + t0 * (fbx - fax);
                            double xb = fax + t1 * (fbx - fax);
                            int ic0 = ClampCellIndex(Math.Floor(Math.Min(xa, xb)) - 1.0, nx - 2);
                            int ic1 = ClampCellIndex(Math.Floor(Math.Max(xa, xb)) + 1.0, nx - 2);
                            for (int ci = ic0; ci <= ic1; ++ci)
                                MarkEdgeInCell(a, b, x0, y0, cell, polyOrigin, ci, cj, boundaryTol, Mark);
                        }
                    }
                }
            }

            if (marked.Count == 0)
                return null;
            padMinI = locMinI; padMinJ = locMinJ;
            padMaxI = locMaxI; padMaxJ = locMaxJ;
            int[] result = marked.ToArray();
            Array.Sort(result);
            return result;
        }

        static int ClampCellIndex(double val, int maxCell)
        {
            if (val <= 0.0) return 0;
            if (val >= maxCell) return maxCell;
            return (int)val;
        }

        static Vector2d GridLocal(double x0, double y0, double cell, Vector2d polyOrigin, int gi, int gj)
        {
            return new Vector2d((x0 + gi * cell) - polyOrigin.x, (y0 + gj * cell) - polyOrigin.y);
        }

        static double PointDistTo(Vector2d a, Vector2d b)
        {
            double dx = a.x - b.x;
            double dy = a.y - b.y;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        static double PointToSegmentDist(Vector2d p, Vector2d a, Vector2d b)
        {
            double abx = b.x - a.x;
            double aby = b.y - a.y;
            double apx = p.x - a.x;
            double apy = p.y - a.y;
            double maxComp = Math.Max(Math.Max(Math.Abs(abx), Math.Abs(aby)), Math.Max(Math.Abs(apx), Math.Abs(apy)));
            if (maxComp == 0.0)
                return 0.0;
            double inv = PowerOfTwoInvScale(maxComp);
            double sabx = abx * inv, saby = aby * inv;
            double sapx = apx * inv, sapy = apy * inv;
            double lenSq = sabx * sabx + saby * saby;
            double t = lenSq > 0.0 ? (sapx * sabx + sapy * saby) / lenSq : 0.0;
            if (t < 0.0) t = 0.0;
            else if (t > 1.0) t = 1.0;
            double dx = sapx - t * sabx;
            double dy = sapy - t * saby;
            return Math.Sqrt(dx * dx + dy * dy) / inv;
        }

        static void MarkPointInTriangle(
            Vector2d v,
            Vector2d pA, int ai, int aj,
            Vector2d pB, int bi, int bj,
            Vector2d pC, int ci, int cj,
            Action<int, int> mark)
        {
            int o1 = ExactPredicates.Orient2d(pA, pB, v);
            int o2 = ExactPredicates.Orient2d(pB, pC, v);
            int o3 = ExactPredicates.Orient2d(pC, pA, v);
            if (o1 > 0 && o2 > 0 && o3 > 0) {
                mark(ai, aj); mark(bi, bj); mark(ci, cj);
                return;
            }
            if (o1 == 0 && o2 > 0 && o3 > 0) { mark(ai, aj); mark(bi, bj); }
            else if (o2 == 0 && o1 > 0 && o3 > 0) { mark(bi, bj); mark(ci, cj); }
            else if (o3 == 0 && o1 > 0 && o2 > 0) { mark(ci, cj); mark(ai, aj); }
        }

        static void MarkEdgeInCell(
            Vector2d a, Vector2d b,
            double x0, double y0, double cell, Vector2d polyOrigin,
            int ci, int cj, double boundaryTol,
            Action<int, int> mark)
        {
            Vector2d p00 = GridLocal(x0, y0, cell, polyOrigin, ci, cj);
            Vector2d p10 = GridLocal(x0, y0, cell, polyOrigin, ci + 1, cj);
            Vector2d p11 = GridLocal(x0, y0, cell, polyOrigin, ci + 1, cj + 1);
            Vector2d p01 = GridLocal(x0, y0, cell, polyOrigin, ci, cj + 1);

            if (PointToSegmentDist(p00, a, b) <= boundaryTol) mark(ci, cj);
            if (PointToSegmentDist(p10, a, b) <= boundaryTol) mark(ci + 1, cj);
            if (PointToSegmentDist(p11, a, b) <= boundaryTol) mark(ci + 1, cj + 1);
            if (PointToSegmentDist(p01, a, b) <= boundaryTol) mark(ci, cj + 1);

            MarkEdgeAgainstTriangle(a, b, p00, ci, cj, p10, ci + 1, cj, p11, ci + 1, cj + 1, mark);
            MarkEdgeAgainstTriangle(a, b, p00, ci, cj, p11, ci + 1, cj + 1, p01, ci, cj + 1, mark);
        }

        static void MarkEdgeAgainstTriangle(
            Vector2d a, Vector2d b,
            Vector2d pA, int ai, int aj,
            Vector2d pB, int bi, int bj,
            Vector2d pC, int ci, int cj,
            Action<int, int> mark)
        {
            // Fast AABB reject.
            double eMinX = a.x < b.x ? a.x : b.x, eMaxX = a.x > b.x ? a.x : b.x;
            double eMinY = a.y < b.y ? a.y : b.y, eMaxY = a.y > b.y ? a.y : b.y;
            double tMinX = Math.Min(pA.x, Math.Min(pB.x, pC.x)), tMaxX = Math.Max(pA.x, Math.Max(pB.x, pC.x));
            double tMinY = Math.Min(pA.y, Math.Min(pB.y, pC.y)), tMaxY = Math.Max(pA.y, Math.Max(pB.y, pC.y));
            if (eMaxX < tMinX || eMinX > tMaxX || eMaxY < tMinY || eMinY > tMaxY)
                return;

            // If segment enters the open interior of T (proper edge crossing, endpoint strictly inside, or crossing
            // straight from one open edge to another), mark all 3 corners of T.
            bool abProper = ProperIntersect(a, b, pA, pB);
            bool bcProper = ProperIntersect(a, b, pB, pC);
            bool caProper = ProperIntersect(a, b, pC, pA);
            if (abProper || bcProper || caProper) {
                mark(ai, aj); mark(bi, bj); mark(ci, cj);
                return;
            }

            // Check if segment crosses between two distinct open edges (no endpoint strictly inside, e.g. passing from
            // vertex to opposite open edge): check midpoint of clipped overlap or vertex-on-edge + opposite crossing.
            if (SegmentCrossesTriangleInteriorFromVertices(a, b, pA, pB, pC)) {
                mark(ai, aj); mark(bi, bj); mark(ci, cj);
                return;
            }

            // Collinear positive-length overlap on a single edge marks only that edge's 2 endpoints.
            if (CollinearPositiveOverlap(a, b, pA, pB)) { mark(ai, aj); mark(bi, bj); }
            if (CollinearPositiveOverlap(a, b, pB, pC)) { mark(bi, bj); mark(ci, cj); }
            if (CollinearPositiveOverlap(a, b, pC, pA)) { mark(ci, cj); mark(ai, aj); }
        }

        static bool ProperIntersect(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = ExactPredicates.Orient2d(a, b, c);
            int o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a);
            int o4 = ExactPredicates.Orient2d(c, d, b);
            return ((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0));
        }

        static bool CollinearPositiveOverlap(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            if (ExactPredicates.Orient2d(a, b, c) != 0 || ExactPredicates.Orient2d(a, b, d) != 0)
                return false;
            if (Math.Abs(b.x - a.x) >= Math.Abs(b.y - a.y)) {
                double lo1 = Math.Min(a.x, b.x), hi1 = Math.Max(a.x, b.x);
                double lo2 = Math.Min(c.x, d.x), hi2 = Math.Max(c.x, d.x);
                return Math.Min(hi1, hi2) > Math.Max(lo1, lo2);
            } else {
                double lo1 = Math.Min(a.y, b.y), hi1 = Math.Max(a.y, b.y);
                double lo2 = Math.Min(c.y, d.y), hi2 = Math.Max(c.y, d.y);
                return Math.Min(hi1, hi2) > Math.Max(lo1, lo2);
            }
        }

        static bool SegmentCrossesTriangleInteriorFromVertices(Vector2d a, Vector2d b, Vector2d pA, Vector2d pB, Vector2d pC)
        {
            if (PointStrictlyInTriangle(a, pA, pB, pC) || PointStrictlyInTriangle(b, pA, pB, pC))
                return true;

            bool aOnEdge = PointOnTriangleBoundaryNotCorner(a, pA, pB, pC, out int edgeA);
            bool bOnEdge = PointOnTriangleBoundaryNotCorner(b, pA, pB, pC, out int edgeB);
            if (aOnEdge && bOnEdge && edgeA != edgeB)
                return true;

            // Check whether segment ab passes strictly through the interior of triangle (pA, pB, pC) when one or both
            // intersections lie on triangle vertices/edges (e.g. vertex to opposite open edge).
            int oA = ExactPredicates.Orient2d(a, b, pA);
            int oB = ExactPredicates.Orient2d(a, b, pB);
            int oC = ExactPredicates.Orient2d(a, b, pC);
            if ((oA > 0 && (oB < 0 || oC < 0)) || (oA < 0 && (oB > 0 || oC > 0))
                || (oB > 0 && oC < 0) || (oB < 0 && oC > 0)) {
                if (oA == 0 && OnOpenSegment(a, b, pA)) return true;
                if (oB == 0 && OnOpenSegment(a, b, pB)) return true;
                if (oC == 0 && OnOpenSegment(a, b, pC)) return true;
                if (aOnEdge) {
                    int opp = edgeA == 0 ? oC : (edgeA == 1 ? oA : oB);
                    if (opp == 0 && PointOnSegment(a, b, edgeA == 0 ? pC : (edgeA == 1 ? pA : pB))) return true;
                }
                if (bOnEdge) {
                    int opp = edgeB == 0 ? oC : (edgeB == 1 ? oA : oB);
                    if (opp == 0 && PointOnSegment(a, b, edgeB == 0 ? pC : (edgeB == 1 ? pA : pB))) return true;
                }
            }
            return false;
        }

        static bool OnOpenSegment(Vector2d a, Vector2d b, Vector2d p)
        {
            if (p.x == a.x && p.y == a.y) return false;
            if (p.x == b.x && p.y == b.y) return false;
            return OnSegment(a, b, p);
        }

        static bool PointOnSegment(Vector2d a, Vector2d b, Vector2d p)
        {
            return ExactPredicates.Orient2d(a, b, p) == 0 && OnSegment(a, b, p);
        }

        static bool PointStrictlyInTriangle(Vector2d p, Vector2d pA, Vector2d pB, Vector2d pC)
        {
            return ExactPredicates.Orient2d(pA, pB, p) > 0
                && ExactPredicates.Orient2d(pB, pC, p) > 0
                && ExactPredicates.Orient2d(pC, pA, p) > 0;
        }

        static bool PointOnTriangleBoundaryNotCorner(Vector2d p, Vector2d pA, Vector2d pB, Vector2d pC, out int edgeIndex)
        {
            int o1 = ExactPredicates.Orient2d(pA, pB, p);
            int o2 = ExactPredicates.Orient2d(pB, pC, p);
            int o3 = ExactPredicates.Orient2d(pC, pA, p);
            if (o1 == 0 && o2 > 0 && o3 > 0) { edgeIndex = 0; return true; }
            if (o2 == 0 && o1 > 0 && o3 > 0) { edgeIndex = 1; return true; }
            if (o3 == 0 && o1 > 0 && o2 > 0) { edgeIndex = 2; return true; }
            edgeIndex = -1;
            return false;
        }

        struct EvalResult
        {
            public double Elevation;
            public double CutVolume;
            public double FillVolume;
            public int TouchedCellCount;
            public bool RunsOffMap;
            public bool HitsNoData;
            public bool Cancelled;
            public int BorderI, BorderJ;
            public int NoDataI, NoDataJ;
            public int MinI, MinJ, MaxI, MaxJ;
            public int[] ChangedIndices;
            public double[] ChangedHeights;
        }

        // Dimensionless Lipschitz-1 EDT + 8-connected BFS + monotone gentle-daylight repair over a lazily-grown
        // reusable local window. Zero Dictionary/HashSet allocations per bisection iteration.
        sealed class EvalContext
        {
            readonly HeightGrid _g;
            readonly int _nx, _ny;
            readonly double _cell;
            readonly int[] _padNodes;
            readonly int _padMinI, _padMinJ, _padMaxI, _padMaxJ;
            readonly double _sCut, _sFill, _rCut, _rcCut, _rFill, _rcFill;
            readonly Func<bool> _cancel;

            int _wMinI, _wMinJ, _wMaxI, _wMaxJ, _wW, _wH;
            int _initMargin;
            bool _windowReady;
            int _stamp;
            int[] _cutStamp, _fillStamp;
            byte[] _padMask;
            double[] _dist;
            double[] _cutZ, _fillZ;
            int[] _queue;
            int[] _cellQueue;
            byte[] _cellInQ;
            int[] _modFlag;
            int _modStamp;
            int[] _modList;
            int _modCount;

            static readonly int[] Dx8 = { -1, 0, 1, -1, 1, -1, 0, 1 };
            static readonly int[] Dy8 = { -1, -1, -1, 0, 0, 1, 1, 1 };

            const double SlopeEps = 1.0 - 1e-12;
            static readonly double InvSqrt2 = 1.0 / Math.Sqrt(2.0);

            public EvalContext(
                HeightGrid g, int[] padNodes,
                int padMinI, int padMinJ, int padMaxI, int padMaxJ,
                double sCut, double sFill, Func<bool> cancel)
            {
                _g = g; _nx = g.NX; _ny = g.NY; _cell = g.CellSize;
                _padNodes = padNodes;
                _padMinI = padMinI; _padMinJ = padMinJ;
                _padMaxI = padMaxI; _padMaxJ = padMaxJ;
                _sCut = sCut;
                _sFill = sFill;
                _rCut = sCut * _cell * SlopeEps;
                _rcCut = _rCut * InvSqrt2;
                _rFill = sFill * _cell * SlopeEps;
                _rcFill = _rFill * InvSqrt2;
                _cancel = cancel;

                int padW = padMaxI - padMinI + 1;
                int padH = padMaxJ - padMinJ + 1;
                _initMargin = Math.Max(64, Math.Max(padW, padH));
                _windowReady = false;
            }

            bool EnsureWindow(int margin, out bool cancelled)
            {
                cancelled = false;
                int newMinI = _padMinI - margin; if (newMinI < 0) newMinI = 0;
                int newMinJ = _padMinJ - margin; if (newMinJ < 0) newMinJ = 0;
                int newMaxI = _padMaxI + margin; if (newMaxI >= _nx) newMaxI = _nx - 1;
                int newMaxJ = _padMaxJ + margin; if (newMaxJ >= _ny) newMaxJ = _ny - 1;

                _wMinI = newMinI; _wMinJ = newMinJ;
                _wMaxI = newMaxI; _wMaxJ = newMaxJ;
                _wW = newMaxI - newMinI + 1;
                _wH = newMaxJ - newMinJ + 1;
                int cap = _wW * _wH;
                int cellCap = Math.Max(1, (_wW - 1) * (_wH - 1));

                _stamp = 0;
                _modStamp = 0;
                _cutStamp = new int[cap];
                _fillStamp = new int[cap];
                _padMask = new byte[cap];
                _dist = new double[cap];
                _cutZ = new double[cap];
                _fillZ = new double[cap];
                _queue = new int[cap];
                _cellQueue = new int[cellCap];
                _cellInQ = new byte[cellCap];
                _modFlag = new int[cap];
                _modList = new int[Math.Min(cap, Math.Max(256, _padNodes.Length * 4))];

                int nx = _nx;
                for (int k = 0; k < _padNodes.Length; ++k) {
                    int idx = _padNodes[k];
                    int gi = idx % nx;
                    int gj = idx / nx;
                    _padMask[(gi - _wMinI) + _wW * (gj - _wMinJ)] = 1;
                }

                ExactEdt2d(_wW, _wH, _padMask, _dist, _cancel, out cancelled);
                if (cancelled) return false;
                RelaxLipschitzDist(_wW, _wH, _padMask, _dist, _cellQueue, _cellInQ, _cancel, out cancelled);
                if (cancelled) return false;

                _windowReady = true;
                return true;
            }

            // Felzenszwalb-Huttenlocher (2012) exact separable 2D Euclidean distance transform in cell units.
            static void ExactEdt2d(int w, int h, byte[] padMask, double[] outDist, Func<bool> cancel, out bool cancelled)
            {
                cancelled = false;
                double inf = (double)w * w + (double)h * h + 100.0;
                int maxDim = Math.Max(w, h);
                var f = new double[maxDim];
                var d = new double[maxDim];
                var v = new int[maxDim];
                var z = new double[maxDim + 1];

                // Horizontal pass.
                for (int y = 0; y < h; ++y) {
                    if ((y & 255) == 0 && cancel()) { cancelled = true; return; }
                    int row = y * w;
                    for (int x = 0; x < w; ++x)
                        f[x] = padMask[row + x] != 0 ? 0.0 : inf;
                    Edt1d(f, w, d, v, z);
                    for (int x = 0; x < w; ++x)
                        outDist[row + x] = d[x];
                }

                // Vertical pass.
                for (int x = 0; x < w; ++x) {
                    if ((x & 255) == 0 && cancel()) { cancelled = true; return; }
                    for (int y = 0; y < h; ++y)
                        f[y] = outDist[y * w + x];
                    Edt1d(f, h, d, v, z);
                    for (int y = 0; y < h; ++y)
                        outDist[y * w + x] = Math.Sqrt(d[y]);
                }
            }

            static void Edt1d(double[] f, int n, double[] d, int[] v, double[] z)
            {
                int k = 0;
                v[0] = 0;
                z[0] = double.NegativeInfinity;
                z[1] = double.PositiveInfinity;
                for (int q = 1; q < n; ++q) {
                    double fq = f[q] + (double)q * q;
                    double s;
                    while (true) {
                        int r = v[k];
                        double fr = f[r] + (double)r * r;
                        s = (fq - fr) / (2.0 * (q - r));
                        if (s <= z[k])
                            k--;
                        else
                            break;
                    }
                    k++;
                    v[k] = q;
                    z[k] = s;
                    z[k + 1] = double.PositiveInfinity;
                }
                k = 0;
                for (int q = 0; q < n; ++q) {
                    while (z[k + 1] < q)
                        k++;
                    int r = v[k];
                    double dr = q - r;
                    d[q] = dr * dr + f[r];
                }
            }

            // Monotone queue relaxation ensuring every HeightGrid triangle has ||grad d|| <= 1 - 1e-12 in cell units.
            static void RelaxLipschitzDist(
                int w, int h, byte[] padMask, double[] d,
                int[] cellQ, byte[] cellInQ, Func<bool> cancel, out bool cancelled)
            {
                cancelled = false;
                int cw = w - 1, ch = h - 1;
                if (cw <= 0 || ch <= 0) return;
                int cellCap = cw * ch;
                Array.Clear(cellInQ, 0, cellCap);
                int qHead = 0, qTail = 0, qCount = 0;

                void PushCell(int ci, int cj)
                {
                    if (ci < 0 || ci >= cw || cj < 0 || cj >= ch) return;
                    int idx = ci + cw * cj;
                    if (cellInQ[idx] != 0) return;
                    cellInQ[idx] = 1;
                    cellQ[qTail] = idx;
                    if (++qTail == cellCap) qTail = 0;
                    qCount++;
                }

                void PushNodeCells(int ni, int nj)
                {
                    PushCell(ni - 1, nj - 1);
                    PushCell(ni, nj - 1);
                    PushCell(ni - 1, nj);
                    PushCell(ni, nj);
                }

                void SetD(int ni, int nj, double val)
                {
                    int li = ni + w * nj;
                    if (padMask[li] != 0) return;
                    if (val < 0.0) val = 0.0;
                    if (val < d[li] - 1e-14) {
                        d[li] = val;
                        PushNodeCells(ni, nj);
                    }
                }

                const double r = SlopeEps;
                for (int cj = 0; cj < ch; ++cj) {
                    int row0 = cj * w;
                    int row1 = row0 + w;
                    for (int ci = 0; ci < cw; ++ci) {
                        int l00 = row0 + ci, l10 = l00 + 1, l01 = row1 + ci, l11 = l01 + 1;
                        double d00 = d[l00], d10 = d[l10], d11 = d[l11], d01 = d[l01];
                        double du1 = d00 - d10, dv1 = d11 - d10;
                        double du2 = d11 - d01, dv2 = d00 - d01;
                        if (du1 * du1 + dv1 * dv1 > r * r || du2 * du2 + dv2 * dv2 > r * r)
                            PushCell(ci, cj);
                    }
                }

                int polls = 0;
                while (qCount > 0) {
                    if ((++polls & 1023) == 0 && cancel()) { cancelled = true; return; }
                    int cIdx = cellQ[qHead];
                    if (++qHead == cellCap) qHead = 0;
                    qCount--;
                    cellInQ[cIdx] = 0;
                    int ci = cIdx % cw;
                    int cj = cIdx / cw;

                    for (int tri = 0; tri < 2; ++tri) {
                        int ri, rj, ui, uj, vi, vj;
                        if (tri == 0) {
                            ri = ci + 1; rj = cj; ui = ci; uj = cj; vi = ci + 1; vj = cj + 1;
                        } else {
                            ri = ci; rj = cj + 1; ui = ci + 1; uj = cj + 1; vi = ci; vj = cj;
                        }
                        double dR = d[ri + w * rj];
                        double dU = d[ui + w * uj];
                        double dV = d[vi + w * vj];
                        double du = dU - dR;
                        double dv = dV - dR;
                        double gSq = du * du + dv * dv;
                        if (gSq <= r * r) continue;

                        if (dR >= dU && dR >= dV) {
                            double diff = Math.Abs(dU - dV);
                            double cR;
                            if (diff <= r) {
                                double disc = 0.5 * r * r - 0.25 * diff * diff;
                                cR = 0.5 * dU + 0.5 * dV + (disc > 0.0 ? Math.Sqrt(disc) : 0.0);
                            } else {
                                cR = Math.Min(dU, dV) + r;
                            }
                            SetD(ri, rj, cR);
                        } else if (dU > dR && dV > dR) {
                            double sc = r / Math.Sqrt(gSq);
                            SetD(ui, uj, dR + du * sc);
                            SetD(vi, vj, dR + dv * sc);
                        } else if (dU > dR) {
                            double diff = dR - dV;
                            if (diff <= r) {
                                double disc = r * r - diff * diff;
                                SetD(ui, uj, dR + (disc > 0.0 ? Math.Sqrt(disc) : 0.0));
                            } else {
                                double val = dV + r;
                                SetD(ri, rj, val);
                                SetD(ui, uj, val);
                            }
                        } else {
                            double diff = dR - dU;
                            if (diff <= r) {
                                double disc = r * r - diff * diff;
                                SetD(vi, vj, dR + (disc > 0.0 ? Math.Sqrt(disc) : 0.0));
                            } else {
                                double val = dU + r;
                                SetD(ri, rj, val);
                                SetD(vi, vj, val);
                            }
                        }
                    }
                }
            }

            bool TouchesWindowInteriorEdge(int gi, int gj)
            {
                return (gi <= _wMinI + 3 && _wMinI > 0)
                    || (gi >= _wMaxI - 3 && _wMaxI < _nx - 1)
                    || (gj <= _wMinJ + 3 && _wMinJ > 0)
                    || (gj >= _wMaxJ - 3 && _wMaxJ < _ny - 1);
            }

            void RecordMod(int li)
            {
                if (_modFlag[li] == _modStamp) return;
                _modFlag[li] = _modStamp;
                if (_modCount == _modList.Length)
                    Array.Resize(ref _modList, _modList.Length * 2);
                _modList[_modCount++] = li;
            }

            static double ScaledGrad(double a, double b, double c, out double invScale)
            {
                double da = b - a;
                double db = c - a;
                double maxAbs = Math.Max(Math.Abs(da), Math.Abs(db));
                if (maxAbs == 0.0) { invScale = 1.0; return 0.0; }
                invScale = PowerOfTwoInvScale(maxAbs);
                double sa = da * invScale, sb = db * invScale;
                return Math.Sqrt(sa * sa + sb * sb) / invScale;
            }

            static double ScaledSqrtDiff(double r, double diff)
            {
                double scale = Math.Max(r, Math.Abs(diff));
                if (scale == 0.0) return 0.0;
                double inv = PowerOfTwoInvScale(scale);
                double sr = r * inv, sd = diff * inv;
                double disc = sr * sr - sd * sd;
                return disc > 0.0 ? Math.Sqrt(disc) / inv : 0.0;
            }

            static double UpwindCutR(double dU, double dV, double r)
            {
                double diff = Math.Abs(dU - dV);
                if (diff > r)
                    return Math.Min(dU, dV) + r;
                double scale = Math.Max(r, Math.Max(Math.Abs(dU), Math.Abs(dV)));
                double inv = PowerOfTwoInvScale(scale);
                double sr = r * inv;
                double sDiff = diff * inv;
                double disc = 0.5 * sr * sr - 0.25 * sDiff * sDiff;
                double rad = disc > 0.0 ? Math.Sqrt(disc) / inv : 0.0;
                return 0.5 * dU + 0.5 * dV + rad;
            }

            static double UpwindFillR(double dU, double dV, double r)
            {
                double diff = Math.Abs(dU - dV);
                if (diff > r)
                    return Math.Max(dU, dV) - r;
                double scale = Math.Max(r, Math.Max(Math.Abs(dU), Math.Abs(dV)));
                double inv = PowerOfTwoInvScale(scale);
                double sr = r * inv;
                double sDiff = diff * inv;
                double disc = 0.5 * sr * sr - 0.25 * sDiff * sDiff;
                double rad = disc > 0.0 ? Math.Sqrt(disc) / inv : 0.0;
                return 0.5 * dU + 0.5 * dV - rad;
            }

            // 100%-monotone gentle-daylight repair: only visits triangles whose original gradient <= r (never leaks
            // across ridges or cliffs steeper than asked). Guarantees every graded or gentle daylight triangle has
            // gradient <= asked slope.
            bool RepairGentleDaylight(
                bool isCut, double h, double r, double rc,
                int[] sideStamp, double[] sideZ, int seedCount,
                double[] zArr, ref bool hitWindowEdge, out bool cancelled)
            {
                cancelled = false;
                int w = _wW, wh = _wH, nx = _nx;
                int cw = w - 1, ch = wh - 1;
                if (cw <= 0 || ch <= 0) return true;
                int cellCap = cw * ch;
                Array.Clear(_cellInQ, 0, cellCap);
                int qHead = 0, qTail = 0, qCount = 0;
                bool hitEdge = hitWindowEdge;

                void PushCell(int ci, int cj)
                {
                    if (ci < 0 || ci >= cw || cj < 0 || cj >= ch) return;
                    int idx = ci + cw * cj;
                    if (_cellInQ[idx] != 0) return;
                    _cellInQ[idx] = 1;
                    _cellQueue[qTail] = idx;
                    if (++qTail == cellCap) qTail = 0;
                    qCount++;
                }

                void PushNodeCells(int ni, int nj)
                {
                    PushCell(ni - 1, nj - 1);
                    PushCell(ni, nj - 1);
                    PushCell(ni - 1, nj);
                    PushCell(ni, nj);
                }

                void TryUpdate(int ni, int nj, double origZ, double val)
                {
                    int li = ni + w * nj;
                    if (_padMask[li] != 0) return;
                    if (isCut) {
                        if (val < h) val = h;
                        if (!(val < origZ)) return;
                        double curZ = sideStamp[li] == _stamp ? sideZ[li] : origZ;
                        double tol = 1e-14 * Math.Max(r, Math.Abs(curZ));
                        if (!(val < curZ - tol)) return;
                        sideStamp[li] = _stamp;
                        sideZ[li] = val;
                    } else {
                        if (val > h) val = h;
                        if (!(val > origZ)) return;
                        double curZ = sideStamp[li] == _stamp ? sideZ[li] : origZ;
                        double tol = 1e-14 * Math.Max(r, Math.Abs(curZ));
                        if (!(val > curZ + tol)) return;
                        sideStamp[li] = _stamp;
                        sideZ[li] = val;
                    }
                    RecordMod(li);
                    if (TouchesWindowInteriorEdge(_wMinI + ni, _wMinJ + nj))
                        hitEdge = true;
                    PushNodeCells(ni, nj);
                }

                for (int k = 0; k < seedCount; ++k) {
                    int li = _queue[k];
                    PushNodeCells(li % w, li / w);
                }

                int polls = 0;
                while (qCount > 0 && !hitEdge) {
                    if ((++polls & 1023) == 0 && _cancel()) { cancelled = true; return false; }
                    int cIdx = _cellQueue[qHead];
                    if (++qHead == cellCap) qHead = 0;
                    qCount--;
                    _cellInQ[cIdx] = 0;
                    int ci = cIdx % cw;
                    int cj = cIdx / cw;

                    for (int tri = 0; tri < 2; ++tri) {
                        int ri, rj, ui, uj, vi, vj;
                        if (tri == 0) {
                            ri = ci + 1; rj = cj; ui = ci; uj = cj; vi = ci + 1; vj = cj + 1;
                        } else {
                            ri = ci; rj = cj + 1; ui = ci + 1; uj = cj + 1; vi = ci; vj = cj;
                        }
                        int lR = ri + w * rj, lU = ui + w * uj, lV = vi + w * vj;
                        bool aR = sideStamp[lR] == _stamp;
                        bool aU = sideStamp[lU] == _stamp;
                        bool aV = sideStamp[lV] == _stamp;
                        if (!aR && !aU && !aV) continue;

                        double oR = zArr[(_wMinI + ri) + nx * (_wMinJ + rj)];
                        double oU = zArr[(_wMinI + ui) + nx * (_wMinJ + uj)];
                        double oV = zArr[(_wMinI + vi) + nx * (_wMinJ + vj)];
                        if (!HeightGrid.IsData(oR) || !HeightGrid.IsData(oU) || !HeightGrid.IsData(oV))
                            continue;

                        if (!(aR && aU && aV)) {
                            double g0 = ScaledGrad(oR, oU, oV, out _);
                            if (g0 > r) continue;
                        }

                        double zR = aR ? sideZ[lR] : oR;
                        double zU = aU ? sideZ[lU] : oU;
                        double zV = aV ? sideZ[lV] : oV;
                        double g = ScaledGrad(zR, zU, zV, out _);
                        if (g <= r) continue;

                        bool pR = _padMask[lR] != 0;
                        if (isCut) {
                            if (!pR && (aU || aV))
                                TryUpdate(ri, rj, oR, UpwindCutR(zU, zV, r));
                            if (aR) {
                                if (zU > zR) {
                                    if (zV <= zR)
                                        TryUpdate(ui, uj, oU, zR + r);
                                    else if (zV - zR <= rc)
                                        TryUpdate(ui, uj, oU, zR + ScaledSqrtDiff(r, zV - zR));
                                    else
                                        TryUpdate(ui, uj, oU, zR + rc);
                                }
                                if (zV > zR) {
                                    if (zU <= zR)
                                        TryUpdate(vi, vj, oV, zR + r);
                                    else if (zU - zR <= rc)
                                        TryUpdate(vi, vj, oV, zR + ScaledSqrtDiff(r, zU - zR));
                                    else
                                        TryUpdate(vi, vj, oV, zR + rc);
                                }
                            }
                            if (aU && zV > zU + r) TryUpdate(vi, vj, oV, zU + r);
                            if (aV && zU > zV + r) TryUpdate(ui, uj, oU, zV + r);
                        } else {
                            if (!pR && (aU || aV))
                                TryUpdate(ri, rj, oR, UpwindFillR(zU, zV, r));
                            if (aR) {
                                if (zU < zR) {
                                    if (zV >= zR)
                                        TryUpdate(ui, uj, oU, zR - r);
                                    else if (zR - zV <= rc)
                                        TryUpdate(ui, uj, oU, zR - ScaledSqrtDiff(r, zR - zV));
                                    else
                                        TryUpdate(ui, uj, oU, zR - rc);
                                }
                                if (zV < zR) {
                                    if (zU >= zR)
                                        TryUpdate(vi, vj, oV, zR - r);
                                    else if (zR - zU <= rc)
                                        TryUpdate(vi, vj, oV, zR - ScaledSqrtDiff(r, zR - zU));
                                    else
                                        TryUpdate(vi, vj, oV, zR - rc);
                                }
                            }
                            if (aU && zV < zU - r) TryUpdate(vi, vj, oV, zU - r);
                            if (aV && zU < zV - r) TryUpdate(ui, uj, oU, zV - r);
                        }
                    }
                }
                hitWindowEdge = hitEdge;
                return !hitEdge;
            }

            public EvalResult Evaluate(double h, bool captureMod)
            {
                if (!_windowReady) {
                    if (!EnsureWindow(_initMargin, out bool initCancelled) && initCancelled)
                        return new EvalResult { Elevation = h, Cancelled = true };
                }

                while (true) {
                    var res = new EvalResult {
                        Elevation = h,
                        BorderI = -1, BorderJ = -1,
                        NoDataI = -1, NoDataJ = -1,
                        MinI = int.MaxValue, MinJ = int.MaxValue,
                        MaxI = int.MinValue, MaxJ = int.MinValue
                    };
                    if (_cancel()) { res.Cancelled = true; return res; }

                    _stamp++;
                    if (_stamp == int.MaxValue) {
                        Array.Clear(_cutStamp, 0, _cutStamp.Length);
                        Array.Clear(_fillStamp, 0, _fillStamp.Length);
                        _stamp = 1;
                    }
                    _modStamp++;
                    if (_modStamp == int.MaxValue) {
                        Array.Clear(_modFlag, 0, _modFlag.Length);
                        _modStamp = 1;
                    }
                    _modCount = 0;

                    int nx = _nx, ny = _ny, w = _wW;
                    double[] zArr = _g.Z;
                    bool hitWindowEdge = false;
                    double sCutCell = _sCut * _cell;
                    double sFillCell = _sFill * _cell;

                    // Cut pass: 8-connected BFS seeded by all pad nodes (including unchanged ones).
                    int qHead = 0, qTail = 0;
                    for (int k = 0; k < _padNodes.Length; ++k) {
                        int idx = _padNodes[k];
                        int gi = idx % nx;
                        int gj = idx / nx;
                        int li = (gi - _wMinI) + w * (gj - _wMinJ);
                        _cutStamp[li] = _stamp;
                        _cutZ[li] = h;
                        _queue[qTail++] = li;
                        if (h != zArr[idx])
                            RecordMod(li);
                    }

                    int polls = 0;
                    while (qHead < qTail && !hitWindowEdge) {
                        if ((++polls & 1023) == 0 && _cancel()) { res.Cancelled = true; return res; }
                        int uLi = _queue[qHead++];
                        int ui = _wMinI + (uLi % w);
                        int uj = _wMinJ + (uLi / w);
                        for (int dir = 0; dir < 8; ++dir) {
                            int ni = ui + Dx8[dir];
                            int nj = uj + Dy8[dir];
                            if (ni < _wMinI || ni > _wMaxI || nj < _wMinJ || nj > _wMaxJ) continue;
                            int vLi = (ni - _wMinI) + w * (nj - _wMinJ);
                            if (_padMask[vLi] != 0 || _cutStamp[vLi] == _stamp) continue;
                            double zv = zArr[ni + nx * nj];
                            if (!HeightGrid.IsData(zv)) continue;
                            double zCut = h + sCutCell * _dist[vLi];
                            if (zv > zCut) {
                                _cutStamp[vLi] = _stamp;
                                _cutZ[vLi] = zCut;
                                _queue[qTail++] = vLi;
                                RecordMod(vLi);
                                if (TouchesWindowInteriorEdge(ni, nj)) {
                                    hitWindowEdge = true;
                                    break;
                                }
                            }
                        }
                    }

                    if (!hitWindowEdge) {
                        RepairGentleDaylight(true, h, _rCut, _rcCut, _cutStamp, _cutZ, qTail, zArr, ref hitWindowEdge, out bool repCancel);
                        if (repCancel) { res.Cancelled = true; return res; }
                    }

                    if (hitWindowEdge) {
                        int curMargin = Math.Max(
                            Math.Max(_padMinI - _wMinI, _wMaxI - _padMaxI),
                            Math.Max(_padMinJ - _wMinJ, _wMaxJ - _padMaxJ));
                        if (!EnsureWindow(Math.Max(64, curMargin * 2), out bool growCancel) && growCancel) {
                            res.Cancelled = true;
                            return res;
                        }
                        continue;
                    }

                    // Fill pass: 8-connected BFS seeded by all pad nodes.
                    qHead = 0; qTail = 0;
                    for (int k = 0; k < _padNodes.Length; ++k) {
                        int idx = _padNodes[k];
                        int gi = idx % nx;
                        int gj = idx / nx;
                        int li = (gi - _wMinI) + w * (gj - _wMinJ);
                        _fillStamp[li] = _stamp;
                        _fillZ[li] = h;
                        _queue[qTail++] = li;
                    }

                    while (qHead < qTail && !hitWindowEdge) {
                        if ((++polls & 1023) == 0 && _cancel()) { res.Cancelled = true; return res; }
                        int uLi = _queue[qHead++];
                        int ui = _wMinI + (uLi % w);
                        int uj = _wMinJ + (uLi / w);
                        for (int dir = 0; dir < 8; ++dir) {
                            int ni = ui + Dx8[dir];
                            int nj = uj + Dy8[dir];
                            if (ni < _wMinI || ni > _wMaxI || nj < _wMinJ || nj > _wMaxJ) continue;
                            int vLi = (ni - _wMinI) + w * (nj - _wMinJ);
                            if (_padMask[vLi] != 0 || _fillStamp[vLi] == _stamp) continue;
                            double zv = zArr[ni + nx * nj];
                            if (!HeightGrid.IsData(zv)) continue;
                            double zFill = h - sFillCell * _dist[vLi];
                            if (zv < zFill) {
                                _fillStamp[vLi] = _stamp;
                                _fillZ[vLi] = zFill;
                                _queue[qTail++] = vLi;
                                RecordMod(vLi);
                                if (TouchesWindowInteriorEdge(ni, nj)) {
                                    hitWindowEdge = true;
                                    break;
                                }
                            }
                        }
                    }

                    if (!hitWindowEdge) {
                        RepairGentleDaylight(false, h, _rFill, _rcFill, _fillStamp, _fillZ, qTail, zArr, ref hitWindowEdge, out bool repCancel);
                        if (repCancel) { res.Cancelled = true; return res; }
                    }

                    if (hitWindowEdge) {
                        int curMargin = Math.Max(
                            Math.Max(_padMinI - _wMinI, _wMaxI - _padMaxI),
                            Math.Max(_padMinJ - _wMinJ, _wMaxJ - _padMaxJ));
                        if (!EnsureWindow(Math.Max(64, curMargin * 2), out bool growCancel) && growCancel) {
                            res.Cancelled = true;
                            return res;
                        }
                        continue;
                    }

                    if (_modCount == 0)
                        return res;

                    // Scan modified nodes for bounds, border contact, and 8-adjacent missing data.
                    for (int k = 0; k < _modCount; ++k) {
                        int li = _modList[k];
                        int gi = _wMinI + (li % w);
                        int gj = _wMinJ + (li / w);
                        if (gi < res.MinI) res.MinI = gi;
                        if (gi > res.MaxI) res.MaxI = gi;
                        if (gj < res.MinJ) res.MinJ = gj;
                        if (gj > res.MaxJ) res.MaxJ = gj;
                        if (!res.RunsOffMap && IsBorder(gi, gj, nx, ny)) {
                            res.RunsOffMap = true;
                            res.BorderI = gi; res.BorderJ = gj;
                        }
                        if (!res.HitsNoData && HasNoDataNeighbor(zArr, nx, ny, gi, gj)) {
                            res.HitsNoData = true;
                            res.NoDataI = gi; res.NoDataJ = gj;
                        }
                    }

                    // Exact cancellation-free volume integration over HeightGrid's fixed (i,j)-(i+1,j+1) diagonal.
                    double triArea = 0.5 * _cell * _cell;
                    double cutSum = 0.0, fillSum = 0.0;
                    int touchedCells = 0;
                    int cMinI = Math.Max(0, res.MinI - 1);
                    int cMaxI = Math.Min(nx - 2, res.MaxI);
                    int cMinJ = Math.Max(0, res.MinJ - 1);
                    int cMaxJ = Math.Min(ny - 2, res.MaxJ);

                    for (int cj = cMinJ; cj <= cMaxJ; ++cj) {
                        int row0 = nx * cj;
                        int row1 = row0 + nx;
                        int wRow0 = (cj - _wMinJ) * w;
                        int wRow1 = wRow0 + w;
                        for (int ci = cMinI; ci <= cMaxI; ++ci) {
                            int k00 = ci + row0, k10 = k00 + 1, k01 = ci + row1, k11 = k01 + 1;
                            double z00 = zArr[k00], z10 = zArr[k10], z11 = zArr[k11], z01 = zArr[k01];
                            if (!HeightGrid.IsData(z00) || !HeightGrid.IsData(z10) || !HeightGrid.IsData(z11) || !HeightGrid.IsData(z01))
                                continue;
                            int ox = ci - _wMinI;
                            int l00 = ox + wRow0, l10 = l00 + 1, l01 = ox + wRow1, l11 = l01 + 1;
                            double d00 = _modFlag[l00] == _modStamp ? FinalNodeZ(l00, z00, h) - z00 : 0.0;
                            double d10 = _modFlag[l10] == _modStamp ? FinalNodeZ(l10, z10, h) - z10 : 0.0;
                            double d11 = _modFlag[l11] == _modStamp ? FinalNodeZ(l11, z11, h) - z11 : 0.0;
                            double d01 = _modFlag[l01] == _modStamp ? FinalNodeZ(l01, z01, h) - z01 : 0.0;
                            if (d00 == 0.0 && d10 == 0.0 && d11 == 0.0 && d01 == 0.0)
                                continue;
                            touchedCells++;
                            AccumulateTriangleVolume(d00, d10, d11, triArea, ref cutSum, ref fillSum);
                            AccumulateTriangleVolume(d00, d11, d01, triArea, ref cutSum, ref fillSum);
                        }
                    }

                    res.CutVolume = cutSum;
                    res.FillVolume = fillSum;
                    res.TouchedCellCount = touchedCells;

                    if (captureMod) {
                        var idxs = new int[_modCount];
                        var vals = new double[_modCount];
                        for (int k = 0; k < _modCount; ++k) {
                            int li = _modList[k];
                            int gi = _wMinI + (li % w);
                            int gj = _wMinJ + (li / w);
                            int gIdx = gi + nx * gj;
                            idxs[k] = gIdx;
                            vals[k] = FinalNodeZ(li, zArr[gIdx], h);
                        }
                        Array.Sort(idxs, vals);
                        res.ChangedIndices = idxs;
                        res.ChangedHeights = vals;
                    }

                    return res;
                }
            }

            double FinalNodeZ(int li, double origZ, double h)
            {
                if (_padMask[li] != 0)
                    return h;
                if (_cutStamp[li] == _stamp)
                    return _cutZ[li];
                if (_fillStamp[li] == _stamp)
                    return _fillZ[li];
                return origZ;
            }

            static bool IsBorder(int i, int j, int nx, int ny)
            {
                return i == 0 || i == nx - 1 || j == 0 || j == ny - 1;
            }

            static bool HasNoDataNeighbor(double[] zArr, int nx, int ny, int i, int j)
            {
                for (int dir = 0; dir < 8; ++dir) {
                    int ni = i + Dx8[dir];
                    int nj = j + Dy8[dir];
                    if (ni < 0 || ni >= nx || nj < 0 || nj >= ny) continue;
                    if (!HeightGrid.IsData(zArr[ni + nx * nj]))
                        return true;
                }
                return false;
            }
        }

        // Cancellation-free exact integral of a linear height delta (a, b, c) over a triangle of area triArea.
        static void AccumulateTriangleVolume(double a, double b, double c, double triArea, ref double cutVol, ref double fillVol)
        {
            if (a >= 0.0 && b >= 0.0 && c >= 0.0) {
                fillVol += triArea * (a + b + c) / 3.0;
                return;
            }
            if (a <= 0.0 && b <= 0.0 && c <= 0.0) {
                cutVol += triArea * (-(a + b + c)) / 3.0;
                return;
            }

            int posCount = (a > 0.0 ? 1 : 0) + (b > 0.0 ? 1 : 0) + (c > 0.0 ? 1 : 0);
            if (posCount == 1) {
                double p, n1, n2;
                if (a > 0.0) { p = a; n1 = b; n2 = c; }
                else if (b > 0.0) { p = b; n1 = c; n2 = a; }
                else { p = c; n1 = a; n2 = b; }
                double t1 = p / (p - n1);
                double t2 = p / (p - n2);
                double s1 = (-n1) / (p - n1);
                double s2 = (-n2) / (p - n2);
                fillVol += triArea * t1 * t2 * p / 3.0;
                cutVol += triArea * (s1 * (-(n1 + n2)) + t1 * s2 * (-n2)) / 3.0;
            } else {
                double n, p1, p2;
                if (a < 0.0) { n = a; p1 = b; p2 = c; }
                else if (b < 0.0) { n = b; p1 = c; p2 = a; }
                else { n = c; p1 = a; p2 = b; }
                double t1 = (-n) / (p1 - n);
                double t2 = (-n) / (p2 - n);
                double s1 = p1 / (p1 - n);
                double s2 = p2 / (p2 - n);
                cutVol += triArea * t1 * t2 * (-n) / 3.0;
                fillVol += triArea * (s1 * (p1 + p2) + t1 * s2 * p2) / 3.0;
            }
        }

        static double PowerOfTwoInvScale(double maxAbs)
        {
            if (!(maxAbs > 0.0) || !IsFinite(maxAbs))
                return 1.0;
            int exp = (int)((BitConverter.DoubleToInt64Bits(maxAbs) >> 52) & 0x7FF) - 1023;
            if (exp > 1022) exp = 1022;
            if (exp < -1022) exp = -1022;
            return Math.Pow(2.0, -exp);
        }

        static bool HasSelfIntersectionExact(Vector2d[] verts, Func<bool> cancel, out bool cancelled)
        {
            cancelled = false;
            int n = verts.Length;
            for (int i = 0; i < n; ++i) {
                Vector2d prev = verts[(i + n - 1) % n];
                Vector2d cur = verts[i];
                Vector2d next = verts[(i + 1) % n];
                if (ExactPredicates.Orient2d(prev, cur, next) == 0) {
                    double dx1 = prev.x - cur.x, dy1 = prev.y - cur.y;
                    double dx2 = next.x - cur.x, dy2 = next.y - cur.y;
                    if ((dx1 > 0.0 && dx2 > 0.0) || (dx1 < 0.0 && dx2 < 0.0)
                        || (dy1 > 0.0 && dy2 > 0.0) || (dy1 < 0.0 && dy2 < 0.0))
                        return true; // 180-degree fold-back
                }
            }
            var eMinX = new double[n];
            var eMaxX = new double[n];
            var eMinY = new double[n];
            var eMaxY = new double[n];
            for (int i = 0; i < n; ++i) {
                Vector2d a = verts[i];
                Vector2d b = verts[(i + 1) % n];
                eMinX[i] = a.x < b.x ? a.x : b.x;
                eMaxX[i] = a.x > b.x ? a.x : b.x;
                eMinY[i] = a.y < b.y ? a.y : b.y;
                eMaxY[i] = a.y > b.y ? a.y : b.y;
            }
            for (int a = 0; a < n; ++a) {
                if ((a & 63) == 0 && cancel()) { cancelled = true; return true; }
                int aNext = (a + 1) % n;
                double ax0 = eMinX[a], ax1 = eMaxX[a], ay0 = eMinY[a], ay1 = eMaxY[a];
                for (int b = a + 2; b < n; ++b) {
                    if (a == 0 && b == n - 1) continue; // adjacent wrap-around pair
                    if (ax1 < eMinX[b] || ax0 > eMaxX[b] || ay1 < eMinY[b] || ay0 > eMaxY[b])
                        continue;
                    int bNext = (b + 1) % n;
                    if (SegmentsIntersectExact(verts[a], verts[aNext], verts[b], verts[bNext]))
                        return true;
                }
            }
            return false;
        }

        static bool SegmentsIntersectExact(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = ExactPredicates.Orient2d(a, b, c);
            int o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a);
            int o4 = ExactPredicates.Orient2d(c, d, b);

            if ((o1 > 0 && o2 < 0 || o1 < 0 && o2 > 0) && (o3 > 0 && o4 < 0 || o3 < 0 && o4 > 0))
                return true;
            if (o1 == 0 && OnSegment(a, b, c)) return true;
            if (o2 == 0 && OnSegment(a, b, d)) return true;
            if (o3 == 0 && OnSegment(c, d, a)) return true;
            if (o4 == 0 && OnSegment(c, d, b)) return true;
            return false;
        }

        static bool OnSegment(Vector2d a, Vector2d b, Vector2d p)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x)
                && p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }
    }
}
