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
        /// <summary> One or more grid nodes inside or on the pad polygon have missing data. </summary>
        PadHitsNoData,
        /// <summary> The graded cut or fill slope reached the outer border of the grid without daylighting. </summary>
        SlopeRunsOffMap,
        /// <summary> The graded cut or fill slope encountered missing-data cells without daylighting. </summary>
        SlopeHitsNoData,
        /// <summary> Computation was cancelled via <see cref="TerrainBuildingPad.CancelF"/>. </summary>
        Cancelled,
        /// <summary> Unexpected numerical or bracketing failure. </summary>
        Failed
    }

    /// <summary>
    /// Computes a level building pad inside a simple 2D polygon on a <see cref="HeightGrid"/> with cut and fill
    /// cone-envelope side slopes, optionally solving by bisection for the elevation where bank cut (scaled by
    /// <see cref="SwellFactor"/>) balances placed fill.
    /// <para>
    /// Connectivity: cut and fill regions propagate from the pad seed nodes by 8-connected BFS so disconnected
    /// valleys or hills behind ungraded ridges are never modified. This keeps <c>FillVolume(h) - CutVolume(h) * SwellFactor</c>
    /// monotonically non-decreasing with pad elevation <c>h</c>.
    /// </para>
    /// <para>
    /// Safety: never silently truncates a pad. If any modified node touches the grid border
    /// (<see cref="TerrainBuildingPadStatus.SlopeRunsOffMap"/>) or is 8-adjacent to a missing-data node
    /// (<see cref="TerrainBuildingPadStatus.SlopeHitsNoData"/>), <see cref="Compute"/> returns <c>false</c>.
    /// </para>
    /// <para>
    /// Volume integration uses the exact fixed <c>(i, j)-(i+1, j+1)</c> diagonal triangulation of
    /// <see cref="HeightGrid.BuildMesh"/> with cancellation-free positive/negative sub-triangle splitting,
    /// matching <see cref="TerrainVolumeDifference"/> up to floating-point rounding.
    /// Polygon validation is <c>O(n^2)</c> in vertex count; bisection runs at most 80 iterations.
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

        /// <summary> Solved or fixed pad elevation. </summary>
        public double PadElevation { get; private set; }

        /// <summary> In-situ bank volume removed where the graded surface lies below the original grid. </summary>
        public double CutVolume { get; private set; }

        /// <summary> Placed volume added where the graded surface lies above the original grid. </summary>
        public double FillVolume { get; private set; }

        /// <summary> Leftover expanded earth (<c>max(0, CutVolume * SwellFactor - FillVolume)</c>). </summary>
        public double SurplusVolume { get; private set; }

        /// <summary> Missing earth needed from off-site (<c>max(0, FillVolume - CutVolume * SwellFactor)</c>). </summary>
        public double DeficitVolume { get; private set; }

        /// <summary> Signed balance <c>CutVolume * SwellFactor - FillVolume</c> (positive = surplus, negative = deficit). </summary>
        public double EarthBalance { get; private set; }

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
            BisectionIterations = 0;
            ChangedNodeCount = 0;
            ChangedMinI = ChangedMinJ = ChangedMaxI = ChangedMaxJ = -1;
            ChangedBounds = AxisAlignedBox2d.Empty;
            ChangedWindow = null;
            _computedNX = _computedNY = 0;
            _computedX0 = _computedY0 = _computedCellSize = 0.0;
        }

        bool Fail(TerrainBuildingPadStatus status, string message)
        {
            Status = status;
            Message = message;
            ChangedNodeCount = 0;
            ChangedMinI = ChangedMinJ = ChangedMaxI = ChangedMaxJ = -1;
            ChangedBounds = AxisAlignedBox2d.Empty;
            ChangedWindow = null;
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

            // Exact self-intersection check (including 180-degree fold-back on adjacent edges).
            if (HasSelfIntersectionExact(localVerts))
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Polygon is self-intersecting.");

            // Collect pad seed nodes inside or on the boundary of the polygon.
            int nx = g.NX, ny = g.NY;
            double x0 = g.X0, y0 = g.Y0, cell = g.CellSize;
            double fi0 = Math.Floor((minX - x0) / cell) - 1.0;
            double fi1 = Math.Ceiling((maxX - x0) / cell) + 1.0;
            double fj0 = Math.Floor((minY - y0) / cell) - 1.0;
            double fj1 = Math.Ceiling((maxY - y0) / cell) + 1.0;
            int i0 = fi0 <= 0.0 ? 0 : (fi0 >= nx - 1 ? nx - 1 : (int)fi0);
            int i1 = fi1 <= 0.0 ? 0 : (fi1 >= nx - 1 ? nx - 1 : (int)fi1);
            int j0 = fj0 <= 0.0 ? 0 : (fj0 >= ny - 1 ? ny - 1 : (int)fj0);
            int j1 = fj1 <= 0.0 ? 0 : (fj1 >= ny - 1 ? ny - 1 : (int)fj1);

            double boundaryTol = 1e-12 * cell;
            var padNodes = new List<int>();
            var padSet = new HashSet<int>();
            double minZPad = double.PositiveInfinity, maxZPad = double.NegativeInfinity;

            for (int j = j0; j <= j1; ++j) {
                double wy = y0 + j * cell;
                double ly = wy - polyOrigin.y;
                for (int i = i0; i <= i1; ++i) {
                    double wx = x0 + i * cell;
                    double lx = wx - polyOrigin.x;
                    var lp = new Vector2d(lx, ly);
                    double d = DistanceToPolygonBoundary(lp, localVerts);
                    if (d <= boundaryTol || PointInPolygonExact(lp, localVerts) != 0) {
                        int idx = i + nx * j;
                        double z = g.Z[idx];
                        if (!HeightGrid.IsData(z))
                            return Fail(TerrainBuildingPadStatus.PadHitsNoData,
                                string.Format(CultureInfo.InvariantCulture, "Pad node ({0},{1}) has missing data.", i, j));
                        padNodes.Add(idx);
                        padSet.Add(idx);
                        if (z < minZPad) minZPad = z;
                        if (z > maxZPad) maxZPad = z;
                    }
                }
            }

            if (padNodes.Count == 0)
                return Fail(TerrainBuildingPadStatus.InvalidInput, "Polygon covers no grid nodes.");

            var distCache = new Dictionary<int, double>();
            var ctx = new EvalContext(g, polyOrigin, localVerts, padNodes, padSet, distCache, sCut, sFill, cancel);

            EvalResult finalEval;
            if (FixedElevation.HasValue) {
                finalEval = ctx.Evaluate(FixedElevation.Value);
                if (finalEval.Cancelled)
                    return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                BisectionIterations = 0;
            } else {
                double lo = minZPad;
                double hi = maxZPad;
                EvalResult evalLo = ctx.Evaluate(lo);
                if (evalLo.Cancelled)
                    return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                EvalResult evalHi = (hi == lo) ? evalLo : ctx.Evaluate(hi);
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
                        evalLo = ctx.Evaluate(lo);
                        if (evalLo.Cancelled)
                            return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                        fLo = BalanceFunc(evalLo, SwellFactor);
                    }
                    if (fHi < 0.0) {
                        hi = maxZGrid;
                        evalHi = ctx.Evaluate(hi);
                        if (evalHi.Cancelled)
                            return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                        fHi = BalanceFunc(evalHi, SwellFactor);
                    }
                }

                if (!IsFinite(fLo) || !IsFinite(fHi) || fLo > 0.0 || fHi < 0.0)
                    return Fail(TerrainBuildingPadStatus.Failed, "Could not bracket balanced pad elevation.");

                if (fLo == 0.0) {
                    finalEval = evalLo;
                    BisectionIterations = 0;
                } else if (fHi == 0.0) {
                    finalEval = evalHi;
                    BisectionIterations = 0;
                } else {
                    EvalResult evalMid = evalLo;
                    double fMid = fLo;
                    bool haveMid = false;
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
                        evalMid = ctx.Evaluate(mid);
                        if (evalMid.Cancelled)
                            return Fail(TerrainBuildingPadStatus.Cancelled, "cancelled");
                        fMid = BalanceFunc(evalMid, SwellFactor);
                        haveMid = true;
                        iters++;
                        if (!IsFinite(fMid))
                            return Fail(TerrainBuildingPadStatus.Failed, "Non-finite volume balance during bisection.");
                        if (fMid == 0.0) {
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

                    // Choose the evaluated endpoint with smallest residual deterministically (mid, lo, hi).
                    finalEval = haveMid ? evalMid : evalLo;
                    double bestAbs = haveMid ? Math.Abs(fMid) : Math.Abs(fLo);
                    if (Math.Abs(fLo) < bestAbs) {
                        finalEval = evalLo;
                        bestAbs = Math.Abs(fLo);
                    }
                    if (Math.Abs(fHi) < bestAbs) {
                        finalEval = evalHi;
                    }
                    BisectionIterations = iters;
                }
            }

            double scaledCut = finalEval.CutVolume * SwellFactor;
            double balance = scaledCut - finalEval.FillVolume;
            if (!IsFinite(finalEval.CutVolume) || !IsFinite(finalEval.FillVolume) || !IsFinite(scaledCut) || !IsFinite(balance))
                return Fail(TerrainBuildingPadStatus.Failed, "Computed cut/fill volume or balance overflowed finite double range.");

            PadElevation = finalEval.Elevation;
            CutVolume = finalEval.CutVolume;
            FillVolume = finalEval.FillVolume;
            EarthBalance = balance;
            SurplusVolume = balance > 0.0 ? balance : 0.0;
            DeficitVolume = balance < 0.0 ? -balance : 0.0;

            if (finalEval.RunsOffMap)
                return Fail(TerrainBuildingPadStatus.SlopeRunsOffMap,
                    string.Format(CultureInfo.InvariantCulture,
                        "Graded slope reached the grid border at node ({0},{1}).", finalEval.BorderI, finalEval.BorderJ));
            if (finalEval.HitsNoData)
                return Fail(TerrainBuildingPadStatus.SlopeHitsNoData,
                    string.Format(CultureInfo.InvariantCulture,
                        "Graded slope encountered missing data adjacent to node ({0},{1}).", finalEval.NoDataI, finalEval.NoDataJ));

            _computedNX = nx;
            _computedNY = ny;
            _computedX0 = x0;
            _computedY0 = y0;
            _computedCellSize = cell;
            ChangedNodeCount = finalEval.ModZ.Count;

            if (ChangedNodeCount > 0) {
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
                foreach (KeyValuePair<int, double> kv in finalEval.ModZ) {
                    int gi = kv.Key % nx;
                    int gj = kv.Key / nx;
                    winZ[(gi - ChangedMinI) + wnx * (gj - ChangedMinJ)] = kv.Value;
                }
                ChangedWindow = new HeightGrid(winZ, wnx, wny, g.X(ChangedMinI), g.Y(ChangedMinJ), cell);
            }

            Status = TerrainBuildingPadStatus.Ok;
            return true;
        }

        /// <summary>
        /// Copies the computed <see cref="ChangedWindow"/> heights into <paramref name="target"/> in place.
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
            if (ChangedNodeCount == 0 || ChangedWindow == null)
                return;

            int wnx = ChangedWindow.NX;
            int wny = ChangedWindow.NY;
            for (int wj = 0; wj < wny; ++wj) {
                int gj = ChangedMinJ + wj;
                Array.Copy(ChangedWindow.Z, wnx * wj, target.Z, ChangedMinI + target.NX * gj, wnx);
            }
        }

        /// <summary>
        /// Returns a new <see cref="HeightGrid"/> cloned from <paramref name="source"/> (defaults to <see cref="Grid"/>)
        /// with the computed pad applied. <paramref name="source"/> must match the grid dimensions, origin, and cell
        /// size snapshotted by <see cref="Compute"/> and is never mutated.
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

        struct EvalResult
        {
            public double Elevation;
            public double CutVolume;
            public double FillVolume;
            public bool RunsOffMap;
            public bool HitsNoData;
            public bool Cancelled;
            public int BorderI, BorderJ;
            public int NoDataI, NoDataJ;
            public int MinI, MinJ, MaxI, MaxJ;
            public Dictionary<int, double> ModZ;
        }

        sealed class EvalContext
        {
            readonly HeightGrid _g;
            readonly int _nx, _ny;
            readonly double _x0, _y0, _cell;
            readonly Vector2d _polyOrigin;
            readonly Vector2d[] _verts;
            readonly List<int> _padNodes;
            readonly HashSet<int> _padSet;
            readonly Dictionary<int, double> _distCache;
            readonly double _sCut, _sFill;
            readonly Func<bool> _cancel;

            static readonly int[] Dx8 = { -1, 0, 1, -1, 1, -1, 0, 1 };
            static readonly int[] Dy8 = { -1, -1, -1, 0, 0, 1, 1, 1 };

            public EvalContext(
                HeightGrid g, Vector2d polyOrigin, Vector2d[] verts,
                List<int> padNodes, HashSet<int> padSet, Dictionary<int, double> distCache,
                double sCut, double sFill, Func<bool> cancel)
            {
                _g = g; _nx = g.NX; _ny = g.NY;
                _x0 = g.X0; _y0 = g.Y0; _cell = g.CellSize;
                _polyOrigin = polyOrigin; _verts = verts;
                _padNodes = padNodes; _padSet = padSet; _distCache = distCache;
                _sCut = sCut; _sFill = sFill; _cancel = cancel;
            }

            double GetDist(int idx, int i, int j)
            {
                if (_distCache.TryGetValue(idx, out double d))
                    return d;
                var lp = new Vector2d(_x0 + i * _cell - _polyOrigin.x, _y0 + j * _cell - _polyOrigin.y);
                d = DistanceToPolygonBoundary(lp, _verts);
                _distCache[idx] = d;
                return d;
            }

            public EvalResult Evaluate(double h)
            {
                var res = new EvalResult {
                    Elevation = h,
                    BorderI = -1, BorderJ = -1,
                    NoDataI = -1, NoDataJ = -1,
                    MinI = int.MaxValue, MinJ = int.MaxValue,
                    MaxI = int.MinValue, MaxJ = int.MinValue,
                    ModZ = new Dictionary<int, double>(_padNodes.Count * 2)
                };
                if (_cancel()) { res.Cancelled = true; return res; }

                int nx = _nx, ny = _ny;
                double[] zArr = _g.Z;
                var cutVisited = new HashSet<int>();
                var fillVisited = new HashSet<int>();
                var cutQueue = new Queue<int>(_padNodes.Count);
                var fillQueue = new Queue<int>(_padNodes.Count);

                for (int k = 0; k < _padNodes.Count; ++k) {
                    int pIdx = _padNodes[k];
                    double z0 = zArr[pIdx];
                    if (h != z0) {
                        int pi = pIdx % nx;
                        int pj = pIdx / nx;
                        res.ModZ[pIdx] = h;
                        UpdateBounds(ref res, pi, pj);
                        if (!res.RunsOffMap && IsBorder(pi, pj, nx, ny)) {
                            res.RunsOffMap = true;
                            res.BorderI = pi; res.BorderJ = pj;
                        }
                        if (!res.HitsNoData && HasNoDataNeighbor(zArr, nx, ny, pi, pj)) {
                            res.HitsNoData = true;
                            res.NoDataI = pi; res.NoDataJ = pj;
                        }
                    }
                    // Every pad node seeds both cut and fill BFS because an adjacent outside node may exceed the slope
                    // cone even when h == z0 at the pad node itself.
                    cutQueue.Enqueue(pIdx);
                    fillQueue.Enqueue(pIdx);
                }

                int polls = 0;
                while (cutQueue.Count > 0) {
                    if ((++polls & 1023) == 0 && _cancel()) { res.Cancelled = true; return res; }
                    int uIdx = cutQueue.Dequeue();
                    int ui = uIdx % nx;
                    int uj = uIdx / nx;
                    for (int dir = 0; dir < 8; ++dir) {
                        int ni = ui + Dx8[dir];
                        int nj = uj + Dy8[dir];
                        if (ni < 0 || ni >= nx || nj < 0 || nj >= ny) continue;
                        int vIdx = ni + nx * nj;
                        if (_padSet.Contains(vIdx)) continue;
                        double zv = zArr[vIdx];
                        if (!HeightGrid.IsData(zv)) {
                            if (!res.HitsNoData && res.ModZ.ContainsKey(uIdx)) {
                                res.HitsNoData = true;
                                res.NoDataI = ui; res.NoDataJ = uj;
                            }
                            continue;
                        }
                        if (cutVisited.Contains(vIdx)) continue;
                        double zCut = h + _sCut * GetDist(vIdx, ni, nj);
                        if (zv > zCut) {
                            cutVisited.Add(vIdx);
                            res.ModZ[vIdx] = zCut;
                            UpdateBounds(ref res, ni, nj);
                            if (!res.RunsOffMap && IsBorder(ni, nj, nx, ny)) {
                                res.RunsOffMap = true;
                                res.BorderI = ni; res.BorderJ = nj;
                            }
                            cutQueue.Enqueue(vIdx);
                        }
                    }
                }

                while (fillQueue.Count > 0) {
                    if ((++polls & 1023) == 0 && _cancel()) { res.Cancelled = true; return res; }
                    int uIdx = fillQueue.Dequeue();
                    int ui = uIdx % nx;
                    int uj = uIdx / nx;
                    for (int dir = 0; dir < 8; ++dir) {
                        int ni = ui + Dx8[dir];
                        int nj = uj + Dy8[dir];
                        if (ni < 0 || ni >= nx || nj < 0 || nj >= ny) continue;
                        int vIdx = ni + nx * nj;
                        if (_padSet.Contains(vIdx)) continue;
                        double zv = zArr[vIdx];
                        if (!HeightGrid.IsData(zv)) {
                            if (!res.HitsNoData && res.ModZ.ContainsKey(uIdx)) {
                                res.HitsNoData = true;
                                res.NoDataI = ui; res.NoDataJ = uj;
                            }
                            continue;
                        }
                        if (fillVisited.Contains(vIdx)) continue;
                        double zFill = h - _sFill * GetDist(vIdx, ni, nj);
                        if (zv < zFill) {
                            fillVisited.Add(vIdx);
                            res.ModZ[vIdx] = zFill;
                            UpdateBounds(ref res, ni, nj);
                            if (!res.RunsOffMap && IsBorder(ni, nj, nx, ny)) {
                                res.RunsOffMap = true;
                                res.BorderI = ni; res.BorderJ = nj;
                            }
                            fillQueue.Enqueue(vIdx);
                        }
                    }
                }

                if (res.ModZ.Count == 0)
                    return res;

                // Exact cancellation-free volume integration over HeightGrid's fixed (i,j)-(i+1,j+1) diagonal.
                double triArea = 0.5 * _cell * _cell;
                double cutSum = 0.0, fillSum = 0.0;
                int cMinI = Math.Max(0, res.MinI - 1);
                int cMaxI = Math.Min(nx - 2, res.MaxI);
                int cMinJ = Math.Max(0, res.MinJ - 1);
                int cMaxJ = Math.Min(ny - 2, res.MaxJ);

                for (int cj = cMinJ; cj <= cMaxJ; ++cj) {
                    int row0 = nx * cj;
                    int row1 = row0 + nx;
                    for (int ci = cMinI; ci <= cMaxI; ++ci) {
                        int k00 = ci + row0, k10 = k00 + 1, k01 = ci + row1, k11 = k01 + 1;
                        double z00 = zArr[k00], z10 = zArr[k10], z11 = zArr[k11], z01 = zArr[k01];
                        if (!HeightGrid.IsData(z00) || !HeightGrid.IsData(z10) || !HeightGrid.IsData(z11) || !HeightGrid.IsData(z01))
                            continue;
                        double d00 = res.ModZ.TryGetValue(k00, out double m00) ? m00 - z00 : 0.0;
                        double d10 = res.ModZ.TryGetValue(k10, out double m10) ? m10 - z10 : 0.0;
                        double d11 = res.ModZ.TryGetValue(k11, out double m11) ? m11 - z11 : 0.0;
                        double d01 = res.ModZ.TryGetValue(k01, out double m01) ? m01 - z01 : 0.0;
                        if (d00 == 0.0 && d10 == 0.0 && d11 == 0.0 && d01 == 0.0)
                            continue;
                        AccumulateTriangleVolume(d00, d10, d11, triArea, ref cutSum, ref fillSum);
                        AccumulateTriangleVolume(d00, d11, d01, triArea, ref cutSum, ref fillSum);
                    }
                }

                res.CutVolume = cutSum;
                res.FillVolume = fillSum;
                return res;
            }

            static void UpdateBounds(ref EvalResult res, int i, int j)
            {
                if (i < res.MinI) res.MinI = i;
                if (i > res.MaxI) res.MaxI = i;
                if (j < res.MinJ) res.MinJ = j;
                if (j > res.MaxJ) res.MaxJ = j;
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

        static double DistanceToPolygonBoundary(Vector2d p, Vector2d[] verts)
        {
            double best = double.PositiveInfinity;
            int n = verts.Length;
            for (int i = 0; i < n; ++i) {
                Vector2d a = verts[i];
                Vector2d b = verts[(i + 1) % n];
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
                double d = Math.Sqrt(dx * dx + dy * dy) / inv;
                if (d < best) best = d;
            }
            return best;
        }

        // Exact Dan Sunday winding number test in local coordinates using ExactPredicates.Orient2d.
        static int PointInPolygonExact(Vector2d p, Vector2d[] verts)
        {
            int wn = 0;
            int n = verts.Length;
            for (int i = 0; i < n; ++i) {
                Vector2d a = verts[i];
                Vector2d b = verts[(i + 1) % n];
                if (a.y <= p.y) {
                    if (b.y > p.y && ExactPredicates.Orient2d(a, b, p) > 0)
                        wn++;
                } else {
                    if (b.y <= p.y && ExactPredicates.Orient2d(a, b, p) < 0)
                        wn--;
                }
            }
            return wn;
        }

        static bool HasSelfIntersectionExact(Vector2d[] verts)
        {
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
            for (int a = 0; a < n; ++a) {
                int aNext = (a + 1) % n;
                for (int b = a + 2; b < n; ++b) {
                    if (a == 0 && b == n - 1) continue; // adjacent wrap-around pair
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
