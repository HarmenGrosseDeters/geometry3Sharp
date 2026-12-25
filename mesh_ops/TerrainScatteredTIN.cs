// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;
using g3;

namespace gs
{
    /// <summary> How <see cref="TerrainScatteredTIN"/> resolves multiple finite input points with identical (x, y) coordinates. </summary>
    public enum DuplicateHeightMode
    {
        /// <summary> Arithmetic mean of the heights (minimizes worst-case deviation to the duplicates, at most half the spread). </summary>
        Mean = 0,
        /// <summary> Height of the first input point with those (x, y) coordinates. </summary>
        First = 1,
        /// <summary> Lowest height (useful for ground-surface filtering where spikes sit above ground). </summary>
        Min = 2,
        /// <summary> Highest height. </summary>
        Max = 3
    }

    public enum TerrainScatteredTINStatus
    {
        Ok = 0,
        /// <summary> Null input, negative or non-finite MaxError, unknown DuplicateMode, or MaxVertices &lt; 3. </summary>
        InvalidInput,
        /// <summary> Fewer than 3 unique finite input points. </summary>
        TooFewPoints,
        /// <summary> All unique finite input points are collinear (zero 2D area). </summary>
        CollinearPoints,
        /// <summary> Stopped early at MaxVertices; Result is valid and AchievedError reports the remaining error. </summary>
        VertexLimitReached,
        Cancelled,
        /// <summary> Unexpected internal triangulation or error-bound failure. </summary>
        TriangulationFailed,
        /// <summary> Breaklines meet at one place with heights that differ by more than MaxError; all such places are in <see cref="TerrainScatteredTIN.ContradictingPlaces"/>, Result is null. </summary>
        ContradictingLines,
        /// <summary> The outline and the holes leave no part of the area of the points; Result is null. </summary>
        EmptyDomain
    }

    /// <summary>
    /// Scattered-point terrain TIN with a guaranteed vertical height error against one representative height per unique (x, y)
    /// input position (issue #2973). When exact (x, y) duplicates have different heights, no height field can satisfy all of them
    /// simultaneously; <see cref="RawMaxErrorMet"/> reports whether the raw input points still meet <see cref="MaxError"/> and
    /// <see cref="RawAchievedError"/> reports the conservative upper bound across all raw finite input points.
    /// Unlike <see cref="TerrainGreedyTIN"/> and <see cref="TerrainGridTin"/>, input points are not snapped to a height grid:
    /// the triangulation is built directly in the input (x, y) coordinates on top of the exact 2D Delaunay kernel
    /// (<see cref="DelaunayKernel2"/>, using exact <see cref="ExactPredicates.Orient2d"/> and <see cref="ExactPredicates.InCircle"/>).
    /// </summary>
    /// <remarks>
    /// <para>Method: sequential greedy insertion (Garland and Heckbert 1995; Heckbert and Garland 1997) initialized from the exact
    /// 2D convex hull of the unique (x, y) points (Andrew's monotone chain with exact <c>Orient2d</c>). Unassigned points are stored
    /// in per-triangle linked lists with an indexed binary max-heap of worst vertical error per triangle. Each step inserts the point
    /// with the largest vertical distance from its containing triangle, legalizes with exact Lawson flips, and redistributes only the
    /// points of the triangles rewritten by that insertion (<see cref="DelaunayKernel2.Dirty"/>).</para>
    /// <para>Error guarantee: double-precision plane evaluation is guarded by a conservative Higham rounding bound and a subnormal-safe
    /// floor; whenever a point's error interval straddles <see cref="MaxError"/>, a product underflows, or a triangle determinant is
    /// ill-conditioned, |z_TIN(x, y) - z| &lt;= MaxError is decided exactly with arbitrary-precision integer arithmetic
    /// (<see cref="BigInteger"/>) over the exact IEEE 754 binary64 values. <see cref="AchievedError"/> is an upper bound of the
    /// maximum vertical error over all unique representative points; <see cref="RawAchievedError"/> also accounts for vertical spread
    /// among exact (x, y) duplicates (<see cref="MaxDuplicateSpread"/>).</para>
    /// <para>Unfiltered scans: if point noise or outliers exceed <see cref="MaxError"/>, an exact L_inf guarantee inserts almost every
    /// point (up to ~2n triangles). Set <see cref="MaxVertices"/> to bound output size on unfiltered data, or filter ground returns
    /// first. Setting <see cref="MaxError"/> below the noise floor makes the result both larger and worse against the true surface.</para>
    /// <para>Deterministic and exact under power-of-two scalings of (x, y, z, MaxError). Output is a height field (all triangles
    /// counter-clockwise from above, no XY overlap) covering the exact convex hull of the finite input points.</para>
    /// </remarks>
    public partial class TerrainScatteredTIN
    {
        public IReadOnlyList<Vector3d> Points;

        /// <summary> Maximum allowed vertical distance |z_TIN(x, y) - z_rep| from every unique input point (0 = exact height interpolation of all unique points; coplanar/collinear points with zero error are omitted). On noisy unfiltered scans, set <see cref="MaxVertices"/> or filter ground returns first.
        /// It bounds the height at the points, not along the border: an edge on the convex hull can run straight past points that lie less than their
        /// rounding behind it (the outer row of a grid that is not parallel to the axes) and be many times MaxError off them, although
        /// <see cref="MaxErrorMet"/> is true (#4108). </summary>
        public double MaxError = 0.1;

        /// <summary> Optional cap on total output vertices (stops early with <see cref="TerrainScatteredTINStatus.VertexLimitReached"/> if error remains above MaxError; strict convex-hull corners are always kept to preserve coverage). No cap by default. </summary>
        public int MaxVertices = int.MaxValue;

        /// <summary> How exact (x, y) duplicates (with -0.0 normalized to +0.0) are collapsed to a single representative height. </summary>
        public DuplicateHeightMode DuplicateMode = DuplicateHeightMode.Mean;

        /// <summary> Optional cooperative cancellation predicate. </summary>
        public Func<bool> CancelF = () => false;

        // outputs
        public TerrainScatteredTINStatus Status { get; private set; }
        public string Message { get; private set; } = "";
        /// <summary> Output height-field mesh in the caller's coordinates (CCW from above). Null on fatal failure or cancellation. </summary>
        public DMesh3 Result { get; private set; }
        /// <summary> Conservative upper bound of max |z_TIN(x, y) - z_rep| over all unique finite (x, y) points (includes <see cref="RoundingMargin"/>). </summary>
        public double AchievedError { get; private set; }
        /// <summary> Conservative upper bound of max |z_TIN(x, y) - z| over all finite input points within <see cref="DelaunayMesh2.CoordinateLimit"/>, including vertical spread of exact (x, y) duplicates. </summary>
        public double RawAchievedError { get; private set; }
        /// <summary> Conservative floating-point rounding margin included in <see cref="AchievedError"/>. </summary>
        public double RoundingMargin { get; private set; }
        /// <summary> True iff <see cref="Status"/> is <see cref="TerrainScatteredTINStatus.Ok"/> and every unique representative point meets <see cref="MaxError"/>. </summary>
        public bool MaxErrorMet { get; private set; }
        /// <summary> True iff <see cref="MaxErrorMet"/> is true and every kept raw finite input point (including exact (x, y) duplicates with different heights) meets <see cref="MaxError"/> on the safe side. </summary>
        public bool RawMaxErrorMet { get; private set; }
        /// <summary> Input points skipped because a coordinate was non-finite or exceeded <see cref="DelaunayMesh2.CoordinateLimit"/>. </summary>
        public int SkippedNonFiniteCount { get; private set; }
        /// <summary> Extra finite input points whose (x, y) matched an earlier point exactly (-0.0 equals +0.0). </summary>
        public int DuplicateCount { get; private set; }
        /// <summary> Conservative upper bound on the largest (z_max - z_min) among exact (x, y) duplicate groups (0 if there are none). </summary>
        public double MaxDuplicateSpread { get; private set; }
        /// <summary> Number of strict convex-hull corner vertices used to seed the triangulation. </summary>
        public int HullVertexCount { get; private set; }
        /// <summary> Number of interior (or hull-edge) points inserted during error-driven refinement. </summary>
        public int InsertedInteriorCount { get; private set; }

        const double UnitRoundoff = 1.1102230246251565e-16; // 2^-53
        // Floor above which 64 * UnitRoundoff * x remains a normal IEEE 754 binary64 value (min normal ~ 2.225e-308).
        const double SubnormalSafeFloor = 1e-290;

        public TerrainScatteredTIN()
        {
        }

        public TerrainScatteredTIN(IReadOnlyList<Vector3d> points)
        {
            Points = points;
        }

        public bool Compute()
        {
            ResetOutputs();
            if (Points == null)
                return Fail(TerrainScatteredTINStatus.InvalidInput, "Points is null");
            if (double.IsNaN(MaxError) || double.IsInfinity(MaxError) || MaxError < 0)
                return Fail(TerrainScatteredTINStatus.InvalidInput, "MaxError must be finite and non-negative");
            if (MaxVertices < 3)
                return Fail(TerrainScatteredTINStatus.InvalidInput, "MaxVertices must be at least 3");
            if (DuplicateMode != DuplicateHeightMode.Mean && DuplicateMode != DuplicateHeightMode.First
                && DuplicateMode != DuplicateHeightMode.Min && DuplicateMode != DuplicateHeightMode.Max)
                return Fail(TerrainScatteredTINStatus.InvalidInput, "Unknown DuplicateMode: " + DuplicateMode);

            if (!CheckConstraintInput(out string constraintProblem))
                return Fail(TerrainScatteredTINStatus.InvalidInput, constraintProblem);

            Func<bool> cancel = CancelF ?? (() => false);
            bool constrained = HasConstraints;
            if (!LoadPoints(cancel, constrained, out Cloud cloud)) return false;
            if (constrained) return ComputeConstrained(cloud, cancel);

            if (!ScanHull(cloud, cancel, out int[] hull)) return false;
            if (!Renumber(cloud, hull, cancel)) return false;
            var run = new Refinement(cloud, cancel, MaxError, MaxVertices);
            if (!run.Seed(hull) || !run.AssignPoints(null, null) || !run.EvaluateAll() || !run.Refine())
                return Fail(run.FailStatus, run.FailMessage);
            bool[] used = null;
            try {
                if (!run.HitLimit) {
                    if (!FixHullSides(run, MaxError, BorderDepth * MeanSpacing(cloud, hull), new List<int>(), out bool changed)) return Fail(run.FailStatus, run.FailMessage);
                    if (changed) used = run.VerticesInDomain();
                }
            } catch (InvalidOperationException ex) {
                return Fail(TerrainScatteredTINStatus.TriangulationFailed, ex.Message);
            }
            var bound = new Bound();
            if (!run.FinalBound(ref bound, used))
                return Fail(run.FailStatus, run.FailMessage);
            return Finish(run, bound, null);
        }

        /// <summary> the unique input points (sorted by x, y, or in Hilbert order after <see cref="Renumber"/>) with their duplicates' heights </summary>
        sealed class Cloud
        {
            public double[] X, Y, Z, HalfSpread, ZMin, ZMax;
            public int Count;
            /// <summary> per point its rank in the sorted order (the tie-break), null while the points are still in that order </summary>
            public int[] Rank;
            /// <summary> the input points in sorted order, and per rank the first of its group (kept only with breaklines or rings) </summary>
            public RawPoint[] Raw;
            public int[] GroupStart;

            int RankOf(int u) => Rank != null ? Rank[u] : u;
            public int GroupSize(int u) { int r = RankOf(u); return GroupStart[r + 1] - GroupStart[r]; }
            /// <summary> the lowest input index at this position </summary>
            public int FirstInput(int u) => Raw[GroupStart[RankOf(u)]].InputIndex;
        }

        // The mean distance of the points (the side of a square with the area that the hull has per point), or the width of the hull if that is less.
        static double MeanSpacing(Cloud cloud, int[] hull)
        {
            double area = 0, around = 0, x0 = cloud.X[hull[0]], y0 = cloud.Y[hull[0]];
            for (int i = 0; i < hull.Length; ++i) {
                int p = hull[i], q = hull[i + 1 < hull.Length ? i + 1 : 0];
                double dx = cloud.X[q] - cloud.X[p], dy = cloud.Y[q] - cloud.Y[p];
                area += 0.5 * ((cloud.X[p] - x0) * (cloud.Y[q] - y0) - (cloud.Y[p] - y0) * (cloud.X[q] - x0));
                around += Math.Sqrt(dx * dx + dy * dy);
            }
            return Math.Min(Math.Sqrt(Math.Max(0, area) / cloud.Count), 2 * area / around);
        }

        bool LoadPoints(Func<bool> cancel, bool keepGroups, out Cloud cloud)
        {
            cloud = null;
            // 1. Filter finite points within ExactPredicates / DelaunayMesh2 coordinate range.
            int rawCount = Points.Count;
            var filtered = new RawPoint[rawCount];
            int fc = 0;
            int skipped = 0;
            double limit = DelaunayMesh2.CoordinateLimit;
            for (int i = 0; i < rawCount; ++i) {
                if ((i & 65535) == 0 && cancel())
                    return Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
                Vector3d p = Points[i];
                double x = p.x, y = p.y, z = p.z;
                if (!(Math.Abs(x) <= limit) || !(Math.Abs(y) <= limit) || !(Math.Abs(z) <= limit)) {
                    skipped++;
                    continue;
                }
                if (x == 0) x = 0.0;
                if (y == 0) y = 0.0;
                filtered[fc++] = new RawPoint(x, y, z, i);
            }
            SkippedNonFiniteCount = skipped;
            if (fc < 3)
                return Fail(TerrainScatteredTINStatus.TooFewPoints, "fewer than 3 finite input points");

            // 2. Deterministic lexicographic sort by (x, y, inputIndex) and exact (x, y) deduplication.
            Array.Sort(filtered, 0, fc, RawPointComparer.Instance);
            if (cancel())
                return Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");

            var ux = new double[fc];
            var uy = new double[fc];
            var uz = new double[fc];
            var uHalfSpread = new double[fc];
            double[] uZMin = null;
            double[] uZMax = null;
            double[] groupZ = null;
            int[] groupStart = keepGroups ? new int[fc + 1] : null;
            int un = 0;
            int dups = 0;
            double maxSpread = 0;

            int gStart = 0;
            while (gStart < fc) {
                if ((gStart & 65535) == 0 && cancel())
                    return Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
                double gx = filtered[gStart].X, gy = filtered[gStart].Y;
                int gEnd = gStart + 1;
                while (gEnd < fc && filtered[gEnd].X == gx && filtered[gEnd].Y == gy)
                    gEnd++;
                int gLen = gEnd - gStart;
                double z0 = filtered[gStart].Z;
                double zMin = z0, zMax = z0;
                double zRep = z0;
                if (gLen > 1) {
                    dups += gLen - 1;
                    for (int k = gStart + 1; k < gEnd; ++k) {
                        double zk = filtered[k].Z;
                        if (zk < zMin) zMin = zk;
                        if (zk > zMax) zMax = zk;
                    }
                    double zBound = Math.Max(Math.Abs(zMin), Math.Abs(zMax));
                    double spreadSlack = zBound < SubnormalSafeFloor ? 0.0 : 4.0 * UnitRoundoff * zBound;
                    double spread = zMax - zMin;
                    double spreadUb = spread > 0 ? (zBound < SubnormalSafeFloor ? spread : spread + spreadSlack) : 0.0;
                    if (spreadUb > maxSpread) maxSpread = spreadUb;
                    switch (DuplicateMode) {
                        case DuplicateHeightMode.Mean: {
                            // Sort heights for input-order-independent summation, anchored at zMin.
                            if (groupZ == null || groupZ.Length < gLen) groupZ = new double[Math.Max(gLen, 16)];
                            for (int k = 0; k < gLen; ++k) groupZ[k] = filtered[gStart + k].Z;
                            Array.Sort(groupZ, 0, gLen);
                            double deltaSum = 0;
                            for (int k = 1; k < gLen; ++k) deltaSum += groupZ[k] - zMin;
                            zRep = zMin + deltaSum / gLen;
                            break;
                        }
                        case DuplicateHeightMode.First: zRep = z0; break;
                        case DuplicateHeightMode.Min: zRep = zMin; break;
                        case DuplicateHeightMode.Max: zRep = zMax; break;
                    }
                    double hs = Math.Max(Math.Abs(zMax - zRep), Math.Abs(zRep - zMin));
                    double hsUb = hs > 0 ? (zBound < SubnormalSafeFloor ? hs : hs + spreadSlack) : 0.0;
                    uHalfSpread[un] = hsUb;
                    if (hs > 0) {
                        if (uZMin == null) {
                            uZMin = new double[fc];
                            uZMax = new double[fc];
                        }
                        uZMin[un] = zMin;
                        uZMax[un] = zMax;
                    }
                }
                ux[un] = gx;
                uy[un] = gy;
                uz[un] = zRep;
                if (groupStart != null) groupStart[un] = gStart;
                un++;
                gStart = gEnd;
            }
            DuplicateCount = dups;
            MaxDuplicateSpread = maxSpread;

            if (un < 3)
                return Fail(TerrainScatteredTINStatus.TooFewPoints, "fewer than 3 unique (x, y) points");

            if (groupStart != null) groupStart[un] = fc;
            cloud = new Cloud {
                X = ux, Y = uy, Z = uz, HalfSpread = uHalfSpread, ZMin = uZMin, ZMax = uZMax, Count = un,
                Raw = keepGroups ? filtered : null, GroupStart = groupStart
            };
            return true;
        }

        // Exact 2D convex hull (strict corners, CCW) of the unique points via Andrew's monotone chain with ExactPredicates.Orient2d.
        bool ScanHull(Cloud cloud, Func<bool> cancel, out int[] hull)
        {
            hull = ComputeConvexHullStrict(cloud.X, cloud.Y, cloud.Count, cancel, out bool hullCancelled);
            if (hullCancelled)
                return Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
            if (hull.Length < 3)
                return Fail(TerrainScatteredTINStatus.CollinearPoints, "all unique points are collinear");
            HullVertexCount = hull.Length;
            if (cancel())
                return Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
            return true;
        }

        // Renumber unique points along a 16-bit-per-axis Hilbert curve derived from their bounding box
        // (2^k scale-invariant) for 2D memory locality during greedy refinement. Break ties by rank
        // to preserve the pre-Hilbert lexicographic tie-breaking order.
        bool Renumber(Cloud cloud, int[] hull, Func<bool> cancel)
        {
            cloud.Rank = RenumberHilbert(ref cloud.X, ref cloud.Y, ref cloud.Z, ref cloud.HalfSpread, ref cloud.ZMin, ref cloud.ZMax, cloud.Count, hull, cancel, out bool cancelled);
            return !cancelled || Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
        }

        // Builds the mesh, sets the outputs and the status; lines is null without breaklines and rings.
        bool Finish(Refinement run, in Bound bound, LineRun lines)
        {
            Cloud cloud = run.Cloud;
            // Defense-in-depth check: with the gx/gy ProdUnderflow guards in BuildTriCache, this check
            // is no longer reachable by any known input.
            if (!run.HitLimit && (bound.Violated || !IsFinite(bound.MaxError)))
                return Fail(TerrainScatteredTINStatus.TriangulationFailed,
                    "internal error-bound violation: achieved error " + bound.MaxError + " exceeds MaxError " + MaxError);

            // Build DMesh3 via bulk edge structure (exact same vertex/triangle/edge order as AppendVertex + AppendTriangle).
            DMesh3 mesh = BuildDMesh3Bulk(run.Kernel, run.State.KToU, cloud.X, cloud.Y, cloud.Z, out int[] kvToMesh);
            if (mesh == null)
                return Fail(TerrainScatteredTINStatus.TriangulationFailed, "vertex exceeds DMesh3 valence limit (32766 triangles)");
            if (lines != null && !lines.SetResults(this, run, mesh, kvToMesh))
                return Fail(TerrainScatteredTINStatus.TriangulationFailed, "a breakline piece is no edge of the result");

            Result = mesh;
            InsertedInteriorCount = run.Inserted;
            AchievedError = bound.MaxError;
            RawAchievedError = bound.MaxRawError;
            RoundingMargin = bound.MaxMargin;

            string skipNote = SkippedNonFiniteCount > 0
                ? "Skipped " + SkippedNonFiniteCount + " input point(s) (non-finite or outside coordinate limit " + DelaunayMesh2.CoordinateLimit + ")."
                : "";
            if (lines != null && lines.Note.Length > 0)
                skipNote = skipNote.Length > 0 ? lines.Note + " " + skipNote : lines.Note;

            if (run.HitLimit) {
                Status = TerrainScatteredTINStatus.VertexLimitReached;
                string limMsg = run.TotalVertices > MaxVertices
                    ? "MaxVertices (" + MaxVertices + ") is below " + (lines == null && HullVertexCount > MaxVertices
                        ? "HullVertexCount (" + HullVertexCount + "); hull corners are kept to preserve coverage; achieved error "
                        : "the " + run.TotalVertices + " vertices of " + (lines == null ? "the points inserted before the border and the border" : "the hull, the breaklines, the rings and the points inserted before the rings") + "; these are kept; achieved error ")
                        + bound.MaxError + (bound.MaxError > MaxError ? " exceeds MaxError " : ", MaxError ") + MaxError
                    : "MaxVertices reached (" + run.TotalVertices + "); achieved error " + bound.MaxError + " exceeds MaxError " + MaxError;
                Message = skipNote.Length > 0 ? limMsg + " " + skipNote : limMsg;
                MaxErrorMet = false;
                RawMaxErrorMet = false;
                return false;
            }

            Status = TerrainScatteredTINStatus.Ok;
            MaxErrorMet = lines == null || lines.Conflicts.Count == 0;
            bool rawMet = !bound.DuplicateOverMax;
            RawMaxErrorMet = MaxErrorMet && rawMet;
            if (!rawMet) {
                string dupMsg = "Exact (x, y) duplicates have different heights (DuplicateCount=" + DuplicateCount
                    + ", MaxDuplicateSpread=" + MaxDuplicateSpread + "); " + (MaxErrorMet ? "unique representative points meet MaxError ("
                    + MaxError + "), but " : "") + "some of these duplicates exceed " + (MaxErrorMet ? "it" : "MaxError (" + MaxError + ")") + " (raw input points are at most " + bound.MaxRawError + " away).";
                Message = skipNote.Length > 0 ? dupMsg + " " + skipNote : dupMsg;
            } else {
                Message = skipNote;
            }
            return true;
        }
        static DMesh3 BuildDMesh3Bulk(DelaunayKernel2 kernel, int[] kToU, double[] ux, double[] uy, double[] uz, out int[] kvToMesh)
        {
            int[] kV = kernel.V;
            int[] kH = kernel.H;
            int triSlots = kernel.TriangleSlots;
            int kVertCount = kernel.VertexCount;

            int nt = 0;
            for (int t = 0; t < triSlots; ++t) {
                if (InDomain(kernel, t)) nt++;
            }
            kvToMesh = new int[kVertCount];
            for (int i = 0; i < kVertCount; ++i) kvToMesh[i] = -1;
            if (nt == 0) return new DMesh3(MeshComponents.None);

            var tris = new int[3 * nt];
            var realTriOfSlot = new int[triSlots];
            for (int i = 0; i < triSlots; ++i) realTriOfSlot[i] = -1;

            var posList = new double[3 * Math.Max(4, kVertCount)];
            int nv = 0;
            int ti = 0;
            for (int t = 0; t < triSlots; ++t) {
                if (!InDomain(kernel, t)) continue;
                realTriOfSlot[t] = ti;
                int b = 3 * t, tb = 3 * ti;
                for (int k = 0; k < 3; ++k) {
                    int kv = kV[b + k];
                    int mv = kvToMesh[kv];
                    if (mv < 0) {
                        int u = kToU[kv];
                        mv = nv++;
                        kvToMesh[kv] = mv;
                        int pb = 3 * mv;
                        if (pb + 2 >= posList.Length) Array.Resize(ref posList, posList.Length * 2);
                        posList[pb] = ux[u];
                        posList[pb + 1] = uy[u];
                        posList[pb + 2] = uz[u];
                    }
                    tris[tb + k] = mv;
                }
                ti++;
            }

            var positions = posList.Length == 3 * nv ? posList : new double[3 * nv];
            if (positions != posList) Array.Copy(posList, positions, 3 * nv);

            // Number edges in first-seen (triangle, corner) order, matching DMesh3.AppendTriangle.
            // Planar bound: 2 * ne = 3 * nt + boundaryEdges, with boundaryEdges <= kVertCount.
            var edgeOfHe = new int[3 * triSlots];
            for (int i = 0; i < edgeOfHe.Length; ++i) edgeOfHe[i] = -1;
            int neBound = (int)Math.Min((long)3 * nt, ((long)3 * nt + kVertCount) / 2 + 1);
            var edgesBuf = new int[4 * Math.Max(3, neBound)];
            var triEdges = new int[3 * nt];
            var deg = new int[nv];
            int ne = 0;

            ti = 0;
            for (int t = 0; t < triSlots; ++t) {
                if (realTriOfSlot[t] < 0) continue;
                int b = 3 * t, tb = 3 * ti;
                for (int k = 0; k < 3; ++k) {
                    int he = b + k;
                    int twin = kH[he];
                    int eid = (twin >= 0 && twin < edgeOfHe.Length) ? edgeOfHe[twin] : -1;
                    if (eid >= 0) {
                        edgesBuf[4 * eid + 3] = ti;
                    } else {
                        eid = ne++;
                        int eb = 4 * eid;
                        if (eb + 3 >= edgesBuf.Length) Array.Resize(ref edgesBuf, edgesBuf.Length * 2);
                        int a = tris[tb + k];
                        int c = tris[tb + (k == 2 ? 0 : k + 1)];
                        edgesBuf[eb] = a < c ? a : c;
                        edgesBuf[eb + 1] = a < c ? c : a;
                        edgesBuf[eb + 2] = ti;
                        edgesBuf[eb + 3] = DMesh3.InvalidID;
                        deg[a]++;
                        deg[c]++;
                    }
                    edgeOfHe[he] = eid;
                    triEdges[tb + k] = eid;
                }
                ti++;
            }

            var edges = edgesBuf.Length == 4 * ne ? edgesBuf : new int[4 * ne];
            if (edges != edgesBuf) Array.Copy(edgesBuf, edges, 4 * ne);

            var vBegin = new int[nv + 1];
            for (int v = 0; v < nv; ++v) vBegin[v + 1] = vBegin[v] + deg[v];
            var cursor = new int[nv];
            Array.Copy(vBegin, cursor, nv);
            var vEdges = new int[vBegin[nv]];
            for (int eid = 0; eid < ne; ++eid) {
                int a = edges[4 * eid];
                int c = edges[4 * eid + 1];
                vEdges[cursor[a]++] = eid;
                vEdges[cursor[c]++] = eid;
            }

            DMesh3 mesh = DMesh3.FromEdgeStructure(positions, tris, edges, triEdges, vBegin, vEdges);
            if (mesh == null) return null;
            mesh.DiscardVertexNormals();
            return mesh;
        }

        void ResetOutputs()
        {
            Status = TerrainScatteredTINStatus.Ok;
            Message = "";
            Result = null;
            AchievedError = double.NaN;
            RawAchievedError = double.NaN;
            RoundingMargin = double.NaN;
            MaxErrorMet = false;
            RawMaxErrorMet = false;
            SkippedNonFiniteCount = 0;
            DuplicateCount = 0;
            MaxDuplicateSpread = 0;
            HullVertexCount = 0;
            InsertedInteriorCount = 0;
            ResetLineOutputs();
        }

        bool Fail(TerrainScatteredTINStatus status, string message)
        {
            Status = status;
            Message = message;
            Result = null;
            MaxErrorMet = false;
            RawMaxErrorMet = false;
            return false;
        }

        readonly struct RawPoint
        {
            public readonly double X, Y, Z;
            public readonly int InputIndex;
            public RawPoint(double x, double y, double z, int idx) { X = x; Y = y; Z = z; InputIndex = idx; }
        }

        sealed class RawPointComparer : IComparer<RawPoint>
        {
            public static readonly RawPointComparer Instance = new RawPointComparer();
            public int Compare(RawPoint a, RawPoint b)
            {
                int c = a.X.CompareTo(b.X);
                if (c != 0) return c;
                c = a.Y.CompareTo(b.Y);
                if (c != 0) return c;
                return a.InputIndex.CompareTo(b.InputIndex);
            }
        }

        // Andrew's monotone chain with exact Orient2d on (x, y)-sorted unique points.
        static int[] ComputeConvexHullStrict(double[] x, double[] y, int n, Func<bool> cancel, out bool cancelled)
        {
            cancelled = false;
            var lower = new List<int>(64);
            for (int i = 0; i < n; ++i) {
                if ((i & 16383) == 0 && cancel()) { cancelled = true; return Array.Empty<int>(); }
                var pi = new Vector2d(x[i], y[i]);
                while (lower.Count >= 2) {
                    int a = lower[lower.Count - 2], b = lower[lower.Count - 1];
                    if (ExactPredicates.Orient2d(new Vector2d(x[a], y[a]), new Vector2d(x[b], y[b]), pi) <= 0)
                        lower.RemoveAt(lower.Count - 1);
                    else
                        break;
                }
                lower.Add(i);
            }
            var upper = new List<int>(64);
            for (int i = n - 1; i >= 0; --i) {
                if ((i & 16383) == 0 && cancel()) { cancelled = true; return Array.Empty<int>(); }
                var pi = new Vector2d(x[i], y[i]);
                while (upper.Count >= 2) {
                    int a = upper[upper.Count - 2], b = upper[upper.Count - 1];
                    if (ExactPredicates.Orient2d(new Vector2d(x[a], y[a]), new Vector2d(x[b], y[b]), pi) <= 0)
                        upper.RemoveAt(upper.Count - 1);
                    else
                        break;
                }
                upper.Add(i);
            }
            if (lower.Count == 0 || upper.Count == 0) return Array.Empty<int>();
            lower.RemoveAt(lower.Count - 1);
            upper.RemoveAt(upper.Count - 1);
            lower.AddRange(upper);
            return lower.ToArray();
        }

        readonly struct HilbertEntry
        {
            public readonly uint Key;
            public readonly int OldIdx;
            public HilbertEntry(uint key, int oldIdx) { Key = key; OldIdx = oldIdx; }
        }

        sealed class HilbertEntryComparer : IComparer<HilbertEntry>
        {
            public static readonly HilbertEntryComparer Instance = new HilbertEntryComparer();
            public int Compare(HilbertEntry a, HilbertEntry b)
            {
                int c = a.Key.CompareTo(b.Key);
                return c != 0 ? c : a.OldIdx.CompareTo(b.OldIdx);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static uint HilbertKey(uint x, uint y)
        {
            uint d = 0;
            for (uint s = 1u << 15; s > 0; s >>= 1) {
                uint rx = (x & s) != 0 ? 1u : 0u;
                uint ry = (y & s) != 0 ? 1u : 0u;
                d += s * s * ((3u * rx) ^ ry);
                if (ry == 0u) {
                    if (rx == 1u) { x = ~x; y = ~y; }
                    uint tmp = x; x = y; y = tmp;
                }
            }
            return d;
        }

        static int[] RenumberHilbert(
            ref double[] ux, ref double[] uy, ref double[] uz,
            ref double[] uHalfSpread, ref double[] uZMin, ref double[] uZMax,
            int un, int[] hull, Func<bool> cancel, out bool cancelled)
        {
            cancelled = false;
            if (un < 256) return null;

            double minX = ux[0], maxX = ux[0], minY = uy[0], maxY = uy[0];
            for (int i = 1; i < un; ++i) {
                double x = ux[i], y = uy[i];
                if (x < minX) minX = x; else if (x > maxX) maxX = x;
                if (y < minY) minY = y; else if (y > maxY) maxY = y;
            }
            double span = Math.Max(maxX - minX, maxY - minY);
            if (!IsFinite(span) || span <= 0) return null;

            double invSpan = 65535.0 / span;
            var entries = new HilbertEntry[un];
            for (int i = 0; i < un; ++i) {
                if ((i & 32767) == 0 && cancel()) { cancelled = true; return null; }
                double fx = (ux[i] - minX) * invSpan;
                double fy = (uy[i] - minY) * invSpan;
                uint hx = fx <= 0 ? 0u : (fx >= 65535.0 ? 65535u : (uint)fx);
                uint hy = fy <= 0 ? 0u : (fy >= 65535.0 ? 65535u : (uint)fy);
                entries[i] = new HilbertEntry(HilbertKey(hx, hy), i);
            }
            if (cancel()) { cancelled = true; return null; }
            Array.Sort(entries, 0, un, HilbertEntryComparer.Instance);
            if (cancel()) { cancelled = true; return null; }

            var nux = new double[un];
            var nuy = new double[un];
            var nuz = new double[un];
            var nHs = new double[un];
            double[] nZMin = uZMin != null ? new double[un] : null;
            double[] nZMax = uZMax != null ? new double[un] : null;
            var origRank = new int[un];
            var oldToNew = new int[un];
            for (int i = 0; i < un; ++i) {
                int old = entries[i].OldIdx;
                oldToNew[old] = i;
                origRank[i] = old;
                nux[i] = ux[old];
                nuy[i] = uy[old];
                nuz[i] = uz[old];
                nHs[i] = uHalfSpread[old];
                if (nZMin != null) {
                    nZMin[i] = uZMin[old];
                    nZMax[i] = uZMax[old];
                }
            }
            for (int i = 0; i < hull.Length; ++i)
                hull[i] = oldToNew[hull[i]];

            ux = nux; uy = nuy; uz = nuz; uHalfSpread = nHs;
            uZMin = nZMin; uZMax = nZMax;
            return origRank;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool ContainsClosed(Vector2d[] pts, int[] kV, int t, double px, double py)
        {
            int b = 3 * t;
            var p = new Vector2d(px, py);
            return ExactPredicates.Orient2d(pts[kV[b]], pts[kV[b + 1]], p) >= 0
                && ExactPredicates.Orient2d(pts[kV[b + 1]], pts[kV[b + 2]], p) >= 0
                && ExactPredicates.Orient2d(pts[kV[b + 2]], pts[kV[b]], p) >= 0;
        }

        static int FindContainingRealTriangle(DelaunayKernel2 kernel, double px, double py, Func<bool> cancel, out bool cancelled)
        {
            cancelled = false;
            int[] kV = kernel.V;
            Vector2d[] pts = kernel.Pts;
            for (int t = 0; t < kernel.TriangleSlots; ++t) {
                if ((t & 4095) == 0 && cancel()) { cancelled = true; return -1; }
                if (kernel.IsGhost(t)) continue;
                if (ContainsClosed(pts, kV, t, px, py)) return t;
            }
            return -1;
        }

        static int FindOnEdge(DelaunayKernel2 kernel, int t, double px, double py)
        {
            int b = 3 * t;
            int[] kV = kernel.V;
            Vector2d[] pts = kernel.Pts;
            var p = new Vector2d(px, py);
            for (int k = 0; k < 3; ++k) {
                int e = b + k;
                int u = kV[e], v = kV[k == 2 ? b : e + 1];
                if (ExactPredicates.Orient2d(pts[u], pts[v], p) == 0)
                    return e;
            }
            return -1;
        }

        // Exact O(deg) build + O(log deg) point location inside the CCW star of a newly inserted vertex kv.
        // Zero trig, exact Orient2d + exact dot-sign tie break for antiparallel rays, 100% 2^k scale-invariant.
        sealed class StarFanLocator
        {
            int center;
            Vector2d cPos;
            int[] posV = new int[64];
            int[] posT = new int[64];
            int posCount;
            int[] negV = new int[64];
            int[] negT = new int[64];
            int negCount;
            int inf;
            Vector2d r0;

            public bool Build(DelaunayKernel2 kernel, int kv)
            {
                center = kv;
                inf = kernel.Infinite;
                Vector2d[] pts = kernel.Pts;
                int[] kV = kernel.V;
                cPos = pts[kv];
                posCount = 0;
                negCount = 0;

                // Collect CCW star rays (skipping edges to Infinite; start at the first non-ghost ray if present).
                var rawV = new List<int>(64);
                var rawT = new List<int>(64);
                foreach (int he in kernel.Star(kv)) {
                    int t = he / 3;
                    int b = 3 * t;
                    int r = he - b;
                    int v = kV[r == 2 ? b : he + 1];
                    if (v == inf) continue;
                    rawV.Add(v);
                    rawT.Add(t);
                }
                int m = rawV.Count;
                if (m < 2) return false;

                // Partition into upper half-plane [0, pi) and lower half-plane [pi, 2*pi) relative to r0 = pts[rawV[0]].
                // Because kernel.Star is strictly CCW, pos and neg are each strictly angle-sorted!
                r0 = pts[rawV[0]];
                if (posV.Length < m) { posV = new int[m]; posT = new int[m]; }
                if (negV.Length < m) { negV = new int[m]; negT = new int[m]; }
                posV[posCount] = rawV[0]; posT[posCount] = rawT[0]; posCount++;
                for (int i = 1; i < m; ++i) {
                    int v = rawV[i];
                    int t = rawT[i];
                    Vector2d pv = pts[v];
                    int o = ExactPredicates.Orient2d(cPos, r0, pv);
                    if (o > 0 || (o == 0 && ExactDotPositive(cPos, r0, pv))) {
                        posV[posCount] = v; posT[posCount] = t; posCount++;
                    } else {
                        negV[negCount] = v; negT[negCount] = t; negCount++;
                    }
                }
                return true;
            }

            public int Locate(DelaunayKernel2 kernel, double qx, double qy)
            {
                Vector2d[] pts = kernel.Pts;
                var q = new Vector2d(qx, qy);
                int o0 = ExactPredicates.Orient2d(cPos, r0, q);
                bool inPos = o0 > 0 || (o0 == 0 && ExactDotPositive(cPos, r0, q));
                if (inPos) {
                    int idx = BinarySearchLastLeq(pts, posV, posCount, q);
                    int t = posT[idx];
                    if (t >= 0 && !kernel.IsGhost(t) && ContainsClosed(pts, kernel.V, t, qx, qy))
                        return t;
                } else if (negCount > 0) {
                    int idx = BinarySearchLastLeq(pts, negV, negCount, q);
                    int t = negT[idx];
                    if (t >= 0 && !kernel.IsGhost(t) && ContainsClosed(pts, kernel.V, t, qx, qy))
                        return t;
                } else {
                    int t = posT[posCount - 1];
                    if (t >= 0 && !kernel.IsGhost(t) && ContainsClosed(pts, kernel.V, t, qx, qy))
                        return t;
                }
                return -1;
            }

            int BinarySearchLastLeq(Vector2d[] pts, int[] vs, int count, Vector2d q)
            {
                int lo = 0, hi = count - 1;
                while (lo < hi) {
                    int mid = (lo + hi + 1) >> 1;
                    if (ExactPredicates.Orient2d(cPos, pts[vs[mid]], q) >= 0)
                        lo = mid;
                    else
                        hi = mid - 1;
                }
                return lo;
            }

            // Exact sign of (a - c) . (b - c) > 0 using double filter + BigInteger fallback.
            static bool ExactDotPositive(Vector2d c, Vector2d a, Vector2d b)
            {
                double ax = a.x - c.x, ay = a.y - c.y;
                double bx = b.x - c.x, by = b.y - c.y;
                double p1 = ax * bx, p2 = ay * by;
                double d = p1 + p2;
                double s = Math.Abs(p1) + Math.Abs(p2);
                if (IsFinite(d) && IsFinite(s) && s >= SubnormalSafeFloor && Math.Abs(d) > 16.0 * UnitRoundoff * s)
                    return d > 0;
                DecomposeDouble(a.x, out BigInteger mAx, out int eAx);
                DecomposeDouble(a.y, out BigInteger mAy, out int eAy);
                DecomposeDouble(b.x, out BigInteger mBx, out int eBx);
                DecomposeDouble(b.y, out BigInteger mBy, out int eBy);
                DecomposeDouble(c.x, out BigInteger mCx, out int eCx);
                DecomposeDouble(c.y, out BigInteger mCy, out int eCy);
                int ex = int.MaxValue;
                MinExp(mAx, eAx, ref ex); MinExp(mBx, eBx, ref ex); MinExp(mCx, eCx, ref ex);
                int ey = int.MaxValue;
                MinExp(mAy, eAy, ref ey); MinExp(mBy, eBy, ref ey); MinExp(mCy, eCy, ref ey);
                BigInteger t1 = BigInteger.Zero, t2 = BigInteger.Zero;
                int e1 = 0, e2 = 0;
                if (ex != int.MaxValue) {
                    t1 = (ShiftExact(mAx, eAx, ex) - ShiftExact(mCx, eCx, ex)) * (ShiftExact(mBx, eBx, ex) - ShiftExact(mCx, eCx, ex));
                    e1 = 2 * ex;
                }
                if (ey != int.MaxValue) {
                    t2 = (ShiftExact(mAy, eAy, ey) - ShiftExact(mCy, eCy, ey)) * (ShiftExact(mBy, eBy, ey) - ShiftExact(mCy, eCy, ey));
                    e2 = 2 * ey;
                }
                if (t1.IsZero) return t2.Sign > 0;
                if (t2.IsZero) return t1.Sign > 0;
                if (e1 > e2) t1 <<= (e1 - e2);
                else if (e2 > e1) t2 <<= (e2 - e1);
                return (t1 + t2).Sign > 0;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool ProdUnderflow(double a, double b, double p) =>
            !IsFinite(p) || (a != 0 && b != 0 && !(Math.Abs(p) >= SubnormalSafeFloor));

        // Internal hook for unit tests to verify the cached-plane error formula and margin against exact arithmetic.
        internal static void DebugEvalCached(
            double ax, double ay, double az,
            double bx, double by, double bz,
            double cx, double cy, double cz,
            double px, double py, double pz,
            double maxError,
            out double err, out double margin, out bool usedExactFallback)
        {
            TriCache c = BuildTriCache(0, ax, ay, az, bx, by, bz, cx, cy, cz);
            if (c.ExactFallbackOnly) {
                err = ExactVerticalErrorDouble(ax, ay, az, bx, by, bz, cx, cy, cz, px, py, pz);
                double zScale = Math.Max(Math.Abs(pz), c.ZMag);
                double scale = Math.Max(zScale, err);
                margin = scale < SubnormalSafeFloor ? 0.0 : 4.0 * UnitRoundoff * scale;
                usedExactFallback = true;
                return;
            }
            if (TryEvalCached(in c, px, py, pz, maxError, out err, out margin)) {
                usedExactFallback = false;
                return;
            }
            err = ExactVerticalErrorDouble(ax, ay, az, bx, by, bz, cx, cy, cz, px, py, pz);
            double zAll = Math.Max(Math.Abs(pz), c.ZMag);
            double sc = Math.Max(zAll, err);
            margin = sc < SubnormalSafeFloor ? 0.0 : 4.0 * UnitRoundoff * sc;
            usedExactFallback = true;
        }

        struct TriCache
        {
            public int T;
            public double Ax, Ay, Az, Bx, By, Bz, Cx, Cy, Cz;
            public double Bax, Bay, Cax, Cay;
            public double Gx, Gy, MinX, MaxX, MinY, MaxY;
            public double ZMag, SlopeBound, TriXyAbs;
            public double BaseMargin, SlopeCondFactor;
            public bool ExactFallbackOnly;
        }

        static TriCache BuildTriCache(int t,
            double ax, double ay, double az,
            double bx, double by, double bz,
            double cx, double cy, double cz)
        {
            double bax = bx - ax, bay = by - ay, cax = cx - ax, cay = cy - ay;
            double p1 = bax * cay, p2 = bay * cax;
            double det = p1 - p2;
            double detScale = Math.Abs(p1) + Math.Abs(p2);
            double eLenX = Math.Abs(ax) + Math.Abs(bx) + Math.Abs(cx);
            double eLenY = Math.Abs(ay) + Math.Abs(by) + Math.Abs(cy);
            double detErr = 16.0 * UnitRoundoff * (detScale + eLenX * (Math.Abs(bay) + Math.Abs(cay)) + eLenY * (Math.Abs(bax) + Math.Abs(cax)));
            bool exactOnly = !IsFinite(det) || !IsFinite(detScale) || !IsFinite(detErr)
                || !(detScale >= SubnormalSafeFloor) || !(det > 2.0 * detErr);
            double invDet = exactOnly ? 0 : 1.0 / det;
            double zb = bz - az, zc = cz - az;
            double n1 = zb * cay, n2 = zc * bay, n3 = zc * bax, n4 = zb * cax;
            if (!exactOnly && (ProdUnderflow(zb, cay, n1) || ProdUnderflow(zc, bay, n2)
                || ProdUnderflow(zc, bax, n3) || ProdUnderflow(zb, cax, n4))) {
                exactOnly = true;
            }
            double n12 = n1 - n2, n34 = n3 - n4;
            double gx = exactOnly ? 0 : n12 * invDet;
            double gy = exactOnly ? 0 : n34 * invDet;
            if (!exactOnly && (ProdUnderflow(n12, invDet, gx) || ProdUnderflow(n34, invDet, gy))) {
                exactOnly = true;
                gx = gy = 0;
            }
            double zMag = Math.Max(Math.Abs(az), Math.Max(Math.Abs(bz), Math.Abs(cz)));
            double slope = exactOnly ? 0 : Math.Abs(gx) + Math.Abs(gy);
            double cond = exactOnly ? 0 : detScale / det;
            double baseMargin = exactOnly ? 0 : zMag * cond;
            double slopeCond = exactOnly ? 0 : slope * cond;
            if (!exactOnly && (!IsFinite(invDet) || !IsFinite(gx) || !IsFinite(gy) || !IsFinite(slope)
                || !IsFinite(cond) || !IsFinite(baseMargin) || !IsFinite(slopeCond))) {
                exactOnly = true;
                gx = gy = slope = baseMargin = slopeCond = 0;
            }
            return new TriCache {
                T = t,
                Ax = ax, Ay = ay, Az = az,
                Bx = bx, By = by, Bz = bz,
                Cx = cx, Cy = cy, Cz = cz,
                Bax = bax, Bay = bay, Cax = cax, Cay = cay,
                Gx = gx, Gy = gy,
                MinX = Math.Min(ax, Math.Min(bx, cx)),
                MaxX = Math.Max(ax, Math.Max(bx, cx)),
                MinY = Math.Min(ay, Math.Min(by, cy)),
                MaxY = Math.Max(ay, Math.Max(by, cy)),
                ZMag = zMag, SlopeBound = slope,
                TriXyAbs = Math.Max(Math.Abs(ax), Math.Abs(ay)),
                BaseMargin = baseMargin, SlopeCondFactor = slopeCond,
                ExactFallbackOnly = exactOnly
            };
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool TryEvalCached(in TriCache c, double px, double py, double pz, double maxError, out double err, out double margin)
        {
            double dx = px - c.Ax, dy = py - c.Ay;
            double gxdx = c.Gx * dx, gydy = c.Gy * dy;
            double zEst = c.Az + (gxdx + gydy);
            err = Math.Abs(zEst - pz);
            double zAll = Math.Max(c.ZMag, Math.Abs(pz));
            double xySpan = Math.Max(Math.Abs(dx), Math.Abs(dy));
            double xyAbs = Math.Max(c.TriXyAbs, Math.Max(Math.Abs(px), Math.Abs(py)));
            margin = 64.0 * UnitRoundoff * (zAll + c.SlopeBound * xySpan + c.BaseMargin + c.SlopeCondFactor * xyAbs);
            if (!IsFinite(zEst) || !IsFinite(err) || !IsFinite(margin)
                || ProdUnderflow(c.Gx, dx, gxdx) || ProdUnderflow(c.Gy, dy, gydy)
                || zAll < SubnormalSafeFloor || (maxError == 0 && margin > 0) || margin > 1e-2 * zAll) {
                return false;
            }
            return true;
        }

        // Holds packed per-triangle state, point lists, cached dirty-triangle planes, and exact error comparisons.
        internal sealed class RefineState
        {
            public struct TriSlot
            {
                public int Head;
                public int BestPt;
                public int HeapPos;
                public int DirtyStamp;
                public double BestErr;
                public bool BestExceeds;
            }

            readonly DelaunayKernel2 kernel;
            double[] ux, uy, uz;
            readonly int[] origRank;
            readonly double maxError;

            public int[] KToU;
            public TriSlot[] Slots;
            public int[] Next;
            public int[] CacheSlotOfTri = Array.Empty<int>();
            int stamp;

            TriCache[] cache = new TriCache[32];

            public RefineState(DelaunayKernel2 kernel, double[] ux, double[] uy, double[] uz, int[] origRank, int[] kToU, double maxError)
            {
                this.kernel = kernel;
                this.ux = ux;
                this.uy = uy;
                this.uz = uz;
                this.origRank = origRank;
                this.KToU = kToU;
                this.maxError = maxError;
                Next = new int[ux.Length];
                for (int i = 0; i < Next.Length; ++i) Next[i] = -1;
            }

            /// <summary> the point arrays were replaced by longer copies (vertices that are no scan points were added) </summary>
            public void SetPoints(double[] x, double[] y, double[] z)
            {
                ux = x;
                uy = y;
                uz = z;
            }

            public int NextStamp()
            {
                if (++stamp == int.MaxValue) {
                    for (int i = 0; i < Slots.Length; ++i) Slots[i].DirtyStamp = 0;
                    stamp = 1;
                }
                return stamp;
            }

            public void EnsureVertexCapacity(int needed)
            {
                if (needed <= KToU.Length) return;
                int old = KToU.Length;
                int cap = Math.Max(needed, old * 2);
                Array.Resize(ref KToU, cap);
                for (int i = old; i < cap; ++i) KToU[i] = -1;
            }

            public void EnsureTriCapacity(int needed)
            {
                if (Slots != null && needed <= Slots.Length) return;
                int old = Slots == null ? 0 : Slots.Length;
                int cap = Math.Max(needed, Math.Max(64, old * 2));
                Array.Resize(ref Slots, cap);
                Array.Resize(ref CacheSlotOfTri, cap);
                for (int i = old; i < cap; ++i) {
                    Slots[i].Head = -1;
                    Slots[i].BestPt = -1;
                    Slots[i].HeapPos = -1;
                    CacheSlotOfTri[i] = -1;
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void AddPointToTriangle(int t, int u)
            {
                Next[u] = Slots[t].Head;
                Slots[t].Head = u;
            }

            public bool EvaluateTriangle(int t, IndexedMaxHeap heap, Func<bool> cancel, ref int workCounter, out bool cancelled)
            {
                cancelled = false;
                ref TriSlot s = ref Slots[t];
                s.BestPt = -1;
                s.BestErr = 0;
                s.BestExceeds = false;
                int p = s.Head;
                while (p >= 0) {
                    if ((++workCounter & 16383) == 0 && cancel()) { cancelled = true; return false; }
                    EvalError(t, p, out double err, out double margin);
                    bool exceeds = CheckExceeds(t, p, err, margin);
                    UpdateBest(ref s, p, err, exceeds);
                    p = Next[p];
                }
                if (s.BestPt >= 0 && s.BestExceeds)
                    heap.Push(Slots, t, s.BestErr, s.BestPt);
                return true;
            }

            public void AddPointAndEvaluate(int t, int p, IndexedMaxHeap heap)
            {
                AddPointToTriangle(t, p);
                EvalError(t, p, out double err, out double margin);
                bool exceeds = CheckExceeds(t, p, err, margin);
                ref TriSlot s = ref Slots[t];
                if (UpdateBest(ref s, p, err, exceeds)) {
                    if (s.BestExceeds) {
                        if (s.HeapPos >= 0) heap.Update(Slots, t, s.BestErr, s.BestPt);
                        else heap.Push(Slots, t, s.BestErr, s.BestPt);
                    } else if (s.HeapPos >= 0) {
                        heap.Remove(Slots, t);
                    }
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            bool UpdateBest(ref TriSlot s, int p, double err, bool exceeds)
            {
                if (s.BestPt < 0) {
                    s.BestPt = p;
                    s.BestErr = err;
                    s.BestExceeds = exceeds;
                    return true;
                }
                if (exceeds != s.BestExceeds) {
                    if (exceeds) {
                        s.BestPt = p;
                        s.BestErr = err;
                        s.BestExceeds = true;
                        return true;
                    }
                    return false;
                }
                if (err > s.BestErr || (err == s.BestErr && (origRank != null ? origRank[p] < origRank[s.BestPt] : p < s.BestPt))) {
                    s.BestPt = p;
                    s.BestErr = err;
                    return true;
                }
                return false;
            }

            public void PrepareDirtyCache(List<int> uniqueDirty)
            {
                int nd = uniqueDirty.Count;
                if (cache.Length < nd) cache = new TriCache[Math.Max(nd, cache.Length * 2)];
                int[] kV = kernel.V;
                for (int i = 0; i < nd; ++i) {
                    int t = uniqueDirty[i];
                    CacheSlotOfTri[t] = i;
                    int b = 3 * t;
                    int ua = KToU[kV[b]], ub = KToU[kV[b + 1]], uc = KToU[kV[b + 2]];
                    cache[i] = BuildTriCache(t,
                        ux[ua], uy[ua], uz[ua],
                        ux[ub], uy[ub], uz[ub],
                        ux[uc], uy[uc], uz[uc]);
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int AssignToDirty(int nd, double px, double py)
            {
                int[] kV = kernel.V;
                Vector2d[] kPts = kernel.Pts;
                for (int i = 0; i < nd; ++i) {
                    ref TriCache c = ref cache[i];
                    if (px < c.MinX || px > c.MaxX || py < c.MinY || py > c.MaxY) continue;
                    // Fast double orientation filter with subnormal-safe floor before exact Orient2d.
                    double o0a = c.Bax * (py - c.Ay), o0b = c.Bay * (px - c.Ax);
                    double s0 = Math.Abs(o0a) + Math.Abs(o0b);
                    double o0 = o0a - o0b;
                    double e0 = 16.0 * UnitRoundoff * s0;
                    bool f0 = IsFinite(s0) && s0 >= SubnormalSafeFloor;
                    if (f0 && o0 < -e0) continue;
                    double o1a = (c.Cx - c.Bx) * (py - c.By), o1b = (c.Cy - c.By) * (px - c.Bx);
                    double s1 = Math.Abs(o1a) + Math.Abs(o1b);
                    double o1 = o1a - o1b;
                    double e1 = 16.0 * UnitRoundoff * s1;
                    bool f1 = IsFinite(s1) && s1 >= SubnormalSafeFloor;
                    if (f1 && o1 < -e1) continue;
                    double o2a = -c.Cax * (py - c.Cy), o2b = -c.Cay * (px - c.Cx);
                    double s2 = Math.Abs(o2a) + Math.Abs(o2b);
                    double o2 = o2a - o2b;
                    double e2 = 16.0 * UnitRoundoff * s2;
                    bool f2 = IsFinite(s2) && s2 >= SubnormalSafeFloor;
                    if (f2 && o2 < -e2) continue;
                    if (f0 && f1 && f2 && o0 > e0 && o1 > e1 && o2 > e2) return i;
                    if (ContainsClosed(kPts, kV, c.T, px, py)) return i;
                }
                return -1;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void AddPointAndEvaluateCached(int slot, int p)
            {
                ref TriCache c = ref cache[slot];
                int t = c.T;
                AddPointToTriangle(t, p);
                double err, margin;
                if (c.ExactFallbackOnly || !TryEvalCached(in c, ux[p], uy[p], uz[p], maxError, out err, out margin)) {
                    EvalError(t, p, out err, out margin);
                }
                bool exceeds = CheckExceeds(t, p, err, margin);
                UpdateBest(ref Slots[t], p, err, exceeds);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void EvalError(int t, int p, out double err, out double margin)
            {
                int[] kV = kernel.V;
                int b = 3 * t;
                int ua = KToU[kV[b]], ub = KToU[kV[b + 1]], uc = KToU[kV[b + 2]];
                double ax = ux[ua], ay = uy[ua], az = uz[ua];
                double bx = ux[ub], by = uy[ub], bz = uz[ub];
                double cx = ux[uc], cy = uy[uc], cz = uz[uc];
                double px = ux[p], py = uy[p], pz = uz[p];

                double det = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
                double w0 = (bx - px) * (cy - py) - (by - py) * (cx - px);
                double w1 = (cx - px) * (ay - py) - (cy - py) * (ax - px);
                double w2 = det - w0 - w1;
                double zScale = Math.Max(Math.Abs(pz), Math.Max(Math.Abs(az), Math.Max(Math.Abs(bz), Math.Abs(cz))));
                double detTerm = Math.Abs((bx - ax) * (cy - ay)) + Math.Abs((by - ay) * (cx - ax));
                double w0Term = Math.Abs((bx - px) * (cy - py)) + Math.Abs((by - py) * (cx - px));
                double w1Term = Math.Abs((cx - px) * (ay - py)) + Math.Abs((cy - py) * (ax - px));
                double wMag = Math.Max(Math.Abs(det), w0Term + w1Term);
                double coordErr = 8.0 * UnitRoundoff * (Math.Max(Math.Abs(ax), Math.Max(Math.Abs(bx), Math.Abs(cx))) + Math.Max(Math.Abs(ay), Math.Max(Math.Abs(by), Math.Abs(cy))));
                double detErr = 16.0 * UnitRoundoff * (detTerm + coordErr * (Math.Abs(bx - ax) + Math.Abs(by - ay) + Math.Abs(cx - ax) + Math.Abs(cy - ay)));

                if (zScale == 0) {
                    err = 0;
                    margin = 0;
                    return;
                }
                if (!IsFinite(det) || !IsFinite(detTerm) || !IsFinite(wMag) || !IsFinite(detErr)
                    || detTerm < SubnormalSafeFloor || zScale < SubnormalSafeFloor || !(det > 2.0 * detErr)) {
                    double exact = ExactVerticalErrorDouble(ax, ay, az, bx, by, bz, cx, cy, cz, px, py, pz);
                    err = exact;
                    double scale = Math.Max(zScale, exact);
                    margin = scale < SubnormalSafeFloor ? 0.0 : 4.0 * UnitRoundoff * scale;
                    return;
                }
                double u = w1 / det;
                double v = w2 / det;
                double dbz = bz - az, dcz = cz - az;
                double udb = u * dbz, vdc = v * dcz;
                double zEst = az + (udb + vdc);
                err = Math.Abs(zEst - pz);
                double wRel = (wMag + detTerm) / det;
                margin = 64.0 * UnitRoundoff * (zScale * (1.0 + wRel) + (Math.Abs(w0 * az) + Math.Abs(w1 * bz) + Math.Abs(w2 * cz)) / det);
                if (!IsFinite(zEst) || !IsFinite(err) || !IsFinite(margin)
                    || ProdUnderflow(u, dbz, udb) || ProdUnderflow(v, dcz, vdc)) {
                    double exact = ExactVerticalErrorDouble(ax, ay, az, bx, by, bz, cx, cy, cz, px, py, pz);
                    err = exact;
                    double scale = Math.Max(zScale, exact);
                    margin = scale < SubnormalSafeFloor ? 0.0 : 4.0 * UnitRoundoff * scale;
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool CheckExceeds(int t, int p, double err, double margin)
            {
                // Fast sound filter (never trust when margin is 0 or non-finite; subnormal values go straight to ExactExceeds).
                if (IsFinite(err) && IsFinite(margin) && margin > 0) {
                    if (err + margin <= maxError) return false;
                    if (err - margin > maxError) return true;
                }
                int[] kV = kernel.V;
                int b = 3 * t;
                int ua = KToU[kV[b]], ub = KToU[kV[b + 1]], uc = KToU[kV[b + 2]];
                return ExactExceeds(
                    ux[ua], uy[ua], uz[ua],
                    ux[ub], uy[ub], uz[ub],
                    ux[uc], uy[uc], uz[uc],
                    ux[p], uy[p], uz[p], maxError);
            }

            public bool ExactExceedsAtZ(int t, int p, double zVal)
            {
                int[] kV = kernel.V;
                int b = 3 * t;
                int ua = KToU[kV[b]], ub = KToU[kV[b + 1]], uc = KToU[kV[b + 2]];
                return ExactExceeds(
                    ux[ua], uy[ua], uz[ua],
                    ux[ub], uy[ub], uz[ub],
                    ux[uc], uy[uc], uz[uc],
                    ux[p], uy[p], zVal, maxError);
            }
        }

        // Exact |a - b| > eps over IEEE 754 binary64 values.
        static bool ExactDiffExceeds(double a, double b, double eps)
        {
            DecomposeDouble(a, out BigInteger ma, out int ea);
            DecomposeDouble(b, out BigInteger mb, out int eb);
            DecomposeDouble(eps, out BigInteger me, out int ee);
            if (ma.IsZero && mb.IsZero) return false;
            int eBase = int.MaxValue;
            MinExp(ma, ea, ref eBase);
            MinExp(mb, eb, ref eBase);
            BigInteger lhs = BigInteger.Abs(ShiftExact(ma, ea, eBase) - ShiftExact(mb, eb, eBase));
            if (lhs.IsZero) return false;
            if (me.IsZero) return true;
            BigInteger rhs = me;
            int eLhs = eBase, eRhs = ee;
            if (eLhs > eRhs) lhs <<= (eLhs - eRhs);
            else if (eRhs > eLhs) rhs <<= (eRhs - eLhs);
            return lhs > rhs;
        }

        // Returns a sound upper-bound double >= |z_TIN(p) - pz| (handles normal and subnormal ranges without rounding down).
        static double ExactVerticalErrorDouble(
            double ax, double ay, double az,
            double bx, double by, double bz,
            double cx, double cy, double cz,
            double px, double py, double pz)
        {
            ComputeExactNumeratorAndDet(ax, ay, az, bx, by, bz, cx, cy, cz, px, py, pz,
                out BigInteger num, out int eNum, out BigInteger det, out int eDet);
            if (det.IsZero) throw new InvalidOperationException("degenerate zero-area triangle in exact error evaluation");
            BigInteger anum = BigInteger.Abs(num);
            if (anum.IsZero) return 0;
            BigInteger adet = BigInteger.Abs(det);
            int shift = eNum - eDet;
            long blNum = ExactPoint3.BitLength(anum), blDet = ExactPoint3.BitLength(adet);
            // Keep quotient <= 53 bits so (double)q is exact, and never shift below binary64's subnormal exponent -1074.
            int extra = (int)(52 - (blNum - blDet));
            if (shift - extra < -1074)
                extra = shift + 1074;
            BigInteger q;
            if (extra >= 0) {
                BigInteger scaled = anum << extra;
                q = BigInteger.DivRem(scaled, adet, out BigInteger rem);
                if (!rem.IsZero) q += 1;
                shift -= extra;
            } else {
                BigInteger sdet = adet << (-extra);
                q = BigInteger.DivRem(anum, sdet, out BigInteger rem);
                if (!rem.IsZero) q += 1;
                shift -= extra;
            }
            if (ExactPoint3.BitLength(q) > 53) {
                bool odd = !q.IsEven;
                q >>= 1;
                if (odd) q += 1;
                shift += 1;
            }
            return ExactPoint3.ScaleB((double)q, shift);
        }

        static bool ExactExceeds(
            double ax, double ay, double az,
            double bx, double by, double bz,
            double cx, double cy, double cz,
            double px, double py, double pz,
            double eps)
        {
            ComputeExactNumeratorAndDet(ax, ay, az, bx, by, bz, cx, cy, cz, px, py, pz,
                out BigInteger num, out int eNum, out BigInteger det, out int eDet);
            if (det.IsZero) throw new InvalidOperationException("degenerate zero-area triangle in exact threshold check");
            DecomposeDouble(eps, out BigInteger mEps, out int eEps);
            BigInteger lhs = BigInteger.Abs(num);
            BigInteger rhs = mEps * BigInteger.Abs(det);
            int eLhs = eNum, eRhs = eEps + eDet;
            if (lhs.IsZero) return false;
            if (rhs.IsZero) return true;
            if (eLhs > eRhs) lhs <<= (eLhs - eRhs);
            else if (eRhs > eLhs) rhs <<= (eRhs - eLhs);
            return lhs > rhs;
        }

        static void MinExp(BigInteger m, int e, ref int best)
        {
            if (!m.IsZero && e < best) best = e;
        }

        static BigInteger ShiftExact(BigInteger m, int e, int target)
        {
            return m.IsZero ? BigInteger.Zero : (m << (e - target));
        }

        static void ComputeExactNumeratorAndDet(
            double ax, double ay, double az,
            double bx, double by, double bz,
            double cx, double cy, double cz,
            double px, double py, double pz,
            out BigInteger num, out int eNum, out BigInteger det, out int eDet)
        {
            DecomposeDouble(ax, out BigInteger mAx, out int eAx);
            DecomposeDouble(ay, out BigInteger mAy, out int eAy);
            DecomposeDouble(bx, out BigInteger mBx, out int eBx);
            DecomposeDouble(by, out BigInteger mBy, out int eBy);
            DecomposeDouble(cx, out BigInteger mCx, out int eCx);
            DecomposeDouble(cy, out BigInteger mCy, out int eCy);
            DecomposeDouble(px, out BigInteger mPx, out int ePx);
            DecomposeDouble(py, out BigInteger mPy, out int ePy);
            int ex = int.MaxValue;
            MinExp(mAx, eAx, ref ex); MinExp(mAy, eAy, ref ex);
            MinExp(mBx, eBx, ref ex); MinExp(mBy, eBy, ref ex);
            MinExp(mCx, eCx, ref ex); MinExp(mCy, eCy, ref ex);
            MinExp(mPx, ePx, ref ex); MinExp(mPy, ePy, ref ex);
            if (ex == int.MaxValue) { num = BigInteger.Zero; eNum = 0; det = BigInteger.Zero; eDet = 0; return; }
            BigInteger AX = ShiftExact(mAx, eAx, ex), AY = ShiftExact(mAy, eAy, ex);
            BigInteger BX = ShiftExact(mBx, eBx, ex), BY = ShiftExact(mBy, eBy, ex);
            BigInteger CX = ShiftExact(mCx, eCx, ex), CY = ShiftExact(mCy, eCy, ex);
            BigInteger PX = ShiftExact(mPx, ePx, ex), PY = ShiftExact(mPy, ePy, ex);
            det = (BX - AX) * (CY - AY) - (BY - AY) * (CX - AX);
            eDet = 2 * ex;
            BigInteger w0 = (BX - PX) * (CY - PY) - (BY - PY) * (CX - PX);
            BigInteger w1 = (CX - PX) * (AY - PY) - (CY - PY) * (AX - PX);
            BigInteger w2 = det - w0 - w1;

            DecomposeDouble(az, out BigInteger mAz, out int eAz);
            DecomposeDouble(bz, out BigInteger mBz, out int eBz);
            DecomposeDouble(cz, out BigInteger mCz, out int eCz);
            DecomposeDouble(pz, out BigInteger mPz, out int ePz);
            int ez = int.MaxValue;
            MinExp(mAz, eAz, ref ez); MinExp(mBz, eBz, ref ez);
            MinExp(mCz, eCz, ref ez); MinExp(mPz, ePz, ref ez);
            if (ez == int.MaxValue) { num = BigInteger.Zero; eNum = 0; return; }
            BigInteger ZA = ShiftExact(mAz, eAz, ez), ZB = ShiftExact(mBz, eBz, ez), ZC = ShiftExact(mCz, eCz, ez), ZP = ShiftExact(mPz, ePz, ez);
            num = (w0 * ZA + w1 * ZB + w2 * ZC) - det * ZP;
            eNum = eDet + ez;
        }

        static void DecomposeDouble(double value, out BigInteger mantissa, out int exponent)
        {
            long bits = BitConverter.DoubleToInt64Bits(value);
            bool neg = bits < 0;
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            long frac = bits & ((1L << 52) - 1);
            if (rawExp == 0) {
                if (frac == 0) { mantissa = BigInteger.Zero; exponent = 0; return; }
                exponent = -1074;
                mantissa = new BigInteger(neg ? -frac : frac);
                return;
            }
            long m = (1L << 52) | frac;
            exponent = rawExp - 1023 - 52;
            mantissa = new BigInteger(neg ? -m : m);
        }

        // Indexed binary max-heap keyed by (error desc, origRank/cand asc, tri asc). Zero stale entries.
        internal sealed class IndexedMaxHeap
        {
            double[] keys;
            int[] tris;
            int[] cands;
            readonly int[] origRank;
            int count;

            public IndexedMaxHeap(int initialCap, int[] origRank = null)
            {
                int cap = Math.Max(256, initialCap);
                keys = new double[cap];
                tris = new int[cap];
                cands = new int[cap];
                this.origRank = origRank;
            }

            public int Count => count;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Peek(out int tri, out int cand)
            {
                tri = tris[0];
                cand = cands[0];
            }

            public void Push(RefineState.TriSlot[] slots, int tri, double key, int cand)
            {
                if (count == keys.Length) {
                    int cap = keys.Length * 2;
                    Array.Resize(ref keys, cap);
                    Array.Resize(ref tris, cap);
                    Array.Resize(ref cands, cap);
                }
                int i = count++;
                keys[i] = key;
                tris[i] = tri;
                cands[i] = cand;
                slots[tri].HeapPos = i;
                SiftUp(slots, i);
            }

            public void Pop(RefineState.TriSlot[] slots)
            {
                int rootTri = tris[0];
                slots[rootTri].HeapPos = -1;
                int last = --count;
                if (last == 0) return;
                keys[0] = keys[last];
                tris[0] = tris[last];
                cands[0] = cands[last];
                slots[tris[0]].HeapPos = 0;
                SiftDown(slots, 0);
            }

            public void Remove(RefineState.TriSlot[] slots, int tri)
            {
                int i = slots[tri].HeapPos;
                if (i < 0) return;
                slots[tri].HeapPos = -1;
                int last = --count;
                if (i == last) return;
                double key = keys[last];
                int tLast = tris[last];
                int cLast = cands[last];
                keys[i] = key;
                tris[i] = tLast;
                cands[i] = cLast;
                slots[tLast].HeapPos = i;
                if (i > 0 && Greater(key, tLast, cLast, keys[(i - 1) >> 1], tris[(i - 1) >> 1], cands[(i - 1) >> 1]))
                    SiftUp(slots, i);
                else
                    SiftDown(slots, i);
            }

            public void Update(RefineState.TriSlot[] slots, int tri, double newKey, int newCand)
            {
                int i = slots[tri].HeapPos;
                double oldKey = keys[i];
                int oldCand = cands[i];
                keys[i] = newKey;
                cands[i] = newCand;
                if (Greater(newKey, tri, newCand, oldKey, tri, oldCand))
                    SiftUp(slots, i);
                else
                    SiftDown(slots, i);
            }

            void SiftUp(RefineState.TriSlot[] slots, int i)
            {
                double key = keys[i]; int tri = tris[i]; int cand = cands[i];
                while (i > 0) {
                    int parent = (i - 1) >> 1;
                    if (!Greater(key, tri, cand, keys[parent], tris[parent], cands[parent])) break;
                    int pt = tris[parent];
                    keys[i] = keys[parent]; tris[i] = pt; cands[i] = cands[parent];
                    slots[pt].HeapPos = i;
                    i = parent;
                }
                keys[i] = key; tris[i] = tri; cands[i] = cand;
                slots[tri].HeapPos = i;
            }

            void SiftDown(RefineState.TriSlot[] slots, int i)
            {
                double key = keys[i]; int tri = tris[i]; int cand = cands[i];
                int n = count;
                while (true) {
                    int l = (i << 1) + 1;
                    if (l >= n) break;
                    int r = l + 1;
                    int best = (r < n && Greater(keys[r], tris[r], cands[r], keys[l], tris[l], cands[l])) ? r : l;
                    if (!Greater(keys[best], tris[best], cands[best], key, tri, cand)) break;
                    int bt = tris[best];
                    keys[i] = keys[best]; tris[i] = bt; cands[i] = cands[best];
                    slots[bt].HeapPos = i;
                    i = best;
                }
                keys[i] = key; tris[i] = tri; cands[i] = cand;
                slots[tri].HeapPos = i;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            bool Greater(double k1, int t1, int c1, double k2, int t2, int c2)
            {
                if (k1 != k2) return k1 > k2;
                int r1 = origRank != null ? origRank[c1] : c1;
                int r2 = origRank != null ? origRank[c2] : c2;
                if (r1 != r2) return r1 < r2;
                return t1 < t2;
            }
        }
    }
}
