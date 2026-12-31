// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using gs;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Outcome of <see cref="TpmsLattice.Compute"/>. Mesh is set only for Ok. NotResolved (appended last): the grid is too coarse for the lattice
    /// asked for and the mesh was dropped: an Enclosure that is the solid box (its volume at least <see cref="TpmsLattice.EnclosureRefusalFraction"/> of the box grown by the margin),
    /// or a plain Sheet that realized less than <see cref="TpmsLattice.SheetRefusalRatio"/> of the requested volume fraction. RealizedVolumeFraction and
    /// MeanWallThickness of the dropped result stay set, and Message says what to change.
    /// </summary>
    public enum TpmsStatus { Ok, InvalidOptions, InvalidDomain, TooLarge, ContouringFailed, NotClean, SelfIntersecting, Cancelled, NotResolved }

    /// <summary>
    /// Triply periodic minimal surface lattices (gyroid, Schwarz P and D, Neovius, I-WP) for additive manufacturing,
    /// clipped to a box or to the inside of a closed mesh. Marching cubes with <see cref="MarchingCubes.RootfindingModes.LinearEdges"/>
    /// on the field F = max((g - c) / Lw, d): g the style value of the nodal approximation, c the level for the volume
    /// fraction (the sampled quantile of g over one period: 64^3 midpoint rule, linear between samples), Lw a proven bound of the gradient of g so that F is 1-Lipschitz,
    /// d the signed distance to the domain. The solid is {F &lt;= 0}, so the cut faces belong to it and the result is closed.
    ///
    /// Guarantees (docs/internal/design/TPMS_LATTICE.md section 5): Status Ok only for a mesh that passed MeshRobustRepair.NotCleanReason
    /// (closed, manifold, finite, oriented, no degenerate triangles) and, with VerifySelfIntersections, the exact
    /// self-intersection check of the returned coordinates. With Enclosure the solid contains the exact lattice
    /// (never a wall thinner than designed), at the price of a larger volume. No topology guarantee for walls thinner than
    /// about two cubes (CellSize / Divisions) with marching cubes; for thinner sheet walls see TwoLevelSheet.
    ///
    /// The lattice lives in a local frame (Origin, Rotation): phase zero at the origin, the Box in local coordinates,
    /// the grid anchored at multiples of the cube size. The result is mapped to world coordinates before the certificate (which so
    /// checks the returned coordinates; far from the origin the rounding of the transform can make it fail), so the
    /// operation is equivariant under similarities (bit for bit under power-of-two scales): a generator, not a field that is
    /// invariant under rotating its input.
    /// </summary>
    public partial class TpmsLattice
    {
        /// <summary> The surface (nodal approximation; see docs/internal/design/TPMS_LATTICE.md for the formulas and sources). </summary>
        public TpmsType Type = TpmsType.Gyroid;
        /// <summary> Sheet or skeletal solid. </summary>
        public TpmsStyle Style = TpmsStyle.Sheet;
        /// <summary> Period of the lattice along each axis, finite and positive. </summary>
        public double CellSize = 1;
        /// <summary> Marching cubes cubes per period, 4 to 512. The cube is CellSize / Divisions; plain constant-fraction Sheet walls thinner than 2 cubes fall back to TwoLevelMarchingTetrahedra if marching cubes is not accepted (when marching cubes returned NotResolved, the two-level result is returned only if it passes the same 5 % volume and loose-part rule). </summary>
        public int Divisions = 16;
        /// <summary> Target solid fraction of the infinite lattice, in (0, 1); clamped to [0.001, 0.999] for the level. </summary>
        public double VolumeFraction = 0.3;
        /// <summary>
        /// If &gt; 0 it replaces VolumeFraction: a wall of this thickness (Sheet only), through the first-order map
        /// fraction = (A / L^2) (w / L) with A the area of the surface per period L^3. Approximate; MeanWallThickness reports the result.
        /// </summary>
        public double WallThickness = 0;
        /// <summary> Optional grading: the volume fraction at a world position (replaces VolumeFraction; not with Enclosure). Called from several threads with ParallelCompute, so it must be thread-safe; a NaN gives ContouringFailed, a fraction outside (0, 1) is clamped to [0.001, 0.999]. </summary>
        public Func<Vector3d, double> VolumeFractionAt;
        /// <summary>
        /// Graded cell size, general form: the phase of the lattice in periods as a function of the local position (null: x / CellSize,
        /// a constant period). The field is f(2 pi PhaseMap(x)). It must be pure, thread-safe and finite on the grid. CellSize stays the
        /// nominal period that sets the cube (CellSize / Divisions): set it to the smallest local period. A general map distorts the cells
        /// (see docs/internal/design/TPMS_GRADED_CELL.md). The map is sampled on a 9^3 set of points of the domain (and at +-h/8 around them, so it must be finite slightly outside the domain) to check that the grid resolves the smallest period: a narrow feature between the samples can be missed (the result is still certified). Not with WallThickness, and not with Enclosure (the library cannot certify the Jacobian
        /// bound of an arbitrary delegate: use <see cref="Grade"/>). Do not set both.
        /// </summary>
        public Func<Vector3d, Vector3d> PhaseMap;
        /// <summary>
        /// Graded cell size with a library-derived Jacobian bound (<see cref="LinearGrade"/>): the only graded form allowed with Enclosure.
        /// The box (or domain mesh) must lie within the grade's transverse extent. Do not set both Grade and PhaseMap.
        /// </summary>
        public TpmsPhaseGrade Grade;
        /// <summary>
        /// A second type for a hybrid lattice (docs/internal/design/TPMS_LATTICE.md section 9), blended with <see cref="Type"/> by <see cref="Blend"/>:
        /// the solid is {h &lt;= 0} with h = w (g_A - c_A) + (1 - w) (g_B - c_B), g the style value and c the level of the target fraction of each type, so
        /// that where w is 1 or 0 the lattice is the pure A or B lattice with exactly the requested fraction (in the transition the fraction is not
        /// controlled and only reported). Same Style, CellSize, Rotation and (with a Grade or PhaseMap) phase for both. Set together with Blend; not with VolumeFractionAt.
        /// </summary>
        public TpmsType? SecondType;
        /// <summary> The weight of the hybrid (see <see cref="SecondType"/>); 1 selects <see cref="Type"/>. Set together with SecondType. </summary>
        public TpmsBlendWeight Blend;
        /// <summary> Lattice frame: the world position of the local origin (lattice phase zero). </summary>
        public Vector3d Origin = Vector3d.Zero;
        /// <summary> Lattice frame: local to world rotation (orthonormal, determinant +1). </summary>
        public Matrix3d Rotation = Matrix3d.Identity;
        /// <summary> Domain in local coordinates (used if DomainMesh is null). </summary>
        public AxisAlignedBox3d Box = new AxisAlignedBox3d(Vector3d.Zero, 1);
        /// <summary> Domain as the inside of a closed manifold mesh in world coordinates (wins over Box). Not with Enclosure. The cut lies at the mesh up to the rounding of the contour (a fraction of a cube). </summary>
        public DMesh3 DomainMesh;
        /// <summary> Run the exact self-intersection check on the result (cost O(T log T), see the benchmark). </summary>
        public bool VerifySelfIntersections = true;
        /// <summary> The solid contains {F &lt;= 0} of the exact lattice (box domain, constant fraction, dyadic grid only). </summary>
        public bool Enclosure = false;
        /// <summary> Enclosure: a result whose volume is at least this part of the volume of the box grown by IsoValueUsed on every side (the extent the enclosure fills when it has no voids) is the solid box, not a lattice: Status NotResolved. Independent of the box size, unlike RealizedVolumeFraction. </summary>
        public const double EnclosureRefusalFraction = 0.99;
        /// <summary> A plain Sheet (marching cubes, constant fraction, no hybrid) that realizes less than this part of the requested volume fraction lost its wall: Status NotResolved. </summary>
        public const double SheetRefusalRatio = 0.5;
        /// <summary> <see cref="MinDivisionsForEnclosure"/> asks for an estimated enclosure fraction of at most this. </summary>
        public const double EnclosureEstimateTarget = 0.9;
        // Minimum estimated sheet wall thickness (in grid cubes) for trusting marching cubes without a fallback check.
        const double AutoTwoLevelMinWallCubes = 2.0;
        // Relative volume-fraction tolerance for keeping the ordinary marching-cubes result on thin plain sheets (#4513).
        const double AutoTwoLevelMaxVolumeErrorRatio = 0.05;
        /// <summary>
        /// Sheet style only (default false: automatic fallback when marching cubes breaks). The two sides of the wall are contoured as the two levels
        /// f = +t and f = -t of the surface function with <see cref="TwoLevelMarchingTetrahedra"/> instead of one level of |f| - t with
        /// marching cubes: a wall thinner than two cubes, down to a small fraction of a cube, keeps both sides and stays connected
        /// as the grid resolves the surface itself, and the mesh has no self-intersections by construction. About 2.5 to 3 times the
        /// triangles of marching cubes. When false, plain constant-fraction Sheet lattices whose estimated wall thickness is below
        /// 2 grid cubes (without Enclosure, SecondType or VolumeFractionAt) run marching cubes first and keep its result bit for bit
        /// if it is accepted, has no more solid bodies than the domain, and realizes a volume fraction within 5 % of the request;
        /// otherwise <see cref="TwoLevelMarchingTetrahedra"/> runs. If marching cubes returned Ok, the better result is kept (fewer loose
        /// parts, then closer volume). If marching cubes returned NotResolved, the two-level result is returned only if it passes the
        /// same acceptance rule (volume fraction within 5 % of the request and no more solid bodies than the domain); otherwise Status
        /// stays NotResolved and <see cref="Message"/> reports the better attempt's volume fraction, loose parts, and suggested Divisions.
        /// When set to true explicitly, <see cref="TwoLevelMarchingTetrahedra"/> runs directly and keeps Status Ok even outside that rule,
        /// with <see cref="Message"/> populated when a plain constant-fraction sheet falls outside it. Check <see cref="TwoLevelSheetUsed"/>
        /// to see which result was kept. Not with Enclosure and not with a hybrid (SecondType). See docs/internal/design/TPMS_LATTICE.md section 10.
        /// </summary>
        public bool TwoLevelSheet = false;
        /// <summary> Slab-parallel field evaluation (id-identical to serial). </summary>
        public bool ParallelCompute = true;
        /// <summary> Upper limit of grid nodes, checked before any allocation. </summary>
        public long MaxCells = 1L << 28;
        /// <summary> If it returns true, Compute stops with Status Cancelled. </summary>
        public Func<bool> CancelF = () => false;

        // ---- outputs ----
        public TpmsStatus Status;
        /// <summary>
        /// Why the status is not Ok, or for NotResolved what to change (an Enclosure that fills at least <see cref="EnclosureRefusalFraction"/> of the box grown by the margin; a Sheet that realized less than <see cref="SheetRefusalRatio"/> of the requested fraction: a wall thinner than about two cubes, see TwoLevelSheet).
        /// Can also be non-empty when Status is Ok: when at least one domain piece has a loose part it reports the loose part count and share of positive-shell volume (on domains with several positive-volume bodies, counted and weighed per domain piece—merging intersecting, touching within 1e-6 of the domain diagonal, or solid-nested bodies—alongside the overall count beyond the largest shell; cavities are not subtracted), and when <see cref="TwoLevelSheet"/> = true explicitly puts a plain sheet outside the 5 % volume-fraction or loose-part acceptance rule, it includes both that diagnostic and the loose-part summary when present. Empty otherwise.
        /// </summary>
        public string Message = "";
        /// <summary> The lattice mesh in world coordinates; null unless Status == Ok. </summary>
        public DMesh3 Mesh;
        /// <summary> The level c (or t) for the target fraction (not set with grading). </summary>
        public double Level;
        /// <summary> The level of the second type of a hybrid for its target fraction (0 without a hybrid). </summary>
        public double SecondLevel;
        /// <summary> Mesh volume / domain volume (box volume or domain mesh volume). </summary>
        public double RealizedVolumeFraction;
        /// <summary> 2 V / A of the result (the wall thickness of a sheet; a report, not a promise). </summary>
        public double MeanWallThickness;
        /// <summary> Number of edge-connected closed triangle shells in <see cref="Mesh"/>, including interior cavity shells (0 unless Status == Ok). </summary>
        public int ComponentCount;
        /// <summary> Number of separate solid bodies beyond the main one (edge-connected shells with positive signed volume minus one; interior cavities are not counted, while separate bodies of a disconnected <see cref="DomainMesh"/> are counted; 0 unless Status == Ok). </summary>
        public int LoosePartCount;
        /// <summary> True when the kept result came from <see cref="TwoLevelMarchingTetrahedra"/>, either explicitly via <see cref="TwoLevelSheet"/> or via the thin-sheet fallback. </summary>
        public bool TwoLevelSheetUsed;
        /// <summary> 0 for Ok; 1 when the exact check rejected the result (it stops at the first reason, so this is "at least one", not a count). </summary>
        public int SelfIntersectionsFound;
        /// <summary> Grid nodes of the successful (or last) attempt. </summary>
        public long CellsEvaluated;
        /// <summary> Number of grid shifts tried before the contouring succeeded (0 = the first grid; see the design note section 4). </summary>
        public int GridShiftsUsed;
        /// <summary> The marching cubes level used (0 unless Enclosure: sqrt(3) h / 2 plus the floating point pad, in length units). </summary>
        public double IsoValueUsed;
        // the sliver guard of the field, in cubes (2^-8); 0 switches it off. Internal: for the tests that compare with and without it
        internal double SliverGuardCubeFraction = 1.0 / 256;
        // test hook (#1596): return the mesh of a result that Compute refuses as NotResolved, for the tests of the exact enclosure proof that run at a coarse grid
        internal bool AllowUnresolved;
        // test hook (#4513): keep the marching-cubes path for tests that verify the raw MC NotResolved refusal or compare MC against TwoLevelSheet.
        internal bool DisableAutoTwoLevel;
        // test hooks: reject a grid attempt as if the contouring had failed; the lowest node of the grid last used
        internal Func<int, bool> RejectAttempt;
        internal Vector3d LastGridMin;
        /// <summary> With a PhaseMap: the smallest local period seen on the sample points (1 / the largest sampled phase gradient), else 0. </summary>
        public double MinLocalCellSize;
        /// <summary>
        /// The Lipschitz bound of the lattice field in length units that normalises it (Lf 2 pi J); a report for tests and proofs. For a hybrid it is the bound of
        /// h: the larger phase part plus the weight term (TermSum and level of both types) times the gradient bound of the Blend; for a Blend whose bound is NaN
        /// (unknown, not with Enclosure) the weight term is left out and this is not a full Lipschitz bound.
        /// </summary>
        public double LipschitzBoundUsed;
        /// <summary> NotCleanReason of a rejected result. </summary>
        public string NotCleanReason = "";

        // fractions of a cube the grid is moved down on a retry; defined in the lattice frame, so similarity-invariant
        static readonly double[] GridShifts = { 0.5, 0.2360679774997897, 0.7639320225002103, 0.3819660112501051 };
        // with Enclosure the shifted grid must stay exactly representable (dyadic fractions of a cube)
        static readonly double[] DyadicGridShifts = { 0.5, 0.25, 0.75, 0.125 };

        // a Grade's Jacobian bound more than this many times the estimate of a PhaseMap is not used to normalise the field (see Compute)
        const double LooseGradeBoundFactor = 64;
        const int MaxDivisions = 512;

        static readonly ConcurrentDictionary<TpmsType, double> areaRatios = new ConcurrentDictionary<TpmsType, double>();
        /// <summary>
        /// Area of the surface f = 0 per period, in units of L^2 (marching cubes of one period with 48 cubes per period,
        /// triangles with the centroid in the half-open period). Cached per type.
        /// </summary>
        internal static double AreaRatio(TpmsType type)
        {
            return areaRatios.GetOrAdd(type, t => ComputeAreaRatio(t));
        }

        // not cached: internal for the test that compares it with and without the node tables
        internal static double ComputeAreaRatio(TpmsType t)
        {
            {
                const int n = 48;
                double h = 1.0 / n;
                var field = new FieldFunction { Type = t, Style = TpmsStyle.SkeletalLow, K = 2 * Math.PI, Level = 0, InvLipschitz = 1, UseBox = false };
                if (!DisableAxisTables) field.Grid = new GridTrig(new Vector3d(-2 * h, -2 * h, -2 * h), h, n + 8, n + 8, n + 8, field.K, NeedsDoubleAngle(t), true, false);
                var mc = new MarchingCubes { Implicit = field, Bounds = new AxisAlignedBox3d(new Vector3d(-2 * h, -2 * h, -2 * h), new Vector3d(1 + 2.5 * h, 1 + 2.5 * h, 1 + 2.5 * h)),
                    CubeSize = h, IsoValue = 1e-9, ParallelCompute = false };
                mc.Generate();
                double area = 0;
                foreach (int tid in mc.Mesh.TriangleIndices()) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    mc.Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                    Vector3d ce = (a + b + c) / 3;
                    if (ce.x >= 0 && ce.x < 1 && ce.y >= 0 && ce.y < 1 && ce.z >= 0 && ce.z < 1)
                        area += 0.5 * (b - a).Cross(c - a).Length;
                }
                return area;
            }
        }

        // signed distance to the closed domain mesh (negative inside), for FieldFunction.DomainDistance
        static Func<Vector3d, double> MeshDomainDistance(DMeshAABBTree3 tree, AxisAlignedBox3d bounds)
        {
            return p => EvalDirectDomainDistance(tree, bounds, p);
        }

        static double EvalDirectDomainDistance(DMeshAABBTree3 tree, AxisAlignedBox3d bounds, Vector3d p)
        {
            // outside the bounds the winding number is 0 (a closed mesh): the distance is the one to the nearest triangle
            if (!bounds.Contains(p)) {
                int tid0 = tree.FindNearestTriangle(p, out double d20);
                return tid0 >= 0 ? Math.Sqrt(d20) : double.MaxValue;
            }
            double dist = double.MaxValue;
            int tid = tree.FindNearestTriangle(p, out double d2);
            if (tid >= 0) dist = Math.Sqrt(d2);
            bool inside = tree.FastWindingNumber(p) > 0.5;
            return inside ? -dist : dist;
        }

        // Test hook and per-run domain block filter counters (#4639).
        internal static bool DisableDomainBlocks;
        internal long DomainDirectCalls;
        internal long DomainSignOnlyCalls;
        internal long DomainSkippedCalls;

        // Three-level (8 -> 4 -> 2 node) 1-Lipschitz coarse block filter for closed DomainMesh signed distance (#4639).
        // Profiling showed FastWindingNumber dominates domain queries (51-93%), especially inside empty cores of meshes
        // with long triangles. Each block center proves a sound [DMin, DMax] interval and sign (only when FWN < 0.15 or
        // > 0.85, or outside bounds). Queries skip FindNearest+FWN when strictly outside/inside or when dMax < g, and
        // skip FWN whenever the ball around a sub-block center proves the sign for all nodes in that sub-block.
        internal sealed class DomainBlockCache
        {
            sealed class BlockEntry
            {
                public double DMin;
                public double DMax;
                public sbyte Sign; // +1 outside, -1 inside, 0 uncertain
                public BlockEntry[] Sub;
            }

            readonly DMeshAABBTree3 tree;
            readonly AxisAlignedBox3d bounds;
            readonly double min0, min1, min2, h;
            readonly int nx, ny, nz;
            readonly int nb1x, nb1y, nb1z;
            readonly double r1, r2, r3;
            internal readonly double UlpPad;
            readonly BlockEntry[] b1;

            // Counts for tests verifying skipping actually fired.
            internal long DirectCalls;
            internal long SignOnlyCalls;
            internal long SkippedCalls;

            internal DomainBlockCache(DMeshAABBTree3 tree, AxisAlignedBox3d bounds, Vector3d min, double h, int nx, int ny, int nz)
            {
                this.tree = tree;
                this.bounds = bounds;
                this.min0 = min.x; this.min1 = min.y; this.min2 = min.z;
                this.h = h;
                this.nx = nx; this.ny = ny; this.nz = nz;
                nb1x = (nx + 7) >> 3;
                nb1y = (ny + 7) >> 3;
                nb1z = (nz + 7) >> 3;
                double maxAbs = 0.0;
                for (int d = 0; d < 3; ++d) {
                    maxAbs = Math.Max(maxAbs, Math.Abs(bounds.Min[d]));
                    maxAbs = Math.Max(maxAbs, Math.Abs(bounds.Max[d]));
                    maxAbs = Math.Max(maxAbs, Math.Abs(min[d]));
                }
                double span = h * Math.Max(nx, Math.Max(ny, nz));
                UlpPad = 64.0 * 1.1102230246251565e-16 * Math.Max(maxAbs, span);
                double rt3 = Math.Sqrt(3.0);
                r1 = 3.5 * rt3 * h + UlpPad;
                r2 = 1.5 * rt3 * h + UlpPad;
                r3 = 0.5 * rt3 * h + UlpPad;
                b1 = new BlockEntry[checked(nb1x * nb1y * nb1z)];
            }

            int Find(double m, int count, double x)
            {
                double q = (x - m) / h + 0.5;
                if (q >= 0 && q < count) {
                    int i = (int)q;
                    if (m + h * i == x) return i;
                }
                return -1;
            }

            BlockEntry EvalBlock(int i0, int j0, int k0, double halfOff, double r)
            {
                var c = new Vector3d(min0 + (i0 + halfOff) * h, min1 + (j0 + halfOff) * h, min2 + (k0 + halfOff) * h);
                int tid = tree.FindNearestTriangle(c, out double d2);
                if (tid < 0)
                    return new BlockEntry { Sign = 0, DMin = double.NegativeInfinity, DMax = double.PositiveInfinity };
                double dist = Math.Sqrt(d2);
                sbyte sign;
                if (!bounds.Contains(c)) {
                    sign = 1;
                } else {
                    double w = tree.FastWindingNumber(c);
                    if (w < 0.15) sign = 1;
                    else if (w > 0.85) sign = -1;
                    else sign = 0;
                }
                if (sign == 0)
                    return new BlockEntry { Sign = 0, DMin = double.NegativeInfinity, DMax = double.PositiveInfinity };
                double sc = sign > 0 ? dist : -dist;
                return new BlockEntry { Sign = sign, DMin = sc - r, DMax = sc + r };
            }

            BlockEntry GetB1(int bx, int by, int bz)
            {
                int idx = (bx * nb1y + by) * nb1z + bz;
                BlockEntry e = System.Threading.Volatile.Read(ref b1[idx]);
                if (e == null) {
                    BlockEntry created = EvalBlock(bx << 3, by << 3, bz << 3, 3.5, r1);
                    e = System.Threading.Interlocked.CompareExchange(ref b1[idx], created, null) ?? created;
                }
                return e;
            }

            BlockEntry GetSub(BlockEntry parent, int subIdx, int i0, int j0, int k0, double halfOff, double r)
            {
                BlockEntry[] arr = System.Threading.Volatile.Read(ref parent.Sub);
                if (arr == null) {
                    var created = new BlockEntry[8];
                    BlockEntry[] prev = System.Threading.Interlocked.CompareExchange(ref parent.Sub, created, null);
                    arr = prev ?? created;
                }
                BlockEntry e = System.Threading.Volatile.Read(ref arr[subIdx]);
                if (e == null) {
                    BlockEntry created = EvalBlock(i0, j0, k0, halfOff, r);
                    e = System.Threading.Interlocked.CompareExchange(ref arr[subIdx], created, null) ?? created;
                }
                return e;
            }

            double EvalWithKnownSign(ref Vector3d p, sbyte sign)
            {
                if (CountTableLookups) System.Threading.Interlocked.Increment(ref SignOnlyCalls);
                int tid = tree.FindNearestTriangle(p, out double d2);
                if (tid < 0) return double.MaxValue;
                double dist = Math.Sqrt(d2);
                return sign > 0 ? dist : -dist;
            }

            static bool SignProven(BlockEntry e)
            {
                return (e.Sign > 0 && e.DMin > 0.0) || (e.Sign < 0 && e.DMax < 0.0);
            }

            // Evaluates max(g, d(p)) preserving exact bits wherever d(p) <= g or on any edge that crosses isoValue.
            internal double EvalMaxWithG(ref Vector3d p, double g, bool gIs1Lipschitz, double skipPad)
            {
                int ix = Find(min0, nx, p.x);
                int iy = ix >= 0 ? Find(min1, ny, p.y) : -1;
                int iz = iy >= 0 ? Find(min2, nz, p.z) : -1;
                if (iz < 0) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref DirectCalls);
                    return MathUtil.MaxExact(g, EvalDirectDomainDistance(tree, bounds, p));
                }

                int bx = ix >> 3, by = iy >> 3, bz = iz >> 3;
                BlockEntry e1 = GetB1(bx, by, bz);
                if (e1.DMin > skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return MathUtil.MaxExact(g, e1.DMin);
                }
                if (e1.Sign != 0 && e1.DMax < g) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return g;
                }
                if (gIs1Lipschitz && e1.DMax < -skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return g;
                }

                int s4x = (ix >> 2) & 1, s4y = (iy >> 2) & 1, s4z = (iz >> 2) & 1;
                int i4 = (bx << 3) + (s4x << 2), j4 = (by << 3) + (s4y << 2), k4 = (bz << 3) + (s4z << 2);
                BlockEntry e2 = GetSub(e1, (s4x << 2) | (s4y << 1) | s4z, i4, j4, k4, 1.5, r2);
                if (e2.DMin > skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return MathUtil.MaxExact(g, e2.DMin);
                }
                if (e2.Sign != 0 && e2.DMax < g) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return g;
                }
                if (gIs1Lipschitz && e2.DMax < -skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return g;
                }
                if (SignProven(e2))
                    return MathUtil.MaxExact(g, EvalWithKnownSign(ref p, e2.Sign));

                int s2x = (ix >> 1) & 1, s2y = (iy >> 1) & 1, s2z = (iz >> 1) & 1;
                int i2 = i4 + (s2x << 1), j2 = j4 + (s2y << 1), k2 = k4 + (s2z << 1);
                BlockEntry e3 = GetSub(e2, (s2x << 2) | (s2y << 1) | s2z, i2, j2, k2, 0.5, r3);
                if (e3.DMin > skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return MathUtil.MaxExact(g, e3.DMin);
                }
                if (e3.Sign != 0 && e3.DMax < g) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return g;
                }
                if (gIs1Lipschitz && e3.DMax < -skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return g;
                }
                if (SignProven(e3))
                    return MathUtil.MaxExact(g, EvalWithKnownSign(ref p, e3.Sign));

                if (CountTableLookups) System.Threading.Interlocked.Increment(ref DirectCalls);
                return MathUtil.MaxExact(g, EvalDirectDomainDistance(tree, bounds, p));
            }

            // Evaluates d(p) alone (for TwoLevelMarchingTetrahedra).
            internal double EvalDomainOnly(ref Vector3d p, double skipPad)
            {
                int ix = Find(min0, nx, p.x);
                int iy = ix >= 0 ? Find(min1, ny, p.y) : -1;
                int iz = iy >= 0 ? Find(min2, nz, p.z) : -1;
                if (iz < 0) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref DirectCalls);
                    return EvalDirectDomainDistance(tree, bounds, p);
                }

                int bx = ix >> 3, by = iy >> 3, bz = iz >> 3;
                BlockEntry e1 = GetB1(bx, by, bz);
                if (e1.DMin > skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return e1.DMin;
                }
                if (e1.DMax < -skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return e1.DMax;
                }

                int s4x = (ix >> 2) & 1, s4y = (iy >> 2) & 1, s4z = (iz >> 2) & 1;
                int i4 = (bx << 3) + (s4x << 2), j4 = (by << 3) + (s4y << 2), k4 = (bz << 3) + (s4z << 2);
                BlockEntry e2 = GetSub(e1, (s4x << 2) | (s4y << 1) | s4z, i4, j4, k4, 1.5, r2);
                if (e2.DMin > skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return e2.DMin;
                }
                if (e2.DMax < -skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return e2.DMax;
                }
                if (SignProven(e2)) return EvalWithKnownSign(ref p, e2.Sign);

                int s2x = (ix >> 1) & 1, s2y = (iy >> 1) & 1, s2z = (iz >> 1) & 1;
                int i2 = i4 + (s2x << 1), j2 = j4 + (s2y << 1), k2 = k4 + (s2z << 1);
                BlockEntry e3 = GetSub(e2, (s2x << 2) | (s2y << 1) | s2z, i2, j2, k2, 0.5, r3);
                if (e3.DMin > skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return e3.DMin;
                }
                if (e3.DMax < -skipPad) {
                    if (CountTableLookups) System.Threading.Interlocked.Increment(ref SkippedCalls);
                    return e3.DMax;
                }
                if (SignProven(e3)) return EvalWithKnownSign(ref p, e3.Sign);

                if (CountTableLookups) System.Threading.Interlocked.Increment(ref DirectCalls);
                return EvalDirectDomainDistance(tree, bounds, p);
            }
        }

        sealed class PartFunction : ImplicitFunction3d
        {
            public delegate double Part(ref Vector3d p);
            readonly Part part;
            public PartFunction(Part part) { this.part = part; }
            public double Value(ref Vector3d p) { return part(ref p); }
        }

        // ================= Compute =================

        void Fail(TpmsStatus status, string message)
        {
            Status = status; Message = message; Mesh = null;
        }

        /// <summary> Build the lattice from the current options. Reusable: every call recomputes everything and resets the outputs. </summary>
        public void Compute()
        {
            Mesh = null; Message = ""; NotCleanReason = ""; Level = 0; RealizedVolumeFraction = 0; MeanWallThickness = 0;
            ComponentCount = 0; LoosePartCount = 0; TwoLevelSheetUsed = false;
            SelfIntersectionsFound = 0; CellsEvaluated = 0; GridShiftsUsed = 0; IsoValueUsed = 0; MinLocalCellSize = 0; LipschitzBoundUsed = 0; SecondLevel = 0;
            DomainDirectCalls = 0; DomainSignOnlyCalls = 0; DomainSkippedCalls = 0;
            Status = TpmsStatus.InvalidOptions;

            // ---- options ----
            if (!(CellSize > 0) || double.IsInfinity(CellSize)) { Fail(TpmsStatus.InvalidOptions, "CellSize must be finite and positive"); return; }
            if (Divisions < 4 || Divisions > 512) { Fail(TpmsStatus.InvalidOptions, "Divisions must be in [4, 512]"); return; }
            if (!IsFinite(Origin)) { Fail(TpmsStatus.InvalidOptions, "Origin must be finite"); return; }
            if (!IsRotation(Rotation)) { Fail(TpmsStatus.InvalidOptions, "Rotation must be orthonormal with determinant +1"); return; }
            if (!Enum.IsDefined(typeof(TpmsType), Type) || !Enum.IsDefined(typeof(TpmsStyle), Style)) { Fail(TpmsStatus.InvalidOptions, "unknown Type or Style"); return; }
            if (VolumeFractionAt == null && WallThickness <= 0 && !(VolumeFraction > 0 && VolumeFraction < 1)) { Fail(TpmsStatus.InvalidOptions, "VolumeFraction must be in (0, 1)"); return; }
            if (double.IsNaN(WallThickness) || double.IsInfinity(WallThickness) || WallThickness < 0) { Fail(TpmsStatus.InvalidOptions, "WallThickness must be finite and not negative"); return; }
            if (WallThickness > 0 && Style != TpmsStyle.Sheet) { Fail(TpmsStatus.InvalidOptions, "WallThickness is defined for Sheet only"); return; }
            if (PhaseMap != null && WallThickness > 0) { Fail(TpmsStatus.InvalidOptions, "WallThickness assumes a constant period: not with a PhaseMap"); return; }
            if (PhaseMap != null && Grade != null) { Fail(TpmsStatus.InvalidOptions, "set either PhaseMap or Grade, not both"); return; }
            if (Grade != null && WallThickness > 0) { Fail(TpmsStatus.InvalidOptions, "WallThickness assumes a constant period: not with a Grade"); return; }
            if (TwoLevelSheet && Style != TpmsStyle.Sheet) { Fail(TpmsStatus.InvalidOptions, "TwoLevelSheet is defined for Sheet only"); return; }
            if (TwoLevelSheet && Enclosure) { Fail(TpmsStatus.InvalidOptions, "TwoLevelSheet does not give an Enclosure"); return; }
            if (TwoLevelSheet && SecondType != null) { Fail(TpmsStatus.InvalidOptions, "TwoLevelSheet is not defined for a hybrid (SecondType)"); return; }
            if (Enclosure && PhaseMap != null) { Fail(TpmsStatus.InvalidOptions, "Enclosure with a graded cell size needs a Grade (a library-derived Jacobian bound), not a general PhaseMap"); return; }
            if (Enclosure && (VolumeFractionAt != null || DomainMesh != null)) { Fail(TpmsStatus.InvalidOptions, "Enclosure needs a box domain and a constant volume fraction"); return; }
            if (MaxCells < 1) { Fail(TpmsStatus.InvalidOptions, "MaxCells must be positive"); return; }
            bool hybrid = SecondType.HasValue;
            if (hybrid != (Blend != null)) { Fail(TpmsStatus.InvalidOptions, "SecondType and Blend are set together"); return; }
            if (hybrid && !Enum.IsDefined(typeof(TpmsType), SecondType.Value)) { Fail(TpmsStatus.InvalidOptions, "unknown SecondType"); return; }
            if (hybrid && VolumeFractionAt != null) { Fail(TpmsStatus.InvalidOptions, "a hybrid (SecondType) has a constant volume fraction per type: not with VolumeFractionAt"); return; }
            if (hybrid && !double.IsNaN(Blend.GradientBound) && !(Blend.GradientBound >= 0 && !double.IsInfinity(Blend.GradientBound))) { Fail(TpmsStatus.InvalidOptions, "the gradient bound of the Blend must be finite and not negative (or NaN for unknown, not with Enclosure)"); return; }
            if (hybrid && Enclosure && double.IsNaN(Blend.GradientBound)) { Fail(TpmsStatus.InvalidOptions, "Enclosure with a hybrid needs a Blend with a finite gradient bound (SigmoidBlend derives one)"); return; }

            // ---- domain in the local frame ----
            AxisAlignedBox3d box = Box;
            DMeshAABBTree3 tree = null;
            double domainVolume;
            Matrix3d toLocal = Rotation.Transpose();
            int domainBodies = 1;
            if (DomainMesh != null) {
                if (DomainMesh.TriangleCount == 0 || !DomainMesh.IsClosed() || !DomainMesh.CheckValidity(false, FailMode.ReturnOnly)) {
                    Fail(TpmsStatus.InvalidDomain, "DomainMesh must be a valid closed mesh"); return;
                }
                if (MeshRobustRepair.NotCleanReason(DomainMesh, false) != "") {
                    Fail(TpmsStatus.InvalidDomain, "DomainMesh must be closed, manifold and oriented: " + MeshRobustRepair.NotCleanReason(DomainMesh, false)); return;
                }
                var local = new DMesh3(DomainMesh, true);
                foreach (int vid in local.VertexIndices())
                    local.SetVertex(vid, toLocal * (local.GetVertex(vid) - Origin));    // (the copy is compact: its ids are not DomainMesh's)
                Vector2d va = MeshMeasurements.VolumeArea(local, local.TriangleIndices(), local.GetVertex);
                if (!(va.x > 0)) { Fail(TpmsStatus.InvalidDomain, "DomainMesh must enclose a positive volume with outward normals"); return; }
                domainVolume = va.x;
                domainBodies = Math.Max(1, CountSolidBodies(local, out _));
                box = local.GetBounds();
                tree = new DMeshAABBTree3(local, true);
                tree.FastWindingNumber(box.Center);   // builds the winding cache before the field is evaluated in parallel
            } else {
                if (!IsFinite(box.Min) || !IsFinite(box.Max) || !(box.Max.x > box.Min.x) || !(box.Max.y > box.Min.y) || !(box.Max.z > box.Min.z)) {
                    Fail(TpmsStatus.InvalidDomain, "Box must be finite with positive extent"); return;
                }
                domainVolume = (box.Max.x - box.Min.x) * (box.Max.y - box.Min.y) * (box.Max.z - box.Min.z);
            }

            // ---- level ----
            double[] table = QuantileTable(Type, Style);
            double fraction = VolumeFraction;
            if (WallThickness > 0) {
                fraction = AreaRatio(Type) * (WallThickness / CellSize);
                if (fraction > 0.95) { Fail(TpmsStatus.InvalidOptions, "WallThickness is too large for the first-order map (fraction > 0.95)"); return; }
            }
            double level = LevelForFraction(table, fraction);
            double level2 = 0, fraction2 = VolumeFraction;
            if (hybrid) {
                TpmsType second = SecondType.Value;
                if (WallThickness > 0) {
                    fraction2 = AreaRatio(second) * (WallThickness / CellSize);
                    if (fraction2 > 0.95) { Fail(TpmsStatus.InvalidOptions, "WallThickness is too large for the first-order map of the second type (fraction > 0.95)"); return; }
                }
                level2 = LevelForFraction(QuantileTable(second, Style), fraction2);
            }
            double k = 2 * Math.PI / CellSize;
            Func<Vector3d, Vector3d> map = Grade != null ? Grade.Map : PhaseMap;
            double gradMax = 0, phaseMax = 0;
            if (map != null) {
                if (Grade != null) {
                    // the derived Jacobian bound holds within the transverse extent of the grade: the domain plus the grid pad (3.5 cubes:
                    // the grid reaches 3 cubes beyond the box, a shifted grid one more)
                    double ext = Grade.TransverseHalfExtent * (1 + 1e-12), pad = 3.5 * CellSize / Divisions;
                    for (int d = 1; d <= 2; ++d) {
                        int ax = (Grade.Axis + d) % 3;
                        if (Math.Abs(box.Min[ax]) + pad > ext || Math.Abs(box.Max[ax]) + pad > ext) {
                            Fail(TpmsStatus.InvalidOptions, "the domain and the grid pad (3.5 cubes) leave the transverse extent " + Grade.TransverseHalfExtent + " of the Grade (axis " + ax + ")"); return;
                        }
                    }
                }
                if (!SamplePhase(map, box, CellSize / Divisions, out gradMax, out phaseMax)) {
                    Fail(TpmsStatus.InvalidOptions, "the phase map must be finite on the domain"); return;
                }
                MinLocalCellSize = gradMax > 0 ? 1 / gradMax : double.PositiveInfinity;
                if (!(gradMax > 0)) { Fail(TpmsStatus.InvalidOptions, "the phase map is constant on the domain"); return; }
                if (CellSize / Divisions > MinLocalCellSize / 4) {
                    Fail(TpmsStatus.InvalidOptions, "the grid does not resolve the smallest local period " + MinLocalCellSize + ": CellSize / Divisions must be at most a quarter of it (set CellSize to the smallest period, raise Divisions)"); return;
                }
            }
            // Thin plain constant-fraction sheets try marching cubes first and fall back to TwoLevelMarchingTetrahedra only when broken (#4513).
            bool explicitTwoLevel = TwoLevelSheet;
            bool plainConstantSheet = Style == TpmsStyle.Sheet && !Enclosure && !hybrid && VolumeFractionAt == null && fraction > 0;
            double wallInCubes = double.PositiveInfinity;
            int minDivisionsForTwoCells = 0;
            if (plainConstantSheet) {
                double minPeriod = map != null ? Math.Min(CellSize, MinLocalCellSize) : CellSize;
                wallInCubes = WallThickness > 0
                    ? (WallThickness / CellSize) * Divisions
                    : (fraction / AreaRatio(Type)) * (minPeriod / CellSize) * Divisions;
                if (wallInCubes > 0) {
                    double needed = Math.Ceiling(AutoTwoLevelMinWallCubes * Divisions / wallInCubes);
                    if (needed <= MaxDivisions) {
                        int neededInt = (int)needed;
                        int candidate = (wallInCubes < AutoTwoLevelMinWallCubes && neededInt <= Divisions) ? Divisions + 1 : neededInt;
                        minDivisionsForTwoCells = candidate <= MaxDivisions ? candidate : 0;
                    }
                }
            }
            bool autoFallbackEligible = !explicitTwoLevel && !DisableAutoTwoLevel && plainConstantSheet && wallInCubes < AutoTwoLevelMinWallCubes;
            double blendTermSum = 0, wmax = 0;
            if (hybrid) {
                blendTermSum = TermSum(Type) + Math.Abs(level) + TermSum(SecondType.Value) + Math.Abs(level2);
                wmax = Blend.GradientBound;
            }
            Func<Vector3d, double> levelAt = null;
            if (VolumeFractionAt != null) {
                Func<Vector3d, double> frac = VolumeFractionAt;
                Vector3d origin = Origin; Matrix3d rot = Rotation;
                levelAt = p => {
                    double fr = frac(origin + rot * p);
                    if (double.IsNaN(fr)) return double.NaN;
                    return LevelForFraction(table, fr);
                };
            } else {
                Level = level;
            }
            SecondLevel = level2;

            // ---- grid (in the lattice frame, anchored at multiples of the cube) ----
            double h = CellSize / Divisions;
            var cells = new int[3];
            var kmin = new double[3];
            double nodes = 1;
            for (int d = 0; d < 3; ++d) {
                kmin[d] = Math.Floor(box.Min[d] / h) - 3;
                double span = Math.Ceiling((box.Max[d] - h * kmin[d]) / h) + 3;
                if (double.IsNaN(span) || span > int.MaxValue / 2) { Fail(TpmsStatus.TooLarge, "the grid does not fit"); return; }
                cells[d] = MathUtil.ToIntSaturating(span);
                nodes *= cells[d] + 1.0;
            }
            if (nodes > MaxCells) { Fail(TpmsStatus.TooLarge, "the grid has " + nodes.ToString("G6") + " nodes, MaxCells is " + MaxCells); return; }

            // The first true of CancelF counts for the whole call: MarchingCubes returns a partial mesh after it, and a CancelF that reports
            // a request only once would answer false when asked again.
            Func<bool> userCancel = CancelF;
            int cancelRequested = 0;
            Func<bool> cancel = () => {
                if (System.Threading.Volatile.Read(ref cancelRequested) != 0) return true;
                if (!userCancel()) return false;
                System.Threading.Volatile.Write(ref cancelRequested, 1);
                return true;
            };

            if (explicitTwoLevel) {
                PassOutcome twoExplicit = RunContourPass(true, box, tree, domainVolume, domainBodies, fraction, level, level2, k, map, gradMax, phaseMax, hybrid, blendTermSum, wmax, levelAt, h, cells, kmin, cancel);
                if (plainConstantSheet && twoExplicit.Status == TpmsStatus.Ok && !IsSheetAccepted(in twoExplicit, domainBodies, fraction)) {
                    string advice = FormatTwoCellAdvice(Divisions, minDivisionsForTwoCells, wallInCubes, WallThickness > 0, includeFallback: false);
                    string looseNote = !string.IsNullOrEmpty(twoExplicit.Message) ? "; " + twoExplicit.Message : "";
                    twoExplicit.Message = "TwoLevelSheet: kept with Status Ok, but outside sheet acceptance (realized volume fraction "
                        + Inv(twoExplicit.RealizedVolumeFraction) + " vs requested " + Inv(fraction)
                        + ", loose parts " + twoExplicit.LoosePartCount + ", domain bodies " + domainBodies + ")"
                        + (advice.Length > 0 ? "; " + advice : "")
                        + looseNote;
                }
                ApplyOutcome(twoExplicit);
                return;
            }
            PassOutcome mc = RunContourPass(false, box, tree, domainVolume, domainBodies, fraction, level, level2, k, map, gradMax, phaseMax, hybrid, blendTermSum, wmax, levelAt, h, cells, kmin, cancel);
            if (!autoFallbackEligible || mc.Status == TpmsStatus.Cancelled || IsSheetAccepted(in mc, domainBodies, fraction)) {
                ApplyOutcome(mc);
                return;
            }
            PassOutcome two = RunContourPass(true, box, tree, domainVolume, domainBodies, fraction, level, level2, k, map, gradMax, phaseMax, hybrid, blendTermSum, wmax, levelAt, h, cells, kmin, cancel);
            if (two.Status == TpmsStatus.Cancelled) {
                ApplyOutcome(two);
                return;
            }
            // Option C (#4513): when marching cubes returned Ok, the branch below is unreachable so all Ok-on-MC cases stay unchanged by construction.
            if (mc.Status == TpmsStatus.NotResolved) {
                if (IsSheetAccepted(in two, domainBodies, fraction)) {
                    ApplyOutcome(two);
                    return;
                }
                ApplyOutcome(BuildNotResolvedFallbackOutcome(in mc, in two, fraction, domainBodies, Divisions, minDivisionsForTwoCells, wallInCubes, WallThickness > 0));
                return;
            }
            ApplyOutcome(TwoLevelIsBetter(mc, two, fraction) ? two : mc);
        }

        static string Inv(double x) { return x.ToString("R", System.Globalization.CultureInfo.InvariantCulture); }

        static string FormatTwoCellAdvice(int currentDivisions, int minDivisionsForTwoCells, double wallInCubes, bool hasWallThickness, bool includeFallback)
        {
            if (wallInCubes < AutoTwoLevelMinWallCubes) {
                if (minDivisionsForTwoCells > currentDivisions && minDivisionsForTwoCells <= MaxDivisions)
                    return "raise Divisions to at least " + minDivisionsForTwoCells + " for a wall of at least 2 cells";
                return hasWallThickness
                    ? "use a thicker wall or a smaller CellSize (a wall of at least 2 cells needs more than " + MaxDivisions + " Divisions)"
                    : "use a larger VolumeFraction (thicker wall; a wall of at least 2 cells needs more than " + MaxDivisions + " Divisions)";
            }
            return includeFallback ? "raise Divisions" : "";
        }

        static bool IsSheetAccepted(in PassOutcome o, int domainBodies, double targetFraction)
        {
            return o.Status == TpmsStatus.Ok
                && o.SolidBodyCount <= domainBodies
                && Math.Abs(o.RealizedVolumeFraction - targetFraction) <= AutoTwoLevelMaxVolumeErrorRatio * targetFraction;
        }

        static PassOutcome BuildNotResolvedFallbackOutcome(
            in PassOutcome mc,
            in PassOutcome two,
            double targetFraction,
            int domainBodies,
            int currentDivisions,
            int minDivisionsForTwoCells,
            double wallInCubes,
            bool hasWallThickness)
        {
            bool useTwo = two.Status == TpmsStatus.Ok || two.RealizedVolumeFraction > mc.RealizedVolumeFraction;
            PassOutcome better = useTwo ? two : mc;
            int betterLoose = better.SolidBodyCount > 1 ? better.SolidBodyCount - 1 : 0;
            string divAdvice = FormatTwoCellAdvice(currentDivisions, minDivisionsForTwoCells, wallInCubes, hasWallThickness, includeFallback: true);
            string msg = "Sheet: marching cubes returned NotResolved and TwoLevelSheet did not meet sheet acceptance "
                + "(best attempt realized volume fraction " + Inv(better.RealizedVolumeFraction)
                + " vs requested " + Inv(targetFraction)
                + ", loose parts " + betterLoose
                + ", domain bodies " + domainBodies
                + "); " + divAdvice + ", or set TwoLevelSheet = true to keep the finer mesh";
            return new PassOutcome {
                Status = TpmsStatus.NotResolved,
                Message = msg,
                Mesh = null,
                RealizedVolumeFraction = better.RealizedVolumeFraction,
                MeanWallThickness = better.MeanWallThickness,
                ComponentCount = 0,
                LoosePartCount = 0,
                SolidBodyCount = 0,
                TwoLevelSheetUsed = false,
                SelfIntersectionsFound = 0,
                CellsEvaluated = better.CellsEvaluated,
                GridShiftsUsed = better.GridShiftsUsed,
                IsoValueUsed = better.IsoValueUsed,
                LastGridMin = better.LastGridMin,
                LipschitzBoundUsed = better.LipschitzBoundUsed,
                NotCleanReason = ""
            };
        }

        static bool TwoLevelIsBetter(in PassOutcome mc, in PassOutcome two, double targetFraction)
        {
            bool mcOk = mc.Status == TpmsStatus.Ok;
            bool twoOk = two.Status == TpmsStatus.Ok;
            if (twoOk != mcOk) return twoOk;
            if (!mcOk) return false;
            if (two.LoosePartCount != mc.LoosePartCount) return two.LoosePartCount < mc.LoosePartCount;
            return Math.Abs(two.RealizedVolumeFraction - targetFraction) < Math.Abs(mc.RealizedVolumeFraction - targetFraction);
        }

        static int CountSolidBodies(DMesh3 mesh, out int componentCount)
        {
            return CountSolidBodies(mesh, out componentCount, out _, out _, out _, null);
        }

        static int CountSolidBodies(DMesh3 mesh, out int componentCount, out double totalPosVol, out double maxPosVol, out double secondPosVol, List<KeyValuePair<int[], double>> posShells = null)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            componentCount = comps.Count;
            int solidCount = 0;
            totalPosVol = 0.0;
            maxPosVol = 0.0;
            secondPosVol = 0.0;
            for (int ci = 0; ci < comps.Count; ++ci) {
                int[] tris = comps.Components[ci].Indices;
                if (tris.Length == 0) continue;
                Vector3d o = mesh.GetVertex(mesh.GetTriangle(tris[0]).a);
                double vol = MeshMeasurements.VolumeArea(mesh, tris, vid => mesh.GetVertex(vid) - o).x;
                if (vol > 0) {
                    ++solidCount;
                    totalPosVol += vol;
                    if (posShells != null) posShells.Add(new KeyValuePair<int[], double>(tris, vol));
                    if (vol >= maxPosVol) {
                        secondPosVol = maxPosVol;
                        maxPosVol = vol;
                    } else if (vol > secondPosVol) {
                        secondPosVol = vol;
                    }
                }
            }
            return solidCount;
        }

        static string FormatLoosePercent(double pct)
        {
            if (pct > 0 && pct < 0.0001) return "<0.0001";
            return pct.ToString("0.####", System.Globalization.CultureInfo.InvariantCulture);
        }

        static string FormatLoosePartsMessage(int looseParts, double totalPosVol, double maxPosVol, double secondPosVol)
        {
            double looseVol = Math.Max(0.0, totalPosVol - maxPosVol);
            double loosePct = totalPosVol > 0 ? 100.0 * looseVol / totalPosVol : 0.0;
            double largestPct = totalPosVol > 0 ? 100.0 * secondPosVol / totalPosVol : 0.0;
            string sPct = FormatLoosePercent(loosePct);
            string sMax = FormatLoosePercent(largestPct);
            string noun = looseParts == 1 ? "loose part" : "loose parts";
            return "Result has " + looseParts + " " + noun + " (" + sPct + "% of solid volume, largest " + sMax + "%); kept as generated";
        }

        static string FormatMultiBodyLoosePartsMessage(
            DMesh3 result,
            List<KeyValuePair<int[], double>> resultShells,
            DMeshAABBTree3 domainTree,
            Vector3d origin,
            Matrix3d toLocal,
            int overallLoose,
            double totalPosVol)
        {
            DMesh3 local = domainTree.Mesh;
            var dComps = new MeshConnectedComponents(local);
            dComps.FindConnectedT();
            var posBodies = new List<int[]>();
            var posVols = new List<double>();
            var bodyBoxes = new List<AxisAlignedBox3d>();
            var negBodies = new List<int[]>();
            var negVols = new List<double>();
            var triToBody = new int[local.MaxTriangleID];
            for (int i = 0; i < triToBody.Length; ++i) triToBody[i] = -1;

            for (int ci = 0; ci < dComps.Count; ++ci) {
                int[] tris = dComps.Components[ci].Indices;
                if (tris.Length == 0) continue;
                Vector3d o = local.GetVertex(local.GetTriangle(tris[0]).a);
                double vol = MeshMeasurements.VolumeArea(local, tris, vid => local.GetVertex(vid) - o).x;
                if (vol > 0) {
                    int bi = posBodies.Count;
                    posBodies.Add(tris);
                    posVols.Add(vol);
                    AxisAlignedBox3d bb = AxisAlignedBox3d.Empty;
                    for (int k = 0; k < tris.Length; ++k) {
                        Index3i t = local.GetTriangle(tris[k]);
                        triToBody[tris[k]] = bi;
                        bb.Contain(local.GetVertex(t.a));
                        bb.Contain(local.GetVertex(t.b));
                        bb.Contain(local.GetVertex(t.c));
                    }
                    bodyBoxes.Add(bb);
                } else if (vol < 0) {
                    negBodies.Add(tris);
                    negVols.Add(vol);
                }
            }

            int B = posBodies.Count;
            if (B <= 1) {
                double maxV = 0, secV = 0;
                for (int i = 0; i < resultShells.Count; ++i) {
                    double v = resultShells[i].Value;
                    if (v >= maxV) { secV = maxV; maxV = v; }
                    else if (v > secV) { secV = v; }
                }
                return FormatLoosePartsMessage(overallLoose, totalPosVol, maxV, secV);
            }

            var bodyTrees = new DMeshAABBTree3[B];
            DMeshAABBTree3 EnsureBodyTree(int bi)
            {
                if (bodyTrees[bi] == null) {
                    var bt = new DMeshAABBTree3(BuildSubmesh(local, posBodies[bi]), true);
                    bt.FastWindingNumber(bodyBoxes[bi].Center);
                    bodyTrees[bi] = bt;
                }
                return bodyTrees[bi];
            }

            var cavTrees = new DMeshAABBTree3[negBodies.Count];
            DMeshAABBTree3 EnsureCavTree(int ci)
            {
                if (cavTrees[ci] == null) {
                    int[] tris = negBodies[ci];
                    var ct = new DMeshAABBTree3(BuildSubmesh(local, tris), true);
                    ct.FastWindingNumber(local.GetVertex(local.GetTriangle(tris[0]).a));
                    cavTrees[ci] = ct;
                }
                return cavTrees[ci];
            }

            // Assign each cavity shell to its smallest enclosing positive body so result shells near a cavity wall map to their owner body.
            List<int>[] ownedCavities = negBodies.Count > 0 ? new List<int>[B] : null;
            if (negBodies.Count > 0) {
                var posOrder = new int[B];
                for (int i = 0; i < B; ++i) posOrder[i] = i;
                Array.Sort(posOrder, (a, b) => {
                    int cmp = posVols[a].CompareTo(posVols[b]);
                    return cmp != 0 ? cmp : a.CompareTo(b);
                });
                for (int ci = 0; ci < negBodies.Count; ++ci) {
                    int[] ctris = negBodies[ci];
                    Vector3d v0 = local.GetVertex(local.GetTriangle(ctris[0]).a);
                    int owner = -1;
                    for (int k = 0; k < B; ++k) {
                        int bi = posOrder[k];
                        if (!bodyBoxes[bi].Contains(v0)) continue;
                        if (EnsureBodyTree(bi).FastWindingNumber(v0) > 0.5) {
                            owner = bi;
                            break;
                        }
                    }
                    if (owner >= 0) {
                        for (int k = 0; k < ctris.Length; ++k) triToBody[ctris[k]] = owner;
                        if (ownedCavities[owner] == null) ownedCavities[owner] = new List<int>();
                        ownedCavities[owner].Add(ci);
                    }
                }
            }

            // Merge intersecting/touching bodies (including gaps within 1e-6 of the domain diagonal from round-off)
            // and bodies nested strictly inside another body's solid (not inside a cavity).
            AxisAlignedBox3d domainBounds = AxisAlignedBox3d.Empty;
            for (int i = 0; i < B; ++i) domainBounds.Contain(bodyBoxes[i]);
            double touchGap = 1e-6 * domainBounds.DiagonalLength;
            bool checkGap = touchGap > 0 && touchGap * touchGap > 0 && MathUtil.IsFinite(touchGap * touchGap);

            var parent = new int[B];
            for (int i = 0; i < B; ++i) parent[i] = i;
            int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            void Union(int a, int b)
            {
                int ra = Find(a), rb = Find(b);
                if (ra == rb) return;
                if (ra < rb) parent[rb] = ra; else parent[ra] = rb;
            }

            var bxOrder = new int[B];
            for (int i = 0; i < B; ++i) bxOrder[i] = i;
            Array.Sort(bxOrder, (a, b) => {
                int cmp = bodyBoxes[a].Min.x.CompareTo(bodyBoxes[b].Min.x);
                return cmp != 0 ? cmp : a.CompareTo(b);
            });
            for (int a = 0; a < B; ++a) {
                int i = bxOrder[a];
                AxisAlignedBox3d bi = bodyBoxes[i];
                AxisAlignedBox3d pbi = bi;
                pbi.Expand(touchGap);
                for (int b = a + 1; b < B; ++b) {
                    int j = bxOrder[b];
                    AxisAlignedBox3d bj = bodyBoxes[j];
                    if (bj.Min.x > pbi.Max.x) break;
                    if (Find(i) == Find(j) || !pbi.IntersectsOrTouches(bj)) continue;
                    bool boxTouches = bi.IntersectsOrTouches(bj);
                    if (boxTouches && EnsureBodyTree(i).TestIntersection(EnsureBodyTree(j))) {
                        Union(i, j);
                        continue;
                    }
                    if (checkGap && EnsureBodyTree(i).FindNearestTriangles(EnsureBodyTree(j), null, out _, touchGap) != Index2i.Max) {
                        Union(i, j);
                        continue;
                    }
                    if (!boxTouches) continue;
                    int inner = posVols[i] <= posVols[j] ? i : j;
                    int outer = inner == i ? j : i;
                    if (bodyBoxes[outer].Contains(bodyBoxes[inner])) {
                        Vector3d vi = local.GetVertex(local.GetTriangle(posBodies[inner][0]).a);
                        double w = EnsureBodyTree(outer).FastWindingNumber(vi);
                        if (w > 0.5 && ownedCavities != null && ownedCavities[outer] != null) {
                            List<int> cavs = ownedCavities[outer];
                            for (int c = 0; c < cavs.Count; ++c)
                                w += EnsureCavTree(cavs[c]).FastWindingNumber(vi);
                        }
                        if (w > 0.5) Union(i, j);
                    }
                }
            }

            var groupOf = new int[B];
            for (int i = 0; i < B; ++i) groupOf[i] = -1;
            int bodyGroups = 0;
            for (int i = 0; i < B; ++i) {
                int r = Find(i);
                if (groupOf[r] < 0) groupOf[r] = bodyGroups++;
                groupOf[i] = groupOf[r];
            }

            var gCount = new int[bodyGroups];
            var gSum = new double[bodyGroups];
            var gMax = new double[bodyGroups];
            var gSecond = new double[bodyGroups];
            var votes = new Dictionary<int, int>();

            for (int ri = 0; ri < resultShells.Count; ++ri) {
                int[] tris = resultShells[ri].Key;
                double vol = resultShells[ri].Value;
                int samples = tris.Length < 16 ? tris.Length : 16;
                votes.Clear();
                for (int s = 0; s < samples; ++s) {
                    int tid = tris[(int)((long)s * tris.Length / samples)];
                    Index3i t = result.GetTriangle(tid);
                    Vector3d c = (result.GetVertex(t.a) + result.GetVertex(t.b) + result.GetVertex(t.c)) * (1.0 / 3.0);
                    Vector3d lp = toLocal * (c - origin);
                    int dt = domainTree.FindNearestTriangle(lp);
                    if (dt < 0 || dt >= triToBody.Length) continue;
                    int owner = triToBody[dt];
                    if (owner < 0) continue;
                    int g = groupOf[owner];
                    votes.TryGetValue(g, out int cnt);
                    votes[g] = cnt + 1;
                }
                int bestG = 0, bestV = -1;
                foreach (var kv in votes) {
                    if (kv.Value > bestV || (kv.Value == bestV && kv.Key < bestG)) {
                        bestG = kv.Key;
                        bestV = kv.Value;
                    }
                }
                gCount[bestG]++;
                gSum[bestG] += vol;
                if (vol >= gMax[bestG]) {
                    gSecond[bestG] = gMax[bestG];
                    gMax[bestG] = vol;
                } else if (vol > gSecond[bestG]) {
                    gSecond[bestG] = vol;
                }
            }

            int perBodyLoose = 0;
            double perBodyLooseVol = 0.0;
            double largestLoose = 0.0;
            for (int g = 0; g < bodyGroups; ++g) {
                if (gCount[g] > 1) {
                    perBodyLoose += gCount[g] - 1;
                    perBodyLooseVol += Math.Max(0.0, gSum[g] - gMax[g]);
                    if (gSecond[g] > largestLoose) largestLoose = gSecond[g];
                }
            }

            string bodyLabel = bodyGroups == B
                ? bodyGroups + " domain bodies"
                : bodyGroups + (bodyGroups == 1 ? " domain piece (" : " domain pieces (") + B + " bodies)";
            string overallNote = overallLoose != perBodyLoose
                ? overallLoose + " beyond largest overall"
                : "";
            if (perBodyLoose == 0)
                return "";
            double loosePct = totalPosVol > 0 ? 100.0 * perBodyLooseVol / totalPosVol : 0.0;
            double largestPct = totalPosVol > 0 ? 100.0 * largestLoose / totalPosVol : 0.0;
            string sPct = FormatLoosePercent(loosePct);
            string sMax = FormatLoosePercent(largestPct);
            string noun = perBodyLoose == 1 ? "loose part" : "loose parts";
            return "Result has " + perBodyLoose + " " + noun + " within " + bodyLabel
                + " (" + sPct + "% of solid volume, largest " + sMax + "%"
                + (overallNote.Length > 0 ? "; " + overallNote : "")
                + "); kept as generated";
        }

        static DMesh3 BuildSubmesh(DMesh3 src, int[] tris)
        {
            var sub = new DMesh3(MeshComponents.None);
            var map = new Dictionary<int, int>();
            int MapV(int vid)
            {
                if (!map.TryGetValue(vid, out int nv)) {
                    nv = sub.AppendVertex(src.GetVertex(vid));
                    map[vid] = nv;
                }
                return nv;
            }
            for (int i = 0; i < tris.Length; ++i) {
                Index3i t = src.GetTriangle(tris[i]);
                sub.AppendTriangle(MapV(t.a), MapV(t.b), MapV(t.c));
            }
            return sub;
        }

        struct PassOutcome
        {
            public TpmsStatus Status;
            public string Message;
            public DMesh3 Mesh;
            public double RealizedVolumeFraction;
            public double MeanWallThickness;
            public int ComponentCount;
            public int LoosePartCount;
            public int SolidBodyCount;
            public bool TwoLevelSheetUsed;
            public int SelfIntersectionsFound;
            public long CellsEvaluated;
            public int GridShiftsUsed;
            public double IsoValueUsed;
            public Vector3d LastGridMin;
            public double LipschitzBoundUsed;
            public string NotCleanReason;
        }

        void ApplyOutcome(in PassOutcome o)
        {
            Status = o.Status;
            Message = o.Message ?? "";
            Mesh = o.Mesh;
            RealizedVolumeFraction = o.RealizedVolumeFraction;
            MeanWallThickness = o.MeanWallThickness;
            ComponentCount = o.ComponentCount;
            LoosePartCount = o.LoosePartCount;
            TwoLevelSheetUsed = o.TwoLevelSheetUsed;
            SelfIntersectionsFound = o.SelfIntersectionsFound;
            CellsEvaluated = o.CellsEvaluated;
            GridShiftsUsed = o.GridShiftsUsed;
            IsoValueUsed = o.IsoValueUsed;
            LastGridMin = o.LastGridMin;
            LipschitzBoundUsed = o.LipschitzBoundUsed;
            NotCleanReason = o.NotCleanReason ?? "";
        }

        PassOutcome RunContourPass(
            bool useTwoLevel,
            AxisAlignedBox3d box,
            DMeshAABBTree3 tree,
            double domainVolume,
            int domainBodies,
            double fraction,
            double level,
            double level2,
            double k,
            Func<Vector3d, Vector3d> map,
            double gradMax,
            double phaseMax,
            bool hybrid,
            double blendTermSum,
            double wmax,
            Func<Vector3d, double> levelAt,
            double h,
            int[] cells,
            double[] kmin,
            Func<bool> cancel)
        {
            var o = new PassOutcome {
                Status = TpmsStatus.InvalidOptions,
                Message = "",
                NotCleanReason = "",
                LastGridMin = LastGridMin
            };
            double mapGradientRatio = 1;                  // sampled / bounded phase gradient (1 for the constant lattice)
            double jac = 1 / CellSize;                    // bound of the Jacobian of the phase (periods per length)
            if (map != null) {
                jac = Grade != null ? Grade.JacobianBound : 1.5 * gradMax;
                // A derived bound far above the phase gradient of this domain (a LinearGrade with a wide transverse extent, or a box at the
                // coarse end of the grade) makes the normalised field so flat that every node of the box was within Snap of the level and the
                // solid box came back as Ok. Only the Enclosure needs the proven bound: else such a Grade is normalised as a PhaseMap is.
                // TwoLevelSheet has its own sliver guard and keeps the bound.
                if (Grade != null && !Enclosure && !useTwoLevel && jac > LooseGradeBoundFactor * 1.5 * gradMax) jac = 1.5 * gradMax;
                mapGradientRatio = Math.Min(1, gradMax / jac);   // the guard scales with the sampled over the bounded phase gradient too
            }
            double lw = map == null ? GradientBound(Type) * k : GradientBound(Type) * 2 * Math.PI * jac;       // Lipschitz bound of g in length units
            if (hybrid) {
                // grad h = w grad g_A + (1 - w) grad g_B + (g_A - c_A - g_B + c_B) grad w (section 9.2): the phase part is the larger type bound, the
                // weight part uses |g_X - c_X| <= TermSum(X) + |c_X|
                double phaseScale = map == null ? k : 2 * Math.PI * jac;
                lw = Math.Max(GradientBound(Type), GradientBound(SecondType.Value)) * phaseScale + (double.IsNaN(wmax) ? 0 : blendTermSum * wmax);
            }
            if (!(lw > 0 && lw < double.MaxValue / 4)) {
                o.Status = TpmsStatus.InvalidOptions;
                o.Message = "the Lipschitz bound of the field is not finite and positive (with a hybrid: the gradient bound of the Blend is too large to normalise the field)";
                return o;
            }
            o.LipschitzBoundUsed = lw;

            // The sliver guard in field units: SliverGuardCubeFraction of a cube times the ratio of the true gradient scale to the proven bound
            // Lw (the bound is loose for some types: Schwarz D and Neovius by about 4). The guard band is then the same fraction of the f
            // change per edge for every type, and the crossing distance of 2^-8 of an edge holds against the sampled maximum change per
            // edge. The ratio is a sampled estimate and only sizes the guard: the result is certified separately, and the enclosure pad
            // pays 2 Snap in field units whatever Snap is.
            double ratio = hybrid ? Math.Max(GradientRatio(Type), GradientRatio(SecondType.Value)) : GradientRatio(Type);   // a hybrid: the larger ratio (a larger guard only grows the solid)
            // a hybrid's Lw includes the weight term, so the phase part of the normalised gradient is only phaseLw / lw of the single type's: the guard is scaled by it, which
            // keeps the guard band the same fraction of the f change per edge (in field units Snap * Lw is then the single type's)
            double guardScale = hybrid ? Math.Max(GradientBound(Type), GradientBound(SecondType.Value)) * (map == null ? k : 2 * Math.PI * jac) / lw : 1;
            double snap = h * SliverGuardCubeFraction * Math.Max(ratio * mapGradientRatio, 1.0 / 16) * guardScale;

            // ---- enclosure preconditions ----
            double isoValue = 0;
            double enclosureUnit = 0;
            if (Enclosure) {
                double maxCoord = 0;
                for (int d = 0; d < 3; ++d)
                    maxCoord = Math.Max(maxCoord, Math.Max(Math.Abs(h * (kmin[d] - 1)), Math.Abs(h * (kmin[d] + cells[d] + 2))));
                if (maxCoord <= 0) maxCoord = h;
                double s = MathUtil.IsFinite(maxCoord) ? g3.CoreMathPort.CoreMath.Ldexp(1.0, MathUtil.CeilLog2(maxCoord)) : maxCoord;   // #1612: the exact ceiling
                while (s < maxCoord) s *= 2;
                double unit = s * 9.094947017729282e-13 /* 2^-40 */;
                enclosureUnit = unit;
                if (s / CellSize > 1048576.0 /* 2^20 */) {
                    o.Status = TpmsStatus.InvalidOptions;
                    o.Message = "Enclosure: the domain extends over too many periods for the proven phase error bound (coordinate / CellSize > 2^20)";
                    return o;
                }
                if (h > s || !IsMultiple(h, unit) || !IsMultiple(h * kmin[0], unit) || !IsMultiple(h * kmin[1], unit) || !IsMultiple(h * kmin[2], unit)) {
                    o.Status = TpmsStatus.InvalidOptions;
                    o.Message = "Enclosure needs an exact dyadic grid: the cube size and the grid origin must be multiples of 2^-40 of the power of two above the largest coordinate (eg a dyadic CellSize / Divisions)";
                    return o;
                }
                const double u = 1.1102230246251565e-16;     // 2^-53
                // evaluation error of g in normalised units: terms (64 u per unit of term sum) / (Lw s); the phase error is 4 u
                // (with a Grade the phase term is 4 u |phase| / (J s) and assumes the map is evaluated to a relative error of 4 u)
                double eNorm = hybrid
                    ? EnclosureErrorBlend(Type, SecondType.Value, lw, s, map != null, phaseMax, jac, h, blendTermSum, wmax)
                    : EnclosureError(Type, lw, s, map != null, phaseMax, jac, h);
                if (!(eNorm <= 9.313225746154785e-10 /* 2^-30 */)) {
                    o.Status = TpmsStatus.InvalidOptions;
                    o.Message = "Enclosure: the domain is too small against the period for the proven error bound";
                    return o;
                }
                // + 2 Snap: the sliver guard moves node values by less than 2 Snap (one-sided, down), a sample error e in the sense of the
                // audit's rule "level above half diagonal + e + S E"; the pad pays for it although a one-sided error would need less
                isoValue = Math.Sqrt(3.0) * h / 2 + 2 * snap + s * (1.4901161193847656e-08 /* 2^-26 */ + 4 * eNorm);
                // the samples of the outermost nodes are at least 1.2 cubes above the box; they must stay above the level
                if (!(isoValue < 1.2 * h)) {
                    o.Status = TpmsStatus.InvalidOptions;
                    o.Message = "Enclosure: the cube is too small against the coordinates for the proven level pad (reduce the number of cubes)";
                    return o;
                }
            }

            o.IsoValueUsed = isoValue;
            var field = new FieldFunction {
                Type = Type, Style = Style, K = k, PhaseMap = map, Level = level, InvLipschitz = 1.0 / lw, LevelAt = levelAt, Iso = isoValue, Snap = snap,
                Hybrid = hybrid, Type2 = hybrid ? SecondType.Value : Type, Level2 = level2, Weight = hybrid ? Blend.Weight : null,
                UseBox = tree == null, Center = box.Center, Half = new Vector3d(box.Width / 2, box.Height / 2, box.Depth / 2),
                DomainDistance = tree == null ? null : MeshDomainDistance(tree, box)
            };
            if (tree == null) {
                // the planes of the box as written: Center +- Half must reproduce Min and Max
                field.Center = new Vector3d((box.Min.x + box.Max.x) / 2, (box.Min.y + box.Max.y) / 2, (box.Min.z + box.Max.z) / 2);
                field.Half = new Vector3d((box.Max.x - box.Min.x) / 2, (box.Max.y - box.Min.y) / 2, (box.Max.z - box.Min.z) / 2);
            }

            // ---- contouring, with grid shifts when a sample lies on the level or a sliver appears ----
            // The first grid is moved by half a cube so that the planes of an aligned box fall between nodes.
            DomainDirectCalls = 0;
            DomainSignOnlyCalls = 0;
            DomainSkippedCalls = 0;
            DMesh3 result = null;
            Vector3i gridCells = Vector3i.Zero;
            Vector2d vol = Vector2d.Zero;
            string last = "";
            string reason = "";
            for (int attempt = 0; attempt < GridShifts.Length; ++attempt) {
                if (cancel()) { o.Status = TpmsStatus.Cancelled; o.Message = "cancelled"; return o; }
                o.GridShiftsUsed = attempt;
                double shift = Enclosure ? DyadicGridShifts[attempt] : GridShifts[attempt];
                var min = new Vector3d(h * (kmin[0] - shift), h * (kmin[1] - shift), h * (kmin[2] - shift));
                if (Enclosure && !(IsMultiple(min.x, enclosureUnit) && IsMultiple(min.y, enclosureUnit) && IsMultiple(min.z, enclosureUnit))) {
                    last = "the shifted grid is not exactly representable"; result = null; continue;   // never an inexact grid under Enclosure (h*0.125 is a multiple of the unit only for a cube of at least 8 units, so for tiny cubes the later shifts are skipped: harmless, ContouringFailed)
                }
                // (int)((Max - Min) / h) + 1 = cells, independent of rounding: Max is half a cube above the last full cube
                if (RejectAttempt != null && RejectAttempt(attempt)) { last = "attempt rejected"; result = null; continue; }
                o.LastGridMin = min;
                // the sines and cosines at the nodes of this grid (cells + 1 nodes per axis, a few more for the rounding of the count)
                field.Grid = DisableAxisTables ? null
                    : new GridTrig(min, h, cells[0] + 4, cells[1] + 4, cells[2] + 4, field.K, NeedsDoubleAngle(Type) || (hybrid && NeedsDoubleAngle(SecondType.Value)),
                                   map == null, map != null && !DisableNodeValues && (cells[0] + 4.0) * (cells[1] + 4.0) * (cells[2] + 4.0) <= NodeValueCacheMaxNodes);
                DomainBlockCache blocks = null;
                if (tree != null) {
                    if (!DisableDomainBlocks) {
                        blocks = new DomainBlockCache(tree, box, min, h, cells[0] + 4, cells[1] + 4, cells[2] + 4);
                        double skipPad = 2.0 * h + Math.Abs(isoValue) + snap + blocks.UlpPad;
                        bool gIs1Lipschitz = map == null && !hybrid && levelAt == null;
                        DomainBlockCache localBlocks = blocks;
                        field.DomainDistance = p => localBlocks.EvalDomainOnly(ref p, skipPad);
                        field.DomainMaxWithG = (p, g) => localBlocks.EvalMaxWithG(ref p, g, gIs1Lipschitz, skipPad);
                    } else {
                        field.DomainDistance = MeshDomainDistance(tree, box);
                        field.DomainMaxWithG = (p, g) => MathUtil.MaxExact(g, EvalDirectDomainDistance(tree, box, p));
                    }
                } else {
                    field.DomainDistance = null;
                    field.DomainMaxWithG = null;
                }
                var max = new Vector3d(min.x + h * (cells[0] - 0.5), min.y + h * (cells[1] - 0.5), min.z + h * (cells[2] - 0.5));
                try {
                    if (useTwoLevel) {
                        var two = new TwoLevelMarchingTetrahedra {
                            Field = new PartFunction(field.SheetValue), HalfWidthF = field.SheetHalfWidth, Domain = new PartFunction(field.DomainValue),
                            Bounds = new AxisAlignedBox3d(min, max), CellSize = h, SliverGuard = SliverGuardCubeFraction > 0 ? 1.0 / 256 : 0,
                            ParallelCompute = ParallelCompute, CancelF = cancel, MaxGridNodes = Math.Max(MaxCells, 1)
                        };
                        two.Generate();
                        result = two.Mesh; gridCells = two.CellDimensions;
                    } else {
                        var mc = new MarchingCubes {
                            Implicit = field, Bounds = new AxisAlignedBox3d(min, max), CubeSize = h, IsoValue = isoValue,
                            RootMode = MarchingCubes.RootfindingModes.LinearEdges, ParallelCompute = ParallelCompute, CancelF = cancel
                        };
                        mc.Generate();
                        result = mc.Mesh; gridCells = mc.CellDimensions;
                    }
                } catch (InvalidOperationException e) {
                    // TwoLevelSheet throws on a node without a finite half width: a NaN of VolumeFractionAt is the caller's, not a bad grid
                    if (field.LevelNaN) { o.Status = TpmsStatus.ContouringFailed; o.Message = "VolumeFractionAt returned NaN"; return o; }
                    last = e.Message; result = null; continue;
                } catch (ArgumentException e) {
                    o.Status = TpmsStatus.ContouringFailed; o.Message = e.Message; return o;
                } finally {
                    if (CountTableLookups && blocks != null) {
                        DomainDirectCalls += blocks.DirectCalls;
                        DomainSignOnlyCalls += blocks.SignOnlyCalls;
                        DomainSkippedCalls += blocks.SkippedCalls;
                    }
                }
                if (cancel() || result == null) { o.Status = TpmsStatus.Cancelled; o.Message = "cancelled"; return o; }
                if (field.WeightNaN) { o.Status = TpmsStatus.ContouringFailed; o.Message = "the blend weight returned NaN"; return o; }
                if (field.LevelNaN) { o.Status = TpmsStatus.ContouringFailed; o.Message = "VolumeFractionAt returned NaN"; return o; }
                if (result.TriangleCount == 0) {
                    // a plain sheet realized nothing of the requested fraction: the extreme case of the NotResolved rule below
                    if (!AllowUnresolved && !Enclosure && !useTwoLevel && Style == TpmsStyle.Sheet && !hybrid && VolumeFractionAt == null && fraction > 0) {
                        o.CellsEvaluated = MathUtil.ToLongSaturating((gridCells.x + 1.0) * (gridCells.y + 1.0) * (gridCells.z + 1.0));
                        o.Status = TpmsStatus.NotResolved;
                        o.Message = "Sheet: no wall is left in this domain: the wall is thinner than about two cubes (CellSize / Divisions) and marching cubes "
                            + "loses it, or the domain is smaller than a period and lies between the walls; set TwoLevelSheet = true or raise Divisions";
                        return o;
                    }
                    o.Status = TpmsStatus.ContouringFailed; o.Message = "the lattice is empty in this domain"; return o;
                }
                // volume and area in the lattice frame (no cancellation from a far origin), then to world coordinates
                vol = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex);
                ToWorld(result);
                // ---- certificate of the result, on the returned (world) coordinates ----
                // #1569: the rounding of Origin + Rotation * v moves a vertex by up to about an ulp of its world coordinates. Far from the
                // origin (eg 1e13 with a cube of 1/32, an ulp of 2e-3) that collapses and crosses triangles of a mesh that was clean in the
                // lattice frame. No a-priori bound can rule this out cheaply: it would need the smallest separation of non-adjacent triangles,
                // which the exact self-intersection check does not compute. So the certificate runs once, after the transform, on the mesh that
                // is returned (the same cost as before: the lattice-frame check is not repeated). With the identity transform the coordinates
                // are the lattice coordinates (0 + v = v), and wherever both frames are clean the result is the same as before.
                reason = MeshRobustRepair.NotCleanReason(result, VerifySelfIntersections);
                // a node with a field value within rounding of the level makes a sliver triangle: another grid avoids it
                // (only when degenerate triangles are the sole reason; a combined reason is reported, not retried)
                if (reason == "degenerate triangles" && attempt + 1 < GridShifts.Length) { last = reason; result = null; continue; }
                break;
            }
            if (result == null) { o.Status = TpmsStatus.ContouringFailed; o.Message = "no grid shift gave a valid contouring: " + last; return o; }
            o.CellsEvaluated = MathUtil.ToLongSaturating((gridCells.x + 1.0) * (gridCells.y + 1.0) * (gridCells.z + 1.0));
            if (reason != "") {
                o.NotCleanReason = reason;
                if (reason.Contains("self-intersection")) {
                    o.SelfIntersectionsFound = 1;   // the check stops at the first reason; the count is not available here
                    o.Status = TpmsStatus.SelfIntersecting;
                    o.Message = "the result self-intersects: " + reason;
                } else {
                    o.Status = TpmsStatus.NotClean;
                    o.Message = "the result is not clean: " + reason;
                }
                return o;
            }

            o.RealizedVolumeFraction = vol.x / domainVolume;
            o.MeanWallThickness = vol.y > 0 ? 2 * vol.x / vol.y : 0;
            // #1596: a result that is not the lattice asked for is refused (NotResolved, no mesh); the realized values stay set
            string inv(double x) { return x.ToString("R", System.Globalization.CultureInfo.InvariantCulture); }
            double grown = Enclosure ? (box.Width + 2 * isoValue) * (box.Height + 2 * isoValue) * (box.Depth + 2 * isoValue) : 0;
            double filled = Enclosure ? vol.x / grown : 0;     // the part of the box grown by the margin that the enclosure fills (a box domain only)
            if (!AllowUnresolved && Enclosure && filled >= EnclosureRefusalFraction) {
                int need = MinDivisionsForEnclosure();
                o.Status = TpmsStatus.NotResolved;
                o.Message = "Enclosure: the result fills " + inv(filled) + " of the box grown by the margin (at least " + inv(EnclosureRefusalFraction)
                    + "; RealizedVolumeFraction " + inv(o.RealizedVolumeFraction) + "): the error margin of the enclosure is larger than the voids of the lattice, so the result is the solid box (enlarged by the margin), not a lattice; use a smaller CellSize / more Divisions"
                    + (need > 0 ? " (MinDivisionsForEnclosure: " + need + ")" : "");
                return o;
            }
            if (!AllowUnresolved && !Enclosure && !useTwoLevel && Style == TpmsStyle.Sheet && !hybrid && VolumeFractionAt == null
                && fraction > 0 && o.RealizedVolumeFraction < SheetRefusalRatio * fraction) {
                o.SolidBodyCount = CountSolidBodies(result, out _);
                o.Status = TpmsStatus.NotResolved;
                o.Message = "Sheet: the realized volume fraction " + inv(o.RealizedVolumeFraction)
                    + " is less than " + inv(SheetRefusalRatio) + " of the requested " + inv(fraction)
                    + ": the wall is thinner than about two cubes (CellSize / Divisions) and marching cubes loses it; set TwoLevelSheet = true or raise Divisions";
                return o;
            }
            var posShells = (domainBodies > 1 && tree != null) ? new List<KeyValuePair<int[], double>>() : null;
            o.SolidBodyCount = CountSolidBodies(result, out o.ComponentCount, out double totalPosVol, out double maxPosVol, out double secondPosVol, posShells);
            o.LoosePartCount = o.SolidBodyCount > 1 ? o.SolidBodyCount - 1 : 0;
            if (o.LoosePartCount > 0) {
                if (posShells != null)
                    o.Message = FormatMultiBodyLoosePartsMessage(result, posShells, tree, Origin, Rotation.Transpose(), o.LoosePartCount, totalPosVol);
                else
                    o.Message = FormatLoosePartsMessage(o.LoosePartCount, totalPosVol, maxPosVol, secondPosVol);
            }
            o.TwoLevelSheetUsed = useTwoLevel;
            o.Mesh = result;
            o.Status = TpmsStatus.Ok;
            return o;
        }

        /// <summary>
        /// An estimate, without contouring, of the part of the box grown by the margin that an Enclosure with the given Divisions fills: the fraction of the infinite lattice
        /// below the enclosure level (the level of the volume fraction plus the margin sqrt(3) h / 2 + 2 Snap, times the Lipschitz bound). A result at or above
        /// <see cref="EnclosureRefusalFraction"/> is refused (NotResolved); RealizedVolumeFraction is this times the growth of the box by the margin. Approximate (the table of the level has 1/1024
        /// resolution, the float pad of the proof is left out, the box is cut from a periodic lattice); NaN where it does not apply (a hybrid, a graded cell
        /// size, VolumeFractionAt, DomainMesh, or invalid options).
        /// </summary>
        public double EnclosureFractionEstimate(int divisions)
        {
            if (SecondType.HasValue || PhaseMap != null || Grade != null || VolumeFractionAt != null || DomainMesh != null)
                return double.NaN;
            if (!(CellSize > 0) || double.IsInfinity(CellSize) || divisions < 4 || divisions > 512 || !Enum.IsDefined(typeof(TpmsType), Type) || !Enum.IsDefined(typeof(TpmsStyle), Style))
                return double.NaN;
            double fraction = WallThickness > 0 ? AreaRatio(Type) * (WallThickness / CellSize) : VolumeFraction;
            if (!(fraction > 0 && fraction < 1) || WallThickness > 0 && (Style != TpmsStyle.Sheet || fraction > 0.95))
                return double.NaN;
            AxisAlignedBox3d box = Box;
            double ex = box.Max.x - box.Min.x, ey = box.Max.y - box.Min.y, ez = box.Max.z - box.Min.z;
            if (!(ex > 0 && ey > 0 && ez > 0) || double.IsInfinity(ex) || double.IsInfinity(ey) || double.IsInfinity(ez))
                return double.NaN;
            double[] table = QuantileTable(Type, Style);
            double level = LevelForFraction(table, fraction);
            double lw = GradientBound(Type) * 2 * Math.PI / CellSize, h = CellSize / divisions;
            // the enclosure needs a dyadic cube (a multiple of 2^-40 of the power of two above the largest coordinate): at least the mantissa of h has 12 trailing zero bits
            if ((BitConverter.DoubleToInt64Bits(h) & 0xFFF) != 0)
                return double.NaN;
            double iso = Math.Sqrt(3.0) * h / 2 + 2 * h * SliverGuardCubeFraction * Math.Max(GradientRatio(Type), 1.0 / 16);
            return FractionBelow(table, level + iso * lw);
        }

        /// <summary>
        /// The smallest power of two Divisions (4 to 512; the enclosure needs a dyadic cube) whose <see cref="EnclosureFractionEstimate"/> is at most
        /// <see cref="EnclosureEstimateTarget"/>, so that an Enclosure keeps the voids of the lattice; 0 when none does or the estimate does not apply.
        /// An estimate, not a proof: a Divisions at or above it is not refused on the cases tested (see the guide), a lower one may still work.
        /// </summary>
        public int MinDivisionsForEnclosure()
        {
            for (int d = 4; d <= 512; d *= 2) {
                double e = EnclosureFractionEstimate(d);
                if (double.IsNaN(e)) return 0;
                if (e <= EnclosureEstimateTarget) return d;
            }
            return 0;
        }

        // the fraction of the table's values (the quantile function of the style value over one period) at or below c
        internal static double FractionBelow(double[] table, double c)
        {
            if (!(c > table[0])) return 0;
            if (c >= table[TableKnots]) return 1;
            int lo = 0, hi = TableKnots;
            while (hi - lo > 1) {
                int mid = (lo + hi) / 2;
                if (table[mid] <= c) lo = mid; else hi = mid;
            }
            double span = table[hi] - table[lo];
            double t = span > 0 ? (c - table[lo]) / span : 0;
            return (lo + t) / TableKnots;
        }

        // the lattice frame to world coordinates, in place: Origin + Rotation * v (Origin + v for the identity rotation)
        void ToWorld(DMesh3 mesh)
        {
            bool identity = Rotation.EpsilonEqual(Matrix3d.Identity, 0);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                mesh.SetVertex(vid, identity ? Origin + v : Origin + Rotation * v);
            }
        }

        // ================= helpers =================

        // Samples the phase map on a regular set of points of the box: false if a value is not finite, else the largest sampled
        // column norm of the Jacobian (central differences over an eighth of a cube) and the largest sampled phase magnitude.
        static bool SamplePhase(Func<Vector3d, Vector3d> map, AxisAlignedBox3d box, double h, out double gradMax, out double phaseMax)
        {
            gradMax = 0; phaseMax = 0;
            double e = h / 8;
            const int n = 9;
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                    for (int l = 0; l < n; ++l) {
                        var p = new Vector3d(box.Min.x + (box.Max.x - box.Min.x) * i / (n - 1), box.Min.y + (box.Max.y - box.Min.y) * j / (n - 1),
                                             box.Min.z + (box.Max.z - box.Min.z) * l / (n - 1));
                        Vector3d v = map(p);
                        if (!IsFinite(v)) return false;
                        phaseMax = Math.Max(phaseMax, Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z))));
                        for (int axis = 0; axis < 3; ++axis) {
                            Vector3d a = p, b = p;
                            a[axis] -= e; b[axis] += e;
                            Vector3d va = map(a), vb = map(b);
                            if (!IsFinite(va) || !IsFinite(vb)) return false;
                            gradMax = Math.Max(gradMax, (vb - va).Length / (2 * e));
                        }
                    }
            return true;
        }

        static bool IsFinite(Vector3d v)
        {
            return !(double.IsNaN(v.x) || double.IsInfinity(v.x) || double.IsNaN(v.y) || double.IsInfinity(v.y) || double.IsNaN(v.z) || double.IsInfinity(v.z));
        }

        static bool IsRotation(Matrix3d m)
        {
            for (int i = 0; i < 9; ++i)
                if (double.IsNaN(m[i / 3, i % 3]) || double.IsInfinity(m[i / 3, i % 3])) return false;
            Matrix3d p = m * m.Transpose();
            return p.EpsilonEqual(Matrix3d.Identity, 1e-9) && Math.Abs(m.Determinant - 1) < 1e-9;
        }

        static bool IsMultiple(double x, double unit)
        {
            double q = x / unit;
            return q == Math.Floor(q) && Math.Abs(q) < 9007199254740992.0;
        }
    }
}
