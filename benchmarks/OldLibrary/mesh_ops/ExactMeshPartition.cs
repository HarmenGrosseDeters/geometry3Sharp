using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Rule mapping each 3D arrangement cell's integer winding vector <c>w[0..N-1]</c> to a non-negative material ID
    /// (<c>0</c> = void/exterior, <c>&gt; 0</c> = solid material).
    /// </summary>
    public enum PartitionMaterialRule
    {
        /// <summary>Lowest input index <c>i</c> with <c>w[i] &gt; 0</c> maps to material ID <c>i + 1</c>, else <c>0</c> (void).</summary>
        LowestIndexWins = 0,
        /// <summary>Highest input index <c>i</c> with <c>w[i] &gt; 0</c> maps to material ID <c>i + 1</c>, else <c>0</c> (void).</summary>
        HighestIndexWins = 1,
        /// <summary>Each distinct non-zero occupancy tuple <c>(w[i] &gt; 0)</c> gets a deterministic material ID <c>1..K</c> in lexicographic order.</summary>
        ExactOccupancyMask = 2,
        /// <summary>Caller supplies <see cref="ExactMeshPartition.MaterialOf"/> (<c>0</c> = void, <c>&gt; 0</c> = material ID; <c>MaterialOf(0..0)</c> must return <c>0</c>).</summary>
        Custom = 3
    }

    /// <summary>
    /// Execution status of <see cref="ExactMeshPartition.Compute"/>.
    /// </summary>
    public enum PartitionStatus
    {
        /// <summary>Partition completed cleanly (or with non-strict rounding diagnostics when <see cref="ExactMeshPartition.StrictRounding"/> is false).</summary>
        Success = 0,
        /// <summary>Invalid inputs or configuration (null/empty inputs, non-finite vertex, invalid budget/tolerance, or invalid custom rule).</summary>
        InvalidInput = 1,
        /// <summary>One or more input meshes are not closed in the winding-number sense.</summary>
        OpenInput = 2,
        /// <summary>Initial status before <see cref="ExactMeshPartition.Compute"/> has been called.</summary>
        NotComputed = 3,
        /// <summary><see cref="ExactMeshPartition.StrictRounding"/> is true and global exact audit found remaining degeneracies, crossings, or unabsorbed shared-3 double faces.</summary>
        RoundingNotClean = 4,
        /// <summary>Exact arrangement piece count exceeded <see cref="ExactMeshPartition.MaxPieces"/>.</summary>
        BudgetExceeded = 5,
        /// <summary><see cref="ExactMeshPartition.Cancellation"/> was requested during computation.</summary>
        Cancelled = 6,
        /// <summary>Input has inconsistent triangle orientation under <see cref="ExactMeshBoolean.OrientationModes.Refuse"/> or a negative-volume non-embedded component under <see cref="ExactMeshBoolean.OrientationModes.ByNesting"/>.</summary>
        InconsistentOrientation = 7,
        /// <summary>Self-intersecting input has inconsistently oriented components under <see cref="ExactMeshBoolean.OrientationModes.ByNesting"/>.</summary>
        SelfIntersectingInconsistent = 8
    }

    /// <summary>
    /// Certified double enclosure <c>[Lo, Hi]</c> of an exact unrounded material volume, outward-rounded from
    /// interval arithmetic (<c>Lo &lt;= V_exact &lt;= Hi</c>). <see cref="Mid"/> and <see cref="HalfWidth"/> are
    /// uncertified double convenience helpers; callers needing certified bounds should read <see cref="Lo"/> and <see cref="Hi"/> directly.
    /// </summary>
    public readonly struct MaterialVolumeInterval
    {
        /// <summary>Certified lower bound of the exact unrounded material volume.</summary>
        public double Lo { get; }
        /// <summary>Certified upper bound of the exact unrounded material volume.</summary>
        public double Hi { get; }

        /// <summary>Creates a certified volume enclosure <c>[lo, hi]</c>.</summary>
        public MaterialVolumeInterval(double lo, double hi) { Lo = lo; Hi = hi; }

        /// <summary>Uncertified midpoint convenience helper (<c>0.5 * Lo + 0.5 * Hi</c>).</summary>
        public double Mid { get { return 0.5 * Lo + 0.5 * Hi; } }

        /// <summary>Uncertified half-width convenience helper (<c>0.5 * Hi - 0.5 * Lo</c>).</summary>
        public double HalfWidth { get { return 0.5 * Hi - 0.5 * Lo; } }
    }

    /// <summary>
    /// Self-contained 3D witness for an unresolvable <c>shared = 3</c> collapsed double face where two distinct
    /// interface sheets share all three rounded vertex IDs. Valid even when <see cref="ExactMeshPartition.StrictRounding"/>
    /// fails and <see cref="ExactMeshPartition.Complex"/> is null.
    /// </summary>
    public readonly struct SharedThreeWitness
    {
        /// <summary>First rounded vertex position of the colliding face.</summary>
        public Vector3d A { get; }
        /// <summary>Second rounded vertex position of the colliding face.</summary>
        public Vector3d B { get; }
        /// <summary>Third rounded vertex position of the colliding face.</summary>
        public Vector3d C { get; }
        /// <summary><c>(BackMaterial, FrontMaterial)</c> of the first colliding sheet.</summary>
        public Index2i SheetA { get; }
        /// <summary><c>(BackMaterial, FrontMaterial)</c> of the second colliding sheet.</summary>
        public Index2i SheetB { get; }

        /// <summary>Creates a <see cref="SharedThreeWitness"/> with rounded 3D vertex positions and colliding sheet keys.</summary>
        public SharedThreeWitness(Vector3d a, Vector3d b, Vector3d c, Index2i sheetA, Index2i sheetB)
        {
            A = a; B = b; C = c; SheetA = sheetA; SheetB = sheetB;
        }
    }

    /// <summary>
    /// Computes conformal multi-material cellular complexes from <c>N</c> closed solid meshes and a winding-vector
    /// material rule (Stage 3B / <c>docs/internal/design/EXACT_MESH_PARTITION.md</c> §3). Exposes certified unrounded per-material
    /// volume enclosures (<see cref="ExactMaterialVolumes"/>), a conformal non-manifold <see cref="NTMesh3"/> complex
    /// (<see cref="Complex"/>), and closed 2-manifold per-material <see cref="DMesh3"/> extractions
    /// (<see cref="ExtractMaterial"/>) with bit-identical shared interfaces.
    /// </summary>
    public sealed partial class ExactMeshPartition
    {
        /// <summary>Input closed solid meshes.</summary>
        public IReadOnlyList<DMesh3> Inputs { get; }

        /// <summary>Material assignment rule mapping winding vectors to material IDs (default <see cref="PartitionMaterialRule.LowestIndexWins"/>).</summary>
        public PartitionMaterialRule Rule { get; set; } = PartitionMaterialRule.LowestIndexWins;

        /// <summary>Custom material callback required iff <see cref="Rule"/> is <see cref="PartitionMaterialRule.Custom"/>; must return <c>&gt;= 0</c> and <c>MaterialOf(0..0) == 0</c>.</summary>
        public Func<int[], int> MaterialOf { get; set; }

        /// <summary>Input orientation handling mode (default <see cref="ExactMeshBoolean.OrientationModes.Refuse"/>).</summary>
        public ExactMeshBoolean.OrientationModes Orientation { get; set; } = ExactMeshBoolean.OrientationModes.Refuse;

        /// <summary>Maximum allowed exact arrangement piece count (<c>0</c> = unlimited).</summary>
        public long MaxPieces { get; set; } = 0;

        /// <summary>When true (default), simplifies coplanar flat regions independently per interface sheet while preserving all junction curves.</summary>
        public bool SimplifyFlatRegions { get; set; } = true;

        /// <summary>Internal toggle matching <see cref="ExactMeshBoolean.RegionClipping"/>.</summary>
        internal bool RegionClipping { get; set; } = true;

        /// <summary>Internal setting matching <see cref="ExactMeshBoolean.ArrangementLinearCoplanarPairs"/>.</summary>
        internal bool ArrangementLinearCoplanarPairs { get; set; } = true;

        /// <summary>Internal setting matching <see cref="ExactMeshBoolean.ArrangementLinearProxyCostRatio"/>.</summary>
        internal int ArrangementLinearProxyCostRatio { get; set; } = ExactMeshArrangement.DefaultLinearProxyCostRatio;

        /// <summary>Internal setting matching <see cref="ExactMeshBoolean.ArrangementParallelProxySelfJoin"/>.</summary>
        internal bool ArrangementParallelProxySelfJoin { get; set; } = true;

        /// <summary>
        /// When true (default), applies Sheet-Decomposed Coupled Rounding (Policy R2) to eliminate rounding degeneracies and crossings.
        /// Stage 1 (<see cref="MeshRoundingRepair"/>) supports coordinates in <c>[2^-200, 2^200]</c>; outside this range Stage 1
        /// does not run and <see cref="RoundingClean"/> is set to false. When <c>SafeRounding = false</c>, Stage 1 and its
        /// range gate are skipped while the exact global and orientation audits still run on the raw rounded vertices.
        /// </summary>
        public bool SafeRounding { get; set; } = true;

        /// <summary>
        /// When true, fails with <see cref="PartitionStatus.RoundingNotClean"/> and <see cref="Complex"/> = null if global exact audit
        /// finds any remaining degeneracy, crossing, inverted/zero-volume shell, cavity that <see cref="MeshRobustRepair.NotCleanReason"/> cannot nest
        /// in <see cref="ExtractMaterial"/> (#2203, eg one thinner than the ulp of its coordinates), out-of-range coordinate, or unabsorbed <c>shared = 3</c> double face.
        /// A cavity that touches its encloser at a vertex or along an edge is valid exact output, like a pinch (#2205), and is not refused.
        /// Default is false (matches <see cref="ExactMeshBoolean.StrictRounding"/>); callers requiring certified clean geometry should
        /// set <c>StrictRounding = true</c> or check <see cref="RoundingClean"/>.
        /// </summary>
        public bool StrictRounding { get; set; } = false;

        /// <summary>When true (default), absorbs sub-resolution defect cells (<c>shared = 3</c>, inverted shells, the cells inside a cavity that the extraction cannot nest, or, when the result is otherwise clean, inside one that touches its encloser at a vertex (#2203), or when <see cref="SafeRounding"/> is true, remaining degenerate/crossing sheets) with certified exact thickness <c>&lt;= 4 * ulp(cellMaxAbs)</c>.</summary>
        public bool AbsorbThinCells { get; set; } = true;

        /// <summary>Maximum allowed rounding displacement as a fraction of each connected component's diagonal (default <c>1e-5</c>).</summary>
        public double RoundingMaxDisplacement { get; set; } = 1e-5;

        /// <summary>
        /// Optional deterministic counted work cap on Policy R2 candidate vertex evaluations per defect vertex per pass
        /// (<c>0</c> = unlimited, default; must be <c>&gt;= 0</c>). Never wall-clock timed; cap hits are reported in
        /// <see cref="Counts"/> under <c>"partition_r2_work_cap_hits"</c>, and total evaluated candidates under
        /// <c>"partition_r2_candidates"</c>.
        /// </summary>
        public int MaxRoundingCandidatesPerVertex { get; set; } = 0;

        /// <summary>
        /// (#3219, ToleranceBandBoolean) not null: the extracted meshes must also meet the area floor of
        /// MeshRobustRepair.NotCleanReason, which is relative to the whole mesh, and these materials are extracted as one mesh too.
        /// Null (the default): the floor is each component's own, so a distant part never changes the others (#2079).
        /// </summary>
        internal int[] AreaUnionMaterials;

        /// <summary>When true, populates <see cref="ResultProvenance"/> aligned with <see cref="Complex"/> triangle IDs.</summary>
        public bool TrackFaceProvenance { get; set; } = false;

        /// <summary>Optional cancellation token observed during arrangement, classification, and rounding.</summary>
        public CancellationToken Cancellation { get; set; }

        /// <summary>Status of the last <see cref="Compute"/> call (initially <see cref="PartitionStatus.NotComputed"/>).</summary>
        public PartitionStatus Status { get; private set; } = PartitionStatus.NotComputed;

        /// <summary>Human-readable error message when <see cref="Status"/> is not <see cref="PartitionStatus.Success"/> (or when rounding failed in non-strict mode).</summary>
        public string Error { get; private set; }

        /// <summary>True when global exact audit found zero degeneracies, zero crossings, zero inverted/zero-volume shells, zero cavities that <see cref="MeshRobustRepair.NotCleanReason"/> cannot nest (#2203), in-range Stage 1 repair, and zero unabsorbed <c>shared = 3</c> double faces. For ToleranceBandBoolean also false, with a successful status, where an extracted mesh keeps a triangle below the area floor of <see cref="MeshRobustRepair.NotCleanReason"/> that the repair cannot remove (#3219). (A material may still touch itself at a vertex or an edge: a pinch between cells, or a cavity that touches its encloser, which the extraction gives as a contact. Both are valid exact output, #2205.)</summary>
        public bool RoundingClean { get; private set; }

        /// <summary>Sorted distinct non-zero material IDs present in the partition.</summary>
        public int[] MaterialIds { get; private set; } = new int[0];

        /// <summary>Cell IDs absorbed because a <c>shared = 3</c> face collapsed, a rounded shell inverted, a cavity could not be extracted cleanly (#2203), or a sheet retained degenerate/crossing triangles and exact thickness was <c>&lt;= 4 * ulp(cellMaxAbs)</c>.</summary>
        public IReadOnlyList<int> AbsorbedCells { get; private set; } = new int[0];

        /// <summary>3D rounded-coordinate witnesses for unresolvable <c>shared = 3</c> double faces when <see cref="RoundingClean"/> is false.</summary>
        public IReadOnlyList<SharedThreeWitness> SharedThreeWitnesses { get; private set; } = new SharedThreeWitness[0];

        /// <summary>Diagnostic counts from the last <see cref="Compute"/> call.</summary>
        public Dictionary<string, long> Counts { get; private set; } = new Dictionary<string, long>();

        /// <summary>Phase wall times in milliseconds from the last <see cref="Compute"/> call.</summary>
        public Dictionary<string, long> PhaseMilliseconds { get; private set; } = new Dictionary<string, long>();

        /// <summary>Conformal non-manifold complex with one shared vertex per junction and sheet IDs stored in triangle groups.</summary>
        public NTMesh3 Complex { get; private set; }

        /// <summary>Per-<see cref="Complex"/> triangle ID material pair <c>(BackMaterial, FrontMaterial)</c> with <c>BackMaterial &gt; FrontMaterial &gt;= 0</c>.</summary>
        public Index2i[] InterfaceMaterials { get; private set; }

        /// <summary>Per-<see cref="Complex"/> triangle provenance when <see cref="TrackFaceProvenance"/> is true; null otherwise.</summary>
        public TriangleProvenance[] ResultProvenance { get; private set; }

        /// <summary>Certified outward-rounded exact unrounded material volume enclosures (recomputed if thin cells are absorbed).</summary>
        public Dictionary<int, MaterialVolumeInterval> ExactMaterialVolumes { get; private set; } = new Dictionary<int, MaterialVolumeInterval>();

        /// <summary>
        /// The exact volume of the regions that an input goes round the wrong way (winding number below 0), by the index of the input; empty if there are none. Such
        /// a region counts as outside of that input under every rule but <see cref="PartitionMaterialRule.Custom"/>: a part that is inside out is not in the
        /// result, nor is a hollow where it sticks out of its solid. Where it overlaps a part of the same input that is the right way round, the two
        /// cancel out and the overlap does not count. <see cref="Status"/> is Success all the same.
        /// </summary>
        public Dictionary<int, MaterialVolumeInterval> InsideOutVolumes { get; private set; } = new Dictionary<int, MaterialVolumeInterval>();

        /// <summary>Populated when <see cref="Rule"/> is <see cref="PartitionMaterialRule.ExactOccupancyMask"/>: boolean occupancy mask for each material ID.</summary>
        public Dictionary<int, bool[]> OccupancyMaskOfMaterial { get; private set; } = new Dictionary<int, bool[]>();

        // Internal hooks for tests and oracle verification (§5.2)
        internal ExactMeshArrangement Arrangement { get; private set; }
        internal int[] UnroundedPieceBackMat { get; private set; }
        internal int[] UnroundedPieceFrontMat { get; private set; }
        internal bool[] UnroundedPieceFlipped { get; private set; }
        internal double MaxRoundingBound { get; private set; }
        internal bool DisableFilters { get; set; } = false;
        internal bool ArrangementSingleShard { get; set; } = false;
        /// <summary>Test hook (#2203): the rounding pass after an absorption of a touching cavity is taken as not clean, to test the fallback.</summary>
        internal bool ForceNotCleanAfterTouchingAbsorptionForTest { get; set; } = false;

        /// <summary> for tests: the round after the absorption of cells that the last step could not keep counts as not clean, with other defects than before </summary>
        internal bool ForceNotCleanAfterLostAbsorptionForTest { get; set; } = false;
        internal bool ForceViolationAfterTouchingAbsorptionForTest { get; set; } = false;

        // #2203: the clean result before an absorption of a touching cavity, returned if the pass after it is not clean (decision (b):
        // a touching cavity never costs a clean result)
        sealed class RoundSnapshot
        {
            public List<Index2i> SheetKeys;
            public Vector3d[] Pos;
            public Index3i[] Tris;
            public int[] Sheets;
            public TriangleProvenance[] Prov;
            public double MaxBound;
            public int AbsorbedCount;
            public Dictionary<int, MaterialVolumeInterval> Volumes;
            public int[] Back, Front;
            public bool[] Flip;
            public long TouchingCavities;
            public bool FloorViolated;
            // the defects left, of a result that is not clean
            public List<SharedThreeHit> SharedThree;
            public List<int> InvertedMaterials;
            public List<AxisAlignedBox3d> InvertedShellBoxes, PinchBoxes;
            public string Stage1Failure;
            // the last step that a clean result may still get (TinySpots.OnlySides)
            public TinySpots Spots;
        }

        // Per-iteration rounding audit diagnostics (cleared in reset_state and at the start of run_rounding_pipeline).
        string lastStage1FailureReason;
        // #3219: the last pass's result has a triangle below the area floor of an extracted mesh (only RoundingClean says so)
        bool floorViolated;
        List<int> lastInvertedMaterials;
        // #2205: one defect box per pinch vertex that the last rounding audit found made by the rounding (thin-cell absorption takes them with
        // lastInvertedShellBoxes; they are counted on their own)
        List<AxisAlignedBox3d> lastPinchBoxes;
        // #2205: the merge classes of the Policy R2 pass under way (survivor id -> ids merged into it); the caller takes them right after it
        List<int>[] r2MergedVerts;
        // #3219: the area floor of Policy R2's degeneracy test per component, set for its retry only (null: the component's diagonal);
        // the displacement bounds always use the component's own
        double[] r2FloorDiag;
        // the crossings that the last audit_global of this Compute found (null after it)
        internal CrossingMemory crossingMemory;
        // the repairs of the sheets in its last rounding (null after it)
        internal SheetRepairs sheetRepairs;
        /// <summary> for tests: how many sheets of the last Compute took the repair from its rounding before </summary>
        internal int SheetsTakenAgain { get; private set; }
        List<AxisAlignedBox3d> lastInvertedShellBoxes;
        // #2203: cavities that touch their encloser at a vertex of the complex (valid output, #2205), offered to thin-cell absorption only
        List<int> lastTouchingCandidateMaterials;
        List<AxisAlignedBox3d> lastTouchingCandidateBoxes;
        Dictionary<int, double> lastExactPtBound;
        List<DefectSheetBox> lastDefectSheetBoxes;

        /// <summary>Creates a partition over a list of closed solid meshes.</summary>
        public ExactMeshPartition(IReadOnlyList<DMesh3> inputs)
        {
            if (inputs != null) {
                var list = new List<DMesh3>(inputs.Count);
                for (int i = 0; i < inputs.Count; ++i)
                    list.Add(inputs[i]);
                Inputs = list;
            }
        }

        /// <summary>Convenience constructor for partitioning three closed solid meshes.</summary>
        public ExactMeshPartition(DMesh3 a, DMesh3 b, DMesh3 c)
            : this(new[] { a, b, c })
        {
        }

        struct KeptPiece
        {
            public int OrigPieceIdx;
            public Index3i Tri;
            public int SourceArrTri;
            public bool Flipped;
            public int BackMat;
            public int FrontMat;
        }

        struct ExactInterval3
        {
            public readonly ExactInterval X, Y, Z;
            public ExactInterval3(ExactInterval x, ExactInterval y, ExactInterval z) { X = x; Y = y; Z = z; }
            public static ExactInterval3 operator -(ExactInterval3 a, ExactInterval3 b) => new ExactInterval3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public ExactInterval3 Cross(ExactInterval3 b) => new ExactInterval3(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
            public ExactInterval Dot(ExactInterval3 b) => X * b.X + Y * b.Y + Z * b.Z;
        }

        internal struct TriTripleEntry : IComparable<TriTripleEntry>
        {
            public int A, B, C;
            public int TriIdx;
            public int CompareTo(TriTripleEntry o)
            {
                int c = A.CompareTo(o.A); if (c != 0) return c;
                c = B.CompareTo(o.B); if (c != 0) return c;
                c = C.CompareTo(o.C); if (c != 0) return c;
                return TriIdx.CompareTo(o.TriIdx);
            }
        }

        internal struct SharedThreeHit
        {
            public int A, B, C;
            public int Tri1, Tri2;
            public Index2i SheetA, SheetB;
        }

        struct DefectSheetBox
        {
            public Index2i Sheet;
            public AxisAlignedBox3d Box;
        }

        struct MaskEntry : IComparable<MaskEntry>
        {
            public bool[] Mask;
            public int CompareTo(MaskEntry other)
            {
                int n = Mask.Length;
                for (int i = 0; i < n; ++i) {
                    if (Mask[i] != other.Mask[i])
                        return Mask[i] ? 1 : -1;
                }
                return 0;
            }
        }

        // Fixed deterministic 26-direction grid table for Policy R2 coupled seam moves (matches MeshRoundingRepair).
        static readonly Vector3d[] Directions26 = build_directions_26();
        static Vector3d[] build_directions_26()
        {
            var dirs = new Vector3d[26];
            int k = 0;
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dz = -1; dz <= 1; ++dz) {
                        if (dx == 0 && dy == 0 && dz == 0) continue;
                        dirs[k++] = new Vector3d(dx, dy, dz);
                    }
            return dirs;
        }

        static double ulp_exact(double x)
        {
            double ax = Math.Abs(x);
            if (ax == 0 || double.IsNaN(ax) || double.IsInfinity(ax) || ax < 2.2250738585072014e-308)
                return double.Epsilon;
            return ExactMeshBoolean.ldexp_exact(1.0, ExactMeshBoolean.ilogb_pos(ax) - 52);
        }

        static double box_diag(AxisAlignedBox3d b)
        {
            if (b.Min.x > b.Max.x) return 0;
            double dx = b.Max.x - b.Min.x;
            double dy = b.Max.y - b.Min.y;
            double dz = b.Max.z - b.Min.z;
            if (!is_finite(dx) || !is_finite(dy) || !is_finite(dz)) {
                double hdx = 0.5 * b.Max.x - 0.5 * b.Min.x;
                double hdy = 0.5 * b.Max.y - 0.5 * b.Min.y;
                double hdz = 0.5 * b.Max.z - 0.5 * b.Min.z;
                return ExactMeshBoolean.ldexp_exact(norm3_safe(hdx, hdy, hdz), 1);
            }
            return norm3_safe(dx, dy, dz);
        }

        static double dist_safe(Vector3d a, Vector3d b)
        {
            return norm3_safe(a.x - b.x, a.y - b.y, a.z - b.z);
        }

        static double norm3_safe(double dx, double dy, double dz)
        {
            double ax = Math.Abs(dx), ay = Math.Abs(dy), az = Math.Abs(dz);
            double m = MathUtil.MaxExact(ax, MathUtil.MaxExact(ay, az));
            if (m == 0) return 0;
            if (!is_finite(m)) return double.PositiveInfinity;
            int s = -ExactMeshBoolean.ilogb_pos(m);
            double sx = ExactMeshBoolean.ldexp_exact(ax, s);
            double sy = ExactMeshBoolean.ldexp_exact(ay, s);
            double sz = ExactMeshBoolean.ldexp_exact(az, s);
            return ExactMeshBoolean.ldexp_exact(Math.Sqrt(sx * sx + sy * sy + sz * sz), -s);
        }

        static bool is_finite(double x) { return !double.IsNaN(x) && !double.IsInfinity(x); }
        static bool is_finite_vec(Vector3d v) { return is_finite(v.x) && is_finite(v.y) && is_finite(v.z); }

        static int uf_find(int[] p, int x)
        {
            while (p[x] != x) {
                p[x] = p[p[x]];
                x = p[x];
            }
            return x;
        }

        static void uf_union(int[] p, int a, int b)
        {
            a = uf_find(p, a);
            b = uf_find(p, b);
            if (a == b) return;
            if (a < b) p[b] = a; else p[a] = b;
        }

        static int clamp_exp(long e) { return e < -4096 ? -4096 : (e > 4096 ? 4096 : (int)e); }

        internal static ExactInterval scale_iv(ExactInterval x, int k)
        {
            if (k == 0 || (x.Lo == 0 && x.Hi == 0))
                return x;
            if (k >= -1022 && k <= 1023) {
                double f = BitConverter.Int64BitsToDouble((long)(k + 1023) << 52);
                double lo = x.Lo * f, hi = x.Hi * f;
                bool loOk = x.Lo == 0 || (Math.Abs(lo) > 2.2250738585072014e-308 && !double.IsInfinity(lo));
                bool hiOk = x.Hi == 0 || (Math.Abs(hi) > 2.2250738585072014e-308 && !double.IsInfinity(hi));
                if (loOk && hiOk)
                    return new ExactInterval(lo, hi);
            }
            double slo = ExactPoint3.ScaleB(x.Lo, k), shi = ExactPoint3.ScaleB(x.Hi, k);
            if (ExactPoint3.ScaleB(slo, -k) == x.Lo && ExactPoint3.ScaleB(shi, -k) == x.Hi)
                return new ExactInterval(slo, shi);
            return new ExactInterval(ExactInterval.Down(slo), ExactInterval.Up(shi));
        }

        internal static ExactInterval enclose_rational(BigInteger num, BigInteger den, int e)
        {
            if (num.IsZero)
                return ExactInterval.Of(0);
            double x = ExactPoint3.ToDouble(num, den, e);
            if (double.IsInfinity(x))
                return x > 0 ? new ExactInterval(double.MaxValue, double.PositiveInfinity) : new ExactInterval(double.NegativeInfinity, -double.MaxValue);
            if (x == 0.0) {
                bool pos = (num.Sign > 0) == (den.Sign > 0);
                return pos ? new ExactInterval(0.0, double.Epsilon) : new ExactInterval(-double.Epsilon, 0.0);
            }
            return new ExactInterval(ExactInterval.Down(x), ExactInterval.Up(x));
        }

        static bool region_listed_before(ExactMeshArrangement arr, List<int> st, int ti)
        {
            int r = arr.RegionKey(ti);
            for (int k = 0; k < st.Count; ++k) {
                int x = st[k];
                if (x == ti)
                    return false;
                if (arr.RegionKey(x) == r)
                    return true;
            }
            return false;
        }

        // the Error of ExactMeshBoolean for an open input names AllowOpenMeshes and the role Sheet; this class has neither option (it sets
        // AllowOpenMeshes = false itself), so its own text stands (a constant: the proof scope allows no string parsing here; #2291)
        const string OpenInputMessage = "an input mesh is not closed (every edge used equally often in both directions). ExactMeshPartition needs closed solids and has no option for open meshes: repair or close the mesh first";

        bool fail(PartitionStatus status, string message)
        {
            forget_roundings();
            Status = status;
            Error = message;
            RoundingClean = false;
            Complex = null;
            InterfaceMaterials = null;
            ResultProvenance = null;
            MaterialIds = new int[0];
            ExactMaterialVolumes = new Dictionary<int, MaterialVolumeInterval>();
            InsideOutVolumes = new Dictionary<int, MaterialVolumeInterval>();
            OccupancyMaskOfMaterial = new Dictionary<int, bool[]>();
            return false;
        }

        bool cancelled()
        {
            return fail(PartitionStatus.Cancelled, "operation was cancelled");
        }

        // at every end of Compute: what the roundings of one Compute remember has no use after it
        void forget_roundings()
        {
            if (sheetRepairs != null) SheetsTakenAgain = sheetRepairs.Reused;
            crossingMemory = null;
            sheetRepairs = null;
        }

        void reset_state()
        {
            Status = PartitionStatus.NotComputed;
            Error = null;
            RoundingClean = false;
            crossingMemory = new CrossingMemory();
            sheetRepairs = new SheetRepairs();
            SheetsTakenAgain = 0;
            MaterialIds = new int[0];
            AbsorbedCells = new int[0];
            SharedThreeWitnesses = new SharedThreeWitness[0];
            Counts = new Dictionary<string, long>();
            PhaseMilliseconds = new Dictionary<string, long>();
            Complex = null;
            InterfaceMaterials = null;
            ResultProvenance = null;
            ExactMaterialVolumes = new Dictionary<int, MaterialVolumeInterval>();
            InsideOutVolumes = new Dictionary<int, MaterialVolumeInterval>();
            OccupancyMaskOfMaterial = new Dictionary<int, bool[]>();
            Arrangement = null;
            UnroundedPieceBackMat = null;
            UnroundedPieceFrontMat = null;
            UnroundedPieceFlipped = null;
            MaxRoundingBound = 0;
            lastStage1FailureReason = null;
            lastInvertedMaterials = null;
            lastInvertedShellBoxes = null;
            lastPinchBoxes = null;
            lastTouchingCandidateMaterials = null;
            lastTouchingCandidateBoxes = null;
            lastExactPtBound = null;
            lastDefectSheetBoxes = null;
            lastEscSnap = null;
            lastSpots = null;
            CellVolumeIntervalDecided = 0;
            CellVolumeExactFallback = 0;
            LastStepCancellationReads = 0;
        }

        /// <summary> for tests: leave out the last step (TinySpots) </summary>
        internal bool WithoutTinySpotsForTest = false;

        /// <summary> for tests: where the last step begins with the steps that draw places together, only these (a clean result with a contact along a side still gets all) </summary>
        internal bool WithoutMoreStepsForTest = false;

        /// <summary> for tests: repair every sheet in every rounding </summary>
        internal bool WithoutSheetReuseForTest = false;

        /// <summary> for tests: act as if the result of the last step (TinySpots) could not be built; one that its first steps left can be </summary>
        internal bool ForceTinySpotsBuildFailureForTest = false;

        /// <summary> for tests: act as if the token fired just before this read of it by the last step (TinySpots), counted from 1; 0: never </summary>
        internal int CancelLastStepAtForTest = 0;

        /// <summary> for tests: how often the last step read the token in the last Compute() </summary>
        internal int LastStepCancellationReads { get; private set; }

        bool last_step_cancelled()
        {
            ++LastStepCancellationReads;
            return (CancelLastStepAtForTest > 0 && LastStepCancellationReads >= CancelLastStepAtForTest) || Cancellation.IsCancellationRequested;
        }

        /// <summary> for tests: bypass the ExactInterval fast-path in compute_cell_exact_volume_and_area and force exact balanced ExactRational.Sum </summary>
        internal bool ForceExactCellVolume = false;

        /// <summary> for tests: number of candidate cells decided by the ExactInterval fast-path in the last Compute() </summary>
        internal int CellVolumeIntervalDecided { get; private set; }

        /// <summary> for tests: number of candidate cells that fell back to exact balanced ExactRational.Sum in the last Compute() </summary>
        internal int CellVolumeExactFallback { get; private set; }

        /// <summary>
        /// Runs exact arrangement, multi-material cell classification, exact unrounded volume computation,
        /// per-sheet planar simplification, Sheet-Decomposed Coupled Rounding (Policy R2), and conformal
        /// <see cref="NTMesh3"/> complex construction.
        /// </summary>
        /// <returns>True iff <see cref="Status"/> is <see cref="PartitionStatus.Success"/>.</returns>
        [MethodImpl(JitHints.Optimize)]
        public bool Compute()
        {
            reset_state();

            // 1. Input & parameter validation (§3.2 step 1).
            if (Inputs == null || Inputs.Count == 0)
                return fail(PartitionStatus.InvalidInput, "Inputs must contain at least one mesh");
            if (MaxPieces < 0)
                return fail(PartitionStatus.InvalidInput, "MaxPieces must be >= 0");
            if (!is_finite(RoundingMaxDisplacement) || RoundingMaxDisplacement < 0)
                return fail(PartitionStatus.InvalidInput, "RoundingMaxDisplacement must be finite and >= 0");
            if (MaxRoundingCandidatesPerVertex < 0)
                return fail(PartitionStatus.InvalidInput, "MaxRoundingCandidatesPerVertex must be >= 0");
            if (Rule != PartitionMaterialRule.LowestIndexWins && Rule != PartitionMaterialRule.HighestIndexWins
                && Rule != PartitionMaterialRule.ExactOccupancyMask && Rule != PartitionMaterialRule.Custom)
                return fail(PartitionStatus.InvalidInput, "Rule is not a defined PartitionMaterialRule value");

            int nm = Inputs.Count;
            if (Rule == PartitionMaterialRule.Custom) {
                if (MaterialOf is null)
                    return fail(PartitionStatus.InvalidInput, "MaterialOf callback is required when Rule == PartitionMaterialRule.Custom");
                int voidMat = MaterialOf(new int[nm]);
                if (voidMat != 0)
                    return fail(PartitionStatus.InvalidInput,
                        string.Format(CultureInfo.InvariantCulture, "MaterialOf(zeros) must return 0 (void), got {0}", new object[] { voidMat }));
            } else if (!(MaterialOf is null)) {
                return fail(PartitionStatus.InvalidInput, "MaterialOf must be null unless Rule == PartitionMaterialRule.Custom");
            }

            bool anyTriangle = false;
            for (int m = 0; m < nm; ++m) {
                DMesh3 mesh = Inputs[m];
                if (mesh == null)
                    return fail(PartitionStatus.InvalidInput,
                        string.Format(CultureInfo.InvariantCulture, "input mesh {0} is null", new object[] { m }));
                int maxV = mesh.MaxVertexID;
                for (int vid = 0; vid < maxV; ++vid) {
                    if (!mesh.IsVertex(vid)) continue;
                    Vector3d p = mesh.GetVertex(vid);
                    if (!is_finite_vec(p))
                        return fail(PartitionStatus.InvalidInput,
                            string.Format(CultureInfo.InvariantCulture, "input mesh {0} has non-finite vertex {1}", new object[] { m, vid }));
                }
                if (mesh.TriangleCount > 0)
                    anyTriangle = true;
            }

            if (Cancellation.IsCancellationRequested)
                return cancelled();

            if (!anyTriangle) {
                return succeed_empty();
            }

            // 2. Input preparation, exact arrangement, and 4A-1 cell-graph classification via ExactMeshBoolean.
            var ebInputs = new List<DMesh3>(nm);
            for (int m = 0; m < nm; ++m) ebInputs.Add(Inputs[m]);
            var eb = new ExactMeshBoolean(ebInputs, ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                Orientation = Orientation,
                AllowOpenMeshes = false,
                MaxPieces = MaxPieces,
                RegionClipping = RegionClipping,
                ArrangementLinearCoplanarPairs = ArrangementLinearCoplanarPairs,
                ArrangementLinearProxyCostRatio = ArrangementLinearProxyCostRatio,
                ArrangementParallelProxySelfJoin = ArrangementParallelProxySelfJoin,
                RetainClassification = true,
                SkipMeshOutput = true,
                RecordCertificate = true,
                RecordStacks = true,
                DisableFilters = DisableFilters,
                ArrangementSingleShard = ArrangementSingleShard,
                Cancellation = Cancellation
            };
            bool ebOk = eb.Compute();
            Counts = eb.Counts;
            PhaseMilliseconds = eb.PhaseMilliseconds;

            if (!ebOk) {
                switch (eb.Status) {
                    case ExactMeshBoolean.BooleanStatus.Cancelled:
                        return cancelled();
                    case ExactMeshBoolean.BooleanStatus.BudgetExceeded:
                        return fail(PartitionStatus.BudgetExceeded, eb.Error);
                    case ExactMeshBoolean.BooleanStatus.OpenInput:
                        return fail(PartitionStatus.OpenInput, OpenInputMessage);
                    case ExactMeshBoolean.BooleanStatus.InconsistentOrientation:
                        return fail(PartitionStatus.InconsistentOrientation, eb.Error);
                    case ExactMeshBoolean.BooleanStatus.SelfIntersectingInconsistent:
                        return fail(PartitionStatus.SelfIntersectingInconsistent, eb.Error);
                    default:
                        return fail(PartitionStatus.InvalidInput, eb.Error ?? "exact arrangement failed");
                }
            }

            ExactMeshArrangement arr = eb.Arrangement;
            Arrangement = arr;
            List<ExactMeshArrangement.OutputTriangle> output = arr.Output;
            int nPieces = output.Count;
            if (nPieces == 0)
                return succeed_empty();

            if (Cancellation.IsCancellationRequested)
                return cancelled();

            int[][] frontW = eb.CertificateFront;
            List<int>[] stacks = eb.StacksPerPiece;

            // 3. Evaluate front/back winding vectors and material IDs for every representative piece (§3.2 step 3).
            var repFrontMat = new int[nPieces];
            var repBackMat = new int[nPieces];
            var insideOut = new List<KeptPiece>[nm];
            for (int i = 0; i < nPieces; ++i) {
                repFrontMat[i] = -1;
                repBackMat[i] = -1;
            }

            if (Rule == PartitionMaterialRule.ExactOccupancyMask) {
                // Two passes: first discover and lexicographically sort all distinct non-zero boolean masks.
                var repFrontMasks = new bool[nPieces][];
                var repBackMasks = new bool[nPieces][];
                var uniqueMasks = new List<MaskEntry>();
                var maskBuckets = new Dictionary<int, List<int>>();
                var wBack = new int[nm];
                for (int i = 0; i < nPieces; ++i) {
                    if (Cancellation.IsCancellationRequested)
                        return cancelled();
                    int[] wf = frontW[i];
                    if (wf == null) continue;
                    compute_back_winding(arr, output[i], wf, stacks[i], wBack);
                    add_inside_out(insideOut, output[i], wf, wBack);
                    bool[] mf = winding_to_mask(wf);
                    bool[] mb = winding_to_mask(wBack);
                    repFrontMasks[i] = mf;
                    repBackMasks[i] = mb;
                    if (mf != null) add_unique_mask(uniqueMasks, maskBuckets, mf);
                    if (mb != null) add_unique_mask(uniqueMasks, maskBuckets, mb);
                }
                uniqueMasks.Sort();
                var maskMap = new Dictionary<int, bool[]>();
                for (int k = 0; k < uniqueMasks.Count; ++k)
                    maskMap[k + 1] = uniqueMasks[k].Mask;
                OccupancyMaskOfMaterial = maskMap;

                for (int i = 0; i < nPieces; ++i) {
                    if (frontW[i] == null) continue;
                    repFrontMat[i] = repFrontMasks[i] == null ? 0 : find_mask_id(uniqueMasks, repFrontMasks[i]);
                    repBackMat[i] = repBackMasks[i] == null ? 0 : find_mask_id(uniqueMasks, repBackMasks[i]);
                }
            } else {
                var wBack = new int[nm];
                for (int i = 0; i < nPieces; ++i) {
                    if (Cancellation.IsCancellationRequested)
                        return cancelled();
                    int[] wf = frontW[i];
                    if (wf == null) continue;
                    compute_back_winding(arr, output[i], wf, stacks[i], wBack);
                    add_inside_out(insideOut, output[i], wf, wBack);
                    int mf = eval_material_direct(wf);
                    int mb = eval_material_direct(wBack);
                    if (mf < 0 || mb < 0)
                        return fail(PartitionStatus.InvalidInput, "MaterialOf returned a negative material ID");
                    repFrontMat[i] = mf;
                    repBackMat[i] = mb;
                }
            }

            if (Cancellation.IsCancellationRequested)
                return cancelled();

            for (int m = 0; m < nm; ++m)
                if (insideOut[m] != null) InsideOutVolumes[m] = compute_exact_material_volumes(arr, insideOut[m])[1];

            // Record initial unrounded piece classification and extract kept interface pieces (BackMat > FrontMat >= 0).
            var unroundedBack = new int[nPieces];
            var unroundedFront = new int[nPieces];
            var unroundedFlip = new bool[nPieces];
            var keptPieces = new List<KeptPiece>();
            for (int i = 0; i < nPieces; ++i) {
                unroundedBack[i] = -1;
                unroundedFront[i] = -1;
                if (repFrontMat[i] < 0 || repFrontMat[i] == repBackMat[i])
                    continue;
                var ot = output[i];
                int bm = repBackMat[i], fm = repFrontMat[i];
                bool flip = false;
                Index3i tri = new Index3i(ot.A, ot.B, ot.C);
                if (fm > bm) {
                    int tmp = bm; bm = fm; fm = tmp;
                    tri = new Index3i(ot.A, ot.C, ot.B);
                    flip = true;
                }
                unroundedBack[i] = bm;
                unroundedFront[i] = fm;
                unroundedFlip[i] = flip;
                keptPieces.Add(new KeptPiece {
                    OrigPieceIdx = i,
                    Tri = tri,
                    SourceArrTri = ot.Source,
                    Flipped = flip,
                    BackMat = bm,
                    FrontMat = fm
                });
            }
            UnroundedPieceBackMat = unroundedBack;
            UnroundedPieceFrontMat = unroundedFront;
            UnroundedPieceFlipped = unroundedFlip;

            if (keptPieces.Count == 0)
                return succeed_empty();

            // 4. Compute exact unrounded per-material volumes (§3.2 step 4).
            ExactMaterialVolumes = compute_exact_material_volumes(arr, keptPieces);

            // 5. Outer loop: per-sheet simplify -> Stage 1 -> Global audit -> Stage 2 Policy R2 -> optional shared=3 thin-cell absorption.
            PhaseMilliseconds["stage1"] = 0;
            PhaseMilliseconds["audit"] = 0;
            PhaseMilliseconds["policy_r2"] = 0;
            PhaseMilliseconds["absorption"] = 0;
            Counts["partition_r2_candidates"] = 0;
            Counts["partition_r2_work_cap_hits"] = 0;
            var lapMs = new Dictionary<string, long>();
            var lapBytes = new Dictionary<string, long>();
            var absorbedList = new List<int>();
            ExactMeshCells unroundedCells = null;
            int[] unroundedCellMat = null;
            List<KeptPiece> currentKept = keptPieces;

            int maxAbsorbIter = Math.Max(1, keptPieces.Count);
            RoundSnapshot touchSnap = null;
            // whether cells that the last step could not keep were taken: once only, each more round costs as much as all before
            bool lostTaken = false;
            RoundSnapshot beforeLost = null;
            for (int absorbIter = 0; ; ++absorbIter) {
                if (Cancellation.IsCancellationRequested)
                    return cancelled();

                if (currentKept.Count == 0) {
                    AbsorbedCells = absorbedList.ToArray();
                    ExactMaterialVolumes = new Dictionary<int, MaterialVolumeInterval>();
                    if (Rule == PartitionMaterialRule.ExactOccupancyMask)
                        OccupancyMaskOfMaterial = new Dictionary<int, bool[]>();
                    return succeed_empty();
                }

                // Run simplification, Stage 1, global audit, and Stage 2 Policy R2.
                List<Index2i> sheetKeys;
                Vector3d[] finalPos;
                Index3i[] finalTris;
                int[] finalSheets;
                TriangleProvenance[] finalProv;
                bool clean;
                List<SharedThreeHit> sharedThreeHits;
                double maxBound;

                bool okRound = run_rounding_pipeline(arr, currentKept,
                    out sheetKeys, out finalPos, out finalTris, out finalSheets, out finalProv,
                    out clean, out sharedThreeHits, out maxBound);
                if (!okRound)
                    return false; // Cancelled

                MaxRoundingBound = maxBound;
                if (lostTaken && ForceNotCleanAfterLostAbsorptionForTest) {
                    clean = false; lastSpots = null; lastEscSnap = null;
                    MaxRoundingBound = double.PositiveInfinity;
                    sharedThreeHits = new List<SharedThreeHit> { default(SharedThreeHit), default(SharedThreeHit), default(SharedThreeHit) };
                    lastInvertedMaterials = new List<int>();
                    lastInvertedShellBoxes = new List<AxisAlignedBox3d> { default(AxisAlignedBox3d) };
                    lastPinchBoxes = new List<AxisAlignedBox3d> { default(AxisAlignedBox3d) };
                    lastStage1FailureReason = "for a test";
                }

                if (touchSnap != null && ForceViolationAfterTouchingAbsorptionForTest)
                    floorViolated = true;
                if (touchSnap != null && (!clean || (floorViolated && !touchSnap.FloorViolated) || ForceNotCleanAfterTouchingAbsorptionForTest)) {
                    // the absorption of a touching cavity did not give a clean result: return the clean one from before it
                    go_back(touchSnap);
                    Counts["partition_touching_cavities"] = touchSnap.TouchingCavities;
                    Counts["partition_touching_absorption_fallbacks"] = 1;
                    return succeed_clean();
                }

                // the result of this round, before an absorption is taken over
                RoundSnapshot snapshot(int absorbedCount)
                {
                    var snap = new RoundSnapshot {
                        SheetKeys = sheetKeys, Pos = finalPos, Tris = finalTris, Sheets = finalSheets, Prov = finalProv, MaxBound = maxBound,
                        AbsorbedCount = absorbedCount, Volumes = ExactMaterialVolumes,
                        Back = new int[nPieces], Front = new int[nPieces], Flip = new bool[nPieces],
                        TouchingCavities = Counts.TryGetValue("partition_touching_cavities", out long tc) ? tc : 0,
                        FloorViolated = floorViolated, SharedThree = sharedThreeHits, InvertedMaterials = lastInvertedMaterials,
                        InvertedShellBoxes = lastInvertedShellBoxes, PinchBoxes = lastPinchBoxes, Stage1Failure = lastStage1FailureReason, Spots = lastSpots
                    };
                    for (int i = 0; i < nPieces; ++i) {
                        snap.Back[i] = unroundedBack[i];
                        snap.Front[i] = unroundedFront[i];
                        snap.Flip[i] = unroundedFlip[i];
                    }
                    return snap;
                }

                // the absorptions since the snapshot did not help: its result is the result
                void go_back(RoundSnapshot snap)
                {
                    sheetKeys = snap.SheetKeys;
                    finalPos = snap.Pos;
                    finalTris = snap.Tris;
                    finalSheets = snap.Sheets;
                    finalProv = snap.Prov;
                    MaxRoundingBound = snap.MaxBound;
                    floorViolated = snap.FloorViolated;
                    while (absorbedList.Count > snap.AbsorbedCount)
                        absorbedList.RemoveAt(absorbedList.Count - 1);
                    ExactMaterialVolumes = snap.Volumes;
                    for (int i = 0; i < nPieces; ++i) {
                        unroundedBack[i] = snap.Back[i];
                        unroundedFront[i] = snap.Front[i];
                        unroundedFlip[i] = snap.Flip[i];
                    }
                    sharedThreeHits = snap.SharedThree;
                    lastInvertedMaterials = snap.InvertedMaterials;
                    lastInvertedShellBoxes = snap.InvertedShellBoxes;
                    lastPinchBoxes = snap.PinchBoxes;
                    lastStage1FailureReason = snap.Stage1Failure;
                    lastSpots = snap.Spots;
                }

                bool succeed_clean()
                {
                    TinySpots sides = lastSpots;
                    lastSpots = null;
                    // (if it does not end clean, the result is still the one of the rounding)
                    if (sides != null) {
                        if (draw_spots(sides)) return true;
                        if (last_step_cancelled()) return cancelled();
                    }
                    if (!build_complex_output(sheetKeys, finalPos, finalTris, finalSheets, finalProv))
                        return false;
                    return finish_clean(sheetKeys.Count, !floorViolated);
                }

                // the last step (TinySpots); its result is taken only if it is clean
                bool draw_spots(TinySpots spots)
                {
                    if (WithoutTinySpotsForTest) return false;
                    var spotClock = new PhaseClock(lapMs, lapBytes);
                    bool drawn = spots.TryClean();
                    spotClock.Lap("tiny_spots");
                    add_phase_ms("tiny_spots", lapMs["tiny_spots"]);
                    if (last_step_cancelled() || !drawn) return false;
                    if (!build_complex_output(spots.SheetKeys, spots.Pos, spots.Tris, spots.Sheets, spots.Prov,
                            setFailureState: false, forceFailForTest: ForceTinySpotsBuildFailureForTest)
                        && !(spots.BackToFirst() && build_complex_output(spots.SheetKeys, spots.Pos, spots.Tris, spots.Sheets, spots.Prov, setFailureState: false)))
                        return false;
                    Counts["partition_spot_steps"] = spots.Steps;
                    Counts["partition_filled_pieces"] = spots.FilledPieces;
                    Counts["partition_touching_cavities"] = spots.TouchingCavities;
                    return finish_clean(spots.SheetKeys.Count, true);
                }

                bool finish_clean(int sheetCount, bool roundingClean)
                {
                    forget_roundings();
                    AbsorbedCells = absorbedList.ToArray();
                    SharedThreeWitnesses = new SharedThreeWitness[0];
                    RoundingClean = roundingClean;
                    Counts["partition_sheets"] = sheetCount;
                    Counts["partition_triangles"] = Complex.TriangleCount;
                    Counts["partition_vertices"] = Complex.VertexCount;
                    Counts["partition_absorbed_cells"] = absorbedList.Count;
                    Status = PartitionStatus.Success;
                    return true;
                }

                // the partition after an absorption, for the next round
                void take_over(List<KeptPiece> kept)
                {
                    currentKept = kept;
                    // Synchronize ExactMaterialVolumes on the updated unrounded partition (§3.2 step 4, §3.3 req 5).
                    ExactMaterialVolumes = compute_exact_material_volumes(arr, currentKept);
                    // Also refresh unrounded piece tracking to stay synchronized with absorbed cells.
                    for (int i = 0; i < nPieces; ++i) {
                        unroundedBack[i] = -1;
                        unroundedFront[i] = -1;
                        unroundedFlip[i] = false;
                    }
                    for (int k = 0; k < currentKept.Count; ++k) {
                        var kp = currentKept[k];
                        unroundedBack[kp.OrigPieceIdx] = kp.BackMat;
                        unroundedFront[kp.OrigPieceIdx] = kp.FrontMat;
                        unroundedFlip[kp.OrigPieceIdx] = kp.Flipped;
                    }
                }

                // #2203: a cavity that touches its encloser at a vertex is valid output (#2205). With AbsorbThinCells a thin one is
                // offered to the certified absorption below first; if nothing is absorbed, the clean result stands.
                bool absorbTouching = clean && AbsorbThinCells && (lastStage1FailureReason is null) && absorbIter < maxAbsorbIter
                    && lastTouchingCandidateBoxes != null && lastTouchingCandidateBoxes.Count > 0;
                if (clean && !absorbTouching)
                    return succeed_clean();

                // Not clean: if AbsorbThinCells is on and Stage 1 did not fail out-of-range, check certified 4-ulp
                // thin-cell absorption for shared=3 hits, inverted shells, or (when SafeRounding ran) remaining
                // degenerate/crossing defect sheets.
                bool hasInverted = lastInvertedMaterials != null && lastInvertedMaterials.Count > 0;
                bool hasDefectSheets = lastDefectSheetBoxes != null && lastDefectSheetBoxes.Count > 0;
                bool absorbedAny = false;
                if (AbsorbThinCells && (lastStage1FailureReason is null) && (absorbTouching || sharedThreeHits.Count > 0 || hasInverted || hasDefectSheets) && absorbIter < maxAbsorbIter) {
                    var absorbClock = new PhaseClock(lapMs, lapBytes);
                    if (unroundedCells == null) {
                        // Build persistent cell topology once from the initial unrounded partition so AbsorbedCells IDs stay unique and stable.
                        var cellTris = new List<Index3i>(keptPieces.Count);
                        for (int k = 0; k < keptPieces.Count; ++k)
                            cellTris.Add(keptPieces[k].Tri);
                        unroundedCells = ExactMeshCells.Build(arr, cellTris, null, new bool[keptPieces.Count]);
                        unroundedCellMat = new int[unroundedCells.CellCount];
                        for (int c = 0; c < unroundedCellMat.Length; ++c)
                            unroundedCellMat[c] = -1;
                        for (int k = 0; k < keptPieces.Count; ++k) {
                            int cf = unroundedCells.Cell[2 * k];
                            int cb = unroundedCells.Cell[2 * k + 1];
                            unroundedCellMat[cf] = keptPieces[k].FrontMat;
                            unroundedCellMat[cb] = keptPieces[k].BackMat;
                        }
                    }

                    int absorbedBefore = absorbedList.Count;
                    absorbedAny = absorbTouching
                        ? try_absorb_thin_defect_cells(
                            arr, keptPieces, unroundedCells, unroundedCellMat, finalPos,
                            new List<SharedThreeHit>(), lastTouchingCandidateMaterials, lastTouchingCandidateBoxes, new List<DefectSheetBox>(),
                            absorbedList, out List<KeptPiece> nextKept)
                        : try_absorb_thin_defect_cells(
                            arr, keptPieces, unroundedCells, unroundedCellMat, finalPos,
                            sharedThreeHits, lastInvertedMaterials, defect_shell_boxes(), lastDefectSheetBoxes,
                            absorbedList, out nextKept);

                    if (absorbedAny) {
                        if (absorbTouching) touchSnap = snapshot(absorbedBefore);
                        take_over(nextKept);
                        absorbClock.Lap("absorption");
                        add_phase_ms("absorption", lapMs["absorption"]);
                        continue;
                    }
                    absorbClock.Lap("absorption");
                    add_phase_ms("absorption", lapMs["absorption"]);
                }
                if (absorbTouching)
                    return succeed_clean();

                // Internal escalation: when baseline Policy R2 + thin-cell absorption did not produce a clean complex,
                // escalate once on the already-prepared simplified sheets using complex-aware coupled rounding.
                // On success adopt the certified clean complex; on failure preserve baseline outputs/witnesses intact.
                if (EnableCoupledEscalation && SafeRounding && (lastStage1FailureReason is null) && lastEscSnap != null) {
                    RoundingSheetSnapshot escSnap = lastEscSnap;
                    lastEscSnap = null;
                    List<int> savedInvMats = lastInvertedMaterials;
                    List<AxisAlignedBox3d> savedInvBoxes = lastInvertedShellBoxes;
                    List<AxisAlignedBox3d> savedPinchBoxes = lastPinchBoxes;
                    var savedDefectBoxes = new List<DefectSheetBox>(lastDefectSheetBoxes.Count);
                    for (int i = 0; i < lastDefectSheetBoxes.Count; ++i) savedDefectBoxes.Add(lastDefectSheetBoxes[i]);

                    var escClock = new PhaseClock(lapMs, lapBytes);
                    bool okEsc = run_coupled_rounding_pipeline(
                        arr, escSnap.SheetKeys, escSnap.SheetExactTris, escSnap.SheetGlobalTris,
                        escSnap.SheetSources, escSnap.SheetFlipped, escSnap.OrigPos,
                        escSnap.VertComp, escSnap.CompMaxAbs, escSnap.CompDiag, escSnap.CompDiag,
                        out Vector3d[] escPos, out Index3i[] escTris, out int[] escSheets, out TriangleProvenance[] escProv,
                        out bool escClean, out List<SharedThreeHit> escS3);
                    escClock.Lap("coupled_escalation");
                    add_phase_ms("coupled_escalation", lapMs["coupled_escalation"]);
                    if (!okEsc)
                        return false; // Cancelled

                    // #3219, as in the baseline: clean by the component floors but not by the extracted meshes' floor
                    bool escViolated = escClean && escSnap.SheetFloor != null && below_area_floor(escPos, escTris, escSheets, escSnap.VertComp, escSnap.CompDiag, escSnap.SheetFloor);
                    if (escViolated) {
                        okEsc = run_coupled_rounding_pipeline(
                            arr, escSnap.SheetKeys, escSnap.SheetExactTris, escSnap.SheetGlobalTris,
                            escSnap.SheetSources, escSnap.SheetFlipped, escSnap.OrigPos,
                            escSnap.VertComp, escSnap.CompMaxAbs, escSnap.CompDiag, escSnap.AreaDiag,
                            out Vector3d[] rePos, out Index3i[] reTris, out int[] reSheets, out TriangleProvenance[] reProv,
                            out bool reClean, out List<SharedThreeHit> reS3);
                        escClock.Lap("coupled_escalation_floor");
                        add_phase_ms("coupled_escalation", lapMs["coupled_escalation_floor"]);
                        if (!okEsc)
                            return false; // Cancelled
                        if (reClean) {
                            escPos = rePos; escTris = reTris; escSheets = reSheets; escProv = reProv;
                            escViolated = false;
                        }
                    }

                    if (escClean) {
                        if (build_complex_output(escSnap.SheetKeys, escPos, escTris, escSheets, escProv,
                                setFailureState: false, forceFailForTest: ForceEscalationBuildFailureForTest)) {
                            // MaxRoundingBound retains the baseline Policy R2 pass value (coupled escalation enforces
                            // the same per-vertex vert_d2_bound via WithinBounds), and partition_shared3_witnesses
                            // stays unset as on baseline-clean runs.
                            Counts["partition_coupled_escalations"] = 1;
                            return finish_clean(escSnap.SheetKeys.Count, !escViolated);
                        }
                        // S4: If building the escalated NTMesh3 fails (e.g. valence limit), fall back to the intact
                        // baseline outputs, witnesses, ExactMaterialVolumes, and OccupancyMaskOfMaterial below.
                    }

                    lastInvertedMaterials = savedInvMats;
                    lastInvertedShellBoxes = savedInvBoxes;
                    lastPinchBoxes = savedPinchBoxes;
                    lastDefectSheetBoxes = savedDefectBoxes;
                }

                // The last step: the places of what is left, each drawn together into one vertex. Only a result that is clean then is taken, so all
                // other results stay as they are.
                TinySpots spots = lastSpots;
                lastSpots = null;
                if (spots != null && !WithoutTinySpotsForTest) {
                    if (draw_spots(spots)) return true;
                    if (last_step_cancelled())
                        return cancelled();
                    var spotClock = new PhaseClock(lapMs, lapBytes);
                    // Cells that would go with what is left. The certified absorption above takes the thin ones (and lists them), and the rounding runs once
                    // more without them. If that does not give a clean result, the one of this round is returned
                    if (AbsorbThinCells && !lostTaken && spots.Lost.Boxes.Count > 0 && unroundedCells != null && absorbIter < maxAbsorbIter) {
                        int absorbedBefore = absorbedList.Count;
                        bool taken = try_absorb_thin_defect_cells(
                            arr, keptPieces, unroundedCells, unroundedCellMat, finalPos,
                            new List<SharedThreeHit>(), spots.Lost.Materials, spots.Lost.Boxes, new List<DefectSheetBox>(),
                            absorbedList, out List<KeptPiece> keptNow);
                        if (taken) {
                            beforeLost = snapshot(absorbedBefore);
                            take_over(keptNow);
                        }
                        spotClock.Lap("absorption");
                        add_phase_ms("absorption", lapMs["absorption"]);
                        if (taken) { lostTaken = true; continue; }
                    }
                }

                if (beforeLost != null) {
                    go_back(beforeLost);
                    hasInverted = lastInvertedMaterials != null && lastInvertedMaterials.Count > 0;
                }

                // Unresolvable defects remain: build self-contained 3D SharedThreeWitnesses deterministically.
                SharedThreeWitness[] witnesses = build_shared_three_witnesses(finalPos, sharedThreeHits);
                Counts["partition_shared3_witnesses"] = witnesses.Length;
                Counts["partition_absorbed_cells"] = absorbedList.Count;
                if (hasInverted && lastInvertedShellBoxes.Count > 0)
                    Counts["partition_inverted_shells"] = lastInvertedShellBoxes.Count;
                if (lastPinchBoxes.Count > 0)
                    Counts["partition_rounding_pinches"] = lastPinchBoxes.Count;

                if (StrictRounding) {
                    string reason;
                    if (!(lastStage1FailureReason is null)) {
                        reason = string.Format(CultureInfo.InvariantCulture, "StrictRounding refused: {0}", new object[] { lastStage1FailureReason });
                    } else if (witnesses.Length > 0) {
                        reason = string.Format(CultureInfo.InvariantCulture,
                            "StrictRounding refused: {0} unresolvable shared=3 collapsed double face(s) remain", new object[] { witnesses.Length });
                    } else if (hasInverted) {
                        reason = string.Format(CultureInfo.InvariantCulture,
                            "StrictRounding refused: {0} inverted or zero-volume rounded material shell(s), cavities that its clean check cannot nest (#2203), or pinches that the rounding made (#2205), remain", new object[] { lastInvertedShellBoxes.Count + lastPinchBoxes.Count });
                    } else {
                        reason = "StrictRounding refused: rounding audit found remaining degeneracies or crossings";
                    }
                    fail(PartitionStatus.RoundingNotClean, reason);
                    AbsorbedCells = absorbedList.ToArray();
                    SharedThreeWitnesses = witnesses;
                    return false;
                }

                if (!build_complex_output(sheetKeys, finalPos, finalTris, finalSheets, finalProv))
                    return false;
                forget_roundings();
                RoundingClean = false;
                AbsorbedCells = absorbedList.ToArray();
                SharedThreeWitnesses = witnesses;
                if (!(lastStage1FailureReason is null))
                    Error = lastStage1FailureReason;
                Counts["partition_sheets"] = sheetKeys.Count;
                Counts["partition_triangles"] = Complex.TriangleCount;
                Counts["partition_vertices"] = Complex.VertexCount;
                Status = PartitionStatus.Success;
                return true;
            }
        }

        bool succeed_empty()
        {
            forget_roundings();
            var empty = new NTMesh3();
            empty.EnableTriangleGroups(0);
            Complex = empty;
            InterfaceMaterials = new Index2i[0];
            ResultProvenance = TrackFaceProvenance ? new TriangleProvenance[0] : null;
            MaterialIds = new int[0];
            RoundingClean = true;
            Status = PartitionStatus.Success;
            return true;
        }

        void add_phase_ms(string name, long deltaMs)
        {
            long cur;
            PhaseMilliseconds.TryGetValue(name, out cur);
            PhaseMilliseconds[name] = cur + deltaMs;
        }

        void inc_count(string name, long delta = 1)
        {
            long cur;
            Counts.TryGetValue(name, out cur);
            Counts[name] = cur + delta;
        }
    }
}
