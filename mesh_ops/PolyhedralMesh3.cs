// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Exact axis-aligned cutting plane <c>coord[Axis] = Numerator / Denominator</c> with <c>Denominator &gt; 0</c>.
    /// Used by <see cref="PolyhedralCutCellMesher"/> so adjacent cut cells always compute identical canonical
    /// <see cref="ExactPoint3"/> intersection vertices without floating-point drift.
    /// </summary>
    public readonly struct RationalPlane : IEquatable<RationalPlane>
    {
        /// <summary>Coordinate axis (<c>0 = X</c>, <c>1 = Y</c>, <c>2 = Z</c>).</summary>
        public int Axis { get; }

        /// <summary>Reduced exact rational numerator.</summary>
        public BigInteger Numerator { get; }

        /// <summary>Reduced exact rational denominator (strictly positive).</summary>
        public BigInteger Denominator { get; }

        /// <summary>Creates a canonical exact rational plane <c>coord[axis] = numerator / denominator</c>.</summary>
        public RationalPlane(int axis, BigInteger numerator, BigInteger denominator)
        {
            if (axis < 0 || axis > 2)
                throw new ArgumentOutOfRangeException(nameof(axis), "Axis must be 0, 1, or 2");
            if (denominator.IsZero)
                throw new ArgumentException("Denominator must not be zero", nameof(denominator));
            if (denominator.Sign < 0) {
                numerator = -numerator;
                denominator = -denominator;
            }
            if (!numerator.IsZero && !denominator.IsOne) {
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(numerator), denominator);
                if (!g.IsOne && !g.IsZero) {
                    numerator /= g;
                    denominator /= g;
                }
            } else if (numerator.IsZero) {
                denominator = BigInteger.One;
            }
            Axis = axis;
            Numerator = numerator;
            Denominator = denominator;
        }

        /// <summary>Converts a finite IEEE-754 double coordinate into an exact dyadic <see cref="RationalPlane"/>.</summary>
        public static RationalPlane FromDouble(int axis, double value)
        {
            if (double.IsNaN(value) || double.IsInfinity(value))
                throw new ArgumentException("Plane coordinate must be finite", nameof(value));
            ExactPoint3.Decompose(value, out BigInteger m, out int e);
            if (m.IsZero)
                return new RationalPlane(axis, BigInteger.Zero, BigInteger.One);
            if (e >= 0)
                return new RationalPlane(axis, m << e, BigInteger.One);
            return new RationalPlane(axis, m, BigInteger.One << (-e));
        }

        /// <summary>Returns the correctly rounded double coordinate of this plane.</summary>
        public double ToDouble()
        {
            return ExactPoint3.ToDouble(Numerator, Denominator, 0);
        }

        /// <summary>Value equality on canonical <see cref="RationalPlane"/>.</summary>
        public bool Equals(RationalPlane other)
        {
            return Axis == other.Axis && Numerator == other.Numerator && Denominator == other.Denominator;
        }

        /// <inheritdoc/>
        public override bool Equals(object obj)
        {
            return obj is RationalPlane && Equals((RationalPlane)obj);
        }

        /// <inheritdoc/>
        public override int GetHashCode()
        {
            unchecked {
                int h = Axis;
                h = h * 31 + Numerator.GetHashCode();
                return h * 31 + Denominator.GetHashCode();
            }
        }
    }

    /// <summary>
    /// Oriented half-face view of a shared <see cref="PolyhedralFace"/> from the perspective of one incident cell.
    /// </summary>
    public readonly struct PolyhedralHalfFace
    {
        /// <summary>Shared polygonal face ID in <see cref="PolyhedralMesh3.Faces"/>.</summary>
        public int FaceId { get; }

        /// <summary>Cell ID on the back/interior side of this oriented half-face.</summary>
        public int CellId { get; }

        /// <summary>Adjacent cell ID across the face, or <c>-1</c> for an exterior/cavity boundary face.</summary>
        public int TwinCellId { get; }

        /// <summary>True when the face loops must be traversed in reverse order to orient outward from <see cref="CellId"/>.</summary>
        public bool IsReversed { get; }

        /// <summary>Creates a half-face handle.</summary>
        public PolyhedralHalfFace(int faceId, int cellId, int twinCellId, bool isReversed)
        {
            FaceId = faceId;
            CellId = cellId;
            TwinCellId = twinCellId;
            IsReversed = isReversed;
        }
    }

    /// <summary>
    /// Internal exact rational value <c>Num / Den</c> with <c>Den &gt; 0</c> and <c>gcd(|Num|, Den) == 1</c>.
    /// </summary>
    internal readonly struct ExactRational : IComparable<ExactRational>, IEquatable<ExactRational>
    {
        public readonly BigInteger Num;
        public readonly BigInteger Den;

        public static readonly ExactRational Zero = new ExactRational(BigInteger.Zero, BigInteger.One, true);

        ExactRational(BigInteger num, BigInteger den, bool alreadyReduced)
        {
            Num = num;
            Den = den;
        }

        public static ExactRational Create(BigInteger num, BigInteger den)
        {
            if (den.IsZero)
                throw new DivideByZeroException();
            if (num.IsZero)
                return Zero;
            if (den.Sign < 0) {
                num = -num;
                den = -den;
            }
            if (den.IsOne)
                return new ExactRational(num, BigInteger.One, true);
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
            if (!g.IsOne && !g.IsZero) {
                num /= g;
                den /= g;
            }
            return new ExactRational(num, den, true);
        }

        public static ExactRational FromInteger(BigInteger v)
        {
            return new ExactRational(v, BigInteger.One, true);
        }

        public int Sign => Num.Sign;

        public static ExactRational operator +(ExactRational a, ExactRational b)
        {
            if (a.Num.IsZero) return b;
            if (b.Num.IsZero) return a;
            if (a.Den == b.Den)
                return Create(a.Num + b.Num, a.Den);
            return Create(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
        }

        public static ExactRational operator -(ExactRational a, ExactRational b)
        {
            if (b.Num.IsZero) return a;
            if (a.Num.IsZero) return new ExactRational(-b.Num, b.Den, true);
            if (a.Den == b.Den)
                return Create(a.Num - b.Num, a.Den);
            return Create(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);
        }

        public static ExactRational operator *(ExactRational a, ExactRational b)
        {
            if (a.Num.IsZero || b.Num.IsZero) return Zero;
            return Create(a.Num * b.Num, a.Den * b.Den);
        }

        public static ExactRational Midpoint(ExactRational a, ExactRational b)
        {
            if (a.Den == b.Den)
                return Create(a.Num + b.Num, a.Den << 1);
            return Create(a.Num * b.Den + b.Num * a.Den, (a.Den * b.Den) << 1);
        }

        public int CompareTo(ExactRational other)
        {
            return (Num * other.Den).CompareTo(other.Num * Den);
        }

        public bool Equals(ExactRational other)
        {
            return Num == other.Num && Den == other.Den;
        }

        public override bool Equals(object obj) => obj is ExactRational && Equals((ExactRational)obj);

        public override int GetHashCode()
        {
            unchecked { return Num.GetHashCode() * 31 + Den.GetHashCode(); }
        }

        public double ToDouble(int scaleExp = 0)
        {
            return ExactPoint3.ToDouble(Num, Den, scaleExp);
        }

        public static ExactRational Sum(List<ExactRational> terms)
        {
            int count = terms.Count;
            if (count == 0) return Zero;
            if (count == 1) return terms[0];
            var cur = new List<ExactRational>(count);
            for (int i = 0; i < count; ++i)
                cur.Add(terms[i]);
            while (cur.Count > 1) {
                int nextCount = (cur.Count + 1) >> 1;
                var next = new List<ExactRational>(nextCount);
                int i = 0;
                for (; i + 1 < cur.Count; i += 2)
                    next.Add(cur[i] + cur[i + 1]);
                if (i < cur.Count)
                    next.Add(cur[i]);
                cur = next;
            }
            return cur[0];
        }
    }

    /// <summary>
    /// Exact integer supporting plane <c>NX*x + NY*y + NZ*z = D</c> in the shifted integer grid, with dominant projection axis.
    /// </summary>
    internal readonly struct ExactPlaneKey : IEquatable<ExactPlaneKey>
    {
        public readonly BigInteger NX, NY, NZ, D;
        public readonly int DomAxis;
        public readonly int DomSign;

        public ExactPlaneKey(BigInteger nx, BigInteger ny, BigInteger nz, BigInteger d, int domAxis, int domSign)
        {
            NX = nx; NY = ny; NZ = nz; D = d;
            DomAxis = domAxis;
            DomSign = domSign;
        }

        public static ExactPlaneKey Create(BigInteger nx, BigInteger ny, BigInteger nz, BigInteger d)
        {
            BigInteger g = BigInteger.GreatestCommonDivisor(
                BigInteger.GreatestCommonDivisor(BigInteger.Abs(nx), BigInteger.Abs(ny)),
                BigInteger.GreatestCommonDivisor(BigInteger.Abs(nz), BigInteger.Abs(d)));
            if (!g.IsOne && !g.IsZero) {
                nx /= g; ny /= g; nz /= g; d /= g;
            }
            BigInteger ax = BigInteger.Abs(nx), ay = BigInteger.Abs(ny), az = BigInteger.Abs(nz);
            int axis = (ax >= ay && ax >= az) ? 0 : (ay >= az ? 1 : 2);
            int sign = (axis == 0 ? nx : (axis == 1 ? ny : nz)).Sign;
            return new ExactPlaneKey(nx, ny, nz, d, axis, sign);
        }

        public ExactPlaneKey Flipped()
        {
            return new ExactPlaneKey(-NX, -NY, -NZ, -D, DomAxis, -DomSign);
        }

        public BigInteger NormalComponent(int axis)
        {
            return axis == 0 ? NX : (axis == 1 ? NY : NZ);
        }

        public BigInteger SignedEval(ExactPoint3 p)
        {
            return NX * p.X + NY * p.Y + NZ * p.Z - D * p.W;
        }

        public Vector3d UnitNormalDouble()
        {
            long bx = ExactPoint3.BitLength(NX);
            long by = ExactPoint3.BitLength(NY);
            long bz = ExactPoint3.BitLength(NZ);
            long maxB = bx > by ? (bx > bz ? bx : bz) : (by > bz ? by : bz);
            int shift = maxB > 500 ? (int)(maxB - 500) : 0;
            double dx = ExactPoint3.ToDoubleNearest(shift > 0 ? NX >> shift : NX);
            double dy = ExactPoint3.ToDoubleNearest(shift > 0 ? NY >> shift : NY);
            double dz = ExactPoint3.ToDoubleNearest(shift > 0 ? NZ >> shift : NZ);
            double ax = Math.Abs(dx);
            double ay = Math.Abs(dy);
            double az = Math.Abs(dz);
            double m = ax > ay ? ax : ay;
            if (az > m) m = az;
            if (m == 0) return Vector3d.Zero;
            dx /= m; dy /= m; dz /= m;
            double len = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            return new Vector3d(dx / len, dy / len, dz / len);
        }

        public bool Equals(ExactPlaneKey other)
        {
            return NX == other.NX && NY == other.NY && NZ == other.NZ && D == other.D;
        }

        public override bool Equals(object obj) => obj is ExactPlaneKey && Equals((ExactPlaneKey)obj);

        public override int GetHashCode()
        {
            unchecked {
                int h = NX.GetHashCode();
                h = h * 31 + NY.GetHashCode();
                h = h * 31 + NZ.GetHashCode();
                return h * 31 + D.GetHashCode();
            }
        }
    }

    /// <summary>
    /// Shared planar polygonal face in a <see cref="PolyhedralMesh3"/> with OpenFOAM-style owner/neighbor cell adjacency.
    /// The outer loop is counter-clockwise when viewed from outside <see cref="OwnerCell"/> (normal points from
    /// <see cref="OwnerCell"/> toward <see cref="NeighborCell"/>, or outward to void when <see cref="NeighborCell"/> is <c>-1</c>).
    /// Optional <see cref="HoleLoops"/> are clockwise in the same plane (e.g., an annular cross-section of a hollow shell).
    /// </summary>
    public sealed class PolyhedralFace
    {
        /// <summary>0-based face index in <see cref="PolyhedralMesh3.Faces"/>.</summary>
        public int FaceId { get; }

        /// <summary>Owner cell index (<c>&gt;= 0</c>) on the back side of the face.</summary>
        public int OwnerCell { get; }

        /// <summary>Neighbor cell index (<c>&gt; OwnerCell</c>) for internal faces, or <c>-1</c> for boundary/void faces.</summary>
        public int NeighborCell { get; }

        /// <summary>CCW vertex indices bounding the face exterior from the perspective of <see cref="OwnerCell"/>.</summary>
        public int[] OuterLoop { get; }

        /// <summary>Zero or more CW hole loops in the same plane (empty array when the face is simply connected).</summary>
        public int[][] HoleLoops { get; }

        /// <summary>Unit outward normal pointing from <see cref="OwnerCell"/> toward <see cref="NeighborCell"/>.</summary>
        public Vector3d PlaneNormal { get; }

        internal readonly ExactPlaneKey ExactPlane;

        /// <summary>True iff this face bounds the exterior or an enclosed void cavity (<see cref="NeighborCell"/> &lt; 0).</summary>
        public bool IsBoundary => NeighborCell < 0;

        /// <summary>True iff this face is shared by two solid polyhedral cells (<see cref="NeighborCell"/> &gt;= 0).</summary>
        public bool IsInternal => NeighborCell >= 0;

        internal PolyhedralFace(int faceId, int ownerCell, int neighborCell, int[] outerLoop, int[][] holeLoops, ExactPlaneKey exactPlane)
        {
            FaceId = faceId;
            OwnerCell = ownerCell;
            NeighborCell = neighborCell;
            OuterLoop = outerLoop;
            HoleLoops = holeLoops;
            ExactPlane = exactPlane;
            PlaneNormal = exactPlane.UnitNormalDouble();
        }
    }

    /// <summary>
    /// Closed volumetric polyhedral cell in a <see cref="PolyhedralMesh3"/>.
    /// </summary>
    public sealed class PolyhedralCell
    {
        /// <summary>0-based cell index in <see cref="PolyhedralMesh3.Cells"/>.</summary>
        public int CellId { get; }

        /// <summary>Positive material ID inherited from <see cref="ExactMeshPartition"/>.</summary>
        public int MaterialId { get; }

        /// <summary>Sorted incident face IDs in <see cref="PolyhedralMesh3.Faces"/>.</summary>
        public int[] FaceIds { get; }

        /// <summary>Aligned with <see cref="FaceIds"/>: false when <c>OwnerCell == CellId</c>, true when <c>NeighborCell == CellId</c>.</summary>
        public bool[] FaceReversed { get; }

        /// <summary>Number of connected boundary shells (<c>1</c> for a solid cell without cavities; <c>&gt;= 2</c> if enclosing inner cavities/inclusions).</summary>
        public int ShellCount { get; }

        /// <summary>Exact cell volume converted to world-unit <c>double</c>.</summary>
        public double Volume { get; }

        /// <summary>Exact sign of signed volume (<c>+1</c> for a valid positively oriented cell).</summary>
        public int ExactVolumeSign { get; }

        /// <summary>Total boundary surface area in world units.</summary>
        public double SurfaceArea { get; }

        /// <summary>Representative interior/centroid point in world coordinates.</summary>
        public Vector3d Centroid { get; }

        /// <summary>True iff the cell is a convex 6-quad, 8-vertex pure hexahedron with no face holes or collinear vertices.</summary>
        public bool IsPureHex { get; }

        /// <summary>True iff the cell is a single closed, connected, edge-manifold genus-0 shell with no interior face holes (<c>HoleLoops.Length == 0</c>) whose every shared edge has exact dihedral angle &lt;= pi (allowing non-convex weakly-simple coplanar sub-polygons along material interfaces).</summary>
        public bool IsConvex { get; }

        /// <summary>True iff the cell is convex or has a certified exact kernel point strictly behind every face plane.</summary>
        public bool IsStarShaped { get; }

        internal readonly ExactRational ExactVol6;

        internal PolyhedralCell(
            int cellId, int materialId, int[] faceIds, bool[] faceReversed, int shellCount,
            ExactRational exactVol6, double volume, double surfaceArea, Vector3d centroid,
            bool isPureHex, bool isConvex, bool isStarShaped)
        {
            CellId = cellId;
            MaterialId = materialId;
            FaceIds = faceIds;
            FaceReversed = faceReversed;
            ShellCount = shellCount;
            ExactVol6 = exactVol6;
            ExactVolumeSign = exactVol6.Sign;
            Volume = volume;
            SurfaceArea = surfaceArea;
            Centroid = centroid;
            IsPureHex = isPureHex;
            IsConvex = isConvex;
            IsStarShaped = isStarShaped;
        }
    }

    /// <summary>
    /// Solver-readiness, topological conformity, and volume-conservation metrics for a <see cref="PolyhedralMesh3"/>.
    /// </summary>
    public sealed class PolyhedralMeshMetrics
    {
        /// <summary>Total number of closed polyhedral cells.</summary>
        public int CellCount { get; internal set; }

        /// <summary>Number of pure convex 6-quad hexahedral cells.</summary>
        public int PureHexCellCount { get; internal set; }

        /// <summary>Number of non-hexahedral cut/general polyhedral cells.</summary>
        public int CutCellCount { get; internal set; }

        /// <summary>Total number of shared polygonal faces.</summary>
        public int FaceCount { get; internal set; }

        /// <summary>Number of internal shared faces (<c>NeighborCell &gt;= 0</c>).</summary>
        public int InternalFaceCount { get; internal set; }

        /// <summary>Number of internal faces separating two different materials.</summary>
        public int MaterialInterfaceFaceCount { get; internal set; }

        /// <summary>Number of exterior/cavity boundary faces (<c>NeighborCell &lt; 0</c>).</summary>
        public int BoundaryFaceCount { get; internal set; }

        /// <summary>Total number of unique canonical vertices.</summary>
        public int VertexCount { get; internal set; }

        /// <summary>Number of cells verified to be topologically closed (every directed face edge has an exact opposite partner).</summary>
        public int ClosedCellCount { get; internal set; }

        /// <summary>Number of cells with strictly positive exact volume.</summary>
        public int PositiveVolumeCellCount { get; internal set; }

        /// <summary>Number of cells with zero or negative exact volume.</summary>
        public int ZeroOrNegativeVolumeCellCount { get; internal set; }

        /// <summary>Total unmatched directed half-edges across all cells (must be <c>0</c>).</summary>
        public int DanglingEdgeCount { get; internal set; }

        /// <summary>Number of internal faces verified to have an exact reversed twin half-face between owner and neighbor.</summary>
        public int MatchedInternalFaceCount { get; internal set; }

        /// <summary>Number of internal faces failing exact twin verification (must be <c>0</c>).</summary>
        public int UnmatchedInternalFaceCount { get; internal set; }

        /// <summary>Fraction of internal faces with an exact matching reversed twin half-face (<c>1.0</c> for 100% conformal complexes).</summary>
        public double InterfaceConformityFraction { get; internal set; }

        /// <summary>Number of topological T-junction hanging nodes (a vertex strictly inside another face's open edge; must be <c>0</c>).</summary>
        public int HangingNodeCount { get; internal set; }

        /// <summary>Number of 180-degree collinear vertices on polygon loops (e.g. shared seam/junction nodes or coarse-to-fine octree face transition nodes).</summary>
        public int CollinearFaceVertexCount { get; internal set; }

        /// <summary>Maximum absolute point-to-plane distance across all rounded double face vertices (world units).</summary>
        public double MaxFacePlanarityError { get; internal set; }

        /// <summary>Number of faces failing exact rational planarity (must be <c>0</c>).</summary>
        public int ExactNonPlanarFaceCount { get; internal set; }

        /// <summary>Number of exactly convex cells.</summary>
        public int ConvexCellCount { get; internal set; }

        /// <summary>Number of star-shaped cells (convex cells plus non-convex cells with a certified exact interior kernel point).</summary>
        public int StarShapedCellCount { get; internal set; }

        /// <summary>Smallest cell volume in world units.</summary>
        public double MinCellVolume { get; internal set; }

        /// <summary>Median cell volume in world units.</summary>
        public double MedianCellVolume { get; internal set; }

        /// <summary>Largest cell volume in world units.</summary>
        public double MaxCellVolume { get; internal set; }

        /// <summary>Ratio <c>MinCellVolume / MedianCellVolume</c>, exposing small cut-cell CFL/conditioning severity.</summary>
        public double MinCutCellVolumeRatio { get; internal set; }

        /// <summary>Ratio <c>MinCellVolume / gridCellVolume</c> (equals <see cref="MinCutCellVolumeRatio"/> when no background grid cell volume is supplied).</summary>
        public double MinGridCellVolumeRatio { get; internal set; }

        /// <summary>Total summed volume across all cells in world units.</summary>
        public double TotalVolume { get; internal set; }

        /// <summary>Sum of absolute per-material volume errors against <see cref="ExactMeshPartition.ExactMaterialVolumes"/> (0 if no reference volumes were provided).</summary>
        public double TotalVolumeError { get; internal set; }

        /// <summary>Maximum relative per-material volume error against reference volumes.</summary>
        public double MaxRelativeVolumeError { get; internal set; }

        /// <summary>True iff every material's summed cell volume falls strictly inside <c>[Lo, Hi]</c> of the corresponding reference <see cref="MaterialVolumeInterval"/>.</summary>
        public bool AllMaterialsWithinExactInterval { get; internal set; }

        /// <summary>Exact-summed cell volumes per material ID.</summary>
        public Dictionary<int, double> MaterialVolumes { get; internal set; } = new Dictionary<int, double>();

        /// <summary>Absolute per-material volume error against reference volumes.</summary>
        public Dictionary<int, double> MaterialVolumeErrors { get; internal set; } = new Dictionary<int, double>();

        /// <summary>Cell count per material ID.</summary>
        public Dictionary<int, int> CellsPerMaterial { get; internal set; } = new Dictionary<int, int>();

        /// <summary>Number of faces with a non-simple loop (repeated vertex / figure-8), wrong loop orientation, or hole outside its outer loop (must be <c>0</c>).</summary>
        public int InvalidFaceLoopCount { get; internal set; }

        /// <summary>Number of cell-local undirected edges whose incidence count on a single cell is not 2 (non-manifold cell edge; must be <c>0</c>).</summary>
        public int NonManifoldCellEdgeCount { get; internal set; }

        /// <summary>Number of distinct exact vertices in <see cref="PolyhedralMesh3.ExactVertices"/> that round to an already-present IEEE-754 double coordinate in <see cref="PolyhedralMesh3.Vertices"/>.</summary>
        public int CollidingDoubleVertexCount { get; internal set; }

        /// <summary>Number of unclosed 2D boundary loops dropped during polygon extraction (diagnostic; expected <c>0</c>).</summary>
        public int DroppedUnclosedLoopCount { get; internal set; }

        /// <summary>Number of zero-area 2D boundary loops dropped during polygon extraction (diagnostic; may be non-zero on degenerate grid-grazing coplanar splits).</summary>
        public int DroppedZeroAreaLoopCount { get; internal set; }

        /// <summary>Number of hole loops that could not be assigned to any enclosing outer loop during polygon extraction (diagnostic; expected <c>0</c>).</summary>
        public int DroppedUnassignedHoleCount { get; internal set; }

        /// <summary>Total bit-weighted candidate work-face visits across all slicing calls during <see cref="PolyhedralCutCellMesher.Compute"/> (weight 1 for shifted plane bit length &lt;= 64, scaling quadratically above 64 bits; for scaling and work-bound diagnostics).</summary>
        public long SliceFaceVisitCount { get; internal set; }

        /// <summary>Total paired cell-edge dihedral checks performed by exact cell convexity verification during <see cref="PolyhedralCutCellMesher.Compute"/> (for O(E) scaling diagnostics).</summary>
        public long ConvexCheckEdgeVisitCount { get; internal set; }

        /// <summary>End-to-end wall time in milliseconds (populated by <see cref="PolyhedralCutCellMesher"/>).</summary>
        public double WallMs { get; internal set; }

        /// <summary>True iff conformity is 100%, every cell is closed and edge-manifold with exact positive volume, every face loop is simple with properly contained holes, zero dangling edges, zero hanging nodes, and zero exact non-planar faces.</summary>
        public bool IsFullyConformal =>
            InterfaceConformityFraction == 1.0 &&
            UnmatchedInternalFaceCount == 0 &&
            DanglingEdgeCount == 0 &&
            NonManifoldCellEdgeCount == 0 &&
            InvalidFaceLoopCount == 0 &&
            ClosedCellCount == CellCount &&
            PositiveVolumeCellCount == CellCount &&
            ZeroOrNegativeVolumeCellCount == 0 &&
            HangingNodeCount == 0 &&
            ExactNonPlanarFaceCount == 0;
    }

    /// <summary>
    /// General closed volumetric polyhedral cell complex with shared polygonal faces, OpenFOAM/VEM-style owner/neighbor
    /// half-face adjacency, per-cell material IDs, and canonical exact rational vertex coordinates (<see cref="ExactPoint3"/>).
    /// </summary>
    public sealed class PolyhedralMesh3
    {
        readonly ExactPoint3[] exactVertices;
        readonly Vector3d[] vertices;
        readonly PolyhedralFace[] faces;
        readonly PolyhedralCell[] cells;

        /// <summary>Power-of-two scale exponent <c>e0</c> such that world coordinate = <c>ExactVertices[v] * 2^e0</c>.</summary>
        public int ScaleExponent { get; }

        /// <summary>Canonical exact rational vertices in the shifted grid.</summary>
        public IReadOnlyList<ExactPoint3> ExactVertices => exactVertices;

        /// <summary>Correctly rounded world-space double vertices (<c>ExactVertices[v].ToVector3d(ScaleExponent)</c>).</summary>
        public IReadOnlyList<Vector3d> Vertices => vertices;

        /// <summary>Shared planar polygonal faces.</summary>
        public IReadOnlyList<PolyhedralFace> Faces => faces;

        /// <summary>Closed volumetric polyhedral cells.</summary>
        public IReadOnlyList<PolyhedralCell> Cells => cells;

        /// <summary>Number of unique vertices.</summary>
        public int VertexCount => vertices.Length;

        /// <summary>Number of shared polygonal faces.</summary>
        public int FaceCount => faces.Length;

        /// <summary>Number of closed polyhedral cells.</summary>
        public int CellCount => cells.Length;

        internal PolyhedralMesh3(int scaleExponent, ExactPoint3[] exactVertices, Vector3d[] vertices, PolyhedralFace[] faces, PolyhedralCell[] cells)
        {
            ScaleExponent = scaleExponent;
            this.exactVertices = exactVertices;
            this.vertices = vertices;
            this.faces = faces;
            this.cells = cells;
        }

        /// <summary>Returns the oriented half-face view of <paramref name="faceId"/> from <paramref name="cellId"/>.</summary>
        public PolyhedralHalfFace GetHalfFace(int faceId, int cellId)
        {
            PolyhedralFace f = faces[faceId];
            if (f.OwnerCell == cellId)
                return new PolyhedralHalfFace(faceId, cellId, f.NeighborCell, false);
            if (f.NeighborCell == cellId)
                return new PolyhedralHalfFace(faceId, cellId, f.OwnerCell, true);
            throw new ArgumentException("Cell is not incident to face.");
        }

        /// <summary>Returns the outer loop of <paramref name="faceId"/> oriented CCW outward from <paramref name="cellId"/>.</summary>
        public int[] GetOrientedOuterLoop(int faceId, int cellId)
        {
            PolyhedralFace f = faces[faceId];
            if (f.OwnerCell == cellId) {
                var copy = new int[f.OuterLoop.Length];
                Array.Copy(f.OuterLoop, copy, copy.Length);
                return copy;
            }
            if (f.NeighborCell == cellId) {
                int n = f.OuterLoop.Length;
                var rev = new int[n];
                for (int i = 0; i < n; ++i)
                    rev[i] = f.OuterLoop[n - 1 - i];
                return rev;
            }
            throw new ArgumentException("Cell is not incident to face.");
        }

        /// <summary>Returns the hole loops of <paramref name="faceId"/> oriented CW outward from <paramref name="cellId"/>.</summary>
        public int[][] GetOrientedHoleLoops(int faceId, int cellId)
        {
            PolyhedralFace f = faces[faceId];
            bool rev;
            if (f.OwnerCell == cellId) rev = false;
            else if (f.NeighborCell == cellId) rev = true;
            else throw new ArgumentException("Cell is not incident to face.");

            int hCount = f.HoleLoops.Length;
            if (hCount == 0) return new int[0][];
            var result = new int[hCount][];
            for (int h = 0; h < hCount; ++h) {
                int[] src = f.HoleLoops[h];
                int n = src.Length;
                var dst = new int[n];
                if (!rev) {
                    Array.Copy(src, dst, n);
                } else {
                    for (int i = 0; i < n; ++i)
                        dst[i] = src[n - 1 - i];
                }
                result[h] = dst;
            }
            return result;
        }

        /// <summary>Returns true iff <paramref name="faceId"/> is an internal face separating two distinct materials.</summary>
        public bool IsMaterialInterface(int faceId)
        {
            PolyhedralFace f = faces[faceId];
            if (f.NeighborCell < 0) return false;
            return cells[f.OwnerCell].MaterialId != cells[f.NeighborCell].MaterialId;
        }

        /// <summary>
        /// Independently audits topology conformity, cell closure, exact planarity, hanging nodes, convexity,
        /// star-shapedness, cut-cell volume ratios, and exact per-material volume conservation.
        /// </summary>
        public PolyhedralMeshMetrics ComputeMetrics(
            IReadOnlyDictionary<int, MaterialVolumeInterval> referenceMaterialVolumes = null,
            double? gridCellVolume = null)
        {
            return ComputeMetricsInternal(referenceMaterialVolumes, gridCellVolume, default(CancellationToken), out _);
        }

        internal PolyhedralMeshMetrics ComputeMetricsInternal(
            IReadOnlyDictionary<int, MaterialVolumeInterval> referenceMaterialVolumes,
            double? gridCellVolume,
            CancellationToken cancellation,
            out bool cancelled)
        {
            cancelled = false;
            var m = new PolyhedralMeshMetrics {
                CellCount = cells.Length,
                FaceCount = faces.Length,
                VertexCount = vertices.Length,
                MinCellVolume = cells.Length > 0 ? double.PositiveInfinity : 0.0,
                MaxCellVolume = 0.0,
                AllMaterialsWithinExactInterval = true
            };

            // 1. Face counts, exact planarity, double planarity, collinear vertices, and twin half-face audit.
            var cellHasFace = new HashSet<IntPairKey>();
            for (int ci = 0; ci < cells.Length; ++ci) {
                // Defence in depth: periodic cancellation check alongside the post-loop check before CountExactHangingNodes.
                if ((ci & 255) == 0 && cancellation.IsCancellationRequested) { cancelled = true; return null; }
                PolyhedralCell c = cells[ci];
                for (int k = 0; k < c.FaceIds.Length; ++k) {
                    cellHasFace.Add(new IntPairKey(ci, c.FaceIds[k]));
                }
            }

            double maxPlanarErr = 0.0;
            int exactNonPlanar = 0;
            int invalidFaceLoops = 0;
            int collinearCount = 0;
            var uniqueEdges = new HashSet<IntPairKey>();
            var uniqueEdgeList = new List<long>();

            for (int fi = 0; fi < faces.Length; ++fi) {
                // Defence in depth: periodic cancellation check alongside the cell-loop and post-loop checks.
                if ((fi & 255) == 0 && cancellation.IsCancellationRequested) { cancelled = true; return null; }
                PolyhedralFace f = faces[fi];
                if (f.IsBoundary) {
                    m.BoundaryFaceCount++;
                } else {
                    m.InternalFaceCount++;
                    if (cells[f.OwnerCell].MaterialId != cells[f.NeighborCell].MaterialId)
                        m.MaterialInterfaceFaceCount++;

                    // Independently verify exact twin half-face consistency:
                    // Owner references f with FaceReversed=false, Neighbor references f with FaceReversed=true,
                    // and oriented loops are exact reversals of each other.
                    bool ownerOk = f.OwnerCell >= 0 && f.OwnerCell < cells.Length &&
                                   cellHasFace.Contains(new IntPairKey(f.OwnerCell, fi));
                    bool neighOk = f.NeighborCell >= 0 && f.NeighborCell < cells.Length &&
                                   f.NeighborCell > f.OwnerCell &&
                                   cellHasFace.Contains(new IntPairKey(f.NeighborCell, fi));
                    bool twinOk = ownerOk && neighOk && f.OuterLoop.Length >= 3;
                    for (int h = 0; h < f.HoleLoops.Length && twinOk; ++h) {
                        if (f.HoleLoops[h].Length < 3) twinOk = false;
                    }
                    if (twinOk) {
                        PolyhedralCell ownerCell = cells[f.OwnerCell];
                        PolyhedralCell neighCell = cells[f.NeighborCell];
                        int oi = BinarySearchInt(ownerCell.FaceIds, fi);
                        int ni = BinarySearchInt(neighCell.FaceIds, fi);
                        twinOk = oi >= 0 && ni >= 0 && !ownerCell.FaceReversed[oi] && neighCell.FaceReversed[ni];
                    }
                    if (twinOk) m.MatchedInternalFaceCount++;
                    else m.UnmatchedInternalFaceCount++;
                }

                // Exact planarity + double planarity + weakly-simple loop/hole audit + collinear vertex count + unique edges.
                bool facePlanarExact = f.OuterLoop.Length >= 3;
                bool faceLoopsValid = f.OuterLoop.Length >= 3;
                Vector3d p0 = f.OuterLoop.Length > 0 ? vertices[f.OuterLoop[0]] : Vector3d.Zero;
                Vector3d nrm = f.PlaneNormal;
                int loopTotal = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopTotal; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    int n = loop.Length;
                    if (n < 3) {
                        facePlanarExact = false;
                        faceLoopsValid = false;
                    }
                    for (int k = 0; k < n; ++k) {
                        int vPrev = loop[(k - 1 + n) % n];
                        int vCurr = loop[k];
                        int vNext = loop[(k + 1) % n];

                        if (!f.ExactPlane.SignedEval(exactVertices[vCurr]).IsZero)
                            facePlanarExact = false;

                        double err = Math.Abs((vertices[vCurr] - p0).Dot(nrm));
                        if (double.IsNaN(err) || err > maxPlanarErr) maxPlanarErr = err;

                        if (AreCollinearExact(exactVertices[vPrev], exactVertices[vCurr], exactVertices[vNext]))
                            collinearCount++;

                        int lo = vCurr < vNext ? vCurr : vNext;
                        int hi = vCurr < vNext ? vNext : vCurr;
                        if (uniqueEdges.Add(new IntPairKey(lo, hi)))
                            uniqueEdgeList.Add((((long)lo) << 32) | (uint)hi);
                    }
                }
                if (faceLoopsValid) {
                    GetProjectionAxes(f.ExactPlane, out int uAxis, out int vAxis, out int domSign);
                    if (!IsLoopWeaklySimpleExact(exactVertices, f.OuterLoop, uAxis, vAxis, domSign) ||
                        SignedArea2DExact(exactVertices, f.OuterLoop, uAxis, vAxis, domSign).Sign <= 0) {
                        faceLoopsValid = false;
                    } else {
                        for (int h = 0; h < f.HoleLoops.Length; ++h) {
                            int[] hole = f.HoleLoops[h];
                            if (!IsLoopWeaklySimpleExact(exactVertices, hole, uAxis, vAxis, domSign) ||
                                SignedArea2DExact(exactVertices, hole, uAxis, vAxis, domSign).Sign >= 0) {
                                faceLoopsValid = false;
                                break;
                            }
                            ExactPoint3 testPt = PickHoleTestPointOffLoop(hole, f.OuterLoop, exactVertices, uAxis, vAxis);
                            if (!PointInLoop2DExact(testPt, exactVertices, f.OuterLoop, uAxis, vAxis) ||
                                LoopsProperlyCross2DExact(exactVertices, f.OuterLoop, hole, uAxis, vAxis)) {
                                faceLoopsValid = false;
                                break;
                            }
                            for (int h2 = 0; h2 < h; ++h2) {
                                if (LoopsProperlyCross2DExact(exactVertices, f.HoleLoops[h2], hole, uAxis, vAxis)) {
                                    faceLoopsValid = false;
                                    break;
                                }
                            }
                            if (!faceLoopsValid)
                                break;
                        }
                    }
                }
                if (!facePlanarExact) exactNonPlanar++;
                if (!faceLoopsValid) invalidFaceLoops++;
            }

            m.MaxFacePlanarityError = maxPlanarErr;
            m.ExactNonPlanarFaceCount = exactNonPlanar;
            m.InvalidFaceLoopCount = invalidFaceLoops;
            m.CollinearFaceVertexCount = collinearCount;
            m.InterfaceConformityFraction = m.InternalFaceCount == 0
                ? 1.0
                : (double)m.MatchedInternalFaceCount / m.InternalFaceCount;

            // Count distinct exact vertices colliding onto identical rounded IEEE-754 double coordinates.
            var seenDoubleVerts = new HashSet<DoubleTripleKey>();
            int collidingDoubles = 0;
            for (int i = 0; i < vertices.Length; ++i) {
                Vector3d v = vertices[i];
                long bx = BitConverter.DoubleToInt64Bits(v.x == 0.0 ? 0.0 : v.x);
                long by = BitConverter.DoubleToInt64Bits(v.y == 0.0 ? 0.0 : v.y);
                long bz = BitConverter.DoubleToInt64Bits(v.z == 0.0 ? 0.0 : v.z);
                if (!seenDoubleVerts.Add(new DoubleTripleKey(bx, by, bz)))
                    collidingDoubles++;
            }
            m.CollidingDoubleVertexCount = collidingDoubles;

            // 2. Per-cell independent closure & edge-manifold audit, exact volume sums, convexity, star-shapedness.
            var cellVolumes = new List<double>(cells.Length);
            var matVol6Terms = new Dictionary<int, List<ExactRational>>();
            var matIds = new List<int>();
            int totalDangling = 0;
            int totalNonManifoldCellEdges = 0;

            for (int ci = 0; ci < cells.Length; ++ci) {
                PolyhedralCell c = cells[ci];
                if (c.IsPureHex) m.PureHexCellCount++;
                else m.CutCellCount++;
                if (c.IsConvex) m.ConvexCellCount++;
                if (c.IsStarShaped) m.StarShapedCellCount++;

                if (c.ExactVolumeSign > 0) m.PositiveVolumeCellCount++;
                else m.ZeroOrNegativeVolumeCellCount++;

                // Independent edge-matching closure and edge-manifoldness audit for this cell.
                var dirEdges = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                var dirEdgeKeys = new List<long>();
                var undirEdges = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                var undirEdgeKeys = new List<long>();
                for (int fk = 0; fk < c.FaceIds.Length; ++fk) {
                    int fi = c.FaceIds[fk];
                    bool rev = c.FaceReversed[fk];
                    PolyhedralFace f = faces[fi];
                    int loopTotal = 1 + f.HoleLoops.Length;
                    for (int li = 0; li < loopTotal; ++li) {
                        int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                        int n = loop.Length;
                        for (int k = 0; k < n; ++k) {
                            int u = rev ? loop[(k + 1) % n] : loop[k];
                            int v = rev ? loop[k] : loop[(k + 1) % n];
                            int lo = u < v ? u : v;
                            int hi = u < v ? v : u;
                            long uek = (((long)lo) << 32) | (uint)hi;
                            if (!undirEdges.TryGetValue(uek, out int uc))
                                undirEdgeKeys.Add(uek);
                            undirEdges[uek] = uc + 1;

                            long fwd = (((long)u) << 32) | (uint)v;
                            long bwd = (((long)v) << 32) | (uint)u;
                            if (dirEdges.TryGetValue(bwd, out int cnt) && cnt > 0) {
                                if (cnt == 1) dirEdges.Remove(bwd);
                                else dirEdges[bwd] = cnt - 1;
                            } else {
                                if (!dirEdges.TryGetValue(fwd, out int fc))
                                    dirEdgeKeys.Add(fwd);
                                dirEdges[fwd] = fc + 1;
                            }
                        }
                    }
                }
                int cellDangling = 0;
                for (int i = 0; i < dirEdgeKeys.Count; ++i) {
                    if (dirEdges.TryGetValue(dirEdgeKeys[i], out int cnt)) {
                        cellDangling += cnt;
                        dirEdges.Remove(dirEdgeKeys[i]);
                    }
                }
                int cellNonManifold = 0;
                for (int i = 0; i < undirEdgeKeys.Count; ++i) {
                    if (undirEdges[undirEdgeKeys[i]] != 2)
                        cellNonManifold++;
                }
                totalDangling += cellDangling;
                totalNonManifoldCellEdges += cellNonManifold;
                if (cellDangling == 0 && c.FaceIds.Length >= 4)
                    m.ClosedCellCount++;

                double vol = c.Volume;
                cellVolumes.Add(vol);
                if (vol < m.MinCellVolume) m.MinCellVolume = vol;
                if (vol > m.MaxCellVolume) m.MaxCellVolume = vol;

                if (!matVol6Terms.TryGetValue(c.MaterialId, out List<ExactRational> terms)) {
                    terms = new List<ExactRational>();
                    matVol6Terms[c.MaterialId] = terms;
                    matIds.Add(c.MaterialId);
                }
                terms.Add(c.ExactVol6);

                m.CellsPerMaterial.TryGetValue(c.MaterialId, out int matCnt);
                m.CellsPerMaterial[c.MaterialId] = matCnt + 1;
            }

            m.DanglingEdgeCount = totalDangling;
            m.NonManifoldCellEdgeCount = totalNonManifoldCellEdges;

            matIds.Sort();
            var matVol6 = new Dictionary<int, ExactRational>(matIds.Count);
            var matTotals = new List<ExactRational>(matIds.Count);
            for (int i = 0; i < matIds.Count; ++i) {
                int matId = matIds[i];
                ExactRational rv = ExactRational.Sum(matVol6Terms[matId]);
                matVol6[matId] = rv;
                matTotals.Add(rv);
                m.MaterialVolumes[matId] = rv.Sign == 0
                    ? 0.0
                    : ExactPoint3.ToDouble(rv.Num, rv.Den * 6, 3 * ScaleExponent);
            }
            ExactRational totalVol6 = ExactRational.Sum(matTotals);
            m.TotalVolume = totalVol6.Sign == 0 ? 0.0 : ExactPoint3.ToDouble(totalVol6.Num, totalVol6.Den * 6, 3 * ScaleExponent);

            if (cellVolumes.Count > 0) {
                cellVolumes.Sort();
                int mid = cellVolumes.Count / 2;
                m.MedianCellVolume = (cellVolumes.Count & 1) == 1
                    ? cellVolumes[mid]
                    : 0.5 * cellVolumes[mid - 1] + 0.5 * cellVolumes[mid];
                m.MinCutCellVolumeRatio = m.MedianCellVolume > 0.0 ? m.MinCellVolume / m.MedianCellVolume : 0.0;
                if (gridCellVolume.HasValue && gridCellVolume.Value > 0.0)
                    m.MinGridCellVolumeRatio = m.MinCellVolume / gridCellVolume.Value;
                else
                    m.MinGridCellVolumeRatio = m.MinCutCellVolumeRatio;
            }

            // 3. Independent geometric T-junction (hanging node) audit:
            // check if any vertex lies strictly in the open interior of any edge in exact arithmetic.
            if (cancellation.IsCancellationRequested) { cancelled = true; return null; }
            m.HangingNodeCount = CountExactHangingNodes(uniqueEdgeList, cancellation, out cancelled);
            if (cancelled) return null;

            // 4. Per-material exact volume comparison against ExactMeshPartition.ExactMaterialVolumes.

            if (referenceMaterialVolumes != null) {
                var allMats = new HashSet<int>();
                var sortedMats = new List<int>(matIds.Count);
                for (int i = 0; i < matIds.Count; ++i) {
                    if (allMats.Add(matIds[i]))
                        sortedMats.Add(matIds[i]);
                }
                foreach (int rm in referenceMaterialVolumes.Keys) {
                    if (allMats.Add(rm))
                        sortedMats.Add(rm);
                }
                sortedMats.Sort();

                double totalErr = 0.0;
                double maxRelErr = 0.0;
                bool allInIv = true;
                for (int i = 0; i < sortedMats.Count; ++i) {
                    int matId = sortedMats[i];
                    m.MaterialVolumes.TryGetValue(matId, out double actual);
                    if (!referenceMaterialVolumes.TryGetValue(matId, out MaterialVolumeInterval refIv)) {
                        totalErr += Math.Abs(actual);
                        maxRelErr = double.PositiveInfinity;
                        allInIv = false;
                        m.MaterialVolumeErrors[matId] = Math.Abs(actual);
                        continue;
                    }
                    double err = Math.Abs(actual - refIv.Mid);
                    m.MaterialVolumeErrors[matId] = err;
                    totalErr += err;
                    double denom = Math.Abs(refIv.Mid);
                    double rel = denom > 0.0 ? err / denom : (err == 0.0 ? 0.0 : double.PositiveInfinity);
                    if (double.IsNaN(rel) || rel > maxRelErr) maxRelErr = rel;
                    if (!(actual >= refIv.Lo && actual <= refIv.Hi))
                        allInIv = false;
                }
                m.TotalVolumeError = totalErr;
                m.MaxRelativeVolumeError = maxRelErr;
                m.AllMaterialsWithinExactInterval = allInIv;
            }

            return m;
        }

        static int BinarySearchInt(int[] arr, int target)
        {
            int lo = 0, hi = arr.Length - 1;
            while (lo <= hi) {
                int mid = lo + ((hi - lo) >> 1);
                int v = arr[mid];
                if (v == target) return mid;
                if (v < target) lo = mid + 1;
                else hi = mid - 1;
            }
            return -1;
        }

        internal int CountExactHangingNodes(List<long> edgeList, CancellationToken cancellation, out bool cancelled)
        {
            cancelled = false;
            if (vertices.Length == 0 || edgeList.Count == 0)
                return 0;

            int nv = vertices.Length;
            double minAllX = vertices[0].x, maxAllX = vertices[0].x;
            double minAllY = vertices[0].y, maxAllY = vertices[0].y;
            double minAllZ = vertices[0].z, maxAllZ = vertices[0].z;
            double maxAbs = 0.0;
            bool allFinite = true;
            for (int i = 0; i < nv; ++i) {
                Vector3d p = vertices[i];
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z)) {
                    allFinite = false;
                    break;
                }
                if (p.x < minAllX) minAllX = p.x; if (p.x > maxAllX) maxAllX = p.x;
                if (p.y < minAllY) minAllY = p.y; if (p.y > maxAllY) maxAllY = p.y;
                if (p.z < minAllZ) minAllZ = p.z; if (p.z > maxAllZ) maxAllZ = p.z;
                double ax = Math.Abs(p.x), ay = Math.Abs(p.y), az = Math.Abs(p.z);
                double a = ax > ay ? ax : ay;
                if (az > a) a = az;
                if (a > maxAbs) maxAbs = a;
            }

            edgeList.Sort();

            // Conservative underflow-safe pad covering >= 4 ULPs at any finite double scale (including subnormals).
            double sx = maxAllX - minAllX, sy = maxAllY - minAllY, sz = maxAllZ - minAllZ;
            double minPad = double.Epsilon * 16.0;
            double scaledPad = maxAbs * 1e-11;
            double pad = (maxAbs > 0.0 && scaledPad > minPad) ? scaledPad : minPad;

            if (!allFinite || !MathUtil.IsFinite(pad) || !MathUtil.IsFinite(sx) || !MathUtil.IsFinite(sy) || !MathUtil.IsFinite(sz)) {
                int exactHanging = 0;
                for (int ei = 0; ei < edgeList.Count; ++ei) {
                    if ((ei & 63) == 0 && cancellation.IsCancellationRequested) { cancelled = true; return 0; }
                    long ek = edgeList[ei];
                    int u = (int)(ek >> 32);
                    int v = (int)(ek & 0xFFFFFFFFL);
                    for (int w = 0; w < nv; ++w) {
                        if (w == u || w == v) continue;
                        if (IsPointStrictlyOnOpenSegmentExact(exactVertices[u], exactVertices[v], exactVertices[w]))
                            exactHanging++;
                    }
                }
                return exactHanging;
            }

            // Sweep along the widest bounding-box axis so thin slabs do not degenerate to O(E * V).
            int sweepAxis = (sx >= sy && sx >= sz) ? 0 : (sy >= sz ? 1 : 2);
            int o1 = sweepAxis == 0 ? 1 : 0;
            int o2 = sweepAxis == 2 ? 1 : 2;

            var order = new int[nv];
            var vSweep = new double[nv];
            for (int i = 0; i < nv; ++i) {
                order[i] = i;
                vSweep[i] = vertices[i][sweepAxis];
            }
            Array.Sort(order, (a, b) => {
                int c = vSweep[a].CompareTo(vSweep[b]);
                return c != 0 ? c : a.CompareTo(b);
            });
            var sortedS = new double[nv];
            for (int i = 0; i < nv; ++i)
                sortedS[i] = vSweep[order[i]];

            int hanging = 0;
            for (int ei = 0; ei < edgeList.Count; ++ei) {
                if ((ei & 255) == 0 && cancellation.IsCancellationRequested) { cancelled = true; return 0; }
                long ek = edgeList[ei];
                int u = (int)(ek >> 32);
                int v = (int)(ek & 0xFFFFFFFFL);
                Vector3d pu = vertices[u], pv = vertices[v];
                double puS = pu[sweepAxis], pvS = pv[sweepAxis];
                double minS = (puS < pvS ? puS : pvS) - pad;
                double maxS = (puS > pvS ? puS : pvS) + pad;
                double pu1 = pu[o1], pv1 = pv[o1];
                double min1 = (pu1 < pv1 ? pu1 : pv1) - pad;
                double max1 = (pu1 > pv1 ? pu1 : pv1) + pad;
                double pu2 = pu[o2], pv2 = pv[o2];
                double min2 = (pu2 < pv2 ? pu2 : pv2) - pad;
                double max2 = (pu2 > pv2 ? pu2 : pv2) + pad;

                int lo = LowerBound(sortedS, minS);
                for (int idx = lo; idx < nv && sortedS[idx] <= maxS; ++idx) {
                    int w = order[idx];
                    if (w == u || w == v) continue;
                    Vector3d pw = vertices[w];
                    if (pw[o1] < min1 || pw[o1] > max1 || pw[o2] < min2 || pw[o2] > max2) continue;
                    if (IsPointStrictlyOnOpenSegmentExact(exactVertices[u], exactVertices[v], exactVertices[w]))
                        hanging++;
                }
            }
            return hanging;
        }

        readonly struct IntPairKey : IEquatable<IntPairKey>
        {
            public readonly int A, B;
            public IntPairKey(int a, int b) { A = a; B = b; }
            public bool Equals(IntPairKey o) => A == o.A && B == o.B;
            public override bool Equals(object obj) => obj is IntPairKey o && Equals(o);
            public override int GetHashCode()
            {
                unchecked {
                    uint h = (uint)A * 2654435761u + (uint)B * 2246822519u;
                    h ^= h >> 16;
                    return (int)h;
                }
            }
        }

        readonly struct DoubleTripleKey : IEquatable<DoubleTripleKey>
        {
            public readonly long X, Y, Z;
            public DoubleTripleKey(long x, long y, long z) { X = x; Y = y; Z = z; }
            public bool Equals(DoubleTripleKey o) => X == o.X && Y == o.Y && Z == o.Z;
            public override bool Equals(object obj) => obj is DoubleTripleKey o && Equals(o);
            public override int GetHashCode()
            {
                unchecked {
                    int h = (int)(X ^ (X >> 32));
                    h = h * 31 + (int)(Y ^ (Y >> 32));
                    return h * 31 + (int)(Z ^ (Z >> 32));
                }
            }
        }

        static int LowerBound(double[] arr, double target)
        {
            int lo = 0, hi = arr.Length;
            while (lo < hi) {
                int mid = lo + ((hi - lo) >> 1);
                if (arr[mid] < target) lo = mid + 1;
                else hi = mid;
            }
            return lo;
        }

        internal static void GetProjectionAxes(ExactPlaneKey plane, out int uAxis, out int vAxis, out int sign)
        {
            if (plane.DomAxis == 0) { uAxis = 1; vAxis = 2; }
            else if (plane.DomAxis == 1) { uAxis = 2; vAxis = 0; }
            else { uAxis = 0; vAxis = 1; }
            sign = plane.DomSign;
        }

        internal static int CompareCoordsExact(ExactPoint3 a, ExactPoint3 b, int axis)
        {
            return (a[axis] * b.W).CompareTo(b[axis] * a.W);
        }

        internal static ExactRational SignedArea2DExact(
            IReadOnlyList<ExactPoint3> verts, int[] loop, int uAxis, int vAxis, int domSign)
        {
            int n = loop.Length;
            ExactPoint3 p0 = verts[loop[0]];
            BigInteger x0 = p0[uAxis], y0 = p0[vAxis], w0 = p0.W;

            var terms = new List<ExactRational>(n > 2 ? n - 2 : 0);
            for (int i = 1; i + 1 < n; ++i) {
                ExactPoint3 p1 = verts[loop[i]];
                ExactPoint3 p2 = verts[loop[i + 1]];
                BigInteger det = w0 * (p1[uAxis] * p2[vAxis] - p1[vAxis] * p2[uAxis])
                               - p1.W * (x0 * p2[vAxis] - y0 * p2[uAxis])
                               + p2.W * (x0 * p1[vAxis] - y0 * p1[uAxis]);
                if (!det.IsZero) {
                    if (domSign < 0) det = -det;
                    terms.Add(ExactRational.Create(det, w0 * p1.W * p2.W));
                }
            }
            return ExactRational.Sum(terms);
        }

        internal static bool IsPointOnLoop2DExact(
            ExactPoint3 pt, IReadOnlyList<ExactPoint3> verts, int[] loop, int uAxis, int vAxis)
        {
            int n = loop.Length;
            for (int k = 0; k < n; ++k) {
                ExactPoint3 a = verts[loop[k]];
                ExactPoint3 b = verts[loop[(k + 1) % n]];
                int cmpAu = CompareCoordsExact(pt, a, uAxis);
                int cmpBu = CompareCoordsExact(pt, b, uAxis);
                if ((cmpAu < 0 && cmpBu < 0) || (cmpAu > 0 && cmpBu > 0)) continue;
                int cmpAv = CompareCoordsExact(pt, a, vAxis);
                int cmpBv = CompareCoordsExact(pt, b, vAxis);
                if ((cmpAv < 0 && cmpBv < 0) || (cmpAv > 0 && cmpBv > 0)) continue;
                BigInteger au = a[uAxis], av = a[vAxis];
                BigInteger bu = b[uAxis], bv = b[vAxis];
                BigInteger pu = pt[uAxis], pv = pt[vAxis];
                BigInteger du1 = bu * a.W - au * b.W;
                BigInteger dv1 = bv * a.W - av * b.W;
                BigInteger du2 = pu * a.W - au * pt.W;
                BigInteger dv2 = pv * a.W - av * pt.W;
                if ((du1 * dv2 - dv1 * du2).IsZero)
                    return true;
            }
            return false;
        }

        internal static ExactPoint3 PickHoleTestPointOffLoop(
            int[] hole, int[] outerLoop, IReadOnlyList<ExactPoint3> verts, int uAxis, int vAxis)
        {
            int hn = hole.Length;
            for (int k = 0; k < hn; ++k) {
                ExactPoint3 a = verts[hole[k]];
                ExactPoint3 b = verts[hole[(k + 1) % hn]];
                ExactPoint3 mid = ExactPoint3.Create(
                    a.X * b.W + b.X * a.W,
                    a.Y * b.W + b.Y * a.W,
                    a.Z * b.W + b.Z * a.W,
                    a.W * b.W * 2);
                if (!IsPointOnLoop2DExact(mid, verts, outerLoop, uAxis, vAxis))
                    return mid;
            }
            for (int k = 0; k < hn; ++k) {
                ExactPoint3 p = verts[hole[k]];
                if (!IsPointOnLoop2DExact(p, verts, outerLoop, uAxis, vAxis))
                    return p;
            }
            return verts[hole[0]];
        }

        internal static int Orient2dRawExact(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, int uAxis, int vAxis)
        {
            BigInteger au = a[uAxis], av = a[vAxis], aw = a.W;
            BigInteger bu = b[uAxis], bv = b[vAxis], bw = b.W;
            BigInteger cu = c[uAxis], cv = c[vAxis], cw = c.W;
            BigInteger det = aw * (bu * cv - bv * cu) - bw * (au * cv - av * cu) + cw * (au * bv - av * bu);
            return det.Sign;
        }

        internal static bool PointInLoop2DExact(
            ExactPoint3 pt, IReadOnlyList<ExactPoint3> verts, int[] loop, int uAxis, int vAxis)
        {
            bool inside = false;
            int n = loop.Length;
            for (int i = 0; i < n; ++i) {
                ExactPoint3 a = verts[loop[i]];
                ExactPoint3 b = verts[loop[(i + 1) % n]];
                bool aboveA = CompareCoordsExact(a, pt, vAxis) > 0;
                bool aboveB = CompareCoordsExact(b, pt, vAxis) > 0;
                if (aboveA != aboveB) {
                    ExactPoint3 lo = aboveB ? a : b;
                    ExactPoint3 hi = aboveB ? b : a;
                    if (Orient2dRawExact(lo, hi, pt, uAxis, vAxis) > 0)
                        inside = !inside;
                }
            }
            return inside;
        }

        internal static bool AreCollinearExact(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c)
        {
            // (b - a) x (c - a) == 0, cleared of positive denominators a.W, b.W, c.W.
            BigInteger ux = b.X * a.W - a.X * b.W;
            BigInteger uy = b.Y * a.W - a.Y * b.W;
            BigInteger uz = b.Z * a.W - a.Z * b.W;
            BigInteger vx = c.X * a.W - a.X * c.W;
            BigInteger vy = c.Y * a.W - a.Y * c.W;
            BigInteger vz = c.Z * a.W - a.Z * c.W;
            return (uy * vz - uz * vy).IsZero &&
                   (uz * vx - ux * vz).IsZero &&
                   (ux * vy - uy * vx).IsZero;
        }

        internal static bool IsPointStrictlyOnOpenSegmentExact(ExactPoint3 a, ExactPoint3 b, ExactPoint3 p)
        {
            if (!AreCollinearExact(a, b, p))
                return false;
            // Strictly between a and b: (p - a) . (b - p) > 0.
            BigInteger dax = p.X * a.W - a.X * p.W;
            BigInteger day = p.Y * a.W - a.Y * p.W;
            BigInteger daz = p.Z * a.W - a.Z * p.W;
            BigInteger dbx = b.X * p.W - p.X * b.W;
            BigInteger dby = b.Y * p.W - p.Y * b.W;
            BigInteger dbz = b.Z * p.W - p.Z * b.W;
            return (dax * dbx + day * dby + daz * dbz).Sign > 0;
        }

        // Checks that a 2D-projected face loop has no zero-length edges, no repeated undirected edges,
        // no 0/360-degree U-turns, no proper edge-edge crossings, and non-crossing cyclic order at repeated
        // pinch vertices. Vertex-on-open-edge contact (T-junction) is independently audited by CountExactHangingNodes.
        internal static bool IsLoopWeaklySimpleExact(
            ExactPoint3[] verts, int[] loop, int uAxis, int vAxis, int domSign)
        {
            int n = loop.Length;
            if (n < 3) return false;

            var seenUndirEdges = new HashSet<IntPairKey>();
            var seenVerts = new HashSet<int>();
            bool hasRepeat = false;

            for (int k = 0; k < n; ++k) {
                int u = loop[k];
                int v = loop[(k + 1) % n];
                if (u == v) return false;
                int lo = u < v ? u : v;
                int hi = u < v ? v : u;
                if (!seenUndirEdges.Add(new IntPairKey(lo, hi)))
                    return false;
                if (!seenVerts.Add(u))
                    hasRepeat = true;

                // Reject zero-length projections and 0/360-degree U-turns at every loop vertex.
                ExactPoint3 pPrev = verts[loop[(k - 1 + n) % n]];
                ExactPoint3 pv = verts[u];
                ExactPoint3 pNext = verts[v];
                BigInteger rU = pPrev[uAxis] * pv.W - pv[uAxis] * pPrev.W;
                BigInteger rV = pPrev[vAxis] * pv.W - pv[vAxis] * pPrev.W;
                BigInteger qU = pNext[uAxis] * pv.W - pv[uAxis] * pNext.W;
                BigInteger qV = pNext[vAxis] * pv.W - pv[vAxis] * pNext.W;
                if ((rU.IsZero && rV.IsZero) || (qU.IsZero && qV.IsZero))
                    return false;
                BigInteger rqCross = rU * qV - rV * qU;
                if (rqCross.IsZero && (rU * qU + rV * qV).Sign > 0)
                    return false;
            }

            if (n >= 4 && HasProperEdgeCrossing2DExact(verts, loop, uAxis, vAxis))
                return false;

            if (!hasRepeat)
                return true;

            // Collect visit indices per vertex in deterministic loop order.
            var visitsByVert = new Dictionary<int, List<int>>();
            var repeatedVerts = new List<int>();
            for (int k = 0; k < n; ++k) {
                int v = loop[k];
                if (!visitsByVert.TryGetValue(v, out List<int> list)) {
                    list = new List<int>(2);
                    visitsByVert[v] = list;
                }
                list.Add(k);
                if (list.Count == 2)
                    repeatedVerts.Add(v);
            }

            // At every repeated vertex v, the solid interior lies to the LEFT of every directed edge (prev -> v -> next),
            // i.e., in the closed clockwise angular sector I_i = [r_i, q_i]_CW from r_i = prev - v to q_i = next - v.
            // Two proper closed CW arcs I_i, I_j on S^1 intersect iff r_j in I_i or r_i in I_j (walk CCW from any
            // common point x until first hitting r_i or r_j); since both ordered pairs (i, j) are tested, checking
            // only r[j] against I_i is both necessary and sufficient.
            for (int ri = 0; ri < repeatedVerts.Count; ++ri) {
                int vid = repeatedVerts[ri];
                List<int> visits = visitsByVert[vid];
                int deg = visits.Count;
                ExactPoint3 pv = verts[vid];

                var rU = new BigInteger[deg];
                var rV = new BigInteger[deg];
                var qU = new BigInteger[deg];
                var qV = new BigInteger[deg];

                for (int i = 0; i < deg; ++i) {
                    int k = visits[i];
                    ExactPoint3 pPrev = verts[loop[(k - 1 + n) % n]];
                    ExactPoint3 pNext = verts[loop[(k + 1) % n]];
                    rU[i] = pPrev[uAxis] * pv.W - pv[uAxis] * pPrev.W;
                    rV[i] = pPrev[vAxis] * pv.W - pv[vAxis] * pPrev.W;
                    qU[i] = pNext[uAxis] * pv.W - pv[uAxis] * pNext.W;
                    qV[i] = pNext[vAxis] * pv.W - pv[vAxis] * pNext.W;
                }

                for (int i = 0; i < deg; ++i) {
                    for (int j = 0; j < deg; ++j) {
                        if (i == j) continue;
                        if (IsRayInOrOnClockwiseSectorExact(rU[i], rV[i], qU[i], qV[i], rU[j], rV[j], domSign))
                            return false;
                    }
                }
            }
            return true;
        }

        static bool EdgesProperlyCross2DExact(
            ExactPoint3 pa, ExactPoint3 pb, ExactPoint3 pc, ExactPoint3 pd, int uAxis, int vAxis)
        {
            int o1 = Orient2dRawExact(pa, pb, pc, uAxis, vAxis);
            if (o1 == 0) return false;
            int o2 = Orient2dRawExact(pa, pb, pd, uAxis, vAxis);
            if (o1 * o2 >= 0) return false;
            int o3 = Orient2dRawExact(pc, pd, pa, uAxis, vAxis);
            if (o3 == 0) return false;
            int o4 = Orient2dRawExact(pc, pd, pb, uAxis, vAxis);
            return o3 * o4 < 0;
        }

        static bool LoopsProperlyCross2DExact(
            ExactPoint3[] verts, int[] loopA, int[] loopB, int uAxis, int vAxis)
        {
            int na = loopA.Length;
            int nb = loopB.Length;
            for (int i = 0; i < na; ++i) {
                int a = loopA[i];
                int b = loopA[(i + 1) % na];
                ExactPoint3 pa = verts[a];
                ExactPoint3 pb = verts[b];
                for (int j = 0; j < nb; ++j) {
                    int c = loopB[j];
                    int d = loopB[(j + 1) % nb];
                    if (a == c || a == d || b == c || b == d) continue;
                    if (EdgesProperlyCross2DExact(pa, pb, verts[c], verts[d], uAxis, vAxis))
                        return true;
                }
            }
            return false;
        }

        static bool HasProperEdgeCrossing2DExact(
            ExactPoint3[] verts, int[] loop, int uAxis, int vAxis)
        {
            int n = loop.Length;
            if (n <= 64) {
                for (int i = 0; i < n; ++i) {
                    int a = loop[i];
                    int b = loop[(i + 1) % n];
                    ExactPoint3 pa = verts[a];
                    ExactPoint3 pb = verts[b];
                    for (int j = i + 2; j < n; ++j) {
                        if (i == 0 && j == n - 1) continue;
                        int c = loop[j];
                        int d = loop[(j + 1) % n];
                        if (a == c || a == d || b == c || b == d) continue;
                        if (EdgesProperlyCross2DExact(pa, pb, verts[c], verts[d], uAxis, vAxis))
                            return true;
                    }
                }
                return false;
            }

            // Sweep-line prune along exact uAxis for large loops so non-overlapping edges skip orientation tests.
            var minU = new ExactPoint3[n];
            var maxU = new ExactPoint3[n];
            var order = new int[n];
            for (int i = 0; i < n; ++i) {
                order[i] = i;
                ExactPoint3 pa = verts[loop[i]];
                ExactPoint3 pb = verts[loop[(i + 1) % n]];
                if (CompareCoordsExact(pa, pb, uAxis) <= 0) {
                    minU[i] = pa;
                    maxU[i] = pb;
                } else {
                    minU[i] = pb;
                    maxU[i] = pa;
                }
            }
            // Deterministic in-place heapsort by exact minU (tie-break by edge index).
            for (int start = (n - 2) >> 1; start >= 0; --start)
                SiftDownEdge(order, minU, uAxis, start, n);
            for (int end = n - 1; end > 0; --end) {
                int tmp = order[0];
                order[0] = order[end];
                order[end] = tmp;
                SiftDownEdge(order, minU, uAxis, 0, end);
            }

            for (int oi = 0; oi < n; ++oi) {
                int i = order[oi];
                int a = loop[i];
                int b = loop[(i + 1) % n];
                ExactPoint3 pa = verts[a];
                ExactPoint3 pb = verts[b];
                ExactPoint3 iMaxU = maxU[i];
                for (int oj = oi + 1; oj < n; ++oj) {
                    int j = order[oj];
                    if (CompareCoordsExact(minU[j], iMaxU, uAxis) >= 0)
                        break;
                    int c = loop[j];
                    int d = loop[(j + 1) % n];
                    if (a == c || a == d || b == c || b == d) continue;
                    if (EdgesProperlyCross2DExact(pa, pb, verts[c], verts[d], uAxis, vAxis))
                        return true;
                }
            }
            return false;
        }

        static int CompareEdgeOrder(int i1, int i2, ExactPoint3[] minU, int uAxis)
        {
            int cmp = CompareCoordsExact(minU[i1], minU[i2], uAxis);
            return cmp != 0 ? cmp : i1.CompareTo(i2);
        }

        static void SiftDownEdge(int[] order, ExactPoint3[] minU, int uAxis, int root, int count)
        {
            while (true) {
                int left = (root << 1) + 1;
                if (left >= count) return;
                int largest = left;
                int right = left + 1;
                if (right < count && CompareEdgeOrder(order[right], order[left], minU, uAxis) > 0)
                    largest = right;
                if (CompareEdgeOrder(order[largest], order[root], minU, uAxis) <= 0)
                    return;
                int tmp = order[root];
                order[root] = order[largest];
                order[largest] = tmp;
                root = largest;
            }
        }

        static bool IsRayInOrOnClockwiseSectorExact(
            BigInteger rU, BigInteger rV,
            BigInteger qU, BigInteger qV,
            BigInteger tU, BigInteger tV,
            int domSign)
        {
            // Signed 2D cross with domSign: positive = second ray is CCW of first; negative = CW of first.
            int cRQ = ((rU * qV - rV * qU) * domSign).Sign;
            int cRT = ((rU * tV - rV * tU) * domSign).Sign;
            int cTQ = ((tU * qV - tV * qU) * domSign).Sign;

            // Overlapping ray with either boundary r or q is disallowed.
            if ((cRT == 0 && (rU * tU + rV * tV).Sign > 0) ||
                (cTQ == 0 && (qU * tU + qV * tV).Sign > 0))
                return true;

            if (cRQ < 0) {
                // Strictly convex CW sector (0 < angle < pi): t is strictly inside iff CW of r and r->t->q turns CW.
                return cRT < 0 && cTQ < 0;
            }
            if (cRQ == 0) {
                // Straight 180-degree boundary (Dot(r, q) < 0 verified by caller): solid is strictly CW of r.
                return cRT < 0;
            }
            // Reflex CW sector (pi < angle < 2*pi): complement is strictly convex CCW sector (r -> q).
            // t is strictly outside the reflex solid sector iff it lies strictly inside the CCW exterior wedge.
            return !(cRT > 0 && cTQ > 0);
        }
    }
}
