// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;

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
                throw new DivideByZeroException("ExactRational: denominator is zero");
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
            double dx = shift > 0 ? (double)(NX >> shift) : (double)NX;
            double dy = shift > 0 ? (double)(NY >> shift) : (double)NY;
            double dz = shift > 0 ? (double)(NZ >> shift) : (double)NZ;
            double m = Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz)));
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

        /// <summary>True iff the cell has a single shell, no face holes, and every vertex lies on or behind every face plane in exact arithmetic.</summary>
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

        /// <summary>End-to-end wall time in milliseconds (populated by <see cref="PolyhedralCutCellMesher"/>).</summary>
        public double WallMs { get; internal set; }

        /// <summary>True iff conformity is 100%, every cell is closed with exact positive volume, zero dangling edges, zero hanging nodes, and zero exact non-planar faces.</summary>
        public bool IsFullyConformal =>
            InterfaceConformityFraction == 1.0 &&
            UnmatchedInternalFaceCount == 0 &&
            DanglingEdgeCount == 0 &&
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
            throw new ArgumentException($"Cell {cellId} is not incident to face {faceId}");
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
            throw new ArgumentException($"Cell {cellId} is not incident to face {faceId}");
        }

        /// <summary>Returns the hole loops of <paramref name="faceId"/> oriented CW outward from <paramref name="cellId"/>.</summary>
        public int[][] GetOrientedHoleLoops(int faceId, int cellId)
        {
            PolyhedralFace f = faces[faceId];
            bool rev;
            if (f.OwnerCell == cellId) rev = false;
            else if (f.NeighborCell == cellId) rev = true;
            else throw new ArgumentException($"Cell {cellId} is not incident to face {faceId}");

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
            var m = new PolyhedralMeshMetrics {
                CellCount = cells.Length,
                FaceCount = faces.Length,
                VertexCount = vertices.Length,
                MinCellVolume = cells.Length > 0 ? double.PositiveInfinity : 0.0,
                MaxCellVolume = 0.0,
                AllMaterialsWithinExactInterval = true
            };

            // 1. Face counts, exact planarity, double planarity, collinear vertices, and twin half-face audit.
            var cellHasFace = new HashSet<long>();
            for (int ci = 0; ci < cells.Length; ++ci) {
                PolyhedralCell c = cells[ci];
                for (int k = 0; k < c.FaceIds.Length; ++k) {
                    long key = (((long)ci) << 32) | (uint)c.FaceIds[k];
                    cellHasFace.Add(key);
                }
            }

            double maxPlanarErr = 0.0;
            int exactNonPlanar = 0;
            int collinearCount = 0;
            var uniqueEdges = new HashSet<long>();

            for (int fi = 0; fi < faces.Length; ++fi) {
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
                                   cellHasFace.Contains((((long)f.OwnerCell) << 32) | (uint)fi);
                    bool neighOk = f.NeighborCell >= 0 && f.NeighborCell < cells.Length &&
                                   f.NeighborCell > f.OwnerCell &&
                                   cellHasFace.Contains((((long)f.NeighborCell) << 32) | (uint)fi);
                    bool twinOk = ownerOk && neighOk && f.OuterLoop.Length >= 3;
                    for (int h = 0; h < f.HoleLoops.Length && twinOk; ++h) {
                        if (f.HoleLoops[h].Length < 3) twinOk = false;
                    }
                    if (twinOk) {
                        PolyhedralCell ownerCell = cells[f.OwnerCell];
                        PolyhedralCell neighCell = cells[f.NeighborCell];
                        int oi = Array.BinarySearch(ownerCell.FaceIds, fi);
                        int ni = Array.BinarySearch(neighCell.FaceIds, fi);
                        twinOk = oi >= 0 && ni >= 0 && !ownerCell.FaceReversed[oi] && neighCell.FaceReversed[ni];
                    }
                    if (twinOk) m.MatchedInternalFaceCount++;
                    else m.UnmatchedInternalFaceCount++;
                }

                // Exact planarity + double planarity + collinear vertex count + unique edges.
                bool facePlanarExact = f.OuterLoop.Length >= 3;
                Vector3d p0 = vertices[f.OuterLoop[0]];
                Vector3d nrm = f.PlaneNormal;
                int loopTotal = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopTotal; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    int n = loop.Length;
                    if (n < 3) facePlanarExact = false;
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
                        uniqueEdges.Add((((long)lo) << 32) | (uint)hi);
                    }
                }
                if (!facePlanarExact) exactNonPlanar++;
            }

            m.MaxFacePlanarityError = maxPlanarErr;
            m.ExactNonPlanarFaceCount = exactNonPlanar;
            m.CollinearFaceVertexCount = collinearCount;
            m.InterfaceConformityFraction = m.InternalFaceCount == 0
                ? 1.0
                : (double)m.MatchedInternalFaceCount / m.InternalFaceCount;

            // 2. Per-cell independent closure audit, exact volume sums, convexity, star-shapedness.
            var cellVolumes = new List<double>(cells.Length);
            var matVol6 = new Dictionary<int, ExactRational>();
            ExactRational totalVol6 = ExactRational.Zero;
            int totalDangling = 0;

            for (int ci = 0; ci < cells.Length; ++ci) {
                PolyhedralCell c = cells[ci];
                if (c.IsPureHex) m.PureHexCellCount++;
                else m.CutCellCount++;
                if (c.IsConvex) m.ConvexCellCount++;
                if (c.IsStarShaped) m.StarShapedCellCount++;

                if (c.ExactVolumeSign > 0) m.PositiveVolumeCellCount++;
                else m.ZeroOrNegativeVolumeCellCount++;

                // Independent edge-matching closure audit for this cell.
                var dirEdges = new Dictionary<long, int>();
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
                            long fwd = (((long)u) << 32) | (uint)v;
                            long bwd = (((long)v) << 32) | (uint)u;
                            if (dirEdges.TryGetValue(bwd, out int cnt) && cnt > 0) {
                                if (cnt == 1) dirEdges.Remove(bwd);
                                else dirEdges[bwd] = cnt - 1;
                            } else {
                                dirEdges.TryGetValue(fwd, out int fc);
                                dirEdges[fwd] = fc + 1;
                            }
                        }
                    }
                }
                int cellDangling = 0;
                foreach (var kv in dirEdges)
                    cellDangling += kv.Value;
                totalDangling += cellDangling;
                if (cellDangling == 0 && c.FaceIds.Length >= 4)
                    m.ClosedCellCount++;

                double vol = c.Volume;
                cellVolumes.Add(vol);
                if (vol < m.MinCellVolume) m.MinCellVolume = vol;
                if (vol > m.MaxCellVolume) m.MaxCellVolume = vol;

                totalVol6 = totalVol6 + c.ExactVol6;
                if (matVol6.TryGetValue(c.MaterialId, out ExactRational prev))
                    matVol6[c.MaterialId] = prev + c.ExactVol6;
                else
                    matVol6[c.MaterialId] = c.ExactVol6;

                m.CellsPerMaterial.TryGetValue(c.MaterialId, out int matCnt);
                m.CellsPerMaterial[c.MaterialId] = matCnt + 1;
            }

            m.DanglingEdgeCount = totalDangling;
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
            m.HangingNodeCount = CountExactHangingNodes(uniqueEdges);

            // 4. Per-material exact volume comparison against ExactMeshPartition.ExactMaterialVolumes.
            var matIds = new List<int>(matVol6.Keys);
            matIds.Sort();
            foreach (int matId in matIds) {
                ExactRational rv = matVol6[matId];
                m.MaterialVolumes[matId] = rv.Sign == 0
                    ? 0.0
                    : ExactPoint3.ToDouble(rv.Num, rv.Den * 6, 3 * ScaleExponent);
            }

            if (referenceMaterialVolumes != null) {
                var allMats = new HashSet<int>(matIds);
                foreach (int rm in referenceMaterialVolumes.Keys) allMats.Add(rm);
                var sortedMats = new List<int>(allMats);
                sortedMats.Sort();

                double totalErr = 0.0;
                double maxRelErr = 0.0;
                bool allInIv = true;
                foreach (int matId in sortedMats) {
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

        int CountExactHangingNodes(HashSet<long> uniqueEdges)
        {
            if (vertices.Length == 0 || uniqueEdges.Count == 0)
                return 0;

            int nv = vertices.Length;
            double minAllX = vertices[0].x, maxAllX = vertices[0].x;
            double minAllY = vertices[0].y, maxAllY = vertices[0].y;
            double minAllZ = vertices[0].z, maxAllZ = vertices[0].z;
            double maxAbs = 0.0;
            for (int i = 0; i < nv; ++i) {
                Vector3d p = vertices[i];
                if (p.x < minAllX) minAllX = p.x; if (p.x > maxAllX) maxAllX = p.x;
                if (p.y < minAllY) minAllY = p.y; if (p.y > maxAllY) maxAllY = p.y;
                if (p.z < minAllZ) minAllZ = p.z; if (p.z > maxAllZ) maxAllZ = p.z;
                double a = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
                if (a > maxAbs) maxAbs = a;
            }

            // Sweep along the widest bounding-box axis so thin slabs do not degenerate to O(E * V).
            double sx = maxAllX - minAllX, sy = maxAllY - minAllY, sz = maxAllZ - minAllZ;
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

            // Conservative underflow-safe pad covering >= 4 ULPs at any finite double scale (including subnormals).
            double pad = maxAbs > 0.0 ? Math.Max(maxAbs * 1e-11, double.Epsilon * 16.0) : double.Epsilon * 16.0;

            var edgeList = new List<long>(uniqueEdges);
            edgeList.Sort();

            int hanging = 0;
            for (int ei = 0; ei < edgeList.Count; ++ei) {
                long ek = edgeList[ei];
                int u = (int)(ek >> 32);
                int v = (int)(ek & 0xFFFFFFFFL);
                Vector3d pu = vertices[u], pv = vertices[v];
                double minS = Math.Min(pu[sweepAxis], pv[sweepAxis]) - pad;
                double maxS = Math.Max(pu[sweepAxis], pv[sweepAxis]) + pad;
                double min1 = Math.Min(pu[o1], pv[o1]) - pad;
                double max1 = Math.Max(pu[o1], pv[o1]) + pad;
                double min2 = Math.Min(pu[o2], pv[o2]) - pad;
                double max2 = Math.Max(pu[o2], pv[o2]) + pad;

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
    }
}
