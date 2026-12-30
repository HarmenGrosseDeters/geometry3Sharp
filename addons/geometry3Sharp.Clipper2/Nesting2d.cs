// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using g3;

namespace g3.Clipper2
{
    /// <summary>Outcome status of <see cref="Nesting2d.Pack(IReadOnlyList{Nesting2dPart}, Nesting2dOptions)"/>.</summary>
    public enum Nesting2dStatus
    {
        /// <summary>Packing has not been executed.</summary>
        NotComputed = 0,
        /// <summary>All input parts were placed with zero overlap and strictly within sheet margins.</summary>
        Success = 1,
        /// <summary>At least one part could not be placed (see <see cref="Nesting2dResult.UnplacedPartIndices"/> and <see cref="Nesting2dResult.Error"/>).</summary>
        PartialPlacement = 2,
        /// <summary>Input sheet dimensions, margins, spacing, rotation step, polygons, or budget are invalid.</summary>
        InvalidInput = 3,
        /// <summary>Execution was cancelled via <see cref="Nesting2dOptions.Cancel"/>.</summary>
        Cancelled = 4
    }

    /// <summary>Single 2D part (outer boundary plus optional holes) supplied to <see cref="Nesting2d"/>.</summary>
    public sealed class Nesting2dPart
    {
        /// <summary>Part geometry (outer boundary and optional holes).</summary>
        public GeneralPolygon2d Polygon { get; }

        /// <summary>Optional human-readable identifier.</summary>
        public string? Name { get; set; }

        /// <summary>When true (default), the packer may rotate this part by multiples of <see cref="Nesting2dOptions.RotationStepDegrees"/>.</summary>
        public bool AllowRotation { get; set; } = true;

        /// <summary>Create a nestable part wrapping <paramref name="polygon"/>.</summary>
        public Nesting2dPart(GeneralPolygon2d polygon, string? name = null, bool allowRotation = true)
        {
            Polygon = polygon ?? throw new ArgumentNullException(nameof(polygon));
            Name = name;
            AllowRotation = allowRotation;
        }
    }

    /// <summary>Configuration options controlling rectangular sheet packing in <see cref="Nesting2d"/>.</summary>
    public sealed class Nesting2dOptions
    {
        /// <summary>Sheet width along the X axis (must be finite and &gt; <c>2 * Margin</c>).</summary>
        public double SheetWidth { get; set; } = 100.0;

        /// <summary>Sheet height along the Y axis (must be finite and &gt; <c>2 * Margin</c>).</summary>
        public double SheetHeight { get; set; } = 100.0;

        /// <summary>Outer margin inset from every edge of the sheet (must be finite and &gt;= 0).</summary>
        public double Margin { get; set; } = 0.0;

        /// <summary>Minimum clearance required between any two distinct placed parts on the same sheet (must be finite and &gt;= 0).</summary>
        public double PartSpacing { get; set; } = 0.0;

        /// <summary>
        /// Discrete rotation step in degrees (<c>0</c> = no rotation; default <c>90.0</c> gives <c>0°, 90°, 180°, 270°</c>).
        /// Non-zero steps must lie in <c>[0.1, 360.0]</c>.
        /// </summary>
        public double RotationStepDegrees { get; set; } = 90.0;

        /// <summary>Maximum number of sheets allowed (must be &gt;= 1; default <c>100</c>).</summary>
        public int MaxSheets { get; set; } = 100;

        /// <summary>Integer grid precision bits passed to <see cref="ClipperFrame.ForBounds"/> (range 8 to 50; default 40).</summary>
        public int PrecisionBits { get; set; } = ClipperFrame.DefaultPrecisionBits;

        /// <summary>Join treatment used when expanding parts by <c>PartSpacing / 2</c> for clearance checks (default <see cref="JoinType.Miter"/>; <see cref="JoinType.Bevel"/> is refused because it cuts corners below <see cref="PartSpacing"/>; <see cref="JoinType.Round"/> adds arc-chord padding).</summary>
        public JoinType OffsetJoinType { get; set; } = JoinType.Miter;

        /// <summary>Maximum Clipper-tested candidate positions evaluated per (part, sheet, orientation) pair (must be &gt;= 1; default <c>256</c>). Free box-corner placements do not count against this limit.</summary>
        public int MaxCandidatesPerOrientation { get; set; } = 256;

        /// <summary>
        /// Global deterministic limit on Clipper-tested placement attempts across the entire pack call (must be &gt;= 1; default <c>100000</c>).
        /// Free box-corner placements (Stage A) do not count against this limit, so it does not bound total runtime; they use incrementally maintained per-sheet corner lists and a box grid, and check <see cref="Cancel"/> throughout.
        /// </summary>
        public int MaxPlacementAttempts { get; set; } = 100000;

        /// <summary>Optional cooperative cancellation source.</summary>
        public ProgressCancel? Cancel { get; set; }
    }

    /// <summary>Placement transform and transformed geometry for a single nested part.</summary>
    public sealed class NestingPlacement
    {
        /// <summary>Zero-based index into the caller's input parts list.</summary>
        public int PartIndex { get; }

        /// <summary>Zero-based index of the sheet receiving this part.</summary>
        public int SheetIndex { get; }

        /// <summary>Counter-clockwise rotation applied around the input origin before translation, in degrees.</summary>
        public double RotationDegrees { get; }

        /// <summary>Translation vector such that <c>p_placed = Rotate(p_original, RotationDegrees) + Translation</c>.</summary>
        public Vector2d Translation { get; }

        /// <summary>Transformed part geometry (counter-clockwise outer ring, clockwise hole rings).</summary>
        public GeneralPolygon2d PlacedPolygon { get; }

        /// <summary>Axis-aligned bounding box of <see cref="PlacedPolygon"/>.</summary>
        public AxisAlignedBox2d Bounds { get; }

        internal NestingPlacement(
            int partIndex,
            int sheetIndex,
            double rotationDegrees,
            Vector2d translation,
            GeneralPolygon2d placedPolygon,
            AxisAlignedBox2d bounds)
        {
            PartIndex = partIndex;
            SheetIndex = sheetIndex;
            RotationDegrees = rotationDegrees;
            Translation = translation;
            PlacedPolygon = placedPolygon;
            Bounds = bounds;
        }
    }

    /// <summary>Single packed rectangular sheet produced by <see cref="Nesting2d"/>.</summary>
    public sealed class NestingSheet
    {
        /// <summary>Zero-based sheet index.</summary>
        public int SheetIndex { get; }

        /// <summary>Parts placed on this sheet in placement order.</summary>
        public List<NestingPlacement> Placements { get; }

        /// <summary>
        /// Sum of net polygon areas of all parts placed on this sheet.
        /// May overflow to <see cref="double.PositiveInfinity"/> when coordinates exceed ~1e154.
        /// </summary>
        public double UsedArea { get; }

        /// <summary>Fraction <c>UsedArea / (SheetWidth * SheetHeight)</c> in <c>[0, 1]</c>.</summary>
        public double FillFraction { get; }

        internal NestingSheet(int sheetIndex, List<NestingPlacement> placements, double usedArea, double fillFraction)
        {
            SheetIndex = sheetIndex;
            Placements = placements;
            UsedArea = usedArea;
            FillFraction = fillFraction;
        }
    }

    /// <summary>Result of a <see cref="Nesting2d"/> bin-packing run.</summary>
    public sealed class Nesting2dResult
    {
        /// <summary>Overall outcome status.</summary>
        public Nesting2dStatus Status { get; internal set; } = Nesting2dStatus.NotComputed;

        /// <summary>Human-readable diagnostic message on partial/failure outcomes, or empty string on success.</summary>
        public string Error { get; internal set; } = "";

        /// <summary>Opened sheets containing placed parts.</summary>
        public List<NestingSheet> Sheets { get; internal set; } = new List<NestingSheet>();

        /// <summary>Flat list of all placements across all sheets, ordered by placement sequence.</summary>
        public List<NestingPlacement> Placements { get; internal set; } = new List<NestingPlacement>();

        /// <summary>Original part indices that could not be placed on any allowed sheet, sorted ascending.</summary>
        public List<int> UnplacedPartIndices { get; internal set; } = new List<int>();

        /// <summary>Deterministic count of candidate placements tested during packing.</summary>
        public int PlacementAttempts { get; internal set; }

        /// <summary>True when <see cref="Status"/> is <see cref="Nesting2dStatus.Success"/>.</summary>
        public bool Ok => Status == Nesting2dStatus.Success;
    }

    /// <summary>
    /// Deterministic 2D irregular polygon bin-packer onto rectangular sheets / build plates using
    /// <see cref="Clipper2Polygons"/> for clearance offsetting and exact overlap verification.
    /// <para>
    /// Parts are centered at their local bounding-box minimum, cleaned via <see cref="Clipper2Polygons.Union"/>
    /// (parts that vanish or split into multiple disjoint regions are rejected with <see cref="Nesting2dStatus.InvalidInput"/>),
    /// snapped onto the sheet's shared <see cref="ClipperFrame"/> grid, sorted deterministically by descending net polygon area
    /// (tie-broken by bounding-box area, then original index), and placed via bottom-left-fill over discrete rotations
    /// using bounding-box corners and concave/hole vertex-alignment candidates (a discrete subset of Minkowski NFP vertices).
    /// </para>
    /// <para>
    /// Guarantees: zero pairwise overlap between returned grid-snapped <see cref="NestingPlacement.PlacedPolygon"/> geometries
    /// (including <see cref="Nesting2dOptions.PartSpacing"/> clearance; sub-grid positive spacing with
    /// <c>PartSpacing / 2 &lt; gridStep</c> is conservatively rounded up to one grid unit per part), every placed outer and hole vertex
    /// inside <c>[Margin, SheetWidth - Margin] × [Margin, SheetHeight - Margin]</c>, and bit-identical scaled output
    /// under power-of-two scaling. <see cref="Nesting2d"/>'s own rotation trigonometry (<c>CosSinDegrees</c>) uses pure
    /// IEEE-754 arithmetic (no direct platform libm calls), while vendored <c>ClipperOffset</c> (used when
    /// <c>PartSpacing &gt; 0</c>) uses <see cref="Math"/> transcendentals/<c>Pow</c>.
    /// </para>
    /// </summary>
    public sealed class Nesting2d
    {
        private const int MaxKeyVerticesPerPoly = 24;
        private const int MaxRotationAngles = 3600;
        private const int MaxCachedCornerKeys = 32;
        private const int MaxGridCells = 4096;
        private const int MaxGridDim = 256;
        private const int MaxCellsPerItem = 64;

        private readonly struct CornerOffsetKey : IEquatable<CornerOffsetKey>
        {
            public readonly long OffMinXBits;
            public readonly long OffMinYBits;

            public CornerOffsetKey(double offMinX, double offMinY)
            {
                OffMinXBits = BitConverter.DoubleToInt64Bits(offMinX);
                OffMinYBits = BitConverter.DoubleToInt64Bits(offMinY);
            }

            public bool Equals(CornerOffsetKey other) => OffMinXBits == other.OffMinXBits && OffMinYBits == other.OffMinYBits;
            public override bool Equals(object? obj) => obj is CornerOffsetKey other && Equals(other);
            public override int GetHashCode()
            {
                unchecked {
                    int h = OffMinXBits.GetHashCode();
                    return (h * 397) ^ OffMinYBits.GetHashCode();
                }
            }
        }

        private sealed class BoxGrid2d
        {
            private readonly double originX;
            private readonly double originY;
            private readonly double invCellX;
            private readonly double invCellY;
            private readonly int nx;
            private readonly int ny;
            private readonly int[] heads;
            private readonly List<int> next = new List<int>();
            private readonly List<int> itemIds = new List<int>();
            private readonly List<int> overflow = new List<int>();
            private int[] queryStamps = Array.Empty<int>();
            private int currentStamp;

            public BoxGrid2d(double minX, double minY, double maxX, double maxY)
            {
                originX = minX;
                originY = minY;
                double spanX = maxX - minX;
                double spanY = maxY - minY;
                if (!(spanX > 0.0) || !(spanY > 0.0)) {
                    nx = 1;
                    ny = 1;
                } else {
                    double ratio = spanX / spanY;
                    int tx = (int)Math.Round(Math.Sqrt(MaxGridCells * ratio));
                    int ty = (int)Math.Round(Math.Sqrt(MaxGridCells / ratio));
                    nx = Math.Max(1, Math.Min(MaxGridDim, tx));
                    ny = Math.Max(1, Math.Min(MaxGridDim, ty));
                    while ((long)nx * ny > MaxGridCells) {
                        if (nx >= ny && nx > 1) nx--;
                        else if (ny > 1) ny--;
                        else break;
                    }
                }
                invCellX = spanX > 0.0 ? nx / spanX : 0.0;
                invCellY = spanY > 0.0 ? ny / spanY : 0.0;
                heads = new int[nx * ny];
                for (int i = 0; i < heads.Length; ++i)
                    heads[i] = -1;
            }

            // Monotonically non-decreasing mapping into [0, maxIdx], ensuring overlapping boxes always share at least one cell.
            private static int ToCell(double v, double origin, double invCell, int maxIdx)
            {
                if (invCell == 0.0)
                    return 0;
                double f = Math.Floor((v - origin) * invCell);
                if (f <= 0.0) return 0;
                if (f >= maxIdx) return maxIdx;
                return (int)f;
            }

            public void Add(int itemIdx, AxisAlignedBox2d box)
            {
                int ix0 = ToCell(box.Min.x, originX, invCellX, nx - 1);
                int ix1 = ToCell(box.Max.x, originX, invCellX, nx - 1);
                int iy0 = ToCell(box.Min.y, originY, invCellY, ny - 1);
                int iy1 = ToCell(box.Max.y, originY, invCellY, ny - 1);

                long span = (long)(ix1 - ix0 + 1) * (iy1 - iy0 + 1);
                if (span > MaxCellsPerItem) {
                    overflow.Add(itemIdx);
                    return;
                }

                for (int iy = iy0; iy <= iy1; ++iy) {
                    int row = iy * nx;
                    for (int ix = ix0; ix <= ix1; ++ix) {
                        int cell = row + ix;
                        int node = itemIds.Count;
                        itemIds.Add(itemIdx);
                        next.Add(heads[cell]);
                        heads[cell] = node;
                    }
                }
            }

            public bool IsBlocked(AxisAlignedBox2d query, List<PlacedItem> items)
            {
                for (int i = 0; i < overflow.Count; ++i) {
                    if (BoxesStrictlyOverlap(query, items[overflow[i]].ClearanceBoundsS))
                        return true;
                }
                int ix0 = ToCell(query.Min.x, originX, invCellX, nx - 1);
                int ix1 = ToCell(query.Max.x, originX, invCellX, nx - 1);
                int iy0 = ToCell(query.Min.y, originY, invCellY, ny - 1);
                int iy1 = ToCell(query.Max.y, originY, invCellY, ny - 1);
                for (int iy = iy0; iy <= iy1; ++iy) {
                    int row = iy * nx;
                    for (int ix = ix0; ix <= ix1; ++ix) {
                        for (int node = heads[row + ix]; node != -1; node = next[node]) {
                            if (BoxesStrictlyOverlap(query, items[itemIds[node]].ClearanceBoundsS))
                                return true;
                        }
                    }
                }
                return false;
            }

            public bool IsPointCovered(double px, double py, List<PlacedItem> items)
            {
                for (int i = 0; i < overflow.Count; ++i) {
                    if (PointCoversCorner(items[overflow[i]].ClearanceBoundsS, px, py))
                        return true;
                }
                int ix = ToCell(px, originX, invCellX, nx - 1);
                int iy = ToCell(py, originY, invCellY, ny - 1);
                for (int node = heads[iy * nx + ix]; node != -1; node = next[node]) {
                    if (PointCoversCorner(items[itemIds[node]].ClearanceBoundsS, px, py))
                        return true;
                }
                return false;
            }

            public bool QueryOverlaps(
                AxisAlignedBox2d query,
                List<PlacedItem> items,
                bool candIsBox,
                List<int> hitIndices,
                out bool boxOverlapBlocked)
            {
                hitIndices.Clear();
                boxOverlapBlocked = false;

                if (queryStamps.Length < items.Count) {
                    int newLen = Math.Max(items.Count, queryStamps.Length == 0 ? 64 : queryStamps.Length * 2);
                    queryStamps = new int[newLen];
                }
                int stamp = ++currentStamp;
                if (stamp == 0) {
                    Array.Clear(queryStamps, 0, queryStamps.Length);
                    stamp = ++currentStamp;
                }

                for (int i = 0; i < overflow.Count; ++i) {
                    int idx = overflow[i];
                    if (queryStamps[idx] == stamp)
                        continue;
                    queryStamps[idx] = stamp;
                    PlacedItem other = items[idx];
                    if (BoxesStrictlyOverlap(query, other.ClearanceBoundsS)) {
                        if (candIsBox && other.ClearanceIsBox) {
                            boxOverlapBlocked = true;
                            return false;
                        }
                        hitIndices.Add(idx);
                    }
                }

                int ix0 = ToCell(query.Min.x, originX, invCellX, nx - 1);
                int ix1 = ToCell(query.Max.x, originX, invCellX, nx - 1);
                int iy0 = ToCell(query.Min.y, originY, invCellY, ny - 1);
                int iy1 = ToCell(query.Max.y, originY, invCellY, ny - 1);
                for (int iy = iy0; iy <= iy1; ++iy) {
                    int row = iy * nx;
                    for (int ix = ix0; ix <= ix1; ++ix) {
                        for (int node = heads[row + ix]; node != -1; node = next[node]) {
                            int idx = itemIds[node];
                            if (queryStamps[idx] == stamp)
                                continue;
                            queryStamps[idx] = stamp;
                            PlacedItem other = items[idx];
                            if (BoxesStrictlyOverlap(query, other.ClearanceBoundsS)) {
                                if (candIsBox && other.ClearanceIsBox) {
                                    boxOverlapBlocked = true;
                                    return false;
                                }
                                hitIndices.Add(idx);
                            }
                        }
                    }
                }

                if (hitIndices.Count > 1)
                    hitIndices.Sort();
                return true;
            }
        }

        private sealed class CornerCache
        {
            public readonly double OffMinX;
            public readonly double OffMinY;
            public List<Vector2d> Sorted = new List<Vector2d>();
            private readonly List<Vector2d> pending = new List<Vector2d>();
            private List<Vector2d> mergeBuf = new List<Vector2d>();
            private int lastItemCount;

            public CornerCache(double offMinX, double offMinY, double minX, double minY, double maxX, double maxY, double snapMinX, double snapMinY, double gridScale)
            {
                OffMinX = offMinX;
                OffMinY = offMinY;
                AddIfInRange(Sorted, snapMinX, snapMinY, minX, minY, maxX, maxY, gridScale);
                if (snapMinX != minX || snapMinY != minY)
                    AddIfInRange(Sorted, minX, minY, minX, minY, maxX, maxY, gridScale);
                SortAndDeduplicate(Sorted);
            }

            public bool Sync(
                SheetState sheet,
                double minX,
                double minY,
                double maxX,
                double maxY,
                double snapMinX,
                double snapMinY,
                double gridScale,
                ProgressCancel? cancel)
            {
                int count = sheet.Items.Count;
                if (lastItemCount == count)
                    return true;

                int prevCount = lastItemCount;
                pending.Clear();
                for (int i = prevCount; i < count; ++i) {
                    if (cancel != null && ((i - prevCount) & 63) == 0 && cancel.Cancelled())
                        return false;
                    PlacedItem p = sheet.Items[i];
                    AddItemCornersFiltered(p, OffMinX, OffMinY, minX, minY, maxX, maxY, snapMinX, snapMinY, gridScale, sheet.Grid, sheet.Items, pending);
                }
                lastItemCount = count;

                if (pending.Count > 0)
                    SortAndDeduplicate(pending);

                // Merge pending into Sorted while permanently pruning corners covered by newly placed boxes.
                mergeBuf.Clear();
                int newRange = count - prevCount;
                int ia = 0, ib = 0;
                while (ia < Sorted.Count || ib < pending.Count) {
                    Vector2d c;
                    bool fromExisting;
                    if (ia >= Sorted.Count) {
                        c = pending[ib++];
                        fromExisting = false;
                    } else if (ib >= pending.Count) {
                        c = Sorted[ia++];
                        fromExisting = true;
                    } else {
                        int cmp = CompareCorners(Sorted[ia], pending[ib]);
                        if (cmp < 0) {
                            c = Sorted[ia++];
                            fromExisting = true;
                        } else if (cmp > 0) {
                            c = pending[ib++];
                            fromExisting = false;
                        } else {
                            c = Sorted[ia++];
                            ib++;
                            fromExisting = true;
                        }
                    }

                    if (fromExisting) {
                        double px = c.x + OffMinX;
                        double py = c.y + OffMinY;
                        bool dead = false;
                        if (newRange <= 8) {
                            for (int k = prevCount; k < count; ++k) {
                                if (PointCoversCorner(sheet.Items[k].ClearanceBoundsS, px, py)) {
                                    dead = true;
                                    break;
                                }
                            }
                        } else {
                            dead = sheet.Grid.IsPointCovered(px, py, sheet.Items);
                        }
                        if (dead)
                            continue;
                    }
                    mergeBuf.Add(c);
                }

                List<Vector2d> tmp = Sorted;
                Sorted = mergeBuf;
                mergeBuf = tmp;
                pending.Clear();
                return true;
            }
        }

        private sealed class OrientationData
        {
            public readonly double AngleDegrees;
            public readonly int AngleIndex;
            public readonly GeneralPolygon2d BasePoly;
            public readonly List<GeneralPolygon2d> ClearancePolys;
            public readonly AxisAlignedBox2d BaseBounds;
            public readonly AxisAlignedBox2d ClearanceBounds;
            public readonly List<Vector2d> KeyVertices;
            public readonly double Width;
            public readonly double Height;
            public readonly bool ClearanceIsBox;

            public readonly Vector2d ShiftAfterRotate;

            public OrientationData(
                double angleDegrees,
                int angleIndex,
                GeneralPolygon2d basePoly,
                List<GeneralPolygon2d> clearancePolys,
                AxisAlignedBox2d baseBounds,
                AxisAlignedBox2d clearanceBounds,
                List<Vector2d> keyVertices,
                Vector2d shiftAfterRotate,
                bool clearanceIsBox)
            {
                AngleDegrees = angleDegrees;
                AngleIndex = angleIndex;
                BasePoly = basePoly;
                ClearancePolys = clearancePolys;
                BaseBounds = baseBounds;
                ClearanceBounds = clearanceBounds;
                KeyVertices = keyVertices;
                Width = baseBounds.Max.x - baseBounds.Min.x;
                Height = baseBounds.Max.y - baseBounds.Min.y;
                ShiftAfterRotate = shiftAfterRotate;
                ClearanceIsBox = clearanceIsBox;
            }
        }

        private sealed class PreparedPart
        {
            public readonly int OriginalIndex;
            public readonly double AreaS;
            public readonly double BBoxAreaS;
            public readonly List<OrientationData> Orientations;

            public PreparedPart(int originalIndex, double areaS, double bboxAreaS, List<OrientationData> orientations)
            {
                OriginalIndex = originalIndex;
                AreaS = areaS;
                BBoxAreaS = bboxAreaS;
                Orientations = orientations;
            }
        }

        private sealed class PlacedItem
        {
            public readonly int PartIndex;
            public readonly double RotationDegrees;
            public readonly Vector2d TranslationS;
            public readonly GeneralPolygon2d PlacedBasePolyS;
            public readonly List<GeneralPolygon2d> PlacedClearancePolysS;
            public readonly AxisAlignedBox2d BaseBoundsS;
            public readonly AxisAlignedBox2d ClearanceBoundsS;
            public readonly List<Vector2d> ClearanceKeyVertsS;
            public readonly double AreaS;
            public readonly bool ClearanceIsBox;

            public PlacedItem(
                int partIndex,
                double rotationDegrees,
                Vector2d translationS,
                GeneralPolygon2d placedBasePolyS,
                List<GeneralPolygon2d> placedClearancePolysS,
                AxisAlignedBox2d baseBoundsS,
                AxisAlignedBox2d clearanceBoundsS,
                List<Vector2d> clearanceKeyVertsS,
                double areaS,
                bool clearanceIsBox)
            {
                PartIndex = partIndex;
                RotationDegrees = rotationDegrees;
                TranslationS = translationS;
                PlacedBasePolyS = placedBasePolyS;
                PlacedClearancePolysS = placedClearancePolysS;
                BaseBoundsS = baseBoundsS;
                ClearanceBoundsS = clearanceBoundsS;
                ClearanceKeyVertsS = clearanceKeyVertsS;
                AreaS = areaS;
                ClearanceIsBox = clearanceIsBox;
            }
        }

        private sealed class SheetState
        {
            public readonly int SheetIndex;
            public readonly List<PlacedItem> Items = new List<PlacedItem>();
            public readonly BoxGrid2d Grid;
            public readonly Dictionary<CornerOffsetKey, CornerCache> CornerCaches = new Dictionary<CornerOffsetKey, CornerCache>();
            public bool AllPlacedAreBoxes = true;
            public double UsedAreaS;

            public SheetState(int sheetIndex, double gridMinX, double gridMinY, double gridMaxX, double gridMaxY)
            {
                SheetIndex = sheetIndex;
                Grid = new BoxGrid2d(gridMinX, gridMinY, gridMaxX, gridMaxY);
            }
        }

        /// <summary>Pack a list of <see cref="GeneralPolygon2d"/> shapes (rotation enabled per <paramref name="options"/>).</summary>
        public Nesting2dResult Pack(IReadOnlyList<GeneralPolygon2d> polygons, Nesting2dOptions options)
        {
            if (polygons == null)
                return Fail(Nesting2dStatus.InvalidInput, "polygons must not be null.");
            var parts = new List<Nesting2dPart>(polygons.Count);
            for (int i = 0; i < polygons.Count; ++i) {
                if (polygons[i] == null)
                    return Fail(Nesting2dStatus.InvalidInput, "Polygon at index " + i + " is null.");
                parts.Add(new Nesting2dPart(polygons[i]));
            }
            return Pack(parts, options);
        }

        /// <summary>Pack a list of <see cref="Nesting2dPart"/> entries onto rectangular sheets according to <paramref name="options"/>.</summary>
        public Nesting2dResult Pack(IReadOnlyList<Nesting2dPart> parts, Nesting2dOptions options)
        {
            if (parts == null)
                return Fail(Nesting2dStatus.InvalidInput, "parts must not be null.");
            if (options == null)
                return Fail(Nesting2dStatus.InvalidInput, "options must not be null.");

            if (!ClipperFrame.IsFinite(options.SheetWidth) || options.SheetWidth <= 0.0)
                return Fail(Nesting2dStatus.InvalidInput, "SheetWidth must be finite and positive.");
            if (!ClipperFrame.IsFinite(options.SheetHeight) || options.SheetHeight <= 0.0)
                return Fail(Nesting2dStatus.InvalidInput, "SheetHeight must be finite and positive.");
            if (!ClipperFrame.IsFinite(options.Margin) || options.Margin < 0.0)
                return Fail(Nesting2dStatus.InvalidInput, "Margin must be finite and non-negative.");
            if (!ClipperFrame.IsFinite(options.PartSpacing) || options.PartSpacing < 0.0)
                return Fail(Nesting2dStatus.InvalidInput, "PartSpacing must be finite and non-negative.");
            if (!ClipperFrame.IsFinite(options.RotationStepDegrees) ||
                (options.RotationStepDegrees != 0.0 && (options.RotationStepDegrees < 0.1 || options.RotationStepDegrees > 360.0)))
                return Fail(Nesting2dStatus.InvalidInput, "RotationStepDegrees must be 0 or in [0.1, 360.0].");
            if (options.MaxSheets < 1)
                return Fail(Nesting2dStatus.InvalidInput, "MaxSheets must be at least 1.");
            if (options.PrecisionBits < ClipperFrame.MinPrecisionBits || options.PrecisionBits > ClipperFrame.MaxPrecisionBits)
                return Fail(Nesting2dStatus.InvalidInput, "PrecisionBits must be in [" + ClipperFrame.MinPrecisionBits + ", " + ClipperFrame.MaxPrecisionBits + "].");
            if (options.MaxCandidatesPerOrientation < 1)
                return Fail(Nesting2dStatus.InvalidInput, "MaxCandidatesPerOrientation must be at least 1.");
            if (options.MaxPlacementAttempts < 1)
                return Fail(Nesting2dStatus.InvalidInput, "MaxPlacementAttempts must be at least 1.");
            if (!Enum.IsDefined(typeof(JoinType), options.OffsetJoinType))
                return Fail(Nesting2dStatus.InvalidInput, "Unknown OffsetJoinType.");
            if (options.OffsetJoinType == JoinType.Bevel)
                return Fail(Nesting2dStatus.InvalidInput, "OffsetJoinType.Bevel does not preserve PartSpacing; use JoinType.Miter or JoinType.Square.");

            if (options.Cancel != null && options.Cancel.Cancelled())
                return Fail(Nesting2dStatus.Cancelled, "Cancelled before nesting.");

            // Center each input part at its own bounding-box minimum before computing global maxAbs/exp so small parts
            // placed far from the origin (e.g. near 1e308) do not inflate the global frame exponent.
            var localParts = new List<GeneralPolygon2d>(parts.Count);
            var partOrigins = new Vector2d[parts.Count];
            double maxAbs = Math.Max(
                Math.Max(options.SheetWidth, options.SheetHeight),
                Math.Max(options.Margin, options.PartSpacing));

            for (int i = 0; i < parts.Count; ++i) {
                Nesting2dPart part = parts[i];
                if (part == null || part.Polygon == null || part.Polygon.Outer == null || part.Polygon.Outer.VertexCount < 3)
                    return Fail(Nesting2dStatus.InvalidInput, "Part at index " + i + " must have a non-null outer ring with at least 3 vertices.");

                AxisAlignedBox2d rawBounds = AxisAlignedBox2d.Empty;
                if (!AccumulateFiniteBounds(part.Polygon.Outer, ref rawBounds))
                    return Fail(Nesting2dStatus.InvalidInput, "Part at index " + i + " contains a non-finite outer vertex.");
                for (int h = 0; h < part.Polygon.Holes.Count; ++h) {
                    Polygon2d hole = part.Polygon.Holes[h];
                    if (hole == null || hole.VertexCount < 3)
                        return Fail(Nesting2dStatus.InvalidInput, "Part at index " + i + " has a null or degenerate hole.");
                    if (!AccumulateFiniteBounds(hole, ref rawBounds))
                        return Fail(Nesting2dStatus.InvalidInput, "Part at index " + i + " contains a non-finite hole vertex.");
                }

                Vector2d origin = rawBounds.Min;
                partOrigins[i] = origin;
                GeneralPolygon2d localPoly = TranslatePolygon(part.Polygon, new Vector2d(-origin.x, -origin.y));
                if (!AccumulateBounds(localPoly.Outer, ref maxAbs))
                    return Fail(Nesting2dStatus.InvalidInput, "Part at index " + i + " extent overflows finite range.");
                for (int h = 0; h < localPoly.Holes.Count; ++h) {
                    if (!AccumulateBounds(localPoly.Holes[h], ref maxAbs))
                        return Fail(Nesting2dStatus.InvalidInput, "Part at index " + i + " hole extent overflows finite range.");
                }
                localParts.Add(localPoly);
            }

            int exp = maxAbs == 0.0 ? 0 : FloorLog2(maxAbs);
            double sheetW = ScaleByPow2(options.SheetWidth, -exp);
            double sheetH = ScaleByPow2(options.SheetHeight, -exp);
            double margin = ScaleByPow2(options.Margin, -exp);
            double spacing = ScaleByPow2(options.PartSpacing, -exp);
            double usableMinX = margin;
            double usableMinY = margin;
            double usableMaxX = sheetW - margin;
            double usableMaxY = sheetH - margin;
            double usableW = usableMaxX - usableMinX;
            double usableH = usableMaxY - usableMinY;
            if (!(usableW > 0.0) || !(usableH > 0.0))
                return Fail(Nesting2dStatus.InvalidInput, "Usable sheet dimensions after subtracting Margin must be positive.");

            if (parts.Count == 0) {
                return new Nesting2dResult {
                    Status = Nesting2dStatus.Success,
                    Error = ""
                };
            }

            // Build one shared integer grid covering the entire sheet plus clearance margin so all offsets,
            // returned PlacedPolygons, and pairwise intersection tests share identical snapped coordinates.
            var sheetBounds = new AxisAlignedBox2d(new Vector2d(0.0, 0.0), new Vector2d(sheetW, sheetH));
            double frameMargin = Math.Max(spacing * 4.0, Math.Max(sheetW, sheetH) * 0.5);
            if (!ClipperFrame.ForBounds(sheetBounds, frameMargin, options.PrecisionBits, out ClipperFrame sharedFrame))
                return Fail(Nesting2dStatus.InvalidInput, "Failed to construct ClipperFrame for the normalized sheet.");

            double gridStep = sharedFrame.Resolution;
            double offsetDelta = spacing > 0.0 ? Math.Max(0.5 * spacing, gridStep) : 0.0;
            if (offsetDelta > 0.0 && options.OffsetJoinType == JoinType.Round) {
                // Compensate for Clipper2's default arc discretization tolerance (~0.25% sagitta) plus one grid step.
                offsetDelta += Math.Max(gridStep, 0.005 * offsetDelta);
            }

            var clipOpts = new Clipper2Options {
                Frame = sharedFrame,
                FillRule = FillRule.NonZero,
                JoinType = options.OffsetJoinType,
                MiterLimit = 2.0
            };

            // Prepare discrete orientations and clearance polygons for each part.
            var prepared = new List<PreparedPart>(parts.Count);
            double[] allAngles = BuildAngles(options.RotationStepDegrees);

            for (int i = 0; i < parts.Count; ++i) {
                if (options.Cancel != null && options.Cancel.Cancelled())
                    return Fail(Nesting2dStatus.Cancelled, "Cancelled while preparing parts.");

                Nesting2dPart part = parts[i];
                GeneralPolygon2d scaledLocal = ScalePolygon(localParts[i], -exp);
                EnsureCanonicalOrientation(scaledLocal);

                // Clean/validate part geometry and use cleaned.Polygons[0] directly (reject empty or multi-region splits).
                var partClipOpts = new Clipper2Options {
                    PrecisionBits = options.PrecisionBits,
                    FillRule = FillRule.NonZero
                };
                Clipper2Result cleaned = Clipper2Polygons.Union(new[] { scaledLocal }, null, partClipOpts);
                if (!cleaned.Ok)
                    return Fail(Nesting2dStatus.InvalidInput, "Part at index " + i + " failed Clipper2 validation: " + cleaned.Error);
                if (cleaned.Polygons.Count != 1)
                    return Fail(Nesting2dStatus.InvalidInput,
                        "Part at index " + i + " must represent a single non-empty region after normalization (got " + cleaned.Polygons.Count + ").");

                GeneralPolygon2d cleanPoly = cleaned.Polygons[0];
                double areaS = cleaned.Area;
                if (!(areaS > 0.0) || !ClipperFrame.IsFinite(areaS))
                    return Fail(Nesting2dStatus.InvalidInput, "Part at index " + i + " has zero or non-positive area.");

                AxisAlignedBox2d origBounds = cleanPoly.Bounds;
                double bboxAreaS = Math.Max(0.0, origBounds.Width) * Math.Max(0.0, origBounds.Height);
                double[] angles = part.AllowRotation ? allAngles : new[] { 0.0 };
                var orients = new List<OrientationData>(angles.Length);

                for (int ai = 0; ai < angles.Length; ++ai) {
                    if (options.Cancel != null && options.Cancel.Cancelled())
                        return Fail(Nesting2dStatus.Cancelled, "Cancelled while preparing part orientations.");

                    double ang = angles[ai];
                    CosSinDegrees(ang, out double c, out double s);
                    GeneralPolygon2d rotated = RotatePolygon(cleanPoly, c, s);
                    AxisAlignedBox2d rotBounds = rotated.Bounds;
                    Vector2d shift = new Vector2d(-rotBounds.Min.x, -rotBounds.Min.y);
                    GeneralPolygon2d rawBasePoly = TranslatePolygon(rotated, shift);

                    // Snap the oriented part directly onto sharedFrame so returned PlacedPolygons match verified geometry bit-for-bit.
                    Clipper2Result baseClean = Clipper2Polygons.Union(new[] { rawBasePoly }, null, clipOpts);
                    if (!baseClean.Ok)
                        return Fail(Nesting2dStatus.InvalidInput, "Failed to normalize part at index " + i + " on sheet grid: " + baseClean.Error);
                    if (baseClean.Polygons.Count != 1)
                        return Fail(Nesting2dStatus.InvalidInput,
                            "Part at index " + i + " collapsed or split into " + baseClean.Polygons.Count + " regions on the PrecisionBits=" + options.PrecisionBits + " grid.");

                    GeneralPolygon2d snappedBase = baseClean.Polygons[0];
                    AxisAlignedBox2d snapBounds = snappedBase.Bounds;
                    Vector2d snapShift = new Vector2d(-snapBounds.Min.x, -snapBounds.Min.y);
                    if (snapShift.x != 0.0 || snapShift.y != 0.0) {
                        snappedBase = TranslatePolygon(snappedBase, snapShift);
                        shift += snapShift;
                    }
                    AxisAlignedBox2d baseBounds = snappedBase.Bounds;
                    double w = baseBounds.Max.x - baseBounds.Min.x;
                    double h = baseBounds.Max.y - baseBounds.Min.y;

                    // Skip orientation if it cannot fit inside an empty sheet even without other parts.
                    if (w > usableW || h > usableH)
                        continue;

                    List<GeneralPolygon2d> clearancePolys;
                    AxisAlignedBox2d clearanceBounds;
                    if (offsetDelta > 0.0) {
                        Clipper2Result off = Clipper2Polygons.Offset(new[] { snappedBase }, offsetDelta, clipOpts);
                        if (!off.Ok || off.Polygons.Count == 0)
                            return Fail(Nesting2dStatus.InvalidInput, "Failed to offset part at index " + i + " for PartSpacing: " + off.Error);
                        clearancePolys = off.Polygons;
                        clearanceBounds = ComputeBounds(clearancePolys);
                    } else {
                        clearancePolys = new List<GeneralPolygon2d> { snappedBase };
                        clearanceBounds = baseBounds;
                    }

                    // Adjust shift relative to original uncentered part coordinates for NestingPlacement.Translation.
                    Vector2d origOriginS = new Vector2d(ScaleByPow2(partOrigins[i].x, -exp), ScaleByPow2(partOrigins[i].y, -exp));
                    Vector2d rotOrigOffset = new Vector2d(c * origOriginS.x - s * origOriginS.y, s * origOriginS.x + c * origOriginS.y);
                    Vector2d totalShiftAfterRotate = shift - rotOrigOffset;

                    List<Vector2d> keyVerts = ExtractKeyVertices(clearancePolys, MaxKeyVerticesPerPoly);
                    bool clearIsBox = IsAxisAlignedBox(clearancePolys, clearanceBounds);
                    orients.Add(new OrientationData(ang, ai, snappedBase, clearancePolys, baseBounds, clearanceBounds, keyVerts, totalShiftAfterRotate, clearIsBox));
                }

                prepared.Add(new PreparedPart(i, areaS, bboxAreaS, orients));
            }

            // Sort deterministically: largest polygon area first, then largest bbox area, then ascending original index.
            prepared.Sort((a, b) => {
                int cmp = b.AreaS.CompareTo(a.AreaS);
                if (cmp != 0) return cmp;
                cmp = b.BBoxAreaS.CompareTo(a.BBoxAreaS);
                if (cmp != 0) return cmp;
                return a.OriginalIndex.CompareTo(b.OriginalIndex);
            });

            var sheets = new List<SheetState>();
            var unplaced = new List<int>();
            var candidates = new List<Vector2d>();
            var overlaps = new List<GeneralPolygon2d>();
            var hitIndices = new List<int>();
            double gridPad = Math.Max(0.0, offsetDelta * 2.0);
            double gridMinX = usableMinX - gridPad;
            double gridMinY = usableMinY - gridPad;
            double gridMaxX = usableMaxX + gridPad;
            double gridMaxY = usableMaxY + gridPad;
            int attempts = 0;
            bool budgetHit = false;

            for (int pi = 0; pi < prepared.Count; ++pi) {
                if (options.Cancel != null && options.Cancel.Cancelled())
                    return Fail(Nesting2dStatus.Cancelled, "Cancelled during packing.");

                PreparedPart part = prepared[pi];
                if (part.Orientations.Count == 0) {
                    unplaced.Add(part.OriginalIndex);
                    continue;
                }

                bool placed = false;
                for (int si = 0; si < sheets.Count; ++si) {
                    if (TryPlaceOnSheet(sheets[si], part, usableMinX, usableMinY, usableMaxX, usableMaxY,
                        sharedFrame, clipOpts, options, candidates, overlaps, hitIndices, ref attempts, ref budgetHit, out bool cancelled)) {
                        placed = true;
                        break;
                    }
                    if (cancelled)
                        return Fail(Nesting2dStatus.Cancelled, "Cancelled during placement search.");
                }

                if (!placed && sheets.Count < options.MaxSheets) {
                    var newSheet = new SheetState(sheets.Count, gridMinX, gridMinY, gridMaxX, gridMaxY);
                    if (TryPlaceOnSheet(newSheet, part, usableMinX, usableMinY, usableMaxX, usableMaxY,
                        sharedFrame, clipOpts, options, candidates, overlaps, hitIndices, ref attempts, ref budgetHit, out bool cancelled)) {
                        sheets.Add(newSheet);
                        placed = true;
                    } else if (cancelled) {
                        return Fail(Nesting2dStatus.Cancelled, "Cancelled during placement search.");
                    }
                }

                if (!placed)
                    unplaced.Add(part.OriginalIndex);
            }

            unplaced.Sort();
            double sheetAreaS = sheetW * sheetH;
            var outSheets = new List<NestingSheet>(sheets.Count);
            var outPlacements = new List<NestingPlacement>();

            for (int si = 0; si < sheets.Count; ++si) {
                SheetState st = sheets[si];
                var sheetPlacements = new List<NestingPlacement>(st.Items.Count);
                for (int k = 0; k < st.Items.Count; ++k) {
                    PlacedItem it = st.Items[k];
                    GeneralPolygon2d worldPoly = ScalePolygon(it.PlacedBasePolyS, exp);
                    Vector2d worldTrans = new Vector2d(ScaleByPow2(it.TranslationS.x, exp), ScaleByPow2(it.TranslationS.y, exp));
                    var pl = new NestingPlacement(
                        it.PartIndex,
                        st.SheetIndex,
                        it.RotationDegrees,
                        worldTrans,
                        worldPoly,
                        worldPoly.Bounds);
                    sheetPlacements.Add(pl);
                    outPlacements.Add(pl);
                }
                double usedAreaWorld = ScaleAreaByPow2(st.UsedAreaS, exp);
                double fill = sheetAreaS > 0.0 ? st.UsedAreaS / sheetAreaS : 0.0;
                outSheets.Add(new NestingSheet(st.SheetIndex, sheetPlacements, usedAreaWorld, fill));
            }

            var result = new Nesting2dResult {
                Sheets = outSheets,
                Placements = outPlacements,
                UnplacedPartIndices = unplaced,
                PlacementAttempts = attempts
            };

            if (unplaced.Count == 0) {
                result.Status = Nesting2dStatus.Success;
                result.Error = "";
            } else {
                result.Status = Nesting2dStatus.PartialPlacement;
                int tooLargeCount = 0;
                for (int i = 0; i < prepared.Count; ++i) {
                    if (prepared[i].Orientations.Count == 0)
                        tooLargeCount++;
                }
                if (budgetHit) {
                    result.Error = "MaxPlacementAttempts (" + options.MaxPlacementAttempts + ") exceeded; " + unplaced.Count + " part(s) unplaced.";
                } else if (tooLargeCount == unplaced.Count) {
                    result.Error = unplaced.Count + " part(s) are larger than the usable sheet dimensions.";
                } else {
                    result.Error = unplaced.Count + " part(s) could not be placed within MaxSheets (" + options.MaxSheets + ") or MaxCandidatesPerOrientation (" + options.MaxCandidatesPerOrientation + ")"
                        + (tooLargeCount > 0 ? " (" + tooLargeCount + " larger than the usable sheet)." : ".");
                }
            }
            return result;
        }

        private static bool TryPlaceOnSheet(
            SheetState sheet,
            PreparedPart part,
            double usableMinX,
            double usableMinY,
            double usableMaxX,
            double usableMaxY,
            ClipperFrame sharedFrame,
            Clipper2Options clipOpts,
            Nesting2dOptions options,
            List<Vector2d> candidates,
            List<GeneralPolygon2d> overlaps,
            List<int> hitIndices,
            ref int attempts,
            ref bool budgetHit,
            out bool cancelled)
        {
            cancelled = false;
            OrientationData? bestOrient = null;
            Vector2d bestPos = Vector2d.Zero;
            double bestMaxY = double.PositiveInfinity;
            double bestMaxX = double.PositiveInfinity;
            double gridScale = sharedFrame.Scale;
            double snapMinX = Math.Ceiling(usableMinX * gridScale) / gridScale;
            double snapMinY = Math.Ceiling(usableMinY * gridScale) / gridScale;

            // Stage A: free placed-box corner pass (zero Clipper calls, never consumes budget or candidate caps).
            // Uses per-sheet incrementally maintained corner lists (pruning permanently covered interior corners) and BoxGrid2d.
            for (int oi = 0; oi < part.Orientations.Count; ++oi) {
                OrientationData od = part.Orientations[oi];
                double maxPosX = usableMaxX - od.Width;
                double maxPosY = usableMaxY - od.Height;
                if (maxPosX < usableMinX || maxPosY < usableMinY)
                    continue;

                bool canPrune = od.ClearanceBounds.Max.x > od.ClearanceBounds.Min.x &&
                                od.ClearanceBounds.Max.y > od.ClearanceBounds.Min.y;
                List<Vector2d> cornerList;
                if (canPrune) {
                    var key = new CornerOffsetKey(od.ClearanceBounds.Min.x, od.ClearanceBounds.Min.y);
                    if (sheet.CornerCaches.TryGetValue(key, out CornerCache? cache)) {
                        if (!cache.Sync(sheet, usableMinX, usableMinY, usableMaxX, usableMaxY, snapMinX, snapMinY, gridScale, options.Cancel)) {
                            cancelled = true;
                            return false;
                        }
                        cornerList = cache.Sorted;
                    } else if (sheet.CornerCaches.Count < MaxCachedCornerKeys) {
                        cache = new CornerCache(od.ClearanceBounds.Min.x, od.ClearanceBounds.Min.y, usableMinX, usableMinY, usableMaxX, usableMaxY, snapMinX, snapMinY, gridScale);
                        if (!cache.Sync(sheet, usableMinX, usableMinY, usableMaxX, usableMaxY, snapMinX, snapMinY, gridScale, options.Cancel)) {
                            cancelled = true;
                            return false;
                        }
                        sheet.CornerCaches.Add(key, cache);
                        cornerList = cache.Sorted;
                    } else {
                        if (!GenerateBoxCornerCandidates(sheet, od, usableMinX, usableMinY, maxPosX, maxPosY, snapMinX, snapMinY, gridScale, true, options.Cancel, candidates)) {
                            cancelled = true;
                            return false;
                        }
                        cornerList = candidates;
                    }
                } else {
                    if (!GenerateBoxCornerCandidates(sheet, od, usableMinX, usableMinY, maxPosX, maxPosY, snapMinX, snapMinY, gridScale, false, options.Cancel, candidates)) {
                        cancelled = true;
                        return false;
                    }
                    cornerList = candidates;
                }

                for (int ci = 0; ci < cornerList.Count; ++ci) {
                    if (options.Cancel != null && options.Cancel.Cancelled()) {
                        cancelled = true;
                        return false;
                    }

                    Vector2d pos = cornerList[ci];
                    if (pos.y > maxPosY)
                        break;
                    if (pos.x > maxPosX)
                        continue;

                    double candMaxY = pos.y + od.Height;
                    double candMaxX = pos.x + od.Width;

                    if (bestOrient != null && candMaxY > bestMaxY)
                        break;
                    if (!FitsInsideUsableRect(od.BasePoly, pos, usableMinX, usableMinY, usableMaxX, usableMaxY))
                        continue;

                    var candClearBounds = new AxisAlignedBox2d(
                        od.ClearanceBounds.Min + pos,
                        od.ClearanceBounds.Max + pos);

                    if (sheet.Grid.IsBlocked(candClearBounds, sheet.Items))
                        continue;

                    if (IsBetterPlacement(od, pos, candMaxX, candMaxY, bestOrient, bestPos, bestMaxX, bestMaxY)) {
                        bestOrient = od;
                        bestPos = pos;
                        bestMaxY = candMaxY;
                        bestMaxX = candMaxX;
                    }
                    break;
                }
            }

            // Stage B: NFP vertex-alignment refinement pass (only positions strictly needing Clipper checks count against caps).
            if (!budgetHit && sheet.Items.Count > 0) {
                bool allPlacedAreBoxes = sheet.AllPlacedAreBoxes;
                for (int oi = 0; oi < part.Orientations.Count && !budgetHit; ++oi) {
                    OrientationData od = part.Orientations[oi];
                    if (od.ClearanceIsBox && allPlacedAreBoxes)
                        continue; // Exact box-corner pass (Stage A) already covers every valid non-overlapping box placement.
                    double maxPosX = usableMaxX - od.Width;
                    double maxPosY = usableMaxY - od.Height;
                    if (maxPosX < usableMinX || maxPosY < usableMinY)
                        continue;

                    if (!GenerateVertexCandidates(sheet, od, usableMinX, usableMinY, maxPosX, maxPosY, gridScale, bestOrient != null ? bestMaxY : double.PositiveInfinity, options.Cancel, candidates)) {
                        cancelled = true;
                        return false;
                    }

                    int clipperTested = 0;
                    for (int ci = 0; ci < candidates.Count; ++ci) {
                        if (options.Cancel != null && options.Cancel.Cancelled()) {
                            cancelled = true;
                            return false;
                        }

                        Vector2d pos = candidates[ci];
                        double candMaxY = pos.y + od.Height;
                        double candMaxX = pos.x + od.Width;

                        // Since candidates are sorted by (y, x), once pos.y + Height exceeds bestMaxY no later candidate can beat it.
                        if (bestOrient != null && candMaxY > bestMaxY)
                            break;
                        if (bestOrient != null && candMaxY == bestMaxY && candMaxX > bestMaxX)
                            continue;
                        if (!FitsInsideUsableRect(od.BasePoly, pos, usableMinX, usableMinY, usableMaxX, usableMaxY))
                            continue;

                        var candClearBounds = new AxisAlignedBox2d(
                            od.ClearanceBounds.Min + pos,
                            od.ClearanceBounds.Max + pos);

                        if (!sheet.Grid.QueryOverlaps(candClearBounds, sheet.Items, od.ClearanceIsBox, hitIndices, out bool boxOverlapBlocked) && boxOverlapBlocked)
                            continue;

                        overlaps.Clear();
                        for (int hi = 0; hi < hitIndices.Count; ++hi)
                            overlaps.AddRange(sheet.Items[hitIndices[hi]].PlacedClearancePolysS);

                        bool fits;
                        if (overlaps.Count == 0) {
                            fits = true;
                        } else {
                            if (clipperTested >= options.MaxCandidatesPerOrientation)
                                break;
                            if (attempts >= options.MaxPlacementAttempts) {
                                budgetHit = true;
                                break;
                            }
                            clipperTested++;
                            attempts++;

                            List<GeneralPolygon2d> candClearPolys = TranslatePolygons(od.ClearancePolys, pos);
                            Clipper2Result inter = Clipper2Polygons.Intersection(candClearPolys, overlaps, clipOpts);
                            fits = inter.Ok && inter.Polygons.Count == 0;
                        }

                        if (!fits)
                            continue;

                        if (IsBetterPlacement(od, pos, candMaxX, candMaxY, bestOrient, bestPos, bestMaxX, bestMaxY)) {
                            bestOrient = od;
                            bestPos = pos;
                            bestMaxY = candMaxY;
                            bestMaxX = candMaxX;
                        }
                        break; // First valid candidate for this orientation is its lowest-leftmost position.
                    }
                }
            }

            if (bestOrient == null)
                return false;

            return CommitPlacement(sheet, part, bestOrient, bestPos);
        }

        private static bool IsBetterPlacement(
            OrientationData od,
            Vector2d pos,
            double candMaxX,
            double candMaxY,
            OrientationData? bestOrient,
            Vector2d bestPos,
            double bestMaxX,
            double bestMaxY)
        {
            return bestOrient == null ||
                   candMaxY < bestMaxY ||
                   (candMaxY == bestMaxY && (candMaxX < bestMaxX ||
                    (candMaxX == bestMaxX && (pos.y < bestPos.y ||
                     (pos.y == bestPos.y && (pos.x < bestPos.x ||
                      (pos.x == bestPos.x && od.AngleIndex < bestOrient.AngleIndex)))))));
        }

        private static bool IsAxisAlignedBox(List<GeneralPolygon2d> polys, AxisAlignedBox2d bounds)
        {
            if (polys.Count != 1)
                return false;
            GeneralPolygon2d gp = polys[0];
            if (gp.Holes.Count != 0 || gp.Outer.VertexCount != 4)
                return false;
            double minX = bounds.Min.x, maxX = bounds.Max.x;
            double minY = bounds.Min.y, maxY = bounds.Max.y;
            if (!(maxX > minX) || !(maxY > minY))
                return false;
            for (int i = 0; i < 4; ++i) {
                Vector2d v = gp.Outer[i];
                bool xOk = (v.x == minX || v.x == maxX);
                bool yOk = (v.y == minY || v.y == maxY);
                if (!xOk || !yOk)
                    return false;
            }
            return true;
        }

        private static bool CommitPlacement(SheetState sheet, PreparedPart part, OrientationData bestOrient, Vector2d bestPos)
        {
            GeneralPolygon2d placedBase = TranslatePolygon(bestOrient.BasePoly, bestPos);
            List<GeneralPolygon2d> placedClear = TranslatePolygons(bestOrient.ClearancePolys, bestPos);
            var placedClearBounds = new AxisAlignedBox2d(bestOrient.ClearanceBounds.Min + bestPos, bestOrient.ClearanceBounds.Max + bestPos);
            var placedKeyVerts = new List<Vector2d>(bestOrient.KeyVertices.Count);
            for (int k = 0; k < bestOrient.KeyVertices.Count; ++k)
                placedKeyVerts.Add(bestOrient.KeyVertices[k] + bestPos);

            int itemIdx = sheet.Items.Count;
            sheet.Items.Add(new PlacedItem(
                part.OriginalIndex,
                bestOrient.AngleDegrees,
                bestOrient.ShiftAfterRotate + bestPos,
                placedBase,
                placedClear,
                placedBase.Bounds,
                placedClearBounds,
                placedKeyVerts,
                part.AreaS,
                bestOrient.ClearanceIsBox));
            sheet.Grid.Add(itemIdx, placedClearBounds);
            sheet.AllPlacedAreBoxes &= bestOrient.ClearanceIsBox;
            sheet.UsedAreaS += part.AreaS;
            return true;
        }

        private static bool GenerateBoxCornerCandidates(
            SheetState sheet,
            OrientationData od,
            double minX,
            double minY,
            double maxX,
            double maxY,
            double snapMinX,
            double snapMinY,
            double gridScale,
            bool filterCovered,
            ProgressCancel? cancel,
            List<Vector2d> candidates)
        {
            candidates.Clear();
            AddIfInRange(candidates, snapMinX, snapMinY, minX, minY, maxX, maxY, gridScale);
            if (snapMinX != minX || snapMinY != minY)
                AddIfInRange(candidates, minX, minY, minX, minY, maxX, maxY, gridScale);

            if (sheet.Items.Count > 0) {
                double offMinX = od.ClearanceBounds.Min.x;
                double offMinY = od.ClearanceBounds.Min.y;

                for (int i = 0; i < sheet.Items.Count; ++i) {
                    if (cancel != null && (i & 63) == 0 && cancel.Cancelled())
                        return false;
                    PlacedItem p = sheet.Items[i];
                    if (filterCovered) {
                        AddItemCornersFiltered(p, offMinX, offMinY, minX, minY, maxX, maxY, snapMinX, snapMinY, gridScale, sheet.Grid, sheet.Items, candidates);
                    } else {
                        double rightX = p.ClearanceBoundsS.Max.x - offMinX;
                        double topY = p.ClearanceBoundsS.Max.y - offMinY;
                        double alignY = p.ClearanceBoundsS.Min.y - offMinY;
                        double alignX = p.ClearanceBoundsS.Min.x - offMinX;

                        AddIfInRange(candidates, rightX, snapMinY, minX, minY, maxX, maxY, gridScale);
                        AddIfInRange(candidates, snapMinX, topY, minX, minY, maxX, maxY, gridScale);
                        AddIfInRange(candidates, rightX, alignY, minX, minY, maxX, maxY, gridScale);
                        AddIfInRange(candidates, alignX, topY, minX, minY, maxX, maxY, gridScale);
                        AddIfInRange(candidates, rightX, p.BaseBoundsS.Min.y, minX, minY, maxX, maxY, gridScale);
                        AddIfInRange(candidates, p.BaseBoundsS.Min.x, topY, minX, minY, maxX, maxY, gridScale);
                        AddIfInRange(candidates, rightX, topY, minX, minY, maxX, maxY, gridScale);
                    }
                }
            }

            SortAndDeduplicate(candidates);
            return true;
        }

        private static void AddItemCornersFiltered(
            PlacedItem p,
            double offMinX,
            double offMinY,
            double minX,
            double minY,
            double maxX,
            double maxY,
            double snapMinX,
            double snapMinY,
            double gridScale,
            BoxGrid2d grid,
            List<PlacedItem> items,
            List<Vector2d> dst)
        {
            double rightX = p.ClearanceBoundsS.Max.x - offMinX;
            double topY = p.ClearanceBoundsS.Max.y - offMinY;
            double alignY = p.ClearanceBoundsS.Min.y - offMinY;
            double alignX = p.ClearanceBoundsS.Min.x - offMinX;

            AddIfInRangeUncovered(dst, rightX, snapMinY, offMinX, offMinY, minX, minY, maxX, maxY, gridScale, grid, items);
            AddIfInRangeUncovered(dst, snapMinX, topY, offMinX, offMinY, minX, minY, maxX, maxY, gridScale, grid, items);
            AddIfInRangeUncovered(dst, rightX, alignY, offMinX, offMinY, minX, minY, maxX, maxY, gridScale, grid, items);
            AddIfInRangeUncovered(dst, alignX, topY, offMinX, offMinY, minX, minY, maxX, maxY, gridScale, grid, items);
            AddIfInRangeUncovered(dst, rightX, p.BaseBoundsS.Min.y, offMinX, offMinY, minX, minY, maxX, maxY, gridScale, grid, items);
            AddIfInRangeUncovered(dst, p.BaseBoundsS.Min.x, topY, offMinX, offMinY, minX, minY, maxX, maxY, gridScale, grid, items);
            AddIfInRangeUncovered(dst, rightX, topY, offMinX, offMinY, minX, minY, maxX, maxY, gridScale, grid, items);
        }

        private static void AddIfInRangeUncovered(
            List<Vector2d> list,
            double x,
            double y,
            double offMinX,
            double offMinY,
            double minX,
            double minY,
            double maxX,
            double maxY,
            double gridScale,
            BoxGrid2d grid,
            List<PlacedItem> items)
        {
            double sx = Math.Round(x * gridScale) / gridScale;
            double sy = Math.Round(y * gridScale) / gridScale;
            if (sx >= minX && sx <= maxX && sy >= minY && sy <= maxY) {
                if (!grid.IsPointCovered(sx + offMinX, sy + offMinY, items))
                    list.Add(new Vector2d(sx, sy));
            }
        }

        private static bool PointCoversCorner(AxisAlignedBox2d box, double px, double py)
        {
            return box.Min.x <= px && px < box.Max.x && box.Min.y <= py && py < box.Max.y;
        }

        private static int CompareCorners(Vector2d a, Vector2d b)
        {
            int cy = a.y.CompareTo(b.y);
            return cy != 0 ? cy : a.x.CompareTo(b.x);
        }

        private static bool GenerateVertexCandidates(
            SheetState sheet,
            OrientationData od,
            double minX,
            double minY,
            double maxX,
            double maxY,
            double gridScale,
            double yCutoff,
            ProgressCancel? cancel,
            List<Vector2d> candidates)
        {
            candidates.Clear();
            double offMinX = od.ClearanceBounds.Min.x;
            double offMinY = od.ClearanceBounds.Min.y;
            double snapMinY = Math.Ceiling(minY * gridScale) / gridScale;
            double snapMinX = Math.Ceiling(minX * gridScale) / gridScale;
            double effMaxY = double.IsInfinity(yCutoff) ? maxY : Math.Min(maxY, yCutoff - od.Height);
            if (effMaxY < minY)
                return true;

            for (int i = 0; i < sheet.Items.Count; ++i) {
                if (cancel != null && (i & 31) == 0 && cancel.Cancelled())
                    return false;
                PlacedItem p = sheet.Items[i];
                // Skip items whose entire clearance box lies strictly above effMaxY + od.ClearanceBounds.Max.y.
                if (p.ClearanceBoundsS.Min.y > effMaxY + od.ClearanceBounds.Max.y)
                    continue;

                // Discrete Minkowski NFP vertex-alignment candidates (including concave notches and hole corners).
                List<Vector2d> pv = p.ClearanceKeyVertsS;
                List<Vector2d> qv = od.KeyVertices;
                for (int a = 0; a < pv.Count; ++a) {
                    Vector2d vp = pv[a];
                    for (int b = 0; b < qv.Count; ++b) {
                        Vector2d vq = qv[b];
                        AddIfInRange(candidates, vp.x - vq.x, vp.y - vq.y, minX, minY, maxX, effMaxY, gridScale);
                    }
                    // Also allow sliding vertically/horizontally to the usable plate edge.
                    AddIfInRange(candidates, vp.x - offMinX, snapMinY, minX, minY, maxX, effMaxY, gridScale);
                    AddIfInRange(candidates, snapMinX, vp.y - offMinY, minX, minY, maxX, effMaxY, gridScale);
                }
            }

            SortAndDeduplicate(candidates);
            return true;
        }

        private static void SortAndDeduplicate(List<Vector2d> candidates)
        {
            candidates.Sort(CompareCorners);

            int write = 0;
            for (int i = 0; i < candidates.Count; ++i) {
                if (write == 0 || candidates[i] != candidates[write - 1])
                    candidates[write++] = candidates[i];
            }
            if (write < candidates.Count)
                candidates.RemoveRange(write, candidates.Count - write);
        }

        private static void AddIfInRange(List<Vector2d> list, double x, double y, double minX, double minY, double maxX, double maxY, double gridScale)
        {
            double sx = Math.Round(x * gridScale) / gridScale;
            double sy = Math.Round(y * gridScale) / gridScale;
            if (sx >= minX && sx <= maxX && sy >= minY && sy <= maxY)
                list.Add(new Vector2d(sx, sy));
        }

        private static bool FitsInsideUsableRect(
            GeneralPolygon2d basePoly,
            Vector2d pos,
            double minX,
            double minY,
            double maxX,
            double maxY)
        {
            if (!RingFits(basePoly.Outer, pos, minX, minY, maxX, maxY))
                return false;
            for (int h = 0; h < basePoly.Holes.Count; ++h) {
                if (!RingFits(basePoly.Holes[h], pos, minX, minY, maxX, maxY))
                    return false;
            }
            return true;
        }

        private static bool RingFits(Polygon2d ring, Vector2d pos, double minX, double minY, double maxX, double maxY)
        {
            int n = ring.VertexCount;
            for (int i = 0; i < n; ++i) {
                Vector2d v = ring[i];
                double x = v.x + pos.x;
                double y = v.y + pos.y;
                if (x < minX || x > maxX || y < minY || y > maxY)
                    return false;
            }
            return true;
        }

        private static bool BoxesStrictlyOverlap(AxisAlignedBox2d a, AxisAlignedBox2d b)
        {
            return a.Min.x < b.Max.x && a.Max.x > b.Min.x &&
                   a.Min.y < b.Max.y && a.Max.y > b.Min.y;
        }

        private static List<Vector2d> ExtractKeyVertices(List<GeneralPolygon2d> polys, int cap)
        {
            var all = new List<Vector2d>();
            for (int i = 0; i < polys.Count; ++i) {
                AddRingVertices(polys[i].Outer, all);
                for (int h = 0; h < polys[i].Holes.Count; ++h)
                    AddRingVertices(polys[i].Holes[h], all);
            }
            if (all.Count <= cap)
                return all;

            var sampled = new List<Vector2d>(cap);
            for (int k = 0; k < cap; ++k) {
                int idx = (int)((long)k * all.Count / cap);
                sampled.Add(all[idx]);
            }
            return sampled;
        }

        private static void AddRingVertices(Polygon2d ring, List<Vector2d> dst)
        {
            for (int i = 0; i < ring.VertexCount; ++i)
                dst.Add(ring[i]);
        }

        private static double[] BuildAngles(double stepDegrees)
        {
            if (stepDegrees == 0.0)
                return new[] { 0.0 };
            var angles = new List<double>();
            for (int k = 0; k < MaxRotationAngles; ++k) {
                double ang = k * stepDegrees;
                if (ang >= 360.0 - 1e-12)
                    break;
                angles.Add(ang);
            }
            return angles.Count > 0 ? angles.ToArray() : new[] { 0.0 };
        }

        // Pure IEEE-754 trigonometric evaluation (zero direct platform libm calls) for cross-runtime determinism.
        private static void CosSinDegrees(double degrees, out double cos, out double sin)
        {
            double d = degrees % 360.0;
            if (d < 0.0)
                d += 360.0;

            if (d == 0.0) { cos = 1.0; sin = 0.0; return; }
            if (d == 90.0) { cos = 0.0; sin = 1.0; return; }
            if (d == 180.0) { cos = -1.0; sin = 0.0; return; }
            if (d == 270.0) { cos = 0.0; sin = -1.0; return; }

            const double s45 = 0.70710678118654752440084436210485;
            if (d == 45.0) { cos = s45; sin = s45; return; }
            if (d == 135.0) { cos = -s45; sin = s45; return; }
            if (d == 225.0) { cos = -s45; sin = -s45; return; }
            if (d == 315.0) { cos = s45; sin = -s45; return; }

            // Reduce to [-45, 45] degrees using exact quadrant symmetry.
            int rawQuad = (int)((d + 45.0) / 90.0);
            double reducedDeg = d - rawQuad * 90.0;
            int quad = rawQuad & 3;
            double x = reducedDeg * (Math.PI / 180.0);
            double x2 = x * x;

            // Degree-20 Taylor for cos(x) and degree-21 Taylor for sin(x); remainder < 1.3e-22 on |x| <= pi/4.
            double cVal = 1.0;
            double sVal = x;
            double termC = 1.0;
            double termS = x;
            for (int k = 1; k <= 10; ++k) {
                termC *= -x2 / ((2 * k - 1) * (2 * k));
                cVal += termC;
                termS *= -x2 / ((2 * k) * (2 * k + 1));
                sVal += termS;
            }

            switch (quad) {
                case 0: cos = cVal; sin = sVal; break;
                case 1: cos = -sVal; sin = cVal; break;
                case 2: cos = -cVal; sin = -sVal; break;
                default: cos = sVal; sin = -cVal; break;
            }
        }

        private static bool AccumulateFiniteBounds(Polygon2d ring, ref AxisAlignedBox2d bounds)
        {
            for (int i = 0; i < ring.VertexCount; ++i) {
                Vector2d v = ring[i];
                if (!ClipperFrame.IsFinite(v.x) || !ClipperFrame.IsFinite(v.y))
                    return false;
                bounds.Contain(v);
            }
            return true;
        }

        private static bool AccumulateBounds(Polygon2d ring, ref double maxAbs)
        {
            for (int i = 0; i < ring.VertexCount; ++i) {
                Vector2d v = ring[i];
                if (!ClipperFrame.IsFinite(v.x) || !ClipperFrame.IsFinite(v.y))
                    return false;
                double m = Math.Max(Math.Abs(v.x), Math.Abs(v.y));
                if (m > maxAbs)
                    maxAbs = m;
            }
            return true;
        }

        private static void EnsureCanonicalOrientation(GeneralPolygon2d poly)
        {
            if (poly.Outer.SignedArea < 0.0)
                poly.Outer.Reverse();
            for (int h = 0; h < poly.Holes.Count; ++h) {
                if (poly.Holes[h].SignedArea > 0.0)
                    poly.Holes[h].Reverse();
            }
        }

        private static GeneralPolygon2d ScalePolygon(GeneralPolygon2d src, int exp)
        {
            var gp = new GeneralPolygon2d(ScaleRing(src.Outer, exp));
            for (int h = 0; h < src.Holes.Count; ++h)
                gp.AddHole(ScaleRing(src.Holes[h], exp), bCheckContainment: false, bCheckOrientation: false);
            return gp;
        }

        private static Polygon2d ScaleRing(Polygon2d ring, int exp)
        {
            var pts = new Vector2d[ring.VertexCount];
            for (int i = 0; i < pts.Length; ++i) {
                Vector2d v = ring[i];
                pts[i] = new Vector2d(ScaleByPow2(v.x, exp), ScaleByPow2(v.y, exp));
            }
            return new Polygon2d(pts);
        }

        private static GeneralPolygon2d RotatePolygon(GeneralPolygon2d src, double c, double s)
        {
            var gp = new GeneralPolygon2d(RotateRing(src.Outer, c, s));
            for (int h = 0; h < src.Holes.Count; ++h)
                gp.AddHole(RotateRing(src.Holes[h], c, s), bCheckContainment: false, bCheckOrientation: false);
            return gp;
        }

        private static Polygon2d RotateRing(Polygon2d ring, double c, double s)
        {
            var pts = new Vector2d[ring.VertexCount];
            for (int i = 0; i < pts.Length; ++i) {
                Vector2d v = ring[i];
                pts[i] = new Vector2d(c * v.x - s * v.y, s * v.x + c * v.y);
            }
            return new Polygon2d(pts);
        }

        private static List<GeneralPolygon2d> TranslatePolygons(List<GeneralPolygon2d> src, Vector2d offset)
        {
            var list = new List<GeneralPolygon2d>(src.Count);
            for (int i = 0; i < src.Count; ++i)
                list.Add(TranslatePolygon(src[i], offset));
            return list;
        }

        private static GeneralPolygon2d TranslatePolygon(GeneralPolygon2d src, Vector2d offset)
        {
            var gp = new GeneralPolygon2d(TranslateRing(src.Outer, offset));
            for (int h = 0; h < src.Holes.Count; ++h)
                gp.AddHole(TranslateRing(src.Holes[h], offset), bCheckContainment: false, bCheckOrientation: false);
            return gp;
        }

        private static Polygon2d TranslateRing(Polygon2d ring, Vector2d offset)
        {
            var pts = new Vector2d[ring.VertexCount];
            for (int i = 0; i < pts.Length; ++i)
                pts[i] = ring[i] + offset;
            return new Polygon2d(pts);
        }

        private static AxisAlignedBox2d ComputeBounds(List<GeneralPolygon2d> polys)
        {
            AxisAlignedBox2d box = AxisAlignedBox2d.Empty;
            for (int i = 0; i < polys.Count; ++i)
                box.Contain(polys[i].Bounds);
            return box;
        }

        private static int FloorLog2(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int be = (int)((bits >> 52) & 0x7FF);
            if (be != 0)
                return be - 1023;
            long m = bits & 0xFFFFFFFFFFFFFL;
            int len = 0;
            while (m != 0) { ++len; m >>= 1; }
            return len - 1075;
        }

        private static double ScaleByPow2(double v, int exp)
        {
            if (v == 0.0 || exp == 0)
                return v;
            while (exp > 1023) {
                v *= ClipperFrame.PowerOfTwo(1023);
                exp -= 1023;
            }
            while (exp < -1022) {
                v *= ClipperFrame.PowerOfTwo(-1022);
                exp += 1022;
            }
            return v * ClipperFrame.PowerOfTwo(exp);
        }

        private static double ScaleAreaByPow2(double areaS, int exp)
        {
            if (areaS == 0.0 || exp == 0)
                return areaS;
            double v = areaS;
            int e = exp;
            while (e > 511) {
                v *= ClipperFrame.PowerOfTwo(1022);
                e -= 511;
            }
            while (e < -511) {
                v *= ClipperFrame.PowerOfTwo(-1022);
                e += 511;
            }
            return v * ClipperFrame.PowerOfTwo(2 * e);
        }

        private static Nesting2dResult Fail(Nesting2dStatus status, string error)
        {
            return new Nesting2dResult {
                Status = status,
                Error = error
            };
        }
    }
}
