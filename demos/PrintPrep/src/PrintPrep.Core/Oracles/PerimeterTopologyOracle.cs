using g3;

namespace PrintPrep.Core.Oracles;

public sealed record PerimeterCheckResult(bool Ok, string Reason);

/// <summary>
/// Independent exact 2D oracle checking ring simplicity, orientation, pairwise non-crossing,
/// and strict nesting of perimeter inset levels.
/// </summary>
public static class PerimeterTopologyOracle
{
    public static int Orient2d(Vector2d a, Vector2d b, Vector2d c)
    {
        BigRational ax = BigRational.FromDouble(a.x), ay = BigRational.FromDouble(a.y);
        BigRational bx = BigRational.FromDouble(b.x), by = BigRational.FromDouble(b.y);
        BigRational cx = BigRational.FromDouble(c.x), cy = BigRational.FromDouble(c.y);
        BigRational det = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        return det.Sign;
    }

    public static bool SegmentsIntersect(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
    {
        if (Math.Max(a.x, b.x) < Math.Min(c.x, d.x) || Math.Max(c.x, d.x) < Math.Min(a.x, b.x)
            || Math.Max(a.y, b.y) < Math.Min(c.y, d.y) || Math.Max(c.y, d.y) < Math.Min(a.y, b.y))
            return false;

        int o1 = Orient2d(a, b, c);
        int o2 = Orient2d(a, b, d);
        int o3 = Orient2d(c, d, a);
        int o4 = Orient2d(c, d, b);

        if (o1 != o2 && o3 != o4)
            return true;

        if (o1 == 0 && OnSegment(a, c, b)) return true;
        if (o2 == 0 && OnSegment(a, d, b)) return true;
        if (o3 == 0 && OnSegment(c, a, d)) return true;
        if (o4 == 0 && OnSegment(c, b, d)) return true;
        return false;
    }

    private static bool OnSegment(Vector2d a, Vector2d p, Vector2d b)
    {
        return Math.Min(a.x, b.x) <= p.x && p.x <= Math.Max(a.x, b.x)
            && Math.Min(a.y, b.y) <= p.y && p.y <= Math.Max(a.y, b.y);
    }

    public static bool HasSelfIntersection(Polygon2d ring)
    {
        int n = ring.VertexCount;
        if (n < 3)
            return true;

        for (int i = 0; i < n; i++)
        {
            Vector2d a = ring[i];
            Vector2d b = ring[(i + 1) % n];
            if (a.x == b.x && a.y == b.y)
                return true;

            for (int j = i + 2; j < n; j++)
            {
                if (i == 0 && j == n - 1)
                    continue;
                Vector2d c = ring[j];
                Vector2d d = ring[(j + 1) % n];
                if (SegmentsIntersect(a, b, c, d))
                    return true;
            }
        }
        return false;
    }

    public static bool RingsIntersect(Polygon2d r1, Polygon2d r2)
    {
        AxisAlignedBox2d b1 = r1.Bounds;
        AxisAlignedBox2d b2 = r2.Bounds;
        if (b1.Max.x < b2.Min.x || b2.Max.x < b1.Min.x || b1.Max.y < b2.Min.y || b2.Max.y < b1.Min.y)
            return false;

        int n1 = r1.VertexCount, n2 = r2.VertexCount;
        for (int i = 0; i < n1; i++)
        {
            Vector2d a = r1[i], b = r1[(i + 1) % n1];
            for (int j = 0; j < n2; j++)
            {
                Vector2d c = r2[j], d = r2[(j + 1) % n2];
                if (SegmentsIntersect(a, b, c, d))
                    return true;
            }
        }
        return false;
    }

    private enum PinchRelation
    {
        /// <summary>Unoriented pinch check (rejects interleaving and overlapping prefixes only).</summary>
        Unoriented,
        /// <summary>Sibling rings (outer-outer or hole-hole): each ring must lie strictly in the other's exterior sector.</summary>
        ExteriorToExterior,
        /// <summary>r1 is a CCW outer ring and r2 is a CW hole of r1: r2 must lie strictly in r1's interior sector and r1 in r2's exterior sector.</summary>
        HoleInOuter
    }

    /// <summary>
    /// Returns true if two distinct rings cross, overlap collinearly, form a T-junction,
    /// interleave at a shared vertex, or (when <paramref name="allowPinchVertex"/> is false)
    /// touch at a shared vertex.
    /// </summary>
    public static bool RingsHaveForbiddenIntersection(Polygon2d r1, Polygon2d r2, bool allowPinchVertex)
        => RingsHaveForbiddenIntersectionCore(r1, r2, allowPinchVertex, PinchRelation.Unoriented, r1IsCcw: false, r2IsCcw: false, sharedPinches: null);

    private static bool RingsHaveForbiddenIntersectionCore(
        Polygon2d r1,
        Polygon2d r2,
        bool allowPinchVertex,
        PinchRelation relation,
        bool r1IsCcw,
        bool r2IsCcw,
        List<Vector2d>? sharedPinches)
    {
        int n1 = r1.VertexCount, n2 = r2.VertexCount;
        if (n1 < 3 || n2 < 3)
            return true;

        AxisAlignedBox2d b1 = r1.Bounds;
        AxisAlignedBox2d b2 = r2.Bounds;
        if (b1.Max.x < b2.Min.x || b2.Max.x < b1.Min.x || b1.Max.y < b2.Min.y || b2.Max.y < b1.Min.y)
            return false;

        var checkedShared = new HashSet<(int, int)>();

        for (int i = 0; i < n1; i++)
        {
            Vector2d a = r1[i], b = r1[(i + 1) % n1];
            if (a.x == b.x && a.y == b.y)
                return true;
            for (int j = 0; j < n2; j++)
            {
                Vector2d c = r2[j], d = r2[(j + 1) % n2];
                if (c.x == d.x && c.y == d.y)
                    return true;
                if (!SegmentsIntersect(a, b, c, d))
                    continue;

                if (!allowPinchVertex)
                    return true;

                // Determine whether this intersection is purely a single shared endpoint.
                int o1 = Orient2d(a, b, c);
                int o2 = Orient2d(a, b, d);
                int o3 = Orient2d(c, d, a);
                int o4 = Orient2d(c, d, b);

                bool proper = o1 != 0 && o2 != 0 && o3 != 0 && o4 != 0 && o1 != o2 && o3 != o4;
                if (proper)
                    return true;

                bool ac = a.x == c.x && a.y == c.y;
                bool ad = a.x == d.x && a.y == d.y;
                bool bc = b.x == c.x && b.y == c.y;
                bool bd = b.x == d.x && b.y == d.y;
                int matches = (ac ? 1 : 0) + (ad ? 1 : 0) + (bc ? 1 : 0) + (bd ? 1 : 0);

                // Zero shared endpoints means a T-junction or collinear overlap; >1 means a shared/duplicate edge.
                if (matches != 1)
                    return true;

                int iV = (ac || ad) ? i : (i + 1) % n1;
                int jV = (ac || bc) ? j : (j + 1) % n2;
                if (checkedShared.Add((iV, jV)))
                {
                    if (ForbiddenAtSharedVertex(r1, iV, r2, jV, relation, r1IsCcw, r2IsCcw))
                        return true;
                    sharedPinches?.Add(r1[iV]);
                }
            }
        }
        return false;
    }

    private static bool ForbiddenAtSharedVertex(
        Polygon2d r1, int iV, Polygon2d r2, int jV,
        PinchRelation relation, bool r1IsCcw, bool r2IsCcw)
    {
        int n1 = r1.VertexCount, n2 = r2.VertexCount;
        Vector2d v = r1[iV];
        Vector2d aPrev = r1[(iV - 1 + n1) % n1];
        Vector2d aNext = r1[(iV + 1) % n1];
        Vector2d bPrev = r2[(jV - 1 + n2) % n2];
        Vector2d bNext = r2[(jV + 1) % n2];

        // Reject zero-length incident edges.
        if (SamePoint(aPrev, v) || SamePoint(aNext, v) || SamePoint(bPrev, v) || SamePoint(bNext, v))
            return true;

        // Reject if any ray of r2 shares direction with either ray of r1 (overlapping edge prefix).
        if (SameRayDirection(v, aPrev, bPrev) || SameRayDirection(v, aPrev, bNext)
            || SameRayDirection(v, aNext, bPrev) || SameRayDirection(v, aNext, bNext))
            return true;

        if (relation == PinchRelation.Unoriented)
        {
            bool inPrev = InOpenCCWSector(v, aPrev, aNext, bPrev);
            bool inNext = InOpenCCWSector(v, aPrev, aNext, bNext);
            return inPrev != inNext;
        }

        // For a CCW ring, the open interior sector is CCW from aNext to aPrev and exterior is CCW from aPrev to aNext.
        // For a CW ring, interior and exterior are swapped.
        bool r2InR1Desired = relation == PinchRelation.HoleInOuter
            ? InOpenInteriorSector(v, aPrev, aNext, r1IsCcw, bPrev) && InOpenInteriorSector(v, aPrev, aNext, r1IsCcw, bNext)
            : InOpenExteriorSector(v, aPrev, aNext, r1IsCcw, bPrev) && InOpenExteriorSector(v, aPrev, aNext, r1IsCcw, bNext);

        if (!r2InR1Desired)
            return true;

        // For both ExteriorToExterior and HoleInOuter, r1's boundary rays must lie strictly in r2's exterior sector.
        return !(InOpenExteriorSector(v, bPrev, bNext, r2IsCcw, aPrev) && InOpenExteriorSector(v, bPrev, bNext, r2IsCcw, aNext));
    }

    private static bool InOpenInteriorSector(Vector2d v, Vector2d prev, Vector2d next, bool isCcw, Vector2d p)
        => isCcw ? InOpenCCWSector(v, next, prev, p) : InOpenCCWSector(v, prev, next, p);

    private static bool InOpenExteriorSector(Vector2d v, Vector2d prev, Vector2d next, bool isCcw, Vector2d p)
        => isCcw ? InOpenCCWSector(v, prev, next, p) : InOpenCCWSector(v, next, prev, p);

    private static bool SamePoint(Vector2d a, Vector2d b) => a.x == b.x && a.y == b.y;

    private static bool SameRayDirection(Vector2d origin, Vector2d p, Vector2d q)
    {
        if (SamePoint(p, origin) || SamePoint(q, origin))
            return false;
        if (Orient2d(origin, p, q) != 0)
            return false;
        return p.x != origin.x
            ? p.x.CompareTo(origin.x) == q.x.CompareTo(origin.x)
            : p.y.CompareTo(origin.y) == q.y.CompareTo(origin.y);
    }

    private static bool InOpenCCWSector(Vector2d v, Vector2d u, Vector2d w, Vector2d p)
    {
        int turn = Orient2d(v, u, w);
        int oUp = Orient2d(v, u, p);
        int oPw = Orient2d(v, p, w);
        if (turn > 0)
            return oUp > 0 && oPw > 0;
        if (turn < 0)
            return oUp > 0 || oPw > 0;

        // Straight angle (180 degrees): open CCW half-plane lies to the left of origin -> u.
        return oUp > 0;
    }

    /// <summary>
    /// Exact ray-casting point-in-polygon check (strictly inside/outside for points not on boundary).
    /// </summary>
    public static bool PointStrictlyInRing(Vector2d p, Polygon2d ring)
        => PointStrictlyInRing(BigRational.FromDouble(p.x), BigRational.FromDouble(p.y), ring);

    private static bool PointStrictlyInRing(BigRational px, BigRational py, Polygon2d ring)
    {
        int n = ring.VertexCount;
        bool inside = false;

        for (int i = 0; i < n; i++)
        {
            Vector2d a = ring[i];
            Vector2d b = ring[(i + 1) % n];
            BigRational ay = BigRational.FromDouble(a.y);
            BigRational by = BigRational.FromDouble(b.y);

            bool aboveA = ay > py;
            bool aboveB = by > py;
            if (aboveA != aboveB)
            {
                BigRational ax = BigRational.FromDouble(a.x);
                BigRational bx = BigRational.FromDouble(b.x);
                BigRational xCross = ax + ((py - ay) * (bx - ax)) / (by - ay);
                if (xCross > px)
                    inside = !inside;
            }
        }
        return inside;
    }

    private static bool PointOnRingBoundary(Vector2d p, Polygon2d ring)
    {
        int n = ring.VertexCount;
        for (int i = 0; i < n; i++)
        {
            Vector2d a = ring[i];
            Vector2d b = ring[(i + 1) % n];
            if (Orient2d(a, b, p) == 0 && OnSegment(a, p, b))
                return true;
        }
        return false;
    }

    private static (BigRational x, BigRational y) FindPointOffBoundary(Polygon2d ring, Polygon2d boundary)
    {
        int n = ring.VertexCount;
        for (int i = 0; i < n; i++)
        {
            Vector2d v = ring[i];
            if (!PointOnRingBoundary(v, boundary))
                return (BigRational.FromDouble(v.x), BigRational.FromDouble(v.y));
        }

        // All vertices lie on boundary: fall back to the exact midpoint of edge 0.
        BigRational half = BigRational.FromDouble(0.5);
        BigRational mx = (BigRational.FromDouble(ring[0].x) + BigRational.FromDouble(ring[1].x)) * half;
        BigRational my = (BigRational.FromDouble(ring[0].y) + BigRational.FromDouble(ring[1].y)) * half;
        return (mx, my);
    }

    private static (BigRational x, BigRational y) FindPointOffPolygonBoundaries(Polygon2d ring, GeneralPolygon2d poly)
    {
        int n = ring.VertexCount;
        for (int i = 0; i < n; i++)
        {
            Vector2d v = ring[i];
            if (PointOnRingBoundary(v, poly.Outer))
                continue;
            bool onHole = false;
            foreach (Polygon2d h in poly.Holes)
            {
                if (PointOnRingBoundary(v, h))
                {
                    onHole = true;
                    break;
                }
            }
            if (!onHole)
                return (BigRational.FromDouble(v.x), BigRational.FromDouble(v.y));
        }

        BigRational half = BigRational.FromDouble(0.5);
        BigRational mx = (BigRational.FromDouble(ring[0].x) + BigRational.FromDouble(ring[1].x)) * half;
        BigRational my = (BigRational.FromDouble(ring[0].y) + BigRational.FromDouble(ring[1].y)) * half;
        return (mx, my);
    }

    public static bool PointInGeneralPolygon(Vector2d p, GeneralPolygon2d poly)
        => PointInGeneralPolygon(BigRational.FromDouble(p.x), BigRational.FromDouble(p.y), poly);

    private static bool PointInGeneralPolygon(BigRational px, BigRational py, GeneralPolygon2d poly)
    {
        if (!PointStrictlyInRing(px, py, poly.Outer))
            return false;
        foreach (Polygon2d hole in poly.Holes)
        {
            if (PointStrictlyInRing(px, py, hole))
                return false;
        }
        return true;
    }

    private static bool HasPinchCycle(int ringCount, HashSet<(int ringIdx, (double x, double y) v)> incidences)
    {
        if (incidences.Count == 0)
            return false;

        var pointIds = new Dictionary<(double x, double y), int>();
        var parent = new List<int>(ringCount + incidences.Count);
        for (int i = 0; i < ringCount; i++)
            parent.Add(i);

        int Find(int x)
        {
            while (parent[x] != x)
            {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        }

        foreach (var (ringIdx, v) in incidences)
        {
            if (!pointIds.TryGetValue(v, out int ptId))
            {
                ptId = parent.Count;
                parent.Add(ptId);
                pointIds[v] = ptId;
            }
            int ra = Find(ringIdx);
            int rb = Find(ptId);
            if (ra == rb)
                return true;
            parent[ra] = rb;
        }
        return false;
    }

    private static (double x, double y) NormalizePointKey(Vector2d v)
        => (v.x == 0.0 ? 0.0 : v.x, v.y == 0.0 ? 0.0 : v.y);

    private sealed record IndexedRing(int Level, int PolyId, bool IsOuter, Polygon2d Ring);

    public static PerimeterCheckResult ValidateNestedLevels(IReadOnlyList<IReadOnlyList<GeneralPolygon2d>> levels)
    {
        var allRings = new List<IndexedRing>();
        BigRational? prevTotalArea = null;
        int nextPolyId = 0;

        for (int lvl = 0; lvl < levels.Count; lvl++)
        {
            var polys = levels[lvl];
            BigRational totalArea = BigRational.Zero;

            foreach (GeneralPolygon2d gp in polys)
            {
                int polyId = nextPolyId++;
                if (HasSelfIntersection(gp.Outer))
                    return new PerimeterCheckResult(false, $"Level {lvl}: outer ring self-intersects");

                BigRational outerArea = ExactSliceAreaOracle.ComputeRingSignedArea(gp.Outer);
                if (outerArea <= BigRational.Zero)
                    return new PerimeterCheckResult(false, $"Level {lvl}: outer ring is not CCW (area={outerArea.ToDouble():R})");

                allRings.Add(new IndexedRing(lvl, polyId, IsOuter: true, gp.Outer));
                totalArea += outerArea;

                // Validate each hole and collect exact ring-vertex pinch incidences for this polygon.
                var polyIncidences = new HashSet<(int ringIdx, (double x, double y) v)>();
                var pinches = new List<Vector2d>();
                int holeCount = gp.Holes.Count;

                for (int hi = 0; hi < holeCount; hi++)
                {
                    Polygon2d hole = gp.Holes[hi];
                    if (HasSelfIntersection(hole))
                        return new PerimeterCheckResult(false, $"Level {lvl}: hole ring self-intersects");

                    BigRational holeArea = ExactSliceAreaOracle.ComputeRingSignedArea(hole);
                    if (holeArea >= BigRational.Zero)
                        return new PerimeterCheckResult(false, $"Level {lvl}: hole ring is not CW (area={holeArea.ToDouble():R})");

                    pinches.Clear();
                    if (RingsHaveForbiddenIntersectionCore(gp.Outer, hole, allowPinchVertex: true, PinchRelation.HoleInOuter, r1IsCcw: true, r2IsCcw: false, pinches))
                        return new PerimeterCheckResult(false, $"Level {lvl}: hole has forbidden intersection with its outer ring");
                    foreach (Vector2d pv in pinches)
                    {
                        var key = NormalizePointKey(pv);
                        polyIncidences.Add((0, key));
                        polyIncidences.Add((hi + 1, key));
                    }

                    // Test a point not lying on gp.Outer's boundary so valid single-pinch holes at hole[0] are order-independent.
                    var (hx, hy) = FindPointOffBoundary(hole, gp.Outer);
                    if (!PointStrictlyInRing(hx, hy, gp.Outer))
                        return new PerimeterCheckResult(false, $"Level {lvl}: hole vertex not inside its outer ring");

                    allRings.Add(new IndexedRing(lvl, polyId, IsOuter: false, hole));
                    totalArea += holeArea;
                }

                // Validate pairwise sibling holes inside the same polygon (disjoint interiors, no nested holes, acyclic pinch graph).
                for (int i = 0; i < holeCount; i++)
                {
                    for (int j = i + 1; j < holeCount; j++)
                    {
                        pinches.Clear();
                        if (RingsHaveForbiddenIntersectionCore(gp.Holes[i], gp.Holes[j], allowPinchVertex: true, PinchRelation.ExteriorToExterior, r1IsCcw: false, r2IsCcw: false, pinches))
                            return new PerimeterCheckResult(false, $"Level {lvl}: holes have forbidden intersection");
                        foreach (Vector2d pv in pinches)
                        {
                            var key = NormalizePointKey(pv);
                            polyIncidences.Add((i + 1, key));
                            polyIncidences.Add((j + 1, key));
                        }

                        var (pix, piy) = FindPointOffBoundary(gp.Holes[i], gp.Holes[j]);
                        var (pjx, pjy) = FindPointOffBoundary(gp.Holes[j], gp.Holes[i]);
                        if (PointStrictlyInRing(pix, piy, gp.Holes[j]) || PointStrictlyInRing(pjx, pjy, gp.Holes[i]))
                            return new PerimeterCheckResult(false, $"Level {lvl}: hole is nested inside another hole");
                    }
                }

                if (HasPinchCycle(1 + holeCount, polyIncidences))
                    return new PerimeterCheckResult(false, $"Level {lvl}: pinch vertices disconnect polygon interior");

                // Every level > 0 outer must lie strictly inside some parent GeneralPolygon2d from level - 1.
                if (lvl > 0)
                {
                    bool contained = false;
                    foreach (GeneralPolygon2d parent in levels[lvl - 1])
                    {
                        if (PointInGeneralPolygon(gp.Outer[0], parent))
                        {
                            contained = true;
                            break;
                        }
                    }
                    if (!contained)
                        return new PerimeterCheckResult(false, $"Level {lvl}: outer ring is not nested inside level {lvl - 1}");
                }
            }

            // Validate sibling polygons on the same level do not fill-overlap (islands strictly inside holes are allowed).
            for (int i = 0; i < polys.Count; i++)
            {
                for (int j = i + 1; j < polys.Count; j++)
                {
                    var (ix, iy) = FindPointOffPolygonBoundaries(polys[i].Outer, polys[j]);
                    var (jx, jy) = FindPointOffPolygonBoundaries(polys[j].Outer, polys[i]);
                    if (PointInGeneralPolygon(ix, iy, polys[j]) || PointInGeneralPolygon(jx, jy, polys[i]))
                        return new PerimeterCheckResult(false, $"Level {lvl}: sibling outer rings overlap");
                }
            }

            if (prevTotalArea.HasValue && totalArea >= prevTotalArea.Value && polys.Count > 0)
                return new PerimeterCheckResult(false, $"Level {lvl}: area did not strictly decrease");
            prevTotalArea = totalArea;
        }

        // Check zero pairwise crossings across all remaining ring pairs (cross-polygon and cross-level).
        for (int i = 0; i < allRings.Count; i++)
        {
            IndexedRing a = allRings[i];
            for (int j = i + 1; j < allRings.Count; j++)
            {
                IndexedRing b = allRings[j];
                bool sameLevel = a.Level == b.Level;
                if (sameLevel && a.PolyId == b.PolyId)
                    continue; // Already validated with oriented roles and pinch-cycle check above.

                PinchRelation rel = PinchRelation.Unoriented;
                if (sameLevel)
                {
                    if (a.IsOuter == b.IsOuter)
                    {
                        rel = PinchRelation.ExteriorToExterior;
                    }
                    else
                    {
                        // A CCW island of another polygon strictly inside a CW hole may kiss the hole from the hole's interior.
                        IndexedRing holeRing = a.IsOuter ? b : a;
                        IndexedRing outerRing = a.IsOuter ? a : b;
                        var (ox, oy) = FindPointOffBoundary(outerRing.Ring, holeRing.Ring);
                        bool islandInsideHole = PointStrictlyInRing(ox, oy, holeRing.Ring);
                        if (islandInsideHole)
                        {
                            if (RingsHaveForbiddenIntersectionCore(
                                    holeRing.Ring, outerRing.Ring,
                                    allowPinchVertex: true,
                                    relation: PinchRelation.HoleInOuter,
                                    r1IsCcw: false,
                                    r2IsCcw: true,
                                    sharedPinches: null))
                                return new PerimeterCheckResult(false, $"Crossings between level {a.Level} and level {b.Level}");
                            continue;
                        }
                        rel = PinchRelation.ExteriorToExterior;
                    }
                }

                if (RingsHaveForbiddenIntersectionCore(
                        a.Ring, b.Ring,
                        allowPinchVertex: sameLevel,
                        relation: rel,
                        r1IsCcw: a.IsOuter,
                        r2IsCcw: b.IsOuter,
                        sharedPinches: null))
                    return new PerimeterCheckResult(false, $"Crossings between level {a.Level} and level {b.Level}");
            }
        }

        return new PerimeterCheckResult(true, "");
    }
}
