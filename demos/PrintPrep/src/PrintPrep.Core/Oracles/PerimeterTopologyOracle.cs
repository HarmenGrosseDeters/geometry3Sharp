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

    /// <summary>
    /// Returns true if two distinct rings cross, overlap collinearly, form a T-junction,
    /// interleave at a shared vertex, or (when <paramref name="allowPinchVertex"/> is false)
    /// touch at a shared vertex.
    /// </summary>
    public static bool RingsHaveForbiddenIntersection(Polygon2d r1, Polygon2d r2, bool allowPinchVertex)
    {
        AxisAlignedBox2d b1 = r1.Bounds;
        AxisAlignedBox2d b2 = r2.Bounds;
        if (b1.Max.x < b2.Min.x || b2.Max.x < b1.Min.x || b1.Max.y < b2.Min.y || b2.Max.y < b1.Min.y)
            return false;

        int n1 = r1.VertexCount, n2 = r2.VertexCount;
        var checkedShared = new HashSet<(int, int)>();

        for (int i = 0; i < n1; i++)
        {
            Vector2d a = r1[i], b = r1[(i + 1) % n1];
            for (int j = 0; j < n2; j++)
            {
                Vector2d c = r2[j], d = r2[(j + 1) % n2];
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
                if (checkedShared.Add((iV, jV)) && InterleavesAtSharedVertex(r1, iV, r2, jV))
                    return true;
            }
        }
        return false;
    }

    private static bool InterleavesAtSharedVertex(Polygon2d r1, int iV, Polygon2d r2, int jV)
    {
        int n1 = r1.VertexCount, n2 = r2.VertexCount;
        Vector2d v = r1[iV];
        Vector2d aPrev = r1[(iV - 1 + n1) % n1];
        Vector2d aNext = r1[(iV + 1) % n1];
        Vector2d bPrev = r2[(jV - 1 + n2) % n2];
        Vector2d bNext = r2[(jV + 1) % n2];

        // Reject if any ray of r2 shares direction with either ray of r1 (overlapping edge prefix).
        if (SameRayDirection(v, aPrev, bPrev) || SameRayDirection(v, aPrev, bNext)
            || SameRayDirection(v, aNext, bPrev) || SameRayDirection(v, aNext, bNext))
            return true;

        bool inPrev = InOpenCCWSector(v, aPrev, aNext, bPrev);
        bool inNext = InOpenCCWSector(v, aPrev, aNext, bNext);
        return inPrev != inNext;
    }

    private static bool SameRayDirection(Vector2d origin, Vector2d p, Vector2d q)
    {
        if (Orient2d(origin, p, q) != 0)
            return false;
        BigRational ux = BigRational.FromDouble(p.x) - BigRational.FromDouble(origin.x);
        BigRational uy = BigRational.FromDouble(p.y) - BigRational.FromDouble(origin.y);
        BigRational vx = BigRational.FromDouble(q.x) - BigRational.FromDouble(origin.x);
        BigRational vy = BigRational.FromDouble(q.y) - BigRational.FromDouble(origin.y);
        return (ux * vx + uy * vy).Sign > 0;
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
    {
        int n = ring.VertexCount;
        bool inside = false;
        BigRational px = BigRational.FromDouble(p.x);
        BigRational py = BigRational.FromDouble(p.y);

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

    public static bool PointInGeneralPolygon(Vector2d p, GeneralPolygon2d poly)
    {
        if (!PointStrictlyInRing(p, poly.Outer))
            return false;
        foreach (Polygon2d hole in poly.Holes)
        {
            if (PointStrictlyInRing(p, hole))
                return false;
        }
        return true;
    }

    public static PerimeterCheckResult ValidateNestedLevels(IReadOnlyList<IReadOnlyList<GeneralPolygon2d>> levels)
    {
        var allRings = new List<(int level, Polygon2d ring)>();
        BigRational? prevTotalArea = null;

        for (int lvl = 0; lvl < levels.Count; lvl++)
        {
            var polys = levels[lvl];
            BigRational totalArea = BigRational.Zero;

            foreach (GeneralPolygon2d gp in polys)
            {
                if (HasSelfIntersection(gp.Outer))
                    return new PerimeterCheckResult(false, $"Level {lvl}: outer ring self-intersects");

                BigRational outerArea = ExactSliceAreaOracle.ComputeRingSignedArea(gp.Outer);
                if (outerArea <= BigRational.Zero)
                    return new PerimeterCheckResult(false, $"Level {lvl}: outer ring is not CCW (area={outerArea.ToDouble():R})");

                allRings.Add((lvl, gp.Outer));
                totalArea += outerArea;

                foreach (Polygon2d hole in gp.Holes)
                {
                    if (HasSelfIntersection(hole))
                        return new PerimeterCheckResult(false, $"Level {lvl}: hole ring self-intersects");

                    BigRational holeArea = ExactSliceAreaOracle.ComputeRingSignedArea(hole);
                    if (holeArea >= BigRational.Zero)
                        return new PerimeterCheckResult(false, $"Level {lvl}: hole ring is not CW (area={holeArea.ToDouble():R})");

                    if (!PointStrictlyInRing(hole[0], gp.Outer))
                        return new PerimeterCheckResult(false, $"Level {lvl}: hole vertex not inside its outer ring");

                    allRings.Add((lvl, hole));
                    totalArea += holeArea;
                }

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

            if (prevTotalArea.HasValue && totalArea >= prevTotalArea.Value && polys.Count > 0)
                return new PerimeterCheckResult(false, $"Level {lvl}: area did not strictly decrease");
            prevTotalArea = totalArea;
        }

        // Check zero pairwise crossings across all rings of all levels.
        // Same-level rings may kiss at a non-interleaving shared pinch vertex (valid OGC boundary touch).
        for (int i = 0; i < allRings.Count; i++)
        {
            for (int j = i + 1; j < allRings.Count; j++)
            {
                bool sameLevel = allRings[i].level == allRings[j].level;
                if (RingsHaveForbiddenIntersection(allRings[i].ring, allRings[j].ring, allowPinchVertex: sameLevel))
                    return new PerimeterCheckResult(false, $"Crossings between level {allRings[i].level} and level {allRings[j].level}");
            }
        }

        return new PerimeterCheckResult(true, "");
    }
}
