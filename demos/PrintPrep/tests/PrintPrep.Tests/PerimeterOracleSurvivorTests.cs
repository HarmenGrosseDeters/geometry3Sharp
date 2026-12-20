using System.Reflection;
using g3;
using PrintPrep.Core.Oracles;
using Xunit;

namespace PrintPrep.Tests;

/// <summary>
/// Hand-mutant killers for <see cref="PerimeterTopologyOracle"/> (review of #3114: each test names the mutant it kills).
/// The private predicates are called by reflection so a failure names the predicate, not the big oracle test.
/// </summary>
public sealed class PerimeterOracleSurvivorTests
{
    const BindingFlags NonPublicStatic = BindingFlags.NonPublic | BindingFlags.Static;

    static Vector2d V(double x, double y) => new Vector2d(x, y);

    static Polygon2d Ring(params (double x, double y)[] pts) => new Polygon2d(pts.Select(t => new Vector2d(t.x, t.y)));

    static bool InOpenCCWSector(Vector2d v, Vector2d u, Vector2d w, Vector2d p)
        => (bool)typeof(PerimeterTopologyOracle).GetMethod("InOpenCCWSector", NonPublicStatic)!.Invoke(null, new object[] { v, u, w, p })!;

    static bool SameRayDirection(Vector2d origin, Vector2d p, Vector2d q)
        => (bool)typeof(PerimeterTopologyOracle).GetMethod("SameRayDirection", NonPublicStatic)!.Invoke(null, new object[] { origin, p, q })!;

    // PinchRelation is a private enum: Unoriented = 0, ExteriorToExterior = 1, HoleInOuter = 2 (checked below).
    static bool ForbiddenAtSharedVertex(Polygon2d r1, int iV, Polygon2d r2, int jV, string relation, bool r1Ccw, bool r2Ccw)
    {
        Type enumType = typeof(PerimeterTopologyOracle).GetNestedType("PinchRelation", BindingFlags.NonPublic)!;
        object rel = Enum.Parse(enumType, relation);
        return (bool)typeof(PerimeterTopologyOracle).GetMethod("ForbiddenAtSharedVertex", NonPublicStatic)!
            .Invoke(null, new object[] { r1, iV, r2, jV, rel, r1Ccw, r2Ccw })!;
    }

    [Fact]
    public void InOpenCCWSector_Convex_RequiresBothSides() // kills convex `&&` -> `||`
    {
        Vector2d o = V(0, 0), u = V(1, 0), w = V(0, 1);
        Assert.True(InOpenCCWSector(o, u, w, V(1, 1)));
        Assert.False(InOpenCCWSector(o, u, w, V(1, -1))); // left of nothing: only oPw > 0
        Assert.False(InOpenCCWSector(o, u, w, V(-1, 1))); // only oUp > 0
        Assert.False(InOpenCCWSector(o, u, w, V(2, 0)));  // on the boundary ray: open sector
    }

    [Fact]
    public void InOpenCCWSector_Reflex_AcceptsEitherSide() // kills reflex `||` -> `&&`
    {
        Vector2d o = V(0, 0), u = V(0, 1), w = V(1, 0);
        Assert.True(InOpenCCWSector(o, u, w, V(-1, 1)));  // only oUp > 0
        Assert.True(InOpenCCWSector(o, u, w, V(1, -1)));  // only oPw > 0
        Assert.True(InOpenCCWSector(o, u, w, V(-1, -1)));
        Assert.False(InOpenCCWSector(o, u, w, V(1, 1)));  // inside the 90 degree gap
    }

    [Fact]
    public void InOpenCCWSector_StraightAngle_IsLeftHalfPlane() // kills straight `oUp > 0` -> `< 0`
    {
        Vector2d o = V(0, 0), u = V(1, 0), w = V(-1, 0);
        Assert.True(InOpenCCWSector(o, u, w, V(0, 1)));
        Assert.False(InOpenCCWSector(o, u, w, V(0, -1)));
        Assert.False(InOpenCCWSector(o, u, w, V(2, 0)));
    }

    [Fact]
    public void SameRayDirection_IsDirectionNotJustCollinear() // pins the helper (the prefix check in ForbiddenAtSharedVertex is not redundant: see SharedEdgeSubdividedByStraightVertex_IsRejected)
    {
        Vector2d o = V(0, 0);
        Assert.True(SameRayDirection(o, V(1, 0), V(2, 0)));
        Assert.False(SameRayDirection(o, V(1, 0), V(-2, 0)));
        Assert.True(SameRayDirection(o, V(0, 1), V(0, 3)));
        Assert.False(SameRayDirection(o, V(0, 1), V(0, -3)));
        Assert.True(SameRayDirection(o, V(-1, -1), V(-3, -3)));
        Assert.False(SameRayDirection(o, V(1, 0), V(1, 1)));
        Assert.False(SameRayDirection(o, V(0, 0), V(1, 0)));
    }

    [Fact]
    public void SharedEdgeSubdividedByStraightVertex_IsRejected() // kills removal of the SameRayDirection prefix check
    {
        var square = Ring((0, 0), (10, 0), (10, 10), (0, 10));
        // Covers the square's whole bottom edge, split at (5,0) by a 180 degree vertex: every intersecting edge pair shares
        // exactly one endpoint (no T-junction) and the other ray lies outside the square's open sector, so only the
        // overlapping-prefix check rejects it on the Unoriented path.
        var tri = Ring((0, 0), (5, 0), (10, 0), (5, 5));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(square, tri, allowPinchVertex: true));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(tri, square, allowPinchVertex: true));
    }

    [Fact]
    public void ZeroLengthEdge_IsRejectedEvenAwayFromTheOtherRing() // kills removal of either zero-length-edge guard in the loop
    {
        var square = Ring((0, 0), (10, 0), (10, 10), (0, 10));
        var kiss = Ring((0, 0), (-10, 0), (-10, -10));
        Assert.False(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(square, kiss, allowPinchVertex: true));
        // A repeated vertex far from the touching corner: no other edge pair is forbidden, only the guard rejects it.
        var squareDup = Ring((0, 0), (10, 0), (10, 10), (10, 10), (0, 10));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(squareDup, kiss, allowPinchVertex: true));
        var kissDup = Ring((0, 0), (-10, 0), (-10, -10), (-10, -10));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(square, kissDup, allowPinchVertex: true));
    }

    [Fact]
    public void SiblingPolygons_NestedEitherWay_AreRejected() // kills reducing the sibling-overlap check to one direction
    {
        var big = new GeneralPolygon2d(Ring((0, 0), (10, 0), (10, 10), (0, 10)));
        var small = new GeneralPolygon2d(Ring((3, 3), (6, 3), (6, 6), (3, 6)));
        var r1 = PerimeterTopologyOracle.ValidateNestedLevels(new IReadOnlyList<GeneralPolygon2d>[] { new[] { big, small } });
        var r2 = PerimeterTopologyOracle.ValidateNestedLevels(new IReadOnlyList<GeneralPolygon2d>[] { new[] { small, big } });
        Assert.False(r1.Ok);
        Assert.False(r2.Ok);
        Assert.Contains("sibling outer rings overlap", r1.Reason);
        Assert.Contains("sibling outer rings overlap", r2.Reason);
    }

    [Fact]
    public void PinchRelationEnum_HasExpectedMembers()
    {
        Type enumType = typeof(PerimeterTopologyOracle).GetNestedType("PinchRelation", BindingFlags.NonPublic)!;
        Assert.Equal(new[] { "Unoriented", "ExteriorToExterior", "HoleInOuter" }, Enum.GetNames(enumType));
    }

    [Fact]
    public void IsolatedInterleave_AtSharedVertex_IsRejected() // kills `return inPrev != inNext` -> `return false`
    {
        // r2 enters the square's corner sector along the diagonal and leaves outside it: a pure interleave at (0,0),
        // and again at (10,10); no proper crossing and no T-junction.
        var square = Ring((0, 0), (10, 0), (10, 10), (0, 10));
        var tri = Ring((0, 0), (10, 10), (11, -3));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(square, tri, allowPinchVertex: true));
        // The vertex predicate alone, Unoriented branch (square vertex 0 = tri vertex 0).
        Assert.True(ForbiddenAtSharedVertex(square, 0, tri, 0, "Unoriented", true, true));
        // Same corner, but r2 entirely outside the square's sector: a legal kiss.
        var kiss = Ring((0, 0), (-10, 0), (-10, -10));
        Assert.False(ForbiddenAtSharedVertex(square, 0, kiss, 0, "Unoriented", true, true));
        Assert.False(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(square, kiss, allowPinchVertex: true));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(square, kiss, allowPinchVertex: false));
    }

    [Fact]
    public void TJunction_WithAllowedPinch_IsRejected() // kills `matches != 1` -> `matches > 1`
    {
        var square = Ring((0, 0), (10, 0), (10, 10), (0, 10));
        var tj = Ring((5, 0), (8, -5), (2, -5)); // vertex in the interior of the square's bottom edge
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(square, tj, allowPinchVertex: true));
        // Every rotation, orientation and side of the touching triangle, at several positions on the edge.
        foreach (double tx in new[] { 3.0, 5.0, 7.0 })
            foreach (double side in new[] { -1.0, 1.0 }) {
                var pts = new[] { (tx, 0.0), (tx + 3, side * 5), (tx - 2.5, side * 4) };
                for (int rot = 0; rot < 3; ++rot)
                    foreach (bool reverse in new[] { false, true }) {
                        var seq = Enumerable.Range(0, 3).Select(k => pts[(k + rot) % 3]).ToArray();
                        if (reverse) Array.Reverse(seq);
                        var ring = Ring(seq);
                        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(square, ring, allowPinchVertex: true),
                            $"tx={tx} side={side} rot={rot} reverse={reverse}");
                        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(ring, square, allowPinchVertex: true),
                            $"swapped tx={tx} side={side} rot={rot} reverse={reverse}");
                    }
            }
        // Two shared endpoints (duplicate edge) is rejected as well.
        var dup = Ring((0, 0), (10, 0), (5, -5));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(square, dup, allowPinchVertex: true));
    }

    [Fact]
    public void SiblingOuter_InsideOtherSector_IsRejectedByTheReverseCheck() // kills the final r1-in-r2-exterior check
    {
        // r2 (CCW) has a reflex corner at the origin whose interior covers everything but quadrant III.
        // r1 (CCW) is the unit-square corner in quadrant I, i.e. inside r2. r2's rays lie in r1's exterior
        // (the first test passes), only the check that r1's rays lie in r2's exterior can reject it.
        var r2 = Ring((-5, 0), (0, 0), (0, -5), (5, -5), (5, 5), (-5, 5));
        Assert.True(r2.SignedArea > 0);
        var r1 = Ring((0, 0), (2, 0), (2, 2), (0, 2));
        Assert.True(ForbiddenAtSharedVertex(r1, 0, r2, 1, "ExteriorToExterior", true, true));
        // Mirror: swapping the roles must reject too.
        Assert.True(ForbiddenAtSharedVertex(r2, 1, r1, 0, "ExteriorToExterior", true, true));
        // Disjoint kiss (r1 in quadrant III, outside r2) is legal in both directions.
        var r3 = Ring((0, 0), (-2, -1), (-1, -2)); // strictly inside quadrant III, no shared ray directions
        Assert.True(r3.SignedArea > 0);
        const int v3 = 0;
        Assert.False(ForbiddenAtSharedVertex(r3, v3, r2, 1, "ExteriorToExterior", true, true));
        Assert.False(ForbiddenAtSharedVertex(r2, 1, r3, v3, "ExteriorToExterior", true, true));
    }

    [Fact]
    public void HoleInOuter_RejectsHoleRayLeavingTheOuterSector() // pins both rays of the hole in the outer's interior sector
    {
        var outer = Ring((0, 0), (10, 0), (10, 10), (0, 10));
        // CW hole whose corner at the origin has one ray inside the outer's quadrant and one outside it.
        var hole = Ring((0, 0), (-4, 1), (4, 4));
        Assert.True(hole.SignedArea < 0);
        Assert.True(ForbiddenAtSharedVertex(outer, 0, hole, 0, "HoleInOuter", true, false));
        // A hole with both rays inside the corner sector and the outer's rays in the hole's exterior is legal.
        var okHole = Ring((0, 0), (3, 6), (6, 3)); // CW
        Assert.True(okHole.SignedArea < 0);
        Assert.False(ForbiddenAtSharedVertex(outer, 0, okHole, 0, "HoleInOuter", true, false));
    }
}
