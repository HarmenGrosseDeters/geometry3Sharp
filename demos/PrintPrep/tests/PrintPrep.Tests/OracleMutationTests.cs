using g3;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Oracles;
using Xunit;

namespace PrintPrep.Tests;

/// <summary>
/// Mutation tests confirming every independent oracle catches deliberate faults
/// before blaming any library operation on real Thingi10K data.
/// </summary>
public sealed class OracleMutationTests
{
    [Fact]
    public void ExactVolumeOracle_DetectsPerturbedVertex()
    {
        DMesh3 cube = CanaryGenerators.CreateCube(10.0);
        BigRational expected = ExactVolumeOracle.ComputeSignedVolume(cube);
        Assert.Equal(BigRational.FromDouble(1000.0), expected);

        Vector3d v = cube.GetVertex(1);
        cube.SetVertex(1, new Vector3d(v.x + 1e-6, v.y, v.z));
        BigRational mutated = ExactVolumeOracle.ComputeSignedVolume(cube);
        Assert.NotEqual(expected, mutated);
        Assert.True(ExactVolumeOracle.RelativeError(mutated, expected) > 1e-9);
    }

    [Fact]
    public void ExactVolumeAndCleanlinessOracles_DetectFlippedTriangle()
    {
        DMesh3 cube = CanaryGenerators.CreateCube(10.0);
        BigRational expected = ExactVolumeOracle.ComputeSignedVolume(cube);

        // Triangle 2 lies on z = 10 (nonzero signed tetrahedron volume relative to origin).
        Index3i t = cube.GetTriangle(2);
        cube.SetTriangle(2, new Index3i(t.a, t.c, t.b));

        Assert.False(MeshCleanlinessOracle.Check(cube).Clean);
        Assert.NotEqual(expected, ExactVolumeOracle.ComputeSignedVolume(cube));
    }

    [Fact]
    public void CleanlinessOracle_DetectsOpenMeshAndSelfIntersection()
    {
        DMesh3 open = CanaryGenerators.CreateCube(10.0);
        open.RemoveTriangle(0);
        Assert.False(MeshCleanlinessOracle.Check(open).Clean);

        DMesh3 overlapping = CanaryGenerators.CreateCube(10.0);
        DMesh3 shifted = CanaryGenerators.CreateCube(10.0);
        foreach (int vid in shifted.VertexIndices())
            shifted.SetVertex(vid, shifted.GetVertex(vid) + new Vector3d(5, 5, 5));

        var map = new Dictionary<int, int>();
        foreach (int vid in shifted.VertexIndices())
            map[vid] = overlapping.AppendVertex(shifted.GetVertex(vid));
        foreach (int tid in shifted.TriangleIndices())
        {
            Index3i t = shifted.GetTriangle(tid);
            overlapping.AppendTriangle(map[t.a], map[t.b], map[t.c]);
        }

        CleanlinessCheckResult res = MeshCleanlinessOracle.Check(overlapping);
        Assert.False(res.Clean);
        Assert.Contains("self-intersection", res.Reason, StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public void ExactSliceAreaOracle_FlagsGrazingPlaneAndDetectsPerturbation()
    {
        DMesh3 cube = CanaryGenerators.CreateCube(10.0);
        ExactSliceAreaResult grazing = ExactSliceAreaOracle.ComputeHorizontalSliceArea(cube, 0.0);
        Assert.True(grazing.IsGrazing);
        Assert.True(grazing.OnPlaneVertices > 0);

        ExactSliceAreaResult clean = ExactSliceAreaOracle.ComputeHorizontalSliceArea(cube, 5.0);
        Assert.False(clean.IsGrazing);
        Assert.Equal(BigRational.FromDouble(100.0), clean.ExactArea);

        // Perturb one top corner horizontally -> non-uniform slice area at z = 5.0.
        cube.SetVertex(5, new Vector3d(12.0, 0.0, 10.0));
        ExactSliceAreaResult mutated = ExactSliceAreaOracle.ComputeHorizontalSliceArea(cube, 5.0);
        Assert.NotEqual(clean.ExactArea, mutated.ExactArea);
    }

    [Fact]
    public void PerimeterOracle_DetectsSelfIntersectionCrossingWindingAndUnnestedRing()
    {
        static Polygon2d Square(double min, double max, bool ccw)
        {
            var pts = ccw
                ? new[] { new Vector2d(min, min), new Vector2d(max, min), new Vector2d(max, max), new Vector2d(min, max) }
                : new[] { new Vector2d(min, min), new Vector2d(min, max), new Vector2d(max, max), new Vector2d(max, min) };
            return new Polygon2d(pts);
        }

        // Valid baseline: two nested squares.
        var outer = new GeneralPolygon2d(Square(0, 10, true));
        var inner = new GeneralPolygon2d(Square(1, 9, true));
        Assert.True(PerimeterTopologyOracle.ValidateNestedLevels([ [outer], [inner] ]).Ok);

        // Bow-tie self-intersection.
        var bowtie = new Polygon2d([new Vector2d(0, 0), new Vector2d(10, 10), new Vector2d(10, 0), new Vector2d(0, 10)]);
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([ [new GeneralPolygon2d(bowtie)] ]).Ok);

        // Wrong winding (CW outer).
        var cwOuter = new GeneralPolygon2d(Square(0, 10, false));
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([ [cwOuter] ]).Ok);

        // Crossed perimeter levels.
        var crossing = new GeneralPolygon2d(Square(2, 12, true));
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([ [outer], [crossing] ]).Ok);

        // Unnested smaller ring outside parent.
        var outside = new GeneralPolygon2d(Square(20, 22, true));
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([ [outer], [outside] ]).Ok);
    }

    [Fact]
    public void ScaleInvarianceOracle_DetectsOneUlpDifference()
    {
        var baseRing = new Polygon2d([new Vector2d(1.0, 2.0), new Vector2d(3.0, 2.0), new Vector2d(2.0, 4.0)]);
        double scaledX = Math.ScaleB(1.0, 3);
        double perturbedX = Math.BitIncrement(scaledX);
        var scaledRing = new Polygon2d([
            new Vector2d(perturbedX, Math.ScaleB(2.0, 3)),
            new Vector2d(Math.ScaleB(3.0, 3), Math.ScaleB(2.0, 3)),
            new Vector2d(Math.ScaleB(2.0, 3), Math.ScaleB(4.0, 3))
        ]);

        BitIdentityResult cmp = ScaleInvarianceOracle.CompareUnscaledRings([baseRing], [scaledRing], 3);
        Assert.False(cmp.Identical);
    }

    [Fact]
    public void PerimeterOracle_HandlesSameLevelPinchVerticesAndRejectsForbiddenTouches()
    {
        static Polygon2d Poly(bool ccw, params (double x, double y)[] pts)
        {
            var p = new Polygon2d(pts.Select(t => new Vector2d(t.x, t.y)));
            if ((p.SignedArea > 0) != ccw)
                p.Reverse();
            return p;
        }

        // Valid same-level pinch: two CW holes inside one CCW outer meeting at (5, 5) without interleaving.
        var outer = Poly(true, (0, 0), (10, 0), (10, 10), (0, 10));
        var h1 = Poly(false, (2, 2), (5, 2), (5, 5), (2, 5));
        var h2 = Poly(false, (5, 5), (8, 5), (8, 8), (5, 8));
        var gpPinch = new GeneralPolygon2d(outer);
        gpPinch.AddHole(h1);
        gpPinch.AddHole(h2, bCheckContainment: false);
        Assert.True(PerimeterTopologyOracle.ValidateNestedLevels([[gpPinch]]).Ok);

        // Same-level valid collinear opposite-direction kiss at (5, 5) -> (5, 2) vs (5, 8) along x = 5.
        Assert.False(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(h1, h2, allowPinchVertex: true));

        // Cross-level touch at shared vertex (5, 5) must still fail.
        var lvl0 = new GeneralPolygon2d(Poly(true, (0, 0), (10, 0), (10, 10), (0, 10)));
        var lvl1Touch = new GeneralPolygon2d(Poly(true, (0, 0), (8, 1), (8, 8), (1, 8)));
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([[lvl0], [lvl1Touch]]).Ok);

        // Interleaving crossing at a shared vertex (5, 5): rays of b alternate across a's sector.
        var a = Poly(true, (0, 0), (5, 5), (0, 10));
        var b = Poly(true, (5, 5), (-2, 5), (8, 2));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(a, b, allowPinchVertex: true));

        // T-junction (vertex of d lies strictly inside edge of c).
        var c = Poly(true, (0, 0), (10, 0), (10, 10), (0, 10));
        var d = Poly(true, (10, 5), (15, 2), (15, 8));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(c, d, allowPinchVertex: true));

        // Collinear overlapping edge prefix from shared vertex (5, 5).
        var e = Poly(true, (5, 5), (10, 5), (10, 10), (5, 10));
        var f = Poly(true, (5, 5), (8, 5), (8, 2), (5, 2));
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(e, f, allowPinchVertex: true));

        // F1: Nested CW holes kissing at shared corner (2, 2) must be rejected (double-subtracted area).
        var outer10 = Poly(true, (0, 0), (10, 0), (10, 10), (0, 10));
        var hOuter = Poly(false, (2, 2), (2, 8), (8, 8), (8, 2));
        var h2Inside = Poly(false, (2, 2), (3, 5), (5, 5), (5, 3));
        var gpNestedHoles = new GeneralPolygon2d(outer10);
        gpNestedHoles.AddHole(hOuter);
        gpNestedHoles.AddHole(h2Inside, bCheckContainment: false);
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([[gpNestedHoles]]).Ok);

        // F1: Nested CCW outers on level 0 kissing at (0, 0) must be rejected.
        var o1 = new GeneralPolygon2d(Poly(true, (0, 0), (10, 0), (10, 10), (0, 10)));
        var o2Inside = new GeneralPolygon2d(Poly(true, (0, 0), (6, 1), (6, 6), (1, 6)));
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([[o1, o2Inside]]).Ok);

        // F1: Disjoint nested CW hole strictly inside another CW hole must also be rejected.
        var h2DisjointInside = Poly(false, (3, 3), (3, 6), (6, 6), (6, 3));
        var gpDisjointNestedHoles = new GeneralPolygon2d(outer10);
        gpDisjointNestedHoles.AddHole(hOuter);
        gpDisjointNestedHoles.AddHole(h2DisjointInside, bCheckContainment: false);
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([[gpDisjointNestedHoles]]).Ok);

        // Valid island strictly inside a donut hole on the same level (both disjoint and kissing hole corner).
        var gpDonut = new GeneralPolygon2d(outer10);
        gpDonut.AddHole(hOuter);
        var islandDisjoint = new GeneralPolygon2d(Poly(true, (4, 4), (6, 4), (6, 6), (4, 6)));
        Assert.True(PerimeterTopologyOracle.ValidateNestedLevels([[gpDonut, islandDisjoint]]).Ok);
        var islandKiss = new GeneralPolygon2d(Poly(true, (2, 2), (5, 3), (5, 5), (3, 5)));
        Assert.True(PerimeterTopologyOracle.ValidateNestedLevels([[gpDonut, islandKiss]]).Ok);

        // F2: Two CW holes kissing at TWO vertices (5, 3) and (5, 7) trap a disconnected interior island.
        var c1 = Poly(false, (2, 5), (5, 7), (4, 5), (5, 3));
        var c2 = Poly(false, (8, 5), (5, 3), (6, 5), (5, 7));
        var gpTwoPinchHoles = new GeneralPolygon2d(outer10);
        gpTwoPinchHoles.AddHole(c1);
        gpTwoPinchHoles.AddHole(c2, bCheckContainment: false);
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([[gpTwoPinchHoles]]).Ok);

        // F2: Hole touching its outer at TWO vertices (5, 0) and (5, 10) bisects the polygon interior.
        var oHex = Poly(true, (0, 0), (5, 0), (10, 0), (10, 10), (5, 10), (0, 10));
        var hSplit = Poly(false, (8, 5), (5, 0), (2, 5), (5, 10));
        var gpSplit = new GeneralPolygon2d(oHex);
        gpSplit.AddHole(hSplit, bCheckContainment: false);
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([[gpSplit]]).Ok);

        // F2: Valid 3-hole star meeting at a single shared vertex (5, 5) has no cycle and stays valid.
        var star1 = Poly(false, (5, 5), (2, 6), (2, 4));
        var star2 = Poly(false, (5, 5), (8, 4), (8, 6));
        var star3 = Poly(false, (5, 5), (4, 2), (6, 2));
        var gpStar = new GeneralPolygon2d(outer10);
        gpStar.AddHole(star1, bCheckContainment: false);
        gpStar.AddHole(star2, bCheckContainment: false);
        gpStar.AddHole(star3, bCheckContainment: false);
        Assert.True(PerimeterTopologyOracle.ValidateNestedLevels([[gpStar]]).Ok);

        // F2: Three holes forming a cycle of single-vertex touches trap a pocket -> rejected.
        var cyc1 = Poly(false, (2, 3), (5, 3), (4, 6));
        var cyc2 = Poly(false, (5, 3), (8, 3), (6, 6));
        var cyc3 = Poly(false, (4, 6), (6, 6), (5, 8));
        var gpCycle = new GeneralPolygon2d(outer10);
        gpCycle.AddHole(cyc1, bCheckContainment: false);
        gpCycle.AddHole(cyc2, bCheckContainment: false);
        gpCycle.AddHole(cyc3, bCheckContainment: false);
        Assert.False(PerimeterTopologyOracle.ValidateNestedLevels([[gpCycle]]).Ok);

        // F3: Valid single-pinch outer-hole touch at hole[0] must be accepted regardless of bottom vs top mirror.
        var hBot = Poly(false, (5, 0), (3, 4), (7, 4));
        var hTop = Poly(false, (5, 10), (7, 6), (3, 6));
        var gpBot = new GeneralPolygon2d(oHex);
        gpBot.AddHole(hBot, bCheckContainment: false);
        var gpTop = new GeneralPolygon2d(oHex);
        gpTop.AddHole(hTop, bCheckContainment: false);
        Assert.True(PerimeterTopologyOracle.ValidateNestedLevels([[gpBot]]).Ok);
        Assert.True(PerimeterTopologyOracle.ValidateNestedLevels([[gpTop]]).Ok);

        // Degenerate public-API guard: ring with < 3 vertices is rejected.
        var degen = new Polygon2d([new Vector2d(0, 0), new Vector2d(1, 0)]);
        Assert.True(PerimeterTopologyOracle.RingsHaveForbiddenIntersection(degen, outer10, allowPinchVertex: true));
    }
}
