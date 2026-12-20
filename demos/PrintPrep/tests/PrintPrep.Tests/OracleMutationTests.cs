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
}
