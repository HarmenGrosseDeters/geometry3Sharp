using g3;
using PrintPrep.Core;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Probes;
using Xunit;

namespace PrintPrep.Tests;

public sealed class ThinDiagnosticsTests
{
    [Theory]
    [InlineData(100.0, 1.0)]   // plate: r = 1 (known), t = 0.02 * diagonal = 2.8 > r: thin
    [InlineData(0.0, 50.0)]    // cube 100: r = 50
    public void InscribedRadius_BracketsKnownValue(double plateScale, double rTrue)
    {
        DMesh3 m = CanaryGenerators.CreateCube(100.0);
        if (plateScale > 0)
            foreach (int vid in m.VertexIndices())
            {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(v.x, v.y, v.z * 0.02));
            }
        double d = m.CachedBounds.DiagonalLength;
        InscribedRadius ir = InscribedRadiusProbe.Measure(m, d / 250);
        Assert.InRange(ir.LowerBound, 0.98 * rTrue, rTrue + 1e-9);
        Assert.True(ir.UpperBound >= rTrue);
        Assert.True(ir.UpperBound < rTrue + 1.5);
    }

    [Fact]
    public void ThinPlate_IsEmptyAboveRadius_AndCubeSurvivesTheWall()
    {
        string? path = PreregistrationConfig.FindDefaultPath();
        PreregistrationConfig cfg = PreregistrationConfig.Load(path!);
        DMesh3 plate = CanaryGenerators.CreateCube(100.0);
        foreach (int vid in plate.VertexIndices())
        {
            Vector3d v = plate.GetVertex(vid);
            plate.SetVertex(vid, new Vector3d(v.x, v.y, v.z * 0.02));
        }
        ThinDiagnostics thin = ThinDiagnostics.Measure(plate, cfg);
        Assert.True(thin.RUpperOverT < 1.0);                     // truly thin: the refusal is correct
        Assert.Contains("1:Empty", thin.StatusAtK);
        ThinDiagnostics cube = ThinDiagnostics.Measure(CanaryGenerators.CreateCube(100.0), cfg);
        Assert.True(cube.RLowerOverT > 10);
        Assert.Contains("1:Success", cube.StatusAtK);
    }
}
