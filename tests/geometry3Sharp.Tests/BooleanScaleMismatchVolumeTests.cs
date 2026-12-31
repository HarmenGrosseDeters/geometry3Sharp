using System;
using System.Numerics;
using g3;
using gs;
using Xunit;

// #2547: a box of side 1e6 against a unit box poking 0.25 through its face (the "coord_mismatch" points of BooleanComparison synth-strata).
// The volume identity of the benchmark was off by about 1e-8 relative. The cause is not the exact arrangement and not the oracle: it is the
// SafeRounding repair, which collapses the unit feature into the cell-sized triangles around it (it is 1e-6 of the diagonal, below the
// repair's displacement bound of 1e-5) and so changes the volume by the area of those triangles times the drift. Without SafeRounding the
// result is the exact solid. The test pins that split, so that a change of the repair or of the arrangement that moves it shows up.
public class BooleanScaleMismatchVolumeTests
{
    const double Ratio = 1e6;

    static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
    {
        var m = new DMesh3();
        for (int i = 0; i < 8; ++i)
            m.AppendVertex(new Vector3d((i & 1) == 0 ? x0 : x1, (i & 2) == 0 ? y0 : y1, (i & 4) == 0 ? z0 : z1));
        int[][] quads = { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };
        foreach (int[] q in quads) { m.AppendTriangle(q[0], q[1], q[2]); m.AppendTriangle(q[0], q[2], q[3]); }
        return m;
    }

    static (DMesh3 a, DMesh3 b) Pair()
    {
        double r2 = Ratio / 2;
        DMesh3 a = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(r2, r2, r2)), EdgeVertices = 9 }.Generate().MakeDMesh();
        return (a, Box(r2 - 0.25, -0.5, -0.5, r2 + 0.75, 0.5, 0.5));
    }

    // 6 x the volume in units of 1/512 (all vertices are multiples of 1/8): exact integer arithmetic
    static BigInteger SixVolumeTimes512(DMesh3 m)
    {
        BigInteger Q(double x) { double y = x * 8; Assert.Equal(Math.Round(y), y); return new BigInteger(y); }
        BigInteger s = 0;
        foreach (int tid in m.TriangleIndices()) {
            Index3i t = m.GetTriangle(tid);
            Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
            BigInteger ax = Q(a.x), ay = Q(a.y), az = Q(a.z), bx = Q(b.x), by = Q(b.y), bz = Q(b.z), cx = Q(c.x), cy = Q(c.y), cz = Q(c.z);
            s += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
        }
        return s;
    }

    [Fact]
    public void Union_WithoutSafeRounding_IsTheExactSolid()
    {
        var (a, b) = Pair();
        var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = false };
        Assert.True(op.Compute());
        // V = Ratio^3 + 1 - 0.25 exactly: 6 x 512 x V
        BigInteger expected = (new BigInteger(Ratio) * new BigInteger(Ratio) * new BigInteger(Ratio) * 4 + 3) * 768;
        Assert.Equal(expected, SixVolumeTimes512(op.Result));
    }

    /// <summary> the unit feature is gone, and only its own volume with it: the large face it stood on stays where it is (#4682) </summary>
    [Fact]
    public void Union_WithSafeRounding_LosesOnlyTheVolumeOfTheFeature()
    {
        var (a, b) = Pair();
        var off = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = false };
        var on = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
        Assert.True(off.Compute() && on.Compute());
        Assert.True(on.Rounding.Collapses > 0 && on.RoundingClean);
        Assert.Equal(-0.75, (double)(SixVolumeTimes512(on.Result) - SixVolumeTimes512(off.Result)) / (6.0 * 512.0));
        Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, false));
    }

    /// <summary> the report of a large change: with the input corner always kept, as before #4682, the feature takes the large face with it </summary>
    [Fact]
    public void Union_WithSafeRounding_ChangesTheVolumeByTheReportedRepairChange_WithinTheDisplacementBound()
    {
        var (a, b) = Pair();
        var off = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = false };
        var on = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
        Assert.True(off.Compute());
        MeshRoundingRepair.InputCornerAlwaysStaysOnThisThread = true;
        try { Assert.True(on.Compute()); } finally { MeshRoundingRepair.InputCornerAlwaysStaysOnThisThread = false; }
        Assert.NotNull(on.Rounding);
        Assert.True(on.Rounding.Collapses > 0, "the unit feature is collapsed by the repair");

        double exactChange = (double)(SixVolumeTimes512(on.Result) - SixVolumeTimes512(off.Result)) / (6.0 * 512.0);
        // the cell area (ratio / 8)^2 = 1.5625e10 times the 0.75 protrusion: 1.17e10 observed
        Assert.InRange(exactChange, 1e10, 2e10);
        Assert.True(Math.Abs(on.Rounding.VolumeChange - exactChange) <= 1e-6 * Math.Abs(exactChange), $"reported {on.Rounding.VolumeChange}, exact {exactChange}");
        Assert.False(double.IsNaN(on.Rounding.VolumeChange) || double.IsInfinity(on.Rounding.VolumeChange));
        Assert.InRange(on.Rounding.MaxDrift, 0.5, 2.0);                                        // 1.25 observed; the bound of the repair is 1e-5 of the diagonal (17.3)
        Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, false));                   // the repaired result is clean (closed, manifold, no degenerate triangles)
        Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(off.Result, false));   // the exact result keeps the slivers the repair removes: the price of its volume change
    }
}
