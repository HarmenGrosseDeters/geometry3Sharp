using g3;
using g3.Clipper2;
using gs;
using PrintPrep.Core;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Pipeline;
using PrintPrep.Core.Slicing;
using Xunit;

namespace PrintPrep.Tests;

public sealed class CanaryTests
{
    private static PreregistrationConfig LoadConfig()
    {
        string? path = PreregistrationConfig.FindDefaultPath();
        Assert.NotNull(path);
        PreregistrationConfig cfg = PreregistrationConfig.Load(path!);
        Assert.True(cfg.LockedBeforeThingi10K);
        Assert.Equal(64, cfg.Sha256Hex.Length);
        return cfg;
    }

    [Fact]
    public void PreregistrationManifest_LoadsAndMatchesLockedDefaults()
    {
        PreregistrationConfig cfg = LoadConfig();
        Assert.Equal("printprep-v1", cfg.RunId);
        Assert.Equal(1e-9, cfg.Tolerances.HollowVolumeRelTol);
        Assert.Equal(1e-9, cfg.Tolerances.SliceAreaRelTol);
        Assert.True(cfg.Tolerances.ScaleBitIdentical);
        Assert.Equal(new[] { -10, -3, 0, 3, 10 }, cfg.Parameters.ScaleExponents);
    }

    [Fact]
    public void CubeCanary_PassesAllPreRegisteredChecks()
    {
        PreregistrationConfig cfg = LoadConfig();
        const double L = 100.0;
        const double t = 4.0;

        DMesh3 cube = CanaryGenerators.CreateCube(L);
        Assert.True(MeshCleanlinessOracle.Check(cube).Clean);

        BigRational vOuter = ExactVolumeOracle.ComputeSignedVolume(cube);
        Assert.Equal(BigRational.FromDouble(1_000_000.0), vOuter);

        double overhang = MeshCleanlinessOracle.ComputeOverhangArea(cube, cfg.Parameters.OverhangMaxDeg);
        Assert.Equal(10_000.0, overhang, precision: 9);

        HollowResult hollow = HollowPipeline.ComputeInwardHollow(cube, t, cfg.Parameters);
        Assert.Equal(MeshOffset.Status.Success, hollow.Status);
        Assert.NotNull(hollow.InnerShell);
        Assert.NotNull(hollow.HollowSolid);
        Assert.True(hollow.SelfIntersectionFree);
        Assert.True(hollow.BandCertified);

        CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(hollow.HollowSolid!);
        Assert.True(clean.Clean, clean.Reason);

        BigRational vInner = ExactVolumeOracle.ComputeSignedVolume(hollow.InnerShell!);
        BigRational vHollow = ExactVolumeOracle.ComputeSignedVolume(hollow.HollowSolid!);
        double volRelErr = ExactVolumeOracle.RelativeError(vHollow, vOuter - vInner);
        Assert.Equal(0.0, volRelErr);

        // Ideal flat-inset inner cube is (L - 2t)^3 = 92^3 = 778,688; Euclidean inward offset
        // preserves sharp creases on flat faces so volume stays close to the flat-inset reference.
        double vInnerD = vInner.ToDouble();
        Assert.InRange(vInnerD, 770_000.0, 780_000.0);

        double minWall = MeshCleanlinessOracle.ComputeMinDistanceToOuter(hollow.InnerShell!, cube);
        Assert.True(minWall >= t - hollow.BandDeviation,
            $"minWall={minWall:R} < t - band={t - hollow.BandDeviation:R}");

        // Outer cap slice (z = 1.0) and hollow wall slice (z = 50.0).
        SliceResult capSlice = PlaneSlicePipeline.SliceAtZ(hollow.HollowSolid!, 1.0);
        ExactSliceAreaResult capOracle = ExactSliceAreaOracle.ComputeHorizontalSliceArea(hollow.HollowSolid!, 1.0);
        Assert.False(capSlice.CutLoopsFailed);
        Assert.False(capSlice.FoundOpenSpans);
        Assert.False(capOracle.IsGrazing);
        Assert.Equal(BigRational.FromDouble(10_000.0), capOracle.ExactArea);
        double capArea = Math.Abs(ExactSliceAreaOracle.ComputePolygonListSignedArea(capSlice.Rings));
        Assert.True(Math.Abs(capArea - 10_000.0) / 10_000.0 <= cfg.Tolerances.SliceAreaRelTol);

        SliceResult midSlice = PlaneSlicePipeline.SliceAtZ(hollow.HollowSolid!, 50.0);
        ExactSliceAreaResult midOracle = ExactSliceAreaOracle.ComputeHorizontalSliceArea(hollow.HollowSolid!, 50.0);
        Assert.False(midSlice.CutLoopsFailed);
        Assert.False(midSlice.FoundOpenSpans);
        Assert.False(midOracle.IsGrazing);
        double midArea = Math.Abs(ExactSliceAreaOracle.ComputePolygonListSignedArea(midSlice.Rings));
        double midOracleD = midOracle.ExactArea.ToDouble();
        Assert.True(Math.Abs(midArea - midOracleD) / midOracleD <= cfg.Tolerances.SliceAreaRelTol,
            $"midArea={midArea:R}, exact={midOracleD:R}");

        // 2^k scale invariance on the sliced mid-layer.
        foreach (int k in cfg.Parameters.ScaleExponents)
        {
            DMesh3 scaled = ScaleInvarianceOracle.ScaleByPowerOfTwo(hollow.HollowSolid!, k);
            SliceResult scaledMid = PlaneSlicePipeline.SliceAtZ(scaled, Math.ScaleB(50.0, k));
            BitIdentityResult cmp = ScaleInvarianceOracle.CompareUnscaledRings(midSlice.Rings, scaledMid.Rings, k);
            Assert.True(cmp.Identical, cmp.Reason);
        }
    }

    [Fact]
    public void HollowSphereCanary_PassesAllPreRegisteredChecksAndPerimeters()
    {
        PreregistrationConfig cfg = LoadConfig();
        const double R = 50.0;
        const double rIn = 46.0;
        const double t = R - rIn;

        DMesh3 outer = CanaryGenerators.CreateIcosphere(R, 3, Vector3d.Zero);
        DMesh3 inner = CanaryGenerators.CreateIcosphere(rIn, 3, Vector3d.Zero);
        DMesh3 hollow = CanaryGenerators.CombineHollowShell(outer, inner);

        CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(hollow);
        Assert.True(clean.Clean, clean.Reason);

        BigRational vOuter = ExactVolumeOracle.ComputeSignedVolume(outer);
        BigRational vInner = ExactVolumeOracle.ComputeSignedVolume(inner);
        BigRational vHollow = ExactVolumeOracle.ComputeSignedVolume(hollow);
        double volRelErr = ExactVolumeOracle.RelativeError(vHollow, vOuter - vInner);
        Assert.Equal(0.0, volRelErr);

        // Analytic sphere-shell volume convergence check for subdivision level 3.
        double analyticVol = (4.0 / 3.0) * Math.PI * (R * R * R - rIn * rIn * rIn);
        Assert.True(Math.Abs(vHollow.ToDouble() - analyticVol) / analyticVol < 0.02);

        double minWall = MeshCleanlinessOracle.ComputeMinDistanceToOuter(inner, outer);
        Assert.True(minWall >= t * (1.0 - cfg.Tolerances.WallThicknessGridMarginRatio),
            $"minWall={minWall:R} < allowed={t * (1.0 - cfg.Tolerances.WallThicknessGridMarginRatio):R}");

        // Non-grazing horizontal slice through both outer and inner shells.
        const double zPlane = 20.12345;
        SliceResult slice = PlaneSlicePipeline.SliceAtZ(hollow, zPlane);
        ExactSliceAreaResult oracle = ExactSliceAreaOracle.ComputeHorizontalSliceArea(hollow, zPlane);
        Assert.False(slice.CutLoopsFailed);
        Assert.False(slice.FoundOpenSpans);
        Assert.False(oracle.IsGrazing);
        Assert.Equal(2, slice.Rings.Count);

        double sliceArea = Math.Abs(ExactSliceAreaOracle.ComputePolygonListSignedArea(slice.Rings));
        double oracleArea = oracle.ExactArea.ToDouble();
        Assert.True(Math.Abs(sliceArea - oracleArea) / oracleArea <= cfg.Tolerances.SliceAreaRelTol,
            $"sliceArea={sliceArea:R}, oracle={oracleArea:R}");

        // Analytic ring cross-section area convergence check.
        double analyticArea = Math.PI * ((R * R - zPlane * zPlane) - (rIn * rIn - zPlane * zPlane));
        Assert.True(Math.Abs(oracleArea - analyticArea) / analyticArea < 0.02);

        // C6: 2^k scale bit-identity across all pre-registered exponents.
        foreach (int k in cfg.Parameters.ScaleExponents)
        {
            DMesh3 scaled = ScaleInvarianceOracle.ScaleByPowerOfTwo(hollow, k);
            SliceResult scaledSlice = PlaneSlicePipeline.SliceAtZ(scaled, Math.ScaleB(zPlane, k));
            BitIdentityResult cmp = ScaleInvarianceOracle.CompareUnscaledRings(slice.Rings, scaledSlice.Rings, k);
            Assert.True(cmp.Identical, cmp.Reason);
        }

        // C5: Clipper2 inward perimeters nest cleanly without crossings.
        GeneralPolygon2d gp = BuildGeneralPolygon(slice.Rings);
        var opts = new Clipper2Options { PrecisionBits = 24 };
        Clipper2Result p1 = Clipper2Polygons.Offset([gp], -0.4, opts);
        Clipper2Result p2 = Clipper2Polygons.Offset([gp], -0.8, opts);
        Clipper2Result p3 = Clipper2Polygons.Offset([gp], -1.2, opts);
        Assert.True(p1.Ok && p2.Ok && p3.Ok);

        PerimeterCheckResult nest = PerimeterTopologyOracle.ValidateNestedLevels(
            [ [gp], p1.Polygons, p2.Polygons, p3.Polygons ]);
        Assert.True(nest.Ok, nest.Reason);
    }

    private static GeneralPolygon2d BuildGeneralPolygon(List<Polygon2d> rings)
    {
        var sorted = rings
            .Select(r => new Polygon2d(r))
            .OrderByDescending(r => Math.Abs(r.SignedArea))
            .ToList();

        Polygon2d outer = sorted[0];
        if (outer.SignedArea < 0)
            outer.Reverse();
        var gp = new GeneralPolygon2d(outer);
        for (int i = 1; i < sorted.Count; i++)
        {
            Polygon2d hole = sorted[i];
            if (hole.SignedArea > 0)
                hole.Reverse();
            gp.AddHole(hole);
        }
        return gp;
    }
}
