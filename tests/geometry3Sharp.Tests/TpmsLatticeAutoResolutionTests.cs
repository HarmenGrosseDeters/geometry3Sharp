using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the marching-cubes-first <see cref="TwoLevelMarchingTetrahedra"/> fallback on thin plain
    /// constant-fraction Sheet lattices and the <see cref="TpmsLattice.ComponentCount"/>,
    /// <see cref="TpmsLattice.LoosePartCount"/>, and <see cref="TpmsLattice.TwoLevelSheetUsed"/> outputs (issue #4513).
    /// </summary>
    public class TpmsLatticeAutoResolutionTests
    {
        static DMesh3 MakeSphere(Vector3d center, double radius, int edgeVertices = 10)
        {
            var mesh = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            MeshTransforms.Translate(mesh, center);
            return mesh;
        }

        static void AssertCleanOk(TpmsLattice t)
        {
            Assert.True(t.Status == TpmsStatus.Ok, t.Status + ": " + t.Message);
            Assert.NotNull(t.Mesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(t.Mesh));
            Assert.True(Invariance.AllFinite(t.Mesh));
            Assert.True(t.Mesh.IsClosed());
        }

        static void AssertComponentsMatch(TpmsLattice t)
        {
            var mcc = new MeshConnectedComponents(t.Mesh);
            mcc.FindConnectedT();
            int positiveSolids = 0;
            for (int ci = 0; ci < mcc.Count; ++ci) {
                int[] tris = mcc.Components[ci].Indices;
                if (tris.Length == 0) continue;
                Vector3d o = t.Mesh.GetVertex(t.Mesh.GetTriangle(tris[0]).a);
                if (MeshMeasurements.VolumeArea(t.Mesh, tris, vid => t.Mesh.GetVertex(vid) - o).x > 0)
                    ++positiveSolids;
            }
            Assert.Equal(mcc.Count, t.ComponentCount);
            Assert.Equal(Math.Max(0, positiveSolids - 1), t.LoosePartCount);
        }

        [Fact]
        public void DefaultGyroidSheet_KeepsMarchingCubesWhenHealthy_FallsBackOnBrokenSphere()
        {
            // Healthy box (wall ~1.55 cubes < 2.0, MC Ok, lp = 0, vf = 0.2900 within 5% of 0.30):
            // keeps marching cubes bit for bit (kills Mutant 1: rule always on).
            var box = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2))
            };
            Assert.False(box.TwoLevelSheet);
            box.Compute();
            AssertCleanOk(box);
            Assert.False(box.TwoLevelSheet);
            Assert.False(box.TwoLevelSheetUsed);
            Assert.Equal(0, box.LoosePartCount);
            Assert.InRange(box.RealizedVolumeFraction, 0.285, 0.315);
            AssertComponentsMatch(box);

            var boxMc = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2)),
                DisableAutoTwoLevel = true
            };
            boxMc.Compute();
            AssertCleanOk(boxMc);
            Assert.Equal("", Invariance.Difference(boxMc.Mesh, box.Mesh));

            // Broken sphere (MC Ok, vf = 0.2958, but lp = 30 > 0):
            // falls back to TwoLevelMarchingTetrahedra (kills Mutant 2: rule always off).
            DMesh3 sphere = MakeSphere(Vector3d.Zero, 1.5, 12);
            var onSphere = new TpmsLattice {
                DomainMesh = sphere, CellSize = sphere.GetBounds().DiagonalLength / 6.0
            };
            onSphere.Compute();
            AssertCleanOk(onSphere);
            Assert.True(onSphere.TwoLevelSheetUsed);
            Assert.InRange(onSphere.RealizedVolumeFraction, 0.27, 0.35);
            Assert.Equal(1, onSphere.ComponentCount);
            Assert.Equal(0, onSphere.LoosePartCount);
        }

        [Theory]
        [InlineData(0.10, 10)]
        [InlineData(0.05, 12)]
        [InlineData(0.10, 12)]
        [InlineData(0.10, 16)]
        public void NotResolvedMarchingCubes_RescuesWithTwoLevel_WhenWithinAcceptance(double fraction, int divisions)
        {
            var mc = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = divisions, VolumeFraction = fraction,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One), DisableAutoTwoLevel = true
            };
            mc.Compute();
            Assert.Equal(TpmsStatus.NotResolved, mc.Status);

            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = divisions, VolumeFraction = fraction,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)
            };
            t.Compute();
            AssertCleanOk(t);
            Assert.True(t.TwoLevelSheetUsed);
            Assert.Equal("", t.Message);
            Assert.Equal(0, t.LoosePartCount);
            Assert.True(Math.Abs(t.RealizedVolumeFraction - fraction) <= 0.05 * fraction,
                "expected within 5% of " + fraction + ", got " + t.RealizedVolumeFraction);
            AssertComponentsMatch(t);
        }

        [Theory]
        [InlineData(0.30, 8, 1, false, false)]   // fails both (kills Mutant C1: Option C rule removed)
        [InlineData(0.05, 8, 0, false, true)]    // fails 5% volume only (kills Mutant C2: volume condition removed)
        [InlineData(0.18, 12, 1, true, false)]   // fails loose parts only (kills Mutant C3: loose-parts condition removed)
        public void NotResolvedMarchingCubes_StaysNotResolved_WhenTwoLevelFailsAcceptance(
            double fraction, int divisions, int expectedTwoLevelLoose, bool twoLevelVolumeOk, bool twoLevelLooseOk)
        {
            var mc = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = divisions, VolumeFraction = fraction,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One), DisableAutoTwoLevel = true
            };
            mc.Compute();
            Assert.Equal(TpmsStatus.NotResolved, mc.Status);

            var two = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = divisions, VolumeFraction = fraction,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One), TwoLevelSheet = true
            };
            two.Compute();
            AssertCleanOk(two);
            Assert.Equal(expectedTwoLevelLoose, two.LoosePartCount);
            Assert.Equal(twoLevelVolumeOk, Math.Abs(two.RealizedVolumeFraction - fraction) <= 0.05 * fraction);
            Assert.Equal(twoLevelLooseOk, two.LoosePartCount == 0);

            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = divisions, VolumeFraction = fraction,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)
            };
            t.Compute();
            Assert.Equal(TpmsStatus.NotResolved, t.Status);
            Assert.Null(t.Mesh);
            Assert.False(t.TwoLevelSheetUsed);
            Assert.Equal(0, t.ComponentCount);
            Assert.Equal(0, t.LoosePartCount);
            Assert.Equal(two.RealizedVolumeFraction, t.RealizedVolumeFraction);
            string vfText = two.RealizedVolumeFraction.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
            Assert.Contains(vfText, t.Message);
            Assert.Contains("loose parts " + expectedTwoLevelLoose, t.Message);
            Assert.Contains("Divisions to at least ", t.Message);
            Assert.Contains("TwoLevelSheet = true", t.Message);
        }

        [Fact]
        public void ExplicitTwoLevelSheet_ReportsAcceptanceDiagnosticInMessage_WithStatusOk()
        {
            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 8, VolumeFraction = 0.30,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One), TwoLevelSheet = true
            };
            t.Compute();
            AssertCleanOk(t);
            Assert.True(t.TwoLevelSheetUsed);
            string vfText = t.RealizedVolumeFraction.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
            Assert.Contains(vfText, t.Message);
            Assert.Contains("loose parts 1", t.Message);
            Assert.Contains("Result has 1 loose part (", t.Message);
            Assert.Contains("% of solid volume, largest ", t.Message);
            Assert.Contains("Divisions to at least ", t.Message);

            // Reusing the same instance on an accepted explicit TwoLevelSheet clears Message.
            t.Divisions = 16;
            t.VolumeFraction = 0.10;
            t.Compute();
            AssertCleanOk(t);
            Assert.True(t.TwoLevelSheetUsed);
            Assert.Equal("", t.Message);
            Assert.Equal(0, t.LoosePartCount);
        }

        [Fact]
        public void OptionC_RefusalAndRescue_AreInvariantUnderSimilarities_Reusable_AndDeterministic()
        {
            string refusalRef = null;
            DMesh3 rescueRef = null;
            foreach (Similarity s in Similarity.All()) {
                var refused = new TpmsLattice {
                    Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, VolumeFraction = 0.30,
                    CellSize = s.Scale, Divisions = 8,
                    Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1) * s.Scale),
                    Origin = s.Apply(Vector3d.Zero), Rotation = s.Rotation
                };
                refused.Compute();
                Assert.Equal(TpmsStatus.NotResolved, refused.Status);
                Assert.Null(refused.Mesh);
                Assert.False(refused.TwoLevelSheetUsed);
                if (refusalRef == null) refusalRef = refused.Message;
                else if (s.IsExact) Assert.Equal(refusalRef, refused.Message);
                else Assert.NotEqual("", refused.Message);

                var rescued = new TpmsLattice {
                    Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, VolumeFraction = 0.10,
                    CellSize = s.Scale, Divisions = 10,
                    Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1) * s.Scale),
                    Origin = s.Apply(Vector3d.Zero), Rotation = s.Rotation
                };
                rescued.Compute();
                AssertCleanOk(rescued);
                Assert.True(rescued.TwoLevelSheetUsed, s.Name);
                Assert.Equal("", rescued.Message);
                Assert.Equal(0, rescued.LoosePartCount);
                if (rescueRef == null) { rescueRef = new DMesh3(rescued.Mesh); continue; }
                DMesh3 back = Invariance.MappedBack(rescued.Mesh, s);
                if (s.IsExact) Assert.Equal("", Invariance.Difference(rescueRef, back));
            }

            // Reuse and parallel == serial determinism on both refusal and rescue.
            var r = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 8, VolumeFraction = 0.30,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One), ParallelCompute = false
            };
            r.Compute();
            Assert.Equal(TpmsStatus.NotResolved, r.Status);
            Assert.Equal(refusalRef, r.Message);
            r.Divisions = 10; r.VolumeFraction = 0.10;
            r.Compute();
            AssertCleanOk(r);
            Assert.True(r.TwoLevelSheetUsed);
            Assert.Equal("", r.Message);
            Assert.Equal("", Invariance.Difference(rescueRef, r.Mesh));
        }

        [Fact]
        public void LoosePartsCondition_TriggersFallbackWhenVolumeWithinFivePercent()
        {
            // SchwarzP (Div=18, VF=0.18, [0,2]^3): MC is Ok with vf=0.1722 (err=4.33% <= 5%), lp=64.
            // Kills Mutant 4 (loose-parts condition removed from MC acceptance).
            var mc = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 18, VolumeFraction = 0.18,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2)), DisableAutoTwoLevel = true
            };
            mc.Compute();
            AssertCleanOk(mc);
            Assert.True(Math.Abs(mc.RealizedVolumeFraction - 0.18) <= 0.05 * 0.18);
            Assert.True(mc.LoosePartCount > 0);

            var t = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 18, VolumeFraction = 0.18,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2))
            };
            t.Compute();
            AssertCleanOk(t);
            Assert.True(t.TwoLevelSheetUsed);
            Assert.Equal(0, t.LoosePartCount);
            AssertComponentsMatch(t);
        }

        [Fact]
        public void VolumeErrorCondition_TriggersFallbackWhenNoLooseParts()
        {
            // SchwarzP (Div=10, VF=0.35, [0,1]^3): MC is Ok with lp=0, vf=0.3187 (err=8.94% > 5%);
            // TwoLevel is Ok with lp=0, vf=0.3604 (err=2.97%).
            // Kills Mutant 5 (5% volume condition removed from MC acceptance).
            var mc = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 10, VolumeFraction = 0.35,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One), DisableAutoTwoLevel = true
            };
            mc.Compute();
            AssertCleanOk(mc);
            Assert.Equal(0, mc.LoosePartCount);
            Assert.True(Math.Abs(mc.RealizedVolumeFraction - 0.35) > 0.05 * 0.35);

            var t = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 10, VolumeFraction = 0.35,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)
            };
            t.Compute();
            AssertCleanOk(t);
            Assert.True(t.TwoLevelSheetUsed);
            Assert.Equal(0, t.LoosePartCount);
            Assert.True(Math.Abs(t.RealizedVolumeFraction - 0.35) < 0.015);
            AssertComponentsMatch(t);
        }

        [Fact]
        public void FallbackKeepsMarchingCubes_WhenTwoLevelIsNotBetter()
        {
            // Gyroid (Div=12, VF=0.25, [0,1]^3): MC is Ok with lp=0 and err > 5% (triggers fallback),
            // but TwoLevel does not improve on MC, so MC is kept bit for bit.
            var mc = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 12, VolumeFraction = 0.25,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One), DisableAutoTwoLevel = true
            };
            mc.Compute();
            AssertCleanOk(mc);
            Assert.Equal(0, mc.LoosePartCount);
            Assert.True(Math.Abs(mc.RealizedVolumeFraction - 0.25) > 0.05 * 0.25);

            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 12, VolumeFraction = 0.25,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)
            };
            t.Compute();
            AssertCleanOk(t);
            Assert.False(t.TwoLevelSheetUsed);
            Assert.Equal("", Invariance.Difference(mc.Mesh, t.Mesh));
        }

        [Fact]
        public void WallThicknessHalfCube_RefusesUnderOptionC_AndSucceedsWithExplicitTwoLevel()
        {
            var auto = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 10, WallThickness = 0.05,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1.5, 1.5, 1.5))
            };
            auto.Compute();
            Assert.Equal(TpmsStatus.NotResolved, auto.Status);
            Assert.Null(auto.Mesh);
            Assert.False(auto.TwoLevelSheetUsed);
            Assert.Contains("loose parts 0", auto.Message);
            Assert.Contains("Divisions to at least 40", auto.Message);

            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 10, WallThickness = 0.05,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1.5, 1.5, 1.5)), TwoLevelSheet = true
            };
            t.Compute();
            AssertCleanOk(t);
            Assert.True(t.TwoLevelSheetUsed);
            Assert.Equal(1, t.ComponentCount);
            Assert.Equal(0, t.LoosePartCount);
            Assert.Contains("Divisions to at least 40", t.Message);
        }

        [Fact]
        public void ThresholdEdge_BelowTwoCubesFallsBack_AboveTwoCubesStaysMarchingCubes()
        {
            // Neovius on [0,1]^3: both 1.95 and 2.05 cubes have lp = 0 and > 5% volume error on MC.
            // wallInCubes = 1.95 -> eligible, falls back to TwoLevelMarchingTetrahedra.
            var thin = new TpmsLattice {
                Type = TpmsType.Neovius, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16,
                WallThickness = 1.95 / 16.0, Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)
            };
            thin.Compute();
            AssertCleanOk(thin);
            Assert.True(thin.TwoLevelSheetUsed);

            // wallInCubes = 2.05 -> ineligible, stays on MarchingCubes bit-identical to DisableAutoTwoLevel = true.
            var thick = new TpmsLattice {
                Type = TpmsType.Neovius, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16,
                WallThickness = 2.05 / 16.0, Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)
            };
            thick.Compute();
            AssertCleanOk(thick);
            Assert.False(thick.TwoLevelSheetUsed);

            var forcedMc = new TpmsLattice {
                Type = TpmsType.Neovius, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16,
                WallThickness = 2.05 / 16.0, Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One),
                DisableAutoTwoLevel = true
            };
            forcedMc.Compute();
            AssertCleanOk(forcedMc);
            Assert.False(forcedMc.TwoLevelSheetUsed);
            Assert.Equal("", Invariance.Difference(forcedMc.Mesh, thick.Mesh));
        }

        [Fact]
        public void ThickSheets_StayOnMarchingCubes()
        {
            var highVf = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.5,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            };
            highVf.Compute();
            AssertCleanOk(highVf);
            Assert.False(highVf.TwoLevelSheetUsed);

            var highDiv = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 24, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            };
            highDiv.Compute();
            AssertCleanOk(highDiv);
            Assert.False(highDiv.TwoLevelSheetUsed);
        }

        [Fact]
        public void NonApplicableModes_DoNotAutoRoute_AndDoNotFailValidation()
        {
            var skeletal = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.SkeletalLow, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            };
            skeletal.Compute();
            AssertCleanOk(skeletal);
            Assert.False(skeletal.TwoLevelSheetUsed);

            var enclosure = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 32, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1)), Enclosure = true
            };
            enclosure.Compute();
            AssertCleanOk(enclosure);
            Assert.False(enclosure.TwoLevelSheetUsed);

            var hybrid = new TpmsLattice {
                Type = TpmsType.Gyroid, SecondType = TpmsType.IWP, Blend = TpmsLattice.SigmoidBlend(0, 0.5, 0.25),
                Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            };
            hybrid.Compute();
            AssertCleanOk(hybrid);
            Assert.False(hybrid.TwoLevelSheetUsed);

            var gradedVf = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 12,
                VolumeFractionAt = p => 0.1, Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            };
            gradedVf.Compute();
            AssertCleanOk(gradedVf);
            Assert.False(gradedVf.TwoLevelSheetUsed);
        }

        [Fact]
        public void GradedPeriod_UsesMinLocalCellSize_ToTriggerTwoLevel()
        {
            // At CellSize = 1.0, Divisions = 16, VF = 0.42: nominal wallInCubes ~= 2.17 (>= 2.0).
            // With LinearGrade compressing the local period to 0.7 near z = 0, local wallInCubes ~= 1.52 (< 2.0),
            // and MC has > 5% volume error, so fallback selects TwoLevelMarchingTetrahedra.
            var graded = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.42,
                Box = new AxisAlignedBox3d(new Vector3d(-0.5, -0.5, 0), new Vector3d(0.5, 0.5, 1.0)),
                Grade = TpmsLattice.LinearGrade(2, 0, 0.7, 1.0, 1.0, 1.0)
            };
            graded.Compute();
            AssertCleanOk(graded);
            Assert.True(graded.MinLocalCellSize < 0.8);
            Assert.True(graded.TwoLevelSheetUsed);
        }

        [Fact]
        public void ComponentAndLoosePartCounts_MatchDisconnectedDomains_AndResetOnFailureAndReuse()
        {
            DMesh3 twoSpheres = MakeSphere(new Vector3d(-2.0, 0, 0), 1.0, 8);
            DMesh3 second = MakeSphere(new Vector3d(2.0, 0, 0), 1.0, 8);
            MeshEditor.Append(twoSpheres, second);

            // Healthy 2-body domain (VF = 0.35): MC has 2 solid bodies <= 2 domain bodies and err ~3.0% <= 5% -> stays on MC bit-identically.
            var healthy = new TpmsLattice {
                DomainMesh = twoSpheres, Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                CellSize = 1.0, Divisions = 16, VolumeFraction = 0.35
            };
            healthy.Compute();
            AssertCleanOk(healthy);
            Assert.False(healthy.TwoLevelSheetUsed);
            Assert.Equal(2, healthy.ComponentCount);
            Assert.Equal(1, healthy.LoosePartCount);
            AssertComponentsMatch(healthy);

            var healthyMc = new TpmsLattice {
                DomainMesh = twoSpheres, Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                CellSize = 1.0, Divisions = 16, VolumeFraction = 0.35, DisableAutoTwoLevel = true
            };
            healthyMc.Compute();
            Assert.Equal("", Invariance.Difference(healthyMc.Mesh, healthy.Mesh));

            // Broken 2-body domain (VF = 0.30): MC has lp = 13 -> falls back to TwoLevel (lp = 1).
            var t = new TpmsLattice {
                DomainMesh = twoSpheres, Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                CellSize = 1.0, Divisions = 16, VolumeFraction = 0.3
            };
            t.Compute();
            AssertCleanOk(t);
            Assert.True(t.TwoLevelSheetUsed);

            var mcc = new MeshConnectedComponents(t.Mesh);
            mcc.FindConnectedT();
            Assert.True(mcc.Count >= 2, "expected at least two components from disjoint spheres, got " + mcc.Count);
            AssertComponentsMatch(t);
            Assert.Equal(1, t.LoosePartCount);

            // Reuse on an invalid input must reset ComponentCount, LoosePartCount, and TwoLevelSheetUsed
            t.Divisions = 1;
            t.Compute();
            Assert.Equal(TpmsStatus.InvalidOptions, t.Status);
            Assert.Equal(0, t.ComponentCount);
            Assert.Equal(0, t.LoosePartCount);
            Assert.False(t.TwoLevelSheetUsed);

            // Reuse on a thick box sheet resets to MC and matches independent component count
            t.DomainMesh = null;
            t.Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1));
            t.Divisions = 16;
            t.VolumeFraction = 0.5;
            t.Compute();
            AssertCleanOk(t);
            Assert.False(t.TwoLevelSheetUsed);
            AssertComponentsMatch(t);
        }

        [Fact]
        public void AutoTwoLevel_IsInvariantUnderSimilarities_Reusable_AndDeterministic()
        {
            // SchwarzP (Div=10, VF=0.35) triggers fallback via the >5% volume check across all similarity frames.
            TpmsLattice reference = null;
            foreach (Similarity s in Similarity.All()) {
                var t = new TpmsLattice {
                    Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet, VolumeFraction = 0.35,
                    CellSize = s.Scale, Divisions = 10,
                    Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1) * s.Scale),
                    Origin = s.Apply(Vector3d.Zero), Rotation = s.Rotation
                };
                t.Compute();
                AssertCleanOk(t);
                Assert.True(t.TwoLevelSheetUsed, s.Name);
                AssertComponentsMatch(t);
                if (reference == null) { reference = t; continue; }
                Assert.Equal(reference.ComponentCount, t.ComponentCount);
                Assert.Equal(reference.LoosePartCount, t.LoosePartCount);
                DMesh3 back = Invariance.MappedBack(t.Mesh, s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(reference.Mesh, back));
                else
                    foreach (int vid in back.VertexIndices())
                        Assert.True((back.GetVertex(vid) - reference.Mesh.GetVertex(vid)).Length < 1e-6, s.Name);
            }

            // Reuse and parallel == serial determinism
            var saved = new DMesh3(reference.Mesh);
            reference.Compute();
            Assert.Equal("", Invariance.Difference(saved, reference.Mesh));
            reference.ParallelCompute = false;
            reference.Compute();
            Assert.Equal("", Invariance.Difference(saved, reference.Mesh));
        }

        [Fact]
        public void Cavities_AreNotCountedAsLooseParts()
        {
            var neovius = new TpmsLattice {
                Type = TpmsType.Neovius, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2))
            };
            neovius.Compute();
            AssertCleanOk(neovius);
            Assert.False(neovius.TwoLevelSheetUsed);
            Assert.Equal(28, neovius.ComponentCount);   // 1 positive solid + 27 interior cavity shells
            Assert.Equal(0, neovius.LoosePartCount);
            AssertComponentsMatch(neovius);

            var lidinoid = new TpmsLattice {
                Type = TpmsType.Lidinoid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2))
            };
            lidinoid.Compute();
            AssertCleanOk(lidinoid);
            Assert.True(lidinoid.TwoLevelSheetUsed);
            Assert.Equal(94, lidinoid.ComponentCount);  // 3 positive solids + 91 interior cavity shells
            Assert.Equal(2, lidinoid.LoosePartCount);
            AssertComponentsMatch(lidinoid);
        }

        [Theory]
        [InlineData(0.0, 0.001)]
        [InlineData(0.0, 0.01)]
        [InlineData(0.001, 0.0)]
        [InlineData(1e-12, 0.0)]
        public void ImpossibleDivisionsAdvice_AdvisesThickerWallOrSmallerCellSize(double wallThickness, double volumeFraction)
        {
            var auto = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16,
                WallThickness = wallThickness, VolumeFraction = volumeFraction > 0 ? volumeFraction : 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)
            };
            auto.Compute();
            Assert.Equal(TpmsStatus.NotResolved, auto.Status);
            Assert.Null(auto.Mesh);
            Assert.DoesNotContain("raise Divisions to at least", auto.Message);
            Assert.Contains("thicker wall", auto.Message);
            if (wallThickness > 0) {
                Assert.Contains("smaller CellSize", auto.Message);
            } else {
                Assert.Contains("larger VolumeFraction", auto.Message);
                Assert.DoesNotContain("smaller CellSize", auto.Message);
            }
            Assert.Contains("512", auto.Message);

            var explicitTwo = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16,
                WallThickness = wallThickness, VolumeFraction = volumeFraction > 0 ? volumeFraction : 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One), TwoLevelSheet = true
            };
            explicitTwo.Compute();
            Assert.Equal(TpmsStatus.Ok, explicitTwo.Status);
            Assert.DoesNotContain("raise Divisions to at least", explicitTwo.Message);
            Assert.Contains("thicker wall", explicitTwo.Message);
            if (wallThickness > 0) {
                Assert.Contains("smaller CellSize", explicitTwo.Message);
            } else {
                Assert.Contains("larger VolumeFraction", explicitTwo.Message);
                Assert.DoesNotContain("smaller CellSize", explicitTwo.Message);
            }
            Assert.Contains("512", explicitTwo.Message);
        }

        [Fact]
        public void CancelDuringSecondPass_ReturnsCancelled()
        {
            int pass1CancelCalls = 0;
            var mcOnly = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 8, VolumeFraction = 0.30,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One),
                DisableAutoTwoLevel = true, ParallelCompute = false,
                CancelF = () => { pass1CancelCalls++; return false; }
            };
            mcOnly.Compute();
            Assert.Equal(TpmsStatus.NotResolved, mcOnly.Status);
            Assert.True(pass1CancelCalls > 0);

            int autoCancelCalls = 0;
            var auto = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 8, VolumeFraction = 0.30,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One),
                ParallelCompute = false,
                CancelF = () => {
                    autoCancelCalls++;
                    return autoCancelCalls > pass1CancelCalls;
                }
            };
            auto.Compute();
            Assert.True(autoCancelCalls > pass1CancelCalls, "expected CancelF to fire during the second (two-level) pass");
            Assert.Equal(TpmsStatus.Cancelled, auto.Status);
            Assert.Null(auto.Mesh);
            Assert.False(auto.TwoLevelSheetUsed);
        }

        [Fact]
        public void ExplicitTwoLevelSheet_NonOkStatus_LeavesTwoLevelSheetUsedFalse()
        {
            var cancelled = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 8, VolumeFraction = 0.30,
                Box = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One),
                TwoLevelSheet = true, ParallelCompute = false,
                CancelF = () => true
            };
            cancelled.Compute();
            Assert.Equal(TpmsStatus.Cancelled, cancelled.Status);
            Assert.Null(cancelled.Mesh);
            Assert.False(cancelled.TwoLevelSheetUsed);

            // Domain far thinner than one cube yields ContouringFailed (no mesh).
            DMesh3 tiny = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1e-4, 1e-4, 1e-4))
            }.Generate().MakeDMesh();
            var empty = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 8, VolumeFraction = 0.30,
                DomainMesh = tiny,
                TwoLevelSheet = true, ParallelCompute = false
            };
            empty.Compute();
            Assert.NotEqual(TpmsStatus.Ok, empty.Status);
            Assert.Null(empty.Mesh);
            Assert.False(empty.TwoLevelSheetUsed);
        }

        [Fact]
        public void LooseParts_AreReportedInMessage_WithVolumeShareAndDomainBodies()
        {
            // Clean lattice: no loose parts -> empty Message.
            var clean = new TpmsLattice {
                CellSize = 18, WallThickness = 0.9, Divisions = 24,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(18, 18, 18))
            };
            clean.Compute();
            Assert.Equal(TpmsStatus.Ok, clean.Status);
            Assert.Equal(0, clean.LoosePartCount);
            Assert.Equal("", clean.Message);

            // #4640 reproducer: 2 tiny clipped corner crumbs (each ~0.000046% of solid volume).
            var crumbs = new TpmsLattice {
                CellSize = 18, WallThickness = 0.9, Divisions = 45,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(18, 18, 18))
            };
            crumbs.Compute();
            Assert.Equal(TpmsStatus.Ok, crumbs.Status);
            Assert.Equal(3, crumbs.ComponentCount);
            Assert.Equal(2, crumbs.LoosePartCount);
            Assert.Contains("2 loose parts", crumbs.Message);
            Assert.Contains("% of solid volume", crumbs.Message);
            Assert.Contains("largest ", crumbs.Message);
            Assert.DoesNotContain("domain has", crumbs.Message);
            Assert.Contains("0.000", crumbs.Message);

            // Dimensionless percentage message is identical under 2^k scaling.
            var crumbsScaled = new TpmsLattice {
                CellSize = 18 * 1024.0, WallThickness = 0.9 * 1024.0, Divisions = 45,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(18 * 1024.0, 18 * 1024.0, 18 * 1024.0))
            };
            crumbsScaled.Compute();
            Assert.Equal(TpmsStatus.Ok, crumbsScaled.Status);
            Assert.Equal(crumbs.Message, crumbsScaled.Message);

            // Disconnected 2-body domain: ~50% in the second body and domain body count reported.
            DMesh3 twoBoxes = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            DMesh3 b2 = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(3.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            MeshEditor.Append(twoBoxes, b2);
            var split = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.30,
                DomainMesh = twoBoxes, VerifySelfIntersections = false
            };
            split.Compute();
            Assert.Equal(TpmsStatus.Ok, split.Status);
            Assert.Equal(1, split.LoosePartCount);
            Assert.Equal("", split.Message);
        }

        static DMesh3 MakeBoxMesh(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        static DMesh3 FlipCopy(DMesh3 src)
        {
            var m = new DMesh3(src, false, false, false, false);
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                m.SetTriangle(tid, new Index3i(t.a, t.c, t.b));
            }
            return m;
        }

        [Fact]
        public void LooseParts_PerDomainBody_ReportsOnlyActualBreaksAndGroupsCrossingBodies()
        {
            // 1. Three similar disjoint boxes where nothing breaks inside any body; invariant under 2^k scaling and translation.
            DMesh3 MakeThree(double s, Vector3d shift)
            {
                DMesh3 m = MakeBoxMesh(shift, shift + new Vector3d(s, s, s));
                MeshEditor.Append(m, MakeBoxMesh(shift + new Vector3d(2.5 * s, 0, 0), shift + new Vector3d(3.5 * s, s, s)));
                MeshEditor.Append(m, MakeBoxMesh(shift + new Vector3d(5.0 * s, 0, 0), shift + new Vector3d(6.0 * s, s, s)));
                return m;
            }
            var three = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 14, VolumeFraction = 0.30,
                DomainMesh = MakeThree(1.0, Vector3d.Zero), VerifySelfIntersections = false
            };
            three.Compute();
            Assert.Equal(TpmsStatus.Ok, three.Status);
            Assert.Equal(2, three.LoosePartCount);
            Assert.Equal("", three.Message);

            var threeScaled = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1024.0, Divisions = 14, VolumeFraction = 0.30,
                Origin = new Vector3d(4096.0, -2048.0, 1024.0),
                DomainMesh = MakeThree(1024.0, new Vector3d(4096.0, -2048.0, 1024.0)), VerifySelfIntersections = false
            };
            threeScaled.Compute();
            Assert.Equal(TpmsStatus.Ok, threeScaled.Status);
            Assert.Equal("", threeScaled.Message);

            // 2. Two crossing boxes plus one disjoint box (2 solid domain pieces from 3 bodies): nothing breaks.
            DMesh3 crossPlusOne = MakeBoxMesh(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            MeshEditor.Append(crossPlusOne, MakeBoxMesh(new Vector3d(0.5, 0.5, 0), new Vector3d(1.5, 1.5, 1)));
            MeshEditor.Append(crossPlusOne, MakeBoxMesh(new Vector3d(3.5, 0, 0), new Vector3d(4.5, 1, 1)));
            var cross = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 14, VolumeFraction = 0.30,
                DomainMesh = crossPlusOne, VerifySelfIntersections = false
            };
            cross.Compute();
            Assert.Equal(TpmsStatus.Ok, cross.Status);
            Assert.Equal(1, cross.LoosePartCount);
            Assert.Equal("", cross.Message);

            // 3. Two disjoint boxes where one body actually breaks (SchwarzP SkeletalLow cuts off a second smaller lobe at x = 1.0).
            DMesh3 oneBreaks = MakeBoxMesh(new Vector3d(-0.4, -0.4, -0.4), new Vector3d(1.2, 0.4, 0.4));
            MeshEditor.Append(oneBreaks, MakeBoxMesh(new Vector3d(3.6, -0.4, -0.4), new Vector3d(4.4, 0.4, 0.4)));
            var broken = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, CellSize = 1.0, Divisions = 12, VolumeFraction = 0.25,
                DomainMesh = oneBreaks, VerifySelfIntersections = false
            };
            broken.Compute();
            Assert.Equal(TpmsStatus.Ok, broken.Status);
            Assert.True(broken.LoosePartCount >= 2, $"expected >= 2 overall loose parts, got {broken.LoosePartCount}");
            Assert.Contains(" within 2 domain bodies (", broken.Message);
            Assert.Contains("% of solid volume, largest ", broken.Message);
            Assert.Contains(broken.LoosePartCount + " beyond largest overall", broken.Message);

            // 4. Hollow box (outer + inward cavity) plus one separate solid box: cavity maps to its outer body.
            DMesh3 hollowPlusOne = MakeBoxMesh(new Vector3d(0, 0, 0), new Vector3d(2.0, 2.0, 2.0));
            MeshEditor.Append(hollowPlusOne, FlipCopy(MakeBoxMesh(new Vector3d(0.6, 0.6, 0.6), new Vector3d(1.4, 1.4, 1.4))));
            MeshEditor.Append(hollowPlusOne, MakeBoxMesh(new Vector3d(4.0, 0, 0), new Vector3d(5.2, 1.2, 1.2)));
            var hollow = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 12, VolumeFraction = 0.35,
                DomainMesh = hollowPlusOne, VerifySelfIntersections = false
            };
            hollow.Compute();
            Assert.Equal(TpmsStatus.Ok, hollow.Status);
            Assert.Equal(1, hollow.LoosePartCount);
            Assert.Equal("", hollow.Message);

            // 5. Nested solid box inside a larger solid box (no crossing, not in a cavity): merges to 1 domain piece (2 bodies).
            DMesh3 nested = MakeBoxMesh(new Vector3d(-0.4, -0.4, -0.4), new Vector3d(1.2, 0.4, 0.4));
            MeshEditor.Append(nested, MakeBoxMesh(new Vector3d(-0.2, -0.2, -0.2), new Vector3d(0.2, 0.2, 0.2)));
            var nestedLat = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, CellSize = 1.0, Divisions = 12, VolumeFraction = 0.25,
                DomainMesh = nested, VerifySelfIntersections = false
            };
            nestedLat.Compute();
            Assert.Equal(TpmsStatus.Ok, nestedLat.Status);
            Assert.True(nestedLat.LoosePartCount >= 1);
            Assert.Contains(" within 1 domain piece (2 bodies) (", nestedLat.Message);
        }

        [Fact]
        public void LooseParts_SharedFaceAndRoundOffGap_MergeDomainBodies()
        {
            // SchwarzP SkeletalLow at CellSize 1.0, Fraction 0.25 produces 12 disconnected lobes across the two boxes
            // (LoosePartCount == 11 overall: 6 in each box). Merged into 1 domain piece: 11 loose parts.
            // Kept as 2 separate domain bodies: 5 + 5 = 10 loose parts.
            DMesh3 TwoBoxesWithGap(double gap, double scale = 1.0)
            {
                DMesh3 m = MakeBoxMesh(new Vector3d(-0.4 * scale, -0.4 * scale, -0.4 * scale), new Vector3d(0.5 * scale, 0.4 * scale, 0.4 * scale));
                MeshEditor.Append(m, MakeBoxMesh(new Vector3d((0.5 + gap) * scale, -0.4 * scale, -0.4 * scale), new Vector3d((1.4 + gap) * scale, 0.4 * scale, 0.4 * scale)));
                return m;
            }

            // Shared flat face (gap = 0): Intersects() skipped this pair; IntersectsOrTouches() merges them into 1 domain piece.
            var touch = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, CellSize = 1.0, Divisions = 12, VolumeFraction = 0.25,
                DomainMesh = TwoBoxesWithGap(0.0), VerifySelfIntersections = false
            };
            touch.Compute();
            Assert.Equal(TpmsStatus.Ok, touch.Status);
            Assert.Equal(11, touch.LoosePartCount);
            Assert.Contains("Result has 11 loose parts within 1 domain piece (2 bodies) (", touch.Message);

            // Gap of 0.5e-6 * diagonal (within 1e-6 round-off tolerance): still merged into 1 domain piece.
            double diag = Math.Sqrt(1.8 * 1.8 + 0.8 * 0.8 + 0.8 * 0.8);
            var nearTouch = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, CellSize = 1.0, Divisions = 12, VolumeFraction = 0.25,
                DomainMesh = TwoBoxesWithGap(0.5e-6 * diag), VerifySelfIntersections = false
            };
            nearTouch.Compute();
            Assert.Equal(TpmsStatus.Ok, nearTouch.Status);
            Assert.Equal(11, nearTouch.LoosePartCount);
            Assert.Contains("Result has 11 loose parts within 1 domain piece (2 bodies) (", nearTouch.Message);

            // Scale invariance (2^k): same gap relative to diagonal still merges identically.
            var nearTouchScaled = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, CellSize = 1024.0, Divisions = 12, VolumeFraction = 0.25,
                DomainMesh = TwoBoxesWithGap(0.5e-6 * diag, 1024.0), VerifySelfIntersections = false
            };
            nearTouchScaled.Compute();
            Assert.Equal(TpmsStatus.Ok, nearTouchScaled.Status);
            Assert.Equal(nearTouch.Message, nearTouchScaled.Message);

            // Separate bodies beyond 1e-6 * diagonal (1e-4 * diagonal): stay separate (10 loose parts within 2 domain bodies).
            var separate = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, CellSize = 1.0, Divisions = 12, VolumeFraction = 0.25,
                DomainMesh = TwoBoxesWithGap(1e-4 * diag), VerifySelfIntersections = false
            };
            separate.Compute();
            Assert.Equal(TpmsStatus.Ok, separate.Status);
            Assert.Equal(11, separate.LoosePartCount);
            Assert.Contains("Result has 10 loose parts within 2 domain bodies (", separate.Message);
            Assert.Contains("11 beyond largest overall", separate.Message);
        }

        [Fact]
        public void LooseParts_ExplicitTwoLevelSheet_NoTrailingSemicolonWhenMessageEmpty()
        {
            DMesh3 twoBoxes = MakeBoxMesh(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            MeshEditor.Append(twoBoxes, MakeBoxMesh(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1)));
            var lat = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 8, VolumeFraction = 0.30,
                DomainMesh = twoBoxes, TwoLevelSheet = true, VerifySelfIntersections = false
            };
            lat.Compute();
            Assert.Equal(TpmsStatus.Ok, lat.Status);
            Assert.True(lat.LoosePartCount > 0, $"expected LoosePartCount > 0, got {lat.LoosePartCount}");
            Assert.Contains("outside sheet acceptance", lat.Message);
            Assert.False(lat.Message.EndsWith("; "), $"unexpected trailing '; ' in Message: {lat.Message}");
            Assert.False(lat.Message.TrimEnd().EndsWith(";"), $"unexpected trailing ';' in Message: {lat.Message}");
        }
    }
}
