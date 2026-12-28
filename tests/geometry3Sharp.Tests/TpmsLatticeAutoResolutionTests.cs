using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for automatic <see cref="TwoLevelMarchingTetrahedra"/> selection on thin plain constant-fraction Sheet lattices
    /// and the <see cref="TpmsLattice.ComponentCount"/>, <see cref="TpmsLattice.LoosePartCount"/>, and
    /// <see cref="TpmsLattice.TwoLevelSheetUsed"/> outputs (issue #4513).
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
        public void DefaultGyroidSheet_UsesTwoLevelAutomatically_OnBoxAndSphere()
        {
            var box = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2))
            };
            Assert.False(box.TwoLevelSheet);
            box.Compute();
            AssertCleanOk(box);
            Assert.False(box.TwoLevelSheet);
            Assert.True(box.TwoLevelSheetUsed);
            Assert.InRange(box.RealizedVolumeFraction, 0.27, 0.34);
            AssertComponentsMatch(box);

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
        [InlineData(0.05, 16)]
        [InlineData(0.10, 16)]
        [InlineData(0.05, 6)]
        [InlineData(0.30, 8)]
        public void ThinPlainSheets_SucceedWithTwoLevel_InsteadOfNotResolved(double fraction, int divisions)
        {
            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = divisions, VolumeFraction = fraction,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            };
            t.Compute();
            AssertCleanOk(t);
            Assert.True(t.TwoLevelSheetUsed);
            AssertComponentsMatch(t);
            Assert.InRange(t.RealizedVolumeFraction, 0.6 * fraction, 1.6 * fraction);
        }

        [Fact]
        public void WallThicknessHalfCube_RoutesToTwoLevel()
        {
            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 10, WallThickness = 0.05,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1.5, 1.5, 1.5))
            };
            t.Compute();
            AssertCleanOk(t);
            Assert.True(t.TwoLevelSheetUsed);
            Assert.Equal(1, t.ComponentCount);
            Assert.Equal(0, t.LoosePartCount);
        }

        [Fact]
        public void ThresholdEdge_BelowTwoCubesUsesTwoLevel_AboveTwoCubesStaysMarchingCubes()
        {
            // wallInCubes = 1.95 -> auto TwoLevelMarchingTetrahedra
            var thin = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16,
                WallThickness = 1.95 / 16.0, Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            };
            thin.Compute();
            AssertCleanOk(thin);
            Assert.True(thin.TwoLevelSheetUsed);

            // wallInCubes = 2.05 -> stays on MarchingCubes, bit-identical to DisableAutoTwoLevel = true
            var thick = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16,
                WallThickness = 2.05 / 16.0, Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            };
            thick.Compute();
            AssertCleanOk(thick);
            Assert.False(thick.TwoLevelSheetUsed);

            var forcedMc = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16,
                WallThickness = 2.05 / 16.0, Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1)),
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
            // With LinearGrade compressing the local period to 0.7 near z = 0, local wallInCubes ~= 1.52 (< 2.0).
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
            Assert.True(t.LoosePartCount >= 1, "expected at least one loose solid body from disjoint spheres, got " + t.LoosePartCount);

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
            TpmsLattice reference = null;
            foreach (Similarity s in Similarity.All()) {
                var t = new TpmsLattice {
                    Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, VolumeFraction = 0.3,
                    CellSize = s.Scale, Divisions = 16,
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
            Assert.Equal(28, neovius.ComponentCount);   // 1 positive solid + 27 interior cavity shells
            Assert.Equal(0, neovius.LoosePartCount);
            AssertComponentsMatch(neovius);

            var lidinoid = new TpmsLattice {
                Type = TpmsType.Lidinoid, Style = TpmsStyle.Sheet, CellSize = 1.0, Divisions = 16, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2))
            };
            lidinoid.Compute();
            AssertCleanOk(lidinoid);
            Assert.Equal(94, lidinoid.ComponentCount);  // 3 positive solids + 91 interior cavity shells
            Assert.Equal(2, lidinoid.LoosePartCount);
            AssertComponentsMatch(lidinoid);
        }
    }
}
