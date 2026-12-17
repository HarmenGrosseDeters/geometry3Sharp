// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using Xunit;
using Xunit.Abstractions;
using g3;
using gs;
using g3.Examples;

namespace geometry3Sharp.Tests
{
    public sealed class Tutorial06Tests
    {
        readonly ITestOutputHelper output;

        public Tutorial06Tests(ITestOutputHelper output)
        {
            this.output = output;
        }

        sealed class FuncImplicit : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> fn;
            public FuncImplicit(Func<Vector3d, double> fn) { this.fn = fn; }
            public double Value(ref Vector3d pt) { return fn(pt); }
        }

        static readonly Lazy<Tutorial06ImplicitAndLatticesExample.ThinShellResult> ShellRun =
            new Lazy<Tutorial06ImplicitAndLatticesExample.ThinShellResult>(
                () => Tutorial06ImplicitAndLatticesExample.CompareThinShellContouring(0.1, 0.0125));

        static readonly Lazy<Tutorial06ImplicitAndLatticesExample.TpmsResult> TpmsRun =
            new Lazy<Tutorial06ImplicitAndLatticesExample.TpmsResult>(
                () => Tutorial06ImplicitAndLatticesExample.GenerateTpmsLattices(12));

        static readonly Lazy<Tutorial06ImplicitAndLatticesExample.LoftResult> LoftRun =
            new Lazy<Tutorial06ImplicitAndLatticesExample.LoftResult>(
                () => Tutorial06ImplicitAndLatticesExample.LoftContoursAndBranchingStack());

        static void AssertCleanClosedSolid(DMesh3 mesh)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount >= 4);
            Assert.True(Invariance.AllFinite(mesh), "Non-finite vertices detected");
            Assert.True(mesh.IsClosed(), "Expected closed mesh");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
        }

        [Fact]
        public void Tutorial06_Section1_TwoLevelMTRecoversCleanSubCellBowlWhereMCFails()
        {
            var r = ShellRun.Value;
            output.WriteLine(
                $"Section1: CellSize={r.CellSize:F2}; WallThickness={r.WallThickness:F4}; ExpectedVol={r.ExpectedVolume:F6}; " +
                $"MCTris={r.ClassicMcTriangles}; MCComps={r.ClassicMcComponents}; MCVol={r.ClassicMcVolume:F6}; MCClosed={r.ClassicMcClosed}; MCReason='{r.ClassicMcCleanReason}'; " +
                $"TwoLevelTris={r.TwoLevelTriangles}; TwoLevelComps={r.TwoLevelComponents}; TwoLevelVol={r.TwoLevelVolume:F6}; " +
                $"TwoLevelErrPct={r.TwoLevelVolumeErrorPct:F2}; TwoLevelClean='{r.TwoLevelCleanReason}'");

            Assert.True(r.ClassicMcComponents > 10, $"Expected fragmented classic MC components, got {r.ClassicMcComponents}");
            Assert.True(r.ClassicMcVolume < 0.25 * r.TwoLevelVolume, $"ClassicMcVol={r.ClassicMcVolume}, TwoLevelVol={r.TwoLevelVolume}");

            AssertCleanClosedSolid(r.TwoLevelMesh);
            Assert.Equal(1, r.TwoLevelComponents);
            Assert.True(r.TwoLevelClosed);
            Assert.Equal(0, r.TwoLevelSelfIntersections);
            Assert.True(r.TwoLevelVolume > 0.18 && r.TwoLevelVolume < 0.28, $"TwoLevelVol={r.TwoLevelVolume}");
            Assert.True(r.TwoLevelVolumeErrorPct < 10.0, $"VolErrPct={r.TwoLevelVolumeErrorPct}");
        }

        [Fact]
        public void Tutorial06_Section2_TpmsLatticesAreCleanAndFollowSpatialGrading()
        {
            var r = TpmsRun.Value;
            output.WriteLine(
                $"Section2: GyroidTris={r.GyroidTriangles}; GyroidVol={r.GyroidVolume:F4}; GyroidVf={r.GyroidRealizedVf:F4}; " +
                $"MeanThick={r.GyroidMeanThickness:F4}; GradedTris={r.GradedTriangles}; GradedVol={r.GradedVolume:F4}; " +
                $"GradedVf={r.GradedRealizedVf:F4}; BottomArea={r.GradedBottomArea:F4}; TopArea={r.GradedTopArea:F4}");

            Assert.Equal(TpmsStatus.Ok, r.GyroidStatus);
            AssertCleanClosedSolid(r.GyroidSheetMesh);
            Assert.Equal(0, r.GyroidSelfIntersections);
            Assert.InRange(r.GyroidRealizedVf, 0.27, 0.33);

            Assert.Equal(TpmsStatus.Ok, r.GradedStatus);
            AssertCleanClosedSolid(r.GradedNetworkMesh);
            Assert.Equal(0, r.GradedSelfIntersections);
            Assert.True(r.GradedTopArea > r.GradedBottomArea * 1.50,
                $"Expected strong top grading: topArea={r.GradedTopArea}, bottomArea={r.GradedBottomArea}");

            var flatControl = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.SkeletalLow,
                CellSize = 1.0,
                Divisions = 12,
                VolumeFraction = 0.35,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0)),
                VerifySelfIntersections = false
            };
            flatControl.Compute();
            Assert.Equal(TpmsStatus.Ok, flatControl.Status);
            double flatBottom = 0.0, flatTop = 0.0;
            foreach (int tid in flatControl.Mesh.TriangleIndices()) {
                double a = flatControl.Mesh.GetTriArea(tid);
                if (flatControl.Mesh.GetTriCentroid(tid).z < 0.5) flatBottom += a;
                else flatTop += a;
            }
            double gradedRatio = r.GradedTopArea / r.GradedBottomArea;
            double flatRatio = flatTop / flatBottom;
            Assert.True(gradedRatio > flatRatio + 0.30,
                $"Expected graded ratio ({gradedRatio:F4}) > flat ratio ({flatRatio:F4}) + 0.30");
        }

        [Fact]
        public void Tutorial06_Section3_ContourLoftAndBranchingStackProduceCleanSolids()
        {
            var r = LoftRun.Value;
            Assert.Equal(ContourLoftStatus.Success, r.FrustumStatus);
            AssertCleanClosedSolid(r.FrustumMesh);
            Assert.Equal(r.ExpectedFrustumVolume, r.FrustumVolume, 10);
            Assert.True(r.FrustumVolumeErrorPct < 1e-10);

            Assert.Equal(ContourLoftStackStatus.Success, r.StackStatus);
            AssertCleanClosedSolid(r.BranchingStackMesh);
            Assert.Equal(0, r.StackSelfIntersections);
            Assert.True(r.StackVolume > 0.0);
            Assert.Equal(3, r.StackGroupCount);

            output.WriteLine(
                $"Section3: FrustumTris={r.FrustumTriangles}; FrustumVol={r.FrustumVolume:F6}; Expected={r.ExpectedFrustumVolume:F6}; " +
                $"FrustumErrPct={r.FrustumVolumeErrorPct:E3}; StackTris={r.StackTriangles}; StackVol={r.StackVolume:F6}; Groups={r.StackGroupCount}");
        }

        [Fact]
        public void Tutorial06_IsDeterministicReusableAndPow2ScaleInvariant()
        {
            var s1 = ShellRun.Value;
            var s2 = Tutorial06ImplicitAndLatticesExample.CompareThinShellContouring(0.1, 0.0125);
            Assert.Equal("", Invariance.Difference(s1.TwoLevelMesh, s2.TwoLevelMesh));

            var t1 = TpmsRun.Value;
            var t2 = Tutorial06ImplicitAndLatticesExample.GenerateTpmsLattices(12);
            Assert.Equal("", Invariance.Difference(t1.GyroidSheetMesh, t2.GyroidSheetMesh));
            Assert.Equal("", Invariance.Difference(t1.GradedNetworkMesh, t2.GradedNetworkMesh));

            var l1 = LoftRun.Value;
            var l2 = Tutorial06ImplicitAndLatticesExample.LoftContoursAndBranchingStack();
            Assert.Equal("", Invariance.Difference(l1.FrustumMesh, l2.FrustumMesh));
            Assert.Equal("", Invariance.Difference(l1.BranchingStackMesh, l2.BranchingStackMesh));

            // Reuse one TpmsLattice instance across Sheet then Network computations
            var reusedTpms = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.Sheet,
                CellSize = 1.0,
                Divisions = 12,
                VolumeFraction = 0.30,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0)),
                VerifySelfIntersections = true
            };
            reusedTpms.Compute();
            Assert.Equal(TpmsStatus.Ok, reusedTpms.Status);
            reusedTpms.Style = TpmsStyle.SkeletalLow;
            reusedTpms.VolumeFraction = 0.35;
            reusedTpms.VolumeFractionAt = p => 0.22 + 0.32 * p.z;
            reusedTpms.Compute();
            Assert.Equal(TpmsStatus.Ok, reusedTpms.Status);
            Assert.Equal("", Invariance.Difference(t1.GradedNetworkMesh, reusedTpms.Mesh));

            // 2^k scaling bit-identity on TwoLevelMarchingTetrahedra (scaled field & bounds)
            foreach (double scale in new[] { 1.0 / 1024.0, 1024.0 }) {
                double inv = 1.0 / scale;
                var scaledGen = new TwoLevelMarchingTetrahedra {
                    Field = new FuncImplicit(p => scale * ((p * inv).Length - 1.0)),
                    HalfWidth = 0.0125 * scale,
                    Domain = new FuncImplicit(p => p.z - 0.5 * scale),
                    Bounds = new AxisAlignedBox3d(scale * new Vector3d(-1.23, -1.27, -1.21), scale * new Vector3d(1.2, 1.2, 0.7)),
                    CellSize = 0.1 * scale
                };
                scaledGen.Generate();
                DMesh3 back = new DMesh3(scaledGen.Mesh);
                MeshTransforms.Scale(back, inv);
                Assert.Equal("", Invariance.GeometricDifference(s1.TwoLevelMesh, back));
            }
        }

        [Fact]
        public void Tutorial06_MarkdownSnippetsLengthsAssetsAndVendorCompliance()
        {
            string root = Tutorial05Tests.FindRepoRoot();
            string mdPath = Path.Combine(root, "docs", "guides", "tutorials", "06-implicit-modeling-and-lattices.md");
            string csPath = Path.Combine(root, "docs", "examples", "Tutorial06ImplicitAndLatticesExample.cs");
            string scenePath = Path.Combine(root, "tools", "DocRender", "Scenes", "Tutorial06Scene.cs");

            Assert.True(File.Exists(mdPath), "Missing tutorial markdown: " + mdPath);
            Tutorial05Tests.VerifyMarkdownSnippetsAndLengths(root, mdPath, expectedMinimumSnippets: 4);

            string png = Path.Combine(root, "docs", "guides", "tutorials", "assets", "t06-implicit-thin-shells-and-tpms.png");
            Tutorial05Tests.AssertValidPngAndNoVendors(png, new[] { mdPath, csPath, scenePath });
        }
    }
}
