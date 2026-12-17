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
    public sealed class Tutorial07Tests
    {
        readonly ITestOutputHelper output;

        public Tutorial07Tests(ITestOutputHelper output)
        {
            this.output = output;
        }

        static readonly Lazy<Tutorial07DMesh3ProvenanceAndGeodesicsExample.ProvenanceResult> ProvRun =
            new Lazy<Tutorial07DMesh3ProvenanceAndGeodesicsExample.ProvenanceResult>(
                () => Tutorial07DMesh3ProvenanceAndGeodesicsExample.InspectInternalsAndProvenance());

        static readonly Lazy<Tutorial07DMesh3ProvenanceAndGeodesicsExample.IntrinsicResult> IntrinsicRun =
            new Lazy<Tutorial07DMesh3ProvenanceAndGeodesicsExample.IntrinsicResult>(
                () => Tutorial07DMesh3ProvenanceAndGeodesicsExample.CompareExtrinsicVsIntrinsicDelaunay());

        static readonly Lazy<Tutorial07DMesh3ProvenanceAndGeodesicsExample.GeodesicsResult> GeoRun =
            new Lazy<Tutorial07DMesh3ProvenanceAndGeodesicsExample.GeodesicsResult>(
                () => Tutorial07DMesh3ProvenanceAndGeodesicsExample.CompareGeodesicsAndBezier());

        [Fact]
        public void Tutorial07_Section1_CompactionAndTrackFaceProvenanceAreExact()
        {
            var r = ProvRun.Value;
            Assert.False(r.SparseIsCompact);
            Assert.True(r.SparseMaxTriangleId > r.SparseTriangleCount);
            Assert.True(r.CompactIsCompact);
            Assert.Equal(r.SparseTriangleCount, r.CompactMaxTriangleId);

            Assert.Equal("", r.BooleanCleanReason);
            Assert.Equal(1.4375, r.BooleanVolume, 10);
            Assert.Equal(r.BooleanTriangles, r.ValidProvenanceCount);
            Assert.True(r.FromBaseCount > 0 && r.FromToolReversedCount > 0);
            Assert.True(r.MaxSourcePlaneDistance < 1e-12, $"MaxSourcePlaneDistance={r.MaxSourcePlaneDistance}");

            output.WriteLine(
                $"Section1: SparseTris={r.SparseTriangleCount}; SparseMaxTid={r.SparseMaxTriangleId}; CompactMaxTid={r.CompactMaxTriangleId}; " +
                $"BoolTris={r.BooleanTriangles}; ValidProv={r.ValidProvenanceCount}; FromBase={r.FromBaseCount}; " +
                $"FromToolRev={r.FromToolReversedCount}; MaxPlaneErr={r.MaxSourcePlaneDistance:E3}; BoolVol={r.BooleanVolume:F4}");
        }

        [Fact]
        public void Tutorial07_Section2_IntrinsicIntegerCoordinatesRemoveAllNegativeCotanWeights()
        {
            var r = IntrinsicRun.Value;
            Assert.True(r.InputNegativeCotanEdges > 0);
            Assert.True(r.HasIntegerCoordinates);
            Assert.True(r.IntrinsicFlips > 0);
            Assert.Equal(0, r.IntrinsicNegativeCotanEdges);
            Assert.True(r.IntrinsicMinAngleDeg > r.InputMinAngleDeg);
            Assert.Equal(CommonSubdivisionStatus.Success, r.SubdivisionStatus);
            Assert.True(r.SubdivisionTriangles > r.InputTriangles);
            Assert.Equal(r.InputArea, r.SubdivisionArea, 10);
            Assert.True(r.MaxAreaError < 1e-10, $"MaxAreaError={r.MaxAreaError}");

            output.WriteLine(
                $"Section2: InputTris={r.InputTriangles}; InputNegCotan={r.InputNegativeCotanEdges}; InputMinAng={r.InputMinAngleDeg:F2}; " +
                $"Flips={r.IntrinsicFlips}; Splits={r.IntrinsicBoundarySplits}; IntrNegCotan={r.IntrinsicNegativeCotanEdges}; " +
                $"IntrMinAng={r.IntrinsicMinAngleDeg:F2}; OverlayTris={r.SubdivisionTriangles}; MaxAreaErr={r.MaxAreaError:E3}");
        }

        [Fact]
        public void Tutorial07_Section3_ExactAndFlipOutMatchSqrt5AndBezierStaysOnSurface()
        {
            var r = GeoRun.Value;
            Assert.Equal(PolyhedralGeodesicStatus.Ok, r.ExactStatus);
            Assert.Equal(GeodesicPathStatus.Success, r.FlipOutStatus);
            Assert.Equal(GeodesicPathStatus.Success, r.BezierStatus);

            Assert.True(r.DijkstraLength > r.ExactCubeAnalyticLength + 0.1,
                $"Expected edge Dijkstra ({r.DijkstraLength}) > sqrt(5) ({r.ExactCubeAnalyticLength})");
            Assert.True(r.HeatErrorPct < r.DijkstraErrorPct);
            Assert.True(r.ExactErrorPct < 1e-10, $"ExactErrorPct={r.ExactErrorPct}");
            Assert.True(r.FlipOutErrorPct < 1e-10, $"FlipOutErrorPct={r.FlipOutErrorPct}");
            output.WriteLine(
                $"Section3: Sqrt5={r.ExactCubeAnalyticLength:F6}; Dijk={r.DijkstraLength:F6} ({r.DijkstraErrorPct:F2}%); " +
                $"Heat={r.HeatDistance:F6} ({r.HeatErrorPct:F2}%); Exact={r.ExactPolyhedralPathLength:F6} ({r.ExactErrorPct:E3}%); " +
                $"FlipOut={r.FlipOutLength:F6} ({r.FlipOutErrorPct:E3}%); BezierLen={r.BezierLength:F6}; BezierDev={r.BezierMaxSurfaceDeviation:E3}");
            Assert.Equal(r.ExactCubeAnalyticLength, r.ExactPolyhedralDistance, 10);
            Assert.Equal(r.ExactCubeAnalyticLength, r.ExactPolyhedralPathLength, 10);
            Assert.Equal(r.ExactCubeAnalyticLength, r.FlipOutLength, 10);
            Assert.True(r.BezierMaxSurfaceDeviation < 1e-8, $"BezierDev={r.BezierMaxSurfaceDeviation}");
            Assert.True(r.BezierLength > 2.0);
        }

        [Fact]
        public void Tutorial07_IsDeterministicReusableAndPow2ScaleInvariant()
        {
            var p1 = ProvRun.Value;
            var p2 = Tutorial07DMesh3ProvenanceAndGeodesicsExample.InspectInternalsAndProvenance();
            Assert.Equal("", Invariance.Difference(p1.BooleanMesh, p2.BooleanMesh));

            var i1 = IntrinsicRun.Value;
            var i2 = Tutorial07DMesh3ProvenanceAndGeodesicsExample.CompareExtrinsicVsIntrinsicDelaunay();
            Assert.Equal("", Invariance.Difference(i1.CommonSubdivisionMesh, i2.CommonSubdivisionMesh));

            // Reuse PolyhedralGeodesicDistance and MeshGeodesicPath across opposite targets on cube
            int vStart, vEnd;
            DMesh3 cube = Tutorial07DMesh3ProvenanceAndGeodesicsExample.CreateSubdividedUnitCube(4, out vStart, out vEnd);
            var exact = new PolyhedralGeodesicDistance(cube);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, exact.Compute(new[] { vEnd }));
            Assert.Equal(PolyhedralGeodesicStatus.Ok, exact.Compute(new[] { vStart }));
            Assert.Equal(GeoRun.Value.ExactPolyhedralDistance, exact.Distance[vEnd], 12);

            var path = new MeshGeodesicPath(cube);
            Assert.Equal(GeodesicPathStatus.Success, path.Compute(vEnd, vStart));
            Assert.Equal(GeodesicPathStatus.Success, path.Compute(vStart, vEnd));
            Assert.Equal(GeoRun.Value.FlipOutLength, path.Length, 12);

            // 2^k scaling on ExactMeshBoolean provenance & PolyhedralGeodesicDistance & IntrinsicTriangulation
            DMesh3 sheared = Tutorial07DMesh3ProvenanceAndGeodesicsExample.CreateShearedPlanarGrid(4);
            DMesh3 block = new GridBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.0, 1.0, 1.0))),
                EdgeVertices = 4,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            DMesh3 cutter = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.5, 0.25, 0.25), new Vector3d(1.5, 1.25, 1.25))),
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            foreach (double scale in new[] { 1.0 / 1024.0, 1024.0 }) {
                DMesh3 sBlock = new DMesh3(block);
                DMesh3 sCutter = new DMesh3(cutter);
                MeshTransforms.Scale(sBlock, scale);
                MeshTransforms.Scale(sCutter, scale);
                var sBool = new ExactMeshBoolean(sBlock, sCutter, ExactMeshBoolean.Operations.Difference) {
                    SafeRounding = true,
                    TrackFaceProvenance = true
                };
                Assert.True(sBool.Compute() && sBool.RoundingClean && sBool.Result != null);
                DMesh3 sBoolBack = new DMesh3(sBool.Result);
                MeshTransforms.Scale(sBoolBack, 1.0 / scale);
                Assert.Equal("", Invariance.GeometricDifference(p1.BooleanMesh, sBoolBack));
                foreach (int tid in sBool.Result.TriangleIndices()) {
                    Assert.Equal(p1.Provenance[tid], sBool.ResultProvenance[tid]);
                }

                DMesh3 sCube = new DMesh3(cube);
                MeshTransforms.Scale(sCube, scale);
                var sPoly = new PolyhedralGeodesicDistance(sCube);
                Assert.Equal(PolyhedralGeodesicStatus.Ok, sPoly.Compute(new[] { vStart }));
                Assert.Equal(BitConverter.DoubleToInt64Bits(GeoRun.Value.ExactPolyhedralDistance * scale),
                             BitConverter.DoubleToInt64Bits(sPoly.Distance[vEnd]));

                DMesh3 sGrid = new DMesh3(sheared);
                MeshTransforms.Scale(sGrid, scale);
                var sIntr = new IntrinsicTriangulation(sGrid);
                Assert.True(sIntr.EnableIntegerCoordinates());
                IntrinsicRefinementResult sRes = sIntr.DelaunayRefine(0);
                Assert.Equal(i1.IntrinsicFlips, sRes.Flips);
                Assert.Equal(i1.IntrinsicBoundarySplits, sRes.BoundarySplits);
                Assert.Equal(CommonSubdivisionStatus.Success, sIntr.ExtractCommonSubdivision().Status);
            }
        }

        [Fact]
        public void Tutorial07_MarkdownSnippetsLengthsAssetsAndVendorCompliance()
        {
            string root = Tutorial05Tests.FindRepoRoot();
            string mdPath = Path.Combine(root, "docs", "guides", "tutorials", "07-dmesh3-provenance-and-geodesics.md");
            string csPath = Path.Combine(root, "docs", "examples", "Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs");
            string scenePath = Path.Combine(root, "tools", "DocRender", "Scenes", "Tutorial07Scene.cs");

            Assert.True(File.Exists(mdPath), "Missing tutorial markdown: " + mdPath);
            Tutorial05Tests.VerifyMarkdownSnippetsAndLengths(root, mdPath, expectedMinimumSnippets: 3);

            string png = Path.Combine(root, "docs", "guides", "tutorials", "assets", "t07-provenance-intrinsic-and-geodesics.png");
            Tutorial05Tests.AssertValidPngAndNoVendors(png, new[] { mdPath, csPath, scenePath });
        }
    }
}
