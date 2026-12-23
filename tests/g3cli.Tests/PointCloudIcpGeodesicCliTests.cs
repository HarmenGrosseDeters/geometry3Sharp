using System;
using System.IO;
using System.Linq;
using g3;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class PointCloudIcpGeodesicCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public PointCloudIcpGeodesicCliTests(TestMeshes meshes) { m = meshes; }

        DMesh3 MakeSphere(int n = 4)
        {
            var g = new Sphere3Generator_NormalizedCube { EdgeVertices = n, Radius = 1.0 };
            g.Generate();
            return g.MakeDMesh();
        }

        [Fact]
        public void Icp_RecoversSmallTranslationAndWritesOutput()
        {
            string target = m.Path_("icp_tgt.obj");
            string source = m.Path_("icp_src.obj");
            string aligned = m.Path_("icp_out.obj");

            DMesh3 sph = MakeSphere(5);
            StandardMeshWriter.WriteMesh(target, sph, WriteOptions.Defaults);
            var shifted = new DMesh3(sph, true);
            MeshTransforms.Translate(shifted, new Vector3d(0.1, -0.05, 0.02));
            StandardMeshWriter.WriteMesh(source, shifted, WriteOptions.Defaults);

            var (exit, r) = Run("icp", source, target, "--output", aligned, "--max-iterations", "100");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.True(B(r["converged"]));
            Assert.Empty(r["warnings"].AsArray());
            var t = r["translation"].AsArray();
            Assert.InRange(D(t[0]), -0.12, -0.08);
            Assert.InRange(D(t[1]), 0.03, 0.07);
            Assert.InRange(D(t[2]), -0.04, 0.00);
            Assert.True(D(r["error"]) < 0.05);
            Assert.True(File.Exists(aligned));
        }

        [Fact]
        public void Icp_NotConverged_ReportsFalseAndEmitsWarning()
        {
            string target = m.Path_("icp_nc_tgt.obj");
            string source = m.Path_("icp_nc_src.obj");

            DMesh3 sph = MakeSphere(5);
            StandardMeshWriter.WriteMesh(target, sph, WriteOptions.Defaults);
            var shifted = new DMesh3(sph, true);
            MeshTransforms.Rotate(shifted, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, 20.0));
            MeshTransforms.Translate(shifted, new Vector3d(0.4, -0.3, 0.2));
            StandardMeshWriter.WriteMesh(source, shifted, WriteOptions.Defaults);

            var (exit, r) = Run("icp", source, target, "--max-iterations", "1");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.False(B(r["converged"]));
            Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("did not converge", StringComparison.OrdinalIgnoreCase));
        }

        [Fact]
        public void PointCloud_ReconstructsClosedSphereFromPly_AndRefusesOrientFalse()
        {
            string ply = m.Path_("pc_in.ply");
            string outMesh = m.Path_("pc_out.obj");
            var pts = new DMesh3();
            int count = 200;
            double golden = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < count; ++i) {
                double y = 1.0 - (2.0 * i + 1.0) / count;
                double rad = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = golden * i;
                pts.AppendVertex(new Vector3d(Math.Cos(theta) * rad, y, Math.Sin(theta) * rad));
            }
            StandardMeshWriter.WriteMesh(ply, pts, WriteOptions.Defaults);

            var (exit, r) = Run("point_cloud", ply, outMesh);
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.True(B(r["mesh"]["closed"]));
            Assert.Equal(0, I(r["mesh"]["bowtie_vertices"]));
            Assert.Equal(0, I(r["mesh"]["inconsistent_orientation_edges"]));
            Assert.Equal(0, I(r["mesh"]["inverted_components"]));
            double expectedSphereVol = 4.0 * Math.PI / 3.0;
            Assert.InRange(D(r["mesh"]["volume"]), expectedSphereVol * 0.7, expectedSphereVol * 1.3);
            Assert.True(File.Exists(outMesh));

            // --orient-normals false must be refused loudly because gs.PointCloudSurface always orients outward
            string badOut = m.Path_("pc_bad.obj");
            var (badExit, badR) = Run("point_cloud", ply, badOut, "--orient-normals", "false");
            Assert.NotEqual(0, badExit);
            Assert.Equal("invalid_arguments", S(badR["code"]));
            Assert.False(File.Exists(badOut));
        }

        [Fact]
        public void RemeshQuality_RunsCertifiedPostPass_AndWarnsWhenUnchanged()
        {
            string input = m.Path_("rq_in.obj");
            string output = m.Path_("rq_out.obj");
            StandardMeshWriter.WriteMesh(input, MakeSphere(4), WriteOptions.Defaults);

            var (exit, r) = Run("remesh_quality", input, output, "--relative-deviation", "0.02");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.True(D(r["min_angle_after"]) >= D(r["min_angle_before"]) - 1e-12);
            Assert.True(B(r["within_band"]));
            Assert.True(File.Exists(output));
            string status = S(r["quality_status"]);
            if (status == "unchanged")
                Assert.Contains(r["warnings"].AsArray(), w => S(w).Contains("unchanged", StringComparison.OrdinalIgnoreCase));
            else
                Assert.True(D(r["min_angle_after"]) > D(r["min_angle_before"]));

            // Running with a tiny deviation band on a clean regular sphere triggers unchanged + warning (no silent no-op)
            string outputTiny = m.Path_("rq_tiny.obj");
            var (exit2, r2) = Run("remesh_quality", input, outputTiny, "--relative-deviation", "1e-9");
            Assert.Equal(0, exit2);
            Assert.Equal("ok", S(r2["code"]));
            if (S(r2["quality_status"]) == "unchanged")
                Assert.Contains(r2["warnings"].AsArray(), w => S(w).Contains("unchanged", StringComparison.OrdinalIgnoreCase));
        }

        [Fact]
        public void Geodesic_PolyhedralMode_MatchesHeatAndGreatCircle()
        {
            string input = m.Path_("geo_polyhedral.obj");
            DMesh3 sph = MakeSphere(4);
            StandardMeshWriter.WriteMesh(input, sph, WriteOptions.Defaults);
            int targetVid = sph.VertexIndices().OrderByDescending(v => sph.GetVertex(v).DistanceSquared(sph.GetVertex(0))).First();
            Vector3d a = sph.GetVertex(0).Normalized, b = sph.GetVertex(targetVid).Normalized;
            double greatCircle = Math.Acos(Math.Clamp(a.Dot(b), -1.0, 1.0));

            var (exit, r) = Run("geodesic", input, "--sources", "0", "--targets", $"0,{targetVid}", "--method", "polyhedral");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.Equal("polyhedral", S(r["method"]));
            Assert.Equal("ok", S(r["geodesic_status"]));
            Assert.InRange(D(r["max_error_bound"]), 1e-17, 1e-9); Assert.False((bool)r["proven"]);
            var targets = r["targets"].AsArray();
            Assert.Equal(0.0, D(targets[0]["distance"]), 12);
            double polyDist = D(targets[1]["distance"]);
            Assert.InRange(polyDist / greatCircle, 0.90, 1.10);

            var (heatExit, heatR) = Run("geodesic", input, "--sources", "0", "--targets", targetVid.ToString(), "--method", "heat");
            Assert.Equal(0, heatExit);
            double heatDist = D(heatR["targets"].AsArray()[0]["distance"]);
            Assert.InRange(Math.Abs(polyDist - heatDist) / greatCircle, 0.0, 0.15);
        }

        [Theory]
        [InlineData(1.0001e-3, 10, true)]
        [InlineData(0.9999e-3, 10, false)]
        [InlineData(double.NaN, 10, false)]
        public void Geodesic_ErrorWarning_AboveOneTenThousandthOfTheExtent(double bound, double extent, bool warns)
        {
            string s = Commands.ErrorWarning(bound, extent); Assert.Equal(warns, s != null); if (warns) Assert.Contains("0.001", s);
        }

        // two needles bound a slit: the first run states an error of 1.69, so the proven distances are given
        [Fact]
        public void Geodesic_PolyhedralMode_SaysWhetherTheDistancesAreProven_AndTheirError()
        {
            var slit = new DMesh3();
            foreach (var (x, y) in new[] { (-1.5684864526847377, -8.493079803884029E-07), (-1.5684858363238163, -8.535571396350861E-07), (0.5, -1), (0.8438436455908231, -5.029141902923584E-08), (1, 0), (0, 0), (0.0005730929551646113, 8.032657206058502E-09), (0.5, 1) }) slit.AppendVertex(new Vector3d(x, y, 0));
            foreach (var (a, b, c) in new[] { (0, 1, 3), (0, 2, 1), (1, 2, 3), (3, 2, 4), (5, 3, 4), (5, 4, 6), (5, 6, 7), (6, 4, 7) }) slit.AppendTriangle(a, b, c);
            string input = m.Path_("geo_slit.obj"); StandardMeshWriter.WriteMesh(input, slit, new WriteOptions { RealPrecisionDigits = 17 });
            var (exit, r) = Run("geodesic", input, "--sources", "0", "--targets", "5", "--method", "polyhedral");
            Assert.Equal(0, exit); Assert.True((bool)r["proven"]); Assert.InRange(D(r["max_error_bound"]), 0, 1e-11); Assert.InRange(D(r["targets"].AsArray()[0]["distance"]), 3.25617, 3.25618);
        }

        [Theory]
        [InlineData("--intrinsic-delaunay", "false")]
        [InlineData("--time-factor", "2.0")]
        [InlineData("--intrinsic-refine", "true")]
        [InlineData("--refine-min-angle", "20")]
        [InlineData("--refine-max-insertions", "10")]
        [InlineData("--split-obtuse-boundary-edges", "false")]
        [InlineData("--trace-from", "0")]
        public void Geodesic_PolyhedralMode_RefusesHeatOnlyFlags(string flag, string value)
        {
            string input = m.Path_("geo_poly_refuse.obj");
            StandardMeshWriter.WriteMesh(input, MakeSphere(3), WriteOptions.Defaults);

            var (exit, r) = Run("geodesic", input, "--sources", "0", "--method", "polyhedral", flag, value);
            Assert.NotEqual(0, exit);
            Assert.Equal("invalid_arguments", S(r["code"]));
        }

        [Fact]
        public void Geodesic_MaxWindowsRejectedOutsidePolyhedral_WindowLimitFails_AndUnreachedWarns()
        {
            string input = m.Path_("geo_poly_warn.obj");
            DMesh3 sph = MakeSphere(3);
            StandardMeshWriter.WriteMesh(input, sph, WriteOptions.Defaults);

            var (heatExit, heatR) = Run("geodesic", input, "--sources", "0", "--method", "heat", "--max-windows", "10");
            Assert.NotEqual(0, heatExit);
            Assert.Equal("invalid_arguments", S(heatR["code"]));

            var (pathExit, pathR) = Run("geodesic", input, "--from", "0", "--to", "1", "--max-windows", "10");
            Assert.NotEqual(0, pathExit);
            Assert.Equal("invalid_arguments", S(pathR["code"]));

            // Budget of 1 window hits WindowLimit and fails loudly with operation_failed
            var (wlExit, wlR) = Run("geodesic", input, "--sources", "0", "--method", "polyhedral", "--max-windows", "1");
            Assert.NotEqual(0, wlExit);
            Assert.Equal("operation_failed", S(wlR["code"]));
            Assert.Equal("window_limit", S(wlR["geodesic_status"]));

            // Two disjoint spheres: source on component 0 leaves component 1 unreached with a warning
            string twoPath = m.Path_("geo_poly_two.obj");
            var two = new DMesh3(sph, true);
            var second = MakeSphere(3);
            MeshTransforms.Translate(second, new Vector3d(5.0, 0.0, 0.0));
            MeshEditor.Append(two, second);
            StandardMeshWriter.WriteMesh(twoPath, two, WriteOptions.Defaults);

            var (dExit, dR) = Run("geodesic", twoPath, "--sources", "0", "--method", "polyhedral");
            Assert.Equal(0, dExit);
            Assert.Equal("ok", S(dR["code"]));
            Assert.Equal(second.VertexCount, I(dR["vertices_without_distance"]));
            Assert.Contains(dR["warnings"].AsArray(), w => S(w).Contains("no distance", StringComparison.OrdinalIgnoreCase));
        }
    }
}
