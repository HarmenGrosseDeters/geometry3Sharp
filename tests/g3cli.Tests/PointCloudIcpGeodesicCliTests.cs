using System;
using System.IO;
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

            var (exit, r) = Run("icp", source, target, "--output", aligned, "--max-iterations", "30");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.True(D(r["error"]) < 0.05);
            Assert.True(File.Exists(aligned));
        }

        [Fact]
        public void PointCloud_ReconstructsClosedSphereFromPly()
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
            Assert.True(File.Exists(outMesh));
        }

        [Fact]
        public void RemeshQuality_RunsCertifiedPostPass()
        {
            string input = m.Path_("rq_in.obj");
            string output = m.Path_("rq_out.obj");
            StandardMeshWriter.WriteMesh(input, MakeSphere(4), WriteOptions.Defaults);

            var (exit, r) = Run("remesh_quality", input, output, "--relative-deviation", "0.02");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.True(D(r["min_angle_after"]) >= D(r["min_angle_before"]) - 1e-12);
            Assert.True(File.Exists(output));
        }

        [Fact]
        public void Geodesic_PolyhedralMode_ComputesDistances()
        {
            string input = m.Path_("geo_polyhedral.obj");
            StandardMeshWriter.WriteMesh(input, MakeSphere(3), WriteOptions.Defaults);

            var (exit, r) = Run("geodesic", input, "--sources", "0", "--targets", "0,5", "--method", "polyhedral");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.Equal("polyhedral", S(r["method"]));
            var targets = r["targets"].AsArray();
            Assert.Equal(0.0, D(targets[0]["distance"]), 12);
            Assert.True(D(targets[1]["distance"]) > 0.0);
        }
    }
}
