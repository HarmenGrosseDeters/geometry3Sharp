using System;
using System.IO;
using g3;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class DeformSmoothSvgCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public DeformSmoothSvgCliTests(TestMeshes meshes) { m = meshes; }

        DMesh3 MakeSphere(int n = 4)
        {
            var g = new Sphere3Generator_NormalizedCube { EdgeVertices = n, Radius = 1.0 };
            g.Generate();
            return g.MakeDMesh();
        }

        [Fact]
        public void Smooth_ReducesAreaOnClosedSphere()
        {
            string input = m.Path_("sm_in.obj");
            string output = m.Path_("sm_out.obj");
            DMesh3 sph = MakeSphere(4);
            StandardMeshWriter.WriteMesh(input, sph, WriteOptions.Defaults);

            var (exit, r) = Run("smooth", input, output, "--iterations", "5", "--alpha", "0.3", "--type", "uniform");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.Equal(sph.VertexCount, I(r["smoothed_vertices"]));
            Assert.True(File.Exists(output));
            Assert.True(D(r["mesh"]["area"]) > 0 && D(r["mesh"]["area"]) < MeshMeasurements.VolumeArea(sph, sph.TriangleIndices(), sph.GetVertex).y);

            Assert.Equal(2, Run("smooth", input, m.Path_("sm_bad.obj"), "--alpha", "2.0").exit);
        }

        [Theory]
        [InlineData("arap")]
        [InlineData("biharmonic")]
        public void Deform_RigidTranslation_ReproducesHandleDisplacement(string method)
        {
            string input = m.Path_($"def_{method}.obj");
            string output = m.Path_($"def_{method}_out.obj");
            DMesh3 sph = MakeSphere(3);
            StandardMeshWriter.WriteMesh(input, sph, WriteOptions.Defaults);

            Vector3d v0 = sph.GetVertex(0) + new Vector3d(1, 0, 0);
            Vector3d v1 = sph.GetVertex(1) + new Vector3d(1, 0, 0);
            string handles = $"[{{\"vertex\":0,\"position\":[{v0.x},{v0.y},{v0.z}]}},{{\"vertex\":1,\"position\":[{v1.x},{v1.y},{v1.z}]}}]";

            var (exit, r) = Run("deform", input, output, "--method", method, "--handles", handles);
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.Equal(2, I(r["handle_count"]));
            Assert.True(File.Exists(output));

            DMesh3 outMesh = StandardMeshReader.ReadMesh(output);
            Assert.Equal(v0.x, outMesh.GetVertex(0).x, 4);
            Assert.Equal(v1.x, outMesh.GetVertex(1).x, 4);
        }

        [Fact]
        public void SvgExport_WritesPolygonAndLineString()
        {
            string inJson = m.Path_("geo.geojson");
            string outSvg = m.Path_("geo.svg");
            File.WriteAllText(inJson, "{\"type\":\"FeatureCollection\",\"features\":[" +
                "{\"type\":\"Feature\",\"geometry\":{\"type\":\"Polygon\",\"coordinates\":[[[0,0],[10,0],[10,10],[0,10],[0,0]]]}}," +
                "{\"type\":\"Feature\",\"geometry\":{\"type\":\"LineString\",\"coordinates\":[[0,0],[5,5],[10,0]]}}]}");

            var (exit, r) = Run("svg_export", inJson, outSvg);
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
            Assert.Equal(1, I(r["polygons"]));
            Assert.Equal(2, I(r["segments"]));
            Assert.True(File.Exists(outSvg));
            string svg = File.ReadAllText(outSvg);
            Assert.Contains("<svg", svg);
            Assert.Contains("<polygon", svg);
            Assert.Contains("<line", svg);

            Assert.Equal(3, Run("svg_export", inJson, m.Path_("bad.txt")).exit);
        }

        [Theory]
        [InlineData("black\" onload=\"alert(1)")]
        [InlineData("red;background:url(javascript:alert(1))")]
        [InlineData("none\"><script>alert(1)</script><g x=\"")]
        [InlineData("url(#evil)")]
        [InlineData("")]
        public void SvgExport_RejectsUnsafeColorAttributes(string badColor)
        {
            string inJson = m.Path_("geo_inj.geojson");
            string outSvg = m.Path_("geo_inj.svg");
            File.WriteAllText(inJson, "{\"type\":\"LineString\",\"coordinates\":[[0,0],[1,1]]}");

            var (e1, r1) = Run("svg_export", inJson, outSvg, "--stroke-color", badColor);
            Assert.Equal(2, e1);
            Assert.Equal("invalid_arguments", S(r1["code"]));

            var (e2, r2) = Run("svg_export", inJson, outSvg, "--fill-color", badColor);
            Assert.Equal(2, e2);
            Assert.Equal("invalid_arguments", S(r2["code"]));
        }

        [Theory]
        [InlineData("steelblue", "#00ff88")]
        [InlineData("#f00", "rgb(10, 20, 30)")]
        [InlineData("#112233cc", "rgba(100%, 0%, 50%, 0.5)")]
        public void SvgExport_AcceptsSafeColorFormats(string stroke, string fill)
        {
            string inJson = m.Path_("geo_safe.geojson");
            string outSvg = m.Path_("geo_safe.svg");
            File.WriteAllText(inJson, "{\"type\":\"Polygon\",\"coordinates\":[[[0,0],[1,0],[1,1],[0,0]]]}");

            var (exit, r) = Run("svg_export", inJson, outSvg, "--stroke-color", stroke, "--fill-color", fill);
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
        }
    }
}
